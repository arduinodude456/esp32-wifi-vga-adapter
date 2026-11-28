/*
 * ESP32 (ohne PSRAM) -> VGA Bildschirm-Empfaenger, 8 Farben, 5 Pins -- 640x480 (volles 640x480@60Hz-Timing)
 * v8: Version OHNE FabGL, aber mit dem FabGL-Prinzip "gepackter Framebuffer + ISR":
 *   - Framebuffer = 3 Bit/Pixel gepackt (240 Byte/Zeile) -- exakt das Leitungsformat der App,
 *     der Empfang schreibt die Zeilen 1:1 hinein (kein Entpacken mehr beim Empfang).
 *   - Nur 4 kleine DMA-Zeilenpuffer (je 800 Byte). Eine ISR (wie FabGL VGA8Controller) erweitert
 *     alle 2 Zeilen die naechsten 2 gepackten Zeilen in 1 Byte/Pixel.
 *   => 2,7x mehr Zeilen (hv) bei gleichem RAM als v7 mit 1 Byte/Pixel.
 *
 * v15 = Aufloesung zur LAUFZEIT umschaltbar (App sendet Befehl). 5 Modi, siehe MODES[]:
 *       0: 320x240  1: 400x300  2: 640x400  3: 640x480  4: 800x600 (Standard: Modus 3)
 *   Protokoll-Erweiterung:
 *     ESP -> App (bei Verbindung und nach jedem Umschalten): [u16 W][u16 hv][u8 Modus][u8 Modusanzahl]
 *     App -> ESP Umschalt-Befehl (zwischen zwei Frames): 0xFF 0xFF [u8 Modus]  (statt [u16 runs])
 *   Beim Umschalten wird kurz das Bild schwarz (Takt/Timing/Framebuffer werden neu aufgebaut).
 *   Jeder Modus hat eine feste Zeilenzahl; die Hoehe hv kann kleiner sein, wenn der RAM nicht reicht
 *   (Vielfaches von 8) -- die App erfaehrt sie im Handshake.
 * v14 = v13 mit vollen 480 Zeilen (640x480, keine schwarzen Raender mehr). Falls der RAM nicht reicht, wird hv
 *       automatisch kleiner (Vielfaches von 8) und der ESP32 meldet es der App im Handshake.
 * v13 = v12 mit 640x400 statt 800x600: Standard-VGA-Timing 640x480@60Hz (25,175 MHz). Weniger Daten pro Frame (240 Byte/Zeile, 400 Zeilen) = mehr FPS,
 *       laengere ISR-Zeit pro Zeile = weniger Flackern. W muss durch 16 teilbar sein (600 geht nicht) -> 640.
 * v12 = v11 ohne Debug-Code (LED, Testbild, Fehlerblinken, langsamer Empfangspfad), IRAM-Heap wieder an.
 * v11 (Anti-Flacker-Fix gegen v10):
 *   Ursache des weissen Flackerns: Die ISR hat nur ~33 us Zeit (LINES=4), um 2 Zeilen zu erweitern.
 *   Bei hohem WLAN-Verkehr (Animationen, schneller Empfang seit v9/v10) wird sie auf Core 1 durch
 *   Interrupt-Sperren (lwIP/WLAN-Critical-Sections) oefter verspaetet. Dann zeigt der DMA 1-2 Mal
 *   veraltete Zeilen aus dem Ringpuffer -> sichtbares Aufblitzen, und der laufende Zaehler s_scanLine
 *   lief bis zum naechsten Frame-Start verschoben weiter.
 *   Fixes: (1) LINES=8 -> ~85 us Reserve statt ~33 us. (2) ISR leitet die Zielzeile aus der Adresse des
 *   fertigen Deskriptors ab (selbstheilend, kein Zaehler-Drift). (3) ISR-Prioritaet hoeher (Level 3,
 *   Fallback 2/1) -> wird nicht von anderen ISRs aufgehalten.
 *
 * Pins: HSYNC GPIO32, VSYNC GPIO25, ROT GPIO21, GRUEN GPIO1 (TX), BLAU GPIO3 (RX)
 * KEIN Serial benutzen! Beim Flashen TX/RX-Drahtverbindungen abziehen.
 *
 * Protokoll (TCP, Port 5000) wie MirrorService.kt: Handshake [u16 W][u16 hv][u8 Modus][u8 Anzahl], danach pro Frame
 * [u16 runs], runs x ([u16 startZeile][u16 anzahlZeilen][anzahlZeilen * (W/8*3) Byte]).
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
#include "esp_wifi.h"
#include "esp_heap_caps.h"
#include "esp_ipc.h"
#include "esp_intr_alloc.h"
#include "sdkconfig.h"
#if defined(CONFIG_BT_ENABLED)
#include "esp_bt.h"
#endif

#include <lwip/sockets.h>

#include "soc/i2s_struct.h"
#include "soc/i2s_reg.h"
#include "soc/gpio_sig_map.h"
#include "soc/rtc.h"
#include "driver/periph_ctrl.h"
#include "rom/lldesc.h"
#include "rom/gpio.h"
#include "driver/gpio.h"
#include "soc/io_mux_reg.h"
#include "soc/gpio_periph.h"

#define RX_STACK 8192

// ====================== VGA-Modi (zur Laufzeit umschaltbar) ======================
// Sync aktiv LOW. 320x240 / 400x300: halber Pixeltakt (Breite halbiert) + jede Zeile doppelt (dbl=2)
// = Standardmodus (640x480 bzw. 800x600) in halber Groesse, gleiche Zeilenfrequenz.
// 640x400: 640x480-Timing, die 80 uebrigen Zeilen (je 40 oben/unten) stecken schwarz in vFP/vBP.
struct VMode {
  uint32_t clk;                 // Pixeltakt in Hz
  uint16_t w;                   // sichtbare Breite (durch 16 teilbar)
  uint16_t hFP, hSync, hBP;     // horizontale Porches/Sync in Pixeln
  uint16_t vAct;                // sichtbare PHYSISCHE Zeilen
  uint16_t vFP, vSync, vBP;     // vertikal in physischen Zeilen
  uint8_t  dbl;                 // 1 = normal, 2 = jede Bildzeile doppelt (Bildzeilen = vAct / dbl)
};
static const VMode MODES[] = {
  { 12587500, 320,  8,  48, 24, 480, 10, 2, 33, 2 },   // 0: 320x240  (400 x 525 Takte)
  { 20000000, 400, 20,  64, 44, 600,  1, 4, 23, 2 },   // 1: 400x300  (528 x 628), hv = 296 (Vielfaches von 8)
  { 25175000, 640, 16,  96, 48, 400, 50, 2, 73, 1 },   // 2: 640x400  (800 x 525)
  { 25175000, 640, 16,  96, 48, 480, 10, 2, 33, 1 },   // 3: 640x480  (800 x 525)
  { 40000000, 800, 40, 128, 88, 600,  1, 4, 23, 1 },   // 4: 800x600  (1056 x 628)
};
#define NMODES (int)(sizeof(MODES) / sizeof(MODES[0]))
#define DEFAULT_MODE 3

// Maximalwerte (feste DMA-Puffer werden einmal in dieser Groesse angelegt)
#define MAX_W    800
#define MAX_ROWS 600
#define MAX_HT   1056                          // groesste Zeilenlaenge in Takten
#define MAX_TAIL 256                           // groesste FP+Sync+BP
#define MAX_DESC (2 * 600 + 28)                // groesste Deskriptorzahl (400x300 und 800x600)

static int W = 640;                            // aktuelle Breite (wird pro Modus gesetzt)
static int ROW_BYTES = 640 / 8 * 3;            // 240: 8 Pixel in 3 Byte (FabGL-VGA8-Layout, = Leitungsformat)
static int gRowsMax = 480;                     // Bildzeilen des aktuellen Modus
static int gMode = DEFAULT_MODE;
#define LINES 8                               // DMA-Zeilenringpuffer (Zweierpotenz, >=4). 8 = doppelte Reserve gegen verspaetete ISR. Zum Test 16 (mehr Reserve, -3 KB RAM je +4)
#define ISR_HIGH_PRIO 1                       // 1 = ISR auf Level 3 versuchen (Fallback 2, dann 1). 0 = wie v10 (Level 1)
static volatile int hv = 0;

#define USE_IRAM_HEAP 1   // v12: wieder an. Falls das Flackern/Abstuerze zurueckkommen: auf 0 stellen.
#define RUNTIME_RESERVE_KB 40   // bleibt frei fuer lwIP/WLAN-Puffer
#define H_MIN  40

// ---- Heim-WLAN (optional) ----
// Trage hier das WLAN deines Routers ein: Der ESP32 verbindet sich dann als Client damit, das Handy bleibt im
// Heim-WLAN (mit Internet) und die App findet den ESP32 per UDP-Broadcast (Port 5001).
// Leer lassen oder Verbindung scheitert (12 s) = wie bisher eigenes WLAN "ESP32-VGA" (ohne Internet am Handy).
static const char*    HOME_SSID = "EasyBox-280186";
static const char*    HOME_PASS = "DEIN_WLAN_PASSWORT";   // <-- HIER das WLAN-Passwort der EasyBox eintragen (genau so, Gross-/Kleinschreibung beachten)

static const char*    AP_SSID = "ESP32-VGA";
static const char*    AP_PASS = "vga12345";
static const uint16_t PORT    = 5000;

#define INVERT_COLORS 1
#define WIFI_HT40 1        // gilt nur fuer das eigene WLAN (Access-Point)
#define WIFI_NO_11B 1      // gilt nur fuer das eigene WLAN (Access-Point)
// v16: Fuer die Verbindung zum Heim-Router bewusst konservativ (20 MHz, 11b/g/n erlaubt) -> viel zuverlaessiger.
#define WIFI_STA_HT40 1      // 1 = 40 MHz (doppelte Bandbreite, wenn der Router 40 MHz im 2,4-GHz-Band erlaubt). Bei Verbindungsproblemen auf 0.
#define WIFI_STA_NO_11B 1    // 1 = 11b aus: Router faellt nicht auf langsame 1-11 Mbit/s zurueck
#define STA_TRIES 3            // Verbindungsversuche
#define STA_TRY_MS 10000       // Wartezeit pro Versuch
// Sync-Polaritaet (FabGL: -HSync -VSync = aktiv LOW). Die Sync-Bits stecken in jedem Sample.
#define SYNC_POSITIVE 0

#define PIN_R  GPIO_NUM_21
#define PIN_G  GPIO_NUM_1
#define PIN_B  GPIO_NUM_3
#define PIN_H  GPIO_NUM_32
#define PIN_V  GPIO_NUM_25

#define BIT_R 0
#define BIT_G 1
#define BIT_B 2
#define BIT_H 3
#define BIT_V 4
#define SYNC_IDLE ((SYNC_POSITIVE) ? 0 : ((1<<BIT_H)|(1<<BIT_V)))

#define OUT_BIT_BASE I2S1O_DATA_OUT0_IDX
#define I2SX I2S1
#define I2SX_MODULE PERIPH_I2S1_MODULE
#define PIX_XOR 2   // I2S-8-Bit: Bytes pro 32-Bit-Wort vertauscht (FabGL: row[X ^ 2])

// ====================== IRAM als zusaetzlicher Heap (optional) ======================
#if USE_IRAM_HEAP
extern "C" { extern uint8_t _iram_text_end; }  // PRUEFEN: Symbolname je nach Core (_iram_end, _iram_bss_end)
#define IRAM_POOL_TOP 0x400A0000UL
static size_t addIramHeap() {
  intptr_t start = (intptr_t)&_iram_text_end;
  intptr_t end   = (intptr_t)IRAM_POOL_TOP;
  if (end <= start + 1024) return 0;
  esp_err_t err = heap_caps_add_region(start, end);
  return (err == ESP_OK) ? (size_t)(end - start) : 0;
}
#else
static size_t addIramHeap() { return 0; }
#endif

// ====================== Globale Daten fuer die ISR (muessen im DRAM liegen) ======================
static uint8_t*  gRows[MAX_ROWS];                 // gepackte Zeilen (ROW_BYTES je Zeile)
static uint8_t*  gLines[LINES];             // DMA-Zeilenringpuffer (W Byte je Zeile)
static uint16_t  gPairLUT[64];              // 2 Pixel-Indizes (3+3 Bit) -> 2 Samples (FabGL packedPaletteIndexPair_to_signals)
static uint8_t   colorLUT[8];               // Farbindex (R|G<<1|B<<2) -> Sample inkl. Sync-Ruhebits
static int        gRowCount = 0;            // wie viele gRows[] belegt sind
static int        gShift = 0;               // 1 bei dbl=2 (Zeilenverdopplung)
static lldesc_t* s_descBase = nullptr;      // Anfang der Deskriptorkette (fuer Zeilenberechnung in der ISR)
static intr_handle_t gIsrHandle = nullptr;
static int gFail = 0;

static void initColorLUT() {
  for (int idx = 0; idx < 8; idx++) {
    int r = idx & 1, g = (idx >> 1) & 1, b = (idx >> 2) & 1;
    uint8_t v = (r ? (1<<BIT_R):0) | (g ? (1<<BIT_G):0) | (b ? (1<<BIT_B):0);
#if INVERT_COLORS
    v ^= (1<<BIT_R)|(1<<BIT_G)|(1<<BIT_B);
#endif
    colorLUT[idx] = v | SYNC_IDLE;
  }
  // wie VGA8Controller::setPaletteItem(): Eintrag (a<<3)|b -> Low-Byte = Sample(a), High-Byte = Sample(b)
  for (int a = 0; a < 8; a++)
    for (int b = 0; b < 8; b++)
      gPairLUT[(a << 3) | b] = (uint16_t)colorLUT[a] | ((uint16_t)colorLUT[b] << 8);
}

#pragma GCC push_options
#pragma GCC optimize ("O2")
// Erweitert eine gepackte Zeile (240 Byte) in 640 Samples. 1:1 aus FabGL VGA8Controller::ISRHandler.
static inline __attribute__((always_inline)) void expandRow(const uint8_t* src, uint16_t* dest) {
  for (int col = 0; col < W; col += 16) {
    uint32_t w1 = *((const uint16_t*)(src    ));
    uint32_t w2 = *((const uint16_t*)(src + 2));
    uint32_t w3 = *((const uint16_t*)(src + 4));
    uint32_t src1 = w1 | (w2 << 16);
    uint32_t src2 = (w2 >> 8) | (w3 << 8);
    uint16_t v1 = gPairLUT[(src1      ) & 0x3f];
    uint16_t v2 = gPairLUT[(src1 >>  6) & 0x3f];
    uint16_t v3 = gPairLUT[(src1 >> 12) & 0x3f];
    uint16_t v4 = gPairLUT[(src1 >> 18) & 0x3f];
    uint16_t v5 = gPairLUT[(src2      ) & 0x3f];
    uint16_t v6 = gPairLUT[(src2 >>  6) & 0x3f];
    uint16_t v7 = gPairLUT[(src2 >> 12) & 0x3f];
    uint16_t v8 = gPairLUT[(src2 >> 18) & 0x3f];
    *(dest + 2) = v1;
    *(dest + 3) = v2;
    *(dest + 0) = v3;
    *(dest + 1) = v4;
    *(dest + 6) = v5;
    *(dest + 7) = v6;
    *(dest + 4) = v7;
    *(dest + 5) = v8;
    dest += 8;
    src  += 6;
  }
}

static void IRAM_ATTR vgaISR(void*) {
  if (I2S1.int_st.out_eof) {
    // Welche Zeile ist gerade fertig uebertragen? Aus der Deskriptoradresse ableiten (2 Deskriptoren pro Zeile).
    // Selbstheilend: auch wenn eine fruehere ISR zu spaet kam, stimmt die Zeile hier wieder.
    lldesc_t* desc = (lldesc_t*) I2S1.out_eof_des_addr;
    const int height = hv;            // 0 waehrend des Umschaltens -> ISR macht nichts
    int y = ((int)(desc - s_descBase) >> 1) >> gShift;
    if (y >= 0 && y < height) {
      int scanLine = y + LINES / 2;
      if (scanLine >= height) scanLine -= height;
      int lineIndex = scanLine & (LINES - 1);
      for (int i = 0; i < LINES / 2; ++i) {
        expandRow(gRows[scanLine], (uint16_t*)gLines[lineIndex]);
        ++lineIndex;
        ++scanLine;
      }
    }
  }
  I2S1.int_clr.val = I2S1.int_st.val;
}
#pragma GCC pop_options

struct IntrArgs { intr_handle_t* h; esp_err_t err; };
static void intrAllocOnCore(void* arg) {
  IntrArgs* a = (IntrArgs*)arg;
#if ISR_HIGH_PRIO
  static const int lv[3] = { ESP_INTR_FLAG_LEVEL3, ESP_INTR_FLAG_LEVEL2, ESP_INTR_FLAG_LEVEL1 };
  for (int i = 0; i < 3; i++) {
    a->err = esp_intr_alloc(ETS_I2S1_INTR_SOURCE, lv[i] | ESP_INTR_FLAG_IRAM, vgaISR, nullptr, a->h);
    if (a->err == ESP_OK) break;
  }
#else
  a->err = esp_intr_alloc(ETS_I2S1_INTR_SOURCE, ESP_INTR_FLAG_LEVEL1 | ESP_INTR_FLAG_IRAM, vgaISR, nullptr, a->h);
#endif
}

// ====================== Eigener VGA-Treiber ======================
class VGADriver {
public:
  bool begin(gpio_num_t rPin, gpio_num_t gPin, gpio_num_t bPin, gpio_num_t hPin, gpio_num_t vPin) {
    // Feste DMA-Puffer in Maximalgroesse (gelten fuer alle Modi)
    _hblankTail    = (uint8_t*)heap_caps_malloc(MAX_TAIL, MALLOC_CAP_DMA);
    _vsyncLowLine  = (uint8_t*)heap_caps_malloc(MAX_HT, MALLOC_CAP_DMA);
    _vsyncHighLine = (uint8_t*)heap_caps_malloc(MAX_HT, MALLOC_CAP_DMA);
    _blankRow      = (uint8_t*)heap_caps_malloc(MAX_W, MALLOC_CAP_DMA);
    for (int i = 0; i < LINES; i++) gLines[i] = (uint8_t*)heap_caps_malloc(MAX_W, MALLOC_CAP_DMA);
    bool ok = _hblankTail && _vsyncLowLine && _vsyncHighLine && _blankRow;
    for (int i = 0; i < LINES; i++) ok = ok && gLines[i];
    if (!ok) { gFail = 1; return false; }
    _desc = (lldesc_t*)heap_caps_malloc((size_t)MAX_DESC * sizeof(lldesc_t), MALLOC_CAP_DMA);
    if (!_desc) { gFail = 2; return false; }

    setupPin(rPin, BIT_R);
    setupPin(gPin, BIT_G);
    setupPin(bPin, BIT_B);
    setupPin(hPin, BIT_H);
    setupPin(vPin, BIT_V);

    return configure(DEFAULT_MODE);
  }

  // Baut Timing, Framebuffer und DMA-Kette fuer Modus m neu auf und startet die Ausgabe.
  // Darf nur vom Empfangs-Task aufgerufen werden (der einzige, der in gRows schreibt).
  bool configure(int m) {
    if (m < 0 || m >= NMODES) return false;
    const VMode& M = MODES[m];

    // 1) laufende Ausgabe anhalten
    hv = 0;                                   // ISR tut ab jetzt nichts mehr
    if (_running) {
      I2SX.int_ena.out_eof = 0;
      I2SX.conf.tx_start = 0;
      I2SX.out_link.stop = 1;
      vTaskDelay(pdMS_TO_TICKS(30));          // laufende ISR/DMA auslaufen lassen
      I2SX.int_clr.val = 0xFFFFFFFF;
    }

    // 2) alte Zeilen freigeben, neue anlegen
    for (int i = 0; i < gRowCount; i++) heap_caps_free(gRows[i]);
    gRowCount = 0;
    W = M.w;
    ROW_BYTES = W / 8 * 3;
    gRowsMax = M.vAct / M.dbl;
    gShift = (M.dbl == 2) ? 1 : 0;

    int n = 0;
    while (n < gRowsMax && (long)heap_caps_get_free_size(MALLOC_CAP_8BIT) > (long)RUNTIME_RESERVE_KB * 1024 + ROW_BYTES + 16) {
      uint8_t* r = (uint8_t*)heap_caps_malloc(ROW_BYTES + 4, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
      if (!r) break;
      memset(r, 0, ROW_BYTES + 4);            // Index 0 = schwarz
      gRows[n++] = r;
    }
    int keep = n & ~(LINES - 1);              // Hoehe muss durch LINES teilbar sein
    while (n > keep) heap_caps_free(gRows[--n]);
    gRowCount = n;
    if (n < H_MIN) { gFail = 3; return false; }

    // 3) Puffer und Deskriptoren fuer den neuen Modus
    fillHBlankTail(_hblankTail, M);
    fillFullLine(_vsyncLowLine,  M, false);
    fillFullLine(_vsyncHighLine, M, true);
    memset(_blankRow, bitsFor(0,0,0), MAX_W);
    for (int i = 0; i < LINES; i++) memset(gLines[i], bitsFor(0,0,0), MAX_W);
    buildDescriptors(M, n);
    for (int i = 0; i < LINES && i < n; i++) expandRow(gRows[i], (uint16_t*)gLines[i]);

    // 4) Ausgabe starten (hv VOR dem Freigeben des Interrupts setzen)
    hv = n;
    gMode = m;
    startI2S(M.clk);
    if (!_running) {
      IntrArgs ia = { &gIsrHandle, ESP_OK };
      esp_ipc_call_blocking(1, intrAllocOnCore, &ia);   // ISR auf Core 1 (WLAN laeuft auf Core 0)
      _running = true;
    }
    I2SX.int_clr.val = 0xFFFFFFFF;
    I2SX.int_ena.out_eof = 1;
    return true;
  }

  uint8_t* row(int y) {
    if (y < 0 || y >= hv) return nullptr;
    return gRows[y];
  }

private:
  static void setupPin(gpio_num_t gpio, int bit) {
    PIN_FUNC_SELECT(GPIO_PIN_MUX_REG[gpio], PIN_FUNC_GPIO);
    gpio_set_direction(gpio, GPIO_MODE_OUTPUT);
    gpio_set_drive_capability(gpio, GPIO_DRIVE_CAP_3);
    gpio_matrix_out(gpio, OUT_BIT_BASE + bit, false, false);
  }
  static inline void put(uint8_t* buf, int i, uint8_t v) { buf[i ^ PIX_XOR] = v; }

  lldesc_t* _desc = nullptr;
  int _descCount = 0;
  bool _running = false;
  uint8_t* _hblankTail = nullptr;
  uint8_t* _vsyncLowLine = nullptr;
  uint8_t* _vsyncHighLine = nullptr;
  uint8_t* _blankRow = nullptr;

  static uint8_t bitsFor(int r, int g, int b) {
    uint8_t v = (r ? (1<<BIT_R):0) | (g ? (1<<BIT_G):0) | (b ? (1<<BIT_B):0);
#if INVERT_COLORS
    v ^= (1<<BIT_R)|(1<<BIT_G)|(1<<BIT_B);
#endif
    return v | SYNC_IDLE;
  }
  static uint8_t withSync(uint8_t base, bool h, bool v) {
    if (h) base = SYNC_POSITIVE ? (base | (1<<BIT_H)) : (base & ~(1<<BIT_H));
    if (v) base = SYNC_POSITIVE ? (base | (1<<BIT_V)) : (base & ~(1<<BIT_V));
    return base;
  }

  void fillHBlankTail(uint8_t* buf, const VMode& M) {
    int i = 0;
    const uint8_t blk = bitsFor(0,0,0);
    for (int k = 0; k < M.hFP; k++)   put(buf, i++, blk);
    for (int k = 0; k < M.hSync; k++) put(buf, i++, withSync(blk, true, false));
    for (int k = 0; k < M.hBP; k++)   put(buf, i++, blk);
  }
  void fillFullLine(uint8_t* buf, const VMode& M, bool vsyncActive) {
    uint8_t base = withSync(bitsFor(0,0,0), false, vsyncActive);
    int i = 0;
    for (int k = 0; k < M.w; k++)     put(buf, i++, base);
    for (int k = 0; k < M.hFP; k++)   put(buf, i++, base);
    for (int k = 0; k < M.hSync; k++) put(buf, i++, withSync(base, true, false));
    for (int k = 0; k < M.hBP; k++)   put(buf, i++, base);
  }

  static void setDesc(lldesc_t* d, const uint8_t* buf, int len, lldesc_t* next) {
    d->size = len;
    d->length = len;
    d->owner = 1;
    d->sosf = 0;
    d->eof = 0;
    d->offset = 0;
    d->buf = (uint8_t*)buf;
    d->qe.stqe_next = next;
  }

  void buildDescriptors(const VMode& M, int rows) {
    const int tail = M.hFP + M.hSync + M.hBP;
    const int total = M.w + tail;
    s_descBase = &_desc[0];
    int idx = 0;
    for (int p = 0; p < M.vAct; p++) {                 // physische Zeilen
      int y = p / M.dbl;                               // zugehoerige Bildzeile
      const uint8_t* pix = (y < rows) ? gLines[y % LINES] : _blankRow;
      setDesc(&_desc[idx], pix, M.w, &_desc[idx+1]);
      // EOF alle LINES/2 Bildzeilen (an der ersten physischen Zeile) -> ISR
      if (y < rows && (p % M.dbl) == 0 && (y % (LINES / 2)) == 0) _desc[idx].eof = 1;
      idx++;
      setDesc(&_desc[idx], _hblankTail, tail, &_desc[idx+1]); idx++;
    }
    for (int k = 0; k < M.vFP; k++)   { setDesc(&_desc[idx], _vsyncLowLine,  total, &_desc[idx+1]); idx++; }
    for (int k = 0; k < M.vSync; k++) { setDesc(&_desc[idx], _vsyncHighLine, total, &_desc[idx+1]); idx++; }
    for (int k = 0; k < M.vBP; k++)   { setDesc(&_desc[idx], _vsyncLowLine,  total, &_desc[idx+1]); idx++; }
    _desc[idx-1].qe.stqe_next = &_desc[0];
    _descCount = idx;
  }

  // APLL-Parameter: 1:1 aus FabGL (APLLCalcParams, ohne a/b-Koeffizienten). apll = 2 x Pixeltakt.
  static void apllCalc(double freq, uint8_t* o_div_out, uint8_t* sdm0_out, uint8_t* sdm1_out, uint8_t* sdm2_out) {
    const double FXTAL = 40000000.0;
    double apll_freq = freq * 2, best = 1e18;
    for (int o_div = 0; o_div <= 31; ++o_div) {
      int idiv = 2 * o_div + 4;
      for (int sdm2 = 4; sdm2 <= 8; ++sdm2) {
        int minSDM1 = (sdm2 == 4 ? 192 : 0), maxSDM1 = (sdm2 == 8 ? 128 : 255);
        int sdm1 = (int)((apll_freq * idiv - FXTAL * 4.0 - FXTAL * sdm2) * 256.0 / FXTAL);
        if (sdm1 < minSDM1) sdm1 = minSDM1;
        if (sdm1 > maxSDM1) sdm1 = maxSDM1;
        int sdm0 = (int)((apll_freq * idiv - FXTAL * 4.0 - FXTAL * sdm2 - FXTAL * sdm1 / 256.0) * 65536.0 / FXTAL);
        sdm0 = (sdm2 == 8 && sdm1 == 128) ? 0 : (sdm0 > 255 ? 255 : sdm0);
        if (sdm0 < 0) sdm0 = 0;
        double dividend = FXTAL * (4.0 + sdm2 + sdm1 / 256.0 + sdm0 / 65536.0);
        if (dividend >= 350000000.0 && dividend <= 500000000.0) {
          double err = fabs(apll_freq - dividend / idiv);
          if (err < best) { best = err; *o_div_out = o_div; *sdm0_out = sdm0; *sdm1_out = sdm1; *sdm2_out = sdm2; }
        }
      }
    }
  }

  void startI2S(uint32_t pixelClock) {
    periph_module_enable(I2SX_MODULE);

    // ---- ab hier Reihenfolge und Werte 1:1 wie FabGL GPIOStream::play() ----
    I2SX.conf.tx_reset = 1;  I2SX.conf.tx_reset = 0;
    I2SX.lc_conf.out_rst = 1; I2SX.lc_conf.out_rst = 0;
    I2SX.conf.tx_fifo_reset = 1; I2SX.conf.tx_fifo_reset = 0;

    I2SX.conf2.val = 0;
    I2SX.conf2.lcd_en = 1;
    I2SX.conf2.lcd_tx_wrx2_en = 1;
    I2SX.conf2.lcd_tx_sdx2_en = 0;

    I2SX.sample_rate_conf.val = 0;
    I2SX.sample_rate_conf.tx_bits_mod = 8;

    // setupClock()
    uint8_t o_div = 0, sdm0 = 0, sdm1 = 0, sdm2 = 0;
    apllCalc((double)pixelClock, &o_div, &sdm0, &sdm1, &sdm2);
    I2SX.clkm_conf.val = 0;
    I2SX.clkm_conf.clkm_div_b = 0;
    I2SX.clkm_conf.clkm_div_a = 1;
    I2SX.clkm_conf.clkm_div_num = 2;
    I2SX.sample_rate_conf.tx_bck_div_num = 1;
    rtc_clk_apll_enable(true, sdm0, sdm1, sdm2, o_div);
    I2SX.clkm_conf.clka_en = 1;

    I2SX.fifo_conf.val = 0;
    I2SX.fifo_conf.tx_fifo_mod_force_en = 1;
    I2SX.fifo_conf.tx_fifo_mod = 1;
    I2SX.fifo_conf.tx_data_num = 32;
    I2SX.fifo_conf.dscr_en = 1;

    I2SX.conf1.val = 0;
    I2SX.conf1.tx_stop_en = 0;
    I2SX.conf1.tx_pcm_bypass = 1;

    I2SX.conf_chan.val = 0;
    I2SX.conf_chan.tx_chan_mod = 1;

    I2SX.conf.tx_right_first = 1;     // FEHLTE in v5/v6

    I2SX.timing.val = 0;

    I2SX.lc_conf.ahbm_rst = 1; I2SX.lc_conf.ahbm_fifo_rst = 1;
    I2SX.lc_conf.ahbm_rst = 0; I2SX.lc_conf.ahbm_fifo_rst = 0;

    I2SX.lc_conf.val = I2S_OUT_DATA_BURST_EN | I2S_OUTDSCR_BURST_EN;
    I2SX.out_link.stop = 0;           // nach einem Umschalten: Stop-Bit wieder loeschen
    I2SX.out_link.addr = (uint32_t)&_desc[0];
    I2SX.out_link.start = 1;
    I2SX.conf.tx_start = 1;
  }
};

static VGADriver VGA;

WiFiServer server(PORT, 1);
WiFiClient client;
static int sock = -1;
static uint8_t dump[MAX_W / 8 * 3];
static uint8_t rbuf[2400];   // 8 Zeilen (8 x 300 bei 800 Breite); kleiner als v10 (4096), damit der RAM fuer LINES=8 reicht

// ====================== Statusanzeige: IP-Adresse auf dem VGA-Bildschirm ======================
// Serial ist belegt (GPIO1/3 = Farbpins), deshalb zeigt der ESP32 seine IP direkt auf dem Bildschirm:
// beim Start und wenn die App die Verbindung beendet. Sobald die App sendet, wird das Bild ueberschrieben.
// Vollstaendiger 5x7-Font (ASCII 32..126, spaltenweise, Bit0 = oberste Zeile). Unbekannte Zeichen -> '?'.
static const uint8_t FONT5x7[95][5] = {
 {0x00,0x00,0x00,0x00,0x00},{0x00,0x00,0x5F,0x00,0x00},{0x00,0x07,0x00,0x07,0x00},{0x14,0x7F,0x14,0x7F,0x14},
 {0x24,0x2A,0x7F,0x2A,0x12},{0x23,0x13,0x08,0x64,0x62},{0x36,0x49,0x56,0x20,0x50},{0x00,0x05,0x03,0x00,0x00},
 {0x00,0x1C,0x22,0x41,0x00},{0x00,0x41,0x22,0x1C,0x00},{0x2A,0x1C,0x7F,0x1C,0x2A},{0x08,0x08,0x3E,0x08,0x08},
 {0x00,0x50,0x30,0x00,0x00},{0x08,0x08,0x08,0x08,0x08},{0x00,0x60,0x60,0x00,0x00},{0x20,0x10,0x08,0x04,0x02},
 {0x3E,0x51,0x49,0x45,0x3E},{0x00,0x42,0x7F,0x40,0x00},{0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
 {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},{0x3C,0x4A,0x49,0x49,0x30},{0x01,0x71,0x09,0x05,0x03},
 {0x36,0x49,0x49,0x49,0x36},{0x06,0x49,0x49,0x29,0x1E},{0x00,0x36,0x36,0x00,0x00},{0x00,0x56,0x36,0x00,0x00},
 {0x08,0x14,0x22,0x41,0x00},{0x14,0x14,0x14,0x14,0x14},{0x00,0x41,0x22,0x14,0x08},{0x02,0x01,0x51,0x09,0x06},
 {0x32,0x49,0x79,0x41,0x3E},{0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},{0x3E,0x41,0x41,0x41,0x22},
 {0x7F,0x41,0x41,0x22,0x1C},{0x7F,0x49,0x49,0x49,0x41},{0x7F,0x09,0x09,0x09,0x01},{0x3E,0x41,0x49,0x49,0x7A},
 {0x7F,0x08,0x08,0x08,0x7F},{0x00,0x41,0x7F,0x41,0x00},{0x20,0x40,0x41,0x3F,0x01},{0x7F,0x08,0x14,0x22,0x41},
 {0x7F,0x40,0x40,0x40,0x40},{0x7F,0x02,0x0C,0x02,0x7F},{0x7F,0x04,0x08,0x10,0x7F},{0x3E,0x41,0x41,0x41,0x3E},
 {0x7F,0x09,0x09,0x09,0x06},{0x3E,0x41,0x51,0x21,0x5E},{0x7F,0x09,0x19,0x29,0x46},{0x46,0x49,0x49,0x49,0x31},
 {0x01,0x01,0x7F,0x01,0x01},{0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},{0x3F,0x40,0x38,0x40,0x3F},
 {0x63,0x14,0x08,0x14,0x63},{0x07,0x08,0x70,0x08,0x07},{0x61,0x51,0x49,0x45,0x43},{0x00,0x7F,0x41,0x41,0x00},
 {0x02,0x04,0x08,0x10,0x20},{0x00,0x41,0x41,0x7F,0x00},{0x04,0x02,0x01,0x02,0x04},{0x40,0x40,0x40,0x40,0x40},
 {0x00,0x01,0x02,0x04,0x00},{0x20,0x54,0x54,0x54,0x78},{0x7F,0x48,0x44,0x44,0x38},{0x38,0x44,0x44,0x44,0x20},
 {0x38,0x44,0x44,0x48,0x7F},{0x38,0x54,0x54,0x54,0x18},{0x08,0x7E,0x09,0x01,0x02},{0x0C,0x52,0x52,0x52,0x3E},
 {0x7F,0x08,0x04,0x04,0x78},{0x00,0x44,0x7D,0x40,0x00},{0x20,0x40,0x44,0x3D,0x00},{0x7F,0x10,0x28,0x44,0x00},
 {0x00,0x41,0x7F,0x40,0x00},{0x7C,0x04,0x18,0x04,0x78},{0x7C,0x08,0x04,0x04,0x78},{0x38,0x44,0x44,0x44,0x38},
 {0x7C,0x14,0x14,0x14,0x08},{0x08,0x14,0x14,0x18,0x7C},{0x7C,0x08,0x04,0x04,0x08},{0x48,0x54,0x54,0x54,0x20},
 {0x04,0x3F,0x44,0x40,0x20},{0x3C,0x40,0x40,0x20,0x7C},{0x1C,0x20,0x40,0x20,0x1C},{0x3C,0x40,0x30,0x40,0x3C},
 {0x44,0x28,0x10,0x28,0x44},{0x0C,0x50,0x50,0x50,0x3C},{0x44,0x64,0x54,0x4C,0x44},{0x00,0x08,0x36,0x41,0x00},
 {0x00,0x00,0x7F,0x00,0x00},{0x00,0x41,0x36,0x08,0x00},{0x10,0x08,0x08,0x10,0x08}
};
static String gIp = "-";
static String gInfo[4];          // Statuszeilen unter der IP (WLAN-Name, Ergebnis, Fehlergrund ...)

// Pixel in den gepackten Framebuffer schreiben (8 Pixel in 3 Byte, Pixel k an Bitposition 21-3k)
static void putPix(int x, int y, int idx) {
  if (x < 0 || x >= W || y < 0 || y >= hv) return;
  uint8_t* p = gRows[y] + (x >> 3) * 3;
  int sh = 21 - 3 * (x & 7);
  uint32_t v = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
  v = (v & ~(7u << sh)) | ((uint32_t)idx << sh);
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16;
}

static void drawText(int x, int y, int sc, const char* t, int idx) {
  for (; *t; t++, x += 6 * sc) {
    unsigned char ch = (unsigned char)*t;
    if (ch < 32 || ch > 126) ch = '?';
    const uint8_t* g = FONT5x7[ch - 32];
    for (int c = 0; c < 5; c++)
      for (int r = 0; r < 7; r++)
        if (g[c] & (1 << r))
          for (int dy = 0; dy < sc; dy++)
            for (int dx = 0; dx < sc; dx++) putPix(x + c * sc + dx, y + r * sc + dy, idx);
  }
}

static void showInfo() {
  int h = hv;
  if (h <= 0) return;
  for (int y = 0; y < h; y++) memset(gRows[y], 0, ROW_BYTES);
  int sc = W / 160; if (sc < 1) sc = 1;
  String ip = "IP: " + gIp;
  drawText(2 * sc, 2 * sc, sc, "ESP32-VGA", 7);
  drawText(2 * sc, 12 * sc, sc, ip.c_str(), 7);
  for (int i = 0; i < 4; i++)
    if (gInfo[i].length()) drawText(2 * sc, (22 + 10 * i) * sc, sc, gInfo[i].c_str(), 7);
}

static void dropClient() {
  client.stop();
  sock = -1;
  showInfo();
}

static bool readExact(uint8_t* dst, size_t n) {
  size_t got = 0;
  while (got < n) {
    int r = recv(sock, dst + got, n - got, 0);
    if (r <= 0) return false;
    got += r;
  }
  return true;
}

static void sendHandshake() {
  int h = hv;
  uint8_t hs[6] = { (uint8_t)(W >> 8), (uint8_t)(W & 255), (uint8_t)(h >> 8), (uint8_t)(h & 255),
                    (uint8_t)gMode, (uint8_t)NMODES };
  send(sock, hs, sizeof(hs), 0);
}

static void rxTask(void*);

static WiFiUDP udp;

static void wifiTune(wifi_interface_t ifc) {
#if WIFI_NO_11B
  esp_wifi_set_protocol(ifc, WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#else
  esp_wifi_set_protocol(ifc, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#endif
#if WIFI_HT40
  esp_wifi_set_bandwidth(ifc, WIFI_BW_HT40);
#else
  esp_wifi_set_bandwidth(ifc, WIFI_BW_HT20);
#endif
}

// Verbindung zum Heim-Router: alle Protokolle (b/g/n) erlaubt, 20 MHz -> maximale Kompatibilitaet
static void wifiTuneSta() {
#if WIFI_STA_NO_11B
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#else
  esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
#endif
#if WIFI_STA_HT40
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT40);
#else
  esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
#endif
}

static volatile uint8_t gReason = 0;   // letzter Trennungsgrund (esp_wifi reason code)
static void onWifiEvent(WiFiEvent_t ev, WiFiEventInfo_t info) {
  if (ev == ARDUINO_EVENT_WIFI_STA_DISCONNECTED) gReason = info.wifi_sta_disconnected.reason;
}

static String reasonText(int r) {
  switch (r) {
    case 0:   return "keine Antwort";
    case 2:   return "Auth abgelaufen";
    case 15:
    case 204: return "Passwort falsch?";
    case 202: return "Anmeldung abgelehnt";
    case 201: return "Router nicht gefunden";
    case 205: return "Verbindung fehlgeschl.";
    default:  return "Fehler Code " + String(r);
  }
}

void setup() {
#if defined(CONFIG_BT_ENABLED)
  esp_bt_mem_release(ESP_BT_MODE_BTDM);
#endif
  addIramHeap();
  initColorLUT();

  WiFi.persistent(false);                        // nichts im Flash speichern (alte Daten stoeren sonst)
  WiFi.onEvent(onWifiEvent);

  bool staOk = false;
  if (HOME_SSID[0]) {
    WiFi.mode(WIFI_STA);
    wifiTuneSta();
    WiFi.setHostname("esp32-vga");
    WiFi.setAutoReconnect(true);
    gInfo[0] = String("WLAN: ") + HOME_SSID;

    // 1) Suche: Ist der Router ueberhaupt sichtbar (2,4 GHz)?
    bool seen = false; int nNet = WiFi.scanNetworks(false, true);
    for (int i = 0; i < nNet; i++) {
      if (WiFi.SSID(i) == HOME_SSID) {
        seen = true;
        gInfo[1] = "Gefunden K" + String(WiFi.channel(i)) + " " + String(WiFi.RSSI(i)) + "dBm";
        break;
      }
    }
    if (!seen) gInfo[1] = "SSID NICHT GEFUNDEN (" + String(nNet < 0 ? 0 : nNet) + " Netze)";
    WiFi.scanDelete();

    // 2) Verbindungsversuche
    for (int t = 0; t < STA_TRIES && !staOk; t++) {
      gReason = 0;
      WiFi.disconnect(false, false);
      delay(200);
      WiFi.begin(HOME_SSID, HOME_PASS);
      uint32_t t0 = millis();
      while (WiFi.status() != WL_CONNECTED && millis() - t0 < STA_TRY_MS) delay(100);
      staOk = (WiFi.status() == WL_CONNECTED);
    }
    if (staOk) gInfo[2] = "Verbunden! RSSI " + String(WiFi.RSSI()) + "dBm";
    else       gInfo[2] = "FEHLER: " + reasonText(gReason);
  }
  if (!staOk) {                                  // Fallback: eigenes WLAN wie bisher
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 1);
    wifiTune(WIFI_IF_AP);
    gInfo[3] = String("Eigenes WLAN: ") + AP_SSID;
  }
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  gIp = staOk ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  server.begin();
  server.setNoDelay(true);
  udp.begin(5001);                               // Suche durch die App (Broadcast)

  if (!VGA.begin(PIN_R, PIN_G, PIN_B, PIN_H, PIN_V)) {
    for (;;) delay(1000);   // Speicher reicht nicht: Bild bleibt schwarz
  }
  showInfo();               // IP-Adresse auf dem Bildschirm anzeigen

  // Empfang auf Core 0 (WLAN/lwIP laufen dort), die VGA-ISR laeuft auf Core 1
  xTaskCreatePinnedToCore(rxTask, "rx", RX_STACK, NULL, 1, NULL, 0);
}

static void rxLoop() {
  bool connected = (sock >= 0);
  if (!connected) {
    // App sucht den ESP32 im Netz: "VGA?" per Broadcast -> mit "ESP32VGA" antworten (Absender-IP = Adresse des ESP32)
    int pn = udp.parsePacket();
    if (pn > 0) {
      char b[8] = {0};
      udp.read((uint8_t*)b, sizeof(b) - 1);
      udp.flush();
      if (b[0] == 'V' && b[1] == 'G' && b[2] == 'A') {
        udp.beginPacket(udp.remoteIP(), udp.remotePort());
        udp.write((const uint8_t*)"ESP32VGA", 8);
        udp.endPacket();
      }
    }
    client = server.available();
    if (client) {
      client.setNoDelay(true);
      sock = client.fd();
      struct timeval tv;
      tv.tv_sec = 5;
      tv.tv_usec = 0;
      setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
      sendHandshake();
    }
    delay(10);
    return;
  }

  uint8_t hdr[4];
  if (!readExact(hdr, 2)) { dropClient(); return; }
  int runs = (hdr[0] << 8) | hdr[1];

  if (runs == 0xFFFF) {                       // Umschalt-Befehl der App: 0xFF 0xFF [u8 Modus]
    uint8_t m;
    if (!readExact(&m, 1)) { dropClient(); return; }
    if (m < NMODES && m != gMode) {
      int old = gMode;
      if (!VGA.configure(m)) VGA.configure(old);       // Speicher reicht nicht -> alten Modus wiederherstellen
    }
    sendHandshake();                                    // App liest daraus die neue Groesse
    return;
  }

  for (int r = 0; r < runs; r++) {
    if (!readExact(hdr, 4)) { dropClient(); return; }
    int y0  = (hdr[0] << 8) | hdr[1];
    int cnt = (hdr[2] << 8) | hdr[3];
    if (cnt == 0 || y0 + cnt > gRowsMax) { dropClient(); return; }
    // Ein recv() holt bis zu 1,9 KB (8 Zeilen) auf einmal; danach werden die Bytes auf die Zeilen verteilt.
    // Vorher: 1 recv() pro 300-Byte-Zeile = ~13x mehr Systemaufrufe und lwIP-Locks pro Frame.
    int y = y0, off = 0;
    long left = (long)cnt * ROW_BYTES;
    while (left > 0) {
      int want = left < (long)sizeof(rbuf) ? (int)left : (int)sizeof(rbuf);
      int n = recv(sock, rbuf, want, 0);
      if (n <= 0) { dropClient(); return; }
      left -= n;
      const uint8_t* q = rbuf;
      while (n > 0) {
        int take = ROW_BYTES - off;
        if (take > n) take = n;
        uint8_t* dst = (y < hv) ? gRows[y] : dump;
        memcpy(dst + off, q, take);
        q += take; n -= take; off += take;
        if (off == ROW_BYTES) { off = 0; y++; }
      }
    }
  }
}

static void rxTask(void*) {
  for (;;) rxLoop();
}

void loop() {
  vTaskDelete(NULL);
}
