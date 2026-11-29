/*
 * ESP32 (ohne PSRAM) -> VGA Bildschirm-Empfaenger, 8 Farben, 5 Pins -- 640x480 (volles 640x480@60Hz-Timing)
 * v18 = KOMPRESSION der WLAN-Daten (braucht MirrorService.kt v18, sonst laeuft alles unkomprimiert wie bisher)
 *   - Handshake-Byte "Modusanzahl": Bit 7 = ESP32 kann dekomprimieren. App schaltet ein mit 0xFF 0xFE [Flags].
 *   - Lauf-Header: [u16 y][u16 cnt | 0x8000 = komprimiert][u16 clen] + clen Byte Tokenstrom (statt cnt*ROWB roh).
 *   - Tokens ([typ:2 | len-1:6], low6 == 63 -> u16 len folgt): 0 SKIP (Framebuffer bleibt = vorheriges Bild),
 *     1 LIT (roh), 2 REP3 (3 Byte x len, Flaechen), 3 UP (aus der Zeile darueber).
 *   - Der Dekoder schreibt direkt in die Framebuffer-Zeilen, nutzt rbuf als Lesepuffer (kein Extra-RAM)
 *     und liest nie mehr als clen Byte vom Socket.
 * v17 = BOOT-TASTE-MENUE + BOOTSCREEN
 *   - Boot-Taste (GPIO0): Druecken oeffnet ein Menue (Overlay, wird in der ISR ueber das laufende Bild gelegt,
 *     kostet kaum RAM und das Bild darunter laeuft weiter). Kurz druecken = naechster Eintrag, lang halten = auswaehlen.
 *       0 BILD HALTEN+TRENNEN : letztes Bild bleibt stehen, die App wird getrennt (kein IP-Bildschirm)
 *       1 VOLLE BREITE AN/AUS : Bild horizontal auf die volle Monitorbreite strecken (nur Modus 512x416 hat Seitenraender:
 *                               512 -> 640 Samples, 5:4). Einstellung wird im NVS gespeichert.
 *       2 ZURUECK             : Menue schliessen (schliesst sich auch nach 10 s ohne Eingabe)
 *   - Bootscreen: 512x252, 64 Farben (gedithert), als Base64 im Flash (BOOT_ROWS), wird beim Start 2,8 s gezeigt.
 *     Andere Modi: nearest-neighbor-skaliert auf die Breite.
 * v8: Version OHNE FabGL, aber mit dem FabGL-Prinzip "gepackter Framebuffer + ISR":
 *   - Framebuffer = 3 Bit/Pixel gepackt (240 Byte/Zeile) -- exakt das Leitungsformat der App,
 *     der Empfang schreibt die Zeilen 1:1 hinein (kein Entpacken mehr beim Empfang).
 *   - Nur 4 kleine DMA-Zeilenpuffer (je 800 Byte). Eine ISR (wie FabGL VGA8Controller) erweitert
 *     alle 2 Zeilen die naechsten 2 gepackten Zeilen in 1 Byte/Pixel.
 *   => 2,7x mehr Zeilen (hv) bei gleichem RAM als v7 mit 1 Byte/Pixel.
 *
 * v16b: neuer Modus 2 = 512x416 (64 Farben); Modi jetzt 0:320x240 1:400x300 2:512x416 3:640x400 4:640x480 5:800x600, Standard = 2.\n *       Ist der RAM zu knapp, wird hv kleiner (Vielfaches von 8); die App liest hv im Handshake.
 * v16 = 64 FARBEN (2 Bit je Kanal R/G/B, 6 Bit/Pixel) mit 8 Pins: R1 R0 G1 G0 B1 B0 + HSYNC + VSYNC.
 *       Framebuffer/Leitungsformat: 4 Pixel in 3 Byte (6 Bit/Pixel), Zeile = W/4*3 Byte (320:240, 400:300, 640:480, 800:600).
 *       Pixelwert = R | (G<<2) | (B<<4), jeweils 0..3. Pixel k (0..3) einer 3-Byte-Gruppe liegt an Bit 6k..6k+5 von
 *       (b0 | b1<<8 | b2<<16). Mehr Bit/Pixel = mehr RAM je Zeile -> hv ist in hohen Modi kleiner (App liest hv im Handshake).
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
 * [u16 runs], runs x ([u16 startZeile][u16 anzahlZeilen][anzahlZeilen * (W/4*3) Byte]).
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Preferences.h>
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
  { 25175000, 512,  80,  96, 112, 416, 42, 2, 65, 1 },  // 2: 512x416  (800 x 525, schwarzer Rand rundum, mittig)
  { 25175000, 640, 16,  96, 48, 400, 50, 2, 73, 1 },   // 3: 640x400  (800 x 525)
  { 25175000, 640, 16,  96, 48, 480, 10, 2, 33, 1 },   // 4: 640x480  (800 x 525)
  { 40000000, 800, 40, 128, 88, 600,  1, 4, 23, 1 },   // 5: 800x600  (1056 x 628)
};
#define NMODES (int)(sizeof(MODES) / sizeof(MODES[0]))
#define DEFAULT_MODE 2

// Maximalwerte (feste DMA-Puffer werden einmal in dieser Groesse angelegt)
#define MAX_W    800
#define MAX_ROWS 600
#define MAX_HT   1056                          // groesste Zeilenlaenge in Takten
#define MAX_TAIL 320                           // groesste FP+Sync+BP
#define MAX_DESC (2 * 600 + 28)                // groesste Deskriptorzahl (400x300 und 800x600)

static int W = 640;                            // aktuelle Breite (wird pro Modus gesetzt)
static int ROW_BYTES = 640 / 4 * 3;            // 480: 4 Pixel in 3 Byte (6 Bit/Pixel, = Leitungsformat)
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
static const char*    HOME_SSID = "";
static const char*    HOME_PASS = "";

static const char*    AP_SSID = "ESP32-VGA";
static const char*    AP_PASS = "vga12345";
static const uint16_t PORT    = 5000;

#define INVERT_COLORS 0
#define TEST_PATTERN 0   // 0 = aus, 1 = Farbstreifen + 64er-Raster, 2 = Pin-Test (8 Balken). Beim Start, vor dem Verbinden der App.
#define WIFI_HT40 1
#define WIFI_NO_11B 1
// Sync-Polaritaet (FabGL: -HSync -VSync = aktiv LOW). Die Sync-Bits stecken in jedem Sample.
#define SYNC_POSITIVE 0

#define PIN_R  GPIO_NUM_3     // Rot-MSB   (470 Ohm)
#define PIN_G  GPIO_NUM_1     // Gruen-MSB (470 Ohm) (TX)
#define PIN_B  GPIO_NUM_21    // Blau-MSB  (470 Ohm)
#define PIN_H  GPIO_NUM_32
#define PIN_V  GPIO_NUM_25
#define PIN_R0 GPIO_NUM_4     // Rot-LSB   (1 kOhm)
#define PIN_G0 GPIO_NUM_27    // Gruen-LSB (1 kOhm)
#define PIN_B0 GPIO_NUM_22    // Blau-LSB  (1 kOhm)

// Ausgabebits des I2S-Bytes (wie FabGL VGA64): Sync in Bit 6/7
#define BIT_R0 0
#define BIT_R  1
#define BIT_G0 2
#define BIT_G  3
#define BIT_B0 4
#define BIT_B  5
#define BIT_H  6
#define BIT_V  7
#define COLOR_MASK 0x3F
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
static uint8_t   colorLUT[64];              // Farbindex (R|G<<2|B<<4, je 0..3) -> Sample inkl. Sync-Ruhebits
static int        gRowCount = 0;            // wie viele gRows[] belegt sind
static int        gShift = 0;               // 1 bei dbl=2 (Zeilenverdopplung)
static lldesc_t* s_descBase = nullptr;      // Anfang der Deskriptorkette (fuer Zeilenberechnung in der ISR)
static intr_handle_t gIsrHandle = nullptr;
static int gFail = 0;

// ---- v17: Volle-Breite-Streckung, Menue-Overlay (alles im DRAM, wird von der ISR gelesen) ----
static volatile bool gIsrOff = false;       // 1 = ISR pausiert (Neuaufbau der DMA-Kette), Framebuffer bleibt erhalten
static bool gFullWidth = false;             // Einstellung (im NVS gespeichert)
static bool gStretch = false;               // aktuell aktiv (nur Modus 2): 512 Bildpixel -> 640 Samples
static int  gOutW = 512;                    // Breite der Ausgabezeile in Samples
static uint32_t gNib[16];                   // 4 Pixel Maske -> 32-Bit-Wort (Byte-Reihenfolge wie expandRow)
static volatile bool gMenuOn = false;
static uint8_t* gMenuMask = nullptr;        // 1 Bit/Pixel, Zeilen a gMenuStride Byte
static int gMenuX = 0, gMenuY = 0, gMenuW = 0, gMenuH = 0, gMenuStride = 0, gMenuSc = 2, gSel = 0;
#define MENU_MAXROWS 160
static uint8_t gRowBg[MENU_MAXROWS], gRowFg[MENU_MAXROWS];   // Sample (inkl. Sync-Bits) je Menuezeile
static volatile bool gHold = false;         // Bild halten: kein IP-Bildschirm beim Trennen
static volatile bool gHoldReq = false;      // Anforderung an den Empfangs-Task (am Frame-Ende trennen)

// Effektives Timing: Modus 2 mit "volle Breite" = 640 Samples sichtbar (hFP 16, BP 48) statt 512 mit Rand.
static VMode effMode(int m) {
  VMode M = MODES[m];
  gStretch = false;
  if (gFullWidth && m == 2) { M.w = 640; M.hFP = 16; M.hSync = 96; M.hBP = 48; gStretch = true; }
  gOutW = M.w;
  return M;
}

static uint8_t colorSample(int idx) {
  int r = idx & 3, g = (idx >> 2) & 3, b = (idx >> 4) & 3;
  uint8_t v = ((r & 1) ? (1<<BIT_R0):0) | ((r & 2) ? (1<<BIT_R):0) |
              ((g & 1) ? (1<<BIT_G0):0) | ((g & 2) ? (1<<BIT_G):0) |
              ((b & 1) ? (1<<BIT_B0):0) | ((b & 2) ? (1<<BIT_B):0);
#if INVERT_COLORS
  v ^= COLOR_MASK;
#endif
  return v | SYNC_IDLE;
}

static void initColorLUT() {
  for (int idx = 0; idx < 64; idx++) colorLUT[idx] = colorSample(idx);
}

#pragma GCC push_options
#pragma GCC optimize ("O2")
// Erweitert eine gepackte Zeile (W/4*3 Byte, 4 Pixel je 3 Byte, 6 Bit/Pixel) in W Samples (1 Byte/Sample).
// Sample x liegt im DMA-Puffer an Byte x^2 (I2S-8-Bit vertauscht Bytes im 32-Bit-Wort).
static inline __attribute__((always_inline)) void expandRow(const uint8_t* src, uint16_t* dest16) {
  uint32_t* dest = (uint32_t*)dest16;
  const uint8_t* L = colorLUT;
  for (int col = 0; col < W; col += 8) {
    uint32_t w1 = *((const uint16_t*)(src    ));
    uint32_t w2 = *((const uint16_t*)(src + 2));
    uint32_t w3 = *((const uint16_t*)(src + 4));
    uint32_t a = w1 | (w2 << 16);               // Byte 0..3
    uint32_t c = (a >> 24) | (w3 << 8);         // Byte 3..5
    dest[0] = (uint32_t)L[(a >> 12) & 63] | ((uint32_t)L[(a >> 18) & 63] << 8) |
              ((uint32_t)L[a & 63] << 16) | ((uint32_t)L[(a >> 6) & 63] << 24);
    dest[1] = (uint32_t)L[(c >> 12) & 63] | ((uint32_t)L[(c >> 18) & 63] << 8) |
              ((uint32_t)L[c & 63] << 16) | ((uint32_t)L[(c >> 6) & 63] << 24);
    dest += 2;
    src  += 6;
  }
}

// v17: wie expandRow, aber 16 Bildpixel -> 20 Samples (jedes 4. Pixel doppelt = 5:4 = 512 -> 640). W muss durch 16 teilbar sein.
static inline __attribute__((always_inline)) void expandRowStretch(const uint8_t* src, uint16_t* dest16) {
  uint32_t* d = (uint32_t*)dest16;
  const uint32_t* s = (const uint32_t*)src;
  const uint8_t* L = colorLUT;
  for (int col = 0; col < W; col += 16) {
    uint32_t A = s[0], B = s[1], C = s[2];
    uint32_t g1 = (A >> 24) | (B << 8), g2 = (B >> 16) | (C << 16), g3 = C >> 8;
    uint32_t l0 = L[A & 63],  l1 = L[(A >> 6) & 63],  l2 = L[(A >> 12) & 63],  l3 = L[(A >> 18) & 63];
    uint32_t l4 = L[g1 & 63], l5 = L[(g1 >> 6) & 63], l6 = L[(g1 >> 12) & 63], l7 = L[(g1 >> 18) & 63];
    uint32_t l8 = L[g2 & 63], l9 = L[(g2 >> 6) & 63], l10 = L[(g2 >> 12) & 63], l11 = L[(g2 >> 18) & 63];
    uint32_t l12 = L[g3 & 63], l13 = L[(g3 >> 6) & 63], l14 = L[(g3 >> 12) & 63], l15 = L[(g3 >> 18) & 63];
    d[0] = l2  | (l3 << 8)  | (l0 << 16)  | (l1 << 24);
    d[1] = l5  | (l6 << 8)  | (l3 << 16)  | (l4 << 24);
    d[2] = l8  | (l9 << 8)  | (l7 << 16)  | (l7 << 24);
    d[3] = l11 | (l12 << 8) | (l10 << 16) | (l11 << 24);
    d[4] = l15 | (l15 << 8) | (l13 << 16) | (l14 << 24);
    d += 5; s += 3;
  }
}

static inline __attribute__((always_inline)) void expandAuto(const uint8_t* src, uint16_t* dest16) {
  if (gStretch) expandRowStretch(src, dest16); else expandRow(src, dest16);
}

// v17: Menue ueber die fertig expandierte Zeile legen (1-Bit-Maske, je Zeile Hintergrund-/Vordergrund-Sample).
static inline __attribute__((always_inline)) void overlayRow(int y, uint8_t* line) {
  int r = y - gMenuY;
  if ((unsigned)r >= (unsigned)gMenuH) return;
  uint32_t bg = (uint32_t)gRowBg[r] * 0x01010101u;
  uint32_t xr = bg ^ ((uint32_t)gRowFg[r] * 0x01010101u);
  const uint8_t* m = gMenuMask + r * gMenuStride;
  uint32_t* d = (uint32_t*)line + (gMenuX >> 2);
  for (int i = 0; i < gMenuStride; i++) {
    uint32_t b = m[i];
    d[0] = bg ^ (xr & gNib[b & 15]);
    d[1] = bg ^ (xr & gNib[b >> 4]);
    d += 2;
  }
}

static void IRAM_ATTR vgaISR(void*) {
  if (I2S1.int_st.out_eof && !gIsrOff) {
    // Welche Zeile ist gerade fertig uebertragen? Aus der Deskriptoradresse ableiten (2 Deskriptoren pro Zeile).
    // Selbstheilend: auch wenn eine fruehere ISR zu spaet kam, stimmt die Zeile hier wieder.
    lldesc_t* desc = (lldesc_t*) I2S1.out_eof_des_addr;
    const int height = hv;            // 0 waehrend des Umschaltens -> ISR macht nichts
    const bool menuOn = gMenuOn;
    int y = ((int)(desc - s_descBase) >> 1) >> gShift;
    if (y >= 0 && y < height) {
      int scanLine = y + LINES / 2;
      if (scanLine >= height) scanLine -= height;
      int lineIndex = scanLine & (LINES - 1);
      for (int i = 0; i < LINES / 2; ++i) {
        expandAuto(gRows[scanLine], (uint16_t*)gLines[lineIndex]);
        if (menuOn) overlayRow(scanLine, gLines[lineIndex]);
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
    setupPin(PIN_R0, BIT_R0);
    setupPin(PIN_G0, BIT_G0);
    setupPin(PIN_B0, BIT_B0);
    setupPin(hPin, BIT_H);
    setupPin(vPin, BIT_V);

    return configure(DEFAULT_MODE);
  }

  // Baut Timing, Framebuffer und DMA-Kette fuer Modus m neu auf und startet die Ausgabe.
  // Darf nur vom Empfangs-Task aufgerufen werden (der einzige, der in gRows schreibt).
  bool configure(int m) {
    if (m < 0 || m >= NMODES) return false;
    const VMode M = effMode(m);               // v17: Kopie, evtl. mit Streckung

    // 1) laufende Ausgabe anhalten
    gMenuOn = false;                          // v17: Menue schliessen (Geometrie aendert sich)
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
    W = MODES[m].w;                           // Framebuffer-Breite (nicht die gestreckte Ausgabebreite)
    ROW_BYTES = W / 4 * 3;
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
    for (int i = 0; i < LINES && i < n; i++) expandAuto(gRows[i], (uint16_t*)gLines[i]);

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

  // v17: Timing (Streckung an/aus) neu aufbauen, OHNE den Framebuffer anzufassen (Bild bleibt erhalten).
  bool retime() {
    int n = hv;
    if (!_running || n <= 0) return false;
    const VMode M = effMode(gMode);
    gIsrOff = true;                           // ISR pausieren (hv bleibt, damit der Empfang weiter schreibt)
    I2SX.int_ena.out_eof = 0;
    I2SX.conf.tx_start = 0;
    I2SX.out_link.stop = 1;
    vTaskDelay(pdMS_TO_TICKS(30));
    I2SX.int_clr.val = 0xFFFFFFFF;
    fillHBlankTail(_hblankTail, M);
    fillFullLine(_vsyncLowLine,  M, false);
    fillFullLine(_vsyncHighLine, M, true);
    memset(_blankRow, bitsFor(0,0,0), MAX_W);
    for (int i = 0; i < LINES; i++) memset(gLines[i], bitsFor(0,0,0), MAX_W);
    buildDescriptors(M, n);
    for (int i = 0; i < LINES && i < n; i++) expandAuto(gRows[i], (uint16_t*)gLines[i]);
    startI2S(M.clk);
    I2SX.int_clr.val = 0xFFFFFFFF;
    I2SX.int_ena.out_eof = 1;
    gIsrOff = false;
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

  static uint8_t bitsFor(int r, int g, int b) { return colorSample(r | (g << 2) | (b << 4)); }   // r,g,b = 0..3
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
static uint8_t dump[MAX_W / 4 * 3];
static uint8_t rbuf[2400];   // 8 Zeilen (8 x 300 bei 800 Breite); kleiner als v10 (4096), damit der RAM fuer LINES=8 reicht

// ====================== Statusanzeige: IP-Adresse auf dem VGA-Bildschirm ======================
// Serial ist belegt (GPIO1/3 = Farbpins), deshalb zeigt der ESP32 seine IP direkt auf dem Bildschirm:
// beim Start und wenn die App die Verbindung beendet. Sobald die App sendet, wird das Bild ueberschrieben.
struct Glyph { char c; uint8_t r[7]; };
static const Glyph FONT[] = {
  {'0',{0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}}, {'1',{0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}},
  {'2',{0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}}, {'3',{0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}},
  {'4',{0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}}, {'5',{0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}},
  {'6',{0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}}, {'7',{0x1F,0x01,0x02,0x04,0x08,0x08,0x08}},
  {'8',{0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}}, {'9',{0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}},
  {'.',{0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}}, {':',{0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00}},
  {'-',{0x00,0x00,0x00,0x1F,0x00,0x00,0x00}}, {'+',{0x00,0x04,0x04,0x1F,0x04,0x04,0x00}},
  {'A',{0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}}, {'B',{0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}},
  {'C',{0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}}, {'D',{0x1E,0x11,0x11,0x11,0x11,0x11,0x1E}},
  {'E',{0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}}, {'F',{0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
  {'G',{0x0E,0x11,0x10,0x17,0x11,0x11,0x0E}}, {'H',{0x11,0x11,0x11,0x1F,0x11,0x11,0x11}},
  {'I',{0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}}, {'J',{0x07,0x02,0x02,0x02,0x02,0x12,0x0C}},
  {'K',{0x11,0x12,0x14,0x18,0x14,0x12,0x11}}, {'L',{0x10,0x10,0x10,0x10,0x10,0x10,0x1F}},
  {'M',{0x11,0x1B,0x15,0x15,0x11,0x11,0x11}}, {'N',{0x11,0x19,0x15,0x13,0x11,0x11,0x11}},
  {'O',{0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}}, {'P',{0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}},
  {'Q',{0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}}, {'R',{0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}},
  {'S',{0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}}, {'T',{0x1F,0x04,0x04,0x04,0x04,0x04,0x04}},
  {'U',{0x11,0x11,0x11,0x11,0x11,0x11,0x0E}}, {'V',{0x11,0x11,0x11,0x11,0x11,0x0A,0x04}},
  {'W',{0x11,0x11,0x11,0x15,0x15,0x1B,0x11}}, {'X',{0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}},
  {'Y',{0x11,0x11,0x0A,0x04,0x04,0x04,0x04}}, {'Z',{0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}},
};
static String gIp = "-";

// Pixel in den gepackten Framebuffer schreiben (4 Pixel in 3 Byte, Pixel k an Bit 6k, 6 Bit)
static void putPix(int x, int y, int idx) {
  if (x < 0 || x >= W || y < 0 || y >= hv) return;
  uint8_t* p = gRows[y] + (x >> 2) * 3;
  int sh = 6 * (x & 3);
  uint32_t v = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
  v = (v & ~(63u << sh)) | ((uint32_t)(idx & 63) << sh);
  p[0] = v; p[1] = v >> 8; p[2] = v >> 16;
}

static void drawText(int x, int y, int sc, const char* t, int idx) {
  for (; *t; t++, x += 6 * sc) {
    const Glyph* g = nullptr;
    for (unsigned i = 0; i < sizeof(FONT) / sizeof(FONT[0]); i++) if (FONT[i].c == *t) { g = &FONT[i]; break; }
    if (!g) continue;
    for (int r = 0; r < 7; r++)
      for (int c = 0; c < 5; c++)
        if (g->r[r] & (0x10 >> c))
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
  drawText(2 * sc, 2 * sc, sc, "ESP32-VGA", 63);
  drawText(2 * sc, 12 * sc, sc, ip.c_str(), 63);
}

// Testbild: Streifen Rot / Gruen / Blau / Grau (je 4 Stufen), darunter alle 64 Farben als 8x8-Raster
static void drawTest() {
  int h = hv; if (h <= 0) return;
#if TEST_PATTERN == 2
  // 8 Balken, jeweils nur EIN Pin aktiv: schwarz, R0, R1, G0, G1, B0, B1, weiss
  static const uint8_t bars[8] = { 0, 1, 2, 4, 8, 16, 32, 63 };
  for (int y = 0; y < h; y++) memset(gRows[y], 0, ROW_BYTES);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < W; x++) putPix(x, y, bars[x * 8 / W]);
  return;
#endif
  for (int y = 0; y < h; y++) memset(gRows[y], 0, ROW_BYTES);
  int sh = h / 12;
  for (int y = 0; y < h; y++)
    for (int x = 0; x < W; x++) {
      int idx;
      if (y < 4 * sh) {
        int lvl = x * 4 / W, band = y / sh;
        idx = band == 0 ? lvl : band == 1 ? (lvl << 2) : band == 2 ? (lvl << 4) : (lvl | (lvl << 2) | (lvl << 4));
      } else {
        int cy = (y - 4 * sh) * 8 / (h - 4 * sh), cx = x * 8 / W;
        idx = (cy << 3) | cx;
      }
      putPix(x, y, idx);
    }
}

// ====================== v17: Menue (Boot-Taste) ======================
#define PIN_BTN      0
#define LONG_MS      600
#define MENU_TIMEOUT 10000
#define BOOT_SHOW_MS 2800
#define MENU_N       3

static const Glyph* findGlyph(char c) {
  for (unsigned i = 0; i < sizeof(FONT) / sizeof(FONT[0]); i++) if (FONT[i].c == c) return &FONT[i];
  return nullptr;
}

static void maskPix(int x, int y) {
  if (x < 0 || x >= gMenuW || y < 0 || y >= gMenuH) return;
  gMenuMask[y * gMenuStride + (x >> 3)] |= (uint8_t)(1 << (x & 7));
}

static void maskText(int x, int y, int sc, const char* t) {
  for (; *t; t++, x += 6 * sc) {
    const Glyph* g = findGlyph(*t);
    if (!g) continue;
    for (int r = 0; r < 7; r++)
      for (int c = 0; c < 5; c++)
        if (g->r[r] & (0x10 >> c))
          for (int dy = 0; dy < sc; dy++)
            for (int dx = 0; dx < sc; dx++) maskPix(x + c * sc + dx, y + r * sc + dy);
  }
}

// Menue zeichnen: Maske (Text) + Zeilenfarben. Kann bei jeder Aenderung komplett neu laufen.
static void renderMenu() {
  const int sc = gMenuSc, rowH = 11 * sc;
  memset(gMenuMask, 0, (size_t)gMenuStride * gMenuH);
  const uint8_t cBar  = colorLUT[63];                       // weisse Balken oben/unten
  const uint8_t cTitB = colorLUT[1 | (0 << 2) | (2 << 4)];  // Titel: Violett-Blau
  const uint8_t cTitF = colorLUT[63];
  const uint8_t cBg   = colorLUT[0 | (0 << 2) | (1 << 4)];  // Eintraege: dunkles Blau
  const uint8_t cFg   = colorLUT[2 | (2 << 2) | (3 << 4)];  // helles Blau-Weiss
  const uint8_t cSelB = colorLUT[3 | (2 << 2) | (0 << 4)];  // Auswahl: Orange mit schwarzer Schrift
  const uint8_t cSelF = colorLUT[0];
  for (int r = 0; r < gMenuH && r < MENU_MAXROWS; r++) {
    if (r < sc || r >= gMenuH - sc) { gRowBg[r] = cBar; gRowFg[r] = cBar; continue; }
    int tr = (r - sc) / rowH;                                // 0 = Titel, 1..3 = Eintraege
    if (tr == 0) { gRowBg[r] = cTitB; gRowFg[r] = cTitF; }
    else if (tr - 1 == gSel) { gRowBg[r] = cSelB; gRowFg[r] = cSelF; }
    else { gRowBg[r] = cBg; gRowFg[r] = cFg; }
  }
  const char* labels[MENU_N] = { "BILD HALTEN+TRENNEN", gFullWidth ? "VOLLE BREITE: AN" : "VOLLE BREITE: AUS", "ZURUECK" };
  maskText((gMenuW - (5 * 6 * sc - sc)) / 2, sc + 2 * sc, sc, "MENUE");
  for (int i = 0; i < MENU_N; i++) maskText(3 * sc, sc + (i + 1) * rowH + 2 * sc, sc, labels[i]);
}

static void freeMenu() {
  uint8_t* p = gMenuMask;
  gMenuMask = nullptr;
  if (p) heap_caps_free(p);
}

static void closeMenu() {
  gMenuOn = false;
  vTaskDelay(pdMS_TO_TICKS(30));              // ISR sicher fertig, dann Speicher freigeben
  freeMenu();
}

static void openMenu() {
  int h = hv;
  if (h <= 0) return;
  freeMenu();
  const int sc = (gOutW >= 700) ? 3 : 2;
  const int mw = 120 * sc, mh = 46 * sc;
  if (mh > h || mh > MENU_MAXROWS || mw > gOutW) return;
  uint8_t* m = (uint8_t*)heap_caps_malloc((size_t)(mw / 8) * mh, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
  if (!m) return;
  gMenuMask = m; gMenuSc = sc; gMenuW = mw; gMenuH = mh; gMenuStride = mw / 8;
  gMenuX = ((gOutW - mw) / 2) & ~7;           // 8er-Raster (Maske arbeitet in Bytes zu 8 Pixeln)
  gMenuY = (h - mh) / 2;
  gSel = 0;
  renderMenu();
  gMenuOn = true;
}

static void saveFullWidth() {
  Preferences pr;
  if (pr.begin("vga", false)) { pr.putBool("fw", gFullWidth); pr.end(); }
}

static void menuActivate() {
  switch (gSel) {
    case 0: {                                  // Bild halten + trennen
      closeMenu();
      gHold = true;
      gHoldReq = true;
      for (int i = 0; i < 150 && gHoldReq; i++) vTaskDelay(pdMS_TO_TICKS(10));
      if (gHoldReq) {                          // keine Frame-Grenze in 1,5 s -> Verbindung hart kappen
        gHoldReq = false;
        int s = sock;
        if (s >= 0) shutdown(s, SHUT_RDWR);    // rx-Task bekommt recv()<=0 und ruft dropClient() (ohne IP-Bildschirm)
      }
      break;
    }
    case 1:                                    // Volle Breite an/aus
      closeMenu();
      gFullWidth = !gFullWidth;
      VGA.retime();
      saveFullWidth();
      break;
    default:
      closeMenu();
      break;
  }
}

static void btnTask(void*) {
  pinMode(PIN_BTN, INPUT_PULLUP);
  bool down = false, longDone = false, ignore = false;
  uint32_t t0 = 0, lastAct = 0;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(15));
    const bool p = (digitalRead(PIN_BTN) == LOW);
    const uint32_t now = millis();
    if (p && !down) {                          // Taste gedrueckt
      down = true; t0 = now; longDone = false; ignore = false;
      if (!gMenuOn) { openMenu(); ignore = true; lastAct = now; }   // erster Druck oeffnet nur das Menue
    } else if (p && down) {                    // gehalten
      if (!ignore && !longDone && now - t0 >= LONG_MS) { longDone = true; menuActivate(); lastAct = millis(); }
    } else if (!p && down) {                   // losgelassen
      down = false;
      if (!ignore && !longDone && now - t0 >= 30 && gMenuOn) {      // kurzer Druck: naechster Eintrag
        gSel = (gSel + 1) % MENU_N;
        renderMenu();
        lastAct = now;
      }
    }
    if (gMenuOn && !down && now - lastAct > MENU_TIMEOUT) closeMenu();
  }
}

// ====================== v17: Bootscreen (512x252, 64 Farben, Base64 im Flash) ======================
#define BOOT_W 512
#define BOOT_H 252
static const char* const BOOT_ROWS[BOOT_H] = {
"EARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARCEARBEARBEASBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEARBEASBEARCIARCEASBEAiBEEiBEAiBEAiBIASSEAiCEEiCIAiSIAiSIAiCJAiSIEiCIEiCJA2SIEiCJAiSIEiCIAmCJAiSIEiCJEiCIAmSIEiCJEiCJEyCJEjCJEiDJEiDJEyCNEiDNEiDNEzCNA3TdEzTNV3TdV3XdV3XdV3XdV3XdV3XdU3HNAiDMAnCJAjSIAiSIAiSIAiSIAiCJAiCIAiCIAiCIEiCIAiCIEiCIAiCIAiCIAiCIAmCIAiCIAiSIAiCJAiCIAiCIEiCIAiSIAhCIAhCIAiCIAiBIAiBIAiCIAiCJAiCIAiCEAhCIASCEAhCIARCIAiBIARSIARCIARCIARCIARCIARCIARCIARCIAmCNEiCIARCIAiBIARCIARCIARCIARC",
"EARREARBFARBEAVBEARREARBFARBEARBFARBFARBEAVCFAhBJASREERCIERBIAVCJARCJARSEERCIAVCJARSEEhBIERCEEhBEAmBFAiREEiBEAmBFAiREEhBIAWBFERCIAlRIERCJARCJAiRIAWSEAmBIERCJAhCJERCIESCEEiBEAmCIAmCIAmCIA2CJAiSIEiCJAiSIAmSMEjCIAmTIAzSIAmDJEzCIA3CIAmDNAiTIEyCMA3SIEzCNEzDNEzCNEzXcF3TNV3XdF3XdU3ndI3XdF3XdV3XdA2TMAiDIA3SIEyCIA2CIAmDIAmCMAmCIEiCIEiCJEiCJEiCJAiCIEiCJAiCIAmRIAmSIAmSEAhCJESCJEjCIEiCIEiCFEiBFAiBJESCIESCEAmRIAmREAmSEAmSEAmRIEnCIAmCFEiBJERCJAiRIAVSIAmRIAVSIAWCEEhCJEiBFEiBFEiBFEiBFEiBEAmBZEiDZAiCFEhCJESCFEiBFEiBFEiBFEiB",
"EARBEAVBEARREARBFASBEASBEARREERBIARBEAhREARBIARBEARCEAhBEAiBEARCEAhBEAhBIARBEAhBEAhBEASBEASBEASBEASBEARBEARBEARCEARCEAiBEAhBIARCIARCIAVCIEiBEAhCIAiBIARSIAmCIAWCIAiCJAiCJAiCIEiCJAiSIEiCJEiCIAmCJAjCJEiDMAmDJEiDJAyCNEiCMAnSIEiCNEjCJEzCJEzCNEjDJEzCNEiDNEiDMA3XdEnXdE3XdV3XeY3XeF3XdV7XeU3XNE3CIEzCIA3SIAyCJAiDJAjSIAiSMAiTIAiTIAyCNAiCIAiCIAiCIEiCFAhCIEhCIAiCIAiBIASCJAiSIAiCIAmDJAiSIAiBIAiCIEiCIAiCJAiCIAiCEAiCIAiBIAiBIAiCIBiDIAiSIAhCIAiCEAhCIAiCEAiBEAiCEAiREAiBEAhCIARCIARCIASCEAiBEAiRIAiWMEhCIASCEAhCIARCIARCIARCIARC",
"EAVBEARBIASBEARCEAhBEAhREASBEARCEASREARBIARCEARSIESBEASBFARCFAhBIAVCJARCIAWCEARSIASBEAhBEAlBEAlBIARSEAiREAiRIASREAhBJASREESBFAiVFAiREAiBJASCIAVSIAWCFEiCEAhSIAiSEAlSIEiCIAmSIAmCIEiCIAmSMAnCJEzCIA2SMAiSIAmSMAnCJEiDJEzCJAiTIA3CJAzSIA3SIA3SIA2TMAnTIA3TMAnTdEnTNV3XeZ3XeY3ndF7XdV7ndE3XME3CJAzCNAiTMAmDNEjCIEyCMAmDIAmDIAmCIAmCIEiCIAiCIAmCJEiCJAiCIAiCJAiSIEiCJEiCJEiCIAmCIAiSIAiCIAmCJAiSIEiCJAhCIEiCIASSEEiBIAmSEEiCIAmCJASSIAmSIAmCIESCIARCJAiRIARSIASCIERCIAmCIASSIEiBIEiBIASCFAhCJARSIAmCJEyCJAiBJAhSIAmBJASSEAiBEEiBEAiB",
"EARCEAhREARBEERBEARREASBEAVCEARBJARBEARCFASREARBEAhBJARCIESBEEiBEAiBEEhBIARRIASBEAVSEERCEARSEASREARBIAVBIAVBEAhBIAWBEAiBEAhCEAiBIASCEAmBEEhCIAiBIAiRIAiBJAiBIAmBIAiCJAiRIAiCFAiSIAmSIEiDJEiCJEiCJEiCJEiDMAmTIA2SMAnSIAmTMAmTMAmTIA3SIA3SIA2TMEnDNEzCNA3SME3XdF3XeZ3TeY3XeJ3XNZ3TNU3TJUyCNAjTIEyDNEiDMEiCIAySMAnCIEiCMEiCIAySMAjSIAmDJEyCIAiCIAiCIAmCJEiCIAiCIAmCIAiCIAiCIAiSIAmCIA2SIAiCIEiCEAiCEAmSIAmBJAiCIAiCEAiCIAmBIASCIEiCIAiCIFiCIAiBFAiSIARCIAWCEAmRIAiSEAhRIAiBEARCJASCFEiBEEiBIAiBIASWIEiCIERCIESCEAiREAiBEAmRIARCJERC",
"EARBFARBEARREARBEAhBIAVBIARREERCEARBIERBEAhBEEiBEARSIASREARCIARCJARSIARCJASCEEhBIARBIASBEAlBIARCEEiBEARCEAiBEERCEARCFAhRIAWREEiBEAmSIASCJARCIAWSEAlCIESCEEiCJAiSIAWSIEiCIAmSIEiCJAiCJA2CNQjSIEjCIAmDNEjCJAjSIEiDJEzCJEzCJEzCJEzCNEiTMA3SMA3SNEzTJA3TNEyTdV3ndZ7nNZ7nNV7ndU7ndE3TJE2CMAnTIEzCIA3SIAyCNAiDNEjCIEiDJAzSIAmDNEjCIA3SIAyCNAjSIA2SIAmSIEiCIAiCIAmSEAiSEEiCJEiCJEiCIAiCJAiCJEiCJAiBIAmSIAiCIAiCIAiSIAWSIAmREAiCJEiCJAiSIEiCJAiSIAWCIAmBEAiSEAhCIAiCEAmBIASCEEhCJEhCIAiBEAhCIARCIAWSIEiCZAiCFAiCEAhCIAWCEAhSIARCIESCEAiB",
"EERBEARBJASBEARSEERBEARREASBEARCIAVSEARCIAWBEARBFAhBIAmBEAmBEAiBIAiCEAmBEEiBEAiBFARCFARBEFRCIESBJARBIAWBFARRIASBFAiBEAiBEAiBEAmBEAlCIAmBEAmSEFiCEAiRIAhSIAmCEEiCIAmCJAiSIEiCJAiCJEjWOknCJEiCJEyCJEyCJEyCNA2SMAmTMAmTMAmTNA3SIA3SJEzDJE3DJE3DJE3DNEzXZJ7neZ7neZ7TeY3XeJ3TOUmDNAjCMAjTMAzCNAiTMAiDNEiDMAmTMAiTMAiDNAiCMAiSMAiDNAiDIA3CIAiCIEjCIAiCIAiCJAiSIAiCIAmCIAmCIAiCIAiCJEiCIEjCIAiCJEiCIAiBJEiCJEiCJESCIAiCIAiCIAmBIAiBIAiCIAmCIAiCIAiREAiSIAWCIAWSEEiBJQiSEAmSIASCEAiBJESCEAmBJASSEAiCIAnCIEhCIEiBJASSEAiRIESCEEiBEAmBJARC",
"EAiBEERCEARBIAVFIASBEARCEAhBFAiREARBIERBEAhBEAmBEARCIARCIARCJESCEQmVIAiCIARCIAVCEAiBEAiREAhBJARCEARCEAhBIARCEAmBEARSIERCJQRSIARSIAiCFAiSIARCJAiBIAmCJESCIAiCJAiSIEiCIEiCIAmCIAmSIEzSeQ2SIA3SIEiDMAnSIA3SIAnTIE3CNAmTNEzSMEiTME3TME3SMA3SNEzTNE2TdZ7neZ7neZ7neU7ndE7XOV2TNEzCNEzTIA2TMAmTMEiDMAmTMAmTMAmDIA2CIA3SIEzXdF3TZV3TcV3TNUyCMAnSJQyWIEiCJEiCIFiCJAiSIAiSIEiCIAmSIAmSIAiCIAmCJEiCIAiCJEiCIAmCIAiCIAiCIAlCJAhSIAiCJUiCIAmSIAiCJEiCEAmCIARCIAhCIAhCJAiCIAiBIAiBEAlSIERCIAiRIASCEAlCIAiRIFiCFAiBIASCIAhCIASCEAiBFAhCIAiBEEiB",
"EARBEARBEERBEARCFARBEAVBIAWBEARBIARBEARCIAWBEARBJASREEiBIAWGEBiCJBiCIBVSIAmBEAiREERBIASBEARCEAiBIAVCJASREASBEARCJARCIARCJAiBEAiBIAmCIEiBEAmCIAWSEAiRIAiCJESCJAiCIAlCJAiSIEiCJAiSIEmDJEzCIAmCNEiCJEzCJEzCJEzCJEyDNEzCNAnTJA3TNEiDNA3TNE3TNE3CdE3neZ7nfZ7nOZ7TeI3XOV2TNE3DIA3TIA3CJEzCJEzCJAyTMAmDMAiTMBnTdUnXdV3XdU3GJAzCMEiCJAjCJQiXIAiCIAjCIAmCIAiCJFiDIEiCIAiCIAiCJAiCIAyCJEiDJAiCIAiSIAmCIAiCIEiCJEiCJEiCIAiSIAiCIAWCEAiCJAiCIAmCIAiCJAiRIAmCFEiBJASCIEiCFAhSIAWCIASCIAiBJASCEAlCIARSIAWCJAyCIESCFEhCJESCIAVCJAiBIESCFAhSIAiB",
"EAVBFAhBIASBEARBEAiREARCEARBUAmBFARSIERCEARSEEiBEARCEAiREAiCIEiCYAiSYAiCEAiSEAmBEAhCEEhBIAVCJARSEAiBEARCEAiREEhBEAiBFEiBEEiBEAlSIASSJQSCIARSIAiBIAlCIEiBIAmCJUiCJAiSIEiCIAmSIEjCJFzCJEyCJEiDJEzCNEiTMAmTMAmTNA3SJEyTNEzSME3DNE3TIE2TNE3TJE3neZ7ned7neZ7jNV6jNV7TNEnDNAzSNA2TMA2TMA3DMAnDIEzCJFzTdV3XdV3XNB3TIA3CIAiDMEiDJAzCMEiDIAnCIAiTIAmSIAiSIEiCIAiCJAiCJEiCJEiCIEiCNEiCMAiCIEiCJEiCIAiCJEiCJAiCYAiCIAiSIAmCIAmSIAiCJEiCIAiCJAiCJEiCIAiCIARCIAiCIEiBIAmBIAmBIAiREAlCFEhCIAiRIAiSIAWCJAiSYEhCJAiBIASCEAiREAhCIAVCJARCIAiBEAmB",
"EAiBEERBEAVBFAhBEARBEARRIARSIARBIARBEARCJASBEARCEAmBFAiFIAWWYAiWYAmGZAiWYAiBIARSEERCJASBEASBEARCIAVBJARSIERBIARCJERCIARCIARSIASCIAmVNEhCJAiCFEiCEEiCJAiSIEiCIAmCIAmCJAiSIEiCNEiCNAmTIA3SIA3SIA3SIA3SJEyTNE3DJEzTMEnDNE3DJE2TNEzTNE3DNE3XdZ7neJ7nPZ7jOZ7TOU3XNEnTMA3TIE3DMA3TMAnDJEzSJVzXdV3XdU3WJE3CJAyCIEzCMAmTMAnSIAmDMAmSIAjSIAiSIAmCIAyCIAmCIAmCJAiCIEiCIAiCIAiCJAiDIA2CJEiCNAiCIAjSIAmSIAiCIQmSIAmSIEiCIEiCIAhCJEiCIAiCFAiSIUiCIAiRIAWSIAmSIARSIAiCJAiCEAhSIASCIASSIAiBJASCEAmBEAiGJFjCIAmCEEhCIAmSIAhCIAmBIAiBIEiBEAlCIARS",
"EARBEASBEARCEASREAlBIAVCEASBEARSEEiBEAlBEAiREAhRIARCIASCUAiCIBmCIViDIViCIEiCJARCJAiBEARSIERCEAmREARCIASBEASCEAVCIARCIERCIAVCIARSEAiCIQiCIAmRIAiRIAmCIAmCJAiSIEiCJAiSIAmSIAmTIAnSIEyCNEiDNEiDJEzSIE2DNA3SMA3SNE2TNE3TNEjTME3DNE3TNE3TdJnneZ73eZ/jOZ7jOV7jNE3SNA3TNE2TNEyDNEiDdE3WdV3XdE2TNA3SIA3CIEzCIA3SMAmDJAiDNAiTIEzCJAiDNEiDIEiDIAyCIAmSMAiSIAiCIEiCJAiCIEiCJEiCMAnSIEzCIA2CIEiCJEiCIUiCIUiCNAjGJAiCZAiCJAiCJEiCIAiSEEiCIQmCJAiCEAmCIAhCIARCIAmCIESGEAiRIAWCIEiCEAmCEEiCIAiRIAiCJAjSIAiCIAiRIAiRIARCIAWSEAiREEhCJASCIASSEAmC",
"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",
"ta7rtm7ruq7bqm7ruq7b+v6v//7u/77/e03GNEiDNFjCNQmTIEyCIA3SIAnCIA2SIEzCJEyCNAiSIAmTIA2SMAmTMAmTMEmDNEiTMAmTNEmTNV3idVrnZa6neZ6neZrneY7neJ73fu/7fprjOU7jOE3TdE7jNE7jNI3TeI7jeN6TYNr7fe/7/u7//u//vv/7/u/7vu/3fu/3fd/3fd73ec/jPI6jYGSd67a+67u/6/qu67pu66Zu53qt23qt17qd27md13pt57Ve63Wt13ld53Ve53Vdp2Asy/O9//u+7/u+7/d+3/t93+d93/Z93/d8z/d82/Mt3/I93/IsnyG8q6qaelmXdUnXZE2DNQ3SYA3ScA3WcAnTYA3ScAmTMR3SIR2XcAmXcR2XsWnbYhmbZWzGpmmb5rm+7/qu77qu67uu77u+67d+6/u+67Ze6qmaZmmWZViSMRnSIQmDNUiDNUiDMAmTMAnqNUjCJEzCIA3SIA3SIA3SIA3SIA3SMFnb",
"uV7rup7rqq3ruq7ruq3ruqrv//7v//7uvw7SJA3SIA2SdQnSIA3SIA2SIEiDJAjSIAmDIAmTIA3SIEyCNEjCJEiDJEySMAmTMEnDJE3SIE2TNEmXNJmXeZ7maZ7meZ7neY7neOr3uu/3OY7nOE6nNI7jJE7nNI3TOI3jNI7neE6CZd/3vu///+//v//7vu/7vu/7vd/3et+nfp/3fd/jfY/3OI7nJGSt17q++ruu77qu67au27pu67Za67Vu53Zu53Zu67Wd13qd17Ve57Wd27Wd13Vel2Rsy/K9//u+7/u+3/u93/d93/Z93/ct3/Nt37d8z/Z8z/dsz/MtzxJY73qrpl3WdRmXMR3ScAmXMA2XMAnTIA3WIA2TMBmTcAnTYA3SIR3WYAmXcRmbth2WchmbYS2apmme6/qq67Z+67Z+6/t+7/qt3/q+77teq2WaplmKZVmHZU2GZEyGJFiDJEzGJEiDJEzWIA3SIAmDNEiDMAmTMAmTMA3SMAnTYG3n",
"tV7rta7buq7buq3ruq7buq3v/77/+7//vwrTMQmTMAmDIEyCNAjSIAiTMAnCJEyCNEjCJAySMEjCJEiDMAmTMAmTMAmTNEjTJA3SNEjTdAmTNF2jdE7WOZnXeZ7jaY6neJ6jud/7vp+nOJ7TKI3TOF3jNI3TOJ3TOE7nOJ7jPQqWfd/r/v//v//7vu/7vu/7fq/3ft/7fd/3fd/3ec/3fM7zOI7TaGSd67qu77q+6/qu67qt67Ve63Zu67Ve27ld67Wd13qt16Ve63Wd23md13ld53VdlyUsy/e97/u+7/Z+7/d97/Z93/d92/N93/I93/M93/Mtz/I9z/Y8y2MU66qqtlmXdUmXdEmXNEzXIE3CdEiDNUzCdEiHNEzCJUzGJFzCJUyHdFiHdVzGpX3XYS3WoV2Kpmma5rq+7/qt67uu27u67/tu77e+7/uu23papmmWZViWcBnSIQnXIA3WYAmTcEiDMAmCNEiDNEiTMAnSIA3SIA3SIA2TME3CZK3X",
"uZ3buq7ruq7ruq7rpq7ruq7v7/7v7/7vew7SIB2TMAmTNEzCIAmTMFmXIEyCNAjSIAzSIAnSIAmTIAmTIA2SMAmTNAmTMAmTME2TNE3SJE3SNEnTJY3TOZ2TOZ3SOZ3TOZ7nfp/7fp7jeI3jNE7jNE7jOY3TNE7jdI7jeI7nOUj2vd/7///7v//7v+/7vu/rvd/7vZ/3fZ/3fd7nPZ/3Od/nOI7jNGSt17q+67uu67pu67Zu67Zu57Ze63Zu53at1nZu17ld53ad17Ve17ld53Ze53VelyQsy7a97vt+7+d+37d+3+d937d8z/c93/d8y7d8y7c83/N8y/M927ME1ruaumqXdV3ScQ3XYE3CNUjHNAnTMAmTMA3SIA3SMAmTMQnXIB3SIUyHdFiHdWjedhmWtVjaom2a5qmu67uu77Z+67u+77u+r/Z+7/u+27qppmmaZlmXYVmHZB2SYA2SMQ3WNUiDNEjDJEiDMAmDNEiDNEiDNEzCNEiTMAmTtV7r",
"em7nuq3rtq7rtq7vuq7rur7v+7/++7+/f03SNEjDJEzCJEiDNFjXIFzXIAmTIA2SMAmCNEiDJEzCIA3SYA3SIA3SIE3CJE3SJA2TNEjTME3SJE3SNF3iZE7neI3ndI7neN37ve/7aI7nOI7XOI3TOJ2jNE7jdE7jOE7nON7nJJn3fe///+///u/7vu/rfu/3ft/3ed/3fd73fd/zOZ/zfM7jPErTaWSt57au67qu67qt63Zu53Zu67Ve67Wd27md23mt13Ze63Vu53Ve63Ve13mZ13lNlyUsy/J+7/a93/d+3/d937d93/d927M927M93/M9z/Mt3/Is37N8z/IYxvqrql3aZV2XNVnCdA2TNFzCZA2XNFzCJFzDZEyDNVjDJFzCZEzCJVzCZUzGZVzWp23GZlzKpWmepnma6/p667uuq7e+6/u+37u93/q+77pupmWapViWdUiGNVjCJViDdEjCJEyCNEyCNEiDNEiDNEiDNEiDNEiTMAmTMA2TdW7n",
"eq3ndm7qum7ruq7u+67vtvrv/+7v+7//ekjHNEiTMAmTMA3SIA2CMEmCNEzCIEzCIA3SIA2SMEiDJEyCNEiDNEiDdA3SNFzXNFnDNE2TNEnTJE3TOY3XNI3SOYnTOY7naN7nrq/neI7TeI3TOI3TNU7TOE3nJI7TOJ7jeJ6jYN73uf///+//vu/7vu/7vd/7vZ/7vd+nfd/3eY/3PdrzOYv3OI7TdGRup7q+66qu66au27lu67Zu53Zu53Zu53Zu17ld53Ve13pd56Wd13Ve53Vd53Vd1xQcy/a93/d+77d93/Z92/d927M93/N9z/d8i7c826M9z/I9z/Y8y7NsgbbuqqmXdVmTNVyTNVjTIU3TcA2TMAnTMAmTMA3SMAmTMQ3SIB3SYA3WcAmXcB3G5W2LpVyWcimbtmmeprqu7/au3/pu7/u+6/u+7/e+77ttq2qaZmmWYV3WYFmTMQmXMAmTIA3SIQ3SIA3SIA3SIA3SIA3SIA2TME3CJA3SNVnn",
"tV6ruZ7ruq7ruq3v/67q+76/u77///7/JU2DNA3SIA3SIAmDNEiTMAmTMAmTNEiDNEiDNAiTIBmTMAmTMAmTMEmDNEiTNFn/NU3SJEzCNA3SNE3SNEnTeE3nNF7jeI3Xvd/7fp7iOY6nOI3TOE3jNE7nNI7TOJ7jKY7nPd6TZN73/f/7v//7vu/rvt/7vZ/2fd/3fd/3fd7jPZ/zeI/jPN7jOE7TdGSt17qu67pu67qd23qtl7md23pt53at17Ve53Zeq7Wd13Vu13ld57WZ13qd13lNlyUsy/J93/tt3/d93/d937d9z/d9y7d8y7d8z/Mt3/Ms37M8y/Nsz/IshfWvqq3WZV3XJV3DNV3WNFzCJE3HJEzCJUzCJFzCJEyDNFiDNEiHNEiHdEjHZEzWcXnbZhmbYWmapmmap3mt7/pu77p+6/u+7/t+6/t677uu12qaphmXZRmWZVzGZEzCJUzGNEjCJEiDNEiDJEzCJEyDNEjTJEiDNUjTMEmDcFnX",
"eq7Xeq3buq2buq7r+7/v+v7v+76r+r/rZA3SNUiXMA3SIA2TMAnCJEzCJEzGJEzWIQ3SIQ3WMAmTMAnWIA3SIA3SMAnTIE3mJE2TNE3TJE3TJE3TNE3jNI3TeI3TOY7mft77eY7nNF7jNV7jdE7jNE7jNE7jOU7nOJ7jeZ+TZN/3/u//vu/7ru/7fqv3ft/7ud/3eZ/3Od/3Pd7zPd7zOY/3OI7TaGSd67Wu67qt67Vu57Ze63Zu57Wd27mZ13pd63Wt13Ve53Ze53Ve53Ve13md13VelyQYy7Z93/Z93/dt37d92/d83/It3/d8z/dsz/Z8y7N8z/J8z/Ysz7NsRvCuqq3aZV3WdUiXdEjXMQnTdEzCNB3TIA3XIA2TcAmTMAnDZAzSIFzCJFzCJVzGZVzatx3WsR3WsWmb5mme6vuu7/au7/b+7/u+7/eu7/uu27mZplmaZR3WZQ2WMBmScAmTIA3SIA3SIA3SIA3SIA3SIE3CYa3XeQ2TMA3WdV7n",
"tV7req3nuq7rur7u//rv/77v/67Xpa7SMU2DNEzCJA2XNEiDNEiDNEiDIA3SIA3SIB3SIAmTIA3WIA2TcAmTNUiTNEjDNEzTNA3TJFyTNE3SNJ3SNE6TdE7TOI3nNJ73ve/nOJ7jeI7TOI3TOI3SOU7jOZ3jdI7jOd7jfV+COd/3/u/7v6/7vu/3vd/7fd/3fZ/3fd/3fc7nfI/nPM7jPM7jOE7TdGSt17qt27pu63Zu67Ve67Ve63Ze63Wt17md13ld53Zu52Wd23md13md13ld53VNpyUcy/J93/dt3/d93/Y937N9z/d8y6M927M9z/Is37M8y7c8y/Nsz7I8hrX+q2qndlnXZE3XNF3CJF2DNEzXIA3SNEiDNEjDJEyDNUzSIU2HNEiHdEzCZUzGZVyG922WYWmXpinapnma5/p+67u926u+7/++7vu+7/u+6naqpmmWYlmWYV3CJR3SIQ3SIEzCJEzCJEzGJEzCJEzCNEzWul7rtU7WNEjXea3X",
"uZ3rta7buq3bur7/+7//+/6r+/6XMFnDJA3SdEjTMAmTMA3SIA3SIA3SNEiDNEiDNEiDNEzCdEiDdEiHNFjDJEyDMU3SJE3SNE3SNE3SME3TZE7TNEnTOI3TOV7jaO73eo/meI7jNU7jNU7iNE7jOI3mOI7neI7neJ73eU+TPd/nv//7vu/7vt77vd/3vd73ed/2fY/3eM/nfM7yfM7jPZ7zOU7jZGSd63Wu67qd27mt13qt13pt56Ve13qd23Vel3qt13ld53Ve13lt53Ve53Ve53VekyUYy/Jt3/Z93/Zt3+ds3/Y927M93/I92/Ms37M9z/J8y/Msz/Isz7csSrDuqqqbdV3WdU2HdEzTNUzHdA3ScE2DdEzSMA3SMAnTIB3CJAzSYA2TMBmTcA3WcBnXpW2XsRmXsVmbpmmaq7m+2/uu7/a+7/u+7/t+7/u+73ZupmmaZR3WZViDJViDJEzGZA3SIA3SIA3SJA3SMAmTMGnrul7ndV7XdVnXep3X",
"tV7ruZ3ruq7rur6r+7+v/77v+6/XNA2XdE2DNA3WIE3DZEzCNEiDNEiDJUyCMAnSIA3SIRmTMAnXIA2TME3CNQnTJEyDNEzXNAnTJE3TJE3TeU7SNE7XNE7iNI7TeZ/7fY7ndE7jKJ3jOI3XOJ3jNZ7TeI7jOZ7zed+nfU6SPd/3vu/7vt/7vd/7ee/nfd/3fZ/3ed/zPd7zOJ/jPM7jPM7jOE7TdGSt17qt27lu53Zu53Zu53Zu53Zu53Vu57Ve53Ve53Ve53Ve53Ve53Wd13md1jld5xQcy/J9z7d9y/d8y/c937M93/It37M9z/Z8y/Nsz/Ysz/Y827M9y7M8V6G9u6nWal3XZF3SNQmXNFmTMA3WIA3TIA2TMQnXIB3SMEnDZEyDNEiHNEiHNFjDZVzGpWjbZVzapV2atmme5nqur7u977u96/+/77u+7/u+77qaq2mapVmWYVnWYA3SIR2SMEiDNEiDNEiDMAmTdEjTYK3rdp3bua3ndp7baZ3X",
"ea3ndq7rpm7rtq7r+/7v//rv/66CNVjTMAnXYA2TdA3WIE2DNUiDNUzCNEiDNEiDdEiDNEzCNViDNVzGdEiHNEzGNEjXIE2TNE3SNEzTNE3mJE3TNE3jNJ3TeI3nfq/3eU7nKI7ndI7TeI3TOE7jOI7jOJ7jKd7neJ/3vQ/SPd/7v+/6euv7vd/3ft/3fZ/3ed/zPZ/zOd/jPc7jPN7ifI73OI7TZGRd53Wu57Ze63Zu52Zu53Ze63Wd13qd13Ve23ld63Wd23md13md13md13ld53VOlyUsx7It3/Y93/Yt37d8y/doz/Z8z/Ys3/Isz7Y8y7M8z/Isz/I827MsS7D9q2qrdV3WdUyXcE3DNUzDdFnXNFiDNA3SME2DNEyTMQ3SMAmTcA3SIB3SYE3GZA2XcR3admjWYSmbpm2a5nqq7/p+67e+7/v+7/u+3/u+/7tdqmmaZimXdViHZEyGZEzCJA3SIA3SIA3SJEyDNEzCpb7qul6ndW7ndW7ndW7n",
"dV7buW7nuq7Xaq3r+6/vur7/6//rYE3SNU3SJEzSME3SdEjTIA2TMAmTMAmTMBmTMAmXMBmTcA3WYE2DNR3SNVjTJA2TNA3TNE3TJU3SNF3jNE3TNE7TOI3TOF72ud/nOJ7jdE7jOI3nKY7ndI7neI7neI7nfJ73fd77vg7iPZ/7vu/7vd/nft/rfd/3fd/3fd7nfM6nPM7jPJ/zOI/jOI/jOE7TNGSt17qt27md27md27md13qt17ld57Wd13qd13Ve52Ve13ld53Vep3Ve53Ve53Wd0xRcy/J9y/ds3rN9y7d8y7d8z/Ys3/J8y7M9y/Nsz/Itz/Ysz/Isz7I8WqDtq67aZV3XZE3XdEnXJB3TNFyXNEzTMEmDNEjXcEnDJFyDdA3SIQ3WcAnTIQ3SMRnXZVzWZl3GZm3Wpmme5rme6/uu7/tu7/u/7/u+7/q977uup2qaZVmWpknWIVmDNFjGJFzCJEzCJEzCJEzCJA3Tpa7rdm7Xep3Xep3Xep3b",
"ep3Xaa3rtV7ndV6r+q6ruq7r//7v+1+HNFjDNR3TZU2HNA2TMF3CNAnTIA3SIQ3SIA3SIQ2XMRnTMRnXMR2TMU3CdEzSMEmTNA3SNE3XNE2TNE3TeE3TNE7jNZ73fp+jeE7jOY3ndI7ndE7jKI7jOJ7jOZr3eY/3uev/v0qiPd/3vu/7vd/7vd/3fd7mfd7nfI/zPd7zeI/3OI/zOI/3ON7jOU7TZGSd57Ve6rVeq7Ve53ad23Ve23md23Ve53Ve53Ve53Ve53Ve53Ve53Ve53Ve53ROlyUYx7J83/It3/I92/Mt37M92/Mtz/Ys3/Jsz/Ysz/Isz/Io3/It37Msi6D9q2rqdlrXdU3GdA3TMU3SMUnTcE3CJFzDdA2TNA3SMUmDNEjDJEyDNA3SJFyDNViDdViHth3WZlzKpm3qpnqa6/p+67e+7/r+//u+7/u+7/uum2mapmmHql2GdAmXcFnWJEzCJEzCJEzCJEzCNEiTtn7rqZ3rdW7ndW7ntV7n",
"dV7rtZ7baV3ntZ3Xuq7ru77r+7//+6+TNU2DNFjTMAnTNVjTJUyTMQmXMAmTMA3WcAnTcAnXdFzGdR2XcFnDNVjDJE3HJB3TZE2TNE3SNEnTNE3SNI2TeI3TeO73eZ7jNY7nNJ7TOE7jOI7neI7nOY7nfd/nfN77vu//fwniPJ/7fp/7vd73fd73fd/3fd/yec/mPI/zOc/jPM7jOI/jPI7jOE7TdGSd13qu27md23mt17md13qd17mZ13lp53Wt13mZ13md13md1nmd13md1zmd13lN5xQcy7I92rd83/It3/I927M9y7d8y7N8y7M8y7N8y7N8y7M8y7M8y/IsW6C9q66beV2XNV3TJV2TNVzTNFyDdU3XMEmDNEjHcEnDNFzDZEzSMUnHJFyDNUjDJUzGdQ3WpW3WpV2atWmap3mu5vau7/utr/v+7/++3/u+7/uu5mqaZV2apRrWIR2SZFyXIA3SJEzCJEzCNAmTNA3Wuq7rtq7XuZ3Wep3beZ3b",
"eV3ndZ3XdV7ndV7ndV3auq7r+r6/+6vHdEmXdg6Wuq7WIE3GNAnTIA3TNFjTIA3SIB2TMR3WYR2XdVjXcR2XdA3XdEyTME3TdE3XNU3TNE3TNE3XOE3jNE7jad/rPU7nOJ7TeI7TeIrndI7jOZ7jeJ/3fc7nvu/7vu/7f07mfM/7ve/3fd/nfd/2ed/nfc7nPZ/zOZ/zOI/zKM7jfI7zOc7nOE7TJGStp3Vu53Zu57Ve53Ze63Va63Ve53Ve53Va53Ve53Wd13md13ld53VO53Ve5zWdlyVYx7J8y7d8y7d8y7dsz/Ys3/IszvYsz/Itz/Ysz/Isz/Ys3/Isz7csi2D966qXelnXdVnXNR3TNQnTMUnTdAmTNUzDNA2TNEyTMUmDNA2TMAmTcA3SIB2TdEjXYF2XsW2XcSmXtmmb5mmu57q+27u+3/q+//u+7vZ+6/uum2mapmnW5V6WZU3GdBnSYA3SIA3SIF3CJEyDNEjru77rul7rdV7ntV7ntV7n",
"dV7ndW7ndW7ndV7rdW7ntr7rq/7v+2+TdFzq/67v//7veknTMV3CdEmHNFmDNUiTcEmHdFyHdVzHdi2XcR3XcUmXMEnDNUnTJE2TNE3TOF3jNJnjNF7jNJ7Tvd7nKZ7jNU7nOInnOZ7jOJ7jeI63eY/jee+7vu/7vv//fwnyPN73ft/7vd/3fd73fZ/zPZ/zfM7zOI/zOI/zeI/jPM7jOI7jOE7TdGSd13qt17md23mt13lt57Wd13Vu57Ve53Ve13md13md13md13mN13mZ1zmd1niN1xQcy7It3/It3/I92/Mtz/Zsz/It3/Is3/Isz/Is3/Isz/Isz/Itz7IsS2G9u6qbeZ3XNV2TdE3XdE2TMB3TNUzDNBnTZEzTcAnTNEjXIB3TNVzCJA3XZEzCNVzCdUjHZW3KdVnbpm2au7maq/m+7/ut7/f+//uu7/u97/uu6qmaZl2G5RrWYEiHNEiDNEiDdEiDNEzCJEzSMR3quq3qul6ndm7ndV7rZV7r",
"eZ3beZ3XdV7XuZ2XeZ3Xqa7vur7/+56XNWnru77v7/7vfx7TJUyXMA3TIA3TJEzCNUzCNRnXpW3apm3atlmHdR3TNVzTdA3SNE3TNF3TJE3TNJ3jNI3TOI3mfp/neI7nOJ7jeI7naI7jOZ7jed7nPd67ve/3fu/7/v//f0nmfM/7qd/nfd7mfd/nfc73Od/jPc7jPc7jPM7jOI/zOI7jfI7jOU3TJGSd13mt53Ze57Ve13qd13md13md13md13md53Ve53Ve53Ve53Re53Re43Ve53Ve4yUZx7J8y7d8y7dsz7Y827M9y7c8y7M9y6M8y7csz7J8y/Is3/Isz/YsS2H9q6raelnXZU3XMVnTNUzDNU2TMF3SNEzSME2HNE2TMQ3SMUmDNAnTdEiXME2HdEiXcF3WYX2XcmmHtWmb5mme67m+3/p+67u+//++66d+7/uu62aaplnapV6CdQmXYA3WIA3SIE3CNUmDNAnTIE3Wu67bpV7rdV7nZq3XuZ3X",
"dV7XeV3ndV7mdZ3XdV7nta7ru77v+qrve63ru77q//6vvx7SdE3CdAmTNUzGdA3SYB2XcV3G+77v+77v+27WdVzWNFmTNE3TNE3TZE7TNE3jNF7TOE3jNZ73vY7nOE7ndI7TOZ7jOZ7jOd7nPZ/zue/7vt/7vu/7v+//f03iPJ/3fd/3fd/3fd73fJ/zPd7zOJ/zOI/yeI/zOM7nOI/nKI7jOE7TNGSd57Ve53Zu53Ze53Ve63Vu53Ve53Ve53Ve13md13md1jmd13mZ13md1zmd0zldlyQYx7It3/It3/Itz/Zsz/Is37J8y/Isy7csz/Jsz/Isz/Ysy7M9y7Msm1G8u6rbaV3nNV3SNV2DdE3TdEzTNA3TMU3HJA3TdEzDNF3DJFzTMU3GNEzCJVzScEnHJR3XdWnbZW3Wpm3aprqe6rm+6/uu3/v+//u+3/q97/u+2mmapV2W5VrWIV3CJA2SNFiDNEiDNAjTIE3CNA2Ttq7beZ3XuV3rdV6TdU2C",
"uV2ndV7mtV7ndV7ndV7beanvuv6v+77v+q7v+q7v+/7v/66rdUjXME3DNEiTMBnTNUjTYR2b+76u67ru67rbdV3HdEzDdEzTcEnTOU3TOE2TNE3jJF7jON3nPp7ieJ7jOJnjOY7nOJ6jPd7jbd76ft/3ve/7vq+7vu//f0niPd/3fd73ed/nfd/jPd7yOc/jPc7zOI/zOI/jPI7zOI7jOI7nOE3TJGRd53We2nmd13mt17mdl3md17md13md13md13md13md03md1zmd53Se03le53We0ylYx7I827J8y7c826M8y/Zsy7M8y7Nsz7J8y7Msz7Y8y7M8y6Msz7YsS2D9q6qrtV6XdV3XdE3TNU2HNF3CNVzCNAnTcEnHJEzWIA3SNA3SYA2TMBnTNEyHdA3WdEiHdWibdhnbtWmbp7mup7q+7/Z+6/u+//+/6/du7/uu66maZmnWph7WIQmXcAnXIA3SIA3SIE2TMA3TJEjTpq7ndW7ndl7nNQ3SNEjT",
"dV7ndl7XeZ3Xel3rdZ3Xea3ru77/+7/vu7rr++7v//rv7/7vfk3WZA3WJB2TME3CZFyHdR3a+7rf+37u677Ldl3WdE3WNEnTNU3TOU2TNE3TNE7TOY3jZO/3OZ7jNYrnOJ7jOZ7jec7neJ/2vu/3ve/7vu/7vu/7vu/7fgnyPN73fd/3fZ/3Pd73fI/zfM7jPI/jPc7jOM7jeI/jOI/jeI7jOE7TcGSd53qt17md1nmd13md13md12md13md13md12md13md1zmd43Ve53VO5zWe13hNpyQYx7Itz/Ys2/Jsy/Zsy7Msz7Zsz/Ysz/Isy/Yoy7Msz7I92/Jsz/Isi1Gs+6rbeZ3XNV3TNV3DdEzTNUzTJE3TdV2TNUzTNV3TdEzXYE3TNEzWdEzCJVzScEnHZF3XcWnbdW3Wpm3a5r2u67q+7/uu3/u+//u+7/Z+7/u+m2maZl2GplrCJR2SNEjCJEzCJEyDNEiDNFjCZQ3Wum3mdl7XuZ3XJUjDJA2T",
"eZ3XeZ3beZ3XdV7ndV7rdZ3v6v7v+q77+7/v+q7v//7v//7vv17XMF3DNEjDZA3WcA3WcW3b+76u97qv966bdh3XdEzDNB2TdE3SOU3TNF3jdE3jNE7jud7nOY7neI7ndI7neI7nPd7jfe73ft/7ve/7vur7vu/7vt7mfU3mPI/3fZ/3ed/nfM/nfM73OI/3OM7yOI/zOI/zOM6jOY7nOI7jOE3TNFSd53Ve53Ve53Ze6nVe53Ve53Ve53Ve5nVe53Ve53Re43md1nlO53id53VO5zWe0yUZx7Fsy7dsz7I927Ms36I927M8y7I8y7I9y7M8y7M827Msz/Isz7Ysi2H8r67qZl7WdV3SNVnTJV2XNE3HdEzHJF3XdQ3WNUzHJA3TNEzDJR3TME2XME3HdA3WNVzGZW3bpVzapW3aqrmu6rm+n/q976f+//++2/ut7/uq66maZmmXdhnWZEzGZEzGJFzSIE3CJA2TNA3Wul7rdZ7XuZ3beZ2XdE2TMA3S",
"dV7XeZ3Xea3XeZ3WuV3ndW7u/66ruq7a+q7v/77++7/++7/++1/SJU3SNR2TMA2XdBnXZWza63rv637u677bcl3XIV3TNU3TNU3TNJnTNE3TNE7jNU7ned+neI3jOZ7jeI7nfMr3eJ/7vt/7va/7vu/7fu/7vu/nPZ/3fUnifN/3ed/3Pd7zOZ/zOJ/zOMvjPI/jPI73OI7jOI7jPI7jeI7nOE3TIGSd17le63Ve53Ve53Ve53Ve53Ve53Ve53Ve53VO53md1zmd13id13lOp3md53Re4xUcx7Is37I827Msz7Z8y/Isy/Ity7dsz/Isy7Itz7Ysy7M82/Jsy7MsmxG9q67aeZ3XOV3TNV3TNV3XcE3SNA3TNEzSdV7XdE3TNVzSJV2TME3WYA3TZEzSIV3TYV3XcXmbtV3bpm2at7qe67q+6/tu7/v+//u+7/Zu7/tuq2mapV2WZl2WMUmDNEiTMAmTMAmTMB3SME3aup3Xup3beV3ndqnXdU3CNAnT",
"dW7ndZ3XdV7ndW7XeZ3Xta7ru67ruq7rtq6r+v/v//7v7/7vr17TNVzHJEzSNV3CdEzXcW3b+7qv97rv+7rbth3XdE3XIE3TNF3TNJ3TNI3TeE3jdI6jfp/jeI7nOJ7jOd7jOZ/nre+7fu/3vu/7vur7ve/7fdrjfd7nPkniPI/3bd7nfJ/3fM7yOc/jPM7jPI7zOM7jOIvzOI/jOJ7jOI7jOE3TNGSd53md13md23md13md13md13md13md13mZ03le5jVe4nWO13mN53Re53SO12mN1yhYx7Ity/ZsyvIt2/Isy7cs27Msz7I8y7Ys27M8y/Ioz7Ity7M8y7MsixG8+6rruZ3XdV3XdE3XNV3WNB3TcE2DNF3TdF3nNVjXdV7XNUjHdA3TNEzWMB2TNVyDdQ2XtW3bZW3atWnb6nmq6/q+77e+3/q+//tu7/Z+7/uu26mapVnaZQmXZEyGNRmTMQmTMQ3SMEnDJA3qel3qdV7XZF3aeZ3XNAnTIA2T",
"eZ3XuZ3XeZ3XeZ3Xea3Xqq7rv67rtp7bum7rtv6v//rv//6v/07WNV3TdEzDJEzXYB3WtWza+37u677u677bdl3XdU3TNV3TNE3TNE3TNU7XNE7nNE77fY7nOZ7jOZ7jOZ/mfd77vu/3ve/r/u/7fu/3fp/jOZ/3OZ/3fQnyPN73Pd/zOc/nPJ/zPM7jPc7jfM7jPI7jPI7nOI7jOI7jOI7jOE3TMGSd52We17md13md13mdl3le53md53We13le5zWe13md5zVe53ha5zmd53Ve4zmdkxkYx7Fsz7It37Isz7Ys37J8y7J8y/Isy7M8y/Jsy7Nsz/Is37Itz7Ysi1X8r67aap3XKV3TdU3XdE3XdE3SNUnXNEzDNFnXdV3bem3ndl3TNFjTIV3DZE3DJV3WdFjXYX2Xdm3Xpm2at7qu5/q+2/u+7/v+//u62/ut77uupmmadmmqZV3GJV3CJEzCJA3SJEyTMFnrNVjrtV7TJU3CZJ3Xel2TNEzSIE3C",
"dZ3XeZ3XuZ3Wdl7ndV7nta3rtm7rua7ntq7rurrr+7//67///66XdE2DNU3WdEzGdEzXYW3b+7qv+7rv+77btlzXcA3XNE3TNV3TdE3TNE3TKI3TOJr7fZ7jeI7neI73ec7nve/7fu/7vu//vt/7ve/3OZrzOd7jfc73PkniPI/3Pd7nfJ/zfM7jeI/zOI/jPI7zOM7jOI7jOI7jOY7jeI7TOE3SNCSd13lu53Ve53Ve53Ve53Ve53Vep3Ve53Re43md0zle43WO13md43WO13iO13mN1ygY17Isy/Ysy/Zsy/Ity7Isy7csy7Ity7Ys37I8y7Y8y7Isy7M8y7MsixGs/6rreZ3XdZ2XdE2XNF2TNFzTNEzDNVnTMQ3TdF3ndm7ndl6DNQ3XNEzSMRmTNVzDdV3XtW3Xdm3atqnf6rmu6/q+77t+6/v+7/tu77d+7/teq6maZmmbdUiXcAmTNRmTNEjDJA3WMGnrdq7beg3SIA2TdV7XMAnTIE2DNA3S",
"ea2XeZ2XeZ3Xea3XZV7nda7ruq7rtmrrum7ruq7r//7v//7u///rJVzTdEjDJU3TJR3XdVyb+3rv676v+7rbdl2XNV3TcE3SNE3TNI3XeI3XeI3XeN33OY7nOZ7jOZ7mfO77v+/3uu/7/++7vu/7fY7neI/nfI7nfN7nfQnyOM/3eM/3OI/2OI/zPM7jPM7jOI/jOI/jOI/jOJ7jOI6nOI7jOE3TNWSd53md13md13md13le53mdpzWe13hO53md1zmd53We13he53iN13le5zmd53iN0xUJx7Et27It37Jsz7Jsz/Ysy7J4y7M827Msy7Ity7Nsz/Ysj7Ys37Ism1H8r67qdl7ndU7XNV3TNQ3XdE3XdE3TNEzTNF3TZZ3buZ3buV3TdE3SMV3TdE3HdEmXcV3G5W7Wdmnbpm2q96q+6/ut3/u97/u/7/p+6/up76uupmmapamWdViDNRmTMA3SMBmTME3CZK3rZU3WJE3CNAnTIA2SNEmDNEjDJEyD",
"dV7ndZ3bdV7ndV7ndl7ndl7qdm7nup7rta7ruq7v+r//6//v777/OlnDNV3TNVzCNVzSYW3b+7qr+7qv+r6bdl3XdE3XNE3XdE3WeE3TNE7jdE7jeO7naJ6jeI7neN7nvv//fuv7vv//vu/7vd/nOZvzOZ7jOZ/zOd7nPQn2OI/3Pd7jPd7zOI/zOI/yOI/jPI7yeI7jOI7jOI7jOI7jOI3TOE3DNBSe13le53mZ13md53Ve53We13le53md1zmd43We0yle43mZ43We4zWeo3We03mNlygYx7Isy/Ysy7Iti7Ysy7Jsy7csy7Ity/Jsy7M8y/Isy/Jsy/Isy7csixGs/6qrup7WeV3jdU3XdF3TNU3TMF2DNV3TJUzXdm7Xdm7ndl6XMA3XJF2DNViTMR3XZV3Xtl3btW3auq2f6vq+2/u+7vqu7//+77u97/a+77qZq6napmqXcVnWYE3CJQ3WJEyTMAmTtV7WNEjTMAnTJEzSJEyTMA2TNA3SJEzS",
"dV7ndl7ndW7XeZnXea3Xea3ruq7buq3rumrrtq7r5v7v//7v///vOl3TJVzDdE3HZA3XdR3b+77u+77v+67btV3XcE2TNV3TNE3TNI3WOZ3TOY3ndN/neI7nOZ6jfd77/u/7vu///+/7uu/7eYrjeI7nOI/neIrnfN7nfQniPM73eM/zOI/zOI/zOI/jPM7jOI/jOI/jOI7jOI6jOI7TOI7jNE3TNGSd53md13le53md13le53md03mN1zle52le53id53WO1zle53iN53mN13he53hO4xUJx7Et27It27Nsz7I927I8y7Jsz7Isy7Isz7Ys27Jsz7Isz7Y8y7IoixW8/+rruZ3ndV7XNV7TNU3XNB3WdE3TNEzDdE3XtV7ruZ3btV7XdE3DNQ3XdE3XdUnHdV2btm2Xtl3b5nqv67pu76u92/u97/u/7/q92/u977qaqmmWql3WJUyHdAmTMEmDNA3SYF3XNAiTME3CJA2TMA3SMEnDJA3SMEnDNAnT",
"dW7ndV7rdV7ntV7ndZ3XeZ3buZnruV7rdq7ruq7rur7///qv/77+OljTNV2TNVzSMV3TcVnXpr3ru37rq23Xdl3XdE3XNE3XdJ7XdE7TOUnnNJ7jqd/neI7neJ73vu/7v+/6////vu/7vp/3OZ/3eI7jOZ7jOM7neI/3PkniPM7nbI/3eM/jfM7jPI7zOI7zOI7zOI7jOI7jOI7jOI3jOE7jOE3TNBSd43me53Ve53We1nmd1zmd53We53WO13iN5yWe0zmd53Se03lepzWe5zWe4zmd0xgY27Fsz7J8y7Ity7Ysy7Mty7Ysy7Z8y7dsyrItz/Isy7J8y/Jsy7csixGo/7+qam7ndV7jdU3XdE3XdE3TdE3XNVnTNU3Xeq3Xel3rtV7TNVzSNVnTJVyDNVyXdV3bulnbtW3atmqr6+qu7/u+3/u+7/+ur7e+37v+r3aupmmqZlmXcVnSJUzWdAnXIA3WdE2DNEjTNEjTME3CJE2DNA3SMEnDJA2TMA3S",
"eZ3XeZ3XeZ3XeV3rdW7ntV7qum7ruq7rum7ruq3ru77++7//+7//Jl3XdE3XdE3XNR3XdFzXtV3Kpl3LtV3bZV3XNV3TdFyTdU7TOV3jdI7TOZ3TvY+jeZ7jfev7ve///v/////7vur7ftrnfY7jOJ7jOJrjOZ7jOdrnPQnyOI/zPc7jPM7jPM7jOI/zOI/jOI/jOI7iOI7jOI7jOI7TOI3jdE3TNGSd53Ve53md13md53Wep3le4zmd02md53Ve43md53he43lO5zme43lO53lep3ROoyQFx7Es27Ity7Y827Jsy7Ys27Msy7Isy7I8y/Is27I927Msy7csz7IsmxFA2v/uup7reZ3XdV6TNV2TNV3TNUzScE3DdAnXem3qdm7ndp2XdE3HdA3XdF3SdR3Xdm3bdm3bpq2f+rmu67q+7/Zu7/q+/vu+3/ut7/a+62qqpmrupRmXdEiHNBmTMA3SNFjTIAmTNEzCJA2TNFjTMAnTJEyTNEzSMEmDNAnT",
"ea3XuZ3Xeq3Xep3XeZnbeZ3rdq7ndm7rta7ruq7buq7///7u//7+dU3XdAnXdEzWNVmDdV3XcW3XtV3bdR3XdV3XdUjTNZ3ndE3mNJ3TOZ3TOY7nfp7jOd7nvp/7/v/+/+///+/7vu/neI/nOIrjOY7ieI7jOJ7jeJ/3fUnlPN7zOI/zPM7jPM7jPM7jOI6jOI7jOI7jOI6jOI7jOI3jOE7jOE3DNBSd43iZ53Ve53le53mN1zmd13le53iO13iO5zWe03mN5zWe53RO53Se4zWe0zlO5xQYx7Eti7Ys27Ity7Zsy7Ioy7Is2/Ity7Ys27ItyrMsy7J8y/Isy7ItiwFFQPW/v6rneZ3WeE3XdE3XdE3XNF3TNU3XNF3Wuq3Xup3buW3XJV3TdEnXJV3HdFnXpa2bdm3bumnv5n7u6/q+77u+3/u+7/++27t+7/u/p3qqpqmadVmXMVmDdEjDJUzSIE2DNEzTIE2DNEzSME3CJE2DNA3SMAnTIA3SNEzS",
"dV6ndV7ndVrndV7rep3Xua7rua3ruq7rum7ruq3v+vrv7/7v7/7rJV3XcF3TJV3DdU3XdEzGdR3XdlyHdV3XdV3XeV3TdZnbNF3jNV7TOY3ndI7mfo7neOv7vu///+//////vu/7fo7jOY7jOZ7jOJ7jOY7neI73eN73OgniPI/zOY/zOIvzOI/jPI7jPM7jOI7jOI7jOI7jeI3TOI7TOI6TOE3TNBSd43lO53me1zmd13he53me4zWe13md43Ve43mN5zme13he42me5zmd5jme5zROohQYx7Fsy/Ity7cs2/Is27It27I9y7Jsy7Nsy7Ms27I927Isy7Z8y7MsixXUJVTtv67reV7ndZ3TNV3TNU3XdE3TMV3DNV3req3bum3qdZ3bNV3TMV3DdU3XdV3btW3Xtm7btq3e+rqu6/q+2/u96/v+//qt7/eu3vuqp2qa6mqWdViTNVjTJUzSJB2TdEzSMAmTNEjTIB2TNEzTMBnTJFyTNEzSNEzWIE2D",
"ep3buZ3bea3XuZ3Xul7rtV7rtq7bua3ntq7rurrb+v7v/67v//7XdV2TNV3TNV3TNV3HNV3XdF3XdV3XdR3XdV3XdV3Xda6ndZ7XNV7jNV7jOZ77fZr3vq/3uv/7/////u/7vu/nOZrjOIrnOI7TOI3TOI7jOY7jOZ/nJEjyOI/zPM7jPM7jPI6zOI7zOI7jOI/jOI7jOI7jOI7jOE7jOI3jNE3TNBSZ4zWe13md43We53We53RO53le4zme1zme1zme13id42mO5zWe03mO13he43iNkwQY13Fsy7Ys27Ity7Zsy7J8y7Jsy7Ysy7Ysy7Zsz7Isy7M927Msy7IdiwHZdQhV/6/qel7nNV7XeF3TNV3SNU3XNF3TNF3bum7rum7ndm3ndVzTdU3WdB2XdV3bum3Xdmnrpn6r536u6/u+77u+7/u+7/e+37t+77+e6mmqt2nWZVmHdAmXMF2DNUzSMEnDZE2TMU2DNE3SMEmDNE3SMEnDJA2TMUnDNAnT",
"dV3ndV7ndl7ndl6nep3auq7ruV7rqq7rqm7rtr6r+/7v/77++6vXNV3XdF3XdFyTcU3WdEjXMRnXdVzXMV3TNV3XdZ3XdZ3rOU3jNV7jOZ7XaJ77ee/7vu/7/v///+//v+77vprjeJ/jeI7TOJ3jdI7jNZ6jeJ7jfZ6CZAniPM7jPM7jPM7jOI/jPM7jOM7jOI7jOI7jOE7jNE7jJI7TOE7jNE3DNQiM53ie43le52lO5zle53mdp3SO5zVe43mN53id4nmO1zmd53iO53ie5zmdozRKZxRYx7Es27Ity7Zsy7Ity7Ys27Isy/Ity7I9y7Isy/Zsy7Isy7I927IsVwHZcV1C5f/raZ7XeV3jNV3TNV3TdEzTZE3XdE3rpa7rtp3bdW7XeUnXZB3XdVnXtW3qdm3rtm7b+qmf+6qu77u+2/u97/uv77u96/eu76qupmquZlmXcUmXMVmDdAnTJEyHNA2XNAzSNEjTIA3TZEzTIA2TNEzSMFnTMA2TNFyT",
"NVnndm7mdV7ntV7rtW7ndW7ntq7rtp7buq7ruv7v+/6v/77vel3WdUnXNV3SdU3XNR3TNR3XdE3XdE3XdE2XdE3XdFnneq3rdF3XeInXeI3nOZ77vu/rfu7////////7vu/7OY73OY7jOI3jNI6TOI3TOI7nOJ6jfQ6SNUmmOI/zOIvzOI/jPI7zOI7iOI7jOI7jOI7jOI7jOI7jOI3jOI3jNE3TNAVJp3RO53Se03md43We0zme03mek3me5ymelzme53id43mO5zWe13mN13iO13iNUwQFxnEdy7It27Ity7Ys27Jsy7It27Jsy7Ys27I927Isy7dsi7csy7IcWxCVdV2XkPrrep7XOZ3XNV7XdE3TNV3TNQ3XNFjTdV3btV7XdV7rdV3XdV3TNV3Xtq3rpm7Xtm2rt7qv67qu7/t+7/u+6vu+7/a+7/a+72qupqmaplnWZR3WZEzWNFiTcEnTJFzSMEnTIA3SMUmDNA3SNUnDJA2TNEyDNEnXMEnX",
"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",
"tV7nZl7rtV7ndl7rda7ndl7ruZ3rtV7rtW7r+67rul7r+r/vqq7r+v7v77+/+7/uv1rXdV3XZU3XdV3XeV3XdV3ndV3npa7/uq7nup7r/v/////7/+vreZ7neE7ndE7jNU7TOZ3TdE3jNI3TNE3nNF7jNN6TUInndJ7nuZ6TIETSOE3jNI3TNEnTNE7TOEnTNE2TNE2TNE3TNE3TJU3TNAmCEFiCdEzHdR3TYQlBUBRFkmSJlmRKUiRFkRVFURRFQQRFQQRFARRBARRBEQABEBRBIRiCIViDcRmCUAhBEAQBUABFQARFQBQBEQREQAAFQAQEUBBAARBAAASFZW3rdq7bdV3CNVzXNaT6ep7XeZ7XeZ3TeUnXdE7XOV3jdV7rta7nuq3ruv7vu27rum7rq37v+76u7/u+7/u+7/v+7/u+7/a+7/uq56qa6mqapV3WZl2XdEmTNUjTJEyXMAmTdF3u767u627WJE3HNEmTNEyDdEmTNF3XdU6TdZ7XuZ3b",
"eq3ndq7Xea3XuZ3Xep3buV7ndl7rtZ6buZ3ru67buq3rtrrruq3bur7/+7////7/el3XdV3XdV3XdV3XZV3XdV3XdV7X+q/req7reu7q///////vvq+nOV7jNV7jNF7TOFnjNE3TOU3TNV3jNE7idI7jOZ6TYE7XeJ3neq6nIASVJE7TKE3TOI3TNE3TNE3TNE3TNU3TNU3TNU3SNAmSEARBIAjSMRmTcAiGIBiCEQRBFBRBEQRFUBVFEVRFVUSFUBmVYVmFZVmWZVmWZW3apV3XpV3btV3bdW3XemnrtWnbpV2btV3atVmbdWnWZVmWdVmWZVmWZVmWdq3rtl7rtm7XdR3XdB3XNaj+eZ7nOZ3jNV7nOZ3XeF3jdV7XaZ2nem7rup7a+q/r+q7au67f+r6u6vq/77u+7/u+7/uv7/p67/e+/3quqmmuqlmXdVnWpV3CJVyDdA3WcEnDZF3TYb3v677uq17TcE3SdEzXYE3TNEzXJFzXNV3Tua3req7n",
"Za3XuZ3Xap2rdW7neq3XuZ3bea3Xem7neq3bu67qup7buq7buq7ruq3q+7/++7u/u1nrdV3XdV2XdV3XdV3XdV7ndm3+u67quq7nuq7/v////+//fp7nOZ7jOY3XeE3jNE3TOU3TOU3SNI3TdE3XOI3XOJ6DJJ3TNZ3nuZ/neQlBIFniNF7jNE3TOE3TNE2TdEmSJEmCJERCFARCEBRBUAmWdEmXdFnXZV3XdVmntVrrpl7qpV7qdm7ntm7btW7bul3btW3Xtm3btq3btl7bdm7rdq7rup3rul7rtZ3buq3buq3buq3bem3btl3btm3btm3btm3btm3Xtm6Xuq7rel2XcU3XcE3XOUj+fprneZ7nZF7jNV7jdY3XNV7nea7ntp7rpq7//67uur3rur3q+77u6/++7/u+6/uu//u+7/e+6/uuq7mqprqrplmbZV3WJV3WZE3SMUmTNA2XNA3StK7uuq7beg3SJU3XNA3SNFnTJV3SNU2TdE3Wdq7ruW7r",
"dV3meq3XuZ3Xep3buV7ruZ3rtZ7Xep3buZ3r+m7ntmrrua3ruqnrtq7v//7v//7vv66XdV3XdV3XdV3XdV3ntV3bqf7vum7neq7rrv/////rv/7raZ7TeY3XdE7TKE3XNE7nNE3TJE3TNF3SOI3jdI7jaE5CdU7TKZ3nuq/reZ6TEARBJESSJUlCEAVREAWREAlCJVRSJVmWZJnmZZ7neZ7neZ7nep7ruZ7ruq7ruq7ruq7ruq7ruq7ruq7quq6ruq7quq7rum7ruq7ruq7ruq7rum7ruq7buq7ruq7rtq7ruq7rtq7buq7rtq7buq7ruq7ruq7ruq7ruq7vuq7XZV3XdEzHZA3XdQn9vp7neZ7XeY7XeY3XeJ3TeZ7ntZ7rua7r+r/rqq7v+q7r+67v667+7/uu7/u+7vu/7/t+7/p+77+qq2qe6mqWdVnWZV3WYQ3WMBmTdA3WYE3CdEyXta7XZUzWJV3TMB3SZE3TNUyDNA3XZF3TNU3Xuq7bup7r",
"dV7Xea3ndl7rtZ7beanndq7Xem7ndm7ndq7bu67rtp7buq7bum7ruq7r+ru/+7v/6//btVrXdV3XdV3XtV3btV3q+67rdq7ruq7r+v///+/v/q/7eZ7jOV7jOZnTdU7jdE3TOE3TOV3jNY3TNU3nNE7neE6SNU7XdE2nue73fq7neVqSJRlSYEmWZVnWaZ2neZrneZ7neZ7nfZ7neZ7neq7ruq7ruq77uq7ruq/rur/ruq7ru67rumrruq7ruq3buq3bum3bdqnXdm3btV3XdVnXZV2XdV3WdVmXdV2XdV3WdV3XdV3XdV3XdV3XdV3bdW3XtV3Xdm3ndm7ndV3WdR3TMR3TMV3TNQ2qf97neZ7jOV7neI3XOV7meZ3ruZ7ruq7qv67r+q7ru67v+r7v6//+7/u+7/q+7/++7/uu7/v+r7qu5mqqqm2atVmXZR3WJV3SJU3XIB2TNA2TNUnXdVmXNE3DdEzXZE3TNF3DJE3XdE3SdU3XNF3quq6rul7r",
"dW7ndm7ntV7ndl7rtV7ndlrrtV7rea3XuZ3qu27rua3rtqrruq7rtm7r+/7v//7/+6/Xdm3XZm3btV3bda3Xtq7/u67bup7ruqr/////+u6vvt7rfV7jdU7nNI3XNE3XNE3XdEnTNE3TNE3TOJ3TeI7jeQ6COV3jNJ3Tea77ut/rea/net7nep73eZ/3uZ7neu7rve7rvq/7+u//vv/7v+/7vu77uq/req6nuq7ndl6ruV3mdWnXdV2XdV3XdV3XdV3XdVnXdV3XdV3XdV3XcV3HdV3XdV3XdEzHdFzTNVzHdVzXcV3GdVzXdV3XdVzTdU3XdVnXZF2XdU3WdR3TMU3HdEnXNE3XdA6mv57neZ7XeY3ndZ7jdZ7neZ7ruZ7ruv77uq7rur7ru77r676u//u+7/u+r/v+7/u+6/u+7/uu66maq6maZlmXZV3WdUmTMR2TcAmTNE3CNVjvdU2DNEzSMVmTNUnDNF3CJU3SNQ3WdU3XdV3TNW3ruqrruZ7r",
"uZ3XZW7ndVnrdW7ntZ7buZ3rtZ6Xeq3ndm7ru5rrtq7buV7rtm7ruq7r+r7++7/+67+buV3XtW7Xdl3Xtl3b6v7vum7ruW7ruv7////v/u7reer3Op7nOJ3TNV7TeE3jNE3TeU7TNU3TNE3XNE7jNE7nOA6ROU3TNV3TNZnrvv/7vu7nvq/rve7rvu7rvu/7vu/7vu/7vu7rvp7ruZ7meZmXeZ3WdVrnZF3XdV3XdV3XdV3XdV3XdV3bdW3XdVnXdV3XdV3XdV3XdV3XdR3XdV3XdQ3XNV3DNR3TNR3TMV3TcEnDNQ3XdEnHdEjHdAnXcBnTMV3TdU3TMR3XcE3XdA3XNEzDNVzTdE2Wv5/3eZ7neJ7jOV7meZ3nuZ7rua6rv6/ruq7v+q7v+r7uu/q///u+77u+7/u/7/q+7/q+77qqq3qqprqrpl3aZV3WJR3WdEmTNU3XZEyXdF3XZEzWdE3XNE3XNF3TJUzTNF3DdE3XdVnXdU3WNKn7u67rdm7n",
"tZ7rdZnbeV2Xem7neq3ndm7neq3Xem7neq3r+27rem7ruq3ruq7rpm7r+/7v77////7XtZ3bul2btW2Xem3q/77rtq7buq3q+7///67/+q/nee7rfV6jdU7jNU3jNU3TdE3SdU7nNF3jdI3TdI3WeI7jeQnRNV3TdE3jdE7nZa77/+//vv/7vu/rvu7req7ruV7ndVrXaZ3TeZ3TdU3XdV7TNV3TeU3XNV3TdV3XZV3XdV3XdV3XZV3XdV3Xdl3Xdl3XdV3XtV3Xdl3XdV2TMV3DNV3TcQ3XdEzXcE3HdA3XdEzXYE3DNVzDdEzDNVzTMU3XdEzDNVzDNU3TNVzDdEzCNR3SNEnXeE7Wv5/neZ7neV7neZ7neZ7nea6nuv//uqrruqrr+q7v+66v//++7/uu7/v+//++7/t+7/u+u7qupmqq62qWdVmXdVmXcEmTMQnXIB3SNFnXNUnSNE3DJB3SZEzCdAnTdE3WcEnXJF3TNU3TdE3TNV3uuq7ruZ7r",
"eq3Xel7WtZ7XuZ3auZ3buZ7buZ3rtV7rtW7rur6rtq7mtq7rtmrruq7rur7r//7v7/6bdm3bdm3rdm7Xtr7/u27rtm7ruq7r////6q//up7Wee73eo7ndE6nNF7TNE3XNI3TdE7TNE3TNEnnNE7TOJ3jOQnlNE3WNF3TNU3XeJ3XaZ6nep7meZnXaU6ndE7jNV3jdU3nNF3SNU3WeE3XNF3TNV3TNV3TdE3XdE3XdF3XdV3ndV3ndl3XdV3WdV3XZV3WZV3WZV3WZF3GZV3XdV3XdFzCNV3TMR3TMR3ScA3TMQ3XMB3TMQ3TNUzXMF2DdA2XMA3XNEzTcA3XME2XMF3TNEzXdE3XdE6Tv+/nfZrnOZrnOZ7neZ7neqr7/+/rvq7rur7ru76v+vr/7/u/7/u+7/v/77u+77u+7/uq66qaqrnuqlnaZV3WZV3SZU3GdE3SJU2DdEzSIF3DNViTNU3DNU2TMU3TJU3XNE3SNUyXNF3TJU3XJK3vuq6rem7n",
"uZ3buZ3ruV3rtZ7buV7rtV7ruZ3buZ2bul7rtq7v+q7bul7ruq7r9q7f6q7u+7v/+6/buW3Xpm7Xtm3b+v7vum7ruq3qtv7/+7/r+67/al7neZ77fV7jNV7TNZ3TNUnTNE3XNE2XNE3XOE3TdI3nNI7jOQnSNU3TNU3TdE3TNV3jdV3jNV3TNU7jNF3TNV3TZE6TNU3XdE3TdE3TNU3XdE3TdE3WdE3XdE2XNV3XdF3ndV2XdVmDZV2WZVmXaZmWtVraqV3WZlmbZVmXJBzSdV3XcE3XcA3WNFzSMF3DJQ3WIF2DdEyTMF3CZA2TdEzDNUzDNVnDdE3HNE3DJQ3TNUzDNU3DNE3TdU6Wv5/nfZ7neZ7jeZ7nea7nuv//vqrruu7r+q/v/r7/7//+7/u+//v///++7/u+7/v+/7qu6qmq56qaZl3WZV3WJR3WNFjTJFyDNFzSNE3HdE3SNE3DNVmTNFzTdEnHNFzTdEzXNFnTNUnXdE3TdKjru67req3n",
"uZ3rtV7rtZ7buV7rtV7quZ3rtV7ruZ3rtZ7bea3r+67quq3rtm7ruq7rt77r+/6v/57atm7rtq3buq3u+7/btm7rtq7b6r/v/+7vu7/reZ3XeZ76eZrTOZ3TeE3TNF3TdE3TdE3TdE7TNU3nNE7TOZ3jOUjVNF3TNE3XNF3TNE3XNE7XeE3ndE3XdE3TOE3XNF3TNE3TNE3XNF3TNFnTNE3SNU3TNF3TMVnTdU3XdV2TdVmWtarr/u7/////////////////////////+6+XZQiSdR3XdEzTMQ3XcA3TNFzDNEzHNAnTMQ3XMA3XMA3SNFjTNEyTMA3SNFjTNF3DNF2TNFzTNV3TeF6Tv6/3ed7nfZ7neZ7nfe76/u/ruu7rvq77u/7r6+7u//u/7/u+7//+r/u+7/u+7/+uq7qaq26qq27mpV3WZV3SdUnXZU2DNQnTJU3DJVzSJA3TIR3SJA3TdEmTNUyTNU3WJF2DNF3TNF3TNE3WNK3vuq7ram7n",
"eq3Xem7ndm7ndm7neq3Xeq3Xeq7Xeq3Xuq3rtV7r+q7rum7ruq7r9m7r+q7v+rv/u27bumnbtm3rtv7/v27buq3buq3r+7//677v+q7WeZ3TeZ73eo7XeE3nNF3TOU3TNE3XNF3SNE3TNE3TdE7jeI7nOAXSNE3DNV3TNE3TNU3TNU3TNE3TNE3TNE3XNEnTNE3TNV3TNE3TNE3TMU3TMR3TcA3XcA3TNV3XdF2XdFnquv//////////////////////////////////////v6+XIF3TNR3TdAnTJEzGNEzSMQnTcA2TNEjDZA3SdEzTMU2DNQ3XNF3TcE3DdEzTNEzDNU3TNI3XeI6T/9/nfZ73ed7nfe6n/v//v+7mvq77ur/rv77+////7/++//u///u/7/uu7/v+r7qu62quqrnuZmmXZVmXdVmXdF3CJFzSdEzSMFnTNE3HdEnXNE3XcE3WMF3DdEnTdEzDdE3TNQ3WdAmXdF3TNanru6rrtZ7r",
"eq3ndm7neq2ntV7rtZ7buV7ruZnbuV7rea3Xaq3Xuq7rtq7qtm7ru67v+r6r+7/vqq3Xtm3rtm6b+//vu6nbqm3rtq7v/77v+r7qu17ndV7ndZ7nfl/jNV7TdU7TNE3XdE2TdE7XNJ3TdE7nNJ2TOY3jOUTmdEzXNA3TMFnTNFnTJE3XNF3TZE3TNU3TNE3TNU3TNE3TNF3DdA3TNE3DNE3XNE3TNV3SNV3TdUyWuv7/////////////////////////////////////////////ewmScEnDNVzDNVzDJFyDNEyXMAnTMQ3WNEzTMAnTJEzDNEzTMA3TNE3TNE2TNV3TNE3SdE3jeJ7T+p/7vd7nfd7naq/7v+/rfu7rvu7rv67/6q////+/7/u+7//u//u+6/u+//u/67qu67qqpq6WZl7adVmXdEmXdEiTNU3DJF2TNU2DNViTNE3CZA3SJA3TJU2XNF3DNUnXJF2TdE3XdE3TNQ3XNF3ruq7rem7n",
"uZ3buV7rtV7req3ndm7ntq7Xeq3rtW7ntl7ndm7rtq7rtm7r+q6vun7q+7rv+7vrtm3rtm7btr3v/7/r9m3btm7rtr7/+77v+77/el3ndV2ndF72ep/SOZ3TNFnTNU3TNE3XdK3rNE3TNE3TOE3jdI7nOQTWNA3TYE3XNEzTNE3TNU3TNEnTNE2TNE3TMU3DNEzHNEzGNEzSNEzSMR2TNEzDZEzHNEzHdF3XYKn//////////////////////////////////////v/7/////////6+XYA3XJEyTME3CNQ3TIQ3TMF3CNA3TIB2TNB3TME3WNEnHNF3SMF3DNE3DNE3TNV3TOE7neI6Tv+/nfp/7uZ/6vv/7vu77uq/7uq/7+q//+///7/++//v///u/7/u+7///r7qqq7qq66uaumnWZVmXdV3WNViTNV3CdEmXMA3ScAnTNE3HdA3XNF3TNV3SMF3TcEmTdE3XME3HNFnTdE3XZE2TNV2S+q7rem7n",
"em7neq3Xeq3ntV7rtV7rem7neq3Xeq3ndl7rtV7rua3quq7bur7b+r6r+//v/77btm7bum3v9v7//67eu67buq3b6r7v/77v+67rZa3XdZ3XdZ7nvZ/XeI3XOZ3TNF3TdE3Tta7rZE3XdInXdI3XOJ3jOUTSNEzTNEzDdE3DdEzTMF3DNA3TMA3TMA3SNEzTNE3TNA3TdE3DNB3TNEzTcEnHNA2TNV3TdU2W+v/////////////////////////////////////////v////v///////OkjSMV3DJVzDJEzCNEzCJEzDJEzSMEnDNEyTNE3DNEzTNE3TNE3TNU3XNE3TNE3jNZ3jeI7T/u/3fu7nve77v+/rvu/nvu7rvu7rv/7////+//v+7//+7/++r/v+7//+77ruq7qu72qqplmndl3WZV3SJV3CdEiTNQnTZE3XJF2TNVmTNUnTJEyXMA3TNQmXNE3XNFyTdE3WdE2HdE3WMF3XJW3ru67rup3r",
"tZ7buZnrtW7ndq6buW7ndq7buV7reqnbua3Xeq3Xum7ruq3ru67v+77v/7q/u2qbtm3r9m6f+///+77fum3rtm3b+77/677v+6/Xdl7XeU3XeJ2Xud/nNV7TOU3XdE3TNE2XdK7rOU3jNE3jNF7jeI7mKFTSNQ3XMF3DNEzXNE3DNA3TdEzTNF3TNE3DNB2TMA2TcE3DNEzTIU3DJA3XNEzTcE3HNFzTMWn///////////////////////////7//6//v////r/7//7/v/7/+7/7/////1/CdEzSMA3SMBmTNFjTMAmTdEzDJA2TNUzDNEzTNE3TNEzXNE3TNE3TNF3TNE7jOI7neI7iv+/rvdv7/+//uu/7vu77vq/7ur+7//////+/7/+///+/7/v+7//+/7uqq6qq6/quqmqXeVmXZV3WJV3SNVnTJU3HNFzSMA3SNEzSMU3TcE2XdE3TdU3WNF3TdEjTJV3XNF3TJV3TNV3Tpq7rtb7r+qrrqV7r",
"eq3Xem7rtZ7rdm7neq3ndm6nuq3ndm7neq3ndm7nZm7rtqrb+q3v+v7v7/7vv77ruq3f+q3v///v6r7vtr3btm7v/77vu77vu17atV3XdVnndV3nea+neE7ndE3XNE7XdE3TdE3qeV7SNU7XdI3TNU7jOQTSNA2TMA2TNA3TMA3TNU3DNA3TMA3TMA3XNEzTNFzDNA2TNEzCNA3TdEyDNEyDNA3TNV3Tpf7///////////////////7/+v/v////+/////7v///vv//7///7v///+/////+XYA3TMEnDJEzTME3CJEzTMA3SNEzTME3SdE3SNEjTJE3TZE2TNE3TNE7jNF7jdI7ieZ+T/+/7/u//vu/7vu/rva/7qu77uv//////7//+//v///v+7/++//v/66quqr6uu6quqp3apV3WdVmXdFnTIR3SNFiTNEnXdEnHZF3TNB3SNVnDNB3SZE3TMU3SNU3XNF3WdAnXdE3XNV3q/77v+v7qu67rtp7r",
"uZ3buZ3beq3WuZ3bua2Xup3buV7rdq7Xul7rZm7rtW7ruq7vumrrq77u//7u7/7/u3rb+/n//7/v926buq3bu63u+77v+77vum3XdV7XeU3XdE7npd/ndZ7TNV7jNV2TNF3TNF3TNZ3XdE3jNF7jeI3nOETWdEzDNUzDNUzScE3DNEjTME3DNEzDNEzTIE3DNAnTMEnDNQ3TMAnTIE3DdAnXcEnXYA2W////////////+//vv7///v///+///u///v/7/+///u7///7vv7//++/v/u/v////KUiHNFzSMAmTMA3TNAmTNEnDJE2DNA3TNEzTNE3TNE3TNE3TNZ3TZI3TOY3iOY7nfY/j/+/6v6+7vq/7vZ/7vu/rvv/r7///7//+//////+/7/++7vu//7qq6q7u6qqrqrnqZm3WZV3WZU3WNVmTNU3WYE3DJV2DNE3SNEzGZE3XJEyXNE3XNFzSZE3HZE3HdF3rdU3XdE2XdK3v+6vv+q/vuq7ruW7n",
"pV7rtV7ruV7rdVnrta7ndq7ntl7ruZ3baq3buV7req3ru37rtr7rtr7v7/7++/+v/67e+v7//3/vu33r9m7fur3v+77v+77vpl3rtV3XdV3ndV3Tee77OZ2TOV3TdE3TNU3TNV3TdE3nNY3XZI3TNZ7jORTSNA3SIE3CNEzHNA3SNEzDNQnTJUyTME3CNEyDNEyTcA3TMAmTNUzGNEyHNEyDNA3TNV3+///////7/6/////7/////7/7/7////7vv/7vv/7v////+u//7v77v/77v/7/+v//fwnSIE2DNAnTIA3SIA3TMA3TNEzTNE3TJE3TNE3TNU3TOE3jNE7jOI3TOI7jOZ7zeI/m////vu/7vu/7uuv7vu77v///////////7/////u///u+//vvr76qu6qqp2rqpr6mdpnXZV3WZF2TNV3CNRnTNUmTNUzTJR3TNV3qNUzWdE3TNVjTZE3TNU3XNF3SZV3XZE3WdE3Xpf2v/76v/77vqq7req3r",
"dW7nul7rdq7Xel3meq3Xem3rua3Xum7nem7nuq3Xum7buq6v+m7r+67v+/7v7/7++7/v////u7rbtm7fuq3a+77v+77v+77bdm3Xdl3XNV3XdE7nde77Pp3XeI3XNF7TdE3XNE3XNEnTdE3TOU3nOJ3jOUTSMA3TcA2TcA3TIA3TcA3SMA3TMA3XNEjDdAnTMQnTNEiDNEzDNEjTIA3SMAnXMBnTcPn////////v////v/7+u7/7u+/vuq/ruq/7uq/ruq/rqq6ruq77u7/7u//v/u//v7///1/CNA3ScE3SNEzSME3SJE2TNE3TNE3TNE3TNE2TNJ3nOZ3TOI3XOF7jOZ7neM7nvZ/7v6/7vu/7vt/7vu/7uuv//v////////////+//+v+7//++7uqq7rqqqnbqq3aqmqXZV3WZV3WNVmTMVnTZE2TcE3XNFnTcE3SJVzXZE3XJU2XNF3TNV3TYE2XdE3XNV3WdF3TdVnTtf7v//rv+7/6u27nuq7X",
"da3Xeq3qtV7rdq7XZV3mtZ7rtZ7aeq3ntq7buZ3rdm6rur3rtr7rur3ru77++7v///r/////+76ftn3r9q3f+r7f+77u967bdq3bdVnXdU3XZV3XdJn7fl7jNV3jJV3jNU3TZE3TNV7TdUrnNJ3TdE7jOQjVdEzCJAjTIA3SMA3TIE3DJEyDNAmTMB3TIA3TIA3TIA3TIB3SIA3TIA2TMU2DNUzTof///////v///v/r/+/ruq7ruq7nuqrruq7quq7quarnep7ruZ7rua77ur/7r/7rv/77+q+TIU3DJA3TIE3DJE3DNEzTME3TJE3TNE3TJE3XeI6TNE7idE7jNI7jeI7jeJ/6vt+r///7v+/7vu/7vu/7/v////////v////////+7/u///q//6ruqq6qumqrdWqnpl7WdVmXdU3WZE3WNB3SNQ3XNF2DdA3SJU3XNE3WdE3XMF3DdE2HNB3SNV3TdU3XdE3XdE3XdE3Xpb//+7//+6/veq7req3r",
"dW7ndm7nup3rtV7XNV2TdVnbeq3Xeq3buV7ruq2Xuq3buq7v+m7v9q7u+77v//6v////7//r627vu63f9m7v+3rv+77v+27atl3Xdl3XdVnXdJ3XeZ37vovXOZ3TNV3TNZ3TNU3XNF3TOV3TOU3neI3nOAXSNEiDNEzGNEjDZEzCNEjDNEjDNEzDJEzCNEiDNEzCJEzGNEiDdEiDNUjDJEzCNFiD6v///6//7/7/u7/7uq7ruZ7WaZ2WdVqXZUmWJVmWZVmWZFmWZVnmep7qqq//+u/v/u/vvv+rIE3TMEmTNE3TNEzTNE3TNE3TNE3TNE3TOY7jNE3jNE7jOI7neI7nON63vu/3fY77v+/7vu/rvu/7uv////////v/////7/+//+u/7//+76+uqrqrqm7qZm7mdlqbelmXeV2XdFnTMRnTJU3XIF2WcVnXNE3XNBnTZFzXdAmTNU3WNFnTNU3XZE3XZE3WdE3XZE3XdV3X+v6v/66/+67ruq3buq7r",
"ZV3qeq3rpV7rdq6bdFnTIV3Wem7ntprruqnndm7rtp7rtmrvtr6ru77ru77+67/+/////7/u+77v+37atr3v967v+77fu27buW3bdV3XdE3XdV3TNV3mvq+jNV7XdE7ndE3TdE2TdI3TdZ7TdI3WNF7jeQmRMA3TIEzCIA3SIA2TMA3SIA2XMAmTMAmTMAmTMAmXMAmTIA2TMA3SMAmTMAmTMQ2q///////////7v67ral6XZQVSIQSBEARBEARCIASBEARCEARBIARCUFnnue7vvr/7+q/7u7/7JQmTNA3TMA3SNEnTJE3TNE3TNE3TdIrnOE3TOI3TOY3neI3jOI7iaa/7ft/3fZ/7v//7v+//vuv7///////////////////+7/u////vr7qru6ruqqmXeq3WpV3qZV2XdVnWNV3WZE2TNVzSdF3rdW7XNVmDdE3SdV3TNF3TdE3XdE3XdE3WdE3WdE3XdEnXdF3XNVnX//rv//rv/67auq6nul7r",
"dV3XuZ3bem7nup3rdQnXdE3WpZ3bem7rda3buW7nuq3bur7ru37ru36v+76v+/+//7/+//7/+77v+77r977u+77v+37vu2nbtl3XdV3XdV3XdF3ndV7Tvu/ndU7ndE3XNF3TNY3XdE3XJF3jNU7neI6TOQnRNUyCNAiTMEiDNEiDMQmTMQmTMEjDJEzCZEzCJEzCMAnTIA3SIAmDNFiDdEzCNFj+///v///v/v7ruprXZQlBIARCIAWCFAiSIAhCIAiCJAiCIAiCJEiCIASBpZ7ruq/7v/77/u7/OkjTNEnTNE3TNE3TNE3TJE3TNE2neE7TNI7TOE7jOJ7jOI6neO77vt/3ee/3fc7+v//7vv/7/////////////////////vu/////7+6q6q6qqr7qpl6rdVnndWrXZV3WNV2TNVnTNRnTdEnXYK3bul3nNk3TNUzXel3SNUnXZEzWcEnXZE3XMV3TNV3TdV2TdU3XdV2n+7//+7+/u67ruq3rtq7r",
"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",
"dV3WdV3WdV3WtV7WdV2XdV3adl3Wdmnnpm6u+6re5m6u+7qu/7u+7/v///////////++67u+67uv+6qu+7qv+7qv+7rv+7rv93rv93qv937v+77vpm3bdm3Xdm3Xdl3bdV3XtZ3auq7bdU7XdU3neV3WdY3XNV3ndZ3XeZ3XeZ3XeZ7neUmXJARRUEmRFUmSZEmWZFqmeZ7mqZ7nep/rua/7ft/7uZ/7uZ/7ed/nfd7nbd7nfZ73eZ73eZ/ned7neZ7nfZ73et/rfe/nfe73fe77vu/7vu/7vu/7/v//////////////////////v/+7vq+7vu/7+u/7fu/3ft73vdrrfd7nfZ7neZ7neZ7TeY3mdI2XeY3XZE7XdE3XOVnjNZ3TNV3XNV3neU3XdE3XeE3XNF3TNV3TZE3XZE3XdE3XdE3XZE2XdE3WdF3SNV3XdFnXeV3u/7/+77+/+7+v+77u677u+7qv+77v+7rve1nu+77u+7rv667bur3bum7r",
"ZU2XNVnXZV2XdVnXdUnXZV2Xum3Wdmmbtn2r73qbu7na67mq7/++67v+///+//////+v7/6u//qu+7nf67mf6r7u677u676v+36v937v937u97nvtm3btm3btV2bdW3XdW3bta3v+62bdV3XdV2XdZ3ndV3WeV3XeFnTdVnTeZ3XeZ3XeZ7neZ7neZ7XeZ7neZ7neY7neZ7neZ73eZ7nOZ7neZ7nOZ7neZ7neZ7neY7neZ/neZ/nfd7neZ/3eZ/nfd73eZ/3eZ/3eZ/3ed/nvu/7vu/7vu/7vv//////////////////////v//7ru/7vt/7vu/7vu/3fd/nfev3ft/3fdrned7neZ7neY7XeY3XeF7nOV3jNV3TNV6TOV3TNV3TeU3ndKnXJV3TNV3TJV3TNVnTNV3SNV3TNV3TdU3XdEnXdF3TdU3XNV3TZV3XdZ3Xda3/67/++/r/6//u+7rv677v677v+7qb+76vuxrq677v+77v+76ru27rqq3r",
"dRnXZVyXdV3WNV2XdVzWdV3WZV2btanbqrmuv6re6r2u676u/7u+7/v+//////////+/7/qu7ruu63qv+3qv+7qv+rqv+7qv+7rv937v+73f677vt23atm3bdm3Xdm3X9q7rpn7r+r7bdV3XeF3XdV3rul7rdWrndl7reZ7beZ3ndV7ndV7ndV7ndF7jeZ3ndI7nOZ7neJ7jeY7neY7neZ7jOZ7jeY7neI7neJ7jfZ7neJ73aJ7jeY73OZ73eN7nfZ7nfd7nfd73ee/7vu/7vu/7vu/7v//////////+////////////v//7vur7fu73vu/7vu/6eZ/3ad/3fd7nfZ7neZ7nfZ7meZ7neZ3ndE7ndZ3XdY3XdJ7XdE3XdJ3TNV7XdJ3TtZ6TNV3TZU7XdE3XdE3XZE3XdE3WdE3WdFnTNV3XNV3XdFnTdU3XNV3XdV3Xqa3u/7+//6/+7/6v+77u+7rvu7qv+77u+7rvuwnu+77uq77u+m7rtq7rt67b",
"dV3WdVnXZFzXZV3WdVnXdVnXtV3aummb+q3u73rqp37q57qu//u+7/u+/////v////v///qu77q++7qut7re6/7u677u677uq77vp37e+7nv+76v+37btm3Xtm3btl2b9n7vu77fu73rdlnXdV3ndV7XZV3Xdq3XdW7ndV3XdVqXdU7XOZ3TeY3XeY3XOZ3TeZ3XeJ3TeY3nOZ7neJ7neI7neZ7neJ7neZ7neY7neY7neY7nOZ7nfJ7jeZ/nfc7nfd73eZ/3aZ/7ru/7vu/7vu/7vv//////////////////////7//7vu/7vu/3vu/7vu/7ft7nfdv3fZ/3ep/3eZ/3eZ/neY7neZ6neV6jdV7jdE7XOF3TdZ3SNV3jNV3TdU3XOV3Wal3XdI3XNF3TOV3jNZ3TNV3TNV3TNV3TNU2XNV2TNV3SNV3XJV3XdV3nZV7Xda3/7/7+67/++7vr776v+77u67/v677v+77vu0nu+6rv+77vt2rr+q3bum7r",
"dVnXZV2XdV3WcV2XdV3WZV2XdmnXpm7a5qq+726u+rmu+7ru//u+6vv+//////v///+//7u+67uu77qv676u67nu677u677u677u+36f9n7v977v+37bt23atl3btW3btn7v977r+73fum7XdV7XdV3XdZ3XdV3XZV3XdV7ndF3jdV3ndJ3XNV7ndF7ndF7neI3ndY7XOV7ndF7jeY7neZ7TOV7neY7neI7neJ7neJ7jeZ7neJ7jeZ7ned7ned6neY+nfdr7vu/7vu/7vuv7rv/////////+////////////v//7vt67vp/7ve/7vu/7edvnfd/3eZ/3ed7nfZ73eZ7neY7neJ7neW7reZ3XeE3mNZ3SdY3XdF7TOV3TNZ2XeF3mdJ3reU3XdF3TeU3XdI3XNV7TeU3XNV3TNV3TdV3TNV3TdU3XdZ3WdV3TZV3XdV3beW3/+6v/67/+7/6v+7/u/7r7+7uv+67u677uuwnu+76v+7rvur3rpq6vtr7q",
"dV3WdVnXZV2XdVnXZV3GdV3WdV2btmmv+rn+67rq56qf67q+/7u+7/uu7///////////7/+v7/q+67qu63ruu7qv676u+7qv+7qv+7rv+7nf637u+7rvu33vt23atm3Xtm3vu37v967vt1nXdV3XdV3XdV3XZV3XdV3XdVnXdV7XdU7XeV3jdV7TdV7TeZnTdV7ndF7jdU7nNZ7XeFnndE7ndZ7TOZ3XeV7neY7nOZ7neI7neZ7neZ73eZ/nbZ7nfe77vv/7/u/7vu/7uu/////////////////+///////7vq/3fu/3fu/7vu/7vp/3fd7nfd7nfd7neZ/nOZ/neZ/nOZ7neU7ndZ7ndlrnta7TOV3TOV3jNV3TNV2TeU3XNV7XtarXZE3XeE3XdI3XOV2jNZ3XdI3XeEnXdE3XZE3XZF2TNV3TZV3nNV3XNZ3XdZ3XtV2r//+v/7+/+//u7+7v677+7/7v777v666vu0nq677u+67fuq7bu67bum7r",
"dVnXZV2XdV3WdV3WdV2XdWnXZm3mtqmb97q/777e6r2u+6qu//u+7/u//////////////v+u7/qu7/6u+7qv67ru67ru6r7q677u677u976f+73f936v977v+77ftm3btm3a+37rt27bu27XdV3XdV3XdV3XdV3ndZ3XdF3XdE3XNV3XdV3XdZ3XOV3nNZ3XOV3jdY3XOZ3XeZ3TeU7ndZ7TOZ3ndY7ndI7ndV7neZrneZ7nad7nfZ7neZ73ee/7vu/7uu/7vu///v///////////////////////u/7ut/qfu/3fu/3vu/7fp/3OZ+3eY/3eI73eJ7jPZ7jeY7mOZ7jeY7XeJ7nuW7qu77vul7XdE3XdEnXdE7WdE7XdJ3TdV3Tul7XOV3TNZnTdU7ndF7jdU7nNV3TNV3XZF3TNV3XdF3XdFnXeV3XdZ3WdV3XeV3qtW7r+7v/67/+7/6v/77u///u/7qv+77u+7rvewma+67vuqmb+q3rtn7q+q3b",
"tV2XdR3XZV3bZV3XZV3WdV2Xdm2Xtmnbprr+73qr57qb67qu7+++7/u+//v/////////////77++67uu67qu676u+7uv67r+777u676v+7rv+3rv533f9m3e+73r973ftm3btmnbt23a9q3bul3XdV3XdV3XeV3XdV3XdV7XeV3ndZ3XdE6nNV7TdZ3TdV7XdF7XeJ3XdV7jNVrndZ3XeY2XeZ3XeJ3XeZnTeY7nOZ3neZ73eZ6ned7medvrvu/rvr/7/u/7u///////////////+/v////7/6/7vq/7fe/3vd+7ve/7vt63eZ+3eJ/nfI7neZ/nOZ7jeZ7meJ7neJ7neJ3jeY3Wdb7r+67vepnTOV3jNV7jNV3jNV3XOV3XeZ3qeonXdF3ndF3TNV6TOZnTOZ2TeJ3TeU3XeE3XdF3TdU3XdV3XdV2XdV3TdV7XdV3Xdl2b/v7+/7q/+7/+//qv67+//7rv676v+76vuwnqu76f+67vtq6fuq7vtq7r",
"dWnXdVnXdVmXtV3WdVnXZm3WtVnbtmqr97q+v7quu7nu67qu/7u+7/q+7///////////////7/qu7/qu77ru67qu6vqv+/qv//qv+7qv+77e+72v927e933f933ft33bt33btm3btm3btq3fZm3XdV2XdV3XdV3XdV3XdV3XdV3XdVnXdV3XdV3ndV3XOV3ndV3ndU3ndJ3XdV7jdZ7TeZ3XeY3WeVrneZ7neZ3XeZ7neZ7meZ7nea77/u//vv77vu7//v//////////////////////v6/7fu/3ed/3vd/7ve/7fp/3OZ/jPZ7jeY73eJ7zOY7meJ7jOZ7jOZ7nOZ7XOVrndF7nub7v+q7vul7XdV6XdE3XdE7XdU7XdV7XdL7rdV3XdE3WdE7ndJr7uq/7uZ/reUrXNZ3TdU2XNV2XdF3XdEnXZU3nNZ3XdVnntV7rtW7ntv7v6//v7/7u777+//rv676v+77u+7rvegma+77qu73bum7rt36r+q3b",
"pV2Xdm3WZm3bZV2Xdl2bdV3XZq2btWnb5q2u73vqp76e676u6/++7//+7/r///////////////+v7/qu7/qu676u+7q+67qu+/r/q7qv+7qv+7rv+77v923f9n7f623v963f9m3btm3rtm3bum3Xdm3Xdm3XdV3XdZ3XdV3XdZ3XdV7XeV3XdV7XNZ3WdV3XdZnXZV7XeV3ndV7XeV3XeZ3Xaa7ruZ7reV7ndZrneZ7naZ7nua/7/u//vv7r/q/77///////////////////////v+/3eu/3ed/3ftv3fu/7vp/3eZ7yeY/3Od7nfI7neI7neJ7jOZ7jOZ7jeY7neI3ndI7XeI3Xpr7ru77rup3raU3XOV3jNV3ndF3jdY3X6q6XNV7TeU3ndE3ndO3/vu/7vu/3vp/WeE3XNV3ndF3TdU3ndV3XdF3XdV3XdV7XdZ3WtZ3bpq3vqv7u6/6/////6//++7rv676v+7qvuw2qu77v+rrv5m7vurrru63r",
"tV3adVnXdVnXtVnXtVnXdmmXtV3atm7qp36u/7ue637q67qu6//+7/u+7//+////+/////v///+/v7u+67u+67qu67ru776u77r+/7/uq77u672v93rv672f+33u972f9n3bt23ftm3btm3btm3btm3btm3Xdm3Xdl3XZV3XdVnXdV3XdV2XdV3mdl7XuZ7neZ3XdZ3XJV7XdJ3Xaa7nqq7ruZ7ndV6ntZ7neZ3Xeanruv7vv/7/+q/7u+/////////////////7v//6/+//vu/3ed+3fZ/3fZ/3ve/7fp/3OcrnOJ/neJ7jOZ7jeY7neI7neI7neI7neI7neV7idU7neJ3jdV7n+r7ru67buZ3XdY3XdE3XZU3XeJ2XeV36f17TdV3jNV3TdU7XeP77vu/3ft/3fZ/ndZnTdU3XNV3ndV7WdE3ndV3XeV3ndW3ndm3rtV7buW7rtr6v//qv//qv/7qv+77u+7rv677valnW+2qvu73rur2r977v5q7b",
"dm2XtV3aZm2Xdl2bdW3WpV3bZm2Xtmmbtnqr77uqu7mf676u6/u/7/q+r/v+/+/////+//+///v///u/7/qu7/qu+7uu6/ru676u6/v/77+v+6qv+77e+77v+77v+37v937v922v9m3ftr3btm7rtq3adm3bpm3Xdmnbtl6buq3bqq3bqq7ruq7bem3bdV3WdV3XeV3ndV3nqZ7rup7rdV7mdV3beW7neZ2bua7r+u/v/v/r/qv7u///////////////7//7v+v/v//7vu7rfZr3fd7nfdrnbe/7vt/naY7mfJ7jOZ7jOY7neI7nOJ7jOZ7iOZ3jOZ7jNZ7XOJ3jNZ7TdU7nNV7nur7ru2rndl7XeE3XdF7jNV7ndZ3Xdf7vdVnndU7XdU3nNV3ntOr7vu/3ft77ee/TdE7XNV6XdE3XZU3XdV3WdV6XdV6XdV2Xdm7Xem3rtq3buvmv/v7+67/+7++v+7rv676v+77udgmG+r7r+67e+mrr+37qu63r",
"dWnXdmnXtVnXZm3XZm3XdmnXdmnbqq3aq73a6/qv5rrq67mu6/q///v+7/u/////////////r//+///u77++67uu77q/676q67u/+/ru//v/+7uv+7qv+3rv+77f+73v+77u+77f+77v633v93nv+77v+6rvur7v+q7r+q3rtm7rtm7rdm3WdlnXZV3ndW3XdV3XdZ3Xta7bem3XdVnXeZ3XeZ2Xeq3quv7r////u7//+u7vv/7//////////////u/rvv/rv//rvt7nfZv3ed/nfd7nfd/7fp/3KZ7jPZ7jOZ7jeY7neI7neI7naE7jNU7nOF7jdI3WOV7jeY3XeI3XeI3XeJ3n+67vtm7XZV3XNV7ndE3XdV2TeV2X+q/XdV7TNV3TOV3TOZ3Tee77fu/7vd/nvZ+XeU3ndF3jdV3XdF3XdF7XdVnXdV3rtV7rtZ3atm6Xuq2b+rrv//rv7/+v/7qv+77q+7rv677uqkmG+r7e6r7bu76vu77rp77b",
"ul3apV3bpV2btV3atVnbpV2buW3Wtmnr5m2u9rr+q7mfu7qvq7q///u+//uu7/////////////u/7/v////667u+6/qu67u++7qu67++6/u/7/7/7/7v+76v+7rv+7nfp33f9r3f+33f9m7b9m3btmnbtm7btm3bpm2btm3atl3atV3XdW3XdW3Xdm3XtV3XtV7XeV3XdV3XdV3ndW7ndq3buqrv+r//+7//u77r/+7v7///////////v//v/qv7/u7//+/7up/3eZ/3ed7nPZ73aZ/3fZ/3ed7meZ/jOZ7neI7neI7neI7nOJ7TeI3neI3TOZ3jNZ7TOZ3TOZ3TOZ2TOV3nNV6b+q7rup3XeY3XeF3TZV7neJ3XeZnrv17mdV3ndJ3WdJ3TdYnXuOr7va/3ft77fe/TOZ3XdU3XdY3XdYnXdV3XeV3ndZ3btV3Xeq3beq3buqnvv77+6/+/+ru/+7/u677u677q677vqh2S663v+63vq73bq73au77r",
"e2nXdm3atVnbtVnbpm2rtq3atmmbtm3aqr3ap2qu66qe672u67r+r/+u7/v+7//////////////+7/++7/u///++67u6+/qu67u/6/qv+7v///u/+//+//rv+67v+67f+37v937f9n7v933vt33ft33btn3btm3btm3btV3btW3Xdm3bdm3Xdm3XtZ3Xdl7bdW3ndq3Xel3mdmqbuq3r6r77+///+7//u/7v/v7v/////////////+rv7u77u////u/rfZ63ed7neZ/nfY73eJ/3fd7naZ/3fZ/nfI7neI7neI7nOJ7jdE6jNZ3jNU7nNF7jNV7jNV7jNV7jNV7TOV3jNV7jdVrru17WdU7XdF7XdE7nNZ3XdV7ntf7vdV3XOV3XNV3TNV3TOZ3XuO77ft/7fevnvZ/ndV7TeVnXZV3XdV3XaV3XdZ3XpV7bqa3btV3bqW3rtq7///+v//rv77/+776v+76v+76v+77upkrG+r7qq77u+r7u+r6rt26v",
"q27qpa2Xem2btW3Wdm7WdmnXdqnbuqmf9mqb+mmr666f+qru67qu//u/7/++7/u///////////+///u+//v+7/v+///+77v+67u+67+u7/qu//r//////////7+/+77v+77e+7nf633f9n7b933rt37r923b9m7btm3btm3btm3btl3btW3Xtl3bem3btV3buV2btV3apq7r+r77+7//+//v/77v/77/+7//+/////7/u7//+q//ur///u//vu/nep6neZ/neZ/nLZ7zOd6nfd73ed/3fZ6neY7neI7nOZ7jOZ7TeE7jNY7XeE7nNF7jdE7ndE7ndE7ndE7nZI3XeI3XdJ3Tta7rel7neV3nNZ3TeV3XdV6ndV6X+q+XeZ3XdF7TeU3ndI3XdU7nefr3fq/3ft77ve+XOZ3XNV3ndF7XeV3TdZ3XeW3Xdm3Xu7+rtqqvuq3buv2v7/7+//q/+/6v/77u677u677u+7rvZl2C5q7f+37vt77b+3rru73r",
"u13btlnbpl3rtm2btmmbum2qtm2atm3qpm7upq3e6rqu93qu67qu7//+7/v+7/v+7/////v///////+/7/u+7/u/7/u///uvv/qv+/rq6/6u7/6u7//+////////////////+7/v+76v+67uu7nfp32bt23etnnbtm3btm3btm3btmnbtmnbdm3btW3Wtqmbuq7ru/7/+7//+7//+77v/77v+7//+//v/7///+7u/r/7+6//6u/vv//rvq7naZ6neZ7neZ73eI7neJ7mfd/7vZ/3aZ7neI7jeI7neI7ndE6jdE7jNV7idE7jNU7ndE7nNFrjNJnTOU3XeE3ndE7XeF3jdU3mel7XZY3XNVrTdV7XZI7XeZ3Xea3+f13mdV7XOV3mdF3XNVnTeZ3XuO77vd/3fu/nfq/jdV3ndZ3XdV3XdJ3XdV2XdV7rtV3u//vvuv7vv2rrpr7/+7u/+7/u67/+677u+77u+7rvq77rpUmCpn6v+qqv+7qv+q3v6m7r",
"q2mrta3atm7apa3aqr7qpmnbtmrbqq3e5q3apm3aqr3qq7qq+7ru6/q//7u+77u+7//6////////////7//+7/u+7/u+6/u/7/+///u/67u/+7q7+6qv//v////////////////////////v///v//7v+7/v+67v677r666vuqqruq7vur7rqr6ru77/+r//+77/+7/v+7/v//7v//7v+7//+7//+7+/+v6r+7//+6//u//v/q/7up7neZ7neZ7neY7neI7neN7nfd/7fZ7neZ7iOY7ndI7nOZ3TOZ3TOJ7jNZ6jNU7nNF7jdE7jNY3TdE7XeI3XdE7mdE7ndI3XdE7XeV7XdZnTOV3ndV7nNZ3XeV3ndV7Xuf7reZ3XdZ3XdF3XdE3XdJ3XdI3Xqe/7ee/3ud/7ve/XeV7XeV3XdV7ndV3XdZ3XuW3Xqq7/67+/+7uv+67auq3u7/6//7/u+7r/6r+v+7vv676r+77uZV2C5b7u+r3v9q7f+67utm7r",
"tm3apm3Xpm3qpq3v+7qvu7qa5m3qp23q9mqb+qmbt2qv576u66qu6/ru7/+6//v+7/u///////////////++//u+7/u+7/u+//v+7//+//uv/vuv//u/u7//////////////////////////////////////////////////////////////+//v/7//+/7v+7/v//7v//7v+7/v//7v//7v//7v/77/+7//+/7vv/7vvqrrep7meZ7naZ7neY7neJ7jeZ72eZv3eZ7jaY7jOJ7TOV7jOY3XOF7jOY3XeE3jNF7TeI3TOY3XdE7XeE3nNY3XdE7jNU7ndE3XeE3ndJnXOV3jdV7XeZ3TdU7ndV7TeZ3XeZ2r/6/XdV7nNV3TeU3XOZ3TOV3TeV3ntO67fZ/7vd/7vp/mdZ3SdV3ndV2XdV7WeW3XZm6r+//u//r/+77++27u+77+77/v+7rv676v+77q+7qvu7rv+qqbZQmSYGnv666v+7qr+63buqnr",
"pq3Xtm6rtrrvurmv677u7/qvurnb5m7upn3qpm3qpn7aqrru77qu76qu7///7/u+77u+76v+7///////////7//66/v+7/u+7/u+7/q+7//+7////7/////+//v////////////////////////////////////////////v//7v+77u+77v/77/+/7v+7/v/77/+7//+7////7/+7//+/7v67+v+7//+7//+6/rqp6rdZ7neZ3neZ7neZ7jOZ7jedrnfd7neZ7naI7neI7ndU7neI3nNJ7TOZ3TeI3WOJ3TOU3nNF7TeE3XOJ3TJF7TeI3TOV3jNV3nNV7jNZ3TeY3TNV3XeZ3TNV7XeJ3XdV7mdV7ndbr/ul7mdV7XeZ3XNZ3TNV2XdU3XdU7nuOr3vd/6vd/6va/ndV7XdV6XdZ3Xul3Xdp3buZ3v/7+/+//u776v+7/v+7u/+/7u776v+77u677v677v+66v+26WtlmHJGju9rrbu77fu77auq3b",
"dm7aqm3a+7qu+7qv+7qu77++u7mau6mf+qmbtm6btmrv5q2u6v+u67q+6/v/7/++7v/+7/++///+////v/////+///u+77u+7/u+7/v+6/u+//u+7/u/////////7/////////////////7//7///7/////+//7v/77v+/7v+/7v//7v//7v+7/v+7/v//6/+///+//v/7//+7/v7/7v+7vv//7//+7vuq7rea7ndV7neV7neV7nNV7jNV7neZ7neZ7naY7neI3TOZ3TOZ3TOJ7TOJ2TOY2TeI2TNU7jNU7TOY3TNU7nNI2TNU7XeE3jNV3jdI3XpO6XdI2XdE7XdE3ndJrndU3ndZ3XeV3ndV7ndV6n+v/rdZ3XeV3jNV2TdV2TdU3XdF7XeF3nde77vd/7ve/rvp+XeZ3XdV3XuVnrap3XuV3bua2/+/vv7/7v6/7v677+6/7v/7rv+r7u6r7vq77u+7qv+7rv+27aZg2CZKjv+77u667uuq3bum7r",
"pm2btW2v+7rf677u677u7/qur3rrp37qp27eqm3qtqmbt3qr57q+/7uu67q+////7/u+7/u+7/uv7//+6/////////////u//7u+7/++7/u/7/uu//u+7/u+7/u////+7//+7//+//uv/7u/+7u/+7u/u7rv+/qv//r/67+/+7/v//7v//7u//7/7////7////6v/77/+77v/77/u7/v//7v/67rum6rtVrXZZ3XeZ3ndV7ndY3XeZ7meZ7neZrnKZ7TOV7jNZ7jNV7jdI7TOY3XeI3TOJ3TOU3ndE7XNJ3SNF7TeE3TdE7XOF3jNE3XOJ3TNV7T+Z/TOU3ndJ3TeY3XdV7XeJ3XdE7ndZ7XeZ3Xean/v17XeV7ndV7XdU7XdE7XOV3nNZ3TZU3ndK77vu/7uu/7vp7XeV3ndV7ntl7XdW3XZq3Xtrr///6/+//+/7qv+76v/76/+7rv667v+76v+77/676v+77u6q6adQmSIGjuu7nv+r3vu6nburnr",
"tmrrtmru676u+7qv+7q+6/+u/7qe+mqv9mqrt6mbu23qpn7u5r6q6/q+67uu6//+7/++7/++7/u+/vv+7/++//v////+////7/+///u+7/uu7/++77/+7/7u7/6u7/qv7+qv7+6u7+7+6//u7/7u7/6v//+//7//+7/+//7u//v/6////////7//+7/v/+7v+7/v+7/v/7v/+7//+7/7uq7rtVrXdZ3XeZ3Xel7ndV7XeZ3XaZ7neZ7neVrjNZ3TOZ3jNU7nKJ3TeI3TOV2jNZ3TdE7XeE3TeI3TNI3TOU3ndI3TNU7nNJ3iNY3XdE7TdUrXeE3muk7XdF7TNV7XdF7TeV3ndY3XeZ2XeZ3ndZ7X+v/vtV7nZV3XNZ3TNV3ndF3TdU3XdF3XOZ3XeZ3WeZnnaZ7naZ3XeZ3XdVnrdV3rtV7ndm7rdr2///rv77/++7/u+7rv6q7u+76v+76r9qrv+7ru+7rv676v+16XZQmSIBnW+r7u667uum6rtq7r",
"um3apq3f677u67ru677u7/qu76qv676e6q3epm6btmqbu23aq7mf+7qu//r+7/v+////7/v+7/++7/u+7/u+6/u+7/u/7//+//v/7//+//+///u///u+//u+7/u///v+7/++//v///u///r////7//v///r/+/v/7/////////7///7v/77/+/7v/77/677/+/7r//7/+7//+qrruq2btV3bdW7ndl7XeV3ndV7XeZ3meZ7neV7nZV7TNY3XeI3XeI3TOZ3TNV7jNU7nNE7nNE7nNJ3TNF7jNU3XdE7XNF7TOF3TKF3TeE3XOF3TdI3XOF3jNZ3raY3WOV3TOV3TOV3meZ3XdFrndV7ndV7nea3q/6+XeZ3XeZ3XeV3XeF3TdY3XNZ3XZZ3TdV3XdF7ndZ7XeZ3XdV7XeV3XtV6XdV3XtV3rtZ3btq7++//+67+/+7vv6/6v+77v+6rv+7rru27b6r7v676v+q7udlmWcU2GIEiG5a7f+r7f663ru67b",
"u7rrpm7u677u676u+7qv6/6++7v+77ur527upm7qpm2rtrmr9qru5rqr66qu//qv7/7+//++7/u+7/u+7/v+7/u+7/q67/u67/u+/vq/7//+7//+7/+///v///u////+//v///v///////+///v/////7/+//////7+///7/+7/v/76/+7/v777v+7/r//7v//7v/66vuq7bul2bdV3ndp7XeZ3XeV3ndZ3Xea3mul7ndVnTNY3TNF7jOZ3TOY3XOF3jdE7jNU3nNJ3TdI3TdE3TeE3TOU3TNF7jNF3jdE3jNY3XdI3XdE7TNU7nNF3TNV7TZa7nNV3TNU7ndI3XdV7ndYnXeY3XeZ3neZ2buf7/e17ndV7XeU3nZE3XNZ3XdFnTZU3XeF3XeJ3WdZ3XeV3ndV7ndV7nda3XeW3ndm7ndm7bqm2r+v7v77////r/+67u+7rv+7qv+77v+m6v+q3u+7qv+r7u+73vZVjXJQiSZEiC5b7u663uu37rdm3W",
"677uurnv67qv677u67ru67q+6/+u//ruq3qbu3mbtm7atm7a5m6fq72e67quq7qu67q++///+/+///uv//u+7/u+//u+7/u+77u+7/u67/q+77u+//q+7/++7+/+7//+7//+7/+///u///v/////7//+//v///qv/+rvq7+v//6v//7v/77/+7////7v//7v+q7buqnbdm3Xda3Xeq3XdV3ndl3XZV6rda7Xep3XdV3XdU7nNV7XOZ3TNV7jNV7jNZ3TOV3TeI3TdE7TOU3TOY3XNJ3TNJ3TOU3TNU7XOI3XNEnnOU2TdI3XOF3TaI3TOV3muZ7XeI3XeE3XdFrTOZ3XdF7ndV7ndZ7rda7q+//raZ3XeZ3XdV7XdJ3TeU3WNV3XdJ3XdU3XdU3XeJ3XdV7ndV7mdZ3Xdl7ndp3XdW2Xdm7rtW7r+//+//q/+//u676v+76r+77r+77u577v+q7v+77u+7rv667udlmXZQ2GJEyC5r7v+rrvq66btZ3X",
"+7qv97qv+7ru676u676+6/u/7/q+7/u++2rupm7rpm3qpn2rt2ru5mqv+rmv67qu67qq6/q/////7/++77u+77u+7/u+6/u+7/u+7/u+7/uu7/u/7/uv77u/7/qu77u/7/6++7v+7/7+7//u7/qv+7+v+77u6r/v/77/+/7v+7/v/77/+7v/+/7ru77rtmmbdmnXdl3Xdm3ndl3XdV3XeW2Xua3rtl7ndV3WdF3TOZ3TeE3ndI3TNV7TeE3TNU7TOU3XNE7nNE3XOE3WNF7TNF2jdE3TOU3TNJ3TNF3TdE3jdZ7TdI3XeE7TNZ3TNV7jda77eU3XdE7XdF7jdY3XeZ3TeZ3XeZ3nuV7nqq7/v67WdV7ndZ3XdE3nNV3XNV3ndY3XeU3XNV7mdZ3XdZ3XeV3Xea3XuV3ndW3XuV3rtV7rtm7rtm7r77/+6//v77+r/77v/7rv677u677v+m7v97rvqrrru76b+37valjGZV2CIBmS9q7u967f+m7ndW7X",
"+7mvu3qv+7qv+7ru67qv+7u+6/uv7/6u77raq73ap26btmqv+qmbu72q93qq67ru67qv67quq/ru//////+///u/7/v+7/v+6/u+7/uu//v+7vuu7/u+//u+//u///uu//vu7/u/+7u/+7qv//7u7/7u//rv/77+6/7u//rv777/+7/v+q7rtmrbpl3atl3buV3buV3bdV7XdV3XdZ3Xdqnreq3WdV3XdZ3TeZ3XNV7TNV7TOU3ndE3jNY3XOF3TZE7jdE3TdI3TNV3jNE3jNU7TNJ3TNF3jNU2TNY3TKY3XNF3TNU7TNV3TOU3nNF6TeZ6XNV7iNZ3XeI3WOZ3TOZ3XeV7ndZ7Xea3q+v7val7ndV7XeU3ndV7TdV3TeV3XeF3XNV3XdV3XeF3XdV7XdV7ndl7XdV7buZ3Wdl7btW7rtZ3buq3u//7u/7/+7/7u+7qv+77u+77v+77e+r7qu76vtq3v9qrvuqrvql2WtUmCZVmD5b7vq36ru53atV3X",
"+7qv+7ru676q+7qv666+67u/7/q+6/uu77+e+mmr9q3apn2uu2nvprnbq73u566u67qu67qu67qq6/ru7/////u///q+7/u+77u/7/6+77u+7/u+7/q+6/uu7/q++/u/67/+67/u7/7u77+/+7r/+7r76/6v+7/v/77/+77v+q7rpq2btm3btm3btW3Xdl7bdV3XdZ3XdV2XtV6rtm7rel3XZU3XdE3ndE3XdI3XdE3ndE3XdI3TNF7TdE6TNY3XNF3TOU3mNE3TNE7TNV3TdE3XOE3TOU3TdE7jdE3SOV3TeI3SdE3nNF7jdE7XeI3nNV3TeI3XeE3ndE3ndJ3XaZ3XeZ3neZ3qur7//6/rdW7ndV7mdZ3WdF3ndE7WNV3TdU3WdV6jdZ3XdZ3SdV3ndV3Xda3Xep3Xdm7Xem3rtZ3buq3buq3v7//v7/7/+7/u676v+7rv+7qv+66v+67v667vqr2ru37rt37rplmauwmCpV6C9q7euq3bum3ndWrn",
"676u+7qv+7ru67ru67qu+/q+6/+u/7v+76rau7nbumnv+7qv+mqr9m6e+qne6nru5r7u677u677u67qq66quv/r///////6///v+7/u+7/u+77u/7+++//v+77/+77v+7v7u7/7u7/7u+6rv7/6v+7/++7//+77v+q7vtm7btm3btm3btm3btV3Xtl3bdW3XdW3XtV3XZq3bul3beV3WdV3XdV3XOV3XNZ3XdJ3TOV3SNZ3TOEnXNUnXNF3TeE3jNY3TdE7TdE2ndE3XNE6XNI3TdE3XNI3XNF3TNU7nOU3jNU3jNU7iNY2XdE7ndI3XdE7nNZ3TNZ3TdZ7XeU7ndV7neZ7nda7r6v7vul7neZ3XeV3XeU3XNV7TdV3TdZ3XeV3ndV3XNV3XdV3ndV7XZV7ndl7ndm7Xem3ntp2bum7rpm7rtm7r+7/+//uv/7vv+77uu76v+77u+7rv677bu37vuqnv9q7u+qrvulmbql2SIViC5X7vuq3bum7Xem3X",
"+7qv+7qu677u676u677u7/qv77v+7/qu736qq63apm6atrqv627apm7u5r6e662u67mq57qu+7qu677u67q+6/qq7/u+//v///+////////v7//+6/uv7+q/6/u++/uv7//q7/7+u7u////u/77r+77vu73aummbtm2btm3btm3btl3btV3btV3btV7btV3XdV2rdW3rtV3XdV3XdV3TNZ3TNU7TNVnjdE3TOVnXNE3XOF3TNZ3TdE7jNU3TNU3XNF3TNF3jNE3TNE3jdE3TeE3XNE6TNV3TaE3TdI3nNV7TOV3TdE3XeI3XOJ3TOZ3TOZ3TeE3neJ3TOV3jdV7nOZ7XeV7mur7//6+rea7XeZ3XdV7TNV7XeF2XeJ3XNV3WdF3XdFrXeZ3WdV7XdZ3XuV3ntV3buanbua3Xtm7bua3buq3b+q2v+//+67//66/u67/v677u+7vv677ru77u667vpq3vuq3fur3bpl2apQnCJEiC5a7bZm7rdpnbdV7r",
"67mv677u+7qv67qu+/qu66q+7/6+6/u/7/ruq73aq22rtn3q676e+m3bqr3q+7quu7re677e67qv+7qu67/u7/q/+7u/+/u/+/v///////v////////+//////////////7////v//7v+76v+67eq32b9m3bt23ftm3btm3btm3bdm3btV3Xdm3Xdl3XdV3XtV7Xdl3WNV3XdU3XdE3XdF3TNV3XdE3TNV3TNZ3TNZ3TdE3TNU3TNF3TNE3nNI3TNU7TNU3TNV7TOV3TNU3TNU3TdE3XNE7XNI3XOF3TNJnTdI3TOZ3TOU3ndE7ndE7nNVrTeZ3TdU7ndZ7nNZ7XeZ3nea7r//7/up7Xel3ndV7XeU3ndZ3XdY3XdV3TdV7XdV7ndZ3XdV3ndV3ndV7bdZ3Xdm7ntl3rdm7beq3buq3buq3fuq3b+r////q///6v+77u+7r/6/+v/67e+m7v+q7uurnbu7rb+mrvemmaphmSpRmCpW7ntq2Xdm7ndm7W",
"+7qv+7qv67ru677u77qv//ru7/uq77uu77u++2qrtq3atmrbpr7rpqmbtmmrp77u676uq7qu6r6u677u67qu67qu67qq67qq676u67qu+7qvq76++7qv/7qvu7qv+rqv+7qfu73e+73f+73f973f+73ft33btn3btn3bpm3btVnXdm3XuV3XdV3XdV3XdV3XdV3XdV3TdU3XdE3XdF3jNU3XdE3TNV7TNU7XdE3TdE3TNY3TdE7XNE3XeE3TdE3TNF3jNF3TNE3TNE3TJF7TNJ3TNU7jNV3TdE3TNU3ndE3nNF7TdE7TdJrnOZ3TKZ3TOZ3TOZ3XaJ3TOZ3XeVrneZ7Wqv7/66/rqq3ndZ7XaV3jdZ2TNV3TZV3XdF7XNV3ndV2XtV7XeV3XZV7XZq3XuW2rtW7rta7btmrrtm7rtm7rtm7q+q3v+vr/u/6v//rv6/7u676/+7/q+77r+6rvt77vuqnrp27vuq3rpmmauwqSoV+CpV3beq3buV3rZa3X",
"+7qv676u+7qv+7qu+/qu67q+67u+//r+7/q/r37qp36btm6rtm2euqnb6q3b9mmbq77u67+/+7qr+3qu+7ru677u67qv677u67ru67qr67ru67ru677u677u637u93nf537v937v93rv+73f+77f+73f+73v967v+27rtm7Xdm3Xdl3bdV3XdlrXdV3WdV3XdV3TNV3XdF3jNV3XdE3XdE3XdI3XdE3XNF3TOU3XNF3TNE3XNU3jdI3TNEnXNE3XdE3SNU3iNV3TNV3jNU3XeE3TZE3XdI3TOY3XNF7TdE7TNVnjNU6nuZ/nZE7ndJ7TOZ3XeY3XOV7neV7neZ7nda77/7//vq7buZ7XeZ3XdV7XeF3XeV3ndU7XeV2TdV7XdVnr+6rrZV3rdV3Xul7ndq3Xul3rtm6rtm7buq3buq3b+q3v9qrftr7r677++//++/rv//rv7/7v6m6v+m7v+m7vemnvur7b6m7vdamXpg3SYFmCpK3buVnrtZ3btV7X",
"u7mv+7qv676u67/u67qv//q///q/6/uu7/qu767euqnbumnbqq3btm3atmqbuq3f9mqv+rnu67uv+/qv676u67qu576u57qe636q577u676u+7qv+7qv97qf+7mf+37u93qv936v9r3ft37v973f+73f+63f+m3bpm3bdm3XtV3XtVrrtV3XdV3XdV3XdU3WdE3XNV3TNV3TJV3TNV3SNV3jdE3TNF3TJU3TdI3TNU6TNV3jJF3TNU3XdI3TNU7TOE3XNF7TNE7TOU3TNU3TNF3jNU3TOU3XdE3TNU3nNJ3TOV7TOZ37fU7neJ3nNV7ndF7jOZ7XeJ3ndJ7ndZ6nuv//+//raq7nep3XeZ3XOV3ndY3XNV3XdV3nZV3ndV3ndb7/u37req3ruq3rdm2bua3buq3btrrvu67rtmrv6m7vtm7bur3ru73q6/6v//qv/7+/+v/u+rrvu77rt77v6q7vuqnrt27ruq3rZWnWZU2CIAjCpZ3btV7Xeq3Wel2X",
"tr6r+7ru67qv+6qu7/qu67u+67u+7/uu77++/3vqp72btm7qtmmbumnr5m7apn7aqn2rt7mbu7mv6q7u6r7q677v67qv+7qv+7qu+7qv+7qr+3qv526u+7mf+3rv536v927u97rf+36v937v9n7v9m7btm3apm3Xdm3XdV3Xdl3btV2XdV3WdV3XdU3XdF3TdV3XdF3TdU3XdE3XZF3nJV2TNV3TdYnTOV3jNU3XNE3XOE3TdE3TNF3TNF3TdE3WdE3jdE3TNV3TNFnTdI3XZE7TdI3XJF3TOY2XeI3XdE7ndI3Tae7neI3nNZ7TeU7nOZ3ndF7neZ7naZ7naa77////v57Weq3XeZ3WeZ3XdV6TeV3XeZ3TNV7XdU3XeV3Xpb6vt7rrtm7rZm2Xdm7ntm7rtm6ru77//76b+r7v+76bur3rt77b+m7v+v+v/7/+7/7u//qvu77ru37v+q7v9m7uumnv+q6vtm7rdlmXcF2DJQ2SYW7ndq2Xem3ndp3b",
"+mqv+7qu+7qu77q+67+u/7qu7/q/67++7/q+667eumnrpm3bpm6btq3atq3bpm2rt63at27u5m7eu3mv5m7up3qqt3ru6r7u6r6v+3rq577uq7qv+rqv+rqv+7qv+77u+77v+77vu73bu2nfpm2btm3bpm3btV3bdW2Xdm3XZW3XdV3XdV3XdU3XdF3XNV3XdE3XdE3XdE3XdE3nNZ3XdE3TNU3nNF3XeYnXNF3iNV3TdE3XOE3nNI3TOU3TNE3TNF3TNE3nNE3mdI3XOF3TdE3nNF3jNU7XdE3XeEnndE7XeI3XfZ6TeY3XeF7ndJ7TeZ7XeY7neZ7neZ6n+v///7+rea7neZ7XeZ3XeV3ndF3nNZ3XdF3XeV3ndV7XdZ3X9b7ru27rqq3XdV7rta3buq3buq3////v7/7v+77v+77vuq3fuq2f+q3v+7/+//rv777u77/v677au77q97rru77rdmmbtm7rtm7uZW3GZQ2CIAmCtG3mdm7Xdl7buV3r",
"t67f6r7u6v7u67u/67u667u/6ru+6/vu77u/777aq72bu63aumnXqm3bqm3auqnbpm6bumnvtrnbqr3au7mf+q3f6r3bp33ap33ap63eq33u+77v676v+77q+77r666ru7qbu3mbt3nbt23btm3btm3bdm3Xdm3Xdl3XdV3XdV3XdV3XdV3XdF2XdU3XdF3TNV2TNV3TNVnTNV3TNV3TNU3XOF3TdE7TeV7TdE3XNE3XNJ3TNF3TdE3XNE3ndI3XdE7TNV7TdE3TOU3TNU3jNU7TNV7TdE3neVrjNZ3TKZ3TOZ3meY3XOV7neY3nOV7neZ7jaZ7nOZ7nua7/////v6rnep7Xep3XeZ3XdU7XeZ3XdV3XdZ3XdV3TdV2XeV3n9b7qu67btV7rta3Xup3buq3burr/67+///6v/76v/7rv+6nb+q7v+77q6//+6//u/vrv6/7uu77v+r3ru37rt26XJQmSYKnrum7rdlmXdE2CZEyCpJ3buV3rtZ3bpm7X",
"unrr+6qv+rqu6/qu7/qv7/uu6/++77u+7/q+q7qrt2rbqq3btq3atqmbtq3bpm3bumnbtm7aum2rt22bt27ap27etmqvtn7q5m6rt36b9m7ap3qqt3qr92qv9mmftn3b9m3f9r3btq3ftm3btm3btV3btV3bdV2XdV3bdV3WdV2XdU3XdE3XNV3TNV3XdE3XZE3XNV3TNV3TNU3XdE3XdE3XdE3XdE3XeE3TOU3TOU3jNVnTNY3TNU3TdE3TNE3TNU3nNE3XOJ3TdI3XNF7TdE3nNI3XeI3XeU3jNU7XeI3XeJ7neJ7ndJ7jdZ7XeZrneJ3neZ7neZrr/v///7/reZ7ndV7neZ3XeZ3XeV3mNV3XeJ2TeU3XaZ3XdV7XdV2X+q7vtm7beW3Xem3rtm6rtm7v9v6/+//u/7v/+77v+77/uq3v5v6//7rv//rv//7+67+v/77u+67uu7rrt77rq16WIR2SYFjapq7rdV3HZQySIAnCZa3Xaq3XeqnrtZ3q",
"q73r5q7e6q3+67vu67u+7/q/7/ru7/q777/+727u9m6v9m7aqm2rtm7btm7atq3apm3rpq2btmrbtmrrtqnbum2bum3at6nbtmnbtmnvpm2vtm3ftn3au33bq63bt23bpm3btm3ftm3btm3Wdl3btW3Wdm3XtV3bdV3XtV3XdV3XdV3XdV3TNV3XdF3TJV3TdU3ndE3XdE3TNV3TdE3TNZ3TdE3jNU3TNU3XNJ3TNFnTdJ7TeE3XNJ3SOZ2TNZ3TdE7TNZ3TdE3XeE3TOV3TOZ3TNV7TNV7TKZ3TNV7jNV7jeU7nNV7jeU7naY7nOZ7neZ7neZ6nuf7/////v56nep7XeV7ndV6ndV7TdV7XdV7ndV3XdZ3XdV3ndZ3XdV7qu26buq2XtV2rtZ3buq3b+q3v6r////7v//7v/77++77uu37r+v6v+/+/+7+///rv/77u+7rvq37v+q3v6q7bYR3SdU2CJEiCYGnqdVnWZA2SMEiCZG3rtV7rtq3bem3r",
"+q7au77ru76u6/6u7/r+7/uu7/u+6/uu//q+u3qrp37qt2rvpq3bpm3qpm3rpm3bum3atm3atm3qtq2btm6btqnbtq3bpm2buq2bum3btm3btmnrpq3bpq3btm3atmnbtm2buq3bpm3rtm7btV3adV3btV3bdVnXdV3WdV3XdV3XdF3TNV3XdU3XNV3TdU3XdE3XdE3WdE3XZI3XNF3jNE3XJF7TdE7XNJ3TNU3XdE7TNZ3SNY3TdE7TNE3XOF2TNF3SeE3XeI3TNV7jdI3TNU7XaI3XeInXeI3XeI3XeJ3nNZrneJ7XeZ7neJ7neZ7neZ7near7/////6/raa7neZ3ndV7ndV7ndZ2XeU3ndV3XdV7XeV3XeV3XZV7r+q3rdpnXdV7Xep3buq3buq3v9q7b9vr/+/u/+/uv+77v+77v676r+7///7r/7/7u+7uv+7rvv77u9r7r+67vdlmWNVnXIQ2GNEiDJAiWJl2DdQ2SYAmToF7beq2buanbdq3b",
"pn6ru3qr9mrr77qu67uu7/q+7/6u77++67u+663e+qnbq72btm7atmrrtm7auq3apq3bqq3bpm7bumnbum3aum2btmmbuq3btm3atmmbtmqbum3atm3bu2nbpm3btm3btm3btm3btm3bpq3btV3btV3Xdl3atV3bdV3XdV3XelnXNV3WdU3WdE3WdI3XdE3XNV3XdE3XdI3XNF3TZE3TJV3TdE3TNV3SeE3TdI3TNU3XdJ7TdE3XNF3TdY3TNU3ndE7jNU2jNU3XeE3TKZ3TOV3jdE3ndE7ndE7ndE7nOV7jeU7ndZ7neI7neZ7neZ7neZ7m/v//////vp7qeZ7neZ7XeZ3mdV7XeV3ndZ3XdV7nZZ3XdZ3XdZnXeW3velnXdV7XuV3rtW7ntq2bur3bu77/+7+///7v/7//+rr/+/rv+77v+7+/+7/+67+7+77++77u667vu7rbq76bYRnXdVyXdEySIAmWIA2WdVjXZV2CMAmWYKnbua3b+q3buqnv",
"u67rt67v6r6v+/ru6/q+//uv7/uu77ru6vqr+qnfqn3qt2rrp27rpq2btmrrpq3bumnbpn7rtm3atm6btqnbpm3rtm3Xtmmbtm3btm7btm3btm3bpm3atm3btm6bdq2XdlnXZm3btV7Xdm3bulnXdl3bdW3XdV3XtV3XZV3XtV3XdV3TdV3XNV3XdF3TNZ3TdV6TdU7XdE3XdE3XdE7XdE7nNF3jdI3TNV3iNUnXOF3jdEnXOJ2TOU3jNF3TeE3TNV3TNV7TOZ3TdE7nNJ3TdErnNZ7TOZ3TeY3nNZ7neZ7mdJ7neJ7neZ7neZ7neZ7mvf///////++reZ7neZ7XeZ3ndV7XuV7ndZ3XdV7XeVnXeV3XaV3XuV7Xtq7WdV3rtZ3btVrbtZ3bum7rt77rt7r/77///7u///rv+7+v+77vu7rv677++/vv7/7v67/v67/v677u9r7v+q7bZV2XNQnWZA2CNUiDJEjWZU2HdQmTIEiDtJ3bulnv+m7qtm7r",
"urmfunqrt27q76qvq76+6/q+7/r+7/qut7qf+qmf+q2fur3a+qmf+q3e6q2f9m7apm3rtqnbpq2rtVnrem3Xdm3WdqmbtV3bpV3qpV3qZW3Wam3WtV3btV3atlnbtV3btV3bdW2Xum3atV2Xtm6XtV2Xdl3XtV3bZV3XdV3XZU3XNV3XdJ3XZF3TdUnXNV3XJV3TNV3TNV3SOV3TNV3jNU3TNV7TNV3TNU7XNJ3TdE3TNZ3TdE3TdE7XeI3XdI3XOJ3TeI3XeE3ndE7ndE7nOZ3nNV7jdU7nNZ7XeFrneI3neZ7neY7naZ7neZ7nea77///////7uprneZ7neV7neV7ndV7ndV7XdV7XeV3XdV7ndV3ndZ3XdV3ndV3XtV7XtV7buV3rtW7rtq3bu37r+/7/+//v7/7/+7/v677v+77vq77v+76r+7+/+7+v+76/u7qv+67vu77rq73rZV2XcF3TdU2DJEiCJAiWOljTNVyCZBmSYG2ntq3rp67fqn7r",
"u67v9q7v+rrv677u67qu6ru/7/+u6ruu636rt3qrt3qrt3qrt23u67qvu3rrpmrvtmrbum2bub3btm7au1mrdq2Xdm3XdqnXdm7Xdm3Xdm3Xdm3Xem3Wdm3XtW2Xdm3XdWnXtV3Xdl3XdW3XtV3btV3btV3bdVnXdl3XdV3XdV2XdV3XNV3TdZ3nNV3ndFnTdU3XNV3XdE3XdE3nNF3TdJ3TdE3jNU7XeE3jNU3XeI3XOE3XOJ3TNV3jNU3nNF7TOV3jNV3jdE7ndI3XeI3XdF7jOZ3XeJ7TeU7neZ7neZ7nOZ7neZrneZ73edrrrv///+//v6/reZ7neV7ndZ7XaZ3XeZ2XdZ3XeV3ndZ3XeV3XeZ3XdW7Xem3Xep3bda3Xeq3Xeq3buq3bun7ru72b/7/+7/7//7/++7rv+77/6/7v+r6v+7/v7/6r+7rv7/7u+77v676v9n7qu76bZV3XdU3GZEyCYA2SMQmWJVyCZQ3SYF3CpKnbur7f+m7rt67e",
"9mqv+mqv+q2b+q7u+rqv+/qu7/q+7/r+6qqf+63eurnb6q3fpr7u676u766u+77ap26rtqnbtm3rZm3vtl7btVnbtV2rtV2btV3apV3atVrbpV3XZl3bdWnXZm3XZl2Xdl3XdVnXpW2Xdl3Wdl3btV3btV3btV3bdV3XdV3WdV3XdF3TZV3XeZ3WdV3TdU3ndF3jdUnXdE7XdE3XdE3WOV3TJU6XdI3XNF3TNZ3TdE3TNV3jNV3TeI3TZI3XZE3ndI3XdE7ndI2XeI3XeI3XeI7XeJ3jOZ3nOZ7neZ7jeZ7neZ7nfd7nfd6nuf/7///7///7fprneZ7ndZ7neZ3ndV7ndV7ndV7ndZnXdV6XdV7rtV3rtZ3XdV7ntV2rtV7rtVnrtm7Xuq3bur3rt77v//7/+//+67//+7/v/77u+76v+77v+7rv+7rv+77u+7rv677u+7rr+67v9q7bZF2XdQmXeh2SYAmCJAiWOliXdlmDJAiSoK3f+q2vur3q+m7r",
"+q7f6q7v9qrvq72v+6qvq7q+6/++/7u+67vqp36b+63eurmb+7qv67r+67v+67ur9m7aum2bumnru63qq23Xul3auVnbtVnbtV3btV7Xdl3bdW3WtV3Xdl7bdV3btV3XdW3WtV3XdV3bdW3XtV3bpW3XdmnXdm3Xdm3WdV3XdV3XdVnXNV3XdZ3XeV3WNV3XNV3XdF7TdU3XaE3ndI3XOV3jdU3nNF3jNV7jNV7TOZ3TeI3TNU7ndE3ndE7TOY3XOJ3TOZ3TOZ3TOZ3XeJ3jdV7nKZ7XeY7ndZ7jeZ7neYrneZ/7eZ/3ue/7/+//v///v66neZ7neZrneV7neV7ndV7nZZ3XdV7XeV3nda3Xup2Xeq2Xem3Xam3Xap3btV7buq3bua3buqnrt37u+r3r//rv//rv/7/u+77u+77v+77v+7rv776v/76v/77v7/6v+76v+m7vq37ru7rrYV3WpV7WewmCpQ6WJQiWZVmXdQmSMQmToK2v9mrv9q7fpr7b",
"q73q+m6v+q7e+qrv6r7u6r6+6/uu7/q+77+uu7mbu7mb663a676u676u7/6u7/quu2nvtqnbdm7apr7v966btqnbdm3Xdm3XdqmXdm2Xdm3WZl7bdW3WpV2Xem3XZW3Xdl3XdV3WtV3XtVnXdmnXtm3btm3btm3btV3XtV3XdV3WdV3XdV3XdF3XdV7jdZ3XdJ3WNV3XeFnTdU3XNV3TJV7TNV7TeY3XdI3XdI3TNV7SNV2TNV7SNV7jNZ3TOZ3TNV7jNV7jNV7neJ3jeU7nOZ7jeY3neJ7neZ6neZ73ed7nvd73aa/7v////v///+/7aZ/neZ7neZ7XeZnXeZ3ndV7ndV7XeZ3XdV7ndm7Xeq3beq3Xdm7ndq3Xdm7Xem3rdm7rpq3buq3f+q7vt76v+/+/+//+/67v67/v67+v/77u+77u+77v+77v677u+7r/+7vv+r7v9q7v+q6rtfnb5l6XYQmSYEiCdQnWaUzGZUyCJEjGZKnf+q7vunrr+m7q",
"u77au7rrp76ru73a+7ru5vru77q+67u/67uv6rqv9mqv+7qb67r+6/qu67v+6//u6m7qtm6btm3ntmnr6q3q9q6btWqndq3Wdm3XdmnXel3btV3WZl7Xdl3bdW3qulnXZW3XdV3bZV3bdW3Xdm3btq3btm3btm3bdm3XdlnXdV3XZZ2XdV2XdU2XNV3XNV3XNV3ndFnTdY3XNV7TeU3XdE3ndE3XNF3jNV7TOV3TOZ3TOZ3jNZ3TOZ3TOZ3TNV7jNVrjNV7meI3XOV7mdJrneJ3neZ7neZrneZ73eZ+nfe77fZv7vv/7/////+//vp7neZ7neZ7neZ3neV7ndVrndV7XeZ3XdV7WuV3rda3rtm7ntm7rtl7buZ3bua3buq3Xuq3bum7v+n7rt37r+63v/7/+//7v6/7v+77/+77v+77/+/7v7/7u67/u+67v+77uur6ru77qu37qt77bZa2XZVnGdQmTIAmCJQiWNlnXZA2CZEiGYL2rt2rv9q7fur3r",
"+2qv+m7uu7rb+6rvq73u6v6u7/qv6/uu7/uu+/uup77+67ru676u676++/uv77u+67qbu2nrtm7atm7atr6v+7qrtl3btV3buVmbtV6Xdm3WeW3XdW3XdWnXZa3vv26bel2XdlnXdV2XtV2btW3btm3f9q3ftmrbumnbdV3rdZ3XdV3XdV3TeV3ndV3XdV3TeU3XdV7XeF3TdU3XNV3jNV7XdE7ndE6XeE3ndE7neU3ndE7XeI3XeI3XdF7jdU7ndE7neJ3jdZ7jeY7nOZ7neY7nOZ7neZ7nfd7nfZr7vt+3uu///////+//v+/reZ7neZ7neZ7XeZ7XeZ3XeV7nZV7ndV3ruZ3Xep3Xup2buqqruqqruanbem3rtZ3buanbuq3b+q3f+q3ru73v9q6v///v/7/+/76/+7+vu77u+7qv+77++77v+77vu77v6v7rq27r9m7v9q7v+q7rZV3WdV2TJV2CIFiCZEiWKlzWNQmXYE3CZLnf+q6v+q3qu3rr",
"677v5r6r927u6m6v+r7u5vqu67u+67u/67++7/q/+7nu67uu67vu67uv7/q++/u//7uvur2btm3ndq3bpm3r9n6vdm6buVmbdq3Xdm3btV7btZnXdl3Wel3rta3u///rdVnXdV3XtVnndW3Xtm7b6q7u+7rv+66btp3buV3XZV3XdV3XNVrXdV3XNV7XaF3XdV3XdE3XdY3XNV6ndF7XdE3nNV3TNV3jNZ3TNV6TOZ3TNV7jNZ3TNV7ndE7ndE7neZ3TOV7neE7neZ3neZ7neZ7neZ7nfd7neZ/7uu/7ue/7////v//7///7upr3eZ7meZ7neZ7ndV7ndZ7XeZ3XeZ3XeZ2XdV3bea3Xem7//7u/+/rvtq7Xup3bem3rtm7r9m7v9q6v9r7f+m7v6q3v+7+/+//v+77v+7v/+7/v/77v+7rv677u+7rrq67b+r7vuq3r5q7u+m6vur3bZV3WZV3HdEyCJAjSIQ2WOlmDdUyCZEiCYL3rq73b+m7vpr7b",
"97qvu7qv+7qv9rrr677u6rqv+7qu77q+6/uu/7u+q7qv67ru676+67q+67u/67uu//quu2nrtmqbumnbem3bpqnru5nbta3Xdm2Xum3mdm2ndm3XZm7XtV2Xdl3b6v6rda3XdV2bdV3btVnrtW3b+7/////v///vum3bdm3Xdl3WeV3mdV3XOVnndV3XdZ3WeUnndV7XaV3jdV3XNV3jdV7XdI2XOZ3XNV6XeE3ndE7mdF7jNV7ndF7jdU7nNZ7XeI7ndZ7jdZ7nOZ7jeZ7jeZ7neZ/3eZ/3ru/7vu/7/v//////////v97qeZ/neZ7reZ7ndV7neZ3ndV7ndV7ndV7nZV3rdW7ntVrrtq7u7/q+7/6uum7rdm6rtW7rtm7vqq3v+m7vu37rt37rt37r+q/v//q//7/+//7v+7rvq77v//7v+66v+77vuq3v9qrrpq7b+q7fuqnru27mcRmXMVmXZQ2GZBmSIAiWekjXYE2CJEjGZLnbu73rp77ru73r",
"+qqv+7qv67qvu3qv+q3u9rqr6/qu67u+6/r+6/v+67uu/7q+67ru676u+7u+//q/6/vvpn6bum3rtq2Xtq3Wtm3utm2bdm3Wulnbtm7bZm3btV7bdW3WdlnbtV7btbrbdq2btV3ntV3Xdm3bpm3r+7//+77/+/7vum3rtZ3beV3XdV3XdV3XdV3XZV7XdV7XdV3XNV3XdF3XNZrndV7XdI3XeV3TdZ2TeU3nNZ3XdF7XOZ3XOZ3TOZ3jNZ7neJ3jNZ7neI7neY7neZ7neZ7nfd73eZ/3qu//vu+7/v///////////++rvZ73eZ7nep7neZ7XeV7nZV7ndV7ntV7ndp3buq7XtV7Xeq3Xuq2/7/uu77v+uq3buqnXup3bum7r+27v9r7rt77qq63fuq3v9qrv/7//+vr/u7rv/77v+7uv+rqv+/7vu6rrt67b+q7buq3b6q7rtm7buq3bZV3WpV2XukmCpE2CdQmWZU2CNQ2CMQmTcKnv6m7vuq2btWrv",
"u77e676u+7ru677q667uqrqv/7qv7/qu67uu7/qu7/qv67qu676u77q+6/q/6/+u77++627qtqnbpm7bul3bdm6btmrrqp3btW3ntm2bum6rtV3apV7beW3ntVmbta3rdWnrel3adV6bdW7Xtq2f//7v/7//+7//u23bum3WtZ3bdV7XeVnndZ3XdV3ndV3nNZ3XdVrndV7jdV3XeE3nNV7XZE7ndU7XNZ3TeY3XOZ3TeY3XeJ3XeV7neYnXeYrneV7jeZ7neZ6neZ/nfd7nfdrnver7/v//+v/////////////7vpr3et7rea7neZ7reZ3ndVrreV7ndVrndZ3Xea3XemrXel3ndm7rtq7///q/6//uq67Weq3buq3buq3b+q3vu37r+77v+77q9q7f+q7v67+//7//+/7v+7q/+7//+7/v+7qv+77b+q3u+m7quq3buq3bpq3rdm7rcKmXtV7WZR3SIFiCNQmWeViDNFiDJFiCNWju9q7au1mHdWmb",
"+63v6r6u67qv67qv+7qr9r7u67q+677q7/6+7/+++7qu/7ru7/ruq7qv6/qu77u/+7v+66/e+q3bum3qtqnbum3ndm3Xtm3aeqmbumrr+7rbdm7ndm2Xdm3Wdl3btVmbdm2XdlnrtV3Xtl3qtn3r+7//+/7v//7/p63bZq3Xdl3WtV3XdV3XZV7XeV2XdV7XdVnXeV3XdV3WeZ2XdV7XeV3jdZ3TNV7ndF7XeF3jdV7jdV7nOZ3iNZ7jeZ7neJ3neJ7nOZ7neZ73ed7nfd7nfq/7vv/////7////////v///vq+reZ/neZ/neZ7neZ7naV7neZ3ndV7ndV7ntV7rtV7ndp3XtW7ndm6rum7+7/uu77v++67bul3rtV7Wurnru36r966v+////7/vqq3vtr6v//7v//qv+7/uu/7v+/6v+7rv+77vu67ru27rtq7bum7ruq3bem7bum6nZW2XdVmHNRmDZEiDJUiWNVnTZQ2SMBmTIFnvtn7rtl7adW3W",
"+qqvu77u6/6u676u677uprqv+q7ur7ru67qu7/qu7/qu6/qq67qu67qu/7q///q+7/r+77qbu6mbtm6buq3btanbpm6rdq2Xtm7btr3v677qtmnbdmnndq3XZq2Xeq3bdW7XdW3XtV3aeW3b+q3f/7//+7//+7//+37bum3btV7baV2ndV7ndV3XdV3ndV3XeZ3XdV2ndV7ndF3XeF3jNVrnNV7XeU3ndU7nNZ7XOZ3XOZ7TeV7neZ7ndY7neZ7neY7neZ7neJ/nfa/3fu63uu///////////////////+/7up/3ee7neq7neZ7nuV7ndV7ndZ7XeZ3XeZ3bdV7XeZ3bea3Xap3btV7rtr6/7/q++/u/+7rbuq3rdq3rtq7f+q3vu77///7u67/++37rq77/+7+/+///+77v/77u+7rv+77r+67v+26vtr7buq7buq3auq3bum2ndq3bJVyGZV3WZk2SIAmSMAmCdQmXIEzCJUiWdFzqq63vZWjXZV3W",
"q73v5r7u67qv+7ru6rqr5q7e+7qv+77q6/7u7/7+67+u/7qu67+u/7qu6/q+67/+67u/67/q9m7vtq3btmnrtm7bul3aulnbur3q6r7e+7qvu27mtl7bpV3buV3btV3bpV3buV2btV7bpq3btn3r+/7v/+7v////+77vu63Xdl3Xdp3bdV3WeV2ndV7XdVrXdV3ndV7XOV3XeZ3XeZ3XdV7XeZ3TeZ3XeJ3XeZ3TeZ7ndZrnOZ7jOZ7neJ7neY7nedrnfdr3bu/3et/mvuv////////////////////7v6qnfZ7rfZ7neZ7nep7ndZ7ndZ7XeW3ntV7ndp3XuZ3buV3ndq3Xup3baq3b+7+///v+77v+u67rpq7vqq3ruq7ru37rt7r/77////7v76/v+7+//7v//76v+7vvu77v+q6vu/6v+r7u+q7rtq7rtm7ruq3rtm7mtm7rum7rdamXuk3WZh3CZR2SIQ2WIF3CZQ2SYA3WIFnf+m7aZm3Xsl2b",
"9qqvu77u6q7u76qv+67e5b6v+mqru7qvu7q+67q+6/u+67r+67qu6/ru6vqv//uu//v+67ubu2nrpm7qtm7bqm2rtq3bta3bpm7v9m6v+7rv667bdmnbdm7Xdm3auWnndmqXdmnntl3buV3btm6f/7/v//7/+7//+37r926ndq3XuV3XtZ3Xdl7XdVnndZ3XeZ2XdZ3XdV7ndV7XeVnndV7jdV7nZV7ndU7nNV7neZ3XeI7XeZ7neZ7neZ7ned7nfd7nfe/7fq/3ve77////////////////////v6/7eZ/3ud7nea7nuZ7ndZ7beV7rdV7relrndV7ndW7nZl7ndq7Weq3bua3Xuq3r//r/7/++6/+++6rv+m7rtq7bun7r9q7v+r7/+//v77/++77v7/7v//7++7rv+77+u77u+7rv+67vuq7vq27vuq3auq3qtq7buq3rpq3buq3rZajbZRnWYF2SYE2CJEjCJR3SIF2CNUiGZFzqt73rtV3aZm3W",
"um3u+rrv677u+66XZViWpb3q577u9rqb+7qvq7q++7v+77qu/7u+67q+6/6q7/6+67u/767e+r2bt37bqq3btm7bumnrtmqrtm2btm3q9r7u677auq3Xpl2rdq3Xtp2btV3rtp3bZm7rtq3b+m3v+/7v//6v///+u77fu27bdmrXdWrndV7bZV3rdV7XdV6XdV7XeV3ndZ3WdV7ndV7ndV7ndV7neZ3ndZ6neZ3ndJ7neZ7neZ7neZ7nfdr3fu/3ft/7vd7nve/7/////////////////////+/7qt/rea/nep7nep7neZ7nelrnuZ3ndV7mep3bea3XZV3ntZ3buV3rup3buq3buqn/67+v/7v+77/+un7ruq7ruq3ruq7qu7nb+/7+67/+//7v7//v/7/+//7v+r7v+r/vu7rv+77v+q7au73r+q3bun7run7rtm7rtmrvuq7f6m7rZV2GdV2XNRmDJBjSIQmXYE3GJQ2SYA3SJVjvqn7rpm2btWnb",
"tq6bu73qq66WZVmWYAmGZVia+67vq77u+qmv+7qv6+uu7/6u7+qv6//u6vqu77vu7v6u/7rbu6nfuq3bum3qpm6rtq2bum3vtmrrtm7burnr677vqm3qdm7btWnbam3bul3buW3Wtm3aumnrtr3b/7//+7///+//+37uur3rtV3rtV3btVnXuZ3XdV3XqV3ndZ3XemrnZV7XeZ3XeZ3XeZ3XeZ3XeV7neZ3XeJ7neZ7jeZ7neZ7nfdr7vd/rfernbd7nve/7v///////////////7///////rq/7ea/3rt7rfa7neZ7nea7XeZ3rdV7Xea3XuZ3XuZ3XeZ3bea3Xeq3rtW7req3rtv7v/77/676/+76ru67buq3buq7btm7rtr7r+7////7/+7v/+77+6/7/67/v+7/v+7/uv73v+66v+67vur7rtq7rtq7bu63r+q7bur7bu73rtr7rZVzWIVmXcUmDJUyCJFyCZBmTdFiDNRmSMRna+q3etWnb5m6X",
"+m7r9qrv+16CZUiGJViSdVmXpamv+6nv667e676u7/q/7/qu7/q+7/qu6r+/+7u/6/qru2rv9m7u9mqf+q3fum3qtm7atmrv+23aqq2bum3btmmru27bpq2Xup3btp3adqnbZm7rpm7Xtm7bu33v+/7v////+7//u73rtm7bem2Xdl7ndp7bdV7Xaq3XdV7rdV7WeZ3rep2ndV7mdV6nda7naZ3ndZ7naZ7neZ2neZ7naZ7nfdr7vZ/3ed7nfZ/3vu+7v////////////////////v///u/rvd7rvu77uZ/nuZ7nuZ7beZ3ndm7ntaqrdV7ndl7rdWrrtW7ndm7ndm7ntq7aum7r6r6/+/7qu77ru77rtr7rumrruq3bqq3bum7v6v/u/7v/+/6v+7/v+7//u7/u+7rv/7rvu7rv6r7vuq3b+q2buq2bum7rqr6buq2v9q7vuq3f+m7rZW3WpV3WdVmDZFiGZEiHelnCJQ2SYEiCJAyau77rpm3atmna",
"u6mvur7e6l6GdR3SYQ2GdVjbpV2a+r7aq72vu7q/67u+67u/6/+u//r+6v+u/7uu/7ru5n7v6q2vtn7r5m7rp37rtq3bum3apr7rtmnbuq2buq3btq3aua3btm3rtW7Xum3ntm3rtm7rtm2rtq3a/6+///7v////u73buq3Xdm7ruq2rdW7XuVnrdV7ntV7XuV3rtV7rta7ruq7neq7nuZ3Xel7neZ7ndZ7neZ7neZ7nfd73ud/ned7nvd/3ue/7uv/////////////////////////7vtrrve77fqvneZ6reZ7reZ2nem6neZ7buq7XuZ3rda7Xup3Xul7rtV7rtVrruq3buq3rtv7v+77r+67v+q7ru27ru63rtmrruq3rtm7r+v6/+/+v/7v7+77v+/6v/77v+76v+77vu67v+77v+6rvtq7rtq7r9q7f+q3v9m7ru36rt76ruq3rcanbZQmXNV3SYGmTIRmSYFmTcVmDNEiDZUiW+m7utmmbtmmb",
"q77b662vuxrSJViSJViWdVmXdW3W5q6vu3rr676u+/uu/7u+7/q+6/uv6vq/67u/67uvt77au3rbu7nbu73a+q3eunnrtm7rt7nfuq3btm7bumnrtm7btmnrqm3apq3apm7buqnbtlnrZm7bur3b6/////////7v+q3buqnbqq3v+7rvtpnXep3btZ3beZnbeZ3XeZ2XeV3ndV7rdW7nep7rea7neZ7nea7neZ73ud/mft7nfd7nfZ/7qa/7v///////////7///7////u//v///vt7qva/7vp/muZ7nep7nep7nep7XeZ7buZ3ral3rtV7rtW7neq3rta7bua3Xuq3buq7rtq7b+rq/u77r+q7vqq7fuq7rtq7btm7rtm7rtr7b6/7v//r/+77v+7vv+6r/+/rv+77v+77/u7nv+q7quq2b+m7vum7ru27ru27rur7rt67vun7rt77aZV3WZV2XcVmDNViCJEzGdQ3WZA2SIQmCJRmDpb3vpn3q527a",
"+7qv+7qr+16WMVmHdEiHZVzGZl2a+r7u9rqvu7mr67u/67u/67++//qu6r++//r+67+q+7qb+62v+q2f+rqvu7nb+q3b6q2bum2bu2nrpm7qtq3bpm6ruq3btm7rtm7rtq2btm6buq3Xtm3rtm7r9q7vu37r+67vpm7rtm7rtm6rt37quq6bdW7XqV7Xem3ntV7rtV7rtZ7buZ7nep7neZ7neZ7neq7nep7nfd7neZ7nfd7rfd77uev7vv/7/+///////v//////v+///v///u/7eq/7vu/3ep77ea7nuZ7rea6ntV7neq3XuZ3btZ7buZ3beq7rtq7bup3bem7qeq7bua3buq2r9r/v+r7qu77r+q3ruqnbqm7ntl7rtq7bum7rur7/66//+//u+77/+77v/77v+7vv+77uv7nvq77rt67vuq3ru73r9q7uurnrt36r+67f+mrr+q3rIR3WdUiXNRmTIAmScRmXZFzWYFmTMBmTIQ2Wobnrpm3a5m6b",
"67qv+7qvu1nCZQiWYRmWtVmWdViXp37q627u6r6u//quq7u+6/uu7/uv6v6u77++7/7u677u6r3b577u6/7u627up37qt63fuqnbtn6rtr3bum3rtq3btmrrtq3bpr7vu2rbum3rta3buqmbtq3fun3bt73at37btm7beq2Xuq3rur7rt77rdl7rtV6rtZ7baZ3Xep7XeZ7neZ3rda7nuZrnep6neZ73ea+3ep/7fd/3ed/mvuv7/u///+/////7v///////v+/7+u//v6+7et7mvu/ruZ6nuZ7nep7reZ7nuZ3XeV7rtV7neqnntV7ruV7quq3Xum7rumrruq3buq3rtq6bur7r+q7uuq7vtq7ru67bum7rdm7ruq3rtmqrt37qt77+/67u777v676v+77u+7rv+76v+77re63qu67vur3b+q7euq6fum3r9m7r+7rvu77v+q6bun7rZV2WZV3WpV7CZRnWZUzWIVmHYA2CNUiCIBmTtLrvpm3eprna",
"+76u677uqx6WZWmXZU2Gemmrpm2W+66vt77a+7qv67r+676++7u///qv5r/+7/q/67++7/qvu37u+rqv+/qv/7qrt37r5m7a+m3au2nbu63ftnrrp26buq2btmrbummb+q3f+mrrpm6btl7buq3btqrf+m7v9m7rtm7ntq3Xeq3atm6r+r7ruqnXeq3Xup7buV7ruZ3ruZ3buZ7neZ7meq6neq77ue/rvd73ud/nvd7rvu/7vu///u///v/7v////////+/7vu77v//rru7nfq/7eZ73eZ/rvZ7rvZrneq7Xep7rtV6ruq7auZ3buZ3bua3bum6ruq2rtq6rtq7rtm7rqq3ru73ru63ru77r+q7fum7ruq3Xuq3rtqrb+r7r+q3ru/7v767u/77v+7/v+7/v/77/+77v+2+XZRmWYbnru67vur3rur3ru67au77b+77v+77uu73b9q7fdajb5W6q5l6WoF2WdRmTdUzWJFiTIA2SMQmWsLnvtmnb5n6b",
"67qv+7ruqx6WelmWcAnWZViWpV2G+7mv+rrv6r6u+7uu77qu7/ru6u7q5v+u//qu7/qv//ru666v576+67+++7vv6m7utr7bq73b9q7rpm7upm7rtm7rtq3buq3buq3btmrrtn7ru63aua3btm7rtn7rtq3buq3buq3baq3Xeq3Xqr7rtqrvuq3ruqrndm7mdq7ntZ7bea7nuZ7quq7neq/3ud/nft7mfp/7ea/6vu/7/v///+///u///u////+//u/7qu/7/u//vt73eZ/7ud7nfq7neq7nea7neq7neZ7rdW7nua3u+57ndq7bumrrtq7rtq7ru67u+77vumrrum7rtr7rqm6bur7r+q3rt66rur3rpm7rum7ruq3r6//uu77b+77//67/666vu77u+7qv+76v+6+vulmGNQiTcFiWpq3au67f+qrv+n7ru73u776v+77rummXpq3uZambpV7WZViDJBjWYU3GdVnHZFiCJViDJFiDdKnfpn3q566b",
"666q+7qvu1qWIRnSJViHZV2XdVmb6m7u663u667u6vqv+7u/+uqbZmma5rr/6/uv/7v+7/q/+7ru+7uv+/qv/7v+q72fu33qt76burnf+67v+37qtq3e+qnbuq2buq3buq3bpm7rtq3bqm3rtmrbuq3bum6vtm7rtmrrtW7rtl7rtm3rtm7rtq7qu67Xup7ruV7rep7ruZ7meq7neZ/3eZ/nfp7nfe7nfer7vu/7vv///u/7vv/7v///////v+/7fu77vu/rru6neZ/7eq/3ep/reZ73eZ7nep7ruZ7nem7muZ7bua7v/27ruq3rua3num7rurr///7v//rv+76ruq3ruq7ru63rt27vu7rrur7buq7rta3rtq7rtq7v776//67u6v+v/67u+7/v+67v+7/v+77vummXZV3XNViCJUyGJFju+q3v+m7v+67f+v7v//r7+26atlnXdWnrZVyXdV3GdU2HdEiXdVjXZFzWIFmDNEiCdQnSYanvpm2WdRmW",
"+26W+rqvuxrSYRmScQmWdhnWoVmW+7ru6rqv+rmvu7qv76qaZmmWZR2WtWma/7+++/uv77/+67qv6/6u//r+6/uv+7rrp77bq73a9m6rt7qv+r7v+m3rtm7rpm7rtqnbtm7rtm6rtm7rtm7qtm7rtm6rtm7rtm7rtl7rup3rta7Xeq7Wel7ruZ3bum7rum7neq7nqq7nuq7rud7rue7nut7rfe77qe/7/u/////7/+v7v////v///+//vu+7ud/7vu/7vu77eZ/7ua/mvp/neq73eq7nup7ruarnuZ3buZ3rdm7ner3vqq7vuq7aum7rtq7q+/+v/7v/+7/v+77vum7qtm7r9r7v+r7ru67fuqnruq3rum7rqq3v6q3v//rv67/v//7u+67uu77uur7r+77v/6r/alnbtVmXdUiXMBmTNajru7rb+76vu63v9rq/+7/uq7mfu23WdmnvZV3WcVmXcFmDJVjWdVmGdlmTIVjCJUiDJUiXcFmWJQiGYAnW",
"qm6Xorqvqw6WdEjWIVmXYV3WZR2b7/qv67+u67qr976u66qXdVmXdVmHtl3Wpqr+67v+7/6u77/+67uv6/+v77/+767eu3rv+q2bu7nbu73b+66v+67v+qnbu73bur3bur3auq3buq3buq3buq3buq3buq3buq3buq3rdm7req3rup3rua6rua7neq7ruqrreq7ruZ7reu7nfq73ep/nfqv7vu/7v//7v//7vu//vv/7v//7/+/7vu/7qZ/3vq/7vurned7neq/nfp73uZ7rfa7nuZrrea7neq7Xeq7neq7XuZ7rtbrr+q7bqq3rtq7ruq7v//r/6/+v/7rv7/7vu63rtr7r6r7v+7rv+r7ru67vtr7rpq7fun7rur7/6/7u/77/67/v+27r+77ru76v+r6v+77vdlmXYU2HdUiCJUyGJGjuu77vu7rru36ru77/7/7/+rmfu1mbdV3aZVzWZB3WZV3WIB3apa2Xu13GJFiDJFyCZEyGJAiXMFnSJUyC",
"YVnW5b7uuxrWYW2XZR3WammGZVja6/qu77ru677uq77u666GdlmbdVjWZm3aZm2u//q/6/uv//qv+/ru7rr+6/uv777u966f+27b+q2v9m6v+7rvq77qu77ruq3au62bu63bu73bunrrtm7ruqnrtq7rtq7rumrrum7nuq7buq7Xeq7bul7rup3req7ruq7ruq7quq73eq73eu7nru/7vu/7v//7/u///u/7v//7////v//rvt7qfdrnfu/7fu/neZ/7uZ/rvZ7nuZ7rea7mep7rea7nep7ruZ3ruZ3buZ3rtm7auq7rt27rtq7bum7qu77/77////7++77v+77rqr7bqm7v+r7uu77vu77r+m7rum7r9q7r+q7r+76/+7+v+7rv+67vr67uu77f+r7r+7/u+77vql3WdRnWJVzWYAmSMWnr677r+26btm7v+/7v/7v/672ut1nbtV3adVmXcVmXcVmCNVjWpm3WZRmXIAmSMRnSIQnSIVnCJRiCZEiG",
"JR2SYW2auw7WZVmWZViXtqnbpl2W+7v+6/+u77qv67ru6n6WdRnWZRmXsVnbpm3u6/vu77++6r+++7u/+/qv/7/+77/e6n7qt7qbt37rt7rv+77u667fuq7v+r7rumrrtn7rqm7ru63bu67auq3buqrbum7rtq7rta7ruq3naq7ruq7rua7rua7nqq7neq7rvu7rvd7rvav7ru/7v//7/////u//v//7v////+//vu/rfu7mfd/7ue/7vq/3eZrrvZ7nfp7rea/nfp7ruZ7nuZ7ruZ7neq7Xam6ndq7Xem7rqb7ruq3aum7muq3ruq7ru77u//6/+/vv/77++7vv+r7v+77r+77/677r+67uu67rtr7ruq7f6q6f+vvv+/rv+77v+7rv+27v+77r+77v+77ru6rvdmmbpV7aNQmWdViWZVjuu77v567v+r7v+/qv//7uu7qeu1mbdVmXdRmbdVmHdV3TIVmbdWmXcl3WYAmXYAmSIA3WYA2WcFmTMRmT",
"IRmXdUmXZVjSIR3SNRnWZVmWtlma/7q/6/qu676u+7qv+6qWsVnapV2GummbpW3q7/7+q/q//7u/67/u776++7v+67/q+62v926b+2rv+63e6r6v+7rv663eur7r+67vuqrrt77bun7rur3ruq7r+q3ruq7qum7ruq7ruq7ruq7ruq7req7ruq7rud7rfuqruq/7uuv//u///v/7v//7v+/7v//7/+///u/7uq/3et63ee/nfu7rvZ/ned7req/3eu7nuZ72ep7ruZ7neq7neq7nem7rtV7rup3rtl6rtq7Xu67qpm7rtq7buq7bu77b+v7/77/+/76v+/7r+77/+76v+76vv77v+r6v+r7rur3ru2rv9qrv/77u/76/+76v+77v+77/+67u+q7uu77q+67vtn7rZqmbtl2WIVyCJUiGJKjv627uu26W9rrvq/6v/7//672uu2nXdm3aZVzaYV3WYRnWJVzapV3XZR3WIBmSdR3SYVmDJR3WZA2WJFiD",
"ZB2SdViHdVmHZVmHZViXZlzGZVmb+7qu7/7u76vu77q+62/WpV2aZR2Wtmmbum3+67vu77/+6/+q//qv67ur7/7+777e677e+r7a+r3qp77v+63u+76u+m7v+mrvtr7r/77/u7/rq67qq67ru73buq7run7ruq7rqq7ruq7nuq7nuq7nupvrvd77vu7rvu/7vv/7///7v//7v//7v////v/7v//7vu/rfu6nfd7mfq/3eq/3eq/3ud7rva7nvZ7rea7nep7ruZ7rea7nep7ruZ7ndq7neqrbuW7rdq7bem7ruq3bup3rum7rurnr+q7v6/7u//r/+/vv776v+7/u677v+7v/+7/v+7/r+67f+qrr9q7r5b7/6/7v+r7vu67v+76v+r7uu17q9r7v+67vu6nbum7rdl3WZRnWdQmWYA2CNVju+77v+16Gtr7v+77/+7v/u3ruqy3WpV3XZV3WpRnWpm6DdVnapm3apVmXJUiHYVmCNFiTMRmSYVmHdQmW",
"IRmXcVmTcVnWdFiXdR2WeqmbpR2q+7u/67q+67+u67/u66uHdVmHdVjWZW3apmnu7/6++/u///u///ru777+67++u7rv6r2v+6mbu37v+63e6r6v+rqv+7qrt76bu27uuq7q+/7/+7//+7/v/urv+q6vuq7ruq7ruq7quqrruqv7ru/7vu7//u///v///////////u//v////u///q/7vu6rvt7qfu73uZ/7ua/3ud7rfu7nfp7ruZ/ruZ/ree7neq6neq7nuZ6neq7nuZ7rtV7qua3rta6rum7muq2Xuqnrpq7Xum7rpq7r9q7vt7rv//+/+/+v/76v+77/+77/+7/++7/+667uu7rv+q7ru63vur7v+v7v777qu67qun7q+67u/67valmXZanv+r7vur7rt7rvZlnXZV3XIUjGJVjWIGnuu7qvu13Gtbrv+7rv/77u6r6bulnbtV3adWmapr2v9a6GdVibpmma5m7GIBnSZUzGZEiXZVjvZamXdRmT",
"ZU3WZR3WZVmXZRmXOljGZm3Wpl2q+7qu+7vu76ru77q+62+WdliaZRmXsVnWZm2v67/+67/+6//u7//+6/7u67/+77+u+7rr977b+7mrt7rv+72v+7q/+7rv9m7v+q3v9n7vqq7ruq7ruq7/+r/7///7/////////u///u///v//////////////v//7v//7v+///u/7uu/rvu7reu7quZ/7ua/3eq/meq/nep/rfu7nfq7nuZ77ea7nep7ruZ7ruZ7ruZ7ruZ7ruZ7remrneq7ruqqXum7ru67buq3ruq3buW7rtm7run7qu77r+r7/67/+//qv+7v/+7/u+7rv6/7v7/7v+r7vur7ru77qu77r+7rv6r7qu77rt77vt67r+77vtm6Wth3XcR2Xpanbtm3r+27vemiXdV2HNR2SJViCdFju+77vuxmT9q2f+q7v6/7vu2naZliGZVzqYWnvpqmbpV3WIWnu627qp2nWIRmTMQmWIB2aOmmWZVyGJUyG",
"ZUjWZV3aYW2XdVmXZViXdViadVmb77qv6/ru767u7/6u/6qHql7btVmG+l3apm3+6/qv//q////+7/7u7/qu//qv//r/777e626au37v+36ru7rv67/u6/7u6m7u9r7a+67vu73v9m7v+q7uuq6ruqrvuqrrqq7rv+7rv+///u/vvv7rvu/rvq/6vu7rvu7rvq7quq7rvq7nfq73vt7rvt7rvZ77eu7nfq73eq73eq7neu7naq/neq73eq7meq7nuZ7ruZ7buZ3bem7mdq7bua3rtW7ruq2rtmrrqq3bum7rtq7rpq7b+q7rt7rvu7r/7/6v/7/v/76v+7r/67+///7u+77vu77ru37qu77bu77u+76rtr7ru77rq36rum7v6r6Xtpnbel2XdV3Xtb3r677v+77vZl3GdViXNQiWYA2WMGnv677vql2Wtb7vu77uum7WZV2WdQnSYAmWcVmrdW3WdVmHdVjapmrapm3WJFiDJV2DdViTcQmXcVmXcFmT",
"IV2HZR2WdFjWZViHdVmHpVnXZm2q/76u667qqlqbprr/62+WtRmWYV3WpWmbum7uq7/+7//++//u76/+77/+67u/+7u/+7/+u7mb+77u5qrv977u+7qv+7qvu73rq37ru73au23qq76rt77b+77v976ru67vur7ruq7ruq7ruq7ruq7ruq7quq7ruq7ruq7ruq77eq/7uu7ruu7rue7neq7ruq7neq7ruZ7ruZ7rud7ruZ7ruZ7rqZ7ruZ7ruZ7raq7neq2neq7qtZ7rup2rtqrbaq3ruq7ruq3rtm7rqq2ruq3aum6ru37ru76bu/6/+//+67/+667++7//+7/v//6vv77q+67u9q6v+q7v6r7v/7rvtbnrq77rt77rtr7ruq7Xem3bdV3XYV3Wpanf+r6vu77uOliXpV6aNViCJViCJVjuulmXZR3SYWnW6r3vu1nWdmnXdQ2WYQmXYFmHdViXtVnTIW2atm2btmmXdUiXcAnWIFmHdFiGZAnWZUiH",
"NVjWtlnWZRnWYV3WdRjaummapR2q+/quf1mGZViXZW2q6q/GZVyXdRmXdl3aZmn+6/uv//////u///r+6//+7+6u+/qvvmqrdlmXpr3v+37u6r7u676v/7qv+r3au72ru77ru7nv9m7ru77rq73v+7rv+6rvuq7ru67ruq7ruq7rvq7ruq77uu7ruq/ruq/rua/ruq7qua7nvprruq7rua73eu7rup7req7nup/req7quZ7ruZ7ruZ7req7ruZ7rua7Xqp7buV7rum7ntq7rum7rum6rtmrrqm7ruqrrtq7bur7r+q3v9qrv+67v+7r/+7v/7/7v/7/v67/q+6rv67/r+7rvur7ru7rv+77u+/7u767rpb7v+r7qu77ru27v9n7WZq3XZl3WdVnXtb7v+7rv+7rvZmjXpV2bZQySZliXdVjuZViXcUmCNUiHpL3ue1mXdV3WYV3CJFjCZV2XdVnXYW2GdVjap6mbtmqXMVmDJVySNViWZVnaZViXIV2C",
"JViWdmmXcRmXdWmXdlmbpqmbumnq67uvqxmWdV2WtVmbpW3WYV3WYVmXdimXtW2v//7q7////7//66+u/7u/67u/+7vua1jWZVmXdmma+rrv+37u+7qv+7rv667v9rrbq72bu27rp77v5m7u+6qv+7u/777bu77q+qrvqr3rqq6ruq7quq7ruq7ruq6ruq6rup7ruq7ruq/ruq7req7nuq7nup7ruZ7ruZ6req7rua7neq7ruZ7rua6nup7rua7Xeq3ruZ3rtq7Xumqruq7qta7Xqq3buq7buq2rtm6ru63u+qnbu7rru76ru73uu76r//qv/7/+677++7+v+77v+/7u/67v6m7ru77v777/677vum6GdViauq3v+q3v9rrrq77Xdm3aql3WZV3Xpf2v+77u+77velmXdV3WNRmSYVmWNVjuJliXdVzCJVySob7vux3aoV2bdViGNhmWYBmXoV3apW3SZWif9mmv5m3aZUiHNVmDJVzau2nqtqmXdViX",
"JVzWZV3GdVnWZVyaZVzapVzapl2u//quf1nWpVmXdWnWpV3WpVzadlmXtmqboW3+67u/+//////+667+6//+6//u7+7uam2Xdl3apW2X977u676v+r7v676u+3rvq37v+77r977v+n7q+77r67+v/7rv67/qq73bu63bu67bu77r+q7ru67rq67rqq7ruq7ruq7quq7rqq6ruq7nuqrreqrreq7qua6nuq7rua7mup7rup7quq7ruZ3buW6rdm7rql7rum7qua3q+q7rtm7rpq7rtq6rtm7quq7bum7v+q7fqr6ru36r+37v+rrr+76v++7u7/6r+76vu77vu/7vq77vu77rtr7r6/6v+/rvu26WdmmXNVnHZWnv666v+77v+76Xul3adV2XdV3Wtfnv667r6r7vZh3WYVmXdUiGNFiHJV2WYF3CJQ2WdQnWpL7uu1nXZVyWZV2CZQ3WYV3udqnvpW6HdVie626e62qaNVjWdRmTMRmbam2aZWnWZU3G",
"NRmXd2mbZVjHZWnbtlnapm2admmbuqmvaxnWYV3GZm2XdmmbcRmXZVzapl3qZm2u+7qv//v//7///76v//ru77/+7//+tlnKpRmXtlmb6ruv+rqv+7mv+/7vq77q663v6q3eq27up77v+qmv+77+6/6u//qv+q7rurrrur7q+2qrtr6rurrruq7vuq7ruqrru67ruq7ruq7ruq7ruq7nuq7nuq7req7rup7ruq7rua7rua7ruZ6buq6ruq3nuqrruq3qZq7rtmrruqnrqm7quq2bumrruq3rqq3rq73qu7nr+/rv667u+q7uu77u667u+7v/+/vv+/rv+7r/+7rv+v7vu6rv+q2r+7/++7+vv17Wpl2XdVzWNWnu+r7v+77v+76btW7WZl3WuV3Xob7v+6+Xpa3qel3WpV3XYQ2WYAnWYA3GJR3WZU3WYAmW4LrbZVmXph3qph3WYQmWYGnqpm2atlmWcWmv676e6n7aZVmXJVzCZFiXdmmXdlzGZR2S",
"JVjWtqmbdmnWZWmaummbtmmbtlqXdlnqa13WpVmXdWnWpa3WZV3WZl3Wpm2Htqnv7/qu+////6+upmrq+/+///r+67//am2XtV3atm3a9r/+676v+77u676u+76v+7qf+77vunnv+rqv+76v+/qv+7u/+7q/u3qv9m6rt27rqq7vuqnv+q7rq62r9q6bum6ruqnrqq7ruq7ruq7quq6ruq7rqq7nuqrneq7qta7rqp7bup7buqnruW7ruW7rtl7rul7ruq3aqr6rtq7buq7buqrruq2run7rt77a+q7f6q7u67/+/76vu7rv6/7v6r7/77+//77u/76v+76ru77r+6rv+r7rq77v+7+v+7rv717adWnWJR3SYW3v676v+7u/+7rndmnXtV3XZV3XtfnvalnWdRmWZVjbdVmHdQnWdlmWZFiTIR3SYRmTIR3Sob6rdRmXdVnaZVmTIV3GZV2bdmmXdV2HdWiup7qu52qadVjTZV3GJV3WZm3aZVmHZEiC",
"YV3WZVnWZm2bsWmbdmnapm3apm2Wdm3ee1mHZV2WtVmXdRnWYS3WYW2Xdlmbdm3+677v6//++mrbdl2bpamr+vuv7/++dlnWZl3Wpmnb6vqv+7vuq77u676v+7ruq77u9q6bdm3q+77f6r7u677u+7qv//qv+6rru67fqr7qu73au77r5q6fum7vuqnvur7ruq7buq3qtqrbqq3rqq7rtqrbuq7bum7rtm7ruqrbua3rqa2ruq7rtqrbuq2ruq7rpq7buq7r+67bqm6vuq2vur3bu7rbu63qqq3v+q7u+r6v//q/+7vu+72r/7/+7/7+7/7u67+v+7rv6r7v+77u+r7v677v+/7u777u//7u+17qpq3bZV2XNaju+7rv+77v+76btW2Xul3WdV3Xpb7/elnXYU3XcFmXZVzWYQ2WZVjXIR3WYBmWZQ2WNliWoLqbdVmXdViXdVmHdRnSYWiXpl3apm3WpW2e67qe67reZVmXdUiCdBjatmqbcV2CIAmC",
"NViXtm2Xdl3apW3ap22qt2matlmbdVmbZh3WdViXdmnbpV3aZW2Xtl3atm3Wtqnu726q////u27aZm3bpm2a+7/+67v/qmmXtVmbem2W+7/+67+/+7qv+rrv676/+7qrZRnWZVmapr7u+7qv+7qv//qv67+++67e6q3u+q3fqr7b6q3u+77q+6rr+q6bu6mbu63qum7rqm7ruq7buq3quq6ruq3quq3quqrbua3rqm7ruq7bum6ruq2numrrtmrrtm7qqq2ruqnvtq7r9qrbu6qruq3q6m7v+q7e6r6r+/v+77/+6/6v+7rv6//u+7u/+7+v/7rv+77/+77v+r7v667vu76v+7vv7/6v+77vq17adWmXZVzWZazv+/7v7q7v/vrXpW7btV3XZl3WdWnWZl2XdVjGZWmXtmrbZRnSJR2WdFmGtR7qdVnWZVmDdVnWZVyWYl2aYV2SYV2GZG3apm7apm3GZm2u67qu626qdliTIAiSIFna5rqaJQiSIEiC",
"dRmbtVnbpV3atXmeqmneq7qbq22GtV3WYVmHZV3GpV3apWnboW3atVmXummrtWnrtlmb6v/+t2qbdmjWZm3b6v++67++dmnbpV3Wuq3b6r7u67/+6/6v/77u677u677vYV2XdVjXtanv677u676vu7qv+7uvu7nru26v9q7u9mrv6q6v+/qv+37qp27uuq7vur7rp77qt66ruqnrqq7buq7buq7bqq7rtm6ruq7auq3qpm7quqrbuq7buq3ruq2rumrrurrbu67a6m7u6m7v6r7u677qt76b+qnru72v//qv7/ru777u777+7/7u7/rv7/7u+77ur76reqmru/7r+77v+77u//7u/77uu7qr+16XdmnXZR3SMWnu+6qrdmmX6r7btV3WZl3Wuq7bdUiXdV3GdQ3WZGzqpl3aJR3SYUmHdVjXpV2aZUyGdEiGJFiHdWnapm3apl3GZR3WoW3apm3apm3Kpb2u666a6lqGdVnTIQmSYAiWtrqXIAmSIAmR",
"JV3Wpm3apm2bpXmrp7mu57mut1nWZmiXdVmXt1nWZl3aYV2WdWmXdimbtmmbtl2atWmX+//vqm3rdl2bummX+7/u/7r/Zm2XcSmXtmmb+v7u677uq76/+7u/+7qv+7qrZW3WZW3aprmv+7rv677u+7qv+77+q76b+6rv+mrv6q6b+77u777+667u6q6rt3qrt3ru677q6m7uuq7auq3qpm7quqnrtm7qqq7rtm7ruq7buq7rpq6rtmrrqm7qqq7buq2v+q2r+q3rtq6vtr6q+/u//7rrq27uur6v+rrv7/7u//qv+7u/+7u/+7uv+77u+7rv767vqm7aZV3Wpanvu7qr///u7/6vu77r+77ru1ratVnXZVzWYW2/+q6bdl7X9v6btW3Xtl7WdanXdl2HdFiXJV3GZV3WZm2GdhmXdFjSYV2GdRiXcVmHZFzGZB2XdVmbtlmatlnWZViXpGmf5nqu5mmatmmurxqSZQmSIQmWIBmSIAmSoWqCJEhCYAmC",
"ZBiWta3fum3atnquq2nu67qaq22atW3WZlzWZlmXtm3aZm3atWnbtl3apm2btmnbZl2btmr+tm2bdWmbtmnr6v+rprr+Zm3WZm2Xtl3a67uv//rv6q7u//ru7/6/+7vudWmXcVnbuqm/+7uv+rqv+7rv67qv+7qvt37qp77bu3rr677u67/u67uv+27u+q3ru77+67uvu7rrp36ru7rbu77bq66buqrruqnbqq7qpm7qqm7qu27ruq7auq3rtmrr6q7au6rbq27u6m7u+rr/67v+67/u6r7ru7mb+66q+/u/67/u777u6/+v/7rv7/7u67+v+77upm7bdRmXda3u//7u/7q/+7/aqq7uu7qv+13bpW3WZV2HNWnu/67aem2btarbpa2btl3Xtl3bOViXdV3WdRmTdVjapV3aZUyWcVmHZWjWZV2adQnWZlmXZUzWZV3apmnWZlnGJRnWoW3u566u52qaZW3+qwmWYEiHZA2SIAmSIBmSYKmTIRmCJEiB",
"YAmWZVjapm3a5rmuq7qu63ruq2nWpmmbdlmbdW2WtmnbpW2bpW2bpm2btm3qpl7Wdm2btVmbdmmXdl2bdm3a+7/rpv2vulnbtlnbtmqb+v7+q67atmmv+7+++7v+6/6rZl3WdWmbpf3u7/7u677u677+677u776u+rrv6q7uq72v+r7q677u677uq77aqr6a+7qv676+677uqr7rtm7q6q3qu73qt27uuq7quq3buqrb+q2rtrqb+q3rq27u+q7utr7q6r2r+q7u9qrv6v6u//qv/7qv+6qf+76ru7r/7/6u/7r667+7+7r66/7u666v+67++/rvpq3adW3atWn/67/+6//+u6rrtq3u+r7vu17atW6XdVnWdajvqm7XdlnXtVmXdm3XtV7auarbZV3WZVzWZVzWYW2btm3aZlmHdBmTZW2Xph3WZVyWdRnWYFmHdGjapmmetl2WIAmWpLmb6rquq1qGZFiWZUmWIFmCJEiHNEiGJEiCZKmXJEiCIAmS",
"IVmCJViat3qr5vquq7m+676q627Gpm3apl3GdlmXdmmXtmnatmmvt2na9mnfpm3Wtlmbth3XpV3qdmnrtqnbpm6atqnvZm2bpV3Wpm3b6v/uv23apm2bpam/+/uv/7vuZV3GZW3qtvn/67++77+6+7/u677u677uq76u+7qr+6qv92qvu7qr+/qvu7mr+63u+/qv//qu+/qu+6qf+rrbq66vtqrbqr6r9mrv5q7uqn6ru6rv6q3vurqr9qrbq36ru7mbu67uu3rrq37q6/6u/7v+67qv+7qv+rru6/+++7v+67uv/7qv+7vv+7qv+77++7rv676vum6bdVmbda3++7u/+7v7+2qbdmnXpvnv+17aZW3WdVzWdVnrYV3WZV3WZW3Xtq7aul3atq3rdh2XdVmbeh3WdWnapmmbZl3WZVjCZVyWcVmGdhmWIV2WYAmSIVmb537aZhmCJViCYFmCpbmuaxmSNU2WYEmGZAmSIBmSZEnSZAmSZV2WYAmSEAmC",
"ZEiWYUmWpbmv5rqu67qur2qGpV2GZGjaZl3atVmHtmmbtlmbpr6u5mqfq32rt2rbpW2bpW3WZW2btWmbtm3apV3btV3adm3qtl3atm3a6/7/qlnbuVmbtvm/v77/6v+rtV3aZW2bprq/7/qv+7v+67uv//qv7/6u7/qv67qv+7qv+rrv677uu7qv+77qq77u67qr677+67u/q7rrp77qu7nbq73u9mrv6q6v+qnf+qnrp76bu67e6q3v6q6v+q7u+qrv6r3aq77u+rqv+vr+67+u+7uv+77u6/7u7/7u77qv+7qv+7u/+7q/+7r/677u677q667upm7qZV3Wdqnv7/7u7/6bpq7aZW2Xtb7ru27Wtm2XZV3GdV3WdV3atV3XdVmX+q7b+l7bum3aeVnbpV2XdlnXZWmbpmmauhnWZV2GdWmbtmmbpR3WJQiSIAmGJFiC6m6WVEiSYAmSJRiSZeiqZVnCJVjSJViScAnWZE2DNUiDJEjWJEnSJEiGJEiC",
"IRmXZFiGZWnqpmqVpan+a1mWZQmWZFiWtlnbdWmXtmnau2nbprn/62qa+6meu1mbdm3rpm2bsVmbdmnbpm3qtm7aZm3WZm3bpm3bpm2bum2qv22bdm2buq3ur6matrrupR3WZm3qdr3+67++7/7uq/6/+6uv/7r+676++7vu6/7u676uu7mv+7qv+rqv9nqru77u+7qv676u+2ru6q6f+q7u6m6ru7qrt77aq76ru7qr+67u+rqru7qru7mb+2qv676uu7rr666fu7ru67/+67ru677u77qv+7q///ru67/+67/+67qv/76ru76v+vqv+/7u//r/pm7bZW2Xdq3+67+v//qb+r7bpV7XpambpVnrZm3acWmXZV3apW6rdlnWZW3bpq3apm6atq7rdlmXdWmXdm3atWmb+2quZ12WNVjXoVnapmmbtlmCdQmWYAmSYAmSpFmBJUiGJFiSIVmGZGmWYAmWZE2GZA2WIUmTMFmWNFmTdU2SZVqWYEmWJRiS",
"ZVmCZVmWZWmWZVmWZVmqZRmWZEiGZAlSZW2WYAmW526ep73epv7u63qu67rup27atmmbtm3WpW3atqmfurmbtqnbpm7bpq3atm3apq3bpl2bdmnntmnrprn/u2nbpv6rdlmbdW3aqvmv77u/61uatmqq//q+67+u7/qvq26qprq/7/qv+7uv+7qv+7qv+7qv+7qvq77q67q/67+u+6ruq73u5r7qq73qq77u+qmv9q7uq73qp77e+nrr667uu7qv/7qv+rqv+rru67q/67uv7/6v+7uu+/ru7/ru67u/677u6/qu+/vrpmqbtqnu7/7ur77v67/vummbtV3adWnrpV2q//6b+mmbdV3aZV3Wdl3btmqXtV3atVnbpW3admnHZV3a+r7u+67q+q7fehmWYFjbZVnbpX2q57ruq1mHYAmWoG3qpmmetgmWIEmCJUhGJBmSIVmSIRmRYAnSJVmWIRmSZVnCJUjSJQmqJRmTdamnNU3CZQ7WaVqWJFySJEiC",
"IV2aZVmGZVmapmmWYhmWYUnWIVmCJViSYUmCJRmWpbmq67mbpamu72qq67qaZWjWZanbqm3admnrpn3v576btm3atl3atm3qu2qb+m3atm3qtl2bummbtq2aumqntmnapW3Wdqnbtvnr//qv727apm3q6//u7/q++7v+727auvmv//qu7/qq677u677u676uu7ru67qv667u67q+u7mv+6ruq76u+7rq577a677u637qq77u677q667uq77u6v6+6/vu66qv667u7/7u6/6u+7qu+7q/u7uv776+67/u7/6++7uv/7qvuqnbqb3u7/7utmmq+/qvuqnbdl2rdm2Xtm3qu2qbtl7atVnWdWnXZm2au3nbZW3XZm3Xpm3rtV3Wdm2b+7qv/6rf+m6WdkiGZEmGJAiWtbmuqlmau1mSJAiCZGmbpmmWJliCJRmSIAmSIRmWZA2WZUmGZEmWJR2qKliWpl2WNV2CdUnadUnWIFmXNFnSNVmTJAmSIQmCIAmS",
"ZVmua1mW626a72qWq1qWZR2SZUiWYAmWZFiTIVmCZWmeu1qWdViapl2WpmrWZRmWYRmaelnWYWmbuqmu97ra6q2btmmbta2v527a577atmrbpambdmmvtmmbtm3apl3atVmbdmmbummaqq7ur27qtWrr67/+67+/6/+qpmqrpr7+67u/6/6u/7u++7qu+7ru677u676u+7qu6/6u77qv+7uv+7qv777u6r7uq77q677u677qq77u676u+rqv6/qv776u+7ru7/q+67q+677u7/7u77qv7/q/+/vu67+++7v+67u/6//qpm6btqn/+7urql2bum6qtm3qpW3apV3qtl7aum2X+m6bul3atlmXdm3u5rqbtV3atWnbtm6adlmXYVnb6r7+62+aZWmWZEnWYAmWYEmGZGmqIUiWJRnCJViWIUiG6q+aZV2SIEiWJViCZKmWYFmWagmWIB2qdVnaZVmTJRmSZEiTIBmSIBmTdEiCJUyCdEiDIQmSIFmDNRmT",
"ZVmaelmatmqqq6qaq2qGZWmWYEmGJVmGZQnWYAmWZFiZaliWpRmWZVmHZVmWZVmXZFiSdhmGZFjWtr2u67qe93rupm7aunnu66qeu3rqpq3btm2qtmmvu63aZmnrtm3apm3atmmbtq2btmmb6m6atmqr+7uvuqmq/7uvtm3atr6++7v+67u+67u/7/6u676q67q+67qv+7qv+7qu+7uu7/qu677u6/quu7qq+7qv+6qvu7qv672uu7ru676u//ru67qv676u67/u67/u7/qu/7qu7vq+//qu7/6u/6ru6u6u/7qqu7qvuq3aurmrpq3upq3buqnbpm7qtqnrtm3bpm7bpqmbum3apm3apV3aam3u676qZm3Wpa6rpq3aZVmCJRmWqrqqZlmWJViGJViCJQmWZFiWYWmWZVmGZEiSYFmaZFiW5qqGZVmWYAmWJQmWYFmGJF2CZUiSIUmGZEiGJViCYU3GdAmWZVzWZU2WNVmXcFmXNVmTNViHdAmTJFyS",
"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"
};

static inline int b64v(char c) {
  if (c >= 'A' && c <= 'Z') return c - 'A';
  if (c >= 'a' && c <= 'z') return c - 'a' + 26;
  if (c >= '0' && c <= '9') return c - '0' + 52;
  return (c == '+') ? 62 : 63;
}

// Eine Bootbild-Zeile (512 Zeichen Base64) -> 384 Byte im Leitungsformat (4 Pixel in 3 Byte, 6 Bit/Pixel)
static void bootDecodeRow(int sy, uint8_t* out) {
  const char* s = BOOT_ROWS[sy];
  for (int i = 0; i < BOOT_W / 4; i++, s += 4, out += 3) {
    uint32_t v = ((uint32_t)b64v(s[0]) << 18) | ((uint32_t)b64v(s[1]) << 12) | ((uint32_t)b64v(s[2]) << 6) | (uint32_t)b64v(s[3]);
    out[0] = v >> 16; out[1] = v >> 8; out[2] = v;
  }
}

static void drawBoot() {
  int h = hv;
  if (h <= 0) return;
  for (int y = 0; y < h; y++) memset(gRows[y], 0, ROW_BYTES);
  int dstH = BOOT_H * W / BOOT_W, skip = 0;      // auf Breite W skaliert, vertikal mittig
  if (dstH > h) { skip = (dstH - h) / 2; dstH = h; }
  const int y0 = (h - dstH) / 2;
  uint8_t tmp[BOOT_W / 4 * 3];
  int cached = -1;
  for (int dy = 0; dy < dstH; dy++) {
    int sy = (dy + skip) * BOOT_W / W;
    if (sy >= BOOT_H) sy = BOOT_H - 1;
    if (sy != cached) { bootDecodeRow(sy, tmp); cached = sy; }
    if (W == BOOT_W) {
      memcpy(gRows[y0 + dy], tmp, sizeof(tmp));
    } else {
      for (int x = 0; x < W; x++) {
        int sx = x * BOOT_W / W;
        const uint8_t* p = tmp + (sx >> 2) * 3;
        uint32_t v = p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
        putPix(x, y0 + dy, (v >> (6 * (sx & 3))) & 63);
      }
    }
  }
}

static void dropClient() {
  client.stop();
  sock = -1;
  if (!gHold) showInfo();                     // v17: bei "Bild halten" bleibt das letzte Bild stehen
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
                    (uint8_t)gMode, (uint8_t)(NMODES | 0x80) };   // Bit 7 = Kompression moeglich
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

void setup() {
  for (int n = 0; n < 16; n++)                   // v17: Nibble-Tabelle fuer das Menue-Overlay
    gNib[n] = ((n & 1) ? 0xFFu << 16 : 0) | ((n & 2) ? 0xFFu << 24 : 0) | ((n & 4) ? 0xFFu : 0) | ((n & 8) ? 0xFFu << 8 : 0);
  {
    Preferences pr;                              // gespeicherte Einstellung "volle Breite"
    if (pr.begin("vga", true)) { gFullWidth = pr.getBool("fw", false); pr.end(); }
  }
#if defined(CONFIG_BT_ENABLED)
  esp_bt_mem_release(ESP_BT_MODE_BTDM);
#endif
  addIramHeap();
  initColorLUT();

  bool staOk = false;
  if (HOME_SSID[0]) {
    WiFi.mode(WIFI_STA);
    wifiTune(WIFI_IF_STA);
    WiFi.setHostname("esp32-vga");
    WiFi.setAutoReconnect(true);
    WiFi.begin(HOME_SSID, HOME_PASS);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 12000) delay(100);
    staOk = (WiFi.status() == WL_CONNECTED);
  }
  if (!staOk) {                                  // Fallback: eigenes WLAN wie bisher
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 1);
    wifiTune(WIFI_IF_AP);
  }
  WiFi.setSleep(false);
  esp_wifi_set_ps(WIFI_PS_NONE);
  gIp = staOk ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  WiFi.setTxPower(WIFI_POWER_19_5dBm);
  server.begin();
  server.setNoDelay(true);
  udp.begin(5001);                               // Suche durch die App (Broadcast)

  xTaskCreatePinnedToCore(btnTask, "btn", 3072, NULL, 1, NULL, 0);   // Boot-Taste (vor VGA.begin, damit der Stack nicht aus der Reserve kommt)

  if (!VGA.begin(PIN_R, PIN_G, PIN_B, PIN_H, PIN_V)) {
    for (;;) delay(1000);   // Speicher reicht nicht: Bild bleibt schwarz
  }
#if TEST_PATTERN
  drawTest();
#else
  drawBoot();               // v17: Bootscreen aus dem Flash
  delay(BOOT_SHOW_MS);
  showInfo();               // IP-Adresse auf dem Bildschirm anzeigen
#endif

  // Empfang auf Core 0 (WLAN/lwIP laufen dort), die VGA-ISR laeuft auf Core 1
  xTaskCreatePinnedToCore(rxTask, "rx", RX_STACK, NULL, 1, NULL, 0);
}

// ====================== v18: Dekompression ======================
static bool gComp = false;                    // App hat Kompression eingeschaltet (0xFF 0xFE 1)
static int cpos = 0, clen = 0, cremain = 0;   // Leser-Zustand; rbuf dient als Puffer (rx-Task-lokal)

static bool cFill() {
  if (cremain <= 0) return false;
  int want = cremain < (int)sizeof(rbuf) ? cremain : (int)sizeof(rbuf);
  int r = recv(sock, rbuf, want, 0);          // nie mehr lesen als zum Lauf gehoert
  if (r <= 0) return false;
  cremain -= r; cpos = 0; clen = r;
  return true;
}
static inline int c8() {
  if (cpos >= clen && !cFill()) return -1;
  return rbuf[cpos++];
}
static bool cRead(uint8_t* dst, int n) {
  while (n > 0) {
    if (cpos >= clen && !cFill()) return false;
    int m = clen - cpos; if (m > n) m = n;
    memcpy(dst, rbuf + cpos, m);
    cpos += m; dst += m; n -= m;
  }
  return true;
}

// Dekodiert einen komprimierten Lauf (cnt Zeilen ab y0, Tokenstrom aus clenTotal Byte) direkt in die Framebuffer-Zeilen.
static bool decodeRun(int y0, int cnt, int clenTotal) {
  cremain = clenTotal; cpos = 0; clen = 0;
  const long total = (long)cnt * ROW_BYTES;
  long done = 0;
  int y = y0, x = 0;
  while (done < total) {
    int t = c8();
    if (t < 0) return false;
    int type = t >> 6, L = t & 63;
    if (L == 63) {
      int a = c8(), b = c8();
      if (a < 0 || b < 0) return false;
      L = (a << 8) | b;
    } else L += 1;
    if (L <= 0) return false;
    uint8_t u[3] = { 0, 0, 0 };
    if (type == 2 && !cRead(u, 3)) return false;
    long n = (type == 2) ? 3L * L : (long)L;
    if (n > total - done) return false;
    int ph = 0;
    while (n > 0) {
      int chunk = ROW_BYTES - x;
      if (chunk > n) chunk = (int)n;
      const bool live = (y < hv);
      uint8_t* dst = live ? gRows[y] + x : dump;      // Zeilen ausserhalb von hv landen im Muelleimer
      if (type == 1) {
        if (!cRead(dst, chunk)) return false;
      } else if (type == 2) {
        for (int i = 0; i < chunk; i++) { dst[i] = u[ph]; if (++ph == 3) ph = 0; }
      } else if (type == 3) {
        if (y == 0) return false;
        if (live) memcpy(dst, gRows[y - 1] + x, chunk);
      }                                               // type 0 (SKIP): nichts schreiben
      x += chunk; n -= chunk; done += chunk;
      if (x == ROW_BYTES) { x = 0; y++; }
    }
  }
  return cremain == 0 && cpos == clen;                // Strom muss exakt aufgebraucht sein
}

static void rxLoop() {
  if (gHoldReq) {                             // v17: Menue "Bild halten + trennen" -> zwischen zwei Frames trennen
    gHoldReq = false;
    if (sock >= 0) { dropClient(); return; }
  }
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
      gHold = false;                          // neue Verbindung: ueberschreibt das gehaltene Bild
      gComp = false;                          // App schaltet die Kompression nach dem Handshake ein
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

  if (runs == 0xFFFE) {                       // v18: Kompression ein/aus: 0xFF 0xFE [Flags]
    uint8_t f;
    if (!readExact(&f, 1)) { dropClient(); return; }
    gComp = (f & 1);
    return;
  }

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
    bool packed = false;
    int plen = 0;
    if (gComp && (cnt & 0x8000)) {            // v18: komprimierter Lauf
      packed = true;
      cnt &= 0x7FFF;
      uint8_t lh[2];
      if (!readExact(lh, 2)) { dropClient(); return; }
      plen = (lh[0] << 8) | lh[1];
    }
    if (cnt == 0 || y0 + cnt > gRowsMax) { dropClient(); return; }
    if (packed) {
      if (!decodeRun(y0, cnt, plen)) { dropClient(); return; }
      continue;
    }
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
