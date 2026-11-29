package de.screentovga

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.graphics.PixelFormat
import android.hardware.display.DisplayManager
import android.hardware.display.VirtualDisplay
import android.media.ImageReader
import android.media.projection.MediaProjection
import android.media.projection.MediaProjectionManager
import android.net.ConnectivityManager
import android.net.NetworkCapabilities
import android.net.wifi.WifiManager
import android.os.Build
import android.os.Handler
import android.os.HandlerThread
import android.os.IBinder
import android.os.Process
import android.util.Log
import java.io.DataInputStream
import java.io.OutputStream
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress
import java.net.Socket

class MirrorService : Service() {

    companion object {
        // Aufloesung umschalten: startService(Intent(ctx, MirrorService::class.java)
        //     .setAction(ACTION_MODE).putExtra("mode", 2))      -> absoluter Modus
        //     oder .putExtra("delta", +1) / -1                   -> naechster / vorheriger Modus
        const val ACTION_MODE = "de.screentovga.SET_MODE"
    }

    // Werden beim Verbinden und nach jedem Umschalten vom ESP32 gemeldet (Handshake)
    private var W = 640
    private var H = 480
    private var ROWB = W / 4 * 3      // Bytes pro Zeile im RGB222-Format (6 Bit/Pixel, 4 Pixel = 3 Byte)
    private var curMode = 0
    private var modeCount = 1         // 1 = aelterer Sketch ohne Umschaltung
    private val FRAME_MS = 60L        // ca. 16 fps maximal (tatsaechlich begrenzt das WLAN)
    private val KEEPALIVE_MS = 1000L

    // v18: Kompression. Wird nur benutzt, wenn der ESP32-Sketch (v18+) sie im Handshake anbietet (Bit 7 im Modusanzahl-Byte).
    // Auf false setzen, um immer unkomprimiert zu senden.
    private val COMPRESS = true
    private var compCap = false       // ESP32 kann dekomprimieren
    private var comp = false          // Kompression ist aktiv
    private var compBuf = ByteArray(0)
    private var ce = 0                // Schreibposition im compBuf

    // 8-Bit-Kanalwert (0..255) -> 2 Bit (0..3), gerundet. Kein Dithering mehr noetig (64 Farben).
    private val Q = IntArray(256) { (it * 3 + 127) / 255 }

    private var projection: MediaProjection? = null
    private var display: VirtualDisplay? = null
    private var reader: ImageReader? = null
    private var thread: HandlerThread? = null
    private var socket: Socket? = null
    private var out: OutputStream? = null
    private var o: java.io.BufferedOutputStream? = null
    private var input: DataInputStream? = null
    private var handler: Handler? = null

    // Zustand der Aufnahme (nur Handler-Thread)
    private var cur = ByteArray(0)
    private var prev = ByteArray(0)
    private var raw = ByteArray(0)
    private var changed = BooleanArray(0)
    private var havePrev = false
    private var last = 0L
    private var lastSend = 0L
    private var statT = 0L
    private var statFrames = 0
    private var statBytes = 0L
    private var wifiLock: WifiManager.WifiLock? = null
    @Volatile private var running = false

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        if (intent == null) return START_NOT_STICKY

        // Umschalt-Befehl (von der Benachrichtigung oder der Activity)
        if (intent.action == ACTION_MODE) {
            val h = handler ?: return START_NOT_STICKY
            val abs = if (intent.hasExtra("mode")) intent.getIntExtra("mode", 0) else -1
            val delta = intent.getIntExtra("delta", 0)
            h.post { requestMode(if (abs >= 0) abs else curMode + delta) }
            return START_NOT_STICKY
        }

        // Foreground-Service muss VOR getMediaProjection laufen
        val nm = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        nm.createNotificationChannel(NotificationChannel("mirror", "Mirror", NotificationManager.IMPORTANCE_LOW))
        val notif = buildNotification()
        if (Build.VERSION.SDK_INT >= 29) {
            startForeground(1, notif, ServiceInfo.FOREGROUND_SERVICE_TYPE_MEDIA_PROJECTION)
        } else startForeground(1, notif)

        val code = intent.getIntExtra("resultCode", 0)
        val data = intent.getParcelableExtra<Intent>("data") ?: return START_NOT_STICKY
        val ip = intent.getStringExtra("ip") ?: "192.168.4.1"

        val mpm = getSystemService(Context.MEDIA_PROJECTION_SERVICE) as MediaProjectionManager
        projection = mpm.getMediaProjection(code, data)
        projection?.registerCallback(object : MediaProjection.Callback() {
            override fun onStop() { stopSelf() }
        }, null)

        thread = HandlerThread("mirror", Process.THREAD_PRIORITY_DISPLAY).also { it.start() }
        val handler = Handler(thread!!.looper)
        this.handler = handler

        bindToWifi()
        acquireWifiLock()

        handler.post { connectAndCapture(ip, handler) }
        return START_NOT_STICKY
    }

    private fun buildNotification(): Notification {
        val b = Notification.Builder(this, "mirror")
            .setContentTitle("Screen to VGA")
            .setContentText("Sendet an den ESP32 - " + W + "x" + H)
            .setSmallIcon(android.R.drawable.ic_menu_share)
        if (modeCount > 1) {
            if (curMode > 0) b.addAction(modeAction(1, "Kleiner", -1, android.R.drawable.ic_media_previous))
            if (curMode < modeCount - 1) b.addAction(modeAction(2, "Groesser", +1, android.R.drawable.ic_media_next))
        }
        return b.build()
    }

    private fun modeAction(code: Int, title: String, delta: Int, icon: Int): Notification.Action {
        val i = Intent(this, MirrorService::class.java).setAction(ACTION_MODE).putExtra("delta", delta)
        val pi = PendingIntent.getService(this, code, i, PendingIntent.FLAG_UPDATE_CURRENT or PendingIntent.FLAG_IMMUTABLE)
        return Notification.Action.Builder(icon, title, pi).build()
    }

    private fun updateNotification() {
        try {
            (getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager).notify(1, buildNotification())
        } catch (_: Exception) {}
    }

    // Liest den Handshake des ESP32: [u16 Breite][u16 Hoehe][u8 Modus][u8 Modusanzahl].
    // tolerant = true: aeltere Sketches senden nur 4 Byte -> dann keine Umschaltung (modeCount = 1).
    private fun readHandshake(tolerant: Boolean): Boolean {
        val inp = input ?: return false
        val hsW = inp.readUnsignedShort()
        val hsH = inp.readUnsignedShort()
        var m = 0
        var c = 1
        try {
            m = inp.readUnsignedByte()
            c = inp.readUnsignedByte()
        } catch (e: Exception) {
            if (!tolerant) throw e
        }
        if (hsW < 160 || hsW > 1024 || hsW % 16 != 0 || hsH !in 64..768) return false
        W = hsW; H = hsH; ROWB = W / 4 * 3
        curMode = m
        val cc = c and 0x7F
        modeCount = if (cc < 1) 1 else cc
        compCap = (c and 0x80) != 0
        return true
    }

    // Verkehr ueber das ESP32-WLAN leiten, auch wenn es "kein Internet" hat
    private fun bindToWifi() {
        val cm = getSystemService(Context.CONNECTIVITY_SERVICE) as ConnectivityManager
        for (n in cm.allNetworks) {
            val caps = cm.getNetworkCapabilities(n) ?: continue
            if (caps.hasTransport(NetworkCapabilities.TRANSPORT_WIFI)) {
                cm.bindProcessToNetwork(n)
                break
            }
        }
    }

    // Verhindert, dass das Handy-WLAN in den Sparmodus geht (weniger Latenz/Aussetzer).
    // Braucht <uses-permission android:name="android.permission.WAKE_LOCK"/> im Manifest;
    // fehlt sie, laeuft alles trotzdem, nur ohne Lock.
    private fun acquireWifiLock() {
        try {
            val wm = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
            val mode = if (Build.VERSION.SDK_INT >= 29) WifiManager.WIFI_MODE_FULL_LOW_LATENCY
                       else WifiManager.WIFI_MODE_FULL_HIGH_PERF
            wifiLock = wm.createWifiLock(mode, "screentovga").also {
                it.setReferenceCounted(false)
                it.acquire()
            }
        } catch (e: Exception) {
            Log.w("Mirror", "WifiLock nicht moeglich: " + e.message)
        }
    }

    private fun connectAndCapture(ip: String, handler: Handler) {
        try {
            // Erst die angegebene IP (kurzer Timeout), sonst den ESP32 im aktuellen WLAN suchen (UDP-Broadcast)
            var s = openSocket(ip, 1500)
            if (s == null) {
                val found = discoverEsp()
                if (found != null) s = openSocket(found, 5000)
            }
            if (s == null) { stopSelf(); return }
            socket = s
            out = s.getOutputStream()
            o = java.io.BufferedOutputStream(out!!, 64 * 1024)
            input = DataInputStream(s.getInputStream())

            // Handshake vom ESP32. Fehlt er (aelterer Sketch), bleiben die Standardwerte.
            try {
                s.soTimeout = 1500
                readHandshake(true)
            } catch (_: Exception) {}
            try { s.soTimeout = 0 } catch (_: Exception) {}
            Log.d("Mirror", "Bildgroesse " + W + "x" + H + "  Modus " + curMode + "/" + modeCount + "  Kompression " + compCap)
            // v18: Kompression einschalten: 0xFF 0xFE [Flags] (nur wenn der ESP32 sie kann)
            comp = false
            if (COMPRESS && compCap) {
                val oo = o!!
                oo.write(0xFF); oo.write(0xFE); oo.write(1)
                oo.flush()
                comp = true
            }
        } catch (e: Exception) {
            stopSelf(); return
        }

        running = true
        statT = System.currentTimeMillis()
        updateNotification()
        resetCapture()
    }

    private fun openSocket(host: String, timeoutMs: Int): Socket? {
        return try {
            val s = Socket()
            s.tcpNoDelay = true
            s.sendBufferSize = 256 * 1024     // groesser als ein Vollbild: write() blockiert kaum,
                                              // waehrend gesendet wird, kann schon das naechste Bild gepackt werden
            s.connect(InetSocketAddress(host, 5000), timeoutMs)
            s
        } catch (e: Exception) { null }
    }

    // Sucht den ESP32 per UDP-Broadcast ("VGA?" an Port 5001, Antwort "ESP32VGA"); gibt seine IP zurueck.
    // (getDhcpInfo braucht ACCESS_WIFI_STATE im Manifest; fehlt sie, wird nur 255.255.255.255 benutzt.)
    private fun discoverEsp(): String? {
        try {
            val ds = DatagramSocket()
            ds.broadcast = true
            ds.soTimeout = 700
            val msg = "VGA?".toByteArray()
            val targets = ArrayList<InetAddress>()
            targets.add(InetAddress.getByName("255.255.255.255"))
            try {
                val d = (applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager).dhcpInfo
                if (d != null && d.ipAddress != 0 && d.netmask != 0) {
                    val b = (d.ipAddress and d.netmask) or d.netmask.inv()
                    targets.add(InetAddress.getByAddress(byteArrayOf(
                        (b and 0xFF).toByte(), ((b shr 8) and 0xFF).toByte(),
                        ((b shr 16) and 0xFF).toByte(), ((b shr 24) and 0xFF).toByte())))
                }
            } catch (_: Exception) {}
            val buf = ByteArray(32)
            for (attempt in 0 until 4) {
                for (t in targets) try { ds.send(DatagramPacket(msg, msg.size, t, 5001)) } catch (_: Exception) {}
                try {
                    val p = DatagramPacket(buf, buf.size)
                    ds.receive(p)
                    if (String(p.data, 0, p.length).startsWith("ESP32VGA")) {
                        ds.close()
                        return p.address.hostAddress
                    }
                } catch (_: Exception) {}
            }
            ds.close()
        } catch (_: Exception) {}
        return null
    }

    // (Neu) anlegen: Puffer, ImageReader und VirtualDisplay fuer die aktuelle Groesse W x H.
    // Das VirtualDisplay wird nur EINMAL erzeugt und danach per resize()/setSurface() angepasst
    // (ab Android 14 darf eine MediaProjection nur ein VirtualDisplay erzeugen).
    private fun resetCapture() {
        val h = handler ?: return
        cur = ByteArray(ROWB * H)
        prev = ByteArray(ROWB * H)
        changed = BooleanArray(H)
        raw = ByteArray(0)
        compBuf = ByteArray(ROWB * H + 64)
        havePrev = false

        val r = ImageReader.newInstance(W, H, PixelFormat.RGBA_8888, 2)
        val old = reader
        reader = r
        r.setOnImageAvailableListener({ rd -> onFrame(rd) }, h)
        val d = display
        if (d == null) {
            display = projection?.createVirtualDisplay(
                "mirror", W, H, resources.displayMetrics.densityDpi,
                DisplayManager.VIRTUAL_DISPLAY_FLAG_AUTO_MIRROR,
                r.surface, null, h
            )
        } else {
            d.resize(W, H, resources.displayMetrics.densityDpi)
            d.surface = r.surface
        }
        try { old?.setOnImageAvailableListener(null, null); old?.close() } catch (_: Exception) {}
    }

    // Schaltet die Aufloesung am ESP32 um (nur Handler-Thread). Befehl: 0xFF 0xFF [Modus];
    // der ESP32 antwortet mit einem neuen Handshake (neue Breite/Hoehe).
    private fun requestMode(wanted: Int) {
        if (!running || modeCount <= 1) return
        val t = wanted.coerceIn(0, modeCount - 1)
        if (t == curMode) return
        try {
            val oo = o ?: return
            val s = socket ?: return
            oo.write(0xFF); oo.write(0xFF); oo.write(t)
            oo.flush()
            s.soTimeout = 5000                 // ESP32 baut Timing/Speicher neu auf
            if (!readHandshake(false)) throw java.io.IOException("ungueltiger Handshake")
            s.soTimeout = 0
            Log.d("Mirror", "Umgeschaltet auf " + W + "x" + H + "  Modus " + curMode + "/" + modeCount)
            resetCapture()
            updateNotification()
        } catch (e: Exception) {
            Log.w("Mirror", "Umschalten fehlgeschlagen: " + e.message)
            running = false
            stopSelf()
        }
    }

    private fun onFrame(rd: ImageReader) {
        val img = rd.acquireLatestImage() ?: return
        try {
            val now = System.currentTimeMillis()
            if (!running || now - last < FRAME_MS) return
            if (img.width != W || img.height != H) return     // Bild gehoert noch zur alten Groesse
            last = now

            val plane = img.planes[0]
            val buf = plane.buffer
            if (raw.size != buf.remaining()) raw = ByteArray(buf.remaining())
            buf.get(raw)
            packFrame(raw, plane.rowStride, cur)

            // geaenderte Zeilen finden
            var nRuns = 0
            var y = 0
            for (yy in 0 until H) {
                var c = !havePrev
                if (!c) {
                    val b = yy * ROWB
                    for (i in 0 until ROWB) if (cur[b + i] != prev[b + i]) { c = true; break }
                }
                changed[yy] = c
            }
            while (y < H) {
                if (changed[y]) { while (y < H && changed[y]) y++; nRuns++ } else y++
            }

            if (nRuns == 0 && now - lastSend < KEEPALIVE_MS) return
            lastSend = now

            val os = o ?: return
            var sent = 2L
            os.write(nRuns shr 8); os.write(nRuns and 255)
            y = 0
            while (y < H) {
                if (changed[y]) {
                    val s = y
                    while (y < H && changed[y]) y++
                    val n = y - s
                    // v18: Lauf komprimieren (nur wenn kleiner als roh), sonst wie bisher roh senden
                    val cl = if (comp) compressRun(s, n) else -1
                    if (cl >= 0) {
                        os.write(s shr 8); os.write(s and 255)
                        val nf = n or 0x8000
                        os.write(nf shr 8); os.write(nf and 255)
                        os.write(cl shr 8); os.write(cl and 255)
                        os.write(compBuf, 0, cl)
                        sent += 6L + cl
                    } else {
                        os.write(s shr 8); os.write(s and 255)
                        os.write(n shr 8); os.write(n and 255)
                        os.write(cur, s * ROWB, n * ROWB)
                        sent += 4L + n.toLong() * ROWB
                    }
                } else y++
            }
            os.flush()

            val t = prev; prev = cur; cur = t
            havePrev = true

            if (nRuns > 0) { statFrames++; statBytes += sent }
            val dt = System.currentTimeMillis() - statT
            if (dt >= 1000) {
                Log.d("Mirror", "fps=" + (statFrames * 1000 / dt) + "  kB/s=" + (statBytes / dt))
                statT = System.currentTimeMillis(); statFrames = 0; statBytes = 0
            }
        } catch (e: Exception) {
            running = false
            stopSelf()
        } finally {
            img.close()
        }
    }

    // ---------------------------------------------------------------------------------------------
    // v18: Kompression eines Laufs (n Zeilen ab Zeile s). Der Lauf wird als fortlaufender Bytestrom
    // (n * ROWB Byte) behandelt. Token: [typ(2 Bit) | len-1 (6 Bit)], bei low6 == 63 folgt u16 len (1..65535):
    //   0 SKIP  len Bytes: ESP32-Framebuffer bleibt unveraendert (== vorheriges Bild)   (nur wenn havePrev)
    //   1 LIT   len Bytes folgen roh
    //   2 REP3  3 Byte folgen, werden len-mal wiederholt (len*3 Byte)  -> Flaechen in einer Farbe
    //   3 UP    len Bytes aus der Zeile DARUEBER (gleiche Position, neues Bild)
    // Rueckgabe: Laenge in compBuf oder -1, wenn nicht kleiner als roh (dann roh senden).
    // ---------------------------------------------------------------------------------------------
    private fun putTok(type: Int, len: Int) {
        val b = compBuf
        if (len <= 62) {
            b[ce++] = ((type shl 6) or (len - 1)).toByte()
        } else {
            b[ce++] = ((type shl 6) or 63).toByte()
            b[ce++] = (len shr 8).toByte()
            b[ce++] = len.toByte()
        }
    }

    private fun compressRun(s: Int, n: Int): Int {
        val total = n * ROWB
        val base = s * ROWB
        val c = cur
        val p = prev
        val skipOk = havePrev
        val b = compBuf
        val maxLen = 60000
        ce = 0
        var i = 0
        var litStart = -1
        while (i < total) {
            val a = base + i
            val left = total - i
            var bestType = -1
            var bestBytes = 0
            var bestUnits = 0

            // SKIP: Bytes gleich wie im vorherigen Bild
            if (skipOk && c[a] == p[a]) {
                var k = 1
                val mk = if (left < maxLen) left else maxLen
                while (k < mk && c[a + k] == p[a + k]) k++
                if (k >= 4) { bestType = 0; bestBytes = k }
            }
            // REP3: Muster aus 3 Byte wiederholt sich (Byte j == Byte j-3)
            if (left >= 9) {
                var e = 3
                val mk = if (left < maxLen * 3) left else maxLen * 3
                while (e < mk && c[a + e] == c[a + e - 3]) e++
                val units = e / 3
                if (units >= 3 && units * 3 > bestBytes) { bestType = 2; bestBytes = units * 3; bestUnits = units }
            }
            // UP: gleich wie die Zeile darueber (neues Bild)
            if (a >= ROWB) {
                var k = 0
                val mk = if (left < maxLen) left else maxLen
                while (k < mk && c[a + k] == c[a + k - ROWB]) k++
                if (k >= 4 && k > bestBytes) { bestType = 3; bestBytes = k }
            }

            if (bestType < 0) {                    // kein Token lohnt sich -> Literal sammeln
                if (litStart < 0) litStart = i
                i++
                if (i - litStart >= maxLen) {
                    val ln = i - litStart
                    if (ce + ln + 3 + 2 >= total) return -1
                    putTok(1, ln)
                    System.arraycopy(c, base + litStart, b, ce, ln); ce += ln
                    litStart = -1
                }
                continue
            }
            if (litStart >= 0) {                   // offenes Literal abschliessen
                val ln = i - litStart
                if (ce + ln + 3 + 2 >= total) return -1
                putTok(1, ln)
                System.arraycopy(c, base + litStart, b, ce, ln); ce += ln
                litStart = -1
            }
            if (ce + 6 + 2 >= total) return -1
            when (bestType) {
                0 -> putTok(0, bestBytes)
                2 -> { putTok(2, bestUnits); b[ce++] = c[a]; b[ce++] = c[a + 1]; b[ce++] = c[a + 2] }
                else -> putTok(3, bestBytes)
            }
            i += bestBytes
        }
        if (litStart >= 0) {
            val ln = total - litStart
            if (ce + ln + 3 + 2 >= total) return -1
            putTok(1, ln)
            System.arraycopy(c, base + litStart, b, ce, ln); ce += ln
        }
        return if (ce + 2 < total) ce else -1
    }

    // RGBA8888 -> RGB222 (2 Bit/Kanal, 6 Bit/Pixel) im Packformat des ESP32 (v16):
    // Pixel i belegt die Bits 6i..6i+5 des Little-Endian-Bitstroms, Wert = r | g<<2 | b<<4 (r,g,b = 0..3).
    // 4 Pixel = 24 Bit = 3 Byte (16 Pixel = 12 Byte). Zeile = W/4*3 Byte.
    private fun packFrame(raw: ByteArray, stride: Int, dst: ByteArray) {
        var o = 0
        val q = Q
        for (y in 0 until H) {
            var p = y * stride
            for (g in 0 until W / 4) {
                var v = 0
                for (k in 0 until 4) {
                    val r = q[raw[p].toInt() and 0xFF]
                    val gr = q[raw[p + 1].toInt() and 0xFF]
                    val b = q[raw[p + 2].toInt() and 0xFF]
                    v = v or ((r or (gr shl 2) or (b shl 4)) shl (6 * k))
                    p += 4
                }
                dst[o++] = v.toByte()
                dst[o++] = (v shr 8).toByte()
                dst[o++] = (v shr 16).toByte()
            }
        }
    }

    override fun onDestroy() {
        running = false
        try { display?.release() } catch (_: Exception) {}
        try { reader?.close() } catch (_: Exception) {}
        try { projection?.stop() } catch (_: Exception) {}
        try { socket?.close() } catch (_: Exception) {}
        try { if (wifiLock?.isHeld == true) wifiLock?.release() } catch (_: Exception) {}
        thread?.quitSafely()
        super.onDestroy()
    }
}
