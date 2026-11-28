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
    private var ROWB = W / 8 * 3      // Bytes pro Zeile im VGA8-Format (3 Bit/Pixel)
    private var curMode = 0
    private var modeCount = 1         // 1 = aelterer Sketch ohne Umschaltung
    private val FRAME_MS = 60L        // ca. 16 fps maximal (tatsaechlich begrenzt das WLAN)
    private val KEEPALIVE_MS = 1000L

    // 4x4 Bayer-Schwellen (8..248), index = (y&3)*4 + (x&3)
    private val TH = intArrayOf(0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5)
        .map { it * 16 + 8 }.toIntArray()
    private val thr = IntArray(4)     // Schwellen der aktuellen Zeile (nur Handler-Thread)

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
        W = hsW; H = hsH; ROWB = W / 8 * 3
        curMode = m; modeCount = if (c < 1) 1 else c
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
            Log.d("Mirror", "Bildgroesse " + W + "x" + H + "  Modus " + curMode + "/" + modeCount)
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
            var rows = 0
            os.write(nRuns shr 8); os.write(nRuns and 255)
            y = 0
            while (y < H) {
                if (changed[y]) {
                    val s = y
                    while (y < H && changed[y]) y++
                    val n = y - s
                    rows += n
                    os.write(s shr 8); os.write(s and 255)
                    os.write(n shr 8); os.write(n and 255)
                    os.write(cur, s * ROWB, n * ROWB)
                } else y++
            }
            os.flush()

            val t = prev; prev = cur; cur = t
            havePrev = true

            if (nRuns > 0) { statFrames++; statBytes += 2L + nRuns * 4L + rows.toLong() * ROWB }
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

    // RGBA8888 -> 1 Bit/Kanal mit geordnetem Dithering -> VGA8-Packformat
    // (8 Pixel in 3 Bytes, Pixel k an Bitposition 21-3k, Index = R | G<<1 | B<<2)
    private fun packFrame(raw: ByteArray, stride: Int, dst: ByteArray) {
        var o = 0
        val t = thr
        for (y in 0 until H) {
            val by = (y and 3) shl 2
            t[0] = TH[by]; t[1] = TH[by + 1]; t[2] = TH[by + 2]; t[3] = TH[by + 3]
            var p = y * stride
            for (g in 0 until W / 8) {
                var v = 0
                var sh = 21
                for (k in 0 until 8) {
                    val th = t[k and 3]
                    var idx = 0
                    if ((raw[p].toInt() and 0xFF) > th) idx = 1
                    if ((raw[p + 1].toInt() and 0xFF) > th) idx = idx or 2
                    if ((raw[p + 2].toInt() and 0xFF) > th) idx = idx or 4
                    v = v or (idx shl sh)
                    sh -= 3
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
