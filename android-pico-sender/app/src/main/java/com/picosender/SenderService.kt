package com.picosender

import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.content.Context
import android.content.Intent
import android.content.pm.ServiceInfo
import android.net.wifi.WifiManager
import android.os.Build
import android.os.IBinder
import android.util.Log
import com.picosender.net.UdpSender
import com.picosender.pose.MockPoseBackend
import com.picosender.pose.OpenXrPoseBackend
import com.picosender.pose.PoseBackend
import com.picosender.protocol.FrameWriter

/**
 * Foreground service that streams tracker poses to the PC. Runs as a
 * specialUse foreground service (PicoFacialBridge-proven pattern) so it
 * survives alongside streaming apps without holding an immersive session.
 */
class SenderService : Service() {

    private var worker: Thread? = null
    @Volatile private var running = false
    private var udp: UdpSender? = null
    private var wifiLock: WifiManager.WifiLock? = null

    override fun onBind(intent: Intent?): IBinder? = null

    override fun onCreate() {
        super.onCreate()
        createChannel()
    }

    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        val pcIp = intent?.getStringExtra(EXTRA_PC_IP) ?: DEFAULT_PC_IP
        val pcPort = intent?.getIntExtra(EXTRA_PC_PORT, DEFAULT_PC_PORT) ?: DEFAULT_PC_PORT
        val backendName = intent?.getStringExtra(EXTRA_BACKEND) ?: BACKEND_OPENXR

        startAsForeground(pcIp, pcPort)

        if (running) {
            Log.i(TAG, "already running; ignoring duplicate start")
            return START_NOT_STICKY
        }
        running = true

        val backend: PoseBackend = when (backendName) {
            BACKEND_MOCK -> MockPoseBackend()
            BACKEND_OPENXR -> OpenXrPoseBackend()
            else -> MockPoseBackend()
        }

        worker = Thread({
            Log.i(TAG, "sender started: backend=${backend.name} -> udp://$pcIp:$pcPort")
            val writer = FrameWriter()
            UdpSender(pcIp, pcPort).use { sender ->
                udp = sender
                acquireWifiLock()
                backend.start()
                var lastStatsMs = System.currentTimeMillis()
                var framesSinceStats = 0
                try {
                    while (running) {
                        val frame = backend.poll()
                        if (frame == null) {
                            Thread.sleep(1)
                            continue
                        }
                        sender.send(writer.write(frame))
                        framesSinceStats++
                        val now = System.currentTimeMillis()
                        if (now - lastStatsMs >= 5000) {
                            val rate = framesSinceStats * 1000.0 / (now - lastStatsMs)
                            Log.i(
                                TAG,
                                "stats: %.1f fps, sent=%d, err=%d".format(
                                    rate, sender.sentPackets, sender.sendErrors,
                                ),
                            )
                            framesSinceStats = 0
                            lastStatsMs = now
                        }
                    }
                } finally {
                    backend.stop()
                    releaseWifiLock()
                    Log.i(TAG, "sender stopped: sent=${sender.sentPackets} err=${sender.sendErrors}")
                }
            }
            udp = null
        }, "pose-sender").apply { start() }

        return START_NOT_STICKY
    }

    override fun onDestroy() {
        running = false
        worker?.join(1000)
        super.onDestroy()
    }

    private fun startAsForeground(pcIp: String, pcPort: Int) {
        val notification = Notification.Builder(this, CHANNEL_ID)
            .setSmallIcon(android.R.drawable.ic_menu_compass)
            .setContentTitle("PICO Tracker Bridge")
            .setContentText("Streaming poses to $pcIp:$pcPort")
            .setOngoing(true)
            .setContentIntent(
                PendingIntent.getActivity(
                    this, 0,
                    Intent(this, MainActivity::class.java),
                    PendingIntent.FLAG_IMMUTABLE,
                ),
            )
            .build()

        if (Build.VERSION.SDK_INT >= 34) {
            startForeground(
                NOTIFICATION_ID, notification,
                ServiceInfo.FOREGROUND_SERVICE_TYPE_SPECIAL_USE,
            )
        } else {
            startForeground(NOTIFICATION_ID, notification)
        }
    }

    private fun createChannel() {
        val manager = getSystemService(Context.NOTIFICATION_SERVICE) as NotificationManager
        manager.createNotificationChannel(
            NotificationChannel(
                CHANNEL_ID, "Bridge service",
                NotificationManager.IMPORTANCE_LOW,
            ),
        )
    }

    private fun acquireWifiLock() {
        val wifi = applicationContext.getSystemService(Context.WIFI_SERVICE) as WifiManager
        wifiLock = wifi.createWifiLock(WifiManager.WIFI_MODE_FULL_HIGH_PERF, "picosender:wifi").apply {
            setReferenceCounted(false)
            acquire()
        }
    }

    private fun releaseWifiLock() {
        wifiLock?.let { if (it.isHeld) it.release() }
        wifiLock = null
    }

    companion object {
        private const val TAG = "PicoSender"
        const val CHANNEL_ID = "sender"
        const val NOTIFICATION_ID = 1

        const val EXTRA_PC_IP = "pc_ip"
        const val EXTRA_PC_PORT = "pc_port"
        const val EXTRA_BACKEND = "backend"

        const val BACKEND_MOCK = "mock"
        const val BACKEND_OPENXR = "openxr"

        const val DEFAULT_PC_IP = "192.168.1.100" // placeholder — override with --es pc_ip <your PC LAN IP>
        const val DEFAULT_PC_PORT = 9500

        fun start(context: Context, pcIp: String, pcPort: Int, backend: String) {
            val intent = Intent(context, SenderService::class.java)
                .putExtra(EXTRA_PC_IP, pcIp)
                .putExtra(EXTRA_PC_PORT, pcPort)
                .putExtra(EXTRA_BACKEND, backend)
            context.startForegroundService(intent)
        }

        fun stop(context: Context) {
            context.stopService(Intent(context, SenderService::class.java))
        }
    }
}
