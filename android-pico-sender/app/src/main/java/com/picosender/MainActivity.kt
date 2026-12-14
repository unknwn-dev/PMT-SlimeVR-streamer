package com.picosender

import android.Manifest
import android.app.Activity
import android.content.Intent
import android.content.pm.PackageManager
import android.os.Build
import android.os.Bundle
import android.os.Handler
import android.os.Looper
import android.text.InputType
import android.view.Gravity
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.RadioButton
import android.widget.RadioGroup
import android.widget.TextView
import com.picosender.pose.OpenXrNative

/**
 * Minimal control panel: PC address, backend choice, start/stop.
 * Plain framework views + android.app.Activity (no androidx/Compose) to keep
 * the build dependency-free.
 */
class MainActivity : Activity() {

    private lateinit var status: TextView
    private lateinit var startButton: Button
    private lateinit var stopButton: Button
    private lateinit var ipInput: EditText
    private lateinit var portInput: EditText
    private lateinit var backendGroup: RadioGroup

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val pad = (16 * resources.displayMetrics.density).toInt()

        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(pad, pad, pad, pad)
        }

        root.addView(TextView(this).apply {
            text = "PICO Tracker Bridge"
            textSize = 22f
            gravity = Gravity.CENTER_HORIZONTAL
        })

        ipInput = EditText(this).apply {
            hint = "PC IP address"
            setText(getPreferences(MODE_PRIVATE).getString("pc_ip", SenderService.DEFAULT_PC_IP))
            inputType = InputType.TYPE_CLASS_TEXT
        }
        root.addView(ipInput)

        portInput = EditText(this).apply {
            hint = "UDP port"
            setText(
                getPreferences(MODE_PRIVATE)
                    .getInt("pc_port", SenderService.DEFAULT_PC_PORT).toString(),
            )
            inputType = InputType.TYPE_CLASS_NUMBER
        }
        root.addView(portInput)

        val savedBackend = getPreferences(MODE_PRIVATE)
            .getString("backend", SenderService.BACKEND_OPENXR)
        backendGroup = RadioGroup(this).apply { orientation = RadioGroup.HORIZONTAL }
        backendGroup.addView(RadioButton(this).apply {
            id = BACKEND_MOCK_ID
            text = "Mock (test)"
            isChecked = savedBackend == SenderService.BACKEND_MOCK
        })
        backendGroup.addView(RadioButton(this).apply {
            id = BACKEND_OPENXR_ID
            text = "OpenXR body"
            isChecked = savedBackend != SenderService.BACKEND_MOCK
        })
        root.addView(backendGroup)

        startButton = Button(this).apply {
            text = "Start streaming"
            setOnClickListener { onStartClicked() }
        }
        root.addView(startButton)

        stopButton = Button(this).apply {
            text = "Stop"
            isEnabled = false
            setOnClickListener {
                SenderService.stop(this@MainActivity)
                setRunning(false)
                appendStatus("stopped")
            }
        }
        root.addView(stopButton)

        status = TextView(this).apply {
            text = "idle"
            setPadding(0, pad, 0, 0)
        }
        root.addView(status)

        setContentView(root)

        if (Build.VERSION.SDK_INT >= 33 &&
            checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED
        ) {
            requestPermissions(arrayOf(Manifest.permission.POST_NOTIFICATIONS), REQ_NOTIFICATIONS)
        }

        handleAutostart(intent)
    }

    override fun onNewIntent(intent: Intent) {
        super.onNewIntent(intent)
        handleAutostart(intent)
    }

    /**
     * `adb shell am start -n com.picosender/.MainActivity --ez autostart true
     *  --es pc_ip ... --ei pc_port ... --es backend ...` starts streaming
     * without UI interaction (the service itself is not exported).
     */
    private fun handleAutostart(intent: Intent?) {
        if (intent?.getBooleanExtra(EXTRA_AUTOSTART, false) != true) return
        val ip = intent.getStringExtra(EXTRA_PC_IP) ?: SenderService.DEFAULT_PC_IP
        val port = intent.getIntExtra(EXTRA_PC_PORT, SenderService.DEFAULT_PC_PORT)
        val backend = intent.getStringExtra(EXTRA_BACKEND) ?: SenderService.BACKEND_OPENXR
        ipInput.setText(ip)
        portInput.setText(port.toString())
        startXrIfNeeded(backend)
        SenderService.start(this, ip, port, backend)
        setRunning(true)
        appendStatus("autostart: streaming ($backend) -> udp://$ip:$port")
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray,
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == REQ_NOTIFICATIONS) {
            val granted = grantResults.firstOrNull() == PackageManager.PERMISSION_GRANTED
            appendStatus(if (granted) "notifications granted" else "notifications denied (service still works)")
        }
    }

    /**
     * PICO's OpenXR runtime only advances the session to READY/FOCUSED when
     * the context passed at instance creation is a visible Activity, so the
     * XR session must be created here (not from the foreground service).
     * The sender service runs in the same process and reads the same native
     * frame buffer — starting it twice is harmless (start() is idempotent).
     */
    private fun startXrIfNeeded(backend: String) {
        if (backend != SenderService.BACKEND_OPENXR) return
        val started = OpenXrNative.start(this)
        appendStatus("OpenXR session: ${if (started) "started" else "already running"}")
    }

    private fun onStartClicked() {
        val ip = ipInput.text.toString().trim()
        val port = portInput.text.toString().toIntOrNull() ?: SenderService.DEFAULT_PC_PORT
        if (ip.isEmpty()) {
            appendStatus("enter the PC IP address")
            return
        }

        val backend = when (backendGroup.checkedRadioButtonId) {
            BACKEND_OPENXR_ID -> SenderService.BACKEND_OPENXR
            else -> SenderService.BACKEND_MOCK
        }

        getPreferences(MODE_PRIVATE).edit()
            .putString("pc_ip", ip)
            .putInt("pc_port", port)
            .putString("backend", backend)
            .apply()

        fun launch() {
            startXrIfNeeded(backend)
            SenderService.start(this, ip, port, backend)
            setRunning(true)
            appendStatus(
                if (backend == SenderService.BACKEND_OPENXR)
                    "streaming ($backend) -> udp://$ip:$port"
                else
                    "MOCK backend - fake test data, not your trackers!"
            )
        }

        // A running service ignores duplicate start intents, which would keep
        // the previously selected backend. Stop first so the choice always wins.
        if (!startButton.isEnabled) {
            SenderService.stop(this)
            Handler(Looper.getMainLooper()).postDelayed({ launch() }, 600)
        } else {
            launch()
        }
    }

    private fun setRunning(running: Boolean) {
        startButton.isEnabled = !running
        stopButton.isEnabled = running
        ipInput.isEnabled = !running
        portInput.isEnabled = !running
    }

    private fun appendStatus(line: String) {
        status.text = line
    }

    companion object {
        private const val REQ_NOTIFICATIONS = 42
        private const val BACKEND_MOCK_ID = 1001
        private const val BACKEND_OPENXR_ID = 1002

        const val EXTRA_AUTOSTART = "autostart"
        const val EXTRA_PC_IP = "pc_ip"
        const val EXTRA_PC_PORT = "pc_port"
        const val EXTRA_BACKEND = "backend"
    }
}
