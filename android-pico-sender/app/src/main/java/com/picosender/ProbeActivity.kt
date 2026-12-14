package com.picosender

import android.app.Activity
import android.content.Context
import android.os.Bundle
import android.view.Surface
import android.view.SurfaceHolder
import android.view.SurfaceView
import android.widget.TextView

/**
 * Hosts a SurfaceView for the native XR_BD_body_tracking probe (see
 * app/src/main/cpp/probe.cpp). Logs go to logcat tag "XrProbe".
 *
 * Launch (works from adb because the activity is exported):
 *   adb shell am start -n com.picosender/.ProbeActivity
 * Watch:
 *   adb logcat -s XrProbe
 */
class ProbeActivity : Activity() {

    private lateinit var status: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        status = TextView(this).apply {
            text = "XR probe running — see logcat tag XrProbe"
            setPadding(32, 32, 32, 32)
        }
        val surfaceView = SurfaceView(this)
        surfaceView.holder.addCallback(object : SurfaceHolder.Callback {
            override fun surfaceCreated(holder: SurfaceHolder) {
                // PICO's runtime wants an Activity as the loader-init context
                // ("applicationActivity"), not the Application context.
                nativeStart(holder.surface, this@ProbeActivity)
            }

            override fun surfaceChanged(
                holder: SurfaceHolder,
                format: Int,
                width: Int,
                height: Int,
            ) = Unit

            override fun surfaceDestroyed(holder: SurfaceHolder) {
                // Deliberately NOT stopping: the probe must keep observing the
                // session when Steam Link takes focus and this activity stops.
            }
        })

        // Text view on top, surface behind it.
        addContentView(
            surfaceView,
            android.view.ViewGroup.LayoutParams(
                android.view.ViewGroup.LayoutParams.MATCH_PARENT,
                android.view.ViewGroup.LayoutParams.MATCH_PARENT,
            ),
        )
        addContentView(
            status,
            android.view.ViewGroup.LayoutParams(
                android.view.ViewGroup.LayoutParams.MATCH_PARENT,
                android.view.ViewGroup.LayoutParams.WRAP_CONTENT,
            ),
        )
    }

    override fun onDestroy() {
        // Keep the native thread alive across rotation/stop; only the process
        // going away ends it. Explicit stop available via:
        //   adb shell am start ... --ez stop true  (or call nativeStop below)
        super.onDestroy()
    }

    private external fun nativeStart(surface: Surface, appContext: Context)
    private external fun nativeStop()

    companion object {
        init {
            System.loadLibrary("xrprobe")
        }
    }
}
