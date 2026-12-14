package com.picosender.pose

import android.content.Context

/**
 * JNI bridge to the native XR_BD_body_tracking session (probe.cpp).
 *
 * The native side runs an OpenXR session on a pbuffer surface, so no Activity
 * or Surface is required — the sender's foreground service can own it.
 *
 * poll() fills a 54-float buffer laid out as:
 *   [0]      sequence number (increments per located frame)
 *   [1]      head valid (1/0)
 *   [2..8]   head px py pz qw qx qy qz   (stage space)
 *   [9+i*9]  tracker i: px py pz qw qx qy qz conf status   (i = 0..4)
 * Tracker wire order: waist, L foot, R foot, L thigh, R thigh.
 */
object OpenXrNative {
    init {
        System.loadLibrary("xrprobe")
    }

    /** Starts the XR session thread. Returns false if one is already running. */
    @JvmStatic external fun start(context: Context): Boolean

    /** Requests shutdown; the thread tears the session down and exits. */
    @JvmStatic external fun stop()

    /** Copies the latest frame into [out]; returns its seq (0 = none yet). */
    @JvmStatic external fun poll(out: FloatArray): Int

    const val POLL_FLOATS = 63
    const val TRACKERS = 6
    const val FLOATS_PER_TRACKER = 9
    const val HEAD_OFFSET = 2
    const val TRACKERS_OFFSET = 9
}
