package com.picosender.pose

import com.picosender.protocol.HeadPose
import com.picosender.protocol.PoseFrame
import com.picosender.protocol.Protocol
import com.picosender.protocol.Quat
import com.picosender.protocol.TrackerSample
import com.picosender.protocol.Vec3

/**
 * Live poses from PICO's XR_BD_body_tracking (backend B): a native OpenXR
 * session started by MainActivity (PICO requires a visible Activity context
 * to advance the session past IDLE), read here from the shared native frame
 * buffer — coexisting with Steam Link in the foreground.
 *
 * Emits the same wire order/ids as MockPoseBackend:
 *   waist(pelvis), L shin(L knee), R shin(R knee), L thigh(L hip), R thigh(R hip),
 *   chest(SPINE2)
 * (PICO stores a bone's pose in its parent joint: thigh = HIP->KNEE bone,
 * shin = KNEE->ANKLE bone.)
 * All poses are raw PICO stage space (RH, Y-up, -Z forward) — the PC-side
 * OscConverter owns all SlimeVR math.
 */
class OpenXrPoseBackend : PoseBackend {

    override val name = "openxr"

    private val buf = FloatArray(OpenXrNative.POLL_FLOATS)
    private var lastSeq = 0
    private val startNs = System.nanoTime()

    // Wire order ids/joints, matching Protocol.kt.
    private val ids = intArrayOf(
        Protocol.ID_WAIST,
        Protocol.ID_LEFT_LOWER_LEG,
        Protocol.ID_RIGHT_LOWER_LEG,
        Protocol.ID_LEFT_UPPER_LEG,
        Protocol.ID_RIGHT_UPPER_LEG,
        Protocol.ID_CHEST,
    )
    private val joints = intArrayOf(
        Protocol.JOINT_PELVIS,
        Protocol.JOINT_LEFT_KNEE,
        Protocol.JOINT_RIGHT_KNEE,
        Protocol.JOINT_LEFT_HIP,
        Protocol.JOINT_RIGHT_HIP,
        Protocol.JOINT_SPINE2,
    )

    /**
     * The XR session is owned by MainActivity (PICO needs a visible Activity
     * context to advance the session past IDLE); this backend only reads the
     * shared native frame buffer. If the session is not up yet, poll() just
     * returns null until frames flow.
     */
    override fun start() {
        android.util.Log.i("PicoSender", "OpenXR backend polling native frame buffer")
    }

    override fun stop() {
        OpenXrNative.stop()
    }

    override fun poll(): PoseFrame? {
        val seq = OpenXrNative.poll(buf)
        if (seq == 0 || seq == lastSeq) return null
        lastSeq = seq

        val head = if (buf[1] >= 0.5f) {
            HeadPose(
                position = Vec3(buf[2], buf[3], buf[4]),
                rotation = Quat(w = buf[5], x = buf[6], y = buf[7], z = buf[8]),
            )
        } else {
            null
        }

        val trackers = ArrayList<TrackerSample>(OpenXrNative.TRACKERS)
        for (i in 0 until OpenXrNative.TRACKERS) {
            val o = OpenXrNative.TRACKERS_OFFSET + i * OpenXrNative.FLOATS_PER_TRACKER
            trackers.add(
                TrackerSample(
                    id = ids[i],
                    joint = joints[i],
                    confidence = buf[o + 7].toInt(),
                    status = buf[o + 8].toInt(),
                    position = Vec3(buf[o], buf[o + 1], buf[o + 2]),
                    rotation = Quat(w = buf[o + 3], x = buf[o + 4], y = buf[o + 5], z = buf[o + 6]),
                ),
            )
        }

        val tsUs = (System.nanoTime() - startNs) / 1000
        return PoseFrame(timestampUs = tsUs, head = head, trackers = trackers)
    }
}
