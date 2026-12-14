package com.picosender.protocol

import java.nio.ByteBuffer
import java.nio.ByteOrder

/**
 * Binary wire protocol: headset sender -> PC receiver, little-endian UDP datagrams.
 * Must stay byte-identical to pc-steamvr-receiver/Protocol/TrackerFrame.cs.
 *
 * Layout:
 *   offset size  field
 *   0      4     magic 'P','T','R','1'
 *   4      1     protocol version (1)
 *   5      1     flags (bit0 = head pose valid)
 *   6      1     tracker count (6 in the standard setup)
 *   7      1     reserved
 *   8      8     sender monotonic timestamp, microseconds (u64)
 *   16     4     sequence number (u32, wraps)
 *   20     28    head pose: pos[3]f32 + quat[4]f32 (w,x,y,z)  [when flags&1]
 *   48     32*N  per tracker:
 *                  u8 id       - VRChat OSC tracker id (1=waist,2=left lower leg,
 *                                3=right lower leg,4=left upper leg,5=right upper leg)
 *                  u8 joint    - PICO XrBodyJointBD index (0=pelvis,1=left hip,
 *                                2=right hip,4=left knee,5=right knee)
 *                                PICO stores each bone's pose in its PARENT
 *                                joint: thigh=HIP->KNEE bone (in hip joint),
 *                                shin=KNEE->ANKLE bone (in knee joint)
 *                  u8 confidence 0=ok,1=limited,2=invalid
 *                  u8 status     0=ok,1=limited,2=invalid
 *                  f32[3] pos   - meters, PICO stage space (RH, Y-up, -Z forward)
 *                  f32[4] quat  - (w,x,y,z)
 */
object Protocol {
    const val VERSION = 1
    const val FLAG_HEAD_VALID = 1

    const val HEADER_SIZE = 20
    const val HEAD_SIZE = 28
    const val TRACKER_SIZE = 32

    // VRChat OSC tracker ids (SlimeVR maps these to body parts).
    const val ID_WAIST = 1
    const val ID_LEFT_LOWER_LEG = 2
    const val ID_RIGHT_LOWER_LEG = 3
    const val ID_LEFT_UPPER_LEG = 4
    const val ID_RIGHT_UPPER_LEG = 5
    const val ID_CHEST = 6

    // PICO XrBodyJointBD indices (for provenance/debugging).
    const val JOINT_PELVIS = 0
    const val JOINT_LEFT_HIP = 1
    const val JOINT_RIGHT_HIP = 2
    const val JOINT_SPINE2 = 6
    const val JOINT_LEFT_KNEE = 4
    const val JOINT_RIGHT_KNEE = 5
    const val JOINT_LEFT_ANKLE = 7
    const val JOINT_RIGHT_ANKLE = 8
}

data class Vec3(val x: Float, val y: Float, val z: Float)

data class Quat(val w: Float, val x: Float, val y: Float, val z: Float)

data class TrackerSample(
    val id: Int,
    val joint: Int,
    val confidence: Int,
    val status: Int,
    val position: Vec3,
    val rotation: Quat,
)

data class HeadPose(val position: Vec3, val rotation: Quat)

data class PoseFrame(
    /** Monotonic microseconds since backend start. */
    val timestampUs: Long,
    val head: HeadPose?,
    val trackers: List<TrackerSample>,
)

class FrameWriter {
    private val buffer =
        ByteBuffer.allocate(Protocol.HEADER_SIZE + Protocol.HEAD_SIZE + Protocol.TRACKER_SIZE * 8)
        .order(ByteOrder.LITTLE_ENDIAN)

    fun write(frame: PoseFrame): ByteArray {
        buffer.clear()
        buffer.put('P'.code.toByte())
        buffer.put('T'.code.toByte())
        buffer.put('R'.code.toByte())
        buffer.put('1'.code.toByte())
        buffer.put(Protocol.VERSION.toByte())

        val headValid = frame.head != null
        buffer.put((if (headValid) Protocol.FLAG_HEAD_VALID else 0).toByte())
        buffer.put(frame.trackers.size.toByte())
        buffer.put(0) // reserved
        buffer.putLong(frame.timestampUs)
        buffer.putInt(sequence)

        if (headValid) {
            putVec3(frame.head!!.position)
            putQuat(frame.head.rotation)
        }

        for (t in frame.trackers) {
            buffer.put(t.id.toByte())
            buffer.put(t.joint.toByte())
            buffer.put(t.confidence.toByte())
            buffer.put(t.status.toByte())
            putVec3(t.position)
            putQuat(t.rotation)
        }

        sequence++
        val out = ByteArray(buffer.position())
        System.arraycopy(buffer.array(), 0, out, 0, out.size)
        return out
    }

    private var sequence = 0

    private fun putVec3(v: Vec3) {
        buffer.putFloat(v.x)
        buffer.putFloat(v.y)
        buffer.putFloat(v.z)
    }

    private fun putQuat(q: Quat) {
        buffer.putFloat(q.w)
        buffer.putFloat(q.x)
        buffer.putFloat(q.y)
        buffer.putFloat(q.z)
    }
}
