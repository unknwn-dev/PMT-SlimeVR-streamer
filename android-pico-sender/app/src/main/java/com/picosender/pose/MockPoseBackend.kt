package com.picosender.pose

import com.picosender.protocol.HeadPose
import com.picosender.protocol.PoseFrame
import com.picosender.protocol.Protocol
import com.picosender.protocol.Quat
import com.picosender.protocol.TrackerSample
import com.picosender.protocol.Vec3
import kotlin.math.cos
import kotlin.math.max
import kotlin.math.sin

/**
 * Synthetic 5-tracker + head stream in PICO stage conventions (right-handed,
 * Y-up, -Z forward), walking slowly in a 0.5 m circle with alternating leg
 * swings. Mirrors pc-steamvr-receiver/Sim/MockTrackerSim.cs so the PC-side
 * self-test and the on-device mock produce equivalent motion.
 */
class MockPoseBackend : PoseBackend {
    override val name = "mock"

    private val startNs = System.nanoTime()
    private var lastFrameIndex = -1L

    override fun start() {}
    override fun stop() {}

    override fun poll(): PoseFrame? {
        // Pace at ~90 Hz: emit one frame per 1/90 s tick of the monotonic clock.
        val elapsedSec = (System.nanoTime() - startNs) / 1_000_000_000.0
        val frameIndex = Math.floor(elapsedSec * 90.0).toLong()
        if (frameIndex <= lastFrameIndex) return null
        lastFrameIndex = frameIndex
        val t = (frameIndex / 90.0).toFloat()
        val tsUs = (System.nanoTime() - startNs) / 1000
        return buildFrame(t, tsUs)
    }

    private fun buildFrame(t: Float, tsUs: Long): PoseFrame {
        // Walker path: circle of radius 0.5 m, one lap per ~25 s.
        val radius = 0.5f
        val angularRate = 0.25f
        val theta = angularRate * t
        val center = Vec3(radius * sin(theta), 0f, -radius * (1f - cos(theta)))

        // Heading: forward = (-sin(yaw), 0, -cos(yaw)) == circle tangent.
        val yaw = kotlin.math.atan2(-cos(theta), sin(theta))
        val fwdX = -sin(yaw)
        val fwdZ = -cos(yaw)
        val rightX = cos(yaw)
        val rightZ = -sin(yaw)

        val bob = 0.015f * sin(6f * t)
        val legPhase = (2.0 * Math.PI * 0.9f * t).toFloat()
        val swingL = sin(legPhase)
        val swingR = sin(legPhase + Math.PI.toFloat())

        fun offset(lateral: Float, height: Float, forward: Float) = Vec3(
            center.x + rightX * lateral + fwdX * forward,
            height,
            center.z + rightZ * lateral + fwdZ * forward,
        )

        fun sample(id: Int, joint: Int, pos: Vec3, pitch: Float, roll: Float = 0f) =
            TrackerSample(
                id = id,
                joint = joint,
                confidence = 0,
                status = 0,
                position = pos,
                rotation = eulerYxz(pitch, yaw, roll),
            )

        val head = HeadPose(
            position = offset(0f, 1.62f + bob, 0f),
            rotation = eulerYxz(0.10f * sin(0.35f * t), yaw + 0.3f * sin(0.5f * t), 0f),
        )

        val trackers = listOf(
            sample(
                Protocol.ID_WAIST, Protocol.JOINT_PELVIS,
                offset(0f, 1.02f + bob, 0f),
                0.05f * sin(4f * t), 0.05f * sin(4f * t + 1f),
            ),
            sample(
                Protocol.ID_LEFT_LOWER_LEG, Protocol.JOINT_LEFT_KNEE,
                offset(0.16f * swingL, 0.08f + 0.05f * max(0f, swingL), -0.10f),
                -0.20f * swingL,
            ),
            sample(
                Protocol.ID_RIGHT_LOWER_LEG, Protocol.JOINT_RIGHT_KNEE,
                offset(0.16f * swingR, 0.08f + 0.05f * max(0f, swingR), 0.10f),
                -0.20f * swingR,
            ),
            sample(
                Protocol.ID_LEFT_UPPER_LEG, Protocol.JOINT_LEFT_HIP,
                offset(0.10f * swingL, 0.75f + bob, -0.10f),
                -0.55f * swingL,
            ),
            sample(
                Protocol.ID_RIGHT_UPPER_LEG, Protocol.JOINT_RIGHT_HIP,
                offset(0.10f * swingR, 0.75f + bob, 0.10f),
                -0.55f * swingR,
            ),
            sample(
                Protocol.ID_CHEST, Protocol.JOINT_SPINE2,
                offset(0f, 1.32f + bob, 0f),
                0.08f * sin(2f * t), 0.06f * sin(2f * t + 0.7f),
            ),
        )

        return PoseFrame(timestampUs = tsUs, head = head, trackers = trackers)
    }

    /** YXZ euler (radians) -> quaternion, identical to ktmath/PC-side math. */
    private fun eulerYxz(pitch: Float, yaw: Float, roll: Float): Quat {
        val cX = cos(pitch / 2f)
        val cY = cos(yaw / 2f)
        val cZ = cos(roll / 2f)
        val sX = sin(pitch / 2f)
        val sY = sin(yaw / 2f)
        val sZ = sin(roll / 2f)
        return Quat(
            w = cX * cY * cZ + sX * sY * sZ,
            x = cY * cZ * sX + cX * sY * sZ,
            y = cX * cZ * sY - cY * sX * sZ,
            z = cX * cY * sZ - cZ * sX * sY,
        )
    }
}
