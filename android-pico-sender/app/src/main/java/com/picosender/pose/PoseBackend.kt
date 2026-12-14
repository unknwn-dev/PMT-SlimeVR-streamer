package com.picosender.pose

import com.picosender.protocol.PoseFrame

/**
 * Source of tracker poses. Implementations:
 *  - MockPoseBackend   synthetic walking figure (works today, for testing the pipe)
 *  - OpenXrPoseBackend XR_BD_body_tracking via a native OpenXR session (backend B)
 *  - SystemPoseBackend reads the PICO system tracking service / shm (backend A)
 */
interface PoseBackend {
    val name: String

    /** Called once on the sender thread. */
    fun start()

    /** Called once on the sender thread during shutdown. */
    fun stop()

    /** Returns the next frame, or null if none is ready yet. */
    fun poll(): PoseFrame?
}
