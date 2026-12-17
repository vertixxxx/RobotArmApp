package com.example.mycobot320controller.model

import kotlin.math.sqrt

enum class AppControlTab(val label: String) {
    MANUAL("Manual"),
    MAGIC_WAND("Magic Wand")
}

enum class WandTrackingBackend(val displayName: String) {
    ARCORE("ARCore VIO"),
    CAMERA_IMU("Camera + IMU")
}

enum class WandTrackingState(val label: String) {
    INITIALIZING("Initializing… Move phone gently"),
    TRACKING("Tracking Ready"),
    PAUSED("Tracking Lost — Point at textured area"),
    PERMISSION_REQUIRED("Camera permission required"),
    UNAVAILABLE("Camera unavailable")
}

data class Vec3(
    val x: Float = 0f,
    val y: Float = 0f,
    val z: Float = 0f
) {
    operator fun plus(other: Vec3): Vec3 = Vec3(x + other.x, y + other.y, z + other.z)
    operator fun minus(other: Vec3): Vec3 = Vec3(x - other.x, y - other.y, z - other.z)
    operator fun times(scalar: Float): Vec3 = Vec3(x * scalar, y * scalar, z * scalar)

    fun dot(other: Vec3): Float = x * other.x + y * other.y + z * other.z

    fun length(): Float = sqrt(x * x + y * y + z * z)

    fun normalizedOrNull(minLen: Float = 1e-4f): Vec3? {
        val len = length()
        if (len < minLen) return null
        return Vec3(x / len, y / len, z / len)
    }

    companion object {
        val ZERO = Vec3(0f, 0f, 0f)
    }
}

/**
 * Snapshot from either the ARCore visual-inertial tracker or the CameraX + IMU fallback.
 *
 * Coordinate convention for [positionMeters] and [cameraOrientation]:
 * Right-handed world frame with +Y pointing UP (anti-gravity), matching ARCore's world frame.
 * In camera-local coordinates: +X right, +Y up, -Z forward out of rear camera.
 */
data class WandPoseSample(
    val positionMeters: Vec3 = Vec3.ZERO,
    val cameraOrientation: Quaternion = Quaternion.IDENTITY,
    val trackingState: WandTrackingState = WandTrackingState.INITIALIZING,
    val backend: WandTrackingBackend = WandTrackingBackend.ARCORE,
    val timestampNs: Long = 0L
)
