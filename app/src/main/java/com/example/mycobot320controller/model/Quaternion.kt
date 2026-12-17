package com.example.mycobot320controller.model

import kotlin.math.abs
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt
import kotlin.math.withSign

/**
 * Unit quaternion (w, x, y, z) using PyBullet / ROS extrinsic XYZ (intrinsic ZYX) Euler convention:
 * R(rx, ry, rz) = Rz(rz) * Ry(ry) * Rx(rx).
 */
data class Quaternion(
    val w: Float = 1f,
    val x: Float = 0f,
    val y: Float = 0f,
    val z: Float = 0f
) {
    operator fun times(other: Quaternion): Quaternion {
        return Quaternion(
            w = w * other.w - x * other.x - y * other.y - z * other.z,
            x = w * other.x + x * other.w + y * other.z - z * other.y,
            y = w * other.y - x * other.z + y * other.w + z * other.x,
            z = w * other.z + x * other.y - y * other.x + z * other.w
        )
    }

    fun inverse(): Quaternion {
        val normSq = w * w + x * x + y * y + z * z
        if (normSq < 1e-12f) return IDENTITY
        val inv = 1f / normSq
        return Quaternion(w * inv, -x * inv, -y * inv, -z * inv)
    }

    fun normalized(): Quaternion {
        val norm = sqrt(w * w + x * x + y * y + z * z)
        if (norm < 1e-6f) return IDENTITY
        val inv = 1f / norm
        return if (w < 0f) {
            Quaternion(-w * inv, -x * inv, -y * inv, -z * inv)
        } else {
            Quaternion(w * inv, x * inv, y * inv, z * inv)
        }
    }

    /**
     * Rotates a 3D vector [v] by this unit quaternion: q * (0, v) * q^-1.
     */
    fun rotate(v: Vec3): Vec3 {
        val q = normalized()
        val tx = 2f * (q.y * v.z - q.z * v.y)
        val ty = 2f * (q.z * v.x - q.x * v.z)
        val tz = 2f * (q.x * v.y - q.y * v.x)
        return Vec3(
            x = v.x + q.w * tx + (q.y * tz - q.z * ty),
            y = v.y + q.w * ty + (q.z * tx - q.x * tz),
            z = v.z + q.w * tz + (q.x * ty - q.y * tx)
        )
    }

    /**
     * Returns the total geodesic rotation angle of this quaternion in degrees in [0, 180].
     */
    fun angleDeg(): Float {
        val q = normalized()
        val vecNorm = sqrt(q.x * q.x + q.y * q.y + q.z * q.z).toDouble()
        val angleRad = 2.0 * atan2(vecNorm, q.w.toDouble())
        return Math.toDegrees(angleRad).toFloat()
    }

    /**
     * Clamps the total rotation magnitude of this quaternion to [maxAngleDeg] along the same axis.
     */
    fun clampAngleDeg(maxAngleDeg: Float): Quaternion {
        val q = normalized()
        val vecNorm = sqrt(q.x * q.x + q.y * q.y + q.z * q.z)
        if (vecNorm < 1e-6f) return IDENTITY
        val halfAngle = atan2(vecNorm.toDouble(), q.w.toDouble())
        val maxHalfAngle = Math.toRadians(maxAngleDeg.coerceAtLeast(0f).toDouble()) * 0.5
        if (halfAngle <= maxHalfAngle) return q
        val scale = (sin(maxHalfAngle) / vecNorm.toDouble()).toFloat()
        return Quaternion(
            w = cos(maxHalfAngle).toFloat(),
            x = q.x * scale,
            y = q.y * scale,
            z = q.z * scale
        ).normalized()
    }

    /**
     * Converts to extrinsic XYZ Euler angles (rx, ry, rz) in degrees matching PyBullet's
     * getEulerFromQuaternion / getQuaternionFromEuler.
     */
    fun toEulerDeg(): Triple<Float, Float, Float> {
        val q = normalized()
        val w = q.w.toDouble()
        val x = q.x.toDouble()
        val y = q.y.toDouble()
        val z = q.z.toDouble()

        val sinp = 2.0 * (w * y - z * x)
        val ryRad = if (abs(sinp) >= 1.0) {
            (Math.PI / 2.0).withSign(sinp)
        } else {
            asin(sinp)
        }

        val rxRad: Double
        val rzRad: Double
        if (abs(sinp) >= 0.999999) {
            rxRad = atan2(-2.0 * (y * z - w * x), 1.0 - 2.0 * (x * x + z * z))
            rzRad = 0.0
        } else {
            val sinrCosp = 2.0 * (w * x + y * z)
            val cosrCosp = 1.0 - 2.0 * (x * x + y * y)
            rxRad = atan2(sinrCosp, cosrCosp)

            val sinyCosp = 2.0 * (w * z + x * y)
            val cosyCosp = 1.0 - 2.0 * (y * y + z * z)
            rzRad = atan2(sinyCosp, cosyCosp)
        }

        return Triple(
            RobotPose.wrapAngleDeg(Math.toDegrees(rxRad).toFloat()),
            RobotPose.wrapAngleDeg(Math.toDegrees(ryRad).toFloat()),
            RobotPose.wrapAngleDeg(Math.toDegrees(rzRad).toFloat())
        )
    }

    companion object {
        val IDENTITY = Quaternion(1f, 0f, 0f, 0f)

        /**
         * Neutral downward gripper orientation: 180° rotation around X-axis (rx = 180°, ry = 0°, rz = 0°).
         */
        val NEUTRAL_DOWNWARD = Quaternion(0f, 1f, 0f, 0f)

        fun fromAxisAngleDeg(ax: Float, ay: Float, az: Float, angleDeg: Float): Quaternion {
            val norm = sqrt(ax * ax + ay * ay + az * az)
            if (norm < 1e-6f) return IDENTITY
            val halfRad = Math.toRadians(angleDeg.toDouble()) * 0.5
            val s = (sin(halfRad) / norm.toDouble()).toFloat()
            return Quaternion(
                w = cos(halfRad).toFloat(),
                x = ax * s,
                y = ay * s,
                z = az * s
            ).normalized()
        }

        /**
         * Builds a unit quaternion from PyBullet extrinsic XYZ Euler angles (rx, ry, rz) in degrees:
         * q = qz(rz) * qy(ry) * qx(rx).
         */
        fun fromEulerDeg(rxDeg: Float, ryDeg: Float, rzDeg: Float): Quaternion {
            val hx = Math.toRadians(rxDeg.toDouble()) * 0.5
            val hy = Math.toRadians(ryDeg.toDouble()) * 0.5
            val hz = Math.toRadians(rzDeg.toDouble()) * 0.5

            val cx = cos(hx)
            val sx = sin(hx)
            val cy = cos(hy)
            val sy = sin(hy)
            val cz = cos(hz)
            val sz = sin(hz)

            return Quaternion(
                w = (cx * cy * cz + sx * sy * sz).toFloat(),
                x = (sx * cy * cz - cx * sy * sz).toFloat(),
                y = (cx * sy * cz + sx * cy * sz).toFloat(),
                z = (cx * cy * sz - sx * sy * cz).toFloat()
            ).normalized()
        }
    }
}
