package com.example.mycobot320controller.model

import java.util.Locale
import kotlin.math.abs

enum class ControlMode(val wireValue: String) {
    CARTESIAN("cartesian"),
    BASE_ROTATE("base_rotate")
}

enum class SafetyWarning(val displayText: String) {
    NONE("SAFE"),
    JOINT_LIMIT("JOINT_LIMIT"),
    COLLISION("COLLISION"),
    SELF_COLLISION("SELF_COLLISION"),
    REACH_LIMIT("REACH LIMIT"),
    BASE_COLLISION_ZONE("BASE COLLISION ZONE");

    val isWarning: Boolean
        get() = this != NONE

    val isCollision: Boolean
        get() = this == COLLISION || this == SELF_COLLISION
}

enum class JogAction {
    FORWARD,
    BACKWARD,
    LEFT,
    RIGHT,
    UP,
    DOWN,
    ROTATE_LEFT,
    ROTATE_RIGHT
}

data class OrientationAngles(
    val roll: Float = 0f,
    val pitch: Float = 0f,
    val yaw: Float = 0f
)

/**
 * Instantaneous resolved-rate velocity command streamed over UDP to pc_simulator/sim_server.py.
 * Units: vx/vy/vz in m/s, baseVel/tiltPitch/tiltRoll in rad/s, gripper in {0, 1}.
 */
data class RobotVelocityCommand(
    val vx: Float = 0f,
    val vy: Float = 0f,
    val vz: Float = 0f,
    val baseVel: Float = 0f,
    val tiltPitch: Float = 0f,
    val tiltRoll: Float = 0f,
    val gripper: Int = RobotPose.GRIPPER_OPEN
) {
    fun zeroedVelocities(): RobotVelocityCommand = RobotVelocityCommand(gripper = safeGripper())

    fun toJsonString(reset: Boolean = false): String {
        val safeGripper = safeGripper()
        return if (reset) {
            String.format(
                Locale.US,
                """{"vx": %.3f, "vy": %.3f, "vz": %.3f, "base_vel": %.3f, "tilt_pitch": %.3f, "tilt_roll": %.3f, "gripper": %d, "reset": true}""",
                cleanZero(vx),
                cleanZero(vy),
                cleanZero(vz),
                cleanZero(baseVel),
                cleanZero(tiltPitch),
                cleanZero(tiltRoll),
                safeGripper
            )
        } else {
            String.format(
                Locale.US,
                """{"vx": %.3f, "vy": %.3f, "vz": %.3f, "base_vel": %.3f, "tilt_pitch": %.3f, "tilt_roll": %.3f, "gripper": %d}""",
                cleanZero(vx),
                cleanZero(vy),
                cleanZero(vz),
                cleanZero(baseVel),
                cleanZero(tiltPitch),
                cleanZero(tiltRoll),
                safeGripper
            )
        }
    }

    private fun safeGripper(): Int = if (gripper == RobotPose.GRIPPER_CLOSED) {
        RobotPose.GRIPPER_CLOSED
    } else {
        RobotPose.GRIPPER_OPEN
    }

    companion object {
        private fun cleanZero(value: Float): Float {
            return if (abs(value) < 0.0005f) 0f else value
        }
    }
}

data class RobotPose(
    val x: Float = HOME_X,
    val y: Float = HOME_Y,
    val z: Float = HOME_Z,
    val rx: Float = HOME_RX,
    val ry: Float = HOME_RY,
    val rz: Float = HOME_RZ,
    val baseAngle: Float = HOME_BASE_ANGLE,
    val controlMode: ControlMode = ControlMode.CARTESIAN,
    val gripper: Int = GRIPPER_OPEN
) {
    fun toJsonString(reset: Boolean = false): String {
        val safe = SafetyValidator.enforceSafePose(this)
        return if (reset) {
            String.format(
                Locale.US,
                """{"x": %.1f, "y": %.1f, "z": %.1f, "rx": %.1f, "ry": %.1f, "rz": %.1f, "base_angle": %.1f, "control_mode": "%s", "gripper": %d, "reset": true}""",
                cleanZero(safe.x),
                cleanZero(safe.y),
                cleanZero(safe.z),
                cleanZero(safe.rx),
                cleanZero(safe.ry),
                cleanZero(safe.rz),
                cleanZero(safe.baseAngle),
                safe.controlMode.wireValue,
                safe.gripper
            )
        } else {
            String.format(
                Locale.US,
                """{"x": %.1f, "y": %.1f, "z": %.1f, "rx": %.1f, "ry": %.1f, "rz": %.1f, "base_angle": %.1f, "control_mode": "%s", "gripper": %d}""",
                cleanZero(safe.x),
                cleanZero(safe.y),
                cleanZero(safe.z),
                cleanZero(safe.rx),
                cleanZero(safe.ry),
                cleanZero(safe.rz),
                cleanZero(safe.baseAngle),
                safe.controlMode.wireValue,
                safe.gripper
            )
        }
    }

    companion object {
        // Bent elbow-up, downward-facing gripper tip (TCP) matching pc_simulator/sim_server.py HOME_JOINTS
        const val HOME_X = 188.0f
        const val HOME_Y = 0.0f
        const val HOME_Z = 173.9f
        const val HOME_RX = 180.0f
        const val HOME_RY = 0.0f
        const val HOME_RZ = 0.0f
        const val HOME_BASE_ANGLE = 28.2f

        const val GRIPPER_OPEN = 0
        const val GRIPPER_CLOSED = 1

        val HOME = RobotPose()

        fun wrapAngleDeg(angle: Float): Float {
            var wrapped = ((angle + 180f) % 360f + 360f) % 360f - 180f
            if (wrapped == -180f && angle > 0f) wrapped = 180f
            return wrapped
        }

        fun shortestAngleDeltaDeg(currentDeg: Float, baseDeg: Float): Float {
            return wrapAngleDeg(currentDeg - baseDeg)
        }

        private fun cleanZero(value: Float): Float {
            return if (abs(value) < 0.05f) 0f else value
        }
    }
}
