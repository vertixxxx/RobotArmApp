package com.example.mycobot320controller.model

import kotlin.math.hypot
import kotlin.math.sqrt

data class SafetyCheckResult(
    val pose: RobotPose,
    val warning: SafetyWarning
)

data class VelocitySafetyResult(
    val command: RobotVelocityCommand,
    val warning: SafetyWarning
)

object SafetyValidator {
    // Base joint limits (Joint 1)
    const val MIN_BASE_ANGLE_DEG = -165.0f
    const val MAX_BASE_ANGLE_DEG = 165.0f

    // Safe TCP (gripper tip) vertical height limits above the table (mm)
    const val MIN_Z_MM = 15.0f
    const val MAX_Z_MM = 400.0f

    // Spherical anti-overextension reach limit from shoulder origin (0, 0, 173) mm.
    const val SHOULDER_ORIGIN_Z_MM = 173.0f
    const val MAX_REACH_RADIUS_MM = 415.0f

    // Base keep-out cylinder (anti-self-collision)
    const val BASE_KEEPOUT_RADIUS_MM = 85.0f
    const val BASE_KEEPOUT_HEIGHT_MM = 220.0f

    // Maximum total quaternion tilt angle during "Hold to Tilt Head" (prevents violent swings)
    const val MAX_TILT_ANGLE_DEG = 35.0f

    // Safe relative Euler tilt offsets (legacy helper)
    const val MAX_RX_OFFSET_DEG = 35.0f
    const val MAX_RY_OFFSET_DEG = 35.0f
    const val MAX_RZ_OFFSET_DEG = 35.0f

    fun shoulderDistanceMm(x: Float, y: Float, z: Float): Float {
        val dz = z - SHOULDER_ORIGIN_Z_MM
        return sqrt(x * x + y * y + dz * dz)
    }

    fun radialDistanceMm(x: Float, y: Float): Float {
        return hypot(x, y)
    }

    fun isInBaseKeepOutZone(x: Float, y: Float, z: Float): Boolean {
        return radialDistanceMm(x, y) < BASE_KEEPOUT_RADIUS_MM && z < BASE_KEEPOUT_HEIGHT_MM
    }

    fun isBeyondReachLimit(x: Float, y: Float, z: Float): Boolean {
        return shoulderDistanceMm(x, y, z) > MAX_REACH_RADIUS_MM
    }

    fun clampRelativeTilt(relativeTilt: OrientationAngles): OrientationAngles {
        return OrientationAngles(
            roll = relativeTilt.roll.coerceIn(-MAX_RY_OFFSET_DEG, MAX_RY_OFFSET_DEG),
            pitch = relativeTilt.pitch.coerceIn(-MAX_RX_OFFSET_DEG, MAX_RX_OFFSET_DEG),
            yaw = relativeTilt.yaw.coerceIn(-MAX_RZ_OFFSET_DEG, MAX_RZ_OFFSET_DEG)
        )
    }

    /**
     * Guards an instantaneous velocity command against current live TCP telemetry:
     * - Blocks further downward/upward motion beyond [MIN_Z_MM]..[MAX_Z_MM]
     * - Blocks further base rotation beyond [MIN_BASE_ANGLE_DEG]..[MAX_BASE_ANGLE_DEG]
     * - Blocks outward linear velocity beyond [MAX_REACH_RADIUS_MM]
     */
    fun validateVelocityCommand(
        command: RobotVelocityCommand,
        currentPose: RobotPose
    ): VelocitySafetyResult {
        var safeVx = command.vx
        var safeVy = command.vy
        var safeVz = command.vz
        var safeBaseVel = command.baseVel
        var warning = SafetyWarning.NONE

        if ((currentPose.baseAngle <= MIN_BASE_ANGLE_DEG && safeBaseVel < 0f) ||
            (currentPose.baseAngle >= MAX_BASE_ANGLE_DEG && safeBaseVel > 0f)
        ) {
            safeBaseVel = 0f
            warning = SafetyWarning.JOINT_LIMIT
        }

        if ((currentPose.z <= MIN_Z_MM && safeVz < 0f) ||
            (currentPose.z >= MAX_Z_MM && safeVz > 0f)
        ) {
            safeVz = 0f
            if (warning == SafetyWarning.NONE) warning = SafetyWarning.JOINT_LIMIT
        }

        if (isBeyondReachLimit(currentPose.x, currentPose.y, currentPose.z)) {
            val dz = currentPose.z - SHOULDER_ORIGIN_Z_MM
            val outwardDot = currentPose.x * safeVx + currentPose.y * safeVy + dz * safeVz
            if (outwardDot > 1e-5f) {
                safeVx = 0f
                safeVy = 0f
                safeVz = 0f
                warning = SafetyWarning.REACH_LIMIT
            }
        }

        if (isInBaseKeepOutZone(currentPose.x, currentPose.y, currentPose.z)) {
            val radialDot = currentPose.x * safeVx + currentPose.y * safeVy
            if (radialDot <= 0f && safeVz <= 0f && (safeVx != 0f || safeVy != 0f || safeVz != 0f)) {
                safeVx = 0f
                safeVy = 0f
                safeVz = 0f
                warning = SafetyWarning.BASE_COLLISION_ZONE
            }
        }

        return VelocitySafetyResult(
            command = command.copy(
                vx = safeVx,
                vy = safeVy,
                vz = safeVz,
                baseVel = safeBaseVel
            ),
            warning = warning
        )
    }

    /**
     * Validates a candidate move from [currentPose] to [candidatePose], enforcing:
     * 1. Base joint clamp (-165..165 deg)
     * 2. Floor/ceiling clamp (z in 15..400 mm)
     * 3. Spherical reach limit (<= MAX_REACH_RADIUS_MM from (0, 0, 173))
     * 4. Base keep-out cylinder (r < 85 mm while z < 220 mm)
     */
    fun validateMove(currentPose: RobotPose, candidatePose: RobotPose): SafetyCheckResult {
        var warning = SafetyWarning.NONE

        val clampedBase = candidatePose.baseAngle.coerceIn(MIN_BASE_ANGLE_DEG, MAX_BASE_ANGLE_DEG)
        if (candidatePose.baseAngle != clampedBase) {
            warning = SafetyWarning.JOINT_LIMIT
        }

        val clampedZ = candidatePose.z.coerceIn(MIN_Z_MM, MAX_Z_MM)
        if (candidatePose.z != clampedZ && warning == SafetyWarning.NONE) {
            warning = SafetyWarning.JOINT_LIMIT
        }

        val safeRx = RobotPose.wrapAngleDeg(candidatePose.rx)
        val safeRy = RobotPose.wrapAngleDeg(candidatePose.ry)
        val safeRz = RobotPose.wrapAngleDeg(candidatePose.rz)

        var nextX = candidatePose.x
        var nextY = candidatePose.y
        var nextZ = clampedZ

        if (candidatePose.controlMode != ControlMode.BASE_ROTATE) {
            val currentDist = shoulderDistanceMm(currentPose.x, currentPose.y, currentPose.z)
            val candidateDist = shoulderDistanceMm(nextX, nextY, nextZ)
            if (candidateDist > MAX_REACH_RADIUS_MM && candidateDist >= currentDist - 1e-4f) {
                nextX = currentPose.x
                nextY = currentPose.y
                nextZ = currentPose.z.coerceIn(MIN_Z_MM, MAX_Z_MM)
                warning = SafetyWarning.REACH_LIMIT
            }
        }

        if (candidatePose.controlMode != ControlMode.BASE_ROTATE &&
            isInBaseKeepOutZone(nextX, nextY, nextZ)
        ) {
            val currentRadial = radialDistanceMm(currentPose.x, currentPose.y)
            val candidateRadial = radialDistanceMm(nextX, nextY)
            val movingOutward = candidateRadial > currentRadial + 1e-4f
            val movingUpward = nextZ > currentPose.z + 1e-4f
            val currentlyInside = isInBaseKeepOutZone(currentPose.x, currentPose.y, currentPose.z)

            if (!currentlyInside || (!movingOutward && !movingUpward)) {
                nextX = currentPose.x
                nextY = currentPose.y
                nextZ = currentPose.z.coerceIn(MIN_Z_MM, MAX_Z_MM)
                warning = SafetyWarning.BASE_COLLISION_ZONE
            }
        }

        val safeGripper = if (candidatePose.gripper == RobotPose.GRIPPER_CLOSED) {
            RobotPose.GRIPPER_CLOSED
        } else {
            RobotPose.GRIPPER_OPEN
        }

        val safePose = candidatePose.copy(
            x = nextX,
            y = nextY,
            z = nextZ,
            rx = safeRx,
            ry = safeRy,
            rz = safeRz,
            baseAngle = clampedBase,
            gripper = safeGripper
        )

        return SafetyCheckResult(pose = safePose, warning = warning)
    }

    /**
     * Pre-send safety projection ensuring no out-of-bounds packet can ever be serialized.
     */
    fun enforceSafePose(pose: RobotPose): RobotPose {
        val clampedBase = pose.baseAngle.coerceIn(MIN_BASE_ANGLE_DEG, MAX_BASE_ANGLE_DEG)
        val clampedZ = pose.z.coerceIn(MIN_Z_MM, MAX_Z_MM)
        val safeRx = RobotPose.wrapAngleDeg(pose.rx)
        val safeRy = RobotPose.wrapAngleDeg(pose.ry)
        val safeRz = RobotPose.wrapAngleDeg(pose.rz)
        val safeGripper = if (pose.gripper == RobotPose.GRIPPER_CLOSED) {
            RobotPose.GRIPPER_CLOSED
        } else {
            RobotPose.GRIPPER_OPEN
        }

        var safeX = pose.x
        var safeY = pose.y
        var safeZ = clampedZ

        if (pose.controlMode != ControlMode.BASE_ROTATE) {
            val dz = safeZ - SHOULDER_ORIGIN_Z_MM
            val dist = sqrt(safeX * safeX + safeY * safeY + dz * dz)
            if (dist > MAX_REACH_RADIUS_MM) {
                val scale = MAX_REACH_RADIUS_MM / dist
                safeX *= scale
                safeY *= scale
                safeZ = (SHOULDER_ORIGIN_Z_MM + dz * scale).coerceIn(MIN_Z_MM, MAX_Z_MM)
            }

            if (isInBaseKeepOutZone(safeX, safeY, safeZ)) {
                val radial = radialDistanceMm(safeX, safeY)
                if (radial > 1e-4f) {
                    val scale = BASE_KEEPOUT_RADIUS_MM / radial
                    safeX *= scale
                    safeY *= scale
                } else {
                    safeX = BASE_KEEPOUT_RADIUS_MM
                    safeY = 0f
                }
            }
        }

        return pose.copy(
            x = safeX,
            y = safeY,
            z = safeZ,
            rx = safeRx,
            ry = safeRy,
            rz = safeRz,
            baseAngle = clampedBase,
            gripper = safeGripper
        )
    }
}
