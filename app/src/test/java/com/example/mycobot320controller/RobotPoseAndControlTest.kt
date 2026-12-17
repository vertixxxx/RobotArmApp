package com.example.mycobot320controller

import com.example.mycobot320controller.model.JogAction
import com.example.mycobot320controller.model.OrientationAngles
import com.example.mycobot320controller.model.Quaternion
import com.example.mycobot320controller.model.RobotPose
import com.example.mycobot320controller.model.RobotVelocityCommand
import com.example.mycobot320controller.model.SafetyValidator
import com.example.mycobot320controller.model.SafetyWarning
import com.example.mycobot320controller.model.Vec3
import com.example.mycobot320controller.model.WandPoseSample
import com.example.mycobot320controller.model.WandTrackingBackend
import com.example.mycobot320controller.model.WandTrackingState
import com.example.mycobot320controller.network.RobotUdpClient
import com.example.mycobot320controller.sensor.OpticalFlowEstimator
import com.example.mycobot320controller.sensor.OrientationSensorManager
import org.junit.Assert.assertEquals
import org.junit.Assert.assertNotNull
import org.junit.Assert.assertNull
import org.junit.Assert.assertTrue
import org.junit.Test
import kotlin.math.cos
import kotlin.math.sin

class RobotPoseAndControlTest {

    @Test
    fun velocityCommandSerializesExactJsonFormatAndOptionalResetFlag() {
        val zeroCmd = RobotVelocityCommand()
        assertEquals(
            """{"vx": 0.000, "vy": 0.000, "vz": 0.000, "base_vel": 0.000, "tilt_pitch": 0.000, "tilt_roll": 0.000, "gripper": 0}""",
            zeroCmd.toJsonString()
        )

        val resetCmd = RobotVelocityCommand(gripper = 1)
        assertEquals(
            """{"vx": 0.000, "vy": 0.000, "vz": 0.000, "base_vel": 0.000, "tilt_pitch": 0.000, "tilt_roll": 0.000, "gripper": 1, "reset": true}""",
            resetCmd.toJsonString(reset = true)
        )

        val moveCmd = RobotVelocityCommand(vx = 0.05f, gripper = 1)
        assertEquals(
            """{"vx": 0.050, "vy": 0.000, "vz": 0.000, "base_vel": 0.000, "tilt_pitch": 0.000, "tilt_roll": 0.000, "gripper": 1}""",
            moveCmd.toJsonString()
        )
    }

    @Test
    fun jogVelocityCommandsIsolateExactlyOneAxisAndZeroOnRelease() {
        val fwd = TeleopControlMath.jogVelocityCommand(JogAction.FORWARD, RobotPose.GRIPPER_OPEN)
        assertEquals(0.05f, fwd.vx, 1e-4f)
        assertEquals(0f, fwd.vy, 1e-4f)
        assertEquals(0f, fwd.vz, 1e-4f)
        assertEquals(0f, fwd.baseVel, 1e-4f)
        assertEquals(0f, fwd.tiltPitch, 1e-4f)
        assertEquals(0f, fwd.tiltRoll, 1e-4f)

        val back = TeleopControlMath.jogVelocityCommand(JogAction.BACKWARD, RobotPose.GRIPPER_OPEN)
        assertEquals(-0.05f, back.vx, 1e-4f)
        assertEquals(0f, back.vy, 1e-4f)

        val left = TeleopControlMath.jogVelocityCommand(JogAction.LEFT, RobotPose.GRIPPER_OPEN)
        assertEquals(0f, left.vx, 1e-4f)
        assertEquals(0.05f, left.vy, 1e-4f)

        val right = TeleopControlMath.jogVelocityCommand(JogAction.RIGHT, RobotPose.GRIPPER_OPEN)
        assertEquals(-0.05f, right.vy, 1e-4f)

        val up = TeleopControlMath.jogVelocityCommand(JogAction.UP, RobotPose.GRIPPER_OPEN)
        assertEquals(0.05f, up.vz, 1e-4f)

        val down = TeleopControlMath.jogVelocityCommand(JogAction.DOWN, RobotPose.GRIPPER_OPEN)
        assertEquals(-0.05f, down.vz, 1e-4f)

        val rotL = TeleopControlMath.jogVelocityCommand(JogAction.ROTATE_LEFT, RobotPose.GRIPPER_CLOSED)
        assertEquals(0.5f, rotL.baseVel, 1e-4f)
        assertEquals(0f, rotL.vx, 1e-4f)
        assertEquals(0f, rotL.vy, 1e-4f)
        assertEquals(0f, rotL.vz, 1e-4f)
        assertEquals(1, rotL.gripper)

        val rotR = TeleopControlMath.jogVelocityCommand(JogAction.ROTATE_RIGHT, RobotPose.GRIPPER_OPEN)
        assertEquals(-0.5f, rotR.baseVel, 1e-4f)

        val released = rotL.zeroedVelocities()
        assertEquals(0f, released.vx, 1e-4f)
        assertEquals(0f, released.vy, 1e-4f)
        assertEquals(0f, released.vz, 1e-4f)
        assertEquals(0f, released.baseVel, 1e-4f)
        assertEquals(0f, released.tiltPitch, 1e-4f)
        assertEquals(0f, released.tiltRoll, 1e-4f)
        assertEquals(1, released.gripper)
    }

    @Test
    fun tiltVelocityCommandAppliesDeadzoneClampsSpeedAndZeroesLinearAxes() {
        val minorJitter = TeleopControlMath.tiltVelocityCommand(
            OrientationAngles(roll = 2.0f, pitch = -2.5f, yaw = 10.0f),
            gripper = 0
        )
        assertEquals(0f, minorJitter.vx, 1e-4f)
        assertEquals(0f, minorJitter.vy, 1e-4f)
        assertEquals(0f, minorJitter.vz, 1e-4f)
        assertEquals(0f, minorJitter.baseVel, 1e-4f)
        assertEquals(0f, minorJitter.tiltPitch, 1e-4f)
        assertEquals(0f, minorJitter.tiltRoll, 1e-4f)

        val tilted = TeleopControlMath.tiltVelocityCommand(
            OrientationAngles(roll = -15.0f, pitch = 15.0f, yaw = 30.0f),
            gripper = 1
        )
        assertEquals(0f, tilted.vx, 1e-4f)
        assertEquals(0f, tilted.vy, 1e-4f)
        assertEquals(0f, tilted.vz, 1e-4f)
        assertEquals(0.30f, tilted.tiltPitch, 0.01f)
        assertEquals(-0.30f, tilted.tiltRoll, 0.01f)
        assertEquals(1, tilted.gripper)

        val extreme = TeleopControlMath.tiltVelocityCommand(
            OrientationAngles(roll = 85.0f, pitch = -85.0f, yaw = 0f),
            gripper = 0
        )
        assertEquals(-TeleopControlMath.MAX_TILT_VEL_RAD_PER_SEC, extreme.tiltPitch, 1e-4f)
        assertEquals(TeleopControlMath.MAX_TILT_VEL_RAD_PER_SEC, extreme.tiltRoll, 1e-4f)
    }

    @Test
    fun homeTcpPosePassesSafetyValidationWithoutModification() {
        val check = SafetyValidator.validateMove(RobotPose.HOME, RobotPose.HOME)
        assertEquals(SafetyWarning.NONE, check.warning)
        assertEquals(RobotPose.HOME, check.pose)
        assertEquals(RobotPose.HOME, SafetyValidator.enforceSafePose(RobotPose.HOME))
    }

    @Test
    fun velocitySafetyValidatorBlocksFloorCeilingAndBaseLimits() {
        val nearFloor = RobotPose.HOME.copy(z = SafetyValidator.MIN_Z_MM)
        val downRes = SafetyValidator.validateVelocityCommand(
            RobotVelocityCommand(vz = -0.05f),
            nearFloor
        )
        assertEquals(0f, downRes.command.vz, 1e-4f)
        assertEquals(SafetyWarning.JOINT_LIMIT, downRes.warning)

        val upAllowed = SafetyValidator.validateVelocityCommand(
            RobotVelocityCommand(vz = 0.05f),
            nearFloor
        )
        assertEquals(0.05f, upAllowed.command.vz, 1e-4f)
        assertEquals(SafetyWarning.NONE, upAllowed.warning)

        val nearMaxBase = RobotPose.HOME.copy(baseAngle = SafetyValidator.MAX_BASE_ANGLE_DEG)
        val rotLeftRes = SafetyValidator.validateVelocityCommand(
            RobotVelocityCommand(baseVel = 0.5f),
            nearMaxBase
        )
        assertEquals(0f, rotLeftRes.command.baseVel, 1e-4f)
        assertEquals(SafetyWarning.JOINT_LIMIT, rotLeftRes.warning)
    }

    @Test
    fun parseSafetyFeedbackHandlesCollisionSelfCollisionJointLimitSafeAndInvalidPayloads() {
        assertEquals(SafetyWarning.NONE, RobotUdpClient.parseSafetyFeedback("""{"warning": "NONE"}"""))
        assertEquals(SafetyWarning.NONE, RobotUdpClient.parseSafetyFeedback("""{"warning": "SAFE"}"""))
        assertEquals(SafetyWarning.NONE, RobotUdpClient.parseSafetyFeedback("""{"warning": "ok"}"""))
        assertEquals(SafetyWarning.NONE, RobotUdpClient.parseSafetyFeedback("""{"warning": ""}"""))
        assertEquals(SafetyWarning.NONE, RobotUdpClient.parseSafetyFeedback("""{"warning": null}"""))
        assertEquals(SafetyWarning.JOINT_LIMIT, RobotUdpClient.parseSafetyFeedback("""{"warning": "JOINT_LIMIT"}"""))
        assertEquals(SafetyWarning.COLLISION, RobotUdpClient.parseSafetyFeedback("""{"warning": "COLLISION"}"""))
        assertEquals(SafetyWarning.COLLISION, RobotUdpClient.parseSafetyFeedback("""{"warning": "FLOOR_COLLISION"}"""))
        assertEquals(SafetyWarning.SELF_COLLISION, RobotUdpClient.parseSafetyFeedback("""{"warning": "SELF_COLLISION"}"""))
        assertTrue(SafetyWarning.COLLISION.isCollision)
        assertTrue(SafetyWarning.SELF_COLLISION.isCollision)
        assertNull(RobotUdpClient.parseSafetyFeedback("""{"status": "ok"}"""))
        assertNull(RobotUdpClient.parseSafetyFeedback("""{"warning": "UNKNOWN"}"""))
    }

    @Test
    fun parseRobotFeedbackAndSyncLiveTelemetry() {
        val full = RobotUdpClient.parseRobotFeedback(
            """{"warning": "NONE", "x": 112.5, "y": -84.2, "z": 245.0, "rx": 175.5, "ry": 12.0, "rz": 45.5, "base_angle": 27.3}"""
        )
        assertNotNull(full)
        val synced = TeleopControlMath.syncPoseFromFeedback(
            RobotPose.HOME.copy(gripper = 1),
            full!!
        )
        assertEquals(112.5f, synced.x, 0.01f)
        assertEquals(-84.2f, synced.y, 0.01f)
        assertEquals(245.0f, synced.z, 0.01f)
        assertEquals(175.5f, synced.rx, 0.01f)
        assertEquals(12.0f, synced.ry, 0.01f)
        assertEquals(45.5f, synced.rz, 0.01f)
        assertEquals(27.3f, synced.baseAngle, 0.01f)
        assertEquals(1, synced.gripper)
    }

    @Test
    fun quaternionEulerRoundTripIsConsistentNearDownwardSingularity() {
        val qDelta = Quaternion.fromAxisAngleDeg(0.6f, -0.8f, 0.2f, 30f)
        val qTarget = (Quaternion.NEUTRAL_DOWNWARD * qDelta).normalized()
        val (rx, ry, rz) = qTarget.toEulerDeg()
        val reconstructed = Quaternion.fromEulerDeg(rx, ry, rz)
        val roundTripErrorDeg = (qTarget.inverse() * reconstructed).angleDeg()
        assertEquals(0f, roundTripErrorDeg, 0.05f)
    }

    @Test
    fun matrixRelativeOrientationHasZeroJumpAtSteepHoldingPitch() {
        val steepX = rotationXMatrix(Math.toRadians(75.0))
        val zeroDelta = OrientationSensorManager.computeRelativeAngles(steepX, steepX)
        assertEquals(0f, zeroDelta.roll, 0.001f)
        assertEquals(0f, zeroDelta.pitch, 0.001f)
        assertEquals(0f, zeroDelta.yaw, 0.001f)

        val tiltY = rotationYMatrix(Math.toRadians(10.0))
        val current = multiply3x3(steepX, tiltY)
        val delta = OrientationSensorManager.computeRelativeAngles(steepX, current)
        assertEquals(10f, delta.roll, 0.05f)
        assertEquals(0f, delta.pitch, 0.05f)
        assertEquals(0f, delta.yaw, 0.05f)
    }

    @Test
    fun magicWandMapsFrameVelocityAndFlatPostureCleanly() {
        val prevSample = WandPoseSample(
            positionMeters = Vec3(0f, 1.0f, 0f),
            cameraOrientation = Quaternion.IDENTITY,
            trackingState = WandTrackingState.TRACKING,
            backend = WandTrackingBackend.ARCORE
        )
        val currSample = prevSample.copy(
            positionMeters = Vec3(-0.002f, 1.003f, -0.004f) // 4mm fwd (-Z), 2mm left (-X), 3mm up (+Y)
        )
        val cmd = WandControlMath.computeVelocityCommand(
            anchorCameraQuat = Quaternion.IDENTITY,
            prevSample = prevSample,
            currentSample = currSample,
            prevPhoneQuat = Quaternion.IDENTITY,
            currentPhoneQuat = Quaternion.IDENTITY,
            dtSeconds = 0.1f,
            previousCmd = RobotVelocityCommand(),
            gripper = 1,
            scaleMmPerMeter = 1000f,
            smoothingAlpha = 1.0f
        )
        assertEquals(0.04f, cmd.vx, 0.002f)
        assertEquals(0.02f, cmd.vy, 0.002f)
        assertEquals(0.03f, cmd.vz, 0.002f)
        assertEquals(0f, cmd.baseVel, 1e-4f)
        assertEquals(0f, cmd.tiltPitch, 1e-4f)
        assertEquals(0f, cmd.tiltRoll, 1e-4f)
        assertEquals(1, cmd.gripper)

        // Flat phone posture (camera facing straight down: -90° around X) uses top-of-phone as forward
        val flatQuat = Quaternion.fromAxisAngleDeg(1f, 0f, 0f, -90f)
        val (uFwdFlat, uLeftFlat) = WandControlMath.computeUserHorizontalAxes(flatQuat)
        assertEquals(1f, uFwdFlat.length(), 0.01f)
        assertEquals(1f, uLeftFlat.length(), 0.01f)
        assertEquals(0f, uFwdFlat.dot(uLeftFlat), 0.01f)
    }

    @Test
    fun opticalFlowEstimatorDetectsSynthetic2DTranslationAccurately() {
        val w = 64
        val h = 48
        val prev = ByteArray(w * h)
        val curr = ByteArray(w * h)

        fun pattern(x: Int, y: Int): Int {
            return ((x * 29 + y * 53) xor (x * 7 - y * 11)) and 0xFF
        }

        val shiftX = 2
        val shiftY = -1
        for (y in 0 until h) {
            for (x in 0 until w) {
                prev[y * w + x] = pattern(x, y).toByte()
                curr[y * w + x] = pattern(x - shiftX, y - shiftY).toByte()
            }
        }

        val flow = OpticalFlowEstimator.estimate(prev, curr, w, h)
        assertTrue(flow.confidence > 0.8f)
        assertEquals(shiftX.toFloat(), flow.dxPixels, 0.01f)
        assertEquals(shiftY.toFloat(), flow.dyPixels, 0.01f)
    }

    private fun rotationXMatrix(rad: Double): FloatArray {
        val c = cos(rad).toFloat()
        val s = sin(rad).toFloat()
        return floatArrayOf(
            1f, 0f, 0f,
            0f, c, -s,
            0f, s, c
        )
    }

    private fun rotationYMatrix(rad: Double): FloatArray {
        val c = cos(rad).toFloat()
        val s = sin(rad).toFloat()
        return floatArrayOf(
            c, 0f, s,
            0f, 1f, 0f,
            -s, 0f, c
        )
    }

    private fun multiply3x3(a: FloatArray, b: FloatArray): FloatArray {
        val out = FloatArray(9)
        for (i in 0..2) {
            for (j in 0..2) {
                out[i * 3 + j] =
                    a[i * 3 + 0] * b[0 * 3 + j] +
                    a[i * 3 + 1] * b[1 * 3 + j] +
                    a[i * 3 + 2] * b[2 * 3 + j]
            }
        }
        return out
    }
}
