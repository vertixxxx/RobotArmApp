package com.example.mycobot320controller

import android.app.Application
import android.os.SystemClock
import androidx.lifecycle.AndroidViewModel
import androidx.lifecycle.viewModelScope
import com.example.mycobot320controller.data.ConnectionPreferences
import com.example.mycobot320controller.model.AppControlTab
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
import com.example.mycobot320controller.network.RobotFeedback
import com.example.mycobot320controller.network.RobotUdpClient
import com.example.mycobot320controller.network.UdpConnectionState
import com.example.mycobot320controller.sensor.OrientationSensorManager
import com.example.mycobot320controller.sensor.OrientationSnapshot
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.SharedFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asSharedFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sign
import kotlin.math.sqrt
import kotlin.time.Duration.Companion.milliseconds

data class TeleopUiState(
    val ipInput: String = ConnectionPreferences.DEFAULT_IP,
    val portInput: String = UdpConnectionState.DEFAULT_PORT.toString(),
    val connectionState: UdpConnectionState = UdpConnectionState(),
    val pose: RobotPose = RobotPose.HOME,
    val velocityCommand: RobotVelocityCommand = RobotVelocityCommand(),
    val selectedTab: AppControlTab = AppControlTab.MANUAL,
    val activeJog: JogAction? = null,
    val isTiltHeadHeld: Boolean = false,
    val isWandMoveHeld: Boolean = false,
    val wandTrackingState: WandTrackingState = WandTrackingState.INITIALIZING,
    val wandBackend: WandTrackingBackend = WandTrackingBackend.ARCORE,
    val wandDeltaMm: Vec3 = Vec3.ZERO,
    val localWarning: SafetyWarning = SafetyWarning.NONE,
    val sensorAvailable: Boolean = true,
    val currentOrientation: OrientationAngles = OrientationAngles()
) {
    val activeWarning: SafetyWarning
        get() = when {
            localWarning.isWarning -> localWarning
            connectionState.remoteWarning.isWarning -> connectionState.remoteWarning
            else -> SafetyWarning.NONE
        }

    val isRemoteWarningActive: Boolean
        get() = !localWarning.isWarning && connectionState.remoteWarning.isWarning
}

object TeleopControlMath {
    const val LINEAR_VEL_MPS = 0.05f          // 0.05 m/s (50 mm/s) strict single-axis jog speed
    const val BASE_VEL_RAD_PER_SEC = 0.50f    // 0.50 rad/s base rotation speed
    const val TILT_DEADZONE_DEG = 3.0f        // Ignore minor hand tremor near neutral
    const val TILT_GAIN_RAD_PER_DEG = 0.025f  // Proportional tilt velocity gain
    const val MAX_TILT_VEL_RAD_PER_SEC = 0.60f

    /**
     * Maps a held D-Pad / vertical / base-rotate button strictly to a single velocity axis,
     * keeping all other axes at exact 0.0.
     */
    fun jogVelocityCommand(action: JogAction, gripper: Int): RobotVelocityCommand {
        val safeGripper = if (gripper == RobotPose.GRIPPER_CLOSED) {
            RobotPose.GRIPPER_CLOSED
        } else {
            RobotPose.GRIPPER_OPEN
        }
        return when (action) {
            JogAction.FORWARD -> RobotVelocityCommand(vx = +LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.BACKWARD -> RobotVelocityCommand(vx = -LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.LEFT -> RobotVelocityCommand(vy = +LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.RIGHT -> RobotVelocityCommand(vy = -LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.UP -> RobotVelocityCommand(vz = +LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.DOWN -> RobotVelocityCommand(vz = -LINEAR_VEL_MPS, gripper = safeGripper)
            JogAction.ROTATE_LEFT -> RobotVelocityCommand(
                baseVel = +BASE_VEL_RAD_PER_SEC,
                gripper = safeGripper
            )
            JogAction.ROTATE_RIGHT -> RobotVelocityCommand(
                baseVel = -BASE_VEL_RAD_PER_SEC,
                gripper = safeGripper
            )
        }
    }

    /**
     * Maps relative phone pitch/roll angles (in degrees) while "Hold to Tilt" is held into
     * pure angular velocities (`tiltPitch`, `tiltRoll`) with `vx = vy = vz = baseVel = 0`.
     */
    fun tiltVelocityCommand(relativeTilt: OrientationAngles, gripper: Int): RobotVelocityCommand {
        val safeGripper = if (gripper == RobotPose.GRIPPER_CLOSED) {
            RobotPose.GRIPPER_CLOSED
        } else {
            RobotPose.GRIPPER_OPEN
        }
        return RobotVelocityCommand(
            vx = 0f,
            vy = 0f,
            vz = 0f,
            baseVel = 0f,
            tiltPitch = degToAngularVel(relativeTilt.pitch),
            tiltRoll = degToAngularVel(relativeTilt.roll),
            gripper = safeGripper
        )
    }

    private fun degToAngularVel(angleDeg: Float): Float {
        val mag = abs(angleDeg)
        if (mag <= TILT_DEADZONE_DEG) return 0f
        val effectiveDeg = mag - TILT_DEADZONE_DEG
        return (sign(angleDeg) * effectiveDeg * TILT_GAIN_RAD_PER_DEG)
            .coerceIn(-MAX_TILT_VEL_RAD_PER_SEC, MAX_TILT_VEL_RAD_PER_SEC)
    }

    /**
     * Updates displayed live TCP telemetry from simulator feedback while preserving the local
     * gripper toggle state.
     */
    fun syncPoseFromFeedback(currentPose: RobotPose, feedback: RobotFeedback): RobotPose {
        return currentPose.copy(
            x = feedback.x ?: currentPose.x,
            y = feedback.y ?: currentPose.y,
            z = feedback.z ?: currentPose.z,
            rx = feedback.rx?.let { RobotPose.wrapAngleDeg(it) } ?: currentPose.rx,
            ry = feedback.ry?.let { RobotPose.wrapAngleDeg(it) } ?: currentPose.ry,
            rz = feedback.rz?.let { RobotPose.wrapAngleDeg(it) } ?: currentPose.rz,
            baseAngle = feedback.baseAngle?.coerceIn(
                SafetyValidator.MIN_BASE_ANGLE_DEG,
                SafetyValidator.MAX_BASE_ANGLE_DEG
            ) ?: currentPose.baseAngle
        )
    }
}

/**
 * Pure 6-DOF "Magic Wand" teleoperation math converting visual-inertial hand displacement and
 * rotation rate into smoothed velocity commands for the resolved-rate Jacobian controller.
 */
object WandControlMath {
    const val DEFAULT_SCALE_MM_PER_METER = 1250.0f // 10 cm hand move -> 12.5 cm robot TCP move
    const val DEFAULT_SMOOTHING_ALPHA = 0.45f      // Low-pass filter for tremor suppression
    const val MAX_SINGLE_FRAME_JUMP_M = 0.25f      // Guard against SLAM relocalization teleports
    const val MAX_WAND_LINEAR_VEL_MPS = 0.10f
    const val MAX_WAND_ANGULAR_VEL_RAD = 0.60f
    const val LINEAR_DEADZONE_MPS = 0.008f
    const val ANGULAR_DEADZONE_RAD = 0.04f

    /**
     * Computes gravity-aligned horizontal (userForward, userLeft) unit vectors in the ARCore /
     * camera world frame (+Y up) at the moment the clutch button is pressed.
     */
    fun computeUserHorizontalAxes(anchorCameraQuat: Quaternion): Pair<Vec3, Vec3> {
        val camFwd = anchorCameraQuat.rotate(Vec3(0f, 0f, -1f))
        val fwdHoriz = Vec3(camFwd.x, 0f, camFwd.z)

        val uFwd = if (fwdHoriz.length() >= 0.35f) {
            fwdHoriz.normalizedOrNull() ?: Vec3(0f, 0f, -1f)
        } else {
            val camUp = anchorCameraQuat.rotate(Vec3(0f, 1f, 0f))
            Vec3(camUp.x, 0f, camUp.z).normalizedOrNull()
                ?: fwdHoriz.normalizedOrNull()
                ?: Vec3(0f, 0f, -1f)
        }

        // Right-handed world (+Y up): uLeft = WorldUp(0, 1, 0) x uFwd = (uFwd.z, 0, -uFwd.x)
        val uLeft = Vec3(uFwd.z, 0f, -uFwd.x)
        return Pair(uFwd, uLeft)
    }

    /**
     * Computes cumulative displacement (dForwardMm, dLeftMm, dUpMm) from [anchorSample] to
     * [currentSample] for the HUD telemetry display.
     */
    fun computeRelativeDisplacementMm(
        anchorSample: WandPoseSample,
        currentSample: WandPoseSample,
        scaleMmPerMeter: Float = DEFAULT_SCALE_MM_PER_METER
    ): Vec3 {
        val deltaWorld = currentSample.positionMeters - anchorSample.positionMeters
        val (uFwd, uLeft) = computeUserHorizontalAxes(anchorSample.cameraOrientation)
        return Vec3(
            x = deltaWorld.dot(uFwd) * scaleMmPerMeter,
            y = deltaWorld.dot(uLeft) * scaleMmPerMeter,
            z = deltaWorld.y * scaleMmPerMeter
        )
    }

    /**
     * Converts frame-to-frame wand translation + phone orientation rate into a smoothed
     * [RobotVelocityCommand] for the Jacobian velocity server.
     */
    fun computeVelocityCommand(
        anchorCameraQuat: Quaternion,
        prevSample: WandPoseSample,
        currentSample: WandPoseSample,
        prevPhoneQuat: Quaternion,
        currentPhoneQuat: Quaternion,
        dtSeconds: Float,
        previousCmd: RobotVelocityCommand,
        gripper: Int,
        scaleMmPerMeter: Float = DEFAULT_SCALE_MM_PER_METER,
        smoothingAlpha: Float = DEFAULT_SMOOTHING_ALPHA
    ): RobotVelocityCommand {
        val dt = dtSeconds.coerceIn(0.015f, 0.15f)
        val scale = scaleMmPerMeter / 1000.0f
        val deltaWorld = currentSample.positionMeters - prevSample.positionMeters
        val (uFwd, uLeft) = computeUserHorizontalAxes(anchorCameraQuat)

        val rawVx = (deltaWorld.dot(uFwd) * scale / dt).coerceIn(-MAX_WAND_LINEAR_VEL_MPS, MAX_WAND_LINEAR_VEL_MPS)
        val rawVy = (deltaWorld.dot(uLeft) * scale / dt).coerceIn(-MAX_WAND_LINEAR_VEL_MPS, MAX_WAND_LINEAR_VEL_MPS)
        val rawVz = (deltaWorld.y * scale / dt).coerceIn(-MAX_WAND_LINEAR_VEL_MPS, MAX_WAND_LINEAR_VEL_MPS)

        // Frame-to-frame relative rotation -> axis-angle velocity vector
        val qStep = (currentPhoneQuat * prevPhoneQuat.inverse()).normalized()
        val vecNorm = sqrt(qStep.x * qStep.x + qStep.y * qStep.y + qStep.z * qStep.z)
        var rawRoll = 0f
        var rawPitch = 0f
        if (vecNorm > 1e-5f) {
            val angleRad = (2.0 * atan2(vecNorm.toDouble(), qStep.w.toDouble())).toFloat()
            val omegaMag = angleRad / dt
            rawRoll = ((qStep.y / vecNorm) * omegaMag)
                .coerceIn(-MAX_WAND_ANGULAR_VEL_RAD, MAX_WAND_ANGULAR_VEL_RAD)
            rawPitch = ((qStep.x / vecNorm) * omegaMag)
                .coerceIn(-MAX_WAND_ANGULAR_VEL_RAD, MAX_WAND_ANGULAR_VEL_RAD)
        }

        val alpha = smoothingAlpha.coerceIn(0.1f, 1.0f)
        val vx = applyDeadzone(lerp(previousCmd.vx, rawVx, alpha), LINEAR_DEADZONE_MPS)
        val vy = applyDeadzone(lerp(previousCmd.vy, rawVy, alpha), LINEAR_DEADZONE_MPS)
        val vz = applyDeadzone(lerp(previousCmd.vz, rawVz, alpha), LINEAR_DEADZONE_MPS)
        val tiltRoll = applyDeadzone(lerp(previousCmd.tiltRoll, rawRoll, alpha), ANGULAR_DEADZONE_RAD)
        val tiltPitch = applyDeadzone(lerp(previousCmd.tiltPitch, rawPitch, alpha), ANGULAR_DEADZONE_RAD)

        val safeGripper = if (gripper == RobotPose.GRIPPER_CLOSED) {
            RobotPose.GRIPPER_CLOSED
        } else {
            RobotPose.GRIPPER_OPEN
        }

        return RobotVelocityCommand(
            vx = vx,
            vy = vy,
            vz = vz,
            baseVel = 0f,
            tiltPitch = tiltPitch,
            tiltRoll = tiltRoll,
            gripper = safeGripper
        )
    }

    private fun lerp(a: Float, b: Float, alpha: Float): Float = a + (b - a) * alpha

    private fun applyDeadzone(value: Float, deadzone: Float): Float =
        if (abs(value) < deadzone) 0f else value
}

class TeleopViewModel(application: Application) : AndroidViewModel(application) {

    private val preferences = ConnectionPreferences(application)
    private val udpClient = RobotUdpClient()
    private val sensorManager = OrientationSensorManager(application)

    private val _uiState = MutableStateFlow(
        TeleopUiState(
            ipInput = preferences.getIpAddress(),
            portInput = preferences.getPort().toString(),
            sensorAvailable = sensorManager.isSensorAvailable
        )
    )
    val uiState: StateFlow<TeleopUiState> = _uiState.asStateFlow()

    private val _hapticWarningEvents = MutableSharedFlow<SafetyWarning>(extraBufferCapacity = 4)
    val hapticWarningEvents: SharedFlow<SafetyWarning> = _hapticWarningEvents.asSharedFlow()

    private var latestSnapshot: OrientationSnapshot = OrientationSnapshot()
    private var basePhoneMatrix: FloatArray? = null
    private var latestWandSample: WandPoseSample? = null
    private var wandAnchorSample: WandPoseSample? = null
    private var wandPrevSample: WandPoseSample? = null
    private var wandPrevPhoneQuat: Quaternion? = null
    private var lastWandTimeMs: Long = 0L
    private var jogGuardJob: Job? = null
    private var wandWatchdogJob: Job? = null
    private var lastRemoteWarning: SafetyWarning = SafetyWarning.NONE
    private var lastHapticTimeMs: Long = 0L

    init {
        viewModelScope.launch {
            udpClient.connectionState.collect { connState ->
                val remoteWarning = connState.remoteWarning
                val collisionStarted =
                    remoteWarning.isCollision && !lastRemoteWarning.isCollision
                if (remoteWarning.isWarning && remoteWarning != lastRemoteWarning) {
                    emitWarningHaptic(remoteWarning, force = true)
                }
                lastRemoteWarning = remoteWarning

                val feedback = connState.lastFeedback
                _uiState.update { state ->
                    val syncedPose = if (feedback != null) {
                        TeleopControlMath.syncPoseFromFeedback(state.pose, feedback)
                    } else {
                        state.pose
                    }
                    state.copy(
                        connectionState = connState,
                        pose = syncedPose
                    )
                }

                if (collisionStarted) {
                    haltAllVelocityMotion()
                }
            }
        }

        viewModelScope.launch {
            sensorManager.orientation.collect { snapshot ->
                onSensorSnapshotChanged(snapshot)
            }
        }
    }

    fun startSensors() {
        sensorManager.startListening()
    }

    fun stopSensors() {
        stopAllHoldActions()
        sensorManager.stopListening()
    }

    fun stopAllHoldActions() {
        onTiltHeadReleased()
        onWandMoveReleased()
        stopJogging()
    }

    fun onSelectTab(tab: AppControlTab) {
        if (_uiState.value.selectedTab == tab) return
        stopAllHoldActions()
        _uiState.update {
            it.copy(
                selectedTab = tab,
                localWarning = SafetyWarning.NONE
            )
        }
    }

    fun onIpChanged(newIp: String) {
        _uiState.update { it.copy(ipInput = newIp) }
        preferences.setIpAddress(newIp.trim())
    }

    fun onPortChanged(newPort: String) {
        val filtered = newPort.filter { it.isDigit() }.take(5)
        _uiState.update { it.copy(portInput = filtered) }
        filtered.toIntOrNull()?.takeIf { it in 1..65535 }?.let { validPort ->
            preferences.setPort(validPort)
        }
    }

    fun onToggleConnection() {
        val state = _uiState.value
        if (state.connectionState.isActive) {
            stopAllHoldActions()
            udpClient.stopStreaming()
        } else {
            val host = state.ipInput.trim()
            val port = state.portInput.toIntOrNull() ?: -1
            if (host.isNotEmpty()) {
                preferences.setIpAddress(host)
            }
            if (port in 1..65535) {
                preferences.setPort(port)
            }
            udpClient.startStreaming(
                host = host,
                port = port,
                commandProvider = { _uiState.value.velocityCommand }
            )
        }
    }

    fun onJogStart(action: JogAction) {
        jogGuardJob?.cancel()
        applyJogVelocity(action)
        jogGuardJob = viewModelScope.launch {
            while (isActive) {
                delay(JOG_GUARD_INTERVAL_MS.milliseconds)
                applyJogVelocity(action)
            }
        }
    }

    fun onJogStop(action: JogAction) {
        if (_uiState.value.activeJog != action) return
        stopJogging()
    }

    private fun applyJogVelocity(action: JogAction) {
        var commandToSend = RobotVelocityCommand()
        var triggeredWarning = SafetyWarning.NONE
        var warningChanged = false

        _uiState.update { state ->
            val rawCmd = TeleopControlMath.jogVelocityCommand(action, state.pose.gripper)
            val checked = SafetyValidator.validateVelocityCommand(rawCmd, state.pose)
            commandToSend = checked.command
            triggeredWarning = checked.warning
            warningChanged = checked.warning.isWarning && checked.warning != state.localWarning
            state.copy(
                activeJog = action,
                velocityCommand = checked.command,
                localWarning = checked.warning
            )
        }

        udpClient.sendImmediate(commandToSend)
        if (triggeredWarning.isWarning) {
            emitWarningHaptic(triggeredWarning, force = warningChanged)
        }
    }

    private fun stopJogging() {
        jogGuardJob?.cancel()
        jogGuardJob = null
        var zeroCmd: RobotVelocityCommand? = null
        _uiState.update { state ->
            val cleared = state.velocityCommand.zeroedVelocities()
            zeroCmd = cleared
            state.copy(
                activeJog = null,
                velocityCommand = cleared,
                localWarning = SafetyWarning.NONE
            )
        }
        zeroCmd?.let { udpClient.sendImmediate(it) }
    }

    private fun haltAllVelocityMotion() {
        jogGuardJob?.cancel()
        jogGuardJob = null
        wandWatchdogJob?.cancel()
        wandWatchdogJob = null
        basePhoneMatrix = null
        wandAnchorSample = null
        wandPrevSample = null
        wandPrevPhoneQuat = null

        var zeroCmd: RobotVelocityCommand? = null
        _uiState.update { state ->
            val cleared = state.velocityCommand.zeroedVelocities()
            zeroCmd = cleared
            state.copy(
                activeJog = null,
                isTiltHeadHeld = false,
                isWandMoveHeld = false,
                wandDeltaMm = Vec3.ZERO,
                velocityCommand = cleared,
                localWarning = SafetyWarning.NONE
            )
        }
        zeroCmd?.let { udpClient.sendImmediate(it) }
    }

    fun onToggleGripper() {
        var updatedCmd: RobotVelocityCommand? = null
        _uiState.update { state ->
            val nextGripper = if (state.pose.gripper == RobotPose.GRIPPER_OPEN) {
                RobotPose.GRIPPER_CLOSED
            } else {
                RobotPose.GRIPPER_OPEN
            }
            val nextCmd = state.velocityCommand.copy(gripper = nextGripper)
            updatedCmd = nextCmd
            state.copy(
                pose = state.pose.copy(gripper = nextGripper),
                velocityCommand = nextCmd
            )
        }
        updatedCmd?.let { udpClient.sendImmediate(it) }
    }

    fun onResetPose() {
        jogGuardJob?.cancel()
        jogGuardJob = null
        wandWatchdogJob?.cancel()
        wandWatchdogJob = null
        udpClient.clearRemoteWarning()
        val currentGripper = _uiState.value.pose.gripper
        val resetCmd = RobotVelocityCommand(gripper = currentGripper)
        val resetPose = RobotPose.HOME.copy(gripper = currentGripper)
        _uiState.update { state ->
            if (state.isTiltHeadHeld) {
                basePhoneMatrix = if (latestSnapshot.hasReading) {
                    latestSnapshot.rotationMatrix.copyOf()
                } else {
                    null
                }
            }
            state.copy(
                pose = resetPose,
                velocityCommand = resetCmd,
                activeJog = null,
                localWarning = SafetyWarning.NONE
            )
        }
        udpClient.sendImmediate(resetCmd, reset = true)
    }

    fun onTiltHeadPressed() {
        basePhoneMatrix = if (latestSnapshot.hasReading) {
            latestSnapshot.rotationMatrix.copyOf()
        } else {
            null
        }
        _uiState.update { state ->
            state.copy(
                isTiltHeadHeld = true,
                velocityCommand = state.velocityCommand.zeroedVelocities()
            )
        }
    }

    fun onTiltHeadReleased() {
        basePhoneMatrix = null
        if (!_uiState.value.isTiltHeadHeld) return
        var zeroCmd: RobotVelocityCommand? = null
        _uiState.update { state ->
            val cleared = state.velocityCommand.zeroedVelocities()
            zeroCmd = cleared
            state.copy(
                isTiltHeadHeld = false,
                velocityCommand = cleared
            )
        }
        zeroCmd?.let { udpClient.sendImmediate(it) }
    }

    fun onWandMovePressed() {
        val sample = latestWandSample
        if (sample != null && sample.trackingState == WandTrackingState.TRACKING) {
            wandAnchorSample = sample
            wandPrevSample = sample
            wandPrevPhoneQuat = if (latestSnapshot.hasReading) {
                latestSnapshot.quaternion
            } else {
                sample.cameraOrientation
            }
            lastWandTimeMs = SystemClock.elapsedRealtime()
        } else {
            wandAnchorSample = null
            wandPrevSample = null
            wandPrevPhoneQuat = null
            lastWandTimeMs = 0L
        }
        _uiState.update { state ->
            state.copy(
                isWandMoveHeld = true,
                wandDeltaMm = Vec3.ZERO,
                velocityCommand = state.velocityCommand.zeroedVelocities()
            )
        }
        startWandWatchdog()
    }

    fun onWandMoveReleased() {
        wandWatchdogJob?.cancel()
        wandWatchdogJob = null
        wandAnchorSample = null
        wandPrevSample = null
        wandPrevPhoneQuat = null
        lastWandTimeMs = 0L
        if (!_uiState.value.isWandMoveHeld) return
        var zeroCmd: RobotVelocityCommand? = null
        _uiState.update { state ->
            val cleared = state.velocityCommand.zeroedVelocities()
            zeroCmd = cleared
            state.copy(
                isWandMoveHeld = false,
                wandDeltaMm = Vec3.ZERO,
                velocityCommand = cleared,
                localWarning = SafetyWarning.NONE
            )
        }
        zeroCmd?.let { udpClient.sendImmediate(it) }
    }

    private fun startWandWatchdog() {
        wandWatchdogJob?.cancel()
        wandWatchdogJob = viewModelScope.launch {
            while (isActive) {
                delay(WAND_WATCHDOG_MS.milliseconds)
                val now = SystemClock.elapsedRealtime()
                if (_uiState.value.isWandMoveHeld &&
                    lastWandTimeMs > 0L &&
                    now - lastWandTimeMs > WAND_WATCHDOG_MS
                ) {
                    _uiState.update { state ->
                        state.copy(velocityCommand = state.velocityCommand.zeroedVelocities())
                    }
                }
            }
        }
    }

    fun onWandPermissionState(granted: Boolean) {
        if (!granted) {
            onWandMoveReleased()
            _uiState.update {
                it.copy(wandTrackingState = WandTrackingState.PERMISSION_REQUIRED)
            }
        } else if (_uiState.value.wandTrackingState == WandTrackingState.PERMISSION_REQUIRED) {
            _uiState.update {
                it.copy(wandTrackingState = WandTrackingState.INITIALIZING)
            }
        }
    }

    fun onWandPoseSample(sample: WandPoseSample) {
        viewModelScope.launch {
            handleWandPoseSampleOnMain(sample)
        }
    }

    private fun handleWandPoseSampleOnMain(sample: WandPoseSample) {
        latestWandSample = sample
        val state = _uiState.value
        if (state.selectedTab != AppControlTab.MAGIC_WAND) return

        if (!state.isWandMoveHeld) {
            if (state.wandTrackingState != sample.trackingState || state.wandBackend != sample.backend) {
                _uiState.update {
                    it.copy(
                        wandTrackingState = sample.trackingState,
                        wandBackend = sample.backend
                    )
                }
            }
            return
        }

        if (sample.trackingState != WandTrackingState.TRACKING) {
            wandAnchorSample = null
            wandPrevSample = null
            wandPrevPhoneQuat = null
            lastWandTimeMs = 0L
            _uiState.update { current ->
                current.copy(
                    wandTrackingState = sample.trackingState,
                    wandBackend = sample.backend,
                    velocityCommand = current.velocityCommand.zeroedVelocities()
                )
            }
            return
        }

        val currentPhoneQuat = if (latestSnapshot.hasReading) {
            latestSnapshot.quaternion
        } else {
            sample.cameraOrientation
        }

        val nowMs = SystemClock.elapsedRealtime()
        val prevSample = wandPrevSample
        val prevPhoneQuat = wandPrevPhoneQuat
        val anchorSample = wandAnchorSample

        val jumpedTooFar = prevSample != null &&
            (sample.positionMeters - prevSample.positionMeters).length() > WandControlMath.MAX_SINGLE_FRAME_JUMP_M

        if (anchorSample == null || prevSample == null || prevPhoneQuat == null || jumpedTooFar) {
            wandAnchorSample = sample
            wandPrevSample = sample
            wandPrevPhoneQuat = currentPhoneQuat
            lastWandTimeMs = nowMs
            _uiState.update { current ->
                current.copy(
                    wandTrackingState = sample.trackingState,
                    wandBackend = sample.backend,
                    wandDeltaMm = Vec3.ZERO,
                    velocityCommand = current.velocityCommand.zeroedVelocities()
                )
            }
            return
        }

        val dtSeconds = ((nowMs - lastWandTimeMs).coerceAtLeast(15L)) / 1000.0f
        lastWandTimeMs = nowMs
        wandPrevSample = sample
        wandPrevPhoneQuat = currentPhoneQuat

        val dispMm = WandControlMath.computeRelativeDisplacementMm(anchorSample, sample)
        var triggeredWarning = SafetyWarning.NONE
        var warningChanged = false

        _uiState.update { current ->
            val rawCmd = WandControlMath.computeVelocityCommand(
                anchorCameraQuat = anchorSample.cameraOrientation,
                prevSample = prevSample,
                currentSample = sample,
                prevPhoneQuat = prevPhoneQuat,
                currentPhoneQuat = currentPhoneQuat,
                dtSeconds = dtSeconds,
                previousCmd = current.velocityCommand,
                gripper = current.pose.gripper
            )
            val checked = SafetyValidator.validateVelocityCommand(rawCmd, current.pose)
            triggeredWarning = checked.warning
            warningChanged = checked.warning.isWarning && checked.warning != current.localWarning
            current.copy(
                velocityCommand = checked.command,
                wandTrackingState = sample.trackingState,
                wandBackend = sample.backend,
                wandDeltaMm = dispMm,
                localWarning = checked.warning
            )
        }

        if (triggeredWarning.isWarning) {
            emitWarningHaptic(triggeredWarning, force = warningChanged)
        }
    }

    private fun onSensorSnapshotChanged(snapshot: OrientationSnapshot) {
        latestSnapshot = snapshot
        _uiState.update { state ->
            if (!state.isTiltHeadHeld || !snapshot.hasReading) {
                return@update state.copy(currentOrientation = snapshot.angles)
            }

            val refMatrix = basePhoneMatrix
            if (refMatrix == null) {
                basePhoneMatrix = snapshot.rotationMatrix.copyOf()
                return@update state.copy(currentOrientation = snapshot.angles)
            }

            val relativeAngles = OrientationSensorManager.computeRelativeAngles(
                baseMatrix = refMatrix,
                currentMatrix = snapshot.rotationMatrix
            )
            val tiltCmd = TeleopControlMath.tiltVelocityCommand(
                relativeTilt = relativeAngles,
                gripper = state.pose.gripper
            )

            state.copy(
                currentOrientation = snapshot.angles,
                velocityCommand = tiltCmd
            )
        }
    }

    private fun emitWarningHaptic(warning: SafetyWarning, force: Boolean) {
        val now = SystemClock.elapsedRealtime()
        if (force || now - lastHapticTimeMs >= HAPTIC_THROTTLE_MS) {
            lastHapticTimeMs = now
            _hapticWarningEvents.tryEmit(warning)
        }
    }

    override fun onCleared() {
        super.onCleared()
        jogGuardJob?.cancel()
        wandWatchdogJob?.cancel()
        sensorManager.stopListening()
        udpClient.close()
    }

    companion object {
        private const val JOG_GUARD_INTERVAL_MS = 50L // 20Hz
        private const val WAND_WATCHDOG_MS = 160L
        private const val HAPTIC_THROTTLE_MS = 450L
    }
}
