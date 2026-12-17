package com.example.mycobot320controller.ui

import androidx.compose.animation.animateColorAsState
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.PaddingValues
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.OutlinedTextField
import androidx.compose.material3.SegmentedButton
import androidx.compose.material3.SegmentedButtonDefaults
import androidx.compose.material3.SingleChoiceSegmentedButtonRow
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.getValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.hapticfeedback.HapticFeedbackType
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalHapticFeedback
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.tooling.preview.Preview
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import com.example.mycobot320controller.TeleopUiState
import com.example.mycobot320controller.model.AppControlTab
import com.example.mycobot320controller.model.ControlMode
import com.example.mycobot320controller.model.JogAction
import com.example.mycobot320controller.model.RobotPose
import com.example.mycobot320controller.model.SafetyWarning
import com.example.mycobot320controller.model.WandPoseSample
import com.example.mycobot320controller.model.WandTrackingBackend
import com.example.mycobot320controller.model.WandTrackingState
import com.example.mycobot320controller.network.UdpConnectionState
import com.example.mycobot320controller.ui.theme.MyCobot320ControllerTheme
import java.util.Locale
import kotlin.math.abs

private val StatusGreen = Color(0xFF2E7D32)
private val StatusRed = Color(0xFFC62828)
private val StatusAmber = Color(0xFFEF6C00)
private val BaseAccent = Color(0xFF00695C)

@Composable
fun TeleopScreen(
    uiState: TeleopUiState,
    onIpChanged: (String) -> Unit,
    onPortChanged: (String) -> Unit,
    onToggleConnection: () -> Unit,
    onSelectTab: (AppControlTab) -> Unit,
    onJogStart: (JogAction) -> Unit,
    onJogStop: (JogAction) -> Unit,
    onToggleGripper: () -> Unit,
    onResetPose: () -> Unit,
    onTiltHeadPressed: () -> Unit,
    onTiltHeadReleased: () -> Unit,
    onWandMovePressed: () -> Unit,
    onWandMoveReleased: () -> Unit,
    onWandPoseSample: (WandPoseSample) -> Unit,
    onWandPermissionState: (Boolean) -> Unit,
    onStopAllHolds: () -> Unit,
    modifier: Modifier = Modifier
) {
    val haptics = LocalHapticFeedback.current

    DisposableEffect(Unit) {
        onDispose { onStopAllHolds() }
    }

    Column(
        modifier = modifier
            .fillMaxSize()
            .padding(horizontal = 12.dp, vertical = 8.dp),
        verticalArrangement = Arrangement.spacedBy(8.dp)
    ) {
        // TOP: Compact IP/Port bar + Mode Switcher + Safety Status Banner
        CompactConnectionBar(
            ipInput = uiState.ipInput,
            portInput = uiState.portInput,
            connectionState = uiState.connectionState,
            onIpChanged = onIpChanged,
            onPortChanged = onPortChanged,
            onToggleConnection = onToggleConnection
        )

        ModeTabSwitcher(
            selectedTab = uiState.selectedTab,
            onSelectTab = onSelectTab
        )

        SafetyStatusBanner(
            warning = uiState.activeWarning,
            isRemoteWarning = uiState.isRemoteWarningActive
        )

        when (uiState.selectedTab) {
            AppControlTab.MANUAL -> {
                LiveTelemetryCard(pose = uiState.pose)

                // MIDDLE: Left D-Pad (Forward/Backward/Left/Right) + Right Up/Down & Base Rotate
                Row(
                    modifier = Modifier
                        .fillMaxWidth()
                        .weight(1f),
                    horizontalArrangement = Arrangement.spacedBy(10.dp)
                ) {
                    CartesianDPadCard(
                        activeJog = uiState.activeJog,
                        onJogStart = { action ->
                            haptics.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                            onJogStart(action)
                        },
                        onJogStop = onJogStop,
                        modifier = Modifier
                            .weight(1.15f)
                            .fillMaxHeight()
                    )

                    VerticalAndBaseControlsCard(
                        activeJog = uiState.activeJog,
                        onJogStart = { action ->
                            haptics.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                            onJogStart(action)
                        },
                        onJogStop = onJogStop,
                        modifier = Modifier
                            .weight(0.95f)
                            .fillMaxHeight()
                    )
                }

                // BOTTOM: Gripper toggle, Hold to Tilt Head, and Reset
                BottomActionBar(
                    gripperState = uiState.pose.gripper,
                    isTiltHeadHeld = uiState.isTiltHeadHeld,
                    sensorAvailable = uiState.sensorAvailable,
                    onToggleGripper = {
                        haptics.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                        onToggleGripper()
                    },
                    onResetPose = {
                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                        onResetPose()
                    },
                    onTiltHeadPressed = {
                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                        onTiltHeadPressed()
                    },
                    onTiltHeadReleased = onTiltHeadReleased
                )
            }

            AppControlTab.MAGIC_WAND -> {
                MagicWandContent(
                    pose = uiState.pose,
                    isWandMoveHeld = uiState.isWandMoveHeld,
                    trackingState = uiState.wandTrackingState,
                    trackingBackend = uiState.wandBackend,
                    wandDeltaMm = uiState.wandDeltaMm,
                    onWandMovePressed = {
                        haptics.performHapticFeedback(HapticFeedbackType.LongPress)
                        onWandMovePressed()
                    },
                    onWandMoveReleased = onWandMoveReleased,
                    onToggleGripper = {
                        haptics.performHapticFeedback(HapticFeedbackType.TextHandleMove)
                        onToggleGripper()
                    },
                    onWandPoseSample = onWandPoseSample,
                    onWandPermissionState = onWandPermissionState,
                    modifier = Modifier.weight(1f)
                )
            }
        }
    }
}

@Composable
private fun ModeTabSwitcher(
    selectedTab: AppControlTab,
    onSelectTab: (AppControlTab) -> Unit
) {
    val tabs = AppControlTab.entries
    SingleChoiceSegmentedButtonRow(modifier = Modifier.fillMaxWidth()) {
        tabs.forEachIndexed { index, tab ->
            SegmentedButton(
                selected = selectedTab == tab,
                onClick = { onSelectTab(tab) },
                shape = SegmentedButtonDefaults.itemShape(index = index, count = tabs.size),
                label = {
                    Text(
                        text = tab.label,
                        fontWeight = if (selectedTab == tab) FontWeight.Bold else FontWeight.Medium,
                        maxLines = 1
                    )
                }
            )
        }
    }
}

@Composable
private fun CompactConnectionBar(
    ipInput: String,
    portInput: String,
    connectionState: UdpConnectionState,
    onIpChanged: (String) -> Unit,
    onPortChanged: (String) -> Unit,
    onToggleConnection: () -> Unit
) {
    val statusColor by animateColorAsState(
        targetValue = when {
            connectionState.isActive -> StatusGreen
            connectionState.lastError != null -> StatusRed
            else -> MaterialTheme.colorScheme.outline
        },
        label = "connStatusColor"
    )

    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceContainerLow)
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 10.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Text(
                    text = "myCobot 320 M5",
                    style = MaterialTheme.typography.titleSmall,
                    fontWeight = FontWeight.Bold
                )
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(5.dp)
                ) {
                    Box(
                        modifier = Modifier
                            .size(8.dp)
                            .clip(CircleShape)
                            .background(statusColor)
                    )
                    Text(
                        text = when {
                            connectionState.isActive -> "UDP 20Hz • ${connectionState.packetsSent} pkt"
                            connectionState.lastError != null -> "ERROR"
                            else -> "DISCONNECTED"
                        },
                        style = MaterialTheme.typography.labelSmall,
                        fontWeight = FontWeight.SemiBold,
                        color = statusColor
                    )
                }
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp),
                verticalAlignment = Alignment.CenterVertically
            ) {
                OutlinedTextField(
                    value = ipInput,
                    onValueChange = onIpChanged,
                    label = { Text("IP", style = MaterialTheme.typography.labelSmall) },
                    singleLine = true,
                    enabled = !connectionState.isActive,
                    textStyle = MaterialTheme.typography.bodySmall.copy(fontFamily = FontFamily.Monospace),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Ascii),
                    modifier = Modifier.weight(1.7f)
                )
                OutlinedTextField(
                    value = portInput,
                    onValueChange = onPortChanged,
                    label = { Text("Port", style = MaterialTheme.typography.labelSmall) },
                    singleLine = true,
                    enabled = !connectionState.isActive,
                    textStyle = MaterialTheme.typography.bodySmall.copy(fontFamily = FontFamily.Monospace),
                    keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                    modifier = Modifier.weight(0.85f)
                )
                Button(
                    onClick = onToggleConnection,
                    contentPadding = PaddingValues(horizontal = 12.dp, vertical = 0.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (connectionState.isActive) StatusRed else MaterialTheme.colorScheme.primary
                    ),
                    modifier = Modifier.height(50.dp)
                ) {
                    Text(
                        text = if (connectionState.isActive) "Stop" else "Connect",
                        style = MaterialTheme.typography.labelLarge,
                        maxLines = 1,
                        overflow = TextOverflow.Clip
                    )
                }
            }

            if (connectionState.lastError != null) {
                Text(
                    text = connectionState.lastError,
                    style = MaterialTheme.typography.labelSmall,
                    color = StatusRed,
                    maxLines = 1,
                    overflow = TextOverflow.Ellipsis
                )
            }
        }
    }
}

@Composable
private fun LiveTelemetryCard(pose: RobotPose) {
    Card(
        modifier = Modifier.fillMaxWidth(),
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceContainer)
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 10.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Text(
                    text = "Live Telemetry",
                    style = MaterialTheme.typography.labelLarge,
                    fontWeight = FontWeight.SemiBold
                )
                Text(
                    text = "MODE: ${pose.controlMode.wireValue.uppercase()}",
                    style = MaterialTheme.typography.labelSmall,
                    fontFamily = FontFamily.Monospace,
                    fontWeight = FontWeight.Bold,
                    color = if (pose.controlMode == ControlMode.BASE_ROTATE) BaseAccent else MaterialTheme.colorScheme.primary
                )
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                TelemetryCell("X mm", formatTelemetry(pose.x), Modifier.weight(1f))
                TelemetryCell("Y mm", formatTelemetry(pose.y), Modifier.weight(1f))
                TelemetryCell("Z mm", formatTelemetry(pose.z), Modifier.weight(1f))
                TelemetryCell(
                    label = "Base°",
                    value = formatTelemetry(pose.baseAngle),
                    modifier = Modifier.weight(1f),
                    highlight = pose.controlMode == ControlMode.BASE_ROTATE
                )
            }

            Row(
                modifier = Modifier.fillMaxWidth(),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                TelemetryCell("Rx°", formatTelemetry(pose.rx), Modifier.weight(1f))
                TelemetryCell("Ry°", formatTelemetry(pose.ry), Modifier.weight(1f))
                TelemetryCell("Rz°", formatTelemetry(pose.rz), Modifier.weight(1f))
            }
        }
    }
}

@Composable
private fun TelemetryCell(
    label: String,
    value: String,
    modifier: Modifier = Modifier,
    highlight: Boolean = false
) {
    Surface(
        shape = RoundedCornerShape(8.dp),
        color = if (highlight) BaseAccent.copy(alpha = 0.14f) else MaterialTheme.colorScheme.surface,
        modifier = modifier
    ) {
        Column(
            modifier = Modifier.padding(horizontal = 6.dp, vertical = 5.dp),
            horizontalAlignment = Alignment.CenterHorizontally
        ) {
            Text(
                text = label,
                style = MaterialTheme.typography.labelSmall,
                color = MaterialTheme.colorScheme.onSurfaceVariant,
                maxLines = 1
            )
            Text(
                text = value,
                style = MaterialTheme.typography.bodyMedium,
                fontFamily = FontFamily.Monospace,
                fontWeight = FontWeight.Bold,
                maxLines = 1
            )
        }
    }
}

@Composable
private fun SafetyStatusBanner(
    warning: SafetyWarning,
    isRemoteWarning: Boolean
) {
    val isWarning = warning.isWarning
    val containerColor by animateColorAsState(
        targetValue = if (isWarning) StatusRed else StatusGreen,
        label = "safetyBannerColor"
    )
    val prefix = if (isRemoteWarning) "SERVER" else "LOCAL"

    Surface(
        shape = RoundedCornerShape(10.dp),
        color = containerColor,
        modifier = Modifier.fillMaxWidth()
    ) {
        Row(
            modifier = Modifier
                .fillMaxWidth()
                .padding(horizontal = 14.dp, vertical = 8.dp),
            horizontalArrangement = Arrangement.Center,
            verticalAlignment = Alignment.CenterVertically
        ) {
            Text(
                text = if (isWarning) "⚠ $prefix: ${warning.displayText}" else "● SAFE — WORKSPACE NOMINAL",
                style = MaterialTheme.typography.labelLarge,
                fontWeight = FontWeight.ExtraBold,
                color = Color.White,
                maxLines = 1,
                overflow = TextOverflow.Ellipsis
            )
        }
    }
}

@Composable
private fun CartesianDPadCard(
    activeJog: JogAction?,
    onJogStart: (JogAction) -> Unit,
    onJogStop: (JogAction) -> Unit,
    modifier: Modifier = Modifier
) {
    Card(
        modifier = modifier,
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceContainerLow)
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Text(
                text = "Head Move (50 mm/s)",
                style = MaterialTheme.typography.labelMedium,
                fontWeight = FontWeight.SemiBold,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )

            // Row 1: Forward (local +X)
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Spacer(modifier = Modifier.weight(0.5f))
                HoldJogButton(
                    title = "▲",
                    subtitle = "Fwd",
                    isActive = activeJog == JogAction.FORWARD,
                    accentColor = MaterialTheme.colorScheme.primary,
                    onStart = { onJogStart(JogAction.FORWARD) },
                    onStop = { onJogStop(JogAction.FORWARD) },
                    modifier = Modifier
                        .weight(1.4f)
                        .fillMaxHeight()
                )
                Spacer(modifier = Modifier.weight(0.5f))
            }

            // Row 2: Left (local +Y) & Right (local -Y)
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                HoldJogButton(
                    title = "◀",
                    subtitle = "Left",
                    isActive = activeJog == JogAction.LEFT,
                    accentColor = MaterialTheme.colorScheme.primary,
                    onStart = { onJogStart(JogAction.LEFT) },
                    onStop = { onJogStop(JogAction.LEFT) },
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                )
                HoldJogButton(
                    title = "▶",
                    subtitle = "Right",
                    isActive = activeJog == JogAction.RIGHT,
                    accentColor = MaterialTheme.colorScheme.primary,
                    onStart = { onJogStart(JogAction.RIGHT) },
                    onStop = { onJogStop(JogAction.RIGHT) },
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                )
            }

            // Row 3: Backward (local -X)
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                Spacer(modifier = Modifier.weight(0.5f))
                HoldJogButton(
                    title = "▼",
                    subtitle = "Back",
                    isActive = activeJog == JogAction.BACKWARD,
                    accentColor = MaterialTheme.colorScheme.primary,
                    onStart = { onJogStart(JogAction.BACKWARD) },
                    onStop = { onJogStop(JogAction.BACKWARD) },
                    modifier = Modifier
                        .weight(1.4f)
                        .fillMaxHeight()
                )
                Spacer(modifier = Modifier.weight(0.5f))
            }
        }
    }
}

@Composable
private fun VerticalAndBaseControlsCard(
    activeJog: JogAction?,
    onJogStart: (JogAction) -> Unit,
    onJogStop: (JogAction) -> Unit,
    modifier: Modifier = Modifier
) {
    Card(
        modifier = modifier,
        colors = CardDefaults.cardColors(containerColor = MaterialTheme.colorScheme.surfaceContainerLow)
    ) {
        Column(
            modifier = Modifier
                .fillMaxSize()
                .padding(10.dp),
            verticalArrangement = Arrangement.spacedBy(6.dp)
        ) {
            Text(
                text = "Height Z (50 mm/s)",
                style = MaterialTheme.typography.labelMedium,
                fontWeight = FontWeight.SemiBold,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )

            HoldJogButton(
                title = "▲ UP",
                subtitle = "+Z",
                isActive = activeJog == JogAction.UP,
                accentColor = MaterialTheme.colorScheme.primary,
                onStart = { onJogStart(JogAction.UP) },
                onStop = { onJogStop(JogAction.UP) },
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f)
            )

            HoldJogButton(
                title = "▼ DOWN",
                subtitle = "-Z",
                isActive = activeJog == JogAction.DOWN,
                accentColor = MaterialTheme.colorScheme.primary,
                onStart = { onJogStart(JogAction.DOWN) },
                onStop = { onJogStop(JogAction.DOWN) },
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f)
            )

            Spacer(modifier = Modifier.height(2.dp))

            Text(
                text = "Base Joint 1 (0.5 rad/s)",
                style = MaterialTheme.typography.labelMedium,
                fontWeight = FontWeight.SemiBold,
                color = MaterialTheme.colorScheme.onSurfaceVariant
            )

            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .weight(1f),
                horizontalArrangement = Arrangement.spacedBy(6.dp)
            ) {
                HoldJogButton(
                    title = "↺",
                    subtitle = "Rot L",
                    isActive = activeJog == JogAction.ROTATE_LEFT,
                    accentColor = BaseAccent,
                    onStart = { onJogStart(JogAction.ROTATE_LEFT) },
                    onStop = { onJogStop(JogAction.ROTATE_LEFT) },
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                )
                HoldJogButton(
                    title = "↻",
                    subtitle = "Rot R",
                    isActive = activeJog == JogAction.ROTATE_RIGHT,
                    accentColor = BaseAccent,
                    onStart = { onJogStart(JogAction.ROTATE_RIGHT) },
                    onStop = { onJogStop(JogAction.ROTATE_RIGHT) },
                    modifier = Modifier
                        .weight(1f)
                        .fillMaxHeight()
                )
            }
        }
    }
}

@Composable
private fun HoldJogButton(
    title: String,
    subtitle: String,
    isActive: Boolean,
    accentColor: Color,
    onStart: () -> Unit,
    onStop: () -> Unit,
    modifier: Modifier = Modifier
) {
    val bgColor by animateColorAsState(
        targetValue = if (isActive) accentColor else MaterialTheme.colorScheme.surface,
        label = "jogBgColor"
    )
    val textColor = if (isActive) Color.White else MaterialTheme.colorScheme.onSurface
    val borderColor = if (isActive) accentColor else MaterialTheme.colorScheme.outlineVariant

    Box(
        modifier = modifier
            .clip(RoundedCornerShape(12.dp))
            .background(bgColor)
            .border(1.5.dp, borderColor, RoundedCornerShape(12.dp))
            .pointerInput(title, subtitle) {
                awaitEachGesture {
                    awaitFirstDown(requireUnconsumed = false)
                    onStart()
                    try {
                        waitForUpOrCancellation()
                    } finally {
                        onStop()
                    }
                }
            },
        contentAlignment = Alignment.Center
    ) {
        Column(
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.Center,
            modifier = Modifier.padding(horizontal = 4.dp, vertical = 2.dp)
        ) {
            Text(
                text = title,
                fontSize = 16.sp,
                fontWeight = FontWeight.ExtraBold,
                color = textColor,
                textAlign = TextAlign.Center,
                maxLines = 1
            )
            Text(
                text = subtitle,
                style = MaterialTheme.typography.labelSmall,
                fontWeight = FontWeight.Medium,
                color = if (isActive) Color.White.copy(alpha = 0.9f) else MaterialTheme.colorScheme.onSurfaceVariant,
                textAlign = TextAlign.Center,
                maxLines = 1
            )
        }
    }
}

@Composable
private fun BottomActionBar(
    gripperState: Int,
    isTiltHeadHeld: Boolean,
    sensorAvailable: Boolean,
    onToggleGripper: () -> Unit,
    onResetPose: () -> Unit,
    onTiltHeadPressed: () -> Unit,
    onTiltHeadReleased: () -> Unit
) {
    val isGripperClosed = gripperState == RobotPose.GRIPPER_CLOSED
    val gripperColor by animateColorAsState(
        targetValue = if (isGripperClosed) StatusRed else StatusGreen,
        label = "gripperColor"
    )

    val tiltBgColor by animateColorAsState(
        targetValue = when {
            !sensorAvailable -> MaterialTheme.colorScheme.surfaceVariant
            isTiltHeadHeld -> StatusAmber
            else -> MaterialTheme.colorScheme.primary
        },
        label = "tiltHeadBg"
    )

    Column(verticalArrangement = Arrangement.spacedBy(8.dp)) {
        Row(
            modifier = Modifier.fillMaxWidth(),
            horizontalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            Button(
                onClick = onToggleGripper,
                colors = ButtonDefaults.buttonColors(
                    containerColor = gripperColor,
                    contentColor = Color.White
                ),
                shape = RoundedCornerShape(12.dp),
                modifier = Modifier
                    .weight(1.35f)
                    .height(48.dp)
            ) {
                Text(
                    text = if (isGripperClosed) "GRIPPER: CLOSED" else "GRIPPER: OPEN",
                    fontWeight = FontWeight.Bold,
                    maxLines = 1
                )
            }

            OutlinedButton(
                onClick = onResetPose,
                shape = RoundedCornerShape(12.dp),
                modifier = Modifier
                    .weight(1f)
                    .height(48.dp)
            ) {
                Text(
                    text = "Reset Pose",
                    fontWeight = FontWeight.SemiBold,
                    maxLines = 1
                )
            }
        }

        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(64.dp)
                .clip(RoundedCornerShape(14.dp))
                .background(tiltBgColor)
                .then(
                    if (sensorAvailable) {
                        Modifier.pointerInput(Unit) {
                            awaitEachGesture {
                                awaitFirstDown(requireUnconsumed = false)
                                onTiltHeadPressed()
                                try {
                                    waitForUpOrCancellation()
                                } finally {
                                    onTiltHeadReleased()
                                }
                            }
                        }
                    } else {
                        Modifier
                    }
                ),
            contentAlignment = Alignment.Center
        ) {
            Column(horizontalAlignment = Alignment.CenterHorizontally) {
                Text(
                    text = if (isTiltHeadHeld) "TILTING HEAD (Rx, Ry, Rz)" else "HOLD TO TILT HEAD",
                    style = MaterialTheme.typography.titleSmall,
                    fontWeight = FontWeight.ExtraBold,
                    color = if (sensorAvailable) Color.White else MaterialTheme.colorScheme.onSurfaceVariant
                )
                Text(
                    text = when {
                        !sensorAvailable -> "Rotation Vector sensor unavailable"
                        isTiltHeadHeld -> "Release to lock head orientation"
                        else -> "Dead-Man Switch • Calibrates zero on press"
                    },
                    style = MaterialTheme.typography.labelSmall,
                    color = if (sensorAvailable) {
                        Color.White.copy(alpha = 0.9f)
                    } else {
                        MaterialTheme.colorScheme.onSurfaceVariant
                    }
                )
            }
        }
    }
}

private fun formatTelemetry(value: Float): String {
    val clean = if (abs(value) < 0.05f) 0f else value
    return String.format(Locale.US, "%.1f", clean)
}

@Preview(name = "Safe Nominal Light", showSystemUi = true)
@Composable
private fun TeleopScreenSafePreview() {
    MyCobot320ControllerTheme(darkTheme = false, dynamicColor = false) {
        Surface(modifier = Modifier.fillMaxSize()) {
            TeleopScreen(
                uiState = TeleopUiState(
                    ipInput = "192.168.1.42",
                    portInput = "5005",
                    connectionState = UdpConnectionState(
                        isActive = true,
                        host = "192.168.1.42",
                        port = 5005,
                        packetsSent = 940L
                    ),
                    pose = RobotPose(
                        x = 205.0f,
                        y = -15.0f,
                        z = 250.0f,
                        rx = 180.0f,
                        ry = 4.5f,
                        rz = -8.0f,
                        baseAngle = 12.0f,
                        controlMode = ControlMode.CARTESIAN,
                        gripper = 0
                    )
                ),
                onIpChanged = {},
                onPortChanged = {},
                onToggleConnection = {},
                onSelectTab = {},
                onJogStart = {},
                onJogStop = {},
                onToggleGripper = {},
                onResetPose = {},
                onTiltHeadPressed = {},
                onTiltHeadReleased = {},
                onWandMovePressed = {},
                onWandMoveReleased = {},
                onWandPoseSample = {},
                onWandPermissionState = {},
                onStopAllHolds = {}
            )
        }
    }
}

@Preview(name = "Magic Wand Mode", showSystemUi = true)
@Composable
private fun TeleopScreenMagicWandPreview() {
    MyCobot320ControllerTheme(darkTheme = true, dynamicColor = false) {
        Surface(modifier = Modifier.fillMaxSize()) {
            TeleopScreen(
                uiState = TeleopUiState(
                    ipInput = "192.168.1.42",
                    portInput = "5005",
                    selectedTab = AppControlTab.MAGIC_WAND,
                    wandTrackingState = WandTrackingState.TRACKING,
                    wandBackend = WandTrackingBackend.ARCORE,
                    connectionState = UdpConnectionState(
                        isActive = true,
                        host = "192.168.1.42",
                        port = 5005,
                        packetsSent = 520L
                    ),
                    pose = RobotPose.HOME
                ),
                onIpChanged = {},
                onPortChanged = {},
                onToggleConnection = {},
                onSelectTab = {},
                onJogStart = {},
                onJogStop = {},
                onToggleGripper = {},
                onResetPose = {},
                onTiltHeadPressed = {},
                onTiltHeadReleased = {},
                onWandMovePressed = {},
                onWandMoveReleased = {},
                onWandPoseSample = {},
                onWandPermissionState = {},
                onStopAllHolds = {}
            )
        }
    }
}

@Preview(name = "Safety Warning Dark", showSystemUi = true)
@Composable
private fun TeleopScreenWarningDarkPreview() {
    MyCobot320ControllerTheme(darkTheme = true, dynamicColor = false) {
        Surface(modifier = Modifier.fillMaxSize()) {
            TeleopScreen(
                uiState = TeleopUiState(
                    ipInput = "192.168.1.42",
                    portInput = "5005",
                    connectionState = UdpConnectionState(
                        isActive = true,
                        host = "192.168.1.42",
                        port = 5005,
                        packetsSent = 2150L,
                        remoteWarning = SafetyWarning.SELF_COLLISION
                    ),
                    pose = RobotPose(
                        x = 290.0f,
                        y = 95.0f,
                        z = 210.0f,
                        rx = 165.0f,
                        ry = -12.0f,
                        rz = 20.0f,
                        baseAngle = 165.0f,
                        controlMode = ControlMode.BASE_ROTATE,
                        gripper = 1
                    ),
                    activeJog = JogAction.ROTATE_LEFT,
                    localWarning = SafetyWarning.REACH_LIMIT
                ),
                onIpChanged = {},
                onPortChanged = {},
                onToggleConnection = {},
                onSelectTab = {},
                onJogStart = {},
                onJogStop = {},
                onToggleGripper = {},
                onResetPose = {},
                onTiltHeadPressed = {},
                onTiltHeadReleased = {},
                onWandMovePressed = {},
                onWandMoveReleased = {},
                onWandPoseSample = {},
                onWandPermissionState = {},
                onStopAllHolds = {}
            )
        }
    }
}
