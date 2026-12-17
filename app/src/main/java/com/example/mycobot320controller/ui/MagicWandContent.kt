package com.example.mycobot320controller.ui

import android.Manifest
import android.content.pm.PackageManager
import android.opengl.GLSurfaceView
import android.util.Log
import androidx.activity.compose.rememberLauncherForActivityResult
import androidx.activity.result.contract.ActivityResultContracts
import androidx.camera.core.CameraSelector
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.Preview as CameraXPreview
import androidx.camera.lifecycle.ProcessCameraProvider
import androidx.camera.view.PreviewView
import androidx.compose.animation.animateColorAsState
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.gestures.waitForUpOrCancellation
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.Spacer
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Surface
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.clip
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.platform.LocalContext
import androidx.compose.ui.platform.LocalInspectionMode
import androidx.compose.ui.semantics.semantics
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextAlign
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.viewinterop.AndroidView
import androidx.core.content.ContextCompat
import androidx.lifecycle.Lifecycle
import androidx.lifecycle.LifecycleEventObserver
import androidx.lifecycle.compose.LocalLifecycleOwner
import com.example.mycobot320controller.model.RobotPose
import com.example.mycobot320controller.model.Vec3
import com.example.mycobot320controller.model.WandPoseSample
import com.example.mycobot320controller.model.WandTrackingBackend
import com.example.mycobot320controller.model.WandTrackingState
import com.example.mycobot320controller.sensor.ArCoreWandRenderer
import com.example.mycobot320controller.sensor.CameraImuWandTracker
import com.google.ar.core.ArCoreApk
import kotlinx.coroutines.delay
import java.util.Locale
import java.util.concurrent.Executors
import kotlin.time.Duration.Companion.milliseconds

private val WandGreen = Color(0xFF2E7D32)
private val WandRed = Color(0xFFC62828)
private val WandAmber = Color(0xFFEF6C00)
private val WandHudScrim = Color(0xB3101418)

/**
 * Magic Wand teleoperation view: live camera viewfinder fused with phone sensors (ARCore VIO with
 * automatic CameraX + IMU optical-flow fallback) and strictly 2 ergonomic control buttons:
 * 1. Hold-to-Move clutch button (6-DOF translation + wrist orientation while held)
 * 2. Gripper Open/Close toggle button
 */
@Composable
fun MagicWandContent(
    pose: RobotPose,
    isWandMoveHeld: Boolean,
    trackingState: WandTrackingState,
    trackingBackend: WandTrackingBackend,
    wandDeltaMm: Vec3,
    onWandMovePressed: () -> Unit,
    onWandMoveReleased: () -> Unit,
    onToggleGripper: () -> Unit,
    onWandPoseSample: (WandPoseSample) -> Unit,
    onWandPermissionState: (Boolean) -> Unit,
    modifier: Modifier = Modifier
) {
    val context = LocalContext.current
    val isPreview = LocalInspectionMode.current

    var hasCameraPermission by remember {
        mutableStateOf(
            isPreview || ContextCompat.checkSelfPermission(
                context,
                Manifest.permission.CAMERA
            ) == PackageManager.PERMISSION_GRANTED
        )
    }

    val permissionLauncher = rememberLauncherForActivityResult(
        contract = ActivityResultContracts.RequestPermission()
    ) { granted ->
        hasCameraPermission = granted
        onWandPermissionState(granted)
    }

    LaunchedEffect(Unit) {
        if (!isPreview) {
            onWandPermissionState(hasCameraPermission)
            if (!hasCameraPermission) {
                permissionLauncher.launch(Manifest.permission.CAMERA)
            }
        }
    }

    var useArCore by remember { mutableStateOf<Boolean?>(if (isPreview) true else null) }

    LaunchedEffect(hasCameraPermission) {
        if (isPreview || !hasCameraPermission) return@LaunchedEffect
        var availability = ArCoreApk.getInstance().checkAvailability(context)
        var attempts = 0
        while (availability.isTransient && attempts < 10) {
            delay(200.milliseconds)
            availability = ArCoreApk.getInstance().checkAvailability(context)
            attempts++
        }
        useArCore = (availability == ArCoreApk.Availability.SUPPORTED_INSTALLED)
    }

    val borderColor by animateColorAsState(
        targetValue = when {
            isWandMoveHeld && trackingState == WandTrackingState.TRACKING -> WandAmber
            trackingState == WandTrackingState.TRACKING -> WandGreen
            else -> MaterialTheme.colorScheme.outlineVariant
        },
        label = "wandBorderColor"
    )

    Column(
        modifier = modifier.fillMaxSize(),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        // Live Camera + Sensor Tracking Viewfinder
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .weight(1f)
                .clip(RoundedCornerShape(16.dp))
                .background(Color(0xFF101418))
                .border(2.dp, borderColor, RoundedCornerShape(16.dp))
        ) {
            when {
                isPreview -> {
                    Box(
                        modifier = Modifier.fillMaxSize(),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = "Live Camera Viewfinder\n(ARCore VIO / CameraX + IMU)",
                            color = Color.White.copy(alpha = 0.7f),
                            textAlign = TextAlign.Center,
                            style = MaterialTheme.typography.bodyMedium
                        )
                    }
                }
                !hasCameraPermission -> {
                    CameraPermissionPrompt(
                        onRequestPermission = {
                            permissionLauncher.launch(Manifest.permission.CAMERA)
                        }
                    )
                }
                useArCore == true -> {
                    ArCoreCameraSurface(
                        onPoseSample = onWandPoseSample,
                        onFallbackRequired = { reason ->
                            Log.i(TAG, "Switching Magic Wand to CameraX + IMU fallback: $reason")
                            useArCore = false
                        },
                        modifier = Modifier.fillMaxSize()
                    )
                }
                useArCore == false -> {
                    CameraXImuSurface(
                        onPoseSample = onWandPoseSample,
                        modifier = Modifier.fillMaxSize()
                    )
                }
                else -> {
                    Box(
                        modifier = Modifier.fillMaxSize(),
                        contentAlignment = Alignment.Center
                    ) {
                        Text(
                            text = "Checking camera & sensors…",
                            color = Color.White,
                            style = MaterialTheme.typography.bodyMedium
                        )
                    }
                }
            }

            // Center aiming reticle
            if (hasCameraPermission) {
                Box(
                    modifier = Modifier
                        .align(Alignment.Center)
                        .size(28.dp)
                        .border(
                            width = 1.5.dp,
                            color = if (isWandMoveHeld) WandAmber else Color.White.copy(alpha = 0.55f),
                            shape = CircleShape
                        )
                )
            }

            // Top HUD: tracking backend & status badge
            WandTrackingHud(
                trackingState = trackingState,
                trackingBackend = trackingBackend,
                isWandMoveHeld = isWandMoveHeld,
                wandDeltaMm = wandDeltaMm,
                pose = pose,
                modifier = Modifier
                    .align(Alignment.TopCenter)
                    .fillMaxWidth()
                    .padding(10.dp)
            )
        }

        // Control Buttons: strictly 2 large buttons (1: Hold to Move, 2: Gripper toggle)
        WandControlButtons(
            gripperState = pose.gripper,
            isWandMoveHeld = isWandMoveHeld,
            canMove = hasCameraPermission,
            onWandMovePressed = onWandMovePressed,
            onWandMoveReleased = onWandMoveReleased,
            onToggleGripper = onToggleGripper
        )
    }
}

@Composable
private fun WandTrackingHud(
    trackingState: WandTrackingState,
    trackingBackend: WandTrackingBackend,
    isWandMoveHeld: Boolean,
    wandDeltaMm: Vec3,
    pose: RobotPose,
    modifier: Modifier = Modifier
) {
    val dotColor by animateColorAsState(
        targetValue = when (trackingState) {
            WandTrackingState.TRACKING -> if (isWandMoveHeld) WandAmber else WandGreen
            WandTrackingState.INITIALIZING -> WandAmber
            else -> WandRed
        },
        label = "wandDotColor"
    )

    Column(
        modifier = modifier,
        verticalArrangement = Arrangement.spacedBy(6.dp)
    ) {
        Surface(
            color = WandHudScrim,
            shape = RoundedCornerShape(10.dp),
            modifier = Modifier.fillMaxWidth()
        ) {
            Row(
                modifier = Modifier
                    .fillMaxWidth()
                    .padding(horizontal = 10.dp, vertical = 7.dp),
                horizontalArrangement = Arrangement.SpaceBetween,
                verticalAlignment = Alignment.CenterVertically
            ) {
                Row(
                    verticalAlignment = Alignment.CenterVertically,
                    horizontalArrangement = Arrangement.spacedBy(6.dp),
                    modifier = Modifier.weight(1f)
                ) {
                    Box(
                        modifier = Modifier
                            .size(9.dp)
                            .clip(CircleShape)
                            .background(dotColor)
                    )
                    Text(
                        text = "${trackingBackend.displayName} • ${trackingState.label}",
                        style = MaterialTheme.typography.labelSmall,
                        fontWeight = FontWeight.SemiBold,
                        color = Color.White,
                        maxLines = 1,
                        overflow = TextOverflow.Ellipsis
                    )
                }
            }
        }

        Surface(
            color = WandHudScrim,
            shape = RoundedCornerShape(10.dp),
            modifier = Modifier.fillMaxWidth()
        ) {
            val readout = if (isWandMoveHeld) {
                String.format(
                    Locale.US,
                    "Δ Fwd %+.0f  Left %+.0f  Up %+.0f mm  |  TCP %.0f, %.0f, %.0f",
                    wandDeltaMm.x,
                    wandDeltaMm.y,
                    wandDeltaMm.z,
                    pose.x,
                    pose.y,
                    pose.z
                )
            } else {
                String.format(
                    Locale.US,
                    "TCP X:%.0f  Y:%.0f  Z:%.0f mm  |  Rx:%.0f° Ry:%.0f° Rz:%.0f°",
                    pose.x,
                    pose.y,
                    pose.z,
                    pose.rx,
                    pose.ry,
                    pose.rz
                )
            }
            Text(
                text = readout,
                style = MaterialTheme.typography.labelSmall,
                fontFamily = FontFamily.Monospace,
                color = Color.White.copy(alpha = 0.92f),
                maxLines = 1,
                overflow = TextOverflow.Ellipsis,
                modifier = Modifier.padding(horizontal = 10.dp, vertical = 5.dp)
            )
        }
    }
}

@Composable
private fun WandControlButtons(
    gripperState: Int,
    isWandMoveHeld: Boolean,
    canMove: Boolean,
    onWandMovePressed: () -> Unit,
    onWandMoveReleased: () -> Unit,
    onToggleGripper: () -> Unit
) {
    val isGripperClosed = gripperState == RobotPose.GRIPPER_CLOSED
    val moveBgColor by animateColorAsState(
        targetValue = when {
            !canMove -> MaterialTheme.colorScheme.surfaceVariant
            isWandMoveHeld -> WandAmber
            else -> MaterialTheme.colorScheme.primary
        },
        label = "wandMoveBtnBg"
    )
    val gripperColor by animateColorAsState(
        targetValue = if (isGripperClosed) WandRed else WandGreen,
        label = "wandGripperBtnBg"
    )

    Column(verticalArrangement = Arrangement.spacedBy(10.dp)) {
        // Button 1: Hold to move robot (dead-man's clutch)
        Box(
            modifier = Modifier
                .fillMaxWidth()
                .height(84.dp)
                .clip(RoundedCornerShape(16.dp))
                .background(moveBgColor)
                .semantics(mergeDescendants = true) {}
                .then(
                    if (canMove) {
                        Modifier.pointerInput(Unit) {
                            awaitEachGesture {
                                awaitFirstDown(requireUnconsumed = false)
                                onWandMovePressed()
                                try {
                                    waitForUpOrCancellation()
                                } finally {
                                    onWandMoveReleased()
                                }
                            }
                        }
                    } else {
                        Modifier
                    }
                ),
            contentAlignment = Alignment.Center
        ) {
            Column(
                horizontalAlignment = Alignment.CenterHorizontally,
                modifier = Modifier.padding(horizontal = 12.dp)
            ) {
                Text(
                    text = if (isWandMoveHeld) "MOVING ROBOT (MAGIC WAND ACTIVE)" else "HOLD TO MOVE ROBOT",
                    style = MaterialTheme.typography.titleMedium,
                    fontWeight = FontWeight.ExtraBold,
                    color = if (canMove) Color.White else MaterialTheme.colorScheme.onSurfaceVariant,
                    textAlign = TextAlign.Center
                )
                Spacer(modifier = Modifier.height(2.dp))
                Text(
                    text = when {
                        !canMove -> "Grant camera permission above to enable wand tracking"
                        isWandMoveHeld -> "Move & tilt phone freely • Release to lock robot in place"
                        else -> "Hold button & wave phone like a magic wand"
                    },
                    style = MaterialTheme.typography.labelSmall,
                    color = if (canMove) {
                        Color.White.copy(alpha = 0.9f)
                    } else {
                        MaterialTheme.colorScheme.onSurfaceVariant
                    },
                    textAlign = TextAlign.Center
                )
            }
        }

        // Button 2: Gripper toggle
        Button(
            onClick = onToggleGripper,
            colors = ButtonDefaults.buttonColors(
                containerColor = gripperColor,
                contentColor = Color.White
            ),
            shape = RoundedCornerShape(14.dp),
            modifier = Modifier
                .fillMaxWidth()
                .height(56.dp)
                .semantics(mergeDescendants = true) {}
        ) {
            Text(
                text = if (isGripperClosed) "GRIPPER: CLOSED (Tap to Open)" else "GRIPPER: OPEN (Tap to Close)",
                style = MaterialTheme.typography.titleSmall,
                fontWeight = FontWeight.ExtraBold,
                maxLines = 1
            )
        }
    }
}

@Composable
private fun CameraPermissionPrompt(
    onRequestPermission: () -> Unit
) {
    Column(
        modifier = Modifier
            .fillMaxSize()
            .padding(24.dp),
        horizontalAlignment = Alignment.CenterHorizontally,
        verticalArrangement = Arrangement.Center
    ) {
        Text(
            text = "Camera Required for Magic Wand",
            style = MaterialTheme.typography.titleMedium,
            fontWeight = FontWeight.Bold,
            color = Color.White,
            textAlign = TextAlign.Center
        )
        Spacer(modifier = Modifier.height(8.dp))
        Text(
            text = "Magic Wand mode fuses the rear camera with phone sensors to track 3D hand motion.",
            style = MaterialTheme.typography.bodySmall,
            color = Color.White.copy(alpha = 0.8f),
            textAlign = TextAlign.Center
        )
        Spacer(modifier = Modifier.height(16.dp))
        Button(onClick = onRequestPermission) {
            Text("Enable Camera")
        }
    }
}

@Composable
private fun ArCoreCameraSurface(
    onPoseSample: (WandPoseSample) -> Unit,
    onFallbackRequired: (String) -> Unit,
    modifier: Modifier = Modifier
) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current

    val renderer = remember(context) {
        ArCoreWandRenderer(
            context = context,
            onPoseSample = onPoseSample,
            onFallbackRequired = onFallbackRequired
        )
    }

    val glView = remember(context, renderer) {
        GLSurfaceView(context).apply {
            preserveEGLContextOnPause = true
            setEGLContextClientVersion(2)
            setEGLConfigChooser(8, 8, 8, 8, 16, 0)
            setRenderer(renderer)
            renderMode = GLSurfaceView.RENDERMODE_CONTINUOUSLY
        }
    }

    DisposableEffect(lifecycleOwner, renderer, glView) {
        val observer = LifecycleEventObserver { _, event ->
            when (event) {
                Lifecycle.Event.ON_RESUME -> {
                    if (renderer.resumeSession()) {
                        glView.onResume()
                    }
                }
                Lifecycle.Event.ON_PAUSE -> {
                    glView.onPause()
                    renderer.pauseSession()
                }
                else -> Unit
            }
        }
        lifecycleOwner.lifecycle.addObserver(observer)

        if (lifecycleOwner.lifecycle.currentState.isAtLeast(Lifecycle.State.RESUMED)) {
            if (renderer.resumeSession()) {
                glView.onResume()
            }
        }

        onDispose {
            lifecycleOwner.lifecycle.removeObserver(observer)
            glView.onPause()
            renderer.closeSession()
        }
    }

    AndroidView(
        factory = { glView },
        modifier = modifier
    )
}

@Composable
private fun CameraXImuSurface(
    onPoseSample: (WandPoseSample) -> Unit,
    modifier: Modifier = Modifier
) {
    val context = LocalContext.current
    val lifecycleOwner = LocalLifecycleOwner.current

    val previewView = remember(context) {
        PreviewView(context).apply {
            scaleType = PreviewView.ScaleType.FILL_CENTER
        }
    }
    val tracker = remember(context) {
        CameraImuWandTracker(context = context, onPoseSample = onPoseSample)
    }
    val analysisExecutor = remember { Executors.newSingleThreadExecutor() }

    DisposableEffect(lifecycleOwner, previewView, tracker) {
        tracker.startSensors()
        val cameraProviderFuture = ProcessCameraProvider.getInstance(context)
        val mainExecutor = ContextCompat.getMainExecutor(context)

        cameraProviderFuture.addListener(
            {
                try {
                    val cameraProvider = cameraProviderFuture.get()
                    val preview = CameraXPreview.Builder().build().also {
                        it.surfaceProvider = previewView.surfaceProvider
                    }
                    val imageAnalysis = ImageAnalysis.Builder()
                        .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                        .build()
                        .also { analysis ->
                            analysis.setAnalyzer(analysisExecutor, tracker)
                        }

                    cameraProvider.unbindAll()
                    cameraProvider.bindToLifecycle(
                        lifecycleOwner,
                        CameraSelector.DEFAULT_BACK_CAMERA,
                        preview,
                        imageAnalysis
                    )
                } catch (t: Throwable) {
                    Log.w(TAG, "CameraX binding failed", t)
                    onPoseSample(
                        WandPoseSample(
                            trackingState = WandTrackingState.UNAVAILABLE,
                            backend = WandTrackingBackend.CAMERA_IMU
                        )
                    )
                }
            },
            mainExecutor
        )

        onDispose {
            tracker.stopSensors()
            runCatching {
                if (cameraProviderFuture.isDone) {
                    cameraProviderFuture.get().unbindAll()
                }
            }
            analysisExecutor.shutdown()
        }
    }

    AndroidView(
        factory = { previewView },
        modifier = modifier
    )
}

private const val TAG = "MagicWandContent"
