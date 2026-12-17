package com.example.mycobot320controller

import android.os.Build
import android.os.Bundle
import android.os.VibrationEffect
import android.os.Vibrator
import android.os.VibratorManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.enableEdgeToEdge
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.imePadding
import androidx.compose.foundation.layout.padding
import androidx.compose.material3.Scaffold
import androidx.compose.runtime.LaunchedEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.ui.Modifier
import androidx.lifecycle.ViewModelProvider
import com.example.mycobot320controller.ui.TeleopScreen
import com.example.mycobot320controller.ui.theme.MyCobot320ControllerTheme

class MainActivity : ComponentActivity() {

    private val viewModel: TeleopViewModel by lazy {
        ViewModelProvider(this)[TeleopViewModel::class.java]
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        enableEdgeToEdge()
        setContent {
            MyCobot320ControllerTheme {
                val uiState by viewModel.uiState.collectAsState()

                LaunchedEffect(viewModel) {
                    viewModel.hapticWarningEvents.collect {
                        triggerSafetyWarningVibration()
                    }
                }

                Scaffold(modifier = Modifier.fillMaxSize()) { innerPadding ->
                    TeleopScreen(
                        uiState = uiState,
                        onIpChanged = viewModel::onIpChanged,
                        onPortChanged = viewModel::onPortChanged,
                        onToggleConnection = viewModel::onToggleConnection,
                        onSelectTab = viewModel::onSelectTab,
                        onJogStart = viewModel::onJogStart,
                        onJogStop = viewModel::onJogStop,
                        onToggleGripper = viewModel::onToggleGripper,
                        onResetPose = viewModel::onResetPose,
                        onTiltHeadPressed = viewModel::onTiltHeadPressed,
                        onTiltHeadReleased = viewModel::onTiltHeadReleased,
                        onWandMovePressed = viewModel::onWandMovePressed,
                        onWandMoveReleased = viewModel::onWandMoveReleased,
                        onWandPoseSample = viewModel::onWandPoseSample,
                        onWandPermissionState = viewModel::onWandPermissionState,
                        onStopAllHolds = viewModel::stopAllHoldActions,
                        modifier = Modifier
                            .padding(innerPadding)
                            .imePadding()
                    )
                }
            }
        }
    }

    override fun onResume() {
        super.onResume()
        viewModel.startSensors()
    }

    override fun onPause() {
        super.onPause()
        viewModel.stopSensors()
    }

    private fun triggerSafetyWarningVibration() {
        val vibrator: Vibrator? = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            val manager = getSystemService(VIBRATOR_MANAGER_SERVICE) as? VibratorManager
            manager?.defaultVibrator
        } else {
            @Suppress("DEPRECATION")
            getSystemService(VIBRATOR_SERVICE) as? Vibrator
        }

        if (vibrator?.hasVibrator() == true) {
            vibrator.vibrate(
                VibrationEffect.createOneShot(
                    WARNING_VIBRATION_MS,
                    VibrationEffect.DEFAULT_AMPLITUDE
                )
            )
        }
    }

    companion object {
        private const val WARNING_VIBRATION_MS = 80L
    }
}
