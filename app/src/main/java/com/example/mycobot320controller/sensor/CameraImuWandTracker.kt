package com.example.mycobot320controller.sensor

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import androidx.camera.core.ImageAnalysis
import androidx.camera.core.ImageProxy
import com.example.mycobot320controller.model.Quaternion
import com.example.mycobot320controller.model.Vec3
import com.example.mycobot320controller.model.WandPoseSample
import com.example.mycobot320controller.model.WandTrackingBackend
import com.example.mycobot320controller.model.WandTrackingState
import kotlin.math.abs

/**
 * Visual-inertial fallback tracker for devices without ARCore installed.
 *
 * Combines CameraX Y-plane optical flow (2D shift + radial divergence for depth) with
 * gyroscope rotation compensation (so tilting/twisting the wrist does not induce fake translation)
 * and strongly damped linear acceleration bursts.
 */
class CameraImuWandTracker(
    context: Context,
    private val onPoseSample: (WandPoseSample) -> Unit
) : ImageAnalysis.Analyzer, SensorEventListener {

    private val sensorManager: SensorManager =
        context.applicationContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val gyroSensor: Sensor? = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
    private val linearAccelSensor: Sensor? =
        sensorManager.getDefaultSensor(Sensor.TYPE_LINEAR_ACCELERATION)

    private val lock = Any()
    private var isSensorActive = false

    // Gyroscope angular delta accumulated between camera frames (rad)
    private var accumGyroX = 0f
    private var accumGyroY = 0f
    private var lastGyroTsNs = 0L

    // Short-term damped linear velocity from accelerometer (m/s)
    private var accelVelX = 0f
    private var accelVelY = 0f
    private var accelVelZ = 0f
    private var lastAccelTsNs = 0L

    // Downsampled grayscale buffers (portrait-oriented GRID_W x GRID_H)
    private var prevFrame: ByteArray? = null
    private val currFrame = ByteArray(GRID_W * GRID_H)
    private var lastFrameTsNs = 0L

    // Integrated pseudo-world position in ARCore convention (+X right, +Y up, -Z forward)
    private var posX = 0f
    private var posY = 0f
    private var posZ = 0f

    fun startSensors() {
        if (isSensorActive) return
        gyroSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
        linearAccelSensor?.let {
            sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_GAME)
        }
        isSensorActive = true
    }

    fun stopSensors() {
        if (!isSensorActive) return
        sensorManager.unregisterListener(this)
        isSensorActive = false
        synchronized(lock) {
            prevFrame = null
            accumGyroX = 0f
            accumGyroY = 0f
            lastGyroTsNs = 0L
            accelVelX = 0f
            accelVelY = 0f
            accelVelZ = 0f
            lastAccelTsNs = 0L
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        val ts = event.timestamp
        synchronized(lock) {
            when (event.sensor.type) {
                Sensor.TYPE_GYROSCOPE -> {
                    if (lastGyroTsNs != 0L) {
                        val dt = ((ts - lastGyroTsNs) * 1e-9f).coerceIn(0f, 0.1f)
                        accumGyroX += event.values[0] * dt
                        accumGyroY += event.values[1] * dt
                    }
                    lastGyroTsNs = ts
                }
                Sensor.TYPE_LINEAR_ACCELERATION -> {
                    if (lastAccelTsNs != 0L) {
                        val dt = ((ts - lastAccelTsNs) * 1e-9f).coerceIn(0f, 0.1f)
                        val ax = applyDeadzone(event.values[0], ACCEL_DEADZONE)
                        val ay = applyDeadzone(event.values[1], ACCEL_DEADZONE)
                        val az = applyDeadzone(event.values[2], ACCEL_DEADZONE)
                        // High-decay leaky integrator to reinforce sudden hand moves without drift
                        val decay = 0.82f
                        accelVelX = (accelVelX + ax * dt) * decay
                        accelVelY = (accelVelY + ay * dt) * decay
                        accelVelZ = (accelVelZ + az * dt) * decay
                    }
                    lastAccelTsNs = ts
                }
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    override fun analyze(image: ImageProxy) {
        try {
            downsampleLumaToPortraitGrid(image, currFrame)
            val frameTs = image.imageInfo.timestamp

            val (dGyroX, dGyroY, vx, vy, vz, dt) = synchronized(lock) {
                val gx = accumGyroX
                val gy = accumGyroY
                accumGyroX = 0f
                accumGyroY = 0f
                val stepDt = if (lastFrameTsNs != 0L) {
                    ((frameTs - lastFrameTsNs) * 1e-9f).coerceIn(0.005f, 0.15f)
                } else {
                    0.033f
                }
                lastFrameTsNs = frameTs
                ImuFrameDelta(gx, gy, accelVelX, accelVelY, accelVelZ, stepDt)
            }

            val previous = prevFrame
            if (previous == null) {
                prevFrame = currFrame.copyOf()
                onPoseSample(
                    WandPoseSample(
                        positionMeters = Vec3(posX, posY, posZ),
                        cameraOrientation = Quaternion.IDENTITY,
                        trackingState = WandTrackingState.INITIALIZING,
                        backend = WandTrackingBackend.CAMERA_IMU,
                        timestampNs = frameTs
                    )
                )
                return
            }

            val flow = OpticalFlowEstimator.estimate(
                prev = previous,
                curr = currFrame,
                width = GRID_W,
                height = GRID_H
            )
            System.arraycopy(currFrame, 0, previous, 0, currFrame.size)

            val hasGoodVisual = flow.confidence >= 0.2f

            // Compensate image flow for pure wrist rotation using gyroscope
            val rotFlowX = dGyroY * FOCAL_PX
            val rotFlowY = dGyroX * FOCAL_PX
            val transFlowX = applyDeadzone(flow.dxPixels - rotFlowX, FLOW_DEADZONE_PX)
            val transFlowY = applyDeadzone(flow.dyPixels - rotFlowY, FLOW_DEADZONE_PX)
            val transDiv = applyDeadzone(flow.divergence, DIV_DEADZONE)

            // Convert compensated optical flow into meters (typical 0.55 m scene depth)
            // Moving phone right (+X) shifts image left (dx < 0) -> dX = -transFlowX * k
            // Moving phone up (+Y) shifts image down (dy > 0) -> dY = +transFlowY * k
            // Moving phone forward (-Z) causes radial expansion (div > 0) -> dZ = -transDiv * kDepth
            val visualDx = if (hasGoodVisual) (-transFlowX / FOCAL_PX) * ASSUMED_DEPTH_M else 0f
            val visualDy = if (hasGoodVisual) (+transFlowY / FOCAL_PX) * ASSUMED_DEPTH_M else 0f
            val visualDz = if (hasGoodVisual) (-transDiv) * ASSUMED_DEPTH_M * 1.4f else 0f

            // Fuse camera translation with short-term linear acceleration cue
            val stepX = (visualDx + vx * dt * IMU_BLEND_WEIGHT).coerceIn(-MAX_STEP_M, MAX_STEP_M)
            val stepY = (visualDy + vy * dt * IMU_BLEND_WEIGHT).coerceIn(-MAX_STEP_M, MAX_STEP_M)
            val stepZ = (visualDz + vz * dt * IMU_BLEND_WEIGHT).coerceIn(-MAX_STEP_M, MAX_STEP_M)

            posX += stepX
            posY += stepY
            posZ += stepZ

            onPoseSample(
                WandPoseSample(
                    positionMeters = Vec3(posX, posY, posZ),
                    cameraOrientation = Quaternion.IDENTITY,
                    trackingState = if (hasGoodVisual) WandTrackingState.TRACKING else WandTrackingState.PAUSED,
                    backend = WandTrackingBackend.CAMERA_IMU,
                    timestampNs = frameTs
                )
            )
        } finally {
            image.close()
        }
    }

    private fun downsampleLumaToPortraitGrid(image: ImageProxy, out: ByteArray) {
        val plane = image.planes[0]
        val buffer = plane.buffer
        val rowStride = plane.rowStride
        val pixelStride = plane.pixelStride
        val srcW = image.width
        val srcH = image.height
        val rotation = image.imageInfo.rotationDegrees

        for (gy in 0 until GRID_H) {
            val v = (gy + 0.5f) / GRID_H
            for (gx in 0 until GRID_W) {
                val u = (gx + 0.5f) / GRID_W
                val (su, sv) = when (rotation) {
                    90 -> Pair(v, 1f - u)
                    180 -> Pair(1f - u, 1f - v)
                    270 -> Pair(1f - v, u)
                    else -> Pair(u, v)
                }
                val sx = (su * srcW).toInt().coerceIn(0, srcW - 1)
                val sy = (sv * srcH).toInt().coerceIn(0, srcH - 1)
                val idx = sy * rowStride + sx * pixelStride
                out[gy * GRID_W + gx] = if (idx in 0 until buffer.limit()) buffer.get(idx) else 0
            }
        }
    }

    private fun applyDeadzone(value: Float, threshold: Float): Float {
        return if (abs(value) < threshold) 0f else value
    }

    private data class ImuFrameDelta(
        val dGyroX: Float,
        val dGyroY: Float,
        val vx: Float,
        val vy: Float,
        val vz: Float,
        val dt: Float
    )

    companion object {
        private const val GRID_W = 64
        private const val GRID_H = 48
        private const val FOCAL_PX = 55f
        private const val ASSUMED_DEPTH_M = 0.55f
        private const val FLOW_DEADZONE_PX = 0.45f
        private const val DIV_DEADZONE = 0.008f
        private const val ACCEL_DEADZONE = 0.25f
        private const val IMU_BLEND_WEIGHT = 0.25f
        private const val MAX_STEP_M = 0.035f
    }
}
