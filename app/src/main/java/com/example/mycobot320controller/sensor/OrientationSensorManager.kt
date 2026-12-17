package com.example.mycobot320controller.sensor

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import com.example.mycobot320controller.model.OrientationAngles
import com.example.mycobot320controller.model.Quaternion
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlin.math.asin
import kotlin.math.atan2

data class OrientationSnapshot(
    val angles: OrientationAngles = OrientationAngles(),
    val quaternion: Quaternion = Quaternion.IDENTITY,
    val rotationMatrix: FloatArray = identityMatrix(),
    val hasReading: Boolean = false
) {
    override fun equals(other: Any?): Boolean {
        if (this === other) return true
        if (other !is OrientationSnapshot) return false
        return hasReading == other.hasReading &&
            angles == other.angles &&
            quaternion == other.quaternion &&
            rotationMatrix.contentEquals(other.rotationMatrix)
    }

    override fun hashCode(): Int {
        var result = angles.hashCode()
        result = 31 * result + quaternion.hashCode()
        result = 31 * result + rotationMatrix.contentHashCode()
        result = 31 * result + hasReading.hashCode()
        return result
    }

    companion object {
        fun identityMatrix(): FloatArray = floatArrayOf(
            1f, 0f, 0f,
            0f, 1f, 0f,
            0f, 0f, 1f
        )
    }
}

class OrientationSensorManager(context: Context) : SensorEventListener {

    private val sensorManager: SensorManager =
        context.applicationContext.getSystemService(Context.SENSOR_SERVICE) as SensorManager

    private val rotationVectorSensor: Sensor? =
        sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)

    val isSensorAvailable: Boolean
        get() = rotationVectorSensor != null

    private val rotationMatrix = FloatArray(9)
    private val orientationRadians = FloatArray(3)
    private val rawQuaternion = FloatArray(4)
    private var isListening = false

    private val _orientation = MutableStateFlow(OrientationSnapshot())
    val orientation: StateFlow<OrientationSnapshot> = _orientation.asStateFlow()

    fun startListening() {
        if (isListening) return
        val sensor = rotationVectorSensor ?: return
        isListening = sensorManager.registerListener(
            this,
            sensor,
            SensorManager.SENSOR_DELAY_GAME
        )
    }

    fun stopListening() {
        if (!isListening) return
        sensorManager.unregisterListener(this)
        isListening = false
    }

    override fun onSensorChanged(event: SensorEvent) {
        if (event.sensor.type != Sensor.TYPE_ROTATION_VECTOR) return

        SensorManager.getRotationMatrixFromVector(rotationMatrix, event.values)
        SensorManager.getOrientation(rotationMatrix, orientationRadians)
        SensorManager.getQuaternionFromVector(rawQuaternion, event.values)

        val yawDeg = Math.toDegrees(orientationRadians[0].toDouble()).toFloat()
        val pitchDeg = Math.toDegrees(orientationRadians[1].toDouble()).toFloat()
        val rollDeg = Math.toDegrees(orientationRadians[2].toDouble()).toFloat()

        val phoneQuaternion = Quaternion(
            w = rawQuaternion[0],
            x = rawQuaternion[1],
            y = rawQuaternion[2],
            z = rawQuaternion[3]
        ).normalized()

        _orientation.value = OrientationSnapshot(
            angles = OrientationAngles(
                roll = rollDeg,
                pitch = pitchDeg,
                yaw = yawDeg
            ),
            quaternion = phoneQuaternion,
            rotationMatrix = rotationMatrix.copyOf(),
            hasReading = true
        )
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) {
        // Not required for rotation vector teleoperation
    }

    companion object {
        /**
         * Computes relative orientation change (in degrees) from [baseMatrix] to [currentMatrix]
         * in the device's calibrated frame: R_rel = baseMatrix^T * currentMatrix.
         * Avoids Euler gimbal-lock jumps when the phone is held at a steep pitch angle.
         */
        fun computeRelativeAngles(
            baseMatrix: FloatArray,
            currentMatrix: FloatArray
        ): OrientationAngles {
            if (baseMatrix.size < 9 || currentMatrix.size < 9) return OrientationAngles()

            // R_rel = B^T * C (row-major 3x3)
            val r = FloatArray(9)
            for (i in 0..2) {
                for (j in 0..2) {
                    r[i * 3 + j] =
                        baseMatrix[0 * 3 + i] * currentMatrix[0 * 3 + j] +
                        baseMatrix[1 * 3 + i] * currentMatrix[1 * 3 + j] +
                        baseMatrix[2 * 3 + i] * currentMatrix[2 * 3 + j]
                }
            }

            // Same decomposition as SensorManager.getOrientation(r, values)
            val yawRad = atan2(r[1].toDouble(), r[4].toDouble())
            val pitchRad = asin((-r[7].toDouble()).coerceIn(-1.0, 1.0))
            val rollRad = atan2(-r[6].toDouble(), r[8].toDouble())

            return OrientationAngles(
                roll = Math.toDegrees(rollRad).toFloat(),
                pitch = Math.toDegrees(pitchRad).toFloat(),
                yaw = Math.toDegrees(yawRad).toFloat()
            )
        }
    }
}
