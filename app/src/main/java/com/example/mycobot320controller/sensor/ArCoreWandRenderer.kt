package com.example.mycobot320controller.sensor

import android.content.Context
import android.opengl.GLES11Ext
import android.opengl.GLES20
import android.opengl.GLSurfaceView
import android.os.Build
import android.util.Log
import android.view.Surface
import android.view.WindowManager
import com.example.mycobot320controller.model.Quaternion
import com.example.mycobot320controller.model.Vec3
import com.example.mycobot320controller.model.WandPoseSample
import com.example.mycobot320controller.model.WandTrackingBackend
import com.example.mycobot320controller.model.WandTrackingState
import com.google.ar.core.Config
import com.google.ar.core.Coordinates2d
import com.google.ar.core.Session
import com.google.ar.core.TrackingState
import com.google.ar.core.exceptions.CameraNotAvailableException
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.nio.FloatBuffer
import javax.microedition.khronos.egl.EGLConfig
import javax.microedition.khronos.opengles.GL10

/**
 * Lightweight OpenGL ES 2.0 renderer that drives an ARCore [Session], draws the live camera feed,
 * and emits metric 6-DOF visual-inertial [WandPoseSample] updates on every frame.
 */
class ArCoreWandRenderer(
    private val context: Context,
    private val onPoseSample: (WandPoseSample) -> Unit,
    private val onFallbackRequired: (String) -> Unit
) : GLSurfaceView.Renderer {

    @Volatile
    private var session: Session? = null
    @Volatile
    private var viewportWidth: Int = 1
    @Volatile
    private var viewportHeight: Int = 1
    @Volatile
    private var viewportChanged: Boolean = false
    @Volatile
    private var isResumed: Boolean = false
    @Volatile
    private var textureBound: Boolean = false

    private var cameraTextureId: Int = -1
    private var shaderProgram: Int = 0
    private var positionAttrib: Int = 0
    private var texCoordAttrib: Int = 0
    private var textureUniform: Int = 0

    private val quadCoords: FloatBuffer = ByteBuffer
        .allocateDirect(QUAD_COORDS.size * 4)
        .order(ByteOrder.nativeOrder())
        .asFloatBuffer()
        .apply {
            put(QUAD_COORDS)
            position(0)
        }

    private val quadTexCoords: FloatBuffer = ByteBuffer
        .allocateDirect(QUAD_TEX_COORDS.size * 4)
        .order(ByteOrder.nativeOrder())
        .asFloatBuffer()
        .apply {
            put(QUAD_TEX_COORDS)
            position(0)
        }

    fun resumeSession(): Boolean {
        return try {
            val activeSession = session ?: Session(context).also { created ->
                val config = Config(created).apply {
                    focusMode = Config.FocusMode.AUTO
                    updateMode = Config.UpdateMode.LATEST_CAMERA_IMAGE
                    planeFindingMode = Config.PlaneFindingMode.DISABLED
                    lightEstimationMode = Config.LightEstimationMode.DISABLED
                }
                created.configure(config)
                session = created
                textureBound = false
            }
            activeSession.resume()
            isResumed = true
            viewportChanged = true
            true
        } catch (t: Throwable) {
            Log.w(TAG, "ARCore unavailable, falling back to CameraX + IMU", t)
            isResumed = false
            onFallbackRequired(t.message ?: "ARCore session error")
            false
        }
    }

    fun pauseSession() {
        isResumed = false
        try {
            session?.pause()
        } catch (t: Throwable) {
            Log.w(TAG, "Error pausing ARCore session", t)
        }
    }

    fun closeSession() {
        isResumed = false
        textureBound = false
        try {
            session?.pause()
            session?.close()
        } catch (t: Throwable) {
            Log.w(TAG, "Error closing ARCore session", t)
        } finally {
            session = null
        }
    }

    override fun onSurfaceCreated(gl: GL10?, config: EGLConfig?) {
        GLES20.glClearColor(0.08f, 0.09f, 0.11f, 1.0f)

        val textures = IntArray(1)
        GLES20.glGenTextures(1, textures, 0)
        cameraTextureId = textures[0]
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
        GLES20.glTexParameteri(
            GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
            GLES20.GL_TEXTURE_WRAP_S,
            GLES20.GL_CLAMP_TO_EDGE
        )
        GLES20.glTexParameteri(
            GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
            GLES20.GL_TEXTURE_WRAP_T,
            GLES20.GL_CLAMP_TO_EDGE
        )
        GLES20.glTexParameteri(
            GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
            GLES20.GL_TEXTURE_MIN_FILTER,
            GLES20.GL_LINEAR
        )
        GLES20.glTexParameteri(
            GLES11Ext.GL_TEXTURE_EXTERNAL_OES,
            GLES20.GL_TEXTURE_MAG_FILTER,
            GLES20.GL_LINEAR
        )

        val vertexShader = compileShader(GLES20.GL_VERTEX_SHADER, VERTEX_SHADER)
        val fragmentShader = compileShader(GLES20.GL_FRAGMENT_SHADER, FRAGMENT_SHADER)
        shaderProgram = GLES20.glCreateProgram()
        GLES20.glAttachShader(shaderProgram, vertexShader)
        GLES20.glAttachShader(shaderProgram, fragmentShader)
        GLES20.glLinkProgram(shaderProgram)

        positionAttrib = GLES20.glGetAttribLocation(shaderProgram, "a_Position")
        texCoordAttrib = GLES20.glGetAttribLocation(shaderProgram, "a_TexCoord")
        textureUniform = GLES20.glGetUniformLocation(shaderProgram, "sTexture")
        textureBound = false
    }

    override fun onSurfaceChanged(gl: GL10?, width: Int, height: Int) {
        GLES20.glViewport(0, 0, width, height)
        viewportWidth = width.coerceAtLeast(1)
        viewportHeight = height.coerceAtLeast(1)
        viewportChanged = true
    }

    override fun onDrawFrame(gl: GL10?) {
        GLES20.glClear(GLES20.GL_COLOR_BUFFER_BIT or GLES20.GL_DEPTH_BUFFER_BIT)
        val activeSession = session ?: return
        if (!isResumed || cameraTextureId < 0) return

        try {
            if (!textureBound) {
                activeSession.setCameraTextureName(cameraTextureId)
                textureBound = true
            }
            if (viewportChanged) {
                activeSession.setDisplayGeometry(getDisplayRotation(), viewportWidth, viewportHeight)
                viewportChanged = false
            }

            val frame = activeSession.update()
            if (frame.hasDisplayGeometryChanged()) {
                quadCoords.position(0)
                quadTexCoords.position(0)
                frame.transformCoordinates2d(
                    Coordinates2d.OPENGL_NORMALIZED_DEVICE_COORDINATES,
                    quadCoords,
                    Coordinates2d.TEXTURE_NORMALIZED,
                    quadTexCoords
                )
            }

            if (frame.timestamp != 0L) {
                drawCameraBackground()
            }

            val camera = frame.camera
            val state = when (camera.trackingState) {
                TrackingState.TRACKING -> WandTrackingState.TRACKING
                TrackingState.PAUSED -> WandTrackingState.PAUSED
                TrackingState.STOPPED -> WandTrackingState.INITIALIZING
            }
            val pose = camera.displayOrientedPose
            val sample = WandPoseSample(
                positionMeters = Vec3(pose.tx(), pose.ty(), pose.tz()),
                cameraOrientation = Quaternion(
                    w = pose.qw(),
                    x = pose.qx(),
                    y = pose.qy(),
                    z = pose.qz()
                ).normalized(),
                trackingState = state,
                backend = WandTrackingBackend.ARCORE,
                timestampNs = frame.timestamp
            )
            onPoseSample(sample)
        } catch (e: CameraNotAvailableException) {
            Log.w(TAG, "ARCore camera not available", e)
            onFallbackRequired("ARCore camera not available")
        } catch (t: Throwable) {
            Log.w(TAG, "ARCore frame update failed", t)
        }
    }

    private fun drawCameraBackground() {
        GLES20.glDisable(GLES20.GL_DEPTH_TEST)
        GLES20.glDepthMask(false)

        GLES20.glUseProgram(shaderProgram)
        GLES20.glActiveTexture(GLES20.GL_TEXTURE0)
        GLES20.glBindTexture(GLES11Ext.GL_TEXTURE_EXTERNAL_OES, cameraTextureId)
        GLES20.glUniform1i(textureUniform, 0)

        quadCoords.position(0)
        quadTexCoords.position(0)
        GLES20.glVertexAttribPointer(positionAttrib, 2, GLES20.GL_FLOAT, false, 0, quadCoords)
        GLES20.glVertexAttribPointer(texCoordAttrib, 2, GLES20.GL_FLOAT, false, 0, quadTexCoords)
        GLES20.glEnableVertexAttribArray(positionAttrib)
        GLES20.glEnableVertexAttribArray(texCoordAttrib)

        GLES20.glDrawArrays(GLES20.GL_TRIANGLE_STRIP, 0, 4)

        GLES20.glDisableVertexAttribArray(positionAttrib)
        GLES20.glDisableVertexAttribArray(texCoordAttrib)
        GLES20.glDepthMask(true)
        GLES20.glEnable(GLES20.GL_DEPTH_TEST)
    }

    private fun getDisplayRotation(): Int {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            runCatching { context.display.rotation }.getOrDefault(Surface.ROTATION_0)
        } else {
            @Suppress("DEPRECATION")
            val wm = context.getSystemService(Context.WINDOW_SERVICE) as? WindowManager
            @Suppress("DEPRECATION")
            wm?.defaultDisplay?.rotation ?: Surface.ROTATION_0
        }
    }

    private fun compileShader(type: Int, code: String): Int {
        val shader = GLES20.glCreateShader(type)
        GLES20.glShaderSource(shader, code)
        GLES20.glCompileShader(shader)
        return shader
    }

    companion object {
        private const val TAG = "ArCoreWandRenderer"

        private val QUAD_COORDS = floatArrayOf(
            -1.0f, -1.0f,
            -1.0f, +1.0f,
            +1.0f, -1.0f,
            +1.0f, +1.0f
        )

        private val QUAD_TEX_COORDS = floatArrayOf(
            0.0f, 1.0f,
            0.0f, 0.0f,
            1.0f, 1.0f,
            1.0f, 0.0f
        )

        private const val VERTEX_SHADER = """
            attribute vec4 a_Position;
            attribute vec2 a_TexCoord;
            varying vec2 v_TexCoord;
            void main() {
                gl_Position = a_Position;
                v_TexCoord = a_TexCoord;
            }
        """

        private const val FRAGMENT_SHADER = """
            #extension GL_OES_EGL_image_external : require
            precision mediump float;
            varying vec2 v_TexCoord;
            uniform samplerExternalOES sTexture;
            void main() {
                gl_FragColor = texture2D(sTexture, v_TexCoord);
            }
        """
    }
}
