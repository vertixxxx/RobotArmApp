package com.example.mycobot320controller.network

import com.example.mycobot320controller.model.RobotVelocityCommand
import com.example.mycobot320controller.model.SafetyWarning
import kotlinx.coroutines.CoroutineDispatcher
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch
import kotlinx.coroutines.sync.Mutex
import kotlinx.coroutines.sync.withLock
import java.io.Closeable
import java.net.DatagramPacket
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.SocketException
import java.net.SocketTimeoutException
import kotlin.time.Duration.Companion.milliseconds

data class RobotFeedback(
    val warning: SafetyWarning = SafetyWarning.NONE,
    val x: Float? = null,
    val y: Float? = null,
    val z: Float? = null,
    val rx: Float? = null,
    val ry: Float? = null,
    val rz: Float? = null,
    val baseAngle: Float? = null
) {
    val hasCartesianPose: Boolean
        get() = x != null && y != null && z != null && rx != null && ry != null && rz != null
}

data class UdpConnectionState(
    val isActive: Boolean = false,
    val host: String = "",
    val port: Int = DEFAULT_PORT,
    val packetsSent: Long = 0L,
    val remoteWarning: SafetyWarning = SafetyWarning.NONE,
    val lastFeedback: RobotFeedback? = null,
    val lastError: String? = null
) {
    companion object {
        const val DEFAULT_PORT = 5005
    }
}

class RobotUdpClient(
    ioDispatcher: CoroutineDispatcher = Dispatchers.IO
) : Closeable {

    private val scope = CoroutineScope(SupervisorJob() + ioDispatcher)
    private val sendMutex = Mutex()

    @Volatile
    private var socket: DatagramSocket? = null

    @Volatile
    private var targetAddress: InetAddress? = null

    @Volatile
    private var targetPort: Int = UdpConnectionState.DEFAULT_PORT

    @Volatile
    private var lastWarningReceivedAtMs: Long = 0L

    private var streamJob: Job? = null

    private val _connectionState = MutableStateFlow(UdpConnectionState())
    val connectionState: StateFlow<UdpConnectionState> = _connectionState.asStateFlow()

    fun startStreaming(
        host: String,
        port: Int,
        commandProvider: () -> RobotVelocityCommand
    ) {
        val trimmedHost = host.trim()
        if (trimmedHost.isEmpty()) {
            _connectionState.update {
                it.copy(isActive = false, lastError = "IP address cannot be empty")
            }
            return
        }
        if (port !in 1..65535) {
            _connectionState.update {
                it.copy(isActive = false, lastError = "Port must be between 1 and 65535")
            }
            return
        }

        val previousJob = streamJob
        streamJob = scope.launch {
            previousJob?.cancel()
            previousJob?.join()
            closeSocketSafely()

            var receiveJob: Job? = null
            try {
                val resolved = InetAddress.getByName(trimmedHost)
                val newSocket = DatagramSocket().apply {
                    soTimeout = RECEIVE_TIMEOUT_MS
                }
                sendMutex.withLock {
                    targetAddress = resolved
                    targetPort = port
                    socket = newSocket
                }
                lastWarningReceivedAtMs = 0L
                _connectionState.value = UdpConnectionState(
                    isActive = true,
                    host = trimmedHost,
                    port = port,
                    packetsSent = 0L,
                    remoteWarning = SafetyWarning.NONE,
                    lastFeedback = null,
                    lastError = null
                )

                // Listen asynchronously on the same DatagramSocket for simulator feedback
                receiveJob = launch {
                    listenForSafetyFeedback(newSocket)
                }

                while (isActive) {
                    val sent = sendPacketInternal(commandProvider(), reset = false)
                    if (!sent && !isActive) break
                    clearRemoteWarningIfStale()
                    delay(SEND_INTERVAL_MS.milliseconds)
                }
            } catch (e: Exception) {
                if (isActive) {
                    _connectionState.update {
                        it.copy(
                            isActive = false,
                            host = trimmedHost,
                            port = port,
                            remoteWarning = SafetyWarning.NONE,
                            lastFeedback = null,
                            lastError = e.message ?: "Failed to start UDP stream"
                        )
                    }
                }
            } finally {
                receiveJob?.cancel()
                closeSocketSafely()
            }
        }
    }

    private fun listenForSafetyFeedback(activeSocket: DatagramSocket) {
        val buffer = ByteArray(RECEIVE_BUFFER_SIZE)
        while (!activeSocket.isClosed && scope.isActive) {
            try {
                val packet = DatagramPacket(buffer, buffer.size)
                activeSocket.receive(packet)
                val text = String(packet.data, packet.offset, packet.length, Charsets.UTF_8)
                val feedback = parseRobotFeedback(text) ?: continue
                lastWarningReceivedAtMs = if (feedback.warning.isWarning) System.currentTimeMillis() else 0L
                _connectionState.update {
                    it.copy(
                        remoteWarning = feedback.warning,
                        lastFeedback = feedback
                    )
                }
            } catch (_: SocketTimeoutException) {
                clearRemoteWarningIfStale()
            } catch (_: SocketException) {
                break
            } catch (_: Exception) {
                // Ignore malformed packets without breaking the receive loop
            }
        }
    }

    private fun clearRemoteWarningIfStale() {
        val lastAt = lastWarningReceivedAtMs
        if (lastAt > 0L && System.currentTimeMillis() - lastAt > REMOTE_WARNING_STALE_MS) {
            lastWarningReceivedAtMs = 0L
            _connectionState.update {
                if (it.remoteWarning.isWarning) it.copy(remoteWarning = SafetyWarning.NONE) else it
            }
        }
    }

    fun clearRemoteWarning() {
        lastWarningReceivedAtMs = 0L
        _connectionState.update { it.copy(remoteWarning = SafetyWarning.NONE) }
    }

    fun sendImmediate(command: RobotVelocityCommand, reset: Boolean = false) {
        if (!_connectionState.value.isActive) return
        scope.launch {
            sendPacketInternal(command, reset = reset)
        }
    }

    fun stopStreaming() {
        val job = streamJob
        streamJob = null
        lastWarningReceivedAtMs = 0L
        scope.launch {
            job?.cancel()
            job?.join()
            closeSocketSafely()
            _connectionState.update {
                it.copy(
                    isActive = false,
                    remoteWarning = SafetyWarning.NONE,
                    lastFeedback = null,
                    lastError = null
                )
            }
        }
    }

    private suspend fun sendPacketInternal(command: RobotVelocityCommand, reset: Boolean): Boolean {
        return try {
            val payload = command.toJsonString(reset = reset).toByteArray(Charsets.UTF_8)
            sendMutex.withLock {
                val activeSocket = socket
                val address = targetAddress
                if (activeSocket == null || activeSocket.isClosed || address == null) {
                    return false
                }
                val packet = DatagramPacket(payload, payload.size, address, targetPort)
                activeSocket.send(packet)
            }
            _connectionState.update {
                it.copy(packetsSent = it.packetsSent + 1L, lastError = null)
            }
            true
        } catch (e: Exception) {
            _connectionState.update {
                it.copy(lastError = e.message ?: "UDP send error")
            }
            false
        }
    }

    private suspend fun closeSocketSafely() {
        sendMutex.withLock {
            runCatching { socket?.close() }
            socket = null
            targetAddress = null
        }
    }

    override fun close() {
        streamJob?.cancel()
        streamJob = null
        lastWarningReceivedAtMs = 0L
        runCatching { socket?.close() }
        socket = null
        targetAddress = null
        scope.cancel()
        _connectionState.update {
            it.copy(isActive = false, remoteWarning = SafetyWarning.NONE, lastFeedback = null)
        }
    }

    companion object {
        const val SEND_INTERVAL_MS = 50L // 20Hz
        private const val RECEIVE_TIMEOUT_MS = 500
        private const val RECEIVE_BUFFER_SIZE = 1024
        private const val REMOTE_WARNING_STALE_MS = 1500L

        private val WARNING_STRING_REGEX = Regex(""""warning"\s*:\s*"([^"]*)"""")
        private val WARNING_NULL_REGEX = Regex(""""warning"\s*:\s*null\b""", RegexOption.IGNORE_CASE)

        fun parseSafetyFeedback(json: String): SafetyWarning? {
            if (WARNING_NULL_REGEX.containsMatchIn(json)) {
                return SafetyWarning.NONE
            }
            val match = WARNING_STRING_REGEX.find(json) ?: return null
            return when (match.groupValues[1].trim().uppercase()) {
                "", "NONE", "SAFE", "OK" -> SafetyWarning.NONE
                "JOINT_LIMIT" -> SafetyWarning.JOINT_LIMIT
                "COLLISION", "FLOOR_COLLISION" -> SafetyWarning.COLLISION
                "SELF_COLLISION" -> SafetyWarning.SELF_COLLISION
                else -> null
            }
        }

        fun parseRobotFeedback(json: String): RobotFeedback? {
            val warning = parseSafetyFeedback(json) ?: return null
            return RobotFeedback(
                warning = warning,
                x = extractJsonFloat(json, "x"),
                y = extractJsonFloat(json, "y"),
                z = extractJsonFloat(json, "z"),
                rx = extractJsonFloat(json, "rx"),
                ry = extractJsonFloat(json, "ry"),
                rz = extractJsonFloat(json, "rz"),
                baseAngle = extractJsonFloat(json, "base_angle")
            )
        }

        private fun extractJsonFloat(json: String, key: String): Float? {
            val regex = Regex(""""$key"\s*:\s*(-?\d+(?:\.\d+)?(?:[eE][+-]?\d+)?)""")
            val match = regex.find(json) ?: return null
            return match.groupValues[1].toFloatOrNull()?.takeIf { it.isFinite() }
        }
    }
}
