package com.example.mycobot320controller.data

import android.content.Context
import androidx.core.content.edit
import com.example.mycobot320controller.network.UdpConnectionState

class ConnectionPreferences(context: Context) {

    private val prefs = context.applicationContext.getSharedPreferences(
        PREFS_NAME,
        Context.MODE_PRIVATE
    )

    fun getIpAddress(): String =
        prefs.getString(KEY_IP_ADDRESS, DEFAULT_IP) ?: DEFAULT_IP

    fun setIpAddress(ip: String) {
        prefs.edit { putString(KEY_IP_ADDRESS, ip) }
    }

    fun getPort(): Int =
        prefs.getInt(KEY_PORT, UdpConnectionState.DEFAULT_PORT)

    fun setPort(port: Int) {
        prefs.edit { putInt(KEY_PORT, port) }
    }

    companion object {
        private const val PREFS_NAME = "mycobot_teleop_prefs"
        private const val KEY_IP_ADDRESS = "pc_ip_address"
        private const val KEY_PORT = "pc_udp_port"
        const val DEFAULT_IP = "192.168.1.100"
    }
}
