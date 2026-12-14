package com.picosender.net

import android.util.Log
import java.net.DatagramSocket
import java.net.InetAddress
import java.net.InetSocketAddress

/**
 * Fire-and-forget UDP sender. A connected DatagramSocket lets Windows deliver
 * ICMP port-unreachable as a SocketException on the next send instead of
 * silently dropping; we just log and continue (UDP is lossy by design).
 */
class UdpSender(host: String, port: Int) : AutoCloseable {
    private val tag = "PicoSender"
    private val socket = DatagramSocket()
    private val address: InetAddress = InetAddress.getByName(host)
    private val target = InetSocketAddress(address, port)

    var sentPackets = 0L
        private set
    var sendErrors = 0L
        private set

    fun send(payload: ByteArray) {
        try {
            socket.send(java.net.DatagramPacket(payload, payload.size, target))
            sentPackets++
        } catch (e: Exception) {
            sendErrors++
            if (sendErrors <= 5 || sendErrors % 1000 == 0L) {
                Log.w(tag, "UDP send failed (${e.javaClass.simpleName}: ${e.message})")
            }
        }
    }

    override fun close() = socket.close()
}
