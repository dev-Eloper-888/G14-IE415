package com.ie415.vislam.stream

import java.io.BufferedOutputStream
import java.io.DataOutputStream
import java.net.InetSocketAddress
import java.net.Socket
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.util.concurrent.LinkedBlockingQueue
import java.util.concurrent.TimeUnit
import java.util.concurrent.atomic.AtomicInteger
import java.util.concurrent.atomic.AtomicLong

/**
 * Streams camera frames + IMU samples to the laptop backend over plain TCP (port 8765).
 *
 * Wire format (must match backend/app/services/live_service.py):
 *   1 byte type | 4 byte big-endian length | payload
 *   'H' hello JSON, 'I' IMU batch of (u8 kind, i64 ts_ns, f32 x, f32 y, f32 z),
 *   'F' frame (i64 ts_ns, i32 w, i32 h, JPEG bytes), 'B' bye.
 */
class LiveStreamer(
    private val host: String,
    private val port: Int,
    private val onStatus: (String) -> Unit
) {
    private val queue = LinkedBlockingQueue<Pair<Char, ByteArray>>()
    private val imuLock = Any()
    private var imuBuf: ByteBuffer = newImuBuffer()
    private var worker: Thread? = null

    @Volatile var connected = false
        private set
    @Volatile private var running = false

    val framesSent = AtomicLong(0)
    val framesDropped = AtomicLong(0)
    val imuSent = AtomicLong(0)
    val bytesSent = AtomicLong(0)
    private val pendingFrames = AtomicInteger(0)

    private fun newImuBuffer(): ByteBuffer =
        ByteBuffer.allocate(IMU_RECORD_BYTES * 2048).order(ByteOrder.BIG_ENDIAN)

    fun start(hello: String) {
        if (running) return
        running = true
        queue.clear()
        queue.put('H' to hello.toByteArray(Charsets.UTF_8))
        worker = Thread({ runLoop() }, "live-streamer").also { it.start() }
    }

    fun stop() {
        if (!running) return
        queue.put('B' to ByteArray(0))
        running = false
        worker?.join(1500)
        worker = null
    }

    /** Called from the sensor thread. kind 0 = accel, 1 = gyro. */
    fun addImu(kind: Int, timestampNs: Long, x: Float, y: Float, z: Float) {
        if (!running) return
        synchronized(imuLock) {
            if (imuBuf.remaining() < IMU_RECORD_BYTES) return  // writer stalled; drop
            imuBuf.put(kind.toByte()).putLong(timestampNs).putFloat(x).putFloat(y).putFloat(z)
        }
    }

    /** Called from the camera thread. Drops the frame if the network is behind. */
    fun sendFrame(timestampNs: Long, width: Int, height: Int, jpeg: ByteArray) {
        if (!running || !connected) return
        if (pendingFrames.get() >= MAX_PENDING_FRAMES) {
            framesDropped.incrementAndGet()
            return
        }
        val buf = ByteBuffer.allocate(16 + jpeg.size).order(ByteOrder.BIG_ENDIAN)
        buf.putLong(timestampNs).putInt(width).putInt(height).put(jpeg)
        pendingFrames.incrementAndGet()
        queue.put('F' to buf.array())
    }

    private fun takeImuBatch(): ByteArray? = synchronized(imuLock) {
        if (imuBuf.position() == 0) return null
        val out = ByteArray(imuBuf.position())
        imuBuf.flip()
        imuBuf.get(out)
        imuBuf.clear()
        out
    }

    private fun runLoop() {
        var socket: Socket? = null
        try {
            onStatus("Connecting to $host:$port …")
            socket = Socket().apply {
                tcpNoDelay = true
                sendBufferSize = 1 shl 20
                connect(InetSocketAddress(host, port), 4000)
            }
            val out = DataOutputStream(BufferedOutputStream(socket.getOutputStream(), 1 shl 16))
            connected = true
            onStatus("Streaming to $host:$port")
            var lastImuFlush = System.nanoTime()
            while (true) {
                val now = System.nanoTime()
                if (now - lastImuFlush > 20_000_000L) {      // IMU batch every 20 ms
                    takeImuBatch()?.let {
                        write(out, 'I', it)
                        imuSent.addAndGet((it.size / IMU_RECORD_BYTES).toLong())
                    }
                    lastImuFlush = now
                }
                val msg = queue.poll(5, TimeUnit.MILLISECONDS) ?: continue
                if (msg.first == 'B') {
                    takeImuBatch()?.let { write(out, 'I', it) }
                    write(out, 'B', msg.second)
                    break
                }
                write(out, msg.first, msg.second)
                if (msg.first == 'F') {
                    pendingFrames.decrementAndGet()
                    framesSent.incrementAndGet()
                }
            }
            onStatus("Stopped")
        } catch (e: Exception) {
            onStatus("Connection error: ${e.message}")
        } finally {
            connected = false
            running = false
            pendingFrames.set(0)
            try { socket?.close() } catch (_: Exception) {}
        }
    }

    private fun write(out: DataOutputStream, type: Char, payload: ByteArray) {
        out.writeByte(type.code)
        out.writeInt(payload.size)
        out.write(payload)
        out.flush()
        bytesSent.addAndGet(5L + payload.size)
    }

    companion object {
        const val IMU_RECORD_BYTES = 21
        const val MAX_PENDING_FRAMES = 3
        const val DEFAULT_PORT = 8765
    }
}
