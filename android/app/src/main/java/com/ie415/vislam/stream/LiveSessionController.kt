package com.ie415.vislam.stream

import android.content.Context
import android.hardware.camera2.CameraCharacteristics
import android.hardware.camera2.CameraManager
import android.os.Build
import android.util.Size
import androidx.camera.core.AspectRatio
import androidx.camera.core.ImageProxy
import androidx.camera.view.PreviewView
import androidx.lifecycle.LifecycleOwner
import com.ie415.vislam.camera.CameraController
import com.ie415.vislam.sensors.ImuCollector
import com.ie415.vislam.sensors.TimebaseSampler
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import org.json.JSONObject

data class LiveStreamUiState(
    val streaming: Boolean = false,
    val connected: Boolean = false,
    val status: String = "Not connected",
    val framesSent: Long = 0,
    val framesDropped: Long = 0,
    val imuSent: Long = 0,
    val fps: Double = 0.0,
    val kbps: Double = 0.0,
    val resolution: String = "-"
)

/** Camera (16:9 1280x720) + IMU (fastest) -> LiveStreamer. */
class LiveSessionController(
    private val context: Context,
    lifecycleOwner: LifecycleOwner
) {
    private val _ui = MutableStateFlow(LiveStreamUiState())
    val ui: StateFlow<LiveStreamUiState> = _ui.asStateFlow()

    private var streamer: LiveStreamer? = null
    @Volatile private var targetFps = 10
    @Volatile private var jpegQuality = 70
    @Volatile private var lastSentTs = 0L
    @Volatile private var frameSize: Size? = null
    private var helloSent = false

    private var statsT0 = 0L
    private var statsFrames0 = 0L
    private var statsBytes0 = 0L

    private val camera = CameraController(
        context = context,
        lifecycleOwner = lifecycleOwner,
        targetSize = Size(1280, 720),
        aspectRatio = AspectRatio.RATIO_16_9,
        onFrameReceived = { image, _ -> onFrame(image) }
    )

    private val imu = ImuCollector(
        context = context,
        timebaseSampler = TimebaseSampler(),
        onAccelData = { ts, x, y, z -> streamer?.addImu(0, ts, x, y, z) },
        onGyroData = { ts, x, y, z -> streamer?.addImu(1, ts, x, y, z) }
    )

    fun bindPreview(previewView: PreviewView) {
        camera.startCamera(previewView.surfaceProvider)
    }

    fun start(host: String, port: Int, fps: Int, quality: Int) {
        if (streamer != null) return
        targetFps = fps.coerceIn(1, 30)
        jpegQuality = quality.coerceIn(30, 95)
        helloSent = false
        lastSentTs = 0L
        val s = LiveStreamer(host, port) { msg -> _ui.value = _ui.value.copy(status = msg) }
        streamer = s
        // hello is sent once the first frame tells us the real resolution
        imu.start()
        statsT0 = System.nanoTime(); statsFrames0 = 0; statsBytes0 = 0
        _ui.value = _ui.value.copy(streaming = true, status = "Waiting for first frame…")
    }

    fun stop() {
        imu.stop()
        streamer?.stop()
        streamer = null
        _ui.value = _ui.value.copy(streaming = false, connected = false, status = "Stopped")
    }

    fun release() {
        stop()
        camera.stopCamera()
    }

    private fun onFrame(image: ImageProxy) {
        try {
            val s = streamer ?: return
            val ts = image.imageInfo.timestamp
            if (!helloSent) {
                frameSize = Size(image.width, image.height)
                s.start(buildHello(image.width, image.height))
                helloSent = true
            }
            if (ts - lastSentTs < 1_000_000_000L / targetFps) return
            lastSentTs = ts
            val jpeg = YuvJpegEncoder.encode(image, jpegQuality)
            s.sendFrame(ts, image.width, image.height, jpeg)
            updateStats(s)
        } finally {
            image.close()
        }
    }

    private fun updateStats(s: LiveStreamer) {
        val now = System.nanoTime()
        val dt = (now - statsT0) / 1e9
        if (dt < 0.5) return
        val frames = s.framesSent.get()
        val bytes = s.bytesSent.get()
        _ui.value = _ui.value.copy(
            connected = s.connected,
            framesSent = frames,
            framesDropped = s.framesDropped.get(),
            imuSent = s.imuSent.get(),
            fps = (frames - statsFrames0) / dt,
            kbps = (bytes - statsBytes0) * 8 / 1000.0 / dt,
            resolution = frameSize?.let { "${it.width}×${it.height}" } ?: "-"
        )
        statsT0 = now; statsFrames0 = frames; statsBytes0 = bytes
    }

    private fun buildHello(width: Int, height: Int): String {
        var sensorOrientation = -1
        var tsSource = "UNKNOWN"
        try {
            val cm = context.getSystemService(Context.CAMERA_SERVICE) as CameraManager
            for (id in cm.cameraIdList) {
                val ch = cm.getCameraCharacteristics(id)
                if (ch.get(CameraCharacteristics.LENS_FACING) == CameraCharacteristics.LENS_FACING_BACK) {
                    sensorOrientation = ch.get(CameraCharacteristics.SENSOR_ORIENTATION) ?: -1
                    tsSource = when (ch.get(CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE)) {
                        CameraCharacteristics.SENSOR_INFO_TIMESTAMP_SOURCE_REALTIME -> "REALTIME"
                        else -> "UNKNOWN"
                    }
                    break
                }
            }
        } catch (_: Exception) {}
        return JSONObject().apply {
            put("protocol", 1)
            put("manufacturer", Build.MANUFACTURER)
            put("model", Build.MODEL)
            put("device", "${Build.MANUFACTURER} ${Build.MODEL}")
            put("width", width)
            put("height", height)
            put("fps", targetFps)
            put("jpeg_quality", jpegQuality)
            put("sensor_orientation", sensorOrientation)
            put("camera_timestamp_source", tsSource)
            put("frame_orientation", "RAW_SENSOR_BUFFER")
        }.toString()
    }
}
