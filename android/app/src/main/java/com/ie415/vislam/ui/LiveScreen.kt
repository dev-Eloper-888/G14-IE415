package com.ie415.vislam.ui

import android.view.ViewGroup
import androidx.camera.view.PreviewView
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.foundation.text.KeyboardOptions
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.input.KeyboardType
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.viewinterop.AndroidView
import com.ie415.vislam.stream.LiveStreamUiState

private val Accent = Color(0xFF14B8A6)

@Composable
fun LiveScreen(
    state: LiveStreamUiState,
    savedHost: String,
    onBindPreview: (PreviewView) -> Unit,
    onStart: (host: String, port: Int, fps: Int, quality: Int) -> Unit,
    onStop: () -> Unit
) {
    var host by remember { mutableStateOf(savedHost) }
    var port by remember { mutableStateOf("8765") }
    var fps by remember { mutableFloatStateOf(10f) }

    Column(
        Modifier.fillMaxSize().background(Color(0xFF18181B)).verticalScroll(rememberScrollState()).padding(12.dp),
        verticalArrangement = Arrangement.spacedBy(10.dp)
    ) {
        Text("Live stream to laptop", color = Color.White, fontWeight = FontWeight.Bold, fontSize = 18.sp)
        Text("Enter the laptop IP shown in the dashboard's Live tab. Point the camera at a marker first.",
            color = Color(0xFFA1A1AA), fontSize = 12.sp)
        AndroidView(
            factory = { ctx ->
                PreviewView(ctx).apply {
                    layoutParams = ViewGroup.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT)
                    scaleType = PreviewView.ScaleType.FIT_CENTER
                    onBindPreview(this)
                }
            },
            modifier = Modifier.fillMaxWidth().height(220.dp).background(Color.Black, RoundedCornerShape(10.dp))
        )
        Row(horizontalArrangement = Arrangement.spacedBy(8.dp)) {
            OutlinedTextField(host, { host = it.trim() }, label = { Text("Laptop IP") }, singleLine = true,
                enabled = !state.streaming, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Uri),
                modifier = Modifier.weight(2f))
            OutlinedTextField(port, { port = it.filter(Char::isDigit) }, label = { Text("Port") }, singleLine = true,
                enabled = !state.streaming, keyboardOptions = KeyboardOptions(keyboardType = KeyboardType.Number),
                modifier = Modifier.weight(1f))
        }
        Text("Frame rate: ${fps.toInt()} fps", color = Color.White, fontSize = 12.sp)
        Slider(fps, { fps = it }, valueRange = 2f..20f, steps = 17, enabled = !state.streaming,
            colors = SliderDefaults.colors(thumbColor = Accent, activeTrackColor = Accent))
        Button(
            onClick = { if (state.streaming) onStop() else onStart(host, port.toIntOrNull() ?: 8765, fps.toInt(), 70) },
            enabled = state.streaming || host.isNotBlank(),
            colors = ButtonDefaults.buttonColors(containerColor = if (state.streaming) Color(0xFFDC2626) else Accent),
            modifier = Modifier.fillMaxWidth().height(50.dp)
        ) { Text(if (state.streaming) "Stop streaming" else "Start streaming", fontWeight = FontWeight.Bold) }
        Column(Modifier.fillMaxWidth().background(Color(0xFF27272A), RoundedCornerShape(10.dp)).padding(12.dp)) {
            Text(state.status, color = if (state.connected) Accent else Color.White, fontWeight = FontWeight.SemiBold, fontSize = 13.sp)
            listOf(
                "Resolution" to state.resolution,
                "Frames sent / dropped" to "${state.framesSent} / ${state.framesDropped}",
                "Frame rate" to "%.1f fps".format(state.fps),
                "IMU samples sent" to state.imuSent.toString(),
                "Bandwidth" to "%.0f kbit/s".format(state.kbps),
            ).forEach { (k, v) ->
                Row(Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.SpaceBetween) {
                    Text(k, color = Color(0xFFA1A1AA), fontSize = 12.sp)
                    Text(v, color = Color.White, fontSize = 12.sp, fontFamily = FontFamily.Monospace)
                }
            }
        }
    }
}
