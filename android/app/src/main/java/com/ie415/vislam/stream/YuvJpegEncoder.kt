package com.ie415.vislam.stream

import android.graphics.ImageFormat
import android.graphics.Rect
import android.graphics.YuvImage
import androidx.camera.core.ImageProxy
import java.io.ByteArrayOutputStream

/** Converts a YUV_420_888 ImageProxy to JPEG (raw sensor orientation, no rotation). */
object YuvJpegEncoder {

    fun encode(image: ImageProxy, quality: Int): ByteArray {
        val nv21 = toNv21(image)
        val yuv = YuvImage(nv21, ImageFormat.NV21, image.width, image.height, null)
        val out = ByteArrayOutputStream(image.width * image.height / 6)
        yuv.compressToJpeg(Rect(0, 0, image.width, image.height), quality, out)
        return out.toByteArray()
    }

    private fun toNv21(image: ImageProxy): ByteArray {
        val w = image.width
        val h = image.height
        val out = ByteArray(w * h * 3 / 2)
        val yPlane = image.planes[0]
        val uPlane = image.planes[1]
        val vPlane = image.planes[2]

        // Y
        val yBuf = yPlane.buffer
        val yRow = yPlane.rowStride
        var pos = 0
        if (yRow == w) {
            yBuf.position(0)
            yBuf.get(out, 0, w * h)
            pos = w * h
        } else {
            for (r in 0 until h) {
                yBuf.position(r * yRow)
                yBuf.get(out, pos, w)
                pos += w
            }
        }

        // interleaved V/U (NV21)
        val uBuf = uPlane.buffer
        val vBuf = vPlane.buffer
        val uRow = uPlane.rowStride
        val uPix = uPlane.pixelStride
        val vRow = vPlane.rowStride
        val vPix = vPlane.pixelStride
        for (r in 0 until h / 2) {
            for (c in 0 until w / 2) {
                out[pos++] = vBuf.get(r * vRow + c * vPix)
                out[pos++] = uBuf.get(r * uRow + c * uPix)
            }
        }
        return out
    }
}
