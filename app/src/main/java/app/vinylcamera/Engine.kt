package app.vinylcamera

import java.nio.ByteBuffer

/** Native reconstruction engine and frame recorder (see src/main/cpp). */
object Engine {
    init { System.loadLibrary("vinyl") }

    interface Listener {
        fun onProgress(fraction: Float, step: String)
        fun onError(reason: String)
        fun onInfo(rpm: Float, pitch: Float, linked: Float, turns: Int, frames: Int)
    }

    external fun open(path: String, width: Int, height: Int): Long
    external fun push(recorder: Long, luma: ByteBuffer, stride: Int, x: Int, y: Int, turned: Boolean): Boolean
    external fun finish(recorder: Long): Boolean
    external fun inspect(luma: ByteBuffer, stride: Int, x: Int, y: Int, width: Int, height: Int): FloatArray
    external fun patch(luma: ByteBuffer, stride: Int, x: Int, y: Int, size: Int, out: IntArray)
    external fun process(path: String, width: Int, height: Int, times: DoubleArray, brightGrooves: Boolean, listener: Listener): FloatArray?
    external fun cancel()
    external fun log(): String
    external fun note(text: String)

    const val SAMPLE_RATE = 24000
}
