package app.vinylcamera

import android.annotation.SuppressLint
import android.content.Context
import android.graphics.ImageFormat
import android.graphics.SurfaceTexture
import android.hardware.camera2.*
import android.hardware.camera2.params.OutputConfiguration
import android.hardware.camera2.params.SessionConfiguration
import android.media.Image
import android.media.ImageReader
import android.os.Handler
import android.os.HandlerThread
import android.util.Range
import android.util.Size
import android.view.Surface

/** Drives the closest-focusing back camera with fully manual exposure and focus. */
class MacroCamera(context: Context, private val onFrame: (Image) -> Unit, private val onError: (String) -> Unit) {
    /** [physicalId] is set when the lens can only be reached through a combined camera. */
    data class Lens(val openId: String, val physicalId: String?, val chars: CameraCharacteristics, val size: Size, val fps: Int) {
        val nearest get() = chars[CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE] ?: 0f          // dioptres
        val iso: Range<Int> get() = chars[CameraCharacteristics.SENSOR_INFO_SENSITIVITY_RANGE] ?: Range(100, 800)
        val focal get() = chars[CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS]?.minOrNull() ?: 0f
        val label get() = "%.1f mm lens, focuses to %.0f mm, %dx%d at %d fps".format(focal, if (nearest > 0) 1000 / nearest else 0f, size.width, size.height, fps)
    }

    private val manager = context.getSystemService(CameraManager::class.java)
    private val thread = HandlerThread("camera").apply { start() }
    private val handler = Handler(thread.looper)
    private val frames = HandlerThread("frames").apply { start() }
    private var device: CameraDevice? = null
    private var session: CameraCaptureSession? = null
    private var reader: ImageReader? = null
    private var preview: Surface? = null
    private var generation = 0

    val lenses: List<Lens> by lazy { findLenses() }
    var lens: Lens? = null; private set
    var focus = 0f          // dioptres
    var iso = 200
    var exposureNs = 125_000L
    var torch = false

    private fun findLenses(): List<Lens> {
        val out = mutableListOf<Lens>()
        for (id in manager.cameraIdList) {
            val c = manager.getCameraCharacteristics(id)
            if (c[CameraCharacteristics.LENS_FACING] != CameraCharacteristics.LENS_FACING_BACK) continue
            val physical = c.physicalCameraIds
            if (physical.isEmpty()) describe(id, null, c)?.let(out::add)
            else for (p in physical) runCatching { describe(id, p, manager.getCameraCharacteristics(p))?.let(out::add) }
        }
        // Closest focus first; between equals, the wider lens is the macro one on phones.
        return out.sortedWith(compareByDescending<Lens> { it.nearest }.thenBy { it.focal })
    }

    private fun describe(openId: String, physicalId: String?, c: CameraCharacteristics): Lens? {
        val caps = c[CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES] ?: return null
        Engine.note("camera $openId/$physicalId: caps ${caps.joinToString(",")} focal ${c[CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS]?.joinToString()} near ${c[CameraCharacteristics.LENS_INFO_MINIMUM_FOCUS_DISTANCE]}")
        if (CameraCharacteristics.REQUEST_AVAILABLE_CAPABILITIES_MANUAL_SENSOR !in caps) return null
        val map = c[CameraCharacteristics.SCALER_STREAM_CONFIGURATION_MAP] ?: return null
        val sizes = map.getOutputSizes(ImageFormat.YUV_420_888) ?: return null
        fun rate(s: Size) = map.getOutputMinFrameDuration(ImageFormat.YUV_420_888, s).let { if (it <= 0) 30 else if (it <= 16_800_000) 60 else if (it <= 33_500_000) 30 else 0 }
        val usable = sizes.filter { it.height >= 700 && it.width <= 4100 && rate(it) >= 30 }
        val best = (usable.filter { it.width * 9 == it.height * 16 }.ifEmpty { usable }).maxWithOrNull(compareBy<Size> { it.width }.thenBy { rate(it) }) ?: return null
        return Lens(openId, physicalId, c, best, rate(best))
    }

    @SuppressLint("MissingPermission")
    fun open(texture: SurfaceTexture, which: Lens) {
        close(); val gen = ++generation; lens = which
        focus = which.nearest; iso = which.iso.clamp(400)
        if (which.size.width * 9 == which.size.height * 16) texture.setDefaultBufferSize(1920, 1080) else texture.setDefaultBufferSize(which.size.width.coerceAtMost(1440), which.size.height.coerceAtMost(1080))
        val view = Surface(texture); preview = view
        val r = ImageReader.newInstance(which.size.width, which.size.height, ImageFormat.YUV_420_888, 5); reader = r
        r.setOnImageAvailableListener({ src -> runCatching { src.acquireNextImage() }.getOrNull()?.use { if (gen == generation) onFrame(it) } }, Handler(frames.looper))
        Engine.note("lens ${which.openId}/${which.physicalId}: ${which.label}")
        try {
            manager.openCamera(which.openId, object : CameraDevice.StateCallback() {
                override fun onOpened(d: CameraDevice) { if (gen != generation) { d.close(); return }; device = d; start(d, which, view, r.surface) }
                override fun onDisconnected(d: CameraDevice) { d.close() }
                override fun onError(d: CameraDevice, error: Int) { d.close(); if (gen == generation) onError("The camera stopped (error $error). Close other camera apps and try again.") }
            }, handler)
        } catch (e: Exception) { onError("The camera couldn't be opened: ${e.message}") }
    }

    private fun start(d: CameraDevice, l: Lens, vararg targets: Surface) {
        val outputs = targets.map { s -> OutputConfiguration(s).apply { l.physicalId?.let(::setPhysicalCameraId) } }
        val cb = object : CameraCaptureSession.StateCallback() {
            override fun onConfigured(s: CameraCaptureSession) { session = s; apply() }
            override fun onConfigureFailed(s: CameraCaptureSession) { onError("This lens can't stream at ${l.size}. Tap Lens to try another one.") }
        }
        try { d.createCaptureSession(SessionConfiguration(SessionConfiguration.SESSION_REGULAR, outputs, { handler.post(it) }, cb)) }
        catch (e: Exception) { onError("The camera couldn't start: ${e.message}") }
    }

    /** Sends the current focus, exposure and light settings to the camera. */
    fun apply() {
        val s = session ?: return; val d = device ?: return; val l = lens ?: return
        runCatching {
            val b = d.createCaptureRequest(CameraDevice.TEMPLATE_RECORD)
            preview?.let(b::addTarget); reader?.surface?.let(b::addTarget)
            b[CaptureRequest.CONTROL_MODE] = CameraMetadata.CONTROL_MODE_AUTO
            b[CaptureRequest.CONTROL_AE_MODE] = CameraMetadata.CONTROL_AE_MODE_OFF
            b[CaptureRequest.CONTROL_AF_MODE] = CameraMetadata.CONTROL_AF_MODE_OFF
            b[CaptureRequest.LENS_FOCUS_DISTANCE] = focus
            val range = l.chars[CameraCharacteristics.SENSOR_INFO_EXPOSURE_TIME_RANGE]
            b[CaptureRequest.SENSOR_EXPOSURE_TIME] = range?.clamp(exposureNs) ?: exposureNs
            b[CaptureRequest.SENSOR_SENSITIVITY] = l.iso.clamp(iso)
            b[CaptureRequest.SENSOR_FRAME_DURATION] = 1_000_000_000L / l.fps
            b[CaptureRequest.CONTROL_VIDEO_STABILIZATION_MODE] = CameraMetadata.CONTROL_VIDEO_STABILIZATION_MODE_OFF
            b[CaptureRequest.LENS_OPTICAL_STABILIZATION_MODE] = CameraMetadata.LENS_OPTICAL_STABILIZATION_MODE_OFF
            b[CaptureRequest.NOISE_REDUCTION_MODE] = CameraMetadata.NOISE_REDUCTION_MODE_OFF
            b[CaptureRequest.EDGE_MODE] = CameraMetadata.EDGE_MODE_OFF
            b[CaptureRequest.FLASH_MODE] = if (torch) CameraMetadata.FLASH_MODE_TORCH else CameraMetadata.FLASH_MODE_OFF
            // On a combined camera, ask for the lens's own field of view so that it is the one in use.
            if (l.physicalId != null) manager.getCameraCharacteristics(l.openId).let { c ->
                val main = c[CameraCharacteristics.LENS_INFO_AVAILABLE_FOCAL_LENGTHS]?.minOrNull() ?: l.focal
                c[CameraCharacteristics.CONTROL_ZOOM_RATIO_RANGE]?.let { z -> b[CaptureRequest.CONTROL_ZOOM_RATIO] = if (l.focal < main - .1f) z.lower else 1f }
            }
            s.setRepeatingRequest(b.build(), null, handler)
        }.onFailure { onError("The camera rejected these settings: ${it.message}") }
    }

    fun close() { generation++; runCatching { session?.close() }; runCatching { device?.close() }; runCatching { reader?.close() }; preview?.release(); session = null; device = null; reader = null; preview = null }
}
