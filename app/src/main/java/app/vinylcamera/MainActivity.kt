package app.vinylcamera

import android.Manifest
import android.app.Activity
import android.content.ContentValues
import android.content.Context
import android.content.Intent
import android.content.pm.ApplicationInfo
import android.content.pm.PackageManager
import android.graphics.*
import android.media.AudioAttributes
import android.media.Image
import android.media.MediaPlayer
import android.net.Uri
import android.os.Bundle
import android.os.Environment
import android.os.Handler
import android.os.Looper
import android.provider.MediaStore
import android.view.*
import android.widget.*
import java.io.File
import java.nio.ByteBuffer
import java.nio.ByteOrder
import java.text.SimpleDateFormat
import java.util.Date
import java.util.Locale
import kotlin.concurrent.thread
import kotlin.math.abs
import kotlin.math.min

private const val AMBER = 0xFFE8A33D.toInt()
private const val CREAM = 0xFFF3EBDD.toInt()
private const val MUTED = 0xFFA89E8E.toInt()
private const val GREEN = 0xFF7FC97F.toInt()
private const val PATCH = 160

class MainActivity : Activity() {
    private enum class Mode { VIEW, RECORDING, PROCESSING, DONE }

    /** The part of the sensor picture that is used; [turned] when grooves run along its long side. */
    private data class Region(val x: Int, val y: Int, val w: Int, val h: Int, val turned: Boolean) {
        val outW get() = if (turned) h else w
        val outH get() = if (turned) w else h
    }

    private lateinit var camera: MacroCamera
    private lateinit var texture: TextureView
    private lateinit var frameBox: Overlay
    private lateinit var magnifier: ImageView
    private lateinit var status: TextView
    private lateinit var detail: TextView
    private lateinit var controls: LinearLayout
    private lateinit var results: LinearLayout
    private lateinit var listen: LinearLayout
    private lateinit var bar: ProgressBar
    private lateinit var main: Button
    private lateinit var focusBar: SeekBar
    private lateinit var isoBar: SeekBar
    private lateinit var lengthButton: Button
    private lateinit var playButton: Button
    private lateinit var seek: SeekBar

    private val ui = Handler(Looper.getMainLooper())
    @Volatile private var mode = Mode.VIEW
    @Volatile private var turned = false
    @Volatile private var recorder = 0L
    @Volatile private var region: Region? = null
    private val lock = Any()
    private val times = ArrayList<Double>()
    private var firstStamp = 0L
    private var skipped = 0
    private var counter = 0
    private var seconds = 40
    private var lensIndex = 0
    private val pixels = IntArray(PATCH * PATCH)
    private val raw by lazy { File(cacheDir, "recording.raw") }
    private var player: MediaPlayer? = null
    private var saved: Uri? = null
    private var brightGrooves = false

    override fun onCreate(state: Bundle?) {
        super.onCreate(state)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        val test = testClip(); if (test == null) raw.delete()
        camera = MacroCamera(this, ::onFrame) { msg -> ui.post { say("Camera problem", msg, AMBER) } }
        setContentView(buildUi())
        texture.surfaceTextureListener = object : TextureView.SurfaceTextureListener {
            override fun onSurfaceTextureAvailable(s: SurfaceTexture, w: Int, h: Int) = startCamera()
            override fun onSurfaceTextureSizeChanged(s: SurfaceTexture, w: Int, h: Int) {}
            override fun onSurfaceTextureDestroyed(s: SurfaceTexture): Boolean { camera.close(); return true }
            override fun onSurfaceTextureUpdated(s: SurfaceTexture) {}
        }
        if (test != null) { region = test; process(); return }
        if (!allowed()) requestPermissions(arrayOf(Manifest.permission.CAMERA), 1)
    }

    /** Debug builds only: processes a clip placed in the cache, for testing without a turntable. */
    private fun testClip(): Region? {
        if (applicationInfo.flags and ApplicationInfo.FLAG_DEBUGGABLE == 0) return null
        val w = intent.getIntExtra("test_w", 0); val h = intent.getIntExtra("test_h", 0); val fps = intent.getIntExtra("test_fps", 60)
        if (w <= 0 || h <= 0 || !raw.exists()) return null
        for (i in 0 until (raw.length() / (w.toLong() * h)).toInt()) times.add(i / fps.toDouble())
        return Region(0, 0, w, h, false)
    }

    /** Debug builds only: a test tone, to check saving and playback without a recording. */
    private fun testTone() = if (applicationInfo.flags and ApplicationInfo.FLAG_DEBUGGABLE != 0 && intent.getBooleanExtra("test_tone", false)) FloatArray(Engine.SAMPLE_RATE * 20) { .2f * kotlin.math.sin(it * .1f) } else null

    private fun allowed() = checkSelfPermission(Manifest.permission.CAMERA) == PackageManager.PERMISSION_GRANTED

    override fun onRequestPermissionsResult(code: Int, names: Array<out String>, grants: IntArray) {
        if (allowed()) startCamera() else say("Camera access is off", "Vinyl Camera reads the grooves with the camera. Allow it in Settings, Apps, Vinyl Camera, Permissions.", AMBER)
    }

    override fun onResume() { super.onResume(); if (mode == Mode.VIEW) startCamera() }
    override fun onPause() { if (mode == Mode.RECORDING) stopRecording(cancel = true); player?.takeIf { it.isPlaying }?.pause(); camera.close(); super.onPause() }
    override fun onDestroy() { Engine.cancel(); player?.release(); if (isFinishing && mode != Mode.PROCESSING) raw.delete(); super.onDestroy() }

    private fun startCamera() {
        val s = texture.surfaceTexture ?: return
        if (!allowed() || mode != Mode.VIEW) return
        val all = camera.lenses
        if (all.isEmpty()) { say("No suitable camera", "This phone doesn't give apps manual control of a back camera.", AMBER); return }
        val lens = all[lensIndex % all.size]
        region = null; camera.open(s, lens)
        focusBar.progress = 1000; isoBar.progress = ((camera.iso - lens.iso.lower) * 1000f / (lens.iso.upper - lens.iso.lower)).toInt()
        say("Point at the record", lens.label, CREAM)
    }

    // ---- frames ------------------------------------------------------------------------------

    private fun regionFor(width: Int, height: Int, turned: Boolean, fps: Int): Region {
        val along = if (fps >= 50) 1400 else 2000
        val w = min(if (turned) along else 1600, width) and 7.inv()
        val h = min(if (turned) 1600 else along, height) and 7.inv()
        return Region((width - w) / 2, (height - h) / 2, w, h, turned)
    }

    private fun onFrame(img: Image) {
        val plane = img.planes[0]; val fps = camera.lens?.fps ?: 30
        val r = region?.takeIf { it.turned == turned || mode == Mode.RECORDING } ?: regionFor(img.width, img.height, turned, fps).also { region = it; ui.post { frameBox.set(img.width, img.height, it.x, it.y, it.w, it.h) } }
        if (mode == Mode.RECORDING) {
            var done = false; var at = 0.0
            synchronized(lock) {
                if (recorder == 0L) return
                if (times.isEmpty()) firstStamp = img.timestamp
                at = (img.timestamp - firstStamp) / 1e9
                if (Engine.push(recorder, plane.buffer, plane.rowStride, r.x, r.y, r.turned)) times.add(at) else skipped++
                done = at >= seconds
            }
            if (counter++ % 6 == 0) ui.post { if (mode == Mode.RECORDING) { bar.progress = (at / seconds * 1000).toInt(); status.text = "Filming: %d s left".format((seconds - at).toInt().coerceAtLeast(0)) } }
            if (done) ui.post { stopRecording(cancel = false) }
            return
        }
        if (mode != Mode.VIEW || counter++ % 6 != 0) return
        val q = Engine.inspect(plane.buffer, plane.rowStride, r.x, r.y, r.w, r.h)
        Engine.patch(plane.buffer, plane.rowStride, (img.width - PATCH) / 2, (img.height - PATCH) / 2, PATCH, pixels)
        val bmp = Bitmap.createBitmap(pixels, PATCH, PATCH, Bitmap.Config.ARGB_8888)
        if (q[2] > .2f) turned = q[6] > .5f
        ui.post { if (mode == Mode.VIEW) { magnifier.setImageBitmap(bmp); guide(q) } }
    }

    /** One instruction at a time, most important first. */
    private fun guide(q: FloatArray) {
        val (pitch, contrast, coverage, angle, light) = q
        val numbers = if (pitch > 0) "%.1f px per groove, contrast %.0f%%, %.0f%% readable".format(pitch, contrast * 100, coverage * 100) else "No grooves found yet"
        val (title, ok) = when {
            q[5] > .15f -> "Too bright: lower Brightness" to false
            light < .05f -> "Too dark: add light or raise Brightness" to false
            pitch == 0f -> "Bring the lens 2 to 4 cm from the record and adjust Focus" to false
            pitch < 6f -> "Move closer: grooves are too small" to false
            abs(angle) > 12f -> "Turn the phone so the grooves run straight" to false
            contrast < .06f -> "Move the light until the grooves stand out" to false
            coverage < .3f -> "Adjust Focus until more grooves are sharp" to false
            else -> "Ready: hold still and film" to true
        }
        say(title, numbers, if (ok) GREEN else CREAM); frameBox.good = ok; frameBox.invalidate()
    }

    // ---- recording and processing ------------------------------------------------------------

    private fun startRecording() {
        val r = region ?: return; val fps = camera.lens?.fps ?: 30
        val need = r.w.toLong() * r.h * fps * seconds + 500_000_000L
        if (cacheDir.usableSpace < need) { toast("Filming needs %.1f GB of free space for a moment. Free some up or film for less time.".format(need / 1e9)); return }
        player?.release(); player = null
        synchronized(lock) { times.clear(); skipped = 0; recorder = Engine.open(raw.path, r.outW, r.outH); if (recorder == 0L) { toast("The recording couldn't be started."); return }; mode = Mode.RECORDING }
        Engine.note("record ${r.outW}x${r.outH} turned=${r.turned} fps=$fps iso=${camera.iso} focus=${camera.focus}")
        show(); bar.progress = 0; say("Filming", "Don't touch the phone or the table.", CREAM)
    }

    private fun stopRecording(cancel: Boolean) {
        val rec: Long; synchronized(lock) { rec = recorder; recorder = 0L }
        if (rec == 0L) return
        if (cancel) { mode = Mode.VIEW; thread { Engine.finish(rec); raw.delete() }; show(); return }
        mode = Mode.PROCESSING; show(); camera.close(); say("Saving the film", "", CREAM)
        thread { val ok = Engine.finish(rec); Engine.note("frames ${times.size} skipped $skipped"); if (ok) ui.post { process() } else ui.post { finishWith(null, "The phone's storage filled up while filming.") } }
    }

    private fun process() {
        val r = region ?: return; mode = Mode.PROCESSING; show()
        val stamps = synchronized(lock) { times.toDoubleArray() }; val began = System.currentTimeMillis()
        thread(name = "engine") {
            var reason = "Something went wrong."; var summary = ""
            val tone = testTone(); val audio = tone ?: Engine.process(raw.path, r.outW, r.outH, stamps, brightGrooves, object : Engine.Listener {
                override fun onProgress(fraction: Float, step: String) { ui.post { if (mode == Mode.PROCESSING) { bar.progress = (fraction * 1000).toInt(); say(step, "This takes a few minutes. Keep the app open.", CREAM) } } }
                override fun onError(reason_: String) { reason = reason_ }
                override fun onInfo(rpm: Float, pitch: Float, linked: Float, turns: Int, frames: Int) { summary = "%d turns of groove read at %.1f rpm".format(turns, rpm) }
            })
            Engine.note("took ${(System.currentTimeMillis() - began) / 1000} s, ${audio?.size ?: 0} samples: ${if (audio == null) reason else summary}")
            val uri = audio?.let { runCatching { save(it) }.onFailure { e -> Engine.note("save failed: $e") }.getOrNull() }; if (uri != null) Engine.note("saved $uri")
            ui.post { if (!isDestroyed) { if (audio != null && uri == null) finishWith(null, "The sound couldn't be saved.") else finishWith(uri, if (audio == null) reason else "$summary. Saved in Music/Vinyl Camera.") } }
        }
    }

    private fun save(audio: FloatArray): Uri {
        val pcm = ByteBuffer.allocate(44 + audio.size * 2).order(ByteOrder.LITTLE_ENDIAN); val rate = Engine.SAMPLE_RATE
        pcm.put("RIFF".toByteArray()).putInt(36 + audio.size * 2).put("WAVEfmt ".toByteArray()).putInt(16).putShort(1).putShort(1).putInt(rate).putInt(rate * 2).putShort(2).putShort(16).put("data".toByteArray()).putInt(audio.size * 2)
        for (v in audio) pcm.putShort((v.coerceIn(-1f, 1f) * 32767).toInt().toShort())
        val name = "Record " + SimpleDateFormat("yyyy-MM-dd HH.mm.ss", Locale.US).format(Date()) + ".wav"
        val uri = contentResolver.insert(MediaStore.Audio.Media.EXTERNAL_CONTENT_URI, ContentValues().apply {
            put(MediaStore.Audio.Media.DISPLAY_NAME, name); put(MediaStore.Audio.Media.MIME_TYPE, "audio/x-wav"); put(MediaStore.Audio.Media.RELATIVE_PATH, Environment.DIRECTORY_MUSIC + "/Vinyl Camera")
        }) ?: error("no media store")
        contentResolver.openOutputStream(uri)!!.use { it.write(pcm.array()) }
        return uri
    }

    private fun finishWith(uri: Uri?, message: String) {
        mode = Mode.DONE; saved = uri; show()
        if (uri == null) { say("No sound this time", message, AMBER); return }
        say("Here is your record", message, GREEN); player?.release()
        player = MediaPlayer().apply {
            setAudioAttributes(AudioAttributes.Builder().setUsage(AudioAttributes.USAGE_MEDIA).setContentType(AudioAttributes.CONTENT_TYPE_MUSIC).build())
            setDataSource(this@MainActivity, uri); prepare(); seek.max = duration; setOnCompletionListener { playButton.text = "Play" }; start()
        }
        playButton.text = "Pause"; ui.post(object : Runnable { override fun run() { val p = player ?: return; if (mode != Mode.DONE) return; seek.progress = p.currentPosition; ui.postDelayed(this, 250) } })
    }

    // ---- interface ---------------------------------------------------------------------------

    private fun dp(v: Int) = (v * resources.displayMetrics.density).toInt()
    private fun toast(s: String) = Toast.makeText(this, s, Toast.LENGTH_LONG).show()
    private fun say(title: String, more: String, colour: Int) { status.text = title; status.setTextColor(colour); detail.text = more }
    private fun text(size: Float, colour: Int) = TextView(this).apply { textSize = size; setTextColor(colour) }
    private fun button(label: String, tap: (Button) -> Unit) = Button(this).apply { text = label; isAllCaps = false; setOnClickListener { tap(this) } }
    private fun row(vararg v: View) = LinearLayout(this).apply { v.forEach { addView(it, LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f)) } }
    private fun slider(label: String, change: (Float) -> Unit): Pair<View, SeekBar> {
        val s = SeekBar(this).apply { max = 1000; contentDescription = label; minimumHeight = dp(44); setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener {
            override fun onProgressChanged(b: SeekBar, p: Int, user: Boolean) { if (user) change(p / 1000f) }
            override fun onStartTrackingTouch(b: SeekBar) {}
            override fun onStopTrackingTouch(b: SeekBar) {} }) }
        return LinearLayout(this).apply { gravity = Gravity.CENTER_VERTICAL; addView(text(14f, MUTED).apply { text = label }, LinearLayout.LayoutParams(dp(84), -2)); addView(s, LinearLayout.LayoutParams(0, -2, 1f)) } to s
    }

    private fun buildUi(): View {
        texture = TextureView(this); frameBox = Overlay(this)
        magnifier = ImageView(this).apply { scaleType = ImageView.ScaleType.FIT_XY; setBackgroundColor(Color.BLACK); setPadding(dp(1), dp(1), dp(1), dp(1)); contentDescription = "Magnified view for focusing" }
        val stage = object : FrameLayout(this) { // the preview fills the width and is cropped top and bottom
            override fun onLayout(c: Boolean, l: Int, t: Int, r: Int, b: Int) { val w = r - l; val h = w * 16 / 9; val y = (b - t - h) / 2; texture.layout(0, y, w, y + h); frameBox.layout(0, y, w, y + h); val m = dp(132); magnifier.layout(w - m - dp(12), dp(12), w - dp(12), dp(12) + m) }
            override fun onMeasure(ws: Int, hs: Int) { super.onMeasure(ws, hs); val w = MeasureSpec.getSize(ws); for (v in listOf(texture, frameBox)) v.measure(MeasureSpec.makeMeasureSpec(w, MeasureSpec.EXACTLY), MeasureSpec.makeMeasureSpec(w * 16 / 9, MeasureSpec.EXACTLY)) }
        }.apply { clipChildren = true; addView(texture); addView(frameBox); addView(magnifier) }
        status = text(20f, CREAM).apply { typeface = Typeface.DEFAULT_BOLD; accessibilityLiveRegion = View.ACCESSIBILITY_LIVE_REGION_POLITE }; detail = text(14f, MUTED).apply { minLines = 2 }
        bar = ProgressBar(this, null, android.R.attr.progressBarStyleHorizontal).apply { max = 1000 }
        val (focusRow, f) = slider("Focus") { v -> camera.lens?.let { camera.focus = it.nearest * v; camera.apply() } }; focusBar = f
        val (isoRow, i) = slider("Brightness") { v -> camera.lens?.let { camera.iso = (it.iso.lower + v * (it.iso.upper - it.iso.lower)).toInt(); camera.apply() } }; isoBar = i
        lengthButton = button("$seconds s") { seconds = when (seconds) { 20 -> 40; 40 -> 60; else -> 20 }; it.text = "$seconds s" }
        controls = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; addView(focusRow); addView(isoRow)
            addView(row(button("Lamp off") { camera.torch = !camera.torch; it.text = if (camera.torch) "Lamp on" else "Lamp off"; camera.apply() }, button("Lens") { lensIndex++; startCamera() }, lengthButton)) }
        seek = SeekBar(this).apply { contentDescription = "Position"; setOnSeekBarChangeListener(object : SeekBar.OnSeekBarChangeListener { override fun onProgressChanged(b: SeekBar, p: Int, user: Boolean) { if (user) player?.seekTo(p) }; override fun onStartTrackingTouch(b: SeekBar) {}; override fun onStopTrackingTouch(b: SeekBar) {} }) }
        playButton = button("Play") { b -> player?.let { if (it.isPlaying) { it.pause(); b.text = "Play" } else { it.start(); b.text = "Pause" } } }
        listen = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; addView(seek)
            addView(row(playButton, button("Share") { saved?.let { u -> startActivity(Intent.createChooser(Intent(Intent.ACTION_SEND).setType("audio/wav").putExtra(Intent.EXTRA_STREAM, u).addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION), "Share sound")) } })) }
        results = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; addView(listen)
            addView(row(button("Retry inverted") { brightGrooves = !brightGrooves; player?.release(); player = null; process() }, button("Share log") { startActivity(Intent.createChooser(Intent(Intent.ACTION_SEND).setType("text/plain").putExtra(Intent.EXTRA_TEXT, Engine.log()), "Share log")) })) }
        main = button("") { when (mode) { Mode.VIEW -> startRecording(); Mode.RECORDING -> stopRecording(cancel = true); Mode.PROCESSING -> { Engine.cancel(); say("Stopping", "", CREAM) }; Mode.DONE -> { player?.release(); player = null; raw.delete(); brightGrooves = false; mode = Mode.VIEW; show(); startCamera() } } }.apply { textSize = 18f; minimumHeight = dp(60); backgroundTintList = android.content.res.ColorStateList.valueOf(AMBER); setTextColor(0xFF14120F.toInt()) }
        val panel = LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setPadding(dp(16), dp(12), dp(16), dp(12)); addView(status); addView(detail); addView(bar); addView(controls); addView(results); addView(main) }
        return LinearLayout(this).apply { orientation = LinearLayout.VERTICAL; setBackgroundColor(0xFF14120F.toInt()); addView(stage, LinearLayout.LayoutParams(-1, 0, 1f)); addView(panel, LinearLayout.LayoutParams(-1, -2))
            setOnApplyWindowInsetsListener { v, w -> val s = w.getInsets(WindowInsets.Type.systemBars() or WindowInsets.Type.displayCutout()); v.setPadding(s.left, s.top, s.right, s.bottom); w } }.also { show() }
    }

    private fun show() {
        controls.visibility = if (mode == Mode.VIEW) View.VISIBLE else View.GONE; magnifier.visibility = controls.visibility
        bar.visibility = if (mode == Mode.RECORDING || mode == Mode.PROCESSING) View.VISIBLE else View.GONE
        results.visibility = if (mode == Mode.DONE) View.VISIBLE else View.GONE
        listen.visibility = if (saved != null) View.VISIBLE else View.GONE
        main.text = when (mode) { Mode.VIEW -> "Film the record"; Mode.RECORDING, Mode.PROCESSING -> "Cancel"; Mode.DONE -> "Film another" }
    }

    /** Outlines the picture region that is read. The sensor is mounted sideways, so x and y swap on screen. */
    private class Overlay(c: Context) : View(c) {
        var good = false; private val box = RectF(); private val p = Paint(Paint.ANTI_ALIAS_FLAG).apply { style = Paint.Style.STROKE; strokeWidth = 2 * c.resources.displayMetrics.density }
        fun set(iw: Int, ih: Int, x: Int, y: Int, w: Int, h: Int) { box.set(y / ih.toFloat(), x / iw.toFloat(), (y + h) / ih.toFloat(), (x + w) / iw.toFloat()); invalidate() }
        override fun onDraw(c: Canvas) { p.color = if (good) GREEN else AMBER; c.drawRect(box.left * width, box.top * height, box.right * width, box.bottom * height, p) }
    }
}
