// Bridge between the Kotlin app and the engine, plus the raw frame recorder.
#include <android/log.h>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <fcntl.h>
#include <jni.h>
#include <mutex>
#include <sys/mman.h>
#include <unistd.h>
#include "dsp.h"
#include "engine.h"

namespace {
std::mutex logLock; std::string logText;
void sink(const char* s) { __android_log_write(ANDROID_LOG_INFO, "vinyl", s); std::lock_guard<std::mutex> g(logLock); if (logText.size() < 60000) { logText += s; logText += '\n'; } }

// Copies the picture region to memory at camera speed and writes it out on its own thread.
struct Recorder {
    int fd, w, h; size_t size; std::deque<std::vector<uint8_t>> full; std::vector<std::vector<uint8_t>> idle; std::mutex m; std::condition_variable cv; bool closing = false, failed = false; std::thread th;
    Recorder(int fd, int w, int h, int buffers) : fd(fd), w(w), h(h), size(size_t(w) * h) { for (int i = 0; i < buffers; i++) idle.emplace_back(size); th = std::thread([this] { run(); }); }
    void run() {
        for (;;) { std::vector<uint8_t> b; { std::unique_lock<std::mutex> l(m); cv.wait(l, [&] { return closing || !full.empty(); }); if (full.empty()) return; b = std::move(full.front()); full.pop_front(); }
            for (size_t o = 0; o < size && !failed;) { ssize_t n = write(fd, b.data() + o, size - o); if (n <= 0) failed = true; else o += n; }
            std::lock_guard<std::mutex> l(m); idle.push_back(std::move(b)); } }
    // Returns false when storage can't keep up and the frame is skipped.
    bool push(const uint8_t* p, int stride, int x0, int y0, bool turn) {
        std::vector<uint8_t> b; { std::lock_guard<std::mutex> l(m); if (failed || idle.empty()) return false; b = std::move(idle.back()); idle.pop_back(); }
        const uint8_t* s = p + size_t(y0) * stride + x0;
        if (!turn) for (int y = 0; y < h; y++) std::memcpy(&b[size_t(y) * w], s + size_t(y) * stride, w);
        else for (int by = 0; by < w; by += 32) for (int bx = 0; bx < h; bx += 32) for (int y = by; y < std::min(w, by + 32); y++) for (int x = bx; x < std::min(h, bx + 32); x++) b[size_t(x) * w + y] = s[size_t(y) * stride + x];
        { std::lock_guard<std::mutex> l(m); full.push_back(std::move(b)); } cv.notify_one(); return true;
    }
    bool finish() { { std::lock_guard<std::mutex> l(m); closing = true; } cv.notify_one(); th.join(); close(fd); return !failed; }
};
std::atomic<bool> cancelFlag{false};
}  // namespace

#define FN(ret, name) extern "C" JNIEXPORT ret JNICALL Java_app_vinylcamera_Engine_##name

FN(jlong, open)(JNIEnv* e, jobject, jstring path, jint w, jint h) {
    const char* p = e->GetStringUTFChars(path, nullptr); int fd = open(p, O_CREAT | O_TRUNC | O_WRONLY, 0600); e->ReleaseStringUTFChars(path, p); if (fd < 0) return 0;
    return reinterpret_cast<jlong>(new Recorder(fd, w, h, int(std::min<int64_t>(96, 300000000LL / (int64_t(w) * h)))));
}
FN(jboolean, push)(JNIEnv* e, jobject, jlong r, jobject buf, jint stride, jint x, jint y, jboolean turn) { return reinterpret_cast<Recorder*>(r)->push(static_cast<uint8_t*>(e->GetDirectBufferAddress(buf)), stride, x, y, turn); }
FN(jboolean, finish)(JNIEnv*, jobject, jlong r) { auto* p = reinterpret_cast<Recorder*>(r); bool ok = p->finish(); delete p; return ok; }

// {pitch, contrast, coverage, angle, brightness, clipped, turned} for the picture region
FN(jfloatArray, inspect)(JNIEnv* e, jobject, jobject buf, jint stride, jint x, jint y, jint w, jint h) {
    auto* p = static_cast<uint8_t*>(e->GetDirectBufferAddress(buf)) + size_t(y) * stride + x; auto a = vinyl::inspect(p, w, h, stride);
    std::vector<uint8_t> t(size_t(w) * h); for (int by = 0; by < h; by += 32) for (int bx = 0; bx < w; bx += 32) for (int i = by; i < std::min(h, by + 32); i++) for (int j = bx; j < std::min(w, bx + 32); j++) t[size_t(j) * h + i] = p[size_t(i) * stride + j];
    auto b = vinyl::inspect(t.data(), h, w, h); bool turn = b.coverage * b.contrast > a.coverage * a.contrast; const auto& q = turn ? b : a;
    float v[7] = {q.pitchPx, q.contrast, q.coverage, q.angleDeg, q.brightness, q.clipped, turn ? 1.f : 0.f}; auto o = e->NewFloatArray(7); e->SetFloatArrayRegion(o, 0, 7, v); return o;
}
// Full-resolution patch for the focus magnifier.
FN(void, patch)(JNIEnv* e, jobject, jobject buf, jint stride, jint x, jint y, jint n, jintArray out) {
    auto* p = static_cast<uint8_t*>(e->GetDirectBufferAddress(buf)) + size_t(y) * stride + x; int lo = 255, hi = 0; for (int i = 0; i < n; i += 3) for (int j = 0; j < n; j += 3) { int v = p[size_t(i) * stride + j]; lo = std::min(lo, v); hi = std::max(hi, v); }
    std::vector<jint> o(size_t(n) * n); float k = 255.f / std::max(24, hi - lo); for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) { int v = std::clamp(int((p[size_t(i) * stride + j] - lo) * k), 0, 255); o[size_t(i) * n + j] = int(0xff000000u | unsigned(v * 0x010101)); } e->SetIntArrayRegion(out, 0, n * n, o.data());
}
FN(void, cancel)(JNIEnv*, jobject) { cancelFlag = true; }
FN(jstring, log)(JNIEnv* e, jobject) { std::lock_guard<std::mutex> g(logLock); return e->NewStringUTF(logText.c_str()); }
FN(void, note)(JNIEnv* e, jobject, jstring s) { const char* p = e->GetStringUTFChars(s, nullptr); vinyl::logSink = sink; vinyl::logLine(p); e->ReleaseStringUTFChars(s, p); }

// Returns audio, or null with the reason passed to listener.onError.
FN(jfloatArray, process)(JNIEnv* e, jobject, jstring path, jint w, jint h, jdoubleArray times, jboolean bright, jobject listener) {
    vinyl::logSink = sink; cancelFlag = false; jclass c = e->GetObjectClass(listener); auto onP = e->GetMethodID(c, "onProgress", "(FLjava/lang/String;)V"), onE = e->GetMethodID(c, "onError", "(Ljava/lang/String;)V"), onI = e->GetMethodID(c, "onInfo", "(FFFII)V");
    auto fail = [&](const char* s) { auto j = e->NewStringUTF(s); e->CallVoidMethod(listener, onE, j); return nullptr; };
    const char* p = e->GetStringUTFChars(path, nullptr); int fd = open(p, O_RDONLY); e->ReleaseStringUTFChars(path, p); if (fd < 0) return fail("The recording file is missing.");
    vinyl::Input in; in.width = w; in.height = h; in.count = std::min<int64_t>(e->GetArrayLength(times), lseek(fd, 0, SEEK_END) / (int64_t(w) * h)); in.time.resize(in.count); e->GetDoubleArrayRegion(times, 0, in.count, in.time.data());
    if (in.count < 60) { close(fd); return fail("The recording is too short."); }
    size_t len = size_t(w) * h * in.count; void* map = mmap(nullptr, len, PROT_READ, MAP_SHARED, fd, 0); close(fd); if (map == MAP_FAILED) return fail("The recording couldn't be opened."); in.px = static_cast<uint8_t*>(map);
    vinyl::Options o; o.threads = std::clamp(int(std::thread::hardware_concurrency()) - 1, 2, 8); o.brightGrooves = bright; o.cancelled = [] { return cancelFlag.load(); };
    // Progress may be reported from worker threads, so attach as needed.
    JavaVM* vm; e->GetJavaVM(&vm); auto self = std::this_thread::get_id(); std::mutex pm; float shown = -1; auto g = e->NewGlobalRef(listener);
    o.progress = [&](float f, const std::string& s) { std::lock_guard<std::mutex> l(pm); if (f < shown + .004f && f < 1) return; shown = f; JNIEnv* q = e; bool att = std::this_thread::get_id() != self; if (att && vm->AttachCurrentThread(&q, nullptr) != JNI_OK) return; auto j = q->NewStringUTF(s.c_str()); q->CallVoidMethod(g, onP, f, j); q->DeleteLocalRef(j); if (att) vm->DetachCurrentThread(); };
    vinyl::Result r; try { r = vinyl::reconstruct(in, o); } catch (const std::bad_alloc&) { r.ok = false; r.error = "The phone ran out of memory. Close other apps, or record for less time."; }
    munmap(map, len); e->DeleteGlobalRef(g); if (!r.ok) return fail(r.error.c_str());
    e->CallVoidMethod(listener, onI, jfloat(r.rpm), jfloat(r.pitchPx), jfloat(r.closure), jint(r.turns), jint(r.framesUsed)); auto a = e->NewFloatArray(jsize(r.audio.size())); e->SetFloatArrayRegion(a, 0, jsize(r.audio.size()), r.audio.data()); return a;
}
