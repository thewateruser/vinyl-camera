// Desktop test tool: vinyl_cli frames.raw WIDTH HEIGHT FPS FIRST COUNT out.wav
#include "engine.h"
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <thread>
int main(int n, char** a) {
    if (n < 8) { std::puts("usage: vinyl_cli frames.raw WIDTH HEIGHT FPS FIRST COUNT out.wav"); return 2; }
    vinyl::Input in; in.width = std::atoi(a[2]); in.height = std::atoi(a[3]); double fps = std::atof(a[4]); size_t fs = size_t(in.width) * in.height; int fd = open(a[1], O_RDONLY); struct stat st; if (fd < 0 || fstat(fd, &st)) { std::perror(a[1]); return 1; }
    int total = int(st.st_size / fs), first = std::atoi(a[5]); in.count = std::min(std::atoi(a[6]), total - first); auto* p = (const uint8_t*)mmap(nullptr, st.st_size, PROT_READ, MAP_SHARED, fd, 0); in.px = p + fs * first; for (int i = 0; i < in.count; i++) in.time.push_back(i / fps);
    vinyl::Options o; o.threads = std::thread::hardware_concurrency(); auto t = std::chrono::steady_clock::now(); std::string last; o.progress = [&](float f, const std::string& s) { if (s != last) { last = s; std::fprintf(stderr, "%5.1fs %3.0f%% %s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(), f * 100, s.c_str()); } };
    auto r = vinyl::reconstruct(in, o); if (!r.ok) { std::fprintf(stderr, "failed: %s\n", r.error.c_str()); return 1; }
    std::printf("rpm %.2f rows/turn %.0f pitch %.2f frames %d/%d turns %d linked %.0f%% match %.2f audio %.1fs\n", r.rpm, r.rowsPerTurn, r.pitchPx, r.framesUsed, in.count, r.turns, r.closure * 100, r.matchQuality, r.audio.size() / double(r.sampleRate));
    FILE* f = std::fopen(a[7], "wb"); uint32_t dn = uint32_t(r.audio.size() * 2), sr = r.sampleRate, v; auto w4 = [&](uint32_t x) { v = x; std::fwrite(&v, 4, 1, f); }; std::fwrite("RIFF", 1, 4, f); w4(36 + dn); std::fwrite("WAVEfmt ", 1, 8, f); w4(16); w4(1 | 1 << 16); w4(sr); w4(sr * 2); w4(2 | 16 << 16); std::fwrite("data", 1, 4, f); w4(dn); for (float x : r.audio) { int16_t s = int16_t(x * 32767); std::fwrite(&s, 2, 1, f); } std::fclose(f);
}
