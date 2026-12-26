// Frame geometry and alignment: finds how each picture maps on to the record.
#pragma once
#include "dsp.h"
#include "engine.h"
#include <map>

#include <cstdio>
#define LOG(...) do { char l_[600]; std::snprintf(l_, sizeof l_, __VA_ARGS__); vinyl::logLine(l_); } while (0)

namespace vinyl {


constexpr int kStep = 2;            // image pixels per output row (along the groove)
constexpr int kPoly = 16;           // terms v^p u^q, p = 1..4, q = 0..3

struct Aligner {
    const Input& in; const Options& opt;
    int W, H, C, R, X0, half;       // grid: C columns (radial), R = 2*half+1 rows (tangential)
    double pitch = 10;              // groove spacing in pixels
    double N = 0;                   // rows per turn
    double turnTime = 1.8, rowsPerSec = 0;
    std::vector<double> geoX, geoXr, geoY;          // groove shape, radial and tangential corrections
    std::vector<float> bx, by, reach;               // base sampling position and usefulness per grid cell
    std::vector<double> t, tg, c, ce;               // per frame: rows, rows gradient, radial offset, radial gradient
    std::vector<uint8_t> good;
    double quality = 0;

    Aligner(const Input& i, const Options& o) : in(i), opt(o), W(i.width), H(i.height) {
        X0 = 24; C = W - 2 * X0; half = H / (2 * kStep) - 3; R = 2 * half + 1;
        geoX.assign(kPoly, 0); geoXr.assign(kPoly, 0); geoY.assign(kPoly, 0);
        t.assign(in.count, 0); tg = c = ce = t; good.assign(in.count, 1); reach.assign(size_t(R) * C, 1.f);
        rebuild();
    }
    double un(double x) const { return (x - C * 0.5) / (C * 0.5); }
    double vn(double r) const { return r / double(half); }
    void basis(double x, double r, double* b) const {
        double u = un(x), v = vn(r), vp = v; int i = 0;
        for (int p = 1; p <= 4; p++, vp *= v) { double q = vp; for (int k = 0; k < 4; k++, q *= u) b[i++] = q; }
    }
    double poly(const std::vector<double>& g, double x, double r) const { double b[kPoly], s = 0; basis(x, r, b); for (int i = 0; i < kPoly; i++) s += g[i] * b[i]; return s; }
    void rebuild() {
        bx.resize(size_t(R) * C); by.resize(size_t(R) * C);
        parallelFor(R, opt.threads, [&](int i, int) {
            for (int x = 0; x < C; x++) {
                double r = i - half, x2 = x + poly(geoXr, x, r), r2 = r + poly(geoY, x, r);
                bx[size_t(i) * C + x] = float(X0 + x2 + poly(geoX, x2, r2));
                by[size_t(i) * C + x] = float(H * 0.5 + kStep * r2);
            }
        });
    }
    // Resamples a frame on to the grid. dr shifts rows, so grid row r shows record position round(t)+r.
    void straighten(int j, float* out, float dr = 0, bool perFrame = true) const {
        const uint8_t* im = in.px + size_t(j) * W * H;
        float c0 = perFrame ? float(c[j]) : 0, c1 = perFrame ? float(ce[j]) : 0, g = perFrame ? float(tg[j]) : 0;
        std::vector<float> sx(C), sy(C);
        for (int x = 0; x < C; x++) { float u = float(un(x)); sx[x] = c0 + c1 * u; sy[x] = kStep * (dr - g * u); }
        for (int i = 0; i < R; i++) {
            const float *px = &bx[size_t(i) * C], *py = &by[size_t(i) * C]; float* o = out + size_t(i) * C;
            for (int x = 0; x < C; x++) {
                float fx = std::min(std::max(px[x] + sx[x], 0.f), W - 1.01f), fy = std::min(std::max(py[x] + sy[x], 0.f), H - 1.01f);
                int ix = int(fx), iy = int(fy); float tx = fx - ix, ty = fy - iy; const uint8_t* p = im + size_t(iy) * W + ix;
                o[x] = (p[0] * (1 - tx) + p[1] * tx) * (1 - ty) + (p[W] * (1 - tx) + p[W + 1] * tx) * ty;
            }
        }
    }
    int hpWidth() const { return 2 * int(std::lround(pitch)) + 1; }
    // Removes illumination; leaves the groove stripes.
    void stripes(std::vector<float>& s) const {
        std::vector<float> m(C); int w = hpWidth();
        for (int i = 0; i < R; i++) { float* p = &s[size_t(i) * C]; boxLine(p, m.data(), C, w); for (int x = 0; x < C; x++) p[x] -= m[x]; }
    }
    // Removes the constant stripes too; what is left is the recorded wiggle, usable for matching.
    static void wiggle(std::vector<float>& s, int R, int C, int long_, float floor_) {
        size_t n = size_t(R) * C; std::vector<float> a(n), b(n);
        for (size_t i = 0; i < n; i++) a[i] = s[i] * s[i];
        boxRows(a.data(), b.data(), R, C, 31); std::vector<float> l(C);
        for (int i = 0; i < R; i++) { float* p = &b[size_t(i) * C]; boxLine(p, l.data(), C, 61); for (int x = 0; x < C; x++) s[size_t(i) * C + x] /= std::sqrt(std::max(l[x], 0.f)) + floor_; }
        boxRows(s.data(), b.data(), R, C, long_);
        for (size_t i = 0; i < n; i++) s[i] = std::clamp(s[i] - b[i], -3.f, 3.f);
    }

    std::vector<float> still; std::vector<float> feature(int j, bool perFrame) const; void learnStill();
    int frameAt(double tm) const { auto it = std::lower_bound(in.time.begin(), in.time.end(), tm); int i = int(it - in.time.begin()); if (i > 0 && (i == in.count || tm - in.time[i - 1] < in.time[i] - tm)) i--; return i; }
    double medianRate() const { std::vector<float> d; for (int i = 1; i < in.count; i++) d.push_back(float(in.time[i] - in.time[i - 1])); return 1.0 / std::max(percentile(d, .5f), 1e-4f); }
    bool fitGeometry(std::string& err);
    bool findRotation(std::string& err);
    bool alignFrames(std::string& err);
};

struct Patch { float r, x, dr, dx, w; };       // position, measured shift, confidence

// Best shift of P inside Q near (0,0) by normalised correlation, refined to sub-pixel.
// P: rows*cols window at p, Q window centred at q; both with row strides.
inline bool matchPatch(const float* p, size_t sp, const float* q, size_t sq, int rows, int cols, int sr, int sx, float& dr, float& dx, float& peak) {
    int nr = 2 * sr + 1, nx = 2 * sx + 1; std::vector<float> s(nr * nx); double ep = 0;
    for (int r = 0; r < rows; r++) for (int x = 0; x < cols; x++) ep += double(p[r * sp + x]) * p[r * sp + x];
    if (ep < 1e-3) return false;
    int bi = 0; float best = -1;
    for (int a = -sr; a <= sr; a++) for (int b = -sx; b <= sx; b++) {
        float acc = 0, eq = 0;
        for (int r = 0; r < rows; r++) { const float *u = p + r * sp, *v = q + (r + a) * ptrdiff_t(sq) + b; float m = 0, e = 0; for (int x = 0; x < cols; x++) { m += u[x] * v[x]; e += v[x] * v[x]; } acc += m; eq += e; }
        float k = acc / float(std::sqrt(ep * eq + 1e-6)); int i = (a + sr) * nx + b + sx; s[i] = k; if (k > best) { best = k; bi = i; }
    }
    int a = bi / nx, b = bi % nx; peak = best; dr = float(a - sr); dx = float(b - sx);
    if (a == 0 || b == 0 || a == nr - 1 || b == nx - 1) return false;
    auto sub = [](float l, float m, float h) { float d = l - 2 * m + h; return d < -1e-6f ? std::clamp(0.5f * (l - h) / d, -.5f, .5f) : 0.f; };
    dr += sub(s[bi - nx], best, s[bi + nx]); dx += sub(s[bi - 1], best, s[bi + 1]);
    return true;
}
}  // namespace vinyl
