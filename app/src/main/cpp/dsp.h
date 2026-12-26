// Small self-contained numeric helpers.
#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <thread>
#include <vector>

namespace vinyl {
using cf = std::complex<float>;
using cd = std::complex<double>;

template <class F> void parallelFor(int n, int threads, F f) {
    threads = std::max(1, std::min(threads, n));
    if (threads == 1) { for (int i = 0; i < n; i++) f(i, 0); return; }
    std::atomic<int> next{0};
    std::vector<std::thread> pool;
    for (int w = 0; w < threads; w++) pool.emplace_back([&, w] { for (int i; (i = next++) < n;) f(i, w); });
    for (auto& t : pool) t.join();
}

inline int pow2(int n) { int p = 1; while (p < n) p *= 2; return p; }

// In-place radix-2 FFT; inverse is unscaled.
template <class T> class FFT {
    int n_; std::vector<std::complex<T>> w_; std::vector<int> rev_;
public:
    explicit FFT(int n) : n_(n), w_(n / 2 + 1), rev_(n) {
        for (int i = 0; i <= n / 2; i++) w_[i] = std::complex<T>(std::polar(1.0, -2 * M_PI * i / n));
        for (int i = 1, j = 0; i < n; i++) { int b = n >> 1; for (; j & b; b >>= 1) j ^= b; j ^= b; rev_[i] = j; }
    }
    int size() const { return n_; }
    void run(std::complex<T>* a, bool inv) const {
        for (int i = 0; i < n_; i++) if (i < rev_[i]) std::swap(a[i], a[rev_[i]]);
        for (int len = 2; len <= n_; len *= 2) {
            int h = len / 2, st = n_ / len;
            for (int i = 0; i < n_; i += len) for (int k = 0; k < h; k++) {
                T wr = w_[k * st].real(), wi = inv ? -w_[k * st].imag() : w_[k * st].imag();
                T xr = a[i + k + h].real(), xi = a[i + k + h].imag();
                std::complex<T> v(xr * wr - xi * wi, xr * wi + xi * wr), u = a[i + k];
                a[i + k] = u + v; a[i + k + h] = u - v;
            }
        }
    }
};

// Running mean of odd width along a strided line, edges replicated.
inline void boxLine(const float* in, float* out, int n, int width, int st = 1) {
    int h = width / 2; double s = 0; auto at = [&](int i) { return in[std::clamp(i, 0, n - 1) * st]; };
    for (int i = -h; i <= h; i++) s += at(i);
    for (int i = 0; i < n; i++) { out[i * st] = float(s / (2 * h + 1)); s += at(i + h + 1) - at(i - h); }
}
// Vertical box over an image, done row-wise so that it vectorises.
inline void boxRows(const float* in, float* out, int R, int C, int width) {
    int h = width / 2; std::vector<double> s(C, 0.0); auto row = [&](int r) { return in + size_t(std::clamp(r, 0, R - 1)) * C; };
    for (int r = -h; r <= h; r++) { auto p = row(r); for (int x = 0; x < C; x++) s[x] += p[x]; }
    double k = 1.0 / (2 * h + 1);
    for (int r = 0; r < R; r++) {
        float* o = out + size_t(r) * C; auto a = row(r + h + 1), b = row(r - h);
        for (int x = 0; x < C; x++) { o[x] = float(s[x] * k); s[x] += a[x] - b[x]; }
    }
}
inline std::vector<float> gaussKernel(float s) {
    int h = std::max(1, int(std::ceil(3.5f * s))); std::vector<float> k(2 * h + 1); float t = 0;
    for (int i = -h; i <= h; i++) t += k[i + h] = std::exp(-0.5f * i * i / (s * s));
    for (auto& v : k) v /= t; return k;
}
template <class V> std::vector<V> gauss1(const std::vector<V>& a, float s) {
    if (s <= 0 || a.empty()) return a;
    auto k = gaussKernel(s); int h = int(k.size()) / 2, n = int(a.size()); std::vector<V> o(n);
    for (int i = 0; i < n; i++) { V v{}; for (int j = -h; j <= h; j++) v += a[std::clamp(i + j, 0, n - 1)] * k[j + h]; o[i] = v; }
    return o;
}
inline void gaussImage(std::vector<float>& a, int R, int C, float sr, float sc) {
    std::vector<float> b(a.size());
    if (sc > 0) {
        auto k = gaussKernel(sc); int h = int(k.size()) / 2; std::vector<float> pad(C + 2 * h);
        for (int r = 0; r < R; r++) {
            float* p = &a[size_t(r) * C];
            for (int x = 0; x < C + 2 * h; x++) pad[x] = p[std::clamp(x - h, 0, C - 1)];
            std::fill(p, p + C, 0.f);
            for (int j = 0; j <= 2 * h; j++) { float kj = k[j]; const float* q = &pad[j]; for (int x = 0; x < C; x++) p[x] += kj * q[x]; }
        }
    }
    if (sr > 0) {
        auto k = gaussKernel(sr); int h = int(k.size()) / 2;
        for (int r = 0; r < R; r++) {
            float* o = &b[size_t(r) * C]; std::fill(o, o + C, 0.f);
            for (int j = -h; j <= h; j++) { const float* q = &a[size_t(std::clamp(r + j, 0, R - 1)) * C]; float kj = k[j + h]; for (int x = 0; x < C; x++) o[x] += kj * q[x]; }
        }
        a.swap(b);
    }
}
// Accumulates weighted linear equations and solves them with a small ridge.
struct LeastSquares {
    int n; std::vector<double> A, b;
    explicit LeastSquares(int n) : n(n), A(size_t(n) * n), b(n) {}
    void add(const double* x, double y, double w) { for (int i = 0; i < n; i++) { double wx = w * x[i]; b[i] += wx * y; for (int j = 0; j <= i; j++) A[i * n + j] += wx * x[j]; } }
    std::vector<double> solve(double ridge) {
        std::vector<double> L(A), y(b); double tr = 0; for (int i = 0; i < n; i++) tr += A[i * n + i]; tr = tr / n + 1e-30;
        for (int i = 0; i < n; i++) L[i * n + i] += ridge * tr;
        for (int i = 0; i < n; i++) for (int j = 0; j <= i; j++) {
            double s = L[i * n + j]; for (int k = 0; k < j; k++) s -= L[i * n + k] * L[j * n + k];
            L[i * n + j] = i == j ? std::sqrt(std::max(s, 1e-30)) : s / L[j * n + j];
        }
        for (int i = 0; i < n; i++) { for (int k = 0; k < i; k++) y[i] -= L[i * n + k] * y[k]; y[i] /= L[i * n + i]; }
        for (int i = n - 1; i >= 0; i--) { for (int k = i + 1; k < n; k++) y[i] -= L[k * n + i] * y[k]; y[i] /= L[i * n + i]; }
        return y;
    }
};
inline float percentile(std::vector<float> v, float q) {
    if (v.empty()) return 0; size_t i = std::min(v.size() - 1, size_t(q * (v.size() - 1) + 0.5f));
    std::nth_element(v.begin(), v.begin() + i, v.end()); return v[i];
}
}  // namespace vinyl
