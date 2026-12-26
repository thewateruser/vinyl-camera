#include "engine.h"
#include "align.h"
#include <memory>

namespace vinyl {
void (*logSink)(const char*) = nullptr;
void logLine(const char* s) { if (logSink) logSink(s); else std::fprintf(stderr, "%s\n", s); }

namespace {

// The record surface unrolled into a strip: N rows (angle) by C columns (radius), kept as two
// independent halves so that comparing them reveals the camera noise.
struct Strip {
    int N, C; std::vector<float> val[2], wt[2];
    Strip(int n, int c) : N(n), C(c) { for (int h = 0; h < 2; h++) { val[h].assign(size_t(n) * c, 0); wt[h].assign(size_t(n) * c, 0); } }
};
int wrap(long long i, int n) { i %= n; return int(i < 0 ? i + n : i); }

bool accumulate(const Aligner& A, Strip& S, const std::vector<float>& weight, int every, float p0, float p1) {
    const int M = A.in.count, N = S.N, C = S.C, R = A.R; for (int h = 0; h < 2; h++) { std::fill(S.val[h].begin(), S.val[h].end(), 0.f); std::fill(S.wt[h].begin(), S.wt[h].end(), 0.f); }
    std::vector<std::atomic_flag> lock(N); for (auto& l : lock) l.clear(); std::atomic<int> done{0}; std::atomic<bool> stop{false};
    parallelFor((M + every - 1) / every, A.opt.threads, [&](int q, int w) {
        int j = q * every; if (!A.good[j] || stop) return; if (A.opt.cancelled && A.opt.cancelled()) { stop = true; return; }
        std::vector<float> s(size_t(R) * C); long long rt = std::llround(A.t[j]); A.straighten(j, s.data(), float(rt - A.t[j])); A.stripes(s);
        int h = wrap((long long)std::floor(std::abs(A.t[j]) / N), 2);
        for (int i = 0; i < R; i++) {
            const float *p = &s[size_t(i) * C], *g = &weight[size_t(i) * C]; int m = wrap(rt + i - A.half, N); float *v = &S.val[h][size_t(m) * C], *k = &S.wt[h][size_t(m) * C];
            while (lock[m].test_and_set(std::memory_order_acquire)) std::this_thread::yield();
            for (int x = 0; x < C; x++) { v[x] += g[x] * p[x]; k[x] += std::fabs(g[x]); }
            lock[m].clear(std::memory_order_release);
        }
        int d = ++done; if (w == 0 && A.opt.progress) A.opt.progress(p0 + (p1 - p0) * d * every / M, "Unrolling the record");
    });
    return !stop;
}

// Matches every frame with the strip, fine-tuning its position, the view distortion and how much
// (and with which sign) each part of the picture is trusted.
bool refine(Aligner& A, const Strip& S, std::vector<float>& weight, int every, float p0, float p1) {
    const int M = A.in.count, N = S.N, C = S.C, R = A.R, R2 = R / 2, ph = 56, pw = 112, nx = std::max(4, (C - 40) / 160), sr = 5, sx = 5;
    std::vector<std::vector<Patch>> obs(M); const int gr = 12, gc = 16; std::vector<std::vector<double>> stat(A.opt.threads, std::vector<double>(gr * gc * 3, 0.0)); std::atomic<bool> stop{false}; std::atomic<int> done{0};
    std::vector<int> todo; for (int j = 0; j < M; j += every) if (A.good[j]) todo.push_back(j);
    parallelFor(int(todo.size()), A.opt.threads, [&](int q, int w) {
        if (stop) return; if (A.opt.cancelled && A.opt.cancelled()) { stop = true; return; }
        int j = todo[q]; std::vector<float> f(size_t(R) * C), m(f.size()); long long rt = std::llround(A.t[j]); A.straighten(j, f.data(), float(rt - A.t[j])); A.stripes(f);
        for (int i = 0; i < R; i++) { size_t k = size_t(wrap(rt + i - A.half, N)) * C; for (int x = 0; x < C; x++) m[size_t(i) * C + x] = (S.val[0][k + x] + S.val[1][k + x]) / (S.wt[0][k + x] + S.wt[1][k + x] + 0.05f); }
        auto& st = stat[w]; for (int i = 0; i < R; i += 3) { int a = i * gr / R; for (int x = 0; x < C; x++) { double u = f[size_t(i) * C + x], v = m[size_t(i) * C + x]; double* z = &st[(a * gc + x * gc / C) * 3]; z[0] += u * v; z[1] += v * v; z[2] += u * u; } }
        gaussImage(f, R, C, 1.6f, .8f); gaussImage(m, R, C, 1.0f, 0); A.wiggle(f, R, C, 61, 1.5f); A.wiggle(m, R, C, 61, 1.5f);
        std::vector<float> F(size_t(R2) * C), G(size_t(R2) * C); for (int r = 0; r < R2; r++) for (int x = 0; x < C; x++) { size_t i = size_t(r) * C + x; F[i] = f[size_t(2 * r) * C + x]; G[i] = m[size_t(2 * r) * C + x]; }
        for (int r0 = sr + 1; r0 + ph + sr + 1 <= R2; r0 += ph) for (int k = 0; k < nx; k++) {
            int x0 = 10 + k * (C - 20 - pw) / (nx - 1), rc = 2 * (r0 + ph / 2), xc = x0 + pw / 2; if (A.reach[size_t(rc) * C + xc] < .25f) continue; Patch p;
            if (!matchPatch(&G[size_t(r0) * C + x0], C, &F[size_t(r0) * C + x0], C, ph, pw, sr, sx, p.dr, p.dx, p.w) || p.w < 0.35f) continue;
            p.r = float(rc - A.half); p.x = float(xc); p.dr *= 2; p.w = (p.w - .2f) * (p.w - .2f); obs[j].push_back(p);
        }
        int d = ++done; if (w == 0 && A.opt.progress) A.opt.progress(p0 + (p1 - p0) * d / todo.size(), "Fine-tuning the alignment");
    });
    if (stop) return false;
    std::vector<double> gy(kPoly, 0.0), gx(kPoly, 0.0); std::vector<std::vector<double>> par(M); double sy = 0, sxx = 0, sw = 0, mq = 0; long np = 0;
    for (int it = 0; it < 6; it++) {
        LeastSquares ly(kPoly), lx(kPoly); double b[kPoly]; sy = sxx = sw = mq = 0; np = 0;
        for (int j : todo) if (obs[j].size() >= 3) {
            auto old = par[j]; LeastSquares a(2), c(2);
            for (auto& p : obs[j]) { double u = A.un(p.x), q[2] = {1, u}, y = p.dr - A.poly(gy, p.x, p.r), x = p.dx - A.poly(gx, p.x, p.r), k = p.w; if (!old.empty()) { double ey = y - old[0] - old[1] * u, ex = x - old[2] - old[3] * u; k /= 1 + ey * ey + 4 * ex * ex; } a.add(q, y, k); c.add(q, x, k); }
            auto s = a.solve(0.02), z = c.solve(0.02); par[j] = {s[0], s[1], z[0], z[1]};
            for (auto& p : obs[j]) { double u = A.un(p.x), y = p.dr - s[0] - s[1] * u, x = p.dx - z[0] - z[1] * u, ey = y - A.poly(gy, p.x, p.r), ex = x - A.poly(gx, p.x, p.r), k = p.w / (1 + ey * ey + 4 * ex * ex); A.basis(p.x, p.r, b); ly.add(b, y, k); lx.add(b, x, k); sy += k * ey * ey; sxx += k * ex * ex; sw += k; mq += std::sqrt(p.w) + .2; np++; }
        }
        gy = ly.solve(1e-5); gx = lx.solve(1e-5);
    }
    // frames that were skipped borrow the correction of their neighbours
    std::vector<double> last; int lost = 0;
    for (int j = 0; j < M; j++) if (A.good[j]) {
        if (!par[j].empty()) last = par[j]; else if (j % every == 0) { A.good[j] = 0; lost++; continue; }
        if (last.empty()) continue; const auto& p = last;
        if (std::abs(p[0]) > 12 || std::abs(p[2]) > 5) { A.good[j] = 0; lost++; continue; }
        A.t[j] -= p[0]; A.tg[j] -= p[1]; A.c[j] += p[2]; A.ce[j] += p[3];
    }
    for (int i = 0; i < kPoly; i++) { A.geoY[i] += gy[i]; A.geoXr[i] += gx[i]; } A.rebuild(); A.quality = np ? mq / np : 0;
    // matched-filter weights per picture region
    std::vector<float> cell(gr * gc); float top = 0;
    for (int i = 0; i < gr * gc; i++) { double a = 0, b = 0, c = 0; for (auto& s : stat) { a += s[i * 3]; b += s[i * 3 + 1]; c += s[i * 3 + 2]; } double g = a / (b + 1e-6), n = c - g * g * b; double rel = a / std::sqrt(b * c + 1e-6); cell[i] = std::abs(rel) < 0.12 ? 0 : float(g / (n / (b + 1e-6) + 0.15)); top = std::max(top, std::abs(cell[i])); }
    parallelFor(R, A.opt.threads, [&](int i, int) {
        float fy = std::clamp((i + .5f) * gr / R - .5f, 0.f, gr - 1.001f); int y = int(fy); fy -= y; float ed = std::min(1.f, std::min(i, R - 1 - i) / 25.f);
        for (int x = 0; x < C; x++) { float fx = std::clamp((x + .5f) * gc / C - .5f, 0.f, gc - 1.001f); int k = int(fx); fx -= k; const float* p = &cell[y * gc + k]; float v = (p[0] * (1 - fx) + p[1] * fx) * (1 - fy) + (p[gc] * (1 - fx) + p[gc + 1] * fx) * fy;
            size_t q = size_t(i) * C + x; float bxq = A.bx[q], byq = A.by[q]; bool inside = bxq > 8 && bxq < A.W - 9 && byq > 2 && byq < A.H - 3; weight[q] = inside && top > 0 ? ed * v / top + 1e-6f : 0.f; } });
    LOG("refine: residual %.2f rows, %.2f px, match %.2f, dropped %d", std::sqrt(sy / (sw + 1e-9)), std::sqrt(sxx / (sw + 1e-9)), A.quality, lost);
    return true;
}

struct Grooves { int count = 0, blocks = 0, next = 1; std::vector<std::vector<float>> x; double closure = 0; };
constexpr int kBlock = 4;

Grooves trackGrooves(const Strip& S, double pitch, bool bright, int threads) {
    const int N = S.N, C = S.C, B = N / kBlock; Grooves g; g.blocks = B; std::vector<float> prof(size_t(B) * C);
    parallelFor(B, threads, [&](int b, int) {
        std::vector<float> v(C, 0.f), w(C, 0.f); int r0 = int((long long)b * N / B), r1 = int((long long)(b + 1) * N / B);
        for (int r = r0; r < r1; r++) for (int h = 0; h < 2; h++) { const float *p = &S.val[h][size_t(r) * C], *k = &S.wt[h][size_t(r) * C]; for (int x = 0; x < C; x++) { v[x] += p[x]; w[x] += k[x]; } }
        for (int x = 0; x < C; x++) v[x] = (bright ? -1 : 1) * v[x] / (w[x] + 0.05f); v = gauss1(v, float(pitch * 0.08)); std::copy(v.begin(), v.end(), &prof[size_t(b) * C]);
    });
    std::vector<double> en(C, 0.0); for (int b = 0; b < B; b++) for (int x = 0; x < C; x++) en[x] += double(prof[size_t(b) * C + x]) * prof[size_t(b) * C + x] / B;
    std::vector<float> rms(C); { std::vector<float> e(en.begin(), en.end()); e = gauss1(e, float(pitch * 1.5)); for (int x = 0; x < C; x++) rms[x] = std::sqrt(e[x]) + 0.05f; }
    parallelFor(B, threads, [&](int b, int) { for (int x = 0; x < C; x++) prof[size_t(b) * C + x] /= rms[x]; });
    // widest run of columns whose stripes stay coherent from one block to the next
    std::vector<float> co(C); for (int x = 0; x < C; x++) { double a = 0; for (int b = 0; b + 32 / kBlock < B; b++) a += double(prof[size_t(b) * C + x]) * prof[size_t(b + 32 / kBlock) * C + x]; co[x] = float(a / B); } co = gauss1(co, float(pitch * 1.5));
    int lo = 0, hi = 0; for (int x = 0, s = -1; x <= C; x++) { bool k = x < C && co[x] > 0.25f && rms[x] > 0.08f; if (k && s < 0) s = x; if (!k && s >= 0) { if (x - s > hi - lo) { lo = s; hi = x; } s = -1; } }
    LOG("grooves usable in columns %d..%d of %d", lo, hi, C); if (hi - lo < 4 * pitch) return g;
    // Off-centre holes make all grooves sway together: follow that common motion first.
    std::vector<double> sway(B, 0.0); { const int lag = 384 / kBlock, sh = std::max(3, int(.4 * pitch)); std::vector<double> st(B, 0.0);
        parallelFor(B - lag, threads, [&](int b, int) { const float *p = &prof[size_t(b) * C], *q = &prof[size_t(b + lag) * C]; std::vector<double> c(2 * sh + 1); int k = 0; for (int d = -sh; d <= sh; d++) { double a = 0; for (int x = lo + sh; x < hi - sh; x++) a += double(p[x]) * q[x + d]; c[d + sh] = a; if (c[d + sh] > c[k]) k = d + sh; } double f = k - sh; if (k > 0 && k < 2 * sh) { double e = c[k - 1] - 2 * c[k] + c[k + 1]; if (e < 0) f += .5 * (c[k - 1] - c[k + 1]) / e; } st[b] = f / lag; });
        for (int b = 1; b < B; b++) sway[b] = sway[b - 1] + st[std::clamp(b - lag / 2, 0, B - lag - 1)]; }
    LOG("sway: end %.1f px (pitch %.1f), range %.1f..%.1f", sway[B - 1], pitch, *std::min_element(sway.begin(), sway.end()), *std::max_element(sway.begin(), sway.end()));
    std::vector<float> start(C, 0.f); for (int b = -1; b <= 1; b++) for (int x = 0; x < C; x++) start[x] += prof[size_t(wrap(b, B)) * C + x] / 3; 
    std::vector<std::pair<float, int>> cand; for (int x = std::max(lo, 3); x < std::min(hi, C - 3); x++) if (start[x] < start[x - 1] && start[x] <= start[x + 1] && start[x] < 0.1f) cand.push_back({start[x], x});
    std::sort(cand.begin(), cand.end()); std::vector<int> pk; for (auto& c : cand) { bool ok = true; for (int p : pk) if (std::abs(p - c.second) < 0.42 * pitch) ok = false; if (ok) pk.push_back(c.second); } std::sort(pk.begin(), pk.end());
    { size_t bs = 0, bl = 0, st = 0; for (size_t i = 1; i <= pk.size(); i++) if (i == pk.size() || pk[i] - pk[i - 1] > 2.1 * pitch) { if (i - st > bl) { bl = i - st; bs = st; } st = i; } pk = std::vector<int>(pk.begin() + bs, pk.begin() + bs + bl); } // the unbroken run of grooves
    int K = int(pk.size());
    // Dark lines in every block, with sub-pixel position and prominence (0..1).
    struct Dip { float x, w; }; std::vector<std::vector<Dip>> dips(B);
    parallelFor(B, threads, [&](int b, int) { const float* p = &prof[size_t(b) * C]; int h = int(std::ceil(.62 * pitch)); for (int x = std::max(2, lo - int(pitch)); x < std::min(C - 2, hi + int(pitch)); x++) if (p[x] < p[x - 1] && p[x] <= p[x + 1]) {
        float ul = p[x], ur = p[x]; for (int d = 1; d <= h; d++) { if (x - d >= 0) ul = std::max(ul, p[x - d]); if (x + d < C) ur = std::max(ur, p[x + d]); } float w = std::min(1.f, (std::min(ul, ur) - p[x]) / 1.5f), l = p[x - 1], m = p[x], r = p[x + 1], e = l - 2 * m + r; if (w > .06f) dips[b].push_back({x + (e > 1e-6f ? std::clamp(.5f * (l - r) / e, -.5f, .5f) : 0.f), w}); } });
    // All grooves move together, one step at a time. They never cross, so matching keeps their order,
    // which carries them through places where loud bass pushes two of them into each other.
    auto follow = [&](std::vector<float> x, int from, int step, int count, std::vector<std::vector<float>>& out) {
        const int K = int(x.size()); out.assign(K, std::vector<float>(count)); const float gate = float(.45 * pitch), miss = float(std::pow(.32 * pitch, 2)), sep = float(.25 * pitch); std::vector<float> D; std::vector<uint8_t> F;
        for (int n = 0; n < count; n++) {
            int b = from + n * step; if (n) { double d = sway[b] - sway[b - step]; for (auto& v : x) v += float(d); } const auto& q = dips[b]; const int Q = int(q.size()); D.assign(size_t(K + 1) * (Q + 1), 0.f); F.assign(D.size(), 0); auto id = [&](int i, int j) { return size_t(i) * (Q + 1) + j; };
            for (int i = 1; i <= K; i++) { D[id(i, 0)] = D[id(i - 1, 0)] + miss; F[id(i, 0)] = 1; }
            for (int j = 1; j <= Q; j++) { bool in = K && q[j - 1].x > x[0] - .5f * pitch && q[j - 1].x < x[K - 1] + .5f * pitch; D[id(0, j)] = D[id(0, j - 1)] + (in ? q[j - 1].w * miss * .6f : 0.f); F[id(0, j)] = 2; }
            for (int i = 1; i <= K; i++) for (int j = 1; j <= Q; j++) { float d = q[j - 1].x - x[i - 1], m = D[id(i - 1, j)] + miss; uint8_t f = 1; bool out_ = (i == K && q[j - 1].x > x[K - 1] + .5f * pitch); float v = D[id(i, j - 1)] + (out_ ? 0.f : q[j - 1].w * miss * .6f); if (v < m) { m = v; f = 2; } if (std::fabs(d) < gate) { v = D[id(i - 1, j - 1)] + d * d; if (v < m) { m = v; f = 3; } } D[id(i, j)] = m; F[id(i, j)] = f; }
            for (int i = K, j = Q; i || j;) { uint8_t f = F[id(i, j)]; if (f == 3) { x[i - 1] = q[j - 1].x; i--; j--; } else if (f == 1) i--; else j--; }
            for (int i = 1; i < K; i++) if (x[i] - x[i - 1] < sep) { float c = .5f * (x[i] + x[i - 1]); x[i - 1] = c - sep / 2; x[i] = c + sep / 2; }
            for (int i = 0; i < K; i++) out[i][n] = x[i];
        } };
    std::vector<float> s0(pk.begin(), pk.end()); std::vector<std::vector<float>> pa; follow(s0, 0, 1, B, pa);
    std::vector<int> vote(5, 0), link(K, 9); std::vector<float> off; for (int i = 0; i < K; i++) { float e = pa[i][B - 1]; int bi = 0; for (int q = 0; q < K; q++) if (std::fabs(pa[q][0] - e) < std::fabs(pa[bi][0] - e)) bi = q; if (std::fabs(pa[bi][0] - e) < .45 * pitch) { link[i] = bi - i; if (std::abs(bi - i) <= 2) vote[bi - i + 2]++; } }
    g.next = vote[1] > vote[3] ? -1 : 1; g.closure = double(vote[g.next + 2]) / std::max(1, K);
    LOG("%d grooves; links -2:%d -1:%d 0:%d +1:%d +2:%d", K, vote[0], vote[1], vote[2], vote[3], vote[4]);
    if (getenv("VDBG")) { std::string l; for (int i = 0; i < K; i++) l += link[i] == 9 ? "? " : std::to_string(link[i]) + " "; LOG("%s", l.c_str()); }
    for (auto& o : pa) o = gauss1(o, 1.5f);
    // Keep the longest stretch in which every groove leads into the next (one miss in a row is tolerated).
    int bs = 0, bl = 0; for (int i = 0, st = -1, last = -1; i <= K; i++) { bool ok = i < K && link[i] == g.next; if (ok) { if (st < 0) st = i; last = i; } if (st >= 0 && (i == K || i - last > 1)) { if (last - st + 1 > bl) { bl = last - st + 1; bs = st; } st = -1; } }
    for (int q = 0; q < bl; q++) g.x.push_back(std::move(pa[g.next > 0 ? bs + q : bs + bl - 1 - q])); g.count = bl; return g;
}

// Position of the groove within each row, from the phase of the stripe pattern around it.
std::vector<cf> demodulate(const Strip& S, int half, const Grooves& g, double pitch, bool bright, int threads, std::vector<float>* centre) {
    const int N = S.N, C = S.C, B = g.blocks; std::vector<cf> z(size_t(g.count) * N); const auto &V = S.val[half], &W = S.wt[half];
    parallelFor(g.count, threads, [&](int i, int) {
        const auto& p = g.x[i]; const auto* q = i + 1 < g.count ? &g.x[i + 1] : nullptr; const int hw = int(std::ceil(0.6 * pitch)); float rad = float(0.55 * pitch), om = float(2 * M_PI / pitch);
        for (int r = 0; r < N; r++) {
            double f = (r + .5) * B / N - .5; int b = int(std::floor(f)); float fr = float(f - b); auto at = [&](int k) { if (k < 0) return i ? g.x[i - 1][B - 1] : p[0]; if (k >= B) return q ? (*q)[0] : p[B - 1]; return p[k]; };
            float a0 = at(b - 1), a1 = at(b), a2 = at(b + 1), a3 = at(std::min(b + 2, B)); float x0 = a1 + .5f * fr * (a2 - a0 + fr * (2 * a0 - 5 * a1 + 4 * a2 - a3 + fr * (3 * (a1 - a2) + a3 - a0)));
            if (centre) (*centre)[size_t(i) * N + r] = x0;
            int k = int(std::lround(x0)); if (k - hw < 0 || k + hw >= C) continue; const float *v = &V[size_t(r) * C + k], *w = &W[size_t(r) * C + k]; cf s = 0, u = 0; float t = 0, n = 0;
            for (int d = -hw; d <= hw; d++) { float y = d + k - x0, c = std::clamp(rad + .5f - std::fabs(y), 0.f, 1.f), a = v[d] / (w[d] + 0.05f); cf e = std::polar(1.f, om * y); s += c * a * e; u += c * e; t += c * a; n += c; }
            z[size_t(i) * N + r] = (bright ? 1.f : -1.f) * (s - t * u / n) / float(pitch * .5);
        }
    });
    return z;
}

std::vector<float> velocity(const std::vector<cf>& z, int turns, int N, int threads) { // groove side-to-side speed, i.e. the cartridge signal
    std::vector<float> o(z.size()), am(z.size()); for (size_t i = 0; i < z.size(); i++) am[i] = std::abs(z[i]); float ref = percentile(std::vector<float>(am.begin(), am.end()), .5f) + 1e-6f;
    const int L = int(z.size()), chunk = N; parallelFor(turns, threads, [&](int k, int) {
        int a = std::max(0, k * chunk - 400), b = std::min(L, (k + 1) * chunk + 400); std::vector<cf> s = gauss1(std::vector<cf>(z.begin() + a, z.begin() + b), 0.8f); std::vector<float> e = gauss1(std::vector<float>(am.begin() + a, am.begin() + b), 80.f); int n = b - a;
        for (int i = std::max(1, k * chunk - a); i < std::min(n - 1, (k + 1) * chunk - a); i++) {
            float ph = std::clamp(.79f * (std::arg(s[i + 1] * std::conj(s[i])) + std::arg(s[i] * std::conj(s[i - 1]))), -.22f, .22f), li = std::clamp(.8f * (s[i + 1].imag() - s[i - 1].imag()) / std::max(e[i], .02f * ref), -.22f, .22f);
            float w = std::clamp(e[i] / ref * 1.1f - .1f, .08f, .93f) * std::min(1.f, std::abs(s[i]) / (.7f * e[i] + .01f * ref)); o[a + i] = ph * w + li * (1 - w); }
    }); return o;
}

// Playback equalisation (RIAA) plus rumble and hiss limits.
void equalise(std::vector<float>& y, double fs) {
    int len = pow2(int(y.size()) + 8192); size_t n = size_t(len); FFT<float> f(len); std::vector<cf> z(n); for (size_t i = 0; i < y.size(); i++) z[i] = y[i]; f.run(z.data(), false);
    for (size_t i = 0; i < n; i++) { double fr = (i <= n / 2 ? double(i) : double(i) - double(n)) * fs / n, af = std::abs(fr); cd s(0, 2 * M_PI * fr), h = (1.0 + s * 318e-6) / (1.0 + s * 3180e-6) / (1.0 + s * 75e-6); h *= std::min(1.0, std::pow(af / 53, 3)) / (1 + std::pow(af / 4750, 12)); z[i] *= cf(h) / float(n); }
    f.run(z.data(), true); for (size_t i = 0; i < y.size(); i++) y[i] = z[i].real();
}

float lerpTable(float f, const std::vector<std::pair<float, float>>& t) { if (f <= t[0].first) return t[0].second; for (size_t i = 1; i < t.size(); i++) if (f < t[i].first) { float a = (f - t[i - 1].first) / (t[i].first - t[i - 1].first); return t[i - 1].second + a * (t[i].second - t[i - 1].second); } return t.back().second; }

// Spectral noise reduction: d is the half-difference of two independent readings (pure noise).
std::vector<float> denoise(const std::vector<float>& y, const std::vector<float>& d, double fs, int threads) {
    const int n = 1024, hop = 128, F = n / 2 + 1, L = int(y.size()), T = L / hop + n / hop + 1; FFT<float> f(n); std::vector<float> win(n); for (int i = 0; i < n; i++) win[i] = float(.5 - .5 * std::cos(2 * M_PI * i / n));
    std::vector<cf> Z(size_t(T) * F); std::vector<float> P(Z.size()), Q(Z.size());
    parallelFor(T, threads, [&](int t, int) { std::vector<cf> a(n); int o = t * hop - n + hop; for (int i = 0; i < n; i++) { int k = o + i; if (k >= 0 && k < L) a[i] = cf(y[k], d[k]) * win[i]; } f.run(a.data(), false);
        for (int k = 0; k < F; k++) { cf u = a[k], v = std::conj(a[(n - k) % n]), s = .5f * (u + v), e = cf(0, -.5f) * (u - v); size_t i = size_t(t) * F + k; Z[i] = s; P[i] = std::norm(s); Q[i] = std::norm(e); } });
    std::vector<float> P1(P), P2(P); gaussImage(P1, T, F, 1.5f, .8f); gaussImage(P2, T, F, 3.f, 2.5f); gaussImage(Q, T, F, 6.f, 3.2f);
    const int st = 250, J = T / st + 2; std::vector<float> base(size_t(J) * F); parallelFor(J, threads, [&](int j, int) { for (int k = 0; k < F; k++) { std::vector<float> v; for (int t = std::max(0, j * st - 720); t < std::min(T, j * st + 720); t += 5) v.push_back(P1[size_t(t) * F + k]); base[size_t(j) * F + k] = v.empty() ? 0.f : percentile(std::move(v), .12f); } });
    std::vector<float> bw(F), th(F), tone(F); for (int k = 0; k < F; k++) { float h = float(k * fs / n); bw[k] = lerpTable(h, {{0, .12f}, {80, .18f}, {200, .35f}, {360, .55f}, {550, .74f}, {800, 1}, {1150, 1.22f}, {1600, 1.45f}, {2800, 1.55f}}); th[k] = lerpTable(h, {{0, 1}, {120, 1.35f}, {300, 1.65f}, {580, 1.85f}, {940, 2.1f}, {1350, 2.25f}, {1700, 2.5f}, {2100, 2.75f}, {2500, 3.3f}, {2900, 4.1f}, {3450, 6.5f}, {4200, 12}});
        tone[k] = std::pow(10.f, lerpTable(h, {{0, -2}, {125, 0}, {640, 1}, {1400, 2.5f}, {2100, 3}, {2700, 1.5f}, {3300, -4}, {3900, -14}, {5800, -40}}) / 20); }
    std::vector<float> G(Z.size()); parallelFor(T, threads, [&](int t, int) { float a = float(t) / st; int j = std::min(int(a), J - 2); a -= j; for (int k = 0; k < F; k++) { size_t i = size_t(t) * F + k; float b = base[size_t(j) * F + k] * (1 - a) + base[size_t(j + 1) * F + k] * a, n0 = std::max(Q[i] * 1.15f, b * bw[k]), r = (P1[i] * .75f + P2[i] * .25f) / (n0 + 1e-19f); G[i] = .016f + .984f / (1 + std::pow(1.49f * th[k] / std::max(r, .001f), 2.25f)); } });
    gaussImage(G, T, F, 1.6f, .8f); std::vector<float> out(L, 0.f); 
    for (int t = 0; t < T; t++) { std::vector<cf> a(n); for (int k = 0; k < F; k++) { a[k] = Z[size_t(t) * F + k] * G[size_t(t) * F + k] * tone[k]; if (k && k < n / 2) a[n - k] = std::conj(a[k]); } f.run(a.data(), true); int o = t * hop - n + hop; for (int i = 0; i < n; i++) if (o + i >= 0 && o + i < L) out[o + i] += a[i].real() * win[i] / (n * (n / hop) * .375f); }
    return out;
}

std::vector<float> resample(const std::vector<float>& x, double from, double to) {
    double r = from / to; size_t n = size_t(x.size() / r); std::vector<float> o(n); double cut = std::min(1.0, to / from) * .95; const int h = 16;
    for (size_t i = 0; i < n; i++) { double p = i * r; long k = long(p); double s = 0; for (long q = std::max(0L, k - h + 1); q <= std::min(long(x.size()) - 1, k + h); q++) { double d = (q - p), a = M_PI * d * cut, w = .5 + .5 * std::cos(M_PI * d / h); s += x[q] * w * (std::abs(a) < 1e-9 ? 1 : std::sin(a) / a) * cut; } o[i] = float(s); } return o;
}
// Second half of the job: unrolled record -> audio.
bool stripToAudio(std::unique_ptr<Strip> S, double pitch, bool reversed, double measuredRpm, const Options& opt, Result& res) {
    auto say = [&](float p, const char* s) { if (opt.progress) opt.progress(p, s); };
    say(.83f, "Following the groove"); auto g = trackGrooves(*S, pitch, opt.brightGrooves, opt.threads); res.turns = g.count; res.closure = g.closure;
    if (g.count < 3 || g.closure < .3) { res.error = "The grooves weren't clear enough to follow. Try sharper focus and an even, brighter reflection."; return false; }
    say(.88f, "Turning grooves into sound"); std::vector<float> centre(size_t(g.count) * S->N, 0.f); auto z0 = demodulate(*S, 0, g, pitch, opt.brightGrooves, opt.threads, &centre), z1 = demodulate(*S, 1, g, pitch, opt.brightGrooves, opt.threads, nullptr); int N = S->N; S.reset();
    std::vector<cf> zm(z0.size()); for (size_t i = 0; i < zm.size(); i++) zm[i] = .5f * (z0[i] + z1[i]); auto y = velocity(zm, g.count, N, opt.threads), a = velocity(z0, g.count, N, opt.threads), b = velocity(z1, g.count, N, opt.threads); for (size_t i = 0; i < a.size(); i++) a[i] = .5f * (a[i] - b[i]);
    // The readings above are relative to the traced path, so the path's own motion is added back.
    for (size_t i = 1; i + 1 < y.size(); i++) { float d = .5f * (centre[i + 1] - centre[i - 1]); if (std::fabs(d) < .4f) y[i] += float(2 * M_PI / pitch) * d; }
    if (reversed) { std::reverse(y.begin(), y.end()); std::reverse(a.begin(), a.end()); }
    double rpm = std::abs(measuredRpm - 45) < 4 ? 45 : 100.0 / 3, fs = N * rpm / 60; say(.93f, "Cleaning up the sound"); equalise(y, fs); equalise(a, fs); y = denoise(y, a, fs, opt.threads); y = resample(y, fs, res.sampleRate);
    double e = 0; for (float v : y) e += double(v) * v; float k = float(.17 / std::sqrt(e / y.size() + 1e-20)); size_t fade = std::min<size_t>(y.size() / 4, res.sampleRate / 4);
    for (size_t i = 0; i < y.size(); i++) { float v = y[i] * k, m = std::fabs(v); if (m > .64f) v = std::copysign(.64f + .31f * std::tanh((m - .64f) / .31f), v); size_t q = std::min(i, y.size() - 1 - i); if (q < fade) v *= float(q) / fade; y[i] = v; }
    res.audio = std::move(y); return true;
}
}  // namespace

Result reconstruct(const Input& in, const Options& opt) {
    Result res; auto say = [&](float p, const char* s) { if (opt.progress) opt.progress(p, s); }; auto fail = [&](std::string e) { res.error = std::move(e); return res; };
    if (in.count < 60 || int(in.time.size()) != in.count) return fail("The recording is too short.");
    Aligner A(in, opt); std::string err; say(.01f, "Finding the grooves"); if (!A.fitGeometry(err)) return fail(err);
    say(.04f, "Working out the rotation"); if (!A.findRotation(err)) return fail(err); if (!A.alignFrames(err)) return fail(err);
    res.rpm = 60 / A.turnTime; res.rowsPerTurn = A.N; res.pitchPx = A.pitch;
    auto S = std::make_unique<Strip>(int(A.N), A.C); std::vector<float> weight(A.reach); for (int i = 0; i < A.R; i++) { float e = std::min(1.f, std::min(i, A.R - 1 - i) / 25.f); for (int x = 0; x < A.C; x++) { float& w = weight[size_t(i) * A.C + x]; w = w < .4f ? 1e-6f : w * e + 1e-6f; } }
    if (!accumulate(A, *S, weight, 1, .42f, .5f) || !refine(A, *S, weight, 1, .5f, .58f) || !accumulate(A, *S, weight, 1, .58f, .66f) || !refine(A, *S, weight, 1, .66f, .74f) || !accumulate(A, *S, weight, 1, .74f, .82f)) return fail("Cancelled");
    res.matchQuality = A.quality; res.framesUsed = int(std::count(A.good.begin(), A.good.end(), 1)); res.t = A.t; res.good = A.good;
    if (const char* p = getenv("VDUMP")) { FILE* f = fopen(p, "wb"); int h[2] = {S->N, S->C}; fwrite(h, 4, 2, f); for (int k = 0; k < 2; k++) { fwrite(S->val[k].data(), 4, S->val[k].size(), f); fwrite(S->wt[k].data(), 4, S->wt[k].size(), f); } fclose(f); }
    if (!stripToAudio(std::move(S), A.pitch, A.rowsPerSec < 0, res.rpm, opt, res)) return res;
    res.ok = true; say(1, "Done"); return res;
}

Quality inspect(const uint8_t* px, int width, int height, int stride) {
    Quality q; const int n = 7, win = 256; int cells = 0, seen = 0; std::vector<float> pit, ang, con; double br = 0; long cl = 0, cnt = 0;
    for (int gy = 0; gy < n; gy++) for (int gx = 0; gx < n; gx++) {
        int x0 = (width - win) * gx / (n - 1), y0 = (height - 48) * gy / (n - 1); cells++; std::vector<float> m(win, 0.f); double jx = 1e-3, jy = 0, mean = 0;
        for (int y = 1; y < 47; y++) { const uint8_t* p = px + size_t(y0 + y) * stride + x0; for (int x = 1; x < win - 1; x++) { float dx = p[x + 1] - p[x - 1], dy = p[x + stride] - p[x - stride]; jx += dx * dx; jy += dx * dy; mean += p[x]; cl += p[x] >= 250; } }
        mean /= 46 * (win - 2); br += mean; cnt += 46 * (win - 2); double sl = std::clamp(-jy / jx, -.6, .6);
        for (int y = 0; y < 48; y++) { const uint8_t* p = px + size_t(y0 + y) * stride + x0; int s = int(std::lround(sl * (y - 24))); for (int x = 0; x < win; x++) m[x] += p[std::clamp(x + s, 0, win - 1)] / 48.f; }
        std::vector<float> b(win), ac(45, 0.f); boxLine(m.data(), b.data(), win, 41); float e = 0; for (int x = 0; x < win; x++) { m[x] -= b[x]; e += m[x] * m[x] / win; } for (int l = 0; l < 45; l++) for (int x = 0; x + 45 < win; x++) ac[l] += m[x] * m[x + l];
        float s, p; { int i = 1; while (i < 44 && ac[i] > 0) i++; int best = 0; for (int k = std::max(i, 3); k < 44; k++) if (ac[k] > ac[k - 1] && ac[k] >= ac[k + 1] && (!best || ac[k] > 1.25f * ac[best])) best = k; p = float(best); s = best ? ac[best] / (ac[0] + 1e-6f) : 0; }
        if (p >= 3.5f && s > .25f && std::sqrt(e) > 1.f) { seen++; pit.push_back(p); ang.push_back(float(std::atan(sl) * 57.2958)); con.push_back(float(std::sqrt(2 * e) / (mean + 4))); }
    }
    q.brightness = float(br / cells / 255); q.clipped = float(double(cl) / cnt); q.coverage = float(seen) / cells; if (seen >= 3) { q.pitchPx = percentile(pit, .5f); q.angleDeg = percentile(ang, .5f); q.contrast = percentile(con, .5f); } return q;
}
}  // namespace vinyl
