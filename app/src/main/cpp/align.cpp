#include "align.h"


namespace vinyl {

// Spacing of the stripes, from the average autocorrelation across the image.
static float stripePitch(const std::vector<float>& ac, float& strength) {
    int n = int(ac.size()); strength = 0;
    int i = 1; while (i < n - 1 && ac[i] > 0) i++;          // leave the central lobe
    int best = 0; for (int k = std::max(i, 3); k < n - 1; k++) if (ac[k] > ac[k - 1] && ac[k] >= ac[k + 1] && (!best || ac[k] > 1.25f * ac[best])) best = k;
    if (!best || ac[0] <= 0) return 0;
    strength = ac[best] / ac[0]; float l = ac[best - 1], m = ac[best], h = ac[best + 1], d = l - 2 * m + h;
    return best + (d < 0 ? 0.5f * (l - h) / d : 0);
}

bool Aligner::fitGeometry(std::string& err) {
    std::vector<int> pick; int n = std::min(16, in.count); for (int i = 0; i < n; i++) pick.push_back(int((i + 0.5) * in.count / n));
    std::vector<std::vector<float>> ss(opt.threads);
    std::vector<float> Jx, Jy;
    for (int it = 0; it < 9; it++) {
        std::vector<std::vector<float>> jx(n), jy(n); std::vector<std::vector<float>> acs(n);
        parallelFor(n, opt.threads, [&](int k, int) {
            std::vector<float> s(size_t(R) * C); straighten(pick[k], s.data(), 0, false);
            if (it >= 2) { // spacing, once the stripes are nearly vertical
                std::vector<float> d(s), m(C); gaussImage(d, R, C, 4, 0); std::vector<float> ac(45, 0.f);
                for (int i = 0; i < R; i += 8) { float* p = &d[size_t(i) * C]; boxLine(p, m.data(), C, 61); for (int x = 0; x < C; x++) m[x] = p[x] - m[x]; for (int l = 0; l < 45; l++) { float a = 0; for (int x = 0; x + 45 < C; x++) a += m[x] * m[x + l]; ac[l] += a; } }
                acs[k] = ac;
            }
            gaussImage(s, R, C, it == 0 ? 2.f : 1.f, 1.f);
            auto &a = jx[k], &b = jy[k]; a.assign(s.size(), 0); b = a;
            for (int i = 1; i < R - 1; i++) for (int x = 1; x < C - 1; x++) {
                const float* p = &s[size_t(i) * C + x]; float gx = (p[1] - p[-1]) * .5f, gy = (p[C] - p[-C]) * .5f / kStep; a[size_t(i) * C + x] = gx * gx; b[size_t(i) * C + x] = gx * gy;
            }
        });
        Jx.assign(size_t(R) * C, 0); Jy = Jx;
        for (int k = 0; k < n; k++) for (size_t i = 0; i < Jx.size(); i++) { Jx[i] += jx[k][i] / n; Jy[i] += jy[k][i] / n; }
        gaussImage(Jx, R, C, 10, 10); gaussImage(Jy, R, C, 10, 10);
        if (it >= 2) { std::vector<float> ac(45, 0.f); for (auto& a : acs) for (int l = 0; l < 45; l++) ac[l] += a[l]; float st, p = stripePitch(ac, st); if (p > 0) pitch = p; quality = st; }
        // robust weighted fit of the slope field with the polynomial's row derivative
        std::vector<double> dc(kPoly, 0.0); float ref = percentile(Jx, 0.9f) * 0.25f + 0.02f;
        for (int rob = 0; rob < 5; rob++) {
            LeastSquares ls(kPoly);
            for (int i = 8; i < R - 8; i += 12) for (int x = 8; x < C - 8; x += 12) {
                size_t k = size_t(i) * C + x; double r = i - half, u = un(x), v = vn(r), b[kPoly], vp = 1; int q = 0;
                for (int p = 1; p <= 4; p++, vp *= v) { double z = p * vp / half / kStep; for (int e = 0; e < 4; e++, z *= u) b[q++] = z; }
                double y = -Jy[k] / (Jx[k] + 0.1 * ref), w = Jx[k] / (Jx[k] + ref), f = 0; for (int e = 0; e < kPoly; e++) f += b[e] * dc[e];
                if (rob) w /= 1 + std::pow((y - f) / 0.02, 2); ls.add(b, y, w);
            }
            dc = ls.solve(1e-6);
        }
        for (int e = 0; e < kPoly; e++) geoX[e] += dc[e];
        rebuild();
    }
    float ref = percentile(Jx, 0.9f); reach.resize(Jx.size());
    for (size_t i = 0; i < Jx.size(); i++) { float w = Jx[i] / (Jx[i] + 0.3f * ref + 0.01f); reach[i] = w < 0.15f ? 0.f : w; }
    LOG("geometry: pitch %.2f px, stripe strength %.2f", pitch, quality);
    if (quality < 0.05 || pitch < 3.5) { err = "I couldn't see clear grooves. Move closer, check the focus is sharp and make sure light reflects off the record."; return false; }
    return true;
}

// Wiggle picture at half row resolution with the never-moving part (dust, reflections) removed.
std::vector<float> Aligner::feature(int j, bool perFrame) const {
    std::vector<float> a(size_t(R) * C); straighten(j, a.data(), 0, perFrame); gaussImage(a, R, C, 1.6f, .8f); stripes(a); wiggle(a, R, C, 61, 1.5f);
    const int R2 = R / 2; std::vector<float> o(size_t(R2) * C); bool st = still.size() == o.size();
    for (int r = 0; r < R2; r++) for (int x = 0; x < C; x++) { size_t i = size_t(r) * C + x; o[i] = a[size_t(2 * r) * C + x] - (st ? still[i] : 0.f); }
    return o;
}
void Aligner::learnStill() {
    still.clear(); const int n = std::min(48, in.count); std::vector<std::vector<float>> acc(opt.threads, std::vector<float>(size_t(R / 2) * C, 0.f));
    parallelFor(n, opt.threads, [&](int i, int w) { auto f = feature(int((i + 0.5) * in.count / n), false); for (size_t k = 0; k < f.size(); k++) acc[w][k] += f[k] / n; });
    still.assign(size_t(R / 2) * C, 0.f); for (auto& a : acc) for (size_t k = 0; k < a.size(); k++) still[k] += a[k];
}

bool Aligner::findRotation(std::string& err) {
    learnStill();
    const int M = in.count, R2 = R / 2; double fps = medianRate();
    const int bw = 224, nb = std::clamp((C - 40) / bw, 2, 5), pad = 16; FFT<float> fr(pow2(R2 * 2)), fc(256); const int fR = fr.size(), fC = 256;
    auto feat = [&](int j) { auto s = feature(j, false); for (int r = 0; r < R2; r++) for (int x = 0; x < C; x++) s[size_t(r) * C + x] *= reach[size_t(2 * r) * C + x]; return s; };
    auto bx0 = [&](int b) { return pad + b * (C - 2 * pad - bw) / std::max(1, nb - 1); };
    auto energy = [&](const std::vector<float>& s, int b) { double e = 0; for (int r = 0; r < R2; r++) for (int x = 0; x < bw; x++) { double v = s[size_t(r) * C + bx0(b) + x]; e += v * v; } return e; };
    auto columns = [&](std::vector<cf>& z, bool inv) { // vectorised FFT down the rows, a block of columns at a time
        std::vector<cf> col(fR); for (int x = 0; x < fC; x++) { for (int r = 0; r < fR; r++) col[r] = z[size_t(r) * fC + x]; fr.run(col.data(), inv); for (int r = 0; r < fR; r++) z[size_t(r) * fC + x] = col[r]; } };
    auto spec = [&](const std::vector<float>& s, int b) { std::vector<cf> z(size_t(fR) * fC); for (int r = 0; r < R2; r++) { cf* p = &z[size_t(r) * fC]; for (int x = 0; x < bw; x++) p[x] = s[size_t(r) * C + bx0(b) + x]; fc.run(p, false); } columns(z, false); return z; };
    double bestScore = 0, bestT = 0, bestD = 0, bestRpm = 0, runner = 0;
    for (double rpm : {100.0 / 3, 45.0}) {
        // Compare across several turns; turntables are within about 1% of their nominal speed.
        double T0 = 60 / rpm * fps; const int maxTurn = std::min(fps < 45 ? 6 : 4, int((M - 8) / (T0 * 1.25))); if (maxTurn < 1) continue;
        std::vector<int> ks, kn; for (int n = 1; n <= maxTurn; n++) { int w = int(std::ceil(.011 * n * T0)) + 1; for (int d = -w; d <= w; d++) { ks.push_back(int(std::lround(n * T0)) + d); kn.push_back(n); } }
        const int nj = 6; std::vector<std::vector<std::vector<float>>> part(nj);
        parallelFor(nj, opt.threads, [&](int a, int) {
            int j = int((M - 1 - ks.back()) * (0.25 + 0.75 * (a + .5) / nj)); part[a].assign(ks.size(), std::vector<float>(2 * R2, 0.f));
            auto s0 = feat(j); std::vector<std::vector<cf>> f0; std::vector<double> e0; for (int b = 0; b < nb; b++) { f0.push_back(spec(s0, b)); e0.push_back(energy(s0, b)); }
            std::vector<cf> z(size_t(fR) * fC), col(fR);
            for (size_t k = 0; k < ks.size(); k++) {
                int j1 = frameAt(in.time[j] + ks[k] / fps); if (std::abs(in.time[j1] - in.time[j] - ks[k] / fps) > .2 / fps) continue; // frame was dropped
                auto s1 = feat(j1);
                for (int b = 0; b < nb; b++) {
                    auto f1 = spec(s1, b); for (size_t i = 0; i < z.size(); i++) z[i] = f1[i] * std::conj(f0[b][i]);
                    for (int r = 0; r < fR; r++) fc.run(&z[size_t(r) * fC], true);
                    std::vector<float> m(fR, 0.f); for (int d = -10; d <= 10; d++) { int x = (d + fC) % fC; for (int r = 0; r < fR; r++) col[r] = z[size_t(r) * fC + x]; fr.run(col.data(), true); for (int r = 0; r < fR; r++) m[r] = std::max(m[r], col[r].real()); }
                    double nrm = double(fR) * fC * std::sqrt(e0[b] * energy(s1, b) + 1.0);
                    for (int s = -R2 + 1; s < R2; s++) part[a][k][s + R2] += float(m[(s + fR) % fR] / nrm / nb / (0.3 + 0.7 * (1 - std::abs(s) / double(R2))));
                }
            }
        });
        std::vector<std::vector<float>> cg(ks.size(), std::vector<float>(2 * R2, 0.f));
        for (auto& p : part) for (size_t k = 0; k < ks.size(); k++) for (int s = 0; s < 2 * R2; s++) cg[k][s] += p[k][s] / nj;
        // Anything matching at the same shift for every frame distance is fixed to the camera, not the record.
        for (int s = 0; s < 2 * R2; s++) { std::vector<float> v; for (auto& c : cg) v.push_back(c[s]); float m = percentile(v, 0.6f); for (auto& c : cg) c[s] -= m; }
        for (auto& v : cg) { float md = percentile(v, 0.6f); std::vector<float> o(v); for (int s = 0; s < 2 * R2; s++) { float m = 0; for (int q = -2; q <= 2; q++) m += v[std::clamp(s + q, 0, 2 * R2 - 1)]; o[s] = m / 5 - md; } v = o; }
        if (getenv("VDBG")) for (size_t k = 0; k < ks.size(); k++) { auto& v = cg[k]; int i = int(std::max_element(v.begin(), v.end()) - v.begin()); auto u = v; for (int q = std::max(0, i - 8); q < std::min(2 * R2, i + 9); q++) u[q] = -1; int i2 = int(std::max_element(u.begin(), u.end()) - u.begin()); LOG("  k %d: shift %d (%.4f), next %d (%.4f)", ks[k], 2 * (i - R2), v[i], 2 * (i2 - R2), u[i2]); }
        for (double T = T0 * 0.989; T <= T0 * 1.011; T += 0.01) for (int sg = -1; sg <= 1; sg += 2) for (double D = 30; D < 3.0 * R; D += 1) {
            double sc = 0; int hits = 0;
            for (size_t k = 0; k < ks.size(); k++) { double s = -(ks[k] - kn[k] * T) * D * sg / 2; if (std::abs(s) < 0.7 * R2) { sc += cg[k][int(std::lround(s)) + R2]; hits++; } }
            sc /= std::sqrt(double(hits) + 1);
            if (std::abs(D * sg - bestD) < 12 && rpm == bestRpm && std::abs(T - bestT) < 0.4) { if (sc > bestScore) { bestScore = sc; bestT = T; bestD = D * sg; } }
            else if (sc > bestScore) { runner = bestScore; bestScore = sc; bestT = T; bestD = D * sg; bestRpm = rpm; } else runner = std::max(runner, sc);
        }
        LOG("rotation %.1f rpm: score %.4f T %.2f frames, D %.0f rows/frame (runner-up %.4f)", rpm, bestScore, bestT, bestD, runner);
        if (bestScore > 2 * runner) break;
    }
    if (bestT == 0) { err = "The recording is too short. Film at least three full turns of the record."; return false; }
    if (bestScore < 0.03) { err = "I couldn't match one turn of the record to the next. Keep the phone completely still on a stand and use a brighter light."; return false; }
    turnTime = bestT / fps; rowsPerSec = bestD * fps; N = std::lround(std::abs(bestD) * bestT);
    return true;
}

// Solves for a smooth per-frame value given measured differences between frames.
struct Edge { int a, b; double d, w; };
static std::vector<double> solveGraph(int M, const std::vector<Edge>& e, std::vector<double> x, double smooth, double anchor, const std::vector<double>& prior) {
    auto mul = [&](const std::vector<double>& v) {
        std::vector<double> o(M); for (int i = 0; i < M; i++) o[i] = anchor * v[i];
        for (auto& k : e) { double q = k.w * (v[k.b] - v[k.a]); o[k.b] += q; o[k.a] -= q; }
        for (int i = 1; i + 1 < M; i++) { double q = smooth * (v[i - 1] - 2 * v[i] + v[i + 1]); o[i - 1] += q; o[i] -= 2 * q; o[i + 1] += q; } return o;
    };
    std::vector<double> rhs(M); for (int i = 0; i < M; i++) rhs[i] = anchor * prior[i]; for (auto& k : e) { rhs[k.b] += k.w * k.d; rhs[k.a] -= k.w * k.d; }
    auto Ax = mul(x); std::vector<double> r(M), p, z(M), di(M, anchor + 6 * smooth); for (auto& k : e) { di[k.a] += k.w; di[k.b] += k.w; }
    double rz = 0; for (int i = 0; i < M; i++) { r[i] = rhs[i] - Ax[i]; z[i] = r[i] / di[i]; rz += r[i] * z[i]; } p = z;
    for (int it = 0; it < 1500 && rz > 1e-10; it++) {
        auto q = mul(p); double pq = 0; for (int i = 0; i < M; i++) pq += p[i] * q[i]; double al = rz / (pq + 1e-300), n = 0;
        for (int i = 0; i < M; i++) { x[i] += al * p[i]; r[i] -= al * q[i]; z[i] = r[i] / di[i]; n += r[i] * z[i]; } double be = n / rz; rz = n; for (int i = 0; i < M; i++) p[i] = z[i] + be * p[i];
    }
    return x;
}

bool Aligner::alignFrames(std::string& err) {
    const int M = in.count, dir = rowsPerSec > 0 ? 1 : -1; const double turns = 1 / turnTime;
    std::vector<double> prior(M); for (int j = 0; j < M; j++) prior[j] = dir * (in.time[j] - in.time[0]) * turns * N;
    t = prior;
    struct Obs { int a, b, n; std::vector<Patch> p; };
    const int R2 = R / 2, ph = 56, pw = 112, nx = std::max(4, (C - 40) / 160), sr0 = 14, sx = 7; double fps = medianRate(), T = turnTime * fps, D = N / T; const int far = fps < 45 ? 6 : 3; (void)D;
    for (int pass = 0; pass < 2; pass++) {
        const int sr = pass ? 7 : sr0; int back = std::min(M - 1, int(far * T) + 3); std::vector<std::vector<float>> ring(M); std::vector<Obs> obs; if (pass) learnStill();
        // pairs of frames that see the same part of the record
        std::vector<std::vector<Obs>> all(M); const int block = 64;
        for (int s = 0; s < M; s += block) {
            if (opt.cancelled && opt.cancelled()) { err = "Cancelled"; return false; }
            int e = std::min(M, s + block);
            parallelFor(e - s, opt.threads, [&](int i, int) {
                ring[s + i] = feature(s + i, true);
            });
            parallelFor(e - s, opt.threads, [&](int i, int) {
                int b = s + i; std::vector<std::pair<double, std::pair<int, int>>> cs;
                for (int n = 0; n <= far; n++) for (int d = -2; d <= 2; d++) { int a = frameAt(in.time[b] - n * turnTime) + d; if (a < 0 || a >= b || b - a > back) continue; double sh = std::abs(t[b] - t[a]) - n * N; if (std::abs(sh) < 0.62 * R) cs.push_back({std::abs(sh), {a, n}}); }
                std::sort(cs.begin(), cs.end()); if (cs.size() > size_t(far + 2)) cs.resize(far + 2);
                for (auto& q : cs) {
                    Obs o{q.second.first, b, q.second.second * dir, {}}; double del = t[b] - t[o.a] - o.n * N; int sh = int(std::lround(-del / 2)); auto &A = ring[o.a], &B = ring[b];
                    for (int r0 = sr + 2; r0 + ph + sr + 2 <= R2; r0 += ph) for (int k = 0; k < nx; k++) {
                        int x0 = 10 + k * (C - 20 - pw) / (nx - 1), r1 = r0 + sh; if (r1 - sr < 0 || r1 + ph + sr >= R2) continue;
                        int rc = 2 * (r0 + ph / 2), xc = x0 + pw / 2; float wa = reach[size_t(rc) * C + xc], wb = reach[size_t(2 * (r1 + ph / 2)) * C + xc]; if (wa < .3f || wb < .3f) continue;
                        Patch p; if (!matchPatch(&A[size_t(r0) * C + x0], C, &B[size_t(r1) * C + x0], C, ph, pw, sr, sx, p.dr, p.dx, p.w) || p.w < 0.3f) continue;
                        p.r = float(rc - half); p.x = float(xc); p.dr = 2 * (p.dr + sh) + float(del); p.w = (p.w - .2f) * (p.w - .2f); o.p.push_back(p);   // dr: residual against prediction
                    }
                    if (o.p.size() >= 3) all[b].push_back(std::move(o));
                }
            });
            for (int i = std::max(0, e - back - block); i < e - back; i++) std::vector<float>().swap(ring[i]);
            if (opt.progress) opt.progress(0.08f + 0.17f * (pass + float(e) / M), "Lining up the frames");
        }
        for (auto& v : all) for (auto& o : v) obs.push_back(std::move(o));
        if (obs.size() < size_t(M) / 2) { err = "Too few frames matched each other. Keep the phone completely still and film for longer."; return false; }
        // Alternate: per-frame positions <-> static distortion of the view.
        std::vector<double> t0 = t, c0 = c, dt(M, 0.0), dg(M, 0.0), dc(M, 0.0), de(M, 0.0), zero(M, 0.0), gy(kPoly, 0.0), gx(kPoly, 0.0);
        auto effect = [&](const std::vector<double>& g, const Obs& o, const Patch& p) { double del = t0[o.b] - t0[o.a] - o.n * N; return poly(g, p.x, p.r - del) - poly(g, p.x, p.r); };
        double rr = 0, rx = 0; std::vector<uint8_t> seen(M, 0);
        for (int it = 0; it < 12; it++) {
            std::vector<Edge> et, eg, ec, ee; double sw = 0; rr = rx = 0;
            for (auto& o : obs) {
                LeastSquares ly(2), lx(2); double w = 0; double pr = (dt[o.b] - dt[o.a]), pg = dg[o.b] - dg[o.a], pc = dc[o.b] - dc[o.a], pe = de[o.b] - de[o.a];
                for (auto& p : o.p) { double u = un(p.x), b[2] = {1, u}, y = -(p.dr - effect(gy, o, p)), x = p.dx - effect(gx, o, p), ry = y - pr - pg * u, rxx = x - pc - pe * u; double k = it ? p.w / (1 + (ry * ry / 4 + rxx * rxx) / 1.0) : p.w; ly.add(b, y, k); lx.add(b, x, k); w += k; if (it) { rr += k * ry * ry; rx += k * rxx * rxx; sw += k; } }
                if (w < 1e-4) continue; auto s = ly.solve(0.05), q = lx.solve(0.05); et.push_back({o.a, o.b, s[0], w}); eg.push_back({o.a, o.b, s[1], w}); ec.push_back({o.a, o.b, q[0], w}); ee.push_back({o.a, o.b, q[1], w}); if (it == 11) seen[o.a] = seen[o.b] = 1;
            }
            dt = solveGraph(M, et, dt, 0.02, 1e-5, zero); dg = solveGraph(M, eg, dg, 0.5, 1e-3, zero); dc = solveGraph(M, ec, dc, 0.02, 1e-4, zero); de = solveGraph(M, ee, de, 0.5, 1e-3, zero);
            LeastSquares ly(kPoly), lx(kPoly); double b0[kPoly], b1[kPoly];
            for (auto& o : obs) { double del = t0[o.b] - t0[o.a] - o.n * N; for (auto& p : o.p) {
                double u = un(p.x), y = p.dr + (dt[o.b] - dt[o.a]) + (dg[o.b] - dg[o.a]) * u, x = p.dx - (dc[o.b] - dc[o.a]) - (de[o.b] - de[o.a]) * u, fy = effect(gy, o, p), fx = effect(gx, o, p);
                double k = p.w / (1 + std::pow(y - fy, 2) / 4 + std::pow(x - fx, 2)); basis(p.x, p.r - del, b1); basis(p.x, p.r, b0); for (int i = 0; i < kPoly; i++) b1[i] -= b0[i]; ly.add(b1, y, k); lx.add(b1, x, k); } }
            gy = ly.solve(1e-5); gx = lx.solve(1e-4); if (sw > 0) { rr = std::sqrt(rr / sw); rx = std::sqrt(rx / sw); }
        }
        for (int j = 0; j < M; j++) { t[j] += dt[j]; tg[j] += dg[j]; c[j] += dc[j]; ce[j] += de[j]; good[j] = seen[j]; }
        for (int i = 0; i < kPoly; i++) { geoY[i] += gy[i]; geoXr[i] += gx[i]; } rebuild();
        LOG("pass %d: %zu frame pairs, residual %.2f rows, %.2f px; frames %d/%d", pass, obs.size(), rr, rx, int(std::count(good.begin(), good.end(), 1)), M);
    }
    return true;
}
}  // namespace vinyl
