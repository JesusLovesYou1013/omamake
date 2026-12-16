#include "engine/splinepatch.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace omamake::spline {
namespace {

// The knot span holding t (the NURBS Book's FindSpan): knots[span] <= t < knots[span + 1], within the n poles' range.
int spanOf(const std::vector<double> &k, int deg, int n, double t) {
    if (t >= k[std::size_t(n)])
        return n - 1;
    if (t <= k[std::size_t(deg)])
        return deg;
    int lo = deg, hi = n;
    int mid = (lo + hi) / 2;
    while (t < k[std::size_t(mid)] || t >= k[std::size_t(mid) + 1]) {
        if (t < k[std::size_t(mid)])
            hi = mid;
        else
            lo = mid;
        mid = (lo + hi) / 2;
    }
    return mid;
}

// The deg + 1 basis functions at t on that span and their first slopes (the NURBS Book's DersBasisFuns, to the first).
void basis(const std::vector<double> &k, int deg, int span, double t, double *N, double *dN) {
    double ndu[26][26], left[26], right[26];
    ndu[0][0] = 1;
    for (int j = 1; j <= deg; ++j) {
        left[j] = t - k[std::size_t(span + 1 - j)];
        right[j] = k[std::size_t(span + j)] - t;
        double saved = 0;
        for (int r = 0; r < j; ++r) {
            ndu[j][r] = right[r + 1] + left[j - r];
            const double tmp = ndu[j][r] != 0 ? ndu[r][j - 1] / ndu[j][r] : 0;
            ndu[r][j] = saved + right[r + 1] * tmp;
            saved = left[j - r] * tmp;
        }
        ndu[j][j] = saved;
    }
    for (int j = 0; j <= deg; ++j)
        N[j] = ndu[j][deg];
    for (int r = 0; r <= deg; ++r) {
        double d = 0;
        if (deg >= 1) {
            if (r >= 1)
                d += ndu[deg][r - 1] != 0 ? ndu[r - 1][deg - 1] / ndu[deg][r - 1] : 0;
            if (r <= deg - 1)
                d -= ndu[deg][r] != 0 ? ndu[r][deg - 1] / ndu[deg][r] : 0;
            d *= deg;
        }
        dN[r] = d;
    }
}

double dot(const P3 &a, const P3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
P3 sub(const P3 &a, const P3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
P3 cross(const P3 &a, const P3 &b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }

template <class T> void put(std::string &out, const T &v) { out.append(reinterpret_cast<const char *>(&v), sizeof v); }
template <class T> bool take(const std::string &in, std::size_t &at, T &v) {
    if (at + sizeof v > in.size())
        return false;
    std::memcpy(&v, in.data() + at, sizeof v);
    at += sizeof v;
    return true;
}

} // namespace

bool Patch::valid() const {
    return degU >= 1 && degU <= 25 && degV >= 1 && degV <= 25 && nU > degU && nV > degV && knotsU.size() == std::size_t(nU + degU + 1)
        && knotsV.size() == std::size_t(nV + degV + 1) && poles.size() == std::size_t(nU) * std::size_t(nV);
}

P3 Patch::point(double u, double v, P3 *du, P3 *dv) const {
    u = std::clamp(u, knotsU[std::size_t(degU)], knotsU[std::size_t(nU)]);
    v = std::clamp(v, knotsV[std::size_t(degV)], knotsV[std::size_t(nV)]);
    const int su = spanOf(knotsU, degU, nU, u), sv = spanOf(knotsV, degV, nV, v);
    double Nu[26], dNu[26], Nv[26], dNv[26];
    basis(knotsU, degU, su, u, Nu, dNu);
    basis(knotsV, degV, sv, v, Nv, dNv);
    // Weighted sums: A = sum N M w P, w = sum N M w, and their slopes; the point A / w, its slope (A' - w' S) / w.
    double A[3] = {0, 0, 0}, Au[3] = {0, 0, 0}, Av[3] = {0, 0, 0}, w = 0, wu = 0, wv = 0;
    for (int i = 0; i <= degU; ++i)
        for (int j = 0; j <= degV; ++j) {
            const auto &p = poles[std::size_t(su - degU + i) * std::size_t(nV) + std::size_t(sv - degV + j)];
            const double b = Nu[i] * Nv[j] * p[3], bu = dNu[i] * Nv[j] * p[3], bv = Nu[i] * dNv[j] * p[3];
            for (int k = 0; k < 3; ++k) {
                A[k] += b * p[k];
                Au[k] += bu * p[k];
                Av[k] += bv * p[k];
            }
            w += b, wu += bu, wv += bv;
        }
    const P3 S = {A[0] / w, A[1] / w, A[2] / w};
    if (du)
        *du = {(Au[0] - wu * S[0]) / w, (Au[1] - wu * S[1]) / w, (Au[2] - wu * S[2]) / w};
    if (dv)
        *dv = {(Av[0] - wv * S[0]) / w, (Av[1] - wv * S[1]) / w, (Av[2] - wv * S[2]) / w};
    return S;
}

P3 Patch::normal(double u, double v) const {
    P3 pu, pv;
    point(u, v, &pu, &pv);
    P3 n = cross(pu, pv);
    const double l = std::sqrt(dot(n, n));
    if (!(l > 0))
        return {0, 0, 0};
    const double s = (flip ? -1 : 1) / l;
    return {n[0] * s, n[1] * s, n[2] * s};
}

std::array<double, 2> Patch::param(const P3 &p) const {
    // The nearest seed (prepare's grid; a coarse one made here when there is none), then Gauss-Newton steps on the
    // foot's two conditions.
    const bool seeded = seeds.size() == std::size_t((kSeeds + 1) * (kSeeds + 1));
    const int grid = seeded ? kSeeds : 12;
    double bu = u0, bv = v0, best = 1e300;
    for (int i = 0; i <= grid; ++i)
        for (int j = 0; j <= grid; ++j) {
            const double u = u0 + (u1 - u0) * i / grid, v = v0 + (v1 - v0) * j / grid;
            const P3 d = sub(seeded ? seeds[std::size_t(i * (kSeeds + 1) + j)] : point(u, v), p);
            const double d2 = dot(d, d);
            if (d2 < best)
                best = d2, bu = u, bv = v;
        }
    // Steps kept within the knots (past them the surface doesn't move), each one only if it brings the point nearer:
    // halved until it does, and damped (Levenberg-Marquardt) where the two slopes nearly line up (a side drawn
    // together into one point).
    const double loU = std::max(u0 - 0.05 * (u1 - u0), knotsU[std::size_t(degU)]), hiU = std::min(u1 + 0.05 * (u1 - u0), knotsU[std::size_t(nU)]);
    const double loV = std::max(v0 - 0.05 * (v1 - v0), knotsV[std::size_t(degV)]), hiV = std::min(v1 + 0.05 * (v1 - v0), knotsV[std::size_t(nV)]);
    P3 su, sv;
    P3 d = sub(point(bu, bv, &su, &sv), p);
    double now = dot(d, d);
    for (int step = 0; step < 40 && now > 0; ++step) {
        const double a = dot(su, su), b = dot(su, sv), c = dot(sv, sv), ru = -dot(d, su), rv = -dot(d, sv);
        double damp = 1e-12 * (a + c);
        bool moved = false;
        for (int tries = 0; tries < 12 && !moved; ++tries) {
            const double A = a + damp, C = c + damp, det = A * C - b * b;
            if (!(det > 0)) {
                damp = std::max(damp * 10, 1e-9 * (a + c) + 1e-300);
                continue;
            }
            const double hu = (ru * C - rv * b) / det, hv = (A * rv - b * ru) / det;
            const double nu = std::clamp(bu + hu, loU, hiU), nv = std::clamp(bv + hv, loV, hiV);
            P3 tu, tv;
            const P3 e = sub(point(nu, nv, &tu, &tv), p);
            const double then = dot(e, e);
            if (then < now) {
                // Settled once a step moves it less than a millionth of a millionth of the stretch.
                moved = std::abs(nu - bu) > 1e-12 * std::abs(hiU - loU) || std::abs(nv - bv) > 1e-12 * std::abs(hiV - loV);
                bu = nu, bv = nv, d = e, su = tu, sv = tv, now = then;
                if (!moved)
                    break;
            } else {
                damp = std::max(damp * 10, 1e-6 * (a + c));
            }
        }
        if (!moved)
            break;
    }
    return {bu, bv};
}

double Patch::off(const P3 &p, P3 *n) const {
    const auto uv = param(p);
    const P3 d = sub(point(uv[0], uv[1]), p);
    if (n)
        *n = normal(uv[0], uv[1]);
    return std::sqrt(dot(d, d));
}

double Patch::spread(const P3 &p) const {
    const auto uv = param(p);
    P3 pu, pv;
    point(uv[0], uv[1], &pu, &pv);
    const double a = std::sqrt(dot(pu, pu)) * (u1 - u0), b = std::sqrt(dot(pv, pv)) * (v1 - v0);
    return std::max(a, b) > 0 ? std::min(a, b) / std::max(a, b) : 0;
}

bool Patch::same(const Patch &o, double tol) const {
    if (degU != o.degU || degV != o.degV || nU != o.nU || nV != o.nV || flip != o.flip || knotsU.size() != o.knotsU.size()
        || knotsV.size() != o.knotsV.size() || poles.size() != o.poles.size())
        return false;
    for (std::size_t i = 0; i < knotsU.size(); ++i)
        if (std::abs(knotsU[i] - o.knotsU[i]) > 1e-12 * std::max(1.0, std::abs(knotsU[i])))
            return false;
    for (std::size_t i = 0; i < knotsV.size(); ++i)
        if (std::abs(knotsV[i] - o.knotsV[i]) > 1e-12 * std::max(1.0, std::abs(knotsV[i])))
            return false;
    for (std::size_t i = 0; i < poles.size(); ++i)
        for (int k = 0; k < 4; ++k)
            if (std::abs(poles[i][std::size_t(k)] - o.poles[i][std::size_t(k)]) > (k < 3 ? tol : 1e-12))
                return false;
    return true;
}

void Patch::prepare() {
    seeds.clear();
    if (!valid())
        return;
    seeds.reserve(std::size_t((kSeeds + 1) * (kSeeds + 1)));
    for (int i = 0; i <= kSeeds; ++i)
        for (int j = 0; j <= kSeeds; ++j)
            seeds.push_back(point(u0 + (u1 - u0) * i / kSeeds, v0 + (v1 - v0) * j / kSeeds));
}

Patch Patch::moved(const double m[12]) const {
    Patch out = *this;
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (auto &p : out.poles) {
        const double x = p[0], y = p[1], z = p[2];
        for (int r = 0; r < 3; ++r) {
            p[std::size_t(r)] = m[4 * r] * x + m[4 * r + 1] * y + m[4 * r + 2] * z + m[4 * r + 3];
            lo[r] = std::min(lo[r], p[std::size_t(r)]), hi[r] = std::max(hi[r], p[std::size_t(r)]);
        }
    }
    const double det = m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
    if (det < 0)
        out.flip = !flip;
    out.size = std::sqrt((hi[0] - lo[0]) * (hi[0] - lo[0]) + (hi[1] - lo[1]) * (hi[1] - lo[1]) + (hi[2] - lo[2]) * (hi[2] - lo[2]));
    out.prepare();
    return out;
}

std::string Patch::bytes() const {
    std::string out;
    put(out, std::uint32_t(1));   // version
    for (const int x : {degU, degV, nU, nV, flip ? 1 : 0})
        put(out, std::int32_t(x));
    for (const double x : {u0, u1, v0, v1, size, gap})
        put(out, x);
    for (const double k : knotsU)
        put(out, k);
    for (const double k : knotsV)
        put(out, k);
    for (const auto &p : poles)
        for (const double x : p)
            put(out, x);
    return out;
}

bool Patch::fromBytes(const std::string &in, Patch &out) {
    std::size_t at = 0;
    std::uint32_t version = 0;
    std::int32_t h[5];
    if (!take(in, at, version) || version != 1)
        return false;
    for (std::int32_t &x : h)
        if (!take(in, at, x))
            return false;
    Patch p;
    p.degU = h[0], p.degV = h[1], p.nU = h[2], p.nV = h[3], p.flip = h[4] != 0;
    if (p.degU < 1 || p.degU > 25 || p.degV < 1 || p.degV > 25 || p.nU <= p.degU || p.nV <= p.degV || p.nU > 100000 || p.nV > 100000
        || std::size_t(p.nU) * std::size_t(p.nV) > (in.size() / 32))
        return false;
    for (double *x : {&p.u0, &p.u1, &p.v0, &p.v1, &p.size, &p.gap})
        if (!take(in, at, *x))
            return false;
    p.knotsU.resize(std::size_t(p.nU + p.degU + 1));
    p.knotsV.resize(std::size_t(p.nV + p.degV + 1));
    p.poles.resize(std::size_t(p.nU) * std::size_t(p.nV));
    for (double &k : p.knotsU)
        if (!take(in, at, k))
            return false;
    for (double &k : p.knotsV)
        if (!take(in, at, k))
            return false;
    for (auto &q : p.poles)
        for (double &x : q)
            if (!take(in, at, x))
                return false;
    if (at != in.size() || !p.valid())
        return false;
    p.prepare();
    out = std::move(p);
    return true;
}

} // namespace omamake::spline
