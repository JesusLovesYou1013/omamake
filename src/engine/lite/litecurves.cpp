// TrueCurve stage 1: curve marks on Lite's shapes (litecurves.h).

#include "engine/lite/litecurves.h"

#include <manifold/cross_section.h>
#include <manifold/polygon.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <shared_mutex>
#include <unordered_map>

namespace omamake::lite::curves {

using manifold::mat3x4;
using manifold::vec2;
using manifold::vec3;
using manifold::vec4;
namespace la = manifold::la;

namespace {

std::shared_mutex g_lock;
std::unordered_map<std::uint32_t, std::vector<Surface>> g_tables;   // shape ID -> its surfaces (row = face ID)

bool envOn(const char *name) {
    const char *v = std::getenv(name);
    return v && *v && std::strcmp(v, "0") != 0;
}

// Points of one profile, looked up by where they are (a grid a hair coarser than the profile's own rounding).
struct PointGrid {
    double cell;
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> cells;   // -> step numbers starting or ending there
    explicit PointGrid(double c) : cell(c) {}
    std::uint64_t key(long long i, long long j) const {
        return (std::uint64_t(i) * 0x9E3779B97F4A7C15ull) ^ std::uint64_t(j);
    }
    void add(vec2 p, std::uint32_t step) {
        cells[key(std::llround(p.x / cell), std::llround(p.y / cell))].push_back(step);
    }
    template <class F> void near(vec2 p, F &&f) const {
        const long long i = std::llround(p.x / cell), j = std::llround(p.y / cell);
        for (long long a = i - 1; a <= i + 1; ++a)
            for (long long b = j - 1; b <= j + 1; ++b)
                if (const auto it = cells.find(key(a, b)); it != cells.end())
                    for (const std::uint32_t s : it->second)
                        f(s);
    }
};

// Distance from p to the segment a-b.
double toSegment(vec2 p, vec2 a, vec2 b) {
    const vec2 ab = b - a;
    const double len2 = la::dot(ab, ab);
    const double f = len2 > 0 ? std::clamp(la::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
    return la::length(a + ab * f - p);
}

// One profile, as steps (each point to the next round its loop) with the surface each step sweeps.
struct Steps {
    std::vector<vec2> a, b;             // each step's ends
    std::vector<std::uint32_t> row;     // its table row
    PointGrid grid;
    double tol;
    explicit Steps(double t) : grid(std::max(t * 4, 1e-7)), tol(t) {}
    void add(vec2 from, vec2 to, std::uint32_t r) {
        const std::uint32_t s = std::uint32_t(a.size());
        a.push_back(from), b.push_back(to), row.push_back(r);
        grid.add(from, s), grid.add(to, s);
    }
    // The step a chord p-q of the made shape lies along: both ends on it. Collinear steps the profile's clean-up
    // joined share one surface, so any of them answers.
    long find(vec2 p, vec2 q) const {
        long best = -1;
        double bestOff = std::numeric_limits<double>::infinity();
        auto tryStep = [&](std::uint32_t s) {
            const double off = std::max(toSegment(p, a[s], b[s]), toSegment(q, a[s], b[s]));
            if (off < bestOff)
                bestOff = off, best = long(s);
        };
        grid.near(p, tryStep);
        grid.near(q, tryStep);
        if (best >= 0 && bestOff <= tol)
            return best;
        // Joined collinear steps: p and q at the ends of two different steps on one line.
        long viaLine = -1;
        grid.near(p, [&](std::uint32_t s) {
            const vec2 ab = b[s] - a[s];
            const double len = la::length(ab);
            if (viaLine >= 0 || len <= 0)
                return;
            const vec2 n(-ab.y / len, ab.x / len);
            if (std::abs(la::dot(q - a[s], n)) <= tol && std::abs(la::dot(p - a[s], n)) <= tol)
                viaLine = long(s);
        });
        return viaLine;
    }
};

double sizeOf(const manifold::Manifold &m) {
    const manifold::Box box = m.BoundingBox();
    return la::length(box.max - box.min);
}

} // namespace

// ---- Curve2: a sketch curve exactly ----

vec2 Curve2::at(double t) const {
    if (ellipse) {
        const vec2 minor(-axis.y, axis.x);
        return centre + axis * (ra * std::cos(t)) + minor * (rb * std::sin(t));
    }
    // de Boor on the poles in homogeneous form (weight w: (w x, w y, w))
    const int p = degree, n = int(poles.size());
    int k = p;   // before t0 or past t1: the end span's polynomial carried on   // the span: knots[k] <= t < knots[k + 1], within p .. n - 1
    while (k < n - 1 && t >= knots[std::size_t(k + 1)])
        ++k;
    std::vector<manifold::vec3> d(std::size_t(p + 1));
    for (int j = 0; j <= p; ++j) {
        const std::size_t i = std::size_t(j + k - p);
        const double w = weights.empty() ? 1.0 : weights[i];
        d[std::size_t(j)] = manifold::vec3(poles[i].x * w, poles[i].y * w, w);
    }
    for (int r = 1; r <= p; ++r)
        for (int j = p; j >= r; --j) {
            const double lo = knots[std::size_t(j + k - p)], hi = knots[std::size_t(j + 1 + k - r)];
            const double a = hi > lo ? (t - lo) / (hi - lo) : 0.0;
            d[std::size_t(j)] = d[std::size_t(j - 1)] * (1 - a) + d[std::size_t(j)] * a;
        }
    const manifold::vec3 &h = d[std::size_t(p)];
    return vec2(h.x / h.z, h.y / h.z);
}

vec2 Curve2::tangent(double t) const {
    if (ellipse) {
        const vec2 minor(-axis.y, axis.x);
        return axis * (-ra * std::sin(t)) + minor * (rb * std::cos(t));
    }
    // Either side of t (a knot inside: the curve itself either side, fine to the step's size; at an end: its span
    // carried on, the same polynomial).
    const double h = 1e-6 * std::max(1e-12, t1 - t0);
    return (at(t + h) - at(t - h)) / (2 * h);
}

void Curve2::prepare() {
    if (ellipse) {
        t0 = 0, t1 = 2 * M_PI;
    } else {
        t0 = knots[std::size_t(degree)];
        t1 = knots[knots.size() - 1 - std::size_t(degree)];
    }
    const int spans = ellipse ? 16 : std::max(1, int(poles.size()) - degree);
    const int n = std::clamp(16 * spans, 64, 2048);
    m_sampleT.resize(std::size_t(n) + 1);
    m_samplePt.resize(std::size_t(n) + 1);
    for (int i = 0; i <= n; ++i) {
        m_sampleT[std::size_t(i)] = t0 + (t1 - t0) * i / n;
        m_samplePt[std::size_t(i)] = at(m_sampleT[std::size_t(i)]);
    }
    vec2 lo = m_samplePt[0], hi = lo;
    for (const vec2 &q : m_samplePt)
        lo = la::min(lo, q), hi = la::max(hi, q);
    extent = la::length(hi - lo) / 2;
}

double Curve2::nearest(vec2 p, double *tOut, vec2 *foot, bool runOn) const {
    // The nearest sample, then the distance narrowed between its neighbours (golden section), then Newton on
    // (C - p) . C' = 0 to the last bits.
    std::size_t best = 0;
    double bd = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < m_samplePt.size(); ++i)
        if (const double dd = la::length2(m_samplePt[i] - p); dd < bd)
            bd = dd, best = i;
    const std::size_t last = m_sampleT.size() - 1;
    double lo = m_sampleT[best > 0 ? best - 1 : 0], hi = m_sampleT[std::min(best + 1, last)];
    if (ellipse && (best == 0 || best == last)) {   // closed: either side of the start
        const double step = m_sampleT[1] - m_sampleT[0];
        lo = (best == 0 ? t0 : t1) - step, hi = (best == 0 ? t0 : t1) + step;
    }
    const double g = (std::sqrt(5.0) - 1) / 2;
    const auto dist2 = [&](double t) { return la::length2(at(t) - p); };
    for (int k = 0; k < 40; ++k) {
        const double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
        if (dist2(x1) <= dist2(x2))
            hi = x2;
        else
            lo = x1;
    }
    double t = (lo + hi) / 2;
    // At an end, and carried on: the nearest on the end span's polynomial beyond it (as far again as half the curve).
    if (runOn && !ellipse && (best == 0 || best == last)) {
        const double reach = (t1 - t0) / 2, from = best == 0 ? t0 : t1, way = best == 0 ? -1.0 : 1.0;
        double bt = from, bb = dist2(from);
        for (int i = 1; i <= 64; ++i)
            if (const double tt = from + way * reach * i / 64, dd = dist2(tt); dd < bb)
                bb = dd, bt = tt;
        if (bt != from) {
            double l2 = bt - reach / 64, h2 = bt + reach / 64;
            for (int k = 0; k < 40; ++k) {
                const double x1 = h2 - g * (h2 - l2), x2 = l2 + g * (h2 - l2);
                if (dist2(x1) <= dist2(x2))
                    h2 = x2;
                else
                    l2 = x1;
            }
            t = (l2 + h2) / 2;
        }
    }
    for (int k = 0; k < 4; ++k) {
        const vec2 c = at(t) - p, d1 = tangent(t);
        const double h = 1e-5 * std::max(1e-12, t1 - t0);
        const vec2 d2 = (tangent(t + h) - tangent(t - h)) / (2 * h);
        const double f = la::dot(c, d1), df = la::dot(d1, d1) + la::dot(c, d2);
        if (!(std::abs(df) > 0))
            break;
        double next = t - f / df;
        if (!ellipse && !runOn)
            next = std::clamp(next, t0, t1);
        if (dist2(next) > dist2(t))
            break;
        t = next;
    }
    const vec2 q = at(t);
    if (tOut)
        *tOut = t;
    if (foot)
        *foot = q;
    return la::length(q - p);
}

bool Curve2::sameAs(const Curve2 &o, double tol) const {
    if (ellipse != o.ellipse)
        return false;
    if (ellipse)
        return la::length(centre - o.centre) <= tol && std::abs(ra - o.ra) <= tol && std::abs(rb - o.rb) <= tol
            && (std::abs(ra - rb) <= tol || std::abs(std::abs(la::dot(axis, o.axis)) - 1) <= 1e-12);
    if (degree != o.degree || poles.size() != o.poles.size() || knots.size() != o.knots.size() || weights.size() != o.weights.size())
        return false;
    for (std::size_t i = 0; i < poles.size(); ++i)
        if (la::length(poles[i] - o.poles[i]) > tol)
            return false;
    for (std::size_t i = 0; i < knots.size(); ++i)
        if (std::abs(knots[i] - o.knots[i]) > 1e-12 * std::max(1.0, std::abs(knots[i])))
            return false;
    for (std::size_t i = 0; i < weights.size(); ++i)
        if (std::abs(weights[i] - o.weights[i]) > 1e-12 * std::max(1.0, std::abs(weights[i])))
            return false;
    return true;
}

namespace {
template <class T> void putRaw(std::string &out, const T &v) { out.append(reinterpret_cast<const char *>(&v), sizeof v); }
} // namespace

std::string Curve2::bytes() const {
    std::string out;
    putRaw(out, std::uint8_t(ellipse));
    for (const double x : {centre.x, centre.y, axis.x, axis.y, ra, rb})
        putRaw(out, x);
    putRaw(out, std::uint32_t(degree));
    putRaw(out, std::uint32_t(poles.size()));
    for (const vec2 &q : poles)
        putRaw(out, q.x), putRaw(out, q.y);
    putRaw(out, std::uint32_t(weights.size()));
    for (const double w : weights)
        putRaw(out, w);
    putRaw(out, std::uint32_t(knots.size()));
    for (const double k : knots)
        putRaw(out, k);
    return out;
}

std::shared_ptr<const Curve2> Curve2::fromBytes(std::string_view b, std::size_t &used) {
    std::size_t at = 0;
    bool fine = true;
    const auto get = [&](auto &v) {
        if (at + sizeof v > b.size()) {
            fine = false;
            return;
        }
        std::memcpy(&v, b.data() + at, sizeof v);
        at += sizeof v;
    };
    auto c = std::make_shared<Curve2>();
    std::uint8_t e = 0;
    get(e);
    c->ellipse = e != 0;
    for (double *x : {&c->centre.x, &c->centre.y, &c->axis.x, &c->axis.y, &c->ra, &c->rb})
        get(*x);
    std::uint32_t deg = 0, n = 0;
    get(deg);
    get(n);
    if (!fine || n > 1000000)
        return nullptr;
    c->degree = int(deg);
    c->poles.resize(n);
    for (vec2 &q : c->poles)
        get(q.x), get(q.y);
    get(n);
    if (!fine || n > 1000000)
        return nullptr;
    c->weights.resize(n);
    for (double &w : c->weights)
        get(w);
    get(n);
    if (!fine || n > 1000000)
        return nullptr;
    c->knots.resize(n);
    for (double &k : c->knots)
        get(k);
    if (!fine)
        return nullptr;
    if (!c->ellipse && (c->degree < 1 || c->poles.size() <= std::size_t(c->degree) || c->knots.size() != c->poles.size() + std::size_t(c->degree) + 1
                        || (!c->weights.empty() && c->weights.size() != c->poles.size())))
        return nullptr;
    if (c->ellipse && !(c->ra > 0 && c->rb > 0))
        return nullptr;
    c->prepare();
    used = at;
    return c;
}

std::shared_ptr<const Curve2> Curve2::from(const Profile::Curve &pc) {
    auto c = std::make_shared<Curve2>();
    if (pc.ellipse) {
        c->ellipse = true;
        c->centre = vec2(pc.centre.x, pc.centre.y);
        const vec2 along = vec2(pc.major.x, pc.major.y) - c->centre;
        c->ra = la::length(along);
        c->rb = pc.minor;
        if (!(c->ra > 0) || !(c->rb > 0))
            return nullptr;
        c->axis = along / c->ra;
    } else {
        c->degree = pc.degree;
        for (const Point2 &q : pc.poles)
            c->poles.push_back(vec2(q.x, q.y));
        c->weights = pc.weights;
        if (pc.knots.size() != pc.mults.size())
            return nullptr;
        for (std::size_t i = 0; i < pc.knots.size(); ++i)
            for (int m = 0; m < pc.mults[i]; ++m)
                c->knots.push_back(pc.knots[i]);
        if (c->degree < 1 || c->poles.size() <= std::size_t(c->degree) || c->knots.size() != c->poles.size() + std::size_t(c->degree) + 1
            || (!c->weights.empty() && c->weights.size() != c->poles.size()))
            return nullptr;
    }
    c->prepare();
    return c;
}

std::shared_ptr<const Curve2> Curve2::movedBy(vec2 o, vec2 X, vec2 Y) const {
    auto c = std::make_shared<Curve2>(*this);
    const auto move = [&](vec2 p) { return o + X * p.x + Y * p.y; };
    if (ellipse) {
        c->centre = move(centre);
        c->axis = X * axis.x + Y * axis.y;
    } else {
        for (vec2 &q : c->poles)   // a B-spline (rational too) moved by moving its poles
            q = move(q);
    }
    c->prepare();
    return c;
}

const char *Surface::name() const {
    static const char *names[] = {"plane", "cylinder", "cone", "sphere", "torus", "helix", "extrusion", "revolution", "swept", "unknown", "blend", "spline"};
    return names[kind];
}

vec2 Surface::flat(vec3 p, double *z) const {
    const vec3 v = p - c;
    if (z)
        *z = la::dot(v, d);
    return vec2(la::dot(v, e), la::dot(v, la::cross(d, e) * lead));
}

vec2 Surface::across(vec3 p, double *tOut, vec3 *along, vec3 *out) const {
    double z = 0, t = 0;
    const vec2 q = flat(p, &z);
    vec2 foot;
    curve->nearest(q, &t, &foot, true);
    vec2 tg = curve->tangent(t);
    tg = la::length(tg) > 0 ? la::normalize(tg) : vec2(1, 0);
    const vec2 left(-tg.y, tg.x);
    const vec3 ex = e, ey = la::cross(d, e) * lead;
    if (tOut)
        *tOut = t;
    if (along)
        *along = ex * tg.x + ey * tg.y;
    if (out)
        *out = ex * left.x + ey * left.y;
    return vec2(la::dot(q - foot, left), z);
}

Surface Surface::moved(const mat3x4 &m) const {
    Surface s = *this;
    s.c = m * vec4(c, 1);
    const vec3 dd = m * vec4(d, 0);
    s.d = la::length(dd) > 0 ? la::normalize(dd) : d;
    if (kind == Cylinder && lead == 1) {
        const vec3 ee = m * vec4(e, 0);
        s.e = la::length(ee) > 0 ? la::normalize(ee) : e;
    }
    if (kind == Extrusion || kind == Swept) {
        const vec3 ee = m * vec4(e, 0);
        s.e = la::length(ee) > 0 ? la::normalize(ee) : e;
        const manifold::mat3 l(m[0], m[1], m[2]);
        if (la::determinant(l) < 0)   // a mirror: the curve's y now the other way round
            s.lead = -lead;
    }
    if (kind == Blend && blend) {
        // The patch's plane moved with it (a mirror or a scale too: x, y and heights scale by the move's size).
        omamake::blend::Patch b = *blend;
        const vec3 o = m * vec4(b.o[0], b.o[1], b.o[2], 1), u = m * vec4(b.u[0], b.u[1], b.u[2], 0),
                   v = m * vec4(b.v[0], b.v[1], b.v[2], 0), n = m * vec4(b.n[0], b.n[1], b.n[2], 0);
        const double k = la::length(u);
        b.o = {o.x, o.y, o.z};
        b.u = {u.x / k, u.y / k, u.z / k};
        b.v = {v.x / k, v.y / k, v.z / k};
        b.n = {n.x / k, n.y / k, n.z / k};
        if (std::abs(k - 1) > 1e-12) {
            for (auto &c : b.corners)
                c = {c[0] * k, c[1] * k};
            for (auto &e : b.edge)
                e[2] *= k;
            for (auto &r : b.rise)
                r[2] *= k;
            for (double &h : b.coef)
                h *= k;
            b.size *= k;
        }
        s.blend = std::make_shared<const omamake::blend::Patch>(std::move(b));
    }
    if (kind == Spline && spline) {
        // A NURBS surface moves with its poles.
        const vec3 o = m * vec4(0, 0, 0, 1), ex = m * vec4(1, 0, 0, 0), ey = m * vec4(0, 1, 0, 0), ez = m * vec4(0, 0, 1, 0);
        const double rows[12] = {ex.x, ey.x, ez.x, o.x, ex.y, ey.y, ez.y, o.y, ex.z, ey.z, ez.z, o.z};
        const bool still = ex == vec3(1, 0, 0) && ey == vec3(0, 1, 0) && ez == vec3(0, 0, 1) && o == vec3(0, 0, 0);
        if (!still)
            s.spline = std::make_shared<const omamake::spline::Patch>(spline->moved(rows));
    }
    if (kind == Helix) {
        const vec3 ee = m * vec4(e, 0);
        s.e = la::length(ee) > 0 ? la::normalize(ee) : e;
        // A mirror turns the hand: the turn round the moved axis runs the other way.
        const manifold::mat3 l(m[0], m[1], m[2]);
        if (la::determinant(l) < 0)
            s.lead = -lead;
    }
    return s;
}

double Surface::off(vec3 p, vec3 *normal) const {
    const vec3 v = p - c;
    if (kind == Spline) {
        if (!spline) {
            if (normal)
                *normal = d;
            return 1e300;
        }
        omamake::spline::P3 m;
        const double away = spline->off({p.x, p.y, p.z}, normal ? &m : nullptr);
        if (normal)
            *normal = vec3(m[0], m[1], m[2]);
        return away;
    }
    if (kind == Blend) {
        if (!blend) {
            if (normal)
                *normal = d;
            return 1e300;
        }
        omamake::blend::P3 m;
        const double away = blend->off({p.x, p.y, p.z}, normal ? &m : nullptr);
        if (normal)
            *normal = vec3(m[0], m[1], m[2]);
        return away;
    }
    switch (kind) {
    case Plane:
        if (normal)
            *normal = d;
        return std::abs(la::dot(v, d));
    case Sphere: {
        const double len = la::length(v);
        if (normal)
            *normal = len > 0 ? v / len : vec3(0, 0, 1);
        return std::abs(len - r);
    }
    case Unknown:
        if (normal)
            *normal = vec3(0, 0, 0);
        return std::numeric_limits<double>::infinity();
    case Swept: {
        if (!curve) {
            if (normal)
                *normal = vec3(0, 0, 0);
            return std::numeric_limits<double>::infinity();
        }
        vec3 outward;
        const vec2 wz = across(p, nullptr, nullptr, &outward);
        vec2 n2;
        double dist;
        if (r > 0) {
            const vec2 w = wz - a;
            const double l = la::length(w);
            dist = std::abs(l - r);
            n2 = l > 0 ? w / l : vec2(1, 0);
        } else {
            const vec2 tt = la::length(t) > 0 ? la::normalize(t) : vec2(1, 0);
            n2 = vec2(-tt.y, tt.x);
            const double sgn = la::dot(wz - a, n2);
            dist = std::abs(sgn);
        }
        if (normal)
            *normal = outward * n2.x + d * n2.y;
        return dist;
    }
    case Extrusion:
    case Revolution: {
        if (!curve) {
            if (normal)
                *normal = vec3(0, 0, 0);
            return std::numeric_limits<double>::infinity();
        }
        // Its plane's (x, y) (Extrusion) or (out, along) (Revolution); the nearest point on the curve there. The
        // distance across the surface is that distance: the surface is the curve moved straight (or turned), square
        // to the plane it lies in.
        vec2 q;
        vec3 ux, uy;
        if (kind == Extrusion) {
            ux = e, uy = la::cross(d, e) * lead;
            q = vec2(la::dot(v, ux), la::dot(v, uy));
        } else {
            const double h = la::dot(v, d);
            const vec3 w = v - d * h;
            const double rho = la::length(w);
            ux = rho > 0 ? w / rho : la::normalize(la::cross(d, std::abs(d.x) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0)));
            uy = d;
            q = vec2(rho, h);
        }
        double t = 0;
        vec2 foot;
        const double dist = curve->nearest(q, &t, &foot);
        if (normal) {
            vec2 n2 = q - foot;
            if (!(la::length(n2) > 1e-12 * std::max(1.0, la::length(q)))) {
                const vec2 tg = curve->tangent(t);
                n2 = vec2(-tg.y, tg.x);
            }
            n2 = la::length(n2) > 0 ? la::normalize(n2) : vec2(1, 0);
            *normal = ux * n2.x + uy * n2.y;
        }
        return dist;
    }
    case Helix: {
        // In the plane through the axis and p: p is (rho, h); the side there is the line at angle 0 moved lead x q / 2 pi
        // along the axis (q: p's turn from e), and every lead on from that. Its distance there, to the nearest copy (the
        // distance across the surface is at most this: the flank leans by the helix angle).
        const double h = la::dot(v, d);
        const vec3 q = v - d * h, f = la::cross(d, e);
        const double rho = la::length(q), turn = std::atan2(la::dot(q, f), la::dot(q, e));
        const vec2 n2(-t.y, t.x);
        double gap = la::dot(vec2(rho, h - lead * turn / (2 * M_PI)) - a, n2);
        const double period = std::abs(lead * n2.y);
        if (period > 0)
            gap = std::remainder(gap, period);
        if (normal) {
            const vec3 u = rho > 0 ? q / rho : e, w = la::cross(d, u);
            const vec3 n = la::cross(u * t.x + d * t.y, w * rho + d * (lead / (2 * M_PI)));
            *normal = la::length(n) > 0 ? la::normalize(n) : u;
        }
        return std::abs(gap);
    }
    default:
        break;
    }
    const double h = la::dot(v, d);
    const vec3 q = v - d * h;
    const double rho = la::length(q);
    const vec3 u = rho > 0 ? q / rho : la::normalize(la::cross(d, std::abs(d.x) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0)));
    if (kind == Cylinder) {
        if (normal)
            *normal = u;
        return std::abs(rho - r);
    }
    if (kind == Cone) {
        if (normal)
            *normal = la::normalize(u * std::cos(half) - d * std::sin(half));
        return std::abs(rho * std::cos(half) - h * std::sin(half));
    }
    const double a = rho - R, len = std::hypot(a, h);   // torus
    if (normal)
        *normal = len > 0 ? la::normalize(u * a + d * h) : u;
    return std::abs(len - r);
}

bool Surface::same(const Surface &o, double tol) const {
    if (kind != o.kind || std::abs(r - o.r) > tol || std::abs(R - o.R) > tol || std::abs(half - o.half) > 1e-9)
        return false;
    switch (kind) {
    case Unknown: return false;   // never one row for two unknowns: each stays apart
    case Blend: return blend && o.blend && (blend == o.blend || blend->same(*o.blend, tol));
    case Spline: return spline && o.spline && (spline == o.spline || spline->same(*o.spline, tol));
    case Extrusion: {
        // The same curve in the same plane frame (d either way, the frame's y with it), lying the same way across.
        if (!curve || !o.curve || std::abs(std::abs(la::dot(d, o.d)) - 1) > 1e-12 || la::dot(e, o.e) < 1 - 1e-12)
            return false;
        if (la::dot(d, o.d) * lead * o.lead < 0)
            return false;
        const vec3 w = o.c - c;
        if (la::length(w - d * la::dot(w, d)) > tol)
            return false;
        return curve == o.curve || curve->sameAs(*o.curve, tol);
    }
    case Swept: {
        // The same curve in the same frame (here exactly: d the same way, so z means the same) and the same section.
        if (!curve || !o.curve || la::dot(d, o.d) < 1 - 1e-12 || la::dot(e, o.e) < 1 - 1e-12 || lead * o.lead < 0)
            return false;
        const vec3 w = o.c - c;
        if (la::length(w) > tol || std::abs(r - o.r) > tol || la::length(a - o.a) > tol)
            return false;
        if (r == 0 && std::abs(la::cross(la::normalize(t), la::normalize(o.t))) > 1e-9)
            return false;
        return curve == o.curve || curve->sameAs(*o.curve, tol);
    }
    case Revolution:
        if (!curve || !o.curve || la::length(c - o.c) > tol || la::dot(d, o.d) < 1 - 1e-12)
            return false;
        return curve == o.curve || curve->sameAs(*o.curve, tol);
    case Helix: {
        // The same axis (either way), the same lead, and o's side lying on this one: running the same way, one point of
        // it on this surface. (Two points of it on the surface a unit apart was ambiguous: the surface repeats every lead,
        // and an M3's flank rises 0.5 mm in 1, one lead, so its flank and the short radial side past its crest counted as
        // one, and 1676 flank triangles took the radial side's mark, 2026-12-02.)
        if (std::abs(la::dot(d, o.d)) < 1 - 1e-12 || std::abs(std::abs(lead) - std::abs(o.lead)) > tol)
            return false;
        const vec3 w = o.c - c;
        if (la::length(w - d * la::dot(w, d)) > tol)
            return false;
        const double tl = la::length(t), otl = la::length(o.t);
        if (!(tl > 0) || !(otl > 0) || std::abs(t.x * o.t.y - t.y * o.t.x) > 1e-9 * tl * otl)
            return false;
        if (off(o.c + o.e * o.a.x + o.d * o.a.y) > tol)
            return false;
        return la::dot(d, o.d) * lead * o.lead > 0;   // the same hand
    }
    case Sphere: return la::length(c - o.c) <= tol;
    case Plane:
        return std::abs(std::abs(la::dot(d, o.d)) - 1) <= 1e-12 && std::abs(la::dot(o.c - c, d)) <= tol;
    case Cone: return la::length(c - o.c) <= tol && la::dot(d, o.d) >= 1 - 1e-12 && std::abs(half - o.half) <= 1e-12;
    default: {   // cylinder, torus: the same axis line (a torus also at the same place along it)
        if (std::abs(std::abs(la::dot(d, o.d)) - 1) > 1e-12)
            return false;
        const vec3 w = o.c - c;
        const double along = la::dot(w, d);
        if (la::length(w - d * along) > tol)
            return false;
        return kind == Cylinder || std::abs(along) <= tol;
    }
    }
}

std::uint32_t Table::add(const Surface &s) {
    const double tol = 1e-7 * std::max({1.0, std::abs(s.r), std::abs(s.R), la::length(s.c)});
    for (std::size_t i = 0; i < rows.size(); ++i)
        if (rows[i].same(s, tol))
            return std::uint32_t(i);
    rows.push_back(s);
    return std::uint32_t(rows.size() - 1);
}

bool checking() {
    static const bool on = envOn("OMAMAKE_CURVE_CHECK");
    return on;
}
bool tinting() {
    static const bool on = envOn("OMAMAKE_DEBUG_CURVES");
    return on;
}

manifold::Manifold tagged(const manifold::Manifold &shape, Table table, const std::vector<std::uint32_t> &rowOf,
                          const char *what) {
    manifold::MeshGL64 gl = shape.GetMeshGL64();
    const std::size_t nt = gl.NumTri();
    if (rowOf.size() != nt || gl.runOriginalID.size() != 1) {
        std::fprintf(stderr, "truecurve: %s: not marked (%zu marks for %zu triangles, %zu shapes in it)\n", what,
                     rowOf.size(), nt, gl.runOriginalID.size());
        return shape;
    }
    const std::uint32_t id = gl.runOriginalID[0];
    const manifold::Manifold out = shape.WithFaceIDs(std::vector<int>(rowOf.begin(), rowOf.end()));
    if (out.OriginalID() != int(id) || std::size_t(out.NumTri()) != nt) {
        std::fprintf(stderr, "truecurve: %s: not marked (not a new shape: %d of %u)\n", what, out.OriginalID(), id);
        return shape;
    }
    {
        const std::unique_lock<std::shared_mutex> hold(g_lock);
        g_tables[id] = std::move(table.rows);
    }
    return out;
}

manifold::Manifold tagFitted(const manifold::Manifold &shape, const std::vector<Fit> &fits, bool flatRest, const char *what) {
    if (shape.IsEmpty())
        return shape;
    const manifold::Manifold own = shape.AsOriginal();
    const manifold::MeshGL64 gl = own.GetMeshGL64();
    const std::size_t nt = gl.NumTri();
    Table table;
    std::vector<std::uint32_t> rowOf(nt, 0x7fffffffu);   // past the table: no mark
    std::vector<std::uint32_t> fitRow(fits.size(), UINT32_MAX);
    std::size_t onFit = 0, flat = 0, none = 0;
    for (std::size_t k = 0; k < nt; ++k) {
        vec3 p[3];
        for (int j = 0; j < 3; ++j) {
            const std::uint64_t v = gl.triVerts[3 * k + std::size_t(j)];
            p[j] = vec3(gl.vertProperties[v * gl.numProp], gl.vertProperties[v * gl.numProp + 1], gl.vertProperties[v * gl.numProp + 2]);
        }
        const vec3 cross = la::cross(p[1] - p[0], p[2] - p[0]);
        const double twice = la::length(cross);
        if (twice <= 0) {
            ++none;
            continue;
        }
        const vec3 n = cross / twice, mid = (p[0] + p[1] + p[2]) / 3.0;
        bool found = false;
        for (std::size_t f = 0; f < fits.size() && !found; ++f) {
            const Fit &fit = fits[f];
            vec3 sn;
            if (fit.surface.off(mid, &sn) > fit.tol || std::abs(la::dot(sn, n)) < std::cos(fit.turn))
                continue;
            bool on = true;
            for (const vec3 &q : p)
                on = on && fit.surface.off(q) <= fit.tol;
            if (!on)
                continue;
            if (fitRow[f] == UINT32_MAX)
                fitRow[f] = table.add(fit.surface);
            rowOf[k] = fitRow[f];
            found = true;
            ++onFit;
        }
        if (found)
            continue;
        if (none + flat < 3 && !flatRest) {   // the first few left, in full: how near each fit came (always: never silent)
            std::string near;
            for (const Fit &fit : fits) {
                vec3 sn;
                const double o = fit.surface.off(mid, &sn);
                char b[96];
                std::snprintf(b, sizeof b, " %s %.2e/%.0f deg", fit.surface.name(), o, std::acos(std::min(1.0, std::abs(la::dot(sn, n)))) * 180 / M_PI);
                near += b;
            }
            std::fprintf(stderr, "truecurve: %s: triangle %zu at %.6g,%.6g,%.6g (normal %.3f,%.3f,%.3f) on none:%s\n", what, k, mid.x, mid.y,
                         mid.z, n.x, n.y, n.z, near.c_str());
        }
        if (flatRest) {
            Surface s;
            s.kind = Surface::Plane;
            s.d = n;
            s.c = mid;
            rowOf[k] = table.add(s);
            ++flat;
        } else {
            ++none;
        }
    }
    if (checking() || none > 0)
        std::fprintf(stderr, "truecurve: %s: %zu triangles: %zu on its curves, %zu flat, %zu not marked\n", what, nt, onFit, flat, none);
    return tagged(own, std::move(table), rowOf, what);
}

manifold::Manifold tagBox(const manifold::Manifold &box, vec3 size) {
    const manifold::MeshGL64 gl = box.GetMeshGL64();
    Table table;
    std::vector<std::uint32_t> rowOf(gl.NumTri());
    for (std::size_t k = 0; k < rowOf.size(); ++k) {
        vec3 p[3];
        for (int j = 0; j < 3; ++j) {
            const std::uint64_t v = gl.triVerts[3 * k + std::size_t(j)];
            p[j] = vec3(gl.vertProperties[v * gl.numProp], gl.vertProperties[v * gl.numProp + 1], gl.vertProperties[v * gl.numProp + 2]);
        }
        const vec3 n = la::cross(p[1] - p[0], p[2] - p[0]);
        const int axis = std::abs(n.x) >= std::abs(n.y) && std::abs(n.x) >= std::abs(n.z) ? 0 : std::abs(n.y) >= std::abs(n.z) ? 1 : 2;
        Surface s;
        s.kind = Surface::Plane;
        s.d = vec3(0, 0, 0);
        s.d[axis] = n[axis] > 0 ? 1 : -1;
        s.c = vec3(0, 0, 0);
        s.c[axis] = n[axis] > 0 ? size[axis] : 0;
        rowOf[k] = table.add(s);
    }
    return tagged(box, std::move(table), rowOf, "Box");
}

manifold::Manifold tagExtrude(const manifold::Manifold &prism, const Profile &profile, double from, double to, bool pushedDown) {
    const double size = std::max(sizeOf(prism), 1e-9);
    const double tol = std::max(1e-7, size * 1e-8);
    Table table;
    Steps steps(tol);
    // The sketch's curves exactly (ellipses, splines; 2026-12-02): each made once, its sides one Extrusion each.
    std::vector<std::shared_ptr<const Curve2>> exact(profile.curves.size());
    for (std::size_t i = 0; i < profile.curves.size(); ++i)
        if (!(exact[i] = Curve2::from(profile.curves[i])))
            std::fprintf(stderr, "truecurve: Extrude: the sketch's curve %zu couldn't be read exactly; its side left unmarked\n", i);
    for (std::size_t l = 0; l < profile.loops.size(); ++l) {
        const auto &loop = profile.loops[l];
        const std::size_t n = loop.size();
        // Arcs only where the profile says so (a sketch's: centres per step, NaN when straight); an outline read off
        // a face has no word on it (centres empty), so its sides are unknown, never guessed.
        const bool known = l < profile.centres.size() && profile.centres[l].size() == n;
        const bool sized = known && l < profile.radii.size() && profile.radii[l].size() == n;
        const bool onCurves = l < profile.onCurve.size() && profile.onCurve[l].size() == n;
        // A loop that is one whole circle: the Heavy engine makes it from three of its points, the first among them,
        // so its cylinder's seam points at the first; OpenCascade's prism turns the cylinder's axis against the push
        // (BRepSweep_Translation::MakeEmptyFace, GeomAdaptor_SurfaceOfLinearExtrusion::Cylinder).
        bool whole = known && n >= 3;
        for (std::size_t i = 0; whole && i < n; ++i) {
            const Point2 &c0 = profile.centres[l][0], &ci = profile.centres[l][i];
            whole = !std::isnan(ci.x) && !(onCurves && profile.onCurve[l][i] >= 0) && std::abs(ci.x - c0.x) < 1e-9 && std::abs(ci.y - c0.y) < 1e-9
                 && !(sized && std::abs(profile.radii[l][i] - profile.radii[l][0]) > 1e-9);
        }
        vec3 seam(1, 0, 0);
        const vec3 axis(0, 0, pushedDown ? 1 : -1);
        if (whole) {
            const vec2 p0 = vec2(loop[0].x, loop[0].y) - vec2(profile.centres[l][0].x, profile.centres[l][0].y);
            if (la::length(p0) > 0)
                seam = vec3(la::normalize(p0), 0);
        }
        for (std::size_t i = 0; i < n; ++i) {
            const vec2 p(loop[i].x, loop[i].y), q(loop[(i + 1) % n].x, loop[(i + 1) % n].y);
            Surface s;
            if (onCurves && profile.onCurve[l][i] >= 0) {
                const std::size_t ci = std::size_t(profile.onCurve[l][i]);
                if (ci < exact.size() && exact[ci]) {
                    s.kind = Surface::Extrusion;
                    s.curve = exact[ci];
                    s.c = vec3(0, 0, 0);
                    s.d = vec3(0, 0, 1);
                    s.e = vec3(1, 0, 0);
                    s.lead = 1;
                }
            } else if (known) {
                const Point2 &cen = profile.centres[l][i];
                if (!std::isnan(cen.x) && !std::isnan(cen.y)) {
                    s.kind = Surface::Cylinder;
                    s.c = vec3(cen.x, cen.y, 0);
                    s.d = axis;
                    s.e = seam;
                    s.lead = 1;
                    // the sketch's own circle when known, as Heavy (else its ends, a hair inside where crossed)
                    s.r = sized && profile.radii[l][i] > 0 ? profile.radii[l][i]
                                                            : 0.5 * (la::length(p - vec2(cen.x, cen.y)) + la::length(q - vec2(cen.x, cen.y)));
                } else if (la::length(q - p) > 0) {
                    const vec2 t = la::normalize(q - p);
                    s.kind = Surface::Plane;
                    s.c = vec3(p.x, p.y, 0);
                    s.d = vec3(t.y, -t.x, 0);
                }
            }
            steps.add(p, q, table.add(s));
        }
    }
    Surface cap0, cap1;
    cap0.kind = cap1.kind = Surface::Plane;
    cap0.c = vec3(0, 0, from), cap0.d = vec3(0, 0, -1);
    cap1.c = vec3(0, 0, to), cap1.d = vec3(0, 0, 1);
    const std::uint32_t bottom = table.add(cap0), top = table.add(cap1);

    const manifold::MeshGL64 gl = prism.GetMeshGL64();
    std::vector<std::uint32_t> rowOf(gl.NumTri());
    std::uint32_t unknownRow = std::numeric_limits<std::uint32_t>::max();
    std::size_t lost = 0;
    for (std::size_t k = 0; k < rowOf.size(); ++k) {
        vec3 p[3];
        for (int j = 0; j < 3; ++j) {
            const std::uint64_t v = gl.triVerts[3 * k + std::size_t(j)];
            p[j] = vec3(gl.vertProperties[v * gl.numProp], gl.vertProperties[v * gl.numProp + 1], gl.vertProperties[v * gl.numProp + 2]);
        }
        const bool allLow = std::abs(p[0].z - from) <= tol && std::abs(p[1].z - from) <= tol && std::abs(p[2].z - from) <= tol;
        const bool allHigh = std::abs(p[0].z - to) <= tol && std::abs(p[1].z - to) <= tol && std::abs(p[2].z - to) <= tol;
        if (allLow || allHigh) {
            rowOf[k] = allLow ? bottom : top;
            continue;
        }
        // A side: its two distinct places in the profile.
        vec2 a(p[0].x, p[0].y), b = a;
        for (int j = 1; j < 3; ++j)
            if (la::length(vec2(p[j].x, p[j].y) - a) > tol)
                b = vec2(p[j].x, p[j].y);
        const long s = steps.find(a, b);
        if (s >= 0) {
            rowOf[k] = steps.row[std::size_t(s)];
            continue;
        }
        ++lost;
        if (unknownRow == std::numeric_limits<std::uint32_t>::max())
            unknownRow = table.add(Surface{});
        rowOf[k] = unknownRow;
    }
    if (lost)
        std::fprintf(stderr, "truecurve: Extrude: %zu side triangle(s) matched no profile step, marked unknown\n", lost);
    return tagged(prism, std::move(table), rowOf, "Extrude");
}

// Extrude with a taper in Lite (owner, 2026-12-03: "a real tool gap we need to fix"; sketched curves too: "a person can put
// true curves into a sketched profile"), the way the Heavy engine drafts one (heavy/taper.cpp): every step of the
// outline gets its own leaning side (a straight step a leaning plane, an arc a cone, a sketch curve's step the side its
// offset sweeps, marked Swept), and each corner of the far outline sits where the two leaning sides beside it truly meet
// (worked out on the true lines, circles and curves, not the drawn steps). The outline at zSketch is the profile's own;
// at zGrown it has grown by `grow` mm (negative: shrunk), material side out. Built as one closed mesh, each triangle
// marked with its side's surface as it is made.
manifold::Manifold taperedExtrude(const Profile &profile, double zS, double zG, double D, std::string &why) {
    const double h = zG - zS;
    if (std::abs(h) < 1e-12) {
        why = "the extrude has no length";
        return {};
    }
    const std::size_t L = profile.loops.size();
    double size = std::max({1.0, std::abs(zS), std::abs(zG), std::abs(D)});
    for (const auto &loop : profile.loops)
        for (const Point2 &p : loop)
            size = std::max({size, std::abs(p.x), std::abs(p.y)});
    const double tol = 1e-9 * size;
    std::vector<std::shared_ptr<const Curve2>> exact(profile.curves.size());
    for (std::size_t i = 0; i < profile.curves.size(); ++i)
        if (!(exact[i] = Curve2::from(profile.curves[i])))
            std::fprintf(stderr, "truecurve: Taper: the sketch's curve %zu couldn't be read exactly; its side left unmarked\n", i);

    std::vector<std::vector<vec2>> P(L), Q(L);
    for (std::size_t l = 0; l < L; ++l) {
        for (const Point2 &p : profile.loops[l])
            P[l].push_back(vec2(p.x, p.y));
        if (P[l].size() < 3) {
            why = "a loop of the profile has fewer than three points";
            return {};
        }
    }
    const auto areaOf = [](const std::vector<vec2> &p) {
        double a = 0;
        for (std::size_t i = 0; i < p.size(); ++i)
            a += la::cross(p[i], p[(i + 1) % p.size()]);
        return a / 2;
    };
    const auto inside = [](vec2 q, const std::vector<vec2> &p) {
        bool in = false;
        for (std::size_t i = 0, j = p.size() - 1; i < p.size(); j = i++)
            if ((p[i].y > q.y) != (p[j].y > q.y) && q.x < (p[j].x - p[i].x) * (q.y - p[i].y) / (p[j].y - p[i].y) + p[i].x)
                in = !in;
        return in;
    };
    // Each loop's way round: +1 when the material lies on its left (an outline counter-clockwise, a hole clockwise),
    // so each step's right is out of the material, the way its side leans as the outline grows.
    std::vector<int> orient(L);
    for (std::size_t l = 0; l < L; ++l) {
        int depth = 0;
        for (std::size_t m = 0; m < L; ++m)
            if (m != l && inside(P[l][0], P[m]))
                ++depth;
        orient[l] = (areaOf(P[l]) > 0) == (depth % 2 == 0) ? 1 : -1;
    }

    // Each step as its true line, circle or sketch curve, and how its side leans.
    struct Step {
        int kind = 0;               // 0 straight (or a curve not known exactly: its drawn steps), 1 arc, 2 sketch curve
        vec2 out{0, 0};             // the drawn step's right, out of the material
        vec2 c{0, 0};               // arc: centre
        double r = 0, r2 = 0;       // arc: radius here and at the far end
        int s = 1;                  // arc: +1 when out of the material is away from the centre (it grows)
        std::shared_ptr<const Curve2> curve;
        int sgn = 1;                // curve: +1 when out of the material is to the curve's left
        int which = -1;             // curve: its number in the profile
    };
    std::vector<std::vector<Step>> steps(L);
    for (std::size_t l = 0; l < L; ++l) {
        const std::size_t n = P[l].size();
        const bool known = l < profile.centres.size() && profile.centres[l].size() == n;
        const bool sized = known && l < profile.radii.size() && profile.radii[l].size() == n;
        const bool onCurves = l < profile.onCurve.size() && profile.onCurve[l].size() == n;
        steps[l].resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            const vec2 p = P[l][i], q = P[l][(i + 1) % n];
            Step &st = steps[l][i];
            if (la::length(q - p) <= tol) {
                why = "the profile has a step of no length";
                return {};
            }
            const vec2 t = la::normalize(q - p);
            st.out = vec2(t.y, -t.x) * double(orient[l]);
            const int ci = onCurves ? profile.onCurve[l][i] : -1;
            if (ci >= 0 && std::size_t(ci) < exact.size() && exact[std::size_t(ci)]) {
                st.kind = 2;
                st.curve = exact[std::size_t(ci)];
                st.which = ci;
                double tt = 0;
                st.curve->nearest((p + q) * 0.5, &tt);
                const vec2 g = st.curve->tangent(tt);
                st.sgn = la::dot(vec2(-g.y, g.x), st.out) > 0 ? 1 : -1;
            } else if (ci < 0 && known && !std::isnan(profile.centres[l][i].x) && !std::isnan(profile.centres[l][i].y)) {
                st.kind = 1;
                st.c = vec2(profile.centres[l][i].x, profile.centres[l][i].y);
                st.r = sized && profile.radii[l][i] > 0 ? profile.radii[l][i] : 0.5 * (la::length(p - st.c) + la::length(q - st.c));
                st.s = la::dot((p + q) * 0.5 - st.c, st.out) > 0 ? 1 : -1;
                st.r2 = st.r + st.s * D;
                if (st.r2 <= tol) {
                    why = "an arc of the profile would shrink to nothing before the end; a smaller taper or a shorter extrude";
                    return {};
                }
            }
        }
    }
    // A step's offset at the far end, as a function of x: how far x is past it (0 on it), and the way that grows.
    const auto gap = [&](const Step &st, vec2 base, vec2 x, vec2 &grad) {
        if (st.kind == 1) {
            const vec2 w = x - st.c;
            const double len = la::length(w);
            grad = len > 0 ? w / len : vec2(1, 0);
            return len - st.r2;
        }
        if (st.kind == 2) {
            double tt = 0;
            vec2 foot;
            st.curve->nearest(x, &tt, &foot, true);
            const vec2 g = la::normalize(st.curve->tangent(tt));
            const vec2 n = vec2(-g.y, g.x) * double(st.sgn);
            grad = n;
            return la::dot(x - foot, n) - D;
        }
        grad = st.out;
        return la::dot(x - (base + st.out * D), st.out);
    };
    // A step's way out of the material at its point p (its true normal).
    const auto normalAt = [&](const Step &st, vec2 p) {
        if (st.kind == 1) {
            const vec2 w = p - st.c;
            return la::length(w) > 0 ? la::normalize(w) * double(st.s) : st.out;
        }
        if (st.kind == 2) {
            double tt = 0;
            st.curve->nearest(p, &tt);
            const vec2 g = la::normalize(st.curve->tangent(tt));
            return vec2(-g.y, g.x) * double(st.sgn);
        }
        return st.out;
    };
    std::size_t newton = 0, tangent = 0;
    std::vector<std::vector<std::size_t>> rep(L);   // each point's far-end point (its own, or the corner it was taken into)
    for (std::size_t l = 0; l < L; ++l) {
        const std::size_t n = P[l].size();
        Q[l].resize(n);
        for (std::size_t i = 0; i < n; ++i) {
            const vec2 p = P[l][i];
            const Step &a = steps[l][(i + n - 1) % n], &b = steps[l][i];
            const vec2 pa = P[l][(i + n - 1) % n];
            // Along one circle or one curve: straight out from it.
            if (a.kind == 1 && b.kind == 1 && la::length(a.c - b.c) <= tol && std::abs(a.r - b.r) <= tol) {
                const vec2 w = p - a.c;
                Q[l][i] = a.c + la::normalize(w) * (la::length(w) + a.s * D);
                continue;
            }
            if (a.kind == 2 && b.kind == 2 && a.which == b.which) {
                Q[l][i] = p + normalAt(a, p) * D;
                continue;
            }
            const vec2 na = normalAt(a, p), nb = normalAt(b, p);
            if (std::abs(la::cross(na, nb)) < 1e-9 && la::dot(na, nb) > 0) {   // the two sides run on smoothly
                Q[l][i] = p + na * D;
                ++tangent;
                continue;
            }
            // A true corner: where the two leaning sides meet at the far end (Newton from the mitre).
            vec2 x = p + (na + nb) * (D / std::max(1e-6, 1 + la::dot(na, nb)));
            bool met = false;
            for (int it = 0; it < 30 && !met; ++it) {
                vec2 ga, gb;
                const double fa = gap(a, pa, x, ga), fb = gap(b, p, x, gb);
                if (std::abs(fa) <= 1e-12 * size && std::abs(fb) <= 1e-12 * size) {
                    met = true;
                    break;
                }
                const double det = ga.x * gb.y - ga.y * gb.x;
                if (std::abs(det) < 1e-14)
                    break;
                x -= vec2((fa * gb.y - fb * ga.y) / det, (ga.x * fb - gb.x * fa) / det);
            }
            if (!met) {
                why = "two sides of the taper never meet at a corner";
                return {};
            }
            Q[l][i] = x;
            ++newton;
        }
        // A sharp corner on an arc or a sketch curve moves along it as the sides lean, and can pass the curve's first
        // drawn points (a box bitten by a circle, narrowed 5 degrees: the corner moves 4.6 degrees round a circle drawn
        // in 3.75 degree steps). Those points are taken into the corner at the far end (one point there, their sides
        // there a triangle each) rather than turned back on themselves.
        const auto sameRun = [&](const Step &a, const Step &b) {
            return (a.kind == 1 && b.kind == 1 && la::length(a.c - b.c) <= tol && std::abs(a.r - b.r) <= tol)
                || (a.kind == 2 && b.kind == 2 && a.which == b.which);
        };
        const auto turned = [&](std::size_t i) {
            const Step &st = steps[l][i];
            const std::size_t j = (i + 1) % n;
            if (rep[l][i] == rep[l][j])
                return false;
            const vec2 p0 = P[l][i], p1 = P[l][j], q0 = Q[l][i], q1 = Q[l][j];
            return st.kind == 1 ? la::cross(p0 - st.c, p1 - st.c) * la::cross(q0 - st.c, q1 - st.c) <= 0 : la::dot(q1 - q0, p1 - p0) <= 0;
        };
        rep[l].resize(n);
        std::iota(rep[l].begin(), rep[l].end(), std::size_t(0));
        for (bool changed = true; changed;) {
            changed = false;
            for (std::size_t i = 0; i < n; ++i) {
                if (steps[l][i].kind == 0 || !turned(i))
                    continue;
                const std::size_t j = (i + 1) % n, before = (i + n - 1) % n;
                if (sameRun(steps[l][j], steps[l][i]) && rep[l][j] == j) {          // j inside the run: into i's corner
                    rep[l][j] = rep[l][i], Q[l][j] = Q[l][i];
                    changed = true;
                } else if (sameRun(steps[l][before], steps[l][i]) && rep[l][i] == i) {   // i inside: into j's corner
                    rep[l][i] = rep[l][j], Q[l][i] = Q[l][j];
                    changed = true;
                }
            }
        }
        for (std::size_t i = 0; i < n; ++i) {   // no step turned round or shrunk away
            const Step &st = steps[l][i];
            if (rep[l][i] == rep[l][(i + 1) % n])
                continue;
            const vec2 p0 = P[l][i], p1 = P[l][(i + 1) % n], q0 = Q[l][i], q1 = Q[l][(i + 1) % n];
            const bool same = st.kind == 1 ? la::cross(p0 - st.c, p1 - st.c) * la::cross(q0 - st.c, q1 - st.c) > 0
                                           : la::dot(q1 - q0, p1 - p0) > 0;
            if (!same) {
                why = "a side would shrink to nothing before the end; a smaller taper or a shorter extrude";
                return {};
            }
        }
    }
    // The far outline mustn't run into itself: its area as drawn (each loop the material's way round) is the area of
    // what it covers, as the profile's is.
    const auto covered = [&](const std::vector<std::vector<vec2>> &loops, double &signedSum) {
        manifold::Polygons polys;
        signedSum = 0;
        for (std::size_t l = 0; l < L; ++l) {
            manifold::SimplePolygon poly(loops[l].begin(), loops[l].end());
            if (orient[l] < 0)
                std::reverse(poly.begin(), poly.end());
            signedSum += orient[l] * areaOf(loops[l]);
            polys.push_back(std::move(poly));
        }
        return manifold::CrossSection(polys, manifold::CrossSection::FillRule::Positive).Area();
    };
    double expectP = 0, expectQ = 0;
    const double haveP = covered(P, expectP), haveQ = covered(Q, expectQ);
    if (std::abs(haveP - expectP) > 1e-6 * std::max(1.0, std::abs(expectP))) {
        why = "the profile's loops cross each other";
        return {};
    }
    if (expectQ <= 0 || std::abs(haveQ - expectQ) > 1e-6 * std::max(1.0, std::abs(expectQ))) {
        why = "the sides of the taper would run into each other; a smaller taper or a shorter extrude";
        return {};
    }

    // The surfaces, one row each.
    Table table;
    Surface cs, cg;
    cs.kind = cg.kind = Surface::Plane;
    cs.c = vec3(0, 0, zS), cs.d = vec3(0, 0, h > 0 ? -1 : 1);
    cg.c = vec3(0, 0, zG), cg.d = vec3(0, 0, h > 0 ? 1 : -1);
    const std::uint32_t capS = table.add(cs), capG = table.add(cg);
    std::vector<std::vector<std::uint32_t>> rowOfStep(L);
    for (std::size_t l = 0; l < L; ++l)
        for (std::size_t i = 0; i < P[l].size(); ++i) {
            const Step &st = steps[l][i];
            Surface s;
            if (st.kind == 1) {
                const double k = st.s * D / h;   // how fast its radius grows going up z
                s.kind = Surface::Cone;
                s.c = vec3(st.c.x, st.c.y, zS - st.r / k);
                s.d = vec3(0, 0, k > 0 ? 1 : -1);
                s.half = std::atan(std::abs(k));
            } else if (st.kind == 2) {
                s.kind = Surface::Swept;   // the curve's offset (w out to its left) growing straight with z
                s.curve = st.curve;
                s.c = vec3(0, 0, 0), s.d = vec3(0, 0, 1), s.e = vec3(1, 0, 0);
                s.lead = 1;
                s.r = 0;
                s.a = vec2(0, zS);
                s.t = la::normalize(vec2(st.sgn * D, h));
            } else if (!(l < profile.onCurve.size() && profile.onCurve[l].size() == P[l].size() && profile.onCurve[l][i] >= 0)
                       && l < profile.centres.size() && profile.centres[l].size() == P[l].size()) {
                const vec3 along(la::normalize(P[l][(i + 1) % P[l].size()] - P[l][i]), 0);
                vec3 nn = la::normalize(la::cross(along, vec3(st.out * D, h)));
                if (la::dot(nn, vec3(st.out, 0)) < 0)
                    nn = -nn;
                s.kind = Surface::Plane;
                s.c = vec3(P[l][i].x, P[l][i].y, zS);
                s.d = nn;
            }   // else: an outline read off a face, its steps not known: left unknown, never guessed
            rowOfStep[l].push_back(table.add(s));
        }

    // One closed mesh: each loop's points at zSketch, then at zGrown.
    manifold::MeshGL64 gl;
    gl.numProp = 3;
    std::vector<std::size_t> base(L);
    std::size_t total = 0;
    for (std::size_t l = 0; l < L; ++l) {
        base[l] = total;
        total += P[l].size();
    }
    gl.vertProperties.resize(2 * total * 3);
    for (std::size_t l = 0; l < L; ++l)
        for (std::size_t i = 0; i < P[l].size(); ++i) {
            double *v = &gl.vertProperties[(base[l] + i) * 3], *w = &gl.vertProperties[(total + base[l] + i) * 3];
            v[0] = P[l][i].x, v[1] = P[l][i].y, v[2] = zS;
            w[0] = Q[l][i].x, w[1] = Q[l][i].y, w[2] = zG;
        }
    const auto tri = [&](std::uint64_t a, std::uint64_t b, std::uint64_t c, std::uint32_t row) {
        gl.triVerts.insert(gl.triVerts.end(), {a, b, c});
        gl.faceID.push_back(row);
    };
    for (std::size_t l = 0; l < L; ++l) {
        const std::size_t n = P[l].size();
        const bool flip = (orient[l] < 0) != (h < 0);
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint64_t a = base[l] + i, b = base[l] + (i + 1) % n, A = total + base[l] + rep[l][i],
                                B = total + base[l] + rep[l][(i + 1) % n];
            const std::uint32_t row = rowOfStep[l][i];
            if (!flip) {
                tri(a, b, B, row);
                if (A != B)
                    tri(a, B, A, row);
            } else {
                tri(a, B, b, row);
                if (A != B)
                    tri(a, A, B, row);
            }
        }
    }
    for (int end = 0; end < 2; ++end) {   // the two ends, each laid out on its own points
        const auto &pts = end ? Q : P;
        manifold::PolygonsIdx polys;
        for (std::size_t l = 0; l < L; ++l) {
            manifold::SimplePolygonIdx poly;
            for (std::size_t i = 0; i < pts[l].size(); ++i)
                if (!end || rep[l][i] == i)   // the far end: each corner once
                    poly.push_back({pts[l][i], int(base[l] + i)});
            if (orient[l] < 0)
                std::reverse(poly.begin(), poly.end());
            polys.push_back(std::move(poly));
        }
        const std::vector<manifold::ivec3> tris = manifold::TriangulateIdx(polys);
        const bool down = end ? h < 0 : h > 0;   // the end facing -z is wound the other way round
        const std::uint64_t off = end ? total : 0;
        for (const manifold::ivec3 &t : tris) {
            if (down)
                tri(off + std::uint64_t(t.x), off + std::uint64_t(t.z), off + std::uint64_t(t.y), end ? capG : capS);
            else
                tri(off + std::uint64_t(t.x), off + std::uint64_t(t.y), off + std::uint64_t(t.z), end ? capG : capS);
        }
    }
    const manifold::Manifold made(gl);
    if (made.Status() != manifold::Manifold::Error::NoError || made.IsEmpty()) {
        std::fprintf(stderr, "truecurve: Taper: the mesh isn't a closed solid (Manifold status %d)\n", int(made.Status()));
        why = "the taper couldn't be made into a solid";
        return {};
    }
    const manifold::MeshGL64 back = made.GetMeshGL64();
    if (back.faceID.size() != back.NumTri()) {
        std::fprintf(stderr, "truecurve: Taper: its sides' marks were lost (%zu for %zu triangles)\n", back.faceID.size(), std::size_t(back.NumTri()));
        return made;
    }
    std::vector<std::uint32_t> rowOf(back.faceID.begin(), back.faceID.end());
    if (checking())
        std::fprintf(stderr, "truecurve: Taper: %zu loops, grow %.6g over %.6g: %zu corners met, %zu smooth, %zu surfaces\n", L, D, h, newton,
                     tangent, table.rows.size());
    // A shape read from a mesh has no first-made number yet (the marks hang on it): one given, same triangles, same order.
    return tagged(made.AsOriginal(), std::move(table), rowOf, "Taper");
}

manifold::Manifold tagRevolve(const manifold::Manifold &turned, const std::vector<std::vector<vec2>> &rz,
                              const std::vector<std::vector<vec2>> &centres, double span,
                              const std::vector<std::vector<double>> &radii, const std::vector<std::shared_ptr<const Curve2>> &curves,
                              const std::vector<std::vector<int>> &onCurve) {
    const double size = std::max(sizeOf(turned), 1e-9);
    const double tol = std::max(1e-7, size * 1e-8);
    const bool whole = span >= 360 - 1e-9;
    Table table;
    Steps steps(tol);
    for (std::size_t l = 0; l < rz.size(); ++l) {
        const auto &loop = rz[l];
        const std::size_t n = loop.size();
        const bool known = l < centres.size() && centres[l].size() == n;
        const bool sized = known && l < radii.size() && radii[l].size() == n;
        for (std::size_t i = 0; i < n; ++i) {
            const vec2 p = loop[i], q = loop[(i + 1) % n];
            Surface s;
            // On a sketch curve (an ellipse's or a spline's, already in (out, along); 2026-12-02): turned, a Revolution.
            const int ci = l < onCurve.size() && i < onCurve[l].size() ? onCurve[l][i] : -1;
            if (ci >= 0) {
                if (std::size_t(ci) < curves.size() && curves[std::size_t(ci)]) {
                    s.kind = Surface::Revolution;
                    s.c = vec3(0, 0, 0);
                    s.d = vec3(0, 0, 1);
                    s.curve = curves[std::size_t(ci)];
                }
            } else {
                // No arc centres given (a profile of lines alone, Document::fitPlain's): its lines named all the same
                // (hammer test 2026-12-07: they were all left unknown, and every face cut from them after it).
                const vec2 cen = known ? centres[l][i] : vec2(std::nan(""), std::nan(""));
                if (!std::isnan(cen.x) && !std::isnan(cen.y)) {
                    const double rad = sized && radii[l][i] > 0 ? radii[l][i] : 0.5 * (la::length(p - cen) + la::length(q - cen));
                    if (std::abs(cen.x) <= tol) {
                        s.kind = Surface::Sphere;
                        s.c = vec3(0, 0, cen.y);
                        s.r = rad;
                    } else if (cen.x > 0) {
                        s.kind = Surface::Torus;
                        s.c = vec3(0, 0, cen.y);
                        s.d = vec3(0, 0, 1);
                        s.R = cen.x;
                        s.r = rad;
                    }   // a centre across the axis: left unknown (no such tube in one piece)
                } else if (std::abs(p.x - q.x) <= tol) {
                    if (p.x > tol) {
                        s.kind = Surface::Cylinder;
                        s.c = vec3(0, 0, 0);
                        s.d = vec3(0, 0, 1);
                        s.r = 0.5 * (p.x + q.x);
                    }
                } else if (std::abs(p.y - q.y) <= tol) {
                    s.kind = Surface::Plane;
                    s.c = vec3(0, 0, p.y);
                    s.d = vec3(0, 0, 1);
                } else {
                    // A cone: its tip where the line meets the axis, widening away from it.
                    const double tipZ = p.y - p.x * (q.y - p.y) / (q.x - p.x);
                    const vec2 far = p.x > q.x ? p : q;
                    s.kind = Surface::Cone;
                    s.c = vec3(0, 0, tipZ);
                    s.d = vec3(0, 0, far.y > tipZ ? 1 : -1);
                    s.half = std::atan2(std::abs(q.x - p.x), std::abs(q.y - p.y));
                }
            }
            steps.add(p, q, table.add(s));
        }
    }
    const double a1 = span * M_PI / 180;
    Surface start, end;
    start.kind = end.kind = Surface::Plane;
    start.c = end.c = vec3(0, 0, 0);
    start.d = vec3(0, 1, 0);
    end.d = vec3(-std::sin(a1), std::cos(a1), 0);

    const manifold::MeshGL64 gl = turned.GetMeshGL64();
    std::vector<std::uint32_t> rowOf(gl.NumTri());
    std::uint32_t unknownRow = std::numeric_limits<std::uint32_t>::max(), startRow = unknownRow, endRow = unknownRow;
    std::size_t lost = 0;
    for (std::size_t k = 0; k < rowOf.size(); ++k) {
        vec3 p[3];
        vec2 at[3];
        for (int j = 0; j < 3; ++j) {
            const std::uint64_t v = gl.triVerts[3 * k + std::size_t(j)];
            p[j] = vec3(gl.vertProperties[v * gl.numProp], gl.vertProperties[v * gl.numProp + 1], gl.vertProperties[v * gl.numProp + 2]);
            at[j] = vec2(std::hypot(p[j].x, p[j].y), p[j].z);
        }
        // Distinct places in the profile: two on a side (the same step at two angles), three on an end cap.
        vec2 places[3] = {at[0], at[0], at[0]};
        int distinct = 1;
        for (int j = 1; j < 3; ++j) {
            bool seen = false;
            for (int i = 0; i < distinct; ++i)
                seen = seen || la::length(at[j] - places[i]) <= tol;
            if (!seen)
                places[distinct++] = at[j];
        }
        const vec2 a = places[0], b = places[1];
        if (distinct == 2) {
            if (const long s = steps.find(a, b); s >= 0) {
                rowOf[k] = steps.row[std::size_t(s)];
                continue;
            }
        } else if (!whole) {
            const vec3 n = la::cross(p[1] - p[0], p[2] - p[0]);
            if (la::length(n) > 0) {
                const vec3 nn = la::normalize(n);
                if (std::abs(std::abs(la::dot(nn, start.d)) - 1) < 1e-6 && start.off(p[0]) <= tol && start.off(p[1]) <= tol && start.off(p[2]) <= tol) {
                    if (startRow == std::numeric_limits<std::uint32_t>::max())
                        startRow = table.add(start);
                    rowOf[k] = startRow;
                    continue;
                }
                if (std::abs(std::abs(la::dot(nn, end.d)) - 1) < 1e-6 && end.off(p[0]) <= tol && end.off(p[1]) <= tol && end.off(p[2]) <= tol) {
                    if (endRow == std::numeric_limits<std::uint32_t>::max())
                        endRow = table.add(end);
                    rowOf[k] = endRow;
                    continue;
                }
            }
        }
        ++lost;
        if (unknownRow == std::numeric_limits<std::uint32_t>::max())
            unknownRow = table.add(Surface{});
        rowOf[k] = unknownRow;
    }
    if (lost)
        std::fprintf(stderr, "truecurve: Revolve: %zu triangle(s) matched no profile step or end, marked unknown\n", lost);
    return tagged(turned, std::move(table), rowOf, "Revolve");
}

bool hasTable(std::uint32_t shape) {
    const std::shared_lock<std::shared_mutex> hold(g_lock);
    return g_tables.count(shape) != 0;
}

bool hasBlend(std::uint32_t shape) {
    const std::shared_lock<std::shared_mutex> hold(g_lock);
    const auto found = g_tables.find(shape);
    if (found == g_tables.end())
        return false;
    for (const Surface &s : found->second)
        if (s.kind == Surface::Blend && s.blend)
            return true;
    return false;
}

void keepTable(std::uint32_t shape, std::vector<Surface> rows) {
    const std::unique_lock<std::shared_mutex> hold(g_lock);
    g_tables[shape] = std::move(rows);
}

namespace {
// TCMARKS3 (2026-12-02, the Extrusion and Revolution kinds): each row followed by its curve's length (4 bytes) and the
// curve (Curve2::bytes; length 0: none); written only when some row has a curve, else TCMARKS2 as before.
// TCMARKS2 (2026-12-01, the Helix kind): each row also holds e, lead, a, t. TCMARKS1 (files before) is still read.
// TCMARKS4 (2026-12-10, the Blend kind): TCMARKS3's rows, each then followed by its Blend patch's length (4 bytes)
// and the patch (blend::Patch::bytes; length 0: none); written only when some row is a Blend, else as before.
// TCMARKS5 (2026-12-11, the Spline kind): TCMARKS4's rows, each then followed by its spline's length (4 bytes) and the
// surface (spline::Patch::bytes; length 0: none); written only when some row is a Spline, else as before.
constexpr char kMarks5[8] = {'T', 'C', 'M', 'A', 'R', 'K', 'S', '5'};
constexpr char kMarks4[8] = {'T', 'C', 'M', 'A', 'R', 'K', 'S', '4'};
constexpr char kMarks3[8] = {'T', 'C', 'M', 'A', 'R', 'K', 'S', '3'};
constexpr char kMarks[8] = {'T', 'C', 'M', 'A', 'R', 'K', 'S', '2'};
constexpr char kMarks1[8] = {'T', 'C', 'M', 'A', 'R', 'K', 'S', '1'};
constexpr std::size_t kRowBytes = 1 + 17 * sizeof(double);   // kind, c, d, r, R, half, e, lead, a, t
constexpr std::size_t kRowBytes1 = 1 + 9 * sizeof(double);   // kind, c, d, r, R, half
template <class T> void put(std::string &out, const T &v) { out.append(reinterpret_cast<const char *>(&v), sizeof v); }
template <class T> T take(const char *at) { T v; std::memcpy(&v, at, sizeof v); return v; }
} // namespace

std::string writeMarks(const manifold::Manifold &body) {
    const std::vector<Surface> each = surfacesOf(body);
    std::vector<std::string> rows;
    std::unordered_map<std::string, std::uint32_t> rowOf;
    std::vector<std::uint32_t> index(each.size(), UINT32_MAX);
    bool withCurves = false, withBlends = false, withSplines = false;
    for (const Surface &s : each) {
        withCurves = withCurves || (s.kind != Surface::Unknown && s.curve);
        withBlends = withBlends || (s.kind == Surface::Blend && s.blend);
        withSplines = withSplines || (s.kind == Surface::Spline && s.spline);
    }
    withBlends = withBlends || withSplines;  // TCMARKS5 holds TCMARKS4's patch lengths too
    withCurves = withCurves || withBlends;   // TCMARKS4 holds TCMARKS3's curve lengths too
    for (std::size_t k = 0; k < each.size(); ++k) {
        const Surface &s = each[k];
        if (s.kind == Surface::Unknown || ((s.kind == Surface::Extrusion || s.kind == Surface::Revolution || s.kind == Surface::Swept) && !s.curve)
            || (s.kind == Surface::Blend && !s.blend) || (s.kind == Surface::Spline && !s.spline))
            continue;
        std::string row(1, char(s.kind));
        for (const double x : {s.c.x, s.c.y, s.c.z, s.d.x, s.d.y, s.d.z, s.r, s.R, s.half, s.e.x, s.e.y, s.e.z, s.lead, s.a.x, s.a.y,
                               s.t.x, s.t.y})
            put(row, x);
        if (withCurves) {
            const std::string curveBytes = s.curve ? s.curve->bytes() : std::string();
            put(row, std::uint32_t(curveBytes.size()));
            row += curveBytes;
        }
        if (withBlends) {
            const std::string patchBytes = s.blend ? s.blend->bytes() : std::string();
            put(row, std::uint32_t(patchBytes.size()));
            row += patchBytes;
        }
        if (withSplines) {
            const std::string splineBytes = s.spline ? s.spline->bytes() : std::string();
            put(row, std::uint32_t(splineBytes.size()));
            row += splineBytes;
        }
        const auto [it, added] = rowOf.emplace(row, std::uint32_t(rows.size()));
        if (added)
            rows.push_back(row);
        index[k] = it->second;
    }
    if (rows.empty())
        return {};
    std::string out(withSplines ? kMarks5 : withBlends ? kMarks4 : withCurves ? kMarks3 : kMarks, 8);
    put(out, std::uint64_t(rows.size()));
    for (const std::string &r : rows)
        out += r;
    out.append(reinterpret_cast<const char *>(index.data()), index.size() * sizeof(std::uint32_t));
    return out;
}

bool readMarks(std::string_view bytes, std::size_t triangles, std::vector<Surface> &each, std::vector<std::uint32_t> &row,
               std::size_t &used) {
    if (bytes.size() < 16)
        return false;
    const bool five = bytes.compare(0, 8, std::string_view(kMarks5, 8)) == 0;
    const bool four = five || bytes.compare(0, 8, std::string_view(kMarks4, 8)) == 0;
    const bool three = four || bytes.compare(0, 8, std::string_view(kMarks3, 8)) == 0;
    const bool two = three || bytes.compare(0, 8, std::string_view(kMarks, 8)) == 0;
    if (!two && bytes.compare(0, 8, std::string_view(kMarks1, 8)) != 0)
        return false;
    const std::size_t rowBytes = two ? kRowBytes : kRowBytes1;
    const std::uint64_t n = take<std::uint64_t>(bytes.data() + 8);
    if (n > triangles || bytes.size() < 16 + n * rowBytes + triangles * sizeof(std::uint32_t))
        return false;
    std::vector<Surface> rows(n);
    std::size_t next = 16;   // where the next row starts (TCMARKS3's rows are of different lengths)
    for (std::uint64_t i = 0; i < n; ++i) {
        const char *at = bytes.data() + next;
        if (next + rowBytes > bytes.size())
            return false;
        next += rowBytes;
        const unsigned char kindByte = (unsigned char)at[0];
        if (kindByte >= (three ? Surface::Unknown : two ? Surface::Extrusion : Surface::Helix) && !(four && kindByte == Surface::Blend)
            && !(five && kindByte == Surface::Spline))
            return false;
        if (three) {
            if (next + 4 > bytes.size())
                return false;
            const std::uint32_t len = take<std::uint32_t>(bytes.data() + next);
            next += 4;
            if (len > bytes.size() - next)
                return false;
            if (len) {
                std::size_t used = 0;
                rows[i].curve = Curve2::fromBytes(bytes.substr(next, len), used);
                if (!rows[i].curve || used != len)
                    return false;
            }
            next += len;
        }
        if (four) {
            if (next + 4 > bytes.size())
                return false;
            const std::uint32_t len = take<std::uint32_t>(bytes.data() + next);
            next += 4;
            if (len > bytes.size() - next)
                return false;
            if (len) {
                omamake::blend::Patch patch;
                if (!omamake::blend::Patch::fromBytes(std::string(bytes.substr(next, len)), patch))
                    return false;
                rows[i].blend = std::make_shared<const omamake::blend::Patch>(std::move(patch));
            }
            next += len;
        }
        if (five) {
            if (next + 4 > bytes.size())
                return false;
            const std::uint32_t len = take<std::uint32_t>(bytes.data() + next);
            next += 4;
            if (len > bytes.size() - next)
                return false;
            if (len) {
                omamake::spline::Patch patch;
                if (!omamake::spline::Patch::fromBytes(std::string(bytes.substr(next, len)), patch))
                    return false;
                rows[i].spline = std::make_shared<const omamake::spline::Patch>(std::move(patch));
            }
            next += len;
        }
        if (kindByte == Surface::Blend && !rows[i].blend)
            return false;
        if (kindByte == Surface::Spline && !rows[i].spline)
            return false;
        if ((kindByte == Surface::Extrusion || kindByte == Surface::Revolution || kindByte == Surface::Swept) && !rows[i].curve)
            return false;
        Surface &s = rows[i];
        s.kind = Surface::Kind((unsigned char)at[0]);
        double x[17];
        std::memcpy(x, at + 1, (rowBytes - 1));
        s.c = vec3(x[0], x[1], x[2]);
        s.d = vec3(x[3], x[4], x[5]);
        s.r = x[6], s.R = x[7], s.half = x[8];
        if (two) {
            s.e = vec3(x[9], x[10], x[11]);
            s.lead = x[12];
            s.a = vec2(x[13], x[14]);
            s.t = vec2(x[15], x[16]);
        }
    }
    if (bytes.size() < next + triangles * sizeof(std::uint32_t))
        return false;
    each.assign(triangles, Surface{});
    row.assign(triangles, UINT32_MAX);
    const char *at = bytes.data() + next;
    for (std::size_t k = 0; k < triangles; ++k) {
        const std::uint32_t r = take<std::uint32_t>(at + k * sizeof(std::uint32_t));
        if (r == UINT32_MAX)
            continue;
        if (r >= n)
            return false;
        each[k] = rows[r];
        row[k] = r;
    }
    used = next + triangles * sizeof(std::uint32_t);
    return true;
}

std::vector<Surface> surfacesOf(const manifold::Manifold &body) {
    const manifold::MeshGL64 gl = body.GetMeshGL64();
    const std::size_t nt = gl.NumTri();
    std::vector<Surface> out(nt);
    if (gl.faceID.size() != nt)
        return out;
    const std::shared_lock<std::shared_mutex> hold(g_lock);
    for (std::size_t r = 0; r < gl.runOriginalID.size(); ++r) {
        const auto found = g_tables.find(gl.runOriginalID[r]);
        if (found == g_tables.end())
            continue;
        mat3x4 move = la::identity;
        if (gl.runTransform.size() >= 12 * (r + 1)) {
            const double *x = gl.runTransform.data() + 12 * r;
            move = mat3x4(vec3(x[0], x[1], x[2]), vec3(x[3], x[4], x[5]), vec3(x[6], x[7], x[8]), vec3(x[9], x[10], x[11]));
        }
        std::vector<Surface> placed(found->second.size());
        std::vector<bool> done(found->second.size(), false);
        const std::size_t from = gl.runIndex[r] / 3, to = std::min<std::size_t>(gl.runIndex[r + 1] / 3, nt);
        for (std::size_t k = from; k < to; ++k) {
            const std::uint64_t f = gl.faceID[k];
            if (f >= found->second.size())
                continue;
            if (!done[f])
                placed[f] = found->second[f].moved(move), done[f] = true;
            out[k] = placed[f];
        }
    }
    return out;
}

ExactSurface exact(const Surface &s) {
    ExactSurface out;
    // A screw surface is Other to the rest of the app, as the Heavy engine's thread faces (splines) are.
    // So are a sketch curve's swept, turned or rounded surfaces (the Heavy engine's: extrusions, revolutions, splines).
    static const ExactSurface::Kind kinds[] = {ExactSurface::Plane, ExactSurface::Cylinder, ExactSurface::Cone, ExactSurface::Sphere,
                                               ExactSurface::Torus, ExactSurface::Other,    ExactSurface::Other, ExactSurface::Other,
                                               ExactSurface::Other, ExactSurface::Other};
    static_assert(sizeof kinds / sizeof kinds[0] == Surface::Unknown + 1, "one for each kind");
    out.kind = s.kind == Surface::Blend ? ExactSurface::Other : kinds[s.kind];   // Blend: a spline, as Heavy's
    if (s.kind == Surface::Helix && s.lead != 0 && la::length(s.t) > 0) {
        // Its own screw surface (2026-12-28), for the STEP writer: axis, angle 0, lead and hand, the section's line.
        out.kind = ExactSurface::Helical;
        for (int k = 0; k < 3; ++k)
            out.c[k] = s.c[k], out.d[k] = s.d[k], out.e[k] = s.e[k];
        out.lead = std::abs(s.lead);
        out.hand = s.lead > 0 ? 1 : -1;
        out.prof = {{s.a.x, s.a.y}, {s.a.x + s.t.x, s.a.y + s.t.y}};
        return out;
    }
    if (s.kind == Surface::Spline) {
        // As the Heavy engine names its own spline faces: Spline, with points on it and their normals.
        out.kind = s.spline ? ExactSurface::Spline : ExactSurface::Other;
        if (s.spline) {
            const omamake::spline::Patch &p = *s.spline;
            out.nurbs = p.bytes();
            constexpr int kSide = 20;
            for (int i = 0; i <= kSide; ++i)
                for (int j = 0; j <= kSide; ++j) {
                    const double u = p.u0 + (p.u1 - p.u0) * i / kSide, v = p.v0 + (p.v1 - p.v0) * j / kSide;
                    const omamake::spline::P3 q = p.point(u, v), n = p.normal(u, v);
                    out.pts.push_back({q[0], q[1], q[2], n[0], n[1], n[2]});
                }
        }
        return out;
    }
    for (int k = 0; k < 3; ++k)
        out.c[k] = s.c[k], out.d[k] = s.d[k];
    out.r = s.r, out.R = s.R, out.half = s.half;
    return out;
}

Surface fromExact(const ExactSurface &x) {
    Surface s;
    static const Surface::Kind kinds[] = {Surface::Plane, Surface::Cylinder, Surface::Cone, Surface::Sphere, Surface::Torus, Surface::Unknown};
    s.kind = x.kind >= 0 && x.kind <= ExactSurface::Other ? kinds[x.kind] : Surface::Unknown;
    s.c = vec3(x.c[0], x.c[1], x.c[2]);
    s.d = vec3(x.d[0], x.d[1], x.d[2]);
    if (la::length(s.d) > 0)
        s.d = la::normalize(s.d);
    s.r = x.r, s.R = x.R, s.half = x.half;
    // A screw face with a straight section (Fit's thread flanks, 2026-12-06, the Heavy engine's screwAbout): a Helix,
    // as Lite's own Thread tool marks one. Its angle 0 where recognizeSurface measures from (its square_ of d); the
    // section's heights wrapped into one lead put back together at their widest gap first.
    if (x.kind == ExactSurface::Helical && x.lead > 0 && x.prof.size() >= 3 && la::length(s.d) > 0) {
        const vec3 t0 = std::abs(s.d.x) < 0.6 ? vec3(1, 0, 0) : vec3(0, 1, 0);
        const vec3 e = la::normalize(la::cross(s.d, t0));
        std::vector<double> zs;
        for (const auto &q : x.prof)
            zs.push_back(q[1]);
        std::sort(zs.begin(), zs.end());
        double gap = zs.front() + x.lead - zs.back(), cutAt = zs.front();
        for (std::size_t i = 1; i < zs.size(); ++i)
            if (zs[i] - zs[i - 1] > gap)
                gap = zs[i] - zs[i - 1], cutAt = zs[i];
        std::vector<vec2> q;
        vec2 mean(0, 0);
        for (const auto &p : x.prof) {
            const double z = p[1] < cutAt ? p[1] + x.lead : p[1];
            q.push_back(vec2(p[0], z));
            mean += q.back();
        }
        mean /= double(q.size());
        double sxx = 0, sxy = 0, syy = 0;
        for (const vec2 &p : q) {
            const vec2 d = p - mean;
            sxx += d.x * d.x, sxy += d.x * d.y, syy += d.y * d.y;
        }
        const double angle = 0.5 * std::atan2(2 * sxy, sxx - syy);
        const vec2 dir(std::cos(angle), std::sin(angle));
        double worst = 0, reach = 0;
        for (const vec2 &p : q) {
            const vec2 d = p - mean;
            worst = std::max(worst, std::abs(d.x * dir.y - d.y * dir.x));
            reach = std::max(reach, p.x);
        }
        if (worst <= 1e-6 * std::max(1.0, reach)) {
            s.kind = Surface::Helix;
            s.e = e;
            s.lead = x.hand * x.lead;
            s.a = mean;
            s.t = dir;
        } else {   // never silent (hammer test 2026-12-07)
            std::fprintf(stderr, "lite: a screw face (lead %.5f, %zu section points, %.4f-%.4f out) left unmarked: its section bends %.3g mm "
                                 "from a straight line (allowed %.3g)\n",
                         x.lead, q.size(), std::min_element(q.begin(), q.end(), [](vec2 a, vec2 b) { return a.x < b.x; })->x, reach, worst,
                         1e-6 * std::max(1.0, reach));
        }
    }
    return s;
}

namespace {
void put(double *to, vec3 v) { to[0] = v.x, to[1] = v.y, to[2] = v.z; }
bool rotational(const Surface &s) { return s.kind == Surface::Cylinder || s.kind == Surface::Cone || s.kind == Surface::Torus; }
vec3 meanOf(const std::vector<vec3> &pts) {
    vec3 m(0, 0, 0);
    for (const vec3 &p : pts)
        m += p;
    return pts.empty() ? m : m / double(pts.size());
}
ExactCurve circle(vec3 centre, vec3 axis, double r, const std::vector<vec3> &pts) {
    ExactCurve e;
    if (!(r > 0) || pts.size() < 2)
        return e;
    e.kind = ExactCurve::Circle;
    put(e.c, centre), put(e.d, axis);
    e.r = r;
    const auto onIt = [&](vec3 p) {
        const vec3 v = p - centre, flat = v - axis * la::dot(v, axis);
        return la::length(flat) > 0 ? centre + la::normalize(flat) * r : p;
    };
    put(e.a, onIt(pts.front())), put(e.b, onIt(pts.back()));
    e.closed = la::length(pts.front() - pts.back()) == 0;
    return e;
}
ExactCurve line(vec3 point, vec3 dir, const std::vector<vec3> &pts) {
    ExactCurve e;
    if (pts.size() < 2)
        return e;
    e.kind = ExactCurve::Line;
    put(e.c, point), put(e.d, dir);
    put(e.a, point + dir * la::dot(pts.front() - point, dir));
    put(e.b, point + dir * la::dot(pts.back() - point, dir));
    return e;
}
// Of two choices, the one nearer the points' middle.
template <class F> double nearer(double x, double y, F &&distance) { return distance(x) <= distance(y) ? x : y; }
} // namespace

ExactCurve curveBetween(const Surface &s1, const Surface &s2, const std::vector<vec3> &pts) {
    ExactCurve none;
    // A screw surface meets anything in a curve that is neither a line nor a circle (a helix, or worse): Other.
    // So does a sketch curve's swept, turned or rounded surface (2026-12-02), as a rule.
    const auto notCurve = [](const Surface &s) {
        return s.kind == Surface::Unknown || s.kind == Surface::Helix || s.kind == Surface::Extrusion || s.kind == Surface::Revolution
            || s.kind == Surface::Swept || s.kind == Surface::Spline;
    };
    if (pts.size() >= 2 && (s1.kind == Surface::Blend || s2.kind == Surface::Blend)) {
        // A Blend corner meets the faces beside it along its straight edges (Heavy's are those lines); anything
        // else on it is Other.
        const vec3 a = pts.front(), b = pts.back();
        const double l = la::length(b - a);
        if (l <= 0 || (s1.kind != Surface::Plane && s2.kind != Surface::Plane))
            return none;
        const vec3 dir = (b - a) / l;
        for (const vec3 &q : pts)
            if (la::length((q - a) - dir * la::dot(q - a, dir)) > 1e-6 * std::max(1.0, l))
                return none;
        return line(a, dir, pts);
    }
    if (pts.size() < 2 || notCurve(s1) || notCurve(s2))
        return none;
    const Surface &p = s1.kind == Surface::Plane ? s1 : s2, &q = s1.kind == Surface::Plane ? s2 : s1;
    const vec3 mid = meanOf(pts);
    const double square = 1 - 1e-9;
    if (p.kind == Surface::Plane && q.kind == Surface::Plane) {
        const vec3 n1 = la::normalize(p.d), n2 = la::normalize(q.d), u = la::cross(n1, n2);
        const double s = la::length(u);
        if (s < 1e-9)
            return none;
        // 1 - k^2 as |n1 x n2|^2 (2026-12-04): for planes a hair apart in angle (a fine mesh's facets, 1e-9 to 1e-8)
        // 1 - k * k cancels to 0 and the line came out NaN; the cross product keeps its digits.
        const double k = la::dot(n1, n2), h1 = la::dot(n1, p.c), h2 = la::dot(n2, q.c);
        const vec3 base = (n1 * (h1 - h2 * k) + n2 * (h2 - h1 * k)) / (s * s), dir = u / s;
        const vec3 on = base + dir * la::dot(mid - base, dir);
        if (!std::isfinite(on.x + on.y + on.z))
            return none;
        return line(on, dir, pts);
    }
    if (p.kind == Surface::Plane && q.kind == Surface::Sphere) {
        const vec3 n = la::normalize(p.d);
        const double dist = la::dot(q.c - p.c, n), r2 = q.r * q.r - dist * dist;
        return r2 > 0 ? circle(q.c - n * dist, n, std::sqrt(r2), pts) : none;
    }
    if (p.kind == Surface::Plane && rotational(q)) {
        const vec3 n = la::normalize(p.d), d = la::normalize(q.d);
        const double along = la::dot(n, d);
        if (std::abs(along) >= square) {
            // The plane square to the axis: a circle round the axis where the plane cuts it.
            const double h = la::dot(p.c - q.c, n) / along;
            const vec3 centre = q.c + d * h;
            double r = 0;
            if (q.kind == Surface::Cylinder)
                r = q.r;
            else if (q.kind == Surface::Cone)
                r = h > 0 ? h * std::tan(q.half) : 0;
            else if (q.r * q.r - h * h > -1e-9 * q.r * q.r) {   // torus: the inner or outer circle, whichever the line
                // runs round; touching (a round meeting a flat it was made tangent to, 2026-12-01): the one circle at R
                const double w = std::sqrt(std::max(0.0, q.r * q.r - h * h)), rho = la::length((mid - centre) - d * la::dot(mid - centre, d));
                r = nearer(q.R - w, q.R + w, [&](double x) { return std::abs(x - rho); });
            }
            return circle(centre, d, r, pts);
        }
        if (q.kind == Surface::Cylinder && std::abs(along) < 1e-9) {
            // A plane along the axis: a straight line down the cylinder, one of two.
            // Touching it (a slot's flat side running into its round end): the one line, half = 0.
            const double off = la::dot(p.c - q.c, n);
            if (std::abs(off) > q.r * (1 + 1e-9) + 1e-12)
                return none;
            const vec3 w = la::normalize(la::cross(d, n)), at = q.c + n * off;
            const double half = std::sqrt(std::max(0.0, q.r * q.r - off * off));
            const double s = nearer(half, -half, [&](double x) { return std::abs(la::dot(mid - at, w) - x); });
            return line(at + w * s + d * la::dot(mid - at, d), d, pts);
        }
        // A plane through the axis (2026-11-27): a torus's tube circle (r, its middle R out from the axis, on the side
        // the points are on); a cone's straight side line through its tip (the one the points run along).
        if (std::abs(along) < 1e-9 && std::abs(la::dot(p.c - q.c, n)) <= 1e-9 * std::max(1.0, q.R + q.r)) {
            const vec3 v = mid - q.c, out = v - d * la::dot(v, d);
            if (la::length(out) < 1e-12)
                return none;
            const vec3 e = la::normalize(out);
            if (q.kind == Surface::Torus)
                return circle(q.c + e * q.R, n, q.r, pts);
            if (q.kind == Surface::Cone)
                return line(q.c, la::normalize(d * std::cos(q.half) + e * std::sin(q.half)), pts);
        }
        return none;
    }
    // Two cylinders side by side (axes parallel): straight lines where their circles cross, the one nearer the points.
    if (s1.kind == Surface::Cylinder && s2.kind == Surface::Cylinder) {
        const vec3 d = la::normalize(s1.d);
        if (std::abs(la::dot(la::normalize(s2.d), d)) < square)
            return none;
        const vec3 v = s2.c - s1.c, across = v - d * la::dot(v, d);
        const double gap = la::length(across);
        if (gap < 1e-12 || gap > s1.r + s2.r || gap < std::abs(s1.r - s2.r))
            return none;
        const vec3 u = across / gap, w = la::cross(d, u);
        const double x = (gap * gap + s1.r * s1.r - s2.r * s2.r) / (2 * gap), y = std::sqrt(std::max(0.0, s1.r * s1.r - x * x));
        const vec3 at = s1.c + u * x;
        const double side = nearer(y, -y, [&](double t) { return std::abs(la::dot(mid - at, w) - t); });
        const vec3 foot = at + w * side;
        return line(foot + d * la::dot(mid - foot, d), d, pts);
    }
    // Two round surfaces about one axis, one of them a cylinder: the circle at the cylinder's radius.
    const Surface &cyl = s1.kind == Surface::Cylinder ? s1 : s2, &other = s1.kind == Surface::Cylinder ? s2 : s1;
    if (cyl.kind != Surface::Cylinder || other.kind == Surface::Plane || other.kind == Surface::Cylinder)
        return none;
    const vec3 d = la::normalize(cyl.d);
    const auto onAxis = [&](vec3 x) { const vec3 v = x - cyl.c; return la::length(v - d * la::dot(v, d)) <= 1e-9 * std::max(1.0, cyl.r); };
    if (!onAxis(other.c) || (other.kind != Surface::Sphere && std::abs(la::dot(la::normalize(other.d), d)) < square))
        return none;
    const auto atHeight = [&](vec3 from, vec3 way, double a, double b) {   // the circle at from + way*a or *b, nearer mid
        const double h = nearer(a, b, [&](double x) { return std::abs(la::dot(mid - from, way) - x); });
        return circle(from + way * h, d, cyl.r, pts);
    };
    if (other.kind == Surface::Cone) {
        const double t = std::tan(other.half);
        return t > 0 ? circle(other.c + la::normalize(other.d) * (cyl.r / t), d, cyl.r, pts) : none;
    }
    // Touching (2026-12-01: a rim's round meets the side it was made tangent to): the one circle, within rounding.
    if (other.kind == Surface::Sphere) {
        const double w2 = other.r * other.r - cyl.r * cyl.r;
        return w2 > -1e-9 * other.r * other.r ? atHeight(other.c, d, std::sqrt(std::max(0.0, w2)), -std::sqrt(std::max(0.0, w2))) : none;
    }
    const double w2 = other.r * other.r - (cyl.r - other.R) * (cyl.r - other.R);   // torus
    return w2 > -1e-9 * other.r * other.r ? atHeight(other.c, d, std::sqrt(std::max(0.0, w2)), -std::sqrt(std::max(0.0, w2))) : none;
}

bool meetOn(const ExactCurve &e, const Surface &s, vec3 near, double window, vec3 &at) {
    if (e.kind == ExactCurve::Other || s.kind == Surface::Unknown || !(window > 0))
        return false;
    const vec3 c(e.c[0], e.c[1], e.c[2]), d = la::normalize(vec3(e.d[0], e.d[1], e.d[2]));
    std::function<vec3(double)> point;
    double t0 = 0, w = window;
    if (e.kind == ExactCurve::Line) {
        t0 = la::dot(near - c, d);
        point = [=](double t) { return c + d * t; };
    } else {
        const vec3 v = near - c, flat = v - d * la::dot(v, d);
        if (!(la::length(flat) > 0) || !(e.r > 0))
            return false;
        const vec3 u = la::normalize(flat), u2 = la::cross(d, u);
        const double r = e.r;
        point = [=](double t) { return c + (u * std::cos(t) + u2 * std::sin(t)) * r; };
        w = std::min(window / r, M_PI / 2);
    }
    // Exactly where it can be solved outright (2026-11-27): a search by distance finds a touching point (a slot's
    // flat side meeting its round end, where the two only touch) to about 1e-8 of the size only.
    {
        std::vector<double> roots;   // along the line (t) or round the circle (angle), as `point` takes them
        const auto quadratic = [&](double qa, double qb, double qc) {
            if (!(std::abs(qa) > 0))
                return;
            const double disc = qb * qb - 4 * qa * qc, scale = qb * qb + std::abs(4 * qa * qc);
            if (disc < -1e-9 * scale)
                return;
            if (disc <= 1e-9 * scale) {    // touching: the one point
                roots.push_back(-qb / (2 * qa));
                return;
            }
            const double q = -(qb + std::copysign(std::sqrt(disc), qb)) / 2;
            roots.push_back(q / qa);
            if (q != 0)
                roots.push_back(qc / q);
        };
        bool solved = false;
        if (e.kind == ExactCurve::Line) {
            const vec3 sd = la::normalize(s.d), p0 = c;
            if (s.kind == Surface::Plane) {
                const double k = la::dot(d, sd);
                if (std::abs(k) > 1e-12)
                    roots.push_back(la::dot(s.c - p0, sd) / k);
                solved = true;
            } else if (s.kind == Surface::Cylinder) {   // |(p - axis point) across the axis| = r
                const vec3 w0 = (p0 - s.c) - sd * la::dot(p0 - s.c, sd), dd = d - sd * la::dot(d, sd);
                quadratic(la::dot(dd, dd), 2 * la::dot(w0, dd), la::dot(w0, w0) - s.r * s.r);
                solved = la::dot(dd, dd) > 1e-24;
            } else if (s.kind == Surface::Sphere) {
                const vec3 w0 = p0 - s.c;
                quadratic(1, 2 * la::dot(w0, d), la::dot(w0, w0) - s.r * s.r);
                solved = true;
            }
        } else if (s.kind == Surface::Plane) {
            // A circle (c + r (u cos t + u2 sin t)) meeting a plane: A cos t + B sin t = C.
            const vec3 v = near - c, flat = v - d * la::dot(v, d);
            const vec3 u = la::normalize(flat), u2 = la::cross(d, u), sd = la::normalize(s.d);
            const double A = e.r * la::dot(u, sd), B = e.r * la::dot(u2, sd), C = la::dot(s.c - c, sd), R = std::hypot(A, B);
            if (R > 1e-12 * std::max(1.0, e.r)) {
                const double phi = std::atan2(B, A), ratio = C / R;
                if (std::abs(ratio) <= 1 + 1e-9) {
                    const double spread = std::acos(std::clamp(ratio, -1.0, 1.0));
                    roots.push_back(phi + spread);
                    if (spread > 0)
                        roots.push_back(phi - spread);
                }
                solved = true;
            }
        }
        if (solved) {
            // The root nearest `near`, within the window.
            double bestT = 0, bestGap = std::numeric_limits<double>::infinity();
            for (double t : roots) {
                if (e.kind == ExactCurve::Circle)   // the same angle nearest 0 (near's own)
                    t = std::remainder(t, 2 * M_PI);
                if (std::abs(t - t0) <= w * (1 + 1e-9) && std::abs(t - t0) < bestGap)
                    bestGap = std::abs(t - t0), bestT = t;
            }
            if (!std::isfinite(bestGap))
                return false;
            const vec3 p = point(bestT);
            if (s.off(p) > 1e-9 * std::max(1.0, la::length(p)))
                return false;
            at = p;
            return true;
        }
    }
    // A coarse run along the window; each dip in it narrowed (golden section) between its neighbours; of the dips that
    // reach the surface, the one nearest `near` (2026-12-01: was the smallest anywhere, so a window holding both of a
    // line's crossings of a torus gave both its ends the same crossing).
    const int steps = 64;
    std::vector<double> offs(steps + 1);
    for (int i = 0; i <= steps; ++i)
        offs[std::size_t(i)] = s.off(point(t0 - w + 2 * w * i / steps));
    const double g = (std::sqrt(5.0) - 1) / 2;
    bool found = false;
    double bestGap = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= steps; ++i) {
        const double o = offs[std::size_t(i)];
        if ((i > 0 && offs[std::size_t(i - 1)] < o) || (i < steps && offs[std::size_t(i + 1)] < o))
            continue;   // not a dip
        double lo = t0 - w + 2 * w * std::max(i - 1, 0) / steps, hi = t0 - w + 2 * w * std::min(i + 1, steps) / steps;
        for (int k = 0; k < 200 && hi - lo > 1e-15 * std::max(1.0, std::abs(lo)); ++k) {
            const double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo);
            if (s.off(point(x1)) <= s.off(point(x2)))
                hi = x2;
            else
                lo = x1;
        }
        const double t = (lo + hi) / 2;
        const vec3 p = point(t);
        if (s.off(p) > 1e-9 * std::max(1.0, la::length(p)) || std::abs(t - t0) >= bestGap)
            continue;
        bestGap = std::abs(t - t0);
        at = p;
        found = true;
    }
    return found;
}

namespace {
// How far a facet may sit off its true curve here: 1/400 of the curve's radius at p (Lite's 96 sides sag about 1/1900),
// a hair for a plane. A cone's radius is p's distance from its axis.
double sagAt(const Surface &s, vec3 p) {
    if (s.kind == Surface::Plane)
        return 1e-6;
    double r = std::max(s.r, s.R + s.r);
    if ((s.kind == Surface::Extrusion || s.kind == Surface::Revolution) && s.curve)
        r = s.curve->extent;
    if (s.kind == Surface::Swept)
        r = s.r > 0 ? s.r : (s.curve ? s.curve->extent : 0);
    if (s.kind == Surface::Spline)
        r = s.spline ? s.spline->size / 2 : 0;
    if (s.kind == Surface::Cone || s.kind == Surface::Helix) {
        const vec3 v = p - s.c;
        r = la::length(v - s.d * la::dot(v, s.d));
    }
    // 1 % (was 0.25 %, 2026-12-01): Fillet's rounds and balls set their in-between points out from the true surface
    // so they hold its volume (litechamfer.cpp, fairRadius, ballCorner): up to 0.4 % of a round's radius at its widest
    // steps, 0.6 % inside a ball corner. A mark on the wrong surface is off by far more.
    return 1e-2 * r + 1e-6;
}
} // namespace

void check(const manifold::Manifold &body, const char *what) {
    if (!checking())
        return;
    const auto started = std::chrono::steady_clock::now();
    const manifold::MeshGL64 gl = body.GetMeshGL64();
    const std::size_t nt = gl.NumTri(), st = gl.numProp;
    auto P = [&](std::uint64_t v) { return vec3(gl.vertProperties[v * st], gl.vertProperties[v * st + 1], gl.vertProperties[v * st + 2]); };
    // Which shape (and so which table) each triangle is from: no table = not marked at all (a tool not marked yet).
    std::vector<char> marked(nt, 0);
    {
        const std::shared_lock<std::shared_mutex> hold(g_lock);
        for (std::size_t r = 0; r < gl.runOriginalID.size(); ++r)
            if (g_tables.count(gl.runOriginalID[r]))
                for (std::size_t k = gl.runIndex[r] / 3; k < std::min<std::size_t>(gl.runIndex[r + 1] / 3, nt); ++k)
                    marked[k] = 1;
    }
    const std::vector<Surface> surf = surfacesOf(body);
    std::size_t ok = 0, wrong = 0, unknown = 0, unmarked = 0, boundaries = 0, boundaryOff = 0;
    double worst = 0, worstBoundary = 0;
    std::map<std::string, std::size_t> kinds;
    for (std::size_t k = 0; k < nt; ++k) {
        if (!marked[k]) {
            ++unmarked;
            continue;
        }
        const Surface &s = surf[k];
        if (s.kind == Surface::Unknown) {
            if (unknown < 4) {   // the first few: where
                const vec3 m = (P(gl.triVerts[3 * k]) + P(gl.triVerts[3 * k + 1]) + P(gl.triVerts[3 * k + 2])) / 3.0;
                std::fprintf(stderr, "truecurve: check %s: unknown triangle %zu at %.6g,%.6g,%.6g\n", what, k, m.x, m.y, m.z);
            }
            ++unknown;
            continue;
        }
        const vec3 a = P(gl.triVerts[3 * k]), b = P(gl.triVerts[3 * k + 1]), c = P(gl.triVerts[3 * k + 2]);
        const double sag = std::max({sagAt(s, a), sagAt(s, b), sagAt(s, c)});
        const double off = std::max({s.off(a), s.off(b), s.off(c)});
        bool normalOk = true;
        const vec3 cr = la::cross(b - a, c - a);
        if (la::length(cr) > 1e-10) {
            vec3 sn;
            s.off((a + b + c) / 3.0, &sn);
            normalOk = std::abs(la::dot(sn, la::normalize(cr))) > std::cos(6 * M_PI / 180);
        }
        worst = std::max(worst, off);
        if (off <= sag && normalOk) {
            ++ok, ++kinds[s.name()];
        } else {
            if (wrong < 4)   // the first few, in full
                std::fprintf(stderr, "truecurve: check %s: WRONG triangle %zu: %s (c %.6g,%.6g,%.6g d %.4g,%.4g,%.4g r %.6g R %.6g) off %.3g (allowed %.3g)%s, at %.6g,%.6g,%.6g\n",
                             what, k, s.name(), s.c.x, s.c.y, s.c.z, s.d.x, s.d.y, s.d.z, s.r, s.R, off, sag, normalOk ? "" : ", normal turned",
                             (a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3, (a.z + b.z + c.z) / 3);
            ++wrong;
        }
    }
    // Lines between two different surfaces, one of them curved: both ends on both.
    std::unordered_map<std::uint64_t, std::size_t> firstTri;
    for (std::size_t k = 0; k < nt; ++k)
        for (int e = 0; e < 3; ++e) {
            const std::uint64_t u = gl.triVerts[3 * k + std::size_t(e)], v = gl.triVerts[3 * k + std::size_t((e + 1) % 3)];
            const std::uint64_t line = u < v ? (u << 32) | v : (v << 32) | u;
            const auto [it, added] = firstTri.emplace(line, k);
            if (added)
                continue;
            const std::size_t o = it->second;
            const Surface &s1 = surf[k], &s2 = surf[o];
            if (s1.kind == Surface::Unknown || s2.kind == Surface::Unknown || (!s1.curved() && !s2.curved()))
                continue;
            if (s1.same(s2, 1e-9))
                continue;
            ++boundaries;
            const double sag = std::max({sagAt(s1, P(u)), sagAt(s1, P(v)), sagAt(s2, P(u)), sagAt(s2, P(v))});
            const double off = std::max({s1.off(P(u)), s1.off(P(v)), s2.off(P(u)), s2.off(P(v))});
            worstBoundary = std::max(worstBoundary, off);
            if (off > sag)
                ++boundaryOff;
        }
    std::string kindText;
    for (const auto &[k, n] : kinds)
        kindText += " " + k + " " + std::to_string(n);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    std::fprintf(stderr,
                 "truecurve: check %s: triangles %zu, right %zu, WRONG %zu, unknown %zu, not marked %zu | curve lines %zu, off "
                 "%zu, worst %.2e | worst corner %.2e |%s | %.1f ms\n",
                 what, nt, ok, wrong, unknown, unmarked, boundaries, boundaryOff, worstBoundary, worst, kindText.c_str(), ms);
}

} // namespace omamake::lite::curves

namespace omamake::lite::curves {
namespace {
// p moved onto s (its nearest point, a few steps: off() gives the distance and the way out).
vec3 onto(const Surface &s, vec3 p) {
    for (int i = 0; i < 8; ++i) {
        vec3 n;
        const double d = s.off(p, &n);
        if (!(d > 1e-13) || !std::isfinite(d) || la::length(n) == 0)
            break;
        const vec3 a = p - n * d, b = p + n * d;
        p = s.off(a) <= s.off(b) ? a : b;
    }
    return p;
}
// The point on the curve two surfaces share nearest p: Newton steps on both at once (the least move that puts p on both
// planes touching them there), which holds where they meet at a shallow angle (taking turns there crawls).
vec3 ontoBoth(const Surface &s1, const Surface &s2, vec3 p) {
    for (int i = 0; i < 30; ++i) {
        vec3 n1, n2;
        double d1 = s1.off(p, &n1), d2 = s2.off(p, &n2);
        if (!std::isfinite(d1) || !std::isfinite(d2) || la::length(n1) == 0 || la::length(n2) == 0)
            break;
        if (d1 <= 1e-13 && d2 <= 1e-13)
            break;
        if (s1.off(p - n1 * d1) > s1.off(p + n1 * d1))   // signed: along the normal that takes it back onto the surface
            d1 = -d1;
        if (s2.off(p - n2 * d2) > s2.off(p + n2 * d2))
            d2 = -d2;
        // p - (a n1 + b n2), with a + b c = d1, a c + b = d2 (c = n1.n2).
        const double c = la::dot(n1, n2), det = 1 - c * c;
        if (!(det > 1e-12)) {   // touching: onto one, then the other
            p = onto(s2, onto(s1, p));
            continue;
        }
        const double a = (d1 - c * d2) / det, b = (d2 - c * d1) / det;
        p = p - n1 * a - n2 * b;
    }
    return p;
}

bool ontoThreeAtOnce(const Surface &s1, const Surface &s2, const Surface &s3, vec3 &p, double tol, double reach);

// Where the curve s1 and s2 share crosses s3, walked to along that curve from p: Newton on s3's distance along the
// curve's tangent, each step at most a quarter of `reach`, put back on the curve after each. Where the three meet at
// a shallow angle (a fine thread's flank crossing a circle, 2026-12-02: an M3's corners) the step on all three at once
// leaps to another crossing, 2 mm away round the shaft; this can't leave the curve, nor go far along it.
static bool alongTwoOntoThird(const Surface &s1, const Surface &s2, const Surface &s3, vec3 &q, double reach) {
    q = ontoBoth(s1, s2, q);
    for (int i = 0; i < 60; ++i) {
        vec3 n1, n2, n3;
        s1.off(q, &n1);
        s2.off(q, &n2);
        double d3 = s3.off(q, &n3);
        if (!std::isfinite(d3) || la::length(n3) == 0)
            return false;
        if (d3 <= 1e-13)
            return true;
        if (s3.off(q - n3 * d3) > s3.off(q + n3 * d3))
            d3 = -d3;
        vec3 t = la::cross(n1, n2);
        const double tl = la::length(t);
        if (!(tl > 1e-12))
            return false;
        t = t / tl;
        const double slope = la::dot(n3, t);
        if (!(std::abs(slope) > 1e-12))
            return false;
        double step = d3 / slope;
        const double most = 0.25 * reach;
        step = std::clamp(step, -most, most);
        q = ontoBoth(s1, s2, q - t * step);
    }
    return s3.off(q) <= 1e-9;
}

// p put where three surfaces meet (Newton steps on all three); false if they don't meet within `reach` of it.
bool ontoThree(const Surface &s1, const Surface &s2, const Surface &s3, vec3 &p, double tol, double reach) {
    if (!ontoThreeAtOnce(s1, s2, s3, p, tol, reach)) {
        // Along each curve two of them share to the third; the nearest that all three hold.
        const Surface *s[3] = {&s1, &s2, &s3};
        bool found = false;
        vec3 best = p;
        for (int k = 0; k < 3; ++k) {
            vec3 q = p;
            if (!alongTwoOntoThird(*s[(k + 1) % 3], *s[(k + 2) % 3], *s[k], q, reach))
                continue;
            if (s1.off(q) > tol || s2.off(q) > tol || s3.off(q) > tol || la::length(q - p) > reach)
                continue;
            if (!found || la::length(q - p) < la::length(best - p))
                best = q, found = true;
        }
        if (!found)
            return false;
        p = best;
    }
    return true;
}

// The step on all three at once.
bool ontoThreeAtOnce(const Surface &s1, const Surface &s2, const Surface &s3, vec3 &p, double tol, double reach) {
    vec3 q = ontoBoth(s1, s2, p);
    const Surface *s[3] = {&s1, &s2, &s3};
    for (int i = 0; i < 40; ++i) {
        vec3 n[3];
        double d[3];
        bool on = true;
        for (int k = 0; k < 3; ++k) {
            d[k] = s[k]->off(q, &n[k]);
            if (!std::isfinite(d[k]) || la::length(n[k]) == 0)
                return false;
            if (s[k]->off(q - n[k] * d[k]) > s[k]->off(q + n[k] * d[k]))
                d[k] = -d[k];
            on = on && std::abs(d[k]) <= 1e-13;
        }
        if (on)
            break;
        // q - x with n_k . x = d_k (Cramer's rule).
        const double det = la::dot(n[0], la::cross(n[1], n[2]));
        if (!(std::abs(det) > 1e-9))
            return false;
        const vec3 x = (la::cross(n[1], n[2]) * d[0] + la::cross(n[2], n[0]) * d[1] + la::cross(n[0], n[1]) * d[2]) / det;
        q = q - x;
    }
    if (s1.off(q) > tol || s2.off(q) > tol || s3.off(q) > tol || la::length(q - p) > reach)
        return false;
    p = q;
    return true;
}
} // namespace

bool cornerOf(const Surface &s1, const Surface &s2, const Surface &s3, vec3 &p, double tol, double reach) {
    return ontoThree(s1, s2, s3, p, tol, reach);
}

manifold::Manifold trueNear(const manifold::Manifold &shape, const manifold::Manifold &other, double tol, const char *what) {
    using manifold::MeshGL64;
    if (shape.IsEmpty() || other.IsEmpty() || !(tol > 0))
        return shape;
    const manifold::Box ra = shape.BoundingBox(), rb = other.BoundingBox();
    if (!ra.DoesOverlap(rb))
        return shape;
    const auto started = std::chrono::steady_clock::now();
    manifold::Box zone;
    zone.min = la::max(ra.min, rb.min) - vec3(tol, tol, tol);
    zone.max = la::min(ra.max, rb.max) + vec3(tol, tol, tol);
    MeshGL64 gl = shape.GetMeshGL64();
    const std::size_t nt0 = gl.NumTri(), np = gl.numProp;
    if (gl.faceID.size() != nt0 || !gl.mergeFromVert.empty() || np < 3)
        return shape;
    std::vector<Surface> surf = surfacesOf(shape);
    const auto P = [&](std::uint64_t v) { return vec3(gl.vertProperties[v * np], gl.vertProperties[v * np + 1], gl.vertProperties[v * np + 2]); };
    struct Tri {
        std::uint64_t v[3];
        std::uint32_t run;
        std::uint64_t face;
        bool check;   // still to be looked at (a piece of a split triangle, or one first time round)
    };
    std::vector<Tri> tris(nt0);
    for (std::size_t r = 0; r + 1 < gl.runIndex.size(); ++r)
        for (std::size_t k = gl.runIndex[r] / 3; k < gl.runIndex[r + 1] / 3 && k < nt0; ++k)
            tris[k].run = std::uint32_t(r);
    bool any = false;
    for (std::size_t k = 0; k < nt0; ++k) {
        for (int c = 0; c < 3; ++c)
            tris[k].v[c] = gl.triVerts[k * 3 + std::size_t(c)];
        tris[k].face = gl.faceID[k];
        manifold::Box b;
        for (int c = 0; c < 3; ++c)
            b.Union(P(tris[k].v[c]));
        tris[k].check = surf[k].curved() && b.DoesOverlap(zone);
        any = any || tris[k].check;
    }
    if (!any)
        return shape;
    // The other shape's triangles in the zone, in a grid over it (each one's plane and corners).
    struct Flat {
        vec3 a, b, c, n;
        double d;
        Surface s;   // its own mark (a surface the two share, as a pin in its hole: the facets can't tell them apart)
    };
    std::vector<Flat> flats;
    {
        const MeshGL64 og = other.GetMeshGL64();
        const std::vector<Surface> otherSurf = surfacesOf(other);
        const std::size_t onp = og.numProp;
        const auto Q = [&](std::uint64_t v) { return vec3(og.vertProperties[v * onp], og.vertProperties[v * onp + 1], og.vertProperties[v * onp + 2]); };
        for (std::size_t k = 0; k < og.NumTri(); ++k) {
            const vec3 a = Q(og.triVerts[k * 3]), b = Q(og.triVerts[k * 3 + 1]), c = Q(og.triVerts[k * 3 + 2]);
            manifold::Box box;
            box.Union(a), box.Union(b), box.Union(c);
            const vec3 n = la::cross(b - a, c - a);
            if (!box.DoesOverlap(zone) || !(la::length(n) > 0))
                continue;
            flats.push_back({a, b, c, la::normalize(n), la::dot(la::normalize(n), a), k < otherSurf.size() ? otherSurf[k] : Surface()});
        }
    }
    if (flats.empty())
        return shape;
    const int cells = std::clamp(int(std::cbrt(double(flats.size()))) + 1, 1, 64);
    const vec3 lo = zone.min, span = la::max(zone.Size(), vec3(1e-9, 1e-9, 1e-9));
    const auto cellOf = [&](vec3 p, int axis) { return std::clamp(int((p[axis] - lo[axis]) / span[axis] * cells), 0, cells - 1); };
    std::vector<std::vector<std::uint32_t>> grid(std::size_t(cells) * cells * cells);
    for (std::size_t f = 0; f < flats.size(); ++f) {
        manifold::Box box;
        box.Union(flats[f].a), box.Union(flats[f].b), box.Union(flats[f].c);
        for (int x = cellOf(box.min, 0); x <= cellOf(box.max, 0); ++x)
            for (int y = cellOf(box.min, 1); y <= cellOf(box.max, 1); ++y)
                for (int z = cellOf(box.min, 2); z <= cellOf(box.max, 2); ++z)
                    grid[(std::size_t(x) * cells + std::size_t(y)) * cells + std::size_t(z)].push_back(std::uint32_t(f));
    }
    // Where the facets and the true curve could give different answers: the other shape's surface passes between a
    // point of the facet and the true surface's point for it (a grazing or near-touching cut). A cut straight across
    // a curved face needs nothing: its edges come from the marks (curveBetween), exactly.
    std::vector<std::uint32_t> seen(flats.size(), 0);
    std::uint32_t stamp = 0;
    const double sameTol = 1e-6 * std::max(1.0, la::length(span));
    const auto between = [&](vec3 f, vec3 t, const Surface &mine) {
        if (la::length(t - f) <= 1e-12)
            return false;
        ++stamp;
        manifold::Box box;
        box.Union(f), box.Union(t);
        for (int x = cellOf(box.min, 0); x <= cellOf(box.max, 0); ++x)
            for (int y = cellOf(box.min, 1); y <= cellOf(box.max, 1); ++y)
                for (int z = cellOf(box.min, 2); z <= cellOf(box.max, 2); ++z)
                    for (const std::uint32_t i : grid[(std::size_t(x) * cells + std::size_t(y)) * cells + std::size_t(z)]) {
                        if (seen[i] == stamp)
                            continue;
                        seen[i] = stamp;
                        const Flat &q = flats[i];
                        if ((q.s.kind != Surface::Unknown && q.s.same(mine, sameTol))
                            || (mine.off(q.a) <= sameTol && mine.off(q.b) <= sameTol && mine.off(q.c) <= sameTol))
                            continue;   // a facet of the same surface (marked, or with every corner on it: an old body)
                        const double df = la::dot(q.n, f) - q.d, dt = la::dot(q.n, t) - q.d;
                        const double flat = 1e-9 * std::max(1.0, la::length(span));
                        if ((df > 0) == (dt > 0) && df != 0 && dt != 0)
                            continue;
                        if (std::abs(df) <= flat && std::abs(dt) <= flat)
                            continue;   // along its plane (a cap meeting the round at their shared edge): no graze
                        const vec3 x0 = df == dt ? f : f + (t - f) * (df / (df - dt));
                        const double e = 1e-9 * std::max(1.0, la::length(span));
                        const auto side = [&](vec3 a, vec3 b) { return la::dot(la::cross(b - a, x0 - a), q.n) >= -e * la::length(b - a); };
                        if (side(q.a, q.b) && side(q.b, q.c) && side(q.c, q.a)) {
                            static int told = 0;
                            if (checking() && told < 6) {
                                ++told;
                                std::fprintf(stderr, "truecurve: unsure: facet point %.6f,%.6f,%.6f true %.6f,%.6f,%.6f on %s r %.6f | other's facet %.6f,%.6f,%.6f %.6f,%.6f,%.6f %.6f,%.6f,%.6f (%s), off mine %.2e %.2e %.2e\n",
                                             f.x, f.y, f.z, t.x, t.y, t.z, mine.name(), mine.r, q.a.x, q.a.y, q.a.z, q.b.x, q.b.y, q.b.z, q.c.x, q.c.y, q.c.z,
                                             q.s.name(), mine.off(q.a), mine.off(q.b), mine.off(q.c));
                            }
                            return true;
                        }
                    }
        return false;
    };
    const auto unsure = [&](std::size_t k) {
        const Surface &s = surf[k];
        // A file's NURBS face whose edges were only as near it as its file's gap (spline::Patch::gap), past this tol:
        // its triangles are as true as its file made them, and can't come nearer (2026-12-28: an imported speaker cut
        // through such faces split 124 thousand triangles to the 469 thousand cap in 357 s, moved points onto faces
        // that only nearly meet, and left 69 chips; before that day those faces weren't marked, so weren't refined).
        if (s.kind == Surface::Spline && s.spline && s.spline->gap > tol)
            return false;
        const vec3 a = P(tris[k].v[0]), b = P(tris[k].v[1]), c = P(tris[k].v[2]);
        // Points across the facet (every quarter of the way along each side): a grazing cut's band is narrow.
        for (int i = 0; i <= 4; ++i)
            for (int j = 0; i + j <= 4; ++j) {
                const vec3 f = (a * double(4 - i - j) + b * double(i) + c * double(j)) / 4.0;
                if (between(f, onto(s, f), s))
                    return true;
            }
        // Where the other's facets cross this one: the facet sits up to `off` from the true surface there, which moves the
        // crossing along the facet by off / tan(angle between them). Straight across: nothing; a shallow cut: a lot.
        const vec3 nf = la::normalize(la::cross(b - a, c - a));
        const double fd = la::dot(nf, a);
        manifold::Box box;
        box.Union(a), box.Union(b), box.Union(c);
        ++stamp;
        const double e = 1e-9 * std::max(1.0, la::length(span));
        const auto inside = [&](vec3 p, vec3 p0, vec3 p1, vec3 p2, vec3 n) {
            const auto side = [&](vec3 u, vec3 w) { return la::dot(la::cross(w - u, p - u), n) >= -e * la::length(w - u); };
            return side(p0, p1) && side(p1, p2) && side(p2, p0);
        };
        for (int x = cellOf(box.min, 0); x <= cellOf(box.max, 0); ++x)
            for (int y = cellOf(box.min, 1); y <= cellOf(box.max, 1); ++y)
                for (int z = cellOf(box.min, 2); z <= cellOf(box.max, 2); ++z)
                    for (const std::uint32_t i : grid[(std::size_t(x) * cells + std::size_t(y)) * cells + std::size_t(z)]) {
                        if (seen[i] == stamp)
                            continue;
                        seen[i] = stamp;
                        const Flat &q = flats[i];
                        if ((q.s.kind != Surface::Unknown && q.s.same(s, sameTol))
                            || (s.off(q.a) <= sameTol && s.off(q.b) <= sameTol && s.off(q.c) <= sameTol))
                            continue;
                        const double sinA = la::length(la::cross(nf, q.n)), cosA = std::abs(la::dot(nf, q.n));
                        std::vector<vec3> cross;
                        const auto cut = [&](vec3 u, vec3 w, vec3 n, double d, vec3 p0, vec3 p1, vec3 p2, vec3 pn) {
                            const double du = la::dot(n, u) - d, dw = la::dot(n, w) - d;
                            if ((du > 0) == (dw > 0) || du == dw)
                                return;
                            const vec3 p = u + (w - u) * (du / (du - dw));
                            if (inside(p, p0, p1, p2, pn))
                                cross.push_back(p);
                        };
                        cut(a, b, q.n, q.d, q.a, q.b, q.c, q.n), cut(b, c, q.n, q.d, q.a, q.b, q.c, q.n), cut(c, a, q.n, q.d, q.a, q.b, q.c, q.n);
                        cut(q.a, q.b, nf, fd, a, b, c, nf), cut(q.b, q.c, nf, fd, a, b, c, nf), cut(q.c, q.a, nf, fd, a, b, c, nf);
                        for (std::size_t m = 0; m < cross.size(); ++m)
                            for (std::size_t n = m; n < cross.size(); ++n) {
                                const vec3 p = (cross[m] + cross[n]) / 2.0;   // the ends and every middle
                                if (s.off(p) * cosA > tol * std::max(sinA, 1e-12))
                                    return true;
                            }
                    }
        return false;
    };
    const auto key = [](std::uint64_t a, std::uint64_t b) { return std::make_pair(std::min(a, b), std::max(a, b)); };
    struct PairHash {
        std::size_t operator()(const std::pair<std::uint64_t, std::uint64_t> &k) const { return std::hash<std::uint64_t>()(k.first * 1000003u ^ k.second); }
    };
    const std::size_t cap = nt0 * 4 + 200000;
    std::size_t passes = 0, unsureCount = 0;
    bool capped = false;
    std::vector<char> moved;   // corners the first pass put onto their surfaces: their triangles changed, looked at again
    for (; passes < 24; ++passes) {
        std::vector<char> todo(tris.size(), 0);
        bool anyTodo = false;
        for (std::size_t k = 0; k < tris.size(); ++k)
            if (tris[k].check) {
                todo[k] = unsure(k);
                anyTodo = anyTodo || todo[k];
                unsureCount += todo[k];
            }
        if (!anyTodo)
            break;
        if (passes == 0) {
            // Those triangles' corners put exactly on their surface(s) first (a round's in-between points are set out
            // a little to hold its volume; where a cut grazes it, the true surface counts), when the triangles round
            // a corner share one or two known surfaces and a point near it.
            std::vector<std::vector<std::uint32_t>> at(gl.vertProperties.size() / np);
            std::vector<char> want(at.size(), 0);
            moved.assign(at.size(), 0);
            for (std::size_t k = 0; k < tris.size(); ++k)
                for (int c = 0; c < 3; ++c) {
                    at[tris[k].v[c]].push_back(std::uint32_t(k));
                    want[tris[k].v[c]] |= todo[k];
                }
            for (std::size_t v = 0; v < at.size(); ++v) {
                if (!want[v])
                    continue;
                std::vector<const Surface *> on;
                bool unknown = false;
                for (const std::uint32_t k : at[v]) {
                    if (surf[k].kind == Surface::Unknown) {
                        unknown = true;
                        break;
                    }
                    bool dup = false;
                    for (const Surface *o : on)
                        dup = dup || o->same(surf[k], 1e-9);
                    if (!dup)
                        on.push_back(&surf[k]);
                }
                if (unknown || on.empty() || on.size() > 2)
                    continue;
                vec3 p = P(v);
                const vec3 was = p;
                p = on.size() > 1 ? ontoBoth(*on[0], *on[1], p) : onto(*on[0], p);
                bool fine = la::length(p - was) <= 0.02 * std::max(1.0, la::length(zone.Size()));
                for (const Surface *o : on)
                    fine = fine && o->off(p) <= tol * 0.01 + 1e-12;
                if (fine && p != was) {
                    gl.vertProperties[v * np] = p.x, gl.vertProperties[v * np + 1] = p.y, gl.vertProperties[v * np + 2] = p.z;
                    moved[v] = 1;
                }
            }
        }
        // Lines to split: an unsure triangle's lines whose middle is off its surface by more than tol (none: its longest,
        // when its centre is); a triangle within tol everywhere is as true as it needs to be.
        std::unordered_map<std::pair<std::uint64_t, std::uint64_t>, std::uint64_t, PairHash> split;
        for (std::size_t k = 0; k < tris.size(); ++k) {
            if (!todo[k])
                continue;
            const Surface &s = surf[k];
            const vec3 a = P(tris[k].v[0]), b = P(tris[k].v[1]), c = P(tris[k].v[2]);
            bool flagged = false;
            for (int e = 0; e < 3; ++e) {
                const std::uint64_t u = tris[k].v[e], w = tris[k].v[(e + 1) % 3];
                if (s.off((P(u) + P(w)) / 2.0) > tol)
                    split.emplace(key(u, w), 0), flagged = true;
            }
            if (!flagged && s.off((a + b + c) / 3.0) > tol) {
                int longest = 0;
                double best = -1;
                for (int e = 0; e < 3; ++e)
                    if (const double l = la::length(P(tris[k].v[(e + 1) % 3]) - P(tris[k].v[e])); l > best)
                        best = l, longest = e;
                split.emplace(key(tris[k].v[longest], tris[k].v[(longest + 1) % 3]), 0);
            }
        }
        bool again = false;
        for (std::size_t k = 0; k < tris.size(); ++k) {
            Tri &t = tris[k];
            t.check = false;
            if (!moved.empty() && surf[k].curved())
                for (int c = 0; c < 3; ++c)
                    t.check = t.check || moved[t.v[c]];
            again = again || t.check;
        }
        moved.clear();
        if (split.empty() && !again)
            break;
        if (tris.size() + split.size() * 3 > cap) {
            capped = true;
            break;
        }
        std::unordered_map<std::pair<std::uint64_t, std::uint64_t>, std::vector<std::size_t>, PairHash> round;
        for (std::size_t k = 0; k < tris.size(); ++k)
            for (int e = 0; e < 3; ++e) {
                const auto kk = key(tris[k].v[e], tris[k].v[(e + 1) % 3]);
                if (split.count(kk))
                    round[kk].push_back(k);
            }
        for (auto &[kk, at] : split) {
            at = gl.vertProperties.size() / np;
            for (std::size_t i = 0; i < np; ++i)
                gl.vertProperties.push_back((gl.vertProperties[kk.first * np + i] + gl.vertProperties[kk.second * np + i]) / 2);
            std::vector<const Surface *> on;
            for (const std::size_t k : round[kk])
                if (surf[k].kind != Surface::Unknown) {
                    bool dup = false;
                    for (const Surface *o : on)
                        dup = dup || o->same(surf[k], 1e-9);
                    if (!dup)
                        on.push_back(&surf[k]);
                }
            vec3 p = P(at);
            if (on.size() == 2)   // two surfaces: onto the curve they share
                p = ontoBoth(*on[0], *on[1], p);
            else if (on.size() == 1)
                p = onto(*on[0], p);
            bool fine = true;
            for (const Surface *o : on)
                fine = fine && o->off(p) <= tol * 0.01 + 1e-12;
            if (!fine)
                p = P(at);   // a curve they don't share near here: left at the middle, as before
            gl.vertProperties[at * np] = p.x, gl.vertProperties[at * np + 1] = p.y, gl.vertProperties[at * np + 2] = p.z;
        }
    // Each triangle cut along its split lines (1: in two, 2: in three, 3: in four), each piece its run, face, surface.
        std::vector<Tri> next;
        std::vector<Surface> nextSurf;
        next.reserve(tris.size() + split.size() * 3);
        nextSurf.reserve(next.capacity());
        for (std::size_t k = 0; k < tris.size(); ++k) {
            const Tri &t = tris[k];
            std::uint64_t m[3];
            int count = 0;
            for (int e = 0; e < 3; ++e) {
                const auto f = split.find(key(t.v[e], t.v[(e + 1) % 3]));
                m[e] = f == split.end() ? UINT64_MAX : f->second;
                count += f != split.end();
            }
            const auto add = [&](std::uint64_t a, std::uint64_t b, std::uint64_t c) {
                next.push_back({{a, b, c}, t.run, t.face, (count > 0 || t.check) && surf[k].curved()});
                nextSurf.push_back(surf[k]);
            };
            const std::uint64_t *v = t.v;
            if (count == 0) {
                add(v[0], v[1], v[2]);
            } else if (count == 3) {
                add(v[0], m[0], m[2]), add(m[0], v[1], m[1]), add(m[2], m[1], v[2]), add(m[0], m[1], m[2]);
            } else if (count == 1) {
                const int e = m[0] != UINT64_MAX ? 0 : m[1] != UINT64_MAX ? 1 : 2;
                add(v[e], m[e], v[(e + 2) % 3]), add(m[e], v[(e + 1) % 3], v[(e + 2) % 3]);
            } else {
                const int e = m[0] == UINT64_MAX ? 0 : m[1] == UINT64_MAX ? 1 : 2;   // the one line not split
                const std::uint64_t a = v[e], b = v[(e + 1) % 3], c = v[(e + 2) % 3], mb = m[(e + 1) % 3], mc = m[(e + 2) % 3];
                // lines b-c (mb) and c-a (mc) split: the corner c's piece, then the rest (a, b, mb, mc) cut along its shorter way across
                add(mc, mb, c);
                if (la::length(P(a) - P(mb)) <= la::length(P(b) - P(mc)))
                    add(a, b, mb), add(a, mb, mc);
                else
                    add(a, b, mc), add(b, mb, mc);
            }
        }
        tris.swap(next);
        surf.swap(nextSurf);
    }
    // Back as one mesh, triangles in their runs' order (each run's shape ID and move as they were).
    std::vector<std::size_t> order(tris.size());
    for (std::size_t k = 0; k < order.size(); ++k)
        order[k] = k;
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return tris[a].run < tris[b].run; });
    gl.triVerts.clear();
    gl.faceID.clear();
    gl.triVerts.reserve(tris.size() * 3);
    gl.faceID.reserve(tris.size());
    std::vector<std::uint64_t> runIndex(gl.runIndex.size(), 0);
    std::size_t at = 0;
    for (std::size_t r = 0; r + 1 < gl.runIndex.size(); ++r) {
        runIndex[r] = at * 3;
        while (at < order.size() && tris[order[at]].run == r) {
            for (int c = 0; c < 3; ++c)
                gl.triVerts.push_back(tris[order[at]].v[c]);
            gl.faceID.push_back(tris[order[at]].face);
            ++at;
        }
    }
    runIndex.back() = at * 3;
    gl.runIndex = runIndex;
    gl.halfedgeTangent.clear();
    manifold::Manifold out(gl);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    if (out.Status() != manifold::Manifold::Error::NoError) {
        std::fprintf(stderr, "truecurve: %s: true-curve refining failed (%d), left as it was\n", what, int(out.Status()));
        return shape;
    }
    std::fprintf(stderr, "truecurve: %s: true curve where the cut grazes: %zu -> %zu triangles in %zu passes (%zu unsure), %.1f ms%s\n",
                 what, nt0, tris.size(), passes, unsureCount, ms, capped ? " (stopped at the triangle cap)" : "");
    return out;
}
std::vector<std::vector<vec3>> helixOutline(const Surface &h, vec3 v, double rhoLo, double rhoHi, double zLo, double zHi, int samples) {
    std::vector<std::vector<vec3>> out;
    if (h.kind != Surface::Helix || !(std::abs(h.t.x) > 1e-12) || !(h.lead != 0) || samples < 2 || !(rhoHi > rhoLo))
        return out;
    // P(s, q) = c + rho(s) (cos q e + sin q f) + d (z(s) + L q), rho = a.x + s t.x, z = a.y + s t.y, L = lead / 2 pi.
    // Its normal P_s x P_q = t.x rho d - t.x L w - t.y rho u (u = cos q e + sin q f, w = -sin q e + cos q f), so with
    // v = vd d + A (cos phi e + sin phi f): square to v where t.x L A sin(q - phi) - t.y rho A cos(q - phi) = -t.x rho vd,
    // that is K sin(q - phi - beta) = -t.x rho vd, K = A hypot(t.x L, t.y rho), beta = atan2(t.y rho, t.x L).
    const vec3 d = la::normalize(h.d), e = la::normalize(h.e - d * la::dot(h.e, d)), f = la::cross(d, e);
    const double L = h.lead / (2 * M_PI), vd = la::dot(v, d), ve = la::dot(v, e), vf = la::dot(v, f);
    const double A = std::hypot(ve, vf), phi = std::atan2(vf, ve);
    if (!(A > 1e-12))
        return out;   // seen down its axis: no side outline
    const auto at = [&](double s, int branch, double &q) {
        const double rho = h.a.x + s * h.t.x;
        const double K = A * std::hypot(h.t.x * L, h.t.y * rho), beta = std::atan2(h.t.y * rho, h.t.x * L);
        if (!(K > 0))
            return false;
        const double x = -h.t.x * rho * vd / K;
        if (std::abs(x) > 1)
            return false;
        const double base = std::asin(x);
        q = phi + beta + (branch ? M_PI - base : base);
        return true;
    };
    const auto point = [&](double s, double q) {
        const double rho = h.a.x + s * h.t.x, z = h.a.y + s * h.t.y + L * q;
        return h.c + (e * std::cos(q) + f * std::sin(q)) * rho + d * z;
    };
    const double s0 = (rhoLo - h.a.x) / h.t.x, s1 = (rhoHi - h.a.x) / h.t.x;
    for (int branch = 0; branch < 2; ++branch) {
        // The turns (q + 2 pi n) any of the samples reaches within the heights.
        double nLo = INFINITY, nHi = -INFINITY;
        for (int i = 0; i < samples; ++i) {
            const double s = s0 + (s1 - s0) * i / (samples - 1);
            double q;
            if (!at(s, branch, q))
                continue;
            const double z0 = h.a.y + s * h.t.y + L * q;   // height at n = 0; each turn adds lead
            const double na = (zLo - z0) / h.lead, nb = (zHi - z0) / h.lead;
            nLo = std::min(nLo, std::min(na, nb));
            nHi = std::max(nHi, std::max(na, nb));
        }
        if (!(nHi >= nLo) || nHi - nLo > 100000)
            continue;
        for (long n = long(std::floor(nLo)) - 1; n <= long(std::ceil(nHi)) + 1; ++n) {
            // Sample s on this turn: its point, and whether it lies within the heights.
            const auto sample = [&](double s, vec3 &pt, double &z) {
                double q;
                if (!at(s, branch, q))
                    return false;
                q += 2 * M_PI * double(n);
                z = h.a.y + s * h.t.y + L * q;
                pt = point(s, q);
                return z >= zLo && z <= zHi;
            };
            // Between an inside sample and an outside one whose height is known: the exact place it reaches the end
            // height (2026-12-02: ending at the last sample left a thread's outline 0.009 mm short of its end face).
            const auto edgeOf = [&](double sIn, double sOut) {
                vec3 pt;
                double z;
                for (int k = 0; k < 60; ++k) {
                    const double m = (sIn + sOut) / 2;
                    (sample(m, pt, z) ? sIn : sOut) = m;
                }
                sample(sIn, pt, z);
                return pt;
            };
            std::vector<vec3> run;
            double sPrev = 0, zPrev = 0;
            bool prevKnown = false, prevIn = false;
            for (int i = 0; i < samples; ++i) {
                const double s = s0 + (s1 - s0) * i / (samples - 1);
                vec3 pt;
                double z = 0;
                double q;
                const bool known = at(s, branch, q);
                const bool in = known && sample(s, pt, z);
                if (in) {
                    if (!prevIn && prevKnown)
                        run.push_back(edgeOf(s, sPrev));
                    run.push_back(pt);
                } else if (!run.empty()) {
                    if (known && prevIn)
                        run.push_back(edgeOf(sPrev, s));
                    if (run.size() >= 2)
                        out.push_back(std::move(run));
                    run.clear();
                }
                sPrev = s, zPrev = z, prevKnown = known, prevIn = in;
            }
            (void)zPrev;
            if (run.size() >= 2)
                out.push_back(std::move(run));
        }
    }
    return out;
}

std::vector<vec3> edgeExact(const Surface &s1, const Surface &s2, const std::vector<vec3> &chain, double step, double tol, double *sag,
                            const std::function<vec2(const vec3 &)> &flat, double flatTol, const std::vector<Surface> *endsOn) {
    std::vector<vec3> out;
    if (sag)
        *sag = 0;
    if (chain.size() < 2 || s1.kind == Surface::Unknown || s2.kind == Surface::Unknown || !(step > 0))
        return out;
    // Beside a NURBS face from a file, as near as that file's own edges were to it (spline::Patch::gap, OpenCascade's
    // edge tolerance): such a face meets its neighbours only to that (2026-12-28: the speaker's B-spline faces, edges
    // up to 0.025 mm off them, so every edge beside one came out empty and Lite couldn't write the file itself).
    double gap = 0;
    for (const Surface *s : {&s1, &s2})
        if (s->kind == Surface::Spline && s->spline)
            gap = std::max(gap, s->spline->gap);
    const double near = std::max(tol, 1.5 * gap);
    const double reach = std::max(step, 1e-3) * 4 + near;
    const auto both = [&](vec3 p, vec3 &q) {
        // Faces that meet only to a file's gap (a NURBS face beside another, nearly touching): where they come within
        // the gap of each other is a band, not a line, and Newton on both at once slides along it (2026-12-28: the
        // speaker, 0.01 mm off the file's own edge). The file's own edge is the truth there, and the triangles'
        // points along it came from it: each moves as little as it must, left where it is when it already lies
        // within the gap of both, else onto both, else onto each in turn.
        if (gap > 0 && s1.off(p) <= near && s2.off(p) <= near) {
            q = p;
            return true;
        }
        q = ontoBoth(s1, s2, p);
        if (s1.off(q) <= near && s2.off(q) <= near && la::length(q - p) <= reach)
            return true;
        if (!(gap > 0))
            return false;
        q = p;
        for (int i = 0; i < 40; ++i)
            q = onto(s2, onto(s1, q));
        return s1.off(q) <= near && s2.off(q) <= near && la::length(q - p) <= reach;
    };
    for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
        const vec3 a = chain[i], b = chain[i + 1];
        const int parts = std::max(1, int(std::ceil(la::length(b - a) / step)));
        for (int k = i ? 1 : 0; k <= parts; ++k) {
            vec3 q;
            if (!both(a + (b - a) * (double(k) / parts), q))
                return {};
            out.push_back(q);
        }
        if (sag) {
            vec3 q;
            if (both((a + b) / 2.0, q))
                *sag = std::max(*sag, la::length(q - (a + b) / 2.0));
        }
    }
    // Each end where a third surface meets the edge there (an end face): on all three, so it ends exactly on that
    // face (2026-12-02: put on two only, a thread's crest edge stopped 0.00015 mm short of the shaft's end).
    if (endsOn)
        for (int end = 0; end < 2; ++end)
            for (const Surface &s3 : endsOn[end]) {
                vec3 &p = end ? out.back() : out.front();
                // An edge meeting its end face at a shallow angle: the chain's corner, off by the facets' sag, slides
                // along it many times that; as far as a step's points may move.
                if (ontoThree(s1, s2, s3, p, tol, std::max(step, 1e-3) * 4))
                    break;
            }
    if (!flat || !(flatTol > 0))
        return out;
    // As drawn: between two neighbours whose drawn line misses the edge's point half way by more than flatTol, that
    // point goes in, and again either side (to 2^-24 of the step).
    const auto offLine = [](vec2 p, vec2 a, vec2 b) {
        const vec2 ab = b - a;
        const double l2 = la::dot(ab, ab);
        const double u = l2 > 0 ? std::clamp(la::dot(p - a, ab) / l2, 0.0, 1.0) : 0.0;
        return la::length(p - (a + ab * u));
    };
    std::vector<vec3> dense{out.front()};
    std::vector<vec2> drawn;
    drawn.reserve(out.size());
    for (const vec3 &p : out)
        drawn.push_back(flat(p));
    const std::function<bool(const vec3 &, vec2, const vec3 &, vec2, int)> between = [&](const vec3 &a, vec2 fa, const vec3 &b, vec2 fb, int depth) {
        vec3 m;
        if (depth < 24 && both((a + b) / 2.0, m)) {
            const vec2 fm = flat(m);
            if (offLine(fm, fa, fb) > flatTol) {
                if (!between(a, fa, m, fm, depth + 1))
                    return false;
                dense.push_back(m);
                return between(m, fm, b, fb, depth + 1);
            }
        }
        return true;
    };
    for (std::size_t i = 0; i + 1 < out.size(); ++i) {
        between(out[i], drawn[i], out[i + 1], drawn[i + 1], 0);
        dense.push_back(out[i + 1]);
    }
    return dense;
}

} // namespace omamake::lite::curves
