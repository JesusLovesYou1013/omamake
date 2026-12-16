#include "engine/lite/litevolume.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace omamake::lite {
namespace {

using manifold::vec2;
using manifold::vec3;
namespace la = manifold::la;
using curves::Surface;

// Gauss-Legendre on [-1, 1].
constexpr double kG4x[4] = {-0.8611363115940526, -0.3399810435848563, 0.3399810435848563, 0.8611363115940526};
constexpr double kG4w[4] = {0.3478548451374538, 0.6521451548625461, 0.6521451548625461, 0.3478548451374538};
constexpr double kG5x[5] = {-0.9061798459386640, -0.5384693101056831, 0.0, 0.5384693101056831, 0.9061798459386640};
constexpr double kG5w[5] = {0.2369268850561891, 0.4786286704993665, 0.5688888888888889, 0.4786286704993665, 0.2369268850561891};

vec3 squareTo(vec3 d) { return la::normalize(la::cross(d, std::abs(d.x) < 0.9 ? vec3(1, 0, 0) : vec3(0, 1, 0))); }

// A mark's surface in its own (u, v): u round the axis for the turned kinds (cylinder, cone, sphere, torus, a turned
// sketch curve) and along the curve for a pushed one, v along the profile; a thread flank's u its turn (not
// wrapped: the flank is one surface all its turns), v along its side.
struct Param {
    const Surface *s = nullptr;
    vec3 e1, e2;               // plane: across it; turned kinds: where u = 0 and a quarter on; flank: e and d x e
    double periodU = 0, periodV = 0;
    bool turned = false;

    bool make(const Surface &m, std::string &why) {
        s = &m;
        switch (m.kind) {
        case Surface::Plane:
            e1 = squareTo(m.d), e2 = la::cross(m.d, e1);
            return true;
        case Surface::Cylinder:
        case Surface::Cone:
        case Surface::Sphere:
        case Surface::Torus:
        case Surface::Revolution:
            if (m.kind == Surface::Revolution && !m.curve) {
                why = "a turned surface without its curve";
                return false;
            }
            e1 = squareTo(m.d), e2 = la::cross(m.d, e1);
            periodU = 2 * M_PI, periodV = m.kind == Surface::Torus ? 2 * M_PI : 0;
            turned = true;
            return true;
        case Surface::Extrusion:
            if (!m.curve) {
                why = "a pushed surface without its curve";
                return false;
            }
            periodU = m.curve->ellipse ? m.curve->t1 - m.curve->t0 : 0;
            return true;
        case Surface::Swept:
            if (!m.curve) {
                why = "a round along a sketch curve without its curve";
                return false;
            }
            periodU = m.curve->ellipse ? m.curve->t1 - m.curve->t0 : 0;
            periodV = m.r > 0 ? 2 * M_PI : 0;
            return true;
        case Surface::Helix:
            if (!(std::abs(m.t.x) > 1e-9 * la::length(m.t))) {
                why = "a thread flank along its axis";
                return false;
            }
            e1 = m.e, e2 = la::cross(m.d, m.e);
            return true;
        case Surface::Blend:   // the shared B-spline's own (s, t)
            if (!m.blend) {
                why = "a Blend corner without its surface";
                return false;
            }
            return true;
        case Surface::Spline:   // the NURBS surface's own (u, v)
            if (!m.spline) {
                why = "a spline face without its surface";
                return false;
            }
            return true;
        default:
            why = "a face with no known surface";
            return false;
        }
    }

    // p's (u, v); `singular` when p is on a turned surface's axis (u means nothing there).
    vec2 uv(vec3 p, bool &singular) const {
        singular = false;
        const Surface &m = *s;
        const vec3 v = p - m.c;
        switch (m.kind) {
        case Surface::Plane: return vec2(la::dot(v, e1), la::dot(v, e2));
        case Surface::Spline: {
            const auto w = m.spline->param({p.x, p.y, p.z});
            return vec2(w[0], w[1]);
        }
        case Surface::Blend: {
            const omamake::blend::P2 w = m.blend->param({p.x, p.y, p.z});
            singular = m.blend->triangle() && std::abs(w[0]) < 1e-9;   // a triangle's folded corner: t means nothing
            return vec2(w[0], w[1]);
        }
        case Surface::Extrusion: {
            double z = 0, t = 0;
            const vec2 q = m.flat(p, &z);
            m.curve->nearest(q, &t);
            return vec2(t, z);
        }
        case Surface::Swept: {   // (along the curve, round or along its section)
            double t = 0;
            const vec2 wz = m.across(p, &t) - m.a;
            return vec2(t, m.r > 0 ? std::atan2(wz.y, wz.x) : la::dot(wz, la::normalize(m.t)));
        }
        case Surface::Helix: {
            const double h = la::dot(v, m.d);
            const vec3 q = v - m.d * h;
            const double rho = la::length(q), q0 = std::atan2(la::dot(q, e2), la::dot(q, e1));
            const double lambda = (rho - m.a.x) / m.t.x, zl = m.a.y + lambda * m.t.y;
            const double want = 2 * M_PI * (h - zl) / m.lead;
            return vec2(q0 + 2 * M_PI * std::round((want - q0) / (2 * M_PI)), lambda);
        }
        default: break;
        }
        const double h = la::dot(v, m.d);
        const vec3 q = v - m.d * h;
        const double rho = la::length(q);
        singular = rho <= 1e-9 * std::max(1.0, la::length(v));
        const double u = singular ? 0 : std::atan2(la::dot(q, e2), la::dot(q, e1));
        switch (m.kind) {
        case Surface::Sphere: return vec2(u, std::atan2(h, rho));
        case Surface::Torus: return vec2(u, std::atan2(h, rho - m.R));
        case Surface::Revolution: {
            double t = 0;
            m.curve->nearest(vec2(rho, h), &t);
            return vec2(u, t);
        }
        default: return vec2(u, h);   // cylinder, cone (h from its tip)
        }
    }

    vec3 at(vec2 w, vec3 &pu, vec3 &pv) const {
        const Surface &m = *s;
        switch (m.kind) {
        case Surface::Plane:
            pu = e1, pv = e2;
            return m.c + e1 * w.x + e2 * w.y;
        case Surface::Spline: {
            omamake::spline::P3 px, py;
            const omamake::spline::P3 q = m.spline->point(w.x, w.y, &px, &py);
            pu = vec3(px[0], px[1], px[2]), pv = vec3(py[0], py[1], py[2]);
            return vec3(q[0], q[1], q[2]);
        }
        case Surface::Blend: {
            omamake::blend::P3 px, py;
            const omamake::blend::P3 q = m.blend->point(w.x, w.y, px, py);
            pu = vec3(px[0], px[1], px[2]), pv = vec3(py[0], py[1], py[2]);
            return vec3(q[0], q[1], q[2]);
        }
        case Surface::Extrusion: {
            const vec3 ey = la::cross(m.d, m.e) * m.lead;
            const vec2 xy = m.curve->at(w.x), tg = m.curve->tangent(w.x);
            pu = m.e * tg.x + ey * tg.y, pv = m.d;
            return m.c + m.e * xy.x + ey * xy.y + m.d * w.y;
        }
        case Surface::Swept: {
            // Along the curve by differences (its square-out direction turns with it), round the section exactly.
            const double span = m.curve->t1 - m.curve->t0, h = 1e-5 * (span > 0 ? span : 1);
            vec3 skip;
            const vec3 p0 = sweptAt(vec2(w.x - h, w.y), skip), p1 = sweptAt(vec2(w.x + h, w.y), skip);
            const vec3 p = sweptAt(w, pv);
            pu = (p1 - p0) / (2 * h);
            return p;
        }
        case Surface::Helix: {
            const double cs = std::cos(w.x), sn = std::sin(w.x), k = m.lead / (2 * M_PI);
            const vec3 U = e1 * cs + e2 * sn, W = e2 * cs - e1 * sn;
            const double rho = m.a.x + w.y * m.t.x, z = m.a.y + w.y * m.t.y;
            pu = W * rho + m.d * k, pv = U * m.t.x + m.d * m.t.y;
            return m.c + U * rho + m.d * (z + k * w.x);
        }
        default: break;
        }
        const double cs = std::cos(w.x), sn = std::sin(w.x);
        const vec3 U = e1 * cs + e2 * sn, W = e2 * cs - e1 * sn;
        double rho, z, drho, dz;
        switch (m.kind) {
        case Surface::Cylinder: rho = m.r, z = w.y, drho = 0, dz = 1; break;
        case Surface::Cone: {
            const double tn = std::tan(m.half);
            rho = w.y * tn, z = w.y, drho = tn, dz = 1;
            break;
        }
        case Surface::Sphere:
            rho = m.r * std::cos(w.y), z = m.r * std::sin(w.y), drho = -m.r * std::sin(w.y), dz = m.r * std::cos(w.y);
            break;
        case Surface::Torus:
            rho = m.R + m.r * std::cos(w.y), z = m.r * std::sin(w.y), drho = -m.r * std::sin(w.y), dz = m.r * std::cos(w.y);
            break;
        default: {   // turned sketch curve: (out, along) = the curve
            const vec2 xy = m.curve->at(w.y), tg = m.curve->tangent(w.y);
            rho = xy.x, z = xy.y, drho = tg.x, dz = tg.y;
        }
        }
        pu = W * rho, pv = U * drho + m.d * dz;
        return m.c + U * rho + m.d * z;
    }

    // A Swept surface's point at (curve t, section s), and its move along s.
    vec3 sweptAt(vec2 w, vec3 &pv) const {
        const Surface &m = *s;
        const vec3 ey = la::cross(m.d, m.e) * m.lead;
        const vec2 xy = m.curve->at(w.x);
        vec2 tg = m.curve->tangent(w.x);
        tg = la::length(tg) > 0 ? la::normalize(tg) : vec2(1, 0);
        const vec2 left(-tg.y, tg.x);
        vec2 sec, dsec;
        if (m.r > 0)
            sec = m.a + vec2(std::cos(w.y), std::sin(w.y)) * m.r, dsec = vec2(-std::sin(w.y), std::cos(w.y)) * m.r;
        else
            dsec = la::normalize(m.t), sec = m.a + dsec * w.y;
        const vec2 q = xy + left * sec.x;
        pv = (m.e * left.x + ey * left.y) * dsec.x + m.d * dsec.y;
        return m.c + m.e * q.x + ey * q.y + m.d * sec.y;
    }

    // What the volume sums: (p - o) . (P_u x P_v).
    double g(vec2 w, vec3 o) const {
        vec3 pu, pv;
        const vec3 p = at(w, pu, pv);
        return la::dot(p - o, la::cross(pu, pv));
    }
    // G(u, v) = the integral of g from v0 to v at that u (Gauss, 5 points): g du dv = -d(G du).
    double G(vec2 w, double v0, vec3 o) const {
        const double half = 0.5 * (w.y - v0), mid = 0.5 * (w.y + v0);
        double sum = 0;
        for (int i = 0; i < 5; ++i)
            sum += kG5w[i] * g(vec2(w.x, mid + half * kG5x[i]), o);
        return sum * half;
    }
    vec2 near(vec2 w, vec2 ref) const {   // w moved by whole periods to lie nearest ref
        if (periodU > 0)
            w.x += periodU * std::round((ref.x - w.x) / periodU);
        if (periodV > 0)
            w.y += periodV * std::round((ref.y - w.y) / periodV);
        return w;
    }
};

// The integral of g over a triangle in (u, v), signed by its turn (Gauss 4 x 4 on the square folded onto it: exact
// for any polynomial up to the seventh power).
double overTriangle(const Param &p, vec2 a, vec2 b, vec2 c, vec3 o) {
    const double twice = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    if (twice == 0)
        return 0;
    double sum = 0;
    for (int i = 0; i < 4; ++i) {
        const double x = 0.5 * (1 + kG4x[i]);
        for (int j = 0; j < 4; ++j) {
            const double y = 0.5 * (1 + kG4x[j]) * (1 - x);
            sum += kG4w[i] * kG4w[j] * 0.25 * (1 - x) * p.g(a + (b - a) * x + (c - a) * y, o);
        }
    }
    return sum * twice;
}

// The integral of G du along a straight piece in (u, v) (Gauss, 4 points).
double alongLine(const Param &p, vec2 a, vec2 b, double v0, vec3 o) {
    if (b.x == a.x)
        return 0;
    double sum = 0;
    for (int i = 0; i < 4; ++i)
        sum += kG4w[i] * p.G(a + (b - a) * (0.5 * (1 + kG4x[i])), v0, o);
    return sum * 0.5 * (b.x - a.x);
}

// Where along a border side the true edge is sampled: its two ends and the 5 Gauss points between (symmetric, so the
// two faces beside it get the same points).
constexpr int kEdgeNodes = 7;
const std::array<double, kEdgeNodes> &edgeNodes() {
    static const std::array<double, kEdgeNodes> s = {0, 0.5 * (1 + kG5x[0]), 0.5 * (1 + kG5x[1]), 0.5, 0.5 * (1 + kG5x[3]),
                                                     0.5 * (1 + kG5x[4]), 1};
    return s;
}

vec3 onto(const Surface &s, vec3 p) {
    for (int it = 0; it < 8; ++it) {
        vec3 n;
        const double d = s.off(p, &n);
        if (!std::isfinite(d) || la::length(n) == 0)
            return p;
        if (d < 1e-15 * std::max(1.0, la::length(p)))
            break;
        const vec3 a = p + n * d, b = p - n * d;
        p = s.off(a) <= s.off(b) ? a : b;
    }
    return p;
}

} // namespace

bool surfaceVolume(const Topo &topo, const std::vector<Surface> &marks, double &volume, std::string &why) {
    const std::size_t nt = topo.tri.size() / 3;
    if (marks.size() != nt || nt == 0) {
        why = "marks and triangles don't match";
        return false;
    }
    const double size = std::max(1.0, topo.size), tol = 1e-9 * size;
    // One fixed point (the middle of the body's box): the faces' sums are taken from it.
    vec3 lo(INFINITY, INFINITY, INFINITY), hi(-INFINITY, -INFINITY, -INFINITY);
    for (const vec3 &p : topo.pos)
        lo = la::min(lo, p), hi = la::max(hi, p);
    const vec3 o = (lo + hi) * 0.5;

    // Each surface once: triangles joined across sides where their marks are the same surface.
    std::vector<std::uint32_t> group(nt);
    for (std::size_t k = 0; k < nt; ++k)
        group[k] = std::uint32_t(k);
    const auto root = [&](std::uint32_t k) {
        while (group[k] != k)
            k = group[k] = group[group[k]];
        return k;
    };
    const auto other = [&](std::size_t k, std::uint32_t a, std::uint32_t b, std::size_t &out) {
        const std::vector<std::size_t> on = topo.trianglesOn(a, b);
        if (on.size() != 2)
            return false;
        out = on[0] == k ? on[1] : on[0];
        return true;
    };
    for (std::size_t k = 0; k < nt; ++k)
        for (int j = 0; j < 3; ++j) {
            std::size_t k2 = 0;
            if (!other(k, topo.tri[3 * k + j], topo.tri[3 * k + (j + 1) % 3], k2)) {
                why = "a side with no triangle across it (not closed)";
                return false;
            }
            if (k2 > k && marks[k].same(marks[k2], tol))
                group[root(std::uint32_t(k2))] = root(std::uint32_t(k));
        }
    std::unordered_map<std::uint32_t, std::size_t> paramOf;
    std::vector<Param> params;
    for (std::size_t k = 0; k < nt; ++k) {
        const std::uint32_t r = root(std::uint32_t(k));
        if (paramOf.count(r))
            continue;
        Param p;
        if (!p.make(marks[r], why)) {
            char at[96];
            std::snprintf(at, sizeof at, " (triangle %zu at %.3f %.3f %.3f)", k, topo.pos[topo.tri[3 * k]].x, topo.pos[topo.tri[3 * k]].y,
                          topo.pos[topo.tri[3 * k]].z);
            why += at;
            return false;
        }
        paramOf.emplace(r, params.size());
        params.push_back(p);
    }

    // Each vertex's (u, v) on each surface it's on, once.
    struct UV {
        vec2 w;
        bool singular;
    };
    std::unordered_map<std::uint64_t, UV> uvs;
    const auto uvOf = [&](std::size_t param, std::uint32_t v) {
        const std::uint64_t key = std::uint64_t(v) * params.size() + param;
        if (const auto f = uvs.find(key); f != uvs.end())
            return f->second;
        UV out;
        out.w = params[param].uv(topo.pos[v], out.singular);
        uvs.emplace(key, out);
        return out;
    };

    // Points on the true edge along a border side (from the smaller vertex to the larger), at edgeNodes: each end the
    // true corner where it is one, else the vertex put on both surfaces; between, the line between those ends put on
    // both (by turns, as the true volume's edge middles).
    std::unordered_map<std::uint64_t, std::array<vec3, kEdgeNodes>> edges;
    // The nearest point on both: Newton, the smallest move that puts p on each surface's tangent plane at once (one
    // step toward each surface a turn, not a full put-on: the two meet at a shallow angle on a thread's flank and its
    // chamfer cone). Where they touch rather than cross (a round running smoothly into its side: no one line from the
    // two planes) a step onto each by turns, which is enough there: off the true edge by d, the two lie only about d
    // squared apart.
    const auto toward = [&](const Surface &sf, vec3 p, vec3 &n) {   // p's move onto sf's tangent plane
        const double d = sf.off(p, &n);
        if (!std::isfinite(d) || la::length(n) == 0)
            return vec3(NAN, NAN, NAN);
        return sf.off(p + n * d) <= sf.off(p - n * d) ? n * d : n * -d;
    };
    // Where two surfaces touch along the edge (a round running smoothly into its side), the gap between them grows as
    // the square of the distance across from it, and never changes side: the point on s1 whose gap to s2 is least,
    // found along the line across the edge (`along` its direction) by a parabola through three gaps, by turns.
    // How near both an edge's point must lie: a hair, or a spline patch's own gap (OpenCascade's tolerance on its
    // edges: Fillet's corner patch meets the rounds beside it within its approximation).
    const auto meet = [&](const Surface &a, const Surface &b) {
        double m = tol;
        for (const Surface *s : {&a, &b})
            if (s->kind == Surface::Spline && s->spline)
                m = std::max(m, 2 * s->spline->gap);
        return m;
    };
    const auto touching = [&](const Surface &first, const Surface &second, vec3 p, vec3 along, bool &ok) {
        // Slid along the quicker of the two to put a point on (a plane, before a round along a sketch curve).
        const bool swap = second.kind == Surface::Plane && first.kind != Surface::Plane;
        const Surface &s1 = swap ? second : first, &s2 = swap ? first : second;
        p = onto(s1, p);
        vec3 n1;
        s1.off(p, &n1);
        const vec3 across = la::cross(n1, along);
        if (!(la::length(across) > 0)) {
            ok = false;
            return p;
        }
        const vec3 w = la::normalize(across);
        double h = 1e-3 * size;
        for (int it = 0; it < 40 && h > 1e-13 * size; ++it) {
            const double gm = s2.off(onto(s1, p - w * h)), g0 = s2.off(p), gp = s2.off(onto(s1, p + w * h));
            const double a = (gp + gm - 2 * g0) / (2 * h * h), b = (gp - gm) / (2 * h);
            if (!(a > 0))
                break;
            const double x = std::clamp(-b / (2 * a), -4 * h, 4 * h);
            p = onto(s1, p + w * x);
            if (std::abs(x) < 1e-10 * size)   // settled: its gap now about x squared
                break;
            h = std::max(std::abs(x), 1e-3 * h);
        }
        ok = s1.off(p) <= meet(s1, s2) && s2.off(p) <= meet(s1, s2);
        return p;
    };
    const auto onBoth = [&](const Surface &s1, const Surface &s2, vec3 p, bool &ok) {
        for (int it = 0; it < 40; ++it) {
            vec3 n1, n2;
            const vec3 f1 = toward(s1, p, n1), f2 = toward(s2, p, n2);
            const double d1 = la::dot(f1, n1), d2 = la::dot(f2, n2), c = la::dot(n1, n2), det = 1 - c * c;
            if (!std::isfinite(d1) || !std::isfinite(d2))
                break;
            if (std::abs(d1) <= 1e-13 * size && std::abs(d2) <= 1e-13 * size)
                break;
            if (det > 1e-6) {
                const double al = (d1 - c * d2) / det, be = (d2 - c * d1) / det;
                p = p + n1 * al + n2 * be;
            } else {
                p = p + f1;
                vec3 m;
                p = p + toward(s2, p, m);
            }
        }
        ok = s1.off(p) <= meet(s1, s2) && s2.off(p) <= meet(s1, s2);
        return p;
    };
    const auto edgeOf = [&](std::uint32_t a, std::uint32_t b, std::size_t ka, std::size_t kb, std::array<vec3, kEdgeNodes> &out) {
        const std::uint32_t lo2 = std::min(a, b), hi2 = std::max(a, b);
        const std::uint64_t key = std::uint64_t(lo2) << 32 | hi2;
        auto f = edges.find(key);
        if (f == edges.end()) {
            const Surface &s1 = marks[std::min(ka, kb)], &s2 = marks[std::max(ka, kb)];
            std::array<vec3, kEdgeNodes> pts;
            bool ok = true;
            // Touching or crossing: the two surfaces' normals at the side's first point.
            vec3 n1, n2;
            s1.off(topo.pos[lo2], &n1), s2.off(topo.pos[lo2], &n2);
            const double cs = la::dot(n1, n2);
            const bool touch = 1 - cs * cs < 1e-4;   // within about half a degree
            const vec3 dir = topo.pos[hi2] - topo.pos[lo2];
            // A Blend corner and a plane along one of the corner patch's edges: that straight edge itself (the surface
            // is flat on the patch there, and the bevel beside it holds the line).
            bool rim = false;
            {
                const Surface &bl = s1.kind == Surface::Blend ? s1 : s2, &pl = s1.kind == Surface::Blend ? s2 : s1;
                if (bl.kind == Surface::Blend && pl.kind == Surface::Plane && bl.blend) {
                    const omamake::blend::Patch &pt = *bl.blend;
                    const double tol = 1e-7 * std::max(1.0, pt.size);
                    const vec3 po(pt.o[0], pt.o[1], pt.o[2]), pn(pt.n[0], pt.n[1], pt.n[2]), pu(pt.u[0], pt.u[1], pt.u[2]), pv(pt.v[0], pt.v[1], pt.v[2]);
                    for (const auto &e : pt.edge) {
                        bool both = true;
                        for (const vec3 &q : {topo.pos[lo2], topo.pos[hi2]}) {
                            const vec3 w = q - po;
                            both = both && std::abs(la::dot(w, pn)) <= tol && std::abs(e[0] * la::dot(w, pu) + e[1] * la::dot(w, pv) + e[2]) <= tol
                                && std::abs(la::dot(q - pl.c, la::normalize(pl.d))) <= tol;
                        }
                        rim = rim || both;
                    }
                }
            }
            const auto put = [&](vec3 p, bool &fine) {
                if (rim) {
                    fine = true;
                    return p;
                }
                if (s1.kind == Surface::Spline || s2.kind == Surface::Spline) {
                    // A spline patch's edge (Fillet's corner, OpenCascade's): the point put on the patch, which meets
                    // the face beside within its own approximation (OpenCascade's tolerance on its edges) or, where
                    // the two touch (the patch runs smoothly into a round or a face), within the facets' own reach
                    // of it (0.2 % of the patch: off the true edge by d, the two lie only about d squared apart).
                    const Surface &sp = s1.kind == Surface::Spline ? s1 : s2, &other = s1.kind == Surface::Spline ? s2 : s1;
                    const vec3 q = onto(sp, p);
                    fine = sp.spline && other.off(q) <= std::max(meet(s1, s2), 2e-3 * sp.spline->size);
                    return q;
                }
                return touch ? touching(s1, s2, p, dir, fine) : onBoth(s1, s2, p, fine);
            };
            const auto end = [&](std::uint32_t v) {
                if (const auto c = topo.corner.find(v); c != topo.corner.end())
                    return c->second;
                bool fine = false;
                const vec3 p = put(topo.pos[v], fine);
                ok = ok && fine;
                return p;
            };
            const vec3 e0 = end(lo2), e1 = end(hi2);
            for (int i = 0; i < kEdgeNodes; ++i) {
                const double s = edgeNodes()[std::size_t(i)];
                bool fine = true;
                const bool straight = (s1.kind == Surface::Plane && s2.kind == Surface::Plane) || rim;   // two planes meet on a line
                pts[std::size_t(i)] = i == 0 ? e0 : i == kEdgeNodes - 1 ? e1 : straight ? e0 + (e1 - e0) * s : put(e0 + (e1 - e0) * s, fine);
                ok = ok && fine;
            }
            if (!ok)
                return false;
            f = edges.emplace(key, pts).first;
        }
        out = f->second;
        if (a > b)
            std::reverse(out.begin(), out.end());
        return true;
    };

    // The derivative of the edge's u along it at each Gauss node (the polynomial through all 7 nodes).
    const auto &sn = edgeNodes();
    std::array<std::array<double, kEdgeNodes>, kEdgeNodes> diff{};   // diff[i][j]: d l_j / ds at node i
    for (int i = 0; i < kEdgeNodes; ++i)
        for (int j = 0; j < kEdgeNodes; ++j) {
            double sum = 0;
            for (int m = 0; m < kEdgeNodes; ++m) {
                if (m == j)
                    continue;
                double prod = 1 / (sn[j] - sn[m]);
                for (int q = 0; q < kEdgeNodes; ++q)
                    if (q != j && q != m)
                        prod *= (sn[i] - sn[q]) / (sn[j] - sn[q]);
                sum += prod;
            }
            diff[i][j] = sum;
        }

    double flux = 0;
    for (std::size_t k = 0; k < nt; ++k) {
        const std::size_t pi = paramOf.at(root(std::uint32_t(k)));
        const Param &P = params[pi];
        const std::uint32_t v[3] = {topo.tri[3 * k], topo.tri[3 * k + 1], topo.tri[3 * k + 2]};
        UV w[3] = {uvOf(pi, v[0]), uvOf(pi, v[1]), uvOf(pi, v[2])};
        int singular = 0, first = -1;
        for (int j = 0; j < 3; ++j)
            if (w[j].singular)
                ++singular;
            else if (first < 0)
                first = j;
        if (singular > 1) {
            why = "a triangle with two corners on its surface's axis";
            return false;
        }
        // Its corners in (u, v), each moved by whole turns to sit by the first; a corner on the axis (a cone's tip, a
        // sphere's pole) is the stretch of the axis line between its neighbours' turns there.
        for (int j = 0; j < 3; ++j)
            if (!w[j].singular)
                w[j].w = P.near(w[j].w, w[first].w);
        std::vector<vec2> poly;
        for (int j = 0; j < 3; ++j) {
            if (!w[j].singular) {
                poly.push_back(w[j].w);
                continue;
            }
            const vec2 prev = w[(j + 2) % 3].w, next = w[(j + 1) % 3].w;
            const double at = P.periodV > 0 ? P.near(w[j].w, prev).y : w[j].w.y;
            poly.push_back(vec2(prev.x, at));
            poly.push_back(vec2(next.x, at));
        }
        for (std::size_t i = 1; i + 1 < poly.size(); ++i)
            flux += overTriangle(P, poly[0], poly[i], poly[i + 1], o);

        // Border sides: the strip between the side carried onto this surface and the true edge.
        for (int j = 0; j < 3; ++j) {
            const std::uint32_t a = v[j], b = v[(j + 1) % 3];
            std::size_t k2 = 0;
            other(k, a, b, k2);
            if (root(std::uint32_t(k2)) == root(std::uint32_t(k)))
                continue;
            std::array<vec3, kEdgeNodes> pts;
            if (!edgeOf(a, b, k, k2, pts)) {
                char at[160];
                std::snprintf(at, sizeof at, "the edge between a %s and a %s near (%.3f %.3f %.3f) couldn't be put on both", marks[k].name(),
                              marks[k2].name(), topo.pos[a].x, topo.pos[a].y, topo.pos[a].z);
                why = at;
                return false;
            }
            // The edge in (u, v), each point by the one before; a point on the axis takes its neighbour's u.
            std::array<vec2, kEdgeNodes> ew;
            std::array<bool, kEdgeNodes> sing{};
            for (int i = 0; i < kEdgeNodes; ++i)
                ew[std::size_t(i)] = P.uv(pts[std::size_t(i)], sing[std::size_t(i)]);
            const vec2 wa = w[j].w, wb = w[(j + 1) % 3].w;
            vec2 ref = w[j].singular ? w[(j + 1) % 3].w : wa;
            for (int i = 0; i < kEdgeNodes; ++i) {
                if (!sing[std::size_t(i)])
                    ref = ew[std::size_t(i)] = P.near(ew[std::size_t(i)], ref);
            }
            for (int i = 0; i < kEdgeNodes; ++i)
                if (sing[std::size_t(i)]) {
                    int n = i;   // the nearest point along it that isn't on the axis
                    for (int d = 1; d < kEdgeNodes && (n == i); ++d) {
                        if (i - d >= 0 && !sing[std::size_t(i - d)])
                            n = i - d;
                        else if (i + d < kEdgeNodes && !sing[std::size_t(i + d)])
                            n = i + d;
                    }
                    if (n == i) {
                        why = "an edge lying on its surface's axis";
                        return false;
                    }
                    const double vv = P.periodV > 0 ? P.near(ew[std::size_t(i)], ew[std::size_t(n)]).y : ew[std::size_t(i)].y;
                    ew[std::size_t(i)] = vec2(ew[std::size_t(n)].x, vv);
                }
            // The side's own ends as the triangle has them (a corner on the axis: where its stretch of the axis meets
            // this side, the other corner's u).
            const int jb = (j + 1) % 3;
            const vec2 sa2 = w[j].singular ? vec2(w[jb].w.x, w[j].w.y) : wa;
            const vec2 sb2 = w[jb].singular ? vec2(w[j].w.x, w[jb].w.y) : wb;
            // Ends moved by whole turns to sit by the edge's (the triangle's own corners, so the same pieces).
            const vec2 ea = ew[0], eb = ew[kEdgeNodes - 1];
            const double v0 = sa2.y;
            // -(the curve from the side's start to its end) - (the side back): the strip, signed as the face.
            double curve = alongLine(P, sa2, ea, v0, o) + alongLine(P, eb, sb2, v0, o);
            for (int i = 1; i < kEdgeNodes - 1; ++i) {
                double du = 0;
                for (int m = 0; m < kEdgeNodes; ++m)
                    du += diff[std::size_t(i)][std::size_t(m)] * ew[std::size_t(m)].x;
                curve += 0.5 * kG5w[i - 1] * P.G(ew[std::size_t(i)], v0, o) * du;
            }
            flux -= curve + alongLine(P, sb2, sa2, v0, o);
        }
    }
    volume = flux / 3;
    return std::isfinite(volume);
}

} // namespace omamake::lite
