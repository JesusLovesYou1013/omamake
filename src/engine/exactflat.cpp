#include "engine/exactflat.h"

#include <algorithm>
#include <cmath>

namespace omamake {
namespace {

struct V { double x, y, z; };
V of(const double p[3]) { return {p[0], p[1], p[2]}; }
V operator-(V a, V b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
V operator+(V a, V b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
V operator*(V a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double dot(V a, V b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
V cross(V a, V b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double len(V a) { return std::sqrt(dot(a, a)); }
V unit(V a) { const double l = len(a); return l > 0 ? a * (1 / l) : a; }

// Turned anticlockwise from `from` to `x`, in [0, 2 pi).
double turn(double from, double x) {
    double t = std::fmod(x - from, 2 * M_PI);
    return t < 0 ? t + 2 * M_PI : t;
}

} // namespace

bool flatOfCurve(const ExactCurve &e, const double mid[3], const Placement &plane, std::vector<FlatPiece> &out) {
    const V o = of(plane.origin), x = of(plane.x), y = of(plane.y), n = unit(cross(x, y));
    const auto flat = [&](V p) { return Point2{dot(p - o, x), dot(p - o, y)}; };
    const double scale = std::max({1.0, len(of(e.a) - o), len(of(e.c) - o), e.r});
    const double eps = 1e-12 * scale;
    if (e.kind == ExactCurve::Line) {
        FlatPiece f;
        f.a = flat(of(e.a));
        f.b = flat(of(e.b));
        f.kind = std::hypot(f.a.x - f.b.x, f.a.y - f.b.y) <= eps ? FlatPiece::Point : FlatPiece::Line;
        out.push_back(f);
        return true;
    }
    if (e.kind != ExactCurve::Circle || !(e.r > 0))
        return false;
    const V c = of(e.c), d = unit(of(e.d));
    const double along = dot(d, n);
    if (std::abs(along) >= 1 - 1e-12) {
        // Seen down its axis: the circle itself, its centre and radius exact.
        FlatPiece f;
        f.c = flat(c);
        if (e.closed) {
            f.kind = FlatPiece::Circle;
            f.a = f.b = {f.c.x + e.r, f.c.y};
            out.push_back(f);
            return true;
        }
        Point2 a = flat(of(e.a)), b = flat(of(e.b));
        const Point2 m = flat(of(mid));
        const auto angle = [&](Point2 p) { return std::atan2(p.y - f.c.y, p.x - f.c.x); };
        // Anticlockwise from a to b in the sketch passes mid, or it runs the other way round.
        if (turn(angle(a), angle(m)) > turn(angle(a), angle(b)))
            std::swap(a, b);
        // The ends on the circle exactly (the curve's own ends lie on it to the engine's precision).
        const auto onRim = [&](Point2 p) { const double t = angle(p); return Point2{f.c.x + e.r * std::cos(t), f.c.y + e.r * std::sin(t)}; };
        f.kind = FlatPiece::Arc;
        f.a = onRim(a);
        f.b = onRim(b);
        out.push_back(f);
        return true;
    }
    if (std::abs(along) <= 1e-12) {
        // Seen edge on: the stretch of the line through its centre it covers, ends to the furthest points reached.
        const V e1 = unit(cross(d, n)), e2 = cross(d, e1);   // e1 lies in the sketch's plane, e2 along its normal
        const auto angle = [&](V p) { const V q = p - c; return std::atan2(dot(q, e2), dot(q, e1)); };
        double lo = -e.r, hi = e.r;
        if (!e.closed) {
            const double ta = angle(of(e.a)), tb = angle(of(e.b)), tm = angle(of(mid));
            double from = ta, sweep = turn(ta, tb);
            if (turn(ta, tm) > sweep)
                from = tb, sweep = turn(tb, ta);
            lo = hi = e.r * std::cos(from);
            const double to = e.r * std::cos(from + sweep);
            lo = std::min(lo, to), hi = std::max(hi, to);
            if (turn(from, 0) <= sweep)
                hi = e.r;
            if (turn(from, M_PI) <= sweep)
                lo = -e.r;
        }
        FlatPiece f;
        f.kind = FlatPiece::Line;
        f.a = flat(c + e1 * lo);
        f.b = flat(c + e1 * hi);
        out.push_back(f);
        return true;
    }
    return false;
}

std::vector<FlatPiece> joinedLines(const std::vector<FlatPiece> &straight, double eps) {
    std::vector<FlatPiece> out;
    std::vector<bool> used(straight.size(), false);
    for (std::size_t i = 0; i < straight.size(); ++i) {
        if (used[i])
            continue;
        const Point2 a = straight[i].a, b = straight[i].b;
        const double l = std::hypot(b.x - a.x, b.y - a.y);
        if (l <= eps)
            continue;
        const double ux = (b.x - a.x) / l, uy = (b.y - a.y) / l;
        const auto along = [&](Point2 p) { return (p.x - a.x) * ux + (p.y - a.y) * uy; };
        const auto off = [&](Point2 p) { return std::abs((p.x - a.x) * uy - (p.y - a.y) * ux); };
        double lo = 0, hi = l;
        for (bool grew = true; grew;) {
            grew = false;
            for (std::size_t j = i + 1; j < straight.size(); ++j) {
                if (used[j] || off(straight[j].a) > eps || off(straight[j].b) > eps)
                    continue;
                const double s = along(straight[j].a), t = along(straight[j].b);
                if (std::max(s, t) < lo - eps || std::min(s, t) > hi + eps)
                    continue;
                lo = std::min({lo, s, t}), hi = std::max({hi, s, t});
                used[j] = grew = true;
            }
        }
        FlatPiece f;
        f.kind = FlatPiece::Line;
        f.a = {a.x + ux * lo, a.y + uy * lo};
        f.b = {a.x + ux * hi, a.y + uy * hi};
        out.push_back(f);
    }
    return out;
}

} // namespace omamake
