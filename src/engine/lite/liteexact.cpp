#include "engine/lite/liteexact.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>

namespace omamake::lite {
namespace {

using V = std::array<double, 3>;

V at(const std::vector<float> &xyz, std::size_t i) {
    return {xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]};
}
V sub(const V &a, const V &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
double dot(const V &a, const V &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double gap2(const V &a, const V &b) { const V d = sub(a, b); return dot(d, d); }

// Squared distance from p to the triangle abc (the closest point found by the region p falls in: Ericson, Real-Time
// Collision Detection, 5.1.5).
double toTriangle2(const V &p, const V &a, const V &b, const V &c) {
    const V ab = sub(b, a), ac = sub(c, a), ap = sub(p, a);
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0 && d2 <= 0)
        return gap2(p, a);
    const V bp = sub(p, b);
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0 && d4 <= d3)
        return gap2(p, b);
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        const double v = d1 / (d1 - d3);
        return gap2(p, {a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]});
    }
    const V cp = sub(p, c);
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0 && d5 <= d6)
        return gap2(p, c);
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        const double w = d2 / (d2 - d6);
        return gap2(p, {a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]});
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
        const double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return gap2(p, {b[0] + w * (c[0] - b[0]), b[1] + w * (c[1] - b[1]), b[2] + w * (c[2] - b[2])});
    }
    const double den = 1 / (va + vb + vc), v = vb * den, w = vc * den;
    return gap2(p, {a[0] + ab[0] * v + ac[0] * w, a[1] + ab[1] * v + ac[1] * w, a[2] + ab[2] * v + ac[2] * w});
}

double toSegment2(const V &p, const V &a, const V &b) {
    const V ab = sub(b, a);
    const double len2 = dot(ab, ab);
    const double t = len2 > 0 ? std::clamp(dot(sub(p, a), ab) / len2, 0.0, 1.0) : 0.0;
    return gap2(p, {a[0] + t * ab[0], a[1] + t * ab[1], a[2] + t * ab[2]});
}

double toLine2(const V &p, const std::vector<float> &line) {
    const std::size_t n = line.size() / 3;
    if (n == 1)
        return gap2(p, at(line, 0));
    double best = std::numeric_limits<double>::infinity();
    for (std::size_t i = 1; i < n; ++i)
        best = std::min(best, toSegment2(p, at(line, i - 1), at(line, i)));
    return best;
}

// A face's triangles, and up to `most` points spread over it to test: each triangle's middle, every so many.
std::vector<std::size_t> trianglesOf(const Mesh &m, int face) {
    std::vector<std::size_t> out;
    for (std::size_t t = 0; t < m.triangleFace.size(); ++t)
        if (int(m.triangleFace[t]) == face)
            out.push_back(t);
    return out;
}
V middle(const Mesh &m, std::size_t t) {
    const V a = at(m.positions, m.indices[t * 3]), b = at(m.positions, m.indices[t * 3 + 1]), c = at(m.positions, m.indices[t * 3 + 2]);
    return {(a[0] + b[0] + c[0]) / 3, (a[1] + b[1] + c[1]) / 3, (a[2] + b[2] + c[2]) / 3};
}
std::vector<V> samples(const Mesh &m, const std::vector<std::size_t> &tris, std::size_t most) {
    std::vector<V> out;
    const std::size_t step = std::max<std::size_t>(1, tris.size() / most);
    for (std::size_t i = 0; i < tris.size(); i += step)
        out.push_back(middle(m, tris[i]));
    return out;
}
// The farthest any of the points lies from the triangles.
double farthest2(const std::vector<V> &points, const Mesh &m, const std::vector<std::size_t> &tris) {
    double worst = 0;
    for (const V &p : points) {
        double best = std::numeric_limits<double>::infinity();
        for (const std::size_t t : tris) {
            best = std::min(best, toTriangle2(p, at(m.positions, m.indices[t * 3]), at(m.positions, m.indices[t * 3 + 1]),
                                              at(m.positions, m.indices[t * 3 + 2])));
            if (best <= worst)
                break;      // can't raise the worst
        }
        worst = std::max(worst, best);
    }
    return worst;
}

} // namespace

double matchTolerance(const Mesh &exact) {
    const double size = std::hypot(std::hypot(exact.max[0] - exact.min[0], exact.max[1] - exact.min[1]), exact.max[2] - exact.min[2]);
    return std::max(0.02, size * 2e-4);
}

int matchFace(const Mesh &lite, int face, const Mesh &exact, double tol) {
    const std::vector<std::size_t> mine = trianglesOf(lite, face);
    if (mine.empty())
        return -1;
    const std::vector<V> probe = samples(lite, mine, 24);
    // Each exact face: the farthest Lite's points lie from it. The nearest one, if Lite's face lies on it all over.
    std::vector<double> worst(exact.faceCount, 0);
    std::vector<double> best(exact.faceCount);
    for (const V &p : probe) {
        std::fill(best.begin(), best.end(), std::numeric_limits<double>::infinity());
        for (std::size_t t = 0; t < exact.triangleFace.size(); ++t) {
            double &b = best[exact.triangleFace[t]];
            b = std::min(b, toTriangle2(p, at(exact.positions, exact.indices[t * 3]), at(exact.positions, exact.indices[t * 3 + 1]),
                                        at(exact.positions, exact.indices[t * 3 + 2])));
        }
        for (std::size_t f = 0; f < worst.size(); ++f)
            worst[f] = std::max(worst[f], best[f]);
    }
    const double tol2 = tol * tol;
    std::vector<std::size_t> order(worst.size());
    for (std::size_t f = 0; f < order.size(); ++f)
        order[f] = f;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return worst[a] < worst[b]; });
    // The other way too: the exact face lies all over on Lite's (not a bigger face Lite's is only part of).
    for (const std::size_t f : order) {
        if (worst[f] > tol2)
            break;
        const std::vector<std::size_t> theirs = trianglesOf(exact, int(f));
        if (farthest2(samples(exact, theirs, 24), lite, mine) <= tol2)
            return int(f);
    }
    return -1;
}

std::vector<int> matchEdges(const Mesh &lite, int edge, const Mesh &exact, double tol) {
    if (edge < 0 || std::size_t(edge) >= lite.edges.size())
        return {};
    const std::vector<float> &mine = lite.edges[std::size_t(edge)];
    if (mine.empty())
        return {};
    const double tol2 = tol * tol;
    double lo[3], hi[3];
    for (int k = 0; k < 3; ++k) {
        lo[k] = hi[k] = mine[std::size_t(k)];
        for (std::size_t i = 0; i < mine.size() / 3; ++i) {
            lo[k] = std::min(lo[k], double(mine[i * 3 + k]));
            hi[k] = std::max(hi[k], double(mine[i * 3 + k]));
        }
    }
    std::vector<int> found;
    for (std::size_t e = 0; e < exact.edges.size(); ++e) {
        const std::vector<float> &theirs = exact.edges[e];
        bool on = !theirs.empty();
        for (std::size_t i = 0; on && i < theirs.size() / 3; ++i) {
            const V p = at(theirs, i);
            for (int k = 0; on && k < 3; ++k)
                on = p[k] >= lo[k] - tol && p[k] <= hi[k] + tol;
            on = on && toLine2(p, mine) <= tol2;
        }
        // An exact edge of one point (seen only from its ends) on a longer Lite edge isn't it.
        if (on && (theirs.size() > 3 || mine.size() == 3))
            found.push_back(int(e));
    }
    // Lite's edge all covered by them.
    for (std::size_t i = 0; i < mine.size() / 3; ++i) {
        const V p = at(mine, i);
        bool covered = false;
        for (const int e : found)
            covered = covered || toLine2(p, exact.edges[std::size_t(e)]) <= tol2;
        if (!covered)
            return {};
    }
    return found;
}

int matchCorner(const Mesh &lite, int corner, const Mesh &exact, double tol) {
    if (corner < 0 || std::size_t(corner) >= lite.points.size() / 3)
        return -1;
    const V p = at(lite.points, std::size_t(corner));
    int best = -1;
    double nearest = tol * tol;
    for (std::size_t i = 0; i < exact.points.size() / 3; ++i)
        if (const double d = gap2(p, at(exact.points, i)); d <= nearest) {
            nearest = d;
            best = int(i);
        }
    return best;
}

namespace {

double gap(const Point2 &a, const Point2 &b) { return std::hypot(a.x - b.x, a.y - b.y); }

// The circle through three points; false when they lie in a line.
bool circle3(const Point2 &a, const Point2 &b, const Point2 &c, Point2 &centre) {
    const double bx = b.x - a.x, by = b.y - a.y, cx = c.x - a.x, cy = c.y - a.y;
    const double d = 2 * (bx * cy - by * cx);
    if (std::abs(d) < 1e-300)
        return false;
    const double b2 = bx * bx + by * by, c2 = cx * cx + cy * cy;
    centre = {a.x + (cy * b2 - by * c2) / d, a.y + (bx * c2 - cx * b2) / d};
    return std::isfinite(centre.x) && std::isfinite(centre.y);
}

// From i, the farthest j with every point between on the line i..j.
std::size_t lineRun(const std::vector<Point2> &p, std::size_t i, std::size_t last, double eps) {
    std::size_t j = i + 1;
    while (j + 1 <= last) {
        const Point2 &a = p[i], &b = p[j + 1];
        const double l = gap(a, b);
        bool on = l > 0;
        for (std::size_t k = i + 1; on && k <= j; ++k)
            on = std::abs((b.x - a.x) * (p[k].y - a.y) - (b.y - a.y) * (p[k].x - a.x)) / l <= eps;
        if (!on)
            break;
        ++j;
    }
    return j;
}

// From i, the farthest j (at least i + 3) with every point between on one circle, running one way round; 0 if none.
std::size_t arcRun(const std::vector<Point2> &p, std::size_t i, std::size_t last, double eps, double most, Point2 &centre, double &radius) {
    std::size_t best = 0;
    for (std::size_t j = i + 3; j <= last; ++j) {
        Point2 c;
        if (!circle3(p[i], p[(i + j) / 2], p[j], c))
            break;
        const double r = gap(p[i], c);
        bool on = r <= most;
        double turned = 0;
        int way = 0;
        for (std::size_t k = i; on && k <= j; ++k) {
            on = std::abs(gap(p[k], c) - r) <= eps;
            if (on && k > i) {
                const double step = std::remainder(std::atan2(p[k].y - c.y, p[k].x - c.x) - std::atan2(p[k - 1].y - c.y, p[k - 1].x - c.x), 2 * M_PI);
                const int w = step > 0 ? 1 : -1;
                on = step != 0 && (way == 0 || w == way);
                way = w;
                turned += std::abs(step);
            }
        }
        if (!on || turned > 2 * M_PI + 1e-9)
            break;
        best = j;
        centre = c;
        radius = r;
    }
    return best;
}

struct Run {
    bool round = false;
    std::size_t from = 0, to = 0;
    Point2 c;
    double r = 0;
};

std::vector<Run> runs(const std::vector<Point2> &p, double eps, double most) {
    std::vector<Run> out;
    const std::size_t last = p.size() - 1;
    for (std::size_t i = 0; i < last;) {
        Run arc;
        arc.round = true;
        arc.from = i;
        arc.to = arcRun(p, i, last, eps, most, arc.c, arc.r);
        const std::size_t line = lineRun(p, i, last, eps);
        if (arc.to > line) {
            out.push_back(arc);
            i = arc.to;
        } else {
            out.push_back({false, i, line, {}, 0});
            i = line;
        }
    }
    return out;
}

FlatPiece pieceOf(const std::vector<Point2> &p, const Run &r) {
    FlatPiece f;
    f.a = p[r.from];
    f.b = p[r.to];
    if (!r.round) {
        f.kind = FlatPiece::Line;
        return f;
    }
    f.kind = FlatPiece::Arc;
    f.c = r.c;
    // Counter-clockwise from a to b: the way its points run round, else the other way.
    const double step = std::remainder(std::atan2(p[r.from + 1].y - r.c.y, p[r.from + 1].x - r.c.x) - std::atan2(f.a.y - r.c.y, f.a.x - r.c.x), 2 * M_PI);
    if (step < 0)
        std::swap(f.a, f.b);
    return f;
}


// A clamped cubic B-spline on uniform knots (the sketch's Control Point Spline, what Heavy's Project gives for a curve)
// through a run of corners that lie on one smooth curve (owner, 2026-11-26: Lite's Project must give real curves; a
// thread's helix seen from above is one). Each corner is held to the spline at its share of the run's length; poles
// double (least squares, banded normal equations) until every corner is within `fit` and the spline half way between
// corners stays within `stray` of the flat joining them. Worked out from the first corner, so far-out coordinates keep
// their digits. False if no spline of up to one pole per corner does that.
bool splineThrough(const std::vector<Point2> &pts, double fit, double stray, std::vector<Point2> &poles) {
    const std::size_t m = pts.size();
    if (m < 4)
        return false;
    const Point2 o = pts[0];
    std::vector<Point2> p(m);
    for (std::size_t k = 0; k < m; ++k)
        p[k] = {pts[k].x - o.x, pts[k].y - o.y};
    std::vector<double> at(m, 0);
    for (std::size_t k = 1; k < m; ++k)
        at[k] = at[k - 1] + gap(p[k - 1], p[k]);
    const double total = at.back();
    if (total <= 0)
        return false;
    for (double &a : at)
        a /= total;
    std::vector<int> tries;
    for (int n = 4; n < int(m); n *= 2)
        tries.push_back(n);
    tries.push_back(int(m));
    for (const int n : tries) {
        std::vector<double> knot;
        for (int i = 0; i < 4; ++i) knot.push_back(0);
        for (int i = 1; i < n - 3; ++i) knot.push_back(double(i) / (n - 3));
        for (int i = 0; i < 4; ++i) knot.push_back(1);
        const auto basis = [&](double s, int &span, double N[4]) {
            span = std::min(n - 1, std::max(3, int(std::upper_bound(knot.begin(), knot.end(), s) - knot.begin()) - 1));
            double left[4], right[4];
            N[0] = 1;
            for (int j = 1; j <= 3; ++j) {
                left[j] = s - knot[std::size_t(span + 1 - j)];
                right[j] = knot[std::size_t(span + j)] - s;
                double saved = 0;
                for (int r = 0; r < j; ++r) {
                    const double d = right[r + 1] + left[j - r];
                    const double t = d != 0 ? N[r] / d : 0;
                    N[r] = saved + right[r + 1] * t;
                    saved = left[j - r] * t;
                }
                N[j] = saved;
            }
        };
        const Point2 start = p.front(), end = p.back();
        const int unknown = n - 2;
        std::vector<double> A(std::size_t(unknown) * 4, 0), bx(std::size_t(unknown), 0), by(std::size_t(unknown), 0);
        for (std::size_t k = 0; k < m; ++k) {
            int span;
            double N[4];
            basis(at[k], span, N);
            double rx = p[k].x, ry = p[k].y;
            for (int j = 0; j < 4; ++j) {
                const int pole = span - 3 + j;
                if (pole == 0) { rx -= N[j] * start.x; ry -= N[j] * start.y; }
                if (pole == n - 1) { rx -= N[j] * end.x; ry -= N[j] * end.y; }
            }
            for (int j = 0; j < 4; ++j) {
                const int pj = span - 3 + j - 1;
                if (pj < 0 || pj >= unknown) continue;
                bx[std::size_t(pj)] += N[j] * rx;
                by[std::size_t(pj)] += N[j] * ry;
                for (int i = j; i < 4; ++i) {
                    const int pi = span - 3 + i - 1;
                    if (pi < 0 || pi >= unknown) continue;
                    A[std::size_t(pj) * 4 + std::size_t(pi - pj)] += N[j] * N[i];
                }
            }
        }
        // Banded Cholesky (a pole no corner reaches leaves it singular: more poles than this run can hold).
        std::vector<double> L(std::size_t(unknown) * 4, 0);
        bool ok = true;
        for (int i = 0; i < unknown && ok; ++i)
            for (int j = std::max(0, i - 3); j <= i; ++j) {
                double sum = A[std::size_t(j) * 4 + std::size_t(i - j)];
                for (int k = std::max(0, i - 3); k < j; ++k)
                    sum -= L[std::size_t(i) * 4 + std::size_t(i - k)] * L[std::size_t(j) * 4 + std::size_t(j - k)];
                if (i == j) {
                    if (sum <= 1e-14) { ok = false; break; }
                    L[std::size_t(i) * 4] = std::sqrt(sum);
                } else {
                    L[std::size_t(i) * 4 + std::size_t(i - j)] = sum / L[std::size_t(j) * 4];
                }
            }
        if (!ok)
            continue;
        const auto solve = [&](std::vector<double> b) {
            for (int i = 0; i < unknown; ++i) {
                for (int k = std::max(0, i - 3); k < i; ++k) b[std::size_t(i)] -= L[std::size_t(i) * 4 + std::size_t(i - k)] * b[std::size_t(k)];
                b[std::size_t(i)] /= L[std::size_t(i) * 4];
            }
            for (int i = unknown - 1; i >= 0; --i) {
                for (int k = i + 1; k <= std::min(unknown - 1, i + 3); ++k) b[std::size_t(i)] -= L[std::size_t(k) * 4 + std::size_t(k - i)] * b[std::size_t(k)];
                b[std::size_t(i)] /= L[std::size_t(i) * 4];
            }
            return b;
        };
        const std::vector<double> x = solve(bx), y = solve(by);
        std::vector<Point2> q(static_cast<std::size_t>(n));
        q.front() = start;
        q.back() = end;
        for (int i = 0; i < unknown; ++i)
            q[std::size_t(i + 1)] = {x[std::size_t(i)], y[std::size_t(i)]};
        const auto on = [&](double s) {
            int span;
            double N[4];
            basis(s, span, N);
            Point2 r{0, 0};
            for (int j = 0; j < 4; ++j) {
                r.x += N[j] * q[std::size_t(span - 3 + j)].x;
                r.y += N[j] * q[std::size_t(span - 3 + j)].y;
            }
            return r;
        };
        bool good = true;
        for (std::size_t k = 0; good && k < m; ++k)
            good = gap(on(at[k]), p[k]) <= fit;
        for (std::size_t k = 0; good && k + 1 < m; ++k) {
            const Point2 h = on((at[k] + at[k + 1]) / 2), &a = p[k], &b = p[k + 1];
            const double l = gap(a, b);
            good = l <= 0 || std::abs((b.x - a.x) * (h.y - a.y) - (b.y - a.y) * (h.x - a.x)) / l <= stray;
        }
        if (!good)
            continue;
        for (Point2 &r : q)
            r = {r.x + o.x, r.y + o.y};
        q.front() = pts.front();
        q.back() = pts.back();
        poles = std::move(q);
        return true;
    }
    return false;
}

} // namespace

std::vector<FlatPiece> flatPieces(std::vector<Point2> pts, bool closed, double eps, double most, int *smooth, double curves) {
    std::vector<FlatPiece> out;
    if (smooth)
        *smooth = 0;
    // Points on top of each other once.
    std::vector<Point2> p;
    for (const Point2 &q : pts)
        if (p.empty() || gap(p.back(), q) > 1e-9)
            p.push_back(q);
    if (closed && p.size() > 1 && gap(p.front(), p.back()) <= 1e-9)
        p.pop_back();
    if (p.empty())
        return out;
    if (p.size() == 1) {
        FlatPiece f;
        f.kind = FlatPiece::Point;
        f.a = p[0];
        return {f};
    }
    // All on one line (an edge or a loop seen edge on): the line between the two farthest apart.
    {
        std::size_t a = 0, b = 0;
        double far = -1;
        for (std::size_t k = 0; k < p.size(); ++k)
            if (const double d = gap(p[0], p[k]); d > far) { far = d; a = k; }
        far = -1;
        for (std::size_t k = 0; k < p.size(); ++k)
            if (const double d = gap(p[a], p[k]); d > far) { far = d; b = k; }
        bool straight = far > 0;
        for (std::size_t k = 0; straight && k < p.size(); ++k)
            straight = std::abs((p[b].x - p[a].x) * (p[k].y - p[a].y) - (p[b].y - p[a].y) * (p[k].x - p[a].x)) / far <= eps;
        if (straight && (closed || (a == 0 && b == p.size() - 1) || (b == 0 && a == p.size() - 1))) {
            FlatPiece f;
            f.a = p[closed ? a : 0];
            f.b = p[closed ? b : p.size() - 1];
            return {f};
        }
        if (far <= eps) {
            FlatPiece f;
            f.kind = FlatPiece::Point;
            f.a = p[0];
            return {f};
        }
    }
    if (closed) {
        // One whole circle.
        if (p.size() >= 6) {
            Point2 c;
            if (circle3(p[0], p[p.size() / 3], p[2 * p.size() / 3], c)) {
                const double r = gap(p[0], c);
                bool on = r <= most;
                for (std::size_t k = 0; on && k < p.size(); ++k)
                    on = std::abs(gap(p[k], c) - r) <= eps;
                if (on) {
                    FlatPiece f;
                    f.kind = FlatPiece::Circle;
                    f.a = p[0];
                    f.b = p[0];
                    f.c = c;
                    return {f};
                }
            }
        }
        // Start where the longest piece read from the first point ends: a true change of curve.
        std::vector<Point2> q = p;
        q.push_back(p[0]);
        const std::vector<Run> first = runs(q, eps, most);
        std::size_t start = 0, longest = 0;
        for (const Run &r : first)
            if (r.to - r.from > longest) { longest = r.to - r.from; start = r.to % p.size(); }
        std::rotate(p.begin(), p.begin() + long(start), p.end());
        p.push_back(p[0]);
    }
    std::vector<Run> found = runs(p, eps, most);
    // A loop's last piece and its first, when one line or circle, are one.
    if (closed && found.size() > 1) {
        const Run &a = found.back(), &b = found.front();
        bool one = false;
        if (a.round && b.round)
            one = gap(a.c, b.c) <= eps && std::abs(a.r - b.r) <= eps;
        else if (!a.round && !b.round) {
            const Point2 &s = p[a.from], &e = p[b.to];
            const double l = gap(s, e);
            one = l > 0 && std::abs((e.x - s.x) * (p[a.to].y - s.y) - (e.y - s.y) * (p[a.to].x - s.x)) / l <= eps;
        }
        if (one) {
            // Rotate so they join up: the loop read again from the last piece's start.
            std::vector<Point2> q(p.begin() + long(a.from), p.end() - 1);
            q.insert(q.end(), p.begin(), p.begin() + long(a.from));
            q.push_back(q[0]);
            p = std::move(q);
            found = runs(p, eps, most);
        }
    }
    int gentle = 0, smoothRuns = 0;
    for (std::size_t k = 0; k < found.size(); ++k) {
        out.push_back(pieceOf(p, found[k]));
        // Short flats bending gently one after another: a curve none of these fit.
        bool soft = !found[k].round && found[k].to == found[k].from + 1 && k > 0 && !found[k - 1].round
                    && found[k - 1].to == found[k - 1].from + 1;
        if (soft) {
            const Point2 &a = p[found[k - 1].from], &b = p[found[k].from], &c = p[found[k].to];
            const double turn = std::abs(std::remainder(std::atan2(c.y - b.y, c.x - b.x) - std::atan2(b.y - a.y, b.x - a.x), 2 * M_PI));
            soft = turn < 30 * M_PI / 180;
        }
        gentle = soft ? gentle + 1 : 0;
        if (gentle == 2)
            ++smoothRuns;
    }
    if (smooth)
        *smooth = smoothRuns;
    if (curves <= 0 || smoothRuns == 0)
        return out;
    // `curves`: each such run of gentle short flats (3 or more) is one spline through its corners instead.
    std::vector<FlatPiece> kept;
    for (std::size_t k = 0; k < found.size();) {
        std::size_t e = k;
        const auto single = [&](std::size_t i) { return !found[i].round && found[i].to == found[i].from + 1; };
        // At most a quarter turn per spline: a thread's helix seen from above goes round many times, and one spline
        // round all of it is a curve crossing itself that a sketch's profiles can't read (Heavy's come in short pieces too).
        double turned = 0;
        if (single(k))
            while (e + 1 < found.size() && single(e + 1)) {
                const Point2 &a = p[found[e].from], &b = p[found[e + 1].from], &c = p[found[e + 1].to];
                const double turn = std::abs(std::remainder(std::atan2(c.y - b.y, c.x - b.x) - std::atan2(b.y - a.y, b.x - a.x), 2 * M_PI));
                if (turn >= 30 * M_PI / 180 || turned + turn > M_PI / 2)
                    break;
                turned += turn;
                ++e;
            }
        std::vector<Point2> poles;
        if (e >= k + 2 && splineThrough(std::vector<Point2>(p.begin() + long(found[k].from), p.begin() + long(found[e].to) + 1), kProjectFit, curves, poles)) {
            FlatPiece f;
            f.kind = FlatPiece::Spline;
            f.a = poles.front();
            f.b = poles.back();
            f.poles = std::move(poles);
            kept.push_back(std::move(f));
            k = e + 1;
            continue;
        }
        for (std::size_t i = k; i <= e; ++i)
            kept.push_back(out[i]);
        k = e + 1;
    }
    return kept;
}

namespace {

struct Known {
    bool round = false, whole = false;
    Point2 a, b, c;        // a line's ends; an arc from a round to b anticlockwise; centre
    double r = 0;
    double room = 0;       // an outline's own room (Outline::room), else 0 (the loop's tol)
};

double angleOf(const Point2 &p, const Point2 &c) { return std::atan2(p.y - c.y, p.x - c.x); }

// How far p lies off the curve, or infinity when beyond its ends (by more than tol).
double offCurve(const Known &k, const Point2 &p, double tol) {
    if (!k.round) {
        const double dx = k.b.x - k.a.x, dy = k.b.y - k.a.y, l = std::hypot(dx, dy);
        if (l <= 0)
            return std::numeric_limits<double>::infinity();
        const double s = ((p.x - k.a.x) * dx + (p.y - k.a.y) * dy) / l;
        if (s < -tol || s > l + tol)
            return std::numeric_limits<double>::infinity();
        return std::abs((p.x - k.a.x) * dy - (p.y - k.a.y) * dx) / l;
    }
    const double d = std::abs(gap(p, k.c) - k.r);
    if (k.whole)
        return d;
    const double slack = k.r > 0 ? tol / k.r : 0;
    const double span = std::fmod(angleOf(k.b, k.c) - angleOf(k.a, k.c) + 4 * M_PI, 2 * M_PI);
    const double at = std::fmod(angleOf(p, k.c) - angleOf(k.a, k.c) + 4 * M_PI, 2 * M_PI);
    const bool within = at <= span + slack || at >= 2 * M_PI - slack;
    return within ? d : std::numeric_limits<double>::infinity();
}

Point2 ontoCurve(const Known &k, const Point2 &p) {
    if (!k.round) {
        const double dx = k.b.x - k.a.x, dy = k.b.y - k.a.y, s = ((p.x - k.a.x) * dx + (p.y - k.a.y) * dy) / (dx * dx + dy * dy);
        return {k.a.x + dx * s, k.a.y + dy * s};
    }
    const double l = gap(p, k.c);
    return l > 0 ? Point2{k.c.x + (p.x - k.c.x) / l * k.r, k.c.y + (p.y - k.c.y) / l * k.r} : p;
}

// Where two curves cross, nearest p (within tol of it); false when they don't there.
bool crossing(const Known &e, const Known &f, const Point2 &p, double tol, Point2 &out) {
    std::vector<Point2> at;
    if (!e.round && !f.round) {
        const double ax = e.b.x - e.a.x, ay = e.b.y - e.a.y, bx = f.b.x - f.a.x, by = f.b.y - f.a.y, d = ax * by - ay * bx;
        if (std::abs(d) < 1e-15 * std::hypot(ax, ay) * std::hypot(bx, by))
            return false;
        const double s = ((f.a.x - e.a.x) * by - (f.a.y - e.a.y) * bx) / d;
        at.push_back({e.a.x + ax * s, e.a.y + ay * s});
    } else if (e.round != f.round) {
        const Known &l = e.round ? f : e, &c = e.round ? e : f;
        const double dx = l.b.x - l.a.x, dy = l.b.y - l.a.y, len = std::hypot(dx, dy), ux = dx / len, uy = dy / len;
        const double s0 = (c.c.x - l.a.x) * ux + (c.c.y - l.a.y) * uy;
        const double hx = l.a.x + ux * s0 - c.c.x, hy = l.a.y + uy * s0 - c.c.y, left = c.r * c.r - (hx * hx + hy * hy);
        if (left < -tol * tol)
            return false;
        const double half = std::sqrt(std::max(0.0, left));   // touching (a line on to an arc): the one point
        at.push_back({l.a.x + ux * (s0 - half), l.a.y + uy * (s0 - half)});
        at.push_back({l.a.x + ux * (s0 + half), l.a.y + uy * (s0 + half)});
    } else {
        const double dx = f.c.x - e.c.x, dy = f.c.y - e.c.y, d = std::hypot(dx, dy);
        if (d < 1e-15)
            return false;
        const double a = (e.r * e.r - f.r * f.r + d * d) / (2 * d), h2 = e.r * e.r - a * a;
        if (h2 < -tol * tol)
            return false;
        const double h = std::sqrt(std::max(0.0, h2)), mx = e.c.x + dx * a / d, my = e.c.y + dy * a / d;
        at.push_back({mx - dy * h / d, my + dx * h / d});
        at.push_back({mx + dy * h / d, my - dx * h / d});
    }
    double best = std::numeric_limits<double>::infinity();
    for (const Point2 &q : at)
        if (const double d = gap(q, p); d < best) {
            best = d;
            out = q;
        }
    return best <= tol;
}

bool sameCurve(const Known &e, const Known &f, double eps) {
    if (e.round != f.round)
        return false;
    if (e.round)
        return gap(e.c, f.c) <= eps && std::abs(e.r - f.r) <= eps;
    const double l = gap(e.a, e.b);
    const auto off = [&](const Point2 &p) { return std::abs((e.b.x - e.a.x) * (p.y - e.a.y) - (e.b.y - e.a.y) * (p.x - e.a.x)) / l; };
    return l > 0 && off(f.a) <= eps && off(f.b) <= eps;
}

} // namespace

std::vector<std::vector<FlatPiece>> snapLoops(const std::vector<std::vector<Point2>> &loops, const std::vector<std::vector<Point2>> &edges,
                                              const std::vector<bool> &closed, double eps, double tol, double most, int *free,
                                              const std::vector<Outline> &outlines) {
    // The catalogue: every edge read exactly, and the corners where its pieces meet.
    std::vector<Known> known;
    std::vector<Point2> corners;
    for (std::size_t e = 0; e < edges.size(); ++e) {
        if (edges[e].empty())
            continue;
        corners.push_back(edges[e].front());
        corners.push_back(edges[e].back());
        for (const FlatPiece &f : flatPieces(edges[e], closed[e], eps, most)) {
            Known k;
            if (f.kind == FlatPiece::Point)
                continue;
            k.round = f.kind == FlatPiece::Arc || f.kind == FlatPiece::Circle;
            k.whole = f.kind == FlatPiece::Circle;
            k.a = f.a;
            k.b = f.b;
            k.c = f.c;
            k.r = k.round ? gap(f.a, f.c) : 0;
            if (!k.round && gap(k.a, k.b) <= eps)
                continue;
            known.push_back(k);
            corners.push_back(f.a);
            corners.push_back(f.b);
        }
    }
    // Round faces' outlines: exact, matched within their own room. A side line's ends are corners (where it meets
    // the rims).
    double widest = tol;
    for (const Outline &o : outlines) {
        Known k;
        k.round = k.whole = o.round;
        k.a = o.a;
        k.b = o.b;
        k.c = o.c;
        k.r = o.r;
        k.room = std::max(tol, o.room);
        if ((k.round && !(k.r > eps)) || (!k.round && gap(k.a, k.b) <= eps))
            continue;
        widest = std::max(widest, k.room);
        known.push_back(k);
        if (!k.round) {
            corners.push_back(k.a);
            corners.push_back(k.b);
        }
    }
    // One circle read off several edges (a wall's top and bottom rim, a cap's outline) is one circle, and one corner
    // one point: else their hair-wide differences land either side of the sketch's own merging of points.
    {
        std::vector<std::size_t> round;
        for (std::size_t i = 0; i < known.size(); ++i)
            if (known[i].round)
                round.push_back(i);
        std::sort(round.begin(), round.end(), [&](std::size_t a, std::size_t b) { return known[a].c.x < known[b].c.x; });
        // Centres within the sketch's own merging of points (1e-5 mm) are one centre: arcs round one middle (a wall's
        // rounded corners on one circle, read off different edges) share it, as the Heavy engine's exact circles do.
        const double centreTol = std::max(1e-5, eps);
        // Grouped (each with any within reach of one already in), the group's centre the one its largest circle gives
        // (the most corners round it, so the truest).
        std::vector<std::size_t> group(round.size());
        for (std::size_t i = 0; i < group.size(); ++i)
            group[i] = i;
        const auto top = [&](std::size_t i) { while (group[i] != i) i = group[i] = group[group[i]]; return i; };
        for (std::size_t i = 0; i < round.size(); ++i)
            for (std::size_t j = i + 1; j < round.size() && known[round[j]].c.x - known[round[i]].c.x <= centreTol; ++j)
                if (gap(known[round[i]].c, known[round[j]].c) <= centreTol)
                    group[top(j)] = top(i);
        std::map<std::size_t, std::size_t> biggest;
        for (std::size_t i = 0; i < round.size(); ++i) {
            auto [it, fresh] = biggest.try_emplace(top(i), i);
            if (!fresh && known[round[i]].r > known[round[it->second]].r)
                it->second = i;
        }
        for (std::size_t i = 0; i < round.size(); ++i)
            known[round[i]].c = known[round[biggest[top(i)]]].c;
        // One circle read off several edges: one radius too.
        for (std::size_t i = 0; i < round.size(); ++i)
            for (std::size_t j = i + 1; j < round.size() && known[round[j]].c.x - known[round[i]].c.x <= eps; ++j)
                if (gap(known[round[i]].c, known[round[j]].c) <= eps && std::abs(known[round[i]].r - known[round[j]].r) <= eps)
                    known[round[j]].r = known[round[i]].r;
        std::sort(corners.begin(), corners.end(), [](const Point2 &a, const Point2 &b) { return a.x < b.x; });
        std::vector<Point2> one;
        for (const Point2 &c : corners) {
            bool seen = false;
            for (auto it = one.rbegin(); it != one.rend() && c.x - it->x <= eps && !seen; ++it)
                seen = gap(*it, c) <= eps;
            if (!seen)
                one.push_back(c);
        }
        corners = std::move(one);
    }
    // A grid over the catalogue's curves (each in every cell its box covers), for the loops' corners to look up.
    double lo[2] = {std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()}, hi[2] = {-lo[0], -lo[1]};
    std::vector<std::array<double, 4>> box(known.size());
    for (std::size_t i = 0; i < known.size(); ++i) {
        const Known &k = known[i];
        box[i] = k.round ? std::array<double, 4>{k.c.x - k.r, k.c.y - k.r, k.c.x + k.r, k.c.y + k.r}
                         : std::array<double, 4>{std::min(k.a.x, k.b.x), std::min(k.a.y, k.b.y), std::max(k.a.x, k.b.x), std::max(k.a.y, k.b.y)};
        lo[0] = std::min(lo[0], box[i][0] - widest); lo[1] = std::min(lo[1], box[i][1] - widest);
        hi[0] = std::max(hi[0], box[i][2] + widest); hi[1] = std::max(hi[1], box[i][3] + widest);
    }
    const int cells = 64;
    const double cw = std::max((hi[0] - lo[0]) / cells, 1e-9), ch = std::max((hi[1] - lo[1]) / cells, 1e-9);
    std::vector<std::vector<int>> grid(std::size_t(cells * cells));
    const auto cellOf = [&](double v, double l, double w) { return std::clamp(int((v - l) / w), 0, cells - 1); };
    const auto roomOf = [&](const Known &k) { return std::max(tol, k.room); };
    for (std::size_t i = 0; i < known.size(); ++i) {
        const double t = roomOf(known[i]);
        for (int y = cellOf(box[i][1] - t, lo[1], ch); y <= cellOf(box[i][3] + t, lo[1], ch); ++y)
            for (int x = cellOf(box[i][0] - t, lo[0], cw); x <= cellOf(box[i][2] + t, lo[0], cw); ++x)
                grid[std::size_t(y * cells + x)].push_back(int(i));
    }
    const auto near = [&](const Point2 &p) -> const std::vector<int> & {
        static const std::vector<int> none;
        if (known.empty() || p.x < lo[0] || p.x > hi[0] || p.y < lo[1] || p.y > hi[1])
            return none;
        return grid[std::size_t(cellOf(p.y, lo[1], ch) * cells + cellOf(p.x, lo[0], cw))];
    };

    int freeRuns = 0;
    std::vector<std::vector<FlatPiece>> out;
    for (const std::vector<Point2> &loop : loops) {
        const std::size_t n = loop.size();
        if (n < 3)
            continue;
        // Each side of the loop: the curves both its ends and its middle lie on.
        std::vector<std::vector<int>> on(n);
        for (std::size_t i = 0; i < n; ++i) {
            const Point2 &p = loop[i], &q = loop[(i + 1) % n], m{(p.x + q.x) / 2, (p.y + q.y) / 2};
            for (const int k : near(p)) {
                const Known &c = known[std::size_t(k)];
                const double t = roomOf(c);
                if (offCurve(c, p, t) <= t && offCurve(c, q, t) <= t && offCurve(c, m, t) <= t)
                    on[i].push_back(k);
            }
        }
        const auto shared = [](const std::vector<int> &a, const std::vector<int> &b) {
            std::vector<int> both;
            for (const int x : a)
                if (std::find(b.begin(), b.end(), x) != b.end())
                    both.push_back(x);
            return both;
        };
        // Start where the curve changes.
        std::size_t start = n;
        for (std::size_t i = 0; i < n && start == n; ++i) {
            const auto &before = on[(i + n - 1) % n];
            if (on[i].empty() != before.empty() || (!on[i].empty() && shared(before, on[i]).empty()))
                start = i;
        }
        struct Span { std::size_t from, to; int curve; };     // sides from..to-1 (loop order, from start), curve or -1
        std::vector<Span> spans;
        if (start == n) {
            // One curve all round: a whole circle (or nothing to read it by).
            int whole = -1;
            for (const int k : on[0])
                if (known[std::size_t(k)].round)
                    whole = k;
            if (whole >= 0) {
                const bool all = std::all_of(on.begin(), on.end(), [&](const auto &s) { return std::find(s.begin(), s.end(), whole) != s.end(); });
                if (all) {
                    FlatPiece f;
                    f.kind = FlatPiece::Circle;
                    f.c = known[std::size_t(whole)].c;
                    f.a = f.b = {f.c.x + known[std::size_t(whole)].r, f.c.y};     // its (hidden) rim point: along the sketch's x
                    out.push_back({f});
                    continue;
                }
            }
            start = 0;
        }
        for (std::size_t i = 0; i < n;) {
            const std::size_t s = (start + i) % n;
            std::size_t j = i + 1;
            if (on[s].empty()) {
                while (j < n && on[(start + j) % n].empty())
                    ++j;
                spans.push_back({i, j, -1});
            } else {
                std::vector<int> both = on[s];
                while (j < n) {
                    std::vector<int> next = shared(both, on[(start + j) % n]);
                    if (next.empty())
                        break;
                    both = std::move(next);
                    ++j;
                }
                // The curve the run lies closest along.
                int best = both.front();
                double bestOff = std::numeric_limits<double>::infinity();
                for (const int k : both) {
                    double worst = 0;
                    for (std::size_t v = i; v <= j; ++v)
                        worst = std::max(worst, offCurve(known[std::size_t(k)], loop[(start + v) % n], roomOf(known[std::size_t(k)])));
                    if (worst < bestOff) {
                        bestOff = worst;
                        best = k;
                    }
                }
                spans.push_back({i, j, best});
            }
            i = j;
        }
        // Runs on one curve one after another (the catalogue holds the same circle from more than one edge) are one.
        for (std::size_t k = 0; spans.size() > 1 && k < spans.size();) {
            Span &a = spans[k], &b = spans[(k + 1) % spans.size()];
            if (a.curve >= 0 && b.curve >= 0 && &a != &b && sameCurve(known[std::size_t(a.curve)], known[std::size_t(b.curve)], eps)
                && (k + 1 < spans.size())) {
                a.to = b.to;
                spans.erase(spans.begin() + long(k + 1));
            } else {
                ++k;
            }
        }
        const auto vertex = [&](std::size_t i) { return loop[(start + i) % n]; };
        // Where each run starts: the corner both runs' curves pass through, else where they cross, else onto the curve.
        std::vector<Point2> meet(spans.size());
        for (std::size_t k = 0; k < spans.size(); ++k) {
            const Span &before = spans[(k + spans.size() - 1) % spans.size()], &here = spans[k];
            const Point2 p = vertex(here.from);
            const Known *e = before.curve >= 0 ? &known[std::size_t(before.curve)] : nullptr;
            const Known *f = here.curve >= 0 ? &known[std::size_t(here.curve)] : nullptr;
            meet[k] = p;
            bool done = false;
            const double reach = std::max(e ? roomOf(*e) : tol, f ? roomOf(*f) : tol);
            double nearest = reach;
            for (const Point2 &c : corners) {
                const double d = gap(c, p);
                if (d <= nearest && (!e || offCurve(*e, c, reach) <= eps * 10) && (!f || offCurve(*f, c, reach) <= eps * 10)) {
                    nearest = d;
                    meet[k] = c;
                    done = true;
                }
            }
            if (!done && e && f)
                done = crossing(*e, *f, p, reach, meet[k]);
            // Curves that touch (a torus's straight side running on to its tube's end): a run near the touch point
            // lies within reach of both for a while either side of it (sqrt(2 r reach) along), so the run may end
            // anywhere there; they meet where they touch (2026-11-27).
            if (!done && e && f && (e->round || f->round)) {
                const double r = std::max(e->round ? e->r : 0.0, f->round ? f->r : 0.0);
                done = crossing(*e, *f, p, reach + 2 * std::sqrt(2 * r * reach), meet[k]);
            }
            if (!done && (e || f))
                meet[k] = ontoCurve(e ? *e : *f, p);
        }
        std::vector<FlatPiece> pieces;
        for (std::size_t k = 0; k < spans.size(); ++k) {
            const Span &sp = spans[k];
            const Point2 a = meet[k], b = meet[(k + 1) % spans.size()];
            if (sp.curve < 0) {
                ++freeRuns;
                std::vector<Point2> run{a};
                for (std::size_t v = sp.from + 1; v < sp.to; ++v)
                    run.push_back(vertex(v));
                run.push_back(b);
                for (const FlatPiece &f : flatPieces(std::move(run), false, tol / 2, most))
                    if (f.kind != FlatPiece::Point)
                        pieces.push_back(f);
                continue;
            }
            const Known &c = known[std::size_t(sp.curve)];
            FlatPiece f;
            f.a = a;
            f.b = b;
            if (c.round) {
                f.kind = FlatPiece::Arc;
                f.c = c.c;
                // Anticlockwise from a to b: the way the run goes round, else the other way.
                const Point2 next = vertex(std::min(sp.from + 1, sp.to));
                if (std::remainder(angleOf(next, c.c) - angleOf(vertex(sp.from), c.c), 2 * M_PI) < 0)
                    std::swap(f.a, f.b);
            }
            if (gap(f.a, f.b) > eps || f.kind == FlatPiece::Arc)
                pieces.push_back(f);
        }
        // The loop's first and last runs on one curve (where it was opened is mid-curve): one piece.
        if (pieces.size() > 1) {
            FlatPiece &first = pieces.front(), &last = pieces.back();
            if (first.kind == last.kind && first.kind == FlatPiece::Arc && gap(first.c, last.c) <= eps
                && std::abs(gap(first.a, first.c) - gap(last.a, last.c)) <= eps) {
                if (gap(last.b, first.a) <= eps) {
                    first.a = last.a;
                    pieces.pop_back();
                } else if (gap(first.b, last.a) <= eps) {
                    first.b = last.b;
                    pieces.pop_back();
                }
            } else if (first.kind == last.kind && first.kind == FlatPiece::Line && gap(last.b, first.a) <= eps) {
                const double l = gap(last.a, first.b);
                const auto off = [&](const Point2 &q) {
                    return std::abs((first.b.x - last.a.x) * (q.y - last.a.y) - (first.b.y - last.a.y) * (q.x - last.a.x)) / l;
                };
                if (l > eps && off(first.a) <= eps) {
                    first.a = last.a;
                    pieces.pop_back();
                }
            }
        }
        // A circle's arc that now goes all round is the circle.
        if (pieces.size() == 1 && pieces[0].kind == FlatPiece::Arc && gap(pieces[0].a, pieces[0].b) <= eps) {
            pieces[0].kind = FlatPiece::Circle;
            pieces[0].a = pieces[0].b = {pieces[0].c.x + gap(pieces[0].a, pieces[0].c), pieces[0].c.y};
        }
        out.push_back(std::move(pieces));
    }
    if (free)
        *free = freeRuns;
    return out;
}

} // namespace omamake::lite
