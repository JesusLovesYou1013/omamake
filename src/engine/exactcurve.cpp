#include "engine/exactcurve.h"

#include <algorithm>
#include <cmath>
#include <set>

namespace omamake {
namespace {

struct P {
    double x = 0, y = 0, z = 0;
};
P operator+(P a, P b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
P operator-(P a, P b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
P operator*(P a, double k) { return {a.x * k, a.y * k, a.z * k}; }
double dot(P a, P b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
P cross(P a, P b) { return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; }
double len(P a) { return std::sqrt(dot(a, a)); }
P unit(P a) {
    const double l = len(a);
    return l > 0 ? a * (1 / l) : a;
}
void put(double *to, P v) { to[0] = v.x, to[1] = v.y, to[2] = v.z; }
// Any unit vector square to d.
P square_(P d) {
    const P t = std::abs(d.x) < 0.6 ? P{1, 0, 0} : P{0, 1, 0};
    return unit(cross(d, t));
}

// A symmetric matrix's eigenvalues (w, ascending) and vectors (columns of v): Jacobi turns.
template <int N> void eigen(double a[N][N], double w[N], double v[N][N]) {
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            v[i][j] = i == j;
    for (int sweep = 0; sweep < 100; ++sweep) {
        double off = 0;
        for (int p = 0; p < N; ++p)
            for (int q = p + 1; q < N; ++q)
                off += a[p][q] * a[p][q];
        if (off < 1e-300)
            break;
        for (int p = 0; p < N; ++p)
            for (int q = p + 1; q < N; ++q) {
                if (a[p][q] == 0)
                    continue;
                const double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                const double t = (theta >= 0 ? 1 : -1) / (std::abs(theta) + std::sqrt(theta * theta + 1));
                const double c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < N; ++k) {
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq, a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < N; ++k) {
                    const double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk, a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < N; ++k) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq, v[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int order[N];
    for (int i = 0; i < N; ++i)
        order[i] = i;
    std::sort(order, order + N, [&](int i, int j) { return a[i][i] < a[j][j]; });
    double vv[N][N];
    for (int i = 0; i < N; ++i) {
        w[i] = a[order[i]][order[i]];
        for (int k = 0; k < N; ++k)
            vv[k][i] = v[k][order[i]];
    }
    for (int i = 0; i < N; ++i)
        for (int k = 0; k < N; ++k)
            v[k][i] = vv[k][i];
}

// The points' middle and their spread's three directions (smallest first).
void spread(const std::vector<P> &pts, P &mean, P axes[3]) {
    for (const P &p : pts)
        mean = mean + p;
    mean = mean * (1.0 / double(pts.size()));
    double a[3][3] = {}, w[3], v[3][3];
    for (const P &p : pts) {
        const double q[3] = {p.x - mean.x, p.y - mean.y, p.z - mean.z};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                a[i][j] += q[i] * q[j];
    }
    eigen<3>(a, w, v);
    for (int i = 0; i < 3; ++i)
        axes[i] = unit(P{v[0][i], v[1][i], v[2][i]});
}

// The circle nearest 2D points (cx, cy, r): Kasa's fit, then Gauss-Newton on the true distances.
bool circle2(const std::vector<std::array<double, 2>> &q, double &cx, double &cy, double &r) {
    double m[3][3] = {}, rhs[3] = {};
    for (const auto &p : q) {
        const double row[3] = {p[0], p[1], 1}, b = -(p[0] * p[0] + p[1] * p[1]);
        for (int i = 0; i < 3; ++i) {
            rhs[i] += row[i] * b;
            for (int j = 0; j < 3; ++j)
                m[i][j] += row[i] * row[j];
        }
    }
    const double det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if (!(std::abs(det) > 0))
        return false;
    double s[3];
    for (int k = 0; k < 3; ++k) {
        double t[3][3];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                t[i][j] = j == k ? rhs[i] : m[i][j];
        s[k] = (t[0][0] * (t[1][1] * t[2][2] - t[1][2] * t[2][1]) - t[0][1] * (t[1][0] * t[2][2] - t[1][2] * t[2][0])
                + t[0][2] * (t[1][0] * t[2][1] - t[1][1] * t[2][0])) / det;
    }
    cx = -s[0] / 2, cy = -s[1] / 2;
    const double r2 = cx * cx + cy * cy - s[2];
    if (!(r2 > 0))
        return false;
    r = std::sqrt(r2);
    for (int it = 0; it < 20; ++it) {
        double jtj[3][3] = {}, jtr[3] = {};
        for (const auto &p : q) {
            const double dx = p[0] - cx, dy = p[1] - cy, d = std::hypot(dx, dy);
            if (!(d > 0))
                continue;
            const double row[3] = {-dx / d, -dy / d, -1}, res = d - r;
            for (int i = 0; i < 3; ++i) {
                jtr[i] += row[i] * res;
                for (int j = 0; j < 3; ++j)
                    jtj[i][j] += row[i] * row[j];
            }
        }
        double w[3], v[3][3];
        eigen<3>(jtj, w, v);
        if (!(w[0] > 0))
            break;
        double step[3] = {};
        for (int k = 0; k < 3; ++k) {
            const double along = v[0][k] * jtr[0] + v[1][k] * jtr[1] + v[2][k] * jtr[2];
            for (int i = 0; i < 3; ++i)
                step[i] -= v[i][k] * along / w[k];
        }
        cx += step[0], cy += step[1], r += step[2];
        if (std::abs(step[0]) + std::abs(step[1]) + std::abs(step[2]) < 1e-15 * std::max(1.0, r))
            break;
    }
    return r > 0;
}

// The nearest distance from (x, y) to the ellipse x^2/a^2 + y^2/b^2 = 1 (a >= b).
double offEllipse(double x, double y, double a, double b) {
    double t = std::atan2(y * a, x * b);
    for (int it = 0; it < 30; ++it) {
        const double c = std::cos(t), s = std::sin(t);
        const double f = (a * a - b * b) * s * c - x * a * s + y * b * c;
        const double df = (a * a - b * b) * (c * c - s * s) - x * a * c - y * b * s;
        if (df == 0)
            break;
        const double step = f / df;
        t -= step;
        if (std::abs(step) < 1e-15)
            break;
    }
    return std::hypot(x - a * std::cos(t), y - b * std::sin(t));
}

// The axis (through c along d) the points wind round: each point's distance from it and its angle round it (unwrapped,
// right-handed about d) and height along it, and how far they stray from one radius and from one steady climb.
struct Screw {
    P c, d;
    double r = 0, k = 0, z0 = 0;   // radius, climb per radian, height at angle 0
    double turned = 0;             // how far round the axis the points go (radians)
    double worstR = INFINITY, worstZ = INFINITY;
};
Screw screwOf(const std::vector<P> &pts, P c, P d, std::vector<double> *res = nullptr) {
    Screw s;
    s.c = c, s.d = d = unit(d);
    const P u = square_(d), v = cross(d, u);
    const std::size_t n = pts.size();
    std::vector<double> rho(n), th(n), z(n);
    for (std::size_t i = 0; i < n; ++i) {
        const P q = pts[i] - c;
        z[i] = dot(q, d);
        rho[i] = std::hypot(dot(q, u), dot(q, v));
        th[i] = std::atan2(dot(q, v), dot(q, u));
        if (i)
            while (th[i] - th[i - 1] > M_PI)
                th[i] -= 2 * M_PI;
        if (i)
            while (th[i] - th[i - 1] < -M_PI)
                th[i] += 2 * M_PI;
    }
    double mr = 0, mt = 0, mz = 0;
    for (std::size_t i = 0; i < n; ++i)
        mr += rho[i], mt += th[i], mz += z[i];
    mr /= double(n), mt /= double(n), mz /= double(n);
    double stt = 0, stz = 0;
    for (std::size_t i = 0; i < n; ++i)
        stt += (th[i] - mt) * (th[i] - mt), stz += (th[i] - mt) * (z[i] - mz);
    s.r = mr;
    s.turned = n ? std::abs(th[n - 1] - th[0]) : 0;
    s.k = stt > 0 ? stz / stt : 0;
    s.z0 = mz - s.k * mt;
    s.worstR = s.worstZ = 0;
    if (res)
        res->clear();
    for (std::size_t i = 0; i < n; ++i) {
        const double er = rho[i] - mr, ez = z[i] - (s.k * th[i] + s.z0);
        s.worstR = std::max(s.worstR, std::abs(er));
        s.worstZ = std::max(s.worstZ, std::abs(ez));
        if (res)
            res->push_back(er), res->push_back(ez);
    }
    return s;
}

// The helix through the points, if one is: the axis from where each three points' circle has its middle (a helix's
// bends all point square at its axis), its point from a circle through the points seen along it, then Levenberg-
// Marquardt on the axis (two turns of its direction, two moves of its point) until one radius and one climb fit all.
bool helixOf(const std::vector<P> &pts, double tol, Screw &out) {
    const std::size_t n = pts.size();
    if (n < 8)
        return false;
    double a[3][3] = {}, w[3], v[3][3];
    const std::size_t gap = std::max<std::size_t>(1, n / 64);
    for (std::size_t i = gap; i + gap < n; i += gap) {
        const P A = pts[i - gap], B = pts[i], C = pts[i + gap];
        const P ab = A - B, cb = C - B, nrm = cross(ab, cb);
        const double nn = dot(nrm, nrm);
        if (!(nn > 0))
            continue;
        const P toCentre = unit(cross(nrm, ab) * dot(cb, cb) + cross(cb, nrm) * dot(ab, ab));
        const double t[3] = {toCentre.x, toCentre.y, toCentre.z};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                a[r][c] += t[r] * t[c];
    }
    eigen<3>(a, w, v);
    P d = unit(P{v[0][0], v[1][0], v[2][0]});
    if (!(len(d) > 0))
        return false;
    const P u0 = square_(d), v0 = cross(d, u0);
    std::vector<std::array<double, 2>> flat;
    flat.reserve(n);
    P mean;
    for (const P &p : pts)
        mean = mean + p;
    mean = mean * (1.0 / double(n));
    for (const P &p : pts)
        flat.push_back({dot(p - mean, u0), dot(p - mean, v0)});
    double cx, cy, r;
    if (!circle2(flat, cx, cy, r))
        return false;
    P c = mean + u0 * cx + v0 * cy;
    // Levenberg-Marquardt on (turn of d toward e1, toward e2, move of c along e1, along e2).
    double lambda = 1e-3;
    std::vector<double> res, trial;
    Screw best = screwOf(pts, c, d, &res);
    const auto cost = [](const std::vector<double> &x) {
        double s = 0;
        for (const double e : x)
            s += e * e;
        return s;
    };
    double now = cost(res);
    const double scale = std::max(1.0, r);
    for (int it = 0; it < 60 && now > 0; ++it) {
        const P e1 = square_(d), e2 = cross(d, e1);
        const auto moved = [&](const double s[4]) {
            return std::pair<P, P>{c + e1 * s[2] + e2 * s[3], unit(d + e1 * s[0] + e2 * s[1])};
        };
        std::vector<std::vector<double>> jac(4);
        for (int k = 0; k < 4; ++k) {
            double s[4] = {0, 0, 0, 0};
            const double h = (k < 2 ? 1e-7 : 1e-7 * scale);
            s[k] = h;
            const auto [cp, dp] = moved(s);
            std::vector<double> rp;
            screwOf(pts, cp, dp, &rp);
            s[k] = -h;
            const auto [cm, dm] = moved(s);
            std::vector<double> rm;
            screwOf(pts, cm, dm, &rm);
            if (rp.size() != res.size() || rm.size() != res.size())
                return false;
            jac[k].resize(res.size());
            for (std::size_t i = 0; i < res.size(); ++i)
                jac[k][i] = (rp[i] - rm[i]) / (2 * h);
        }
        double jtj[4][4] = {}, jtr[4] = {};
        for (int p = 0; p < 4; ++p) {
            for (std::size_t i = 0; i < res.size(); ++i)
                jtr[p] += jac[p][i] * res[i];
            for (int q = 0; q < 4; ++q)
                for (std::size_t i = 0; i < res.size(); ++i)
                    jtj[p][q] += jac[p][i] * jac[q][i];
        }
        bool better = false;
        for (int tries = 0; tries < 12 && !better; ++tries) {
            double m[4][4], ew[4], ev[4][4];
            for (int p = 0; p < 4; ++p)
                for (int q = 0; q < 4; ++q)
                    m[p][q] = jtj[p][q] + (p == q ? lambda * std::max(jtj[p][p], 1e-30) : 0);
            eigen<4>(m, ew, ev);
            if (!(ew[0] > 0)) {
                lambda *= 10;
                continue;
            }
            double s[4] = {};
            for (int k = 0; k < 4; ++k) {
                double along = 0;
                for (int p = 0; p < 4; ++p)
                    along += ev[p][k] * jtr[p];
                for (int p = 0; p < 4; ++p)
                    s[p] -= ev[p][k] * along / ew[k];
            }
            const auto [cn, dn] = moved(s);
            const Screw got = screwOf(pts, cn, dn, &trial);
            const double then = cost(trial);
            if (then < now) {
                c = cn, d = dn, best = got, res = trial, now = then;
                lambda = std::max(lambda / 10, 1e-12);
                better = true;
            } else {
                lambda *= 10;
            }
        }
        if (!better || (best.worstR <= tol * 1e-3 && best.worstZ <= tol * 1e-3))
            break;
    }
    out = best;
    // As an ellipse: only one the points go a fair way round (0.5 rad), so a short piece isn't named by its noise.
    return best.worstR <= tol && best.worstZ <= tol && best.r > tol && std::abs(best.k) > tol && best.turned >= 0.5;
}

} // namespace

ExactCurve recognizeCurve(const std::vector<std::array<double, 3>> &given, bool closed, double tol) {
    ExactCurve e;
    if (given.size() < 3)
        return e;
    std::vector<P> pts;
    pts.reserve(given.size());
    for (const auto &g : given)
        pts.push_back({g[0], g[1], g[2]});
    put(e.a, pts.front()), put(e.b, pts.back());
    e.closed = closed;
    P mean, axes[3];
    spread(pts, mean, axes);
    // A line: all on its longest spread.
    double offLine = 0, offPlane = 0;
    for (const P &p : pts) {
        const P q = p - mean;
        offLine = std::max(offLine, len(q - axes[2] * dot(q, axes[2])));
        offPlane = std::max(offPlane, std::abs(dot(q, axes[0])));
    }
    if (offLine <= tol) {
        e.kind = ExactCurve::Line;
        put(e.c, mean), put(e.d, axes[2]);
        return e;
    }
    if (offPlane <= tol) {
        const P n = axes[0], u = axes[2], v = cross(n, u);
        std::vector<std::array<double, 2>> q;
        q.reserve(pts.size());
        for (const P &p : pts)
            q.push_back({dot(p - mean, u), dot(p - mean, v)});
        double cx, cy, r;
        if (circle2(q, cx, cy, r)) {
            double worst = 0, turned = 0;
            for (std::size_t i = 0; i < q.size(); ++i) {
                worst = std::max(worst, std::abs(std::hypot(q[i][0] - cx, q[i][1] - cy) - r));
                if (i) {
                    double step = std::atan2(q[i][1] - cy, q[i][0] - cx) - std::atan2(q[i - 1][1] - cy, q[i - 1][0] - cx);
                    step -= 2 * M_PI * std::round(step / (2 * M_PI));
                    turned += step;
                }
            }
            // As an ellipse (below): only a circle the points go 0.5 rad round, or bulge 1000 tol off their line (a
            // two-start thread's crest ends on its chamfer, 0.39 rad and 0.095 mm: the radius then fixed to 1e-4); a
            // short, nearly straight piece fitted a 53 m circle (a tapered spline's side edge, 2026-12-03, about
            // 0.001 mm off its line), its centre hanging on the noise.
            if (worst <= tol && (std::abs(turned) >= 0.5 || offLine >= 1000 * tol)) {
                e.kind = ExactCurve::Circle;
                put(e.c, mean + u * cx + v * cy), put(e.d, n);
                e.r = r;
                return e;
            }
        }
        // An ellipse: the conic through the points (scaled to about 1 so the fit keeps its digits), its middle and its
        // two half axes, then every point's true distance from it.
        double scale = 0;
        for (const auto &p : q)
            scale = std::max(scale, std::hypot(p[0], p[1]));
        if (scale > 0) {
            double m[6][6] = {}, w[6], ev[6][6];
            for (const auto &p : q) {
                const double x = p[0] / scale, y = p[1] / scale;
                const double row[6] = {x * x, x * y, y * y, x, y, 1};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j)
                        m[i][j] += row[i] * row[j];
            }
            eigen<6>(m, w, ev);
            const double A = ev[0][0], Bc = ev[1][0], C = ev[2][0], D = ev[3][0], E = ev[4][0], F = ev[5][0];
            const double det = 4 * A * C - Bc * Bc;
            if (det > 0) {
                const double x0 = (Bc * E - 2 * C * D) / det, y0 = (Bc * D - 2 * A * E) / det;
                const double F0 = F + (D * x0 + E * y0) / 2;
                double qm[2][2] = {{A, Bc / 2}, {Bc / 2, C}}, qw[2], qv[2][2];
                eigen<2>(qm, qw, qv);
                const double ra = -F0 / qw[0], rb = -F0 / qw[1];   // smaller eigenvalue: the long axis
                if (ra > 0 && rb > 0) {
                    const double R = std::sqrt(ra) * scale, r = std::sqrt(rb) * scale;
                    const double mx = qv[0][0], my = qv[1][0];
                    const double cx0 = x0 * scale, cy0 = y0 * scale;
                    double worst = 0, turned = 0, last = 0;
                    for (std::size_t i = 0; i < q.size(); ++i) {
                        const double dx = q[i][0] - cx0, dy = q[i][1] - cy0, x = dx * mx + dy * my, y = -dx * my + dy * mx;
                        worst = std::max(worst, offEllipse(x, y, R, r));
                        // How far round it the points go (its own angle, unwrapped).
                        const double t = std::atan2(y / r, x / R);
                        if (i) {
                            double step = t - last;
                            step -= 2 * M_PI * std::round(step / (2 * M_PI));
                            turned += step;
                        }
                        last = t;
                    }
                    // Only an ellipse the points go a fair way round (0.5 rad): a short, nearly straight piece fits
                    // many, a 60 m one as well as the true one (2026-12-03, a tapered bite's plane-to-cone edge), so
                    // its numbers would hang on 1e-7 of noise and the two engines name it two ways. A spline then.
                    if (worst <= tol && R >= r && std::abs(turned) >= 0.5) {
                        e.kind = ExactCurve::Ellipse;
                        put(e.c, mean + u * cx0 + v * cy0), put(e.d, n);
                        put(e.m, unit(u * mx + v * my));
                        e.R = R, e.r = r;
                        return e;
                    }
                }
            }
        }
    } else {
        Screw s;
        if (helixOf(pts, tol, s)) {
            e.kind = ExactCurve::Helix;
            const P a = pts.front() - s.c, foot = s.c + s.d * dot(a, s.d);
            put(e.c, foot), put(e.d, s.d);
            put(e.m, unit(pts.front() - foot));
            e.r = s.r;
            e.lead = 2 * M_PI * std::abs(s.k);
            e.hand = s.k > 0 ? 1 : -1;
            return e;
        }
    }
    // A spline: 257 of its points, about evenly along it (each one of the given, so each is exactly on it).
    e.kind = ExactCurve::Spline;
    std::vector<double> along(pts.size(), 0);
    for (std::size_t i = 1; i < pts.size(); ++i)
        along[i] = along[i - 1] + len(pts[i] - pts[i - 1]);
    const int want = 257;
    std::size_t at = 0;
    for (int k = 0; k < want; ++k) {
        const double target = along.back() * k / (want - 1);
        while (at + 1 < pts.size() && std::abs(along[at + 1] - target) <= std::abs(along[at] - target))
            ++at;
        if (e.pts.empty() || e.pts.back() != given[at])
            e.pts.push_back(given[at]);
    }
    return e;
}


namespace {

// The same direction from both engines: turned to the side of a fixed, irregular direction (never a sum of axes,
// so no face's axis lies square to it in practice). Checking parts in order let 0.000004 of noise in x flip a z axis.
P settled(P d) {
    const P g = unit(P{0.3141592653, 0.5772156649, 0.7568024953});
    return dot(d, g) < 0 ? d * -1 : d;
}

// At most `most` of them, spread through the list, repeats (to 1e-7 mm) left out first: a pushed or turned face's
// section points land on each other again and again.
template <class T> std::vector<T> thinned(const std::vector<T> &all, std::size_t most) {
    std::vector<T> unique;
    std::set<std::vector<long long>> seen;
    for (const T &p : all) {
        std::vector<long long> key;
        for (std::size_t k = 0; k < std::min<std::size_t>(3, p.size()); ++k)   // where it is, not its normal
            key.push_back(std::llround(p[k] * 1e7));
        if (seen.insert(key).second)
            unique.push_back(p);
    }
    if (unique.size() <= most)
        return unique;
    // Evenly over the face, not by list order (Heavy's points come in dense lines): each next one the farthest from all
    // taken so far, from at most 8 times as many (spread through the list) to keep it quick.
    std::vector<T> pool;
    const std::size_t stride = std::max<std::size_t>(1, unique.size() / (8 * most));
    for (std::size_t i = 0; i < unique.size(); i += stride)
        pool.push_back(unique[i]);
    const auto gap = [](const T &a, const T &b) {
        double d = 0;
        for (std::size_t k = 0; k < std::min<std::size_t>(3, a.size()); ++k)
            d += (a[k] - b[k]) * (a[k] - b[k]);
        return d;
    };
    std::vector<T> out{pool[0]};
    std::vector<double> nearest(pool.size());
    for (std::size_t i = 0; i < pool.size(); ++i)
        nearest[i] = gap(pool[i], pool[0]);
    while (out.size() < most) {
        const std::size_t far = std::size_t(std::max_element(nearest.begin(), nearest.end()) - nearest.begin());
        if (!(nearest[far] > 0))
            break;
        out.push_back(pool[far]);
        for (std::size_t i = 0; i < pool.size(); ++i)
            nearest[i] = std::min(nearest[i], gap(pool[i], pool[far]));
    }
    return out;
}

// A line through 2D points: its point, its unit direction, and the farthest point off it.
double line2(const std::vector<std::array<double, 2>> &q, double &px, double &py, double &dx, double &dy) {
    px = py = 0;
    for (const auto &p : q)
        px += p[0], py += p[1];
    px /= double(q.size()), py /= double(q.size());
    double a[2][2] = {}, w[2], v[2][2];
    for (const auto &p : q) {
        const double x = p[0] - px, y = p[1] - py;
        a[0][0] += x * x, a[0][1] += x * y, a[1][0] += x * y, a[1][1] += y * y;
    }
    eigen<2>(a, w, v);
    dx = v[0][1], dy = v[1][1];
    double worst = 0;
    for (const auto &p : q)
        worst = std::max(worst, std::abs(-(p[0] - px) * dy + (p[1] - py) * dx));
    return worst;
}

} // namespace

ExactSurface recognizeSurface(const std::vector<std::array<double, 6>> &given, double tol, double angleTol) {
    ExactSurface s;
    const std::size_t n = given.size();
    if (n < 12)
        return s;
    std::vector<P> pts(n), nrm(n);
    for (std::size_t i = 0; i < n; ++i) {
        pts[i] = {given[i][0], given[i][1], given[i][2]};
        nrm[i] = unit(P{given[i][3], given[i][4], given[i][5]});
    }
    P mean;
    for (const P &p : pts)
        mean = mean + p;
    mean = mean * (1.0 / double(n));
    double size = 0;
    for (const P &p : pts)
        size = std::max(size, len(p - mean));
    if (!(size > 0))
        return s;
    // The normals' own spread: one direction for a plane; square to one direction (the axis) for a cylinder.
    double nn[3][3] = {}, nw[3], nv[3][3];
    for (const P &q : nrm) {
        const double t[3] = {q.x, q.y, q.z};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                nn[r][c] += t[r] * t[c];
    }
    eigen<3>(nn, nw, nv);
    const P most = unit(P{nv[0][2], nv[1][2], nv[2][2]}), least = unit(P{nv[0][0], nv[1][0], nv[2][0]});
    {
        double worstTurn = 0, worstOff = 0;
        for (std::size_t i = 0; i < n; ++i) {
            worstTurn = std::max(worstTurn, len(cross(nrm[i], most)));
            worstOff = std::max(worstOff, std::abs(dot(pts[i] - mean, most)));
        }
        if (worstTurn <= angleTol && worstOff <= tol) {
            s.kind = ExactSurface::Plane;
            P out;
            for (const P &q : nrm)
                out = out + q;
            put(s.c, mean), put(s.d, dot(out, most) < 0 ? most * -1 : most);
            return s;
        }
    }
    // The motions that keep it on itself: each point's movement c_bar + c x q square to its normal, a linear
    // condition on (c, c_bar) (q: the point moved to the middle and scaled to about 1, so both halves count alike).
    std::vector<std::array<double, 6>> rows(n);
    double m[6][6] = {}, w[6], v[6][6];
    for (std::size_t i = 0; i < n; ++i) {
        const P q = (pts[i] - mean) * (1 / size), qn = cross(q, nrm[i]);
        rows[i] = {qn.x, qn.y, qn.z, nrm[i].x, nrm[i].y, nrm[i].z};
        for (int r = 0; r < 6; ++r)
            for (int c = 0; c < 6; ++c)
                m[r][c] += rows[i][r] * rows[i][c];
    }
    eigen<6>(m, w, v);
    // How far one motion strays from keeping it on itself: the largest angle its movement makes with the face.
    const auto strays = [&](int k) {
        const P c{v[0][k], v[1][k], v[2][k]}, cb{v[3][k], v[4][k], v[5][k]};
        double worst = 0;
        for (std::size_t i = 0; i < n; ++i) {
            const P q = (pts[i] - mean) * (1 / size), move = cb + cross(c, q);
            const double speed = len(move);
            if (speed < 1e-9)
                continue;
            worst = std::max(worst, std::abs(dot(move, nrm[i])) / speed);
        }
        return worst;
    };
    int kept = 0;
    while (kept < 6 && strays(kept) <= angleTol)
        ++kept;
    if (kept >= 2) {
        // More than one motion: a cylinder (turn about its axis, slide along it). Its axis is square to every normal.
        double square = 0;
        for (const P &q : nrm)
            square = std::max(square, std::abs(dot(q, least)));
        if (square <= angleTol) {
            const P u = square_(least), vv = cross(least, u);
            std::vector<std::array<double, 2>> flat;
            flat.reserve(n);
            for (const P &p : pts)
                flat.push_back({dot(p - mean, u), dot(p - mean, vv)});
            double cx, cy, r;
            if (circle2(flat, cx, cy, r)) {
                double worst = 0;
                for (const auto &q : flat)
                    worst = std::max(worst, std::abs(std::hypot(q[0] - cx, q[1] - cy) - r));
                if (worst <= tol) {
                    s.kind = ExactSurface::Cylinder;
                    const P on = mean + u * cx + vv * cy, d = settled(least);
                    put(s.c, on - d * dot(on, d)), put(s.d, d);
                    s.r = r;
                    return s;
                }
            }
        }
    }
    if (kept == 1) {
        const P c{v[0][0], v[1][0], v[2][0]}, cb{v[3][0], v[4][0], v[5][0]};
        if (len(c) <= 1e-7 * len(cb)) {
            // Pushed along a line: every point seen along it lies on its section.
            s.kind = ExactSurface::Extrusion;
            const P d = settled(unit(cb)), u = square_(d), vv = cross(d, u);
            put(s.c, P{}), put(s.d, d);
            std::vector<std::array<double, 2>> prof;
            prof.reserve(n);
            for (const P &p : pts)
                prof.push_back({dot(p, u), dot(p, vv)});
            s.prof = thinned(prof, 400);
            return s;
        }
        const double c2 = dot(c, c);
        const P a = unit(c), onAxis = mean + cross(c, cb) * (size / c2);
        // Its climb along the axis (mm per radian): none when a plain turn about that axis already keeps it on itself
        // (the fit's own climb, from noise, is a few 0.00001 mm a turn on a turned face); else the climb that fits the
        // normals best: n . (a x (p - axis)) + h (n . a) = 0 at every point.
        double h = 0;
        {
            double worst = 0, top = 0, bottom = 0;
            for (std::size_t i = 0; i < n; ++i) {
                const P move = cross(a, pts[i] - onAxis);
                const double speed = len(move), na = dot(nrm[i], a), nm = dot(nrm[i], move);
                if (speed > 1e-9 * size)
                    worst = std::max(worst, std::abs(nm) / speed);
                top += na * nm, bottom += na * na;
            }
            if (worst > angleTol && bottom > 0)
                h = -top / bottom;
        }
        // h is the climb per radian turned about a; turned about -a it is the same (both the turn and the climb
        // change sides), so the hand doesn't change with which way d points.
        const P d = settled(a), foot = onAxis - d * dot(onAxis, d), u = square_(d), vv = cross(d, u);
        const double lead = 2 * M_PI * std::abs(h);
        put(s.c, foot), put(s.d, d);
        std::vector<std::array<double, 2>> prof;
        prof.reserve(n);
        for (const P &p : pts) {
            const P q = p - foot;
            const double z = dot(q, d);
            const double rho = std::hypot(dot(q, u), dot(q, vv));
            if (lead <= tol) {
                prof.push_back({rho, z});
            } else {
                const double t = std::atan2(dot(q, vv), dot(q, u));
                double zz = z - h * t;
                zz -= lead * std::floor(zz / lead);
                prof.push_back({rho, zz});
            }
        }
        if (lead <= tol) {
            // Turned about an axis. A straight section: a cone (one sloping both ways is no surface of one).
            double px, py, dx, dy;
            if (line2(prof, px, py, dx, dy) <= tol && std::abs(dx) > 1e-9 && std::abs(dy) > 1e-9) {
                // rho = px + (z - py) * dx / dy: the tip where rho is 0.
                const double slope = dx / dy, zTip = py - px / slope;
                double far = 0;
                for (const auto &q : prof)
                    far = std::max(far, q[1] - zTip);
                const P axis = far >= 0 ? d : d * -1;
                s.kind = ExactSurface::Cone;
                put(s.c, foot + d * zTip), put(s.d, axis);
                s.half = std::atan(std::abs(slope));
                return s;
            }
            s.kind = ExactSurface::Revolution;
            s.prof = thinned(prof, 400);
            return s;
        }
        s.kind = ExactSurface::Helical;
        s.lead = lead;
        s.hand = h > 0 ? 1 : -1;
        s.prof = thinned(prof, 400);
        return s;
    }
    s.kind = ExactSurface::Spline;
    s.c[0] = s.c[1] = s.c[2] = 0;
    std::vector<std::array<double, 6>> all;
    all.reserve(n);
    for (std::size_t i = 0; i < n; ++i)
        all.push_back({pts[i].x, pts[i].y, pts[i].z, nrm[i].x, nrm[i].y, nrm[i].z});
    s.pts = thinned(all, 2000);
    return s;
}

bool screwAbout(const std::vector<std::array<double, 6>> &given, const double at[3], const double along[3], double lead,
                double angleTol, ExactSurface &s, double *worstOut) {
    const std::size_t n = given.size();
    if (n < 12 || lead <= 0)
        return false;
    const P a = settled(unit(P{along[0], along[1], along[2]})), onAxis{at[0], at[1], at[2]};
    double best = 1e9, bestH = 0, turned = 0;
    for (const double sign : {0.0, 1.0, -1.0}) {   // 0: a plain turn (a crest or root's cylinder): not a screw face
        const double h = sign * lead / (2 * M_PI);
        double worst = 0;
        for (const auto &g : given) {
            const P q{g[0], g[1], g[2]}, nm = unit(P{g[3], g[4], g[5]});
            const P v = cross(a, q - onAxis) + a * h;
            const double speed = len(v);
            if (speed > 1e-12)
                worst = std::max(worst, std::abs(dot(nm, v)) / speed);
        }
        if (sign == 0)
            turned = worst;
        else if (worst < best)
            best = worst, bestH = h;
    }
    if (turned <= angleTol)
        return false;
    if (worstOut)
        *worstOut = best;
    if (best > angleTol)
        return false;
    // As recognizeSurface writes a screwed face: the foot of the axis, its direction, the section in (rho, z) a lead.
    const P d = a, foot = onAxis - d * dot(onAxis, d), u = square_(d), vv = cross(d, u);
    std::vector<std::array<double, 2>> prof;
    prof.reserve(n);
    for (const auto &g : given) {
        const P q = P{g[0], g[1], g[2]} - foot;
        const double t = std::atan2(dot(q, vv), dot(q, u));
        double zz = dot(q, d) - bestH * t;
        zz -= lead * std::floor(zz / lead);
        prof.push_back({std::hypot(dot(q, u), dot(q, vv)), zz});
    }
    s = ExactSurface();
    s.kind = ExactSurface::Helical;
    put(s.c, foot), put(s.d, d);
    s.lead = lead;
    s.hand = bestH > 0 ? 1 : -1;
    s.prof = thinned(prof, 400);
    return true;
}

} // namespace omamake
