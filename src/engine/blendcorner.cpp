#include "engine/blendcorner.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace omamake::blend {

namespace {

double dot(const P3 &a, const P3 &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
P3 sub(const P3 &a, const P3 &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
P3 add(const P3 &a, const P3 &b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
P3 mul(const P3 &a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
P3 cross(const P3 &a, const P3 &b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double len(const P3 &a) { return std::sqrt(dot(a, a)); }
P3 unit(const P3 &a) {
    const double l = len(a);
    return l > 0 ? mul(a, 1 / l) : a;
}

// The clamped cubic's knots over [0, 1] in `spans` equal spans, ends four times.
std::vector<double> clamped(int spans) {
    std::vector<double> k{0, 0, 0};
    for (int i = 0; i <= spans; ++i)
        k.push_back(double(i) / spans);
    k.insert(k.end(), {1, 1, 1});
    return k;
}

// The cubic basis at t in [0, 1]: the four non-zero ones (the first's index returned) and their slopes (The NURBS
// Book, A2.3, to first derivatives).
int basis(const std::vector<double> &k, int spans, double t, double N[4], double dN[4]) {
    t = std::clamp(t, 0.0, 1.0);
    const int span = std::clamp(int(std::floor(t * spans)), 0, spans - 1);
    const int s = span + 3;   // k[s] <= t < k[s + 1]
    double left[4], right[4], n[4][4];
    n[0][0] = 1;
    for (int j = 1; j <= 3; ++j) {
        left[j] = t - k[std::size_t(s + 1 - j)];
        right[j] = k[std::size_t(s + j)] - t;
        double saved = 0;
        for (int r = 0; r < j; ++r) {
            n[j][r] = right[r + 1] + left[j - r];
            const double tmp = n[r][j - 1] / n[j][r];
            n[r][j] = saved + right[r + 1] * tmp;
            saved = left[j - r] * tmp;
        }
        n[j][j] = saved;
    }
    for (int r = 0; r <= 3; ++r) {
        N[r] = n[r][3];
        double d = 0;
        if (r >= 1)
            d += n[r - 1][2] / n[3][r - 1];
        if (r <= 2)
            d -= n[r][2] / n[3][r];
        dN[r] = 3 * d;
    }
    return s - 3;
}

double ease(double q) {
    q = std::clamp(q, 0.0, 1.0);
    return q * q * (3 - 2 * q);
}

} // namespace

double Patch::greville(int i) const {
    const std::vector<double> k = clamped(spans);
    return (k[std::size_t(i) + 1] + k[std::size_t(i) + 2] + k[std::size_t(i) + 3]) / 3;
}

double Patch::target(double x, double y) const {
    const std::size_t count = corners.size();
    double total = 0, sum = 0;
    for (std::size_t i = 0; i < count; ++i) {
        double w = 1;
        for (std::size_t j = 0; j < count; ++j)
            if (j != i) {
                const double d = edge[j][0] * x + edge[j][1] * y + edge[j][2];
                w *= d * d;
            }
        total += w;
        sum += w * (rise[i][0] * x + rise[i][1] * y + rise[i][2]);
    }
    return total > 1e-300 ? sum / total : 0.0;   // at a patch corner every weight is 0: 0 there
}

P2 Patch::flatAt(double s, double t, P2 *ds, P2 *dt) const {
    const P2 &c0 = corners[0], &c1 = corners[1], &c2 = corners[2];
    if (triangle()) {
        const P2 w{(1 - t) * c1[0] + t * c2[0] - c0[0], (1 - t) * c1[1] + t * c2[1] - c0[1]};
        if (ds)
            *ds = w;
        if (dt)
            *dt = {s * (c2[0] - c1[0]), s * (c2[1] - c1[1])};
        return {c0[0] + s * w[0], c0[1] + s * w[1]};
    }
    const P2 &c3 = corners[3];
    if (ds)
        *ds = {(1 - t) * (c1[0] - c0[0]) + t * (c2[0] - c3[0]), (1 - t) * (c1[1] - c0[1]) + t * (c2[1] - c3[1])};
    if (dt)
        *dt = {(1 - s) * (c3[0] - c0[0]) + s * (c2[0] - c1[0]), (1 - s) * (c3[1] - c0[1]) + s * (c2[1] - c1[1])};
    const double a = (1 - s) * (1 - t), b = s * (1 - t), c = s * t, d = (1 - s) * t;
    return {a * c0[0] + b * c1[0] + c * c2[0] + d * c3[0], a * c0[1] + b * c1[1] + c * c2[1] + d * c3[1]};
}

double Patch::height(double s, double t, double *hs, double *ht) const {
    const std::vector<double> k = clamped(spans);
    double Ns[4], dNs[4], Nt[4], dNt[4];
    const int is = basis(k, spans, s, Ns, dNs), it = basis(k, spans, t, Nt, dNt);
    const int m = poles();
    double h = 0, gs = 0, gt = 0;
    for (int a = 0; a < 4; ++a)
        for (int b = 0; b < 4; ++b) {
            const double c = coef[std::size_t((is + a) * m + it + b)];
            h += Ns[a] * Nt[b] * c;
            gs += dNs[a] * Nt[b] * c;
            gt += Ns[a] * dNt[b] * c;
        }
    if (hs)
        *hs = gs;
    if (ht)
        *ht = gt;
    return h;
}

P3 Patch::point(double s, double t) const {
    P3 ps, pt;
    return point(s, t, ps, pt);
}

P3 Patch::point(double s, double t, P3 &ps, P3 &pt) const {
    P2 xs, xt;
    const P2 x = flatAt(s, t, &xs, &xt);
    double hs = 0, ht = 0;
    const double h = height(s, t, &hs, &ht);
    ps = add(add(mul(u, xs[0]), mul(v, xs[1])), mul(n, hs));
    pt = add(add(mul(u, xt[0]), mul(v, xt[1])), mul(n, ht));
    return add(add(add(o, mul(u, x[0])), mul(v, x[1])), mul(n, h));
}

P2 Patch::param(const P3 &p) const {
    const P3 q = sub(p, o);
    const double x = dot(q, u), y = dot(q, v);
    if (triangle()) {
        const P2 &a = corners[0], &b = corners[1], &c = corners[2];
        const double det = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
        const double l1 = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / det;
        const double l2 = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / det;
        const double s = l1 + l2;
        return {s, std::abs(s) > 1e-14 ? l2 / s : 0.0};
    }
    double s = 0.5, t = 0.5;
    for (int k = 0; k < 12; ++k) {
        P2 xs, xt;
        const P2 f = flatAt(s, t, &xs, &xt);
        const double ex = x - f[0], ey = y - f[1], det = xs[0] * xt[1] - xt[0] * xs[1];
        if (std::abs(det) < 1e-300)
            break;
        s += (ex * xt[1] - xt[0] * ey) / det;
        t += (xs[0] * ey - ex * xs[1]) / det;
    }
    return {s, t};
}

double Patch::off(const P3 &p, P3 *normal) const {
    P2 w = param(p);
    w = {std::clamp(w[0], 0.0, 1.0), std::clamp(w[1], 0.0, 1.0)};
    P3 s, ps, pt;
    for (int k = 0; k < 8; ++k) {   // the foot, made square to the surface
        s = point(w[0], w[1], ps, pt);
        const P3 q = sub(p, s);
        const double a = dot(ps, ps), b = dot(ps, pt), c = dot(pt, pt), det = a * c - b * b;
        if (det <= 1e-300)
            break;
        const double r1 = dot(q, ps), r2 = dot(q, pt);
        w = {std::clamp(w[0] + (c * r1 - b * r2) / det, 0.0, 1.0), std::clamp(w[1] + (a * r2 - b * r1) / det, 0.0, 1.0)};
    }
    s = point(w[0], w[1], ps, pt);
    P3 m = cross(ps, pt);
    m = len(m) > 1e-300 ? unit(m) : n;   // a triangle's folded corner: the patch's own normal
    if (normal)
        *normal = m;
    return std::abs(dot(sub(p, s), m));
}

bool Patch::same(const Patch &b, double tol) const {
    if (b.corners.size() != corners.size() || dot(n, b.n) < 1 - 1e-9)
        return false;
    for (const P2 &c : corners) {
        const P3 p = add(add(o, mul(u, c[0])), mul(v, c[1]));
        bool found = false;
        for (const P2 &d : b.corners)
            found = found || len(sub(p, add(add(b.o, mul(b.u, d[0])), mul(b.v, d[1])))) <= tol;
        if (!found)
            return false;
    }
    for (const P2 &w : {P2{0.5, 0.5}, P2{0.3, 0.7}, P2{0.7, 0.2}})
        if (b.off(point(w[0], w[1])) > tol)
            return false;
    return true;
}

void Patch::triangles(int level, std::vector<P2> &st, std::vector<std::array<int, 3>> &tris, std::vector<int> &rim,
                      std::vector<int> &rimEdge) const {
    st.clear(), tris.clear(), rim.clear(), rimEdge.clear();
    const int L = std::max(2, level);
    std::vector<int> index(std::size_t((L + 1) * (L + 1)));
    for (int i = 0; i <= L; ++i)
        for (int j = 0; j <= L; ++j) {
            if (triangle() && i == 0 && j > 0) {   // the folded side: one point
                index[std::size_t(j)] = index[0];
                continue;
            }
            index[std::size_t(i * (L + 1) + j)] = int(st.size());
            st.push_back({double(i) / L, double(j) / L});
        }
    const auto at = [&](int i, int j) { return index[std::size_t(i * (L + 1) + j)]; };
    P2 xs, xt;
    flatAt(0.5, 0.5, &xs, &xt);
    const bool turn = xs[0] * xt[1] - xs[1] * xt[0] < 0;   // never for a patch given anticlockwise; kept safe
    const auto put = [&](int a, int b, int c) {
        if (a == b || b == c || a == c)
            return;
        tris.push_back(turn ? std::array<int, 3>{a, c, b} : std::array<int, 3>{a, b, c});
    };
    for (int i = 0; i < L; ++i)
        for (int j = 0; j < L; ++j) {
            put(at(i, j), at(i + 1, j), at(i + 1, j + 1));
            put(at(i, j), at(i + 1, j + 1), at(i, j + 1));
        }
    // The outline: t = 0 (edge 0), s = 1 (edge 1), t = 1 backwards (edge 2), s = 0 backwards (edge 3; a triangle's is
    // its folded corner).
    for (int i = 0; i < L; ++i)
        rim.push_back(at(i, 0)), rimEdge.push_back(0);
    for (int j = 0; j < L; ++j)
        rim.push_back(at(L, j)), rimEdge.push_back(1);
    for (int i = L; i > 0; --i)
        rim.push_back(at(i, L)), rimEdge.push_back(2);
    if (!triangle())
        for (int j = L; j > 0; --j)
            rim.push_back(at(0, j)), rimEdge.push_back(3);
    if (turn) {
        std::reverse(rim.begin(), rim.end());
        std::reverse(rimEdge.begin(), rimEdge.end());
    }
}

std::string Patch::bytes() const {
    std::vector<double> d;
    for (const P3 *a : {&o, &u, &v, &n})
        d.insert(d.end(), a->begin(), a->end());
    d.insert(d.end(), {size, double(spans), double(corners.size())});
    for (const P2 &c : corners)
        d.insert(d.end(), c.begin(), c.end());
    for (const P3 &r : rise)
        d.insert(d.end(), r.begin(), r.end());
    for (const P3 &e : edge)
        d.insert(d.end(), e.begin(), e.end());
    d.insert(d.end(), coef.begin(), coef.end());
    d.insert(d.end(), {fitOff, slopeOff});
    return std::string(reinterpret_cast<const char *>(d.data()), d.size() * sizeof(double));
}

bool Patch::fromBytes(const std::string &in, Patch &out) {
    if (in.size() % sizeof(double))
        return false;
    std::vector<double> d(in.size() / sizeof(double));
    std::memcpy(d.data(), in.data(), in.size());
    std::size_t at = 0;
    const auto need = [&](std::size_t k) { return at + k <= d.size(); };
    if (!need(15))
        return false;
    Patch p;
    for (P3 *a : {&p.o, &p.u, &p.v, &p.n})
        for (double &x : *a)
            x = d[at++];
    p.size = d[at++];
    const double spans = d[at++], count = d[at++];
    if (!(spans >= 1 && spans <= 64 && (count == 3 || count == 4)))
        return false;
    p.spans = int(spans);
    const std::size_t nc = std::size_t(count), m = std::size_t(p.poles());
    if (!need(nc * 8 + m * m + 2))
        return false;
    p.corners.resize(nc), p.rise.resize(nc), p.edge.resize(nc);
    for (P2 &c : p.corners)
        c = {d[at], d[at + 1]}, at += 2;
    for (P3 &r : p.rise)
        r = {d[at], d[at + 1], d[at + 2]}, at += 3;
    for (P3 &e : p.edge)
        e = {d[at], d[at + 1], d[at + 2]}, at += 3;
    p.coef.assign(d.begin() + long(at), d.begin() + long(at + m * m));
    at += m * m;
    p.fitOff = d[at++], p.slopeOff = d[at++];
    if (at != d.size())
        return false;
    out = std::move(p);
    return true;
}

bool make(const std::vector<P3> &corners, const std::vector<P3> &besideNormals, Patch &out, std::string &why) {
    const std::size_t count = corners.size();
    if (count < 3 || count > 4 || besideNormals.size() != count) {
        why = count > 4 ? "the corner patch has more than four edges" : "a corner patch needs three or four edges";
        return false;
    }
    P3 mid{0, 0, 0};
    for (const P3 &c : corners)
        mid = add(mid, mul(c, 1.0 / count));
    P3 n{0, 0, 0};   // Newell's normal: the patch's own turn
    double size = 0;
    for (std::size_t i = 0; i < count; ++i) {
        const P3 &a = corners[i], &b = corners[(i + 1) % count];
        n = add(n, cross(sub(a, mid), sub(b, mid)));
        size = std::max(size, len(sub(b, a)));
    }
    if (!(size > 0) || len(n) <= 1e-12 * size * size) {
        why = "the corner patch has no area";
        return false;
    }
    n = unit(n);
    double outward = 0;   // n out of the body: the faces beside lean out the same way
    for (const P3 &m : besideNormals)
        outward += dot(m, n);
    const bool flipped = outward < 0;
    if (flipped)
        n = mul(n, -1);
    for (const P3 &c : corners)
        if (std::abs(dot(sub(c, mid), n)) > 1e-6 * size) {
            why = "the corner patch isn't flat";
            return false;
        }
    Patch p;
    p.o = mid;
    p.n = n;
    p.u = unit(sub(corners[0], mid));
    p.v = cross(n, p.u);
    p.size = size;
    std::vector<P3> order(corners.begin(), corners.end()), beside(besideNormals.begin(), besideNormals.end());
    if (flipped) {   // anticlockwise seen from n: the other way round, each edge keeping its face
        std::reverse(order.begin(), order.end());
        const std::vector<P3> was = beside;
        for (std::size_t i = 0; i < count; ++i)
            beside[i] = was[(2 * count - 2 - i) % count];
    }
    for (const P3 &c : order)
        p.corners.push_back({dot(sub(c, mid), p.u), dot(sub(c, mid), p.v)});
    for (std::size_t i = 0; i < count; ++i) {
        const P2 &a = p.corners[i], &b = p.corners[(i + 1) % count];
        const double dx = b[0] - a[0], dy = b[1] - a[1], l = std::hypot(dx, dy);
        const double ex = -dy / l, ey = dx / l;   // inside: left of a -> b
        p.edge.push_back({ex, ey, -(ex * a[0] + ey * a[1])});
        // The face beside as a height over the plane: m.(o + x u + y v + h n - A) = 0.
        const P3 &m = beside[i];
        const double mn = dot(m, n);
        if (std::abs(mn) < 1e-9) {
            why = "a face beside the corner patch stands square to it";
            return false;
        }
        p.rise.push_back({-dot(m, p.u) / mn, -dot(m, p.v) / mn, -dot(m, sub(mid, order[i])) / mn});
    }
    for (std::size_t i = 0; i < count; ++i) {
        const P2 &a = p.corners[i], &b = p.corners[(i + 1) % count], &c = p.corners[(i + 2) % count];
        if ((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]) <= 1e-12 * size * size) {
            why = "the corner patch isn't convex";
            return false;
        }
    }
    for (const P3 &r : p.rise)
        if (r[2] <= 1e-9 * size) {
            why = "a face beside the corner patch doesn't stand above it (a hollow corner)";
            return false;
        }

    // The heights: least squares over the inner control heights (the outer ones 0). Values: the blend target on a
    // grid, never above the lowest bevel there; slopes: across each edge, the face beside's, faded toward the patch
    // corners; a little bending kept down. Each control height kept between 0 and the lowest bevel at its spot: a
    // B-spline lies within its control heights, and a bevel's plane over the patch is itself the B-spline whose
    // control heights are its heights at those spots, so the surface then never dips below the patch (the corner is
    // only ever filled, never dug) nor rises above a bevel around it (it stays inside the chamfered body), anywhere.
    p.spans = 24;
    const int m = p.poles(), inner = m - 2, unknowns = inner * inner;
    const std::vector<double> k = clamped(p.spans);
    const auto slot = [&](int i, int j) { return (i < 1 || j < 1 || i > m - 2 || j > m - 2) ? -1 : (i - 1) * inner + (j - 1); };
    const auto lowestBevel = [&](double s, double t) {
        const P2 x = p.flatAt(s, t);
        double c = 1e300;
        for (const P3 &r : p.rise)
            c = std::min(c, r[0] * x[0] + r[1] * x[1] + r[2]);
        return c;
    };
    const int G = 48;
    std::vector<P2> grid;
    std::vector<double> value;
    for (int a = 0; a < G; ++a)
        for (int b = 0; b < G; ++b) {
            grid.push_back({(a + 0.5) / G, (b + 0.5) / G});
            const P2 x = p.flatAt(grid.back()[0], grid.back()[1]);
            value.push_back(std::min(p.target(x[0], x[1]), lowestBevel(grid.back()[0], grid.back()[1])));
        }
    std::vector<double> top(static_cast<std::size_t>(unknowns), 0.0);   // each control height's most: the lowest bevel at its spot
    for (int i = 1; i < m - 1; ++i)
        for (int j = 1; j < m - 1; ++j)
            top[std::size_t(slot(i, j))] = std::max(0.0, lowestBevel(p.greville(i), p.greville(j)));
    struct Slope {
        double s, t, want, w;
        int edge;
    };
    std::vector<Slope> slopes;
    for (std::size_t e = 0; e < count; ++e) {
        const double want = p.rise[e][0] * p.edge[e][0] + p.rise[e][1] * p.edge[e][1];
        for (int q = 1; q < 48; ++q) {
            const double tau = q / 48.0;
            double s = 0, t = 0;
            switch (e) {
            case 0: s = tau, t = 0; break;
            case 1: s = 1, t = tau; break;
            case 2: s = 1 - tau, t = 1; break;
            default: s = 0, t = 1 - tau; break;
            }
            slopes.push_back({s, t, want * ease(tau / 0.1) * ease((1 - tau) / 0.1), 100.0 * size * size, int(e)});
        }
    }
    std::vector<double> A(std::size_t(unknowns) * unknowns, 0.0), rhs(std::size_t(unknowns), 0.0);
    const auto row = [&](const int idx[16], const double val[16], double want, double weight) {
        for (int r = 0; r < 16; ++r) {
            if (idx[r] < 0)
                continue;
            rhs[std::size_t(idx[r])] += weight * val[r] * want;
            for (int c = 0; c < 16; ++c)
                if (idx[c] >= 0)
                    A[std::size_t(idx[r]) * unknowns + idx[c]] += weight * val[r] * val[c];
        }
    };
    for (std::size_t q = 0; q < grid.size(); ++q) {
        double Ns[4], dNs[4], Nt[4], dNt[4];
        const int is = basis(k, p.spans, grid[q][0], Ns, dNs), it = basis(k, p.spans, grid[q][1], Nt, dNt);
        int idx[16];
        double val[16];
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b)
                idx[a * 4 + b] = slot(is + a, it + b), val[a * 4 + b] = Ns[a] * Nt[b];
        row(idx, val, value[q], 1.0);
    }
    for (const Slope &sl : slopes) {
        // slope across = inward . grad h, grad h = J^-T (h_s, h_t): (J^-1 inward) . (h_s, h_t)
        P2 xs, xt;
        p.flatAt(sl.s, sl.t, &xs, &xt);
        const double det = xs[0] * xt[1] - xt[0] * xs[1];
        if (std::abs(det) < 1e-3 * size * size)
            continue;   // by a triangle's folded corner
        const double ix = p.edge[std::size_t(sl.edge)][0], iy = p.edge[std::size_t(sl.edge)][1];
        const double w0 = (xt[1] * ix - xt[0] * iy) / det, w1 = (-xs[1] * ix + xs[0] * iy) / det;
        double Ns[4], dNs[4], Nt[4], dNt[4];
        const int is = basis(k, p.spans, sl.s, Ns, dNs), it = basis(k, p.spans, sl.t, Nt, dNt);
        int idx[16];
        double val[16];
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b)
                idx[a * 4 + b] = slot(is + a, it + b), val[a * 4 + b] = w0 * dNs[a] * Nt[b] + w1 * Ns[a] * dNt[b];
        row(idx, val, sl.want, sl.w);
    }
    const double bend = 1e-4 * double(grid.size()) / unknowns;
    const auto smooth = [&](int a0, int b0, int a1, int b1, int a2, int b2) {
        const int kk[3] = {slot(a0, b0), slot(a1, b1), slot(a2, b2)};
        const double w[3] = {1, -2, 1};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                if (kk[r] >= 0 && kk[c] >= 0)
                    A[std::size_t(kk[r]) * unknowns + kk[c]] += bend * w[r] * w[c];
    };
    for (int i = 0; i < m; ++i)
        for (int j = 0; j < m; ++j) {
            if (i + 2 < m)
                smooth(i, j, i + 1, j, i + 2, j);
            if (j + 2 < m)
                smooth(i, j, i, j + 1, i, j + 2);
        }
    // Solved, then any control height past its bounds held at that bound and the rest solved again, until none is.
    // Cholesky in the band: a control height only meets those within 3 rows and 3 columns of it.
    const int band = 3 * inner + 3;
    std::vector<signed char> held(std::size_t(unknowns), 0);   // 0 free, -1 at 0, +1 at its top
    std::vector<double> x;
    for (int round = 0;; ++round) {
        if (round > unknowns) {
            why = "the corner's surface couldn't be kept between the patch and the bevels";
            return false;
        }
        std::vector<double> M(A), r(rhs);
        const auto at = [&](int i, int j) -> double & { return M[std::size_t(i) * unknowns + j]; };
        for (int c = 0; c < unknowns; ++c) {
            if (!held[std::size_t(c)])
                continue;
            const double v = held[std::size_t(c)] > 0 ? top[std::size_t(c)] : 0.0;
            for (int i = std::max(0, c - band); i <= std::min(unknowns - 1, c + band); ++i) {
                if (!held[std::size_t(i)])
                    r[std::size_t(i)] -= at(i, c) * v;
                at(i, c) = 0;
                at(c, i) = 0;
            }
            at(c, c) = 1;
            r[std::size_t(c)] = v;
        }
        for (int j = 0; j < unknowns; ++j) {
            const int lo = std::max(0, j - band);
            double d = at(j, j);
            for (int q = lo; q < j; ++q)
                d -= at(j, q) * at(j, q);
            if (!(d > 0)) {
                why = "the corner's surface couldn't be worked out";
                return false;
            }
            at(j, j) = std::sqrt(d);
            for (int i = j + 1; i <= std::min(unknowns - 1, j + band); ++i) {
                double v = at(i, j);
                for (int q = std::max(lo, i - band); q < j; ++q)
                    v -= at(i, q) * at(j, q);
                at(i, j) = v / at(j, j);
            }
        }
        x = r;
        for (int i = 0; i < unknowns; ++i) {
            for (int q = std::max(0, i - band); q < i; ++q)
                x[std::size_t(i)] -= at(i, q) * x[std::size_t(q)];
            x[std::size_t(i)] /= at(i, i);
        }
        for (int i = unknowns - 1; i >= 0; --i) {
            for (int q = i + 1; q <= std::min(unknowns - 1, i + band); ++q)
                x[std::size_t(i)] -= at(q, i) * x[std::size_t(q)];
            x[std::size_t(i)] /= at(i, i);
        }
        bool more = false;
        for (int c = 0; c < unknowns; ++c)
            if (!held[std::size_t(c)] && (x[std::size_t(c)] > top[std::size_t(c)] || x[std::size_t(c)] < 0)) {
                held[std::size_t(c)] = x[std::size_t(c)] < 0 ? -1 : 1;
                more = true;
            }
        if (!more)
            break;
    }
    p.coef.assign(std::size_t(m * m), 0.0);
    for (int i = 1; i < m - 1; ++i)
        for (int j = 1; j < m - 1; ++j) {
            const std::size_t c = std::size_t(slot(i, j));
            // exactly within its bounds (a held one is its bound already)
            p.coef[std::size_t(i * m + j)] = held[c] > 0 ? top[c] : held[c] < 0 ? 0.0 : std::clamp(x[c], 0.0, top[c]);
        }
    for (const P2 &w : grid) {
        const P2 x = p.flatAt(w[0], w[1]);
        p.fitOff = std::max(p.fitOff, std::abs(p.height(w[0], w[1]) - std::min(p.target(x[0], x[1]), lowestBevel(w[0], w[1]))));
    }
    for (const Slope &sl : slopes) {   // the middle 80 % of each edge
        const double tau = sl.edge == 0 ? sl.s : sl.edge == 1 ? sl.t : sl.edge == 2 ? 1 - sl.s : 1 - sl.t;
        if (tau < 0.1 || tau > 0.9)
            continue;
        P2 xs, xt;
        p.flatAt(sl.s, sl.t, &xs, &xt);
        const double det = xs[0] * xt[1] - xt[0] * xs[1];
        if (std::abs(det) < 1e-3 * size * size)
            continue;
        const double ix = p.edge[std::size_t(sl.edge)][0], iy = p.edge[std::size_t(sl.edge)][1];
        const double w0 = (xt[1] * ix - xt[0] * iy) / det, w1 = (-xs[1] * ix + xs[0] * iy) / det;
        double hs = 0, ht = 0;
        p.height(sl.s, sl.t, &hs, &ht);
        const double want = p.rise[std::size_t(sl.edge)][0] * ix + p.rise[std::size_t(sl.edge)][1] * iy;
        p.slopeOff = std::max(p.slopeOff, std::abs(std::atan(w0 * hs + w1 * ht) - std::atan(want)));
    }
    out = std::move(p);
    return true;
}

} // namespace omamake::blend
