// GB-093 wall clearance (wallclear.h), shared by both engines: moved here unchanged from the Heavy engine
// (2026-11-26) so the Lite engine does exactly the same; each engine only hands over its bodies' triangles.
#include "engine/wallclear.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <unordered_map>

namespace omamake {

namespace {

bool triangleInBox(const double centre[3], const double half[3], const double (&corner)[3][3]) {
    // Akenine-Moeller's separating axis test: the box's 3 axes, the triangle's normal, and the 9 crossings.
    double v[3][3], e[3][3];
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k)
            v[i][k] = corner[i][k] - centre[k];
    for (int i = 0; i < 3; ++i)
        for (int k = 0; k < 3; ++k)
            e[i][k] = v[(i + 1) % 3][k] - v[i][k];
    for (int k = 0; k < 3; ++k) {
        const double lo = std::min({v[0][k], v[1][k], v[2][k]}), hi = std::max({v[0][k], v[1][k], v[2][k]});
        if (lo > half[k] || hi < -half[k])
            return false;
    }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double axis[3] = {0, 0, 0};   // box axis i crossed with edge j
            const int a = (i + 1) % 3, b = (i + 2) % 3;
            axis[a] = -e[j][b];
            axis[b] = e[j][a];
            double lo = INFINITY, hi = -INFINITY;
            for (int t = 0; t < 3; ++t) {
                const double d = axis[0] * v[t][0] + axis[1] * v[t][1] + axis[2] * v[t][2];
                lo = std::min(lo, d);
                hi = std::max(hi, d);
            }
            const double r = half[0] * std::abs(axis[0]) + half[1] * std::abs(axis[1]) + half[2] * std::abs(axis[2]);
            if (lo > r || hi < -r)
                return false;
        }
    const double n[3] = {e[0][1] * e[1][2] - e[0][2] * e[1][1], e[0][2] * e[1][0] - e[0][0] * e[1][2], e[0][0] * e[1][1] - e[0][1] * e[1][0]};
    const double d = n[0] * v[0][0] + n[1] * v[0][1] + n[2] * v[0][2];
    return std::abs(d) <= half[0] * std::abs(n[0]) + half[1] * std::abs(n[1]) + half[2] * std::abs(n[2]);
}

} // namespace

// GB-093 (owner, 2026-11-17): see engine.h. A cut whose profile was projected from the bodies it cuts
// has walls lying on the bodies' own walls; OpenCascade's Boolean then has to settle faces a hair apart
// and can leave a sliver solid and a loosened corner (b205d, 2026-11-17: 0.377 mm). Each such step is
// moved off its wall into the empty side, so the tool's wall and the body's never coincide. The bodies are
// read from their triangles (every shown body has them): a step is on a wall where triangles on one side
// of it have an edge along it (a wall straight along the push, or a slanting face whose edge is the
// outline, as at a hole's narrowest ring), and it moves only if no triangle at all lies in the strip it
// would cross, over the whole push.
std::string clearWallsOn(Profile &profile, const Placement &place, double from, double to, std::size_t bodyCount,
                         const std::vector<WallTriangle> &triangles, const std::vector<WallBox> &boxes, double gap,
                         std::chrono::steady_clock::time_point started) {
    constexpr double kOn = 0.001;      // a triangle corner this close to a step's line is on it (mm)
    constexpr double kAcross = 0.05;   // a triangle facing less across the step than this touches it along no wall
    constexpr double kCell = 1.0;      // the triangles' grid on the sketch (mm)
    if (gap <= 0 || bodyCount == 0 || std::abs(to - from) < 1e-9)
        return {};
    const double o[3] = {place.origin[0], place.origin[1], place.origin[2]};
    double X[3] = {place.x[0], place.x[1], place.x[2]}, Y[3] = {place.y[0], place.y[1], place.y[2]};
    const auto unit = [](double (&v)[3]) {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        for (double &c : v)
            c /= l;
    };
    unit(X);
    unit(Y);
    double N[3] = {X[1] * Y[2] - X[2] * Y[1], X[2] * Y[0] - X[0] * Y[2], X[0] * Y[1] - X[1] * Y[0]};
    unit(N);
    const double hlo = std::min(from, to), hhi = std::max(from, to);
    // Every triangle of the bodies within the push, in the sketch's terms (u, v along it, h along the
    // push), with its normal out of the material. A face with no triangles is kept as its box: it stops a
    // move across it and is on no wall. A curved face's triangles stand off it by up to their deflection.
    struct Tri {
        double p[3][3] = {};
        double a = 0, b = 0;           // the outward normal's (u, v) part
        double pad = 0;
        bool flat = true, box = false;
        double lo[3] = {INFINITY, INFINITY, INFINITY}, hi[3] = {-INFINITY, -INFINITY, -INFINITY};
    };
    std::vector<Tri> tris;
    auto into = [&](const double (&q)[3], double (&at)[3]) {
        const double r[3] = {q[0] - o[0], q[1] - o[1], q[2] - o[2]};
        at[0] = r[0] * X[0] + r[1] * X[1] + r[2] * X[2];
        at[1] = r[0] * Y[0] + r[1] * Y[1] + r[2] * Y[2];
        at[2] = r[0] * N[0] + r[1] * N[1] + r[2] * N[2];
    };
    for (const WallTriangle &w : triangles) {
        Tri t;
        t.flat = w.flat;
        t.pad = w.pad;
        for (int c = 0; c < 3; ++c)
            into(w.p[c], t.p[c]);
        const double e1[3] = {w.p[1][0] - w.p[0][0], w.p[1][1] - w.p[0][1], w.p[1][2] - w.p[0][2]};
        const double e2[3] = {w.p[2][0] - w.p[0][0], w.p[2][1] - w.p[0][1], w.p[2][2] - w.p[0][2]};
        const double n[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
        const double m = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (m > 1e-18) {
            t.a = (n[0] * X[0] + n[1] * X[1] + n[2] * X[2]) / m;
            t.b = (n[0] * Y[0] + n[1] * Y[1] + n[2] * Y[2]) / m;
        }
        for (int i = 0; i < 3; ++i)
            for (int k = 0; k < 3; ++k) {
                t.lo[k] = std::min(t.lo[k], t.p[i][k]);
                t.hi[k] = std::max(t.hi[k], t.p[i][k]);
            }
        if (t.hi[2] < hlo - kOn - t.pad || t.lo[2] > hhi + kOn + t.pad)
            continue;                   // wholly above or below the push
        tris.push_back(t);
    }
    const int bare = int(boxes.size());
    for (const WallBox &w : boxes) {
        Tri t;
        t.box = true;
        t.flat = false;
        for (int k = 0; k < 8; ++k) {
            const double corner[3] = {(k & 1) ? w.hi[0] : w.lo[0], (k & 2) ? w.hi[1] : w.lo[1], (k & 4) ? w.hi[2] : w.lo[2]};
            double at[3];
            into(corner, at);
            for (int j = 0; j < 3; ++j) {
                t.lo[j] = std::min(t.lo[j], at[j]);
                t.hi[j] = std::max(t.hi[j], at[j]);
            }
        }
        if (!(t.hi[2] < hlo - kOn || t.lo[2] > hhi + kOn))
            tris.push_back(t);
    }
    if (tris.empty())
        return {};
    double gu = INFINITY, gv = INFINITY;
    for (const Tri &t : tris) {
        gu = std::min(gu, t.lo[0]);
        gv = std::min(gv, t.lo[1]);
    }
    auto cellKey = [](long long iu, long long iv) { return (iu << 32) ^ (iv & 0xffffffffLL); };
    std::unordered_map<long long, std::vector<int>> grid;
    for (int k = 0; k < int(tris.size()); ++k) {
        const Tri &t = tris[k];
        const long long u0 = (long long)std::floor((t.lo[0] - t.pad - gu) / kCell), u1 = (long long)std::floor((t.hi[0] + t.pad - gu) / kCell);
        const long long v0 = (long long)std::floor((t.lo[1] - t.pad - gv) / kCell), v1 = (long long)std::floor((t.hi[1] + t.pad - gv) / kCell);
        for (long long iu = u0; iu <= u1; ++iu)
            for (long long iv = v0; iv <= v1; ++iv)
                grid[cellKey(iu, iv)].push_back(k);
    }
    std::vector<int> seen(tris.size(), -1);
    int query = 0;
    std::vector<int> near;
    auto gather = [&](double ulo, double uhi, double vlo, double vhi) {
        near.clear();
        ++query;
        for (long long iu = (long long)std::floor((ulo - gu) / kCell); iu <= (long long)std::floor((uhi - gu) / kCell); ++iu)
            for (long long iv = (long long)std::floor((vlo - gv) / kCell); iv <= (long long)std::floor((vhi - gv) / kCell); ++iv) {
                const auto cell = grid.find(cellKey(iu, iv));
                if (cell == grid.end())
                    continue;
                for (const int k : cell->second)
                    if (seen[k] != query) {
                        seen[k] = query;
                        near.push_back(k);
                    }
            }
    };
    // Whether the strip a step from p to q would move across, toward `side` of it (+1 its left), holds no
    // triangle of any body: short of the step's ends, and of the push's own ends, by 0.001 mm.
    auto stripClear = [&](const Point2 &p, const Point2 &q, double side) {
        const double len = std::hypot(q.x - p.x, q.y - p.y);
        const double tx = (q.x - p.x) / len, ty = (q.y - p.y) / len, nx = -ty, ny = tx;
        const double reach = gap + 2 * kOn;
        gather(std::min(p.x, q.x) - reach, std::max(p.x, q.x) + reach, std::min(p.y, q.y) - reach, std::max(p.y, q.y) + reach);
        const double half[3] = {std::max(0.0, len / 2 - kOn), gap / 2, std::max(0.0, (hhi - hlo) / 2 - kOn)};
        const double centre[3] = {len / 2, kOn + gap / 2, (hlo + hhi) / 2};
        for (const int n : near) {
            const Tri &t = tris[n];
            if (t.box) {
                // its box against the strip's, in the sketch's terms: conservative
                const double su[2] = {std::min(p.x, q.x) + std::min(0.0, side * gap * nx), std::max(p.x, q.x) + std::max(0.0, side * gap * nx)};
                const double sv[2] = {std::min(p.y, q.y) + std::min(0.0, side * gap * ny), std::max(p.y, q.y) + std::max(0.0, side * gap * ny)};
                if (t.lo[0] < su[1] && t.hi[0] > su[0] && t.lo[1] < sv[1] && t.hi[1] > sv[0] && t.lo[2] < hhi - kOn && t.hi[2] > hlo + kOn) {
                    return false;
                }
                continue;
            }
            double c[3][3];
            for (int j = 0; j < 3; ++j) {
                const double du = t.p[j][0] - p.x, dv = t.p[j][1] - p.y;
                c[j][0] = du * tx + dv * ty;
                c[j][1] = side * (du * nx + dv * ny);
                c[j][2] = t.p[j][2];
            }
            const double grown[3] = {half[0] + t.pad, half[1] + t.pad, half[2] + t.pad};
            if (triangleInBox(centre, grown, c)) {
                return false;
            }
        }
        return true;
    };
    int steps = 0, onWall = 0, moved = 0, blocked = 0, twoWay = 0, curved = 0, reverted = 0, followed = 0;
    std::string perLoop;        // "loop:moved/on a wall" for each loop with a step on a wall
    for (std::size_t i = 0; i < profile.loops.size(); ++i) {
        std::vector<Point2> &loop = profile.loops[i];
        const std::size_t count = loop.size();
        if (count < 3)
            continue;
        const bool arcs = i < profile.centres.size() && profile.centres[i].size() == count;
        const bool sized = arcs && i < profile.radii.size() && profile.radii[i].size() == count;
        const bool tagged = i < profile.onCurve.size() && profile.onCurve[i].size() == count && i < profile.along.size()
                            && profile.along[i].size() == count;
        std::vector<char> fixed(count, 0);
        const int movedBefore = moved, onWallBefore = onWall;
        std::vector<Point2> shift(count, Point2{0, 0});
        bool any = false;
        for (std::size_t k = 0; k < count; ++k) {
            if ((arcs && !std::isnan(profile.centres[i][k].x)) || (tagged && profile.onCurve[i][k] >= 0)) {
                fixed[k] = 1;           // an arc or a curve: built exactly from its ends, left as it is
                ++curved;
                continue;
            }
            const Point2 p = loop[k], q = loop[(k + 1) % count];
            const double len = std::hypot(q.x - p.x, q.y - p.y);
            if (len < 1e-12)
                continue;
            ++steps;
            const double tx = (q.x - p.x) / len, ty = (q.y - p.y) / len, nx = -ty, ny = tx;
            const double reach = gap + 2 * kOn;
            gather(std::min(p.x, q.x) - reach, std::max(p.x, q.x) + reach, std::min(p.y, q.y) - reach, std::max(p.y, q.y) + reach);
            // How much of the step has triangles along it facing left (material on its right: cover[0])
            // or right (cover[1]).
            double cover[2] = {0, 0};
            for (const int n : near) {
                const Tri &t = tris[n];
                if (t.box || !t.flat)
                    continue;
                const double across = t.a * nx + t.b * ny;
                if (std::abs(across) < kAcross)
                    continue;
                const double sign = across > 0 ? 1.0 : -1.0;
                int on = 0;
                double smin = INFINITY, smax = -INFINITY, hmin = INFINITY, hmax = -INFINITY;
                bool behind = true;     // the whole triangle on its material's side of the line
                for (int c = 0; c < 3; ++c) {
                    const double du = t.p[c][0] - p.x, dv = t.p[c][1] - p.y;
                    const double off = du * nx + dv * ny;
                    behind = behind && off * sign <= kOn;
                    if (std::abs(off) < kOn) {
                        ++on;
                        const double sAt = du * tx + dv * ty;
                        smin = std::min(smin, sAt);
                        smax = std::max(smax, sAt);
                        hmin = std::min(hmin, t.p[c][2]);
                        hmax = std::max(hmax, t.p[c][2]);
                    }
                }
                if (on < 2 || !behind || hmax < hlo - kOn || hmin > hhi + kOn)
                    continue;
                if (on == 3 && std::min(hmax, hhi) - std::max(hmin, hlo) < 1e-6)
                    continue;           // a wall only at the push's end
                const double overlap = std::min(len, smax) - std::max(0.0, smin);
                if (overlap > 0)
                    cover[sign > 0 ? 1 : 0] += overlap;
            }
            const double need = std::min(0.5 * len, 0.02);
            if (cover[0] < need && cover[1] < need)
                continue;
            ++onWall;
            if (cover[0] >= need && cover[1] >= need) {
                ++twoWay;               // walls facing both ways: two bodies meet along it
                continue;
            }
            const double side = cover[1] >= need ? 1.0 : -1.0;   // toward the empty side
            const bool clear = stripClear(p, q, side);
            if (!clear) {
                ++blocked;
                continue;
            }
            shift[k] = {side * gap * nx, side * gap * ny};
            any = true;
            ++moved;
        }
        // A step under 0.005 mm (half the clearance) long, as a corner's two ends projected a hair apart give
        // where a wall leans a few ten-thousandths of a mm, has too little length to show a wall. Next to a
        // moved step it moves the same way, if its own strip is empty too; else the tool would come back onto
        // the body's corner there (A, 2026-11-17: 12 sliver solids of 0 mm3 beside the cut body).
        for (int pass = 0; pass < 2; ++pass)
            for (std::size_t n = 0; n < count; ++n) {
                const std::size_t k = pass == 0 ? n : count - 1 - n;
                if (fixed[k] || shift[k].x != 0 || shift[k].y != 0)
                    continue;
                const Point2 p = loop[k], q = loop[(k + 1) % count];
                const double len = std::hypot(q.x - p.x, q.y - p.y);
                if (len < 1e-12 || len >= gap / 2)
                    continue;
                const std::size_t beside = pass == 0 ? (k + count - 1) % count : (k + 1) % count;
                if (fixed[beside] || (shift[beside].x == 0 && shift[beside].y == 0))
                    continue;
                const double nx = -(q.y - p.y) / len, ny = (q.x - p.x) / len;
                const double along = shift[beside].x * nx + shift[beside].y * ny;
                if (std::abs(along) < 1e-12)
                    continue;
                const double side = along > 0 ? 1.0 : -1.0;
                if (!stripClear(p, q, side))
                    continue;
                shift[k] = {side * gap * nx, side * gap * ny};
                ++followed;
                any = true;
            }
        if (onWall > onWallBefore)
            perLoop += (perLoop.empty() ? "" : " ") + std::to_string(i) + ":" + std::to_string(moved - movedBefore) + "/"
                       + std::to_string(onWall - onWallBefore);
        if (!any)
            continue;
        // The loop again: each corner where the steps either side meet once moved; where they can't meet
        // near it (parallel, a long spike, or an arc's end that must stay), a short step joins them.
        std::vector<Point2> pts, centres;
        std::vector<double> radii;
        std::vector<int> onCurve;
        std::vector<std::pair<double, double>> along;
        const Point2 straightCentre{std::nan(""), std::nan("")};
        auto emit = [&](const Point2 &at, bool own, std::size_t k) {
            if (!pts.empty() && std::abs(pts.back().x - at.x) < 1e-12 && std::abs(pts.back().y - at.y) < 1e-12) {
                if (own) {              // the same point: it takes the step's own kind
                    if (arcs) centres.back() = profile.centres[i][k];
                    if (sized) radii.back() = profile.radii[i][k];
                    if (tagged) { onCurve.back() = profile.onCurve[i][k]; along.back() = profile.along[i][k]; }
                }
                return;
            }
            pts.push_back(at);
            if (arcs) centres.push_back(own ? profile.centres[i][k] : straightCentre);
            if (sized) radii.push_back(own ? profile.radii[i][k] : std::nan(""));
            if (tagged) {
                onCurve.push_back(own ? profile.onCurve[i][k] : -1);
                along.push_back(own ? profile.along[i][k] : std::make_pair(0.0, 0.0));
            }
        };
        for (std::size_t j = 0; j < count; ++j) {
            const std::size_t before = (j + count - 1) % count, next = (j + 1) % count;
            const Point2 P = loop[j], wp = shift[before], wn = shift[j];
            const bool still = wp.x == 0 && wp.y == 0 && wn.x == 0 && wn.y == 0;
            if (still) {
                emit(P, true, j);
                continue;
            }
            if (!fixed[before] && !fixed[j]) {
                const double ax = P.x - loop[before].x, ay = P.y - loop[before].y;
                const double bx = loop[next].x - P.x, by = loop[next].y - P.y;
                const double cross = ax * by - ay * bx, la = std::hypot(ax, ay), lb = std::hypot(bx, by);
                if (std::abs(cross) > 1e-9 * la * lb) {
                    // (P + wp) + t a = (P + wn) + s b
                    const double rx = wn.x - wp.x, ry = wn.y - wp.y;
                    const double t = (rx * by - ry * bx) / cross;
                    const Point2 meet{P.x + wp.x + t * ax, P.y + wp.y + t * ay};
                    if (std::hypot(meet.x - P.x, meet.y - P.y) <= 5 * gap) {
                        emit(meet, true, j);
                        continue;
                    }
                } else if (std::abs(wp.x - wn.x) < 1e-12 && std::abs(wp.y - wn.y) < 1e-12) {
                    emit({P.x + wp.x, P.y + wp.y}, true, j);
                    continue;
                }
            }
            emit({P.x + wp.x, P.y + wp.y}, false, j);
            emit({P.x + wn.x, P.y + wn.y}, true, j);
        }
        if (pts.size() > 1 && std::abs(pts.front().x - pts.back().x) < 1e-12 && std::abs(pts.front().y - pts.back().y) < 1e-12) {
            pts.pop_back();
            if (arcs) centres.pop_back();
            if (sized) radii.pop_back();
            if (tagged) { onCurve.pop_back(); along.pop_back(); }
        }
        // Kept only if the loop still runs the same way round and its area changed by no more than the
        // strips themselves could (a loop that crossed itself would show here); else left exact.
        auto area = [](const std::vector<Point2> &l) {
            double a = 0;
            for (std::size_t k = 0; k < l.size(); ++k)
                a += l[k].x * l[(k + 1) % l.size()].y - l[(k + 1) % l.size()].x * l[k].y;
            return a / 2;
        };
        double perimeter = 0;
        for (std::size_t k = 0; k < count; ++k)
            perimeter += std::hypot(loop[(k + 1) % count].x - loop[k].x, loop[(k + 1) % count].y - loop[k].y);
        const double was = area(loop), now = area(pts);
        if (pts.size() < 3 || (was > 0) != (now > 0) || std::abs(now - was) > 1.5 * gap * perimeter + 1e-9) {
            ++reverted;
            continue;
        }
        loop = std::move(pts);
        if (arcs) profile.centres[i] = std::move(centres);
        if (sized) profile.radii[i] = std::move(radii);
        if (tagged) { profile.onCurve[i] = std::move(onCurve); profile.along[i] = std::move(along); }
    }
    const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (!onWall)
        return {};
    char line[700];
    std::snprintf(line, sizeof line,
                  "%d of %d straight step(s) on a wall of the %zu body(ies) cut (%zu triangles, %d bare face(s)); %d moved %.3g mm "
                  "into empty space, %d kept (something within reach beyond it), %d kept (walls facing both ways), %d short step(s) "
                  "(under 0.005 mm) moved with the step beside them, %d loop(s) left exact (would cross itself); %d arc/curve "
                  "step(s) not looked at; by loop (0 outer) moved/on a wall: %.200s; %.2f s",
                  onWall, steps, bodyCount, tris.size(), bare, moved, gap, blocked, twoWay, followed, reverted, curved,
                  perLoop.c_str(), took);
    return line;
}

} // namespace omamake
