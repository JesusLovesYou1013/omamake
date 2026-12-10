#include "document/profiles.h"

#include <manifold/cross_section.h>
#include <manifold/polygon.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <queue>
#include <set>

namespace profiles {

namespace {

double cross(P a, P b) { return a.u * b.v - a.v * b.u; }
P minus(P a, P b) { return {a.u - b.u, a.v - b.v}; }
double length(P a) { return std::hypot(a.u, a.v); }
double gap(P a, P b) { return length(minus(a, b)); }

// The point of segment a→b nearest p, as its parameter 0…1.
double nearestOn(P a, P b, P p) {
    const P r = minus(b, a);
    const double rr = r.u * r.u + r.v * r.v;
    if (rr <= 0)
        return 0;
    return std::clamp(((p.u - a.u) * r.u + (p.v - a.v) * r.v) / rr, 0.0, 1.0);
}
P along(P a, P b, double t) { return {a.u + (b.u - a.u) * t, a.v + (b.v - a.v) * t}; }

double signedArea(const Path &loop) {
    double s = 0;
    for (std::size_t i = 0; i < loop.size(); ++i)
        s += cross(loop[i], loop[(i + 1) % loop.size()]);
    return s / 2;
}

bool inside(P p, const Path &loop) {
    bool in = false;
    for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
        const P a = loop[i], b = loop[j];
        if ((a.v > p.v) != (b.v > p.v) && p.u < (b.u - a.u) * (p.v - a.v) / (b.v - a.v) + a.u)
            in = !in;
    }
    return in;
}

struct Segment {
    P a, b;
    int path = 0, index = 0;          // which path, and which piece of it
    double slack = 0;                 // how far a curve can bow away from this straight piece
    std::vector<double> cuts{0, 1};   // where it's split (0…1): crossings, ends of others on it
    std::vector<int> nodes;           // the graph point at each cut
};

// The nearest two points of two segments that don't cross: one of them is always an end.
struct Near {
    double t, u, size;                // where on the first (t) and second (u), and how far apart
};
Near nearest(const Segment &s, const Segment &q) {
    Near best{0, nearestOn(q.a, q.b, s.a), 0};
    best.size = gap(s.a, along(q.a, q.b, best.u));
    auto take = [&](double t, double u) {
        const double size = gap(along(s.a, s.b, t), along(q.a, q.b, u));
        if (size < best.size)
            best = {t, u, size};
    };
    take(1, nearestOn(q.a, q.b, s.b));
    take(nearestOn(s.a, s.b, q.a), 0);
    take(nearestOn(s.a, s.b, q.b), 1);
    return best;
}

// Points closer than `touching` become one: a grid of touching-sized cells, neighbours checked.
struct Points {
    double cell;
    std::vector<P> at;
    std::map<std::pair<long long, long long>, std::vector<int>> grid;
    int add(P p) {
        const long long cu = std::llround(std::floor(p.u / cell)), cv = std::llround(std::floor(p.v / cell));
        for (long long du = -1; du <= 1; ++du)
            for (long long dv = -1; dv <= 1; ++dv) {
                const auto it = grid.find({cu + du, cv + dv});
                if (it != grid.end())
                    for (int id : it->second)
                        if (gap(at[id], p) <= cell)
                            return id;
            }
        at.push_back(p);
        grid[{cu, cv}].push_back(int(at.size()) - 1);
        return int(at.size()) - 1;
    }
};

} // namespace

// A union-find set's root, every step on the way pointed straight at it. Walked, not recursed: a chain
// as long as a fine curve has samples ran past the stack (a crash projecting a dense face, 2026-11-12).
static int rootOf(std::vector<int> &parent, int v) {
    int r = v;
    while (parent[r] != r)
        r = parent[r];
    while (parent[v] != r) {
        const int next = parent[v];
        parent[v] = r;
        v = next;
    }
    return r;
}

// Does the profile's triangulation cover its own area? Thinning (triangles(): loops kept within 1e-5 mm) may move it by
// up to the outline's length times that.
static bool coversItself(const Profile &p) {
    const std::vector<int> tri = triangles(p);
    if (tri.empty())
        return false;
    std::vector<P> all(p.outer);
    double around = 0;
    for (const Path &h : p.holes)
        all.insert(all.end(), h.begin(), h.end());
    for (std::size_t k = 0; k < all.size(); ++k)
        around += gap(all[k], all[(k + 1) % all.size()]);
    double covered = 0;
    for (std::size_t k = 0; k + 2 < tri.size(); k += 3) {
        const P &a = all[std::size_t(tri[k])], &b = all[std::size_t(tri[k + 1])], &c = all[std::size_t(tri[k + 2])];
        covered += std::abs(cross(minus(b, a), minus(c, a))) / 2;
    }
    return std::abs(covered - p.area) <= around * 2e-5 + 1e-9;
}

// A profile whose outline crosses itself drawn again as simple loops (find(), step 7): itself when it covers itself,
// else Clipper2's union of its loops (outline anticlockwise, holes clockwise; positive winding), with the zero-width
// lobes and spikes left as slivers taken off (Manifold's Simplify: the finest of 1e-7, 1e-6, 1e-5 mm and `touching`
// whose loops the triangulator fills right), each outer loop with the holes inside it. Unchanged if Clipper2 gives nothing.
static std::vector<Profile> untangled(Profile p, double touching) {
    if (coversItself(p))
        return {std::move(p)};
    manifold::Polygons loops;
    auto add = [&](const Path &l) {
        manifold::SimplePolygon s;
        for (const P &q : l)
            s.push_back({q.u, q.v});
        loops.push_back(std::move(s));
    };
    add(p.outer);
    for (const Path &h : p.holes)
        add(h);
    const manifold::CrossSection whole(loops, manifold::CrossSection::FillRule::Positive);
    // The finest clean-up that leaves loops the triangulator fills right: slivers under 1e-7 mm first, up to `touching`.
    std::vector<Profile> out;
    for (const double sliver : {1e-7, 1e-6, 1e-5, touching}) {
        out.clear();
        std::vector<Path> holes;
        for (const manifold::SimplePolygon &s : whole.Simplify(sliver).ToPolygons()) {
            Path l;
            for (const manifold::vec2 &q : s)
                l.push_back({q.x, q.y});
            if (l.size() < 3)
                continue;
            if (signedArea(l) > 0)
                out.push_back({l, {}, signedArea(l)});
            else
                holes.push_back(l);
        }
        for (const Path &h : holes) {
            int in = -1;
            for (std::size_t i = 0; i < out.size(); ++i)
                if (inside(h[0], out[i].outer) && (in < 0 || out[i].area < out[std::size_t(in)].area))
                    in = int(i);
            if (in >= 0) {
                out[std::size_t(in)].holes.push_back(h);
                out[std::size_t(in)].area -= std::abs(signedArea(h));
            }
        }
        if (!out.empty() && std::all_of(out.begin(), out.end(), coversItself))
            return out;
    }
    return out.empty() ? std::vector<Profile>{std::move(p)} : out;
}


// An outline with the spikes taken out (2026-12-01): stretches that go out along some points and come back along the
// same ones (a curve laid twice, by Project from two neighbouring faces: the way round goes down one copy and back up
// the other, and every point is both copies' joined point), and closed bits of no area on the way. Any part of the
// way round that comes back to a point it already passed and encloses less than `touching` times its length goes;
// a pinch that encloses something stays. A point met only once and not a spike's tip is taken as the start, so no
// spike is cut in two by where the loop begins; none such: left as found.
static Path withoutSpikes(const Path &loop, double touching) {
    const std::size_t n = loop.size();
    if (n < 4)
        return loop;
    std::map<std::pair<double, double>, int> seen;
    for (const P &p : loop)
        ++seen[{p.u, p.v}];
    const auto same = [](const P &a, const P &b) { return a.u == b.u && a.v == b.v; };
    std::size_t start = n;
    for (std::size_t i = 0; i < n && start == n; ++i)
        if (seen[{loop[i].u, loop[i].v}] == 1 && !same(loop[(i + n - 1) % n], loop[(i + 1) % n]))
            start = i;
    if (start == n || std::all_of(seen.begin(), seen.end(), [](const auto &e) { return e.second == 1; }))
        return loop;
    Path out;
    std::map<std::pair<double, double>, std::size_t> where;   // each point kept, where it is in `out`
    for (std::size_t k = 0; k <= n; ++k) {
        const P &p = loop[(start + k) % n];
        const auto at = where.find({p.u, p.v});
        if (at != where.end()) {
            Path bit(out.begin() + std::ptrdiff_t(at->second), out.end());
            double around = 0;
            for (std::size_t j = 0; j < bit.size(); ++j)
                around += gap(bit[j], bit[(j + 1) % bit.size()]);
            if (std::abs(signedArea(bit)) <= touching * around) {
                for (std::size_t j = at->second + 1; j < out.size(); ++j)
                    where.erase({out[j].u, out[j].v});
                out.resize(at->second + 1);
                continue;
            }
        }
        if (k == n)
            break;
        where[{p.u, p.v}] = out.size();
        out.push_back(p);
    }
    return out.size() >= 3 ? out : loop;
}

// Copies of one piece (2026-12-01): a line, arc or curve lying along an earlier one (or the earlier one along it) to
// within `copyGap` over its whole length is that piece laid twice: Project lays an edge two faces share once for each
// face, as two fits each within kProjectFit (0.00001 mm) of the edge, so up to 0.00002 mm apart. Kept both, their drawn
// steps cross each other over and over at shallow angles (true crossings of the two fits), and which areas come out
// between them depends on which copy is listed first: a 0.13 mm2 sliver in one engine's sketch, none in the other's. The
// shorter goes (its points emptied); its two ends are put on the one kept, at their true places on it, so whatever met
// the copy there meets the kept piece. `place` comes back with each point's s on its true curve (refined() goes on
// from there). Text letters are left alone.
constexpr double copyGap = 2e-5;
static std::vector<Path> withoutCopies(const std::vector<Path> &paths, const std::vector<Exact> &exact, const std::vector<int> &groups,
                                       std::vector<std::vector<double>> &place, std::size_t &dropped) {
    std::vector<Path> out = paths;
    place.assign(paths.size(), {});
    for (std::size_t k = 0; k < paths.size(); ++k) {
        place[k].resize(paths[k].size());
        std::iota(place[k].begin(), place[k].end(), 0.0);
    }
    const auto curved = [&](std::size_t k) { return k < exact.size() && bool(exact[k]); };
    const auto at = [&](std::size_t k, double s) {
        if (curved(k))
            return exact[k](s);
        const Path &p = paths[k];
        const std::size_t i = std::min(std::size_t(std::max(s, 0.0)), p.size() - 2);
        return along(p[i], p[i + 1], std::clamp(s - double(i), 0.0, 1.0));
    };
    struct Box { double lu, lv, hu, hv; };
    std::vector<Box> box(paths.size());
    for (std::size_t k = 0; k < paths.size(); ++k) {
        Box b{1e300, 1e300, -1e300, -1e300};
        for (const P &q : paths[k])
            b = {std::min(b.lu, q.u), std::min(b.lv, q.v), std::max(b.hu, q.u), std::max(b.hv, q.v)};
        box[k] = b;
    }
    // How far q is from path k's true curve, and where on it (s): the nearest drawn step, then golden section on the
    // curve over that step and its neighbours.
    const auto nearest = [&](std::size_t k, const P &q, double &s) {
        const Path &p = paths[k];
        double best = 1e300;
        std::size_t seg = 0;
        for (std::size_t i = 0; i + 1 < p.size(); ++i) {
            const double d = gap(q, along(p[i], p[i + 1], nearestOn(p[i], p[i + 1], q)));
            if (d < best) { best = d; seg = i; }
        }
        if (!curved(k)) {
            s = double(seg) + nearestOn(p[seg], p[seg + 1], q);
            return best;
        }
        double a = std::max(0.0, double(seg) - 1), b = std::min(double(p.size() - 1), double(seg) + 2);
        const double g = (std::sqrt(5.0) - 1) / 2;
        const auto off = [&](double t) { return gap(at(k, t), q); };
        double x1 = b - g * (b - a), x2 = a + g * (b - a), f1 = off(x1), f2 = off(x2);
        for (int it = 0; it < 90 && b - a > 1e-13; ++it) {
            if (f1 < f2) { b = x2; x2 = x1; f2 = f1; x1 = b - g * (b - a); f1 = off(x1); }
            else { a = x1; x1 = x2; f1 = f2; x2 = a + g * (b - a); f2 = off(x2); }
        }
        s = (a + b) / 2;
        return std::min(off(s), std::min(off(a), off(b)));
    };
    // Does path i lie along path k (every point and every step's middle on its true curve within copyGap)?
    const auto along_ = [&](std::size_t i, std::size_t k) {
        const Box &a = box[i], &b = box[k];
        const double pad = 0.01;            // a true curve bows past its drawn steps' box
        if (a.lu < b.lu - pad || a.hu > b.hu + pad || a.lv < b.lv - pad || a.hv > b.hv + pad)
            return false;
        double s;
        const Path &p = paths[i];
        if (nearest(k, p.front(), s) > copyGap || nearest(k, p.back(), s) > copyGap)
            return false;                   // the ends first: most pairs stop here
        for (std::size_t j = 0; j < p.size(); ++j) {
            if (nearest(k, p[j], s) > copyGap)
                return false;
            if (j + 1 < p.size() && nearest(k, at(i, double(j) + 0.5), s) > copyGap)
                return false;
        }
        return true;
    };
    const auto length = [&](std::size_t k) {
        double l = 0;
        for (std::size_t i = 0; i + 1 < paths[k].size(); ++i)
            l += gap(paths[k][i], paths[k][i + 1]);
        return l;
    };
    std::vector<bool> gone(paths.size(), false);
    // put p (path i's end) on path k at its true place, unless a point of k is already within copyGap of it
    const auto putOn = [&](std::size_t k, const P &q) {
        double s;
        nearest(k, q, s);
        auto &pts = out[k];
        auto &pl = place[k];
        const std::size_t i = std::size_t(std::upper_bound(pl.begin(), pl.end(), s) - pl.begin());
        if ((i > 0 && std::abs(pl[i - 1] - s) < 1e-9) || (i < pl.size() && std::abs(pl[i] - s) < 1e-9))
            return;
        if ((i > 0 && gap(pts[i - 1], q) <= copyGap) || (i < pts.size() && gap(pts[i], q) <= copyGap))
            return;
        if (i == 0 || i >= pts.size())
            return;                         // past an end: that end is within copyGap of it already
        pts.insert(pts.begin() + std::ptrdiff_t(i), at(k, s));
        pl.insert(pl.begin() + std::ptrdiff_t(i), s);
    };
    for (std::size_t i = 0; i < paths.size(); ++i) {
        if (paths[i].size() < 2 || (i < groups.size() && groups[i] != 0))
            continue;
        for (std::size_t k = 0; k < i; ++k) {
            if (gone[k] || paths[k].size() < 2 || (k < groups.size() && groups[k] != 0))
                continue;
            // the shorter of the two goes, onto the longer
            const bool iShorter = length(i) <= length(k);
            const std::size_t drop = iShorter ? i : k, keep = iShorter ? k : i;
            if (!along_(drop, keep))
                continue;
            putOn(keep, paths[drop].front());
            putOn(keep, paths[drop].back());
            out[drop].clear();
            place[drop].clear();
            gone[drop] = true;
            ++dropped;
            if (drop == i)
                break;
        }
    }
    return out;
}

// Steps whose straight lines cross where their true curves don't, split at true points until they don't (find(),
// exact given). Only the steps at such a crossing are split, each round: the rest of the sketch is drawn as before.
// A true crossing (Newton on the two true curves from the drawn one, within a few steps of it, crossing at an angle)
// is left alone. A step whose curve bows less than half `touching` from it is not split again: it is the curve to within
// the distance points join at, so what it crosses is crossed there. And never more than kMostAdded points.
// paths: as drawn (s counts their points); out, place: where to start from (withoutCopies()), each point's s.
static std::vector<Path> refined(const std::vector<Path> &paths, const std::vector<Exact> &exact, double touching,
                                 std::vector<Path> out, std::vector<std::vector<double>> place, std::size_t &added, int &rounds) {
    constexpr std::size_t kMostAdded = 200000;
    constexpr int kMostRounds = 40;
    const auto curved = [&](std::size_t k) { return k < exact.size() && bool(exact[k]); };
    const auto at = [&](std::size_t k, double s) {
        if (curved(k))
            return exact[k](s);
        const Path &p = paths[k];          // as drawn
        const std::size_t i = std::min(std::size_t(std::max(s, 0.0)), p.size() - 2);
        return along(p[i], p[i + 1], std::clamp(s - double(i), 0.0, 1.0));
    };
    // Is there a true crossing of paths a and b near s and t (each within `reach` of where it started)?
    const auto crossTruly = [&](std::size_t a, double s, std::size_t b, double t, double reachA, double reachB) {
        const double s0 = s, t0 = t, sMax = double(paths[a].size() - 1), tMax = double(paths[b].size() - 1);
        for (int it = 0; it < 60; ++it) {
            const P pa = at(a, s), pb = at(b, t), f = minus(pa, pb);
            const double ha = 1e-6, hb = 1e-6;
            const P da = {(at(a, std::min(s + ha, sMax)).u - at(a, std::max(s - ha, 0.0)).u) / (std::min(s + ha, sMax) - std::max(s - ha, 0.0)),
                          (at(a, std::min(s + ha, sMax)).v - at(a, std::max(s - ha, 0.0)).v) / (std::min(s + ha, sMax) - std::max(s - ha, 0.0))};
            const P db = {(at(b, std::min(t + hb, tMax)).u - at(b, std::max(t - hb, 0.0)).u) / (std::min(t + hb, tMax) - std::max(t - hb, 0.0)),
                          (at(b, std::min(t + hb, tMax)).v - at(b, std::max(t - hb, 0.0)).v) / (std::min(t + hb, tMax) - std::max(t - hb, 0.0))};
            const double la = length(da), lb = length(db);
            if (la <= 0 || lb <= 0)
                return false;
            const double sine = cross(da, db) / (la * lb);
            if (length(f) <= 1e-10 * (1 + std::abs(pa.u) + std::abs(pa.v)))
                return std::abs(sine) > 1e-6;       // there, and across (not two curves only touching)
            // da ds - db dt = -f
            const double det = -cross(da, db);
            if (std::abs(det) < 1e-14 * la * lb)
                return false;                        // side by side: no crossing to find
            const double ds = (-f.u * -db.v - -db.u * -f.v) / det, dt = (da.u * -f.v - -f.u * da.v) / det;
            s = std::clamp(s + ds, 0.0, sMax);
            t = std::clamp(t + dt, 0.0, tMax);
            if (std::abs(s - s0) > reachA || std::abs(t - t0) > reachB)
                return false;
        }
        return false;
    };
    struct Step { std::size_t path, i; P a, b; };
    std::vector<std::pair<P, P>> boxes;          // where last round split steps: only there can new crossings be
    for (rounds = 0; rounds < kMostRounds && added < kMostAdded; ++rounds) {
        std::vector<Step> steps;
        for (std::size_t k = 0; k < out.size(); ++k)
            for (std::size_t i = 0; i + 1 < out[k].size(); ++i) {
                const Step st{k, i, out[k][i], out[k][i + 1]};
                if (rounds > 0) {
                    const double lu = std::min(st.a.u, st.b.u), hu = std::max(st.a.u, st.b.u), lv = std::min(st.a.v, st.b.v), hv = std::max(st.a.v, st.b.v);
                    if (std::none_of(boxes.begin(), boxes.end(), [&](const auto &bx) {
                            return hu >= bx.first.u && lu <= bx.second.u && hv >= bx.first.v && lv <= bx.second.v; }))
                        continue;
                }
                steps.push_back(st);
            }
        std::sort(steps.begin(), steps.end(), [](const Step &x, const Step &y) { return std::min(x.a.u, x.b.u) < std::min(y.a.u, y.b.u); });
        std::vector<std::set<std::size_t>> split(out.size());
        for (std::size_t x = 0; x < steps.size(); ++x) {
            const Step &s = steps[x];
            const double sHi = std::max(s.a.u, s.b.u), sLoV = std::min(s.a.v, s.b.v), sHiV = std::max(s.a.v, s.b.v);
            for (std::size_t y = x + 1; y < steps.size() && std::min(steps[y].a.u, steps[y].b.u) <= sHi; ++y) {
                const Step &q = steps[y];
                if (q.path == s.path || std::max(q.a.v, q.b.v) < sLoV || std::min(q.a.v, q.b.v) > sHiV)
                    continue;
                if (!curved(s.path) && !curved(q.path))
                    continue;                        // two straight lines cross where drawn
                const P r = minus(s.b, s.a), d = minus(q.b, q.a);
                const double den = cross(r, d);
                if (std::abs(den) <= 1e-12 * length(r) * length(d))
                    continue;
                const P ca = minus(q.a, s.a);
                const double t = cross(ca, d) / den, u = cross(ca, r) / den;
                if (!(t > 1e-9 && t < 1 - 1e-9 && u > 1e-9 && u < 1 - 1e-9))
                    continue;                        // not across (ends on the other: a meeting, not a crossing)
                const auto &ps = place[s.path], &pq = place[q.path];
                const double sa = ps[s.i] + t * (ps[s.i + 1] - ps[s.i]), sb = pq[q.i] + u * (pq[q.i + 1] - pq[q.i]);
                if (crossTruly(s.path, sa, q.path, sb, 4.0, 4.0))
                    continue;
                const auto bows = [&](const Step &st) {
                    if (!curved(st.path))
                        return false;
                    const auto &pl = place[st.path];
                    return gap(at(st.path, (pl[st.i] + pl[st.i + 1]) / 2), along(st.a, st.b, 0.5)) > touching / 2;
                };
                if (bows(s))
                    split[s.path].insert(s.i);
                if (bows(q))
                    split[q.path].insert(q.i);
            }
        }
        boxes.clear();
        bool any = false;
        for (std::size_t k = 0; k < out.size(); ++k) {
            if (split[k].empty())
                continue;
            any = true;
            Path pts;
            std::vector<double> where;
            for (std::size_t i = 0; i < out[k].size(); ++i) {
                pts.push_back(out[k][i]);
                where.push_back(place[k][i]);
                if (split[k].count(i)) {
                    const double m = (place[k][i] + place[k][i + 1]) / 2;
                    const P mid = at(k, m);
                    // the step's box, widened by how far its curve bows past it
                    const P a = out[k][i], b = out[k][i + 1];
                    const double bow = gap(mid, along(a, b, 0.5)) * 1.5 + touching;
                    boxes.push_back({{std::min({a.u, b.u, mid.u}) - bow, std::min({a.v, b.v, mid.v}) - bow},
                                     {std::max({a.u, b.u, mid.u}) + bow, std::max({a.v, b.v, mid.v}) + bow}});
                    pts.push_back(mid);
                    where.push_back(m);
                    ++added;
                }
            }
            out[k] = std::move(pts);
            place[k] = std::move(where);
        }
        if (!any)
            break;
    }
    return out;
}

Result find(const std::vector<Path> &given, double gapMax, double touching, const std::vector<int> &groups,
            const std::vector<Exact> &exact) {
    Result result;
    // 0. Copies of one piece taken out, then steps that cross only as drawn split on their true curves until they
    //    don't (exact given).
    const bool check = std::any_of(exact.begin(), exact.end(), [](const Exact &e) { return bool(e); });
    std::vector<Path> refinedPaths;
    if (check) {
        std::vector<std::vector<double>> place;
        std::vector<Path> start = withoutCopies(given, exact, groups, place, result.copies);
        refinedPaths = refined(given, exact, touching, std::move(start), std::move(place), result.added, result.rounds);
    }
    const std::vector<Path> &paths = check ? refinedPaths : given;

    // 1. Every piece of every path, split wherever another crosses it or ends on it.
    std::vector<Segment> segs;
    std::vector<int> pieces(paths.size());      // segments per path
    std::vector<bool> closed(paths.size());     // the path comes back to its start
    for (std::size_t k = 0; k < paths.size(); ++k) {
        const Path &path = paths[k];
        // Steps shorter than `touching` fold into the next piece, not dropped one by one: a curve
        // sampled finer than that (a long spline on a tiny edge) would otherwise vanish whole.
        std::size_t from = 0;
        for (std::size_t i = 1; i < path.size(); ++i)
            if (gap(path[from], path[i]) > touching) {
                segs.push_back({path[from], path[i], int(k), pieces[k]++, 0, {0, 1}, {}});
                from = i;
            }
        if (pieces[k] > 0 && from + 1 < path.size())
            segs.back().b = path.back();               // the last short stretch joins the last piece
        closed[k] = path.size() > 2 && gap(path.front(), path.back()) <= touching;
    }
    // A curve followed as straight pieces stands up to L·θ/8 off the true curve (θ: how far it
    // turns at the piece's ends), so two curves that really touch can look a hair apart. Sharp
    // corners (over about 30°) are real corners, not a curve.
    for (std::size_t i = 0; i < segs.size(); ++i) {
        double turn = 0;
        for (std::size_t j : {i - 1, i + 1}) {
            if (j >= segs.size() || segs[j].path != segs[i].path)
                continue;
            const P a = minus(segs[i].b, segs[i].a), b = minus(segs[j].b, segs[j].a);
            const double angle = std::abs(std::atan2(cross(a, b), a.u * b.u + a.v * b.v));
            if (angle < 0.5)
                turn = std::max(turn, angle);
        }
        segs[i].slack = 1.5 * gap(segs[i].a, segs[i].b) * turn / 8;
    }

    std::vector<int> order(segs.size());
    std::iota(order.begin(), order.end(), 0);
    auto lo = [&](int i) { return std::min(segs[i].a.u, segs[i].b.u); };
    auto hi = [&](int i) { return std::max(segs[i].a.u, segs[i].b.u); };
    std::sort(order.begin(), order.end(), [&](int x, int y) { return lo(x) < lo(y); });
    auto touch = [&](Segment &s, P p) {   // p lies on s: split s there
        const double t = nearestOn(s.a, s.b, p);
        if (gap(along(s.a, s.b, t), p) <= touching)
            s.cuts.push_back(t);
    };
    for (std::size_t x = 0; x < order.size(); ++x) {
        Segment &s = segs[order[x]];
        const double sLo = std::min(s.a.v, s.b.v) - touching, sHi = std::max(s.a.v, s.b.v) + touching;
        for (std::size_t y = x + 1; y < order.size() && lo(order[y]) <= hi(order[x]) + touching; ++y) {
            Segment &q = segs[order[y]];
            if (std::max(q.a.v, q.b.v) < sLo || std::min(q.a.v, q.b.v) > sHi)
                continue;
            touch(s, q.a);
            touch(s, q.b);
            touch(q, s.a);
            touch(q, s.b);
            const P r = minus(s.b, s.a), d = minus(q.b, q.a);
            const double den = cross(r, d);
            if (std::abs(den) > 1e-12 * length(r) * length(d)) {   // not parallel: a crossing?
                const P ca = minus(q.a, s.a);
                const double t = cross(ca, d) / den, u = cross(ca, r) / den;
                if (t > 0 && t < 1 && u > 0 && u < 1) {
                    s.cuts.push_back(t);
                    q.cuts.push_back(u);
                }
            }
        }
    }

    // 2. The pieces as a graph: points (joined when touching) and the edges between them.
    Points pts{touching, {}, {}};
    std::vector<std::set<int>> next;
    std::map<std::pair<int, int>, double> slackOf;   // each edge: how far its curve can bow off it
    for (Segment &s : segs) {
        std::sort(s.cuts.begin(), s.cuts.end());
        int prev = -1;
        for (double t : s.cuts) {
            const int id = pts.add(along(s.a, s.b, t));
            s.nodes.push_back(id);
            if (int(next.size()) <= id)
                next.resize(id + 1);
            if (prev >= 0 && prev != id) {
                next[prev].insert(id);
                next[id].insert(prev);
                double &k = slackOf[{std::min(prev, id), std::max(prev, id)}];
                k = std::max(k, s.slack);
            }
            prev = id;
        }
    }
    const int n = int(pts.at.size());
    next.resize(n);

    if (gapMax > 0) {
        // 3. Gaps: any two lines that come within the gap distance without touching, and aren't
        //    joined near by: the way round along the lines from one near point to the other must
        //    be well over the gap itself, so a curve's own next stretch, or the far side of a tiny
        //    circle, doesn't count. Where two lines run close for a while (two arcs side by side)
        //    the run is one gap, at its narrowest.
        //
        //    Kept fast on big sketches (owner, 2026-11-26: over 15 minutes on 5000 projected pieces, a thread's curves
        //    putting thousands of segments within the gap distance of each other): the way round uses flat arrays and
        //    stops at the first way within its limit, loose ends look only at segments near them (a grid), and runs are
        //    joined through each candidate's neighbouring pieces, not every pair; the same gaps as before. Past
        //    kMostClosePairs pairs of segments within reach of each other, or kMostWalked points stepped through finding
        //    ways round, only loose ends are looked at (onlyEnds).
        auto at = [&](const Segment &s, double t, std::vector<std::pair<int, double>> &out) {
            // The graph points either side of s at t, and how far along the line each is.
            const std::size_t i = std::min<std::size_t>(std::upper_bound(s.cuts.begin(), s.cuts.end(), t) - s.cuts.begin(),
                                                         s.cuts.size() - 1);
            const P p = along(s.a, s.b, t);
            for (std::size_t k : {i - 1, i})
                out.push_back({s.nodes[k], gap(p, pts.at[s.nodes[k]])});
        };
        // A way along the lines from the near point on s to the one on q within `limit` (gaps are small, so this
        // stays local however big the sketch): its length, the first such way found (every caller only asks whether
        // there is one); infinity when there is none.
        // Most close pairs are two stretches of one curve (its own next stretch, the far side of a small circle): how far
        // apart they are along that path is known straight off (each segment's start along its path), no walk needed.
        std::vector<double> startAlong(segs.size()), pathLength(paths.size());
        for (std::size_t k = 0; k < segs.size(); ++k) {
            startAlong[k] = pathLength[std::size_t(segs[k].path)];
            pathLength[std::size_t(segs[k].path)] += gap(segs[k].a, segs[k].b);
        }
        // Points on lines that never meet (two separate outlines) have no way round at all: known straight off too.
        std::vector<int> piece(static_cast<std::size_t>(n));
        std::iota(piece.begin(), piece.end(), 0);
        for (int v = 0; v < n; ++v)
            for (int w : next[std::size_t(v)])
                piece[std::size_t(rootOf(piece, v))] = rootOf(piece, w);
        std::vector<double> dist(static_cast<std::size_t>(n), std::numeric_limits<double>::infinity());
        std::vector<int> reached;
        std::size_t walked = 0;                             // points stepped through, all ways round
        auto roundabout = [&](const Segment &s, double t, const Segment &q, double u, double limit) {
            if (s.path == q.path) {
                const double a = startAlong[std::size_t(&s - segs.data())] + t * gap(s.a, s.b),
                             b = startAlong[std::size_t(&q - segs.data())] + u * gap(q.a, q.b);
                double d = std::abs(a - b);
                if (closed[std::size_t(s.path)])
                    d = std::min(d, pathLength[std::size_t(s.path)] - d);
                if (d <= limit)
                    return d;
            }
            if (rootOf(piece, s.nodes.front()) != rootOf(piece, q.nodes.front()))
                return std::numeric_limits<double>::infinity();
            std::vector<std::pair<int, double>> from, to;
            at(s, t, from);
            at(q, u, to);
            // A point whose straight-line distance to the far end, added on, is already past the limit can't be on a
            // way within it: not walked (the walk stays inside an ellipse round the two points, not a whole disc).
            const P end = along(q.a, q.b, u);
            const double reachable = limit * (1 + 1e-9);
            using Item = std::pair<double, int>;
            std::priority_queue<Item, std::vector<Item>, std::greater<Item>> todo;
            auto reach = [&](int v, double d) {
                if (d >= dist[std::size_t(v)] || d + gap(pts.at[std::size_t(v)], end) > reachable)
                    return;
                if (dist[std::size_t(v)] == std::numeric_limits<double>::infinity())
                    reached.push_back(v);
                dist[std::size_t(v)] = d;
                todo.push({d, v});
            };
            for (const auto &[v, dv] : from)
                reach(v, dv);
            double best = std::numeric_limits<double>::infinity();
            while (!todo.empty()) {
                const auto [dv, v] = todo.top();
                todo.pop();
                ++walked;
                if (dv > limit)
                    break;
                if (dv > dist[std::size_t(v)])
                    continue;
                for (const auto &[w, dw] : to)
                    if (w == v && dv + dw <= limit)
                        best = std::min(best, dv + dw);
                if (best <= limit)
                    break;
                for (int w : next[std::size_t(v)]) {
                    const double nd = dv + gap(pts.at[std::size_t(v)], pts.at[std::size_t(w)]);
                    if (nd <= limit)
                        reach(w, nd);
                }
            }
            for (const int v : reached)
                dist[std::size_t(v)] = std::numeric_limits<double>::infinity();
            reached.clear();
            return best;
        };
        // Close stretches are gathered with the places lines touch or cross (contacts): a close
        // stretch running into a contact (two tangent circles either side of where they touch, a
        // line crossing a curve at a shallow angle) is that contact, not a gap.
        struct Candidate {
            int s, q;
            Near near;
            bool contact;
        };
        std::vector<Candidate> found;
        auto ownNeighbour = [&](const Segment &a, const Segment &b) {   // joined pieces of one path
            if (a.path != b.path)
                return false;
            const int step = std::abs(a.index - b.index);
            return step <= 1 || (closed[a.path] && step == pieces[a.path] - 1);
        };
        auto inReach = [&](std::size_t x, auto &&each) {   // each(y) for the segments after x in `order` within gapMax
            const Segment &s = segs[order[x]];
            const double sLo = std::min(s.a.v, s.b.v) - gapMax, sHi = std::max(s.a.v, s.b.v) + gapMax;
            for (std::size_t y = x + 1; y < order.size() && lo(order[y]) <= hi(order[x]) + gapMax; ++y) {
                const Segment &q = segs[order[y]];
                if (std::max(q.a.v, q.b.v) < sLo || std::min(q.a.v, q.b.v) > sHi)
                    continue;
                if (!each(y))
                    return false;
            }
            return true;
        };
        std::size_t close = 0;
        for (std::size_t x = 0; x < order.size() && close <= kMostClosePairs; ++x)
            inReach(x, [&](std::size_t) { return ++close <= kMostClosePairs; });
        result.onlyEnds = close > kMostClosePairs;
        for (std::size_t x = 0; x < order.size() && !result.onlyEnds; ++x) {
            const Segment &s = segs[order[x]];
            inReach(x, [&](std::size_t y) {
                if (walked > kMostWalked) {                 // too much walking along lines: loose ends only
                    result.onlyEnds = true;
                    found.clear();
                    return false;
                }
                const Segment &q = segs[order[y]];
                if (s.path < int(groups.size()) && q.path < int(groups.size()) && groups[s.path] > 0
                    && groups[s.path] == groups[q.path])
                    return true;                            // the same text
                const P r = minus(s.b, s.a), d = minus(q.b, q.a);
                const double den = cross(r, d);
                if (std::abs(den) > 1e-12 * length(r) * length(d)) {
                    const P ca = minus(q.a, s.a);
                    const double t = cross(ca, d) / den, u = cross(ca, r) / den;
                    if (t >= 0 && t <= 1 && u >= 0 && u <= 1) {
                        if (!ownNeighbour(s, q))
                            found.push_back({order[x], order[y], {t, u, 0}, true});
                        return true;                        // they cross: no gap
                    }
                }
                const Near near = nearest(s, q);
                if (near.size > gapMax)
                    return true;
                if (near.size <= touching + s.slack + q.slack) {
                    if (!ownNeighbour(s, q))
                        found.push_back({order[x], order[y], near, true});
                } else {
                    // Joined right there (the way round is short): like a contact, so the close
                    // stretch beside a join (two circles with a short line between them) isn't a gap.
                    const bool joined = roundabout(s, near.t, q, near.u, 2 * near.size + touching) <= 2 * near.size + touching;
                    if (!joined || !ownNeighbour(s, q))
                        found.push_back({order[x], order[y], near, joined});
                }
                return true;
            });
        }
        // A run: the same two paths, each piece the same as or next to the one before on its path. Each candidate
        // joined to those on a piece next to its own on both paths (either way round), looked up by its pair of pieces.
        std::vector<int> firstOf(paths.size(), -1);           // each path's first segment (segments are in path order)
        for (std::size_t k = 0; k < segs.size(); ++k)
            if (firstOf[std::size_t(segs[k].path)] < 0)
                firstOf[std::size_t(segs[k].path)] = int(k);
        auto besides = [&](int a) {                           // a and the pieces next to it on its path
            std::vector<int> out{a};
            const Segment &s = segs[std::size_t(a)];
            const int first = firstOf[std::size_t(s.path)], count = pieces[std::size_t(s.path)];
            for (const int step : {-1, 1}) {
                int i = s.index + step;
                if (closed[std::size_t(s.path)] && count > 1)
                    i = (i + count) % count;
                if (i >= 0 && i < count && i != s.index)
                    out.push_back(first + i);
            }
            std::sort(out.begin(), out.end());
            out.erase(std::unique(out.begin(), out.end()), out.end());
            return out;
        };
        std::vector<int> run(found.size());
        std::iota(run.begin(), run.end(), 0);
        auto head = [&](int i) { return rootOf(run, i); };
        std::map<std::pair<int, int>, std::vector<int>> byPieces;
        for (std::size_t i = 0; i < found.size(); ++i)
            byPieces[{found[i].s, found[i].q}].push_back(int(i));
        for (std::size_t i = 0; i < found.size(); ++i)
            for (const int a : besides(found[i].s))
                for (const int b : besides(found[i].q))
                    for (const auto &key : {std::pair{a, b}, std::pair{b, a}})
                        if (const auto it = byPieces.find(key); it != byPieces.end())
                            for (const int j : it->second)
                                run[std::size_t(head(int(i)))] = head(j);
        std::map<int, int> narrowest;                       // run → its narrowest candidate
        std::set<int> touched;                              // runs with a contact in them
        for (std::size_t i = 0; i < found.size(); ++i) {
            const int r = head(int(i));
            if (found[i].contact)
                touched.insert(r);
            const auto it = narrowest.find(r);
            if (it == narrowest.end() || found[i].near.size < found[it->second].near.size)
                narrowest[r] = int(i);
        }
        std::vector<int> picked;
        for (const auto &[r, i] : narrowest)
            if (!touched.count(r))
                picked.push_back(i);
        std::sort(picked.begin(), picked.end());
        // Loose ends, on their own: an end near another line is a gap unless joined to it right
        // there, even where its line meets that one further off (a V whose tips nearly touch).
        // Only segments near the end are looked at (a grid of cells at least gapMax across), in their order.
        std::vector<int> endOf(std::size_t(n), -1);         // the first segment starting or ending at each point
        for (std::size_t k = 0; k < segs.size(); ++k)
            for (const int e : {segs[k].nodes.front(), segs[k].nodes.back()})
                if (endOf[std::size_t(e)] < 0)
                    endOf[std::size_t(e)] = int(k);
        double minU = std::numeric_limits<double>::infinity(), minV = minU, maxU = -minU, maxV = -minU;
        for (const Segment &s : segs)
            for (const P &q : {s.a, s.b}) {
                minU = std::min(minU, q.u); maxU = std::max(maxU, q.u);
                minV = std::min(minV, q.v); maxV = std::max(maxV, q.v);
            }
        const double cell = std::max({gapMax, (maxU - minU) / 512, (maxV - minV) / 512, 1e-9});
        auto cellOf = [&](double x, double from) { return static_cast<long long>(std::floor((x - from) / cell)); };
        std::map<std::pair<long long, long long>, std::vector<int>> grid;
        for (std::size_t k = 0; k < segs.size(); ++k) {
            const Segment &s = segs[k];
            for (long long cu = cellOf(std::min(s.a.u, s.b.u), minU); cu <= cellOf(std::max(s.a.u, s.b.u), minU); ++cu)
                for (long long cv = cellOf(std::min(s.a.v, s.b.v), minV); cv <= cellOf(std::max(s.a.v, s.b.v), minV); ++cv)
                    grid[{cu, cv}].push_back(int(k));
        }
        std::vector<int> near;
        for (int e = 0; e < n; ++e) {
            if (next[std::size_t(e)].size() != 1)
                continue;
            const P end = pts.at[std::size_t(e)];
            const int bestS = endOf[std::size_t(e)];
            int bestQ = -1;
            Near best{0, 0, gapMax + 1};
            if (bestS < 0)
                continue;
            const Segment &own = segs[std::size_t(bestS)];
            const double t = own.nodes.front() == e ? 0 : 1;
            near.clear();
            for (long long cu = cellOf(end.u - gapMax, minU); cu <= cellOf(end.u + gapMax, minU); ++cu)
                for (long long cv = cellOf(end.v - gapMax, minV); cv <= cellOf(end.v + gapMax, minV); ++cv)
                    if (const auto it = grid.find({cu, cv}); it != grid.end())
                        near.insert(near.end(), it->second.begin(), it->second.end());
            std::sort(near.begin(), near.end());
            near.erase(std::unique(near.begin(), near.end()), near.end());
            for (const int k : near) {
                const Segment &q = segs[std::size_t(k)];
                if (std::find(q.nodes.begin(), q.nodes.end(), e) != q.nodes.end())
                    continue;
                if (std::min(q.a.u, q.b.u) > end.u + gapMax || std::max(q.a.u, q.b.u) < end.u - gapMax
                    || std::min(q.a.v, q.b.v) > end.v + gapMax || std::max(q.a.v, q.b.v) < end.v - gapMax)
                    continue;
                const double u = nearestOn(q.a, q.b, end), size = gap(end, along(q.a, q.b, u));
                if (size <= touching + own.slack + q.slack || size >= best.size)
                    continue;
                if (roundabout(own, t, q, u, 2 * size + touching) > 2 * size + touching) {
                    best = {t, u, size};
                    bestQ = k;
                }
            }
            if (bestQ >= 0)
                found.push_back({bestS, bestQ, best, false}), picked.push_back(int(found.size()) - 1);
        }
        std::stable_sort(picked.begin(), picked.end(), [&](int a, int b) { return found[a].near.size < found[b].near.size; });
        for (int i : picked) {
            const Candidate &c = found[i];
            const Gap g{along(segs[c.s].a, segs[c.s].b, c.near.t), along(segs[c.q].a, segs[c.q].b, c.near.u), c.near.size};
            const P mid{(g.a.u + g.b.u) / 2, (g.a.v + g.b.v) / 2};
            const bool again = std::any_of(result.gaps.begin(), result.gaps.end(), [&](const Gap &o) {
                return gap(P{(o.a.u + o.b.u) / 2, (o.a.v + o.b.v) / 2}, mid) < gapMax;
            });
            if (!again)
                result.gaps.push_back(g);
        }
        // Left to right (then bottom to top), so stepping through them goes across the sketch.
        auto middle = [](const Gap &g) { return P{(g.a.u + g.b.u) / 2, (g.a.v + g.b.v) / 2}; };
        std::sort(result.gaps.begin(), result.gaps.end(), [&](const Gap &x, const Gap &y) {
            const P a = middle(x), b = middle(y);
            return std::abs(a.u - b.u) > gapMax ? a.u < b.u : a.v < b.v;
        });
    }

    // 4. Loose ends lead nowhere: take them off, again and again, until only loops are left.
    std::vector<std::set<int>> loops = next;
    std::vector<int> loose;
    for (int v = 0; v < n; ++v)
        if (loops[v].size() == 1)
            loose.push_back(v);
    while (!loose.empty()) {
        const int v = loose.back();
        loose.pop_back();
        if (loops[v].size() != 1)
            continue;
        const int w = *loops[v].begin();
        loops[v].clear();
        loops[w].erase(v);
        if (loops[w].size() == 1)
            loose.push_back(w);
    }

    // 5. Walk round every area: from each edge, at each point turn to the next line clockwise
    //    from the one arrived by. Areas come out anticlockwise (positive); each connected
    //    group's outside comes out clockwise (negative).
    std::vector<std::vector<int>> round(n);
    for (int v = 0; v < n; ++v) {
        round[v].assign(loops[v].begin(), loops[v].end());
        std::sort(round[v].begin(), round[v].end(), [&](int a, int b) {
            return std::atan2(pts.at[a].v - pts.at[v].v, pts.at[a].u - pts.at[v].u)
                 < std::atan2(pts.at[b].v - pts.at[v].v, pts.at[b].u - pts.at[v].u);
        });
    }
    std::vector<int> group(n);
    std::iota(group.begin(), group.end(), 0);
    auto root = [&](int v) { return rootOf(group, v); };
    for (int v = 0; v < n; ++v)
        for (int w : round[v])
            group[root(v)] = root(w);

    struct Face {
        Path loop;
        double area;
        int group;
    };
    std::vector<Face> areas, outsides;
    std::set<std::pair<int, int>> walked;
    for (int v = 0; v < n; ++v)
        for (int w : round[v]) {
            if (walked.count({v, w}))
                continue;
            Path loop;
            double around = 0, bow = 0;     // its way round, and that times how far its pieces can bow
            int a = v, b = w;
            for (int guard = 0; guard < 4 * n + 8; ++guard) {
                walked.insert({a, b});
                loop.push_back(pts.at[a]);
                const double step = gap(pts.at[a], pts.at[b]);
                around += step;
                bow += step * slackOf[{std::min(a, b), std::max(a, b)}];
                const auto &at = round[b];
                const int i = int(std::find(at.begin(), at.end(), a) - at.begin());
                const int c = at[(i + int(at.size()) - 1) % int(at.size())];
                a = b;
                b = c;
                if (a == v && b == w)
                    break;
            }
            // An area whose sides lie on average closer than `touching` plus how far its pieces can
            // bow off their true curves (area under that × half its way round) can't be told from
            // none, by the same allowances that join points and curves above: a face seen nearly
            // edge on, whose sampled sides zig-zag across each other into slivers no solid can be
            // made on.
            const double area = signedArea(loop);
            const double least = std::max(touching * touching, (touching + (around > 0 ? bow / around : 0)) * around / 2);
            if (area > least)
                areas.push_back({loop, area, root(v)});
            else if (area < -least)
                outsides.push_back({loop, area, root(v)});
        }

    // 6. Islands: a group lying inside an area of another group is a hole in the smallest
    //    such area (and still its own profile).
    std::vector<std::vector<Path>> holes(areas.size());
    for (const Face &o : outsides) {
        int in = -1;
        for (std::size_t i = 0; i < areas.size(); ++i)
            if (areas[i].group != o.group && inside(o.loop[0], areas[i].loop)
                && (in < 0 || areas[i].area < areas[in].area))
                in = int(i);
        if (in >= 0)
            holes[in].push_back(o.loop);
    }
    for (std::size_t i = 0; i < areas.size(); ++i) {
        Profile p{withoutSpikes(areas[i].loop, touching), holes[i], areas[i].area};
        for (Path &h : p.holes)
            h = withoutSpikes(h, touching);
        for (const Path &h : holes[i])
            p.area -= std::abs(signedArea(h));
        // 7. An outline that runs back and forth across itself (owner, 2026-11-26: a shaded wedge across a projected
        //    part). Where two pieces lie along each other a hair apart (one curve projected twice, from two edges, as a
        //    line and as a spline 0.0001 mm off it) and cross at shallow angles, joining points closer than `touching`
        //    moves them by up to that much, and the way round picks up zero-width lobes crossing one another (1492 on
        //    one outline): the area is still right, but the triangulator, given such a loop, fills far outside it
        //    (322.5 mm2 of profile, 1360.7 mm2 shaded). Only those outlines (their triangles don't cover their own area)
        //    are drawn again by Clipper2 (positive winding: what the loop goes round), which keeps what they enclose and
        //    drops the lobes; every other outline stays exactly as found.
        for (Profile &clean : untangled(std::move(p), touching))
            result.profiles.push_back(std::move(clean));
    }
    return result;
}

bool contains(const Profile &profile, P p) {
    return inside(p, profile.outer)
        && std::none_of(profile.holes.begin(), profile.holes.end(), [&](const Path &h) { return inside(p, h); });
}

// Manifold's triangulator (the Lite engine's library): outline anticlockwise, holes clockwise,
// as find() gives them.
// The points of a loop that keep it within `tol` of itself (Douglas-Peucker; first and last always kept).
static std::vector<std::size_t> keptPoints(const Path &loop, double tol) {
    const std::size_t n = loop.size();
    if (n < 4)
        return [&] { std::vector<std::size_t> all(n); for (std::size_t i = 0; i < n; ++i) all[i] = i; return all; }();
    std::vector<char> keep(n, 0);
    keep[0] = keep[n - 1] = 1;
    std::vector<std::pair<std::size_t, std::size_t>> todo{{0, n - 1}};
    while (!todo.empty()) {
        const auto [a, b] = todo.back();
        todo.pop_back();
        const double dx = loop[b].u - loop[a].u, dy = loop[b].v - loop[a].v, len = std::hypot(dx, dy);
        double worst = -1;
        std::size_t at = a;
        for (std::size_t i = a + 1; i < b; ++i) {
            const double d = len > 0 ? std::abs((loop[i].u - loop[a].u) * dy - (loop[i].v - loop[a].v) * dx) / len
                                     : std::hypot(loop[i].u - loop[a].u, loop[i].v - loop[a].v);
            if (d > worst) { worst = d; at = i; }
        }
        if (worst > tol) {
            keep[at] = 1;
            todo.push_back({a, at});
            todo.push_back({at, b});
        }
    }
    std::vector<std::size_t> out;
    for (std::size_t i = 0; i < n; ++i)
        if (keep[i])
            out.push_back(i);
    return out;
}

std::vector<int> triangles(const Profile &profile) {
    // The shading only: each loop first taken down to the points that keep it within 1e-5 mm of itself
    // (a spline is drawn at 24 points a pole, and a projected face's outline can be 450 000 points: 8 s to
    // triangulate, for no difference anyone can see). Numbered as before, so the triangles index the whole
    // outline; if the triangulator can't take the thinned loops, the whole ones.
    for (const double tol : {1e-5, 0.0}) {
        manifold::PolygonsIdx polys;
        int next = 0;
        auto add = [&](const Path &loop) {
            manifold::SimplePolygonIdx poly;
            if (tol > 0) {
                for (const std::size_t i : keptPoints(loop, tol))
                    poly.push_back({manifold::vec2(loop[i].u, loop[i].v), next + int(i)});
            } else {
                for (std::size_t i = 0; i < loop.size(); ++i)
                    poly.push_back({manifold::vec2(loop[i].u, loop[i].v), next + int(i)});
            }
            next += int(loop.size());
            polys.push_back(std::move(poly));
        };
        add(profile.outer);
        for (const Path &h : profile.holes)
            add(h);
        std::vector<int> out;
        try {
            for (const manifold::ivec3 &t : manifold::TriangulateIdx(polys))
                out.insert(out.end(), {t.x, t.y, t.z});
        } catch (...) {
            out.clear();
        }
        if (!out.empty())
            return out;
    }
    return {};
}

} // namespace profiles
