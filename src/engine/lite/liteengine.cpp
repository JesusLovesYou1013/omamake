// Lite engine: Manifold3D (watertight triangle meshes). Fast and robust booleans;
// curves are approximated by triangles.

#include "engine/engine.h"
#include "engine/lite/litechamfer.h"
#include "engine/lite/litecurves.h"
#include "engine/exactflat.h"
#include "engine/exactstep.h"
#include "engine/lite/liteexact.h"
#include "engine/lite/liteimport.h"
#include "engine/lite/litethread.h"
#include "engine/lite/litetopo.h"
#include "engine/lite/litevolume.h"
#include "engine/stop.h"
#include "engine/wallclear.h"

#include <manifold/cross_section.h>
#include <manifold/manifold.h>

#include <algorithm>
#include <fstream>
#include <iterator>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <memory>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace omamake {

// A separate piece of a Lite body thinner than this on average is never a part of it (pieces, withoutSlivers).
// Wider than the exact engines' kSliverWidth (0.0001 mm): Lite's curves are facets (96 to a circle: 0.016 mm off a
// 30 mm one), so where a cut's outline runs along a faceted rim, needles about 0.0003 mm thick are left there that a
// true curve never leaves (2026-12-24: a pocket of 21 profiles left 3 of 0.0002 mm3; Heavy made one body, Lite four, and
// the rebuild of a Heavy design stopped). Still 16 times finer than that facet error, and no made feature is this thin.
// It grows with the body (a millionth of its box's diagonal), as facet gaps grow with the curves: the same design
// drawn 30.48 times bigger left needles 0.004 mm thick on a body 13 m across.
constexpr double kLiteSliverWidth = 1e-3;   // mm, at least
static double liteSliverWidth(const manifold::Manifold &body) {
    const manifold::Box b = body.BoundingBox();
    const double dx = b.max.x - b.min.x, dy = b.max.y - b.min.y, dz = b.max.z - b.min.z;
    const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);
    return std::max(kLiteSliverWidth, std::isfinite(diagonal) ? 1e-6 * diagonal : 0.0);
}
namespace {
// An edge's points with its ends moved to its true corners: a point next to an end that now lies past it (the corner
// moved along the curve beyond it, a left-hand thread's flank: the line went 0.1 mm on and came back) is left out,
// so the line runs from its corner on, never back across it.
void trimPastEnds(std::vector<manifold::vec3> &pts) {
    while (pts.size() > 2 && manifold::la::dot(pts[1] - pts[0], pts[2] - pts[0]) < 0)
        pts.erase(pts.begin() + 1);
    while (pts.size() > 2) {
        const std::size_t n = pts.size();
        if (manifold::la::dot(pts[n - 2] - pts[n - 1], pts[n - 3] - pts[n - 1]) >= 0)
            break;
        pts.erase(pts.end() - 2);
    }
}

// A body's marks as its faces read them: each triangle's surface, a sliver joined to a face taking that face's
// (Topo::markFrom).
std::vector<lite::curves::Surface> marksOf(const manifold::Manifold &solid, const lite::Topo &topo) {
    std::vector<lite::curves::Surface> marks = lite::curves::surfacesOf(solid);
    if (marks.size() != topo.face.size())
        return marks;
    // Followed to its end (2026-12-03): a sliver can take the mark of one that was itself joined on to another face (a
    // flank's one-triangle bit at a thread chamfer, joined to a flank bit that went to the cone: the cone face kept one
    // flank triangle and was named nothing, parity item 5).
    const std::vector<lite::curves::Surface> own = marks;
    for (const auto &[k, first] : topo.markFrom) {
        std::uint32_t from = first;
        for (std::size_t hops = 0; hops < topo.markFrom.size(); ++hops) {
            const auto next = topo.markFrom.find(from);
            if (next == topo.markFrom.end() || next->second == from)
                break;
            from = next->second;
        }
        marks[k] = own[from];
    }
    return marks;
}

// The point of triangle abc nearest q (Ericson, Real-Time Collision Detection 5.1.5).
manifold::vec3 nearestOnTriangle(manifold::vec3 q, manifold::vec3 a, manifold::vec3 b, manifold::vec3 c) {
    namespace la = manifold::la;
    const manifold::vec3 ab = b - a, ac = c - a, ap = q - a;
    const double d1 = la::dot(ab, ap), d2 = la::dot(ac, ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const manifold::vec3 bp = q - b;
    const double d3 = la::dot(ab, bp), d4 = la::dot(ac, bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
    const manifold::vec3 cp = q - c;
    const double d5 = la::dot(ab, cp), d6 = la::dot(ac, cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    const double den = 1 / (va + vb + vc);
    return a + ab * (vb * den) + ac * (vc * den);
}

// A point moved onto a marked surface (along its normal, the nearer way, a few times).
manifold::vec3 ontoSurface(const lite::curves::Surface &s, manifold::vec3 p) {
    // A NURBS face: its nearest point is its foot already, one search (2026-12-28: the normal steps below cost about 18
    // searches a point, and a file's B-spline faces kept as such took one import's volume from seconds to 13 minutes).
    if (s.kind == lite::curves::Surface::Spline && s.spline) {
        const auto uv = s.spline->param({p.x, p.y, p.z});
        const auto q = s.spline->point(uv[0], uv[1]);
        return manifold::vec3(q[0], q[1], q[2]);
    }
    for (int it = 0; it < 6; ++it) {
        manifold::vec3 n;
        const double d = s.off(p, &n);
        if (!std::isfinite(d) || manifold::la::length(n) == 0)
            return p;
        if (d < 1e-14)
            break;
        const manifold::vec3 a = p + n * d, b = p - n * d;
        p = s.off(a) <= s.off(b) ? a : b;
    }
    return p;
}

// An edge's points on the two true surfaces it runs between, end to end (each end on the third surface there too),
// trimmed where they run past its ends; empty when the edge has no two marked surfaces or they won't meet along it.
// trueEdges draws curved edges from them; exactEdgePoints hands them to recognizeCurve (2026-12-03).
std::vector<manifold::vec3> edgeOnSurfaces(const lite::Topo &topo, const std::vector<lite::curves::Surface> &marks, std::size_t e, double onTol,
                                           double step = 0) {
    const auto &chain = topo.edges[e];
    if (chain.size() < 2 || marks.size() != topo.face.size())
        return {};
    const std::vector<std::size_t> sides = topo.trianglesOn(chain[0], chain[1]);
    if (sides.size() != 2)
        return {};
    const lite::curves::Surface &s1 = marks[sides[0]], &s2 = marks[sides[1]];
    if (s1.kind == lite::curves::Surface::Unknown || s2.kind == lite::curves::Surface::Unknown || s1.same(s2, onTol))
        return {};
    std::vector<manifold::vec3> along;
    along.reserve(chain.size());
    for (const std::uint64_t v : chain)
        along.push_back(topo.pos[v]);
    along.front() = topo.at(chain.front()), along.back() = topo.at(chain.back());
    trimPastEnds(along);
    std::vector<lite::curves::Surface> endsOn[2];
    for (int end = 0; end < 2; ++end)
        for (const std::size_t t : topo.trianglesAt(end ? chain.back() : chain.front())) {
            const lite::curves::Surface &m = marks[t];
            if (m.kind != lite::curves::Surface::Unknown && !m.same(s1, onTol) && !m.same(s2, onTol)
                && std::none_of(endsOn[end].begin(), endsOn[end].end(), [&](const lite::curves::Surface &o) { return o.same(m, onTol); }))
                endsOn[end].push_back(m);
        }
    std::vector<manifold::vec3> pts = lite::curves::edgeExact(s1, s2, along, step > 0 ? step : std::max(1e-3, topo.size * 2e-3), onTol, nullptr, {}, 0, endsOn);
    trimPastEnds(pts);
    return pts;
}

// A Lite body's true volume (owner, 2026-12-03: Lite and Heavy alike to 0.001 mm; Lite's was its triangles', up to 0.29 %
// low on anything curved). The triangles' volume, plus for each triangle the sliver between it and the true surface its
// mark names: the surface's height over the triangle (along its normal) integrated by the rule exact for any quadratic,
// area / 3 x (the heights at its three edge middles); on a cylinder, cone, sphere or torus seven points inside it (see the loop). Each edge's middle is moved onto the true surface of both triangles
// beside it (one surface: straight onto it; two: onto where they meet, by turns), so neighbours share one point and the
// slivers fit together. A circle's sides in 3.75 degree steps come out within 3e-6 of the true volume. An unmarked
// (unknown) side counts flat, as before; a middle that won't settle onto its surfaces is left where it is (counted).
double trueVolume(const manifold::Manifold &solid, const lite::Topo &topo, std::size_t *unsettled = nullptr,
                  std::string *how = nullptr) {
    using manifold::vec3;
    namespace la = manifold::la;
    const double flat = solid.Volume();
    const std::vector<lite::curves::Surface> marks = marksOf(solid, topo);
    const std::size_t nt = topo.tri.size() / 3;
    if (marks.size() != nt)
        return flat;
    // From the true surfaces themselves first (owner, 2026-12-03: "based on the logical dimensions rather than the
    // rendered dimensions"; litevolume.h); the triangles' way below only when that can't be done (said in `how`).
    {
        double exact = 0;
        std::string why;
        if (lite::surfaceVolume(topo, marks, exact, why)) {
            if (how)
                *how = "true surfaces";
            return exact;
        }
        if (how)
            *how = "triangles (not from the true surfaces: " + why + ")";
    }
    const auto onto = ontoSurface;
    std::unordered_map<std::uint64_t, vec3> moved;   // each edge's middle on the true surfaces, by its two vertices
    moved.reserve(nt * 2);
    std::size_t stuck = 0;
    const auto middle = [&](std::uint32_t a, std::uint32_t b) -> vec3 {
        const std::uint64_t key = a < b ? (std::uint64_t(a) << 32 | b) : (std::uint64_t(b) << 32 | a);
        if (const auto f = moved.find(key); f != moved.end())
            return f->second;
        const vec3 m = (topo.pos[a] + topo.pos[b]) * 0.5;
        std::vector<const lite::curves::Surface *> on;
        bool curved = false;
        for (const std::size_t k : topo.trianglesOn(a, b)) {
            const lite::curves::Surface &s = marks[k];
            if (s.kind == lite::curves::Surface::Unknown)
                continue;
            curved = curved || s.curved();
            bool seen = false;
            for (const auto *o : on)
                seen = seen || o->same(s, 1e-9 * std::max(1.0, topo.size));
            if (!seen)
                on.push_back(&s);
        }
        vec3 p = m;
        if (curved && !on.empty()) {
            // A file's NURBS face meets the faces beside it only within its file's gap (spline::Patch::gap): there the
            // point is settled once it lies that near every surface, which is as near as they come.
            double gap = 0;
            for (const auto *s : on)
                if (s->kind == lite::curves::Surface::Spline && s->spline)
                    gap = std::max(gap, 1.5 * s->spline->gap);
            const double settled = std::max(1e-9 * std::max(1.0, topo.size), gap);
            const auto worstOff = [&](vec3 q) {
                double w = 0;
                for (const auto *s : on)
                    w = std::max(w, s->off(q));
                return w;
            };
            for (int it = 0; it < 40; ++it) {
                const vec3 was = p;
                for (const auto *s : on)
                    p = onto(*s, p);
                if (la::length(p - was) < 1e-13 * std::max(1.0, topo.size) || (gap > 0 && worstOff(p) <= gap))
                    break;
            }
            const double worst = worstOff(p);
            // Settled onto every surface, and near the drawn middle (a sag, never a jump to another branch).
            if (!(worst <= settled) || la::length(p - m) > 0.25 * la::length(topo.pos[a] - topo.pos[b]) + 1e-9) {
                p = m;
                ++stuck;
            }
        }
        moved.emplace(key, p);
        return p;
    };
    double sliver = 0;
    for (std::size_t k = 0; k < nt; ++k) {
        const std::uint32_t i0 = topo.tri[3 * k], i1 = topo.tri[3 * k + 1], i2 = topo.tri[3 * k + 2];
        const vec3 &a = topo.pos[i0], &b = topo.pos[i1], &c = topo.pos[i2];
        const vec3 cross = la::cross(b - a, c - a);
        const double twice = la::length(cross);
        if (twice <= 0)
            continue;
        const vec3 n = cross / twice;
        const double h = la::dot(middle(i0, i1) - (a + b) * 0.5, n) + la::dot(middle(i1, i2) - (b + c) * 0.5, n)
                       + la::dot(middle(i2, i0) - (c + a) * 0.5, n);
        // On a cylinder, cone, sphere or torus (each point put on it by a formula, so quick), the height at seven points
        // inside the triangle instead, each carried along its normal onto the surface (Strang and Fix's rule, exact for
        // any polynomial up to the fifth power): a cone's long side triangles, rim to rim, see a height that isn't
        // quadratic (its radius changes along them as they curve round), and the edge middles alone left a revolved
        // frustum 0.0026 % low, a pointed cone 0.01 % (2026-12-03, parity cases rev-cone, rev-cone-tip). Any other
        // surface (a sketch curve swept or turned: putting a point on it is a search) keeps the edge middles, as fast as
        // before.
        const lite::curves::Surface &own = marks[k];
        const bool analytic = own.kind == lite::curves::Surface::Cylinder || own.kind == lite::curves::Surface::Cone
                           || own.kind == lite::curves::Surface::Sphere || own.kind == lite::curves::Surface::Torus;
        if (analytic) {
            static constexpr double kW[3] = {0.225, 0.13239415278850619, 0.12593918054482714};
            static constexpr double kA[3] = {1.0 / 3, 0.059715871789769820, 0.79742698535308720};
            static constexpr double kB[3] = {1.0 / 3, 0.47014206410511509, 0.10128650732345633};
            const double sag = 0.25 * std::sqrt(twice) + 1e-9, onTol = 1e-9 * std::max(1.0, topo.size);
            const auto heightAt = [&](const vec3 &g, double &out) {
                double t = 0;
                for (int it = 0; it < 8; ++it) {
                    const double was = t;
                    t = la::dot(onto(own, g + n * t) - g, n);
                    if (std::abs(t - was) < 1e-13 * std::max(1.0, topo.size))
                        break;
                }
                out = t;
                return own.off(g + n * t) <= onTol && std::abs(t) <= sag;   // on it, within a sag (never another branch)
            };
            double sum = 0;
            bool ok = true;
            for (int r = 0; ok && r < 3; ++r) {
                const double A = kA[r], B = kB[r];
                const vec3 pts[3] = {a * A + b * B + c * B, a * B + b * A + c * B, a * B + b * B + c * A};
                for (int q = 0; ok && q < (r == 0 ? 1 : 3); ++q) {
                    double hq = 0;
                    ok = heightAt(pts[q], hq);
                    sum += kW[r] * hq;
                }
            }
            if (ok) {
                sliver += twice / 2 * sum;
                continue;
            }
        }
        sliver += twice / 2 / 3 * h;
    }
    if (unsettled)
        *unsettled = stuck;
    return flat + sliver;
}

// A Lite body's saved bytes start so (saveBody): "OMLITE2" since 2026-11-26 (each triangle's shape kept, so faces
// come back the same), "OMLITE1" still read.
constexpr char kLiteMagic[8] = {'O', 'M', 'L', 'I', 'T', 'E', '3', '\n'};
constexpr char kLiteMagic2[8] = {'O', 'M', 'L', 'I', 'T', 'E', '2', '\n'};
constexpr char kLiteMagic1[8] = {'O', 'M', 'L', 'I', 'T', 'E', '1', '\n'};
// "OMLITE4" (2026-11-26, smaller files): OMLITE3 with only its corners stored otherwise, everything else the same bytes.
// Each corner as the difference from the one before (zigzag: small either way), then the differences' bytes grouped
// (every first byte, then every second...), 4 bytes each when all fit, else 8. Lossless; packed with zstd
// (document/pack.h), the plate's 510,592 triangles' corners take 1.2 MB instead of 2.0. Read by turning it back into
// OMLITE3 (fromCompactCorners) for the same reader as before.
constexpr char kLiteMagic4[8] = {'O', 'M', 'L', 'I', 'T', 'E', '4', '\n'};
constexpr std::size_t kLiteHead3 = 8 + 3 * sizeof(std::uint64_t);   // magic, then point, triangle and shape counts

bool startsWith(std::string_view bytes, const char (&magic)[8]) {
    return bytes.size() >= 8 && bytes.compare(0, 8, std::string_view(magic, 8)) == 0;
}

// OMLITE3 -> OMLITE4 (any other bytes come back unchanged).
std::string toCompactCorners(std::string v3) {
    if (!startsWith(v3, kLiteMagic) || v3.size() < kLiteHead3)
        return v3;
    std::uint64_t points = 0, triangles = 0;
    std::memcpy(&points, v3.data() + 8, 8);
    std::memcpy(&triangles, v3.data() + 16, 8);
    const std::size_t at = kLiteHead3 + std::size_t(points) * 24, n = std::size_t(triangles) * 3;
    if (v3.size() < at + n * 8)
        return v3;
    std::vector<std::uint64_t> zig(n);
    std::uint64_t before = 0, widest = 0;
    for (std::size_t i = 0; i < n; ++i) {
        std::uint64_t c;
        std::memcpy(&c, v3.data() + at + i * 8, 8);
        const std::int64_t d = std::int64_t(c - before);
        before = c;
        zig[i] = (std::uint64_t(d) << 1) ^ std::uint64_t(d >> 63);
        widest |= zig[i];
    }
    const unsigned char width = widest >> 32 ? 8 : 4;
    std::string out;
    out.reserve(v3.size());
    out.append(kLiteMagic4, 8);
    out.append(v3, 8, at - 8);
    out.push_back(char(width));
    for (unsigned b = 0; b < width; ++b)
        for (std::size_t i = 0; i < n; ++i)
            out.push_back(char((zig[i] >> (8 * b)) & 0xFF));
    out.append(v3, at + n * 8, std::string::npos);
    return out;
}

// OMLITE4 -> OMLITE3; empty if the bytes are cut short.
std::string fromCompactCorners(std::string_view v4) {
    if (!startsWith(v4, kLiteMagic4) || v4.size() < kLiteHead3)
        return {};
    std::uint64_t points = 0, triangles = 0;
    std::memcpy(&points, v4.data() + 8, 8);
    std::memcpy(&triangles, v4.data() + 16, 8);
    const std::size_t at = kLiteHead3 + std::size_t(points) * 24, n = std::size_t(triangles) * 3;
    if (v4.size() < at + 1)
        return {};
    const unsigned width = (unsigned char)v4[at];
    if ((width != 4 && width != 8) || v4.size() < at + 1 + n * width)
        return {};
    std::string out;
    out.reserve(v4.size() + n * (8 - width));
    out.append(kLiteMagic, 8);
    out.append(v4.data() + 8, at - 8);
    std::uint64_t c = 0;
    const char *planes = v4.data() + at + 1;
    for (std::size_t i = 0; i < n; ++i) {
        std::uint64_t z = 0;
        for (unsigned b = 0; b < width; ++b)
            z |= std::uint64_t((unsigned char)planes[b * n + i]) << (8 * b);
        const std::int64_t d = std::int64_t(z >> 1) ^ -std::int64_t(z & 1);
        c += std::uint64_t(d);
        out.append(reinterpret_cast<const char *>(&c), 8);
    }
    out.append(v4.data() + at + 1 + n * width, v4.size() - (at + 1 + n * width));
    return out;
}
// Sides a whole turn, as Lite's circles: Revolve's.
constexpr int kLiteCircleSides = 96;
// True-curve cuts (owner, 2026-12-01: "most geometry within 0.001 mm of OpenCascade"): curved faces where two bodies
// meet are made true to this, ten times inside that, before any Join, Cut or Intersect (curves::trueNear).
constexpr double kTrueCurve = 1e-4;
// An exact path (a screw edge) as drawn: its flats within this of the true edge, as drawn (2026-12-02: points dense
// only where the drawn edge bends). 20 times inside the 0.001 mm the drawing is held to; each point itself is exact.
constexpr double kPathFlat = 5e-5;

// An imported mesh's triangles as the file had them (Import Mesh's cleaning done): what Fit Curved Surfaces fits.
struct LiteSource {
    std::vector<double> points;            // x, y, z each
    std::vector<std::uint64_t> corners;    // 3 a triangle
};

class LiteEngine final : public GeometryEngine {
public:
    std::string name() const override { return "Lite (Manifold3D)"; }

    BodyId box(double x, double y, double z) override {
        return keep(lite::curves::tagBox(manifold::Manifold::Cube({x, y, z}, false), {x, y, z}));
    }

    BodyId extrude(const Profile &profile, double height) override {
        manifold::Polygons polygons;
        for (const auto &loop : profile.loops) {
            manifold::SimplePolygon polygon;
            for (const auto &p : loop)
                polygon.push_back({p.x, p.y});
            polygons.push_back(std::move(polygon));
        }
        const manifold::CrossSection section(polygons, manifold::CrossSection::FillRule::EvenOdd);
        return keep(lite::curves::tagExtrude(manifold::Manifold::Extrude(section.ToPolygons(), height), profile, 0, height));
    }

    BodyId extrudeOn(const Profile &profile, const Placement &place, double from, double to, double taper) override {
        m_why.clear();
        const manifold::vec3 px(place.x[0], place.x[1], place.x[2]), py(place.y[0], place.y[1], place.y[2]);
        const manifold::mat3x4 onPlace(px, py, manifold::la::cross(px, py), manifold::vec3(place.origin[0], place.origin[1], place.origin[2]));
        if (std::abs(taper) > 1e-9) {   // 2026-12-03: Lite's own taper (curves::taperedExtrude), Heavy's way round
            const double a = taper * M_PI / 180;
            if (std::abs(a) >= M_PI / 2 - 1e-3) {
                m_why = "the taper angle must be less than 90 degrees";
                return 0;
            }
            if (std::abs(to - from) < 1e-9)
                return 0;
            const manifold::Manifold made = lite::curves::taperedExtrude(profile, from, to, std::tan(a) * std::abs(to - from), m_why);
            if (made.IsEmpty()) {
                std::fprintf(stderr, "engine: taper of %.3f degrees not made: %s\n", taper, m_why.c_str());
                return 0;
            }
            return keep(made.Transform(onPlace));
        }
        const bool pushedDown = to < from;   // the way Heavy's prism goes, for its cylinders' axes
        if (to < from)
            std::swap(from, to);
        if (to - from < 1e-9)
            return 0;
        manifold::Polygons polygons;
        for (const auto &loop : profile.loops) {
            manifold::SimplePolygon polygon;
            for (const auto &p : loop)
                polygon.push_back({p.x, p.y});
            polygons.push_back(std::move(polygon));
        }
        const manifold::CrossSection section(polygons, manifold::CrossSection::FillRule::EvenOdd);
        // TrueCurve: each side marked with the surface its profile step sweeps (a plane, or a cylinder for an arc), the
        // ends as planes; made at the origin, marked, then placed (the move rides with the triangles).
        manifold::Manifold prism = lite::curves::tagExtrude(manifold::Manifold::Extrude(section.ToPolygons(), to - from), profile, 0, to - from, pushedDown)
                                       .Translate({0, 0, from});
        const manifold::vec3 x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]);
        const manifold::vec3 n = manifold::la::cross(x, y);
        const manifold::mat3x4 m(x, y, n, manifold::vec3(place.origin[0], place.origin[1], place.origin[2]));
        return keep(prism.Transform(m));
    }

    // Revolve (owner, 2026-11-26: next in the Lite port, after Fillet/Chamfer): the profile's outline, as extrudeOn
    // reads it (its loops even-odd, holes and all), turned about the axis with Manifold's Revolve, 96 sides a whole turn
    // (as Lite's circles), from `from` to `to` degrees right-handed about `axisDir`. The Document has put the axis in
    // the profile's plane with the profile on the side n x axisDir (n = the plane's normal), so a positive turn heads
    // toward +n, as Heavy's. A whole turn is closed, no seam.
    BodyId revolveOn(const Profile &profile, const Placement &place, const double axisPoint[3], const double axisDir[3],
                     double from, double to) override {
        m_why.clear();
        const double lo = std::min(from, to), span = std::min(std::abs(to - from), 360.0);
        if (span < 1e-9)
            return 0;
        const manifold::vec3 x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]),
            o(place.origin[0], place.origin[1], place.origin[2]), at(axisPoint[0], axisPoint[1], axisPoint[2]);
        const manifold::vec3 d = manifold::la::normalize(manifold::vec3(axisDir[0], axisDir[1], axisDir[2]));
        const manifold::vec3 n = manifold::la::normalize(manifold::la::cross(x, y));
        const manifold::vec3 u = manifold::la::cross(n, d);           // across the axis, toward the profile
        // Each point as (its distance out from the axis, how far along it): Manifold's Revolve turns that about its Y.
        manifold::Polygons polygons;
        std::vector<std::vector<manifold::vec2>> arcCentres;   // TrueCurve: each step's arc centre, as (out, along)
        std::vector<std::vector<double>> arcRadii;              // and its radius (NaN: straight or not known)
        const double none = std::numeric_limits<double>::quiet_NaN();
        for (std::size_t l = 0; l < profile.loops.size(); ++l) {
            const auto &loop = profile.loops[l];
            manifold::SimplePolygon polygon;
            const bool arcs = l < profile.centres.size() && profile.centres[l].size() == loop.size();
            std::vector<manifold::vec2> centres;
            std::vector<double> radii;
            const bool sized = arcs && l < profile.radii.size() && profile.radii[l].size() == loop.size();
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const auto &p = loop[i];
                const manifold::vec3 q = o + x * p.x + y * p.y - at;
                const double r = manifold::la::dot(q, u);
                if (r < -1e-6) {
                    m_why = "the profile crosses the axis";
                    return 0;
                }
                polygon.push_back({std::max(r, 0.0), manifold::la::dot(q, d)});
                if (arcs) {
                    const Point2 &c = profile.centres[l][i];
                    const bool straight = std::isnan(c.x) || std::isnan(c.y)
                        || (l < profile.onCurve.size() && i < profile.onCurve[l].size() && profile.onCurve[l][i] >= 0);
                    const manifold::vec3 cq = o + x * c.x + y * c.y - at;
                    centres.push_back(straight ? manifold::vec2(none, none) : manifold::vec2(manifold::la::dot(cq, u), manifold::la::dot(cq, d)));
                    radii.push_back(straight || !sized ? none : profile.radii[l][i]);
                }
            }
            polygons.push_back(std::move(polygon));
            arcCentres.push_back(std::move(centres));
            arcRadii.push_back(std::move(radii));
        }
        const manifold::CrossSection section(polygons, manifold::CrossSection::FillRule::EvenOdd);
        if (section.IsEmpty()) {
            m_why = "the profile has no area";
            return 0;
        }
        manifold::Manifold turned = manifold::Manifold::Revolve(section.ToPolygons(), kLiteCircleSides, span);
        if (turned.IsEmpty() || turned.Status() != manifold::Manifold::Error::NoError) {
            m_why = "the profile couldn't be turned into a solid";
            return 0;
        }
        // TrueCurve: each side marked with what its profile step turns into (a cylinder, cone, plane, sphere or torus),
        // a part turn's ends as planes; in Revolve's own frame, before it is placed.
        std::vector<std::vector<manifold::vec2>> rz;
        for (const auto &polygon : polygons)
            rz.emplace_back(polygon.begin(), polygon.end());
        // The sketch's curves exactly, moved into (out, along) as the points are (a rigid move: o + x p.x + y p.y - at
        // read along u and d).
        std::vector<std::shared_ptr<const lite::curves::Curve2>> exact(profile.curves.size());
        {
            const manifold::vec3 o0 = o - at;
            const manifold::vec2 origin(manifold::la::dot(o0, u), manifold::la::dot(o0, d)), X(manifold::la::dot(x, u), manifold::la::dot(x, d)),
                Y(manifold::la::dot(y, u), manifold::la::dot(y, d));
            for (std::size_t i = 0; i < profile.curves.size(); ++i) {
                if (const auto c = lite::curves::Curve2::from(profile.curves[i]))
                    exact[i] = c->movedBy(origin, X, Y);
                else
                    std::fprintf(stderr, "truecurve: Revolve: the sketch's curve %zu couldn't be read exactly; its side left unmarked\n", i);
            }
        }
        turned = lite::curves::tagRevolve(turned, rz, arcCentres, span, arcRadii, exact, profile.onCurve);
        // Revolve's +X is the profile's side (u) turned to the start angle; its Z the axis.
        const double a = lo * M_PI / 180;
        const manifold::vec3 startX = u * std::cos(a) + n * std::sin(a);
        const manifold::mat3x4 m(startX, manifold::la::cross(d, startX), d, at);
        // Its axis, for Project to read its round faces by (ownOutlines): its triangles keep the turn's shape ID
        // through later tools; a face moved off this axis no longer fits it, and is simply not read by it.
        if (const int shape = turned.OriginalID(); shape >= 0) {
            std::lock_guard<std::mutex> hold(m_axisLock);
            m_turnAxis[std::uint32_t(shape)] = {at, d};
        } else {
            std::fprintf(stderr, "lite: Revolve: the turn has no shape ID, its round faces project as flats\n");
        }
        return keep(turned.Transform(m));
    }

    // The true volume (trueVolume above), kept per body while its triangles are the same: Properties and the tests ask often.
    double volume(BodyId body) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end())
            return 0;
        const std::size_t tris = found->second.NumTri();
        {
            const std::lock_guard<std::mutex> hold(m_volumeLock);
            if (const auto f = m_volumes.find(body); f != m_volumes.end() && f->second.first == tris)
                return f->second.second;
        }
        const auto topo = topoOf(body);
        std::size_t stuck = 0;
        std::string how = "triangles (no topology)";
        const auto started = std::chrono::steady_clock::now();
        const double v = topo ? trueVolume(found->second, *topo, &stuck, &how) : found->second.Volume();
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
        if (stuck || ms > 200 || how != "true surfaces")
            std::fprintf(stderr, "engine: volume of body %lu: %.9f mm3 from the %s (triangles' %.6f), %.0f ms, %zu edge middle(s) left on the triangles\n",
                         static_cast<unsigned long>(body), v, how.c_str(), found->second.Volume(), ms, stuck);
        const std::lock_guard<std::mutex> hold(m_volumeLock);
        m_volumes[body] = {tris, v};
        return v;
    }

    // As the Heavy engine's (biggest first, empty when it's one): a cut that leaves pieces apart makes each a body
    // of its own, as Fusion does. Without it Lite kept them one body, so a design made in Heavy (or Fusion) had more
    // bodies than Lite rebuilt, and its open-time rebuild stopped there (2026-11-26). Decompose keeps each triangle's
    // face numbers, so the pieces' faces are the body's own.
    std::vector<BodyId> pieces(BodyId body) override {
        std::vector<manifold::Manifold> found = m_bodies.at(body).Decompose();
        const double sliverWidth = liteSliverWidth(m_bodies.at(body));
        if (found.size() < 2)
            return {};
        std::vector<std::pair<double, std::size_t>> order;
        int slivers = 0;
        for (std::size_t i = 0; i < found.size(); ++i) {
            const double v = std::abs(found[i].Volume()), a = found[i].SurfaceArea();
            // a sliver piece never becomes a body (engine.h, withoutSlivers takes it out of this one)
            if (v < kSliverVolume || (a > 0 && 2 * v / a < sliverWidth))
                ++slivers;
            else
                order.push_back({v, i});
        }
        if (slivers)
            std::fprintf(stderr, "lite: body %llu: %d sliver piece(s) not made bodies\n", (unsigned long long)body, slivers);
        if (order.size() < 2)
            return {};
        std::stable_sort(order.begin(), order.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        std::vector<BodyId> out;
        std::string each;
        for (const auto &[volume, i] : order) {
            const manifold::Box b = found[i].BoundingBox();
            char line[200];
            std::snprintf(line, sizeof line, " | %.4f mm3 in (%.2f %.2f %.2f)-(%.2f %.2f %.2f)", volume, b.min.x, b.min.y, b.min.z, b.max.x, b.max.y, b.max.z);
            each += line;
            out.push_back(keep(std::move(found[i])));
        }
        std::fprintf(stderr, "lite: body %llu is %zu separate solids, each now a body of its own%s\n", (unsigned long long)body, out.size(), each.c_str());
        return out;
    }

    double gap(BodyId a, BodyId b, double search) const override {
        const auto &first = m_bodies.at(a);
        const auto &second = m_bodies.at(b);
        if ((first ^ second).Volume() > 1e-9)
            return 0;
        return std::min(first.MinGap(second, search), search);
    }

    // GB-093 wall clearance, the same code as the Heavy engine's (wallclear.h). A Lite body is its triangles, so each
    // is a flat wall exactly (no curved face standing off them). Without it a cut whose outline lies on the body's own
    // walls (Extrude of a face, pushed as its outline since Lite can't move a face) left a skin of no thickness round
    // every hole of an imported plate (2026-11-26: 12 faces became 244).
    std::string clearWalls(Profile &profile, const Placement &place, double from, double to,
                           const std::vector<BodyId> &bodies, double gap) override {
        const auto started = std::chrono::steady_clock::now();
        if (gap <= 0 || bodies.empty() || std::abs(to - from) < 1e-9)
            return {};
        std::vector<WallTriangle> tris;
        for (const BodyId id : bodies) {
            if (!m_bodies.count(id))
                continue;
            const auto topo = topoOf(id);
            for (std::size_t k = 0; k + 2 < topo->tri.size(); k += 3) {
                WallTriangle t;
                for (int c = 0; c < 3; ++c)
                    for (int j = 0; j < 3; ++j)
                        t.p[c][j] = topo->pos[topo->tri[k + std::size_t(c)]][j];
                tris.push_back(t);
            }
        }
        const std::string line = clearWallsOn(profile, place, from, to, bodies.size(), tris, {}, gap, started);
        if (!line.empty())
            std::fprintf(stderr, "lite: wall clearance: %s\n", line.c_str());
        return line;
    }

    // As the Heavy engine's: the face's sheet and outline (litetopo.h, faceOutline), read off its triangles.
    bool faceProfile(BodyId body, int face, Placement &place, Profile &profile) const override {
        if (!m_bodies.count(body)) {
            std::fprintf(stderr, "lite: face %d of body %llu: no such body\n", face, (unsigned long long)body);
            return false;
        }
        std::string why;
        if (lite::faceOutline(*topoOf(body), face, place, profile, why))
            return true;
        std::fprintf(stderr, "lite: face %d of body %llu has no flat outline: %s\n", face, (unsigned long long)body, why.c_str());
        return false;
    }
    BodyId extrudeFace(BodyId, int, const Placement &, double, double, double) override { return 0; }
    // A body's own flat face moved along its normal, as the Heavy engine's pushFace (parity, 2026-12-10: Lite always
    // said no and pushed the face's outline straight, so a face whose sides lean, a taper or a cone, came out with a
    // step where Heavy's sides carry on). The same rule as Heavy's (pushface.h): each corner of the face carried on
    // along the one straight edge running up from it, every other point on its edge along the face beside it (a
    // plane: in line between its corners; a cylinder: along its axis; a cone: along its line through the tip), the
    // face's inside straight along the normal. The piece between where the face was and where it goes, its sides
    // marked as the faces they carry on, is joined (out) or cut (in). No, and why (the caller then builds and
    // combines as before), where Heavy says no too: a face that isn't flat, a corner without exactly one straight edge
    // up from it, a face beside it of any other kind, an edge it would move past the end of.
    BodyId pushFace(BodyId body, int face, const Placement &place, double distance, std::string &why) override {
        using manifold::vec3;
        namespace la = manifold::la;
        namespace cv = lite::curves;
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || face < 0 || std::uint32_t(face) >= topo->faceCount) {
            why = "no such face";
            return 0;
        }
        if (std::abs(distance) < 1e-9) {
            why = "no distance";
            return 0;
        }
        const std::vector<cv::Surface> marks = marksOf(found->second, *topo);
        if (marks.size() != topo->face.size()) {
            why = "its faces' surfaces aren't known";
            return 0;
        }
        const double tol = 1e-7 * std::max(1.0, topo->size);
        vec3 n = la::normalize(la::cross(vec3(place.x[0], place.x[1], place.x[2]), vec3(place.y[0], place.y[1], place.y[2])));
        // The face's triangles, flat on one plane; out = the way out of the body (its triangles' side).
        std::vector<std::size_t> tris;
        const cv::Surface *plane = nullptr;
        for (std::size_t k = 0; k < topo->face.size(); ++k)
            if (int(topo->face[k]) == face) {
                if (marks[k].kind != cv::Surface::Plane || (plane && !plane->same(marks[k], tol))) {
                    why = "that face isn't flat";
                    return 0;
                }
                plane = &marks[k];
                tris.push_back(k);
            }
        if (tris.empty() || !plane) {
            why = "that face isn't flat";
            return 0;
        }
        const vec3 &t0a = topo->pos[topo->tri[3 * tris[0]]], &t0b = topo->pos[topo->tri[3 * tris[0] + 1]], &t0c = topo->pos[topo->tri[3 * tris[0] + 2]];
        const double side = la::dot(la::cross(t0b - t0a, t0c - t0a), n) < 0 ? -1.0 : 1.0;
        const vec3 out = n * side;
        const double D = distance * side;   // along `out`: > 0 pulled out, < 0 pushed in
        // Its border: sides of one of its triangles only, as that triangle runs them (round the face, seen from out).
        std::map<std::pair<std::uint32_t, std::uint32_t>, int> count;
        for (const std::size_t k : tris)
            for (int c = 0; c < 3; ++c) {
                const std::uint32_t a = topo->tri[3 * k + c], b = topo->tri[3 * k + (c + 1) % 3];
                ++count[{std::min(a, b), std::max(a, b)}];
            }
        std::vector<std::pair<std::uint32_t, std::uint32_t>> border;
        std::unordered_set<std::uint32_t> onBorder, verts;
        for (const std::size_t k : tris)
            for (int c = 0; c < 3; ++c) {
                const std::uint32_t a = topo->tri[3 * k + c], b = topo->tri[3 * k + (c + 1) % 3];
                verts.insert(a);
                if (count[{std::min(a, b), std::max(a, b)}] == 1)
                    border.push_back({a, b}), onBorder.insert(a), onBorder.insert(b);
            }
        const std::set<std::size_t> mine(tris.begin(), tris.end());
        const auto beside = [&](std::uint32_t a, std::uint32_t b) -> const cv::Surface * {
            for (const std::size_t k : topo->trianglesOn(a, b))
                if (!mine.count(k))
                    return &marks[k];
            return nullptr;
        };
        // The edges round it (Topo's chains along its border) and the others meeting them.
        const auto alongBorder = [&](const std::vector<std::uint64_t> &chain) {
            if (chain.size() < 2)
                return false;
            for (std::size_t i = 0; i + 1 < chain.size(); ++i) {
                const std::uint64_t a = chain[i], b = chain[i + 1];
                if (!onBorder.count(std::uint32_t(a)) || !onBorder.count(std::uint32_t(b))
                    || count[{std::uint32_t(std::min(a, b)), std::uint32_t(std::max(a, b))}] != 1)
                    return false;
            }
            return true;
        };
        std::unordered_map<std::uint32_t, vec3> moved;
        std::vector<const std::vector<std::uint64_t> *> round;
        for (const auto &chain : topo->edges)
            if (alongBorder(chain))
                round.push_back(&chain);
        // Corners: where an edge round it ends; carried on along the one straight edge up from each.
        for (const auto *chain : round) {
            if (chain->front() == chain->back())
                continue;
            for (const std::uint64_t v : {chain->front(), chain->back()}) {
                if (moved.count(std::uint32_t(v)))
                    continue;
                const std::vector<std::uint64_t> *up = nullptr;
                int ups = 0;
                for (const auto &other : topo->edges)
                    if ((other.front() == v || other.back() == v) && other.front() != other.back() && !alongBorder(other))
                        ++ups, up = &other;
                if (ups != 1) {
                    why = "a corner of the face hasn't exactly one edge running up from it (" + std::to_string(ups) + ")";
                    return 0;
                }
                const vec3 p = topo->at(v), far = topo->at(up->front() == v ? up->back() : up->front());
                const double len = la::length(far - p);
                const vec3 d = (far - p) / len;
                for (const std::uint64_t w : *up)
                    if (la::length(la::cross(topo->pos[w] - p, d)) > 1e-6 * std::max(1.0, topo->size)) {
                        why = "an edge running up from a corner of the face isn't straight";
                        return 0;
                    }
                const double dn = la::dot(d, out);
                if (std::abs(dn) < 1e-6) {
                    why = "an edge running up from a corner lies along the face";
                    return 0;
                }
                const double s = D / dn;
                if (s > len - tol) {
                    why = "the face would move past the far end of an edge running up from it";
                    return 0;
                }
                moved[std::uint32_t(v)] = p + d * s;
            }
        }
        // Every other point round it: along the face beside it.
        for (const auto *chain : round) {
            const cv::Surface *next = beside(std::uint32_t((*chain)[0]), std::uint32_t((*chain)[1]));
            if (!next || next->kind == cv::Surface::Unknown) {
                why = "a face beside it has no known surface";
                return 0;
            }
            const bool closed = chain->front() == chain->back();
            if (next->kind == cv::Surface::Plane) {
                if (closed) {
                    why = "a flat face beside it runs all the way round";
                    return 0;
                }
                double total = 0;
                std::vector<double> at{0};
                for (std::size_t i = 1; i < chain->size(); ++i)
                    at.push_back(total += la::length(topo->pos[(*chain)[i]] - topo->pos[(*chain)[i - 1]]));
                const vec3 A = moved.at(std::uint32_t(chain->front())), B = moved.at(std::uint32_t(chain->back()));
                for (std::size_t i = 1; i + 1 < chain->size(); ++i)
                    moved[std::uint32_t((*chain)[i])] = A + (B - A) * (at[i] / total);
                continue;
            }
            if (next->kind != cv::Surface::Cylinder && next->kind != cv::Surface::Cone) {
                why = std::string("a face beside it is a ") + next->name() + ", which can't carry on straight";
                return 0;
            }
            for (std::size_t i = closed ? 0 : 1; i + (closed ? 1 : 1) < chain->size() + (closed ? 0 : 0); ++i) {
                const std::uint64_t v = (*chain)[i];
                if (moved.count(std::uint32_t(v)))
                    continue;
                const vec3 p = topo->at(v);
                const vec3 d = next->kind == cv::Surface::Cylinder ? la::normalize(next->d) : la::normalize(p - next->c);
                const double dn = la::dot(d, out);
                if (std::abs(dn) < 1e-6) {
                    why = "the face beside it runs along the face";
                    return 0;
                }
                moved[std::uint32_t(v)] = p + d * (D / dn);
            }
        }
        for (const std::uint32_t v : verts)
            if (!moved.count(v)) {
                if (onBorder.count(v)) {
                    why = "a point on the face's edge isn't on any edge round it";
                    return 0;
                }
                moved[v] = topo->pos[v] + out * D;
            }
        // The piece: where the face is and where it goes, joined by its sides; the far one from the body faces away.
        cv::Table table;
        cv::Surface was = *plane, now = *plane;
        was.c = topo->pos[topo->tri[3 * tris[0]]], now.c = was.c + out * D;
        was.d = out * (D > 0 ? -1.0 : 1.0), now.d = out * (D > 0 ? 1.0 : -1.0);
        const std::uint32_t rowWas = table.add(was), rowNow = table.add(now);
        manifold::MeshGL64 gl;
        gl.numProp = 3;
        std::unordered_map<std::uint32_t, std::uint64_t> lo, hi;
        const auto vert = [&](vec3 p) {
            gl.vertProperties.insert(gl.vertProperties.end(), {p.x, p.y, p.z});
            return std::uint64_t(gl.vertProperties.size() / 3 - 1);
        };
        for (const std::uint32_t v : verts) {
            const vec3 a = topo->pos[v], b = moved.at(v);
            lo[v] = vert(D > 0 ? a : b), hi[v] = vert(D > 0 ? b : a);
        }
        const auto tri = [&](std::uint64_t a, std::uint64_t b, std::uint64_t c, std::uint32_t row) {
            gl.triVerts.insert(gl.triVerts.end(), {a, b, c});
            gl.faceID.push_back(row);
        };
        for (const std::size_t k : tris) {
            const std::uint32_t a = topo->tri[3 * k], b = topo->tri[3 * k + 1], c = topo->tri[3 * k + 2];
            tri(hi[a], hi[b], hi[c], D > 0 ? rowNow : rowWas);
            tri(lo[a], lo[c], lo[b], D > 0 ? rowWas : rowNow);
        }
        for (const auto &[a, b] : border) {
            const std::uint32_t row = table.add(*beside(a, b));
            tri(lo[a], lo[b], hi[b], row);
            tri(lo[a], hi[b], hi[a], row);
        }
        const manifold::Manifold made(gl);
        if (made.Status() != manifold::Manifold::Error::NoError || made.IsEmpty()) {
            why = "the piece between where the face was and where it goes isn't a closed solid (status " + std::to_string(int(made.Status())) + ")";
            return 0;
        }
        const manifold::MeshGL64 back = made.GetMeshGL64();
        const manifold::Manifold piece = back.faceID.size() == back.NumTri()
            ? cv::tagged(made.AsOriginal(), std::move(table), std::vector<std::uint32_t>(back.faceID.begin(), back.faceID.end()), "Push face")
            : made;
        const BodyId tool = keep(piece);
        const BodyId result = combine(body, {tool}, D > 0 ? Combine::Join : Combine::Cut, 0);
        release(tool);
        if (!result || m_bodies.at(result).IsEmpty()) {
            if (result)
                release(result);
            why = "the face couldn't be moved";
            return 0;
        }
        std::fprintf(stderr, "lite: face %d moved %.4f mm, its neighbours carried on along their own surfaces (%zu corners, %zu points)\n",
                     face, distance, moved.size(), verts.size());
        return result;
    }
    // A flat face's plane from its own corners at full precision (2026-11-26, Lite's exact Project: a sketch on the face
    // put on the plane its triangles' single-precision copy tipped a hair, so a projected corner missed the end of the
    // line it is on by 1e-5 mm). Only when every corner lies on it within a billionth of the body's size: a face
    // built flat (an imported plane, an extrude's cap, a cut through one); anything less is no true plane (false, and the
    // triangles' plane used as before).
    bool planeOfFace(BodyId body, int face, double *origin, double *normal) const override {
        if (!m_bodies.count(body))
            return false;
        const auto topo = topoOf(body);
        const lite::Topo &t = *topo;
        double n[3] = {0, 0, 0};
        std::vector<std::uint32_t> corners;
        for (std::size_t k = 0; k < t.face.size(); ++k) {
            if (int(t.face[k]) != face)
                continue;
            const manifold::vec3 &a = t.pos[t.tri[k * 3]], &b = t.pos[t.tri[k * 3 + 1]], &c = t.pos[t.tri[k * 3 + 2]];
            const manifold::vec3 cross = manifold::la::cross(b - a, c - a);
            for (int i = 0; i < 3; ++i)
                n[i] += cross[i];
            corners.insert(corners.end(), {t.tri[k * 3], t.tri[k * 3 + 1], t.tri[k * 3 + 2]});
        }
        const double len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        if (corners.empty() || len <= 0)
            return false;
        for (double &v : n)
            v /= len;
        double away = 0;
        for (const std::uint32_t v : corners)
            away += n[0] * t.pos[v][0] + n[1] * t.pos[v][1] + n[2] * t.pos[v][2];
        away /= double(corners.size());
        const double tol = std::max(1e-9, t.size * 1e-9);
        for (const std::uint32_t v : corners)
            if (std::abs(n[0] * t.pos[v][0] + n[1] * t.pos[v][1] + n[2] * t.pos[v][2] - away) > tol)
                return false;
        for (int i = 0; i < 3; ++i) {
            normal[i] = n[i];
            origin[i] = n[i] * away;
        }
        return true;
    }
    // Project, exactly (owner, 2026-11-26: Lite's Project must give "real curves", as the Heavy engine's does, and match
    // Fusion's every time). A body with its exact solid (exactOf: Import STEP, a Heavy-saved body, Fit Curved Surfaces)
    // is projected on that solid by the Heavy engine's own Project (projectexact.cpp), the face, edge or corner clicked in
    // Lite's mesh found on the solid by where it lies (liteexact.h). OpenCascade only here, at the click (the Manifold
    // preview rule); the solids read are held for the next click within a small budget (exactCopy). A body without one
    // (made by Lite's own tools) answers as before: "no exact edges", and Project works from its triangles.
    bool flatCurves(BodyId body, int face, const Placement &plane, std::vector<FlatCurve> &curves,
                    std::vector<Point2> &corners) const override {
        std::lock_guard<std::mutex> hold(m_copyLock);
        const auto copy = exactCopy(body);
        bool ok = false;
        if (copy) {
            const int own = face < 0 ? -1 : lite::matchFace(mesh(body), face, copy->mesh, lite::matchTolerance(copy->mesh));
            if (face >= 0 && own < 0)
                std::fprintf(stderr, "lite: Project: face %d of body %llu isn't on its exact solid, its triangles used\n", face,
                             (unsigned long long)body);
            else
                ok = m_heavy->flatCurves(copy->id, own, plane, curves, corners);
        }
        trimCopies();
        return ok;
    }
    bool shadow(const std::vector<BodyId> &bodies, int face, const Placement &plane, std::vector<std::vector<FlatPiece>> &loops,
                std::string &why, const std::vector<FlatCurve> &known) const override {
        std::lock_guard<std::mutex> hold(m_copyLock);
        const bool ok = exactShadow(bodies, face, plane, loops, why, known);
        trimCopies();
        return ok;
    }
    bool flatPart(BodyId body, char kind, int index, const Placement &plane, std::vector<FlatPiece> &pieces,
                  std::string &why) const override {
        std::lock_guard<std::mutex> hold(m_copyLock);
        const bool ok = exactPart(body, kind, index, plane, pieces, why);
        trimCopies();
        return ok;
    }
    // How far along `way` (a unit vector) from `start` a face, edge or corner lies, on the true surfaces as the Heavy
    // engine measures on its exact shape (parity, 2026-12-10: Lite said no and Extrude "To" went by the drawn triangles,
    // up to 0.01 mm off a curve). The same rule as Heavy: a face, where the line along the way first meets it, nearest
    // either side; an edge, its point farthest along the way either side; a corner, its point. False (the drawing
    // then) only where nothing true is known: a face with no mark, an edge with no two marked surfaces.
    bool reach(BodyId body, char kind, int index, const double start[3], const double way[3], double &mm) const override {
        using manifold::vec3;
        namespace la = manifold::la;
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || index < 0)
            return false;
        const vec3 from(start[0], start[1], start[2]), dir = la::normalize(vec3(way[0], way[1], way[2]));
        const auto along = [&](vec3 p) { return la::dot(p - from, dir); };
        if (kind == 'p') {
            if (std::size_t(index) >= topo->points.size())
                return false;
            mm = along(topo->at(topo->points[std::size_t(index)]));
            return true;
        }
        const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
        if (kind == 'e') {
            if (std::size_t(index) >= topo->edges.size())
                return false;
            // Its true points 0.01 mm apart at most (as edgeAt), the farthest each way, then the top of the parabola
            // through it and its neighbours (a circle's top lies between two points; this puts it within 1e-9 mm).
            const std::vector<vec3> pts = edgeOnSurfaces(*topo, marks, std::size_t(index), 1e-7 * std::max(1.0, topo->size),
                                                         std::min(0.01, std::max(1e-4, topo->size * 1e-4)));
            if (pts.size() < 2) {
                std::fprintf(stderr, "lite: reach: edge %d of body %llu has no true curve (its two surfaces aren't both known): "
                             "measured on the drawing\n", index, (unsigned long long)body);
                return false;
            }
            double best = 0;
            bool any = false;
            for (const int side : {1, -1}) {
                std::size_t k = 0;
                for (std::size_t i = 1; i < pts.size(); ++i)
                    if (side * along(pts[i]) > side * along(pts[k]))
                        k = i;
                double a = along(pts[k]);
                if (k > 0 && k + 1 < pts.size()) {
                    const double y0 = along(pts[k - 1]), y2 = along(pts[k + 1]), den = y0 - 2 * a + y2;
                    if (std::abs(den) > 1e-300)
                        a -= (y2 - y0) * (y2 - y0) / (8 * den);
                }
                if (!any || std::abs(a) > std::abs(best))
                    best = a, any = true;
            }
            mm = best;
            return true;
        }
        if (kind != 'f' || std::uint32_t(index) >= topo->faceCount || marks.size() != topo->face.size())
            return false;
        // Every place the line crosses one of the face's triangles, each then taken onto the true surface along the line
        // (Newton: the surface's nearest point and normal there, the line moved to meet that plane), nearest either side.
        double best = 0;
        bool any = false, unknown = false;
        for (std::size_t k = 0; k < topo->face.size(); ++k) {
            if (int(topo->face[k]) != index)
                continue;
            const vec3 &a = topo->pos[topo->tri[3 * k]], &b = topo->pos[topo->tri[3 * k + 1]], &c = topo->pos[topo->tri[3 * k + 2]];
            const vec3 e1 = b - a, e2 = c - a, h = la::cross(dir, e2);
            const double det = la::dot(e1, h);
            if (std::abs(det) < 1e-300)
                continue;
            const vec3 sv = from - a;
            const double u = la::dot(sv, h) / det;
            const vec3 q = la::cross(sv, e1);
            const double v = la::dot(dir, q) / det;
            const double slack = 1e-6;   // a line through a shared side or corner still counts
            if (u < -slack || v < -slack || u + v > 1 + slack)
                continue;
            double t = la::dot(e2, q) / det;
            const lite::curves::Surface &m = marks[k];
            if (m.kind == lite::curves::Surface::Unknown) {
                unknown = true;
                continue;
            }
            bool settled = false;
            for (int it = 0; it < 40; ++it) {
                const vec3 p = from + dir * t, foot = ontoSurface(m, p);
                vec3 n;
                m.off(foot, &n);
                const double dn = la::dot(dir, n);
                if (la::length(n) == 0 || std::abs(dn) < 1e-9)
                    break;
                const double step = la::dot(foot - p, n) / dn;
                t += step;
                if (std::abs(step) < 1e-12 * std::max(1.0, topo->size)) {
                    settled = true;
                    break;
                }
            }
            if (!settled || !(m.off(from + dir * t) <= 1e-7 * std::max(1.0, topo->size)))
                continue;
            if (!any || std::abs(t) < std::abs(best))
                best = t, any = true;
        }
        if (!any) {
            std::fprintf(stderr, "lite: reach: face %d of body %llu: %s: measured on the drawing\n", index, (unsigned long long)body,
                         unknown ? "its surface isn't known" : "the line doesn't meet it");
            return false;
        }
        mm = best;
        return true;
    }
    bool exactShape(BodyId body, ExactShape &out) const override;
    // Points on a face's one true surface with their normals (recognizeSurface, 2026-12-03): points spread over its
    // triangles moved onto the surface its marks name. Empty when the face has no one mark (exactShape: Other).
    std::vector<std::array<double, 6>> exactFacePoints(BodyId body, std::size_t face, bool coarse) const override {
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || face >= topo->faceCount)
            return {};
        const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
        if (marks.size() != topo->face.size())
            return {};
        const double tol = 1e-9 * std::max(1.0, topo->size);
        const lite::curves::Surface *one = nullptr;
        std::vector<std::size_t> tris;
        for (std::size_t k = 0; k < marks.size(); ++k) {
            if (topo->face[k] != face)
                continue;
            if (marks[k].kind == lite::curves::Surface::Unknown || (one && !one->same(marks[k], tol)))
                return {};
            one = one ? one : &marks[k];
            tris.push_back(k);
        }
        if (!one)
            return {};
        std::vector<std::array<double, 6>> out;
        const auto add = [&](manifold::vec3 p) {
            p = ontoSurface(*one, p);
            manifold::vec3 n;
            if (!(one->off(p, &n) <= 1e-7 * std::max(1.0, topo->size)) || manifold::la::length(n) == 0)
                return;
            n = manifold::la::normalize(n);
            out.push_back({p.x, p.y, p.z, n.x, n.y, n.z});
        };
        // A grid in each triangle, about 6000 points over the face (a big triangle's corners alone are too far apart to
        // check a face against to 0.001 mm); repeats along shared sides are dropped by the recogniser. None within
        // 0.01 mm of a side on the face's border (twice the drawing's sag): that side is a straight chord of a curved
        // edge, up to the sag past it, and moving onto the surface keeps a point there (past a fillet's tangent line
        // by 0.005 mm; in a small corner triangle the grid's next row in is still past). Nor its corners: a Fillet's
        // in-between points sit off the round to hold the volume, and moving one onto it along the normal slides it
        // past the face beside (0.0011 mm at a spline fillet's end). The edges are checked on their own.
        std::map<std::pair<std::uint32_t, std::uint32_t>, int> sides;
        const auto side = [&](std::size_t k, int c) {
            const std::uint32_t a = topo->tri[3 * k + std::size_t(c)], b = topo->tri[3 * k + std::size_t((c + 1) % 3)];
            return std::make_pair(std::min(a, b), std::max(a, b));
        };
        for (const std::size_t k : tris)
            for (int c = 0; c < 3; ++c)
                ++sides[side(k, c)];
        const int split = std::clamp(int(std::ceil(std::sqrt((coarse ? 300.0 : 6000.0) / double(tris.size())))), 1, 16);
        for (const std::size_t k : tris) {
            const manifold::vec3 a = topo->pos[topo->tri[3 * k]], b = topo->pos[topo->tri[3 * k + 1]],
                                 c = topo->pos[topo->tri[3 * k + 2]];
            // Sides ab (j = 0), bc (i + j = split), ca (i = 0): on the border when no other triangle of the face has it.
            const bool ab = sides[side(k, 0)] == 1, bc = sides[side(k, 1)] == 1, ca = sides[side(k, 2)] == 1;
            const auto offSide = [](manifold::vec3 p, manifold::vec3 s0, manifold::vec3 s1) {
                const manifold::vec3 v = s1 - s0;
                const double t = std::clamp(manifold::la::dot(p - s0, v) / std::max(1e-30, manifold::la::dot(v, v)), 0.0, 1.0);
                return manifold::la::length(p - (s0 + v * t));
            };
            for (int i = 0; i <= split; ++i)
                for (int j = 0; i + j <= split; ++j) {
                    const manifold::vec3 p = a + (b - a) * (double(i) / split) + (c - a) * (double(j) / split);
                    if ((ab && offSide(p, a, b) < 0.01) || (bc && offSide(p, b, c) < 0.01) || (ca && offSide(p, c, a) < 0.01))
                        continue;
                    add(p);
                }
        }
        return out;
    }

    std::vector<std::array<double, 3>> exactEdgePoints(BodyId body, std::size_t edge) const override {
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || edge >= topo->edges.size())
            return {};
        const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
        std::vector<std::array<double, 3>> out;
        // At most 0.05 mm apart (the drawing's step is the body's size / 500: 0.5 mm on the 22-hole plate, too far apart
        // to tell one curve from another to 0.001 mm between them).
        for (const manifold::vec3 &p : edgeOnSurfaces(*topo, marks, edge, 1e-7 * std::max(1.0, topo->size), std::min(0.05, std::max(1e-3, topo->size * 2e-3))))
            out.push_back({p.x, p.y, p.z});
        if (out.empty()) {   // never silent (2026-12-28): which surfaces the edge runs between, and where
            const auto &chain = topo->edges[edge];
            const std::vector<std::size_t> sides = chain.size() >= 2 ? topo->trianglesOn(chain[0], chain[1]) : std::vector<std::size_t>{};
            const manifold::vec3 a = chain.empty() ? manifold::vec3(0.0, 0.0, 0.0) : topo->pos[chain.front()], b = chain.empty() ? manifold::vec3(0.0, 0.0, 0.0) : topo->pos[chain.back()];
            std::fprintf(stderr, "lite: edge %zu: no points on its true curve: %zu vertices, %zu triangles at its first step (%s, %s), from (%.4f %.4f %.4f) to (%.4f %.4f %.4f)\n",
                         edge, chain.size(), sides.size(), sides.size() == 2 ? marks[sides[0]].name() : "-", sides.size() == 2 ? marks[sides[1]].name() : "-",
                         a.x, a.y, a.z, b.x, b.y, b.z);
        }
        return out;
    }
    // Construction planes on Lite (2026-12-04, owner: both engines alike in every tool): a face's true surface (its
    // mark) nearest `near`, from the nearest of the face's triangles; the normal out of the body (the triangle's side).
    // The plane tool's own rule (Document::cpSurface) then sets u and v the same for both engines.
    bool surfaceAt(BodyId body, int face, const double near[3], SurfaceAt &out) const override {
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || face < 0)
            return false;
        const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
        const manifold::vec3 q(near[0], near[1], near[2]);
        double best = INFINITY;
        std::size_t at = SIZE_MAX;
        manifold::vec3 foot{};
        for (std::size_t k = 0; k < topo->face.size(); ++k) {
            if (int(topo->face[k]) != face)
                continue;
            const manifold::vec3 f = nearestOnTriangle(q, topo->pos[topo->tri[3 * k]], topo->pos[topo->tri[3 * k + 1]], topo->pos[topo->tri[3 * k + 2]]);
            const double d = manifold::la::length(f - q);
            if (d < best)
                best = d, at = k, foot = f;
        }
        if (at == SIZE_MAX)
            return false;
        const manifold::vec3 &a = topo->pos[topo->tri[3 * at]], &b = topo->pos[topo->tri[3 * at + 1]], &c = topo->pos[topo->tri[3 * at + 2]];
        const manifold::vec3 drawn = manifold::la::normalize(manifold::la::cross(b - a, c - a));
        const lite::curves::Surface &s = marks.size() == topo->face.size() ? marks[at] : lite::curves::Surface{};
        manifold::vec3 p = foot, n = drawn;
        if (s.kind != lite::curves::Surface::Unknown) {
            // From the spot asked for, onto the surface (the nearest point on the whole surface, as Heavy projects).
            p = q;
            for (int it = 0; it < 4; ++it)
                p = ontoSurface(s, p);
            manifold::vec3 g;
            s.off(p, &g);
            if (manifold::la::length(g) > 0)
                n = manifold::la::normalize(g) * (manifold::la::dot(g, drawn) < 0 ? -1.0 : 1.0);
        }
        manifold::vec3 u = manifold::la::cross(n, manifold::vec3(0, 0, 1));
        if (manifold::la::length(u) < 1e-9)
            u = manifold::la::cross(n, manifold::vec3(0, 1, 0));
        u = manifold::la::normalize(u);
        const manifold::vec3 v = manifold::la::cross(n, u);
        for (int k = 0; k < 3; ++k)
            out.point[k] = p[k], out.normal[k] = n[k], out.u[k] = u[k], out.v[k] = v[k];
        out.kind = s.kind == lite::curves::Surface::Plane ? 0 : s.kind == lite::curves::Surface::Cylinder ? 1 : s.kind == lite::curves::Surface::Cone ? 2 : 3;
        if (out.kind == 1 || out.kind == 2) {
            const manifold::vec3 d = manifold::la::normalize(s.d);
            for (int k = 0; k < 3; ++k)
                out.axisPoint[k] = s.c[k], out.axisDir[k] = d[k];
            out.radius = manifold::la::length(manifold::la::cross(p - s.c, d));
        }
        return true;
    }

    // An edge `along` mm from its start, on its true curve (where the true surfaces either side meet: Lite's
    // exactEdgePoints, 0.01 mm apart, each point put back on both): the point, the direction (the two surfaces'
    // normals crossed, so a straight edge runs exactly one way), and its length (the points' path made true:
    // Richardson's step over two spacings). Past an end: on straight. The drawn edge where it has no two surfaces.
    bool edgeAt(BodyId body, int edge, double along, double point[3], double tangent[3], double &length) const override {
        const auto found = m_bodies.find(body);
        const auto topo = found == m_bodies.end() ? nullptr : topoOf(body);
        if (!topo || edge < 0 || std::size_t(edge) >= topo->edges.size())
            return false;
        using manifold::vec3;
        namespace la = manifold::la;
        // The last edge asked for kept (the plane tool asks one edge hundreds of times in a row).
        std::lock_guard<std::mutex> hold(m_edgeAtMutex);
        EdgeAtCache &e = m_edgeAt;
        if (e.body != body || e.edge != edge) {
            e = EdgeAtCache{};
            const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
            const double onTol = 1e-7 * std::max(1.0, topo->size), h = std::min(0.01, std::max(1e-4, topo->size * 1e-4));
            e.pts = edgeOnSurfaces(*topo, marks, std::size_t(edge), onTol, h);
            const std::vector<vec3> coarse = e.pts.empty() ? std::vector<vec3>{} : edgeOnSurfaces(*topo, marks, std::size_t(edge), onTol, 2 * h);
            const auto &chain = topo->edges[std::size_t(edge)];
            if (!e.pts.empty() && chain.size() >= 2) {
                const std::vector<std::size_t> sides = topo->trianglesOn(chain[0], chain[1]);
                if (sides.size() == 2 && marks.size() == topo->face.size())
                    e.s1 = marks[sides[0]], e.s2 = marks[sides[1]], e.both = true;
            }
            if (e.pts.size() < 2) {   // no true edge: the drawn one
                e.pts.clear();
                for (const std::uint64_t v : chain)
                    e.pts.push_back(topo->pos[v]);
                if (!chain.empty())
                    e.pts.front() = topo->at(chain.front()), e.pts.back() = topo->at(chain.back());
            }
            if (e.pts.size() < 2)
                return false;
            e.at = {0};
            for (std::size_t i = 1; i < e.pts.size(); ++i)
                e.at.push_back(e.at.back() + la::length(e.pts[i] - e.pts[i - 1]));
            double rough = 0;
            for (std::size_t i = 1; i < coarse.size(); ++i)
                rough += la::length(coarse[i] - coarse[i - 1]);
            e.length = coarse.size() >= 2 ? e.at.back() + (e.at.back() - rough) / 3 : e.at.back();
            e.size = topo->size;
            e.body = body, e.edge = edge;
        }
        const std::vector<vec3> &pts = e.pts;
        const std::vector<double> &at = e.at;
        const lite::curves::Surface *s1 = e.both ? &e.s1 : nullptr, *s2 = e.both ? &e.s2 : nullptr;
        const double fine = at.back();
        length = e.length;
        if (!(fine > 0))
            return false;
        // Along the points by their own length, scaled to the true one.
        const double inside = std::max(0.0, std::min(length, along)), want = inside * fine / length;
        std::size_t i = 1;
        while (i + 1 < pts.size() && at[i] < want)
            ++i;
        const double span = at[i] - at[i - 1], f = span > 0 ? (want - at[i - 1]) / span : 0;
        vec3 p = pts[i - 1] + (pts[i] - pts[i - 1]) * f;
        vec3 dir = la::normalize(pts[i] - pts[i - 1]);
        if (s1 && s2) {
            // Back onto both surfaces (by turns), and the direction where they cross.
            for (int it = 0; it < 40; ++it) {
                const vec3 was = p;
                p = ontoSurface(*s2, ontoSurface(*s1, p));
                if (la::length(p - was) < 1e-13 * std::max(1.0, e.size))
                    break;
            }
            vec3 n1, n2;
            s1->off(p, &n1), s2->off(p, &n2);
            const vec3 cr = la::cross(n1, n2);
            if (la::length(cr) > 1e-6 * la::length(n1) * la::length(n2))
                dir = la::normalize(cr) * (la::dot(cr, dir) < 0 ? -1.0 : 1.0);
        }
        if (inside <= 0)
            p = pts.front();
        else if (inside >= length)
            p = pts.back();
        const double past = along - inside;
        for (int k = 0; k < 3; ++k)
            point[k] = p[k] + dir[k] * past, tangent[k] = dir[k];
        return true;
    }

    struct EdgeAtCache {
        BodyId body = 0;
        int edge = -1;
        std::vector<manifold::vec3> pts;
        std::vector<double> at;
        double length = 0, size = 0;
        lite::curves::Surface s1, s2;
        bool both = false;
    };
    mutable std::mutex m_edgeAtMutex;
    mutable EdgeAtCache m_edgeAt;

    void trueEdges(BodyId body, const manifold::Manifold &solid, const lite::Topo &topo, Mesh &out) const;

    BodyId combine(BodyId a, const std::vector<BodyId> &tools, Combine op, double fuzzy) override {
        (void)fuzzy;   // the mesh engine has no fuzzy Booleans
        if (tools.empty())
            return 0;
        manifold::Manifold result = m_bodies.at(a);
        for (const BodyId b : tools) {
            manifold::Manifold second = m_bodies.at(b);
            // True-curve cuts (owner, 2026-12-01): where the two meet, each one's curved faces made true to 0.0001 mm
            // first (curves::trueNear), so the cut follows the true curves, not their facets.
            const manifold::Manifold first = result;
            result = lite::curves::trueNear(result, second, kTrueCurve, "body");
            second = lite::curves::trueNear(second, first, kTrueCurve, "tool");
            switch (op) {
            case Combine::Join: result = result + second; break;
            case Combine::Cut: result = result - second; break;
            case Combine::Intersect: result = result ^ second; break;
            }
        }
        return keep(result);
    }

    BodyId translate(BodyId body, double x, double y, double z) override {
        return keep(m_bodies.at(body).Translate({x, y, z}));
    }

    // Import STEP and Import Mesh (owner, 2026-11-26; liteimport.h): one Lite shape whose faces are the file's.
    BodyId importStep(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) override {
        FacedTriangles triangles;
        std::string exact;
        if (!stepTriangles(path, triangles, why, stage, &exact))
            return 0;
        stage("Building the solid");
        manifold::Manifold body = lite::facedBody(std::move(triangles), why);
        return body.IsEmpty() ? 0 : keepExact(std::move(body), std::make_shared<const std::string>(std::move(exact)));
    }
    // Delete Edge (owner, 2026-12-11): the Heavy engine's own Delete Edge (deleteedge.h) on the body's exact solid, one
    // code for both engines, as Fit; the result a Lite body as Import STEP makes one, its exact solid kept with it. The
    // exact solid: the one the body carries (an import, Fit), else made from Lite's own faces and edges as Lite's STEP
    // export makes it (exactstep.h).
    BodyId deleteEdges(BodyId body, const std::vector<std::array<double, 3>> &at, std::string &why, std::string &log) override {
        if (!m_bodies.count(body)) {
            why = "no such body";
            return 0;
        }
        std::string bytes = exactOf(body);
        if (bytes.empty()) {
            ExactStepBody b;
            if (!exactShape(body, b.shape)) {
                why = "the body's faces and edges couldn't be read";
                return 0;
            }
            for (std::size_t f = 0; f < b.shape.faces.size(); ++f)
                if (b.shape.faces[f].kind > ExactSurface::Torus) {
                    why = "face " + std::to_string(f) + " isn't a plane, cylinder, cone, sphere or torus, so Lite can't hand this body to the exact "
                          "code yet";
                    return 0;
                }
            b.edgePoints.resize(b.shape.edges.size());
            for (std::size_t e = 0; e < b.shape.edges.size(); ++e)
                if (b.shape.edges[e].kind != ExactCurve::Line)
                    b.edgePoints[e] = exactEdgePoints(body, e);
            b.volume = volume(body);
            std::string made;
            if (!exactSolidBytes(b, bytes, why, made))
                return 0;
            log += made;
        }
        FacedTriangles triangles;
        std::string exact;
        if (!deleteEdgesTriangles(bytes, at, triangles, exact, why, log, [](const char *) {}))
            return 0;
        manifold::Manifold joined = lite::facedBody(std::move(triangles), why);
        return joined.IsEmpty() ? 0 : keepExact(std::move(joined), std::make_shared<const std::string>(std::move(exact)));
    }

    const manifold::Manifold &solidOf(BodyId body) const { return m_bodies.at(body); }
    std::string exactOf(BodyId body) const override {
        const auto found = m_exact.find(body);
        return found == m_exact.end() ? std::string() : *found->second;
    }

    BodyId importMesh(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) override {
        stage("Reading the file");
        FacedTriangles triangles, file;
        if (!lite::readMeshFile(path, triangles, why, &file))
            return 0;
        // The file's own triangles, in its order, kept with the body as the Heavy engine keeps them (m_imported):
        // Fit Curved Surfaces works from them, as Manifold's body holds them in an order of its own and Fit's result
        // depends on the order (2026-11-26: roundedBox2-high_res, 3 cylinders from the file's order, none from
        // Manifold's, 1 shuffled).
        auto source = std::make_shared<const LiteSource>(LiteSource{std::move(file.points), std::move(file.corners)});
        stage("Building the solid");
        manifold::Manifold body = lite::facedBody(std::move(triangles), why);
        if (body.IsEmpty())
            return 0;
        const BodyId id = keep(std::move(body));
        m_imported.emplace(id, std::move(source));
        return id;
    }

    // Fit Curved Surfaces (owner, 2026-11-26): the body's own triangles fitted by the Heavy engine's Fit (fitTriangles,
    // steptriangles.h; OpenCascade only here, at Done, and let go before it returns), then the fitted solid is a Lite
    // body as Import STEP makes one: its triangles cut at the Heavy engine's drawing steps, each knowing its face (a
    // cylinder is one face again, not its facets), and the exact solid kept with it (exactOf), so Save, Export STEP
    // and the Heavy engine take the true surfaces. Lite's triangles are the file's own as they came in (Import Mesh
    // keeps them), so it fits from what the Heavy engine fits from.
    // Probes only (OMAMAKE_THREAD_DUMP, a folder): Fit's Lite body as a binary STL, fit-<n>.stl, to set against the mesh.
    static void dumpFit(const manifold::Manifold &m) {
        const char *dir = std::getenv("OMAMAKE_THREAD_DUMP");
        if (!dir)
            return;
        static int n = 0;
        const manifold::MeshGL64 g = m.GetMeshGL64();
        const std::string path = std::string(dir) + "/fit-" + std::to_string(++n) + ".stl";
        std::FILE *f = std::fopen(path.c_str(), "wb");
        if (!f)
            return;
        char head[80] = {};
        std::fwrite(head, 1, 80, f);
        const std::uint32_t count = std::uint32_t(g.NumTri());
        std::fwrite(&count, 4, 1, f);
        for (std::size_t t = 0; t < count; ++t) {
            float rec[12] = {};
            for (int c = 0; c < 3; ++c)
                for (int k = 0; k < 3; ++k)
                    rec[3 + 3 * c + k] = float(g.vertProperties[std::size_t(g.triVerts[3 * t + std::size_t(c)]) * g.numProp + std::size_t(k)]);
            const std::uint16_t attr = 0;
            std::fwrite(rec, 4, 12, f);
            std::fwrite(&attr, 2, 1, f);
        }
        std::fclose(f);
        std::fprintf(stderr, "lite: Fit's body written to %s (probe)\n", path.c_str());
    }

    // Fit's last check (engine.h fitVolumeHolds), as the Heavy engine makes it: logged either way.
    static bool volumeHolds(const std::vector<double> &points, const std::vector<std::uint64_t> &corners, const manifold::Manifold &made,
                            std::string &why) {
        const double held = meshVolume(points.data(), corners.data(), corners.size() / 3), got = made.Volume();
        std::fprintf(stderr, "lite: Fit's volume check: mesh %.4f mm3, fitted %.4f mm3\n", held, got);
        if (fitVolumeHolds(held, got, why))
            return true;
        std::fprintf(stderr, "lite: Fit refused: %s\n", why.c_str());
        return false;
    }

    BodyId fitSurfaces(BodyId body, double share, MeshStyle style, FitResult &result, std::string &why,
                       const std::function<void(const char *)> &stage) override {
        stage("Reading the facets");
        std::vector<double> points;
        std::vector<std::uint64_t> corners;
        if (const auto source = m_imported.find(body); source != m_imported.end()) {
            points = source->second->points;     // the file's own, as the Heavy engine fits from them
            corners = source->second->corners;
        } else {
            const manifold::MeshGL64 m = m_bodies.at(body).GetMeshGL64();
            points.resize(std::size_t(m.NumVert()) * 3);
            for (std::size_t v = 0; v < std::size_t(m.NumVert()); ++v)
                for (std::size_t c = 0; c < 3; ++c)
                    points[v * 3 + c] = m.vertProperties[v * m.numProp + c];
            corners.assign(m.triVerts.begin(), m.triVerts.end());
        }
        FacedTriangles fitted;
        std::string exact;
        // Its threads built by Lite itself (owner, 2026-12-07): the Heavy engine fits the plain wall and works each
        // thread out (FitThreadBuild); Lite's Thread tool cuts it (about 0.1 s against OpenCascade's 3-16 s on the N200
        // stand-in) and it is joined on or cut out here, in the Heavy engine's order. If one can't be made, the Heavy
        // engine's own cut is taken for the whole body (fitted again; said in the log).
        std::vector<FitThreadBuild> builds;
        const FitResult before = result;
        if (!fitTriangles(points, corners, share, style, fitted, result, why, stage, &exact, &builds))
            return 0;
        stage("Building the solid");
        manifold::Manifold made = lite::facedBody(std::move(fitted), why);
        if (made.IsEmpty()) {
            std::fprintf(stderr, "lite: Fit Curved Surfaces: the fitted solid's triangles made no Lite body: %s\n", why.c_str());
            return 0;
        }
        if (!builds.empty()) {
            stage("Cutting the threads");
            const auto t0 = std::chrono::steady_clock::now();
            std::string failed;
            for (std::size_t i = 0; i < builds.size() && failed.empty(); ++i) {
                std::string whyPiece;
                const manifold::Manifold piece = lite::fitThreadPiece(builds[i], whyPiece);
                if (piece.IsEmpty()) {
                    failed = "thread " + std::to_string(i + 1) + " of " + std::to_string(builds.size()) + ": " + whyPiece;
                    break;
                }
                made = builds[i].join ? made + piece : made - piece;
                if (made.Status() != manifold::Manifold::Error::NoError || made.IsEmpty())
                    failed = "thread " + std::to_string(i + 1) + " couldn't be " + (builds[i].join ? "joined on" : "cut out") +
                             " (status " + std::to_string(int(made.Status())) + ")";
                else
                    std::fprintf(stderr, "lite: Fit's thread %zu of %zu %s at %.2f s\n", i + 1, builds.size(), builds[i].join ? "joined on" : "cut out",
                                 std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            }
            if (failed.empty()) {
                (void)made.NumTri();
                std::fprintf(stderr, "lite: Fit's %zu thread(s) built by Lite in %.2f s, %zu triangles\n", builds.size(),
                             std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), made.NumTri());
                if (!volumeHolds(points, corners, made, why))
                    return 0;
                dumpFit(made);
                return keep(std::move(made));   // no exact solid: the Heavy engine's is the plain wall alone
            }
            // Never silent: why, then the Heavy engine's own cut.
            std::fprintf(stderr, "lite: Fit's threads couldn't be built by Lite (%s); the Heavy engine cuts them instead\n", failed.c_str());
            made = manifold::Manifold();
            fitted = {};
            exact.clear();
            result = before;
            stage("Cutting the threads (Heavy)");
            if (!fitTriangles(points, corners, share, style, fitted, result, why, stage, &exact))
                return 0;
            made = lite::facedBody(std::move(fitted), why);
            if (made.IsEmpty()) {
                std::fprintf(stderr, "lite: Fit Curved Surfaces: the fitted solid's triangles made no Lite body: %s\n", why.c_str());
                return 0;
            }
        }
        // Threads left plain for OmaMake's Thread tool cut (FitResult::threadsLater): it checks once they're on.
        if (!result.threadsLater && !volumeHolds(points, corners, made, why))
            return 0;
        points = {};
        corners = {};
        dumpFit(made);
        return keepExact(std::move(made), std::make_shared<const std::string>(std::move(exact)));
    }

    bool exportStep(BodyId, const std::string &, std::string &why) const override {
        why = "STEP files need the Heavy engine.";
        return false;
    }

    // A body as bytes (owner's order, 2026-11-25: Save first in the Lite port): its triangles exactly as Manifold
    // holds them (doubles), so a body handed to the preview's or Done's own engine, an undo step or the recovery
    // file comes back the same, not re-meshed. "OMLITE2", the point, triangle and shape counts, the points, the
    // corners, each triangle's shape (2026-11-26: which shape each triangle came from decides the faces, see
    // litetopo.h; a round added by Fillet stays a face of its own after Save and Open). "OMLITE1" (no shapes) is
    // still read. A body with an exact solid (exactOf) carries it after them (appendExact, engine.h); loadBody
    // also reads the Heavy engine's own saved solids (exactTriangles).
    std::string saveBody(BodyId body) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return {};
        std::string bytes = bytesOf(it->second);
        if (const auto exact = m_exact.find(body); exact != m_exact.end())
            appendExact(bytes, *exact->second);
        if (const auto source = m_imported.find(body); source != m_imported.end())
            LiteSources::tie(bytes, source->second);
        return bytes;
    }
    // The memory stop (memoryspill.cpp, as the Heavy engine's): a body kept for later written to disk as Save writes
    // it, then let go (parkOnDisk) and read back the first time anything asks for it (BodyStore). An imported mesh's
    // body stays in memory (its source triangles are tied to it), as in the Heavy engine.
    std::size_t writeBody(BodyId body, const std::string &path) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end() || m_imported.count(body))
            return 0;
        const std::string bytes = saveBody(body);
        if (bytes.empty())
            return 0;
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        out.write(bytes.data(), std::streamsize(bytes.size()));
        out.close();
        return out ? bytes.size() : 0;
    }
    bool parkOnDisk(BodyId body, const std::string &path) override {
        if (m_imported.count(body) || !m_bodies.park(body, path))
            return false;
        {
            std::lock_guard<std::mutex> hold(m_copyLock);
            if (m_exact.erase(body))
                trimCopies();
        }
        {
            std::lock_guard<std::mutex> hold(m_topoLock);
            m_topo.erase(std::remove_if(m_topo.begin(), m_topo.end(), [body](const auto &t) { return t.first == body; }), m_topo.end());
        }
        {
            std::lock_guard<std::mutex> hold(m_volumeLock);
            m_volumes.erase(body);
        }
        {
            std::lock_guard<std::mutex> hold(m_siteLock);
            if (m_siteBody == body)
                m_sites.clear(), m_siteBody = 0;
        }
        if (m_lastThreadKey.rfind(std::to_string(body) + "|", 0) == 0)
            m_lastThreadKey.clear(), m_lastThread = manifold::Manifold();
        giveMemoryBack("a body parked on disk");
        return true;
    }
    std::size_t bodiesHeld() const override { return m_bodies.live(); }
    std::string memoryDetail() const override {
        std::string out;
        char line[512];
        for (const auto &[id, m] : m_bodies.all()) {
            std::size_t b = 0;
            const std::string parts = m.MemoryParts(b);
            std::snprintf(line, sizeof line, "body %llu: %zu tris, %.1f MB (%s); ", (unsigned long long)id, m.NumTri(), b / 1048576.0, parts.c_str());
            out += line;
        }
        std::size_t topo = 0, topoTris = 0;
        {
            std::lock_guard<std::mutex> hold(m_topoLock);
            for (const auto &[id, t] : m_topo) {
                topoTris += t->face.size();
                topo += t->pos.capacity() * sizeof(manifold::vec3) + t->tri.capacity() * 4 + t->normal.capacity() * sizeof(manifold::vec3) +
                        t->source.capacity() * 4 + t->face.capacity() * 4 + t->points.capacity() * 8 + t->vertexTriStart.capacity() * 4 +
                        t->vertexTris.capacity() * 4 + t->corner.size() * 48 + t->markFrom.size() * 24;
                for (const auto &e : t->edges)
                    topo += e.capacity() * 8 + 24;
            }
            out += "faces cache " + std::to_string(m_topo.size()) + " bodies " + std::to_string(topoTris) + " tris " +
                   std::to_string(topo / 1048576) + " MB; ";
        }
        std::size_t inserts = 0;
        for (const auto &[k, mesh] : m_threadInserts)
            if (mesh)
                inserts += (mesh->positions.capacity() + mesh->normals.capacity()) * 4 + mesh->indices.capacity() * 4;
        out += "thread inserts " + std::to_string(m_threadInserts.size()) + " " + std::to_string(inserts / 1048576) + " MB; ";
        out += "last thread " + std::to_string(m_lastThread.NumTri()) + " tris; ";
        std::size_t exact = 0;
        for (const auto &[id, e] : m_exact)
            exact += e ? e->size() : 0;
        out += "exact " + std::to_string(exact / 1048576) + " MB; volumes " + std::to_string(m_volumes.size());
        return out;
    }
    std::size_t bodiesOnDisk() const override { return m_bodies.onDisk(); }
    bool bodyOnDisk(BodyId body) const override { return m_bodies.onDisk(body); }

    // The recovery's writer makes the bytes on its own thread (fast-save, 2026-11-26; before, Lite had none, so its
    // recovery files held no bodies): its own copy of the solid (shared, never changed), worked out here first.
    std::function<std::string()> saveBodyLater(BodyId body) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return {};
        manifold::Manifold solid = it->second;
        (void)solid.NumTri();   // its triangles made now, on this thread: the writer only reads them
        const auto found = m_exact.find(body);
        std::shared_ptr<const std::string> exact = found == m_exact.end() ? nullptr : found->second;
        const auto imported = m_imported.find(body);
        std::shared_ptr<const LiteSource> source = imported == m_imported.end() ? nullptr : imported->second;
        return [solid = std::move(solid), exact = std::move(exact), source = std::move(source)] {
            std::string bytes = bytesOf(solid);
            if (exact)
                appendExact(bytes, *exact);
            if (source)
                LiteSources::tie(bytes, source);
            return bytes;
        };
    }
    static bool isLiteBytes(const std::string &bytes) {
        for (const char *magic : {kLiteMagic4, kLiteMagic, kLiteMagic2, kLiteMagic1})
            if (bytes.size() >= 8 && bytes.compare(0, 8, magic, 8) == 0)
                return true;
        return false;
    }
    static std::string bytesOf(const manifold::Manifold &solid) {
        const manifold::MeshGL64 m = solid.GetMeshGL64();
        const std::uint64_t points = m.NumVert(), triangles = m.NumTri();
        // Each triangle's shape, numbered 0, 1, 2... in the order the runs come.
        std::vector<std::uint32_t> group(triangles, 0);
        std::map<std::uint32_t, std::uint32_t> number;
        for (std::size_t r = 0; r < m.runOriginalID.size(); ++r) {
            const std::uint32_t g = number.emplace(m.runOriginalID[r], std::uint32_t(number.size())).first->second;
            const std::uint64_t from = m.runIndex[r] / 3, to = r + 1 < m.runIndex.size() ? m.runIndex[r + 1] / 3 : triangles;
            for (std::uint64_t k = from; k < to && k < triangles; ++k)
                group[k] = g;
        }
        const std::uint64_t groups = std::max<std::uint64_t>(1, number.size());
        std::string out(kLiteMagic, sizeof kLiteMagic);
        out.append(reinterpret_cast<const char *>(&points), sizeof points);
        out.append(reinterpret_cast<const char *>(&triangles), sizeof triangles);
        out.append(reinterpret_cast<const char *>(&groups), sizeof groups);
        for (std::uint64_t v = 0; v < points; ++v)
            for (int c = 0; c < 3; ++c) {
                const double x = m.vertProperties[v * m.numProp + std::uint64_t(c)];
                out.append(reinterpret_cast<const char *>(&x), sizeof x);
            }
        out.append(reinterpret_cast<const char *>(m.triVerts.data()), m.triVerts.size() * sizeof(std::uint64_t));
        out.append(reinterpret_cast<const char *>(group.data()), group.size() * sizeof(std::uint32_t));
        // OMLITE3: each shape's "faceted" mark (an imported file's, litetopo.h), and if any is, each triangle's face.
        std::string faceted(groups, '\0');
        for (const auto &[id, g] : number)
            faceted[g] = lite::isFaceted(id) ? 1 : 0;
        out += faceted;
        if (faceted.find('\1') != std::string::npos)
            for (std::uint64_t k = 0; k < triangles; ++k) {
                const std::uint32_t f = k < m.faceID.size() ? std::uint32_t(m.faceID[k]) : 0;
                out.append(reinterpret_cast<const char *>(&f), sizeof f);
            }
        // TrueCurve (2026-11-27): each triangle's curve mark after them (litecurves.h), when it has any.
        out += lite::curves::writeMarks(solid);
        return toCompactCorners(std::move(out));
    }
    std::shared_ptr<const void> shareBody(BodyId body) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return nullptr;
        const auto exact = m_exact.find(body);
        const auto source = m_imported.find(body);
        return std::make_shared<const Shared>(Shared{it->second, exact == m_exact.end() ? nullptr : exact->second,
                                                     source == m_imported.end() ? nullptr : source->second});
    }
    BodyId takeShared(const std::shared_ptr<const void> &body) override {
        if (!body)
            return 0;
        const Shared &shared = *static_cast<const Shared *>(body.get());
        const BodyId id = keepExact(shared.solid, shared.exact);
        if (shared.source)
            m_imported.emplace(id, shared.source);
        return id;
    }
    // With the source triangles tied to these bytes (an imported mesh's, see LiteSources), as the Heavy engine's.
    BodyId loadBody(const std::string &given) override {
        const BodyId id = loadOwn(given);
        if (id)
            if (auto source = LiteSources::of(given))
                m_imported.emplace(id, std::move(source));
        return id;
    }
    BodyId loadOwn(const std::string &given) {
        // Lite's own bytes, with the exact solid they carry (if any) kept with the body again.
        if (const std::string_view exact = exactInside(given); !exact.empty()) {
            const BodyId id = loadOwn(std::string(withoutExact(given)));
            if (id)
                m_exact.emplace(id, std::make_shared<const std::string>(exact));
            return id;
        }
        std::string unpacked;   // OMLITE4 read as the OMLITE3 it stands for
        if (startsWith(given, kLiteMagic4))
            unpacked = fromCompactCorners(given);
        const std::string &bytes = unpacked.empty() ? given : unpacked;
        if (!isLiteBytes(bytes)) {
            // A solid the Heavy engine saved (owner, 2026-11-26: Manifold "more directly understand[s] true solids
            // when opening but display[s] in the more effience triangles"): read exactly, cut into triangles with
            // its faces as Import STEP's (exactTriangles), and kept with the body, so Save writes it back unchanged.
            FacedTriangles triangles;
            std::string why;
            if (!exactTriangles(bytes, triangles, why, [](const char *) {})) {
                std::fprintf(stderr, "lite: a saved body is neither Lite's nor an exact solid: %s\n", why.c_str());
                return 0;
            }
            manifold::Manifold body = lite::facedBody(std::move(triangles), why);
            if (body.IsEmpty()) {
                std::fprintf(stderr, "lite: an exact solid's triangles don't close into a solid: %s\n", why.c_str());
                return 0;
            }
            return keepExact(std::move(body), std::make_shared<const std::string>(bytes));
        }
        const bool three = bytes.size() >= sizeof kLiteMagic && bytes.compare(0, sizeof kLiteMagic, kLiteMagic, sizeof kLiteMagic) == 0;
        const bool two = three || (bytes.size() >= sizeof kLiteMagic2 && bytes.compare(0, sizeof kLiteMagic2, kLiteMagic2, sizeof kLiteMagic2) == 0);
        const bool one = bytes.size() >= sizeof kLiteMagic1 && bytes.compare(0, sizeof kLiteMagic1, kLiteMagic1, sizeof kLiteMagic1) == 0;
        const std::size_t head = sizeof kLiteMagic + (two ? 3 : 2) * sizeof(std::uint64_t);
        if ((!two && !one) || bytes.size() < head)
            return 0;
        std::uint64_t points = 0, triangles = 0, groups = 1;
        std::memcpy(&points, bytes.data() + sizeof kLiteMagic, sizeof points);
        std::memcpy(&triangles, bytes.data() + sizeof kLiteMagic + sizeof points, sizeof triangles);
        if (two)
            std::memcpy(&groups, bytes.data() + sizeof kLiteMagic + 2 * sizeof points, sizeof groups);
        const std::size_t body = head + points * 3 * sizeof(double) + triangles * 3 * sizeof(std::uint64_t);
        if (points > (1ull << 32) || triangles > (1ull << 32) || groups == 0 || groups > triangles + 1)
            return 0;
        const std::size_t afterGroups = body + (two ? triangles * sizeof(std::uint32_t) : 0);
        std::string faceted;    // OMLITE3: each shape's mark, then (if any) each triangle's face
        std::vector<std::uint32_t> faceOf;
        std::vector<lite::curves::Surface> marks;   // each triangle's curve mark (saved since 2026-11-27)
        std::vector<std::uint32_t> markRow;
        if (three) {
            if (bytes.size() < afterGroups + groups)
                return 0;
            faceted = bytes.substr(afterGroups, groups);
            const bool any = faceted.find('\1') != std::string::npos;
            const std::size_t end = afterGroups + groups + (any ? triangles * sizeof(std::uint32_t) : 0);
            std::size_t used = 0;
            if (bytes.size() > end && !lite::curves::readMarks(std::string_view(bytes).substr(end), triangles, marks, markRow, used))
                return 0;
            if (bytes.size() != end + used)
                return 0;
            if (any) {
                faceOf.resize(triangles);
                std::memcpy(faceOf.data(), bytes.data() + afterGroups + groups, triangles * sizeof(std::uint32_t));
            }
        } else if (bytes.size() != afterGroups)
            return 0;
        manifold::MeshGL64 m;
        m.numProp = 3;
        m.vertProperties.resize(points * 3);
        m.triVerts.resize(triangles * 3);
        std::memcpy(m.vertProperties.data(), bytes.data() + head, points * 3 * sizeof(double));
        std::memcpy(m.triVerts.data(), bytes.data() + head + points * 3 * sizeof(double), triangles * 3 * sizeof(std::uint64_t));
        for (const std::uint64_t v : m.triVerts)
            if (v >= points)
                return 0;
        if (two && (groups > 1 || !faceOf.empty() || !marks.empty())) {
            // Triangles sorted by shape, each shape a run with an ID of its own (Manifold's runs).
            std::vector<std::uint32_t> group(triangles);
            std::memcpy(group.data(), bytes.data() + body, triangles * sizeof(std::uint32_t));
            for (const std::uint32_t g : group)
                if (g >= groups)
                    return 0;
            std::vector<std::uint64_t> order(triangles);
            std::iota(order.begin(), order.end(), 0);
            std::stable_sort(order.begin(), order.end(), [&](std::uint64_t a, std::uint64_t b) { return group[a] < group[b]; });
            std::vector<std::uint64_t> sorted(triangles * 3);
            for (std::uint64_t i = 0; i < triangles; ++i)
                for (int c = 0; c < 3; ++c)
                    sorted[i * 3 + std::uint64_t(c)] = m.triVerts[order[i] * 3 + std::uint64_t(c)];
            m.triVerts = std::move(sorted);
            if (!faceOf.empty()) {
                m.faceID.resize(triangles);
                for (std::uint64_t i = 0; i < triangles; ++i)
                    m.faceID[i] = faceOf[order[i]];
            }
            const std::uint32_t base = manifold::Manifold::ReserveIDs(std::uint32_t(groups));
            if (!marks.empty()) {
                // Each shape with marks gets its table again (rows as saved: placed), its triangles their rows; a
                // triangle with none keeps the face it had (or none: -1, the engine's own then).
                if (m.faceID.empty())
                    m.faceID.assign(triangles, ~std::uint64_t(0));
                std::vector<std::vector<lite::curves::Surface>> rows(groups);
                std::vector<std::unordered_map<std::uint32_t, std::uint32_t>> rowIn(groups);   // saved row -> its own
                for (std::uint64_t i = 0; i < triangles; ++i) {
                    const std::uint32_t saved = markRow[order[i]], g = group[order[i]];
                    if (saved == UINT32_MAX || (g < faceted.size() && faceted[g] == 1))
                        continue;
                    const auto [it, added] = rowIn[g].emplace(saved, std::uint32_t(rows[g].size()));
                    if (added)
                        rows[g].push_back(marks[order[i]]);
                    m.faceID[i] = it->second;
                }
                // An imported shape (faceted: its face IDs are the file's face numbers, kept as they are): its table again
                // by face number, as the import made it (liteimport.cpp; 2026-12-01).
                if (!faceOf.empty())
                    for (std::uint64_t i = 0; i < triangles; ++i) {
                        const std::uint32_t g = group[order[i]];
                        if (markRow[order[i]] == UINT32_MAX || g >= faceted.size() || faceted[g] != 1)
                            continue;
                        const std::uint32_t f = faceOf[order[i]];
                        if (f > triangles)
                            continue;
                        if (rows[g].size() <= f)
                            rows[g].resize(f + 1);   // Unknown until a triangle of that face says
                        rows[g][f] = marks[order[i]];
                    }
                std::string bare;   // never silent (hammer test 2026-12-07): shapes read back with no marks at all
                for (std::uint64_t g = 0; g < groups; ++g)
                    if (!rows[g].empty())
                        lite::curves::keepTable(base + std::uint32_t(g), std::move(rows[g]));
                    else if (g >= faceted.size() || faceted[g] != 1)
                        bare += " " + std::to_string(base + std::uint32_t(g));
                if (!bare.empty())
                    std::fprintf(stderr, "lite: body read from bytes: shapes %u-%u, these with no curve marks:%s\n", base,
                                 base + std::uint32_t(groups) - 1, bare.c_str());
            } else
                std::fprintf(stderr, "lite: body read from bytes: shapes %u-%u, no curve marks saved with it\n", base, base + std::uint32_t(groups) - 1);
            for (std::uint64_t g = 0; g < faceted.size(); ++g)
                if (faceted[g] == 1)
                    lite::markFaceted(base + std::uint32_t(g));
            for (std::uint64_t i = 0; i < triangles; ++i)
                if (i == 0 || group[order[i]] != group[order[i - 1]]) {
                    m.runIndex.push_back(i * 3);
                    m.runOriginalID.push_back(base + group[order[i]]);
                }
            m.runIndex.push_back(triangles * 3);
        }
        manifold::Manifold made(m);
        if (made.Status() != manifold::Manifold::Error::NoError)
            return 0;
        return keep(std::move(made));
    }

    // A design file's mesh sources (engine.h), in the Heavy engine's own format (meshSourceBytes), so either engine
    // reads the other's.
    std::string sourceOf(const std::string &bodyBytes) const override {
        const auto source = LiteSources::of(bodyBytes);
        return source ? LiteSources::name(*source) : std::string();
    }
    std::string sourceBytes(const std::string &source) const override {
        const auto found = LiteSources::named(source);
        return found ? meshSourceBytes(found->points, found->corners) : std::string();
    }
    void addSource(const std::string &bodyBytes, const std::string &source, const std::string &meshBytes) override {
        auto found = LiteSources::named(source);
        if (!found) {
            LiteSource read;
            if (!meshSourceRead(meshBytes, read.points, read.corners))
                return;
            found = std::make_shared<const LiteSource>(std::move(read));
        }
        LiteSources::tie(bodyBytes, found);
    }

    Mesh mesh(BodyId body) const override;

    void release(BodyId body) override {
        {
            std::lock_guard<std::mutex> hold(m_copyLock);
            if (const auto exact = m_exact.find(body); exact != m_exact.end()) {
                m_exact.erase(exact);
                trimCopies();     // a solid no body has any more let go
            }
        }
        m_bodies.erase(body);
        m_exact.erase(body);
        m_imported.erase(body);
        {
            std::lock_guard<std::mutex> hold(m_topoLock);
            m_topo.erase(std::remove_if(m_topo.begin(), m_topo.end(), [body](const auto &t) { return t.first == body; }), m_topo.end());
        }
        if (m_lastThreadKey.rfind(std::to_string(body) + "|", 0) == 0)   // its source gone: never asked for again
            m_lastThreadKey.clear(), m_lastThread = manifold::Manifold();
    }

    // Slivers out of a body going into the model (engine.h). Pieces: its separate solids (Decompose: the body itself
    // when it is one piece, no copy), each by its volume and surface area; those thinner than kSliverWidth or under
    // kSliverVolume go. Faces: each face (litetopo.h) by its triangles' area and the length of its outline; any thinner
    // than kSliverWidth are collapsed by Manifold's Simplify at that width (short edges joined, flats within it merged),
    // kept only if no sliver face is left, it is still one solid per piece, and the volume moved by no more than the
    // sliver width over the whole surface; else the body stays as it was, and why is said in full. The exact solid kept
    // beside it (m_exact) no longer matches a changed body, so it is let go (said in the log).
    static int thinFaces(const lite::Topo &t, double &narrowest, std::vector<std::uint32_t> *which = nullptr, std::string *where = nullptr) {
        std::vector<double> area(t.faceCount, 0.0), around(t.faceCount, 0.0);
        const std::size_t tris = t.tri.size() / 3;
        for (std::size_t i = 0; i < tris; ++i) {
            const std::uint32_t f = t.face[i];
            const manifold::vec3 a = t.pos[t.tri[3 * i]], b = t.pos[t.tri[3 * i + 1]], c = t.pos[t.tri[3 * i + 2]];
            area[f] += 0.5 * manifold::la::length(manifold::la::cross(b - a, c - a));
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t u = t.tri[3 * i + k], v = t.tri[3 * i + (k + 1) % 3];
                bool inside = false;
                for (const std::size_t o : t.trianglesOn(u, v))
                    if (o != i && t.face[o] == f)
                        inside = true;
                if (!inside)
                    around[f] += manifold::la::length(t.pos[v] - t.pos[u]);
            }
        }
        int thin = 0, narrowFace = -1;
        narrowest = 1e300;
        for (std::uint32_t f = 0; f < t.faceCount; ++f) {
            // A face with no outline at all (a whole torus or ball, closed on itself) has no width to be thin in: only
            // its area can make it a sliver.
            const double width = around[f] > 0 ? 2 * area[f] / around[f] : 1e300;
            if (area[f] < kSliverArea || width < kSliverWidth) {
                ++thin;
                if (width < narrowest)
                    narrowest = width, narrowFace = int(f);
                if (which)
                    which->push_back(f);
            }
        }
        if (where && narrowFace >= 0) {   // the narrowest, in full: its size and its triangles' corners
            char line[200];
            std::snprintf(line, sizeof line, "narrowest: face %d, area %.3g mm2, outline %.4g mm, corners", narrowFace, area[std::size_t(narrowFace)], around[std::size_t(narrowFace)]);
            *where = line;
            int shown = 0;
            for (std::size_t i = 0; i < tris && shown < 2; ++i)
                if (t.face[i] == std::uint32_t(narrowFace)) {
                    ++shown;
                    for (int k = 0; k < 3; ++k) {
                        const manifold::vec3 q = t.pos[t.tri[3 * i + std::size_t(k)]];
                        std::snprintf(line, sizeof line, " (%.9g, %.9g, %.9g)", q.x, q.y, q.z);
                        *where += line;
                    }
                    *where += ";";
                }
        }
        return thin;
    }

    // A sliver face's corners within kSliverWidth of each other made one point (their middle; every copy of a point
    // moves with it), then the triangles left with no area taken out (Simplify): the face folds into the ones beside
    // it, nothing else moving more than half the sliver width.
    static manifold::Manifold weldThin(const manifold::Manifold &shape, const lite::Topo &t, const std::vector<std::uint32_t> &faces, int &welded) {
        welded = 0;
        manifold::MeshGL64 gl = shape.GetMeshGL64();
        const std::size_t stride = gl.numProp, nv = gl.NumVert();
        std::vector<char> onThin(nv, 0);
        std::vector<char> thinFace(t.faceCount, 0);
        for (const std::uint32_t f : faces)
            thinFace[f] = 1;
        for (std::size_t i = 0; i < t.tri.size() / 3; ++i)
            if (thinFace[t.face[i]])
                for (int k = 0; k < 3; ++k)
                    onThin[t.tri[3 * i + k]] = 1;
        std::vector<std::size_t> corners;
        for (std::size_t v = 0; v < nv; ++v)
            if (onThin[v])
                corners.push_back(v);
        std::vector<std::size_t> root(corners.size());
        for (std::size_t i = 0; i < root.size(); ++i)
            root[i] = i;
        const auto find = [&](std::size_t i) { while (root[i] != i) i = root[i] = root[root[i]]; return i; };
        for (std::size_t i = 0; i < corners.size(); ++i)
            for (std::size_t j = i + 1; j < corners.size(); ++j) {
                const double d = manifold::la::length(t.pos[corners[i]] - t.pos[corners[j]]);
                if (d > 0 && d < kSliverWidth)
                    root[find(i)] = find(j);
            }
        std::map<std::size_t, std::pair<manifold::vec3, int>> middle;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            auto &m = middle[find(i)];
            m.first += t.pos[corners[i]];
            ++m.second;
        }
        std::map<std::tuple<double, double, double>, manifold::vec3> moveTo;
        for (std::size_t i = 0; i < corners.size(); ++i) {
            const auto &m = middle[find(i)];
            if (m.second < 2)
                continue;
            const manifold::vec3 p = t.pos[corners[i]];
            moveTo[{p.x, p.y, p.z}] = m.first / double(m.second);
            ++welded;
        }
        if (!welded)
            return shape;
        for (std::size_t v = 0; v < nv; ++v) {
            double *q = &gl.vertProperties[v * stride];
            const auto it = moveTo.find({q[0], q[1], q[2]});
            if (it != moveTo.end())
                q[0] = it->second.x, q[1] = it->second.y, q[2] = it->second.z;
        }
        return manifold::Manifold(gl).Simplify(kSliverWidth);
    }

    bool withoutSlivers(BodyId body, std::string &said) override {
        said.clear();
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return false;
        const auto started = std::chrono::steady_clock::now();
        manifold::Manifold shape = it->second;
        bool changed = false;
        char line[400];
        // 1. pieces
        const std::vector<manifold::Manifold> parts = shape.Decompose();
        const double sliverWidth = liteSliverWidth(shape);
        if (parts.size() > 1) {
            std::vector<manifold::Manifold> kept;
            int gone = 0;
            double goneVolume = 0;
            for (const manifold::Manifold &p : parts) {
                const double v = std::abs(p.Volume()), a = p.SurfaceArea();
                if (v < kSliverVolume || (a > 0 && 2 * v / a < sliverWidth)) {
                    ++gone;
                    goneVolume += v;
                } else {
                    kept.push_back(p);
                }
            }
            if (gone && !kept.empty()) {
                shape = kept.size() == 1 ? kept.front() : manifold::Manifold::Compose(kept);
                changed = true;
                std::snprintf(line, sizeof line, "%d sliver piece(s) taken out (%.3g mm3 in all); ", gone, goneVolume);
                said += line;
            } else if (gone) {
                std::snprintf(line, sizeof line, "every piece of it is a sliver (%d): left as it is; ", gone);
                said += line;
            }
        }
        // 2. faces
        double narrowest = 0;
        std::vector<std::uint32_t> which;
        const lite::Topo before = lite::topology(shape);
        std::string where;
        const int thin = thinFaces(before, narrowest, &which, &where);
        if (thin) {
            int welded = 0;
            const manifold::Manifold out = weldThin(shape, before, which, welded);
            double left = 0;
            const int still = out.Status() == manifold::Manifold::Error::NoError ? thinFaces(lite::topology(out), left) : thin;
            const double was = shape.Volume(), now = out.Volume(), allowed = kSliverWidth * shape.SurfaceArea();
            const bool good = out.Status() == manifold::Manifold::Error::NoError && still == 0
                              && out.Decompose().size() == shape.Decompose().size() && std::abs(now - was) <= allowed;
            if (good) {
                std::snprintf(line, sizeof line, "%d sliver face(s) (narrowest %.3g mm) folded in (%d corner(s) welded), triangles %zu to %zu, volume %+.3g mm3 (allowed %.3g); ",
                              thin, narrowest, welded, shape.NumTri(), out.NumTri(), now - was, allowed);
                shape = out;
                changed = true;
            } else {
                std::snprintf(line, sizeof line, "%d sliver face(s) (narrowest %.3g mm) COULDN'T be folded in: %d corner(s) welded, %d still, volume %+.3g mm3 (allowed %.3g), status %d; ",
                              thin, narrowest, welded, still, now - was, allowed, int(out.Status()));
            }
            said += line;
            said += where + " ";
        }
        if (changed) {
            it->second = shape;
            if (m_exact.erase(body))
                said += "its exact solid let go (it no longer matches); ";
            std::lock_guard<std::mutex> hold(m_topoLock);
            m_topo.erase(std::remove_if(m_topo.begin(), m_topo.end(), [body](const auto &t) { return t.first == body; }), m_topo.end());
        }
        const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        if (!said.empty()) {
            said = "body " + std::to_string(body) + ": " + said;
            std::fprintf(stderr, "lite: slivers: %s%.2f s\n", said.c_str(), took);
        }
        return changed;
    }

    // Thread (owner, 2026-11-25): Manifold only (litethread.cpp), the same thread as the Heavy engine's. Its
    // preview is the default: the threaded body made and drawn (as fast as Lite's own Booleans).
    bool threadSite(BodyId body, int face, bool fromEnd, ThreadSite &site) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return false;
        return readSite(body, face, fromEnd, nullptr, site);
    }
    // A face read as a thread site, kept while the body stays the one asked about (as the Heavy engine keeps its own:
    // each pick asks, then the instant preview asks again for every picked hole). `shown`: the body as drawn, when the
    // caller has it (saves drawing it again). Locked: picks and previews ask from different threads.
    bool readSite(BodyId body, int face, bool fromEnd, const Mesh *shown, ThreadSite &site) const {
        {
            std::lock_guard<std::mutex> hold(m_siteLock);
            if (m_siteBody != body)
                m_sites.clear(), m_siteBody = body;
            else if (const auto got = m_sites.find({face, fromEnd}); got != m_sites.end()) {
                site = got->second.second;
                return got->second.first;
            }
        }
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return false;
        std::string why;
        ThreadSite s;
        const bool ok = shown ? lite::threadSite(it->second, *shown, face, fromEnd, s, why) : lite::threadSite(it->second, mesh(body), face, fromEnd, s, why);
        std::lock_guard<std::mutex> hold(m_siteLock);
        if (m_siteBody == body)
            m_sites[{face, fromEnd}] = {ok, s};
        site = s;
        return ok;
    }
    // Thread's instant hole preview: the Heavy engine's own (threadInstantMesh, one code for both), on the holes as
    // this engine reads them (2026-12-11, owner: TrueCurve (Lite) as fast as can be on low hardware). Before this
    // the preview built the whole threaded body for every change.
    bool threadInstant(BodyId body, const std::vector<ThreadCut> &cuts, const Mesh &shown, Mesh &out) override {
        if (!m_bodies.count(body))
            return false;
        std::vector<ThreadSite> sites;
        sites.reserve(cuts.size());
        for (const ThreadCut &c : cuts) {
            ThreadSite s;
            if (!readSite(body, c.face, c.fromEnd, &shown, s))
                return false;
            sites.push_back(s);
        }
        return threadInstantMesh(sites, cuts, shown, out, m_threadInserts);
    }
    BodyId thread(BodyId body, const std::vector<ThreadCut> &cuts, std::string &why) override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end()) {
            why = "the body is no longer there";
            return 0;
        }
        // The same threads on the same body as the last time: that body again (owner, 2026-11-25: Lite's preview is
        // already the finished body, so Done, made ahead as the preview shows, takes it instead of cutting again).
        const std::string key = std::to_string(body) + "|" + lite::cutsKey(cuts);
        if (key == m_lastThreadKey && m_lastThread.NumTri() > 0) {
            std::fprintf(stderr, "thread: Lite: the previewed body taken as it is\n");
            return keep(m_lastThread);
        }
        dumpFit(it->second);   // probes only (OMAMAKE_THREAD_DUMP): the body threaded, then the threaded one
        manifold::Manifold made = lite::thread(it->second, mesh(body), cuts, why);
        if (made.NumTri() == 0) {
            if (why == lite::kThreadTookAll)   // nothing left, as Heavy's cut gives (litethread.h)
                return keep(std::move(made));
            return 0;
        }
        dumpFit(made);
        m_lastThreadKey = key;
        m_lastThread = made;
        return keep(std::move(made));
    }

    // Model Chamfer and Model Fillet (owner, 2026-11-26): Manifold only (litechamfer.cpp), the Heavy engine's
    // sections swept along each edge. Faces, edges and points as the drawing numbers them (litetopo.h).
    BodyId chamfer(BodyId body, const std::vector<ChamferEdge> &edges, ChamferCorner corner, ChamferReport &report) override {
        m_why.clear();
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end()) {
            m_why = report.note = "the body is no longer there";
            return 0;
        }
        // The same edges on the same body as the preview just made (its own engine, another thread): that body
        // (Done takes what the preview shows instead of making it again; the body known by its shape, as ids differ).
        const std::string key = chamferKey(it->second, edges, corner);
        {
            std::lock_guard<std::mutex> hold(lastChamferLock());
            if (lastChamferKey() == key && lastChamfer().NumTri() > 0) {
                std::fprintf(stderr, "chamfer: Lite: the previewed body taken as it is\n");
                report = lastChamferReport();
                // Let go here: held on, it would keep a big body alive after an undo or a delete.
                manifold::Manifold taken = std::move(lastChamfer());
                lastChamfer() = manifold::Manifold();
                lastChamferKey().clear();
                return keep(std::move(taken));
            }
            // Another chamfer: the one held (a preview left with Esc, or one before this) goes now, before this one is
            // built, so it never adds to this build's peak; only ever one is held, so it can't pile up.
            lastChamfer() = manifold::Manifold();
            lastChamferKey().clear();
        }
        std::string why;
        manifold::Manifold made = lite::chamfer(it->second, *topoOf(body), edges, corner, report, why);
        if (made.NumTri() == 0) {
            m_why = report.note = why;
            return 0;
        }
        {
            std::lock_guard<std::mutex> hold(lastChamferLock());
            lastChamferKey() = key;
            lastChamfer() = made;
            lastChamferReport() = report;
        }
        return keep(std::move(made));
    }
    std::vector<std::vector<double>> chamferSections(BodyId body, const std::vector<ChamferEdge> &edges) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return std::vector<std::vector<double>>(edges.size());
        return lite::chamferSections(*topoOf(body), edges);
    }
    std::vector<int> faceEdges(BodyId body, int face) const override {
        const auto it = m_bodies.find(body);
        return it == m_bodies.end() ? std::vector<int>{} : lite::faceEdges(*topoOf(body), face);
    }
    std::vector<int> tangentChain(BodyId body, const std::vector<int> &edges) const override {
        const auto it = m_bodies.find(body);
        return it == m_bodies.end() ? edges : lite::tangentChain(*topoOf(body), edges);
    }
    std::vector<int> featureEdges(BodyId now, BodyId before, BodyId after) const override {
        const auto n = m_bodies.find(now), a = m_bodies.find(after), b = m_bodies.find(before);
        if (n == m_bodies.end() || a == m_bodies.end())
            return {};
        const auto tb = b == m_bodies.end() ? nullptr : topoOf(before);
        return lite::featureEdges(*topoOf(now), tb.get(), *topoOf(after));
    }
    std::string whyNot() const override { return m_why; }

private:
    // A body known by its shape (counts, volume, bounds) and the edges asked for.
    static std::string chamferKey(const manifold::Manifold &m, const std::vector<ChamferEdge> &edges, ChamferCorner corner) {
        const auto box = m.BoundingBox();
        char head[256];
        std::snprintf(head, sizeof head, "%zu|%zu|%.9g|%.9g %.9g %.9g|%.9g %.9g %.9g|%d", m.NumVert(), m.NumTri(), m.Volume(),
                      box.min.x, box.min.y, box.min.z, box.max.x, box.max.y, box.max.z, int(corner));
        std::string key = head;
        for (const ChamferEdge &e : edges) {
            char one[160];
            std::snprintf(one, sizeof one, ";%d,%d,%d,%.9g,%.9g,%.9g,%d,%d", e.edge, e.set, e.kind, e.d1, e.d2, e.angle, int(e.flip), e.point);
            key += one;
        }
        return key;
    }
    // One for the whole app: the preview's engine and the document's are two.
    static std::mutex &lastChamferLock() { static std::mutex m; return m; }
    static std::string &lastChamferKey() { static std::string k; return k; }
    static manifold::Manifold &lastChamfer() { static manifold::Manifold m; return m; }
    static ChamferReport &lastChamferReport() { static ChamferReport r; return r; }

    // A body's faces, edges and points (litetopo.h), worked out once for the bodies last asked about: drawing,
    // picking, Chamfer's sections, preview and Done, and the Timeline's feature edges all ask again of the same body
    // (bodies never change, a new shape is a new body). Held to a triangle budget, so a big model's bodies aren't all
    // held twice on a small machine.
    std::shared_ptr<const lite::Topo> topoOf(BodyId body) const {
        {
            std::lock_guard<std::mutex> hold(m_topoLock);
            for (auto it = m_topo.begin(); it != m_topo.end(); ++it)
                if (it->first == body && it->second->rule == faceRule()) {
                    auto found = *it;
                    m_topo.erase(it);
                    m_topo.insert(m_topo.begin(), found);
                    return found.second;
                }
        }
        const auto it = m_bodies.find(body);
        const auto t0 = std::chrono::steady_clock::now();
        auto made = std::make_shared<const lite::Topo>(it == m_bodies.end() ? lite::Topo() : lite::topology(it->second));
        static const bool say = std::getenv("OMAMAKE_CHAMFER_STAGES") != nullptr;
        if (say)
            std::fprintf(stderr, "lite: faces of body %llu worked out, %zu triangles, %.1f ms\n", (unsigned long long)body, made->face.size(),
                         std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        std::lock_guard<std::mutex> hold(m_topoLock);
        m_topo.insert(m_topo.begin(), {body, made});
        // Held to about a million triangles' worth (some 70 MB), the newest first, always the last two.
        std::size_t triangles = 0, keep = 0;
        for (; keep < m_topo.size(); ++keep) {
            triangles += m_topo[keep].second->face.size();
            if (keep >= 2 && triangles > 1000000)
                break;
        }
        m_topo.resize(keep);
        return made;
    }

    // Project on the exact solid (flatCurves above). False with "this engine has no exact edges" when a body has none or
    // what was clicked can't be found on it: Project then works from the triangles, as for a body Lite made itself.
    static constexpr const char *kNoExact = "this engine has no exact edges";
    bool exactShadow(const std::vector<BodyId> &bodies, int face, const Placement &plane, std::vector<std::vector<FlatPiece>> &loops,
                     std::string &why, const std::vector<FlatCurve> &known) const {
        // Any body without its exact solid (made by Lite's own tools): all from Lite's own corners (ownShadow).
        for (const BodyId b : bodies)
            if (!m_exact.count(b) || !m_bodies.count(b))
                return ownShadow(bodies, face, plane, loops, why);
        std::vector<BodyId> ids;
        std::shared_ptr<const ExactCopy> first;
        for (const BodyId b : bodies) {
            const auto copy = exactCopy(b);
            if (!copy)
                return ownShadow(bodies, face, plane, loops, why);
            if (!first)
                first = copy;
            ids.push_back(copy->id);
        }
        if (ids.empty()) {
            why = kNoExact;
            return false;
        }
        int own = -1;
        if (face >= 0) {
            own = lite::matchFace(mesh(bodies.front()), face, first->mesh, lite::matchTolerance(first->mesh));
            if (own < 0) {
                std::fprintf(stderr, "lite: Project: face %d of body %llu isn't on its exact solid, read off Lite's own corners\n", face,
                             (unsigned long long)bodies.front());
                return ownShadow(bodies, face, plane, loops, why);
            }
        }
        std::fprintf(stderr, "lite: Project on the exact solid: %s (exact face %d)\n", face < 0 ? "the whole model" : "one face", own);
        return m_heavy->shadow(ids, own, plane, loops, why, known);
    }
    bool exactPart(BodyId body, char kind, int index, const Placement &plane, std::vector<FlatPiece> &pieces, std::string &why) const {
        const auto copy = m_exact.count(body) ? exactCopy(body) : nullptr;
        if (!copy)
            return ownPart(body, kind, index, plane, pieces, why);
        const Mesh mine = mesh(body);
        const double tol = lite::matchTolerance(copy->mesh);
        if (kind == 'p') {
            const int own = lite::matchCorner(mine, index, copy->mesh, tol);
            if (own < 0) {
                std::fprintf(stderr, "lite: Project: corner %d of body %llu isn't on its exact solid, Lite's own corner used\n", index,
                             (unsigned long long)body);
                return ownPart(body, kind, index, plane, pieces, why);
            }
            return m_heavy->flatPart(copy->id, 'p', own, plane, pieces, why);
        }
        const std::vector<int> own = lite::matchEdges(mine, index, copy->mesh, tol);
        if (own.empty()) {
            std::fprintf(stderr, "lite: Project: edge %d of body %llu isn't on its exact solid, read off Lite's own corners\n", index,
                         (unsigned long long)body);
            return ownPart(body, kind, index, plane, pieces, why);
        }
        for (const int e : own)
            if (!m_heavy->flatPart(copy->id, 'e', e, plane, pieces, why))
                return false;
        return true;
    }

    // Project on a body Lite made itself (no exact solid; owner, 2026-11-26: "make the triangles project real curves").
    // Its corners are where its tools put them, at full precision: a sketch's arc drawn as flats has every corner on the
    // arc's circle. So the shadow is read off them, not off the drawing: the bodies' outline seen down the sketch's
    // normal (Manifold's own Project, joined as a CrossSection, its corners kept to 1e-8 mm), or one face's triangles
    // joined, and each loop read back as the lines, arcs and circles it was made of (liteexact.h, flatPieces).
    double ownSize(const std::vector<BodyId> &bodies) const {
        double size = 0;
        for (const BodyId b : bodies)
            if (const auto it = m_bodies.find(b); it != m_bodies.end()) {
                const manifold::Box box = it->second.BoundingBox();
                size = std::max(size, manifold::la::length(box.Size()));
            }
        return size;
    }
    static manifold::mat3x4 toSheet(const Placement &plane) {
        const manifold::vec3 x(plane.x[0], plane.x[1], plane.x[2]), y(plane.y[0], plane.y[1], plane.y[2]), n = manifold::la::cross(x, y);
        const manifold::vec3 o(plane.origin[0], plane.origin[1], plane.origin[2]);
        manifold::mat3x4 m;
        for (int j = 0; j < 3; ++j)
            m[j] = manifold::vec3(x[j], y[j], n[j]);
        m[3] = manifold::vec3(-manifold::la::dot(x, o), -manifold::la::dot(y, o), -manifold::la::dot(n, o));
        return m;
    }
    // A body's round faces, read off their own corners (2026-11-27, owner: every projected piece of a Lite body a
    // true curve): a cylinder (every facet's normal square to one axis, every corner one distance from it), or a face
    // Revolve made (m_turnAxis) whose corners, as (out from the axis, along it), lie on one circle: a sphere when that
    // circle's centre is on the axis, else a torus. Every corner is checked against the surface within `eps`; a face
    // that misses by more is no such surface and is left to the flats.
    // With the curve marks (2026-11-27, TrueCurve plan step 2): a face whose exact surface is known (`shape`, from
    // exactShape) is that surface, cones too; the corners are read only for a face with none.
    struct RoundFace {
        enum Kind { Cylinder, Sphere, Torus, Cone } kind = Cylinder;
        manifold::vec3 c, d;          // a point on the axis (a sphere's centre, a torus's middle, a cone's tip), the axis
        double r = 0, R = 0;          // cylinder/sphere radius; torus: tube radius r round a circle of radius R
        double half = 0;              // cone: its half angle (d points to where it widens)
        double h0 = 0, h1 = 0;        // cylinder, cone: its extent along d from c
        double sag = 0;               // how far its flats lie inside it, at most
    };
    // A circle through 2D points (least squares, centred on their mean), every point within eps of it; false else.
    static bool circleThrough(const std::vector<manifold::vec2> &pts, double eps, manifold::vec2 &centre, double &radius) {
        if (pts.size() < 3)
            return false;
        manifold::vec2 mean(0, 0);
        for (const auto &p : pts)
            mean += p;
        mean /= double(pts.size());
        // (x² + y²) + D x + E y + F = 0
        double M[3][4] = {};
        for (const auto &q : pts) {
            const manifold::vec2 p = q - mean;
            const double row[3] = {p.x, p.y, 1}, rhs = -(p.x * p.x + p.y * p.y);
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j)
                    M[i][j] += row[i] * row[j];
                M[i][3] += row[i] * rhs;
            }
        }
        for (int i = 0; i < 3; ++i) {
            int best = i;
            for (int k = i + 1; k < 3; ++k)
                if (std::abs(M[k][i]) > std::abs(M[best][i]))
                    best = k;
            std::swap(M[i], M[best]);
            if (std::abs(M[i][i]) < 1e-300)
                return false;
            for (int k = 0; k < 3; ++k)
                if (k != i) {
                    const double f = M[k][i] / M[i][i];
                    for (int j = i; j < 4; ++j)
                        M[k][j] -= f * M[i][j];
                }
        }
        const double D = M[0][3] / M[0][0], E = M[1][3] / M[1][1], F = M[2][3] / M[2][2];
        const double r2 = (D * D + E * E) / 4 - F;
        if (!(r2 > 0))
            return false;
        centre = mean + manifold::vec2(-D / 2, -E / 2);
        radius = std::sqrt(r2);
        for (const auto &p : pts)
            if (std::abs(manifold::la::length(p - centre) - radius) > eps)
                return false;
        return true;
    }
    std::vector<RoundFace> roundFaces(const lite::Topo &topo, int only, double eps, double most, const ExactShape *shape = nullptr) const {
        std::vector<std::vector<std::size_t>> byFace(topo.faceCount);
        for (std::size_t k = 0; k < topo.face.size(); ++k)
            if (topo.face[k] < topo.faceCount && (only < 0 || int(topo.face[k]) == only))
                byFace[topo.face[k]].push_back(k);
        std::unordered_map<std::uint32_t, std::pair<manifold::vec3, manifold::vec3>> axes;
        {
            std::lock_guard<std::mutex> hold(m_axisLock);
            axes = m_turnAxis;
        }
        std::vector<RoundFace> out;
        for (std::size_t fi = 0; fi < byFace.size(); ++fi) {
            const auto &tris = byFace[fi];
            if (tris.empty())
                continue;
            std::vector<std::uint32_t> corners;
            for (const std::size_t k : tris)
                for (int c = 0; c < 3; ++c)
                    corners.push_back(topo.tri[k * 3 + std::size_t(c)]);
            std::sort(corners.begin(), corners.end());
            corners.erase(std::unique(corners.begin(), corners.end()), corners.end());
            const ExactSurface *known = shape && fi < shape->faces.size() ? &shape->faces[fi] : nullptr;
            if (known && known->kind == ExactSurface::Plane)
                continue;
            if (known && known->kind != ExactSurface::Other) {
                // Its exact surface, from the marks.
                RoundFace f;
                f.c = manifold::vec3(known->c[0], known->c[1], known->c[2]);
                f.d = manifold::la::normalize(manifold::vec3(known->d[0], known->d[1], known->d[2]));
                f.r = known->r, f.R = known->R, f.half = known->half;
                f.kind = known->kind == ExactSurface::Cylinder ? RoundFace::Cylinder : known->kind == ExactSurface::Sphere ? RoundFace::Sphere
                       : known->kind == ExactSurface::Torus ? RoundFace::Torus : RoundFace::Cone;
                f.h0 = INFINITY, f.h1 = -INFINITY;
                for (const auto v : corners) {
                    const double h = manifold::la::dot(topo.pos[v] - f.c, f.d);
                    f.h0 = std::min(f.h0, h), f.h1 = std::max(f.h1, h);
                }
                for (const std::size_t k : tris) {
                    const manifold::vec3 a = topo.pos[topo.tri[k * 3]], b = topo.pos[topo.tri[k * 3 + 1]], c = topo.pos[topo.tri[k * 3 + 2]];
                    for (int i = 0; i <= 4; ++i)
                        for (int j = 0; i + j <= 4; ++j)
                            f.sag = std::max(f.sag, offRound(f, (a * double(i) + b * double(j) + c * double(4 - i - j)) / 4.0));
                }
                out.push_back(f);
                continue;
            }
            if (tris.size() < 2)
                continue;
            // The axis the facets' normals are all square to (a cylinder's), if any.
            const manifold::vec3 n0 = topo.normal[tris.front()];
            manifold::vec3 axis(0, 0, 0);
            double widest = 0;
            for (const std::size_t k : tris)
                if (const manifold::vec3 x = manifold::la::cross(n0, topo.normal[k]); manifold::la::length(x) > widest) {
                    widest = manifold::la::length(x);
                    axis = x;
                }
            if (widest < 1e-6)
                continue;     // flat
            axis = manifold::la::normalize(axis);
            RoundFace f;
            bool found = std::all_of(tris.begin(), tris.end(), [&](std::size_t k) { return std::abs(manifold::la::dot(topo.normal[k], axis)) < 1e-7; });
            if (found) {
                const manifold::vec3 e1 = manifold::la::normalize(manifold::la::cross(axis, std::abs(axis.x) < 0.9 ? manifold::vec3(1, 0, 0) : manifold::vec3(0, 1, 0)));
                const manifold::vec3 e2 = manifold::la::cross(axis, e1), ref = topo.pos[corners.front()];
                std::vector<manifold::vec2> flat;
                double lo = INFINITY, hi = -INFINITY;
                for (const auto v : corners) {
                    const manifold::vec3 q = topo.pos[v] - ref;
                    flat.push_back({manifold::la::dot(q, e1), manifold::la::dot(q, e2)});
                    lo = std::min(lo, manifold::la::dot(q, axis));
                    hi = std::max(hi, manifold::la::dot(q, axis));
                }
                manifold::vec2 c;
                double r = 0;
                found = circleThrough(flat, eps, c, r) && r < most;
                if (found) {
                    f.kind = RoundFace::Cylinder;
                    f.c = ref + e1 * c.x + e2 * c.y;
                    f.d = axis;
                    f.r = r;
                    f.h0 = lo;
                    f.h1 = hi;
                }
            }
            if (!found) {
                const auto it = axes.find(topo.source[tris.front()]);
                if (it == axes.end())
                    continue;
                const manifold::vec3 at = it->second.first, d = it->second.second;
                std::vector<manifold::vec2> rh;
                for (const auto v : corners) {
                    const manifold::vec3 q = topo.pos[v] - at;
                    const double h = manifold::la::dot(q, d);
                    rh.push_back({manifold::la::length(q - d * h), h});
                }
                std::sort(rh.begin(), rh.end(), [](const manifold::vec2 &a, const manifold::vec2 &b) { return a.x != b.x ? a.x < b.x : a.y < b.y; });
                std::vector<manifold::vec2> distinct;
                for (const auto &p : rh)
                    if (std::none_of(distinct.begin(), distinct.end(), [&](const manifold::vec2 &o) { return manifold::la::length(o - p) <= eps; }))
                        distinct.push_back(p);
                manifold::vec2 c;
                double r = 0;
                if (distinct.size() < 3 || !circleThrough(distinct, eps, c, r) || !(r < most))
                    continue;
                if (std::abs(c.x) <= eps) {
                    f.kind = RoundFace::Sphere;
                    f.c = at + d * c.y;
                    f.r = r;
                } else {
                    f.kind = RoundFace::Torus;
                    f.c = at + d * c.y;
                    f.R = c.x;
                    f.r = r;
                }
                f.d = d;
            }
            // How far its flats lie inside it: the deepest of a few points across each facet.
            const auto off = [&](const manifold::vec3 &p) { return offRound(f, p); };
            for (const std::size_t k : tris) {
                const manifold::vec3 a = topo.pos[topo.tri[k * 3]], b = topo.pos[topo.tri[k * 3 + 1]], c = topo.pos[topo.tri[k * 3 + 2]];
                for (int i = 0; i <= 4; ++i)
                    for (int j = 0; i + j <= 4; ++j)
                        f.sag = std::max(f.sag, off((a * double(i) + b * double(j) + c * double(4 - i - j)) / 4.0));
            }
            out.push_back(f);
        }
        return out;
    }
    static double offRound(const RoundFace &f, const manifold::vec3 &p) {
        const manifold::vec3 q = p - f.c;
        if (f.kind == RoundFace::Sphere)
            return std::abs(manifold::la::length(q) - f.r);
        const double h = manifold::la::dot(q, f.d), rho = manifold::la::length(q - f.d * h);
        if (f.kind == RoundFace::Cylinder)
            return std::abs(rho - f.r);
        if (f.kind == RoundFace::Cone)
            return std::abs(rho * std::cos(f.half) - h * std::sin(f.half));
        return std::abs(std::hypot(rho - f.R, h) - f.r);
    }
    // A round face's outline seen down the sketch's normal, in the sketch: a sphere's circle from any side; a
    // cylinder's circle seen down its axis, else its two side lines; a torus's two circles seen down its axis, its
    // two tube ends and two straight sides seen square to it (any other way it is no line, circle or arc). Each with
    // room for the flats lying inside it (twice the deepest found, plus the drawing's own stray).
    static void outlinesOf(const RoundFace &f, const manifold::mat3x4 &sheet, double tol, std::vector<lite::Outline> &out) {
        const manifold::vec3 n(sheet[0].z, sheet[1].z, sheet[2].z);
        const auto at = [&](const manifold::vec3 &p) {
            const manifold::vec3 q = sheet * manifold::vec4(p, 1);
            return Point2{q.x, q.y};
        };
        const double room = std::max(tol, 2 * f.sag + tol);
        const auto circle = [&](const manifold::vec3 &c, double r) {
            lite::Outline o;
            o.round = true;
            o.c = at(c);
            o.r = r;
            o.room = room;
            out.push_back(o);
        };
        const auto line = [&](const manifold::vec3 &a, const manifold::vec3 &b) {
            lite::Outline o;
            o.a = at(a);
            o.b = at(b);
            o.room = room;
            out.push_back(o);
        };
        const double along = manifold::la::dot(f.d, n);
        const bool down = std::abs(along) > 1 - 1e-9, square = std::abs(along) < 1e-9;
        switch (f.kind) {
        case RoundFace::Sphere:
            circle(f.c, f.r);
            break;
        case RoundFace::Cylinder:
            if (down) {
                circle(f.c, f.r);
            } else {
                const manifold::vec3 side = manifold::la::normalize(manifold::la::cross(f.d, n)) * f.r;
                line(f.c + side + f.d * f.h0, f.c + side + f.d * f.h1);
                line(f.c - side + f.d * f.h0, f.c - side + f.d * f.h1);
            }
            break;
        case RoundFace::Cone:
            // Seen square to its axis: its two side lines (seen down it, its outline is its rims: edges).
            if (square) {
                const manifold::vec3 side = manifold::la::normalize(manifold::la::cross(f.d, n));
                const double t = std::tan(f.half);
                for (const double s : {1.0, -1.0})
                    line(f.c + f.d * f.h0 + side * (s * f.h0 * t), f.c + f.d * f.h1 + side * (s * f.h1 * t));
            }
            break;
        case RoundFace::Torus:
            if (down) {
                circle(f.c, f.R + f.r);
                if (f.R - f.r > 0)
                    circle(f.c, f.R - f.r);
            } else if (square) {
                const manifold::vec3 u = manifold::la::normalize(manifold::la::cross(n, f.d)) * f.R;
                circle(f.c + u, f.r);
                circle(f.c - u, f.r);
                line(f.c - u + f.d * f.r, f.c + u + f.d * f.r);
                line(f.c - u - f.d * f.r, f.c + u - f.d * f.r);
            }
            break;
        }
    }
    // Edge `e` laid flat from its exact curve (flatOfCurve, engine-neutral), empty when it has none or it can't be.
    static std::vector<FlatPiece> exactEdgePieces(const lite::Topo &topo, const ExactShape &shape, std::size_t e, const Placement &plane) {
        std::vector<FlatPiece> out;
        if (e >= shape.edges.size() || e >= topo.edges.size() || topo.edges[e].size() < 2 || shape.edges[e].kind == ExactCurve::Other)
            return out;
        const auto &chain = topo.edges[e];
        const manifold::vec3 m = chain.size() > 2 ? topo.pos[chain[chain.size() / 2]] : (topo.pos[chain[0]] + topo.pos[chain[1]]) / 2.0;
        const double mid[3] = {m.x, m.y, m.z};
        if (!flatOfCurve(shape.edges[e], mid, plane, out))
            out.clear();
        return out;
    }
    bool ownShadow(const std::vector<BodyId> &bodies, int face, const Placement &plane, std::vector<std::vector<FlatPiece>> &loops,
                   std::string &why) const {
        const auto t0 = std::chrono::steady_clock::now();
        const manifold::mat3x4 sheet = toSheet(plane);
        manifold::Polygons outline;
        if (face < 0) {
            std::vector<manifold::CrossSection> each;
            for (const BodyId b : bodies)
                if (const auto it = m_bodies.find(b); it != m_bodies.end())
                    each.emplace_back(it->second.Transform(sheet).Project(), manifold::CrossSection::FillRule::Positive);
            if (each.empty()) {
                why = "that body is gone";
                return false;
            }
            outline = manifold::CrossSection::BatchBoolean(each, manifold::OpType::Add).ToPolygons();
        } else {
            if (bodies.empty() || !m_bodies.count(bodies.front())) {
                why = "that body is gone";
                return false;
            }
            const auto topo = topoOf(bodies.front());
            manifold::Polygons triangles;
            for (std::size_t k = 0; k < topo->face.size(); ++k) {
                if (int(topo->face[k]) != face)
                    continue;
                manifold::SimplePolygon t;
                for (int c = 0; c < 3; ++c) {
                    const manifold::vec3 p = sheet * manifold::vec4(topo->pos[topo->tri[k * 3 + std::size_t(c)]], 1);
                    t.push_back({p.x, p.y});
                }
                const double twice = (t[1].x - t[0].x) * (t[2].y - t[0].y) - (t[1].y - t[0].y) * (t[2].x - t[0].x);
                if (twice == 0)
                    continue;
                if (twice < 0)
                    std::swap(t[1], t[2]);
                triangles.push_back(std::move(t));
            }
            // Closed by a hair (grown, then shrunk back, sharp corners kept): a round wall seen from the side has its
            // near and far facets' strips touching edge to edge with hair-wide gaps, which left it in pieces (2026-11-27).
            const double hair = 1e-6 * std::max(1.0, topo->size);
            outline = manifold::CrossSection(triangles, manifold::CrossSection::FillRule::Positive)
                          .Offset(hair, manifold::CrossSection::JoinType::Miter, 4)
                          .Offset(-hair, manifold::CrossSection::JoinType::Miter, 4)
                          .ToPolygons();
        }
        // Each loop's area (the outside runs anticlockwise); the whole model keeps only the outside of each separate
        // region (GB-095): no holes, nor islands inside them.
        const auto area = [](const manifold::SimplePolygon &l) {
            double twice = 0;
            for (std::size_t i = 0; i < l.size(); ++i)
                twice += l[i].x * l[(i + 1) % l.size()].y - l[(i + 1) % l.size()].x * l[i].y;
            return twice / 2;
        };
        const auto inside = [](const manifold::vec2 &p, const manifold::SimplePolygon &l) {
            bool in = false;
            for (std::size_t i = 0, j = l.size() - 1; i < l.size(); j = i++)
                if ((l[i].y > p.y) != (l[j].y > p.y) && p.x < (l[j].x - l[i].x) * (p.y - l[i].y) / (l[j].y - l[i].y) + l[i].x)
                    in = !in;
            return in;
        };
        std::vector<std::pair<double, std::size_t>> order;
        for (std::size_t i = 0; i < outline.size(); ++i)
            if (outline[i].size() >= 3)
                order.push_back({area(outline[i]), i});
        std::sort(order.begin(), order.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        if (std::getenv("OMAMAKE_PROJECT_TRACE")) {
            std::fprintf(stderr, "lite: TRACE outline loops %zu:", outline.size());
            for (const auto &o : order)
                std::fprintf(stderr, " %.4g(%zu)", o.first, outline[o.second].size());
            std::fprintf(stderr, "\n");
        }
        if (face < 0) {
            std::vector<std::pair<double, std::size_t>> kept;
            for (const auto &o : order) {
                if (o.first <= 0)
                    continue;
                bool within = false;
                for (const auto &k : kept)
                    within = within || inside(outline[o.second][0], outline[k.second]);
                if (!within)
                    kept.push_back(o);
            }
            order = std::move(kept);
        }
        const double size = ownSize(bodies), eps = std::max(1e-6, size * 1e-9);
        const double tol = std::max(0.012, size / 25000);   // the drawing's own stray, as Project's triangle way reads it
        if (order.empty()) {
            // Nothing with area: a face seen edge on. A round wall seen down its axis is the circles and arcs its edges
            // lie on (each once: its top and bottom rim are one circle), as the Heavy engine draws it (2026-11-27).
            // With every edge of the face exact (curve marks, 2026-11-27): its edges' straight shadows too, the ones on
            // one line joined where they overlap (a flat face seen edge on is the stretch of line it covers). Anything
            // else Project draws from the triangles.
            if (face >= 0) {
                const auto topo = topoOf(bodies.front());
                ExactShape shape;
                if (!exactShape(bodies.front(), shape))
                    shape = ExactShape{};
                std::vector<FlatPiece> round, straight;
                bool allExact = true;
                for (std::size_t e = 0; e < topo->edges.size(); ++e) {
                    const auto &chain = topo->edges[e];
                    if (chain.size() < 2)
                        continue;
                    const auto tris = topo->trianglesOn(chain[0], chain[1]);
                    if (std::none_of(tris.begin(), tris.end(), [&](std::size_t k) { return int(topo->face[k]) == face; }))
                        continue;
                    std::vector<Point2> flat;
                    for (const std::uint64_t v : chain) {
                        const manifold::vec3 p = sheet * manifold::vec4(topo->pos[v], 1);
                        flat.push_back({p.x, p.y});
                    }
                    const std::vector<FlatPiece> exact = exactEdgePieces(*topo, shape, e, plane);
                    allExact = allExact && !exact.empty();
                    for (const FlatPiece &f : !exact.empty() ? exact : lite::flatPieces(std::move(flat), chain.size() > 2 && chain.front() == chain.back(), eps, 4 * size)) {
                        if (f.kind == FlatPiece::Line && !exact.empty())
                            straight.push_back(f);
                        if (f.kind != FlatPiece::Arc && f.kind != FlatPiece::Circle)
                            continue;
                        const auto near = [&](const Point2 &p, const Point2 &q) { return std::hypot(p.x - q.x, p.y - q.y) <= tol; };
                        const bool seen = std::any_of(round.begin(), round.end(), [&](const FlatPiece &g) {
                            if (g.kind != f.kind || !near(g.c, f.c)
                                || std::abs(std::hypot(g.a.x - g.c.x, g.a.y - g.c.y) - std::hypot(f.a.x - f.c.x, f.a.y - f.c.y)) > tol)
                                return false;
                            return f.kind == FlatPiece::Circle || (near(g.a, f.a) && near(g.b, f.b));
                        });
                        if (!seen)
                            round.push_back(f);
                    }
                }
                if (allExact) {
                    // Lines on one line: one stretch where they overlap or touch.
                    for (const FlatPiece &f : joinedLines(straight, eps))
                        loops.push_back({f});
                }
                if (!round.empty() || !loops.empty()) {
                    for (const FlatPiece &f : round)
                        loops.push_back({f});
                    std::fprintf(stderr, "lite: Project from Lite's own corners: one face seen edge on, %zu circles and arcs, %zu lines from its edges\n",
                                 round.size(), loops.size() - round.size());
                    return true;
                }
            }
            why = kNoExact;     // Project draws it from the triangles
            return false;
        }
        // Loops thinner than that are slivers where two drawings of one wall cross, not part of the model.
        std::vector<std::vector<Point2>> rings;
        for (const auto &o : order) {
            const auto &l = outline[o.second];
            double perimeter = 0;
            for (std::size_t i = 0; i < l.size(); ++i)
                perimeter += manifold::la::length(l[(i + 1) % l.size()] - l[i]);
            if (std::abs(o.first) < tol * perimeter / 2)
                continue;
            std::vector<Point2> ring;
            for (const manifold::vec2 &p : l)
                ring.push_back({p.x, p.y});
            rings.push_back(std::move(ring));
        }
        // The bodies' own edges laid flat: what the loops' runs are read back onto.
        std::vector<std::vector<Point2>> edges;
        std::vector<bool> closed;
        std::vector<std::vector<FlatPiece>> exactPieces;   // per edge, from its exact curve where it has one
        std::map<BodyId, ExactShape> shapes;
        std::size_t exactEdges = 0, helixEdges = 0, helixOutlines = 0;
        double edgeSeconds = 0, outlineSeconds = 0, snapSeconds = 0;   // where the time goes (the log line)
        // Thread side views (owner, 2026-12-02): an edge on a screw surface (a thread's crest or root helix, its ends)
        // and a screw surface's own outline, both worked out on the true surfaces, as exact paths.
        std::vector<lite::Path> paths;
        const auto flatOf = [&](const manifold::vec3 &q) {
            const manifold::vec3 p = sheet * manifold::vec4(q, 1);
            return Point2{p.x, p.y};
        };
        for (const BodyId b : bodies) {
            if (!m_bodies.count(b))
                continue;
            const auto topo = topoOf(b);
            ExactShape &shape = shapes[b];
            if (!exactShape(b, shape))
                shape = ExactShape{};
            const std::vector<lite::curves::Surface> marks = marksOf(m_bodies.at(b), *topo);
            const bool marked = marks.size() == topo->face.size();
            const double onTol = 1e-7 * std::max(1.0, topo->size);
            for (std::size_t e = 0; e < topo->edges.size(); ++e) {
                const auto &chain = topo->edges[e];
                std::vector<Point2> flat;
                for (const std::uint64_t v : chain)
                    flat.push_back(flatOf(topo->pos[v]));
                if (!flat.empty() && !(chain.size() > 2 && chain.front() == chain.back()))
                    flat.front() = flatOf(topo->at(chain.front())), flat.back() = flatOf(topo->at(chain.back()));
                bool onHelix = false;
                if (marked && chain.size() >= 2) {
                    const std::vector<std::size_t> sides = topo->trianglesOn(chain[0], chain[1]);
                    if (sides.size() == 2) {
                        const lite::curves::Surface &s1 = marks[sides[0]], &s2 = marks[sides[1]];
                        // On a screw surface, or a sketch curve's swept, turned or rounded one (2026-12-02).
                        const auto onCurve = [](const lite::curves::Surface &m) {
                            return m.kind == lite::curves::Surface::Helix || m.kind == lite::curves::Surface::Extrusion
                                || m.kind == lite::curves::Surface::Revolution || m.kind == lite::curves::Surface::Swept;
                        };
                        if ((onCurve(s1) || onCurve(s2)) && !s1.same(s2, onTol)) {
                            std::vector<manifold::vec3> pts;
                            for (const std::uint64_t v : chain)
                                pts.push_back(topo->pos[v]);
                            pts.front() = topo->at(chain.front()), pts.back() = topo->at(chain.back());   // its true corners
                            trimPastEnds(pts);
                            double sag = 0;
                            const auto t1 = std::chrono::steady_clock::now();
                            // The other surfaces at each end (an end face the edge stops on).
                            std::vector<lite::curves::Surface> endsOn[2];
                            for (int end = 0; end < 2; ++end)
                                for (const std::size_t t : topo->trianglesAt(end ? chain.back() : chain.front())) {
                                    const lite::curves::Surface &m = marks[t];
                                    if (m.kind != lite::curves::Surface::Unknown && !m.same(s1, onTol) && !m.same(s2, onTol)
                                        && std::none_of(endsOn[end].begin(), endsOn[end].end(), [&](const lite::curves::Surface &o) { return o.same(m, onTol); }))
                                        endsOn[end].push_back(m);
                                }
                            const std::vector<manifold::vec3> exact = lite::curves::edgeExact(s1, s2, pts, std::max(1e-3, topo->size * 2e-3), onTol, &sag,
                                                                                                    [&](const manifold::vec3 &q) { const Point2 f = flatOf(q); return manifold::vec2(f.x, f.y); }, std::max(kPathFlat, 1e-7 * size), endsOn);
                            edgeSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count();
                            if (!exact.empty()) {
                                lite::Path path;
                                for (const manifold::vec3 &q : exact)
                                    path.pts.push_back(flatOf(q));
                                path.room = 2 * sag + tol;
                                path.edge = true;
                                paths.push_back(std::move(path));
                                onHelix = true;
                                ++helixEdges;
                            }
                        }
                    }
                }
                closed.push_back(chain.size() > 2 && chain.front() == chain.back());
                edges.push_back(onHelix ? std::vector<Point2>{} : std::move(flat));
                exactPieces.push_back(onHelix ? std::vector<FlatPiece>{} : exactEdgePieces(*topo, shape, e, plane));
                exactEdges += !exactPieces.back().empty() || onHelix;
            }
            // Each screw-surface face's outline seen along the sheet's normal, over the radii and heights its triangles
            // cover, kept where it lies on the face (a corner of the face within one of its flats' length).
            if (!marked || (face >= 0 && b != bodies.front()))
                continue;
            const manifold::vec3 view = manifold::la::normalize(manifold::la::cross(manifold::vec3(plane.x[0], plane.x[1], plane.x[2]),
                                                                                    manifold::vec3(plane.y[0], plane.y[1], plane.y[2])));
            std::map<std::uint32_t, std::vector<std::size_t>> helixFaces;
            for (std::size_t k = 0; k < marks.size(); ++k)
                if (marks[k].kind == lite::curves::Surface::Helix && (face < 0 || int(topo->face[k]) == face))
                    helixFaces[topo->face[k]].push_back(k);
            const auto t2 = std::chrono::steady_clock::now();
            for (const auto &[f, tris] : helixFaces) {
                const lite::curves::Surface &h = marks[tris.front()];
                if (std::any_of(tris.begin(), tris.end(), [&](std::size_t k) { return !marks[k].same(h, onTol); }))
                    continue;
                const manifold::vec3 d = manifold::la::normalize(h.d);
                double rLo = INFINITY, rHi = -INFINITY, zLo = INFINITY, zHi = -INFINITY, sag = 0, longest = 0;
                std::vector<manifold::vec3> corners;
                for (const std::size_t k : tris) {
                    manifold::vec3 mid(0, 0, 0);
                    for (int c = 0; c < 3; ++c) {
                        const manifold::vec3 p = topo->pos[topo->tri[k * 3 + std::size_t(c)]], q = topo->pos[topo->tri[k * 3 + std::size_t((c + 1) % 3)]];
                        const manifold::vec3 w = p - h.c;
                        const double z = manifold::la::dot(w, d), r = manifold::la::length(w - d * z);
                        rLo = std::min(rLo, r), rHi = std::max(rHi, r), zLo = std::min(zLo, z), zHi = std::max(zHi, z);
                        longest = std::max(longest, manifold::la::length(q - p));
                        corners.push_back(p);
                        mid += p / 3.0;
                    }
                    sag = std::max(sag, h.off(mid));
                }
                // Corners in a grid of cells one flat across, for the "on the face" test.
                const double cell = std::max(longest, 1e-6);
                std::unordered_map<std::uint64_t, std::vector<manifold::vec3>> grid;
                const auto keyOf = [&](const manifold::vec3 &p, int dx, int dy, int dz) {
                    const auto c = [&](double v, int o) { return std::uint64_t(std::int64_t(std::floor(v / cell)) + o + (1 << 20)) & 0x1fffff; };
                    return (c(p.x, dx) << 42) | (c(p.y, dy) << 21) | c(p.z, dz);
                };
                for (const manifold::vec3 &p : corners)
                    grid[keyOf(p, 0, 0, 0)].push_back(p);
                const auto onFace = [&](const manifold::vec3 &p) {
                    for (int dx = -1; dx <= 1; ++dx)
                        for (int dy = -1; dy <= 1; ++dy)
                            for (int dz = -1; dz <= 1; ++dz)
                                if (const auto it = grid.find(keyOf(p, dx, dy, dz)); it != grid.end())
                                    for (const manifold::vec3 &q : it->second)
                                        if (manifold::la::length(q - p) <= cell)
                                            return true;
                    return false;
                };
                for (const auto &branch : lite::curves::helixOutline(h, view, rLo, rHi, zLo, zHi, 33)) {
                    lite::Path path;
                    path.room = 2 * sag + tol;
                    for (const manifold::vec3 &q : branch) {
                        if (onFace(q)) {
                            path.pts.push_back(flatOf(q));
                        } else if (!path.pts.empty()) {
                            if (path.pts.size() >= 2)
                                paths.push_back(path), ++helixOutlines;
                            path.pts.clear();
                        }
                    }
                    if (path.pts.size() >= 2)
                        paths.push_back(std::move(path)), ++helixOutlines;
                }
            }
            outlineSeconds += std::chrono::duration<double>(std::chrono::steady_clock::now() - t2).count();
        }
        // The round faces' own outlines, exact (2026-11-27): a sphere's or a cylinder's side seen from anywhere has
        // its outline on no edge.
        std::vector<lite::Outline> outlines;
        std::size_t roundCount = 0;
        for (const BodyId b : bodies) {
            if (!m_bodies.count(b) || (face >= 0 && b != bodies.front()))
                continue;
            const auto shape = shapes.find(b);
            for (const RoundFace &f : roundFaces(*topoOf(b), face, eps, 4 * size, shape == shapes.end() ? nullptr : &shape->second)) {
                outlinesOf(f, sheet, tol, outlines);
                ++roundCount;
            }
        }
        int free = 0;
        const auto t3 = std::chrono::steady_clock::now();
        loops = lite::snapLoops(rings, edges, closed, eps, tol, 4 * size, &free, outlines, &exactPieces, &paths);
        snapSeconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - t3).count();
        std::size_t pieces = 0;
        for (const auto &l : loops)
            pieces += l.size();
        std::fprintf(stderr, "lite: Project from Lite's own corners: %s, %zu outlines, %zu pieces, %zu round faces read, %zu of %zu edges exact (%zu on screw surfaces), %zu screw-surface outlines, %d runs along no edge or outline, %.3f s (screw edges %.3f s, outlines %.3f s, joining %.3f s)\n",
                     face < 0 ? "the whole model" : "one face", loops.size(), pieces, roundCount, exactEdges, edges.size(), helixEdges, helixOutlines, free,
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), edgeSeconds, outlineSeconds, snapSeconds);
        if (loops.empty()) {
            why = kNoExact;
            return false;
        }
        return true;
    }
    bool ownPart(BodyId body, char kind, int index, const Placement &plane, std::vector<FlatPiece> &pieces, std::string &why) const {
        if (!m_bodies.count(body)) {
            why = "that body is gone";
            return false;
        }
        const auto topo = topoOf(body);
        const manifold::mat3x4 sheet = toSheet(plane);
        const auto flat = [&](std::uint64_t v) {
            const manifold::vec3 p = sheet * manifold::vec4(topo->pos[v], 1);
            return Point2{p.x, p.y};
        };
        if (kind == 'p') {
            if (index < 0 || std::size_t(index) >= topo->points.size()) {
                why = "that corner is gone";
                return false;
            }
            FlatPiece f;
            f.kind = FlatPiece::Point;
            const manifold::vec3 p = sheet * manifold::vec4(topo->at(topo->points[std::size_t(index)]), 1);   // its true place
            f.a = Point2{p.x, p.y};
            pieces.push_back(f);
            return true;
        }
        if (index < 0 || std::size_t(index) >= topo->edges.size()) {
            why = "that edge is gone";
            return false;
        }
        // Its exact curve first (curve marks, flatOfCurve); its corners only when it has none.
        {
            ExactShape shape;
            if (exactShape(body, shape)) {
                const std::vector<FlatPiece> exact = exactEdgePieces(*topo, shape, std::size_t(index), plane);
                if (!exact.empty()) {
                    pieces.insert(pieces.end(), exact.begin(), exact.end());
                    return true;
                }
            }
        }
        const auto &chain = topo->edges[std::size_t(index)];
        std::vector<Point2> pts;
        for (const std::uint64_t v : chain)
            pts.push_back(flat(v));
        const bool closed = chain.size() > 2 && chain.front() == chain.back();
        const double size = ownSize({body});
        int smooth = 0;
        // A curve that is no line or circle (a thread's helix): a spline through Lite's own corners, which lie on it
        // (2026-11-26; was the triangle way's spline through 24 of them, which cut straight across a thread's turns).
        std::vector<FlatPiece> made = lite::flatPieces(std::move(pts), closed, std::max(1e-6, size * 1e-9), 4 * size, &smooth,
                                                       std::max(0.012, size / 25000));
        if (smooth > 0 && std::none_of(made.begin(), made.end(), [](const FlatPiece &f) { return f.kind == FlatPiece::Spline; })) {
            std::fprintf(stderr, "lite: Project: edge %d of body %llu is a curve no line, arc, circle or spline fit, drawn points used\n",
                         index, (unsigned long long)body);
            why = kNoExact;
            return false;
        }
        pieces.insert(pieces.end(), made.begin(), made.end());
        return true;
    }

    // A body's exact solid read by the Heavy engine and drawn as it draws it (for matching), held for the next click:
    // the newest always, more while under a budget (a box of edges asks once an edge). Under m_copyLock.
    struct ExactCopy {
        std::shared_ptr<const std::string> bytes;
        BodyId id = 0;
        Mesh mesh;
    };
    std::shared_ptr<const ExactCopy> exactCopy(BodyId body) const {
        const auto exact = m_exact.find(body);
        if (exact == m_exact.end() || !m_bodies.count(body))
            return nullptr;
        for (auto it = m_copies.begin(); it != m_copies.end(); ++it)
            if ((*it)->bytes == exact->second) {
                auto found = *it;
                m_copies.erase(it);
                m_copies.insert(m_copies.begin(), found);
                return found;
            }
        const auto t0 = std::chrono::steady_clock::now();
        if (!m_heavy)
            m_heavy = makeHeavyEngine();
        auto made = std::make_shared<ExactCopy>();
        made->bytes = exact->second;
        made->id = m_heavy->loadBody(*exact->second);
        if (!made->id) {
            std::fprintf(stderr, "lite: Project: body %llu's exact solid doesn't read, its triangles used\n", (unsigned long long)body);
            return nullptr;
        }
        made->mesh = m_heavy->mesh(made->id);
        std::fprintf(stderr, "lite: Project: exact solid of body %llu read, %zu faces, %zu edges, %.3f s\n", (unsigned long long)body,
                     std::size_t(made->mesh.faceCount), made->mesh.edges.size(),
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        m_copies.insert(m_copies.begin(), made);
        return made;
    }
    // Held: the newest (if its body is still here and it's under the budget), then others while all are under it.
    void trimCopies() const {
        constexpr std::size_t kBudget = 300000;      // drawn triangles held, all solids together
        std::size_t held = 0, keep = 0;
        for (; keep < m_copies.size(); ++keep) {
            const auto &c = m_copies[keep];
            const bool owned = std::any_of(m_exact.begin(), m_exact.end(), [&](const auto &e) { return e.second == c->bytes; });
            held += c->mesh.indices.size() / 3;
            if (!owned || held > kBudget)
                break;
        }
        if (keep == m_copies.size())
            return;
        // Let go of the rest (and of any still owned after one that isn't: kept simple, read again if asked).
        for (std::size_t i = keep; i < m_copies.size(); ++i)
            m_heavy->release(m_copies[i]->id);
        m_copies.resize(keep);
        if (m_copies.empty())
            m_heavy.reset();
        giveMemoryBack("Lite's Project on an exact solid");
    }

    BodyId keep(manifold::Manifold m) {
        const BodyId id = ++m_lastId;
        if (lite::curves::checking())   // TrueCurve test switch: every body this engine keeps, checked
            lite::curves::check(m, ("body " + std::to_string(id)).c_str());
        m_bodies.emplace(id, std::move(m));
        return id;
    }
    BodyId keepExact(manifold::Manifold m, std::shared_ptr<const std::string> exact) {
        const BodyId id = keep(std::move(m));
        if (exact && !exact->empty())
            m_exact.emplace(id, std::move(exact));
        return id;
    }
    // A body with the exact solid it came from, handed as it is between engines of this program (shareBody).
    struct Shared {
        manifold::Manifold solid;
        std::shared_ptr<const std::string> exact;
        std::shared_ptr<const LiteSource> source;
    };
    // The bytes a body with a source was saved as -> that source (as the Heavy engine's Sources): a body loaded from
    // them (undo, redo, the Timeline, a reopened file) fits from the file's triangles again. One for the whole program.
    struct LiteSources {
        static std::mutex &lock() { static std::mutex m; return m; }
        static std::unordered_map<std::string, std::shared_ptr<const LiteSource>> &byBytes() {
            static std::unordered_map<std::string, std::shared_ptr<const LiteSource>> m;
            return m;
        }
        static std::unordered_map<std::string, std::weak_ptr<const LiteSource>> &byName() {
            static std::unordered_map<std::string, std::weak_ptr<const LiteSource>> m;
            return m;
        }
        static std::string key(const std::string &bytes) {
            return std::to_string(bytes.size()) + ":" + std::to_string(std::hash<std::string>()(bytes));
        }
        static std::string name(const LiteSource &s) {
            const std::string_view points(reinterpret_cast<const char *>(s.points.data()), s.points.size() * sizeof(double));
            const std::string_view corners(reinterpret_cast<const char *>(s.corners.data()), s.corners.size() * sizeof(std::uint64_t));
            return "lite-" + std::to_string(s.points.size() / 3) + "-" + std::to_string(s.corners.size() / 3) + "-"
                   + std::to_string(std::hash<std::string_view>()(points) ^ (std::hash<std::string_view>()(corners) * 31));
        }
        static void tie(const std::string &bytes, const std::shared_ptr<const LiteSource> &source) {
            const std::lock_guard<std::mutex> hold(lock());
            byBytes()[key(bytes)] = source;
            byName()[name(*source)] = source;
        }
        static std::shared_ptr<const LiteSource> of(const std::string &bytes) {
            const std::lock_guard<std::mutex> hold(lock());
            const auto found = byBytes().find(key(bytes));
            return found == byBytes().end() ? nullptr : found->second;
        }
        static std::shared_ptr<const LiteSource> named(const std::string &source) {
            const std::lock_guard<std::mutex> hold(lock());
            const auto found = byName().find(source);
            return found == byName().end() ? nullptr : found->second.lock();
        }
    };

    // The bodies by id; one parked on disk (parkOnDisk, the memory stop's OK: kept for Undo, Redo or the Timeline and
    // not shown) is read back the first time anything asks for it, under the same id, as the Heavy engine's BodyStore
    // (2026-12-11, owner: item 5 of the engine gap list, for low-memory machines). Its file holds the body as Save
    // writes it (saveBody: triangles, faces, curve marks and its exact solid), read back by loadOwn.
    class BodyStore {
    public:
        using Map = std::unordered_map<BodyId, manifold::Manifold>;
        explicit BodyStore(LiteEngine *owner) : m_owner(owner) {}
        Map::iterator find(BodyId id) const { back(id); return m_live.find(id); }
        Map::iterator end() const { return m_live.end(); }
        std::size_t count(BodyId id) const { return m_live.count(id) || m_onDisk.count(id); }
        manifold::Manifold &at(BodyId id) const {
            back(id);
            return m_live.at(id);
        }
        std::pair<Map::iterator, bool> emplace(BodyId id, manifold::Manifold m) { return m_live.emplace(id, std::move(m)); }
        void erase(BodyId id) {
            m_live.erase(id);
            if (const auto f = m_onDisk.find(id); f != m_onDisk.end()) {
                std::remove(f->second.c_str());
                m_onDisk.erase(f);
            }
        }
        bool park(BodyId id, const std::string &path) {
            if (!m_live.count(id))
                return false;
            m_live.erase(id);
            m_onDisk[id] = path;
            return true;
        }
        std::size_t live() const { return m_live.size(); }
        const Map &all() const { return m_live; }
        std::size_t onDisk() const { return m_onDisk.size(); }
        bool onDisk(BodyId id) const { return m_onDisk.count(id) > 0; }
    private:
        void back(BodyId id) const {
            if (m_live.count(id))
                return;
            const std::lock_guard<std::mutex> lock(m_reading);
            const auto f = m_onDisk.find(id);
            if (f == m_onDisk.end() || m_live.count(id))
                return;
            std::ifstream in(f->second, std::ios::binary);
            const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
            // Read as a saved body (a new id for a moment), then put under its own id again, its exact solid too.
            const BodyId made = bytes.empty() ? 0 : m_owner->loadOwn(bytes);
            if (!made) {
                std::fprintf(stderr, "memory: a body parked on disk couldn't be read back (%s)\n", f->second.c_str());
                return;
            }
            auto node = m_live.extract(made);
            node.key() = id;
            m_live.insert(std::move(node));
            if (auto exact = m_owner->m_exact.extract(made); !exact.empty()) {
                exact.key() = id;
                m_owner->m_exact.insert(std::move(exact));
            }
            std::remove(f->second.c_str());
            m_onDisk.erase(f);
            std::fprintf(stderr, "memory: body %llu read back from disk\n", (unsigned long long)id);
        }
        LiteEngine *m_owner;
        mutable Map m_live;
        mutable std::unordered_map<BodyId, std::string> m_onDisk;
        mutable std::mutex m_reading;
    };
    BodyStore m_bodies{this};
    // Thread: holes read (readSite) for the one body last asked about, and the instant preview's inserts, one a size.
    mutable std::mutex m_siteLock;
    mutable BodyId m_siteBody = 0;
    mutable std::map<std::pair<int, bool>, std::pair<bool, ThreadSite>> m_sites;
    ThreadInsertCache m_threadInserts;
    // exactOf (engine.h): the exact solid a body was opened or imported from, while it is that body (a body made from
    // it by any tool is a new body, with none). Shared: copies of the body hand the same bytes on.
    std::unordered_map<BodyId, std::shared_ptr<const std::string>> m_exact;
    // The triangles an imported mesh came in as (the file's own, in its order), while the body is that import's.
    std::unordered_map<BodyId, std::shared_ptr<const LiteSource>> m_imported;
    // The last threaded body and what it was made from (thread: Done takes the previewed body).
    std::string m_lastThreadKey;
    manifold::Manifold m_lastThread;
    std::string m_why;
    // Each Revolve's axis (point, direction), by the shape ID its triangles carry (revolveOn, ownOutlines).
    mutable std::mutex m_axisLock;
    std::unordered_map<std::uint32_t, std::pair<manifold::vec3, manifold::vec3>> m_turnAxis;
    mutable std::mutex m_topoLock;
    mutable std::mutex m_volumeLock;
    mutable std::map<BodyId, std::pair<std::size_t, double>> m_volumes;   // body: its triangle count then, its true volume
    mutable std::vector<std::pair<BodyId, std::shared_ptr<const lite::Topo>>> m_topo;   // newest first
    BodyId m_lastId = 0;
    // Project's exact solids (exactCopy): the Heavy engine that reads them, made at the first and let go with the last.
    mutable std::mutex m_copyLock;
    mutable std::unique_ptr<GeometryEngine> m_heavy;
    mutable std::vector<std::shared_ptr<const ExactCopy>> m_copies;   // newest first
};

// Exact faces and edges (ExactShape, 2026-11-27) from the curve marks (TrueCurve): a face is its triangles' one
// surface (Other when they have none, or more than one: the 20 degree rule can join a flat side and the round it runs
// into), an edge the exact curve its two faces' surfaces meet in (litecurves curveBetween). Topo keeps the engine's
// triangle order, so mark k is triangle k's.
bool LiteEngine::exactShape(BodyId body, ExactShape &out) const {
    const auto found = m_bodies.find(body);
    if (found == m_bodies.end())
        return false;
    out = ExactShape{};
    const auto topo = topoOf(body);
    const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
    if (marks.size() != topo->face.size())
        return false;
    const double tol = 1e-9 * std::max(1.0, topo->size);
    std::vector<int> faceMark(topo->faceCount, -1);   // a triangle carrying the face's one surface; -2 none or several
    std::vector<char> unmarked(topo->faceCount, 0);   // the face has a triangle with no mark
    for (std::size_t k = 0; k < marks.size(); ++k) {
        int &m = faceMark[topo->face[k]];
        if (marks[k].kind == lite::curves::Surface::Unknown)
            unmarked[topo->face[k]] = 1;
        else if (m == -1)
            m = int(k);
        else if (m >= 0 && !marks[std::size_t(m)].same(marks[k], tol))
            m = -2;
    }
    // A face whose other triangles all carry one surface, and whose unmarked ones lie on it too, every corner, is on
    // that surface (2026-12-28: a fillet tool marks only its round; where its far side lay in the model's flat top,
    // the cut kept the tool's copy of a few triangles there, on the plane but with no mark, and the speaker's export
    // fell back to the Heavy engine). A triangle off it, by more than a millionth of a millimetre, leaves the face
    // unknown, as before: never guessed.
    {
        const double onTol = std::max(1e-6, 1e-8 * topo->size);
        std::vector<char> off(topo->faceCount, 0);
        for (std::size_t k = 0; k < marks.size(); ++k) {
            const std::uint32_t f = topo->face[k];
            if (!unmarked[f] || faceMark[f] < 0 || off[f] || marks[k].kind != lite::curves::Surface::Unknown)
                continue;
            const lite::curves::Surface &s = marks[std::size_t(faceMark[f])];
            for (int j = 0; j < 3 && !off[f]; ++j)
                off[f] = s.off(topo->pos[topo->tri[3 * k + std::size_t(j)]]) > onTol;
        }
        int healed = 0, said = 0;
        for (std::uint32_t f = 0; f < topo->faceCount; ++f)
            if (unmarked[f]) {
                if (faceMark[f] >= 0 && !off[f]) {
                    ++healed;
                    continue;
                }
                if (said++ < 4) {   // why not: no marked triangle, or how far off its surface the unmarked ones lie
                    double worst = 0;
                    if (faceMark[f] >= 0)
                        for (std::size_t k = 0; k < marks.size(); ++k)
                            if (topo->face[k] == f && marks[k].kind == lite::curves::Surface::Unknown)
                                for (int j = 0; j < 3; ++j)
                                    worst = std::max(worst, marks[std::size_t(faceMark[f])].off(topo->pos[topo->tri[3 * k + std::size_t(j)]]));
                    std::fprintf(stderr, "lite: exact shape of body %llu: face %u stays unknown: %s %.3g mm\n", (unsigned long long)body, f,
                                 faceMark[f] == -1 ? "no triangle of it is marked" : faceMark[f] == -2 ? "two surfaces in it" : "unmarked triangles off its surface by",
                                 worst);
                }
                faceMark[f] = -2;
            }
        if (healed)
            std::fprintf(stderr, "lite: exact shape of body %llu: %d face(s) with unmarked triangles that lie on the face's one surface: that surface\n",
                         (unsigned long long)body, healed);
    }
    out.faces.resize(topo->faceCount);
    {   // never silent (hammer test 2026-12-07): faces left without one surface, why, and where the first is
        int unknown = 0, mixed = 0, firstK = -1;
        std::vector<int> why(topo->faceCount, 0);   // 1 an unmarked triangle, 2 two different marks
        std::vector<int> seen(topo->faceCount, -1);
        for (std::size_t k = 0; k < marks.size(); ++k) {
            const std::uint32_t f = topo->face[k];
            if (faceMark[f] != -2)
                continue;
            if (marks[k].kind == lite::curves::Surface::Unknown)
                why[f] |= 1;
            else if (seen[f] >= 0 && !marks[std::size_t(seen[f])].same(marks[k], tol))
                why[f] |= 2;
            else if (seen[f] < 0)
                seen[f] = int(k);
            if (firstK < 0)
                firstK = int(k);
        }
        std::map<std::string, int> pairs;   // which kinds were mixed
        for (std::size_t k = 0; k < marks.size(); ++k) {
            const std::uint32_t f = topo->face[k];
            if ((why[f] & 2) && seen[f] >= 0 && !marks[std::size_t(seen[f])].same(marks[k], tol)) {
                const int a = int(marks[std::size_t(seen[f])].kind), b = int(marks[k].kind);
                ++pairs[std::to_string(std::min(a, b)) + "/" + std::to_string(std::max(a, b))];
                if (!(why[f] & 4)) {   // the first two that differ on this face, in full (hammer test 2026-12-07)
                    const auto &x = marks[std::size_t(seen[f])], &y = marks[k];
                    std::fprintf(stderr, "lite: face %u's two surfaces: kind %d c (%.9f %.9f %.9f) d (%.12f %.12f %.12f) r %.9f lead %.6f; "
                                         "kind %d c (%.9f %.9f %.9f) d (%.12f %.12f %.12f) r %.9f lead %.6f\n", f, a, x.c.x, x.c.y, x.c.z,
                                 x.d.x, x.d.y, x.d.z, x.r, x.lead, b, y.c.x, y.c.y, y.c.z, y.d.x, y.d.y, y.d.z, y.r, y.lead);
                }
                why[f] |= 4;
            }
        }
        for (std::uint32_t f = 0; f < topo->faceCount; ++f)
            unknown += (why[f] & 1) != 0, mixed += (why[f] & 2) != 0;
        if (unknown + mixed > 0) {
            std::string kinds;
            for (const auto &[k, n] : pairs)
                kinds += " " + k + "x" + std::to_string(n);
            // the unmarked triangles by the shape they came from: how many, and the box round them
            std::map<std::uint32_t, std::pair<int, std::array<double, 6>>> bySource;
            for (std::size_t k = 0; k < marks.size(); ++k)
                if (marks[k].kind == lite::curves::Surface::Unknown) {
                    auto &[n, b] = bySource.try_emplace(topo->source[k], 0, std::array<double, 6>{1e9, 1e9, 1e9, -1e9, -1e9, -1e9}).first->second;
                    ++n;
                    for (int c = 0; c < 3; ++c) {
                        const manifold::vec3 q = topo->pos[topo->tri[3 * k + std::size_t(c)]];
                        b[0] = std::min(b[0], q.x), b[1] = std::min(b[1], q.y), b[2] = std::min(b[2], q.z);
                        b[3] = std::max(b[3], q.x), b[4] = std::max(b[4], q.y), b[5] = std::max(b[5], q.z);
                    }
                }
            for (const auto &[src, nb] : bySource) {
                char b[200];
                std::snprintf(b, sizeof b, " [shape %u: %d triangles in (%.2f %.2f %.2f)-(%.2f %.2f %.2f)%s]", src, nb.first, nb.second[0],
                              nb.second[1], nb.second[2], nb.second[3], nb.second[4], nb.second[5],
                              lite::isFaceted(src) ? " faceted" : "");
                kinds += b;
            }
            const manifold::vec3 at = topo->pos[topo->tri[3 * std::size_t(firstK)]];
            std::fprintf(stderr, "lite: exact shape of body %llu: %d face(s) with an unmarked triangle, %d with two different surfaces "
                                 "(kind pairs, triangles:%s); first near (%.3f %.3f %.3f)\n",
                         (unsigned long long)body, unknown, mixed, kinds.c_str(), at.x, at.y, at.z);
        }
    }
    std::map<std::string, int> beyond;   // faces past a torus, by Lite's own kind (for the log)
    for (std::uint32_t f = 0; f < topo->faceCount; ++f) {
        if (faceMark[f] < 0) {
            ++beyond["no one surface"];
            continue;
        }
        const std::size_t k = std::size_t(faceMark[f]);
        out.faces[f] = lite::curves::exact(marks[k]);
        if (out.faces[f].kind > ExactSurface::Torus && !(out.faces[f].kind == ExactSurface::Helical && out.faces[f].prof.size() == 2))
            ++beyond[marks[k].name()];
        if (out.faces[f].kind == ExactSurface::Plane) {   // its normal out of the body, as the triangle's
            const double dot = out.faces[f].d[0] * topo->normal[k].x + out.faces[f].d[1] * topo->normal[k].y + out.faces[f].d[2] * topo->normal[k].z;
            if (dot < 0)
                for (double &x : out.faces[f].d)
                    x = -x;
        }
    }
    // A screw face's own points (2026-12-28): how far round and out it runs, for the STEP writer (at most 2000, spread
    // over the face; its corners among them, each once).
    {
        std::vector<std::vector<std::uint64_t>> verts(topo->faceCount);
        for (std::size_t k = 0; k < marks.size(); ++k) {
            const std::uint32_t f = topo->face[k];
            if (out.faces[f].kind == ExactSurface::Helical && out.faces[f].prof.size() == 2)
                for (int j = 0; j < 3; ++j)
                    verts[f].push_back(topo->tri[3 * k + std::size_t(j)]);
        }
        // A thread's crest or root (2026-12-28): a cylinder strip winding round its thread's axis more than once. On a
        // cylinder (its angle repeating every turn) such a face lies over itself, and the STEP file's measures and
        // readers go wrong (an M8 peg's crest 71.50 mm2 read as 71.97); as the Heavy engine's own thread is made, it
        // goes as a screw surface too: its section the straight line along the axis at its radius, unwound by its
        // thread's lead (the face's own points all at one place along that lead, spread over more than one turn).
        std::vector<std::uint32_t> screws;
        for (std::uint32_t f = 0; f < topo->faceCount; ++f)
            if (out.faces[f].kind == ExactSurface::Helical && out.faces[f].prof.size() == 2)
                screws.push_back(f);
        if (!screws.empty()) {
            for (std::size_t k = 0; k < marks.size(); ++k) {
                const std::uint32_t f = topo->face[k];
                if (out.faces[f].kind == ExactSurface::Cylinder)
                    for (int j = 0; j < 3; ++j)
                        verts[f].push_back(topo->tri[3 * k + std::size_t(j)]);
            }
            for (std::uint32_t f = 0; f < topo->faceCount; ++f) {
                if (out.faces[f].kind != ExactSurface::Cylinder || verts[f].empty())
                    continue;
                std::vector<std::uint64_t> &v = verts[f];
                std::sort(v.begin(), v.end());
                v.erase(std::unique(v.begin(), v.end()), v.end());
                const ExactSurface cyl = out.faces[f];
                for (const std::uint32_t sf : screws) {
                    const ExactSurface &sc = out.faces[sf];
                    const manifold::vec3 d(sc.d[0], sc.d[1], sc.d[2]), e(sc.e[0], sc.e[1], sc.e[2]), g = manifold::la::cross(d, e);
                    const manifold::vec3 cd(cyl.d[0], cyl.d[1], cyl.d[2]), w0 = manifold::vec3(cyl.c[0], cyl.c[1], cyl.c[2]) - manifold::vec3(sc.c[0], sc.c[1], sc.c[2]);
                    if (std::abs(std::abs(manifold::la::dot(cd, d)) - 1) > 1e-9 ||
                        manifold::la::length(w0 - d * manifold::la::dot(w0, d)) > 1e-6 * std::max(1.0, topo->size))
                        continue;   // not round its axis
                    const double lead = sc.hand * sc.lead;
                    double zFirst = 0, zLo = 1e300, zHi = -1e300, hLo = 1e300, hHi = -1e300;
                    for (std::size_t i = 0; i < v.size(); ++i) {
                        const manifold::vec3 p = topo->at(v[i]) - manifold::vec3(sc.c[0], sc.c[1], sc.c[2]);
                        const double h = manifold::la::dot(p, d), angle = std::atan2(manifold::la::dot(p, g), manifold::la::dot(p, e));
                        double z = h - lead * angle / (2 * M_PI);
                        if (i == 0)
                            zFirst = z;
                        z -= sc.lead * std::round((z - zFirst) / sc.lead);
                        zLo = std::min(zLo, z), zHi = std::max(zHi, z), hLo = std::min(hLo, h), hHi = std::max(hHi, h);
                    }
                    if (!(zHi - zLo < 0.9 * sc.lead) || !(hHi - hLo > 1.05 * sc.lead))
                        continue;   // not one strip along the thread, or not past one turn
                    ExactSurface strip = sc;
                    strip.prof = {{cyl.r, (zLo + zHi) / 2}, {cyl.r, (zLo + zHi) / 2 + 1}};
                    strip.pts.clear();
                    const std::size_t every = std::max<std::size_t>(1, (v.size() + 1999) / 2000);
                    for (std::size_t i = 0; i < v.size(); i += every) {
                        const manifold::vec3 q = topo->at(v[i]);
                        strip.pts.push_back({q.x, q.y, q.z, 0, 0, 0});
                    }
                    out.faces[f] = strip;
                    v.clear();
                    break;
                }
                v.clear();
            }
        }
        for (std::uint32_t f = 0; f < topo->faceCount; ++f) {
            std::vector<std::uint64_t> &v = verts[f];
            if (v.empty() || !out.faces[f].pts.empty())
                continue;
            std::sort(v.begin(), v.end());
            v.erase(std::unique(v.begin(), v.end()), v.end());
            const std::size_t every = std::max<std::size_t>(1, (v.size() + 1999) / 2000);
            for (std::size_t i = 0; i < v.size(); i += every) {
                const manifold::vec3 q = topo->at(v[i]);
                out.faces[f].pts.push_back({q.x, q.y, q.z, 0, 0, 0});
            }
        }
    }
    if (!beyond.empty()) {
        std::string said;
        for (const auto &[kind, n] : beyond)
            said += " " + kind + " x" + std::to_string(n);
        std::fprintf(stderr, "lite: exact: body %llu: faces not plane to torus, by Lite's kind:%s\n", (unsigned long long)body, said.c_str());
    }
    std::unordered_map<std::uint64_t, int> cornerOf;   // a corner's vertex -> its number in out.corners
    std::vector<bool> trueCorner;                     // out.corners[k] is a true corner (Topo::corner)
    for (const auto &chain : topo->edges) {
        ExactCurve e;
        // How it joins the rest (2026-12-03): the faces of the triangles either side, and its end vertices' corners
        // (each the true corner where one is known). Its ends a and b there too, whatever its kind.
        if (chain.size() >= 2) {
            std::vector<int> on;
            for (const std::size_t k : topo->trianglesOn(chain[0], chain[1]))
                if (std::find(on.begin(), on.end(), int(topo->face[k])) == on.end())
                    on.push_back(int(topo->face[k]));
            std::sort(on.begin(), on.end());
            for (std::size_t k = 0; k < 2 && k < on.size(); ++k)
                e.faces[k] = on[k];
            e.closed = chain.front() == chain.back();
            for (int end = 0; end < 2; ++end) {
                const std::uint64_t v = end ? chain.back() : chain.front();
                const manifold::vec3 p = topo->at(v);
                double *put = end ? e.b : e.a;
                put[0] = p.x, put[1] = p.y, put[2] = p.z;
                if (e.closed)
                    continue;
                auto [it, fresh] = cornerOf.emplace(v, int(out.corners.size()));
                if (fresh) {
                    // Two of the triangles' points the true corners put on one spot (a thread's end on the top face:
                    // Heavy's one corner of four edges, here two points of two) are that one corner.
                    int same = -1;
                    if (topo->corner.count(v))
                        for (std::size_t k = 0; k < trueCorner.size() && same < 0; ++k)
                            if (trueCorner[k] && manifold::la::length(manifold::vec3(out.corners[k][0], out.corners[k][1], out.corners[k][2]) - p) <= tol)
                                same = int(k);
                    if (same >= 0) {
                        it->second = same;
                    } else {
                        out.corners.push_back({p.x, p.y, p.z});
                        trueCorner.push_back(topo->corner.count(v) > 0);
                    }
                }
                e.corners[end] = it->second;
            }
        }
        if (chain.size() >= 2) {
            const std::vector<std::size_t> sides = topo->trianglesOn(chain[0], chain[1]);
            if (sides.size() == 2) {
                const lite::curves::Surface &s1 = marks[sides[0]], &s2 = marks[sides[1]];
                // The same two surfaces all along it: an edge running from one pair to another (Lite's faces can
                // join a flat side to the round it runs into) is no one curve, so Other, never a wrong one.
                const auto ours = [&](const lite::curves::Surface &s) { return s.same(s1, tol) || s.same(s2, tol); };
                bool one = true;
                for (std::size_t i = 1; one && i + 1 < chain.size(); ++i) {
                    const std::vector<std::size_t> here = topo->trianglesOn(chain[i], chain[i + 1]);
                    one = here.size() == 2 && ours(marks[here[0]]) && ours(marks[here[1]])
                       && !marks[here[0]].same(marks[here[1]], tol);
                }
                std::vector<manifold::vec3> pts;
                pts.reserve(chain.size());
                for (const std::uint64_t v : chain)
                    pts.push_back(topo->pos[v]);
                if (one) {   // its curve; how it joins the rest kept
                    const ExactCurve joins = e;
                    e = lite::curves::curveBetween(s1, s2, pts);
                    std::copy(joins.faces, joins.faces + 2, e.faces);
                    std::copy(joins.corners, joins.corners + 2, e.corners);
                    if (e.kind == ExactCurve::Other) {
                        std::copy(joins.a, joins.a + 3, e.a), std::copy(joins.b, joins.b + 3, e.b);
                        e.closed = joins.closed;
                    }
                }
                // Its ends exactly: where the curve meets the third surface at each end's corner.
                if (e.kind != ExactCurve::Other && !e.closed)
                    for (int end = 0; end < 2; ++end) {
                        const std::uint64_t v = end ? chain.back() : chain.front();
                        if (const auto known = topo->corner.find(v); known != topo->corner.end()) {   // its true corner
                            double *put = end ? e.b : e.a;
                            put[0] = known->second.x, put[1] = known->second.y, put[2] = known->second.z;
                            continue;
                        }
                        const manifold::vec3 near = topo->pos[v];
                        double window = 2 * manifold::la::length(topo->pos[end ? chain[chain.size() - 2] : chain[1]] - near);
                        // Among flats only, as far as the Heavy engine moves a corner (meshsolid meetingPoint's reach,
                        // 2026-12-04): ten times its gap to them. Facets a hair apart in angle (a fine mesh's dome top)
                        // meet well off the corner, and Heavy keeps it.
                        {
                            bool flats = true;
                            double gap = 0;
                            for (const std::size_t k : topo->trianglesAt(v)) {
                                flats = flats && marks[k].kind == lite::curves::Surface::Plane;
                                gap = std::max(gap, marks[k].off(near));
                            }
                            if (flats)
                                window = std::min(window, std::max(10 * gap, 1e-6));
                        }
                        double *put = end ? e.b : e.a;
                        double bestMove = INFINITY;
                        for (const std::size_t k : topo->trianglesAt(v)) {
                            const lite::curves::Surface &third = marks[k];
                            manifold::vec3 at;
                            if (ours(third) || !lite::curves::meetOn(e, third, near, window, at))
                                continue;
                            if (const double move = manifold::la::length(at - near); move < bestMove) {
                                bestMove = move;
                                put[0] = at.x, put[1] = at.y, put[2] = at.z;
                            }
                        }
                        if (bestMove < INFINITY && e.corners[end] >= 0)   // the corner there is this true end
                            out.corners[std::size_t(e.corners[end])] = {put[0], put[1], put[2]};
                    }
            }
        }
        out.edges.push_back(e);
    }
    return true;
}

// The drawn edges on their true curves (owner, 2026-12-02: Lite's edges as Heavy's; the triangles' own lines strayed
// 0.02-0.06 mm on a thread's rims and the chamfer's circles): a line or circle (curveBetween) drawn from its true end
// to its true end, at most kDrawSag off it; a thread's edge (on a screw surface) worked out on both surfaces
// (curves::edgeExact). Any other edge keeps its triangles' line, from its true corner to its true corner (meshOf).
void LiteEngine::trueEdges(BodyId body, const manifold::Manifold &solid, const lite::Topo &topo, Mesh &out) const {
    ExactShape shape;
    if (topo.edges.empty() || !exactShape(body, shape) || shape.edges.size() != topo.edges.size())
        return;
    const auto started = std::chrono::steady_clock::now();
    const std::vector<lite::curves::Surface> marks = marksOf(solid, topo);
    const bool marked = marks.size() == topo.face.size();
    const double onTol = 1e-7 * std::max(1.0, topo.size), sag = std::max(1e-3, 1e-6 * topo.size);
    std::size_t circles = 0, lines = 0, screws = 0, failed = 0;
    using manifold::vec3;
    namespace la = manifold::la;
    const auto V = [](const double *x) { return vec3(x[0], x[1], x[2]); };
    for (std::size_t e = 0; e < topo.edges.size(); ++e) {
        const auto &chain = topo.edges[e];
        if (chain.size() < 2)
            continue;
        const ExactCurve &c = shape.edges[e];
        std::vector<vec3> pts;
        if (c.kind == ExactCurve::Line) {
            pts = {c.closed ? topo.at(chain.front()) : V(c.a), c.closed ? topo.at(chain.back()) : V(c.b)};
            // Ends off its corners (2026-12-04): two faces a hair apart in angle (a fine mesh's facets) meet in a line
            // that can run far from the edge; drawn straight between its corners, as the Heavy engine builds it.
            if (la::length(pts.front() - topo.at(chain.front())) > 1e-6 * std::max(1.0, topo.size)
                || la::length(pts.back() - topo.at(chain.back())) > 1e-6 * std::max(1.0, topo.size))
                pts = {topo.at(chain.front()), topo.at(chain.back())};
            ++lines;
        } else if (c.kind == ExactCurve::Circle && c.r > 0) {
            const vec3 centre = V(c.c), axis = la::normalize(V(c.d));
            const vec3 a = c.closed ? topo.pos[chain.front()] : V(c.a), b = c.closed ? a : V(c.b);
            vec3 u = a - centre;
            u = la::normalize(u - axis * la::dot(u, axis));
            const vec3 w = la::cross(axis, u);
            const auto angle = [&](const vec3 &p) {
                const vec3 q = p - centre;
                double t = std::atan2(la::dot(q, w), la::dot(q, u));
                return t < 0 ? t + 2 * M_PI : t;
            };
            double span = 2 * M_PI;
            if (!c.closed) {
                // Which way round: the way through the chain's middle.
                const vec3 mid = chain.size() > 2 ? topo.pos[chain[chain.size() / 2]] : (topo.pos[chain[0]] + topo.pos[chain[1]]) / 2.0;
                const double tb = angle(b), tm = angle(mid);
                span = tm <= tb ? tb : tb - 2 * M_PI;
            }
            const double stepAngle = 2 * std::acos(std::max(-1.0, 1 - sag / c.r));
            const int n = std::max(2, int(std::ceil(std::abs(span) / std::max(stepAngle, 1e-4))));
            pts.reserve(std::size_t(n) + 1);
            for (int i = 0; i <= n; ++i) {
                const double t = span * i / n;
                pts.push_back(centre + (u * std::cos(t) + w * std::sin(t)) * c.r);
            }
            if (!c.closed)
                pts.front() = a, pts.back() = b;
            ++circles;
        } else if (marked) {
            const std::vector<std::size_t> sides = topo.trianglesOn(chain[0], chain[1]);
            if (sides.size() != 2)
                continue;
            const lite::curves::Surface &s1 = marks[sides[0]], &s2 = marks[sides[1]];
            // An edge on a screw surface, or on a sketch curve's swept or turned surface (an ellipse's or a spline's;
            // 2026-12-02): worked out on its two true surfaces, end to end.
            const auto curveKind = [](const lite::curves::Surface &m) {
                return m.kind == lite::curves::Surface::Helix || m.kind == lite::curves::Surface::Extrusion || m.kind == lite::curves::Surface::Revolution
                       || m.kind == lite::curves::Surface::Swept;
            };
            if ((!curveKind(s1) && !curveKind(s2)) || s1.same(s2, onTol))
                continue;
            pts = edgeOnSurfaces(topo, marks, e, onTol);
            if (pts.empty()) {
                if (lite::curves::checking() && failed < 6)
                    std::fprintf(stderr, "drawing: edge %zu between %s and %s (%zu points from %.6g,%.6g,%.6g) not worked out\n", e, s1.name(), s2.name(),
                                 chain.size(), topo.at(chain.front()).x, topo.at(chain.front()).y, topo.at(chain.front()).z);
                ++failed;
                continue;
            }
            ++screws;
        } else {
            continue;
        }
        std::vector<float> &drawn = out.edges[e];
        drawn.clear();
        drawn.reserve(pts.size() * 3);
        for (const vec3 &p : pts)
            for (int k = 0; k < 3; ++k)
                drawn.push_back(float(p[k]));
    }
    out.edgeLines.clear();
    for (const auto &drawn : out.edges)
        for (std::size_t i = 3; i + 2 < drawn.size(); i += 3)
            out.edgeLines.insert(out.edgeLines.end(), {drawn[i - 3], drawn[i - 2], drawn[i - 1], drawn[i], drawn[i + 1], drawn[i + 2]});
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    std::fprintf(stderr, "drawing: body %llu: %zu of %zu edges drawn on their true curve (%zu circles, %zu lines, %zu thread or sketch-curve edges)%s, %.1f ms\n",
                 static_cast<unsigned long long>(body), circles + lines + screws, topo.edges.size(), circles, lines, screws,
                 failed ? (", " + std::to_string(failed) + " thread edge(s) couldn't be worked out, drawn by their triangles").c_str() : "", ms);
}

Mesh LiteEngine::mesh(BodyId body) const {
    const auto found = m_bodies.find(body);
    if (found == m_bodies.end())   // a body this engine doesn't have: nothing to draw (never a closed app)
        return {};
    const auto topo = topoOf(body);
    Mesh out = lite::meshOf(*topo);
    trueEdges(body, found->second, *topo, out);
    // Blend corners drawn with their true surface's normal at each corner, as Heavy draws them (2026-12-10): the
    // surface bends tightly where two bevels would meet, and flat triangles showed that bend as a saw-tooth. Blend
    // faces only; every other face is drawn as before.
    {
        bool any = false;
        std::unordered_set<std::uint32_t> seen;
        for (const std::uint32_t src : topo->source)
            if (seen.insert(src).second && lite::curves::hasBlend(src)) {
                any = true;
                break;
            }
        if (any) {
            const std::vector<lite::curves::Surface> marks = marksOf(found->second, *topo);
            const std::size_t nt = std::min(marks.size(), out.normals.size() / 9);
            for (std::size_t k = 0; k < nt; ++k) {
                if (marks[k].kind != lite::curves::Surface::Blend || !marks[k].blend)
                    continue;
                const manifold::vec3 flat = topo->normal[k];
                for (std::size_t c = 0; c < 3; ++c) {
                    const std::size_t v = k * 3 + c;
                    const manifold::vec3 p(out.positions[3 * v], out.positions[3 * v + 1], out.positions[3 * v + 2]);
                    manifold::vec3 n;
                    marks[k].off(p, &n);
                    const double len = manifold::la::length(n);
                    if (!(len > 0))
                        continue;
                    n = n / len;
                    if (manifold::la::dot(n, flat) < 0)
                        n = -n;
                    for (int a = 0; a < 3; ++a)
                        out.normals[3 * v + std::size_t(a)] = float(n[a]);
                }
            }
        }
    }
    if (lite::curves::tinting()) {   // TrueCurve test switch: each triangle's colour from its mark (Topo keeps the order)
        const std::vector<lite::curves::Surface> marks = lite::curves::surfacesOf(found->second);
        const manifold::MeshGL64 gl = found->second.GetMeshGL64();
        std::vector<char> marked(marks.size(), 0);
        for (std::size_t r = 0; r < gl.runOriginalID.size(); ++r)
            if (lite::curves::hasTable(gl.runOriginalID[r]))
                for (std::size_t k = gl.runIndex[r] / 3; k < std::min<std::size_t>(gl.runIndex[r + 1] / 3, marks.size()); ++k)
                    marked[k] = 1;
        out.curveTint.resize(out.indices.size() / 3, 0);
        for (std::size_t k = 0; k < out.curveTint.size() && k < marks.size(); ++k)
            out.curveTint[k] = !marked[k] ? 0 : marks[k].kind == lite::curves::Surface::Unknown ? 3 : marks[k].curved() ? 2 : 1;
    }
    return out;
}

} // namespace

void liteMemoryLimit(long mb) {
    // The collision trees' boxes (about half a solid's memory) kept for the solids tools used last: 1/32 of the
    // memory, 64 to 512 MB (a 4 GB machine: 128 MB, about three threaded 24-hole plates).
    const long budget = std::clamp(mb / 32, 64L, 512L);
    manifold::Manifold::SetColliderBudget(std::size_t(budget) << 20);
    std::fprintf(stderr, "lite: collision boxes kept up to %ld MB (of %ld MB)\n", budget, mb);
}

std::unique_ptr<GeometryEngine> makeLiteEngine() {
    return std::make_unique<LiteEngine>();
}

bool liteImportedTriangles(const std::string &bytes, std::vector<double> &points, std::vector<std::uint64_t> &corners) {
    LiteEngine reader;
    const std::string_view own = withoutExact(bytes);
    if (!startsWith(own, kLiteMagic4) && !startsWith(own, kLiteMagic) && !startsWith(own, kLiteMagic2) && !startsWith(own, kLiteMagic1))
        return false;
    const BodyId body = reader.loadBody(std::string(own));
    if (!body)
        return false;
    const manifold::MeshGL64 m = reader.solidOf(body).GetMeshGL64();
    for (const auto id : m.runOriginalID)
        if (!lite::isFaceted(id))
            return false;
    points.resize(std::size_t(m.NumVert()) * 3);
    for (std::size_t v = 0; v < std::size_t(m.NumVert()); ++v)
        for (std::size_t c = 0; c < 3; ++c)
            points[v * 3 + c] = m.vertProperties[v * m.numProp + c];
    corners.assign(m.triVerts.begin(), m.triVerts.end());
    return !corners.empty();
}

} // namespace omamake
