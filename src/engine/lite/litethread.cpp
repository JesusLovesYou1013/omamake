#include "litethread.h"
#include "engine/lite/litecurves.h"

#include "engine/cores.h"
#include "engine/stop.h"
#include <manifold/polygon.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

#include <tbb/task_arena.h>
#include <mutex>
#include <string>
#include <thread>

namespace omamake::lite {
namespace {

using manifold::Manifold;
using manifold::vec3;

constexpr double kThreadShort = 0.25;   // as the Heavy engine: a thread stopping inside the body ends a quarter pitch short
constexpr int kRound = 96;              // sides a whole circle (as a sketch's circles in Lite)
// Groove steps a turn: 48, or 24 on a low-power machine (owner, 2026-12-11: "go ahead and do number 1", for the 4 GB
// N200: half the triangles, about half the memory a threaded part takes). Its triangles' sag on the radius: 0.0021 r
// at 48, 0.0086 r at 24; the surfaces they're marked with (kStepTol) allow for it. Measured and volume stay on the
// true surfaces.
static int turnSteps() { return omamake::liteLowPower() ? 24 : 48; }
static double stepTol() { return omamake::liteLowPower() ? 1.2e-2 : 3e-3; }

// The window's memory now (MB), for the stage lines (OMAMAKE_THREAD_STAGES).
double residentMb() {
    long pages = 0, resident = 0;
    if (FILE *f = std::fopen("/proc/self/statm", "r")) {
        if (std::fscanf(f, "%ld %ld", &pages, &resident) != 2)
            resident = 0;
        std::fclose(f);
    }
    return double(resident) * 4096 / 1048576;
}
void stage(const char *what, std::chrono::steady_clock::time_point since) {
    static const bool on = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
    if (on)
        std::fprintf(stderr, "thread: Lite stage %s at %.2f s, memory %.0f MB\n", what,
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count(), residentMb());
}

// The smallest of a symmetric 3x3's eigenvectors (Jacobi turns).
vec3 smallestAxis(std::array<std::array<double, 3>, 3> a) {
    std::array<std::array<double, 3>, 3> v{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    for (int sweep = 0; sweep < 50; ++sweep) {
        const double off = std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]);
        if (off < 1e-15)
            break;
        for (int p = 0; p < 2; ++p)
            for (int q = p + 1; q < 3; ++q) {
                if (std::abs(a[p][q]) < 1e-18)
                    continue;
                const double theta = (a[q][q] - a[p][p]) / (2 * a[p][q]);
                const double t = (theta >= 0 ? 1 : -1) / (std::abs(theta) + std::sqrt(theta * theta + 1));
                const double c = 1 / std::sqrt(t * t + 1), s = t * c;
                for (int k = 0; k < 3; ++k) {
                    const double akp = a[k][p], akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 3; ++k) {
                    const double apk = a[p][k], aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
                for (int k = 0; k < 3; ++k) {
                    const double vkp = v[k][p], vkq = v[k][q];
                    v[k][p] = c * vkp - s * vkq;
                    v[k][q] = s * vkp + c * vkq;
                }
            }
    }
    int m = 0;
    for (int k = 1; k < 3; ++k)
        if (a[k][k] < a[m][m])
            m = k;
    return manifold::la::normalize(vec3(v[0][m], v[1][m], v[2][m]));
}

// A direction square to the axis, the same one each time for the same axis (as the Heavy engine's `across`).
vec3 across(const vec3 &d) {
    const vec3 pick = std::abs(d.z) < 0.9 ? vec3(0, 0, 1) : vec3(1, 0, 0);
    return manifold::la::normalize(manifold::la::cross(d, pick));
}

// Inside the body at p: a ray from p crosses its triangles (as drawn) an odd number of times. The ray leans off every
// axis, so it doesn't run along a flat face or through a seam of the model's straight-cut shapes.
bool inside(const Mesh &shown, const vec3 &p) {
    const vec3 d = manifold::la::normalize(vec3(0.3141, 0.2718, 0.9101));
    int crossings = 0;
    for (std::size_t t = 0; t + 2 < shown.indices.size(); t += 3) {
        vec3 v[3];
        for (int k = 0; k < 3; ++k) {
            const std::size_t i = shown.indices[t + std::size_t(k)];
            v[k] = vec3(shown.positions[i * 3], shown.positions[i * 3 + 1], shown.positions[i * 3 + 2]);
        }
        // Moller-Trumbore
        const vec3 e1 = v[1] - v[0], e2 = v[2] - v[0], h = manifold::la::cross(d, e2);
        const double a = manifold::la::dot(e1, h);
        if (std::abs(a) < 1e-12)
            continue;
        const vec3 sv = p - v[0];
        const double u = manifold::la::dot(sv, h) / a;
        if (u < 0 || u > 1)
            continue;
        const vec3 q = manifold::la::cross(sv, e1);
        const double w = manifold::la::dot(d, q) / a;
        if (w < 0 || u + w > 1)
            continue;
        if (manifold::la::dot(e2, q) / a > 0)
            ++crossings;
    }
    return crossings % 2 == 1;
}

// The shapes, made round the site's own axis (z, from its start; x its seam) and moved to it after.
struct Frame {
    manifold::mat3x4 m;
    explicit Frame(const ThreadSite &s) {
        const vec3 d(s.axisDir[0], s.axisDir[1], s.axisDir[2]);
        vec3 x(s.seamDir[0], s.seamDir[1], s.seamDir[2]);
        x = x - d * manifold::la::dot(x, d);
        x = manifold::la::length(x) > 1e-9 ? manifold::la::normalize(x) : across(d);
        const vec3 y = manifold::la::cross(d, x);
        m = manifold::mat3x4(x, y, d, vec3(s.axisPoint[0], s.axisPoint[1], s.axisPoint[2]));
    }
};
// Curve marks (TrueCurve, 2026-12-01; litecurves.h): every shape a thread is cut with carries the exact surfaces it
// is made of (round the z axis, before it is moved to its site), so the threaded body knows its crests, roots, ends
// and chamfers as cylinders, cones and planes and its flanks as screw surfaces. A triangle on none stays unmarked.
curves::Fit cylinderFit(double r) {
    curves::Fit f;
    f.surface.kind = curves::Surface::Cylinder;
    f.surface.r = r;
    f.tol = 1e-3 * r + 1e-6;   // 96 sides sag 0.00054 r
    return f;
}
curves::Fit planeFit(double z) {
    curves::Fit f;
    f.surface.kind = curves::Surface::Plane;
    f.surface.c = vec3(0, 0, z);
    f.tol = 1e-9 * std::max(1.0, std::abs(z));
    return f;
}
// A cone of radius ra at z0 and rb at z1 (a cylinder when they are the same).
curves::Fit coneFit(double ra, double z0, double rb, double z1) {
    if (std::abs(rb - ra) <= 1e-12 * std::max(1.0, ra))
        return cylinderFit(ra);
    curves::Fit f;
    const double slope = (rb - ra) / (z1 - z0);
    f.surface.kind = curves::Surface::Cone;
    f.surface.c = vec3(0, 0, z0 - ra / slope);
    f.surface.d = vec3(0, 0, slope > 0 ? 1 : -1);
    f.surface.half = std::atan(std::abs(slope));
    f.tol = 1e-3 * std::max(ra, rb) + 1e-6;
    return f;
}
Manifold helixBand(const FitSolid &f, const vec3 &seam);   // below: a band swept along a helix (Fit's stops)
Manifold cylinder(double r, double from, double to) {
    return curves::tagFitted(Manifold::Cylinder(to - from, r, -1, kRound).Translate({0, 0, from}),
                             {cylinderFit(r), planeFit(from), planeFit(to)}, false, "Thread cylinder");
}
// A cone round the axis, radius r0 at `at0` and r1 at `at1`, from `from` to `to` (the same slope past them).
Manifold cone(double r0, double at0, double r1, double at1, double from, double to) {
    const double slope = (r1 - r0) / (at1 - at0);
    const double ra = std::max(r0 + slope * (from - at0), 0.0), rb = std::max(r0 + slope * (to - at0), 0.0);
    return curves::tagFitted(Manifold::Cylinder(to - from, ra, rb, kRound).Translate({0, 0, from}),
                             {coneFit(ra, from, rb, to), planeFit(from), planeFit(to)}, false, "Thread cone");
}
Manifold tube(double rIn, double rOut, double from, double to) {
    return cylinder(rOut, from, to) - cylinder(rIn, from - 1, to + 1);
}
Manifold chamferRing(double rEnd, double rOut, double from) {
    const double to = rOut - rEnd;
    return cylinder(rOut, from, to) - cone(rEnd, 0, rOut, to, from, to + 0.5);
}
// The other end as the start: the same shapes made from there (as thread::endSite).
Manifold atEnd(const Manifold &m, int end, double len) {
    if (end == 0)
        return m;
    return m.Mirror({0, 0, 1}).Translate({0, 0, len});
}

// As thread::shaftEnds (the Heavy engine): what each end of a shaft gets.
struct ShaftEnds {
    bool chamfer[2] = {false, false}, join[2] = {false, false}, runout[2] = {false, false}, fade[2] = {false, false};
    double begin[2] = {0, 0};
    double rMajor = 0, root = 0, chamferEnd = 0;
};
ShaftEnds shaftEnds(const ThreadSite &s, const ThreadCut &cut) {
    ShaftEnds e;
    if (s.internal)
        return e;
    e.rMajor = cut.radiusTo > 0 ? cut.radiusTo : s.radius;
    e.root = 1e18;
    for (const auto &p : cut.profile)
        e.root = std::min(e.root, p.x);
    e.root = std::max(e.root, 0.05);
    const double len = s.length;
    const double from = std::max(0.0, cut.from), to = cut.to > 0 ? std::min(len, cut.to) : len;
    if (!cut.ends) {
        e.chamfer[0] = cut.chamfer && s.openStart;
        e.chamferEnd = e.root;
        return e;
    }
    e.chamferEnd = std::max(0.05, cut.chamferSize > 0 ? e.rMajor - cut.chamferSize : e.root);
    if (std::abs(e.chamferEnd - e.root) < 0.1 * (e.rMajor - e.root))
        e.chamferEnd = e.root;
    e.begin[0] = from;
    e.begin[1] = len - to;
    for (int k = 0; k < 2; ++k) {
        const bool open = k == 0 ? s.openStart : s.openEnd, reached = e.begin[k] < 1e-7;
        if (reached && open && cut.chamfer)
            e.chamfer[k] = true;
        else if (reached && !open && cut.headJoin == 1 && cut.joinSize > 0)
            e.join[k] = true;
        else if (reached && !open && cut.headJoin == 2 && cut.runoutWidth > 0)
            e.runout[k] = true;
        else if (!reached && !open)
            e.fade[k] = true;
    }
    return e;
}

// Why a tooth couldn't be read (no silent failures): the radius it was read at against the profile's reach.
std::string toothWhy(const ThreadCut &c, double radius) {
    double lo = 1e18, hi = -1e18;
    for (const auto &p : c.profile)
        lo = std::min(lo, p.x), hi = std::max(hi, p.x);
    char b[200];
    std::snprintf(b, sizeof b, "the thread's tooth couldn't be read for its stop: read at radius %.4f mm, its profile %.4f to %.4f mm, bore to %.4f mm",
                  radius, lo, hi, c.radiusTo);
    return b;
}

// The grooves: the profile swept along the helix (the Heavy engine's thread::grooveTriangles, without OpenCascade's
// maths), each start a closed solid, made round the z axis; trimmed to trimFrom..trimTo.
Manifold grooves(const ThreadCut &cut, double trimFrom, double trimTo, const vec3 *anchor = nullptr, double cutFrom = -1e300) {
    Manifold out;
    if (cut.profile.size() < 3 || cut.pitch <= 0)
        return out;
    // Nothing left to thread (a countersink, Start or End past it all; owner, 2026-12-09): no grooves, the rest cut, as
    // the Heavy engine's groove() (heavyengine.cpp). Built anyway, the helix ran backwards and the cut kept the fill.
    if (!(trimTo > std::max(trimFrom, cutFrom))) {
        std::fprintf(stderr, "thread: Lite: nothing left to thread (from %.4f to %.4f mm): no grooves, the rest cut\n", std::max(trimFrom, cutFrom), trimTo);
        return out;
    }
    const vec3 x(std::cos(1.0), std::sin(1.0), 0), y(-std::sin(1.0), std::cos(1.0), 0);   // a radian off the seam, as Heavy
    const double lead = cut.pitch * std::max(1, cut.starts);
    double yMin = 1e18, yMax = -1e18;
    for (const auto &p : cut.profile) {
        yMin = std::min(yMin, p.y);
        yMax = std::max(yMax, p.y);
    }
    double y0 = trimFrom - lead - (yMax - yMin);
    const double hand = cut.leftHand ? -1 : 1;
    // Fit's threads (ThreadCut::anchored; the Heavy engine's anchoredStart, thread.cpp): the start moved down along the
    // axis by under a pitch, so a groove's middle (the profile's y 0) passes through the anchor, here in the site's own
    // frame. A groove's middle at angle a from x: y0 + hand lead a / 2 pi, every pitch.
    if (cut.anchored && anchor) {
        const double angle = std::atan2(manifold::la::dot(*anchor, y), manifold::la::dot(*anchor, x));
        double shift = std::fmod(y0 + hand * lead * angle / (2 * M_PI) - anchor->z, cut.pitch);
        if (shift < 0)
            shift += cut.pitch;
        y0 -= shift;
    }
    const double turns = (trimTo - y0 + lead) / lead + 1;
    const int rings = std::max(2, int(std::ceil(turns * turnSteps())) + 1);
    const int n = int(cut.profile.size());
    for (int k = 0; k < std::max(1, cut.starts); ++k) {
        manifold::MeshGL64 m;
        m.numProp = 3;
        m.vertProperties.reserve(std::size_t(rings) * std::size_t(n) * 3);
        for (int i = 0; i < rings; ++i) {
            const double u = turns * i / (rings - 1), a = hand * 2 * M_PI * u, z = y0 + lead * u + k * cut.pitch;
            const vec3 radial = x * std::cos(a) + y * std::sin(a);
            for (const auto &p : cut.profile) {
                const vec3 q = radial * p.x + vec3(0, 0, z + p.y);
                m.vertProperties.insert(m.vertProperties.end(), {q.x, q.y, q.z});
            }
        }
        const auto tri = [&m](std::uint64_t a, std::uint64_t b, std::uint64_t c) { m.triVerts.insert(m.triVerts.end(), {a, b, c}); };
        for (int i = 0; i + 1 < rings; ++i)
            for (int j = 0; j < n; ++j) {
                const std::uint64_t a = std::uint64_t(i * n + j), b = std::uint64_t(i * n + (j + 1) % n), c = a + std::uint64_t(n),
                                    e = b + std::uint64_t(n);
                tri(a, e, b);
                tri(a, c, e);
            }
        const std::uint64_t last = std::uint64_t(rings - 1) * std::uint64_t(n);
        for (int j = 1; j + 1 < n; ++j) {   // the ends: a fan (a thread's profile is convex)
            tri(0, std::uint64_t(j), std::uint64_t(j + 1));
            tri(last, last + std::uint64_t(j + 1), last + std::uint64_t(j));
        }
        Manifold one(m);
        // Wound the other way round (a left hand, or the profile's order). Manifold takes an inside-out solid as it is,
        // its volume below zero, and cutting it adds (2026-12-02: a left-hand M10 came out 1015 mm3 too big): turned.
        if (one.Status() != Manifold::Error::NoError || one.Volume() < 0) {
            for (std::size_t t = 0; t < m.triVerts.size(); t += 3)
                std::swap(m.triVerts[t + 1], m.triVerts[t + 2]);
            one = Manifold(m);
        }
        // Marked once trimmed: each side of the profile is a screw surface (a side at one distance from the axis, a
        // cylinder), the trims planes.
        const double from = std::max(trimFrom, cutFrom);   // cut from here (omamake::threadCutFrom), phased from trimFrom
        std::vector<curves::Fit> fits{planeFit(from), planeFit(trimTo)};
        double reach = 0;
        for (const auto &p : cut.profile)
            reach = std::max(reach, p.x);
        for (int j = 0; j < n; ++j) {
            const auto &p = cut.profile[std::size_t(j)], &q = cut.profile[std::size_t((j + 1) % n)];
            const manifold::vec2 side(q.x - p.x, q.y - p.y);
            const double len = manifold::la::length(side);
            if (!(len > 0))
                continue;
            if (std::abs(side.x) <= 1e-12 * len) {
                fits.push_back(cylinderFit(p.x));
                fits.back().tol = stepTol() * reach + 1e-6;   // 48 steps a turn, not 96
                continue;
            }
            curves::Fit f;
            f.surface.kind = curves::Surface::Helix;
            f.surface.e = x;
            f.surface.lead = hand * lead;
            f.surface.a = manifold::vec2(p.x, y0 + k * cut.pitch + p.y);
            f.surface.t = side / len;
            f.tol = stepTol() * reach + 1e-6;   // 48 steps a turn sag 0.0021 of the radius
            fits.push_back(f);
        }
        out = out + curves::tagFitted(one.TrimByPlane({0, 0, 1}, from).TrimByPlane({0, 0, -1}, -trimTo), fits, false, "Thread groove");
    }
    return out;
}

} // namespace

std::string cutsKey(const std::vector<ThreadCut> &cuts) {
    std::string key;
    char b[64];
    for (const ThreadCut &c : cuts) {
        for (const double v : {double(c.modeled), double(c.face), double(c.fromEnd), c.radiusTo, c.pitch, double(c.starts), double(c.leftHand), c.from, c.to,
                               c.boreRadius, c.boreTopRadius, c.headTo, c.clearRadius, double(c.chamfer), double(c.ends),
                               c.chamferSize, double(c.headJoin), c.joinSize, c.runoutDepth, c.runoutWidth, double(c.reachEnd[0]), double(c.reachEnd[1])}) {
            std::snprintf(b, sizeof b, "%.9g,", v);
            key += b;
        }
        for (const auto &q : c.profile) {
            std::snprintf(b, sizeof b, "%.9g:%.9g,", q.x, q.y);
            key += b;
        }
        key += ';';
    }
    return key;
}

bool threadSite(const Manifold &body, const Mesh &shown, int face, bool fromEnd, ThreadSite &out, std::string &why) {
    // Read from the triangles as drawn; the face's cylinder mark (when it carries one) gives its seam and the way its
    // axis runs, as the Heavy engine's cylinder has them, so the thread starts where Heavy's does (2026-12-02).
    const std::vector<curves::Surface> marks = curves::surfacesOf(body);
    const bool aligned = marks.size() == shown.triangleFace.size();
    const curves::Surface *mark = nullptr;
    bool oneMark = aligned;
    std::vector<vec3> at, normal;
    // The corners in full precision, from the body itself (2026-12-03): the drawn mesh holds them in single precision,
    // 0.0000004-0.0000009 mm off at 20-45 mm from the origin, so a tilted thread's ends were read that far off its end
    // face and its trims marked on planes of their own (parity item 5). The drawn ones only when the two don't match.
    const manifold::MeshGL64 gl = body.GetMeshGL64();
    const auto drawnAt = [&](std::size_t t, int k) {
        const std::size_t i = shown.indices[t * 3 + std::size_t(k)];
        return vec3(shown.positions[i * 3], shown.positions[i * 3 + 1], shown.positions[i * 3 + 2]);
    };
    const auto exactAt = [&](std::size_t t, int k) {
        const std::size_t v = std::size_t(gl.triVerts[t * 3 + std::size_t(k)]) * gl.numProp;
        return vec3(gl.vertProperties[v], gl.vertProperties[v + 1], gl.vertProperties[v + 2]);
    };
    bool full = gl.NumTri() == shown.triangleFace.size() && gl.numProp >= 3;
    for (std::size_t t = 0; full && t < shown.triangleFace.size(); ++t)
        if (int(shown.triangleFace[t]) == face)
            for (int k = 0; full && k < 3; ++k)
                full = manifold::la::length(exactAt(t, k) - drawnAt(t, k)) <= 1e-4 * std::max(1.0, manifold::la::length(drawnAt(t, k)));
    for (std::size_t t = 0; t < shown.triangleFace.size(); ++t) {
        if (int(shown.triangleFace[t]) != face)
            continue;
        if (oneMark) {
            const curves::Surface &m = marks[t];
            if (m.kind != curves::Surface::Cylinder || m.lead != 1 || (mark && !mark->same(m, 1e-7)))
                oneMark = false;
            else if (!mark)
                mark = &m;
        }
        for (int k = 0; k < 3; ++k) {
            const std::size_t i = shown.indices[t * 3 + std::size_t(k)];
            at.push_back(full ? exactAt(t, k) : drawnAt(t, k));
            normal.push_back(vec3(shown.normals[i * 3], shown.normals[i * 3 + 1], shown.normals[i * 3 + 2]));
        }
    }
    if (at.size() < 3 * 8) {
        why = "that face isn't round";
        return false;
    }
    // The axis: square to every facet's normal.
    std::array<std::array<double, 3>, 3> nn{};
    for (const vec3 &n : normal)
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                nn[r][c] += n[r] * n[c];
    vec3 d = smallestAxis(nn);
    for (const vec3 &n : normal)
        if (std::abs(manifold::la::dot(n, d)) > 0.02) {
            why = "that face isn't round (not a cylinder)";
            return false;
        }
    // With the cylinder's own mark, its exact axis, centre and radius, as Heavy reads its cylinder (2026-12-03): the
    // fitted axis was 1.6e-9 rad off a tilted cylinder's, so the thread's end trims were marked on planes 0.0000009 mm
    // off the end face's own and the end face came out two surfaces (parity item 5, thread-m10-tilted).
    bool exactAxis = false;
    vec3 seamWay = across(d);
    bool first0 = true, ownSeam = false;
    if (oneMark && mark) {
        const vec3 md = manifold::la::normalize(mark->d);
        const vec3 me = mark->e - md * manifold::la::dot(mark->e, md);
        if (std::abs(manifold::la::dot(md, d)) > 1 - 1e-6 && manifold::la::length(me) > 1e-6) {
            first0 = manifold::la::dot(md, d) > 0;
            d = first0 ? md : -md;
            exactAxis = mark->r > 0;
            seamWay = manifold::la::normalize(me);
            ownSeam = true;
        }
    }
    // The centre and radius: the points seen down the axis, a circle fitted through them (least squares).
    const vec3 u = across(d), v = manifold::la::cross(d, u);
    double su = 0, sv = 0;
    double zMin = 1e18, zMax = -1e18;
    for (const vec3 &p : at) {
        const double a = manifold::la::dot(p, u), b = manifold::la::dot(p, v), z = manifold::la::dot(p, d);
        su += a, sv += b;
        zMin = std::min(zMin, z), zMax = std::max(zMax, z);
    }
    const double N = double(at.size()), mu = su / N, mv = sv / N;
    // Centred sums (Kasa's fit): [Suu Suv; Suv Svv] [uc vc] = 0.5 [Suuu + Suvv; Svvv + Svuu].
    double Suu = 0, Svv = 0, Suv = 0, Suuu = 0, Svvv = 0, Suvv = 0, Svuu = 0;
    for (const vec3 &p : at) {
        const double a = manifold::la::dot(p, u) - mu, b = manifold::la::dot(p, v) - mv;
        Suu += a * a, Svv += b * b, Suv += a * b, Suuu += a * a * a, Svvv += b * b * b, Suvv += a * b * b, Svuu += b * a * a;
    }
    const double det = Suu * Svv - Suv * Suv;
    if (std::abs(det) < 1e-12) {
        why = "that face isn't round";
        return false;
    }
    const double ru = 0.5 * (Suuu + Suvv), rv = 0.5 * (Svvv + Svuu);
    const double uc = (ru * Svv - rv * Suv) / det + mu, vc = (rv * Suu - ru * Suv) / det + mv;
    double r = 0, worst = 0;
    std::vector<double> angles;
    for (const vec3 &p : at) {
        const double a = manifold::la::dot(p, u) - uc, b = manifold::la::dot(p, v) - vc;
        r += std::hypot(a, b);
        angles.push_back(std::atan2(b, a));
    }
    r /= N;
    for (const vec3 &p : at)
        worst = std::max(worst, std::abs(std::hypot(manifold::la::dot(p, u) - uc, manifold::la::dot(p, v) - vc) - r));
    std::sort(angles.begin(), angles.end());
    double gap = angles.front() + 2 * M_PI - angles.back();
    for (std::size_t i = 1; i < angles.size(); ++i)
        gap = std::max(gap, angles[i] - angles[i - 1]);
    if (worst > 0.01 * r + 0.01 || gap > M_PI / 6) {
        why = gap > M_PI / 6 ? "that face doesn't go all the way round" : "that face isn't round";
        return false;
    }
    vec3 centre = u * uc + v * vc;
    if (exactAxis && std::abs(mark->r - r) <= 0.01 * r + 0.01) {
        centre = mark->c - d * manifold::la::dot(mark->c, d);
        r = mark->r;
    }
    // A hole: the facets face the axis.
    const vec3 p0 = at.front() - centre - d * manifold::la::dot(at.front() - centre, d);
    const bool internal = manifold::la::dot(normal.front(), p0) < 0;
    // An end is open when, just past it, beside the wall on the material's side, there is no material: four places
    // round, any one with material closes it (the Heavy engine's rule, thread.cpp; 2026-12-06: Lite looked on the air
    // side, one place, and read a sunk mouth closed, so a changed Fit thread started at the other end).
    const double step = std::max(0.05, 0.02 * r), rt = internal ? r + step : std::max(r - step, 0.5 * r);
    const auto openPast = [&](double z, double sign) {
        for (int k = 0; k < 4; ++k) {
            const double a = k * M_PI / 2;
            const vec3 w = u * std::cos(a) + v * std::sin(a);
            if (inside(shown, centre + d * (z + sign * 2 * step) + w * rt))   // two steps past, as the Heavy engine
                return false;
        }
        return true;
    };
    const bool open0 = openPast(zMin, -1), open1 = openPast(zMax, 1);
    // The start: the open end; both open (or both closed): the face's first end, or the other with `fromEnd`. With the
    // cylinder's own axis and seam (its mark, read above), the first end is where that axis starts, as Heavy's.
    bool flip = open0 == open1 ? (fromEnd != !first0) : (!open0 && open1);
    const vec3 dir = flip ? -d : d;
    const vec3 start = centre + d * (flip ? zMax : zMin);
    out = ThreadSite();
    out.internal = internal;
    for (int k = 0; k < 3; ++k) {
        out.axisPoint[k] = start[k];
        out.axisDir[k] = dir[k];
    }
    const vec3 seam = ownSeam ? seamWay : across(dir);
    for (int k = 0; k < 3; ++k)
        out.seamDir[k] = seam[k];
    out.radius = r;
    out.length = zMax - zMin;
    out.openStart = flip ? open1 : open0;
    out.openEnd = flip ? open0 : open1;
    return true;
}

// One kind of site's shapes (fill, cut, join), made round the z axis from its seam (the site's own frame): the
// grooves, bores, a shaft's ends, and its tooth's stops and tapers. Also the Heavy engine's quick look at a thread whose
// tooth stops (threadCutter), so the two show the same tapered ends (2026-12-10).
struct Shapes { Manifold fill, cut, join; };
bool kindShapes(const ThreadSite &s, const ThreadCut &c, const vec3 &anchorHere, Shapes &out, std::string &why) {
    Manifold fill, cut, join;
    const double len = s.length, lead = c.pitch * std::max(1, c.starts);
    const double past0 = s.openStart ? -1 : 0, past1 = s.openEnd ? len + 1 : len;
    double rOut = 0;
    for (const auto &p : c.profile)
        rOut = std::max(rOut, p.x);
    if (s.internal && c.radiusTo > 0 && std::abs(c.radiusTo - s.radius) > 1e-7) {
        fill = fill + cylinder(s.radius * 1.002 + 0.01, 0, len);   // over the old wall's facets
        // CNC: the tap drill only down to the thread's end, the hole its own size past it (the Heavy engine's rule)
        const double drillTo = !c.modeled && c.to > 1e-7 && c.to < len - 1e-7 ? c.to : -1;
        cut = cut + cylinder(c.radiusTo, past0, drillTo > 0 ? drillTo : past1);
        if (drillTo > 0)
            cut = cut + cylinder(s.radius, drillTo, past1);
    }
    // The hole's wall as it is cut: re-bored to radiusTo (the tooth's crest, the 3D Printed Allowance on it) when that
    // differs from the picked size; the tooth is read where it meets that wall, not the old one (owner, 2026-12-10:
    // at 1 % the old wall missed the tooth, the quick look fell back to square grooves and showed an Inset thread).
    const double wallR = s.internal && c.radiusTo > 0 ? c.radiusTo : s.radius;
    const ShaftEnds e = shaftEnds(s, c);
    if (!s.internal) {
        // Sleeved past where the grooves end, then turned to size (the Heavy engine's order).
        const double sleeve = std::max(rOut, s.radius) + 0.25 * c.pitch;
        fill = fill + cylinder(sleeve, 0, len);
        cut = cut + tube(c.radiusTo > 0 ? c.radiusTo : s.radius, sleeve + 1, past0, past1);
        for (int k = 0; k < 2; ++k)
            if (e.runout[k])
                cut = cut + atEnd(tube(std::max(e.root - c.runoutDepth, 0.05), sleeve + 1, 0, c.runoutWidth), k, len);
        for (int k = 0; k < 2; ++k)
            if (e.chamfer[k])
                cut = cut + atEnd(chamferRing(e.chamferEnd, sleeve + 1, -1), k, len);
        if (c.ends) {
            const double depth = e.rMajor - e.root, rCore = std::max(e.root - 0.25 * depth, 0.05);
            for (int k = 0; k < 2; ++k) {
                if (e.join[k]) {
                    const double r0 = e.rMajor + c.joinSize;
                    join = join + atEnd(cone(r0, 0, rCore, r0 - rCore, -0.05, r0 - rCore), k, len);
                }
                if (e.fade[k]) {
                    const double b0 = e.begin[k], slope = depth / lead;
                    join = join + atEnd(cone(e.rMajor, b0, e.root, b0 + lead, b0 + 0.02 * lead, b0 + (e.rMajor - rCore) / slope), k, len);
                }
            }
        }
    }
    if (s.internal && c.boreRadius > 0 && c.from > 1e-7) {
        const double hd = c.headEnd();
        Manifold head = c.boreTopRadius > c.boreRadius
                            ? cone(c.boreTopRadius, 0, c.boreRadius, hd, past0,
                                   hd + (c.boreRadius - c.radiusTo) * hd / (c.boreTopRadius - c.boreRadius))
                            : cylinder(c.boreRadius, past0, hd);
        if (c.clearRadius > 0 && c.from > hd + 1e-7)
            head = head + cylinder(c.clearRadius, hd - 0.0371, c.from);
        cut = cut + head;
    }
    const double from = std::max(0.0, c.from), to = std::min(len, c.to > 0 ? c.to : len);
    const bool bored = s.internal && c.boredToStart();
    double phaseFrom = from;
    if (bored && c.headTo > 0 && c.boreTopRadius > c.boreRadius && c.headEnd() >= c.from - 1e-7) {
        const double hd = c.headEnd();
        phaseFrom = hd - (rOut + 0.05 - c.boreRadius) * hd / (c.boreTopRadius - c.boreRadius);
    }
    // A clearance bore exactly on the grooves' floor (a relief at the root; the Heavy engine's rule, 2026-12-08): the
    // grooves stop where it ends.
    const bool onFloor = bored && c.clearRadius > 0 && std::abs(c.clearRadius - omamake::threadProfileTop(c)) < 1e-9;
    // A tooth stopping at its start with the floor on to that end (Fit's, the Thread tool's Taper): cut from the open
    // end, the stop inside the cut (2026-12-10: trimmed at Start, the tapering tooth was split off).
    double trimFrom = (from < 1e-7 || (c.stops[0] && c.reachEnd[0])) && s.openStart ? -lead : onFloor ? from : bored ? phaseFrom - lead
                    : from < 1e-7 ? (c.reachEnd[0] ? 0.0 : kThreadShort * c.pitch) : from;
    double trimTo = to > len - 1e-7 && s.openEnd ? len + lead : to > len - 1e-7 ? (c.reachEnd[1] ? to : to - kThreadShort * c.pitch) : to;
    if (e.runout[0])
        trimFrom = c.runoutWidth;
    if (e.runout[1])
        trimTo = len - c.runoutWidth;
    if (!c.modeled) {   // CNC (owner, 2026-12-10; the Heavy engine's rule): nothing to thread, the rest cut as it is
        trimTo = trimFrom - 1;
        std::fprintf(stderr, "thread: Lite: CNC thread, nothing modelled: drilled to %.4f mm%s\n", c.radiusTo,
                     s.internal && c.to > 1e-7 && c.to < len - 1e-7 ? " down to the thread's end" : "");
    }
    // Where a stopping tooth's middle stops (ThreadCut::stops): its height along and its angle round. Shared by the
    // one-tooth build below and the bands.
    const double hand = c.leftHand ? -1 : 1;
    const auto stopPlace = [&](int k, const omamake::ThreadTooth &tooth, double &mid, double &aStop) {
        if (c.starts != 1 || !(c.anchored || c.stopAtHeight[k])) {
            why = "a thread that stops part way round is made single-start, placed by its anchor or its stop's height";
            return false;
        }
        // A groove's middle: the anchor (Fit's), else where grooves() starts an unanchored thread, a radian off the
        // seam at its y0 (as Heavy's sweep).
        vec3 groovePt = anchorHere;
        if (!c.anchored) {
            double yMin = 1e18, yMax = -1e18;
            for (const auto &p : c.profile)
                yMin = std::min(yMin, p.y), yMax = std::max(yMax, p.y);
            groovePt = vec3(std::cos(1.0), std::sin(1.0), trimFrom - lead - (yMax - yMin));
        }
        const double aAnchor = std::atan2(groovePt.y, groovePt.x);
        aStop = c.stopTurn[k], mid = 0;
        if (c.stopAtHeight[k]) {
            // by height alone (ThreadCut::stopAtHeight): the tooth's middle exactly at stopAt, at the helix's angle there
            mid = c.stopAt[k];
            aStop = std::remainder(aAnchor + hand * 2 * M_PI * (mid - groovePt.z - tooth.middle) / lead, 2 * M_PI);
        } else {
            // the tooth's middle at the stop's angle, on the turn nearest stopAt
            const double turnTo = std::remainder(aStop - aAnchor, 2 * M_PI);
            const double base = groovePt.z + hand * lead * turnTo / (2 * M_PI) + tooth.middle;
            mid = base + lead * std::round((c.stopAt[k] - base) / lead);
        }
        return true;
    };
    // A hole's tooth that stops (Fit's, the Thread tool's Extending and Taper; owner, 2026-12-10): bored to the floor
    // all along, less the one tooth swept from stop to stop, tapering to its point over stopFade (the Heavy engine's
    // bore-and-tooth tool). Made of grooves, a band past each stop and the tapering tooth, three shapes met on the
    // floor with their facets apart: thin slivers drew dashed lines up the plain wall past Start, and a flap of solid
    // was left where the tooth begins.
    if (s.internal && (c.stops[0] || c.stops[1]) && c.starts == 1 && !e.runout[0] && !e.runout[1]) {
        const omamake::ThreadTooth tooth = omamake::threadTooth(c, true, wallR);
        if (tooth.points.size() < 3) {
            why = toothWhy(c, wallR);
            return false;
        }
        double mid[2] = {0, 0}, aStop[2] = {0, 0};
        for (int k = 0; k < 2; ++k)
            if (c.stops[k] && !stopPlace(k, tooth, mid[k], aStop[k]))
                return false;
        const double from = std::max(trimFrom, omamake::threadCutFrom(c, true, trimFrom));
        if (!(trimTo > from)) {
            std::fprintf(stderr, "thread: Lite: nothing left to thread (from %.4f to %.4f mm): no tooth, the rest cut\n", from, trimTo);
            out = {fill, cut, join};
            return true;
        }
        // The tooth's middle runs along the helix through the first stop (else the end one): u turns from it.
        const int ref = c.stops[0] ? 0 : 1;
        const double midRef = mid[ref], aRef = aStop[ref];
        const double u0 = c.stops[0] ? 0 : (from - 2 * lead - midRef) / lead, u1 = c.stops[1] ? (mid[1] - midRef) / lead : (trimTo + 2 * lead - midRef) / lead;
        if (!(u1 > u0)) {
            why = "the thread's tooth stops before it starts";
            return false;
        }
        const double f0 = c.stops[0] && c.stopFade[0] > 1e-6 ? c.stopFade[0] / (2 * M_PI) : 0, f1 = c.stops[1] && c.stopFade[1] > 1e-6 ? c.stopFade[1] / (2 * M_PI) : 0;
        // Its outline (x out, y along), anticlockwise: the tooth, its crest a little into the hole's air where it is
        // whole (inside the wall it is the wall's own; on it, facets of two kinds would meet) and its base past the
        // floor (the same for the bore's). The crest moves in only as the tooth comes to full size (sc^16), so the
        // tapering tooth is the true one shrunk, to 0.006 mm on its crest.
        const double depth = tooth.floor - wallR, inAir = std::max(0.05, 4e-3 * wallR), pastFloor = std::max(0.05, 0.1 * depth);
        const omamake::ThreadTooth deep = omamake::threadTooth(c, true, wallR - inAir);
        if (!(depth > 0) || deep.points.size() != tooth.points.size()) {
            why = toothWhy(c, wallR);
            return false;
        }
        std::vector<omamake::Point2> pts = tooth.points, ptsIn = deep.points;
        for (auto &p : ptsIn)   // the same tooth middle: deep's points from the same profile
            p.y += tooth.middle - deep.middle;
        double area = 0;
        for (std::size_t i = 0; i < pts.size(); ++i)
            area += pts[i].x * pts[(i + 1) % pts.size()].y - pts[(i + 1) % pts.size()].x * pts[i].y;
        if (area < 0)
            std::reverse(pts.begin(), pts.end()), std::reverse(ptsIn.begin(), ptsIn.end());
        // past the floor: two corners added after the base's last point (the outline's closing side lies on the floor)
        std::size_t base = pts.size();
        for (std::size_t i = 0; i < pts.size(); ++i)
            if (std::abs(pts[i].x - tooth.floor) < 1e-9 && std::abs(pts[(i + 1) % pts.size()].x - tooth.floor) < 1e-9)
                base = i;
        if (base == pts.size()) {
            why = "the thread's tooth has no base on the floor";
            return false;
        }
        // each flank carried straight on past the floor (square to it, its bit between the bore's facets and the true
        // floor showed as hundreds of two-triangle faces)
        const std::size_t n0 = pts.size();
        const omamake::Point2 b0 = pts[base], b1 = pts[(base + 1) % n0], g0 = pts[(base + n0 - 1) % n0], g1 = pts[(base + 2) % n0];
        if (!(b0.x - g0.x > 1e-9) || !(b1.x - g1.x > 1e-9)) {
            why = "the thread's tooth has no flank to its base";
            return false;
        }
        const std::vector<omamake::Point2> add{{tooth.floor + pastFloor, b0.y + (b0.y - g0.y) * pastFloor / (b0.x - g0.x)},
                                               {tooth.floor + pastFloor, b1.y + (b1.y - g1.y) * pastFloor / (b1.x - g1.x)}};
        pts.insert(pts.begin() + std::ptrdiff_t(base + 1), add.begin(), add.end());
        ptsIn.insert(ptsIn.begin() + std::ptrdiff_t(base + 1), add.begin(), add.end());
        const std::size_t np = pts.size();
        // rings: 4x as close over a taper as along the whole tooth, one exactly where each taper ends
        std::vector<double> us;
        const auto span = [&](double a, double b, double perTurn) {
            const int n = std::max(1, int(std::ceil((b - a) * perTurn)));
            for (int i = us.empty() ? 0 : 1; i <= n; ++i)
                us.push_back(a + (b - a) * i / n);
        };
        const double t0 = std::min(u0 + f0, u1), t1 = std::max(u1 - f1, t0);
        if (f0 > 0)
            span(u0, t0, 4.0 * turnSteps());
        const std::size_t iT0 = us.empty() ? 0 : us.size() - 1;
        if (t1 > t0 || us.empty())
            span(us.empty() ? u0 : us.back(), t1, turnSteps());
        const std::size_t iT1 = us.size() - 1;
        if (f1 > 0)
            span(us.back(), u1, 4.0 * turnSteps());
        else if (us.back() < u1)
            span(us.back(), u1, turnSteps());
        const auto scaleAt = [&](double u) {
            double sc = 1;
            if (f0 > 0)
                sc = std::min(sc, (u - u0) / f0);
            if (f1 > 0)
                sc = std::min(sc, (u1 - u) / f1);
            return std::clamp(sc, 1e-4, 1.0);
        };
        // Swept over rings i0..i1, capped at both. The tapers made apart from the whole tooth and joined to it after:
        // marked as one, a tapering flank's triangles near full size fell within the screw surface's tolerance by
        // turns, a face each (2026-12-10, hundreds of faces).
        const auto sweepOf = [&](std::size_t i0, std::size_t i1) {
            manifold::MeshGL64 m;
            m.numProp = 3;
            std::vector<std::vector<omamake::Point2>> outlineAt(2);
            for (std::size_t i = i0; i <= i1; ++i) {
                const double u = us[i], sc = scaleAt(u), g = std::pow(sc, 16), a = aRef + hand * 2 * M_PI * u, z = midRef + lead * u;
                std::vector<omamake::Point2> ring;
                for (std::size_t j = 0; j < np; ++j) {
                    const double px = pts[j].x + g * (ptsIn[j].x - pts[j].x), py = pts[j].y + g * (ptsIn[j].y - pts[j].y);
                    const double x = tooth.floor + sc * (px - tooth.floor), y = sc * (py - tooth.middle);
                    ring.push_back({x, y});
                    m.vertProperties.insert(m.vertProperties.end(), {x * std::cos(a), x * std::sin(a), z + y});
                }
                if (i == i0)
                    outlineAt[0] = ring;
                if (i == i1)
                    outlineAt[1] = ring;
            }
            const auto tri = [&m](std::uint64_t a, std::uint64_t b, std::uint64_t c3) { m.triVerts.insert(m.triVerts.end(), {a, b, c3}); };
            for (std::size_t i = 0; i < i1 - i0; ++i)
                for (std::size_t j = 0; j < np; ++j) {
                    const std::uint64_t a0 = i * np + j, b0 = i * np + (j + 1) % np, a1 = a0 + np, b1 = b0 + np;
                    tri(a0, b1, b0);
                    tri(a0, a1, b1);
                }
            const std::uint64_t last = std::uint64_t(i1 - i0) * np;
            for (int end = 0; end < 2; ++end) {
                manifold::SimplePolygon outline;
                for (const auto &p : outlineAt[std::size_t(end)])
                    outline.push_back(manifold::vec2(p.x, p.y));
                for (const auto &t : manifold::Triangulate({outline})) {
                    if (end == 0)
                        tri(std::uint64_t(t[0]), std::uint64_t(t[1]), std::uint64_t(t[2]));
                    else
                        tri(last + std::uint64_t(t[0]), last + std::uint64_t(t[2]), last + std::uint64_t(t[1]));
                }
            }
            Manifold swept(m);
            if (swept.Status() != Manifold::Error::NoError || swept.Volume() < 0) {
                for (std::size_t t = 0; t < m.triVerts.size(); t += 3)
                    std::swap(m.triVerts[t + 1], m.triVerts[t + 2]);
                swept = Manifold(m);
            }
            return swept;
        };
        std::vector<Manifold> parts;
        if (iT0 > 0)
            parts.push_back(sweepOf(0, iT0));
        if (iT1 > iT0)
            parts.push_back(sweepOf(iT0, iT1));
        const std::size_t wholeAt = iT1 > iT0 ? parts.size() - 1 : SIZE_MAX;
        if (us.size() - 1 > iT1)
            parts.push_back(sweepOf(iT1, us.size() - 1));
        for (const Manifold &one : parts)
            if (one.Status() != Manifold::Error::NoError || !(one.Volume() > 0)) {
                why = "the thread's tooth couldn't be made";
                std::fprintf(stderr, "thread: Lite: the stopping tooth couldn't be made (status %d)\n", int(one.Status()));
                return false;
            }
        // Marked: each side of the whole tooth a screw surface (as grooves()), the bore a cylinder (cylinder()).
        std::vector<curves::Fit> fits;
        const vec3 eRef(std::cos(aRef), std::sin(aRef), 0);
        for (std::size_t j = 0; j < tooth.points.size(); ++j) {
            const auto &p = tooth.points[j], &q = tooth.points[(j + 1) % tooth.points.size()];
            const manifold::vec2 side(q.x - p.x, q.y - p.y);
            const double l = manifold::la::length(side);
            if (!(l > 0) || std::abs(side.x) <= 1e-12 * l)
                continue;
            curves::Fit f;
            f.surface.kind = curves::Surface::Helix;
            f.surface.e = eRef;
            f.surface.lead = hand * lead;
            f.surface.a = manifold::vec2(p.x, midRef + p.y - tooth.middle);
            f.surface.t = side / l;
            f.tol = stepTol() * (tooth.floor + pastFloor) + 1e-6;
            fits.push_back(f);
        }
        Manifold toothShape;
        for (std::size_t k = 0; k < parts.size(); ++k)
            toothShape = toothShape + (k == wholeAt ? curves::tagFitted(parts[k], fits, false, "Thread tooth") : parts[k]);
        const Manifold bore = cylinder(tooth.floor, from, trimTo);
        std::fprintf(stderr, "thread: Lite: bored to the floor (%.6f) from %.6f to %.6f, the one tooth left standing: %.3f turns from %.6f along, "
                             "%.6f rad round, tapering over %.6f and %.6f rad; %zu rings\n", tooth.floor, from, trimTo, u1 - u0, midRef + lead * u0,
                     aRef + hand * 2 * M_PI * u0, c.stopFade[0], c.stopFade[1], us.size());
        out = {fill, cut + (bore - toothShape), join};
        return true;
    }
    cut = cut + grooves(c, trimFrom, trimTo, c.anchored ? &anchorHere : nullptr, omamake::threadCutFrom(c, s.internal, trimFrom));
    // Its tooth stopping part way round (ThreadCut::stops; owner, 2026-12-09: the full profile starting and ending
    // where the mesh's did, holes and shafts alike), as the Heavy engine's sweep ends it: past the stop the groove's
    // floor all round. A band a pitch wide round that tooth's middle (its sides mid-groove, in air), from the stop's
    // radial face out past the grooves' trim, its side on the floor exactly; held to the grooves' own trim. Tapering
    // to it (ThreadCut::stopFade): over the taper, that band less the tooth shrunk evenly onto its point on the floor
    // at its middle (threadTooth, as Heavy's sweep), full where the taper starts.
    for (int k = 0; k < 2; ++k) {
        if (!c.stops[k])
            continue;
        const omamake::ThreadTooth tooth = omamake::threadTooth(c, s.internal, wallR);
        if (tooth.points.size() < 3) {
            why = toothWhy(c, wallR);
            return false;
        }
        double aStop = 0, mid = 0;
        if (!stopPlace(k, tooth, mid, aStop))
            return false;
        FitSolid f;
        f.lead = lead, f.left = c.leftHand, f.half = 0.4995 * c.pitch;
        f.r0 = s.internal ? tooth.air : tooth.floor;
        f.r1 = s.internal ? tooth.floor : tooth.air;
        f.dir[0] = 0, f.dir[1] = 0, f.dir[2] = 1;   // the site's own frame: its axis z, its seam x
        f.out[0] = std::cos(aStop), f.out[1] = std::sin(aStop), f.out[2] = 0;
        f.turns = (k == 1 ? len + lead - mid : -(mid + lead)) / lead;
        // helixBand makes it from height 0 (its middle there at the stop's angle): up to the stop's middle
        const Manifold clip = cylinder(std::max(f.r0, f.r1) + 1, trimFrom, trimTo);
        const Manifold band = helixBand(f, vec3(1, 0, 0)).Translate(vec3(0, 0, mid)) ^ clip;
        std::fprintf(stderr, "thread: Lite: the tooth stops at its %s: %.6f along (asked %.6f), %.6f rad round; band %.6f to %.6f, "
                             "%.3f turns, %.4f mm3 off\n", k == 0 ? "start" : "end", mid, c.stopAt[k], aStop, f.r0, f.r1, f.turns, band.Volume());
        cut = cut + band;
        if (!(c.stopFade[k] > 1e-6))
            continue;
        FitSolid r = f;
        r.turns = (k == 1 ? -1 : 1) * c.stopFade[k] / (2 * M_PI);
        // the tooth, shrunk by sc (0 at the stop, its point; 1 where the taper starts, full), swept along the taper
        // its outline anticlockwise (x out, y along), as Triangulate takes it; the sides wound to match the ends
        std::vector<omamake::Point2> pts = tooth.points;
        double area = 0;
        for (std::size_t i = 0; i < pts.size(); ++i)
            area += pts[i].x * pts[(i + 1) % pts.size()].y - pts[(i + 1) % pts.size()].x * pts[i].y;
        if (area < 0)
            std::reverse(pts.begin(), pts.end());
        const std::size_t np = pts.size();
        const int rings = std::max(2, int(std::ceil(std::abs(r.turns) * turnSteps() * 4)) + 1);
        manifold::MeshGL64 m;
        m.numProp = 3;
        for (int i = 0; i < rings; ++i) {
            const double w = double(i) / (rings - 1), u = r.turns * w, sc = std::max(1e-4, w);
            const double a = aStop + hand * 2 * M_PI * u, z = mid + lead * u;
            for (const auto &p : pts) {
                const double x = tooth.floor + sc * (p.x - tooth.floor), y = sc * (p.y - tooth.middle);
                m.vertProperties.insert(m.vertProperties.end(), {x * std::cos(a), x * std::sin(a), z + y});
            }
        }
        const auto tri = [&m](std::uint64_t a, std::uint64_t b, std::uint64_t c3) { m.triVerts.insert(m.triVerts.end(), {a, b, c3}); };
        for (int i = 0; i + 1 < rings; ++i)
            for (std::size_t j = 0; j < np; ++j) {
                const std::uint64_t a0 = std::uint64_t(i) * np + j, b0 = std::uint64_t(i) * np + (j + 1) % np, a1 = a0 + np, b1 = b0 + np;
                tri(a0, b1, b0);
                tri(a0, a1, b1);
            }
        manifold::SimplePolygon outline;
        for (const auto &p : pts)
            outline.push_back(manifold::vec2(p.x, p.y));
        const std::vector<manifold::ivec3> caps = manifold::Triangulate({outline});
        const std::uint64_t last = std::uint64_t(rings - 1) * np;
        for (const auto &t : caps) {
            tri(std::uint64_t(t[0]), std::uint64_t(t[1]), std::uint64_t(t[2]));
            tri(last + std::uint64_t(t[0]), last + std::uint64_t(t[2]), last + std::uint64_t(t[1]));
        }
        Manifold shrunk(m);
        if (shrunk.Status() != Manifold::Error::NoError || shrunk.Volume() < 0) {
            for (std::size_t t = 0; t < m.triVerts.size(); t += 3)
                std::swap(m.triVerts[t + 1], m.triVerts[t + 2]);
            shrunk = Manifold(m);
        }
        if (shrunk.Status() != Manifold::Error::NoError || !(shrunk.Volume() > 0)) {
            why = "the thread's tapering tooth couldn't be made";
            std::fprintf(stderr, "thread: Lite: the tapering tooth at its %s couldn't be made (status %d)\n", k == 0 ? "start" : "end", int(shrunk.Status()));
            return false;
        }
        const Manifold taper = (helixBand(r, vec3(1, 0, 0)).Translate(vec3(0, 0, mid)) - shrunk) ^ clip;
        std::fprintf(stderr, "thread: Lite: the tooth tapers over %.6f rad before its %s stop, to a point on the floor (%.6f) at its middle; "
                             "%.4f mm3 off, the tooth swept %.4f mm3\n", c.stopFade[k], k == 0 ? "start" : "end", tooth.floor, taper.Volume(), shrunk.Volume());
        cut = cut + taper;
    }
    out = {fill, cut, join};
    return true;
}

Manifold thread(const Manifold &body, const Mesh &shown, const std::vector<ThreadCut> &cuts, std::string &why) {
    // One at a time (2026-11-25): each build of 22 one-inch shafts needs about 450 MB; previews asked for in a row ran
    // side by side until dropped, and on the N200 stand-in reached 4 GB (the memory guard stopped them). A newer one
    // waits here; one no longer wanted stops while it waits.
    static std::mutex one;
    std::unique_lock<std::mutex> turn(one, std::defer_lock);
    while (!turn.try_lock()) {
        if (stopAsked()) {
            why = "stopped";
            return Manifold();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto began = std::chrono::steady_clock::now();
    stage("begun", began);
    // Made once a kind (as the Heavy engine): sites cut the same (the same thread, size, length, open ends, span,
    // ends) share one set of shapes, made round the z axis and moved to each (22 one-inch shafts: made once).
    std::map<std::string, Shapes> kinds;
    std::vector<Shapes> placed;   // each site's, moved to it
    for (ThreadCut c : cuts) {
        if (stopAsked()) {   // a newer preview asked for, or Done stopped: this one is no longer wanted
            why = "stopped";
            return Manifold();
        }
        ThreadSite s;
        if (c.siteGiven)   // Fit's threads: the site as the Heavy engine read it off the same piece
            s = c.site;
        else if (!threadSite(body, shown, c.face, c.fromEnd, s, why))
            return Manifold();
        // A shaft's outline cut back to a tenth of a pitch past its outside (as the Heavy engine: past that it cuts air).
        if (!s.internal && c.profile.size() >= 3) {
            const double X = std::max(s.radius, c.radiusTo) + 0.1 * c.pitch;
            std::vector<Point2> in;
            const std::size_t n = c.profile.size();
            for (std::size_t i = 0; i < n; ++i) {
                const auto &a = c.profile[i], &b = c.profile[(i + 1) % n];
                const bool aIn = a.x <= X, bIn = b.x <= X;
                if (aIn)
                    in.push_back(a);
                if (aIn != bIn)
                    in.push_back({X, a.y + (X - a.x) * (b.y - a.y) / (b.x - a.x)});
            }
            if (in.size() >= 3)
                c.profile = std::move(in);
        }
        threadTaperEnds(c, s);   // Extending's tooth ends, from the site (engine.h)
        std::fprintf(stderr, "thread: %s, radius %.4f mm, %.4f long, pitch %.4f x%d, to %.4f mm (Lite; face %d, open %d %d); start (%.4f, %.4f, %.4f) along (%.4f, %.4f, %.4f), seam (%.6f, %.6f, %.6f)\n",
                     s.internal ? "hole" : "shaft", s.radius, s.length, c.pitch, c.starts, c.radiusTo, c.face, int(s.openStart), int(s.openEnd),
                     s.axisPoint[0], s.axisPoint[1], s.axisPoint[2], s.axisDir[0], s.axisDir[1], s.axisDir[2], s.seamDir[0], s.seamDir[1], s.seamDir[2]);
        const Frame frame(s);
        std::string key;
        {
            char b[128];
            for (const double v : {s.radius, s.length, double(s.openStart), double(s.openEnd), double(s.internal)}) {
                std::snprintf(b, sizeof b, "%.9g,", v);
                key += b;
            }
            ThreadCut same = c;
            same.face = 0;
            key += cutsKey({same});
            for (int k = 0; k < 2; ++k)   // its tooth's stops (cutsKey leaves them out)
                if (c.stops[k]) {
                    std::snprintf(b, sizeof b, "stop%d %.12g,%.12g,%.12g,%d;", k, c.stopAt[k], c.stopTurn[k], c.stopFade[k], int(c.stopAtHeight[k]));
                    key += b;
                }
        }
        // An anchored thread's grooves sit by its anchor: that, in the site's own frame, is part of its kind.
        vec3 anchorHere(0, 0, 0);
        if (c.anchored) {
            const vec3 a = vec3(c.anchor[0], c.anchor[1], c.anchor[2]) - frame.m[3];
            anchorHere = vec3(manifold::la::dot(a, frame.m[0]), manifold::la::dot(a, frame.m[1]), manifold::la::dot(a, frame.m[2]));
            char b[96];
            std::snprintf(b, sizeof b, "anchor %.12g,%.12g,%.12g;", anchorHere.x, anchorHere.y, anchorHere.z);
            key += b;
        }
        if (const auto it = kinds.find(key); it != kinds.end()) {
            placed.push_back({it->second.fill.Transform(frame.m), it->second.cut.Transform(frame.m), it->second.join.Transform(frame.m)});
            continue;
        }
        Shapes made;
        if (!kindShapes(s, c, anchorHere, made, why))
            return Manifold();
        Manifold &fill = made.fill, &cut = made.cut, &join = made.join;
        placed.push_back({fill.Transform(frame.m), cut.Transform(frame.m), join.Transform(frame.m)});
        kinds[key] = {fill, cut, join};
    }
    // Cut a few sites at a time, each group worked out before the next (NumTri), so a preview no longer wanted stops
    // within a group (owner, 2026-11-25: on the N200 stand-in two out-of-date previews of 22 shafts ran to their end
    // beside the wanted one, 11-13 s each and 3.8 GB together). Sites far apart: the same body as all at once.
    stage("sites read, shapes made", began);
    // Every core but one (the drawing's) for Manifold (2026-11-25, 22 one-inch shafts on 4 cores): all four, with the
    // cores busy (the N200 stand-in), held 2.5 GB at the end and took 10.1 s; three held 390 MB and took 7.2 s, and on
    // free cores 2.07 s against all four's 2.20 s. OMAMAKE_LITE_THREAD_CORES sets it for tests.
    const int cores = std::getenv("OMAMAKE_LITE_THREAD_CORES") ? std::atoi(std::getenv("OMAMAKE_LITE_THREAD_CORES"))
                                                                : std::max(1, usableCores() - 1);
    Manifold made;
    bool stopped = false;
    const auto cutAll = [&] {
        made = body;
        const std::size_t group = std::max<std::size_t>(1, std::size_t(std::getenv("OMAMAKE_LITE_THREAD_GROUP") ? std::atoi(std::getenv("OMAMAKE_LITE_THREAD_GROUP")) : 6));
        for (std::size_t i = 0; i < placed.size(); i += group) {
            if (stopAsked()) {
                why = "stopped";
                { stopped = true; return; }
            }
            // Manifold's batch union, empty pieces left out (summed one by one, a group with no joins at all failed an
            // assertion inside Manifold's CSG tree).
            std::vector<Manifold> fills, away, joins;
            for (std::size_t k = i; k < std::min(placed.size(), i + group); ++k) {
                if (!placed[k].fill.IsEmpty())
                    fills.push_back(placed[k].fill);
                if (!placed[k].cut.IsEmpty())
                    away.push_back(placed[k].cut);
                if (!placed[k].join.IsEmpty())
                    joins.push_back(placed[k].join);
            }
            if (!fills.empty())
                made = made + Manifold::BatchBoolean(fills, manifold::OpType::Add);
            if (!away.empty())
                made = made - Manifold::BatchBoolean(away, manifold::OpType::Add);
            if (!joins.empty())
                made = made + Manifold::BatchBoolean(joins, manifold::OpType::Add);
            // Worked out now (each triangle keeps the shape it came from: Lite's faces go by it, litetopo.h).
            made.NumTri();
            stage("group cut", began);
        }
    };
    if (cores > 0)
        tbb::task_arena(cores).execute(cutAll);
    else
        cutAll();
    if (stopped)
        return Manifold();
    // Everything cut away (owner, 2026-12-09: a countersink wider than the part "cuts everything away", as Chamfer can):
    // a body with nothing left, as Heavy's cut gives when its tools cover the body. Said in `why` for the caller.
    if (made.Status() == Manifold::Error::NoError && made.IsEmpty() && !body.IsEmpty()) {
        why = kThreadTookAll;
        std::fprintf(stderr, "thread: Lite: the cuts took the whole body away\n");
        return made;
    }
    if (made.Status() != Manifold::Error::NoError || made.NumTri() == 0) {
        why = "the thread couldn't be cut";
        return Manifold();
    }
    // Probes only (OMAMAKE_THREAD_DUMP, a folder; 2026-12-09, mapping a thread's start and end against its mesh's):
    // the threaded body as a binary STL, thread-<n>.stl.
    if (const char *dir = std::getenv("OMAMAKE_THREAD_DUMP")) {
        static std::atomic<int> n{0};
        const manifold::MeshGL64 g = made.GetMeshGL64();
        const std::string path = std::string(dir) + "/thread-" + std::to_string(++n) + ".stl";
        if (std::FILE *f = std::fopen(path.c_str(), "wb")) {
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
            std::fprintf(stderr, "thread: Lite: threaded body written to %s (probe)\n", path.c_str());
        }
    }
    std::fprintf(stderr, "thread: Lite: %zu cut(s) made in %.2f s, %zu triangles\n", cuts.size(),
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), made.NumTri());
    return made;
}

// The cut of one thread at its site, in place (the Heavy engine's quick look at a tooth that stops: Lite's own shapes,
// so its tapered ends show as they'll be made). Empty and why when it can't be made.
Manifold threadCutter(const ThreadSite &site, const ThreadCut &cut, std::string &why) {
    ThreadCut c = cut;
    threadTaperEnds(c, site);
    const Frame frame(site);
    vec3 anchorHere(0, 0, 0);
    if (c.anchored) {
        const vec3 a = vec3(c.anchor[0], c.anchor[1], c.anchor[2]) - frame.m[3];
        anchorHere = vec3(manifold::la::dot(a, frame.m[0]), manifold::la::dot(a, frame.m[1]), manifold::la::dot(a, frame.m[2]));
    }
    Shapes made;
    if (!kindShapes(site, c, anchorHere, made, why))
        return Manifold();
    return made.cut.Transform(frame.m);
}

namespace {
// A band swept along a helix (FitSolid with lead > 0, engine.h; the Heavy engine's thread::helixBand): Fit's thread
// stopping short of its trim. Made round the z axis from the seam (as `cylinder`), then moved to its place; marked:
// its flat sides screw surfaces, its round sides cylinders, its ends planes holding the axis.
Manifold helixBand(const FitSolid &f, const vec3 &seam) {
    const vec3 d(f.dir[0], f.dir[1], f.dir[2]), out(f.out[0], f.out[1], f.out[2]), y = manifold::la::cross(d, seam);
    const double a0 = std::atan2(manifold::la::dot(out, y), manifold::la::dot(out, seam));
    const double hand = f.left ? -1 : 1;
    // its radii at u turns along: changing evenly to r0To, r1To when given (a tooth tapering out, ThreadCut::stopFade)
    const double r0End = f.r0To >= 0 ? f.r0To : f.r0, r1End = f.r1To >= 0 ? f.r1To : f.r1;
    const auto profileAt = [&](double u) {
        const double w = f.turns != 0 ? u / f.turns : 0, a = f.r0 + (r0End - f.r0) * w, b = f.r1 + (r1End - f.r1) * w;
        return std::array<manifold::vec2, 4>{manifold::vec2(a, -f.half), manifold::vec2(b, -f.half), manifold::vec2(b, f.half), manifold::vec2(a, f.half)};
    };
    const int rings = std::max(2, int(std::ceil(std::abs(f.turns) * turnSteps())) + 1);
    manifold::MeshGL64 m;
    m.numProp = 3;
    const auto angleAt = [&](double u) { return a0 + hand * 2 * M_PI * u; };
    for (int i = 0; i < rings; ++i) {
        const double u = f.turns * i / (rings - 1), a = angleAt(u), z = f.lead * u;
        for (const auto &p : profileAt(u))
            m.vertProperties.insert(m.vertProperties.end(), {p.x * std::cos(a), p.x * std::sin(a), z + p.y});
    }
    const auto tri = [&m](std::uint64_t a, std::uint64_t b, std::uint64_t c) { m.triVerts.insert(m.triVerts.end(), {a, b, c}); };
    for (int i = 0; i + 1 < rings; ++i)
        for (int j = 0; j < 4; ++j) {
            const std::uint64_t a = std::uint64_t(i * 4 + j), b = std::uint64_t(i * 4 + (j + 1) % 4), c = a + 4, e = b + 4;
            tri(a, e, b);
            tri(a, c, e);
        }
    const std::uint64_t last = std::uint64_t(rings - 1) * 4;
    tri(0, 1, 2), tri(0, 2, 3), tri(last, last + 2, last + 1), tri(last, last + 3, last + 2);
    Manifold one(m);
    if (one.Status() != Manifold::Error::NoError || one.Volume() < 0) {
        for (std::size_t t = 0; t < m.triVerts.size(); t += 3)
            std::swap(m.triVerts[t + 1], m.triVerts[t + 2]);
        one = Manifold(m);
    }
    std::vector<curves::Fit> fits;   // its round sides where they stay at one radius
    if (r0End == f.r0)
        fits.push_back(cylinderFit(f.r0));
    if (r1End == f.r1)
        fits.push_back(cylinderFit(f.r1));
    for (auto &c : fits)
        c.tol = stepTol() * f.r1 + 1e-6;   // 48 steps a turn, as the grooves
    const double z0 = -hand * f.lead * a0 / (2 * M_PI);   // the band's middle at angle 0
    for (const double side : {-f.half, f.half}) {
        curves::Fit h;
        h.surface.kind = curves::Surface::Helix;
        h.surface.e = vec3(1, 0, 0);
        h.surface.lead = hand * f.lead;
        h.surface.a = manifold::vec2(f.r0, z0 + side);
        h.surface.t = manifold::vec2(1, 0);
        h.tol = stepTol() * f.r1 + 1e-6;
        fits.push_back(h);
    }
    for (const double a : {angleAt(0), angleAt(f.turns)}) {
        curves::Fit p;
        p.surface.kind = curves::Surface::Plane;
        p.surface.c = vec3(0, 0, 0);
        p.surface.d = vec3(-std::sin(a), std::cos(a), 0);
        p.tol = 1e-9 * std::max(1.0, f.r1);
        fits.push_back(p);
    }
    return curves::tagFitted(one, fits, false, "Thread end");
}
} // namespace

// Fit's thread built by Lite itself (FitThreadBuild, engine.h): the Heavy engine's recipe, in Lite's own tagged shapes
// (each knows its cylinder, cone or plane; the grooves their screw surfaces), so the threaded part keeps its true curves.
Manifold fitThreadPiece(const FitThreadBuild &b, std::string &why) {
    const auto solidOf = [](const FitSolid &f) {
        ThreadSite at;
        for (int k = 0; k < 3; ++k)
            at.axisPoint[k] = f.at[k], at.axisDir[k] = f.dir[k];
        const vec3 seam = across(vec3(f.dir[0], f.dir[1], f.dir[2]));
        for (int k = 0; k < 3; ++k)
            at.seamDir[k] = seam[k];
        const Manifold m = f.lead > 0 ? helixBand(f, seam) : f.cone ? cone(f.r0, 0, f.r1, f.height, 0, f.height) : cylinder(f.r0, 0, f.height);
        return m.Transform(Frame(at).m);
    };
    Manifold piece;
    for (const FitSolid &f : b.base)
        piece = piece + solidOf(f);
    if (piece.Status() != Manifold::Error::NoError || piece.IsEmpty()) {
        why = "its shaft or hole couldn't be built";
        return Manifold();
    }
    std::fprintf(stderr, "lite: Fit's thread piece %.4f mm3 plain\n", piece.Volume());
    piece = thread(piece, Mesh{}, {b.cut}, why);
    if (piece.IsEmpty())
        return Manifold();
    std::fprintf(stderr, "lite: Fit's thread piece %.4f mm3 threaded\n", piece.Volume());
    for (const FitStep &st : b.steps) {
        Manifold x = solidOf(st.solid);
        if (st.less)
            x = x - solidOf(st.minus);
        piece = st.add ? piece + x : piece - x;
        std::fprintf(stderr, "lite: Fit's thread step: %s %.4f mm3 (%s), piece now %.4f mm3\n", st.add ? "added" : "taken off", x.Volume(),
                     st.solid.lead > 0 ? "stop band" : st.less ? "ring" : st.solid.cone ? "cone" : "round", piece.Volume());   // hammer test 2026-12-07
    }
    if (piece.Status() != Manifold::Error::NoError || piece.IsEmpty()) {
        why = "its ends couldn't be shaped (status " + std::to_string(int(piece.Status())) + ")";
        return Manifold();
    }
    return piece;
}

} // namespace omamake::lite
