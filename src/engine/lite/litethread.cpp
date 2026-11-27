#include "litethread.h"

#include "engine/cores.h"
#include "engine/stop.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>

#include <tbb/task_arena.h>
#include <mutex>
#include <thread>

namespace omamake::lite {
namespace {

using manifold::Manifold;
using manifold::vec3;

constexpr double kThreadShort = 0.25;   // as the Heavy engine: a thread stopping inside the body ends a quarter pitch short
constexpr int kRound = 96;              // sides a whole circle (as a sketch's circles in Lite)
constexpr int kTurnSteps = 48;          // groove steps a turn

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
Manifold cylinder(double r, double from, double to) {
    return Manifold::Cylinder(to - from, r, -1, kRound).Translate({0, 0, from});
}
// A cone round the axis, radius r0 at `at0` and r1 at `at1`, from `from` to `to` (the same slope past them).
Manifold cone(double r0, double at0, double r1, double at1, double from, double to) {
    const double slope = (r1 - r0) / (at1 - at0);
    const double ra = std::max(r0 + slope * (from - at0), 0.0), rb = std::max(r0 + slope * (to - at0), 0.0);
    return Manifold::Cylinder(to - from, ra, rb, kRound).Translate({0, 0, from});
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

// The grooves: the profile swept along the helix (the Heavy engine's thread::grooveTriangles, without OpenCascade's
// maths), each start a closed solid, made round the z axis; trimmed to trimFrom..trimTo.
Manifold grooves(const ThreadCut &cut, double trimFrom, double trimTo) {
    Manifold out;
    if (cut.profile.size() < 3 || cut.pitch <= 0)
        return out;
    const vec3 x(std::cos(1.0), std::sin(1.0), 0), y(-std::sin(1.0), std::cos(1.0), 0);   // a radian off the seam, as Heavy
    const double lead = cut.pitch * std::max(1, cut.starts);
    double yMin = 1e18, yMax = -1e18;
    for (const auto &p : cut.profile) {
        yMin = std::min(yMin, p.y);
        yMax = std::max(yMax, p.y);
    }
    const double y0 = trimFrom - lead - (yMax - yMin);
    const double turns = (trimTo - y0 + lead) / lead + 1;
    const int rings = std::max(2, int(std::ceil(turns * kTurnSteps)) + 1);
    const int n = int(cut.profile.size());
    const double hand = cut.leftHand ? -1 : 1;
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
        if (one.Status() != Manifold::Error::NoError) {   // wound the other way round (a left hand, or the profile's order)
            for (std::size_t t = 0; t < m.triVerts.size(); t += 3)
                std::swap(m.triVerts[t + 1], m.triVerts[t + 2]);
            one = Manifold(m);
        }
        out = out + one.TrimByPlane({0, 0, 1}, trimFrom).TrimByPlane({0, 0, -1}, -trimTo);
    }
    return out;
}

} // namespace

std::string cutsKey(const std::vector<ThreadCut> &cuts) {
    std::string key;
    char b[64];
    for (const ThreadCut &c : cuts) {
        for (const double v : {double(c.face), double(c.fromEnd), c.radiusTo, c.pitch, double(c.starts), double(c.leftHand), c.from, c.to,
                               c.boreRadius, c.boreTopRadius, c.headTo, c.clearRadius, double(c.chamfer), double(c.ends),
                               c.chamferSize, double(c.headJoin), c.joinSize, c.runoutDepth, c.runoutWidth}) {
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
    (void)body;   // read from the triangles as drawn
    std::vector<vec3> at, normal;
    for (std::size_t t = 0; t < shown.triangleFace.size(); ++t) {
        if (int(shown.triangleFace[t]) != face)
            continue;
        for (int k = 0; k < 3; ++k) {
            const std::size_t i = shown.indices[t * 3 + std::size_t(k)];
            at.push_back(vec3(shown.positions[i * 3], shown.positions[i * 3 + 1], shown.positions[i * 3 + 2]));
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
    const vec3 d = smallestAxis(nn);
    for (const vec3 &n : normal)
        if (std::abs(manifold::la::dot(n, d)) > 0.02) {
            why = "that face isn't round (not a cylinder)";
            return false;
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
    const vec3 centre = u * uc + v * vc;
    // A hole: the facets face the axis.
    const vec3 p0 = at.front() - centre - d * manifold::la::dot(at.front() - centre, d);
    const bool internal = manifold::la::dot(normal.front(), p0) < 0;
    // Open air just past each end, beside the wall (inside a hole's mouth, just over a shaft's free end).
    const double probe = std::clamp(0.05 * r, 0.01, 0.2);
    const auto openPast = [&](double z, double sign) {
        const vec3 p = centre + d * (z + sign * 2 * probe) + u * (0.9 * r);
        return !inside(shown, p);
    };
    const bool open0 = openPast(zMin, -1), open1 = openPast(zMax, 1);
    // The start: the open end; both open: the face's first end, or the other with `fromEnd`.
    bool flip = open0 && open1 ? fromEnd : (!open0 && open1);
    const vec3 dir = flip ? -d : d;
    const vec3 start = centre + d * (flip ? zMax : zMin);
    out = ThreadSite();
    out.internal = internal;
    for (int k = 0; k < 3; ++k) {
        out.axisPoint[k] = start[k];
        out.axisDir[k] = dir[k];
    }
    const vec3 seam = across(dir);
    for (int k = 0; k < 3; ++k)
        out.seamDir[k] = seam[k];
    out.radius = r;
    out.length = zMax - zMin;
    out.openStart = flip ? open1 : open0;
    out.openEnd = flip ? open0 : open1;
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
    struct Shapes { Manifold fill, cut, join; };
    std::map<std::string, Shapes> kinds;
    std::vector<Shapes> placed;   // each site's, moved to it
    for (ThreadCut c : cuts) {
        if (stopAsked()) {   // a newer preview asked for, or Done stopped: this one is no longer wanted
            why = "stopped";
            return Manifold();
        }
        ThreadSite s;
        if (!threadSite(body, shown, c.face, c.fromEnd, s, why))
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
        std::fprintf(stderr, "thread: %s, radius %.4f mm, %.4f long, pitch %.4f x%d, to %.4f mm (Lite; face %d, open %d %d)\n",
                     s.internal ? "hole" : "shaft", s.radius, s.length, c.pitch, c.starts, c.radiusTo, c.face, int(s.openStart), int(s.openEnd));
        const Frame frame(s);
        std::string key;
        {
            char b[64];
            for (const double v : {s.radius, s.length, double(s.openStart), double(s.openEnd), double(s.internal)}) {
                std::snprintf(b, sizeof b, "%.9g,", v);
                key += b;
            }
            ThreadCut same = c;
            same.face = 0;
            key += cutsKey({same});
        }
        if (const auto it = kinds.find(key); it != kinds.end()) {
            placed.push_back({it->second.fill.Transform(frame.m), it->second.cut.Transform(frame.m), it->second.join.Transform(frame.m)});
            continue;
        }
        Manifold fill, cut, join;
        const double len = s.length, lead = c.pitch * std::max(1, c.starts);
        const double past0 = s.openStart ? -1 : 0, past1 = s.openEnd ? len + 1 : len;
        double rOut = 0;
        for (const auto &p : c.profile)
            rOut = std::max(rOut, p.x);
        if (s.internal && c.radiusTo > 0 && std::abs(c.radiusTo - s.radius) > 1e-7) {
            fill = fill + cylinder(s.radius * 1.002 + 0.01, 0, len);   // over the old wall's facets
            cut = cut + cylinder(c.radiusTo, past0, past1);
        }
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
        double trimFrom = from < 1e-7 && s.openStart ? -lead : bored ? phaseFrom - lead : from < 1e-7 ? kThreadShort * c.pitch : from;
        double trimTo = to > len - 1e-7 && s.openEnd ? len + lead : to > len - 1e-7 ? to - kThreadShort * c.pitch : to;
        if (e.runout[0])
            trimFrom = c.runoutWidth;
        if (e.runout[1])
            trimTo = len - c.runoutWidth;
        cut = cut + grooves(c, trimFrom, trimTo);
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
    if (made.Status() != Manifold::Error::NoError || made.NumTri() == 0) {
        why = "the thread couldn't be cut";
        return Manifold();
    }
    std::fprintf(stderr, "thread: Lite: %zu cut(s) made in %.2f s, %zu triangles\n", cuts.size(),
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), made.NumTri());
    return made;
}

} // namespace omamake::lite
