#include "engine/lite/litechamfer.h"
#include "engine/lite/litecurves.h"
#include "engine/blendcorner.h"

#include "engine/cores.h"
#include "engine/stop.h"

#include <manifold/cross_section.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <mutex>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <set>
#include <unordered_map>

namespace omamake::lite {

using manifold::Manifold;
using manifold::vec3;
using manifold::vec2;
namespace la = manifold::la;

namespace {

constexpr int kCircleSides = 96;   // as Lite's circles: a rim turned round its axis; never finer across a round

// How finely a round is made (owner, 2026-11-26: "Heavy's steps + volume fix", for less memory): a step of its turn
// as the Heavy engine draws its own rounds (heavyengine.cpp: at most 0.2 radians, kAngle, and straying at most the
// model's size / 50000, kept within 0.01-0.5 mm), never finer than Lite's circles (3.75 degrees). On 22 shafts' 44
// rims: 220 000 triangles at 3.75 degrees, 85 000 at these.
double roundStep(double r, double modelSize) {
    const double deflection = std::clamp(modelSize / 50000, 0.01, 0.5);
    double step = 0.2;
    if (r > deflection / 2)
        step = std::min(step, 2 * std::acos(1 - deflection / r));
    return std::max(step, 2 * M_PI / kCircleSides);
}
int roundSteps(double span, double r, double modelSize) {
    return std::max(2, int(std::ceil(span / roundStep(r, modelSize) - 1e-9)));
}
// The volume fix: a round's in-between points set out from its centre at R (its two ends stay at r, on the faces),
// so its straight sides cut off as much as they leave: the outline holds the true round's area (the fan from the
// centre: (n - 2) R^2 sin a + 2 r R sin a = n a r^2, a = span / n), so a cut or a fill takes and adds the true
// amount. Never past the faces' planes (R cos a <= r).
double fairRadius(double r, double span, int n) {
    const double a = span / n, s = std::sin(a);
    if (n < 2 || s < 1e-12)
        return r;
    double R;
    if (n == 2) {
        R = r * a / s;
    } else {
        const double A = (n - 2) * s, B = 2 * r * s, C = -double(n) * a * r * r;
        R = (-B + std::sqrt(B * B - 4 * A * C)) / (2 * A);
    }
    return std::min(R, r / std::cos(a));
}
// A ball of r as Manifold's, its sides as the rounds', its size set so it holds the true ball's volume.
Manifold fairSphere(double r, double modelSize) {
    const int sides = 4 * std::max(2, (roundSteps(2 * M_PI, r, modelSize) + 3) / 4);
    const double v = Manifold::Sphere(1, sides).Volume();
    return Manifold::Sphere(r * (v > 0 ? std::cbrt(4.0 / 3.0 * M_PI / v) : 1.0), sides);
}

vec3 unit(const vec3 &v) {
    const double l = la::length(v);
    return l > 0 ? v / l : vec3(0, 0, 0);
}
bool rounds(int kind) { return kind == 3 || kind == 4; }

// One edge as a bevel sees it: its chain of vertices, its two faces (f1: d1's, the angle's), and each segment's
// triangle on each face.
struct Edge {
    int id = -1;
    ChamferEdge spec;
    std::vector<std::uint64_t> chain;   // a loop without its first vertex again
    bool closed = false;
    std::uint32_t f1 = 0, f2 = 0;
    std::vector<std::size_t> t1, t2;    // segment i: chain[i] to chain[i + 1] (a loop's last back to its first)
    std::size_t segments() const { return t1.size(); }
};

bool readEdge(const Topo &topo, int id, Edge &out) {
    if (id < 0 || std::size_t(id) >= topo.edges.size())
        return false;
    const auto &line = topo.edges[std::size_t(id)];
    if (line.size() < 2)
        return false;
    out.id = id;
    out.closed = line.size() > 3 && line.front() == line.back();
    out.chain.assign(line.begin(), out.closed ? line.end() - 1 : line.end());
    const std::size_t n = out.chain.size(), segs = out.closed ? n : n - 1;
    for (std::size_t i = 0; i < segs; ++i) {
        const std::vector<std::size_t> tris = topo.trianglesOn(out.chain[i], out.chain[(i + 1) % n]);
        if (tris.size() != 2)
            return false;                                   // a free line: no two faces to bevel between
        const std::uint32_t a = topo.face[tris[0]], b = topo.face[tris[1]];
        if (a == b)
            return false;
        if (i == 0) {
            out.f1 = a;
            out.f2 = b;
        }
        if (a == out.f1 && b == out.f2) {
            out.t1.push_back(tris[0]);
            out.t2.push_back(tris[1]);
        } else if (a == out.f2 && b == out.f1) {
            out.t1.push_back(tris[1]);
            out.t2.push_back(tris[0]);
        } else {
            return false;
        }
    }
    return true;
}

// d1's face for each edge, as the Heavy engine picks it (chamferItems): of the edge's two faces, the one most of its
// selection set's edges share (a tie: the lower face number); `flip` takes the other.
void chooseRefs(std::vector<Edge> &edges) {
    std::map<int, std::map<std::uint32_t, int>> counts;
    for (const Edge &e : edges) {
        ++counts[e.spec.set][e.f1];
        ++counts[e.spec.set][e.f2];
    }
    for (Edge &e : edges) {
        const int n1 = counts[e.spec.set][e.f1], n2 = counts[e.spec.set][e.f2];
        std::uint32_t ref = n1 > n2 ? e.f1 : n2 > n1 ? e.f2 : std::min(e.f1, e.f2);
        if (e.spec.flip)
            ref = ref == e.f1 ? e.f2 : e.f1;
        if (ref != e.f1) {
            std::swap(e.f1, e.f2);
            std::swap(e.t1, e.t2);
        }
    }
}

// Which way into triangle k, square to its side a -> b: the triangle's corners run anticlockwise seen from outside,
// so its inside lies to the left of each side as they run.
vec3 inwardOf(const Topo &topo, std::size_t k, std::uint64_t a, std::uint64_t b) {
    const vec3 d = topo.pos[b] - topo.pos[a];
    bool forward = false;
    for (int c = 0; c < 3; ++c)
        if (topo.tri[k * 3 + std::size_t(c)] == a && topo.tri[k * 3 + std::size_t((c + 1) % 3)] == b)
            forward = true;
    return la::cross(topo.normal[k], forward ? d : -d);
}

// The edge at a place: the point, the way it runs, each face's outward normal and the way into it square to the edge.
struct Frame {
    vec3 p, t, n1, n2, u1, u2;
    bool ok = false;
};

Frame frameFrom(const Topo &topo, const Edge &e, const vec3 &p, const std::vector<std::size_t> &segs) {
    Frame f;
    f.p = p;
    const std::size_t n = e.chain.size();
    vec3 t(0, 0, 0), n1(0, 0, 0), n2(0, 0, 0), in1(0, 0, 0), in2(0, 0, 0);
    for (const std::size_t s : segs) {
        const std::uint64_t a = e.chain[s], b = e.chain[(s + 1) % n];
        t += unit(topo.pos[b] - topo.pos[a]);
        n1 += topo.normal[e.t1[s]];
        n2 += topo.normal[e.t2[s]];
        in1 += unit(inwardOf(topo, e.t1[s], a, b));
        in2 += unit(inwardOf(topo, e.t2[s], a, b));
    }
    f.t = unit(t);
    f.n1 = unit(n1);
    f.n2 = unit(n2);
    f.u1 = unit(la::cross(f.t, f.n1));
    f.u2 = unit(la::cross(f.t, f.n2));
    if (la::dot(f.u1, in1) < 0)
        f.u1 = -f.u1;
    if (la::dot(f.u2, in2) < 0)
        f.u2 = -f.u2;
    f.ok = la::length(f.t) > 0 && la::length(f.u1) > 0 && la::length(f.u2) > 0;
    return f;
}

// At chain vertex j: the segments either side of it.
Frame frameAt(const Topo &topo, const Edge &e, std::size_t j) {
    const std::size_t segs = e.segments();
    std::vector<std::size_t> near;
    if (e.closed || j > 0)
        near.push_back((j + segs - 1) % segs);
    if (e.closed || j < segs)
        near.push_back(j % segs);
    return frameFrom(topo, e, topo.pos[e.chain[j]], near);
}

// The cross-section at a frame: its ends on each face (a on d1's, b on the other) and, for a round, the arc between
// them (`steps` sides). As chamfer.cpp's sectionAt.
struct Section {
    vec3 a, b;
    std::vector<vec3> arc;   // a round's points between a and b
    double size = 0;
    vec3 centre{0, 0, 0};    // a round's centre and radius (the true round its points stand for)
    double r = 0;
};
bool sectionAt(const Frame &f, const ChamferEdge &c, int steps, Section &s) {
    const double phi = std::acos(std::clamp(la::dot(f.u1, f.u2), -1.0, 1.0));
    if (rounds(c.kind)) {
        if (phi < 1e-3 || phi > M_PI - 1e-3)
            return false;
        const double r = c.kind == 4 ? c.d1 / (2 * std::cos(phi / 2)) : c.d1;
        const double reach = r / std::tan(phi / 2);
        const vec3 bis = unit(f.u1 + f.u2);
        if (la::length(bis) == 0)
            return false;
        const vec3 centre = f.p + bis * (r / std::sin(phi / 2));
        s.a = f.p + f.u1 * reach;
        s.b = f.p + f.u2 * reach;
        const vec3 va = s.a - centre, vb = s.b - centre;
        const double theta = std::acos(std::clamp(la::dot(va, vb) / (r * r), -1.0, 1.0));
        const double out = fairRadius(r, theta, steps) / r;
        s.arc.clear();
        for (int i = 1; i < steps; ++i) {
            const double k = double(i) / steps;
            s.arc.push_back(theta < 1e-9 ? s.a : centre + (va * std::sin((1 - k) * theta) + vb * std::sin(k * theta)) / std::sin(theta) * out);
        }
        s.size = reach;
        s.centre = centre;
        s.r = r;
        return true;
    }
    double second = c.d1;
    if (c.kind == 1) {
        second = c.d2;
    } else if (c.kind == 2) {
        const double across = std::sin(phi + c.angle * M_PI / 180);   // law of sines, the bevel at `angle` to d1's face
        if (across < 1e-6)
            return false;
        second = c.d1 * std::sin(c.angle * M_PI / 180) / across;
    }
    s.a = f.p + f.u1 * c.d1;
    s.b = f.p + f.u2 * second;
    s.size = std::max(c.d1, second);
    return true;
}

// Sides a round's arc gets (roundStep; at least 2).
int arcSteps(const Frame &f, const ChamferEdge &c, double modelSize) {
    const double phi = std::acos(std::clamp(la::dot(f.u1, f.u2), -1.0, 1.0));
    if (phi < 1e-3 || phi > M_PI - 1e-3)
        return 2;
    const double r = c.kind == 4 ? c.d1 / (2 * std::cos(phi / 2)) : c.d1;
    return roundSteps(M_PI - phi, r, modelSize);
}

// The section's outline as the tool's: a, the arc, b, then round behind the edge, a little way out past each face
// (`out` +1: away from the body, for a cut; -1: into it, for a fill), so none of the tool's faces lies on the body's.
std::vector<vec3> outline(const Frame &f, const Section &s, double out, double margin) {
    std::vector<vec3> pts{s.a};
    pts.insert(pts.end(), s.arc.begin(), s.arc.end());
    pts.push_back(s.b);
    pts.push_back(s.b + f.n2 * (margin * out));
    pts.push_back(f.p + unit(f.n1 + f.n2) * (margin * out * 1.5));
    pts.push_back(s.a + f.n1 * (margin * out));
    return pts;
}

// A solid through these outlines in turn (all with as many points), closed round (a loop) or capped at both ends
// (fanned from each outline's corner behind the edge, its second last point).
Manifold sweep(const std::vector<std::vector<vec3>> &rings, bool closed) {
    const std::size_t k = rings.size(), m = rings.empty() ? 0 : rings[0].size();
    if (k < 2 || m < 3)
        return {};
    manifold::MeshGL64 g;
    g.numProp = 3;
    for (const auto &ring : rings) {
        if (ring.size() != m)
            return {};
        for (const vec3 &p : ring)
            for (int c = 0; c < 3; ++c)
                g.vertProperties.push_back(p[c]);
    }
    const auto id = [m](std::size_t r, std::size_t i) { return std::uint64_t(r * m + i); };
    const auto tri = [&g](std::uint64_t a, std::uint64_t b, std::uint64_t c) {
        g.triVerts.push_back(a);
        g.triVerts.push_back(b);
        g.triVerts.push_back(c);
    };
    for (std::size_t r = 0; r < (closed ? k : k - 1); ++r) {
        const std::size_t r2 = (r + 1) % k;
        for (std::size_t i = 0; i < m; ++i) {
            const std::size_t i2 = (i + 1) % m;
            tri(id(r, i), id(r2, i), id(r2, i2));
            tri(id(r, i), id(r2, i2), id(r, i2));
        }
    }
    if (!closed) {
        const std::size_t q = m - 2;
        std::vector<std::size_t> around;
        for (std::size_t j = 1; j < m; ++j)
            around.push_back((q + j) % m);
        for (std::size_t j = 0; j + 1 < around.size(); ++j) {
            tri(id(0, q), id(0, around[j]), id(0, around[j + 1]));
            tri(id(k - 1, q), id(k - 1, around[j + 1]), id(k - 1, around[j]));
        }
    }
    // Outward-facing: the signed volume positive.
    double volume = 0;
    for (std::size_t t = 0; t < g.triVerts.size(); t += 3) {
        const auto at = [&](std::size_t i) { return vec3(g.vertProperties[g.triVerts[i] * 3], g.vertProperties[g.triVerts[i] * 3 + 1], g.vertProperties[g.triVerts[i] * 3 + 2]); };
        volume += la::dot(at(t), la::cross(at(t + 1), at(t + 2)));
    }
    if (volume < 0)
        for (std::size_t t = 0; t < g.triVerts.size(); t += 3)
            std::swap(g.triVerts[t + 1], g.triVerts[t + 2]);
    Manifold made(g);
    return made.Status() == Manifold::Error::NoError ? made : Manifold();
}

// A whole round rim (a closed chain of equal sides round one axis, in one plane): its axis.
bool rimAxis(const Topo &topo, const Edge &e, vec3 &centre, vec3 &axis, double &radius) {
    if (!e.closed || e.chain.size() < 8)
        return false;
    vec3 c(0, 0, 0), normal(0, 0, 0);
    const std::size_t n = e.chain.size();
    for (std::size_t i = 0; i < n; ++i) {
        const vec3 &p = topo.pos[e.chain[i]], &q = topo.pos[e.chain[(i + 1) % n]];
        c += p;
        normal += la::cross(p, q);                       // Newell's
    }
    c /= double(n);
    axis = unit(normal);
    if (la::length(axis) == 0)
        return false;
    radius = la::length(topo.pos[e.chain[0]] - c);
    for (const std::uint64_t v : e.chain) {
        const vec3 d = topo.pos[v] - c;
        if (std::abs(la::length(d) - radius) > 1e-6 * radius + 1e-6 || std::abs(la::dot(d, axis)) > 1e-6 * radius + 1e-6)
            return false;
    }
    centre = c;
    return radius > 1e-9;
}

// The section outline turned right round the rim's axis, kept to the near side of it (a bevel or round bigger than
// the rim's radius reaches across the axis; it comes to a point there, as the Heavy engine's ringsTool), with as many
// sides as the rim and its first at the rim's first vertex, so the tool's facets meet the body's own.
Manifold turned(const std::vector<vec3> &pts, const vec3 &centre, const vec3 &axis, const vec3 &first, int sides) {
    const vec3 radial = unit((first - centre) - axis * la::dot(first - centre, axis));
    if (la::length(radial) == 0)
        return {};
    manifold::SimplePolygon flat;
    double far = 0;
    for (const vec3 &p : pts) {
        flat.push_back({la::dot(p - centre, radial), la::dot(p - centre, axis)});
        far = std::max({far, std::abs(flat.back().x), std::abs(flat.back().y)});
    }
    manifold::CrossSection cs(flat, manifold::CrossSection::FillRule::EvenOdd);
    cs = cs ^ manifold::CrossSection(manifold::Rect({0, -2 * far - 1}, {2 * far + 1, 2 * far + 1}));
    if (cs.IsEmpty())
        return {};
    Manifold ring = Manifold::Revolve(cs.ToPolygons(), sides);
    const manifold::mat3x4 place({radial, la::cross(axis, radial), axis, centre});
    return ring.Transform(place);
}

// The faces round a vertex, each one's outward normal there (its triangles' normals there, averaged).
std::map<std::uint32_t, vec3> facesAt(const Topo &topo, std::uint64_t v) {
    std::map<std::uint32_t, vec3> out;
    for (const std::size_t k : topo.trianglesAt(v))
        out[topo.face[k]] += topo.normal[k];
    for (auto &[f, n] : out)
        n = unit(n);
    return out;
}

// Where a bevel past an edge's end stops: each other face at that corner that closes it (as chamfer.cpp's endsAt),
// as the half-space to keep (normal, offset: dot(normal, x) >= offset), and a stop square across the edge where
// those faces themselves end.
std::vector<std::pair<vec3, double>> endStops(const Topo &topo, const Edge &e, bool last, const vec3 &tEnd, const vec3 &inner) {
    std::vector<std::pair<vec3, double>> out;
    const std::uint64_t v = last ? e.chain.back() : e.chain.front();
    const vec3 &at = topo.pos[v];
    const vec3 outward = last ? tEnd : -tEnd;
    bool square = false;
    std::set<std::uint32_t> closing;
    for (const auto &[f, n] : facesAt(topo, v)) {
        if (f == e.f1 || f == e.f2 || std::abs(la::dot(n, tEnd)) < 0.05)
            continue;                                   // the edge's own faces, or one running on along the edge
        closing.insert(f);
        out.emplace_back(la::dot(n, inner - at) >= 0 ? n : -n, 0.0);
        out.back().second = la::dot(out.back().first, at);
        square = square || std::abs(la::dot(n, tEnd)) > 0.9999;
    }
    if (out.empty())
        return out;
    double reach = 0;
    for (std::size_t k = 0; k < topo.face.size(); ++k)
        if (closing.count(topo.face[k]))
            for (int c = 0; c < 3; ++c)
                reach = std::max(reach, la::dot(topo.pos[topo.tri[k * 3 + std::size_t(c)]] - at, outward));
    if (!(square && reach < 1e-6))
        out.emplace_back(-outward, -la::dot(outward, at + outward * reach));
    return out;
}

// No slivers (owner, 2026-12-01: "find and fix why any sliver gets created"): a turned tool's round ends in a ring
// lying in the body's own facets (on the lines between them, where the rim's points run down the face), but Manifold's
// Revolve and the move put its points about 1e-10 mm off them, and the cut crossed the two at false points and left
// needle triangles that thin (32 a rim). Each tool point within `reach` of a body point, or else of a line of the
// triangles round the edge's own points (`near`), is put exactly on it, so the two meet as one.
Manifold snapTo(const Manifold &tool, const Topo &topo, const std::vector<std::uint64_t> &near, double reach) {
    if (tool.IsEmpty() || near.empty())
        return tool;
    std::set<std::pair<std::uint64_t, std::uint64_t>> lines;
    std::set<std::uint64_t> points;
    for (const std::uint64_t v : near)
        for (const std::size_t k : topo.trianglesAt(v))
            for (int i = 0; i < 3; ++i) {
                const std::uint64_t a = topo.tri[3 * k + std::size_t(i)], b = topo.tri[3 * k + std::size_t((i + 1) % 3)];
                lines.insert({std::min(a, b), std::max(a, b)});
                points.insert(a);
            }
    manifold::MeshGL64 gl = tool.GetMeshGL64();
    const std::size_t stride = gl.numProp;
    std::size_t moved = 0;
    for (std::size_t v = 0; v < gl.NumVert(); ++v) {
        double *q = &gl.vertProperties[v * stride];
        const vec3 p(q[0], q[1], q[2]);
        double best = reach;
        vec3 to = p;
        bool found = false;
        for (const std::uint64_t w : points)
            if (const double d = la::length(topo.pos[w] - p); d < best)
                best = d, to = topo.pos[w], found = true;
        if (!found)
            for (const auto &[a, b] : lines) {
                const vec3 A = topo.pos[a], B = topo.pos[b], ab = B - A;
                const double len2 = la::dot(ab, ab);
                if (len2 <= 0)
                    continue;
                const double t = la::dot(p - A, ab) / len2;
                if (t <= 0 || t >= 1)
                    continue;
                vec3 on = A + ab * t;
                for (int c = 0; c < 3; ++c)          // a line square to an axis: that coordinate exactly the line's
                    if (A[c] == B[c])
                        on[c] = A[c];
                if (const double d = la::length(on - p); d < best)
                    best = d, to = on, found = true;
            }
        if (found && to != p) {
            q[0] = to.x, q[1] = to.y, q[2] = to.z;
            ++moved;
        }
    }
    if (!moved)
        return tool;
    Manifold out(gl);
    return out.Status() == Manifold::Error::NoError ? out : tool;
}

// Curve marks (TrueCurve stage 2, 2026-12-01; litecurves.h, tagFitted): the exact surfaces a tool is made from.
using curves::Fit;
using curves::Surface;

// A turned tool's round or bevel: the arc (a torus about the rim's axis; a sphere when its centre is on the axis) or
// the bevel's line (a cone; a plane square to the axis or a cylinder round it when it lies so), allowing for the rim's
// own facets (`sides` round) and the round's volume fix.
std::vector<Fit> turnedFits(const std::vector<vec3> &outlinePts, const Section &s, bool round, const vec3 &centre, const vec3 &axis, int sides) {
    const auto rz = [&](const vec3 &p) { const vec3 v = p - centre; const double z = la::dot(v, axis); return vec2(la::length(v - axis * z), z); };
    double far = round ? rz(s.centre).x + s.r : 0.0;
    for (const vec3 &p : outlinePts)
        far = std::max(far, rz(p).x);
    const double sag = far * (1 - std::cos(M_PI / std::max(3, sides))), tiny = 1e-9 * std::max(1.0, far);
    const double turn = std::max(0.35, 2 * M_PI / std::max(3, sides) + 0.1);
    // A straight line of the outline turned: a cone, or a plane square to the axis, or a cylinder round it.
    const auto lineFit = [&](const vec3 &p, const vec3 &q) {
        Fit fit;
        fit.turn = turn;
        fit.tol = sag + 1e-9;
        Surface &u = fit.surface;
        const vec2 a = rz(p), b = rz(q);
        if (std::abs(a.x - b.x) <= tiny) {
            u.kind = Surface::Cylinder, u.c = centre, u.d = axis, u.r = (a.x + b.x) / 2;
        } else if (std::abs(a.y - b.y) <= tiny) {
            u.kind = Surface::Plane, u.c = centre + axis * ((a.y + b.y) / 2), u.d = axis;
        } else {
            const double k = (b.x - a.x) / (b.y - a.y);          // out from the axis per unit along it
            u.kind = Surface::Cone, u.c = centre + axis * (a.y - a.x / k), u.d = k > 0 ? axis : -axis, u.half = std::atan(std::abs(k));
        }
        return fit;
    };
    std::vector<Fit> fits;
    if (round) {
        Fit fit;
        fit.turn = turn;
        fit.tol = 0.01 * s.r + sag + 1e-9;
        Surface &u = fit.surface;
        const vec2 m = rz(s.centre);
        if (m.x < tiny)
            u.kind = Surface::Sphere, u.c = s.centre, u.r = s.r;
        else
            u.kind = Surface::Torus, u.c = centre + axis * m.y, u.d = axis, u.R = m.x, u.r = s.r;
        fits.push_back(fit);
    } else {
        fits.push_back(lineFit(s.a, s.b));
    }
    // The tool's other sides (outline(): b, out past b, behind the edge, out past a, back to a): never on the body as
    // a rule, but marked as what they are wherever a piece of one is left.
    const std::size_t m = outlinePts.size();
    for (std::size_t i = m - 4; i < m; ++i)
        fits.push_back(lineFit(outlinePts[i], outlinePts[(i + 1) % m]));
    return fits;
}

// A straight edge's round, the same all along it: the cylinder its arcs stand for (none: not straight, or its section
// changes along it, as beside a curved face that bends across the edge).
bool straightRound(const Topo &topo, const Edge &e, const std::vector<Section> &sections, Fit &fit) {
    const vec3 p0 = topo.pos[e.chain.front()], p1 = topo.pos[e.chain.back()];
    const double len = la::length(p1 - p0);
    if (e.closed || len <= 0)
        return false;
    const vec3 t = (p1 - p0) / len;
    const double tol = 1e-9 * std::max(1.0, topo.size);
    for (const std::uint64_t v : e.chain) {
        const vec3 w = topo.pos[v] - p0;
        if (la::length(w - t * la::dot(w, t)) > tol)
            return false;
    }
    for (const Section &s : sections) {
        const vec3 w = s.centre - sections.front().centre;
        if (std::abs(s.r - sections.front().r) > tol || la::length(w - t * la::dot(w, t)) > tol)
            return false;
    }
    fit.surface.kind = Surface::Cylinder;
    fit.surface.c = sections.front().centre;
    fit.surface.d = t;
    fit.surface.r = sections.front().r;
    fit.tol = 0.01 * fit.surface.r + 1e-9;
    return true;
}

// A straight edge (every chain point on one line).
bool straightEdge(const Topo &topo, const Edge &e) {
    const vec3 p0 = topo.pos[e.chain.front()], p1 = topo.pos[e.chain.back()];
    const double len = la::length(p1 - p0);
    if (e.closed || len <= 0)
        return false;
    const vec3 t = (p1 - p0) / len;
    for (const std::uint64_t v : e.chain) {
        const vec3 w = topo.pos[v] - p0;
        if (la::length(w - t * la::dot(w, t)) > 1e-9 * std::max(1.0, topo.size))
            return false;
    }
    return true;
}

// Part of a circle (an open chain of 3+ points all on one circle, as an arc of a round face's rim): its axis, and the
// steps a whole turn would take at its points' spacing (2026-12-01).
bool arcAxis(const Topo &topo, const Edge &e, vec3 &centre, vec3 &axis, double &radius, int &sides) {
    const std::size_t n = e.chain.size();
    if (e.closed || n < 3)
        return false;
    const vec3 a = topo.pos[e.chain.front()], b = topo.pos[e.chain[n / 2]], c = topo.pos[e.chain.back()];
    const vec3 ab = b - a, ac = c - a, w = la::cross(ab, ac);
    const double w2 = la::dot(w, w);
    if (!(w2 > 1e-18 * std::pow(std::max(1.0, topo.size), 4)))
        return false;   // the three in a line: straight
    centre = a + (la::cross(w, ab) * la::dot(ac, ac) + la::cross(ac, w) * la::dot(ab, ab)) / (2 * w2);
    axis = w / std::sqrt(w2);
    radius = la::length(a - centre);
    double turn = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const vec3 d = topo.pos[e.chain[i]] - centre;
        if (std::abs(la::length(d) - radius) > 1e-6 * radius + 1e-9 || std::abs(la::dot(d, axis)) > 1e-6 * radius + 1e-9)
            return false;
        if (i > 0)
            turn = std::max(turn, std::acos(std::clamp(la::dot(la::normalize(d), la::normalize(topo.pos[e.chain[i - 1]] - centre)), -1.0, 1.0)));
    }
    sides = turn > 0 ? std::max(3, int(std::lround(2 * M_PI / turn))) : 96;
    return radius > 1e-9;
}

Fit sphereFit(const vec3 &c, double r) {
    Fit fit;
    fit.surface.kind = Surface::Sphere;
    fit.surface.c = c;
    fit.surface.r = r;
    fit.tol = 0.05 * r + 1e-9;
    return fit;
}

// One edge's tool: the swept (or turned) section, and whether it comes away (an outside edge) or is added.
struct Tool {
    Manifold solid;
    bool cut = true;
    Manifold runOn;   // run on past its ends, untrimmed (where another face closed an end): a fill's corners
};

// A body's marks as its faces read them (a sliver joined to a face taking that face's; liteengine.cpp marksOf); empty
// when it has none.
std::vector<Surface> marksOf(const Manifold &body, const Topo &topo) {
    std::vector<Surface> marks = curves::surfacesOf(body);
    if (marks.size() != topo.face.size())
        return {};
    for (const auto &[k, from] : topo.markFrom)
        marks[k] = marks[from];
    return marks;
}

// An edge along a sketch curve's side (an ellipse's or a spline's Extrusion) where a face square across it (a plane
// along the side's d) meets it (2026-12-02): its frames from the curve itself, not the facets, and carried on past
// its ends along the curve, as the Heavy engine's round runs on past a spline's end (OpenCascade extends the spline;
// carried on straight instead, its corners came 0.65 mm off Heavy's).
struct CurveEdge {
    Surface side, cap;
    bool sideFirst = true;    // the side is the edge's first face (f1)
    double z = 0;             // the cap's height along side.d
    double sideOut = 1, capOut = 1, u1Way = 1, u2Way = 1;   // each normal's and in-face way's sign, as the facets say
    double way = 1;           // the curve's parameter grows along the chain (+1) or against it
    std::vector<double> at;   // each chain point's parameter
};

Frame curveFrame(const CurveEdge &k, double t) {
    Frame f;
    const Surface &s = k.side;
    const vec3 ex = s.e, ey = la::cross(s.d, s.e) * s.lead;
    const vec2 q = s.curve->at(t), tg = s.curve->tangent(t);
    if (!(la::length(tg) > 0))
        return f;
    const vec2 t2 = la::normalize(tg) * k.way, left(-t2.y, t2.x);
    f.p = s.c + ex * q.x + ey * q.y + s.d * k.z;
    f.t = ex * t2.x + ey * t2.y;
    const vec3 nSide = (ex * left.x + ey * left.y) * k.sideOut, nCap = s.d * k.capOut;
    f.n1 = k.sideFirst ? nSide : nCap;
    f.n2 = k.sideFirst ? nCap : nSide;
    f.u1 = unit(la::cross(f.t, f.n1)) * k.u1Way;
    f.u2 = unit(la::cross(f.t, f.n2)) * k.u2Way;
    f.ok = true;
    return f;
}

bool curveEdge(const Topo &topo, const Edge &e, const std::vector<Surface> *marks, const std::vector<Frame> &frames, CurveEdge &k) {
    if (!marks || marks->size() != topo.face.size() || e.t1.empty() || frames.size() != e.chain.size())
        return false;
    const double tol = 1e-7 * std::max(1.0, topo.size);
    const Surface &m1 = (*marks)[e.t1[0]], &m2 = (*marks)[e.t2[0]];
    for (std::size_t i = 0; i < e.segments(); ++i)
        if (!(*marks)[e.t1[i]].same(m1, tol) || !(*marks)[e.t2[i]].same(m2, tol))
            return false;
    k.sideFirst = m1.kind == Surface::Extrusion;
    k.side = k.sideFirst ? m1 : m2;
    k.cap = k.sideFirst ? m2 : m1;
    if (k.side.kind != Surface::Extrusion || !k.side.curve || k.cap.kind != Surface::Plane
        || std::abs(std::abs(la::dot(la::normalize(k.cap.d), k.side.d)) - 1) > 1e-9)
        return false;
    k.side.flat(k.cap.c, &k.z);
    // Each chain point's parameter (on the curve within its ends: the edge lies on the side).
    const std::size_t n = e.chain.size();
    k.at.resize(n);
    for (std::size_t j = 0; j < n; ++j) {
        double t = 0;
        const double off = k.side.curve->nearest(k.side.flat(topo.pos[e.chain[j]]), &t);
        if (off > std::max(1e-4, 1e-5 * topo.size))
            return false;
        k.at[j] = t;
    }
    // A closed edge (the whole ellipse) runs round once: its parameters in turn, unwrapped.
    if (e.closed && k.side.curve->ellipse)
        for (std::size_t j = 1; j < n; ++j)
            while (std::abs(k.at[j] - k.at[j - 1]) > M_PI)
                k.at[j] += k.at[j] > k.at[j - 1] ? -2 * M_PI : 2 * M_PI;
    // Signs from the facets' frame at the middle (the curve's own frame turns with it, so one sign each holds).
    const std::size_t m = n / 2;
    const vec2 tg = k.side.curve->tangent(k.at[m]);
    const vec3 ex = k.side.e, ey = la::cross(k.side.d, k.side.e) * k.side.lead;
    const vec3 t3 = ex * tg.x + ey * tg.y;
    k.way = la::dot(t3, frames[m].t) < 0 ? -1.0 : 1.0;
    k.sideOut = 1, k.capOut = 1, k.u1Way = 1, k.u2Way = 1;
    Frame f = curveFrame(k, k.at[m]);
    if (!f.ok)
        return false;
    const vec3 &meshSide = k.sideFirst ? frames[m].n1 : frames[m].n2, &meshCap = k.sideFirst ? frames[m].n2 : frames[m].n1;
    k.sideOut = la::dot(k.sideFirst ? f.n1 : f.n2, meshSide) < 0 ? -1.0 : 1.0;
    k.capOut = la::dot(k.sideFirst ? f.n2 : f.n1, meshCap) < 0 ? -1.0 : 1.0;
    f = curveFrame(k, k.at[m]);
    k.u1Way = la::dot(f.u1, frames[m].u1) < 0 ? -1.0 : 1.0;
    k.u2Way = la::dot(f.u2, frames[m].u2) < 0 ? -1.0 : 1.0;
    // The facets' frames all agree with the curve's (else it isn't this edge as thought).
    for (std::size_t j = 0; j < n; ++j) {
        const Frame c = curveFrame(k, k.at[j]);
        if (!c.ok || la::dot(c.t, frames[j].t) < 0.5 || la::dot(c.n1, frames[j].n1) < 0.5 || la::dot(c.n2, frames[j].n2) < 0.5)
            return false;
    }
    return true;
}

// The rings carried on past one end along the curve, as far as `run` (outermost first at the front; in order at the
// back). Empty if a section can't be made there.
std::vector<std::vector<vec3>> curveRunOn(const CurveEdge &k, bool back, double run, const ChamferEdge &spec, int steps, double out,
                                          double margin) {
    const double from = back ? k.at.back() : k.at.front();
    const double speed = la::length(k.side.curve->tangent(from));
    if (!(speed > 0))
        return {};
    const int parts = 16;
    const double dt = run / parts / speed * k.way * (back ? 1 : -1);
    std::vector<std::vector<vec3>> rings;
    for (int i = 1; i <= parts; ++i) {
        const Frame f = curveFrame(k, from + dt * i);
        Section s;
        if (!f.ok || !sectionAt(f, spec, steps, s))
            return {};
        rings.push_back(outline(f, s, out, margin));
    }
    if (!back)
        std::reverse(rings.begin(), rings.end());
    return rings;
}

// The frame turned to the faces' true surfaces (2026-12-11): the facets beside a round edge only stand for its faces,
// and on a short face (a 0.762 mm straight lip over a drafted side, the owner's Fusion STEP) their normals lean, so the
// round came out 0.0096 mm off the Heavy engine's (which reads the true faces). Where both faces at this point are one
// plane, cylinder, cone, sphere or torus each and the point lies on them, n1, n2, t, u1 and u2 come from those surfaces,
// each turned the way the facets say. Anything else keeps the facets' frame.
void trueFrame(const Topo &topo, const Edge &e, std::size_t j, const std::vector<Surface> &marks, Frame &f) {
    const std::size_t segs = e.segments(), n = e.chain.size();
    std::vector<std::size_t> near;
    if (e.closed || j > 0)
        near.push_back((j + segs - 1) % segs);
    if (e.closed || j < segs)
        near.push_back(j % segs);
    if (near.empty() || marks.size() != topo.face.size() || n < 2)
        return;
    const double tol = 1e-7 * std::max(1.0, topo.size), onTol = 1e-5 * std::max(1.0, topo.size);
    const auto exact = [](const Surface &m) {
        return m.kind == Surface::Plane || m.kind == Surface::Cylinder || m.kind == Surface::Cone || m.kind == Surface::Sphere
               || m.kind == Surface::Torus;
    };
    const Surface &m1 = marks[e.t1[near[0]]], &m2 = marks[e.t2[near[0]]];
    if (!exact(m1) || !exact(m2))
        return;
    for (const std::size_t s : near)
        if (!marks[e.t1[s]].same(m1, tol) || !marks[e.t2[s]].same(m2, tol))
            return;
    vec3 n1, n2;
    if (m1.off(f.p, &n1) > onTol || m2.off(f.p, &n2) > onTol)
        return;
    n1 = unit(n1), n2 = unit(n2);
    if (la::dot(n1, f.n1) < 0)
        n1 = -n1;
    if (la::dot(n2, f.n2) < 0)
        n2 = -n2;
    vec3 t = la::cross(n1, n2);
    if (la::length(t) < 1e-6 || la::dot(n1, f.n1) < 0.9 || la::dot(n2, f.n2) < 0.9)
        return;
    t = unit(t);
    if (la::dot(t, f.t) < 0)
        t = -t;
    vec3 u1 = unit(la::cross(t, n1)), u2 = unit(la::cross(t, n2));
    if (la::dot(u1, f.u1) < 0)
        u1 = -u1;
    if (la::dot(u2, f.u2) < 0)
        u2 = -u2;
    f.t = t, f.n1 = n1, f.n2 = n2, f.u1 = u1, f.u2 = u2;
}

// `square`: that end (front, back) stops square across at its last point, a patch joining it there. `marks`: the
// body's (marksOf), for an edge along a sketch curve.
bool edgeTool(const Topo &topo, const Edge &e, Tool &tool, std::string &why, std::array<bool, 2> square = {false, false},
              const std::vector<Surface> *marks = nullptr) {
    const std::size_t n = e.chain.size();
    std::vector<Frame> frames(n);
    int steps = 2;
    for (std::size_t j = 0; j < n; ++j) {
        frames[j] = frameAt(topo, e, j);
        if (!frames[j].ok) {
            why = "the faces beside the edge can't say where the bevel lies";
            return false;
        }
        if (rounds(e.spec.kind))
            steps = std::max(steps, arcSteps(frames[j], e.spec, topo.size));
    }
    CurveEdge onCurve;
    const bool curve = curveEdge(topo, e, marks, frames, onCurve);
    if (curve)
        for (std::size_t j = 0; j < n; ++j) {
            frames[j] = curveFrame(onCurve, onCurve.at[j]);   // its point on the curve exactly (the body's own, to rounding)
        }
    else if (marks)
        for (std::size_t j = 0; j < n; ++j)
            trueFrame(topo, e, j, *marks, frames[j]);
    // Outside or inside: the other face turns away from d1's face's outside (an outside edge) or toward it.
    const Frame &mid = frames[n / 2];
    tool.cut = la::dot(mid.u2, mid.n1) < 0;
    std::vector<Section> sections(n);
    double size = 1e-3;
    for (std::size_t j = 0; j < n; ++j) {
        if (!sectionAt(frames[j], e.spec, steps, sections[j])) {
            why = "the faces beside the edge are too nearly flat to bevel";
            return false;
        }
        size = std::max(size, sections[j].size);
    }
    const double out = tool.cut ? 1 : -1, margin = std::clamp(size * 0.05, 1e-3, 1.0);
    vec3 centre, axis;
    double radius = 0;
    if (rimAxis(topo, e, centre, axis, radius)) {
        const std::vector<vec3> pts = outline(frames[0], sections[0], out, margin);
        tool.solid = curves::tagFitted(snapTo(turned(pts, centre, axis, topo.pos[e.chain[0]], int(n)), topo, e.chain, 1e-6 * std::max(1.0, topo.size)),
                                       turnedFits(pts, sections[0], rounds(e.spec.kind), centre, axis, int(n)), false,
                                       rounds(e.spec.kind) ? "Fillet rim" : "Chamfer rim");
        if (tool.solid.IsEmpty())
            why = "the turned section couldn't be made";
        return !tool.solid.IsEmpty();
    }
    std::vector<std::vector<vec3>> rings;
    for (std::size_t j = 0; j < n; ++j)
        rings.push_back(outline(frames[j], sections[j], out, margin));
    std::vector<std::pair<vec3, double>> stops;
    if (!e.closed) {
        // Past an end another face closes, the section runs on and is trimmed back by that face.
        const vec3 inner = (topo.pos[e.chain[(n - 1) / 2]] + topo.pos[e.chain[n / 2 == (n - 1) / 2 ? n / 2 + (n > 1 ? 1 : 0) : n / 2]]) / 2.0;
        const double run = 3 * size;
        const auto front = square[0] ? std::vector<std::pair<vec3, double>>() : endStops(topo, e, false, frames.front().t, inner);
        const auto back = square[1] ? std::vector<std::pair<vec3, double>>() : endStops(topo, e, true, frames.back().t, inner);
        // Along a sketch curve: carried on along the curve (curveRunOn); else straight on.
        std::vector<std::vector<vec3>> frontOn, backOn;
        if (curve && !front.empty())
            frontOn = curveRunOn(onCurve, false, run, e.spec, steps, out, margin);
        if (curve && !back.empty())
            backOn = curveRunOn(onCurve, true, run, e.spec, steps, out, margin);
        if (!front.empty() && !frontOn.empty()) {
            rings.insert(rings.begin(), frontOn.begin(), frontOn.end());
        } else if (!front.empty()) {
            std::vector<vec3> ring = rings.front();
            for (vec3 &p : ring)
                p -= frames.front().t * run;
            rings.insert(rings.begin(), ring);
        }
        if (!back.empty() && !backOn.empty()) {
            rings.insert(rings.end(), backOn.begin(), backOn.end());
        } else if (!back.empty()) {
            std::vector<vec3> ring = rings.back();
            for (vec3 &p : ring)
                p += frames.back().t * run;
            rings.push_back(ring);
        }
        stops = front;
        stops.insert(stops.end(), back.begin(), back.end());
    }
    tool.solid = sweep(rings, e.closed);
    // Marked along a straight edge (its round a cylinder, every other side flat), and along part of a circle whose
    // section is the same all along it (2026-12-01: the round a torus or ball, the bevel a cone, plane or cylinder
    // about the circle's axis, as a whole rim's; the trims planes); else left unmarked, never guessed (an ellipse, a
    // thread's end or a spline: no exact surface of that kind, as the Heavy engine's splines).
    Fit cylinder;
    const bool round = rounds(e.spec.kind);
    const bool straight = round ? straightRound(topo, e, sections, cylinder) : straightEdge(topo, e);
    std::vector<Fit> fits = round && straight ? std::vector<Fit>{cylinder} : std::vector<Fit>{};
    bool arc = false;
    if (!straight) {
        vec3 c, ax;
        double r = 0;
        int sides = 96;
        const bool onArc = arcAxis(topo, e, c, ax, r, sides);
        if (curves::checking())
            std::fprintf(stderr, "truecurve: %s along %zu points: %s\n", round ? "Fillet" : "Chamfer", n, onArc ? "an arc" : "not an arc");
        if (onArc) {
            // The same section all along: each one's ends (and a round's centre) at the same distance out and along.
            const auto rz = [&](const vec3 &p) { const vec3 v = p - c; const double z = la::dot(v, ax); return vec2(la::length(v - ax * z), z); };
            const double tol = 1e-6 * std::max(1.0, topo.size);
            // Its two end sections are left out: an end's frame comes from its one facet (half a step turned); every
            // triangle is still checked against the surfaces by itself (tagFitted).
            arc = n >= 3;
            const Section &s1 = sections[1];
            for (std::size_t j = 1; j + 1 < n; ++j) {
                const Section &x = sections[j];
                arc = arc && la::length(rz(x.a) - rz(s1.a)) <= tol && la::length(rz(x.b) - rz(s1.b)) <= tol
                      && (!round || la::length(rz(x.centre) - rz(s1.centre)) <= tol);
            }
            if (curves::checking() && !arc)
                std::fprintf(stderr, "truecurve: its section changes along it: not marked\n");
            if (arc) {
                const std::size_t m = n / 2;
                fits = turnedFits(outline(frames[m], sections[m], out, margin), sections[m], round, c, ax, sides);
                // Its open ends' caps: each end outline lies square to the edge there (every one of its points set out
                // from the edge's point along ways square to it), so each cap is that plane exactly.
                for (const std::size_t j : {std::size_t(0), rings.size() - 1}) {
                    Fit f;
                    f.surface.kind = Surface::Plane;
                    f.surface.d = la::normalize(la::cross(rings[j][1] - rings[j][0], rings[j][rings[j].size() - 2] - rings[j][0]));
                    f.surface.c = rings[j][0];
                    bool flat = la::length(f.surface.d) > 0.5;
                    for (const vec3 &q : rings[j])
                        flat = flat && f.surface.off(q) <= 1e-9 * std::max(1.0, topo.size);
                    f.tol = 1e-9 * std::max(1.0, topo.size);
                    if (flat && !e.closed)
                        fits.push_back(f);
                }
                for (const auto &[normal, offset] : stops) {
                    Fit f;
                    f.surface.kind = Surface::Plane;
                    f.surface.d = normal;
                    f.surface.c = normal * offset;
                    f.tol = 1e-9 * std::max(1.0, topo.size);
                    fits.push_back(f);
                }
            }
        }
    }
    // Along a sketch curve (2026-12-02): the round or bevel swept along it (Surface::Swept), its section the same all
    // along in (out from the curve, height); the trims planes.
    if (curve && !straight && !arc) {
        Surface sw = onCurve.side;
        sw.kind = Surface::Swept;
        const double tol = 1e-6 * std::max(1.0, topo.size);
        const auto wz = [&](const vec3 &p) { return sw.across(p); };
        const Section &s0 = sections[n / 2];
        bool same = true;
        if (round) {
            sw.a = wz(s0.centre), sw.r = s0.r;
            for (const Section &x : sections)
                same = same && la::length(wz(x.centre) - sw.a) <= tol && std::abs(x.r - sw.r) <= tol;
        } else {
            sw.a = wz(s0.a), sw.t = wz(s0.b) - sw.a, sw.r = 0;
            for (const Section &x : sections)
                same = same && la::length(wz(x.a) - sw.a) <= tol && la::length(wz(x.b) - (sw.a + sw.t)) <= tol;
        }
        if (curves::checking())
            std::fprintf(stderr, "truecurve: %s along a sketch curve (%zu points): %s\n", round ? "Fillet" : "Chamfer", n,
                         same ? "swept" : "its section changes along it: not marked");
        if (same) {
            // How far the facets stand off it: each ring's points and the middles between rings.
            double sag = 0;
            for (std::size_t j = 0; j + 1 < rings.size(); ++j)
                for (std::size_t i = 0; i + 3 < rings[j].size(); ++i) {   // the section's own points (a, the arc, b)
                    sag = std::max(sag, sw.off(rings[j][i]));
                    sag = std::max(sag, sw.off((rings[j][i] + rings[j + 1][i]) / 2.0));
                }
            Fit f;
            f.surface = sw;
            f.tol = sag * 1.5 + (round ? 0.01 * sw.r : 0.0) + 1e-9;
            f.turn = std::max(0.35, M_PI / steps + 0.1);
            fits = {f};
            // The tool's other sides (outline(): b, out past b, behind the edge, out past a, back to a), each a line
            // in (w, z) swept along: a plane where it keeps its height, else a straight section swept. Never on the
            // body as a rule, but marked as what they are wherever a scrap of one is left (a hollow stretch of the
            // curve: the strip out past a touches the side's facets along their chords), so the sliver rule can
            // join it to the face it lies on (as turnedFits marks a rim's).
            const std::vector<vec3> &ring = rings[rings.size() / 2];
            const std::size_t m = ring.size();
            for (std::size_t i = m - 4; i < m; ++i) {
                const vec2 p = wz(ring[i]), q = wz(ring[(i + 1) % m]);
                Fit side;
                side.tol = f.tol;
                side.turn = f.turn;
                if (std::abs(p.y - q.y) <= tol) {
                    side.surface.kind = Surface::Plane;
                    side.surface.d = sw.d;
                    side.surface.c = sw.c + sw.d * ((p.y + q.y) / 2);
                } else {
                    side.surface = sw;
                    side.surface.r = 0;
                    side.surface.a = p;
                    side.surface.t = q - p;
                }
                fits.push_back(side);
            }
            for (const auto &[normal, offset] : stops) {
                Fit p;
                p.surface.kind = Surface::Plane;
                p.surface.d = normal;
                p.surface.c = normal * offset;
                p.tol = 1e-9 * std::max(1.0, topo.size);
                fits.push_back(p);
            }
            arc = true;   // marked as an arc's is (below)
        }
    }
    const char *what = round ? (arc ? "Fillet arc" : "Fillet") : (arc ? "Chamfer arc" : "Chamfer");
    if (straight)
        tool.solid = curves::tagFitted(tool.solid, fits, true, what);
    else if (arc)
        tool.solid = curves::tagFitted(tool.solid, fits, false, what);
    if (!tool.cut && !stops.empty())
        tool.runOn = tool.solid;
    for (const auto &[normal, offset] : stops)
        tool.solid = tool.solid.TrimByPlane(normal, offset);
    if ((straight || arc) && !stops.empty())
        tool.solid = curves::tagFitted(tool.solid, fits, straight, what);
    if (tool.solid.IsEmpty())
        why = "the swept section couldn't be made";
    return !tool.solid.IsEmpty();
}

// A point's axis: the way out of it making the same angle with every face round it (n . n_i = 1, least squares,
// then made unit; one face: its normal). False on an inside corner.
bool pointAxis(const std::map<std::uint32_t, vec3> &faces, vec3 &axis) {
    double a[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, r[3] = {0, 0, 0};
    vec3 sum(0, 0, 0);
    for (const auto &[f, n] : faces) {
        sum += n;
        for (int i = 0; i < 3; ++i) {
            r[i] += n[i];
            for (int j = 0; j < 3; ++j)
                a[i][j] += n[i] * n[j];
        }
    }
    const double det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
                     + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if (faces.size() >= 3 && std::abs(det) > 1e-9) {
        vec3 x;
        for (int c = 0; c < 3; ++c) {
            double m[3][3];
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    m[i][j] = j == c ? r[i] : a[i][j];
            x[c] = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                    + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])) / det;
        }
        axis = unit(x);
    } else {
        axis = unit(sum);
    }
    if (la::length(axis) == 0)
        return false;
    for (const auto &[f, n] : faces)
        if (la::dot(n, axis) <= 1e-6)
            return false;
    return true;
}

// A box about `at` reaching `half` each way.
Manifold around(const vec3 &at, double half) {
    return Manifold::Cube(vec3(2 * half, 2 * half, 2 * half), true).Translate(at);
}

// A point's cut (GB-053's): a flat across its axis `size` in, or a ball of that radius tangent to every face round it
// (Chord: the circle it touches the faces in that wide) and what lies past where it touches them.
bool pointTool(const Topo &topo, const ChamferEdge &c, Manifold &tool, vec3 *spot) {
    if (c.point < 0 || std::size_t(c.point) >= topo.points.size())
        return false;
    const vec3 &v = topo.pos[topo.points[std::size_t(c.point)]];
    const std::map<std::uint32_t, vec3> faces = facesAt(topo, topo.points[std::size_t(c.point)]);
    vec3 n;
    if (!pointAxis(faces, n))
        return false;
    double k = 0;
    for (const auto &[f, m] : faces)
        k += la::dot(m, n);
    k /= double(faces.size());                          // cos of the angle between the axis and each face's normal
    if (!rounds(c.kind)) {
        if (spot)
            *spot = v - n * c.d1;
        tool = curves::tagFitted(around(v, 4 * c.d1 + 1).TrimByPlane(n, la::dot(n, v) - c.d1), {}, true, "Chamfer point");
        return !tool.IsEmpty();
    }
    const double sine = std::sqrt(std::max(0.0, 1 - k * k));
    const double r = c.kind == 4 ? (sine > 1e-9 ? c.d1 / (2 * sine) : c.d1) : c.d1;
    const double h = r / std::max(k, 1e-9);             // the ball's centre that far in along the axis
    const vec3 centre = v - n * h;
    const double depth = h - r * k;                     // where it touches the faces
    if (spot)
        *spot = centre + n * r;
    tool = curves::tagFitted(around(v, h + 2 * r + 1).TrimByPlane(n, la::dot(n, v) - depth), {}, true, "Fillet point")
           - curves::tagFitted(fairSphere(r, topo.size).Translate(centre), {sphereFit(centre, r)}, false, "Fillet point ball");
    return !tool.IsEmpty();
}

// A ball corner where three rounds meet (centre c, `radius`, the corner `at`): what lies between the ball and the
// corner. The faces' planes moved through c bound a three-sided cone from c toward the corner; within it, the ball's
// own piece (a spherical triangle, its sides stepped as the rounds' arcs, so their points meet) comes off
// a pyramid reaching past the corner. Both convex, so each is a hull: a few hundred triangles, not a whole sphere's
// 4608 (owner, 2026-11-26: "make sure it stays fast").
Manifold ballCorner(const vec3 &c, double radius, const vec3 &at, const std::map<std::uint32_t, vec3> &normals,
                    const std::set<std::uint32_t> &faces, double modelSize) {
    std::vector<vec3> n;
    for (const std::uint32_t f : faces) {
        const auto it = normals.find(f);
        if (it == normals.end())
            return {};
        n.push_back(it->second);
    }
    // The cone's edges: where two of the planes meet, the way the third plane's side lies.
    vec3 d[3];
    for (int k = 0; k < 3; ++k) {
        const vec3 &a = n[std::size_t((k + 1) % 3)], &b = n[std::size_t((k + 2) % 3)];
        d[k] = unit(la::cross(a, b));
        if (la::length(d[k]) == 0)
            return {};
        if (la::dot(d[k], n[std::size_t(k)]) < 0)
            d[k] = -d[k];
        if (la::dot(d[k], n[std::size_t(k)]) < 1e-6)
            return {};
    }
    const auto slerp = [](const vec3 &p, const vec3 &q, double t) {
        const double w = std::acos(std::clamp(la::dot(p, q), -1.0, 1.0));
        return w < 1e-9 ? p : (p * std::sin((1 - t) * w) + q * std::sin(t * w)) / std::sin(w);
    };
    const auto span = [](const vec3 &p, const vec3 &q) { return std::acos(std::clamp(la::dot(p, q), -1.0, 1.0)); };
    const double widest = std::max({span(d[0], d[1]), span(d[1], d[2]), span(d[0], d[2])});
    const int steps = roundSteps(widest, radius, modelSize);
    // Its sides' in-between points as the rounds' (fairRadius, so they meet); the points inside it set out so the
    // piece holds the true ball's (the cone over the spherical triangle: solid angle x r^3 / 3), found in a few tries.
    const double side01 = fairRadius(radius, span(d[0], d[1]), steps), side02 = fairRadius(radius, span(d[0], d[2]), steps),
                 side12 = fairRadius(radius, span(d[1], d[2]), steps);
    const auto points = [&](double inside) {
        std::vector<vec3> ball{c};
        for (int i = 0; i <= steps; ++i) {
            const double t = double(i) / steps;
            const vec3 p = slerp(d[0], d[1], t), q = slerp(d[0], d[2], t);
            for (int j = 0; j <= i; ++j) {
                const bool corner = i == 0 || (i == steps && (j == 0 || j == i));
                const double R = corner ? radius : i == steps ? side12 : j == 0 ? side01 : j == i ? side02 : inside;
                ball.push_back(c + unit(i ? slerp(p, q, double(j) / i) : p) * R);
            }
        }
        return ball;
    };
    const double omega = 2 * std::atan2(std::abs(la::dot(d[0], la::cross(d[1], d[2]))),
                                        1 + la::dot(d[0], d[1]) + la::dot(d[1], d[2]) + la::dot(d[2], d[0]));
    const double want = omega * radius * radius * radius / 3;
    double lo = radius, hi = std::max({side01, side02, side12}) * 1.05;
    Manifold ball = Manifold::Hull(points(lo));
    if (steps > 2 && ball.Volume() < want) {
        for (int k = 0; k < 6; ++k) {          // halves the gap each time: within 1/64 of it
            const double mid = (lo + hi) / 2;
            Manifold tried = Manifold::Hull(points(mid));
            (tried.Volume() < want ? lo : hi) = mid;
            ball = std::move(tried);
        }
    }
    const double reach = 4 * (la::length(at - c) + radius) + 1;
    const std::vector<vec3> pyramid{c, c + d[0] * reach, c + d[1] * reach, c + d[2] * reach};
    return curves::tagFitted(Manifold::Hull(pyramid), {}, true, "Fillet corner")
           - curves::tagFitted(ball, {sphereFit(c, radius)}, true, "Fillet corner ball");
}

// Tools as one solid: those whose boxes touch no other's simply put together (Manifold's Compose, no Boolean: the
// rims of 22 shafts never meet), the rest joined by a Boolean.
Manifold together(std::vector<Manifold> &tools) {
    if (tools.size() == 1)
        return tools[0];
    std::vector<manifold::Box> boxes;
    for (const Manifold &m : tools)
        boxes.push_back(m.BoundingBox());
    std::vector<Manifold> apart, meeting;
    for (std::size_t i = 0; i < tools.size(); ++i) {
        bool alone = true;
        for (std::size_t k = 0; k < tools.size() && alone; ++k)
            alone = k == i || !boxes[i].DoesOverlap(boxes[k]);
        (alone ? apart : meeting).push_back(std::move(tools[i]));
    }
    if (!meeting.empty())
        apart.push_back(meeting.size() == 1 ? meeting[0] : Manifold::BatchBoolean(meeting, manifold::OpType::Add));
    return apart.size() == 1 ? apart[0] : Manifold::Compose(apart);
}

// Two added rounds (or bevels, on inside edges) meeting at an end: each run on past it, and where both lie, kept
// (as OpenCascade: round a boss's foot and its corners take the lower of the two).
std::vector<Manifold> fillCorners(const std::vector<Edge> &edges, const std::vector<Tool> &tools, const std::vector<char> &ok) {
    std::map<std::uint64_t, std::vector<std::size_t>> ends;
    for (std::size_t i = 0; i < edges.size(); ++i)
        if (ok[i] && !tools[i].cut && !tools[i].runOn.IsEmpty() && !edges[i].closed) {
            ends[edges[i].chain.front()].push_back(i);
            ends[edges[i].chain.back()].push_back(i);
        }
    std::vector<Manifold> out;
    for (const auto &[v, at] : ends)
        for (std::size_t a = 0; a < at.size(); ++a)
            for (std::size_t b = a + 1; b < at.size(); ++b)
                if (at[a] != at[b])
                    out.push_back(tools[at[a]].runOn ^ tools[at[b]].runOn);
    return out;
}

// The two faces either side of an edge (by its first line).
std::pair<std::uint32_t, std::uint32_t> facesOf(const Topo &t, int id) {
    const auto &line = t.edges[std::size_t(id)];
    const std::vector<std::size_t> tris = t.trianglesOn(line[0], line[1]);
    if (tris.size() != 2)
        return {UINT32_MAX, UINT32_MAX};
    return {t.face[tris[0]], t.face[tris[1]]};
}

// An inside edge (its faces meeting in a hollow), not a smooth one.
bool hollow(const Topo &t, int id) {
    Edge e;
    if (!readEdge(t, id, e))
        return false;
    const Frame f = frameAt(t, e, e.chain.size() / 2);
    return f.ok && la::dot(f.u2, f.n1) > 1e-3;
}

// Added rounds meeting cut ones (a boss's foot rounded with its upright edges): made on the body the cuts left, along
// the edge there, which now runs on round each cut corner (OpenCascade's foot round follows the upright's round or
// bevel). Each added edge found again by its own lines, then followed on along hollow edges between the same face
// and a face the cuts made. `lost`: those not found again.
std::vector<Manifold> footAfterCuts(const Manifold &cutBody, const Topo &before, const std::vector<Edge> &edges,
                                    const std::vector<Tool> &tools, const std::vector<char> &ok, ChamferCorner corner,
                                    std::vector<int> &lost) {
    const Topo after = topology(cutBody);
    const std::vector<Surface> afterMarks = marksOf(cutBody, after);
    const std::set<std::uint32_t> old(before.source.begin(), before.source.end());
    std::unordered_map<std::uint64_t, std::vector<int>> endsAt;
    for (std::size_t i = 0; i < after.edges.size(); ++i) {
        const auto &l = after.edges[i];
        if (l.size() >= 2 && !(l.size() > 3 && l.front() == l.back())) {
            endsAt[l.front()].push_back(int(i));
            endsAt[l.back()].push_back(int(i));
        }
    }
    const auto madeByCuts = [&](int id, std::uint32_t face) {
        const auto &line = after.edges[std::size_t(id)];
        for (const std::size_t k : after.trianglesOn(line[0], line[1]))
            if (after.face[k] == face)
                return old.count(after.source[k]) == 0;
        return false;
    };
    std::vector<Edge> again;
    std::vector<char> grown;   // followed on round a cut corner (not one of the edge's own lines)
    std::set<int> taken;
    for (std::size_t i = 0; i < edges.size(); ++i) {
        if (!ok[i] || tools[i].cut)
            continue;
        const Edge &e = edges[i];
        // Its own lines, where the cuts left them (shortened where a cut took its end): the edges with a line lying
        // along it.
        std::vector<int> found;
        const std::size_t n = e.chain.size();
        vec3 lo = before.pos[e.chain[0]], hi = lo;
        for (const std::uint64_t v : e.chain) {
            lo = la::min(lo, before.pos[v]);
            hi = la::max(hi, before.pos[v]);
        }
        const double slack = 1e-6 * std::max(1.0, la::maxelem(hi - lo));
        const auto onIt = [&](const vec3 &m) {
            if (la::any(la::less(m, lo - slack)) || la::any(la::greater(m, hi + slack)))
                return false;
            for (std::size_t k = 0; k < e.segments(); ++k) {
                const vec3 a = before.pos[e.chain[k]], b = before.pos[e.chain[(k + 1) % n]], d = b - a;
                const double t = std::clamp(la::dot(m - a, d) / std::max(la::dot(d, d), 1e-300), 0.0, 1.0);
                if (la::length(m - (a + d * t)) < slack)
                    return true;
            }
            return false;
        };
        for (std::size_t j = 0; j < after.edges.size(); ++j) {
            const auto &l = after.edges[j];
            if (l.size() < 2 || taken.count(int(j)))
                continue;
            if (onIt((after.pos[l[0]] + after.pos[l[1]]) / 2.0))
                found.push_back(int(j));
        }
        if (found.empty()) {
            lost.push_back(e.id);
            continue;
        }
        // d1's face again: the one facing as e's did.
        vec3 ref(0, 0, 0);
        for (const std::size_t k : e.t1)
            ref += before.normal[k];
        ref = unit(ref);
        std::vector<int> todo;
        for (const int id : found) {
            Edge g;
            if (!readEdge(after, id, g))
                continue;
            if (la::dot(after.normal[g.t2[0]], ref) > la::dot(after.normal[g.t1[0]], ref)) {
                std::swap(g.f1, g.f2);
                std::swap(g.t1, g.t2);
            }
            g.spec = e.spec;
            taken.insert(id);
            again.push_back(g);
            grown.push_back(0);
            todo.push_back(int(again.size() - 1));
        }
        // On round the cut corners.
        while (!todo.empty()) {
            const Edge g = again[std::size_t(todo.back())];
            todo.pop_back();
            if (g.closed)
                continue;
            for (const std::uint64_t end : {g.chain.front(), g.chain.back()}) {
                const auto at = endsAt.find(end);
                if (at == endsAt.end())
                    continue;
                for (const int h : at->second) {
                    if (taken.count(h))
                        continue;
                    const auto [p, q] = facesOf(after, h);
                    const bool sharesP = p == g.f1 || p == g.f2, sharesQ = q == g.f1 || q == g.f2;
                    if (sharesP == sharesQ)
                        continue;
                    const std::uint32_t shared = sharesP ? p : q, other = sharesP ? q : p;
                    if (!madeByCuts(h, other) || !hollow(after, h))
                        continue;
                    Edge next;
                    if (!readEdge(after, h, next))
                        continue;
                    // d1's face: the shared face if it was g's, else the face the cuts made.
                    const std::uint32_t want = shared == g.f1 ? shared : other;
                    if (next.f1 != want) {
                        std::swap(next.f1, next.f2);
                        std::swap(next.t1, next.t2);
                    }
                    next.spec = e.spec;
                    taken.insert(h);
                    again.push_back(next);
                    grown.push_back(1);
                    todo.push_back(int(again.size() - 1));
                }
            }
        }
    }
    // Bevels with Chamfer (or Blend) corners: round a cut corner, one flat from where the bevel stops on one side
    // to where it starts again on the other (as OpenCascade), not a bevel of its own along each new short edge.
    std::vector<Manifold> patches;
    const bool patch = !again.empty() && !rounds(again.front().spec.kind) && corner != ChamferCorner::Miter;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> grownAt, ownAt;
    if (patch) {
        for (std::size_t i = 0; i < again.size(); ++i) {
            if (again[i].closed)
                continue;
            auto &into = grown[i] ? grownAt : ownAt;
            into[again[i].chain.front()].push_back(i);
            into[again[i].chain.back()].push_back(i);
        }
        // The section's outline at one end of one of the edge's own lines (as its tool has it there).
        const auto ring = [&](std::size_t i, std::uint64_t v, std::vector<vec3> &out) {
            const Edge &e = again[i];
            const Frame f = frameAt(after, e, e.chain.front() == v ? 0 : e.chain.size() - 1);
            Section sec;
            if (!f.ok || !sectionAt(f, e.spec, 2, sec))
                return false;
            const std::vector<vec3> pts = outline(f, sec, -1, std::clamp(sec.size * 0.05, 1e-3, 1.0));
            out.insert(out.end(), pts.begin(), pts.end());
            return true;
        };
        std::set<std::pair<std::uint64_t, std::uint64_t>> joined;
        for (const auto &[v, own] : ownAt) {
            const auto g = grownAt.find(v);
            if (g == grownAt.end() || own.size() != 1 || g->second.size() != 1)
                continue;
            // Along the grown edges to where an own line starts again.
            std::uint64_t at = v;
            std::size_t via = g->second[0];
            bool reached = false;
            for (std::size_t guard = 0; guard < again.size() + 1; ++guard) {
                const Edge &e = again[via];
                at = e.chain.front() == at ? e.chain.back() : e.chain.front();
                if (ownAt.count(at)) {
                    reached = true;
                    break;
                }
                const auto more = grownAt.find(at);
                if (more == grownAt.end() || more->second.size() != 2)
                    break;
                via = more->second[0] == via ? more->second[1] : more->second[0];
            }
            if (!reached || at == v || !joined.insert({std::min(v, at), std::max(v, at)}).second)
                continue;
            std::vector<vec3> pts;
            if (ownAt.at(at).size() == 1 && ring(own[0], v, pts) && ring(ownAt.at(at)[0], at, pts))
                patches.push_back(Manifold::Hull(pts));
        }
    }
    std::vector<Tool> made(again.size());
    std::vector<std::string> whys(again.size());
    std::vector<char> good(again.size(), 0);
    tbb::parallel_for(std::size_t(0), again.size(), [&](std::size_t i) {
        if (patch && grown[i])
            return;
        std::array<bool, 2> square{false, false};
        if (patch && !again[i].closed)
            square = {grownAt.count(again[i].chain.front()) > 0, grownAt.count(again[i].chain.back()) > 0};
        good[i] = edgeTool(after, again[i], made[i], whys[i], square, &afterMarks) && !made[i].cut;
        if (good[i])
            made[i].solid.NumTri();
    });
    std::vector<Manifold> out = fillCorners(again, made, good);
    for (std::size_t i = 0; i < again.size(); ++i)
        if (good[i])
            out.push_back(std::move(made[i].solid));
    for (Manifold &m : patches)
        out.push_back(std::move(m));
    std::fprintf(stderr, "chamfer: Lite: the foot after the cuts: %zu edge(s) along it, %zu not found again\n", again.size(), lost.size());
    return out;
}

// A Blend corner (Chamfer's Corner Type: Blend, 2026-12-10): the shared surface (engine/blendcorner, the one Heavy
// builds) over the flat corner patch, and the patch's corners exactly as the cut made them.
struct BlendCorner {
    omamake::blend::Patch patch;
    std::vector<vec3> corners;
};

// Each Blend corner's flat patch on `made` swapped for its surface, in the mesh itself (as Heavy swaps the face): the
// patch's triangles taken out, the surface's put in (a shape of its own, marked Blend), and the triangles beside the
// patch's edges cut at the surface's outline points so it all closes. No Boolean: the surface touches each bevel
// along its edge, and a Boolean there leaves slivers. A corner that can't be swapped stays a Chamfer corner (why in
// `notes`).
Manifold swapBlendCorners(const Manifold &made, const std::vector<BlendCorner> &corners, std::vector<std::string> &notes) {
    using manifold::MeshGL64;
    if (corners.empty() || made.IsEmpty())
        return made;
    MeshGL64 gl = made.GetMeshGL64();
    const std::size_t np = gl.numProp;
    if (gl.faceID.size() != gl.NumTri() || !gl.mergeFromVert.empty() || np < 3) {
        notes.push_back("the body's mesh couldn't be edited");
        return made;
    }
    struct Tri {
        std::uint64_t v[3];
        std::uint32_t run;
        std::uint64_t face;
        bool gone = false;
    };
    std::vector<Tri> tris(gl.NumTri());
    for (std::size_t r = 0; r + 1 < gl.runIndex.size(); ++r)
        for (std::size_t k = gl.runIndex[r] / 3; k < gl.runIndex[r + 1] / 3 && k < tris.size(); ++k)
            tris[k].run = std::uint32_t(r);
    for (std::size_t k = 0; k < tris.size(); ++k) {
        for (int c = 0; c < 3; ++c)
            tris[k].v[c] = gl.triVerts[k * 3 + std::size_t(c)];
        tris[k].face = gl.faceID[k];
    }
    const auto P = [&](std::uint64_t v) { return vec3(gl.vertProperties[v * np], gl.vertProperties[v * np + 1], gl.vertProperties[v * np + 2]); };
    const auto addVert = [&](const vec3 &q, std::uint64_t like) {
        const std::uint64_t k = gl.vertProperties.size() / np;
        for (std::size_t c = 0; c < np; ++c)
            gl.vertProperties.push_back(c < 3 ? q[int(c)] : gl.vertProperties[like * np + c]);
        return k;
    };
    const std::uint32_t runs = std::uint32_t(gl.runOriginalID.size());
    std::vector<std::uint32_t> newRunID;   // each swapped surface's shape (its mark's table), after the body's runs
    std::size_t swapped = 0;
    for (const BlendCorner &bc : corners) {
        const omamake::blend::Patch &pt = bc.patch;
        const std::size_t count = pt.corners.size();
        const vec3 po(pt.o[0], pt.o[1], pt.o[2]), pn(pt.n[0], pt.n[1], pt.n[2]), pu(pt.u[0], pt.u[1], pt.u[2]), pv(pt.v[0], pt.v[1], pt.v[2]);
        const double tol = 1e-7 * std::max(1.0, pt.size);
        // The patch's corners in its own order, exactly where the cut put them, and the body's points there.
        std::vector<vec3> C(count);
        std::vector<std::uint64_t> CV(count, UINT64_MAX);
        std::string why;
        for (std::size_t i = 0; i < count && why.empty(); ++i) {
            const vec3 flat = po + pu * pt.corners[i][0] + pv * pt.corners[i][1];
            double best = 1e300;
            for (const vec3 &q : bc.corners)
                if (la::length(q - flat) < best)
                    best = la::length(q - flat), C[i] = q;
            if (best > tol)
                why = "its corners moved";
        }
        // The patch's triangles: flat on its plane, inside it, facing out along n.
        std::vector<std::size_t> patchTris;
        const auto onPlane = [&](const vec3 &q) { return std::abs(la::dot(q - po, pn)) <= tol; };
        const auto inside = [&](const vec3 &q) {
            const vec3 w = q - po;
            const double x = la::dot(w, pu), y = la::dot(w, pv);
            for (const auto &e : pt.edge)
                if (e[0] * x + e[1] * y + e[2] < -tol)
                    return false;
            return true;
        };
        for (std::size_t k = 0; k < tris.size() && why.empty(); ++k) {
            if (tris[k].gone)
                continue;
            const vec3 a = P(tris[k].v[0]), b = P(tris[k].v[1]), c = P(tris[k].v[2]);
            if (!onPlane(a) || !onPlane(b) || !onPlane(c) || !inside((a + b + c) / 3.0))
                continue;
            const vec3 n = la::cross(b - a, c - a);
            if (la::length(n) > 0 && la::dot(la::normalize(n), pn) > 0.99)
                patchTris.push_back(k);
        }
        if (why.empty() && patchTris.empty())
            why = "its flat patch isn't on the body";
        for (std::size_t i = 0; i < count && why.empty(); ++i) {
            for (const std::size_t k : patchTris)
                for (int c = 0; c < 3; ++c)
                    if (la::length(P(tris[k].v[c]) - C[i]) <= tol)
                        CV[i] = tris[k].v[c];
            if (CV[i] == UINT64_MAX)
                why = "a corner of its flat patch isn't on the body";
        }
        // Where a point lies along the patch's edges: (edge, 0..1 from corner i to i + 1); false off them.
        const auto along = [&](const vec3 &q, std::size_t &edge, double &t) {
            for (std::size_t i = 0; i < count; ++i) {
                const vec3 d = C[(i + 1) % count] - C[i];
                const double l2 = la::dot(d, d), s = la::dot(q - C[i], d) / l2;
                if (s < -1e-9 || s > 1 + 1e-9 || la::length(C[i] + d * s - q) > tol)
                    continue;
                if (s > 1 - 1e-9 && la::length(q - C[(i + 1) % count]) <= tol)
                    continue;   // a corner starts the next edge
                edge = i, t = std::max(0.0, s);
                return true;
            }
            return false;
        };
        // Its outline: each line of a patch triangle not shared with another, a -> b as that triangle runs it.
        std::map<std::pair<std::uint64_t, std::uint64_t>, int> lines;
        for (const std::size_t k : patchTris)
            for (int c = 0; c < 3; ++c)
                ++lines[{tris[k].v[c], tris[k].v[(c + 1) % 3]}];
        std::vector<std::pair<std::uint64_t, std::uint64_t>> outline;
        for (const auto &[ab, n] : lines)
            if (!lines.count({ab.second, ab.first}))
                outline.push_back(ab);
        // The points on each edge: the body's (the outline's) and the surface's outline, by where they lie.
        std::vector<std::vector<std::pair<double, std::uint64_t>>> onEdge(count);
        for (const auto &[a, b] : outline) {
            if (!why.empty())
                break;
            for (const std::uint64_t v : {a, b}) {
                std::size_t e = 0;
                double t = 0;
                if (!along(P(v), e, t)) {
                    why = "something else meets its flat patch";
                    break;
                }
                onEdge[e].emplace_back(t, v);
            }
        }
        if (!why.empty()) {
            notes.push_back(why);
            std::fprintf(stderr, "lite: chamfer: a Blend corner stays a Chamfer corner: %s\n", why.c_str());
            continue;
        }
        // The surface: its grid's points (the outline's put exactly on the edges, its corners the body's own).
        std::vector<omamake::blend::P2> st;
        std::vector<std::array<int, 3>> sTris;
        std::vector<int> rim, rimEdge;
        pt.triangles(48, st, sTris, rim, rimEdge);   // 48: two a span, so the tight bends where bevels would meet draw smooth
        std::vector<std::uint64_t> vertOf(st.size(), UINT64_MAX);
        std::vector<char> onRim(st.size(), 0);
        for (std::size_t r = 0; r < rim.size(); ++r) {
            const std::size_t e = std::size_t(rimEdge[r]);
            const omamake::blend::P2 &w = st[std::size_t(rim[r])];
            const double tau = e == 0 ? w[0] : e == 1 ? w[1] : e == 2 ? 1 - w[0] : 1 - w[1];
            onRim[std::size_t(rim[r])] = 1;
            if (vertOf[std::size_t(rim[r])] != UINT64_MAX)
                continue;
            if (tau <= 1e-12) {
                vertOf[std::size_t(rim[r])] = CV[e];
                continue;
            }
            std::uint64_t v = UINT64_MAX;   // the body's own point there, if it has one
            for (const auto &[t, bv] : onEdge[e])
                if (std::abs(t - tau) <= 1e-9)
                    v = bv;
            if (v == UINT64_MAX) {
                v = addVert(C[e] + (C[(e + 1) % count] - C[e]) * tau, CV[0]);
                onEdge[e].emplace_back(tau, v);
            }
            vertOf[std::size_t(rim[r])] = v;
        }
        double sag = 0;
        for (std::size_t k = 0; k < st.size(); ++k)
            if (!onRim[k]) {
                const omamake::blend::P3 q = pt.point(st[k][0], st[k][1]);
                vertOf[k] = addVert(vec3(q[0], q[1], q[2]), CV[0]);
            }
        for (auto &list : onEdge) {
            std::sort(list.begin(), list.end());
            list.erase(std::unique(list.begin(), list.end(), [](const auto &x, const auto &y) { return x.second == y.second; }), list.end());
        }
        // Where q lies along edge i (0 at corner i, 1 at corner i + 1); false off it.
        const auto onSide = [&](const vec3 &q, std::size_t i, double &t) {
            const vec3 d = C[(i + 1) % count] - C[i];
            t = la::dot(q - C[i], d) / la::dot(d, d);
            return t >= -1e-9 && t <= 1 + 1e-9 && la::length(C[i] + d * t - q) <= tol;
        };
        // A line a -> b along one edge as the points on it between them, a first (just a, b when it isn't on one).
        const auto between = [&](std::uint64_t a, std::uint64_t b) {
            std::vector<std::uint64_t> run{a};
            for (std::size_t i = 0; i < count; ++i) {
                double ta = 0, tb = 0;
                if (!onSide(P(a), i, ta) || !onSide(P(b), i, tb) || std::abs(ta - tb) < 1e-9)
                    continue;
                const auto &list = onEdge[i];
                if (ta < tb) {
                    for (const auto &[t, v] : list)
                        if (t > ta + 1e-9 && t < tb - 1e-9)
                            run.push_back(v);
                } else {
                    for (auto it = list.rbegin(); it != list.rend(); ++it)
                        if (it->first < ta - 1e-9 && it->first > tb + 1e-9)
                            run.push_back(it->second);
                }
                break;
            }
            run.push_back(b);
            return run;
        };
        // The body's triangles beside the patch: each fanned from its far corner over the points along its line.
        std::vector<Tri> added;
        for (const std::size_t k : patchTris)
            tris[k].gone = true;
        for (const auto &[a, b] : outline) {
            std::size_t n = tris.size();
            for (std::size_t k = 0; k < tris.size() && n == tris.size(); ++k)
                if (!tris[k].gone)
                    for (int c = 0; c < 3; ++c)
                        if (tris[k].v[c] == b && tris[k].v[(c + 1) % 3] == a)
                            n = k;
            if (n == tris.size()) {
                why = "a line round its flat patch has nothing beside it";
                break;
            }
            int c = 0;
            while (!(tris[n].v[c] == b && tris[n].v[(c + 1) % 3] == a))
                ++c;
            const std::uint64_t far = tris[n].v[(c + 2) % 3];
            const std::vector<std::uint64_t> run = between(b, a);
            if (run.size() > 2) {
                tris[n].gone = true;
                for (std::size_t j = 0; j + 1 < run.size(); ++j)
                    added.push_back({{run[j], run[j + 1], far}, tris[n].run, tris[n].face});
            }
        }
        // The surface's triangles, those on its outline fanned the same way over the body's points along it.
        std::vector<std::array<std::uint64_t, 3>> surface;
        for (const auto &t : sTris) {
            std::array<std::uint64_t, 3> v{vertOf[std::size_t(t[0])], vertOf[std::size_t(t[1])], vertOf[std::size_t(t[2])]};
            if (v[0] == v[1] || v[1] == v[2] || v[0] == v[2])
                continue;
            bool split = false;
            for (int c = 0; c < 3 && !split; ++c)
                if (onRim[std::size_t(t[c])] && onRim[std::size_t(t[(c + 1) % 3])]) {
                    const std::vector<std::uint64_t> run = between(v[c], v[(c + 1) % 3]);
                    if (run.size() > 2) {
                        for (std::size_t j = 0; j + 1 < run.size(); ++j)
                            surface.push_back({run[j], run[j + 1], v[(c + 2) % 3]});
                        split = true;
                    }
                }
            if (!split)
                surface.push_back(v);
        }
        for (const auto &v : surface) {
            vec3 mid(0, 0, 0);
            for (const std::uint64_t q : v)
                mid += P(q) / 3.0;
            sag = std::max(sag, pt.off({mid.x, mid.y, mid.z}));
        }
        if (!why.empty()) {   // undo this corner (nothing of it kept)
            for (const std::size_t k : patchTris)
                tris[k].gone = false;
            notes.push_back(why);
            std::fprintf(stderr, "lite: chamfer: a Blend corner stays a Chamfer corner: %s\n", why.c_str());
            continue;
        }
        // The surface as a marked shape of its own (its table: one Blend row), its triangles a run of the body.
        curves::Table table;
        curves::Surface mark;
        mark.kind = curves::Surface::Blend;
        mark.c = po;
        mark.d = pn;
        mark.blend = std::make_shared<const omamake::blend::Patch>(pt);
        table.add(mark);
        const Manifold seed = Manifold::Tetrahedron().AsOriginal();
        const Manifold marked = curves::tagged(seed, std::move(table), std::vector<std::uint32_t>(std::size_t(seed.NumTri()), 0u), "Blend corner");
        const std::uint32_t run = runs + std::uint32_t(newRunID.size());
        newRunID.push_back(std::uint32_t(marked.OriginalID()));
        for (Tri &t : added)
            tris.push_back(t);
        for (const auto &v : surface)
            tris.push_back({{v[0], v[1], v[2]}, run, 0});
        ++swapped;
        std::fprintf(stderr, "lite: chamfer: Blend corner, %zu edges (fitted within %.6f mm of the blend, slope across its edges within %.6f deg; facets within %.6f mm)\n",
                     count, pt.fitOff, pt.slopeOff * 180 / M_PI, sag);
    }
    if (!swapped)
        return made;
    // Back as one mesh, triangles in their runs' order (each run's shape ID and move as they were; the surfaces after).
    std::vector<std::size_t> order;
    for (std::size_t k = 0; k < tris.size(); ++k)
        if (!tris[k].gone)
            order.push_back(k);
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return tris[a].run < tris[b].run; });
    const std::uint32_t allRuns = runs + std::uint32_t(newRunID.size());
    gl.triVerts.clear();
    gl.faceID.clear();
    std::vector<std::uint64_t> runIndex(allRuns + 1, 0);
    std::size_t at = 0;
    for (std::uint32_t r = 0; r < allRuns; ++r) {
        runIndex[r] = at * 3;
        while (at < order.size() && tris[order[at]].run == r) {
            for (int c = 0; c < 3; ++c)
                gl.triVerts.push_back(tris[order[at]].v[c]);
            gl.faceID.push_back(tris[order[at]].face);
            ++at;
        }
    }
    runIndex.back() = at * 3;
    gl.runIndex = runIndex;
    for (const std::uint32_t id : newRunID) {
        gl.runOriginalID.push_back(id);
        if (!gl.runTransform.empty())
            gl.runTransform.insert(gl.runTransform.end(), {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0});
    }
    gl.halfedgeTangent.clear();
    const Manifold out(gl);
    if (out.Status() != Manifold::Error::NoError || out.IsEmpty() || out.Volume() < made.Volume() - 1e-9 * std::max(1.0, made.Volume())) {
        std::fprintf(stderr, "lite: chamfer: the Blend corners couldn't be put on the body (%d), so they stay Chamfer corners\n", int(out.Status()));
        notes.push_back("its surface didn't close on the body");
        return made;
    }
    return out;
}

} // namespace

Manifold chamfer(const Manifold &body, const Topo &topo, const std::vector<ChamferEdge> &all, ChamferCorner corner,
                 ChamferReport &report, std::string &why) {
    const auto began = std::chrono::steady_clock::now();
    report = {};
    std::vector<Edge> edges;
    std::vector<ChamferEdge> points;
    const bool round = !all.empty() && rounds(all.front().kind);
    for (const ChamferEdge &c : all) {
        if (c.point >= 0) {
            if (!(c.d1 > 0)) {
                why = "the size must be above 0";
                return {};
            }
            points.push_back(c);
            continue;
        }
        const double d2 = c.kind == 1 ? c.d2 : c.d1;
        if (!(c.d1 > 0) || !(d2 > 0) || (c.kind == 2 && (c.angle <= 0 || c.angle >= 90))) {
            why = c.kind == 2 ? "the distance must be above 0 and the angle between 0 and 90 degrees" : "the distances must be above 0";
            return {};
        }
        Edge e;
        e.spec = c;
        if (!readEdge(topo, c.edge, e)) {
            report.skipped.push_back(c.edge);
            continue;
        }
        edges.push_back(std::move(e));
    }
    if (edges.empty() && points.empty()) {
        why = round ? "none of those edges is there to fillet" : "none of those edges is there to chamfer";
        return {};
    }
    chooseRefs(edges);

    // Every core but the drawing's (as Thread: on busy cores, all four held several times the memory).
    const int cores = std::max(1, usableCores() - 1);
    Manifold made;
    std::vector<int> done;
    // OMAMAKE_CHAMFER_STAGES=1: each stage's time on stderr.
    static const bool stages = std::getenv("OMAMAKE_CHAMFER_STAGES") != nullptr;
    auto last = began;
    const auto stage = [&](const char *what) {
        if (!stages)
            return;
        const auto now = std::chrono::steady_clock::now();
        // With the time, the memory: now and the most since the stage before (the kernel's high mark, reset each time).
        long rss = 0, hwm = 0;
        if (FILE *f = std::fopen("/proc/self/status", "r")) {
            char l[256];
            while (std::fgets(l, sizeof l, f)) {
                if (!std::strncmp(l, "VmRSS:", 6)) rss = std::atol(l + 6);
                if (!std::strncmp(l, "VmHWM:", 6)) hwm = std::atol(l + 6);
            }
            std::fclose(f);
        }
        std::fprintf(stderr, "chamfer: Lite: %-10s %.1f ms, %ld MB, at most %ld MB\n", what, std::chrono::duration<double, std::milli>(now - last).count(),
                     rss / 1024, hwm / 1024);
        if (FILE *f = std::fopen("/proc/self/clear_refs", "w")) {
            std::fputs("5", f);
            std::fclose(f);
        }
        last = now;
    };
    stage("checked");
    const std::vector<Surface> bodyMarks = marksOf(body, topo);
    tbb::task_arena(cores).execute([&] {
        std::vector<Manifold> cuts, fills;
        std::map<int, const Edge *> byId;
        std::map<int, bool> cutById;
        // Each edge's tool on its own (side by side, within the cores above).
        std::vector<Tool> tools(edges.size());
        std::vector<std::string> whys(edges.size());
        std::vector<char> ok(edges.size(), 0);
        tbb::parallel_for(std::size_t(0), edges.size(), [&](std::size_t i) {
            if (stopAsked())
                return;
            ok[i] = edgeTool(topo, edges[i], tools[i], whys[i], {false, false}, &bodyMarks);
            if (ok[i])
                tools[i].solid.NumTri();   // made here, beside the others, not later one after another
        });
        if (stopAsked())
            return;
        for (std::size_t i = 0; i < edges.size(); ++i) {
            const Edge &e = edges[i];
            if (!ok[i]) {
                report.skipped.push_back(e.id);
                std::fprintf(stderr, "chamfer: Lite: edge %d left sharp: %s\n", e.id, whys[i].c_str());
                continue;
            }
            (tools[i].cut ? cuts : fills).push_back(std::move(tools[i].solid));
            byId[e.id] = &e;
            cutById[e.id] = tools[i].cut;
            done.push_back(e.id);
        }
        stage("edges");
        // Corners where every edge is done, all outside edges: Chamfer (and Blend) a flat patch across the bevels'
        // ends; rounds of one radius a ball tangent to the faces (the exact engine's corners). Miter: the bevels
        // alone, meeting in a point.
        std::map<std::uint64_t, std::vector<int>> atPoint;
        for (std::size_t i = 0; i < topo.edges.size(); ++i) {
            const auto &line = topo.edges[i];
            if (line.size() < 2 || (line.size() > 3 && line.front() == line.back()))
                continue;
            atPoint[line.front()].push_back(int(i));
            atPoint[line.back()].push_back(int(i));
        }
        std::mutex blendNoteLock;
        std::vector<std::string> blendNotes;   // Blend corners that stay Chamfer corners, and why (as Heavy's note)
        std::vector<BlendCorner> blendCorners; // the Blend corners' surfaces, swapped in after the cuts
        const auto cornerTool = [&](std::uint64_t v, const std::vector<int> &ids) -> Manifold {
            bool all = true;
            double radius = -1;
            std::vector<vec3> ends;
            std::set<std::uint32_t> faces;
            // Each bevel's side on each face: where it starts by the corner and the way it runs off from it.
            struct Side {
                std::uint32_t face;
                vec3 at, way;
            };
            std::vector<Side> sides;
            for (const int id : ids) {
                const auto it = byId.find(id);
                if (it == byId.end() || !cutById[id]) {
                    all = false;
                    break;
                }
                const Edge &e = *it->second;
                const std::size_t j = e.chain.front() == v ? 0 : e.chain.size() - 1;
                Section s;
                const Frame f = frameAt(topo, e, j);
                if (!f.ok || !sectionAt(f, e.spec, 2, s)) {
                    all = false;
                    break;
                }
                ends.push_back(s.a);
                ends.push_back(s.b);
                const vec3 way = j == 0 ? f.t : -f.t;
                sides.push_back({e.f1, s.a, way});
                sides.push_back({e.f2, s.b, way});
                faces.insert(e.f1);
                faces.insert(e.f2);
                if (round) {
                    const double r = e.spec.kind == 4 ? -1 : e.spec.d1;
                    if (r < 0 || (radius >= 0 && std::abs(r - radius) > 1e-9))
                        all = false;
                    radius = r;
                }
            }
            if (!all)
                return Manifold();
            const vec3 &at = topo.pos[v];
            std::map<std::uint32_t, vec3> normals = facesAt(topo, v);
            vec3 out(0, 0, 0);
            for (const auto &[f, n] : normals)
                out += n;
            out = unit(out);
            if (!round) {
                // The flat patch runs through where two bevels' sides cross on each face (as OpenCascade's corner):
                // on a box, d from each of a face's edges.
                struct Cross {
                    vec3 at;
                    int bevel1, bevel2;   // the two bevels (index in ids) whose sides cross there
                };
                std::vector<Cross> crossings;
                for (std::size_t i = 0; i < sides.size(); ++i)
                    for (std::size_t k = i + 1; k < sides.size(); ++k) {
                        if (sides[i].face != sides[k].face)
                            continue;
                        const vec3 w = sides[i].at - sides[k].at;
                        const double b = la::dot(sides[i].way, sides[k].way), d = la::dot(sides[i].way, w), e = la::dot(sides[k].way, w);
                        const double den = 1 - b * b;
                        if (den < 1e-9)
                            continue;
                        const double si = (b * e - d) / den, sk = (e - b * d) / den;
                        if (si < 0 || sk < 0)
                            continue;
                        ends.push_back((sides[i].at + sides[i].way * si + sides[k].at + sides[k].way * sk) / 2.0);
                        crossings.push_back({ends.back(), int(i / 2), int(k / 2)});
                    }
                double far = 0;
                for (const vec3 &p : ends)
                    far = std::max(far, la::length(p - at));
                ends.push_back(at + out * std::clamp(far * 0.05, 1e-3, 1.0));
                const Manifold hull = Manifold::Hull(ends);
                const Manifold flat = curves::tagFitted(hull, {}, true, "Chamfer corner");
                if (corner != ChamferCorner::Blend)
                    return flat;
                // Blend: the shared surface (engine/blendcorner, the same one Heavy builds) over the flat patch, whose
                // corners are the crossings, each edge on the bevel the two crossings share. What lies under it is
                // taken back out of the cut, so the cut leaves that surface.
                std::string whyNot;
                std::vector<omamake::blend::P3> polygon, beside;
                {
                    std::vector<bool> used(crossings.size(), false);
                    std::size_t now = 0;
                    int via = crossings.empty() ? -1 : crossings[0].bevel2;
                    for (std::size_t step = 0; step < crossings.size() && !crossings.empty(); ++step) {
                        used[now] = true;
                        polygon.push_back({crossings[now].at.x, crossings[now].at.y, crossings[now].at.z});
                        // the bevel this crossing shares with the next one
                        std::size_t next = crossings.size();
                        for (std::size_t k = 0; k < crossings.size(); ++k)
                            if ((!used[k] || (k == 0 && step + 1 == crossings.size()))
                                && (crossings[k].bevel1 == via || crossings[k].bevel2 == via) && k != now) {
                                next = k;
                                break;
                            }
                        if (next == crossings.size()) {
                            whyNot = "the corner patch's crossings don't go round it";
                            break;
                        }
                        const std::size_t e = std::size_t(via) * 2;   // that bevel's sides on its two faces
                        vec3 m = la::cross(sides[e + 1].at - sides[e].at, sides[e].way);
                        m = la::length(m) > 0 ? la::normalize(m) : m;
                        if (la::dot(m, out) < 0)
                            m = -m;
                        beside.push_back({m.x, m.y, m.z});
                        via = crossings[next].bevel1 == via ? crossings[next].bevel2 : crossings[next].bevel1;
                        now = next;
                    }
                }
                omamake::blend::Patch patch;
                if (whyNot.empty() && polygon.size() == crossings.size() && omamake::blend::make(polygon, beside, patch, whyNot)) {
                    // The Chamfer corner's cut, as ever; its flat patch is swapped for the surface once every cut is
                    // made (swapBlendCorners), as Heavy swaps the face: the surface touches each bevel along its edge,
                    // which no Boolean takes cleanly.
                    std::vector<vec3> at3;
                    for (const auto &q : polygon)
                        at3.push_back(vec3(q[0], q[1], q[2]));
                    std::lock_guard<std::mutex> hold(blendNoteLock);
                    blendCorners.push_back({std::move(patch), std::move(at3)});
                    return flat;
                }
                std::fprintf(stderr, "lite: chamfer: a Blend corner stays a Chamfer corner: %s\n", whyNot.c_str());
                {
                    std::lock_guard<std::mutex> hold(blendNoteLock);
                    blendNotes.push_back(whyNot);
                }
                return flat;
            }
            // The ball: its centre `radius` in from every face (least squares over the faces round the corner).
            double a[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}}, rhs[3] = {0, 0, 0};
            for (const std::uint32_t f : faces) {
                const auto it = normals.find(f);
                if (it == normals.end())
                    continue;
                const vec3 &n = it->second;
                const double d = la::dot(n, at) - radius;
                for (int i = 0; i < 3; ++i) {
                    rhs[i] += n[i] * d;
                    for (int j = 0; j < 3; ++j)
                        a[i][j] += n[i] * n[j];
                }
            }
            const auto det3 = [](const double m[3][3]) {
                return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
            };
            const double det = det3(a);
            if (std::abs(det) < 1e-9)
                return Manifold();
            vec3 c;
            for (int k = 0; k < 3; ++k) {
                double m[3][3];
                for (int i = 0; i < 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        m[i][j] = j == k ? rhs[i] : a[i][j];
                c[k] = det3(m) / det;
            }
            if (faces.size() == 3) {
                Manifold ball = ballCorner(c, radius, at, normals, faces, topo.size);
                if (!ball.IsEmpty())
                    return ball;
            }
            Manifold box = around(at, la::length(at - c) + radius + 1);
            for (const std::uint32_t f : faces) {
                const auto it = normals.find(f);
                if (it != normals.end())
                    box = box.TrimByPlane(it->second, la::dot(it->second, c));
            }
            return curves::tagFitted(box, {}, true, "Fillet corner") - curves::tagFitted(fairSphere(radius, topo.size).Translate(c), {sphereFit(c, radius)}, false, "Fillet corner ball");
        };
        std::vector<std::pair<std::uint64_t, std::vector<int>>> corners;
        for (auto &[v, ids] : atPoint)
            if (ids.size() >= 3 && (round || corner != ChamferCorner::Miter))
                corners.emplace_back(v, std::move(ids));
        std::vector<Manifold> cornerCuts(corners.size());
        tbb::parallel_for(std::size_t(0), corners.size(), [&](std::size_t which) {
            if (stopAsked())
                return;
            cornerCuts[which] = cornerTool(corners[which].first, corners[which].second);
            cornerCuts[which].NumTri();
        });
        for (Manifold &m : cornerCuts)
            if (!m.IsEmpty())
                cuts.push_back(std::move(m));
        // Added ones meeting cut ones at an end: made after the cuts (footAfterCuts); else their corners now.
        bool mixed = false;
        {
            std::set<std::uint64_t> cutEnds;
            for (std::size_t i = 0; i < edges.size(); ++i)
                if (ok[i] && tools[i].cut && !edges[i].closed)
                    cutEnds.insert({edges[i].chain.front(), edges[i].chain.back()});
            for (std::size_t i = 0; i < edges.size(); ++i)
                if (ok[i] && !tools[i].cut && !edges[i].closed && (cutEnds.count(edges[i].chain.front()) || cutEnds.count(edges[i].chain.back())))
                    mixed = true;
        }
        if (!mixed)
            for (Manifold &m : fillCorners(edges, tools, ok))
                fills.push_back(std::move(m));
        stage("corners");
        made = body;
        if (!cuts.empty())
            made = made - together(cuts);
        if (mixed) {
            std::vector<int> lost;
            fills = footAfterCuts(made, topo, edges, tools, ok, corner, lost);
            report.skipped.insert(report.skipped.end(), lost.begin(), lost.end());
        }
        if (!fills.empty())
            made = made + together(fills);
        if (!blendCorners.empty()) {
            std::vector<std::string> lost;
            made = swapBlendCorners(made, blendCorners, lost);
            for (const std::string &w : lost)
                blendNotes.push_back(w);
        }
        if (!blendNotes.empty())
            report.note += (report.note.empty() ? "" : " ") + std::to_string(blendNotes.size()) +
                           " corner(s) couldn't be blended and stay plain Chamfer corners (" + blendNotes.front() + ").";
        // Points: each one's cut worked out on the body as it was, taken from what the edges left (GB-055).
        std::vector<Manifold> pointCuts;
        for (const ChamferEdge &c : points) {
            Manifold t;
            if (pointTool(topo, c, t, nullptr))
                pointCuts.push_back(std::move(t));
            else
                report.skipped.push_back(-1 - c.point);
        }
        if (!pointCuts.empty())
            made = made - Manifold::BatchBoolean(pointCuts, manifold::OpType::Add);
        made.NumTri();
        stage("booleans");
    });
    if (stopAsked()) {
        why = "stopped";
        return {};
    }
    if (made.IsEmpty() || made.Volume() < 1e-9 * std::max(1.0, body.Volume())) {
        why = round ? "the fillets meet and would take the whole body away" : "the chamfers meet and would take the whole body away";
        return {};
    }
    if (done.empty() && report.skipped.size() >= all.size()) {
        why = round ? "no edge could be filleted" : "no edge could be chamfered";
        return {};
    }
    std::fprintf(stderr, "chamfer: Lite: %s of %zu edge(s), %zu point(s) made in %.3f s, %zu left sharp, %zu triangles\n",
                 round ? "fillet" : "chamfer", done.size(), points.size(),
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - began).count(), report.skipped.size(), made.NumTri());
    return made;
}

std::vector<std::vector<double>> chamferSections(const Topo &topo, const std::vector<ChamferEdge> &list) {
    std::vector<std::vector<double>> out(list.size());
    std::vector<Edge> edges;
    std::vector<std::size_t> of;
    for (std::size_t i = 0; i < list.size(); ++i) {
        if (list[i].point >= 0) {
            Manifold unused;
            vec3 spot;
            if (pointTool(topo, list[i], unused, &spot)) {
                const vec3 &v = topo.pos[topo.points[std::size_t(list[i].point)]];
                out[i] = {v.x, v.y, v.z, spot.x, spot.y, spot.z, spot.x, spot.y, spot.z};
            }
            continue;
        }
        Edge e;
        e.spec = list[i];
        if (readEdge(topo, list[i].edge, e)) {
            edges.push_back(std::move(e));
            of.push_back(i);
        }
    }
    chooseRefs(edges);
    for (std::size_t k = 0; k < edges.size(); ++k) {
        const Edge &e = edges[k];
        // `at` along the edge's length: the segment there and the place on it.
        const std::size_t n = e.chain.size(), segs = e.segments();
        double total = 0;
        for (std::size_t s = 0; s < segs; ++s)
            total += la::length(topo.pos[e.chain[(s + 1) % n]] - topo.pos[e.chain[s]]);
        double want = std::clamp(e.spec.at, 0.0, 1.0) * total;
        std::size_t s = 0;
        for (; s + 1 < segs; ++s) {
            const double l = la::length(topo.pos[e.chain[(s + 1) % n]] - topo.pos[e.chain[s]]);
            if (want <= l)
                break;
            want -= l;
        }
        const vec3 a = topo.pos[e.chain[s]], b = topo.pos[e.chain[(s + 1) % n]];
        const double l = la::length(b - a);
        const Frame f = frameFrom(topo, e, a + (b - a) * (l > 0 ? std::clamp(want / l, 0.0, 1.0) : 0.0), {s});
        Section sec;
        if (!f.ok || !sectionAt(f, e.spec, 2, sec))
            continue;
        out[of[k]] = {f.p.x, f.p.y, f.p.z, sec.a.x, sec.a.y, sec.a.z, sec.b.x, sec.b.y, sec.b.z};
    }
    return out;
}

std::vector<int> faceEdges(const Topo &topo, int face) {
    std::vector<int> out;
    for (std::size_t i = 0; i < topo.edges.size(); ++i) {
        const auto &line = topo.edges[i];
        if (line.size() < 2)
            continue;
        for (const std::size_t k : topo.trianglesOn(line[0], line[1]))
            if (int(topo.face[k]) == face) {
                out.push_back(int(i));
                break;
            }
    }
    return out;
}

std::vector<int> tangentChain(const Topo &topo, const std::vector<int> &edges) {
    // Each edge's way out of each end (a loop has none).
    struct End {
        std::uint64_t v = 0;
        vec3 out;
        bool ok = false;
    };
    const std::size_t count = topo.edges.size();
    std::vector<std::array<End, 2>> ends(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto &l = topo.edges[i];
        if (l.size() < 2 || (l.size() > 3 && l.front() == l.back()))
            continue;
        ends[i][0] = {l.front(), unit(topo.pos[l[0]] - topo.pos[l[1]]), true};
        ends[i][1] = {l.back(), unit(topo.pos[l.back()] - topo.pos[l[l.size() - 2]]), true};
    }
    // Smoothly on: leaving the shared corner, the next edge goes on the way this one came in (within 5 degrees: a
    // round's sides turn 3.75 degrees each, so a line running on into one turns half that).
    const double smooth = std::cos(5 * M_PI / 180);
    std::vector<char> in(count, 0);
    std::vector<int> todo;
    for (const int e : edges)
        if (e >= 0 && std::size_t(e) < count && !in[std::size_t(e)]) {
            in[std::size_t(e)] = 1;
            todo.push_back(e);
        }
    std::vector<int> out = todo;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> at;
    for (std::size_t i = 0; i < count; ++i)
        for (const End &end : ends[i])
            if (end.ok)
                at[end.v].push_back(i);
    while (!todo.empty()) {
        const int e = todo.back();
        todo.pop_back();
        for (const End &mine : ends[std::size_t(e)]) {
            if (!mine.ok)
                continue;
            for (const std::size_t g : at[mine.v]) {
                if (in[g])
                    continue;
                for (const End &theirs : ends[g])
                    if (theirs.ok && theirs.v == mine.v && la::dot(mine.out, theirs.out) < -smooth) {
                        in[g] = 1;
                        out.push_back(int(g));
                        todo.push_back(int(g));
                        break;
                    }
            }
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

namespace {

// Triangles found by place: each one listed in the grid cells its box covers.
struct Grid {
    const Topo *topo = nullptr;
    vec3 low;
    double cell = 1;
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> cells;
    std::uint64_t key(long x, long y, long z) const {
        return (std::uint64_t(x & 0x1fffff) << 42) | (std::uint64_t(y & 0x1fffff) << 21) | std::uint64_t(z & 0x1fffff);
    }
    long at(double v, int a) const { return long(std::floor((v - low[a]) / cell)); }
    void build(const Topo &t, const std::vector<char> *only) {
        topo = &t;
        vec3 lo(INFINITY, INFINITY, INFINITY), hi(-INFINITY, -INFINITY, -INFINITY);
        for (const vec3 &p : t.pos) {
            lo = la::min(lo, p);
            hi = la::max(hi, p);
        }
        low = lo;
        cell = std::max(1e-3, la::maxelem(hi - lo) / 128);
        for (std::size_t k = 0; k < t.face.size(); ++k) {
            if (only && !(*only)[t.face[k]])
                continue;
            vec3 a = t.pos[t.tri[k * 3]], b = a;
            for (int c = 1; c < 3; ++c) {
                a = la::min(a, t.pos[t.tri[k * 3 + std::size_t(c)]]);
                b = la::max(b, t.pos[t.tri[k * 3 + std::size_t(c)]]);
            }
            for (long x = at(a.x, 0); x <= at(b.x, 0); ++x)
                for (long y = at(a.y, 1); y <= at(b.y, 1); ++y)
                    for (long z = at(a.z, 2); z <= at(b.z, 2); ++z)
                        cells[key(x, y, z)].push_back(k);
        }
    }
    // A point (with its normal) on one of the listed triangles, facing the same way.
    bool liesOn(const vec3 &p, const vec3 &n) const {
        const auto it = cells.find(key(at(p.x, 0), at(p.y, 1), at(p.z, 2)));
        if (it == cells.end())
            return false;
        for (const std::size_t k : it->second) {
            if (la::dot(topo->normal[k], n) < 0.9999)
                continue;
            const vec3 &a = topo->pos[topo->tri[k * 3]], &b = topo->pos[topo->tri[k * 3 + 1]], &c = topo->pos[topo->tri[k * 3 + 2]];
            if (std::abs(la::dot(topo->normal[k], p - a)) > 1e-4)
                continue;
            // Inside the triangle (a little slack round its sides).
            const vec3 m = topo->normal[k];
            const double slack = -1e-6;
            if (la::dot(la::cross(b - a, p - a), m) >= slack * la::length(b - a) && la::dot(la::cross(c - b, p - b), m) >= slack * la::length(c - b)
                && la::dot(la::cross(a - c, p - c), m) >= slack * la::length(a - c))
                return true;
        }
        return false;
    }
};

// Each face's sample: the middle of its largest triangle, and that triangle's normal.
std::vector<std::pair<vec3, vec3>> samples(const Topo &t) {
    std::vector<std::pair<vec3, vec3>> out(t.faceCount);
    std::vector<double> best(t.faceCount, -1);
    for (std::size_t k = 0; k < t.face.size(); ++k) {
        const vec3 &a = t.pos[t.tri[k * 3]], &b = t.pos[t.tri[k * 3 + 1]], &c = t.pos[t.tri[k * 3 + 2]];
        const double area = la::length(la::cross(b - a, c - a));
        if (area > best[t.face[k]]) {
            best[t.face[k]] = area;
            out[t.face[k]] = {(a + b + c) / 3.0, t.normal[k]};
        }
    }
    return out;
}

} // namespace

std::vector<int> featureEdges(const Topo &now, const Topo *before, const Topo &after) {
    // Asked of every body for every step changed (the Timeline's issue parts): most bodies lie nowhere near.
    const auto bounds = [](const Topo &t, vec3 &lo, vec3 &hi) {
        lo = vec3(INFINITY, INFINITY, INFINITY);
        hi = -lo;
        for (const vec3 &p : t.pos) {
            lo = la::min(lo, p);
            hi = la::max(hi, p);
        }
    };
    vec3 nlo, nhi, alo, ahi;
    bounds(now, nlo, nhi);
    bounds(after, alo, ahi);
    const double slack = 1e-4 * std::max(1.0, la::maxelem(ahi - alo));
    if (now.pos.empty() || after.pos.empty() || la::any(la::less(nhi + slack, alo)) || la::any(la::less(ahi + slack, nlo)))
        return {};
    std::vector<char> made(after.faceCount, 1);
    if (before) {
        Grid old;
        old.build(*before, nullptr);
        const auto s = samples(after);
        for (std::uint32_t f = 0; f < after.faceCount; ++f)
            made[f] = !old.liesOn(s[f].first, s[f].second);
    }
    Grid madeGrid;
    madeGrid.build(after, &made);
    const auto s = samples(now);
    std::vector<char> on(now.faceCount, 0);
    for (std::uint32_t f = 0; f < now.faceCount; ++f)
        on[f] = madeGrid.liesOn(s[f].first, s[f].second);
    // Each edge once: on one of those faces, either side.
    std::vector<int> out;
    for (std::size_t i = 0; i < now.edges.size(); ++i) {
        const auto &line = now.edges[i];
        if (line.size() < 2)
            continue;
        for (const std::size_t k : now.trianglesOn(line[0], line[1]))
            if (on[now.face[k]]) {
                out.push_back(int(i));
                break;
            }
    }
    return out;
}

} // namespace omamake::lite
