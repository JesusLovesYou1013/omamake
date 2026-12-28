#include "engine/lite/litechamfer.h"
#include "engine/lite/litecurves.h"
#include "engine/blendcorner.h"
#include "engine/lite/liteimport.h"

#include "engine/cores.h"
#include "engine/stop.h"

#include <manifold/cross_section.h>
#include <tbb/parallel_for.h>
#include <tbb/task_arena.h>

#include <algorithm>
#include <functional>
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
    // Where a leg runs off its face into the body's material (a bevel bigger than the face it is on, running past the
    // face's far edge into the body below): the tool's side there stays on that face's own plane, not out past it,
    // or its margin would cut that material too (outline()).
    bool pinA = false, pinB = false;
};

// Whether `q` lies in the body's material: its triangles' winding number round q (each triangle's solid angle seen
// from q, summed), about 1 inside and 0 outside.
bool inMaterial(const Topo &topo, const vec3 &q) {
    double sum = 0;
    for (std::size_t k = 0; k + 2 < topo.tri.size(); k += 3) {
        const vec3 a = topo.pos[topo.tri[k]] - q, b = topo.pos[topo.tri[k + 1]] - q, c = topo.pos[topo.tri[k + 2]] - q;
        const double la_ = la::length(a), lb = la::length(b), lc = la::length(c);
        const double num = la::dot(a, la::cross(b, c));
        const double den = la_ * lb * lc + la::dot(a, b) * lc + la::dot(b, c) * la_ + la::dot(c, a) * lb;
        sum += 2 * std::atan2(num, den);
    }
    return std::abs(sum) / (4 * M_PI) > 0.5;
}
bool sectionAt(const Frame &f, const ChamferEdge &c, int steps, Section &s) {
    double phi = std::acos(std::clamp(la::dot(f.u1, f.u2), -1.0, 1.0));
    if (rounds(c.kind)) {
        if (phi < 1e-3)
            return false;
        // Faces running on into each other (tangent along part of an edge whose angle changes: a corner patch's
        // edge): the ball touches both at the edge, so the round shrinks to almost nothing there (reach about
        // r x 0.0005), its centre straight in from the edge, as the rolling ball's.
        const bool flat = phi > M_PI - 1e-3;
        phi = std::min(phi, M_PI - 1e-3);
        const double r = c.kind == 4 ? c.d1 / (2 * std::cos(phi / 2)) : c.d1;
        const double reach = r / std::tan(phi / 2);
        const vec3 bis = flat || la::length(f.u1 + f.u2) < 1e-9 ? unit(-(f.n1 + f.n2)) : unit(f.u1 + f.u2);
        if (!(la::length(bis) > 0))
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
    if (!s.pinA && !s.pinB) {
        pts.push_back(s.b + f.n2 * (margin * out));
        pts.push_back(f.p + unit(f.n1 + f.n2) * (margin * out * 1.5));
        pts.push_back(s.a + f.n1 * (margin * out));
        return pts;
    }
    // A pinned side runs along its own face's plane, from its leg's end back past the edge (Section::pinA/B).
    const vec3 backB = f.p - f.u2 * (margin * 1.5), backA = f.p - f.u1 * (margin * 1.5);
    if (s.pinA && s.pinB) {
        pts.push_back(backB);
        pts.push_back(f.p - (f.u1 + f.u2) * (margin * 1.5));
        pts.push_back(backA);
    } else if (s.pinB) {
        pts.push_back(backB);
        pts.push_back(backB + f.n1 * (margin * out));
        pts.push_back(s.a + f.n1 * (margin * out));
    } else {
        pts.push_back(s.b + f.n2 * (margin * out));
        pts.push_back(backA + f.n2 * (margin * out));
        pts.push_back(backA);
    }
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
// `inside` (if given): whether each stop's face lies past the end (an inside corner: its material is there).
std::vector<std::pair<vec3, double>> endStops(const Topo &topo, const Edge &e, bool last, const vec3 &tEnd, const vec3 &inner,
                                              std::vector<char> *inside = nullptr) {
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
        if (inside)
            inside->push_back(la::dot(n, outward) < -0.05);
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
    if (!(square && reach < 1e-6)) {
        out.emplace_back(-outward, -la::dot(outward, at + outward * reach));
        if (inside)
            inside->push_back(false);
    }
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
    // The circle through three of its points: first, middle and last; or (2026-12-16: an arc whose inner points the
    // volume fix moved out a little, its ends left on the true arc, as a rounded post's foot after the cuts) its
    // second, middle and last but one, the ends then on the same centre and plane, a little inside.
    const auto tryCircle = [&](std::size_t i0, std::size_t i1, std::size_t i2, bool endsIn) {
        const vec3 a = topo.pos[e.chain[i0]], b = topo.pos[e.chain[i1]], c = topo.pos[e.chain[i2]];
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
            const bool end = i == 0 || i + 1 == n;
            const double off = la::length(d) - radius;
            if (std::abs(la::dot(d, axis)) > 1e-6 * radius + 1e-9)
                return false;
            if (endsIn && end ? !(off <= 1e-6 * radius + 1e-9 && off > -0.02 * radius) : std::abs(off) > 1e-6 * radius + 1e-9)
                return false;
            if (i > 0)
                turn = std::max(turn, std::acos(std::clamp(la::dot(la::normalize(d), la::normalize(topo.pos[e.chain[i - 1]] - centre)), -1.0, 1.0)));
        }
        sides = turn > 0 ? std::max(3, int(std::lround(2 * M_PI / turn))) : 96;
        return radius > 1e-9;
    };
    return tryCircle(0, n / 2, n - 1, false) || (n >= 5 && tryCircle(1, n / 2, n - 2, true));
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
    // How it was swept (a swept tool only, not a turned rim): each point's frame and section, the outline's side
    // (out) and margin, and the round's sides; read again where a round is swallowed (swallowRounds).
    bool swept = false;
    std::vector<Frame> frames;
    std::vector<Section> sections;
    double out = 1, margin = 0;
    int steps = 2;
    // A cut tool's run-on past each end (front, back), untrimmed, marked as the tool: where two meet at an inside
    // corner, what both take is cut too (insideCorners).
    std::array<Manifold, 2> on;
    // A thin slab just past each end (a ten-thousandth of its size), marked as the tool: where two cut tools carry
    // on into each other end to end, one's lap goes in too (two cuts that only touch leave a film between them).
    std::array<Manifold, 2> lap;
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
               || m.kind == Surface::Torus || (m.kind == Surface::Spline && m.spline);
    };
    const Surface &m1 = marks[e.t1[near[0]]], &m2 = marks[e.t2[near[0]]];
    if (!exact(m1) || !exact(m2))
        return;
    for (const std::size_t s : near)
        if (!marks[e.t1[s]].same(m1, tol) || !marks[e.t2[s]].same(m2, tol))
            return;
    // A spline patch's point is found by search; at a pinched corner of the patch (one side shrunk to a point, as
    // OpenCascade's corner patches have) it settles a little off, its normal still the patch's there: within 0.1 %
    // of the patch's size.
    const auto reachOf = [&](const Surface &m) {
        return m.kind == Surface::Spline && m.spline ? std::max(onTol, 1e-3 * m.spline->size) : onTol;
    };
    vec3 n1, n2;
    if (m1.off(f.p, &n1) > reachOf(m1) || m2.off(f.p, &n2) > reachOf(m2))
        return;
    if (!(la::length(n1) > 1e-12) || !(la::length(n2) > 1e-12))
        return;   // a pinched point of a patch: no normal there
    n1 = unit(n1), n2 = unit(n2);
    // A spline patch knows its outside (OpenCascade's face orientation, Patch::flip); a plane, cylinder, cone, sphere
    // or torus mark doesn't, so the facets say which way it faces. A spline's own facets can't: beside a pinched
    // corner OpenCascade's triangles fold (one faced down on a patch lying flat on the top it meets, 2026-12-11), and
    // that facet threw the round 0.59 mm out of the body.
    const bool own1 = m1.kind == Surface::Spline, own2 = m2.kind == Surface::Spline;
    if (!own1 && la::dot(n1, f.n1) < 0)
        n1 = -n1;
    if (!own2 && la::dot(n2, f.n2) < 0)
        n2 = -n2;
    if ((!own1 && la::dot(n1, f.n1) < 0.9) || (!own2 && la::dot(n2, f.n2) < 0.9))
        return;
    // Where the two surfaces run on into each other (tangent; a corner patch leaving a face smoothly), they set no
    // way along: the edge's own, laid square to both normals. The round there shrinks to nothing (sectionAt).
    vec3 t = la::cross(n1, n2);
    if (la::length(t) < 1e-6) {
        t = f.t - n1 * la::dot(f.t, n1);
        if (la::length(t) < 1e-9)
            return;
    }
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

// edgeTool's `why` where the faces run on into each other (their normals within 2 degrees): not a failure, the edge
// is smooth and is left as it is, as smoothEdge's.
const char *const kRunsOn = "its two faces meet smoothly";
const double kRunsOnDot = std::cos(2 * M_PI / 180);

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
            // The two faces' normals agree there (one surface runs on into the other; the in-face ways only seem to
            // fold where a patch's facets fold at its pinched corner): the edge is smooth, nothing to round.
            why = la::dot(frames[j].n1, frames[j].n2) > kRunsOnDot ? kRunsOn : "the faces beside the edge are too nearly flat to bevel";
            return false;
        }
        size = std::max(size, sections[j].size);
    }
    const double out = tool.cut ? 1 : -1, margin = std::clamp(size * 0.05, 1e-3, 1.0);
    // A cut whose leg runs off its face into material (2026-12-24: a 38.1 mm chamfer on a 30 mm boss standing on a
    // block ran down past the boss into the block; the margin out past the boss's face cut a 1 mm shelf into the
    // block, where the Heavy engine's stops on the face's plane): that side pinned to the plane. Looked at once, in
    // the middle of the edge; a leg ending in the air (every bevel or round no bigger than its faces) is as before.
    if (tool.cut) {
        const Section &mid = sections[n / 2];
        const Frame &mf = frames[n / 2];
        const bool pinA = inMaterial(topo, mid.a + mf.n1 * (margin * 0.5)), pinB = inMaterial(topo, mid.b + mf.n2 * (margin * 0.5));
        if (pinA || pinB) {
            for (Section &s : sections) {
                s.pinA = pinA;
                s.pinB = pinB;
            }
            std::fprintf(stderr, "chamfer: Lite: edge %d: the %s past %s face into the body's material: the tool kept to that face's plane there\n",
                         e.id, rounds(e.spec.kind) ? "round runs" : "bevel runs", pinA && pinB ? "both its faces" : "one");
        }
    }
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
    tool.swept = true;
    tool.frames = frames;
    tool.sections = sections;
    tool.out = out;
    tool.margin = margin;
    tool.steps = steps;
    std::vector<std::vector<vec3>> rings;
    for (std::size_t j = 0; j < n; ++j)
        rings.push_back(outline(frames[j], sections[j], out, margin));
    std::vector<std::pair<vec3, double>> stops;
    if (!e.closed) {
        // Past an end another face closes, the section runs on and is trimmed back by that face.
        const vec3 inner = (topo.pos[e.chain[(n - 1) / 2]] + topo.pos[e.chain[n / 2 == (n - 1) / 2 ? n / 2 + (n > 1 ? 1 : 0) : n / 2]]) / 2.0;
        const double run = 3 * size;
        std::vector<char> inFront, inBack;
        auto front = square[0] ? std::vector<std::pair<vec3, double>>() : endStops(topo, e, false, frames.front().t, inner, &inFront);
        auto back = square[1] ? std::vector<std::pair<vec3, double>>() : endStops(topo, e, true, frames.back().t, inner, &inBack);
        // At an inside corner wider than square (2026-12-16, owner's speaker mount: a lug's side meeting the hub at
        // 111 degrees), the other wall's plane would cut into this round's own end: that end is left square,
        // untrimmed and not run on (what lies past it is cut where the two rounds' run-ons meet, insideCorners).
        const auto keepSquare = [&](const std::vector<std::pair<vec3, double>> &stops, const std::vector<char> &in, const Frame &f) {
            for (std::size_t k = 0; k < stops.size() && k < in.size(); ++k)
                if (in[k] && (la::dot(stops[k].first, f.u1) < -1e-6 || la::dot(stops[k].first, f.u2) < -1e-6))
                    return true;
            return false;
        };
        if (tool.cut && keepSquare(front, inFront, frames.front()))
            front.clear();
        if (tool.cut && keepSquare(back, inBack, frames.back()))
            back.clear();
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
            // An arc the volume fix moved out (its ends left inside, on the true arc): the sections next to its ends
            // come from those ends' facets too, so they are left out as well.
            const bool endsIn = std::abs(la::length(topo.pos[e.chain.front()] - c) - r) > 1e-6 * r + 1e-9;
            const std::size_t skip = endsIn ? 2 : 1;
            arc = n >= 2 * skip + 1;
            const Section &s1 = sections[std::min(skip, n - 1)];
            for (std::size_t j = skip; j + skip < n; ++j) {
                const Section &x = sections[j];
                arc = arc && la::length(rz(x.a) - rz(s1.a)) <= tol && la::length(rz(x.b) - rz(s1.b)) <= tol
                      && (!round || la::length(rz(x.centre) - rz(s1.centre)) <= tol);
            }
            if (curves::checking() && !arc) {
                std::fprintf(stderr, "truecurve: its section changes along it: not marked\n");
            }
            if (arc) {
                const std::size_t m = n / 2;
                // Marked by the true section: where the volume fix moved the arc's inner points out, that one moved back
                // in by as much (square to the axis), as the arc's ends lie.
                Section xs = sections[m];
                std::vector<vec3> ol = outline(frames[m], sections[m], out, margin);
                if (endsIn) {
                    const vec3 w = frames[m].p - c;
                    const vec3 u = la::normalize(w - ax * la::dot(w, ax));
                    const vec3 back = -u * (r - la::length(topo.pos[e.chain.front()] - c));
                    xs.a += back, xs.b += back, xs.centre += back;
                    for (vec3 &q : xs.arc)
                        q += back;
                    for (vec3 &q : ol)
                        q += back;
                }
                fits = turnedFits(ol, xs, round, c, ax, sides);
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
    // Run-ons for an inside corner (2026-12-16): past each end, along the curve (a sketch curve's, or an arc turned
    // about its axis) or straight on, as far as the trims' run.
    if (tool.cut && !e.closed) {
        const double run = 3 * size;
        vec3 ac, aa;
        double ar = 0;
        int asides = 96;
        const bool onArc = !straight && !curve && arcAxis(topo, e, ac, aa, ar, asides) && ar > 0;
        for (const bool last : {false, true}) {
            const Frame &ef = last ? frames.back() : frames.front();
            const std::vector<vec3> endRing = outline(ef, last ? sections.back() : sections.front(), out, margin);
            const vec3 outward = last ? ef.t : -ef.t;
            std::vector<std::vector<vec3>> on;
            if (curve)
                on = curveRunOn(onCurve, last, run, e.spec, steps, out, margin);
            else if (onArc) {
                const vec3 w = ef.p - ac;
                const double sign = la::dot(la::cross(aa, w), outward) >= 0 ? 1 : -1;
                const double turn = std::min(run / ar, M_PI / 2);
                const int parts = std::clamp(int(std::ceil(turn / (M_PI / 48))), 2, 48);
                for (int k = 1; k <= parts; ++k) {
                    const double t = sign * turn * k / parts, ct = std::cos(t), st = std::sin(t);
                    std::vector<vec3> ring = endRing;
                    for (vec3 &q : ring) {
                        const vec3 v = q - ac;
                        q = ac + v * ct + la::cross(aa, v) * st + aa * (la::dot(aa, v) * (1 - ct));
                    }
                    on.push_back(ring);
                }
                if (!last)
                    std::reverse(on.begin(), on.end());
            } else {
                std::vector<vec3> ring = endRing;
                for (vec3 &q : ring)
                    q += outward * run;
                on.push_back(ring);
            }
            {
                const double step = 1e-4 * size;
                std::vector<vec3> ring = endRing;
                if (onArc) {
                    const vec3 w = ef.p - ac;
                    const double t = (la::dot(la::cross(aa, w), outward) >= 0 ? 1 : -1) * step / ar, ct = std::cos(t), st = std::sin(t);
                    for (vec3 &q : ring) {
                        const vec3 v = q - ac;
                        q = ac + v * ct + la::cross(aa, v) * st + aa * (la::dot(aa, v) * (1 - ct));
                    }
                } else
                    for (vec3 &q : ring)
                        q += outward * step;
                Manifold slab = last ? sweep({endRing, ring}, false) : sweep({ring, endRing}, false);
                if (straight || arc)
                    slab = curves::tagFitted(slab, fits, straight, what);
                tool.lap[last ? 1 : 0] = slab;
            }
            if (on.empty())
                continue;
            if (last)
                on.insert(on.begin(), endRing);
            else
                on.push_back(endRing);
            // Lapping back over the tool's own end a hundredth of its size (where two cuts only touch, Manifold
            // leaves the body's film between them standing): the lap lies within the tool itself.
            if (!curve) {
                const double lap = 0.01 * size;
                std::vector<vec3> ring = endRing;
                if (onArc) {
                    const vec3 w = ef.p - ac;
                    const double t = -(la::dot(la::cross(aa, w), outward) >= 0 ? 1 : -1) * lap / ar, ct = std::cos(t), st = std::sin(t);
                    for (vec3 &q : ring) {
                        const vec3 v = q - ac;
                        q = ac + v * ct + la::cross(aa, v) * st + aa * (la::dot(aa, v) * (1 - ct));
                    }
                } else
                    for (vec3 &q : ring)
                        q -= outward * lap;
                if (last)
                    on.insert(on.begin(), ring);
                else
                    on.push_back(ring);
            }
            Manifold piece = sweep(on, false);
            // Kept to the material side of each flat face at the end (the outline's margin out past a face is
            // the air beside that face along the edge, not past its end).
            if (marks && marks->size() == topo.face.size() && !e.t1.empty() && !e.t2.empty())
                for (int side = 0; side < 2; ++side) {
                    const Surface &m = (*marks)[side == 0 ? (last ? e.t1.back() : e.t1.front()) : (last ? e.t2.back() : e.t2.front())];
                    const vec3 nf = side == 0 ? ef.n1 : ef.n2;
                    if (m.kind == Surface::Plane)
                        piece = piece.TrimByPlane(-nf, -la::dot(nf, ef.p));
                }
            if (straight || arc)
                piece = curves::tagFitted(piece, fits, straight, what);
            tool.on[last ? 1 : 0] = piece;
        }
    }
    for (const auto &[normal, offset] : stops)
        tool.solid = tool.solid.TrimByPlane(normal, offset);
    if ((straight || arc) && !stops.empty())
        tool.solid = curves::tagFitted(tool.solid, fits, straight, what);
    if (tool.solid.IsEmpty())
        why = "the swept section couldn't be made";
    return !tool.solid.IsEmpty();
}

// The nearest point of triangle abc to p, how far (Ericson, Real-Time Collision Detection 5.1.5).
double toTriangle(const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c) {
    const vec3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = la::dot(ab, ap), d2 = la::dot(ac, ap);
    if (d1 <= 0 && d2 <= 0)
        return la::length(p - a);
    const vec3 bp = p - b;
    const double d3 = la::dot(ab, bp), d4 = la::dot(ac, bp);
    if (d3 >= 0 && d4 <= d3)
        return la::length(p - b);
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0)
        return la::length(p - (a + ab * (d1 / (d1 - d3))));
    const vec3 cp = p - c;
    const double d5 = la::dot(ab, cp), d6 = la::dot(ac, cp);
    if (d6 >= 0 && d5 <= d6)
        return la::length(p - c);
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0)
        return la::length(p - (a + ac * (d2 / (d2 - d6))));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0)
        return la::length(p - (b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)))));
    const double den = 1 / (va + vb + vc);
    return la::length(p - (a + ab * (vb * den) + ac * (vc * den)));
}

// The frame a share `s` of the way from f to g (the point and every way in between, made unit again).
Frame between(const Frame &f, const Frame &g, double s) {
    Frame m;
    m.p = f.p + (g.p - f.p) * s;
    m.t = unit(f.t + (g.t - f.t) * s);
    m.n1 = unit(f.n1 + (g.n1 - f.n1) * s);
    m.n2 = unit(f.n2 + (g.n2 - f.n2) * s);
    m.u1 = unit(f.u1 + (g.u1 - f.u1) * s);
    m.u2 = unit(f.u2 + (g.u2 - f.u2) * s);
    m.ok = la::length(m.t) > 0 && la::length(m.n1) > 0 && la::length(m.n2) > 0;
    return m;
}

// A round swallowed where it runs on into the next (2026-12-11, owner: "the fillet tool WORKS AND WORKS RELIABLY
// EVERY TIME AND BLENDS EASILY for tiny fillets OR HUGE ones"): along a chain of rounds that carry straight on into
// each other (a straight edge, an arc, a straight edge round a rounded corner), each round's ball has to fit beside
// the chain's other faces too. Where it can't (a 2.54 mm round along a 2 mm arc: its centre would pass the arc's own
// centre, the sweep folds back on itself and leaves a scrap of inside-out surface), that stretch is swallowed, as the
// rolling ball swallows it: the rounds either side stop where their balls first touch the other faces (found to
// 1e-9 of a step), and between them the corner is cut (or filled) down to a ball there, as where three rounds meet.
// A chain whose balls all fit keeps its tools exactly as they were made.
void swallowRounds(const Topo &topo, const std::vector<Surface> &marks, const std::vector<Edge> &edges, std::vector<Tool> &tools,
                   const std::vector<char> &ok, const std::vector<std::array<bool, 2>> &square) {
    std::vector<std::size_t> list;
    for (std::size_t i = 0; i < edges.size(); ++i)
        if (ok[i] && tools[i].swept && rounds(edges[i].spec.kind) && !edges[i].closed && tools[i].sections.size() >= 2)
            list.push_back(i);
    if (list.size() < 2)
        return;
    // Chains: edges meeting end to end and leaving that point the opposite way (within 5 degrees, as smoothEnds).
    std::vector<std::size_t> up(edges.size());
    for (std::size_t i = 0; i < up.size(); ++i)
        up[i] = i;
    const std::function<std::size_t(std::size_t)> root = [&](std::size_t i) { return up[i] == i ? i : up[i] = root(up[i]); };
    const double smooth = std::cos(5 * M_PI / 180);
    const auto leaving = [&](const Edge &e, bool last) {
        const std::size_t n = e.chain.size();
        return last ? unit(topo.pos[e.chain[n - 2]] - topo.pos[e.chain[n - 1]]) : unit(topo.pos[e.chain[1]] - topo.pos[e.chain[0]]);
    };
    for (const std::size_t i : list)
        for (const std::size_t j : list)
            if (i < j && tools[i].cut == tools[j].cut)
                for (const bool li : {false, true})
                    for (const bool lj : {false, true}) {
                        const Edge &a = edges[i], &b = edges[j];
                        if ((li ? a.chain.back() : a.chain.front()) == (lj ? b.chain.back() : b.chain.front())
                            && la::dot(leaving(a, li), leaving(b, lj)) < -smooth)
                            up[root(i)] = root(j);
                    }
    std::map<std::size_t, std::vector<std::size_t>> chains;
    for (const std::size_t i : list)
        chains[root(i)].push_back(i);
    std::map<std::uint32_t, std::vector<std::size_t>> trisOf;
    const double tol = 1e-6 * std::max(1.0, topo.size);
    for (const auto &[key, chain] : chains) {
        if (chain.size() < 2)
            continue;
        std::set<std::uint32_t> faces;
        for (const std::size_t i : chain)
            faces.insert({edges[i].f1, edges[i].f2});
        for (const std::uint32_t f : faces)
            if (!trisOf.count(f))
                for (std::size_t k = 0; k < topo.face.size(); ++k)
                    if (topo.face[k] == f)
                        trisOf[f].push_back(k);
        // Whether a section's ball fits beside the chain's faces other than its own edge's two.
        // (Sampling allows the ball a hair's touch, 1e-4 of its radius, so a round carrying on along a face it is
        // tangent to still fits; where the rounds stop is found with none, so rounds stopping at one ball stop at
        // the same centre, exactly.)
        // A curved face's facets lie inside its true surface by up to their sag (2026-12-16, owner's speaker mount:
        // a 2.54 mm round on a 2.78 mm lug end, its ball tangent to the lug's sides and end, was taken as not fitting
        // against the end's facets and the lug cut down to a ball): each triangle's sag from its own mark (at its
        // middle and its sides' middles) is allowed too.
        std::map<std::size_t, double> sagOf;
        const auto sag = [&](std::size_t k) {
            const auto it = sagOf.find(k);
            if (it != sagOf.end())
                return it->second;
            double s = 0;
            const Surface &m = marks[k];
            if (m.kind != Surface::Plane && m.kind != Surface::Unknown) {
                const vec3 a = topo.pos[topo.tri[3 * k]], b = topo.pos[topo.tri[3 * k + 1]], c = topo.pos[topo.tri[3 * k + 2]];
                for (const vec3 &q : {(a + b + c) / 3.0, (a + b) / 2.0, (b + c) / 2.0, (c + a) / 2.0}) {
                    const double o = m.off(q);
                    if (o < 1e300)
                        s = std::max(s, o);
                }
            }
            return sagOf[k] = s;
        };
        const auto fits = [&](const Edge &e, const Section &x, bool exact = false) {
            for (const std::uint32_t f : faces) {
                if (f == e.f1 || f == e.f2)
                    continue;
                for (const std::size_t k : trisOf[f])
                    if (toTriangle(x.centre, topo.pos[topo.tri[3 * k]], topo.pos[topo.tri[3 * k + 1]], topo.pos[topo.tri[3 * k + 2]])
                        < x.r - sag(k) - (exact ? 1e-12 * x.r : std::max(tol, 1e-4 * x.r)))
                        return false;
            }
            return true;
        };
        // Each edge sampled densely (a quarter of its radius apart at most; a straight edge has only its two ends):
        // every point its frame, section, whether its ball fits, and which of the edge's own points it is (or -1).
        struct Spot {
            Frame f;
            Section x;
            bool fits = true;
            long own = -1;
        };
        std::map<std::size_t, std::vector<Spot>> spots;
        bool any = false;
        for (const std::size_t i : chain) {
            const Tool &tool = tools[i];
            std::vector<Spot> &list = spots[i];
            const std::size_t n = tool.sections.size();
            for (std::size_t j = 0; j < n; ++j) {
                list.push_back({tool.frames[j], tool.sections[j], fits(edges[i], tool.sections[j]), long(j)});
                if (j + 1 == n)
                    break;
                const double len = la::length(tool.frames[j + 1].p - tool.frames[j].p);
                const int k = std::clamp(int(std::ceil(len / (0.25 * std::max(tool.sections[j].r, 1e-9)))), 1, 64);
                for (int q = 1; q < k; ++q) {
                    Spot sp;
                    sp.f = between(tool.frames[j], tool.frames[j + 1], double(q) / k);
                    if (!sp.f.ok || !sectionAt(sp.f, edges[i].spec, tool.steps, sp.x))
                        continue;
                    sp.fits = fits(edges[i], sp.x);
                    list.push_back(sp);
                }
            }
            for (const Spot &sp : list)
                any = any || !sp.fits;
        }
        if (!any)
            continue;
        // A round along an arc it can't roll round (2026-12-16, owner: the round round a 2 mm corner "is not the same
        // shape it should be"): where the edge is an arc and the round's section is the same all the way round it (a
        // flat square to the arc's axis and a cylinder round it: a rounded post's top), the round keeps that same
        // section, turned about the arc's axis, as far as the axis (Revolve keeps only what lies on the arc's side).
        // Every section is then the straight rounds' own, touching both faces as they do; where the ball is bigger
        // than the arc, its centre lies past the axis and the turned round closes to a point there (a spindle torus,
        // R < 0: its tube's middle on the far side). The rounds either side stay as they were made.
        bool turnedAll = true, turnedAny = false;
        std::vector<std::pair<std::size_t, Manifold>> turned;
        std::vector<std::size_t> others;   // not turned: fine where they only meet a turned arc's ball (a straight round's end)
        for (const std::size_t i : chain) {
            const std::vector<Spot> &sp = spots[i];
            if (std::all_of(sp.begin(), sp.end(), [](const Spot &q) { return q.fits; }))
                continue;
            const Edge &e = edges[i];
            const Tool &tool = tools[i];
            const std::size_t n = e.chain.size();
            // The arc's axis from its faces' true surfaces: a cylinder, and a flat square to its axis.
            bool good = n >= 3 && !trisOf[e.f1].empty() && !trisOf[e.f2].empty();
            vec3 O, axis;
            double rad = 0;
            if (good) {
                const Surface &m1 = marks[trisOf[e.f1].front()], &m2 = marks[trisOf[e.f2].front()];
                const Surface &cyl = m1.kind == Surface::Cylinder ? m1 : m2, &flat = m1.kind == Surface::Cylinder ? m2 : m1;
                good = cyl.kind == Surface::Cylinder && flat.kind == Surface::Plane && std::abs(la::dot(unit(cyl.d), unit(flat.d))) > 1 - 1e-9;
                if (good) {
                    axis = unit(cyl.d);
                    O = cyl.c + axis * la::dot(topo.pos[e.chain.front()] - cyl.c, axis);
                    rad = cyl.r;
                }
            }
            // Each section as (out from the axis, along it), signed: past the axis is negative.
            const auto rz = [&](const vec3 &q, const vec3 &u) { const vec3 w = q - O; return vec2(la::dot(w, u), la::dot(w, axis)); };
            const auto radial = [&](const vec3 &p) { const vec3 w = p - O; return unit(w - axis * la::dot(w, axis)); };
            // Its section at both ends (where its points lie on the true arc; between them the volume fix moves
            // them out): the same.
            if (good && tool.sections.size() == tool.frames.size() && tool.sections.size() >= 2) {
                const vec2 c0 = rz(tool.sections.front().centre, radial(tool.frames.front().p));
                const vec2 c1 = rz(tool.sections.back().centre, radial(tool.frames.back().p));
                good = la::length(c1 - c0) < 1e-6 * std::max(1.0, topo.size) && std::abs(tool.sections.back().r - tool.sections.front().r) < tol;
            } else {
                good = false;
            }
            if (!good) {
                others.push_back(i);
                continue;
            }
            // The outline (the tool's own, as its sweep had it) in the plane at the arc's start.
            const vec3 u0 = radial(topo.pos[e.chain.front()]), u1 = radial(topo.pos[e.chain.back()]);
            vec3 Z = axis;
            if (la::dot(la::cross(u0, radial(topo.pos[e.chain[n / 2]])), Z) < 0)
                Z = -Z;
            const auto rzZ = [&](const vec3 &q, const vec3 &u) { const vec3 w = q - O; return vec2(la::dot(w, u), la::dot(w, Z)); };
            const Frame &f0 = tool.frames.front();
            const Section &x0 = tool.sections.front();
            const std::vector<vec3> ring = outline(f0, x0, tool.out, tool.margin);
            manifold::SimplePolygon poly;
            for (const vec3 &q : ring)
                poly.push_back(rzZ(q, radial(f0.p)));
            double area = 0;
            for (std::size_t k = 0; k < poly.size(); ++k)
                area += la::cross(poly[k], poly[(k + 1) % poly.size()]);
            if (area < 0)
                std::reverse(poly.begin(), poly.end());
            const double angle = std::atan2(la::dot(la::cross(u0, u1), Z), la::dot(u0, u1));
            const double degrees = (angle > 1e-9 ? angle : angle + 2 * M_PI) * 180 / M_PI;
            // As many steps as the arc's own (its points evenly spread round it), so the cut meets its facets.
            int steps = int(n - 1);
            for (std::size_t k = 1; k < n && steps > 0; ++k) {
                const double a = std::acos(std::clamp(la::dot(radial(topo.pos[e.chain[k - 1]]), radial(topo.pos[e.chain[k]])), -1.0, 1.0));
                if (std::abs(a - degrees * M_PI / 180 / (n - 1)) > 1e-6)
                    steps = 0;
            }
            if (steps <= 0)
                steps = std::max(2, roundSteps(degrees * M_PI / 180, rad + x0.r, topo.size));
            const vec3 Y = la::cross(Z, u0);
            const manifold::mat3x4 place(u0, Y, Z, O);
            Manifold piece = Manifold::Revolve({poly}, steps, degrees);
            // Each step moved out as far as the arc's own point there (Lite's volume fix moves an arc's inner points
            // out a little; its ends stay on the true arc), so the turned round meets the wall's facets exactly.
            if (steps == int(n - 1)) {
                std::vector<double> grow(n, 1.0);
                for (std::size_t k = 0; k < n; ++k) {
                    const vec3 w = topo.pos[e.chain[k]] - O;
                    grow[k] = la::length(w - axis * la::dot(w, axis)) / rad;
                }
                const double dPhi = degrees * M_PI / 180 / steps;
                piece = piece.Warp([&](vec3 &v) {
                    const double rho = std::hypot(v.x, v.y);
                    if (rho <= 0)
                        return;
                    const long k = std::lround(std::atan2(v.y, v.x) / dPhi);
                    if (k >= 0 && k < long(n))
                        v.x *= grow[std::size_t(k)], v.y *= grow[std::size_t(k)];
                });
            }
            piece = piece.Transform(place);
            // Its ends carried a hundredth of the radius straight on into the rounds either side (so none meet face
            // to face), the section as Revolve keeps it (the arc's side of the axis).
            manifold::SimplePolygon kept;
            for (std::size_t k = 0; k < poly.size(); ++k) {
                const vec2 a = poly[k], b = poly[(k + 1) % poly.size()];
                if (a.x >= 0)
                    kept.push_back(a);
                if ((a.x < 0) != (b.x < 0))
                    kept.push_back(vec2(0, a.y + (b.y - a.y) * (0 - a.x) / (b.x - a.x)));
            }
            const double lap = 0.01 * x0.r;
            std::vector<Manifold> parts{piece};
            std::vector<Fit> fits;
            {
                Fit round;
                std::vector<Fit> tf = turnedFits(ring, x0, true, O, Z, 96);
                if (!tf.empty()) {
                    const vec2 m = rzZ(x0.centre, radial(f0.p));
                    if (std::abs(m.x) > 1e-9 * std::max(1.0, topo.size) && tf[0].surface.kind == Surface::Torus)
                        tf[0].surface.R = m.x;   // signed: the tube's middle past the axis when negative
                    fits = tf;
                }
            }
            if (kept.size() >= 3 && lap > 0) {
                for (const bool end : {false, true}) {
                    const vec3 u = end ? u1 : u0;
                    const vec3 t = end ? la::cross(Z, u1) : -la::cross(Z, u0);
                    const Manifold slab = Manifold::Extrude({kept}, lap).Transform(manifold::mat3x4(u, Z, t, O));
                    parts.push_back(slab.Volume() < 0 ? Manifold() : slab);
                    // Its round lies on the straight round's cylinder there.
                    const vec2 m = rzZ(x0.centre, u0);
                    Fit cyl;
                    cyl.surface.kind = Surface::Cylinder;
                    cyl.surface.c = O + u * m.x + Z * m.y;
                    cyl.surface.d = t;
                    cyl.surface.r = x0.r;
                    cyl.tol = 0.01 * x0.r + 1e-9;
                    fits.push_back(cyl);
                }
            }
            piece = Manifold::BatchBoolean(parts, manifold::OpType::Add);
            if (piece.IsEmpty() || !(piece.Volume() > 0)) {
                turnedAll = false;
                continue;
            }
            turned.push_back({i, curves::tagFitted(piece, fits, true, "Fillet")});
            turnedAny = true;
        }
        for (const std::size_t i : others) {
            bool beside = false;
            for (const auto &tp : turned)
                for (const std::uint32_t v : {edges[tp.first].chain.front(), edges[tp.first].chain.back()})
                    beside = beside || v == edges[i].chain.front() || v == edges[i].chain.back();
            turnedAll = turnedAll && beside;
        }
        if (turnedAny && turnedAll) {
            for (auto &[i, piece] : turned) {
                tools[i].solid = std::move(piece);
                tools[i].runOn = Manifold();
                std::fprintf(stderr, "chamfer: Lite: edge %d: a round too big for its arc (radius %.4f): its section turned "
                                     "round the arc's axis\n", edges[i].id, tools[i].sections.front().r);
            }
            continue;
        }
        struct Stop {
            vec3 centre;
            double r;
            std::vector<vec3> arc;   // its round's points, a to b (as the swept run's last outline)
            vec3 in;                 // the way into the run from there, by `lap`
        };
        // The corner reaches a little way into the runs (a hundredth of the radius, along each run), its ball piece
        // with it, so it overlaps them there by just their own shape rather than meeting them face to face (faces
        // meeting exactly leave a film of surface between them).
        const double lapShare = 0.01;
        std::vector<Stop> balls;                               // where a run of fitting balls stops: its last ball
        std::vector<std::vector<vec3>> wedges;                 // the swallowed stretches, step by step: each hull's points
        int swallowedEdges = 0;
        for (const std::size_t i : chain) {
            const Edge &e = edges[i];
            Tool &tool = tools[i];
            const std::vector<Spot> &sp = spots[i];
            if (std::all_of(sp.begin(), sp.end(), [](const Spot &q) { return q.fits; }))
                continue;
            ++swallowedEdges;
            const std::size_t n = sp.size();
            const auto ring = [&](const Frame &fr, const Section &x) { return outline(fr, x, tool.out, tool.margin); };
            // The frame and section where the balls stop fitting, between spot j (fits) and k (doesn't).
            const auto edgeOf = [&](std::size_t j, std::size_t k, Frame &fr, Section &x) {
                double lo = 0, hi = 1;
                fr = sp[j].f;
                x = sp[j].x;
                for (int it = 0; it < 40; ++it) {
                    const double mid = (lo + hi) / 2;
                    const Frame m = between(sp[j].f, sp[k].f, mid);
                    Section y;
                    if (m.ok && sectionAt(m, e.spec, tool.steps, y) && fits(e, y, true)) {
                        lo = mid;
                        fr = m;
                        x = y;
                    } else {
                        hi = mid;
                    }
                }
            };
            std::vector<Manifold> kept;
            std::size_t a = 0;
            while (a < n) {
                std::size_t b = a;
                while (b + 1 < n && sp[b + 1].fits == sp[a].fits)
                    ++b;
                if (sp[a].fits) {
                    // A run of fitting balls: swept as before (through the edge's own points), stopping square where
                    // the balls stop fitting.
                    std::vector<std::vector<vec3>> rings;
                    std::vector<Section> runSecs;
                    Frame fr;
                    Section x;
                    const auto stopHere = [&](const std::vector<vec3> &rg, const Section &y, const vec3 &in) {
                        balls.push_back({y.centre, y.r, std::vector<vec3>(rg.begin(), rg.end() - 3), in * (lapShare * y.r)});
                    };
                    // Each run also carries on a little past where it stops (a fifth of the radius, straight on: there the
                    // ball lies a fiftieth of its radius within it, more than its facets stand proud), so it takes nothing
                    // the ball keeps, only the ball piece's facets where they stand proud of the run's own outline
                    // (leaving no ledge where they meet).
                    const double past = 0.2;
                    const auto carried = [&](std::vector<vec3> rg, const vec3 &by) {
                        for (vec3 &q : rg)
                            q += by;
                        return rg;
                    };
                    if (a > 0) {
                        edgeOf(a, a - 1, fr, x);
                        rings.push_back(carried(ring(fr, x), -fr.t * (past * x.r)));
                        rings.push_back(ring(fr, x));
                        runSecs.push_back(x);
                        stopHere(rings.back(), x, fr.t);
                    }
                    for (std::size_t j = a; j <= b; ++j)
                        if (sp[j].own >= 0 || (j == a && a == 0) || (j == b && b + 1 == n)) {
                            rings.push_back(ring(sp[j].f, sp[j].x));
                            runSecs.push_back(sp[j].x);
                        }
                    if (b + 1 < n) {
                        edgeOf(b, b + 1, fr, x);
                        rings.push_back(ring(fr, x));
                        runSecs.push_back(x);
                        stopHere(rings.back(), x, -fr.t);
                        rings.push_back(carried(ring(fr, x), fr.t * (past * x.r)));
                    }
                    // At the edge's own ends it runs on and is trimmed as before (endStops), unless it stops square.
                    std::vector<std::pair<vec3, double>> stops;
                    const vec3 inner = (topo.pos[e.chain[(e.chain.size() - 1) / 2]] + topo.pos[e.chain[e.chain.size() / 2]]) / 2.0;
                    double size = 1e-3;
                    for (const Section &y : runSecs)
                        size = std::max(size, y.size);
                    if (a == 0 && !square[i][0]) {
                        const auto st = endStops(topo, e, false, tool.frames.front().t, inner);
                        if (!st.empty()) {
                            std::vector<vec3> r0 = rings.front();
                            for (vec3 &q : r0)
                                q -= tool.frames.front().t * (3 * size);
                            rings.insert(rings.begin(), r0);
                            stops.insert(stops.end(), st.begin(), st.end());
                        }
                    }
                    if (b + 1 == n && !square[i][1]) {
                        const auto st = endStops(topo, e, true, tool.frames.back().t, inner);
                        if (!st.empty()) {
                            std::vector<vec3> r1 = rings.back();
                            for (vec3 &q : r1)
                                q += tool.frames.back().t * (3 * size);
                            rings.push_back(r1);
                            stops.insert(stops.end(), st.begin(), st.end());
                        }
                    }
                    Manifold run = rings.size() >= 2 ? sweep(rings, false) : Manifold();
                    for (const auto &[normal, offset] : stops)
                        run = run.TrimByPlane(normal, offset);
                    Fit cylinder;
                    if (!run.IsEmpty() && straightRound(topo, e, runSecs, cylinder))
                        run = curves::tagFitted(run, {cylinder}, true, "Fillet");
                    if (!run.IsEmpty())
                        kept.push_back(run);
                } else {
                    // A swallowed stretch: its wedge, step by step (each step the hull of the two outlines' corners,
                    // never folded however the steps lie), from where the balls stopped to where they start again.
                    std::vector<std::vector<vec3>> rings;
                    Frame fr;
                    Section x;
                    const auto lapped = [&](std::vector<vec3> rg, const vec3 &by) {
                        for (vec3 &q : rg)
                            q += by;
                        return rg;
                    };
                    if (a > 0) {
                        edgeOf(a - 1, a, fr, x);
                        rings.push_back(lapped(ring(fr, x), -fr.t * (lapShare * x.r)));
                        rings.push_back(ring(fr, x));
                    }
                    for (std::size_t j = a; j <= b; ++j)
                        rings.push_back(ring(sp[j].f, sp[j].x));
                    if (b + 1 < n) {
                        edgeOf(b + 1, b, fr, x);
                        rings.push_back(ring(fr, x));
                        rings.push_back(lapped(ring(fr, x), fr.t * (lapShare * x.r)));
                    }
                    const auto corners = [](const std::vector<vec3> &r) {
                        const std::size_t m = r.size();   // a, the arc, b, out past b, behind the edge, out past a
                        return std::vector<vec3>{r[0], r[m - 4], r[m - 3], r[m - 2], r[m - 1]};
                    };
                    for (std::size_t j = 0; j + 1 < rings.size(); ++j) {
                        std::vector<vec3> pts = corners(rings[j]);
                        const std::vector<vec3> next = corners(rings[j + 1]);
                        pts.insert(pts.end(), next.begin(), next.end());
                        wedges.push_back(pts);
                    }
                }
                a = b + 1;
            }
            tool.solid = kept.empty() ? Manifold() : Manifold::BatchBoolean(kept, manifold::OpType::Add);
            tool.runOn = Manifold();
        }
        // The swallowed corner: its wedges less a ball at each place the rounds stopped.
        std::vector<Manifold> hulls;
        for (const std::vector<vec3> &pts : wedges) {
            const Manifold h = Manifold::Hull(pts);
            if (!h.IsEmpty() && h.Volume() > 0)
                hulls.push_back(h);
        }
        Manifold corner = hulls.empty() ? Manifold() : Manifold::BatchBoolean(hulls, manifold::OpType::Add);
        std::vector<Fit> spheres;
        if (!corner.IsEmpty() && !balls.empty()) {
            // Rounds stopping at the same ball (two runs swallowed toward each other meet at one centre): the ball's
            // piece between their last arcs, stepped across from one to the other as ballCorner steps its sides (so
            // the arcs' own points are its edges and the runs meet it without a step); a lone stop: the whole ball.
            std::vector<Manifold> round;
            std::vector<char> used(balls.size(), 0);
            for (std::size_t k = 0; k < balls.size(); ++k) {
                if (used[k])
                    continue;
                used[k] = 1;
                const Stop &A = balls[k];
                // Each stop's lap: its outline's ball side carried straight on into its run (a slab of its own shape).
                const auto lap = [](const Stop &S) {
                    std::vector<vec3> slab{S.centre, S.centre + S.in};
                    for (const vec3 &q : S.arc) {
                        slab.push_back(q);
                        slab.push_back(q + S.in);
                    }
                    return Manifold::Hull(slab);
                };
                std::vector<Manifold> laps{lap(A)};
                std::vector<vec3> pts{A.centre};
                pts.insert(pts.end(), A.arc.begin(), A.arc.end());
                bool paired = false;
                for (std::size_t q = k + 1; q < balls.size(); ++q) {
                    const Stop &B = balls[q];
                    if (used[q] || la::length(B.centre - A.centre) > 1e-3 * A.r || B.arc.size() != A.arc.size())
                        continue;
                    used[q] = 1;
                    paired = true;
                    laps.push_back(lap(B));
                    std::vector<vec3> arcB = B.arc;
                    if (la::length(A.arc.front() - arcB.front()) + la::length(A.arc.back() - arcB.back())
                        > la::length(A.arc.front() - arcB.back()) + la::length(A.arc.back() - arcB.front()))
                        std::reverse(arcB.begin(), arcB.end());
                    for (std::size_t i = 0; i < A.arc.size(); ++i) {
                        const vec3 da = A.arc[i] - A.centre, db = arcB[i] - A.centre;
                        const double la_ = la::length(da), lb = la::length(db);
                        const vec3 ua = da / la_, ub = db / lb;
                        const double w = std::acos(std::clamp(la::dot(ua, ub), -1.0, 1.0));
                        const int m = roundSteps(w, A.r, topo.size);
                        for (int j = 1; j <= m; ++j) {
                            const double t = double(j) / m;
                            const vec3 u = w < 1e-9 ? ua : (ua * std::sin((1 - t) * w) + ub * std::sin(t * w)) / std::sin(w);
                            if (j == m) {
                                pts.push_back(arcB[i]);   // the other round's own point, exactly
                                continue;
                            }
                            const double len = (i == 0 || i + 1 == A.arc.size()) ? A.r : la_ + (lb - la_) * t;
                            pts.push_back(A.centre + u * len);
                        }
                    }
                }
                if (paired) {
                    laps.push_back(Manifold::Hull(pts));
                    round.push_back(Manifold::BatchBoolean(laps, manifold::OpType::Add));
                } else {
                    round.push_back(fairSphere(A.r, topo.size).Translate(A.centre));
                }
                spheres.push_back(sphereFit(A.centre, A.r));
            }
            corner = corner - Manifold::BatchBoolean(round, manifold::OpType::Add);
            corner = curves::tagFitted(corner, spheres, true, "Fillet corner");
        }
        if (!corner.IsEmpty()) {
            Tool &first = tools[chain.front()];
            first.solid = first.solid.IsEmpty() ? corner : first.solid + corner;
        }
        std::fprintf(stderr, "chamfer: Lite: a chain of %zu round(s): %d of them swallowed in part where the ball can't fit beside "
                             "the chain's other faces; %zu place(s) where the rounds stop, cut down to a ball there\n",
                     chain.size(), swallowedEdges, balls.size());
    }
}

// An added round carried on over a smaller one made before (2026-12-11, owner: "we want this to intelligently apply
// them so that it blends them all together! Even if done at different times!"): where an added (inside) round ends
// against an earlier, smaller added round lying in the same corner further on (a foot rounded R2, then the walls
// beside it R2.54), the new round carries on along that corner over the earlier one, as it would have had both been
// made at once (one round all along, the bigger filling the smaller). The corner it follows is where the floor and
// the walls the earlier round joins would meet (worked out from their true surfaces, the earlier round taken away);
// it runs as far as the earlier round does, into the next new round if one starts there. Each piece the earlier round
// left (a stretch along a flat wall, round a post) is carried in one sweep. Nothing changes where no smaller earlier
// round lies at an end.
std::vector<Manifold> carryOver(const Topo &topo, const std::vector<Surface> &marks, const std::vector<Edge> &edges,
                                std::vector<Tool> &tools, const std::vector<char> &ok) {
    std::vector<Manifold> out;
    if (marks.size() != topo.face.size())
        return out;
    const double size = std::max(1.0, topo.size), tol = 1e-9 * size;
    const auto facet = [&](std::size_t k) {
        const vec3 a = topo.pos[topo.tri[3 * k]], b = topo.pos[topo.tri[3 * k + 1]], c = topo.pos[topo.tri[3 * k + 2]];
        return unit(la::cross(b - a, c - a));
    };
    std::map<std::uint32_t, std::vector<std::size_t>> trisOf;
    for (std::size_t k = 0; k < topo.face.size(); ++k)
        trisOf[topo.face[k]].push_back(k);
    // Each line between two faces: its faces and whether they meet smoothly (their true normals within 2 degrees
    // at its middle, each the way its facets face).
    struct Line {
        std::vector<std::uint64_t> pts;
        std::uint32_t fa = 0, fb = 0;
        bool smooth = false;
    };
    std::vector<Line> lines;
    for (const auto &line : topo.edges) {
        if (line.size() < 2)
            continue;
        const std::size_t m = (line.size() - 1) / 2;
        const std::vector<std::size_t> tr = topo.trianglesOn(line[m], line[m + 1]);
        if (tr.size() != 2 || topo.face[tr[0]] == topo.face[tr[1]])
            continue;
        Line l;
        l.pts.assign(line.begin(), line.end());
        l.fa = topo.face[tr[0]];
        l.fb = topo.face[tr[1]];
        const vec3 mid = (topo.pos[line[m]] + topo.pos[line[m + 1]]) / 2.0;
        vec3 n[2];
        for (int k = 0; k < 2; ++k) {
            n[k] = facet(tr[std::size_t(k)]);
            const Surface &mk = marks[tr[std::size_t(k)]];
            vec3 tn;
            if (mk.kind != Surface::Unknown && mk.off(mid, &tn) < 1e-3 * size && la::length(tn) > 1e-12)
                n[k] = la::dot(tn, n[k]) < 0 ? -unit(tn) : unit(tn);
        }
        l.smooth = la::dot(n[0], n[1]) > kRunsOnDot;
        lines.push_back(std::move(l));
    }
    const auto markOf = [&](std::uint32_t f) -> const Surface & { return marks[trisOf[f].front()]; };
    // The nearest point to p on a polyline, and how far.
    const auto nearestOn = [&](const std::vector<std::uint64_t> &pl, const vec3 &p, vec3 &at) {
        double best = 1e300;
        for (std::size_t k = 0; k + 1 < pl.size(); ++k) {
            const vec3 a = topo.pos[pl[k]], b = topo.pos[pl[k + 1]], ab = b - a;
            const double len2 = la::dot(ab, ab);
            const double s = len2 > 0 ? std::clamp(la::dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
            const vec3 q = a + ab * s;
            if (la::length(p - q) < best) {
                best = la::length(p - q);
                at = q;
            }
        }
        return best;
    };
    // A face's outward normal at p: its true surface's, the way its nearest facet faces.
    const auto normalAt = [&](std::uint32_t f, const vec3 &p) {
        std::size_t best = trisOf[f].front();
        double d = 1e300;
        for (const std::size_t k : trisOf[f]) {
            const vec3 c = (topo.pos[topo.tri[3 * k]] + topo.pos[topo.tri[3 * k + 1]] + topo.pos[topo.tri[3 * k + 2]]) / 3.0;
            if (la::length(c - p) < d) {
                d = la::length(c - p);
                best = k;
            }
        }
        vec3 n = facet(best), tn;
        if (marks[best].kind != Surface::Unknown && marks[best].off(p, &tn) < 1e-3 * size && la::length(tn) > 1e-12)
            n = la::dot(tn, n) < 0 ? -unit(tn) : unit(tn);
        return n;
    };
    std::set<std::uint32_t> used;   // earlier rounds already carried over (from the round at its other end)
    for (std::size_t i = 0; i < edges.size(); ++i) {
        const Edge &e = edges[i];
        if (!ok[i] || tools[i].cut || !tools[i].swept || e.closed || !rounds(e.spec.kind) || e.spec.kind == 4)
            continue;
        const double R = e.spec.d1;
        for (const bool last : {false, true}) {
            const vec3 P = topo.pos[last ? e.chain.back() : e.chain.front()];
            for (const std::uint32_t F : {e.f1, e.f2}) {
                const std::uint32_t W = F == e.f1 ? e.f2 : e.f1;
                const Surface &floorMark = markOf(F);
                if (floorMark.kind == Surface::Unknown)
                    continue;
                const auto isFloor = [&](std::uint32_t f) { return f == F || markOf(f).same(floorMark, tol * 100); };
                // The earlier round: a curved face meeting the floor smoothly, its line there passing nearest P.
                std::uint32_t seed = 0;
                bool found = false;
                double bestD = 1.5 * R;
                for (const Line &l : lines) {
                    if (!l.smooth || isFloor(l.fa) == isFloor(l.fb))
                        continue;
                    const std::uint32_t h = isFloor(l.fa) ? l.fb : l.fa;
                    if (h == W || !markOf(h).curved() || used.count(h))
                        continue;
                    vec3 q;
                    const double d = nearestOn(l.pts, P, q);
                    if (d < bestD) {
                        bestD = d;
                        seed = h;
                        found = true;
                    }
                }
                if (!found)
                    continue;
                // All of it: the curved faces joined to it that also meet the floor smoothly (an earlier corner patch
                // may meet the round beside it, or the post it wraps, at an angle).
                const auto touchesFloor = [&](std::uint32_t f) {
                    for (const Line &l : lines)
                        if (l.smooth && ((l.fa == f && isFloor(l.fb)) || (l.fb == f && isFloor(l.fa))))
                            return true;
                    return false;
                };
                std::set<std::uint32_t> H{seed};
                std::vector<std::uint32_t> todo{seed};
                while (!todo.empty()) {
                    const std::uint32_t h = todo.back();
                    todo.pop_back();
                    for (const Line &l : lines) {
                        if (l.fa != h && l.fb != h)
                            continue;
                        const std::uint32_t g = l.fa == h ? l.fb : l.fa;
                        if (H.count(g) || isFloor(g) || g == W || !markOf(g).curved() || !touchesFloor(g))
                            continue;
                        H.insert(g);
                        todo.push_back(g);
                    }
                }
                // An added round only (its centre of curve outside the body: on a cylinder, ball or ring the side its
                // facets face); a round cut into the body (a post's rounded corner standing on the floor) is a wall.
                bool added = true;
                for (const std::uint32_t h : H) {
                    const Surface &mk = markOf(h);
                    if (mk.kind != Surface::Cylinder && mk.kind != Surface::Sphere && mk.kind != Surface::Torus)
                        continue;
                    const std::size_t k = trisOf[h].front();
                    const vec3 q = (topo.pos[topo.tri[3 * k]] + topo.pos[topo.tri[3 * k + 1]] + topo.pos[topo.tri[3 * k + 2]]) / 3.0;
                    const vec3 v = q - mk.c;
                    vec3 centre = mk.c;
                    if (mk.kind == Surface::Cylinder) {
                        centre = mk.c + mk.d * la::dot(v, mk.d);
                    } else if (mk.kind == Surface::Torus) {
                        const vec3 radial = v - mk.d * la::dot(v, mk.d);
                        if (la::length(radial) > 1e-12)
                            centre = mk.c + unit(radial) * mk.R;
                    }
                    added = added && la::dot(centre - q, facet(k)) > 0;
                }
                if (!added)
                    continue;
                // Its lines on the floor, and on the walls (in order, from P's end): the corner it hides is where the
                // floor and those walls meet, each wall line's points put on both (Newton steps).
                std::vector<const Line *> onFloor, onWall;
                for (const Line &l : lines) {
                    const bool ha = H.count(l.fa) > 0, hb = H.count(l.fb) > 0;
                    if (ha == hb)
                        continue;
                    const std::uint32_t g = ha ? l.fb : l.fa;
                    if (isFloor(g)) {
                        if (l.smooth)
                            onFloor.push_back(&l);
                    } else if (g != W) {
                        onWall.push_back(&l);
                    }
                }
                if (onFloor.empty() || onWall.empty())
                    continue;
                std::vector<vec3> pts;                 // the hidden corner, from P on
                std::vector<std::uint32_t> wallOf;     // each point's wall
                bool good = true;
                {
                    std::vector<char> taken(onWall.size(), 0);
                    vec3 end = P;
                    for (std::size_t k0 = 0; k0 < onWall.size() && good; ++k0) {
                        std::size_t pick = onWall.size();
                        bool flip = false;
                        double d = pts.empty() ? 1.5 * R : 1e-3 * R;
                        for (std::size_t k = 0; k < onWall.size(); ++k) {
                            if (taken[k])
                                continue;
                            const Line &l = *onWall[k];
                            // From P: the wall line's end on the floor (its corner) is where it starts.
                            const auto from = [&](const vec3 &q) {
                                if (!pts.empty())
                                    return la::length(q - end);
                                vec3 c = q;
                                return curves::cornerOf(floorMark, markOf(H.count(l.fa) ? l.fb : l.fa), floorMark, c, tol, 2 * R) ? la::length(c - P)
                                                                                                                                  : la::length(q - P);
                            };
                            const double da = from(topo.pos[l.pts.front()]), db = from(topo.pos[l.pts.back()]);
                            if (da < d) {
                                d = da;
                                pick = k;
                                flip = false;
                            }
                            if (db < d) {
                                d = db;
                                pick = k;
                                flip = true;
                            }
                        }
                        if (pick == onWall.size())
                            break;
                        taken[pick] = 1;
                        const Line &l = *onWall[pick];
                        const std::uint32_t g = H.count(l.fa) ? l.fb : l.fa;
                        std::vector<vec3> chain;
                        for (const std::uint64_t v : l.pts)
                            chain.push_back(topo.pos[v]);
                        if (flip)
                            std::reverse(chain.begin(), chain.end());
                        end = chain.back();
                        std::vector<vec3> on = curves::edgeExact(floorMark, markOf(g), chain, 0.25 * R, 1e-7 * size);
                        // A wall standing square on a flat floor (a post's side or its rounded corner): the wall's own
                        // points dropped to the floor, as its facets stand (so the round meets them, its points moved
                        // out as the wall's are by the volume fix, as a round along an edge is made from its points).
                        {
                            const Surface &w = markOf(g);
                            const vec3 nF = unit(floorMark.d);
                            const bool upright = floorMark.kind == Surface::Plane
                                                 && ((w.kind == Surface::Plane && std::abs(la::dot(unit(w.d), nF)) < 1e-9)
                                                     || (w.kind == Surface::Cylinder && std::abs(la::dot(unit(w.d), nF)) > 1 - 1e-9));
                            if (upright && on.size() >= 2 && chain.size() >= 2) {
                                std::vector<vec3> dropped;
                                for (const vec3 &v : chain)
                                    dropped.push_back(v - nF * la::dot(v - floorMark.c, nF));
                                if (la::length(dropped.front() - on.front()) < 1e-6 * size && la::length(dropped.back() - on.back()) < 1e-6 * size)
                                    on = dropped;
                            }
                        }
                        if (on.size() < 2) {
                            good = false;
                            break;
                        }
                        for (std::size_t k = pts.empty() ? 0 : 1; k < on.size(); ++k) {
                            pts.push_back(on[k]);
                            wallOf.push_back(g);
                        }
                    }
                }
                // Only where it carries straight on (the corner turning no more than 5 degrees at P): where it turns
                // a corner there, the rounds meet as rounds always meet at a corner, as before.
                if (good && pts.size() >= 2) {
                    // The corner's way at P: square to both the floor and the wall there.
                    vec3 t0 = unit(la::cross(normalAt(F, pts[0]), normalAt(wallOf[0], pts[0])));
                    if (la::dot(t0, pts[1] - pts[0]) < 0)
                        t0 = -t0;
                    const vec3 tEnd = unit(last ? tools[i].frames.back().t : -tools[i].frames.front().t);
                    if (!(la::dot(t0, tEnd) > std::cos(5 * M_PI / 180)))
                        continue;
                }
                if (!good || pts.size() < 2 || la::length(pts.front() - P) > 1e-3 * R) {
                    std::fprintf(stderr, "chamfer: Lite: edge %d: the smaller round made before beyond its end couldn't be followed "
                                         "(where its floor and walls meet isn't found); this round stops there\n", e.id);
                    continue;
                }
                std::vector<std::vector<vec3>> rings;
                std::vector<Section> secs;
                std::vector<Frame> frames;
                double rOld = 0;
                bool inside = true;
                // Its way along: at its ends the rounds' own (it leaves this one, and joins the next, smoothly), so the
                // sections meet theirs square on; between, across the points either side.
                const vec3 tFrom = last ? tools[i].frames.back().t : -tools[i].frames.front().t;
                vec3 tTo(0, 0, 0);
                for (std::size_t j = 0; j < edges.size(); ++j) {
                    if (j == i || !ok[j] || tools[j].cut || !tools[j].swept || edges[j].closed)
                        continue;
                    if (la::length(topo.pos[edges[j].chain.front()] - pts.back()) < 1e-6 * size)
                        tTo = tools[j].frames.front().t;
                    else if (la::length(topo.pos[edges[j].chain.back()] - pts.back()) < 1e-6 * size)
                        tTo = -tools[j].frames.back().t;
                }
                for (std::size_t k = 0; k < pts.size() && good; ++k) {
                    const vec3 p = pts[k];
                    vec3 t = unit(pts[std::min(k + 1, pts.size() - 1)] - pts[k == 0 ? 0 : k - 1]);
                    if (k == 0 && la::dot(tFrom, t) > 0.5)
                        t = unit(tFrom);
                    if (k + 1 == pts.size() && la::dot(tTo, t) > 0.5)
                        t = unit(tTo);
                    const std::uint32_t g = wallOf[k];
                    Frame f;
                    f.p = p;
                    f.t = t;
                    f.n1 = normalAt(g, p);
                    f.n2 = normalAt(F, p);
                    f.u1 = unit(la::cross(t, f.n1));
                    if (la::dot(f.u1, f.n2) < 0)
                        f.u1 = -f.u1;
                    f.u2 = unit(la::cross(t, f.n2));
                    if (la::dot(f.u2, f.n1) < 0)
                        f.u2 = -f.u2;
                    f.ok = la::length(t) > 0;
                    Section x;
                    if (!f.ok || !sectionAt(f, e.spec, tools[i].steps, x)) {
                        good = false;
                        break;
                    }
                    // How big the earlier round is here: its line on the floor, how far out from the corner.
                    vec3 a = p;
                    double reach = 1e300;
                    for (const Line *l : onFloor) {
                        vec3 q;
                        const double dd = nearestOn(l->pts, p, q);
                        if (dd < reach) {
                            reach = dd;
                            a = q;
                        }
                    }
                    const double phi = std::acos(std::clamp(la::dot(f.u1, f.u2), -1.0, 1.0));
                    if (reach < 1e300 && reach * std::tan(phi / 2) > rOld) {
                        rOld = reach * std::tan(phi / 2);
                        inside = la::dot(f.n1, a - p) > 0;   // its line on the floor out in front of the wall
                    }
                    frames.push_back(f);
                    secs.push_back(x);
                    rings.push_back(outline(f, x, -1, tools[i].margin));
                }
                if (!good || rings.size() < 2) {
                    std::fprintf(stderr, "chamfer: Lite: edge %d: the smaller round made before beyond its end couldn't be followed "
                                         "(no round fits where its floor and walls meet); this round stops there\n", e.id);
                    continue;
                }
                if (!inside || !(rOld < R * (1 - 1e-6)))
                    continue;   // not an added round, or not smaller: this round stops at it, as before
                // Overlapping the round it carries on from by a hundredth of the radius (and the next new round, if one
                // starts at the far end), not meeting it face to face.
                const double lap = 0.01 * R;
                {
                    std::vector<vec3> r0 = rings.front();
                    for (vec3 &q : r0)
                        q -= frames.front().t * lap;
                    rings.insert(rings.begin(), r0);
                }
                const vec3 farEnd = frames.back().p;
                for (std::size_t j = 0; j < edges.size(); ++j)
                    if (j != i && ok[j] && !tools[j].cut && !edges[j].closed
                        && (la::length(topo.pos[edges[j].chain.front()] - farEnd) < 1e-6 * size
                            || la::length(topo.pos[edges[j].chain.back()] - farEnd) < 1e-6 * size)) {
                        std::vector<vec3> r1 = rings.back();
                        for (vec3 &q : r1)
                            q += frames.back().t * lap;
                        rings.push_back(r1);
                        break;
                    }
                Manifold piece = sweep(rings, false);
                if (piece.IsEmpty())
                    continue;
                // Marked by the walls' true surfaces: along a flat wall a cylinder, round a rounded post a torus about the
                // post's axis (2026-12-16: fitted through three of its centres, the corner's ends came out as false big
                // rings, strips of their own on the straight round).
                std::vector<Fit> fits;
                {
                    const vec3 nF = unit(floorMark.d);
                    std::set<std::uint32_t> walls(wallOf.begin(), wallOf.end());
                    for (const std::uint32_t g : walls) {
                        const Surface &w = markOf(g);
                        std::size_t k = 0;
                        while (k < wallOf.size() && wallOf[k] != g)
                            ++k;
                        if (k == wallOf.size() || floorMark.kind != Surface::Plane)
                            continue;
                        const vec3 p = pts[k];
                        vec3 nw = normalAt(g, p);
                        Fit fit;
                        fit.tol = 0.01 * R + 1e-9;
                        if (w.kind == Surface::Plane && std::abs(la::dot(unit(w.d), nF)) < 1e-9) {
                            nw = la::dot(nw, unit(w.d)) > 0 ? unit(w.d) : -unit(w.d);
                            fit.surface.kind = Surface::Cylinder;
                            fit.surface.c = p + nw * R + nF * R;
                            fit.surface.d = unit(la::cross(nw, nF));
                            fit.surface.r = R;
                        } else if (w.kind == Surface::Cylinder && std::abs(la::dot(unit(w.d), nF)) > 1 - 1e-9) {
                            const vec3 ax = unit(w.d);
                            const vec3 foot = w.c + ax * la::dot(p - w.c, ax);
                            const vec3 out = unit(p - foot);
                            fit.surface.kind = Surface::Torus;
                            fit.surface.c = foot + nF * R;
                            fit.surface.d = ax;
                            fit.surface.R = w.r + (la::dot(nw, out) > 0 ? R : -R);
                            fit.surface.r = R;
                        } else {
                            continue;
                        }
                        fits.push_back(fit);
                    }
                }
                piece = curves::tagFitted(piece, fits, true, "Fillet");
                out.push_back(piece);
                // The round it carries on from now stops square there (its run on, straight past the end, would stand
                // proud where the corner turns, round a post).
                {
                    const vec3 away = la::dot(frames.front().t, last ? tools[i].frames.back().t : -tools[i].frames.front().t) > 0
                                          ? frames.front().t : -frames.front().t;
                    tools[i].solid = tools[i].solid.TrimByPlane(-away, la::dot(-away, P));
                }
                used.insert(H.begin(), H.end());
                std::fprintf(stderr, "chamfer: Lite: edge %d: carried on over a smaller round made before (radius %.4f under %.4f), "
                                     "%zu face(s) of it, %zu points along\n", e.id, rOld, R, H.size(), pts.size());
                break;
            }
        }
    }
    return out;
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

// Each open edge's ends (front, back) where another of `list` carries straight on (leaving that corner the opposite
// way, within 5 degrees, as tangentChain): the two tools share one section there, so the end stops square across
// at its last point, not run on and trimmed by the faces beyond (2026-12-11, the owner's every-face Fillet: a round
// along a step's foot ran on into an OpenCascade corner patch, and trimmed by that curved patch's facet planes it
// stuck out of the body).
std::vector<std::array<bool, 2>> smoothEnds(const Topo &topo, const std::vector<Edge> &list) {
    std::vector<std::array<bool, 2>> out(list.size(), {false, false});
    const double smooth = std::cos(5 * M_PI / 180);
    const auto leaving = [&](const Edge &e, bool last) {
        const std::size_t n = e.chain.size();
        return last ? unit(topo.pos[e.chain[n - 2]] - topo.pos[e.chain[n - 1]]) : unit(topo.pos[e.chain[1]] - topo.pos[e.chain[0]]);
    };
    std::unordered_map<std::uint64_t, std::vector<std::pair<std::size_t, bool>>> at;
    for (std::size_t i = 0; i < list.size(); ++i)
        if (!list[i].closed && list[i].chain.size() >= 2) {
            at[list[i].chain.front()].push_back({i, false});
            at[list[i].chain.back()].push_back({i, true});
        }
    for (const auto &[v, ends] : at)
        for (const auto &[i, last] : ends)
            for (const auto &[j, lastJ] : ends)
                if (j != i && la::dot(leaving(list[i], last), leaving(list[j], lastJ)) < -smooth)
                    out[i][last ? 1 : 0] = true;
    return out;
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
    const std::vector<std::array<bool, 2>> smoothAgain = smoothEnds(after, again);
    std::vector<std::string> whys(again.size());
    std::vector<char> good(again.size(), 0);
    tbb::parallel_for(std::size_t(0), again.size(), [&](std::size_t i) {
        if (patch && grown[i])
            return;
        std::array<bool, 2> square = smoothAgain[i];
        if (patch && !again[i].closed)
            square = {square[0] || grownAt.count(again[i].chain.front()) > 0, square[1] || grownAt.count(again[i].chain.back()) > 0};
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

// Where an OpenCascade corner was swapped in (chamfer below), the box's sides leave hair-thin strips where the edges'
// own rounds and OpenCascade's meet (each drawn with facets of its own): triangles lying on a box side that are no
// face of the body as it was (unmarked, or a plane the body had none on). Each takes the surface of the triangle
// beside it, so the round, the plane or the corner patch runs on across the seam as one face (the strip is within
// the facets' sag of it). Every other mark kept; the body unchanged where nothing lies on a box side.
Manifold boxSeams(const Manifold &made, const std::vector<std::pair<vec3, double>> &boxes, const std::vector<Surface> &before) {
    // The marks in the body's own order (by shape), then laid on the one-shape copy's order by each triangle's corners
    // (the same points; a copy lists its triangles in an order of its own).
    const std::vector<Surface> byShape = curves::surfacesOf(made);
    const manifold::MeshGL64 was = made.GetMeshGL64();
    const Manifold own = made.AsOriginal();
    const manifold::MeshGL64 gl = own.GetMeshGL64();
    const std::size_t nt = gl.NumTri();
    const auto triKey = [](const manifold::MeshGL64 &g, std::size_t t) {
        std::array<std::array<double, 3>, 3> p;
        for (int j = 0; j < 3; ++j)
            for (int k = 0; k < 3; ++k)
                p[std::size_t(j)][std::size_t(k)] = g.vertProperties[g.triVerts[3 * t + std::size_t(j)] * g.numProp + std::size_t(k)];
        const int first = int(std::min_element(p.begin(), p.end()) - p.begin());
        std::string key;
        for (int j = 0; j < 3; ++j)
            key.append(reinterpret_cast<const char *>(p[std::size_t((first + j) % 3)].data()), 3 * sizeof(double));
        return key;
    };
    std::unordered_map<std::string, std::uint32_t> wasAt;
    wasAt.reserve(was.NumTri());
    for (std::size_t t = 0; t < was.NumTri(); ++t)
        wasAt.emplace(triKey(was, t), std::uint32_t(t));
    std::vector<Surface> marks(nt);
    std::size_t lost = 0;
    for (std::size_t t = 0; t < nt; ++t) {
        const auto it = wasAt.find(triKey(gl, t));
        if (it != wasAt.end() && it->second < byShape.size())
            marks[t] = byShape[it->second];
        else
            ++lost;
    }
    if (byShape.size() != was.NumTri() || lost) {
        std::fprintf(stderr, "lite: fillet: corner seams left as they are (%zu of %zu triangles not found again)\n", lost, nt);
        return made;
    }
    std::vector<Surface> planes;   // the body's own planes, as it was
    for (const Surface &m : before)
        if (m.kind == Surface::Plane && std::none_of(planes.begin(), planes.end(), [&](const Surface &q) { return q.same(m, 1e-7); }))
            planes.push_back(m);
    const auto pos = [&](std::uint64_t v) {
        return vec3(gl.vertProperties[v * gl.numProp], gl.vertProperties[v * gl.numProp + 1], gl.vertProperties[v * gl.numProp + 2]);
    };
    constexpr std::uint32_t kNone = 0x7fffffffu;
    curves::Table table;
    std::vector<std::uint32_t> rowOf(nt, kNone);
    std::vector<char> seam(nt, 0);
    std::unordered_map<std::string, std::uint32_t> rowByKey;
    std::size_t seams = 0;
    for (std::size_t t = 0; t < nt; ++t) {
        const Surface &m = marks[t];
        if (m.kind != Surface::Unknown) {
            // Rows by their exact bytes first (a face's triangles carry the same copy), the table's own match after.
            std::string k(1, char(m.kind));
            for (const double x : {m.c.x, m.c.y, m.c.z, m.d.x, m.d.y, m.d.z, m.r, m.R, m.half, m.e.x, m.e.y, m.e.z, m.lead, m.a.x, m.a.y, m.t.x, m.t.y})
                k.append(reinterpret_cast<const char *>(&x), sizeof x);
            for (const void *q : {static_cast<const void *>(m.curve.get()), static_cast<const void *>(m.blend.get()), static_cast<const void *>(m.spline.get())})
                k.append(reinterpret_cast<const char *>(&q), sizeof q);
            const auto [it, added] = rowByKey.emplace(std::move(k), 0u);
            if (added)
                it->second = table.add(m);
            rowOf[t] = it->second;
        }
        const bool foreign = m.kind == Surface::Unknown
                          || (m.kind == Surface::Plane && std::none_of(planes.begin(), planes.end(), [&](const Surface &q) { return q.same(m, 1e-7); }));
        if (!foreign)
            continue;
        const vec3 p[3] = {pos(gl.triVerts[3 * t]), pos(gl.triVerts[3 * t + 1]), pos(gl.triVerts[3 * t + 2])};
        for (const auto &[c, half] : boxes) {
            for (int axis = 0; axis < 3 && !seam[t]; ++axis)
                for (const double side : {c[axis] - half, c[axis] + half}) {
                    const double eps = 1e-6 * (1 + std::abs(side));
                    if (std::abs(p[0][axis] - side) < eps && std::abs(p[1][axis] - side) < eps && std::abs(p[2][axis] - side) < eps)
                        seam[t] = 1;
                }
            if (seam[t])
                break;
        }
        seams += seam[t];
    }
    if (!seams)
        return made;
    // Neighbours across each shared line (the mesh is closed: two triangles a line).
    std::unordered_map<std::uint64_t, std::vector<std::uint32_t>> byLine;
    const auto key = [](std::uint64_t a, std::uint64_t b) { return a < b ? (a << 32) | b : (b << 32) | a; };
    for (std::size_t t = 0; t < nt; ++t)
        for (int j = 0; j < 3; ++j)
            byLine[key(gl.triVerts[3 * t + std::size_t(j)], gl.triVerts[3 * t + std::size_t((j + 1) % 3)])].push_back(std::uint32_t(t));
    std::size_t taken = 0;
    for (bool again = true; again;) {
        again = false;
        for (std::size_t t = 0; t < nt; ++t) {
            if (!seam[t])
                continue;
            for (int j = 0; j < 3 && seam[t]; ++j)
                for (const std::uint32_t o : byLine[key(gl.triVerts[3 * t + std::size_t(j)], gl.triVerts[3 * t + std::size_t((j + 1) % 3)])])
                    if (o != t && !seam[o] && rowOf[o] != kNone) {
                        rowOf[t] = rowOf[o], seam[t] = 0, again = true, ++taken;
                        break;
                    }
        }
    }
    std::fprintf(stderr, "lite: fillet: %zu triangle(s) on the corner boxes' sides, %zu joined to the face beside\n", seams, taken);
    return curves::tagged(own, std::move(table), rowOf, "Fillet corner seams");
}

// An edge whose two faces meet smoothly: along it their true surfaces share the tangent plane (within 0.5 degree) and
// the faces lie the same way out. Nothing to round or bevel there: OpenCascade leaves such an edge as it is, and the
// facets beside it (a few degrees apart where a curved face is drawn in steps) would aim a tool's section anywhere
// (2026-12-11, the owner's every-face Fillet on a stepped box: rounds jutting out sideways at the seams of the
// corner patches the first Fillet made). Faces without a true surface (Unknown) are judged by their edges as before.
// A patch's foot this unevenly spread (shorter slope a tenth of the longer) is at a pinched point (Patch::spread).
constexpr double kPinched = 0.1;

bool smoothEdge(const Topo &topo, const std::vector<Surface> &marks, const Edge &e) {
    const std::size_t n = e.chain.size(), segs = e.closed ? n : n - 1;
    if (segs == 0)
        return false;
    const double same = std::cos(0.5 * M_PI / 180), onTol = 1e-5 * std::max(1.0, topo.size);
    std::size_t read = 0;
    for (std::size_t s = 0; s < segs; ++s) {
        if (e.t1[s] >= marks.size() || e.t2[s] >= marks.size())
            return false;
        const Surface &a = marks[e.t1[s]], &b = marks[e.t2[s]];
        if (a.kind == Surface::Unknown || b.kind == Surface::Unknown)
            return false;
        const vec3 p = (topo.pos[e.chain[s]] + topo.pos[e.chain[(s + 1) % n]]) * 0.5;
        vec3 na, nb;
        // A spline patch's foot is found by search; beside a pinched corner it may settle off the patch: that point
        // says nothing (as trueFrame's reach), the others decide.
        const auto reach = [&](const Surface &m) { return m.kind == Surface::Spline && m.spline ? std::max(onTol, 1e-3 * m.spline->size) : onTol; };
        if (a.off(p, &na) > reach(a) || b.off(p, &nb) > reach(b) || !(la::length(na) > 1e-12) || !(la::length(nb) > 1e-12))
            continue;
        // A spline patch is OpenCascade's fit to its rolling-ball surface, true to its edge within the fit's
        // tolerance: 2 degrees off the face it leaves where it spreads evenly, more toward a pinched point (one side
        // shrunk to a point, as corner patches have), where the fit's normal is held by ever less of the patch: 2
        // degrees over the spread (Patch::spread), at most 10. Pinched harder than kPinched, the normal there is
        // noise and the point is passed over.
        double spread = 1;
        if (a.kind == Surface::Spline && a.spline)
            spread = std::min(spread, a.spline->spread({p.x, p.y, p.z}));
        if (b.kind == Surface::Spline && b.spline)
            spread = std::min(spread, b.spline->spread({p.x, p.y, p.z}));
        if (spread < kPinched)
            continue;
        const bool fit = a.kind == Surface::Spline || b.kind == Surface::Spline;
        const double allowed = fit ? std::cos(std::min(10.0, 2.0 / spread) * M_PI / 180) : same;
        if (std::abs(la::dot(unit(na), unit(nb))) < allowed)
            return false;
        // The same way out: a spline patch knows its own outside; otherwise the facets say (a knife edge is not smooth).
        const vec3 oa = a.kind == Surface::Spline ? unit(na) : topo.normal[e.t1[s]], ob = b.kind == Surface::Spline ? unit(nb) : topo.normal[e.t2[s]];
        if (a.kind == Surface::Spline || b.kind == Surface::Spline) {
            const vec3 ta = a.kind == Surface::Spline ? oa : (la::dot(unit(na), oa) < 0 ? -unit(na) : unit(na));
            const vec3 tb = b.kind == Surface::Spline ? ob : (la::dot(unit(nb), ob) < 0 ? -unit(nb) : unit(nb));
            if (la::dot(ta, tb) <= 0)
                return false;
        } else if (la::dot(oa, ob) <= 0) {
            return false;
        }
        ++read;
    }
    return read * 2 >= segs;   // most of the edge read, all of it smooth
}

Manifold chamfer(const Manifold &body, const Topo &topo, const std::vector<ChamferEdge> &all, ChamferCorner corner,
                 ChamferReport &report, std::string &why) {
    const auto began = std::chrono::steady_clock::now();
    report = {};
    std::vector<Edge> edges;
    std::vector<ChamferEdge> points;
    const bool round = !all.empty() && rounds(all.front().kind);
    // The body's true surfaces, a row per triangle (smooth edges below, the seams of OpenCascade's corners).
    const std::vector<Surface> bodyMarks = marksOf(body, topo);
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
        if (smoothEdge(topo, bodyMarks, e)) {
            std::fprintf(stderr, "chamfer: Lite: edge %d: its two faces meet smoothly (one surface runs on into the other), nothing to %s there; "
                                 "left as it is, as OpenCascade does\n", c.edge, round ? "fillet" : "chamfer");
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
    const std::vector<std::array<bool, 2>> smoothAt = smoothEnds(topo, edges);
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
            ok[i] = edgeTool(topo, edges[i], tools[i], whys[i], smoothAt[i], &bodyMarks);
            if (ok[i])
                tools[i].solid.NumTri();   // made here, beside the others, not later one after another
        });
        if (stopAsked())
            return;
        if (round)
            swallowRounds(topo, bodyMarks, edges, tools, ok, smoothAt);
        std::vector<Manifold> carried = round ? carryOver(topo, bodyMarks, edges, tools, ok) : std::vector<Manifold>{};
        for (std::size_t i = 0; i < edges.size(); ++i) {
            const Edge &e = edges[i];
            if (ok[i] && tools[i].solid.IsEmpty()) {
                done.push_back(e.id);   // swallowed whole: the chain's corner stands in for it
                byId[e.id] = &e;
                cutById[e.id] = tools[i].cut;
                continue;
            }
            if (!ok[i] && whys[i] == kRunsOn) {
                std::fprintf(stderr, "chamfer: Lite: edge %d: its two faces meet smoothly (one surface runs on into the other), nothing to %s "
                                     "there; left as it is, as OpenCascade does\n", e.id, round ? "fillet" : "chamfer");
                continue;
            }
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
        // Inside corners (2026-12-16, owner's speaker mount: the top's rounds stopped flat at each inside corner and
        // left the corner standing at full height between them): where two cut tools end at a point, not running on
        // into each other, and the corner is an inside one on a face they share (past one's end lies that face's
        // own material, beside the other), each runs on past the corner and what both run-ons take is cut too.
        // Each is then carried on until it meets the other (the higher of the two surfaces kept), the crease where
        // they meet running out from the corner: OpenCascade's (Fusion's) corner where two rounds meet at an inside
        // edge left sharp.
        {
            std::map<std::uint64_t, std::vector<std::pair<std::size_t, bool>>> endsAt;
            for (std::size_t i = 0; i < edges.size(); ++i)
                if (ok[i] && tools[i].cut && tools[i].swept && !edges[i].closed && tools[i].frames.size() == edges[i].chain.size())
                    for (const bool last : {false, true})
                        if (!tools[i].on[last ? 1 : 0].IsEmpty())
                            endsAt[last ? edges[i].chain.back() : edges[i].chain.front()].push_back({i, last});
            int made = 0, lapped = 0;
            for (const auto &[v, ends] : endsAt) {
                if (ends.size() != 2)
                    continue;
                {
                    const auto [i, li] = ends[0];
                    const auto [j, lj] = ends[1];
                    const Frame &fa = li ? tools[i].frames.back() : tools[i].frames.front();
                    const Frame &fb = lj ? tools[j].frames.back() : tools[j].frames.front();
                    if (la::dot(li ? fa.t : -fa.t, lj ? fb.t : -fb.t) < -std::cos(5 * M_PI / 180) && !tools[i].lap[li ? 1 : 0].IsEmpty()) {
                        cuts.push_back(tools[i].lap[li ? 1 : 0]);
                        ++lapped;
                        continue;
                    }
                }
                const auto [i, li] = ends[0];
                const auto [j, lj] = ends[1];
                const Edge &a = edges[i], &b = edges[j];
                std::uint32_t shared = 0;
                bool share = false;
                for (const std::uint32_t f : {a.f1, a.f2})
                    if (f == b.f1 || f == b.f2)
                        shared = f, share = true;
                if (!share)
                    continue;
                const Frame &fa = li ? tools[i].frames.back() : tools[i].frames.front();
                const Frame &fb = lj ? tools[j].frames.back() : tools[j].frames.front();
                const vec3 outA = li ? fa.t : -fa.t, outB = lj ? fb.t : -fb.t;
                if (la::dot(outA, outB) < -std::cos(5 * M_PI / 180))
                    continue;   // running on into each other: a chain (swallowRounds)
                const vec3 inA = a.f1 == shared ? fa.u1 : fa.u2, inB = b.f1 == shared ? fb.u1 : fb.u2;
                if (!(la::dot(outA, inB) > 1e-6 && la::dot(outB, inA) > 1e-6))
                    continue;   // an outside corner: past each end lies air (cornerTool)
                Manifold both = tools[i].on[li ? 1 : 0] ^ tools[j].on[lj ? 1 : 0];
                if (both.IsEmpty())
                    continue;
                cuts.push_back(std::move(both));
                ++made;
            }
            if (made)
                std::fprintf(stderr, "chamfer: Lite: %d inside corner(s): the two rounds there run on until they meet\n", made);
            if (lapped)
                std::fprintf(stderr, "chamfer: Lite: %d place(s) where rounds carry on into each other: lapped\n", lapped);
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
        // Fillet corners OpenCascade makes (2026-12-11, owner chose it for parity): rounds of different sizes meeting
        // at a corner, or an added (inside) round meeting a cut (outside) one, get OpenCascade's own corner patch, as
        // the Heavy engine's Fillet makes it (filletCornerTriangles: a piece round the corner, rounded there, swapped
        // in below). Rounds of one size, all outside, keep the ball corner above.
        std::vector<char> byOcc(corners.size(), 0);
        if (round)
            for (std::size_t k = 0; k < corners.size(); ++k) {
                int rounded = 0, cutN = 0;
                double rLo = 1e300, rHi = 0;
                for (const int id : corners[k].second)
                    if (const auto it = byId.find(id); it != byId.end()) {
                        ++rounded;
                        cutN += cutById[id] ? 1 : 0;
                        rLo = std::min(rLo, it->second->spec.d1), rHi = std::max(rHi, it->second->spec.d1);
                    }
                if (rounded >= 2 && (rHi - rLo > 1e-9 * std::max(1.0, rHi) || (cutN > 0 && cutN < rounded)))
                    byOcc[k] = 1;
            }
        // What rules a corner out for OpenCascade, known from the edges alone (said where it's refused below): a round
        // there along a curved edge, or another round within reach of the box it is kept to (it would be left sharp
        // in OpenCascade's piece). Such a corner takes Lite's own corner tool, as before.
        std::vector<std::string> occWhy(corners.size());
        const auto occRadius = [&](std::size_t k) {
            double rMax = 0;
            for (const int id : corners[k].second)
                if (const auto it = byId.find(id); it != byId.end())
                    rMax = std::max(rMax, it->second->spec.d1);
            return rMax;
        };
        for (std::size_t k = 0; k < corners.size(); ++k) {
            if (!byOcc[k])
                continue;
            const std::uint64_t v = corners[k].first;
            const vec3 c = topo.pos[v];
            const double rMax = occRadius(k), keepHalf = 2.5 * rMax;
            std::set<int> here;
            for (const int id : corners[k].second) {
                const auto it = byId.find(id);
                if (it == byId.end())
                    continue;
                here.insert(id);
                const Edge &e = *it->second;
                const std::size_t n = e.chain.size();
                const bool front = e.chain.front() == v;
                const vec3 a = topo.pos[front ? e.chain[0] : e.chain[n - 1]], b = topo.pos[front ? e.chain[1] : e.chain[n - 2]];
                for (const std::uint64_t q : e.chain)
                    if (la::length(la::cross(topo.pos[q] - a, la::normalize(b - a))) > 1e-6 * std::max(1.0, topo.size))
                        occWhy[k] = "a round there runs along a curved edge";
            }
            for (const auto &[id, ep] : byId) {
                if (!occWhy[k].empty() || here.count(id))
                    continue;
                const Edge &e = *ep;
                for (std::size_t i = 0; i + 1 < e.chain.size() || (e.closed && i < e.chain.size()); ++i) {
                    const vec3 a = topo.pos[e.chain[i]], b = topo.pos[e.chain[(i + 1) % e.chain.size()]];
                    const vec3 ab = b - a;
                    const double t = la::dot(ab, ab) > 0 ? std::clamp(la::dot(c - a, ab) / la::dot(ab, ab), 0.0, 1.0) : 0;
                    const vec3 d = la::abs(a + ab * t - c);
                    if (std::max({d.x, d.y, d.z}) < keepHalf + e.spec.d1 + rMax) {
                        occWhy[k] = "another round passes too near it";
                        break;
                    }
                }
            }
            if (!occWhy[k].empty())
                byOcc[k] = 0;
        }
        std::vector<Manifold> cornerCuts(corners.size());
        tbb::parallel_for(std::size_t(0), corners.size(), [&](std::size_t which) {
            if (stopAsked() || byOcc[which])
                return;   // OpenCascade's (below)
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
        for (Manifold &m : carried)
            fills.push_back(std::move(m));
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
        std::vector<std::pair<vec3, double>> occBoxes;   // each OpenCascade corner's box (centre, half its side)
        std::vector<std::string> occRefused;   // why each corner OpenCascade couldn't shape was refused
        for (std::size_t k = 0; k < corners.size(); ++k)
            if (!occWhy[k].empty()) {
                const vec3 c = topo.pos[corners[k].first];
                std::fprintf(stderr, "lite: fillet: the corner at (%.4f %.4f %.4f) is shaped by Lite instead: %s\n", c.x, c.y, c.z, occWhy[k].c_str());
                occRefused.push_back(occWhy[k]);
            }
        // OpenCascade's corners: the piece of the body as it was round each (every face there flat, no other round
        // near), rounded by OpenCascade, put in place of what the edges' tools left within the box it is kept to.
        for (std::size_t k = 0; k < corners.size(); ++k) {
            if (!byOcc[k] || stopAsked())
                continue;
            const auto t0 = std::chrono::steady_clock::now();
            const std::uint64_t v = corners[k].first;
            const vec3 c = topo.pos[v];
            std::vector<CornerRound> rounds;
            const double rMax = occRadius(k);
            std::string whyNot;
            for (const int id : corners[k].second) {
                const auto it = byId.find(id);
                if (it == byId.end())
                    continue;
                const Edge &e = *it->second;
                const std::size_t n = e.chain.size();
                const bool front = e.chain.front() == v;
                const vec3 a = topo.pos[front ? e.chain[0] : e.chain[n - 1]], b = topo.pos[front ? e.chain[1] : e.chain[n - 2]];
                rounds.push_back({{a.x, a.y, a.z}, {b.x, b.y, b.z}, e.spec.d1});
            }
            const double half = 4 * rMax, keepHalf = 2.5 * rMax;
            Manifold piece;
            if (whyNot.empty()) {
                const Manifold local = body ^ around(c, half);
                const manifold::MeshGL64 g = local.GetMeshGL64();
                const std::vector<Surface> marks = curves::surfacesOf(local);
                std::vector<double> pts(g.vertProperties.size() / g.numProp * 3);
                for (std::size_t i = 0; i < pts.size() / 3; ++i)
                    for (int j = 0; j < 3; ++j)
                        pts[3 * i + j] = g.vertProperties[i * g.numProp + j];
                std::vector<std::uint64_t> tris(g.triVerts.begin(), g.triVerts.end());
                for (std::size_t t = 0; t < g.NumTri() && whyNot.empty(); ++t) {
                    bool boxSide = false;   // the box's own sides
                    for (int axis = 0; axis < 3; ++axis) {
                        bool all = true;
                        for (int j = 0; j < 3; ++j)
                            all = all && std::abs(std::abs(pts[3 * tris[3 * t + j] + axis] - c[axis]) - half) < 1e-7 * std::max(1.0, half);
                        boxSide = boxSide || all;
                    }
                    if (!boxSide && t < marks.size() && marks[t].kind != Surface::Plane)
                        whyNot = std::string("a face near it isn't flat (") + marks[t].name() + ")";
                }
                if (whyNot.empty()) {
                    const std::array<double, 6> keep = {c.x - keepHalf, c.y - keepHalf, c.z - keepHalf, c.x + keepHalf, c.y + keepHalf, c.z + keepHalf};
                    FacedTriangles out;
                    std::string log;
                    const double sag = std::clamp(topo.size / 50000, 0.01, 0.5);   // as roundStep's
                    if (filletCornerTriangles(pts, tris, rounds, keep, sag, out, whyNot, log)) {
                        std::fprintf(stderr, "lite: %s", log.c_str());
                        piece = facedBody(std::move(out), whyNot);
                    }
                }
            }
            if (piece.IsEmpty()) {
                const std::string w = whyNot.empty() ? "OpenCascade's corner came back empty" : whyNot;
                std::fprintf(stderr, "lite: fillet: the corner at (%.4f %.4f %.4f) is shaped by Lite instead: %s\n", c.x, c.y, c.z, w.c_str());
                occRefused.push_back(w);
                const Manifold own = cornerTool(corners[k].first, corners[k].second);
                if (!own.IsEmpty())
                    made = made - own;
                continue;
            }
            made = (made - around(c, keepHalf)) + piece;
            occBoxes.emplace_back(c, keepHalf);
            std::fprintf(stderr, "lite: fillet: the corner at (%.4f %.4f %.4f) made by OpenCascade in %.1f ms\n", c.x, c.y, c.z,
                         std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        }
        if (!occBoxes.empty())
            made = boxSeams(made, occBoxes, bodyMarks);
        // Said once, however many (the tool's note is one line): how many, and the first reason.
        if (!occRefused.empty())
            report.note += (report.note.empty() ? "" : " ") + std::to_string(occRefused.size()) +
                           (occRefused.size() == 1 ? " corner where rounds meet is" : " corners where rounds meet are") +
                           " shaped by TrueCurve (Lite), not as the Heavy engine shapes them (" + occRefused.front() + ").";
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
