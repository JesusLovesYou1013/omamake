#include "engine/lite/liteimport.h"
#include "engine/lite/litecurves.h"

#include "engine/lite/litetopo.h"
#include "engine/heavy/meshsolid.h"

#include <algorithm>
#include <set>
#include <map>
#include <functional>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string.h>
#include <fstream>
#include <iterator>
#include <numeric>
#include <unordered_map>
#include <vector>

namespace omamake::lite {

namespace {

using Point = std::array<double, 3>;
using Tri = std::array<std::uint32_t, 3>;

struct Soup {
    std::vector<Point> points;
    std::vector<Tri> tris;
    std::vector<std::uint32_t> face;   // each triangle's face, when known (a STEP file's); kept through the cleaning
};

// Triangles kept (`gone` marks the rest), their faces with them; `added` (with `addedFace`) after.
void keepTris(Soup &m, const std::vector<char> &gone, std::vector<Tri> added = {}, std::vector<std::uint32_t> addedFace = {}) {
    std::vector<Tri> kept;
    std::vector<std::uint32_t> faces;
    kept.reserve(m.tris.size() + added.size());
    for (std::size_t t = 0; t < m.tris.size(); ++t)
        if (!gone[t]) {
            kept.push_back(m.tris[t]);
            if (!m.face.empty())
                faces.push_back(m.face[t]);
        }
    kept.insert(kept.end(), added.begin(), added.end());
    if (!m.face.empty())
        faces.insert(faces.end(), addedFace.begin(), addedFace.end());
    m.tris = std::move(kept);
    m.face = std::move(faces);
}

// Triangles with two corners on one point (a cone's tip, a pole) enclose nothing: they go.
std::size_t dropCollapsed(Soup &m) {
    std::vector<char> gone(m.tris.size(), 0);
    std::size_t n = 0;
    for (std::size_t t = 0; t < m.tris.size(); ++t) {
        const Tri &c = m.tris[t];
        if (c[0] == c[1] || c[1] == c[2] || c[0] == c[2])
            gone[t] = 1, ++n;
    }
    if (n)
        keepTris(m, gone);
    return n;
}

std::uint64_t sideKey(std::uint32_t a, std::uint32_t b) {
    return a < b ? (std::uint64_t(a) << 32) | b : (std::uint64_t(b) << 32) | a;
}

// Every side of every triangle, sorted by side: (side, triangle).
std::vector<std::pair<std::uint64_t, std::uint32_t>> sidesOf(const std::vector<Tri> &tris) {
    std::vector<std::pair<std::uint64_t, std::uint32_t>> out;
    out.reserve(tris.size() * 3);
    for (std::size_t t = 0; t < tris.size(); ++t)
        for (int k = 0; k < 3; ++k)
            out.push_back({sideKey(tris[t][std::size_t(k)], tris[t][std::size_t((k + 1) % 3)]), std::uint32_t(t)});
    std::sort(out.begin(), out.end());
    return out;
}

// The triangles on one side (from sidesOf).
std::pair<std::size_t, std::size_t> onSide(const std::vector<std::pair<std::uint64_t, std::uint32_t>> &sides, std::uint64_t key) {
    const auto lo = std::lower_bound(sides.begin(), sides.end(), std::make_pair(key, std::uint32_t(0)));
    auto hi = lo;
    while (hi != sides.end() && hi->first == key)
        ++hi;
    return {std::size_t(lo - sides.begin()), std::size_t(hi - sides.begin())};
}

Point minus(const Point &a, const Point &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
Point cross(const Point &a, const Point &b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double dot(const Point &a, const Point &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
double length(const Point &a) { return std::sqrt(dot(a, a)); }

double reach(const Soup &m) {
    if (m.points.empty())
        return 0;
    Point lo{INFINITY, INFINITY, INFINITY}, hi{-INFINITY, -INFINITY, -INFINITY};
    for (const auto &p : m.points)
        for (int c = 0; c < 3; ++c)
            lo[std::size_t(c)] = std::min(lo[std::size_t(c)], p[std::size_t(c)]), hi[std::size_t(c)] = std::max(hi[std::size_t(c)], p[std::size_t(c)]);
    return length(minus(hi, lo));
}

// --- Reading ---------------------------------------------------------------------------------------------------

bool readStl(const std::string &path, Soup &m, std::string &why) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        why = "Couldn't read that file.";
        return false;
    }
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    std::uint32_t count = 0;
    if (bytes.size() >= 84)
        std::memcpy(&count, bytes.data() + 80, 4);
    const auto vertexAt = [&](const double *p) {
        m.points.push_back({p[0], p[1], p[2]});
        return std::uint32_t(m.points.size() - 1);
    };
    if (bytes.size() >= 84 && bytes.size() == 84 + std::size_t(count) * 50) {
        // Binary: a normal and three corners (floats) and two spare bytes a triangle.
        m.points.reserve(std::size_t(count) * 3);
        m.tris.reserve(count);
        for (std::uint32_t t = 0; t < count; ++t) {
            float f[12];
            std::memcpy(f, bytes.data() + 84 + std::size_t(t) * 50, sizeof f);
            Tri tri{};
            for (int c = 0; c < 3; ++c) {
                const double p[3] = {f[3 + c * 3], f[4 + c * 3], f[5 + c * 3]};
                tri[std::size_t(c)] = vertexAt(p);
            }
            m.tris.push_back(tri);
        }
        return true;
    }
    // Text: "vertex x y z", three a triangle.
    std::size_t at = 0;
    while (at < bytes.size() && std::isspace(static_cast<unsigned char>(bytes[at])))
        ++at;
    if (bytes.compare(at, 5, "solid") != 0) {
        why = "That isn't a mesh file OmaMake can read.";
        return false;
    }
    const char *p = bytes.c_str(), *end = p + bytes.size();
    std::vector<std::uint32_t> corners;
    while ((p = static_cast<const char *>(::memmem(p, std::size_t(end - p), "vertex", 6))) != nullptr) {
        p += 6;
        double v[3];
        for (double &x : v) {
            char *after = nullptr;
            x = std::strtod(p, &after);
            if (after == p) {
                why = "That isn't a mesh file OmaMake can read.";
                return false;
            }
            p = after;
        }
        corners.push_back(vertexAt(v));
        if (corners.size() == 3) {
            m.tris.push_back({corners[0], corners[1], corners[2]});
            corners.clear();
        }
    }
    return true;
}

bool readObj(const std::string &path, Soup &m, std::string &why) {
    std::ifstream in(path);
    if (!in) {
        why = "Couldn't read that file.";
        return false;
    }
    std::string line;
    std::vector<long> corners;
    std::vector<std::array<long, 3>> faces;   // OBJ numbers, checked once all points are read
    while (std::getline(in, line)) {
        const char *p = line.c_str();
        while (*p == ' ' || *p == '\t')
            ++p;
        if (p[0] == 'v' && (p[1] == ' ' || p[1] == '\t')) {
            char *after = const_cast<char *>(p + 1);
            Point v{};
            for (double &x : v)
                x = std::strtod(after, &after);
            m.points.push_back(v);
        } else if (p[0] == 'f' && (p[1] == ' ' || p[1] == '\t')) {
            corners.clear();
            const char *q = p + 1;
            while (*q) {
                while (*q == ' ' || *q == '\t' || *q == '\r')
                    ++q;
                if (!*q)
                    break;
                const long i = std::strtol(q, nullptr, 10);    // "7/2/3": the point is the first number
                corners.push_back(i < 0 ? long(m.points.size()) + i : i - 1);
                while (*q && *q != ' ' && *q != '\t')
                    ++q;
            }
            for (std::size_t k = 1; k + 1 < corners.size(); ++k)
                faces.push_back({corners[0], corners[k], corners[k + 1]});
        }
    }
    for (const auto &f : faces) {
        for (const long i : f)
            if (i < 0 || i >= long(m.points.size())) {
                why = "That OBJ file names a point it doesn't hold.";
                return false;
            }
        m.tris.push_back({std::uint32_t(f[0]), std::uint32_t(f[1]), std::uint32_t(f[2])});
    }
    return true;
}

// --- Cleaning (as meshsolid.cpp) ---------------------------------------------------------------------------------

// Points closer than `cell` made one; a triangle left with two corners the same goes.
void weld(Soup &m, double cell) {
    struct KeyHash {
        std::size_t operator()(const std::array<std::int64_t, 3> &k) const {
            return std::size_t(k[0] * 73856093) ^ std::size_t(k[1] * 19349663) ^ std::size_t(k[2] * 83492791);
        }
    };
    std::unordered_map<std::array<std::int64_t, 3>, std::uint32_t, KeyHash> seen;
    seen.reserve(m.points.size() / 2);
    std::vector<std::uint32_t> to(m.points.size());
    std::vector<Point> points;
    for (std::size_t i = 0; i < m.points.size(); ++i) {
        const auto &p = m.points[i];
        const std::array<std::int64_t, 3> key{std::llround(p[0] / cell), std::llround(p[1] / cell), std::llround(p[2] / cell)};
        const auto [it, added] = seen.emplace(key, std::uint32_t(points.size()));
        if (added)
            points.push_back(p);
        to[i] = it->second;
    }
    for (auto &t : m.tris)
        t = {to[t[0]], to[t[1]], to[t[2]]};
    m.points = std::move(points);
    dropCollapsed(m);
}

// A triangle written twice over the same corners: turned opposite ways both go (they enclose nothing), the same way
// one copy goes.
void dropDoubles(Soup &m) {
    std::vector<std::pair<Tri, std::uint32_t>> byCorners(m.tris.size());
    for (std::size_t t = 0; t < m.tris.size(); ++t) {
        Tri k = m.tris[t];
        std::sort(k.begin(), k.end());
        byCorners[t] = {k, std::uint32_t(t)};
    }
    std::sort(byCorners.begin(), byCorners.end());
    const auto turn = [&](std::uint32_t t) {
        Tri c = m.tris[t];
        std::rotate(c.begin(), std::min_element(c.begin(), c.end()), c.end());
        return c[1] < c[2];
    };
    std::vector<char> gone(m.tris.size(), 0);
    bool any = false;
    std::size_t told = 0;
    for (std::size_t i = 0; i < byCorners.size();) {
        std::size_t j = i;
        while (j < byCorners.size() && byCorners[j].first == byCorners[i].first)
            ++j;
        if (j - i > 1) {
            std::vector<std::uint32_t> up, down;
            for (std::size_t k = i; k < j; ++k)
                (turn(byCorners[k].second) ? up : down).push_back(byCorners[k].second);
            // Where, and on which faces (2026-12-04, owner: logs detailed enough to troubleshoot from).
            if (told++ < 8) {
                const Point &p = m.points[byCorners[i].first[0]];
                std::string faces;
                for (std::size_t k = i; k < j; ++k)
                    faces += (faces.empty() ? "" : ", ") + std::to_string(m.face.empty() ? 0u : m.face[byCorners[k].second])
                           + (turn(byCorners[k].second) ? " (one way)" : " (the other)");
                std::fprintf(stderr, "liteimport:   doubled triangle x%zu near (%.4f, %.4f, %.4f), faces %s\n", j - i, p[0], p[1], p[2], faces.c_str());
            }
            const std::size_t pairs = std::min(up.size(), down.size());
            for (std::size_t k = 0; k < pairs; ++k)
                gone[up[k]] = gone[down[k]] = 1;
            for (const auto *rest : {&up, &down})
                for (std::size_t k = pairs + 1; k < rest->size(); ++k)
                    gone[(*rest)[k]] = 1;
            any = true;
        }
        i = j;
    }
    if (!any)
        return;
    keepTris(m, gone);
}

// Slivers (corners in a line): the middle corner put into the triangle across the long side, which is split in two
// there; the sliver goes. Still closed after.
void dropSlivers(Soup &m, double size) {
    const double thin = std::max(1e-7, size * 1e-9);
    for (int pass = 0; pass < 8; ++pass) {
        const auto sides = sidesOf(m.tris);
        std::vector<char> gone(m.tris.size(), 0), touched(m.tris.size(), 0);
        std::vector<Tri> added;
        std::vector<std::uint32_t> addedFace;
        int fixed = 0;
        for (std::size_t t = 0; t < m.tris.size(); ++t) {
            if (touched[t])
                continue;
            const Tri tri = m.tris[t];
            int k = 0;
            double longest = -1;
            for (int i = 0; i < 3; ++i) {
                const double l = length(minus(m.points[tri[std::size_t((i + 1) % 3)]], m.points[tri[std::size_t(i)]]));
                if (l > longest)
                    longest = l, k = i;
            }
            const std::uint32_t a = tri[std::size_t(k)], b = tri[std::size_t((k + 1) % 3)], c = tri[std::size_t((k + 2) % 3)];
            const Point ab = minus(m.points[b], m.points[a]), u = minus(m.points[c], m.points[a]), w = minus(m.points[b], m.points[c]);
            const bool straight = length(cross(u, w)) <= 1e-6 * length(u) * length(w);
            if (longest <= 0 || (length(cross(ab, u)) / longest > thin && !straight))
                continue;
            const auto [lo, hi] = onSide(sides, sideKey(a, b));
            if (hi - lo != 2)
                continue;
            const std::uint32_t o = sides[lo].second == t ? sides[lo + 1].second : sides[lo].second;
            if (touched[o])
                continue;
            Tri other = m.tris[o];
            for (int r = 0; r < 3 && !((other[0] == a && other[1] == b) || (other[0] == b && other[1] == a)); ++r)
                std::rotate(other.begin(), other.begin() + 1, other.end());
            if (!((other[0] == a && other[1] == b) || (other[0] == b && other[1] == a)))
                continue;
            gone[t] = gone[o] = touched[t] = touched[o] = 1;
            added.push_back({other[0], c, other[2]});
            added.push_back({c, other[1], other[2]});
            if (!m.face.empty())
                addedFace.insert(addedFace.end(), {m.face[o], m.face[o]});   // the split triangle's face
            ++fixed;
        }
        if (!fixed)
            return;
        keepTris(m, gone, std::move(added), std::move(addedFace));
    }
}

// Each triangle turned to agree with its neighbours, then each joined piece outward if its volume came out negative.
void orient(Soup &m) {
    const auto sides = sidesOf(m.tris);
    const auto runs = [](const Tri &t, std::uint32_t a, std::uint32_t b) {
        return (t[0] == a && t[1] == b) || (t[1] == a && t[2] == b) || (t[2] == a && t[0] == b);
    };
    std::vector<char> seen(m.tris.size(), 0);
    std::vector<std::uint32_t> stack, part;
    for (std::size_t first = 0; first < m.tris.size(); ++first) {
        if (seen[first])
            continue;
        seen[first] = 1;
        stack = {std::uint32_t(first)};
        part.clear();
        while (!stack.empty()) {
            const std::uint32_t t = stack.back();
            stack.pop_back();
            part.push_back(t);
            for (int k = 0; k < 3; ++k) {
                const std::uint32_t a = m.tris[t][std::size_t(k)], b = m.tris[t][std::size_t((k + 1) % 3)];
                const auto [lo, hi] = onSide(sides, sideKey(a, b));
                if (hi - lo != 2)
                    continue;
                const std::uint32_t other = sides[lo].second == t ? sides[lo + 1].second : sides[lo].second;
                if (seen[other])
                    continue;
                seen[other] = 1;
                if (runs(m.tris[other], a, b))
                    std::swap(m.tris[other][1], m.tris[other][2]);
                stack.push_back(other);
            }
        }
        double volume = 0;
        for (const std::uint32_t t : part)
            volume += dot(m.points[m.tris[t][0]], cross(m.points[m.tris[t][1]], m.points[m.tris[t][2]]));
        if (volume < 0)
            for (const std::uint32_t t : part)
                std::swap(m.tris[t][1], m.tris[t][2]);
    }
}

// Floating debris: a piece sharing no side with the rest and under kDetachedSpeck across goes (never the biggest).
std::size_t dropDetachedSpecks(Soup &m) {
    const std::size_t n = m.tris.size();
    std::vector<std::uint32_t> parent(n);
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](std::uint32_t a) {
        while (parent[a] != a)
            a = parent[a] = parent[parent[a]];
        return a;
    };
    const auto sides = sidesOf(m.tris);
    for (std::size_t i = 1; i < sides.size(); ++i)
        if (sides[i].first == sides[i - 1].first)
            parent[root(sides[i].second)] = root(sides[i - 1].second);
    std::unordered_map<std::uint32_t, std::array<double, 6>> box;
    for (std::size_t t = 0; t < n; ++t) {
        auto &b = box.try_emplace(root(std::uint32_t(t)), std::array<double, 6>{INFINITY, INFINITY, INFINITY, -INFINITY, -INFINITY, -INFINITY}).first->second;
        for (const std::uint32_t p : m.tris[t])
            for (int c = 0; c < 3; ++c)
                b[std::size_t(c)] = std::min(b[std::size_t(c)], m.points[p][std::size_t(c)]),
                b[std::size_t(c + 3)] = std::max(b[std::size_t(c + 3)], m.points[p][std::size_t(c)]);
    }
    if (box.size() < 2)
        return 0;
    std::uint32_t biggest = 0;
    double most = -1;
    std::unordered_map<std::uint32_t, double> across;
    for (const auto &[piece, b] : box) {
        across[piece] = std::hypot(b[3] - b[0], b[4] - b[1], b[5] - b[2]);
        if (across[piece] > most)
            most = across[piece], biggest = piece;
    }
    std::size_t dropped = 0;
    std::vector<char> gone(n, 0);
    for (std::size_t t = 0; t < n; ++t) {
        const std::uint32_t piece = root(std::uint32_t(t));
        gone[t] = piece != biggest && across[piece] < kDetachedSpeck;
    }
    for (const auto &[piece, size] : across)
        dropped += piece != biggest && size < kDetachedSpeck;
    keepTris(m, gone);
    return dropped;
}

} // namespace

bool readMeshFile(const std::string &path, FacedTriangles &out, std::string &why, FacedTriangles *source) {
    out = {};
    Soup m;
    std::string lower = path;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return char(std::tolower(c)); });
    const bool obj = lower.size() > 4 && lower.compare(lower.size() - 4, 4, ".obj") == 0;
    if (!(obj ? readObj(path, m, why) : readStl(path, m, why)))
        return false;
    weld(m, std::max(1e-5, reach(m) * 1e-8));
    dropDoubles(m);
    dropSlivers(m, reach(m));
    orient(m);
    const std::size_t specks = dropDetachedSpecks(m);
    if (m.tris.empty()) {
        why = "That file holds no triangles.";
        return false;
    }
    if (source) {
        *source = {};
        source->points.reserve(m.points.size() * 3);
        for (const auto &p : m.points)
            source->points.insert(source->points.end(), p.begin(), p.end());
        source->corners.reserve(m.tris.size() * 3);
        for (const auto &t : m.tris)
            source->corners.insert(source->corners.end(), t.begin(), t.end());
    }
    // The Heavy engine's own layout (its flat areas, points on their planes, pinched flats split), so the faces are
    // the same in both engines (2026-12-04; Lite's own flatFaces left the points where the file had them and kept a
    // pinched flat whole: 538 faces against 550 on a rounded cylinder, 0.028 mm3 apart).
    meshsolid::Mesh mesh;
    mesh.points = m.points;
    mesh.triangles.reserve(m.tris.size());
    for (const auto &t : m.tris)
        mesh.triangles.push_back({int(t[0]), int(t[1]), int(t[2])});
    m = {};
    meshsolid::FlatLayout laid = meshsolid::flatLayout(mesh);
    mesh = {};
    std::fprintf(stderr, "liteimport: %zu points, %zu triangles, %zu faces (the Heavy engine's flat layout); detached pieces under %.3f mm dropped: %zu\n",
                 laid.mesh.points.size(), laid.mesh.triangles.size(), laid.planes.size(), kDetachedSpeck, specks);
    out.points.reserve(laid.mesh.points.size() * 3);
    for (const auto &p : laid.mesh.points)
        out.points.insert(out.points.end(), p.begin(), p.end());
    out.corners.reserve(laid.mesh.triangles.size() * 3);
    for (const auto &t : laid.mesh.triangles)
        out.corners.insert(out.corners.end(), {std::uint64_t(t[0]), std::uint64_t(t[1]), std::uint64_t(t[2])});
    out.face.assign(laid.face.begin(), laid.face.end());
    out.surfaces.resize(laid.planes.size());
    for (std::size_t f = 0; f < laid.planes.size(); ++f) {
        ExactSurface &x = out.surfaces[f];
        x.kind = ExactSurface::Plane;
        for (int k = 0; k < 3; ++k)
            x.c[k] = laid.planes[f][std::size_t(k)], x.d[k] = laid.planes[f][std::size_t(k) + 3];
    }
    return true;
}

// Two sheets of a solid touching along a line (2026-12-04: the speaker mount's fitted solid, where a cone face and a thin
// face beside it lie back to back along a ring): their side is on four triangles, which the Heavy engine's solid allows
// and Lite's triangles can't hold. Round each such side the triangles are paired as the solid lies (each pair bounds the
// solid between them, found by the angle of their third corners round the side), and its two ends are given one copy
// per sheet, so each sheet closes by itself: the same shape, every side on two triangles. Returns the sides parted.
std::size_t partTouching(Soup &m) {
    const auto sides = sidesOf(m.tris);
    std::map<std::uint64_t, std::vector<std::pair<std::uint32_t, std::uint32_t>>> pairs;   // crowded side -> its pairs
    std::size_t parted = 0;
    for (std::size_t k = 0; k < sides.size();) {
        std::size_t e = k;
        while (e < sides.size() && sides[e].first == sides[k].first)
            ++e;
        if (e - k > 2 && (e - k) % 2 == 0) {
            const std::uint32_t a = std::uint32_t(sides[k].first >> 32), b = std::uint32_t(sides[k].first & 0xffffffffu);
            const Point d0 = minus(m.points[b], m.points[a]);
            const double len = length(d0);
            if (len > 0) {
                const Point d{d0[0] / len, d0[1] / len, d0[2] / len};
                Point e1 = cross(d, std::abs(d[0]) < 0.9 ? Point{1, 0, 0} : Point{0, 1, 0});
                const double l1 = length(e1);
                e1 = {e1[0] / l1, e1[1] / l1, e1[2] / l1};
                const Point e2 = cross(d, e1);
                struct Round { double angle; int way; std::uint32_t tri; };   // way +1: runs a to b (solid at smaller angles)
                std::vector<Round> round;
                for (std::size_t i = k; i < e; ++i) {
                    const Tri &t = m.tris[sides[i].second];
                    std::uint32_t third = t[0];
                    int way = 0;
                    for (int c = 0; c < 3; ++c) {
                        const std::uint32_t u = t[std::size_t(c)], v = t[std::size_t((c + 1) % 3)];
                        if (u == a && v == b)
                            way = 1;
                        else if (u == b && v == a)
                            way = -1;
                        if (u != a && u != b)
                            third = u;
                    }
                    const Point w = minus(m.points[third], m.points[a]);
                    round.push_back({std::atan2(dot(w, e2), dot(w, e1)), way, sides[i].second});
                }
                std::sort(round.begin(), round.end(), [](const Round &x, const Round &y) { return x.angle < y.angle; });
                std::vector<std::pair<std::uint32_t, std::uint32_t>> these;
                const std::size_t n = round.size();
                for (std::size_t i = 0; i < n; ++i) {
                    const Round &lo = round[i], &hi = round[(i + 1) % n];
                    if (lo.way == -1 && hi.way == 1)   // the solid lies between them
                        these.push_back({lo.tri, hi.tri});
                }
                if (these.size() * 2 == n) {
                    pairs[sides[k].first] = std::move(these);
                    ++parted;
                }
            }
        }
        k = e;
    }
    if (pairs.empty())
        return 0;
    // Each end of a parted side: its triangles joined across ordinary sides and across the pairs; one copy per group.
    std::set<std::uint32_t> ends;
    for (const auto &[key, list] : pairs)
        ends.insert(std::uint32_t(key >> 32)), ends.insert(std::uint32_t(key & 0xffffffffu));
    std::map<std::uint32_t, std::vector<std::uint32_t>> round;   // end -> its triangles
    for (std::size_t t = 0; t < m.tris.size(); ++t)
        for (const std::uint32_t v : m.tris[t])
            if (ends.count(v))
                round[v].push_back(std::uint32_t(t));
    for (const auto &[v, tris] : round) {
        std::map<std::uint32_t, std::uint32_t> parent;
        for (const std::uint32_t t : tris)
            parent[t] = t;
        const std::function<std::uint32_t(std::uint32_t)> top = [&](std::uint32_t x) { return parent[x] == x ? x : parent[x] = top(parent[x]); };
        std::map<std::uint64_t, std::vector<std::uint32_t>> bySide;   // sides through v -> triangles here on them
        for (const std::uint32_t t : tris)
            for (const std::uint32_t u : m.tris[t])
                if (u != v)
                    bySide[sideKey(u, v)].push_back(t);
        for (const auto &[key, on] : bySide) {
            const auto found = pairs.find(key);
            if (found != pairs.end()) {
                for (const auto &[x, y] : found->second)
                    parent[top(x)] = top(y);
            } else if (on.size() == 2) {
                parent[top(on[0])] = top(on[1]);
            }
        }
        std::map<std::uint32_t, std::uint32_t> copyOf;   // group -> its point
        for (const std::uint32_t t : tris) {
            const auto [it, fresh] = copyOf.emplace(top(t), copyOf.empty() ? v : std::uint32_t(m.points.size()));
            if (fresh && it->second != v)
                m.points.push_back(m.points[v]);
            for (std::uint32_t &u : m.tris[t])
                if (u == v)
                    u = it->second;
        }
    }
    return parted;
}

// Where the triangles don't close (2026-12-04: the speaker mount's fitted solid, where a cone face and a thin face beside
// it lie back to back along a ring): triangles of no area (corners in a line) taken out, then each open side that has
// another open side's corner on it is split there, until the open sides meet their partners; triangles then back to
// back taken out (dropDoubles). The shape is the same: only zero-width pieces go. Returns the triangles taken out and
// the sides split.
std::pair<std::size_t, std::size_t> closeCracks(Soup &m, double size) {
    const double thin = std::max(1e-9, size * 1e-12);
    std::size_t flat = 0;
    for (int pass = 0; pass < 64; ++pass) {   // taking one out can leave the next one in line at a fault
        std::vector<char> gone(m.tris.size(), 0);
        std::size_t here = 0;
        const auto sides = sidesOf(m.tris);
        for (std::size_t t = 0; t < m.tris.size(); ++t) {
            const Tri &tri = m.tris[t];
            double longest = 0;
            for (int i = 0; i < 3; ++i)
                longest = std::max(longest, length(minus(m.points[tri[std::size_t((i + 1) % 3)]], m.points[tri[std::size_t(i)]])));
            const double area2 = length(cross(minus(m.points[tri[1]], m.points[tri[0]]), minus(m.points[tri[2]], m.points[tri[0]])));
            if (longest > 0 && area2 / longest > thin)
                continue;
            // Only where it touches a fault: a side on other than two triangles.
            bool faulty = false;
            for (int i = 0; i < 3; ++i) {
                const auto [lo, hi] = onSide(sides, sideKey(tri[std::size_t(i)], tri[std::size_t((i + 1) % 3)]));
                faulty = faulty || hi - lo != 2;
            }
            if (faulty)
                gone[t] = 1, ++here;
        }
        if (!here)
            break;
        flat += here;
        keepTris(m, gone);
    }
    std::size_t split = 0;
    for (int pass = 0; pass < 64; ++pass) {
        const auto sides = sidesOf(m.tris);
        std::vector<std::pair<std::uint32_t, std::uint32_t>> open;   // (triangle, its corner the open side starts at)
        std::set<std::uint32_t> openPoints;
        for (std::size_t k = 0; k < sides.size();) {
            std::size_t e = k;
            while (e < sides.size() && sides[e].first == sides[k].first)
                ++e;
            if (e - k == 1) {
                const std::uint32_t t = sides[k].second;
                const std::uint32_t a = std::uint32_t(sides[k].first >> 32), b = std::uint32_t(sides[k].first & 0xffffffffu);
                open.push_back({t, a});
                openPoints.insert(a), openPoints.insert(b);
            }
            k = e;
        }
        if (open.empty())
            break;
        std::vector<char> done(m.tris.size(), 0), drop(m.tris.size(), 0);
        std::vector<Tri> added;
        std::vector<std::uint32_t> addedFace;
        for (const auto &[t, any] : open) {
            if (done[t])
                continue;
            const Tri tri = m.tris[t];
            for (int i = 0; i < 3 && !done[t]; ++i) {
                const std::uint32_t u = tri[std::size_t(i)], v = tri[std::size_t((i + 1) % 3)], x = tri[std::size_t((i + 2) % 3)];
                const auto [lo, hi] = onSide(sides, sideKey(u, v));
                if (hi - lo != 1)
                    continue;
                const Point uv = minus(m.points[v], m.points[u]);
                const double l2 = dot(uv, uv);
                if (!(l2 > 0))
                    continue;
                std::uint32_t best = u;
                double bestAt = 2;
                for (const std::uint32_t w : openPoints) {
                    if (w == u || w == v || w == x)
                        continue;
                    const Point uw = minus(m.points[w], m.points[u]);
                    const double at = dot(uw, uv) / l2;
                    if (at <= 1e-9 || at >= 1 - 1e-9 || length(cross(uv, uw)) / std::sqrt(l2) > thin)
                        continue;
                    if (at < bestAt)
                        bestAt = at, best = w;
                }
                if (best == u)
                    continue;
                done[t] = drop[t] = 1;
                added.push_back({u, best, x});
                added.push_back({best, v, x});
                if (!m.face.empty())
                    addedFace.insert(addedFace.end(), {m.face[t], m.face[t]});
                ++split;
            }
        }
        if (added.empty())
            break;
        keepTris(m, drop, std::move(added), std::move(addedFace));
    }
    return {flat, split};
}

manifold::Manifold facedBody(FacedTriangles &&t, std::string &why) {
    const std::size_t pointsIn = t.points.size() / 3, trianglesIn = t.corners.size() / 3;
    // Points on the edges two faces share (a STEP file's faces are cut one by one) made one where they lie within a
    // hair (Manifold's Merge, open edges only); a mesh's points are already joined and are left exactly as they are.
    Point lo{INFINITY, INFINITY, INFINITY}, hi{-INFINITY, -INFINITY, -INFINITY};
    for (std::size_t i = 0; i + 2 < t.points.size(); i += 3)
        for (int c = 0; c < 3; ++c)
            lo[std::size_t(c)] = std::min(lo[std::size_t(c)], t.points[i + std::size_t(c)]),
            hi[std::size_t(c)] = std::max(hi[std::size_t(c)], t.points[i + std::size_t(c)]);
    const double hair = std::clamp(length(minus(hi, lo)) / 50000, 0.01, 0.5) * 0.1;
    Soup soup;
    std::vector<ExactSurface> surfaces;
    std::vector<std::string> splines;   // Fillet's corner patches (FacedTriangles::splines)
    {
        manifold::MeshGL64 m;
        m.numProp = 3;
        m.vertProperties = std::move(t.points);
        m.triVerts = std::move(t.corners);
        m.tolerance = hair;
        m.Merge();
        std::vector<std::uint64_t> to(m.NumVert());
        std::iota(to.begin(), to.end(), std::uint64_t(0));
        for (std::size_t k = 0; k < m.mergeFromVert.size(); ++k)
            to[m.mergeFromVert[k]] = m.mergeToVert[k];
        soup.points.resize(m.NumVert());
        for (std::size_t v = 0; v < soup.points.size(); ++v)
            soup.points[v] = {m.vertProperties[3 * v], m.vertProperties[3 * v + 1], m.vertProperties[3 * v + 2]};
        soup.tris.resize(m.NumTri());
        for (std::size_t k = 0; k < soup.tris.size(); ++k)
            soup.tris[k] = {std::uint32_t(to[m.triVerts[3 * k]]), std::uint32_t(to[m.triVerts[3 * k + 1]]), std::uint32_t(to[m.triVerts[3 * k + 2]])};
        soup.face = std::move(t.face);
        surfaces = std::move(t.surfaces);
        splines = std::move(t.splines);
        t = {};
    }
    // The cleaning Import Mesh does (the Heavy engine's meshsolid::read, as readMeshFile redoes it): triangles
    // collapsed onto a point (a cone's tip, a pole: two corners at one place), doubles, slivers with their corners in
    // a line. A STEP file's drawing triangles hold all three (2026-11-26: b205d); the Heavy engine draws them as they
    // are, Lite needs a closed solid.
    const std::size_t collapsed = dropCollapsed(soup);
    const std::size_t beforeDoubles = soup.tris.size();
    dropDoubles(soup);
    const std::size_t doubles = beforeDoubles - soup.tris.size(), beforeSlivers = soup.tris.size();
    dropSlivers(soup, length(minus(hi, lo)));
    const std::ptrdiff_t slivers = std::ptrdiff_t(soup.tris.size()) - std::ptrdiff_t(beforeSlivers);
    // Splitting slivers can leave triangles back to back again (two sheets touching): taken out as above.
    const std::size_t beforeDoublesAgain = soup.tris.size();
    dropDoubles(soup);
    const std::size_t doublesAgain = beforeDoublesAgain - soup.tris.size();
    std::pair<std::size_t, std::size_t> cracks{0, 0};
    {
        const auto sides = sidesOf(soup.tris);
        bool closed = true;
        for (std::size_t k = 0; k < sides.size() && closed;) {
            std::size_t e = k;
            while (e < sides.size() && sides[e].first == sides[k].first)
                ++e;
            closed = e - k == 2;
            k = e;
        }
        if (!closed) {
            cracks = closeCracks(soup, length(minus(hi, lo)));
            const std::size_t before = soup.tris.size();
            dropDoubles(soup);
            cracks.first += before - soup.tris.size();
        }
    }
    const std::size_t touching = partTouching(soup);
    std::fprintf(stderr, "liteimport: solid from %zu points, %zu triangles: joined within %.4g mm; collapsed triangles dropped %zu, "
                 "doubled %zu (+%zu after slivers), slivers split %zd; cracks: %zu zero-width triangles out, %zu sides split; sides where two "
                 "sheets touch parted %zu\n", pointsIn, trianglesIn, hair, collapsed, doubles, doublesAgain, slivers, cracks.first, cracks.second, touching);
    // Every side on exactly two triangles, or it isn't a solid: if not, every fault written out (never quietly).
    {
        const auto sides = sidesOf(soup.tris);
        std::size_t open = 0, crowded = 0, shown = 0;
        std::string where;
        for (std::size_t k = 0; k < sides.size();) {
            std::size_t e = k;
            while (e < sides.size() && sides[e].first == sides[k].first)
                ++e;
            if (e - k != 2) {
                (e - k == 1 ? open : crowded) += 1;
                const Tri &tri = soup.tris[sides[k].second];
                const std::uint32_t a = std::uint32_t(sides[k].first >> 32), b = std::uint32_t(sides[k].first & 0xffffffffu);
                const Point &p = soup.points[a], &q = soup.points[b];
                if (shown++ < 40) {
                    std::fprintf(stderr, "liteimport:   %s side (%.4f, %.4f, %.4f)-(%.4f, %.4f, %.4f), %.4f mm long, on %zu triangle(s), face %u\n",
                                 e - k == 1 ? "open" : "crowded", p[0], p[1], p[2], q[0], q[1], q[2], length(minus(q, p)), e - k,
                                 soup.face.empty() ? 0u : soup.face[sides[k].second]);
                    // Every triangle on it: its face, that face's surface, its third corner (2026-12-04: troubleshooting).
                    for (std::size_t i = k; i < e && i < k + 8; ++i) {
                        const std::size_t ti = sides[i].second;
                        const Tri &on = soup.tris[ti];
                        std::uint32_t third = on[0];
                        for (const std::uint32_t v : on)
                            if (v != a && v != b)
                                third = v;
                        const std::uint32_t f = soup.face.empty() ? 0u : soup.face[ti];
                        static const char *kinds[] = {"plane", "cylinder", "cone", "sphere", "torus", "other", "extrusion", "revolution", "helical", "spline"};
                        const int kind = f < surfaces.size() ? int(surfaces[f].kind) : -1;
                        const Point &r = soup.points[third];
                        const Point side = minus(q, p), rel = minus(r, p);
                        const double off = length(cross(side, rel)) / std::max(length(side), 1e-300);
                        std::fprintf(stderr, "liteimport:     triangle %zu, face %u (%s), third corner (%.4f, %.4f, %.4f) %.3g mm off the side, runs %s\n",
                                     ti, f, kind >= 0 && kind < 10 ? kinds[kind] : "unmarked", r[0], r[1], r[2], off,
                                     (on[0] == a && on[1] == b) || (on[1] == a && on[2] == b) || (on[2] == a && on[0] == b) ? "a to b" : "b to a");
                    }
                }
                if (where.empty()) {
                    char at[96];
                    std::snprintf(at, sizeof at, "the first near (%.2f, %.2f, %.2f) mm", p[0], p[1], p[2]);
                    where = at;
                }
                (void)tri;
            }
            k = e;
        }
        if (open || crowded) {
            std::fprintf(stderr, "liteimport: NOT a closed solid: %zu open side(s), %zu side(s) on 3 or more triangles (%zu listed above)\n",
                         open, crowded, std::min<std::size_t>(shown, 40));
            why = "Its triangles don't close round a solid: " + std::to_string(open) + " open edge(s) and " + std::to_string(crowded) +
                  " edge(s) shared by more than two triangles, " + where + ". Lite holds solids only, so it wasn't brought in.";
            return {};
        }
    }
    manifold::MeshGL64 m;
    m.numProp = 3;
    m.vertProperties.reserve(soup.points.size() * 3);
    for (const auto &p : soup.points)
        m.vertProperties.insert(m.vertProperties.end(), p.begin(), p.end());
    m.triVerts.reserve(soup.tris.size() * 3);
    for (const auto &c : soup.tris)
        m.triVerts.insert(m.triVerts.end(), c.begin(), c.end());
    m.faceID.assign(soup.face.begin(), soup.face.end());
    if (m.faceID.size() != soup.tris.size())
        m.faceID.assign(soup.tris.size(), 0);
    soup = {};
    const std::uint32_t shape = manifold::Manifold::ReserveIDs(1);
    m.runIndex = {0, std::uint64_t(m.triVerts.size())};
    m.runOriginalID = {shape};
    manifold::Manifold body(m);
    m = {};
    if (body.Status() != manifold::Manifold::Error::NoError || body.IsEmpty()) {
        std::fprintf(stderr, "liteimport: Manifold refused the closed triangles: status %d, %s\n", int(body.Status()), body.IsEmpty() ? "empty" : "not empty");
        why = "Its triangles close round a solid, but Manifold couldn't build it (status " + std::to_string(int(body.Status())) +
              "); Lite holds solids only, so it wasn't brought in.";
        return {};
    }
    if (body.Volume() < 0) {
        std::fprintf(stderr, "liteimport: the solid's volume came out negative (%.6f mm3): its triangles face inward\n", body.Volume());
        why = "Its triangles face inward.";
        return {};
    }
    markFaceted(shape);
    // Curve marks (TrueCurve, 2026-12-01): a STEP file's, a fitted solid's or a saved exact solid's faces are known
    // exactly (OpenCascade's surfaces, shapeTriangles): each face's row is its surface (its face ID is already its
    // face number), a spline face's unknown. A mesh file's faces are its flat faces' planes (2026-12-04, as the Heavy
    // engine's); nothing says which facets stand for a curve until Fit Curved Surfaces fits them.
    if (!surfaces.empty()) {
        std::vector<curves::Surface> rows(surfaces.size());
        std::size_t known = 0;
        for (std::size_t f = 0; f < surfaces.size(); ++f) {
            rows[f] = curves::fromExact(surfaces[f]);
            omamake::spline::Patch patch;
            // A NURBS face Lite knows no closer kind of (a thread's flank told as a Helix stays one).
            static const bool noSplines = std::getenv("OMAMAKE_LITE_NO_IMPORT_SPLINES") != nullptr;   // tests: as before 2026-12-28
            if (!noSplines && rows[f].kind == curves::Surface::Unknown && f < splines.size() && !splines[f].empty() &&
                omamake::spline::Patch::fromBytes(splines[f], patch)) {
                rows[f] = curves::Surface{};
                rows[f].kind = curves::Surface::Spline;
                rows[f].spline = std::make_shared<const omamake::spline::Patch>(std::move(patch));
            }
            known += rows[f].kind != curves::Surface::Unknown;
        }
        curves::keepTable(shape, std::move(rows));
        curves::check(body, "imported");
        std::fprintf(stderr, "liteimport: curve marks: %zu of %zu faces known exactly\n", known, surfaces.size());
    }
    return body;
}

} // namespace omamake::lite
