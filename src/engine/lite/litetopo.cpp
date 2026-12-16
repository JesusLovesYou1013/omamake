#include "engine/lite/litetopo.h"

#include <chrono>
#include "engine/lite/liteimport.h"
#include "engine/lite/litecurves.h"

#include <atomic>

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <mutex>
#include <numeric>
#include <shared_mutex>
#include <unordered_map>
#include <unordered_set>
#include <string>
#include <cstdio>

namespace omamake::lite {

using manifold::vec3;
namespace la = manifold::la;

namespace {

bool lessAt(const vec3 &p, const vec3 &q) {
    if (p.x != q.x) return p.x < q.x;
    if (p.y != q.y) return p.y < q.y;
    return p.z < q.z;
}

} // namespace

std::vector<std::size_t> Topo::trianglesOn(std::uint64_t a, std::uint64_t b) const {
    std::vector<std::size_t> out;
    if (a + 1 >= vertexTriStart.size())
        return out;
    for (std::uint32_t i = vertexTriStart[a]; i < vertexTriStart[a + 1]; ++i) {
        const std::size_t k = vertexTris[i];
        if (tri[k * 3] == b || tri[k * 3 + 1] == b || tri[k * 3 + 2] == b)
            out.push_back(k);
    }
    return out;
}

std::vector<std::size_t> Topo::trianglesAt(std::uint64_t v) const {
    if (v + 1 >= vertexTriStart.size())
        return {};
    return std::vector<std::size_t>(vertexTris.begin() + std::ptrdiff_t(vertexTriStart[v]), vertexTris.begin() + std::ptrdiff_t(vertexTriStart[v + 1]));
}

namespace {
std::shared_mutex g_facetedLock;
std::unordered_set<std::uint32_t> g_faceted;
} // namespace

void markFaceted(std::uint32_t shape) {
    const std::unique_lock<std::shared_mutex> hold(g_facetedLock);
    g_faceted.insert(shape);
}

bool isFaceted(std::uint32_t shape) {
    const std::shared_lock<std::shared_mutex> hold(g_facetedLock);
    return g_faceted.count(shape) != 0;
}

} // namespace omamake::lite

namespace omamake {
namespace {
std::atomic<int> g_faceRule{2};
}
void setFaceRule(int rule) { g_faceRule.store(rule >= 2 ? 2 : 1); }
int faceRule() { return g_faceRule.load(); }
} // namespace omamake

namespace omamake::lite {

// Each corner's true place (Topo::corner): where the three marked surfaces round it meet. Never farther than half its
// shortest edge (past that it would be another corner's); a corner among four or more surfaces, an unmarked one, or one
// whose surfaces don't meet that near keeps its vertex, and is counted in one log line.
static void trueCorners(Topo &t, const std::vector<curves::Surface> &placed) {
    if (placed.size() != t.face.size() || t.points.empty())
        return;
    std::unordered_map<std::uint64_t, double> shortest;
    for (const auto &line : t.edges) {
        if (line.size() < 2 || line.front() == line.back())
            continue;
        double len = 0;
        for (std::size_t i = 1; i < line.size(); ++i)
            len += la::length(t.pos[line[i]] - t.pos[line[i - 1]]);
        for (const std::uint64_t v : {line.front(), line.back()}) {
            const auto it = shortest.find(v);
            if (it == shortest.end() || len < it->second)
                shortest[v] = len;
        }
    }
    const double tol = 1e-7 * std::max(1.0, t.size);
    std::size_t curvedCorners = 0, moved = 0, many = 0, unknown = 0, unsolved = 0;
    double farthest = 0;
    for (const std::uint64_t v : t.points) {
        std::vector<const curves::Surface *> round;
        bool unmarked = false, curved = false;
        for (std::uint32_t i = t.vertexTriStart[v]; i < t.vertexTriStart[v + 1]; ++i) {
            const curves::Surface &m = placed[t.vertexTris[i]];
            if (m.kind == curves::Surface::Unknown) {
                unmarked = true;
                continue;
            }
            curved = curved || m.curved();
            if (std::none_of(round.begin(), round.end(), [&](const curves::Surface *o) { return o->same(m, tol); }))
                round.push_back(&m);
        }
        if (!curved || round.size() < 3)
            continue;   // flat faces only: Manifold's own corner is already exact; fewer than 3: not a corner of surfaces
        ++curvedCorners;
        if (unmarked) {
            ++unknown;
            continue;
        }
        if (round.size() > 3) {
            ++many;
            continue;
        }
        const vec3 was = t.pos[v];
        // Already on all three, to rounding (not to `tol`: where two meet tangentially, a round running into the face
        // it rounds onto, a point 6e-8 mm off both lies 0.0004 mm along from where they meet; 2026-12-02, a spline
        // round's end corner 0.0013 mm from Heavy's).
        const double exact = 1e-12 * std::max(1.0, t.size);
        if (round[0]->off(was) <= exact && round[1]->off(was) <= exact && round[2]->off(was) <= exact)
            continue;
        const auto found = shortest.find(v);
        const double reach = found == shortest.end() ? 0 : 0.5 * found->second;
        vec3 p = was;
        if (!curves::cornerOf(*round[0], *round[1], *round[2], p, tol, reach)) {
            ++unsolved;
            continue;
        }
        farthest = std::max(farthest, la::length(p - was));
        t.corner.emplace(v, p);
        ++moved;
    }
    if (many || unknown || unsolved)
        std::fprintf(stderr, "topology: %zu of %zu corner(s) on curved faces at their true point (farthest %.3g mm from its vertex); "
                     "kept at their vertex: %zu among 4 or more surfaces, %zu beside an unmarked face, %zu whose surfaces don't meet "
                     "within half their shortest edge\n", moved, curvedCorners, farthest, many, unknown, unsolved);
}

// Corners of four surfaces (2026-12-02): where four faces meet at one true point the triangles often can't, and part
// it into two corners of three a short line apart (a thread's flank at the top where its chamfer ends on the root
// circle: top, flank, chamfer and root all meet there; Heavy has one corner, Lite had two 0.03 mm apart on a short edge
// between the top and the flank). A short edge whose two ends' surfaces, four together, meet at one point is no edge:
// left out, its two ends one corner at that point (the first; the other end's place is moved there too, so the edges
// running on from it start there).
static void fourSurfaceCorners(Topo &t, const std::vector<curves::Surface> &placed) {
    if (placed.size() != t.face.size() || t.points.empty())
        return;
    const double tol = 1e-7 * std::max(1.0, t.size), meet = 1e-6 * std::max(1.0, t.size);
    const auto surfacesAt = [&](std::uint64_t v, std::vector<const curves::Surface *> &round) {
        for (std::uint32_t i = t.vertexTriStart[v]; i < t.vertexTriStart[v + 1]; ++i) {
            const curves::Surface &m = placed[t.vertexTris[i]];
            if (m.kind == curves::Surface::Unknown)
                return false;
            if (std::none_of(round.begin(), round.end(), [&](const curves::Surface *o) { return o->same(m, tol); }))
                round.push_back(&m);
        }
        return true;
    };
    std::vector<bool> isPoint(t.pos.size(), false);
    for (const std::uint64_t v : t.points)
        isPoint[v] = true;
    std::vector<bool> drop(t.edges.size(), false);
    std::vector<bool> gone(t.pos.size(), false);
    std::size_t merged = 0;
    for (std::size_t e = 0; e < t.edges.size(); ++e) {
        const auto &line = t.edges[e];
        if (line.size() < 2 || line.front() == line.back())
            continue;
        const std::uint64_t a = line.front(), b = line.back();
        if (!isPoint[a] || !isPoint[b] || gone[a] || gone[b])
            continue;
        double len = 0;
        for (std::size_t i = 1; i < line.size(); ++i)
            len += la::length(t.pos[line[i]] - t.pos[line[i - 1]]);
        if (len > 1e-2 * std::max(1.0, t.size))
            continue;
        std::vector<const curves::Surface *> ra, all;
        if (!surfacesAt(a, ra) || ra.size() != 3 || !surfacesAt(b, all))
            continue;
        const std::size_t own = all.size();
        for (const curves::Surface *m : ra)
            if (std::none_of(all.begin(), all.end(), [&](const curves::Surface *o) { return o->same(*m, tol); }))
                all.push_back(m);
        if (own != 3 || all.size() != 4 || std::none_of(all.begin(), all.end(), [](const curves::Surface *m) { return m->curved(); }))
            continue;
        // Their point, from a's three surfaces, started between the two ends; the fourth must pass through it too.
        vec3 p = (t.at(a) + t.at(b)) * 0.5;
        if (!curves::cornerOf(*ra[0], *ra[1], *ra[2], p, tol, 2 * len + la::length(t.at(a) - t.at(b))))
            continue;
        if (std::any_of(all.begin(), all.end(), [&](const curves::Surface *m) { return m->off(p) > meet; }))
            continue;
        t.corner[a] = p;
        t.corner[b] = p;
        drop[e] = true;
        gone[b] = true;
        ++merged;
    }
    if (!merged)
        return;
    std::vector<std::vector<std::uint64_t>> edges;
    for (std::size_t e = 0; e < t.edges.size(); ++e)
        if (!drop[e])
            edges.push_back(std::move(t.edges[e]));
    t.edges = std::move(edges);
    t.points.erase(std::remove_if(t.points.begin(), t.points.end(), [&](std::uint64_t v) { return gone[v]; }), t.points.end());
    std::fprintf(stderr, "topology: %zu corner(s) of four surfaces made one (a short edge between two corners left out)\n", merged);
}

Topo topology(const manifold::Manifold &body) {
    // Timed (2026-12-07: a Thingiverse tripod ring of 4864 faces took 6.6 minutes to open a thread for changing, with
    // nothing in the log to say where).
    const auto t0 = std::chrono::steady_clock::now();
    const auto ms = [&] { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); };
    Topo t;
    t.rule = faceRule();
    const manifold::MeshGL64 gl = body.GetMeshGL64();
    const std::size_t stride = gl.numProp, nv = gl.NumVert(), nt = gl.NumTri();
    t.pos.resize(nv);
    vec3 lo(INFINITY, INFINITY, INFINITY), hi = -lo;
    for (std::size_t i = 0; i < nv; ++i) {
        t.pos[i] = vec3(gl.vertProperties[i * stride], gl.vertProperties[i * stride + 1], gl.vertProperties[i * stride + 2]);
        lo = la::min(lo, t.pos[i]);
        hi = la::max(hi, t.pos[i]);
    }
    t.size = nv ? la::length(hi - lo) : 0;
    t.tri.assign(gl.triVerts.begin(), gl.triVerts.end());
    t.normal.resize(nt);
    t.source.assign(nt, 0);
    for (std::size_t r = 0; r < gl.runOriginalID.size(); ++r) {
        const std::size_t from = gl.runIndex[r] / 3, to = r + 1 < gl.runIndex.size() ? gl.runIndex[r + 1] / 3 : nt;
        for (std::size_t k = from; k < to && k < nt; ++k)
            t.source[k] = gl.runOriginalID[r];
    }
    // An imported shape's triangles: their face (Manifold's face ID), used while building only.
    std::vector<std::uint32_t> facetedFace;
    {
        std::unordered_map<std::uint32_t, bool> faceted;
        for (const std::uint32_t id : gl.runOriginalID)
            if (isFaceted(id))
                faceted[id] = true;
        if (!faceted.empty() && gl.faceID.size() == nt) {
            facetedFace.assign(nt, UINT32_MAX);
            for (std::size_t k = 0; k < nt; ++k)
                if (faceted.count(t.source[k]))
                    facetedFace[k] = std::uint32_t(gl.faceID[k]);
        }
    }
    // Face splitting (rule 2, 2026-11-27): a marked shape's triangles (TrueCurve) join only on the same surface (the
    // same mark), whatever they bend, so a flat side and the round it runs smoothly into are two faces, as Heavy's.
    // A marked triangle never joins an unmarked one of another shape (or one of no table), so an untagged body can't
    // bridge two marked faces back into one; two marked shapes' triangles join only on the same placed surface.
    // An unmarked triangle whose placed surface is known joins a marked one on that same surface (2026-12-08).
    std::vector<std::uint32_t> markFace;
    std::vector<curves::Surface> placed;
    if (t.rule >= 2 && gl.faceID.size() == nt) {
        std::unordered_map<std::uint32_t, bool> marked;
        for (const std::uint32_t id : gl.runOriginalID)
            if (!isFaceted(id) && curves::hasTable(id))
                marked[id] = true;
        if (!marked.empty()) {
            markFace.assign(nt, UINT32_MAX);
            for (std::size_t k = 0; k < nt; ++k)
                if (marked.count(t.source[k]))
                    markFace[k] = std::uint32_t(gl.faceID[k]);
            placed = curves::surfacesOf(body);
            if (placed.size() != nt)
                placed.clear();
        }
    }
    // Every line between two vertices and its triangles, sorted by (smaller << 32 | larger): used while building only.
    struct LineTri {
        std::uint64_t key;
        std::uint32_t tri;
        bool operator<(const LineTri &o) const { return key != o.key ? key < o.key : tri < o.tri; }
    };
    std::vector<LineTri> lineTris;
    lineTris.reserve(nt * 3);
    std::vector<std::uint32_t> count(nv + 1, 0);
    for (std::size_t k = 0; k < nt; ++k) {
        const vec3 &a = t.pos[t.tri[k * 3]], &b = t.pos[t.tri[k * 3 + 1]], &c = t.pos[t.tri[k * 3 + 2]];
        const vec3 n = la::cross(b - a, c - a);
        const double len = la::length(n);
        t.normal[k] = len > 0 ? n / len : vec3(0, 0, 1);
        for (int e = 0; e < 3; ++e) {
            lineTris.push_back({t.key(t.tri[k * 3 + std::size_t(e)], t.tri[k * 3 + std::size_t((e + 1) % 3)]), std::uint32_t(k)});
            ++count[t.tri[k * 3 + std::size_t(e)] + 1];
        }
    }
    std::sort(lineTris.begin(), lineTris.end());
    t.vertexTriStart.assign(nv + 1, 0);
    for (std::size_t v = 0; v < nv; ++v)
        t.vertexTriStart[v + 1] = t.vertexTriStart[v] + count[v + 1];
    t.vertexTris.resize(nt * 3);
    {
        std::vector<std::uint32_t> at(t.vertexTriStart.begin(), t.vertexTriStart.end() - 1);
        for (std::size_t k = 0; k < nt; ++k)
            for (int e = 0; e < 3; ++e)
                t.vertexTris[at[t.tri[k * 3 + std::size_t(e)]]++] = std::uint32_t(k);
    }

    // Faces: triangles joined across smooth lines from the same shape, or lying flat on each other.
    std::vector<std::uint32_t> parent(nt);
    std::iota(parent.begin(), parent.end(), 0);
    const auto root = [&](std::uint32_t k) {
        while (parent[k] != k)
            k = parent[k] = parent[parent[k]];
        return k;
    };
    const double cosLimit = std::cos(kOutlineAngleDeg * M_PI / 180.0);
    const auto opposite = [&](std::size_t k, std::uint64_t a, std::uint64_t b) {
        for (int e = 0; e < 3; ++e)
            if (t.tri[k * 3 + std::size_t(e)] != a && t.tri[k * 3 + std::size_t(e)] != b)
                return t.tri[k * 3 + std::size_t(e)];
        return t.tri[k * 3];
    };
    // Lines: (key, the two triangles) where exactly two meet.
    for (std::size_t i = 0; i < lineTris.size();) {
        std::size_t j = i;
        while (j < lineTris.size() && lineTris[j].key == lineTris[i].key)
            ++j;
        if (j - i == 2) {
            const std::uint32_t p = lineTris[i].tri, q = lineTris[i + 1].tri;
            const double d = la::dot(t.normal[p], t.normal[q]);
            const bool markP = !markFace.empty() && markFace[p] != UINT32_MAX, markQ = !markFace.empty() && markFace[q] != UINT32_MAX;
            if (markP && t.source[p] == t.source[q]) {
                if (markFace[p] == markFace[q])
                    parent[root(p)] = root(q);
            } else if (markP || markQ) {
                // Or one unmarked whose surface is still known, the same one (2026-12-08: a thread's edit left a line
                // round a head's flat top, Fit's unmarked flat against the Thread tool's marked one; Heavy merges them).
                if (!placed.empty() && placed[p].kind != curves::Surface::Unknown && placed[q].kind != curves::Surface::Unknown
                    && placed[p].same(placed[q], 1e-7 * std::max(1.0, t.size)))
                    parent[root(p)] = root(q);
            } else if (!facetedFace.empty() && t.source[p] == t.source[q] && facetedFace[p] != UINT32_MAX) {
                // One imported shape: one face exactly where the file had one.
                if (facetedFace[p] == facetedFace[q])
                    parent[root(p)] = root(q);
            } else if (d >= cosLimit) {
                bool join = t.source[p] == t.source[q];
                if (!join && d > 0.999) {
                    // Flat on each other: each one's far corner on the other's plane (a sliver's normal can be off,
                    // so the corners decide, not the normals alone).
                    const std::uint64_t a = lineTris[i].key >> 32, b = lineTris[i].key & 0xffffffffull;
                    const vec3 &o = t.pos[a];
                    join = std::abs(la::dot(t.normal[p], t.pos[opposite(q, a, b)] - o)) < 1e-5
                        && std::abs(la::dot(t.normal[q], t.pos[opposite(p, a, b)] - o)) < 1e-5;
                }
                if (join)
                    parent[root(p)] = root(q);
            }
        }
        i = j;
    }

    // Slivers (2026-12-02): a small marked face lying wholly on a neighbouring face's true surface, to within that
    // surface's facets' sag, is part of that face: a bit of one surface showing only because the other's facets sag
    // inside it (a thread chamfer ending on the root: one-triangle bits of the cone between the root's facets, faces
    // of their own; Heavy, on the true surfaces, has none). The bit takes the neighbour's mark (Topo::markFrom).
    // Corners alone are not enough: each triangle's middle must lie on it too.
    if (!placed.empty()) {
        constexpr std::size_t kSliverTris = 8;
        std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> group;
        for (std::size_t k = 0; k < nt; ++k)
            group[root(std::uint32_t(k))].push_back(std::uint32_t(k));
        // How far a facet may sag inside its surface there (3e-3 of the distance from its axis, as the thread's fits).
        const auto sagAt = [&](const curves::Surface &s, const vec3 &p) {
            double r = 0;
            switch (s.kind) {
            case curves::Surface::Plane: return 1e-6 * std::max(1.0, t.size);
            case curves::Surface::Sphere: r = s.r; break;
            case curves::Surface::Extrusion:
            case curves::Surface::Revolution: r = s.curve ? s.curve->extent : 0; break;
            case curves::Surface::Swept: r = s.r > 0 ? s.r : (s.curve ? s.curve->extent : 0); break;
            case curves::Surface::Blend: r = s.blend ? s.blend->size : 0; break;
            case curves::Surface::Spline: r = s.spline ? s.spline->size / 2 : 0; break;
            default: {
                const vec3 w = p - s.c, d = la::normalize(s.d);
                r = la::length(w - d * la::dot(w, d));
            }
            }
            return 4e-3 * r + 1e-6 * std::max(1.0, t.size);
        };
        std::size_t absorbed = 0;
        for (auto &[g, tris] : group) {
            if (tris.size() > kSliverTris || placed[tris.front()].kind == curves::Surface::Unknown)
                continue;
            // Its neighbours across its lines: the first whose surface holds every corner of it.
            std::uint32_t into = UINT32_MAX;
            for (const std::uint32_t k : tris) {
                for (int e = 0; e < 3 && into == UINT32_MAX; ++e) {
                    const std::uint64_t a = t.tri[k * 3 + std::size_t(e)], b = t.tri[k * 3 + std::size_t((e + 1) % 3)];
                    const std::uint64_t key = a < b ? (a << 32) | b : (b << 32) | a;
                    auto it = std::lower_bound(lineTris.begin(), lineTris.end(), LineTri{key, 0});
                    for (; it != lineTris.end() && it->key == key; ++it) {
                        const std::uint32_t q = it->tri;
                        if (root(q) == g || placed[q].kind == curves::Surface::Unknown || group[root(q)].size() <= kSliverTris)
                            continue;
                        const curves::Surface &s = placed[q];
                        // Its corners and its triangles' middles: a flat face whose corners all touch a round
                        // surface (a box side cut by a cylinder) has its middle well off it.
                        bool on = true;
                        for (const std::uint32_t m : tris) {
                            vec3 mid(0.0);
                            for (int c = 0; c < 3 && on; ++c) {
                                const vec3 &v = t.pos[t.tri[m * 3 + std::size_t(c)]];
                                on = s.off(v) <= sagAt(s, v);
                                mid += v / 3.0;
                            }
                            if (!on || s.off(mid) > sagAt(s, mid)) {
                                on = false;
                                break;
                            }
                        }
                        if (on) {
                            into = q;
                            break;
                        }
                    }
                }
                if (into != UINT32_MAX)
                    break;
            }
            if (into == UINT32_MAX)
                continue;
            for (const std::uint32_t k : tris) {
                t.markFrom[k] = into;
                placed[k] = placed[into];
            }
            parent[root(g)] = root(into);
            ++absorbed;
        }
        if (absorbed)
            std::fprintf(stderr, "topology: %zu sliver face(s) joined to the face whose true surface they lie on\n", absorbed);
    }

    // Faces numbered by where they are: smallest corner, middle (to a millionth of a mm), triangle count.
    struct FaceKey {
        vec3 low{INFINITY, INFINITY, INFINITY};
        vec3 sum{0, 0, 0};
        std::size_t tris = 0;
        long long mid[3] = {0, 0, 0};
    };
    std::unordered_map<std::uint32_t, std::uint32_t> slotOfRoot;
    std::vector<FaceKey> keys;
    std::vector<std::uint32_t> slot(nt);
    for (std::size_t k = 0; k < nt; ++k) {
        const auto [it, added] = slotOfRoot.emplace(root(std::uint32_t(k)), std::uint32_t(keys.size()));
        if (added)
            keys.emplace_back();
        slot[k] = it->second;
        FaceKey &f = keys[it->second];
        for (int c = 0; c < 3; ++c) {
            const vec3 &v = t.pos[t.tri[k * 3 + std::size_t(c)]];
            if (lessAt(v, f.low))
                f.low = v;
            f.sum += v;
        }
        ++f.tris;
    }
    for (FaceKey &f : keys)
        for (int c = 0; c < 3; ++c)
            f.mid[c] = std::llround(f.sum[c] / double(3 * f.tris) * 1e6);
    std::vector<std::size_t> order(keys.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        const FaceKey &p = keys[a], &q = keys[b];
        if (p.low != q.low) return lessAt(p.low, q.low);
        for (int c = 0; c < 3; ++c)
            if (p.mid[c] != q.mid[c]) return p.mid[c] < q.mid[c];
        return p.tris < q.tris;
    });
    std::vector<std::uint32_t> faceOfSlot(keys.size());
    for (std::size_t i = 0; i < order.size(); ++i)
        faceOfSlot[order[i]] = std::uint32_t(i);
    t.face.resize(nt);
    for (std::size_t k = 0; k < nt; ++k)
        t.face[k] = faceOfSlot[slot[k]];
    t.faceCount = std::uint32_t(keys.size());

    // Lines between faces (or free), as each vertex's neighbours along them.
    std::unordered_map<std::uint64_t, std::vector<std::uint64_t>> next;
    for (std::size_t i = 0; i < lineTris.size();) {
        std::size_t j = i;
        while (j < lineTris.size() && lineTris[j].key == lineTris[i].key)
            ++j;
        if (j - i != 2 || t.face[lineTris[i].tri] != t.face[lineTris[i + 1].tri]) {
            const std::uint64_t a = lineTris[i].key >> 32, b = lineTris[i].key & 0xffffffffull;
            next[a].push_back(b);
            next[b].push_back(a);
        }
        i = j;
    }
    const auto isPoint = [&](std::uint64_t v) { return next.at(v).size() != 2; };
    for (const auto &[v, n] : next)
        if (isPoint(v))
            t.points.push_back(v);
    std::sort(t.points.begin(), t.points.end(), [&](std::uint64_t a, std::uint64_t b) { return lessAt(t.pos[a], t.pos[b]); });

    std::unordered_map<std::uint64_t, char> walked;
    const auto walk = [&](std::uint64_t from, std::uint64_t to) {
        std::vector<std::uint64_t> line{from};
        std::uint64_t prev = from, cur = to;
        walked[t.key(prev, cur)] = 1;
        while (true) {
            line.push_back(cur);
            if (isPoint(cur) || cur == from)
                break;
            const auto &n = next.at(cur);
            const std::uint64_t nxt = n[0] == prev ? n[1] : n[0];
            if (walked[t.key(cur, nxt)])
                break;
            walked[t.key(cur, nxt)] = 1;
            prev = cur;
            cur = nxt;
        }
        // Read from its smaller end; a loop from its smallest vertex toward the smaller of its two neighbours.
        if (line.front() == line.back() && line.size() > 2) {
            line.pop_back();
            std::size_t low = 0;
            for (std::size_t i = 1; i < line.size(); ++i)
                if (lessAt(t.pos[line[i]], t.pos[line[low]]))
                    low = i;
            std::rotate(line.begin(), line.begin() + std::ptrdiff_t(low), line.end());
            if (line.size() > 2 && lessAt(t.pos[line.back()], t.pos[line[1]]))
                std::reverse(line.begin() + 1, line.end());
            line.push_back(line.front());
        } else if (lessAt(t.pos[line.back()], t.pos[line.front()])) {
            std::reverse(line.begin(), line.end());
        }
        t.edges.push_back(std::move(line));
    };
    for (const std::uint64_t v : t.points)
        for (const std::uint64_t n : next.at(v))
            if (!walked[t.key(v, n)])
                walk(v, n);
    for (const auto &[v, n] : next)
        for (const std::uint64_t w : n)
            if (!walked[t.key(v, w)])
                walk(v, w);
    std::sort(t.edges.begin(), t.edges.end(), [&](const auto &p, const auto &q) {
        if (t.pos[p[0]] != t.pos[q[0]]) return lessAt(t.pos[p[0]], t.pos[q[0]]);
        if (t.pos[p[1]] != t.pos[q[1]]) return lessAt(t.pos[p[1]], t.pos[q[1]]);
        return p.size() < q.size();
    });
    const double edged = ms();
    trueCorners(t, placed);
    const double cornered = ms();
    fourSurfaceCorners(t, placed);
    std::fprintf(stderr, "topology: %zu faces, %zu edges, %zu triangles in %.1f ms (faces and edges %.1f, true corners %.1f, four-surface corners %.1f)\n",
                 placed.size(), t.edges.size(), t.tri.size() / 3, ms(), edged, cornered - edged, ms() - cornered);
    return t;
}

Mesh meshOf(const Topo &t) {
    Mesh out;
    const std::size_t nt = t.tri.size() / 3;
    for (int k = 0; k < 3; ++k) {
        out.min[k] = nt ? INFINITY : 0;
        out.max[k] = nt ? -INFINITY : 0;
    }
    out.positions.reserve(nt * 9);
    out.normals.reserve(nt * 9);
    out.indices.reserve(nt * 3);
    for (std::size_t k = 0; k < nt; ++k)
        for (int c = 0; c < 3; ++c) {
            const vec3 &v = t.pos[t.tri[k * 3 + std::size_t(c)]];
            for (int a = 0; a < 3; ++a) {
                out.positions.push_back(float(v[a]));
                out.normals.push_back(float(t.normal[k][a]));
                out.min[a] = std::min(out.min[a], float(v[a]));
                out.max[a] = std::max(out.max[a], float(v[a]));
            }
            out.indices.push_back(std::uint32_t(k * 3 + std::size_t(c)));
        }
    out.triangleFace = t.face;
    out.faceCount = t.faceCount;
    for (const auto &line : t.edges) {
        std::vector<float> e;
        e.reserve(line.size() * 3);
        const auto place = [&](std::size_t i) { return i == 0 || i + 1 == line.size() ? t.at(line[i]) : t.pos[line[i]]; };
        for (std::size_t i = 0; i < line.size(); ++i) {
            const vec3 p = place(i);
            for (int a = 0; a < 3; ++a)
                e.push_back(float(p[a]));
            if (i > 0) {
                const vec3 q = place(i - 1);
                for (int a = 0; a < 3; ++a)
                    out.edgeLines.push_back(float(q[a]));
                for (int a = 0; a < 3; ++a)
                    out.edgeLines.push_back(float(p[a]));
            }
        }
        out.edges.push_back(std::move(e));
    }
    for (const std::uint64_t v : t.points)
        for (int a = 0; a < 3; ++a)
            out.points.push_back(float(t.at(v)[a]));
    return out;
}

bool faceOutline(const Topo &t, int face, Placement &place, Profile &profile, std::string &why) {
    if (face < 0 || std::uint32_t(face) >= t.faceCount) {
        why = "there is no face " + std::to_string(face) + " (the body has " + std::to_string(t.faceCount) + ")";
        return false;
    }
    using V = manifold::vec3;
    const auto at = [&](std::size_t k, int c) -> const V & { return t.pos[t.tri[k * 3 + std::size_t(c)]]; };
    std::vector<std::size_t> mine;
    V sum(0, 0, 0), centre(0, 0, 0);
    double area = 0;
    for (std::size_t k = 0; k < t.face.size(); ++k) {
        if (t.face[k] != std::uint32_t(face))
            continue;
        mine.push_back(k);
        const V cross = la::cross(at(k, 1) - at(k, 0), at(k, 2) - at(k, 0));
        const double twice = la::length(cross);
        sum += cross;
        area += twice;
        centre += (at(k, 0) + at(k, 1) + at(k, 2)) * (twice / 3);
    }
    if (mine.empty() || area <= 0 || la::length(sum) <= 1e-12 * area) {
        why = "it has no area (" + std::to_string(mine.size()) + " triangle(s))";
        return false;
    }
    const V n = la::normalize(sum);
    centre /= area;
    const double cosLimit = std::cos(kMeshFlatDegrees * M_PI / 180), offPlane = std::max(0.02, t.size * 1e-5);
    double worstTurn = 1, worstOff = 0;
    for (const std::size_t k : mine) {
        const V cross = la::cross(at(k, 1) - at(k, 0), at(k, 2) - at(k, 0));
        const double length = la::length(cross);
        if (length > 0)
            worstTurn = std::min(worstTurn, la::dot(cross, n) / length);
        for (int c = 0; c < 3; ++c)
            worstOff = std::max(worstOff, std::abs(la::dot(at(k, c) - centre, n)));
    }
    if (worstTurn < cosLimit || worstOff > offPlane) {
        char text[200];
        std::snprintf(text, sizeof text, "it is curved: its triangles turn up to %.3g degrees from its middle (flat: %.3g at most) and lie up to %.3g mm off its plane (flat: %.3g)",
                      std::acos(std::clamp(worstTurn, -1.0, 1.0)) * 180 / M_PI, kMeshFlatDegrees, worstOff, offPlane);
        why = text;
        return false;
    }
    // The sheet: through the point of the plane nearest the model's origin, x as OpenCascade picks one for a plane
    // made from its normal alone (gp_Ax2), so a face made flat in both engines gets the same sheet.
    const V origin = n * la::dot(centre, n);
    V x;
    const double a = std::abs(n.x), b = std::abs(n.y), c = std::abs(n.z);
    if (b <= a && b <= c)
        x = a > c ? V(-n.z, 0, n.x) : V(n.z, 0, -n.x);
    else if (a <= b && a <= c)
        x = b > c ? V(0, -n.z, n.y) : V(0, n.z, -n.y);
    else
        x = a > b ? V(-n.y, n.x, 0) : V(n.y, -n.x, 0);
    x = la::normalize(x);
    const V y = la::cross(n, x);
    for (int k = 0; k < 3; ++k) {
        place.origin[k] = origin[k];
        place.x[k] = x[k];
        place.y[k] = y[k];
    }
    // Its edge: every side of its triangles with no triangle of the face across it, the way its triangle runs
    // (anticlockwise seen from outside), so the outside runs anticlockwise in the sheet and holes clockwise.
    std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> next;
    std::size_t sides = 0;
    for (const std::size_t k : mine)
        for (int c = 0; c < 3; ++c) {
            const std::uint32_t u = t.tri[k * 3 + std::size_t(c)], v = t.tri[k * 3 + std::size_t((c + 1) % 3)];
            bool inner = false;
            for (const std::size_t o : t.trianglesOn(u, v))
                if (o != k && t.face[o] == std::uint32_t(face))
                    inner = true;
            if (!inner) {
                next[u].push_back(v);
                ++sides;
            }
        }
    std::vector<std::vector<Point2>> loops;
    std::vector<double> areas;
    std::size_t walked = 0;
    for (auto &start : next) {
        while (!start.second.empty()) {
            std::vector<Point2> loop;
            double twice = 0;
            std::uint32_t u = start.first;
            for (;;) {
                auto &out = next[u];
                if (out.empty())
                    break;
                const std::uint32_t v = out.back();
                out.pop_back();
                ++walked;
                const V d = t.pos[u] - origin;
                loop.push_back({la::dot(d, x), la::dot(d, y)});
                u = v;
                if (u == start.first)
                    break;
            }
            if (u != start.first) {
                why = "its edge doesn't close: a loop of " + std::to_string(loop.size()) + " side(s) ends open";
                return false;
            }
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const Point2 &p = loop[i], &q = loop[(i + 1) % loop.size()];
                twice += p.x * q.y - q.x * p.y;
            }
            if (loop.size() >= 3) {
                loops.push_back(std::move(loop));
                areas.push_back(twice / 2);
            }
        }
    }
    if (loops.empty()) {
        why = "its edge gives no outline (" + std::to_string(sides) + " side(s))";
        return false;
    }
    const std::size_t outer = std::size_t(std::max_element(areas.begin(), areas.end()) - areas.begin());
    if (areas[outer] <= 0) {
        why = "its outline runs the wrong way round (its triangles face into the body)";
        return false;
    }
    profile = Profile{};
    profile.loops.push_back(std::move(loops[outer]));
    for (std::size_t i = 0; i < loops.size(); ++i)
        if (i != outer)
            profile.loops.push_back(std::move(loops[i]));
    (void)walked;
    return true;
}

} // namespace omamake::lite

