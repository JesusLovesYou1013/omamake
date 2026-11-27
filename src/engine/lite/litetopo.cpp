#include "engine/lite/litetopo.h"
#include "engine/lite/liteimport.h"

#include <algorithm>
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

Topo topology(const manifold::Manifold &body) {
    Topo t;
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
            if (!facetedFace.empty() && t.source[p] == t.source[q] && facetedFace[p] != UINT32_MAX) {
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
        for (std::size_t i = 0; i < line.size(); ++i) {
            const vec3 &p = t.pos[line[i]];
            for (int a = 0; a < 3; ++a)
                e.push_back(float(p[a]));
            if (i > 0) {
                const vec3 &q = t.pos[line[i - 1]];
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
            out.points.push_back(float(t.pos[v][a]));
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
