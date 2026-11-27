// Lite engine: Manifold3D (watertight triangle meshes). Fast and robust booleans;
// curves are approximated by triangles.

#include "engine/engine.h"
#include "engine/lite/litechamfer.h"
#include "engine/lite/liteexact.h"
#include "engine/lite/liteimport.h"
#include "engine/lite/litethread.h"
#include "engine/lite/litetopo.h"
#include "engine/stop.h"
#include "engine/wallclear.h"

#include <manifold/cross_section.h>
#include <manifold/manifold.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <unordered_map>
#include <utility>

namespace omamake {
namespace {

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

// An imported mesh's triangles as the file had them (Import Mesh's cleaning done): what Fit Curved Surfaces fits.
struct LiteSource {
    std::vector<double> points;            // x, y, z each
    std::vector<std::uint64_t> corners;    // 3 a triangle
};

class LiteEngine final : public GeometryEngine {
public:
    std::string name() const override { return "Lite (Manifold3D)"; }

    BodyId box(double x, double y, double z) override {
        return keep(manifold::Manifold::Cube({x, y, z}, false));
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
        return keep(manifold::Manifold::Extrude(section.ToPolygons(), height));
    }

    BodyId extrudeOn(const Profile &profile, const Placement &place, double from, double to, double taper) override {
        if (std::abs(taper) > 1e-9)
            return 0;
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
        manifold::Manifold prism = manifold::Manifold::Extrude(section.ToPolygons(), to - from).Translate({0, 0, from});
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
        for (const auto &loop : profile.loops) {
            manifold::SimplePolygon polygon;
            for (const auto &p : loop) {
                const manifold::vec3 q = o + x * p.x + y * p.y - at;
                const double r = manifold::la::dot(q, u);
                if (r < -1e-6) {
                    m_why = "the profile crosses the axis";
                    return 0;
                }
                polygon.push_back({std::max(r, 0.0), manifold::la::dot(q, d)});
            }
            polygons.push_back(std::move(polygon));
        }
        const manifold::CrossSection section(polygons, manifold::CrossSection::FillRule::EvenOdd);
        if (section.IsEmpty()) {
            m_why = "the profile has no area";
            return 0;
        }
        const manifold::Manifold turned = manifold::Manifold::Revolve(section.ToPolygons(), kLiteCircleSides, span);
        if (turned.IsEmpty() || turned.Status() != manifold::Manifold::Error::NoError) {
            m_why = "the profile couldn't be turned into a solid";
            return 0;
        }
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

    double volume(BodyId body) const override { return m_bodies.at(body).Volume(); }

    // As the Heavy engine's (biggest first, empty when it's one): a cut that leaves pieces apart makes each a body
    // of its own, as Fusion does. Without it Lite kept them one body, so a design made in Heavy (or Fusion) had more
    // bodies than Lite rebuilt, and its open-time rebuild stopped there (2026-11-26). Decompose keeps each triangle's
    // face numbers, so the pieces' faces are the body's own.
    std::vector<BodyId> pieces(BodyId body) override {
        std::vector<manifold::Manifold> found = m_bodies.at(body).Decompose();
        if (found.size() < 2)
            return {};
        std::vector<std::pair<double, std::size_t>> order;
        for (std::size_t i = 0; i < found.size(); ++i)
            order.push_back({std::abs(found[i].Volume()), i});
        std::stable_sort(order.begin(), order.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        std::vector<BodyId> out;
        for (const auto &[volume, i] : order)
            out.push_back(keep(std::move(found[i])));
        std::fprintf(stderr, "lite: body %llu is %zu separate solids, each now a body of its own\n", (unsigned long long)body, out.size());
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
    BodyId pushFace(BodyId, int, const Placement &, double, std::string &why) override {
        // The same outcome in Lite: the face's outline pushed and joined or cut (faces lying flat on each other are
        // one face again), so the person reads why, not that something went wrong.
        why = "the Lite engine builds it from the face's outline";
        return 0;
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
                std::string &why) const override {
        std::lock_guard<std::mutex> hold(m_copyLock);
        const bool ok = exactShadow(bodies, face, plane, loops, why);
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
    bool reach(BodyId, char, int, const double *, const double *, double &) const override { return false; }

    BodyId combine(BodyId a, const std::vector<BodyId> &tools, Combine op, double fuzzy) override {
        (void)fuzzy;   // the mesh engine has no fuzzy Booleans
        if (tools.empty())
            return 0;
        manifold::Manifold result = m_bodies.at(a);
        for (const BodyId b : tools) {
            const auto &second = m_bodies.at(b);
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
    const manifold::Manifold &solidOf(BodyId body) const { return m_bodies.at(body); }
    std::string exactOf(BodyId body) const override {
        const auto found = m_exact.find(body);
        return found == m_exact.end() ? std::string() : *found->second;
    }

    BodyId importMesh(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) override {
        stage("Reading the file");
        FacedTriangles triangles;
        if (!lite::readMeshFile(path, triangles, why))
            return 0;
        // The file's own triangles, in its order, kept with the body as the Heavy engine keeps them (m_imported):
        // Fit Curved Surfaces works from them, as Manifold's body holds them in an order of its own and Fit's result
        // depends on the order (2026-11-26: roundedBox2-high_res, 3 cylinders from the file's order, none from
        // Manifold's, 1 shuffled).
        auto source = std::make_shared<const LiteSource>(LiteSource{triangles.points, triangles.corners});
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
        if (!fitTriangles(points, corners, share, style, fitted, result, why, stage, &exact))
            return 0;
        points = {};
        corners = {};
        stage("Building the solid");
        manifold::Manifold made = lite::facedBody(std::move(fitted), why);
        if (made.IsEmpty()) {
            std::fprintf(stderr, "lite: Fit Curved Surfaces: the fitted solid's triangles made no Lite body: %s\n", why.c_str());
            return 0;
        }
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
        if (three) {
            if (bytes.size() < afterGroups + groups)
                return 0;
            faceted = bytes.substr(afterGroups, groups);
            const bool any = faceted.find('\1') != std::string::npos;
            if (bytes.size() != afterGroups + groups + (any ? triangles * sizeof(std::uint32_t) : 0))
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
        if (two && (groups > 1 || !faceOf.empty())) {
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

    // Thread (owner, 2026-11-25): Manifold only (litethread.cpp), the same thread as the Heavy engine's. Its
    // preview is the default: the threaded body made and drawn (as fast as Lite's own Booleans).
    bool threadSite(BodyId body, int face, bool fromEnd, ThreadSite &site) const override {
        const auto it = m_bodies.find(body);
        if (it == m_bodies.end())
            return false;
        std::string why;
        return lite::threadSite(it->second, mesh(body), face, fromEnd, site, why);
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
        manifold::Manifold made = lite::thread(it->second, mesh(body), cuts, why);
        if (made.NumTri() == 0)
            return 0;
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
                if (it->first == body) {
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
                     std::string &why) const {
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
        return m_heavy->shadow(ids, own, plane, loops, why);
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
    struct RoundFace {
        enum Kind { Cylinder, Sphere, Torus } kind = Cylinder;
        manifold::vec3 c, d;          // a point on the axis (a sphere's centre, a torus's middle), the axis
        double r = 0, R = 0;          // cylinder/sphere radius; torus: tube radius r round a circle of radius R
        double h0 = 0, h1 = 0;        // cylinder: its extent along d from c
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
    std::vector<RoundFace> roundFaces(const lite::Topo &topo, int only, double eps, double most) const {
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
        for (const auto &tris : byFace) {
            if (tris.size() < 2)
                continue;
            std::vector<std::uint32_t> corners;
            for (const std::size_t k : tris)
                for (int c = 0; c < 3; ++c)
                    corners.push_back(topo.tri[k * 3 + std::size_t(c)]);
            std::sort(corners.begin(), corners.end());
            corners.erase(std::unique(corners.begin(), corners.end()), corners.end());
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
            const auto off = [&](const manifold::vec3 &p) {
                const manifold::vec3 q = p - f.c;
                if (f.kind == RoundFace::Sphere)
                    return std::abs(manifold::la::length(q) - f.r);
                const double h = manifold::la::dot(q, f.d), rho = manifold::la::length(q - f.d * h);
                if (f.kind == RoundFace::Cylinder)
                    return std::abs(rho - f.r);
                return std::abs(std::hypot(rho - f.R, h) - f.r);
            };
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
            outline = manifold::CrossSection(triangles, manifold::CrossSection::FillRule::Positive).ToPolygons();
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
            // lie on (each once: its top and bottom rim are one circle), as the Heavy engine draws it (2026-11-27);
            // anything else Project draws from the triangles.
            if (face >= 0) {
                const auto topo = topoOf(bodies.front());
                std::vector<FlatPiece> round;
                for (const auto &chain : topo->edges) {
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
                    for (const FlatPiece &f : lite::flatPieces(std::move(flat), chain.size() > 2 && chain.front() == chain.back(), eps, 4 * size)) {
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
                if (!round.empty()) {
                    for (const FlatPiece &f : round)
                        loops.push_back({f});
                    std::fprintf(stderr, "lite: Project from Lite's own corners: one face seen edge on, %zu circles and arcs from its edges\n",
                                 round.size());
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
        for (const BodyId b : bodies) {
            if (!m_bodies.count(b))
                continue;
            const auto topo = topoOf(b);
            for (const auto &chain : topo->edges) {
                std::vector<Point2> flat;
                for (const std::uint64_t v : chain) {
                    const manifold::vec3 p = sheet * manifold::vec4(topo->pos[v], 1);
                    flat.push_back({p.x, p.y});
                }
                closed.push_back(chain.size() > 2 && chain.front() == chain.back());
                edges.push_back(std::move(flat));
            }
        }
        // The round faces' own outlines, exact (2026-11-27): a sphere's or a cylinder's side seen from anywhere has
        // its outline on no edge.
        std::vector<lite::Outline> outlines;
        std::size_t roundCount = 0;
        for (const BodyId b : bodies) {
            if (!m_bodies.count(b) || (face >= 0 && b != bodies.front()))
                continue;
            for (const RoundFace &f : roundFaces(*topoOf(b), face, eps, 4 * size)) {
                outlinesOf(f, sheet, tol, outlines);
                ++roundCount;
            }
        }
        int free = 0;
        loops = lite::snapLoops(rings, edges, closed, eps, tol, 4 * size, &free, outlines);
        std::size_t pieces = 0;
        for (const auto &l : loops)
            pieces += l.size();
        std::fprintf(stderr, "lite: Project from Lite's own corners: %s, %zu outlines, %zu pieces, %zu round faces read, %d runs along no edge or outline, %.3f s\n",
                     face < 0 ? "the whole model" : "one face", loops.size(), pieces, roundCount, free,
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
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
            f.a = flat(topo->points[std::size_t(index)]);
            pieces.push_back(f);
            return true;
        }
        if (index < 0 || std::size_t(index) >= topo->edges.size()) {
            why = "that edge is gone";
            return false;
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

    std::unordered_map<BodyId, manifold::Manifold> m_bodies;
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
    mutable std::vector<std::pair<BodyId, std::shared_ptr<const lite::Topo>>> m_topo;   // newest first
    BodyId m_lastId = 0;
    // Project's exact solids (exactCopy): the Heavy engine that reads them, made at the first and let go with the last.
    mutable std::mutex m_copyLock;
    mutable std::unique_ptr<GeometryEngine> m_heavy;
    mutable std::vector<std::shared_ptr<const ExactCopy>> m_copies;   // newest first
};

Mesh LiteEngine::mesh(BodyId body) const {
    const auto found = m_bodies.find(body);
    if (found == m_bodies.end())   // a body this engine doesn't have: nothing to draw (never a closed app)
        return {};
    return lite::meshOf(*topoOf(body));
}

} // namespace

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
