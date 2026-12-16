#pragma once
// Import STEP for the Lite engine (owner, 2026-11-26: "OpenCascade for reading only"). A STEP file holds exact curved
// surfaces and only a full CAD kernel reads them, so the file is read once as the Heavy engine's Import STEP reads it
// (its faces split from one surface joined), cut into triangles at the Heavy engine's own drawing steps, and handed
// back as plain triangles, each knowing its face. OpenCascade's shape and its memory are let go before this returns;
// everything after the import is the Lite engine's (Manifold). Defined in heavyengine.cpp.

#include "engine/engine.h"

#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace omamake {

struct FacedTriangles {
    std::vector<double> points;            // x, y, z each
    std::vector<std::uint64_t> corners;    // 3 a triangle, anticlockwise seen from outside
    std::vector<std::uint32_t> face;       // each triangle's face (the shape's own faces, numbered from 0)
    // Each face's exact surface as the Heavy engine names it (exactShape; Other: a spline or anything else), by face
    // number (2026-12-01: Lite's curve marks for imported and fitted solids, litecurves.h).
    std::vector<ExactSurface> surfaces;
    // Fillet corners for Lite (2026-12-11): a corner patch's own NURBS surface (spline::Patch::bytes), by face number;
    // empty for every other face.
    std::vector<std::string> splines;
};

// False, and why, if the file can't be read or holds no faces. `exact` (if given): the file's solid as the Heavy engine
// saves it (saveBody's bytes, as the Heavy engine's own Import STEP would keep it), so the Lite body keeps its exact
// geometry in the design file (owner, 2026-11-26: "we would really be saving into 'Solid' geometry that Open Cascade
// would directly know").
bool stepTriangles(const std::string &path, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage,
                   std::string *exact = nullptr);

// The same for a solid the Heavy engine saved (saveBody's bytes; owner, 2026-11-26: "Manfold can more directly
// understand true solids when opening but display in the more effience triangles"): read, cut into triangles as
// Import STEP's, each knowing its face. False, and why, if the bytes aren't such a solid.
bool exactTriangles(const std::string &bytes, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage);
// Delete Edge for Lite (2026-12-11): the Heavy engine's Delete Edge (deleteedge.h) run on an exact solid (saveBody's
// bytes), the edges nearest each point of `at` (mm) deleted; the result as exactTriangles gives it, and its saved
// bytes in `exact`. False, and why (the Heavy engine's own words); `log`: what was done.
bool deleteEdgesTriangles(const std::string &bytes, const std::vector<std::array<double, 3>> &at, FacedTriangles &out, std::string &exact,
                          std::string &why, std::string &log, const std::function<void(const char *)> &stage);

// Fillet corners for Lite (2026-12-11, owner: the corner patch OpenCascade makes, the one the Heavy engine's Fillet
// makes): a small piece of the body round one corner (`points`, `corners`: its triangles, every face flat), the
// piece's edges along each of `rounds` (a and b: two points on the edge's line, mm) rounded by OpenCascade's own Fillet
// at its radius, the result kept within the box `keep` (x0, y0, z0, x1, y1, z1) and cut into triangles as
// exactTriangles' (each knowing its face), its curves within `deflection` mm. False, and why; `log`: what was done.
struct CornerRound {
    std::array<double, 3> a{}, b{};
    double r = 0;
};
bool filletCornerTriangles(const std::vector<double> &points, const std::vector<std::uint64_t> &corners, const std::vector<CornerRound> &rounds,
                           const std::array<double, 6> &keep, double deflection, FacedTriangles &out, std::string &why, std::string &log);

// An imported mesh's source triangles (the file's own, as Import Mesh cleaned them) as a design file keeps them: the
// Heavy engine's "OMAMESH1" bytes, so a design's sources read the same in either engine. Read: false if not such bytes.
std::string meshSourceBytes(const std::vector<double> &points, const std::vector<std::uint64_t> &corners);
bool meshSourceRead(const std::string &bytes, std::vector<double> &points, std::vector<std::uint64_t> &corners);

// Fit Curved Surfaces for Lite (owner, 2026-11-26: Lite's port of Fit, through the Heavy engine as Lite's STEP export
// is): the body's triangles (x, y, z each; 3 corners a triangle) fitted as the Heavy engine fits its own (Detailed, Low
// Poly or Low Res), the fitted solid cut into triangles each knowing its face, as Import STEP's. `exact` (if given): the
// fitted solid as the Heavy engine saves it, kept with the Lite body. OpenCascade's shapes and memory are let go before
// it returns. False, and why (the Heavy engine's own words), if nothing fits or the result isn't a valid solid.
bool fitTriangles(const std::vector<double> &points, const std::vector<std::uint64_t> &corners, double share, MeshStyle style,
                  FacedTriangles &out, FitResult &result, std::string &why, const std::function<void(const char *)> &stage,
                  std::string *exact = nullptr, std::vector<FitThreadBuild> *liteBuilds = nullptr);
// `liteBuilds` (if given; owner, 2026-12-07): Fit's threads aren't cut; `out` is the plain wall and each thread's recipe
// is put here for the Lite engine to build (lite::fitThreadPiece) and join in order. No exact solid then.

// Thread's instant hole preview, one code for both engines (2026-12-11; defined in heavyengine.cpp): `shown` with each
// picked hole's wall swapped for a low poly threaded insert, made once a size (kept in `cache`, the engine's own) and
// moved into place. `sites[i]`: cut i's hole as the engine read it. False: not this way (the full preview then).
using ThreadInsertCache = std::map<std::string, std::shared_ptr<const Mesh>>;
bool threadInstantMesh(const std::vector<ThreadSite> &sites, const std::vector<ThreadCut> &cuts, const Mesh &shown, Mesh &out,
                       ThreadInsertCache &cache);

} // namespace omamake
