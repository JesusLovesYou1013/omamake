#pragma once

// Mesh to solid (owner, 2026-10-30): triangles become a real solid, true flats one face each, and
// on request facets standing in for a round surface become that surface. Heavy engine only.

#include <TopoDS_Shape.hxx>

#include <array>
#include <functional>
#include <string>
#include <vector>

namespace meshsolid {

struct Mesh {
    std::vector<std::array<double, 3>> points;
    std::vector<std::array<int, 3>> triangles;    // each anticlockwise from outside
};

using Stage = std::function<void(const char *)>;

// STL (binary or text) or OBJ, points joined. Empty, with why, if it can't be read.
Mesh read(const std::string &path, std::string &why);

// Triangles of a shape's drawing mesh, points joined by position.
Mesh fromShape(const TopoDS_Shape &shape);

// What the person said the mesh is, asked on Import Mesh (owner, 2026-11-10, round 4: "faceted holes
// and corners are almost never intended, so ask"). Detailed: as before. LowPoly: the facets are the
// look; neighbours within kLowPolyDegrees of one another are joined into one flat and flattened onto
// it, and nothing is fitted to curves. LowRes: a coarse export of a smooth part; Fit takes a curve
// from as few as kLowResFewest triangles (2 facets), so a pocket corner cut into 2-3 facets is one.
enum class Style { Detailed, LowPoly, LowRes };
constexpr double kLowPolyDegrees = 3.0;     // Detailed joins under 1 degree
constexpr int kLowResFewest = 4;            // Detailed needs 6 to start a curve and 8 to keep it
constexpr int kLowResFewestAround = 10;     // Low Res: a whole round (hole, boss) with fewer facets round it stays facets
constexpr double kLowResWidth = 1.6;        // Low Res: a round's facets are within this of one another's width
// GB-092 (owner, 2026-11-17): a piece of an STL sharing no triangle side with the rest and smaller than this
// across (its box's diagonal) is floating debris and is dropped on reading. Nothing joined to the model is touched.
constexpr double kDetachedSpeck = 0.02;     // mm

// A solid (a shell if the mesh has open edges), each flat area one face.
TopoDS_Shape solid(const Mesh &mesh, const Stage &stage, Style style = Style::Detailed);

// Import Mesh's flat faces exactly as solid() lays them out before it builds them (2026-12-04, owner: both engines
// identical in every tool; the Lite engine builds its body from this): each piece's flat areas (flatAreas), its points
// put on their faces' planes (snapToSurfaces), and a flat that pinches at a point split into its triangles on that
// plane (as build() finds it). No shapes are made; plain arithmetic only.
struct FlatLayout {
    Mesh mesh;                                   // each piece's points on their planes, corners where build() puts them; its triangles as given
    std::vector<int> face;                       // each triangle's face, numbered from 0
    std::vector<std::array<double, 6>> planes;   // each face's plane: a point on it, then its normal out of the body
};
FlatLayout flatLayout(const Mesh &mesh);

// A thread Fit found and built (owner, 2026-12-05: Fit tags it with the closest standard, its shape stays as fitted).
struct FitThread {
    std::array<double, 3> at{}, along{};    // the axis: where the thread starts, and the way it runs (unit)
    double length = 0;                      // mm along the axis from `at`
    double lead = 0;                        // mm per turn, always positive; `left` for a left-hand thread
    bool left = false;
    double major = 0, minor = 0;            // mm, on the diameter, as fitted
    bool internal = false;                  // in a hole (the solid outside it)
    int starts = 1;
    double taper = 0;                       // on the diameter per mm along; 0 straight
    int faces = 0;                          // the faces across its outline
};

// A thread Fit found, for the engine to cut again with the Thread tool (owner, 2026-12-06: "no remnants of the old
// shaft or hole", the new thread "precisely where the old mesh's geometry was"): Fit makes its wall plain at `radius`,
// and the thread's own grooves are cut back into it, a groove's middle through `anchor`.
struct FitRebuild {
    std::array<double, 3> at{}, along{};    // the thread's axis, as found (heights below are along it from `at`)
    double radius = 0;                      // the plain wall: a shaft's crest, a hole's drilled size
    double root = 0;                        // the groove's floor
    bool internal = false;
    std::vector<std::array<double, 2>> profile;   // the groove (air) as measured: x from the axis, y along `along` from its middle
    double pitch = 0;                       // mm, one start's
    int starts = 1;
    bool left = false;
    std::array<double, 3> anchor{};         // a point on a groove's middle line
    double low = 0, high = 0;               // the wall's ends (taken out: built again exact between them)
    bool footLow = true;                    // a shaft: it stands on the part at `low` (free at `high`)
    bool blind = false;                     // a hole: closed by a flat floor at one end (`low` or `high`, as floorLow)
    bool floorLow = false;
    double sinkSlope[2] = {0, 0};           // a hole: a countersink at that end, its rise along the axis per mm of radius (0: none)
    double neckRadius[2] = {0, 0}, neckWidth[2] = {0, 0};   // a shaft: a run-out neck at that end (narrower than the root), its radius and length (0: none)
    double deepLow = 0, deepHigh = 0;       // where the grooves run full depth
    double grooveLow = 0, grooveHigh = 0;   // where any groove runs (a thread stopping square inside its wall: both near deep*)
    double endRadius[2] = {0, 0};           // a shaft: the wall's radius at its low and high end (below `radius`: chamfered)
    double joinSize[2] = {0, 0};            // a shaft: a bevel at that end reaching this far past the crest
    // A hole: at each end (low, high), its outline where the teeth are cut away (a mouth's chamfer, a counterbore, the
    // cone a thread fades into), as measured: (height, radius) from that end in to where the crest runs whole.
    std::vector<std::array<double, 2>> trim[2];
    // A hole: that end stands on a shoulder (the hole goes on narrower past it, closer to the axis than the crest): no
    // air past it.
    bool shoulder[2] = {false, false};
    // A hole: the stretch its teeth stand in (wall points clear of the root by a tenth of the depth); inside the wall
    // when they start or stop short of an end, the bore at the root past them.
    double teethLow = 0, teethHigh = 0;
    // Where the thread stops at its low and high end when that's not its trim (hammer test 2026-12-07: a tooth cut off
    // square, ramped or faded a part of a turn short of the mouth): stopKind 1 its groove stops (solid past it), 2 its
    // tooth stops (air past it); stopAt that groove's or tooth's middle, along the axis, where a square stop holds as
    // much as the mesh's own end. Single-start threads only.
    int stopKind[2] = {0, 0};
    double stopAt[2] = {0, 0};
    // A tooth tapering out to its stop (owner, 2026-12-09): its tip moving evenly from the crest to the groove's floor
    // over this far along the axis (its middle's rise), ending at stopAt (where it has gone); 0: square.
    double stopFade[2] = {0, 0};
    // Its grooves run full depth into that end's flat and are cut off by it (owner, 2026-12-09, capflexium: a blind
    // hole's grooves ran into its floor; stopped a quarter pitch short, the last groove ended a fifth of a turn early).
    bool grooveTrimmed[2] = {false, false};
    int thread = -1;                        // its FitThread in the report
};

struct FitReport {
    std::vector<FitThread> threads;
    std::vector<FitRebuild> rebuild;        // threads made plain, to be cut again (fit(): none if `rebuild` is off)
    int cylinders = 0, cones = 0, spheres = 0;
    int bowls = 0;              // smooth caps of second degree (a paraboloid dome), one face each
    int facetsLeft = 0;         // triangles no round surface fitted
    double worstMm = 0;         // the furthest a point of the mesh ended up from its surface
    bool thinKept = false;      // fitted with thin faces kept (fitMesh noThin false): fit() needn't try that again
};

// Fit Curved Surfaces: facets that follow a cylinder, cone or sphere to within `share` of its
// radius become that surface; everything else stays as it is. Null if nothing could be built.
// `rebuild`: threads found are made plain and listed in report.rebuild for the engine to cut (false: built as fitted).
TopoDS_Shape fit(const Mesh &mesh, double share, const Stage &stage, FitReport &report, Style style = Style::Detailed,
                 bool rebuild = false);

} // namespace meshsolid
