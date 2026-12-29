#pragma once

// The one door between OmaMake and a geometry engine.
//
// The UI, the document and every plugin talk only to GeometryEngine. An engine
// (Lite = Manifold3D triangles, Heavy = OpenCascade exact surfaces, or any later
// one) is a drop-in replacement: implement this class, nothing else changes.
// Every function here gets an entry in ENGINE-HANDOFF.md.
//
// Units: millimetres everywhere inside the engine. Inches are a display matter.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace omamake {

using BodyId = std::uint64_t;   // 0 = no body

struct Point2 {
    double x = 0;
    double y = 0;
};

// A closed outline; the first loop is the outside, any further loops are holes.
struct Profile {
    std::vector<std::vector<Point2>> loops;
    // Optional, per loop and per point: the centre of the circle the step from that point to the next
    // lies on, NaN when it's straight. Lets an engine build true arcs instead of many short flats.
    std::vector<std::vector<Point2>> centres;
    // Optional, alongside centres: that circle's radius (NaN when straight). Without it an engine had only the
    // step's ends to go by, and an end where the outline crossed the arc lies on a drawn step, a hair inside the
    // circle (2026-12-01: a projected thread's root arc came out r 10.7178 for 10.7217, its corner 0.002 mm off).
    std::vector<std::vector<double>> radii;
    // Optional: the sketch's other curves exactly (splines, ellipses, conics), and per loop and per
    // step which of them it lies on (-1: none) and where along it its two ends are. Lets an engine
    // build each curve as one smooth edge instead of the many short flats it was drawn with.
    struct Curve {
        // A (rational) B-spline, or an ellipse: centre, the end of its long axis, its short radius.
        bool ellipse = false;
        int degree = 3;
        std::vector<Point2> poles;
        std::vector<double> weights;   // empty: all 1
        std::vector<double> knots;
        std::vector<int> mults;
        Point2 centre, major;
        double minor = 0;
        // A step's "along" is its place among the sketch's samples of the curve (sample k = k, a
        // point part way between two samples a fraction); the curve's parameter is shift + scale * along.
        double shift = 0, scale = 1;
    };
    std::vector<Curve> curves;
    std::vector<std::vector<int>> onCurve;
    std::vector<std::vector<std::pair<double, double>>> along;
};

enum class Combine { Join, Cut, Intersect };

// One of a body's edges seen straight down on a sketch, at full precision: a line, or a circle or arc
// lying parallel to the sketch. Project draws these instead of what it traced off the drawing mesh.
struct FlatCurve {
    bool round = false;     // a circle or an arc of one
    bool whole = false;     // a whole circle (a == b)
    Point2 a, b;            // its ends
    Point2 c;               // round: the centre
    double r = 0;           // round: the radius
};

// Project, exactly (owner, 2026-11-06: "the resulting profile that is projected precisely matches every
// single geometric detail"): one piece of what the model throws on a sketch, taken from the model's own
// edges and surfaces, never from the drawing mesh.
struct FlatPiece {
    enum Kind { Point, Line, Arc, Circle, Ellipse, Spline } kind = Line;
    Point2 a, b;                // Point: a. Line: its ends. Arc: from a round to b counter-clockwise.
                                // Circle: a on its rim. Spline: its ends (its first and last pole).
    Point2 c;                   // Arc, Circle, Ellipse: the centre
    Point2 major, minor;        // Ellipse: the end of its long axis, the end of its short axis
    std::vector<Point2> poles;  // Spline: a clamped cubic B-spline on uniform knots (a sketch's
                                // Control Point Spline), within kProjectFit of the true curve
};
// How close a projected curve that is no line, circle or whole ellipse is drawn to the true one, in mm.
constexpr double kProjectFit = 1e-5;
// Slivers (withoutSlivers): narrower than the sketch's join distance (profiles::find's `touching`); faces under
// 0.000001 mm2 (what a cut already folds away, GB-094); pieces under 0.000000001 mm3 (a 0.001 mm cube).
constexpr double kSliverWidth = 1e-4;     // mm
constexpr double kSliverArea = 1e-6;      // mm2
constexpr double kSliverVolume = 1e-9;    // mm3

// A flat sheet in space: a profile's (u, v) points sit at origin + u*x + v*y; the normal is x cross y.
struct Placement {
    double origin[3] = {0, 0, 0};
    double x[3] = {1, 0, 0};
    double y[3] = {0, 1, 0};
};

// Ready-to-draw triangles plus the outline edges a CAD view shows, plus the
// topology a user hovers and selects: faces, edges and corner points.
struct Mesh {
    std::vector<float> positions;        // x,y,z per vertex
    std::vector<float> normals;          // x,y,z per vertex
    std::vector<std::uint32_t> indices;  // 3 per triangle
    std::vector<float> edgeLines;        // x,y,z,x,y,z per outline edge
    float min[3] = {0, 0, 0};
    float max[3] = {0, 0, 0};

    std::uint32_t faceCount = 0;
    std::vector<std::uint32_t> triangleFace;   // which face each triangle belongs to
    std::vector<std::vector<float>> edges;     // each edge as a polyline: x,y,z,x,y,z,...
    std::vector<float> points;                 // x,y,z per corner point (where edges meet)
    // TrueCurve debug tint (OMAMAKE_DEBUG_CURVES, Lite only; empty otherwise): per triangle 1 flat, 2 a true curve,
    // 3 unknown, 0 not marked.
    std::vector<std::uint8_t> curveTint;
};

// What Fit Curved Surfaces did.
// What a mesh is, asked on Import Mesh (owner, 2026-11-10): an ordinary detailed one, a Low Poly
// styled one (its facets are the look), or a smooth part exported at a low resolution (a coarse mesh).
enum class MeshStyle { Detailed, LowPoly, LowRes };

// A thread Fit Curved Surfaces found and built (owner, 2026-12-05): measured as fitted; the Document tags it with the
// closest standard (Threads.js closestTo) and the Thread tool changes it. Both engines' Fit report the same ones.
struct FitThread {
    double at[3] = {0, 0, 0}, along[3] = {0, 0, 1};   // the axis: where the thread starts, the way it runs (unit)
    double length = 0;                                // mm along the axis
    double lead = 0;                                  // mm per turn
    bool left = false;
    double major = 0, minor = 0;                      // mm, on the diameter
    bool internal = false;                            // in a hole
    int starts = 1;
    double taper = 0;                                 // on the diameter per mm along
    // Built again by the Thread tool (owner, 2026-12-06): what it was built with, so clicking it opens the Thread
    // tool on it with these. `at` is then the tip (a shaft) or the mouth (a hole), `along` running in from it.
    bool rebuilt = false;
    double wall = 0;                                  // the plain wall's radius: a shaft's crest, a hole's drilled size
    double teeth = 0;                                 // a hole: out to its thread's root (the plain fill reaches this)
    double from = 0, to = 0;                          // the thread along the wall, mm from `at` (to 0: to the end)
    bool chamfer = false;                             // a shaft: its tip chamfered, `chamferSize` along
    double chamferSize = 0;
    int headJoin = 0;                                 // a shaft's foot: 1 a bevel `joinSize` out, 2 a run-out groove
    double joinSize = 0, runoutDepth = 0, runoutWidth = 0;
    double sinkRadius = 0, sinkSlope = 0;             // a hole: a countersink at its mouth, its radius there, rise per mm
    bool blind = false;                               // a hole closed by a floor at its far end
    // A hole (2026-12-08): a plain bore from the mouth (under any countersink) down to `from`, wider than the hole (a
    // thread relief, as the Thread tool's clearance bore; 0: none); its far end on a shoulder (the hole goes on
    // narrower past it).
    double clearRadius = 0;
    bool shoulder = false;
    // The groove as Fit measured it (2026-12-08, owner: Fit cuts its threads the way a Timeline edit does, one route in
    // both engines): x from the axis, y along `along`, a groove's middle at y 0, running through `anchor`; the grooves
    // cut right up to that closed end (0: at `at`, 1: the far one) as the mesh's were.
    std::vector<Point2> profile;
    double anchor[3] = {0, 0, 0};
    bool reachEnd[2] = {false, false};
    // Where its tooth stops part way round, as the mesh's did (owner, 2026-12-09, capflexium: the first tooth ended
    // square at one place round the hole; cut off by a flat ledge instead it thinned out over a third of a turn more):
    // up to two, each a point on the axis level with the tooth's middle there and the way out to it. The Thread tool's
    // cut ends the tooth there (ThreadCut::stops), shafts and holes alike.
    int toothStops = 0;
    double stopFade[2] = {0, 0};   // each stop's taper before it, radians round (ThreadCut::stopFade)
    double stopAxis[2][3] = {{0, 0, 0}, {0, 0, 0}}, stopOut[2][3] = {{1, 0, 0}, {1, 0, 0}};
};

// Fit's last check, the same in both engines (owner, 2026-12-08: "fit curves being dropped quietly"): the fitted
// solid holds what the mesh held, to within 3 % (a test shaft came out 28-41 % short, its head thrown away, and Fit
// said nothing). False, with why said in words, when it doesn't; the caller logs it and changes nothing.
inline bool fitVolumeHolds(double meshVolume, double madeVolume, std::string &why) {
    const double off = meshVolume > 0 ? (madeVolume - meshVolume) / meshVolume : 1;
    if (std::abs(off) <= 0.03)
        return true;
    char text[256];
    std::snprintf(text, sizeof text, "The fitted solid came out %.1f %% %s than the mesh (%.2f mm3 against %.2f); nothing was changed.",
                  std::abs(off) * 100, off < 0 ? "smaller" : "bigger", madeVolume, meshVolume);
    why = text;
    return false;
}

// A closed mesh's volume: its triangles' signed volumes from the origin, added up (points x, y, z in a row).
inline double meshVolume(const double *points, const std::uint64_t *corners, std::size_t triangles) {
    double v = 0;
    for (std::size_t t = 0; t < triangles; ++t) {
        const double *a = points + 3 * corners[3 * t], *b = points + 3 * corners[3 * t + 1], *c = points + 3 * corners[3 * t + 2];
        v += a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
    }
    return std::abs(v) / 6;
}

struct FitResult {
    std::vector<FitThread> threads;
    int cylinders = 0, cones = 0, spheres = 0;
    int bowls = 0;              // smooth caps of second degree (a paraboloid dome), one face each
    int trianglesLeft = 0;      // of the source triangles, those still flat facets
    double worstMm = 0;         // the furthest a source point ended up from its surface
    // Asked (2026-12-08): the threads found left plain (their walls as Fit made them, each FitThread saying how to cut
    // it), for OmaMake to cut with the Thread tool as a Timeline edit does; the volume check is then OmaMake's, against
    // `meshVolume` (the mesh's own, given back).
    bool threadsLater = false;
    double meshVolume = 0;
};

// Model Chamfer and Model Fillet (one pipeline, GB-051): one edge to chamfer or round, as its selection set gives it.
struct ChamferEdge {
    int edge = -1;          // numbered as in the body's mesh
    int set = 0;            // its selection set: d1 is measured on the face most of the set's edges share
    int kind = 0;           // chamfer: 0 Equal Distance, 1 Two Distances, 2 Distance and Angle; fillet: 3 radius d1, 4 chord length d1
    double d1 = 1, d2 = 1;  // mm
    double angle = 45;      // degrees, between the bevel and d1's face
    bool flip = false;      // d1 (and the angle) on the other face
    double at = 0.5;        // chamferSections only: where along the edge, 0 its start to 1 its end
    int point = -1;         // GB-053: a corner (point) instead of an edge, numbered as in the body's mesh points;
                            // chamfer: a flat across the point's equal-angle axis d1 in, fillet: a round of radius
                            // d1 (chord: d1 the diameter of the circle it touches the faces in)
};
enum class ChamferCorner { Chamfer, Miter, Blend };
// Thread (Hole/Thread phase 2, owner 2026-11-20): a round face of a body (a hole or a shaft) as a thread sees it.
// Its axis runs from its START end (axisPoint) into the face (axisDir): the start is the open end (a hole's mouth,
// a shaft's free end); with both ends open the face's own first end, with `fromEnd` the other one.
struct ThreadSite {
    bool internal = false;          // a hole (the face looks in at its axis); false: a shaft
    double axisPoint[3] = {0, 0, 0}, axisDir[3] = {0, 0, 1};
    double seamDir[3] = {1, 0, 0};  // where the face's own seam is (its angle 0), square to the axis
    double radius = 0;              // mm
    double length = 0;              // along the axis, start to end (mm)
    bool openStart = false, openEnd = false;   // open air just past that end, beside the wall
};
// One thread cut into a round face. The thread's shape is `profile`: the solid to take away, as a closed outline
// in the half plane through the axis, x the distance from the axis, y along the axis (mm), one pitch of it at
// the thread's start; swept along a right-hand (or left-hand) helix of lead pitch * starts, from `from` to `to`
// along the axis (mm from the start end), each start one pitch further. First the face is made `radiusTo` (0:
// as it is); a hole gets a bore of `boreRadius` from its mouth to `from` (0: none): the clearance bore or a
// counterbore, or with `boreTopRadius` a countersink, a cone from that radius at the mouth to `boreRadius` at `from`
// (owner, 2026-11-21).
struct ThreadCut {
    int face = -1;
    bool fromEnd = false;
    double radiusTo = 0;
    std::vector<Point2> profile;
    double pitch = 1;
    int starts = 1;
    bool leftHand = false;
    double from = 0, to = 0;
    double boreRadius = 0;
    double boreTopRadius = 0;   // > 0: the bore is a countersink cone
    // Where the counterbore / countersink ends (owner, 2026-11-21: Start of thread is the thread's own start, from the
    // head's floor): the head (`boreRadius`, `boreTopRadius` as above) runs from the mouth to `headTo`, then a clearance
    // bore of `clearRadius` (0: none, plain drilled hole) on down to `from`. 0: as before, the head runs to `from`.
    double headTo = 0;
    double clearRadius = 0;
    double headEnd() const { return headTo > 0 ? std::min(headTo, from) : from; }
    // CNC (owner, 2026-12-10, as Fusion's cosmetic thread): nothing modelled. No grooves; a hole is drilled to
    // `radiusTo` (the tap drill) from its mouth down to the thread's end, `to` (0: all the way), and keeps its own size
    // past it; a shaft is turned to `radiusTo` (its major). Heads, Bore Clearance and a shaft's ends as for a modelled one.
    bool modeled = true;
    // The thread starts on the floor of a bore wider than it (only air above): the head reaching `from`, or the
    // clearance bore under it.
    bool boredToStart() const { return boreRadius > 0 && from > 1e-7 && (headEnd() >= from - 1e-7 || clearRadius > 0); }
    // A shaft's Start end chamfered at 45 degrees, from the thread's root (the profile's smallest radius) at the end
    // face out past the thread's outside, so the thread runs out onto it (owner, 2026-11-21). Open Start only.
    bool chamfer = false;
    // A shaft's ends (owner, 2026-11-21, second round; `ends` set by specs from then, older files as they were):
    // each open end the thread runs out to chamfered 45 degrees, `chamferSize` along the shaft (0: from the thread's
    // root); an end the thread runs up to a head (the body wider there) joined by `headJoin` 1, a 45 degree bevel
    // of metal added in the corner, `joinSize` out past the thread's outside, or 2, a runout groove cut into the shaft
    // beside the head, `runoutDepth` below the thread's root, `runoutWidth` along the shaft; a thread stopping short
    // of a head fades out over its last turn.
    bool ends = false;
    double chamferSize = 0;
    int headJoin = 0;
    double joinSize = 0, runoutDepth = 0, runoutWidth = 0;
    // Fit's threads cut again (owner, 2026-12-06): a groove's middle (the profile's y 0) runs through `anchor`, so the
    // thread sits exactly where the mesh's was. Off: the helix starts where the Thread tool always starts it.
    bool anchored = false;
    double anchor[3] = {0, 0, 0};
    // Fit's threads (2026-12-07, a Thingiverse spool screw): the grooves run right up to this closed end (start, end),
    // as the mesh's did, where the Thread tool stops them a quarter pitch short.
    bool reachEnd[2] = {false, false};
    // A tooth that stops part way round (Fit's threads, 2026-12-07, hammer test: a spool screw's; the Thread tool's
    // lowered Start in a hole, owner 2026-12-10): it stops at its start ([0], low along the axis) or end ([1]), the
    // groove's floor all round past it; `stopTurn` radians round from the site's seam, where the tooth's middle is
    // `stopAt` along the axis from its point (on the turn nearest it). Holes and shafts; single start only.
    bool stops[2] = {false, false};
    double stopAt[2] = {0, 0}, stopTurn[2] = {0, 0};
    // The stop placed by height alone (the Thread tool's Start, owner 2026-12-10): the tooth's middle exactly `stopAt`
    // along, at whatever angle the helix is there (`stopTurn` unused). Off: Fit's, at `stopTurn` (the mesh's angle).
    bool stopAtHeight[2] = {false, false};
    // Its tooth tapering out to that stop (owner, 2026-12-09: the WHOLE tooth shrinking, flanks and crest closing in
    // together to a point on the groove's floor at its middle, as nearly every made thread ends): over `stopFade`
    // radians before the stop. 0: it stops square. Both engines shrink the same outline (threadTooth).
    double stopFade[2] = {0, 0};
    // Extending's tooth ends (the Thread tool's Extending holes, owner 2026-12-10: "the 2 side faces and its crest taper
    // down to a point" wherever the tooth ends, never cut off by a plane into a long thin sliver): both stops set from
    // the site by threadTaperEnds, each tapering over `stopFade`. Single start, holes only.
    bool taperEnds = false;
    // Fit's threads: the site as Fit read it (its plain wall in halves the Thread tool's picks wouldn't take).
    bool siteGiven = false;
    ThreadSite site;
};
// A thread's tooth, the same in both engines (ThreadCut::stops, stopFade): from one groove's floor's far end up its
// flank, along the crest (the bore's or turned size, `radius`) and down the next groove's flank to that one's floor,
// in the profile's own terms (x out from the axis, y along it); `floor` the grooves' floor (a hole's farthest out, a
// shaft's nearest in), `middle` the tooth's middle along (halfway between the grooves' mouths, a pitch on), `air` a
// side half the depth past the crest (in the bore, outside the shaft). A tapering tooth is this outline scaled down
// evenly onto (floor, middle). Empty `points`: the outline doesn't cross `radius` twice.
struct ThreadTooth {
    std::vector<Point2> points;
    double floor = 0, middle = 0, air = 0;
};
inline ThreadTooth threadTooth(const ThreadCut &c, bool internal, double radius) {
    ThreadTooth t;
    const std::size_t n = c.profile.size();
    double yCross[2] = {0, 0};
    std::size_t iCross[2] = {0, 0};
    int crossings = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const Point2 &a = c.profile[i], &b = c.profile[(i + 1) % n];
        if ((a.x - radius) * (b.x - radius) < 0) {
            if (crossings == 2)
                return t;
            yCross[crossings] = a.y + (radius - a.x) / (b.x - a.x) * (b.y - a.y), iCross[crossings++] = i;
        }
    }
    if (crossings != 2)
        return t;
    if (yCross[0] > yCross[1])
        std::swap(yCross[0], yCross[1]), std::swap(iCross[0], iCross[1]);
    // the groove's points past `radius`, from its low mouth round to its high one
    const auto inGroove = [&](double x) { return internal ? x > radius : x < radius; };
    std::vector<Point2> groove;
    std::size_t i = (iCross[0] + 1) % n;
    const bool forward = inGroove(c.profile[i].x);
    if (!forward)
        i = iCross[0];
    for (std::size_t k = 0; k < n && inGroove(c.profile[i].x); ++k) {
        groove.push_back(c.profile[i]);
        i = forward ? (i + 1) % n : (i + n - 1) % n;
    }
    if (groove.empty())
        return t;
    double xMin = 1e18, xMax = -1e18;
    for (const auto &p : c.profile)
        xMin = xMin < p.x ? xMin : p.x, xMax = xMax > p.x ? xMax : p.x;
    t.floor = internal ? -1e18 : 1e18;
    for (const auto &p : groove)
        t.floor = internal ? (p.x > t.floor ? p.x : t.floor) : (p.x < t.floor ? p.x : t.floor);
    std::size_t f0 = groove.size(), f1 = 0;
    for (std::size_t k = 0; k < groove.size(); ++k)
        if (std::abs(groove[k].x - t.floor) < 1e-9)
            f0 = f0 < k ? f0 : k, f1 = k;
    for (std::size_t k = f1; k < groove.size(); ++k)
        t.points.push_back(groove[k]);
    t.points.push_back({radius, yCross[1]});
    t.points.push_back({radius, yCross[0] + c.pitch});
    for (std::size_t k = 0; k <= f0; ++k)
        t.points.push_back({groove[k].x, groove[k].y + c.pitch});
    t.middle = (yCross[0] + yCross[1]) / 2 + c.pitch / 2;
    const double depth = xMax - xMin;
    t.air = internal ? (radius - 0.5 * depth > 0.05 ? radius - 0.5 * depth : 0.05) : (radius > xMax ? radius : xMax) + 0.5 * depth;
    return t;
}
// Extending's tooth ends (ThreadCut::taperEnds), the same in both engines: the tooth stops at both ends of the thread
// (Start, or the mouth; End, or the hole's far end), tapering in over stopFade[k] to a point on the groove floor, and
// the floor runs on all round past each stop (the hole's wall at the root). Each stop is set in from its end by what
// keeps the whole tooth inside it: the shrinking tooth's edge, half its base wide at full size, climbs at most
// half-base minus the helix's rise over the taper; 0.01 mm more, so no corner of it touches the end's plane. Nothing
// is sliced off by that plane, so no thin sliver of tooth is left running round to nothing.
inline void threadTaperEnds(ThreadCut &c, const ThreadSite &s) {
    if (!c.taperEnds || !s.internal || c.starts != 1)
        return;
    const ThreadTooth t = threadTooth(c, true, c.radiusTo > 0 ? c.radiusTo : s.radius);
    if (t.points.size() < 3)
        return;
    double half = 0;
    for (const Point2 &p : t.points)
        half = std::max(half, std::abs(p.y - t.middle));
    const double lead = c.pitch;
    const double len = s.length, from = c.from > 0 ? c.from : 0, to = c.to > 0 && c.to < len ? c.to : len;
    for (int k = 0; k < 2; ++k) {
        const double rise = lead * c.stopFade[k] / (2 * M_PI);
        const double in = std::max(0.0, half - rise) + 0.01;
        c.stops[k] = true, c.stopAtHeight[k] = true, c.reachEnd[k] = true;
        c.stopAt[k] = k == 0 ? from + in : to - in;
    }
}
// A thread's groove outline's widest point from the axis (a hole's grooves' floor), the same rule in both engines.
inline double threadProfileTop(const ThreadCut &c) {
    double top = 0;
    for (const Point2 &p : c.profile)
        top = std::max(top, p.x);
    return top;
}
// Where a hole's grooves are cut from, along it, both engines (2026-12-09). `trimFrom` starts the grooves a turn early, for
// their phase; they're cut only from here. Down a countersink: where its cone just clears the grooves (air above, the
// cone running on into the flanks). Down a clearance bore or a counterbore: the thread's own Start, square on the bore's
// floor (run a turn up into a clearance bore a hair narrower than the grooves, Lite shaved a spiral sliver of 0.81 mm3
// into its wall, and Heavy's whole-body way did as well; its pieces' way stopped here).
inline double threadCutFrom(const ThreadCut &c, bool internal, double trimFrom) {
    // A tooth stopping at its start with the grooves' floor on to that end (Fit's; the Thread tool's Taper): cut from
    // the end itself, the stop inside the cut (2026-12-10: cut from Start, the trim split the tapering tooth off).
    if (!internal || (c.stops[0] && c.reachEnd[0]))
        return trimFrom;
    const double hd = c.headEnd();
    if (c.boreTopRadius > c.boreRadius && hd > 1e-7 && hd >= c.from - 1e-7)
        return std::max(trimFrom, hd - (threadProfileTop(c) + 0.05 - c.boreRadius) * hd / (c.boreTopRadius - c.boreRadius));
    if (c.boreRadius > 0 && c.from > 1e-7)
        return std::max(trimFrom, c.from);
    return trimFrom;
}
// Fit's thread built by the Lite engine itself (owner, 2026-12-07: Lite's Fit was the Heavy engine's thread cuts, 3-16 s
// each on the N200 stand-in; Lite's Thread tool cuts one in about 0.1 s). The Heavy engine fits the plain wall and works
// out each thread as it would build it; this is that recipe, and its own build reads the same one. A piece: the base
// solids joined, the Thread tool's `cut` on it (its site given), then `steps` in order; then joined to the part (a
// shaft) or cut out of it (a hole's air).
struct FitSolid {
    bool cone = false;               // false: a cylinder of radius r0
    double at[3] = {0, 0, 0}, dir[3] = {0, 0, 1};   // its base's middle and the way it rises (unit)
    double r0 = 0, r1 = 0, height = 0;              // a cone: r0 at the base, r1 at the top
    // A band swept along a helix (lead > 0; hammer test 2026-12-07, where a mesh's thread stops short of its trim: a
    // tooth or groove ending at an angle): radii r0 to r1, `half` each side along the axis of the helix through `at`
    // (on the axis) out along `out`, running `turns` turns from there (< 0: back along dir), left or right hand.
    // Its ends are flat, square to the way it runs (each holds the axis).
    double lead = 0, turns = 0, half = 0;
    double out[3] = {1, 0, 0};
    bool left = false;
    // A band whose radii change evenly along it (a tooth tapering out, ThreadCut::stopFade): r0 and r1 at its far end
    // (`turns` along); below 0, as at its start.
    double r0To = -1, r1To = -1;
};
struct FitStep {
    bool add = false;                // joined to the piece; false: cut out of it
    FitSolid solid;
    bool less = false;               // the solid less `minus` (a ring)
    FitSolid minus;
    bool liteOnly = false;           // the Heavy engine made it in the Thread tool's sweep (ThreadCut::stops)
};
struct FitThreadBuild {
    bool join = false;               // a shaft: joined to the part; false: a hole's air, cut out of it
    std::vector<FitSolid> base;
    ThreadCut cut;                   // cut.siteGiven, cut.site: the piece's round face as the Heavy engine read it
    std::vector<FitStep> steps;
};

struct ChamferReport {
    std::vector<int> ranThrough;    // too big for the faces beside them: carried on through what lies there
    std::vector<int> skipped;       // left sharp
    std::string note;
};

// A body's exact faces and edges (owner, 2026-11-27: one answer both engines give in the same form, so what reads it
// (Project, STEP export, Heavy <-> Lite) is written once in OmaMake): each face's surface and each edge's curve,
// numbered as in the body's mesh. The Heavy engine reads them off its exact solid, the Lite engine off its curve marks
// (TrueCurve). Other: neither a known surface nor curve, or nothing says which (never guessed).
struct ExactSurface {
    // Extrusion, Revolution, Helical and Spline (2026-12-03) only from recognizeSurface (engine/exactcurve.h): the
    // engines' own exactShape gives Plane to Torus or Other.
    enum Kind : int { Plane, Cylinder, Cone, Sphere, Torus, Other, Extrusion, Revolution, Helical, Spline };
    Kind kind = Other;
    double c[3] = {0, 0, 0};    // plane: a point on it; cylinder, torus: a point on the axis; sphere: centre; cone: tip
    double d[3] = {0, 0, 1};    // plane: its normal out of the body; cylinder, torus: the axis; cone: the axis, tip to wide
    double r = 0;               // cylinder, sphere: radius; torus: the tube's
    double R = 0;               // torus: axis to the tube's middle
    double half = 0;            // cone: half angle (radians)
    // Extrusion: d its direction; Revolution, Helical: c the axis's point nearest the origin, d the axis (each turned so
    // its first non-zero part is positive, so both engines give the same).
    double lead = 0;            // helical: how far it climbs along d in one turn
    int hand = 0;               // helical: +1 right-handed, -1 left-handed
    // The curve every point of it lies on once the motion is taken out: Extrusion, (x, y) in the plane square to d
    // through the origin; Revolution, (distance from the axis, height along d from c); Helical, the same at the angle
    // where it climbs from c, heights wrapped into 0..lead. Its points, about 400 at most.
    std::vector<std::array<double, 2>> prof;
    std::vector<std::array<double, 6>> pts;    // spline: points on it with their normals (x, y, z, nx, ny, nz), 2000 at most
    // Helical from Lite (2026-12-28, a thread's flank as Lite's Thread tool keeps it): e its angle 0 (square to d);
    // prof two points (out from the axis, along it) of its straight section there; turned by angle q about d (right
    // hand) the section has moved hand x lead x q / 2 pi along d. pts: the face's own points (normals 0), so the STEP
    // writer knows how far round and out it runs. e all 0 otherwise (recognizeSurface's, prof wrapped as said above).
    double e[3] = {0, 0, 0};
    // Spline (2026-12-28): its own NURBS surface (spline::Patch::bytes) when the engine knows it exactly; the STEP
    // writer writes it as it is. Empty: only the points above are known.
    std::string nurbs;
};
struct ExactCurve {
    // Circle: a whole circle or an arc of one. Ellipse, Helix and Spline (2026-12-03) only from recognizeCurve
    // (engine/exactcurve.h): the engines' own exactShape gives Line, Circle or Other.
    enum Kind : int { Line, Circle, Other, Ellipse, Helix, Spline };
    Kind kind = Other;
    double c[3] = {0, 0, 0};    // line: a point on it; circle, ellipse: centre; helix: a point on its axis
    double d[3] = {0, 0, 1};    // line: its direction; circle, ellipse, helix: its axis (either way)
    double r = 0;               // circle, helix: radius; ellipse: half its short axis
    double R = 0;               // ellipse: half its long axis
    double m[3] = {1, 0, 0};    // ellipse: its long axis's direction (either way); helix: from its axis to its end a
    double lead = 0;            // helix: how far it climbs along its axis in one turn
    int hand = 0;               // helix: +1 right-handed, -1 left-handed
    double a[3] = {0, 0, 0}, b[3] = {0, 0, 0};   // its two ends (the same for a closed one)
    bool closed = false;
    std::vector<std::array<double, 3>> pts;      // spline: points on it from a to b, about evenly spaced
    // How it joins the rest (2026-12-03, the shared exact model, owner's list item 2): the two faces either side
    // (numbers in ExactShape::faces, smaller first; -1 none) and the corners it runs from and to (numbers in
    // ExactShape::corners, at a and at b; -1 for a closed one).
    int faces[2] = {-1, -1};
    int corners[2] = {-1, -1};
};
struct ExactShape {
    std::vector<ExactSurface> faces;
    std::vector<ExactCurve> edges;
    // Every corner, where edges end (2026-12-03): Heavy's vertices, Lite's true corners; each found once by the
    // engine's own record of which edges share it, never by being close (Lite: two triangle points whose true corner
    // is the same spot, to 1e-9 of the body's size, are one corner).
    std::vector<std::array<double, 3>> corners;
};

class GeometryEngine {
public:
    virtual ~GeometryEngine() = default;

    virtual std::string name() const = 0;

    // A box with one corner at the origin.
    virtual BodyId box(double x, double y, double z) = 0;
    // A flat profile on the XY plane pushed up along +Z.
    virtual BodyId extrude(const Profile &profile, double height) = 0;
    // The profile on `place`, pushed from `from` to `to` along its normal (either may be negative;
    // from < to or the other way). `taper` in degrees, Fusion's way round: positive widens the shape
    // as it goes, negative narrows it. 0 if it can't be made (the Lite engine makes no taper).
    virtual BodyId extrudeOn(const Profile &profile, const Placement &place, double from, double to, double taper) = 0;
    // Revolve (GB-098): the profile on `place` (the same face extrudeOn pushes) turned about the axis through
    // `axisPoint` along `axisDir` (a unit vector lying in the profile's plane), from `from` to `to` degrees,
    // right-handed about `axisDir`. 0 if it can't be made; the Lite engine makes none.
    virtual BodyId revolveOn(const Profile &profile, const Placement &place, const double axisPoint[3], const double axisDir[3],
                             double from, double to) {
        (void)profile; (void)place; (void)axisPoint; (void)axisDir; (void)from; (void)to;
        return 0;
    }
    // A flat face of a body (its number in the body's mesh, as faceProfile) pushed exactly as it is: its
    // own edges and curves, nothing sampled, so the extrude meets the body edge for edge. `place` is the
    // one faceProfile gives; `from`, `to` and `taper` as extrudeOn. 0 if it can't be made (the Lite
    // engine can't push a face as it is; the caller then pushes the face's outline).
    virtual BodyId extrudeFace(BodyId body, int face, const Placement &place, double from, double to, double taper) = 0;
    // A body's own flat face (numbered as faceProfile) moved `distance` along `place`'s normal, its
    // neighbouring faces carried on along their own surfaces to meet it: the body itself pulled out or
    // pushed in, with no new walls and so no line where it was. 0 and why when it can't be done that
    // way (the caller then builds and combines as before); the Lite engine never can.
    virtual BodyId pushFace(BodyId body, int face, const Placement &place, double distance, std::string &why) = 0;
    // `a` joined with, cut by or intersected with all of `tools` in one go (for Intersect, OpenCascade's
    // Common: what lies inside every tool). 0 if the result isn't a valid solid of a size that fits.
    // `fuzzy` (Fuzzy profile, 0: off; Extrude passes it only on its automatic second try): if the exact Boolean
    // can't be built, it's tried once more with points that close (mm) taken as one, for a model whose own
    // faces don't quite meet.
    virtual BodyId combine(BodyId a, const std::vector<BodyId> &tools, Combine op, double fuzzy = 0) = 0;
    BodyId combine(BodyId a, BodyId b, Combine op, double fuzzy = 0) { return combine(a, std::vector<BodyId>{b}, op, fuzzy); }
    // GB-093 (owner, 2026-11-17): wall clearance for a cut's profile. Every straight step of `profile` (on
    // `place`, to be pushed from `from` to `to`) that lies on a wall of one of `bodies` (a face along the push
    // direction, within 0.001 mm all along the step) is moved `gap` mm off that wall into the empty side, as
    // that wall faces: an outline round a body moves out, a hole's edge moves into the hole, step by step.
    // Only when the strip it moves across is empty over the whole push (no face of any of `bodies` in it), so
    // a cut takes away exactly what it did; steps on no wall, arcs and curves stay exact. A step with walls
    // facing both ways on it (two bodies touching there) stays exact. A line for the log, empty when nothing
    // moved. The Lite engine leaves the profile as it is.
    virtual std::string clearWalls(Profile &profile, const Placement &place, double from, double to,
                                   const std::vector<BodyId> &bodies, double gap) {
        (void)profile; (void)place; (void)from; (void)to; (void)bodies; (void)gap;
        return {};
    }
    // Why the last extrudeOn, extrudeFace or combine that gave 0 couldn't be done, in words for the
    // person ("the result would touch itself along a line or at a point, ..."); empty when the engine
    // can't say.
    virtual std::string whyNot() const { return {}; }
    // Everything someone troubleshooting needs about one body, a line each: its solids, their shells
    // and whether each is closed, faces marked internal, the engine's own check and what it finds,
    // edges with a face on one side only, the loosest edge, volume, box. True if it's a sound solid.
    virtual bool inspect(BodyId body, std::string &report) const { (void)body; report.clear(); return true; }
    // What the engine did since the last call, a step a line: for a failure's log.
    virtual std::string takeTrace() { return {}; }
    // Slivers taken out of a body going into the model (owner, 2026-12-01: "no slivers, ever"; nothing made may keep
    // one, so none is ever saved). A sliver: a separate piece of the body thinner than kSliverWidth on average (twice its
    // volume over its surface area) or under kSliverVolume; a face narrower than kSliverWidth on average (twice its area
    // over its outline's length) or under kSliverArea. Pieces go; faces are folded into the faces beside them. The body
    // keeps its id. True if it changed; `said`: what was done, or why a sliver couldn't be taken out (empty: none found).
    virtual bool withoutSlivers(BodyId body, std::string &said) { (void)body; said.clear(); return false; }
    // The separate solids a body is made of, each as a body of its own, biggest first (volume), when there's
    // more than one; empty when it's a single solid. The geometry is the body's own, unchanged.
    virtual std::vector<BodyId> pieces(BodyId body) { (void)body; return {}; }
    // The body with faces lying in one surface made one (as a Boolean's result already is): a new body from
    // a sketch circle otherwise has its side in two halves with a line down it. A new body, or 0 if there was
    // nothing to merge or the merged one wouldn't be exactly as sound, as tight and the same size.
    virtual BodyId merged(BodyId body) { (void)body; return 0; }
    // How loose a body is (mm): its loosest edge or corner, how far apart the pieces it joins may lie (an
    // exactly made model: about 1e-7). 0 when the engine can't tell (the mesh engine).
    virtual double looseness(BodyId body) const { (void)body; return 0; }
    // Volume of a body (mm³), and the gap between two (0 when they touch or overlap; capped at `search`).
    virtual double volume(BodyId body) const = 0;
    virtual double gap(BodyId a, BodyId b, double search) const = 0;
    // A flat face of a body (by its number in the body's mesh) as the sheet it lies on, its normal
    // pointing out of the body, and its outline in that sheet (the first loop the outside, the rest holes).
    // False if the face is curved or there is no such face (the Lite engine: its outline read off its triangles).
    virtual bool faceProfile(BodyId body, int face, Placement &place, Profile &profile) const = 0;
    // A face's exact plane (a point on it and its outward normal), when it is a true plane. False
    // otherwise, or when the engine only has triangles.
    virtual bool planeOfFace(BodyId body, int face, double origin[3], double normal[3]) const = 0;
    // How far along `way` (a unit vector) from `start` the body's face, edge or corner (kind 'f', 'e',
    // 'p'; numbered as in its mesh) lies, on the exact shape. False when it can't say (the Lite engine).
    virtual bool reach(BodyId body, char kind, int index, const double start[3], const double way[3], double &mm) const = 0;
    // A body's edges (all of them, or one face's: face = its own index, -1 for all) and corners, seen
    // straight down on the plane, in the plane's (u, v). Edges that come out as anything but a line or
    // a circle parallel to the plane are left out. False if the engine has no exact edges.
    virtual bool flatCurves(BodyId body, int face, const Placement &plane, std::vector<FlatCurve> &curves,
                            std::vector<Point2> &corners) const = 0;
    // Project, exactly: the area these bodies (face -1), or one face of the first (its own index), cover
    // seen straight down on the plane, as its outlines: the outside first, then any holes (one face only;
    // the bodies give only the outside of each separate region, GB-095), each piece
    // running round with the area on its left. Built from the exact edges and the curved faces' exact
    // outlines, never the drawing mesh. A face seen edge on covers no area: its edges come back as
    // loose pieces. False and why when it can't (the Lite engine has no exact edges).
    // `known`: circles already on the sketch (round FlatCurves: c, r); an arc of the shadow that runs along one
    // of them to kProjectFit is drawn on it exactly, so faces projected one after another share their circles.
    virtual bool shadow(const std::vector<BodyId> &bodies, int face, const Placement &plane,
                        std::vector<std::vector<FlatPiece>> &loops, std::string &why, const std::vector<FlatCurve> &known) const {
        (void)bodies; (void)face; (void)plane; (void)loops; (void)known;
        why = "this engine has no exact edges";
        return false;
    }
    // Project, exactly: one edge ('e') or corner ('p') of a body, numbered as in its mesh, straight down
    // onto the plane: a point, a line, an arc or circle, a whole ellipse, or a spline within kProjectFit.
    virtual bool flatPart(BodyId body, char kind, int index, const Placement &plane, std::vector<FlatPiece> &pieces,
                          std::string &why) const {
        (void)body; (void)kind; (void)index; (void)plane; (void)pieces;
        why = "this engine has no exact edges";
        return false;
    }
    // Model Chamfer / Fillet: a new body, `body` with these edges bevelled (or rounded, kinds 3 and 4: all of one
    // call are one or the other); corners where they meet as `corner` says (chamfers).
    // An edge too big for its faces runs through (see ENGINE-HANDOFF "Chamfer"); `report` names those and any
    // left sharp. 0 and whyNot() when nothing could be done (the Lite engine has no edges to chamfer).
    virtual BodyId chamfer(BodyId body, const std::vector<ChamferEdge> &edges, ChamferCorner corner, ChamferReport &report) {
        (void)body; (void)edges; (void)corner;
        report.note = "Chamfer and Fillet need the exact engine";
        return 0;
    }
    // Delete Edge (owner, 2026-12-11; an OmaMake extra): a new body, `body` with the edges nearest each point of `at` (mm,
    // a picked edge's middle) deleted and the faces either side of each joined into ONE surface, the one their outer
    // edges make (no blend, no bow). Both engines run the same code (heavy/deleteedge.cpp). 0, and why, when it can't be
    // done; `log`: what was done.
    virtual BodyId deleteEdges(BodyId body, const std::vector<std::array<double, 3>> &at, std::string &why, std::string &log) {
        (void)body; (void)at; (void)log;
        why = "this engine can't delete edges";
        return 0;
    }
    // One face's edges (numbered as in the mesh); every edge joined on smoothly to these, on and on (Tangent
    // Chain); and a feature's edges: those of `now` on faces lying where `after` has a face `before` hadn't
    // (before 0: all of after's).
    virtual std::vector<int> faceEdges(BodyId body, int face) const { (void)body; (void)face; return {}; }
    // Construction planes (owner, 2026-11-19). A face's own surface nearest `near` (mm): the point on it, its
    // normal there (out of the body), its two surface directions (u, v: the surface's own parameter directions,
    // unit length, v made square to u in the face's tangent plane); `kind` 0 flat, 1 cylinder, 2 cone, 3 other;
    // for a cylinder or cone also its axis (a point on it and its direction) and its radius at the point found.
    struct SurfaceAt {
        double point[3] = {0, 0, 0}, normal[3] = {0, 0, 1}, u[3] = {1, 0, 0}, v[3] = {0, 1, 0};
        int kind = 3;
        double axisPoint[3] = {0, 0, 0}, axisDir[3] = {0, 0, 1};
        double radius = 0;
    };
    virtual bool surfaceAt(BodyId body, int face, const double near[3], SurfaceAt &out) const {
        (void)body; (void)face; (void)near; (void)out; return false;
    }
    // An edge (numbered as in the body's mesh) `along` mm from its start (beyond its ends: carried on straight
    // along its end direction): the point there and the unit direction it runs, and its whole length.
    virtual bool edgeAt(BodyId body, int edge, double along, double point[3], double tangent[3], double &length) const {
        (void)body; (void)edge; (void)along; (void)point; (void)tangent; (void)length; return false;
    }
    // The body's exact faces and edges (ExactShape), numbered as in its mesh. False when the body isn't there.
    virtual bool exactShape(BodyId body, ExactShape &out) const { (void)body; (void)out; return false; }
    // Points on edge `edge` of exactShape's list, on its true curve, from its end a to its end b, close enough together
    // to tell what curve it is (recognizeCurve, engine/exactcurve.h; 2026-12-03). Empty when they can't be worked out.
    virtual std::vector<std::array<double, 3>> exactEdgePoints(BodyId body, std::size_t edge) const { (void)body; (void)edge; return {}; }
    // Points on face `face` of exactShape's list, on its true surface, each with its normal there (x, y, z, nx, ny, nz),
    // spread over the face (recognizeSurface; 2026-12-03). Empty when they can't be worked out. `coarse` (2026-12-04,
    // a thread's faces found on a click): a few hundred, not thousands.
    virtual std::vector<std::array<double, 6>> exactFacePoints(BodyId body, std::size_t face, bool coarse = false) const {
        (void)body; (void)face; (void)coarse; return {};
    }
    // Each point's distance from a face's true surface, within the face (tests: Lite's points on Heavy's face; empty when
    // an engine can't say).
    virtual std::vector<double> distancesToFace(BodyId body, std::size_t face, const std::vector<std::array<double, 3>> &pts) const {
        (void)body; (void)face; (void)pts; return {};
    }
    virtual std::vector<int> tangentChain(BodyId body, const std::vector<int> &edges) const { (void)body; return edges; }
    virtual std::vector<int> featureEdges(BodyId now, BodyId before, BodyId after) const { (void)now; (void)before; (void)after; return {}; }
    // Where each edge's chamfer lies halfway along it: 9 numbers (the edge's point, the bevel's end on d1's face,
    // on the other face), empty when it can't say.
    virtual std::vector<std::vector<double>> chamferSections(BodyId body, const std::vector<ChamferEdge> &edges) const {
        (void)body;
        return std::vector<std::vector<double>>(edges.size());
    }
    // Thread: a round face as threadSite says above (false: not a whole round face, or the Lite engine); and the
    // body with these threads cut, a new body, or 0 and why. The Lite engine has no threads.
    virtual bool threadSite(BodyId body, int face, bool fromEnd, ThreadSite &site) const {
        (void)body; (void)face; (void)fromEnd; (void)site; return false;
    }
    // Thread's instant preview (owner, 2026-11-20: a hole added or taken away on screen in under 0.25 s, 54 holes in
    // under 1 s): `shown` (the body as drawn) with each picked hole's wall taken out and a low poly threaded insert
    // in its place, made once a size and moved to each hole. False: not this way (a shaft, a bore past the hole's
    // own size, the Lite engine); the preview is worked out as below then.
    virtual bool threadInstant(BodyId body, const std::vector<ThreadCut> &cuts, const Mesh &shown, Mesh &out) {
        (void)body; (void)cuts; (void)shown; (void)out; return false;
    }
    // Thread's preview as triangles (the engine may draw it without putting the body together); false: nothing.
    // `quick`: what isn't made yet may be drawn from triangles (`exact` false then; ask again without it).
    virtual bool threadPreview(BodyId body, const std::vector<ThreadCut> &cuts, Mesh &out, std::string &why, bool quick = false,
                               bool *exact = nullptr) {
        if (exact)
            *exact = true;
        (void)quick;
        const BodyId made = thread(body, cuts, why);
        if (!made)
            return false;
        out = mesh(made);
        release(made);
        return true;
    }
    virtual BodyId thread(BodyId body, const std::vector<ThreadCut> &cuts, std::string &why) {
        (void)body; (void)cuts;
        why = "Threads need the exact engine";
        return 0;
    }
    virtual BodyId translate(BodyId body, double x, double y, double z) = 0;
    // Read a STEP file, in its own position and sized in mm whatever its units. 0 and why if it
    // can't be. stage is told what's happening, in a few words. May run off the main thread:
    // nothing else may call the engine until it returns.
    virtual BodyId importStep(const std::string &path, std::string &why,
                              const std::function<void(const char *)> &stage) = 0;

    // Read an STL or OBJ into a solid, its flat areas one face each. Same rules as importStep.
    virtual BodyId importMesh(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) = 0;
    // A new body with facets standing in for a round surface turned into that surface, kept
    // within `share` of its radius; `body` stays as it was. 0 and why if nothing could be fitted.
    // `style` is what the person said the mesh is when asked on Fit (MeshStyle): a Low Poly one isn't
    // fitted (its facets are the look), its near-same-angle facets are joined into flats instead; a Low
    // Res one is read more loosely.
    virtual BodyId fitSurfaces(BodyId body, double share, MeshStyle style, FitResult &result, std::string &why,
                               const std::function<void(const char *)> &stage) = 0;
    // Write a body as a STEP file, in mm. False and why if it can't be.
    virtual bool exportStep(BodyId body, const std::string &path, std::string &why) const = 0;
    // A body's exact solid as bytes and back, for the design file. Empty / 0 if not possible.
    virtual std::string saveBody(BodyId body) const = 0;
    // GB-089: saveBody's work made ready to run on another thread (the recovery file's writer): the solid is taken
    // now (a body's solid never changes), written when the function runs. Empty: this engine can't save.
    virtual std::function<std::string()> saveBodyLater(BodyId body) const { (void)body; return {}; }
    virtual BodyId loadBody(const std::string &bytes) = 0;
    // The exact solid a Lite body came from (owner, 2026-11-26: "we would really be saving into 'Solid' geometry that
    // Open Cascade would directly know"): the Heavy engine's saveBody bytes of a solid Lite opened or imported and has
    // not changed since (a Heavy-saved body, an imported STEP file's solid). Lite's saveBody carries them after its
    // triangles (withExact), so a Lite design file keeps them; the Heavy engine's loadBody reads them straight back,
    // and Lite's loadBody keeps them with the body again. Empty: the body has none (Heavy: saveBody is the exact solid).
    virtual std::string exactOf(BodyId body) const { (void)body; return {}; }
    // A body handed as it is to another engine of the same kind in this program (a preview's or Done's own engine on
    // a worker; owner, 2026-11-25: the tools work on the geometry shown, nothing saved or copied for it): the Lite
    // engine shares the body itself (Manifold's bodies are safe to share between threads), so it is the same
    // triangles, in the same order, with the same face numbers. Empty / 0: not this way (Heavy: saveBody / loadBody).
    virtual std::shared_ptr<const void> shareBody(BodyId body) const { (void)body; return {}; }
    virtual BodyId takeShared(const std::shared_ptr<const void> &body) { (void)body; return 0; }
    // The triangles an imported mesh came in as travel with its saved bytes: a body loaded from
    // bytes a mesh's body was saved as fits from that mesh again, not from its own flats meshed
    // anew (that gave a different fit after undo/redo or reopening). sourceOf names the mesh behind
    // saved bytes ("" if none), sourceBytes gives it to keep in a file, and addSource ties bytes
    // read back from a file to it again, before they are loaded.
    virtual std::string sourceOf(const std::string &bodyBytes) const { (void)bodyBytes; return {}; }
    virtual std::string sourceBytes(const std::string &source) const { (void)source; return {}; }
    virtual void addSource(const std::string &bodyBytes, const std::string &source, const std::string &meshBytes) {
        (void)bodyBytes; (void)source; (void)meshBytes;
    }

    virtual Mesh mesh(BodyId body) const = 0;
    virtual void release(BodyId body) = 0;
    // Memory stop (owner, 2026-11-21): a body nothing shows right now (kept for undo, redo or the Timeline) written to
    // `path` and let go of here; it comes back from that file by itself, under the same id, the moment anything asks
    // for it. writeBody: the file's size in bytes (0: can't). parkOnDisk: let go of, once written (false: can't).
    virtual std::size_t writeBody(BodyId body, const std::string &path) const { (void)body; (void)path; return 0; }
    virtual bool parkOnDisk(BodyId body, const std::string &path) { (void)body; (void)path; return false; }
    virtual std::string memoryDetail() const { return {}; }    // test only: what the engine holds, by part (MB)
    virtual std::size_t bodiesHeld() const { return 0; }        // in memory (the memory report)
    virtual bool bodyOnDisk(BodyId body) const { (void)body; return false; }
    virtual std::size_t bodiesOnDisk() const { return 0; }
};

std::unique_ptr<GeometryEngine> makeLiteEngine();
// The memory OmaMake may use (MB): TrueCurve (Lite) sizes what it keeps to it (2026-12-11, low memory).
void liteMemoryLimit(long mb);
// How Lite groups triangles into faces, for the whole program (owner, 2026-11-27: the open design's own): 1 the
// 20 degree rule (designs saved before face splitting keep it, so their face and edge references stay right), 2 where
// the curve marks change (one face per exact surface, as the Heavy engine's: new designs). The Heavy engine has its
// own exact faces and ignores it. Set by the design window's Document only.
void setFaceRule(int rule);
int faceRule();
std::unique_ptr<GeometryEngine> makeHeavyEngine();
// A Lite body's bytes whose triangles are all an imported file's (Import Mesh in Lite; owner, 2026-11-26: "work with
// Lite's triangles, the Lite's triangles are solely a performance boost"), as points and corners (3 a triangle,
// anticlockwise from outside), for the Heavy engine to make its solid from as its own Import Mesh does (read only as
// an Import Mesh step's own solid: an opened body without an exact solid is made from the steps). False: not
// Lite's bytes, or Lite made some of it itself (that comes from the design's steps). Defined in liteengine.cpp.
bool liteImportedTriangles(const std::string &bytes, std::vector<double> &points, std::vector<std::uint64_t> &corners);

// The exact solid carried at the end of a Lite body's bytes (see GeometryEngine::exactOf): ...triangles, the exact
// bytes, their length (8 bytes), "OMEXACT1". Empty: none carried.
inline constexpr char kExactMagic[8] = {'O', 'M', 'E', 'X', 'A', 'C', 'T', '1'};
inline std::string_view exactInside(const std::string &bytes) {
    if (bytes.size() < 16 || bytes.compare(bytes.size() - 8, 8, kExactMagic, 8) != 0)
        return {};
    std::uint64_t size = 0;
    std::memcpy(&size, bytes.data() + bytes.size() - 16, sizeof size);
    if (size == 0 || size > bytes.size() - 16)
        return {};
    return std::string_view(bytes).substr(bytes.size() - 16 - size, size);
}
// A Lite body's bytes without what exactInside finds (its own triangles only).
inline std::string_view withoutExact(const std::string &bytes) {
    const std::string_view exact = exactInside(bytes);
    return std::string_view(bytes).substr(0, exact.empty() ? bytes.size() : bytes.size() - 16 - exact.size());
}
inline void appendExact(std::string &bytes, const std::string &exact) {
    if (exact.empty())
        return;
    const std::uint64_t size = exact.size();
    bytes += exact;
    bytes.append(reinterpret_cast<const char *>(&size), sizeof size);
    bytes.append(kExactMagic, sizeof kExactMagic);
}

} // namespace omamake
