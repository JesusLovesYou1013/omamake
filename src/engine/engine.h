#pragma once

// The one door between OmaMake and a geometry engine.
//
// The UI, the document and every plugin talk only to GeometryEngine. An engine
// (Lite = Manifold3D triangles, Heavy = OpenCascade exact surfaces, or any later
// one) is a drop-in replacement: implement this class, nothing else changes.
// Every function here gets an entry in ENGINE-HANDOFF.md.
//
// Units: millimetres everywhere inside the engine. Inches are a display matter.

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
};

// What Fit Curved Surfaces did.
// What a mesh is, asked on Import Mesh (owner, 2026-11-10): an ordinary detailed one, a Low Poly
// styled one (its facets are the look), or a smooth part exported at a low resolution (a coarse mesh).
enum class MeshStyle { Detailed, LowPoly, LowRes };

struct FitResult {
    int cylinders = 0, cones = 0, spheres = 0;
    int bowls = 0;              // smooth caps of second degree (a paraboloid dome), one face each
    int trianglesLeft = 0;      // of the source triangles, those still flat facets
    double worstMm = 0;         // the furthest a source point ended up from its surface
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
};
struct ChamferReport {
    std::vector<int> ranThrough;    // too big for the faces beside them: carried on through what lies there
    std::vector<int> skipped;       // left sharp
    std::string note;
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
    virtual bool shadow(const std::vector<BodyId> &bodies, int face, const Placement &plane,
                        std::vector<std::vector<FlatPiece>> &loops, std::string &why) const {
        (void)bodies; (void)face; (void)plane; (void)loops;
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
    virtual std::size_t bodiesHeld() const { return 0; }        // in memory (the memory report)
    virtual bool bodyOnDisk(BodyId body) const { (void)body; return false; }
    virtual std::size_t bodiesOnDisk() const { return 0; }
};

std::unique_ptr<GeometryEngine> makeLiteEngine();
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
