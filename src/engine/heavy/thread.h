#pragma once

// Thread on the exact engine (Hole/Thread phase 2, owner 2026-11-20). A round face (a hole or a shaft) is read as
// a ThreadSite: its axis from the open end in, radius, length, which ends are open. A thread is the outline the
// caller gives (one pitch of what to take away, in the half plane through the axis) swept along an exact helix
// (a line on the cylinder's own (u, v), so the helix is true, not sampled) with OpenCascade's pipe shell, the
// profile kept square to the axis (binormal mode: the sweep is a pure screw motion), trimmed to the thread's span
// and cut from the body. Each further start is the same sweep one pitch along.

#include "engine/engine.h"

#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <gp_Pnt.hxx>

#include <memory>

#include <cstdint>
#include <string>
#include <vector>

namespace thread {

// The face read as a thread sees it; false and why when it isn't a whole round (cylindrical) face.
// `part`: a round face that isn't a whole turn is read too (Fit's plain wall, in halves: the cut turns it whole).
bool site(const TopoDS_Shape &body, const TopoDS_Face &face, bool fromEnd, omamake::ThreadSite &out, std::string &why, bool part = false);

// The same, for many faces of one body: what every read needs of the body (which faces meet at each edge, the
// test for a point inside) worked out once (Thread's instant preview reads 54 holes at once).
class SiteReader {
public:
    explicit SiteReader(const TopoDS_Shape &body);
    ~SiteReader();
    bool read(const TopoDS_Face &face, bool fromEnd, omamake::ThreadSite &out, std::string &why, bool part = false);
private:
    TopoDS_Shape m_body;
    std::unique_ptr<TopTools_IndexedDataMapOfShapeListOfShape> m_edgeFaces;
    std::unique_ptr<BRepClass3d_SolidClassifier> m_inside;
};

// A solid cylinder round the site's axis, radius r, from `from` to `to` along it (mm from the start end).
TopoDS_Shape cylinder(const omamake::ThreadSite &s, double r, double from, double to);
TopoDS_Shape cone(const omamake::ThreadSite &s, double r0, double at0, double r1, double at1, double from, double to);
// What a 45 degree chamfer takes off a shaft's Start end: everything outside a cone of radius rEnd at the end face
// (0 along the axis) widening 1:1, out to rOut, from `from` (in the air past the end) on.
TopoDS_Shape chamferRing(const omamake::ThreadSite &s, double rEnd, double rOut, double from);
// A tube (rIn to rOut) the same way.
TopoDS_Shape tube(const omamake::ThreadSite &s, double rIn, double rOut, double from, double to);

// A point to check the cut by: in the middle of a groove (`air`: nothing left there once the grooves are cut) or
// of a tooth between two turns (metal still), halfway between the bore's or the turn's size and the groove's end.
// `cutToSize`: only once the hole is bored / the shaft turned (inside the bore, outside the turned size: air).
struct Probe { double at[3]; bool air; bool cutToSize = false; };

// A shaft's two ends (0: Start, 1: the far end), as the cut's settings and the site's open ends make them
// (omamake::ThreadCut::ends and on). Each end's own site (`endSite`): its axis from that end into the shaft.
struct ShaftEnds {
    bool chamfer[2] = {false, false}, join[2] = {false, false}, runout[2] = {false, false}, fade[2] = {false, false};
    double begin[2] = {0, 0};          // where the thread begins, from that end
    double plain[2] = {0, 0};          // how far in from that end the thread isn't checked by points (filled, grooved)
    double rMajor = 0, root = 0, chamferEnd = 0;
    int rings = 0;                     // chamfer rings, the last of the engine's `away`
};
ShaftEnds shaftEnds(const omamake::ThreadSite &s, const omamake::ThreadCut &cut);
omamake::ThreadSite endSite(const omamake::ThreadSite &s, int end);
// The metal a shaft's ends keep (owner, 2026-11-21): each head bevel's cone and each fade-out's, run a quarter of the
// thread's depth past its root into the core. Taken out of the thread's tool before it cuts (the face-by-face way),
// or joined back after (the quick preview, the all-at-once way).
std::vector<TopoDS_Shape> endCones(const omamake::ThreadSite &s, const omamake::ThreadCut &cut);
// A head bevel's part outside the shaft (its radius out to the bevel's, 45 degrees), joined once the thread's cut:
// it touches only the shaft's plain round and the head, never the thread.
std::vector<TopoDS_Shape> bevelOutside(const omamake::ThreadSite &s, const omamake::ThreadCut &cut);
// A point inside each of those bevels (same order), off the shaft and off the head: metal once it's joined. The join
// is checked there (owner, 2026-12-02: joined all at once, 4 of 22 shafts' bevels went missing with no error).
std::vector<gp_Pnt> bevelOutsidePoints(const omamake::ThreadSite &s, const omamake::ThreadCut &cut);

// The probes `grooves` gives (none for a thread under two turns long), for a thread placed as it places it.
std::vector<Probe> probesFor(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo, double turn);

// The thread's solids to cut away (a few pieces of several turns each, for every start), trimmed to [trimFrom,
// trimTo] along the axis; empty and why when the sweep can't be built.
// `turn`: where round the axis the thread starts, a fraction of a turn (a thread fits the same from any start; the
// engine tries another when a cut comes out loose).
// `probes`, when given: points to check the grooved body by (Probe), none when the thread is under two turns long.
std::vector<TopoDS_Shape> grooves(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo,
                                  std::string &why, double turn = 0, std::vector<Probe> *probes = nullptr);

// The threaded hole (bore and grooves) as one solid built face by face, every flank one face end to end, no joins;
// open at both ends and threaded its whole length only (else empty and why). `turn` as for `grooves`.
// Whether threadedHole's Booleans may use every core (quicker, about twice the memory at their peak: 1.2 GB against
// 0.7 GB for a 1-8 UNC shaft with its chamfer and head bevel). The engine sets it from the room left (heavyengine.cpp).
// chamferToo: the chamfer rings' join on every core as well (about 2.5 GB more than one core on a 4 in 1-8 UNC
// shaft, where the rest take about 0.5 GB more): the engine allows it only with that much room.
void setParallel(bool parallel, bool chamferToo);
TopoDS_Shape threadedHole(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo,
                          const std::vector<TopoDS_Shape> &away, double turn, std::string &why);

// The grooves as triangles (Thread's quick preview, owner 2026-11-20: a first hole previewed "basically
// instantly"): the same helix as `grooves` (the same start round the axis, the same lead and reach), the profile
// placed square to the axis every step of at most `deflection` off the true curve, each start a closed solid
// facing out. Not trimmed: the caller trims along `dir` at `origin` + trimFrom / trimTo (mm).
struct Triangles {
    std::vector<double> points;               // x, y, z per point
    std::vector<std::uint64_t> corners;       // three points per triangle
};
struct GrooveMesh {
    std::vector<Triangles> starts;
    double origin[3] = {0, 0, 0}, dir[3] = {0, 0, 1};
};
// A band swept along a helix (FitSolid with lead > 0, engine.h): Fit's thread stopping short of its trim. Its profile
// (r0 to r1 out, `half` each side along) swept as the grooves are; null and why when it can't be built.
TopoDS_Shape helixBand(const omamake::FitSolid &f, std::string &why);

GrooveMesh grooveTriangles(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo, double turn,
                           double deflection);

} // namespace thread
