#include "engine/heavy/thread.h"
#include "engine/heavy/breakcheck.h"
#include <atomic>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomFill.hxx>
#include <Geom_BSplineCurve.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Trsf.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin2d.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>

namespace thread {

namespace {

gp_Pnt pointOf(const double p[3]) { return gp_Pnt(p[0], p[1], p[2]); }
gp_Dir dirOf(const double d[3]) { return gp_Dir(d[0], d[1], d[2]); }

// A direction square to the axis (the same one each time for the same axis).
gp_Dir across(const gp_Dir &axis) {
    const gp_Dir pick = std::abs(axis.Z()) < 0.9 ? gp_Dir(0, 0, 1) : gp_Dir(1, 0, 0);
    return gp_Dir(gp_Vec(axis).Crossed(gp_Vec(pick)));
}

// The face's seam direction, square to the axis.
gp_Dir seamOf(const omamake::ThreadSite &s) {
    const gp_Dir d = dirOf(s.axisDir);
    const gp_Vec v(s.seamDir[0], s.seamDir[1], s.seamDir[2]);
    const gp_Vec square = v - gp_Vec(d) * v.Dot(gp_Vec(d));
    return square.Magnitude() > 1e-9 ? gp_Dir(square) : across(d);
}

} // namespace

bool site(const TopoDS_Shape &body, const TopoDS_Face &face, bool fromEnd, omamake::ThreadSite &out, std::string &why) {
    SiteReader reader(body);
    return reader.read(face, fromEnd, out, why);
}

SiteReader::SiteReader(const TopoDS_Shape &body) : m_body(body) {}
SiteReader::~SiteReader() = default;

bool SiteReader::read(const TopoDS_Face &face, bool fromEnd, omamake::ThreadSite &out, std::string &why) {
    const TopoDS_Shape &body = m_body;
    try {
        BRepAdaptor_Surface s(face);
        if (s.GetType() != GeomAbs_Cylinder) {
            why = "it isn't a round hole or shaft";
            return false;
        }
        double u0 = 0, u1 = 0, v0 = 0, v1 = 0;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        if (u1 - u0 < 2 * M_PI - 1e-6) {
            why = "it isn't a whole round (part of a hole or shaft)";
            return false;
        }
        const gp_Cylinder cyl = s.Cylinder();
        const gp_Pnt o = cyl.Location();
        const gp_Dir d = cyl.Axis().Direction();
        const double r = cyl.Radius();
        // The face's span along the axis, from its own edges.
        double lo = std::numeric_limits<double>::max(), hi = -lo;
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(e.Current());
            if (BRep_Tool::Degenerated(edge))
                continue;
            BRepAdaptor_Curve c(edge);
            for (int k = 0; k <= 24; ++k) {
                const double t = c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * k / 24.0;
                const double a = gp_Vec(o, c.Value(t)).Dot(gp_Vec(d));
                lo = std::min(lo, a);
                hi = std::max(hi, a);
            }
        }
        // An end against a flat face square to the axis (a shoulder, a block's top, a hole's floor) taken exactly
        // from that face: read off the edges it came out 0.0000002 mm away, and every turn and fill ended on a plane
        // that far off the face's, too far to be merged into it, a ring left round the shaft (2026-11-20).
        if (!m_edgeFaces) {     // once for every face read (54 holes: rebuilt each time, most of 1.9 s)
            m_edgeFaces = std::make_unique<TopTools_IndexedDataMapOfShapeListOfShape>();
            TopExp::MapShapesAndAncestors(body, TopAbs_EDGE, TopAbs_FACE, *m_edgeFaces);
        }
        const TopTools_IndexedDataMapOfShapeListOfShape &edgeFaces = *m_edgeFaces;
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            const int i = edgeFaces.FindIndex(e.Current());
            if (i == 0)
                continue;
            for (TopTools_ListIteratorOfListOfShape f(edgeFaces(i)); f.More(); f.Next()) {
                if (f.Value().IsSame(face))
                    continue;
                BRepAdaptor_Surface other(TopoDS::Face(f.Value()));
                if (other.GetType() != GeomAbs_Plane || !other.Plane().Axis().Direction().IsParallel(d, 1e-9))
                    continue;
                const double a = gp_Vec(o, other.Plane().Location()).Dot(gp_Vec(d));
                if (std::abs(a - lo) < 1e-4)
                    lo = a;
                else if (std::abs(a - hi) < 1e-4)
                    hi = a;
            }
        }
        if (!(hi - lo > 1e-6)) {
            why = "the round face has no length";
            return false;
        }
        // Hole or shaft: does the face look in at its axis?
        const double um = (u0 + u1) / 2, vm = (v0 + v1) / 2;
        gp_Pnt p;
        gp_Vec du, dv;
        s.D1(um, vm, p, du, dv);
        gp_Vec n = du.Crossed(dv);
        if (face.Orientation() == TopAbs_REVERSED)
            n.Reverse();
        const gp_Vec radial = gp_Vec(o, p) - gp_Vec(d) * gp_Vec(o, p).Dot(gp_Vec(d));
        out.internal = n.Dot(radial) < 0;
        out.radius = r;
        // An end is open when, just past it, beside the wall on the material's side, there is no material.
        const gp_Dir x = across(d);
        const double step = std::max(0.05, r * 0.02);
        const double rt = out.internal ? r + step : std::max(r - step, r * 0.5);
        const auto openAt = [&](double a, double beyond) {
            for (int k = 0; k < 4; ++k) {           // four places round, any one with material closes the end
                const gp_Dir w = gp_Dir(gp_Vec(x).Rotated(gp_Ax1(o, d), k * M_PI / 2));
                const gp_Pnt q = o.Translated(gp_Vec(d) * (a + beyond) + gp_Vec(w) * rt);
                if (!m_inside) {
                    m_inside = std::make_unique<BRepClass3d_SolidClassifier>(body);
                }
                m_inside->Perform(q, 1e-7);
                if (m_inside->State() == TopAbs_IN)
                    return false;
            }
            return true;
        };
        const bool openLo = openAt(lo, -step), openHi = openAt(hi, step);
        bool startLo = openLo || !openHi;
        if (openLo == openHi && fromEnd)
            startLo = !startLo;
        const double a = startLo ? lo : hi;
        const gp_Pnt start = o.Translated(gp_Vec(d) * a);
        const gp_Dir in = startLo ? d : d.Reversed();
        // The face's own seam: every cylinder and helix here starts there, so their seams lie on the face's and
        // a join or cut never meets a circle split at another angle (a 2-1/4 in hole filled and cut again had a
        // corner 5 mm loose where the two seams' corners were merged).
        const gp_Dir seam = cyl.Position().XDirection();
        for (int k = 0; k < 3; ++k) {
            out.axisPoint[k] = start.Coord(k + 1);
            out.axisDir[k] = in.Coord(k + 1);
            out.seamDir[k] = seam.Coord(k + 1);
        }
        out.length = hi - lo;
        out.openStart = startLo ? openLo : openHi;
        out.openEnd = startLo ? openHi : openLo;
        return true;
    } catch (const Standard_Failure &f) {
        why = std::string("it couldn't be read: ") + (f.GetMessageString() ? f.GetMessageString() : "");
        return false;
    }
}

TopoDS_Shape cylinder(const omamake::ThreadSite &s, double r, double from, double to) {
    const gp_Dir d = dirOf(s.axisDir);
    const gp_Pnt base = pointOf(s.axisPoint).Translated(gp_Vec(d) * from);
    return BRepPrimAPI_MakeCylinder(gp_Ax2(base, d, seamOf(s)), r, to - from).Shape();
}

// A countersink: a cone round the axis, radius r0 at `at0` and r1 at `at1`, from `from` to `to` along it (the same
// slope carried past them: past an open mouth it widens on into the air).
TopoDS_Shape cone(const omamake::ThreadSite &s, double r0, double at0, double r1, double at1, double from, double to) {
    const double slope = (r1 - r0) / (at1 - at0);
    const double ra = r0 + slope * (from - at0), rb = r0 + slope * (to - at0);
    const gp_Dir d = dirOf(s.axisDir);
    const gp_Pnt base = pointOf(s.axisPoint).Translated(gp_Vec(d) * from);
    return BRepPrimAPI_MakeCone(gp_Ax2(base, d, seamOf(s)), std::max(ra, 0.0), std::max(rb, 0.0), to - from).Shape();
}

omamake::ThreadSite endSite(const omamake::ThreadSite &s, int end) {
    if (end == 0)
        return s;
    omamake::ThreadSite f = s;
    for (int k = 0; k < 3; ++k) {
        f.axisPoint[k] = s.axisPoint[k] + s.axisDir[k] * s.length;
        f.axisDir[k] = -s.axisDir[k];
    }
    std::swap(f.openStart, f.openEnd);
    return f;
}

ShaftEnds shaftEnds(const omamake::ThreadSite &s, const omamake::ThreadCut &cut) {
    ShaftEnds e;
    if (s.internal)
        return e;
    e.rMajor = cut.radiusTo > 0 ? cut.radiusTo : s.radius;
    double rOut = 0;
    e.root = 1e18;
    for (const auto &p : cut.profile) {
        e.root = std::min(e.root, p.x);
        rOut = std::max(rOut, p.x);
    }
    e.root = std::max(e.root, 0.05);
    const double len = s.length, lead = cut.pitch * std::max(1, cut.starts);
    const double from = std::max(0.0, cut.from), to = cut.to > 0 ? std::min(len, cut.to) : len;
    if (!cut.ends) {   // before 2026-11-21's second round: the Start end only, from the root
        e.chamfer[0] = cut.chamfer && s.openStart;
        e.chamferEnd = e.root;
        e.rings = e.chamfer[0] ? 1 : 0;
        return e;
    }
    e.chamferEnd = std::max(0.05, cut.chamferSize > 0 ? e.rMajor - cut.chamferSize : e.root);
    // A size typed (or shown rounded: 0.030 in for a 1/4-20's 0.0307) to within a tenth of the depth of the root
    // ends on the root itself: 0.017 mm above it left slivers of every tooth's tip.
    if (std::abs(e.chamferEnd - e.root) < 0.1 * (e.rMajor - e.root))
        e.chamferEnd = e.root;
    e.begin[0] = from;
    e.begin[1] = len - to;
    for (int k = 0; k < 2; ++k) {
        const bool open = k == 0 ? s.openStart : s.openEnd, reached = e.begin[k] < 1e-7;
        if (reached && open && cut.chamfer) {
            e.chamfer[k] = true;
            ++e.rings;
            e.plain[k] = e.rMajor - e.chamferEnd + cut.pitch;
        } else if (reached && !open && cut.headJoin == 1 && cut.joinSize > 0) {
            e.join[k] = true;
            e.plain[k] = e.rMajor + cut.joinSize - e.root + cut.pitch;
        } else if (reached && !open && cut.headJoin == 2 && cut.runoutWidth > 0) {
            e.runout[k] = true;
            e.plain[k] = cut.runoutWidth;
        } else if (!reached && !open) {
            e.fade[k] = true;
            e.plain[k] = e.begin[k] + lead + cut.pitch;
        }
    }
    return e;
}

std::vector<TopoDS_Shape> endCones(const omamake::ThreadSite &s, const omamake::ThreadCut &cut) {
    std::vector<TopoDS_Shape> out;
    if (s.internal || !cut.ends)
        return out;
    const ShaftEnds e = shaftEnds(s, cut);
    const double lead = cut.pitch * std::max(1, cut.starts);
    // Past the root, not on it: a cone ending ON the root touched the groove's floor all round, and OpenCascade's
    // join of that ran a 1/4-20 peg past 3 GB. The bevel from 0.05 mm inside the head; the fade from just under the
    // crest, so it keeps nothing outside the thread.
    const double depth = e.rMajor - e.root, rCore = std::max(e.root - 0.25 * depth, 0.05);
    for (int k = 0; k < 2; ++k) {
        const omamake::ThreadSite at = endSite(s, k);
        if (e.join[k]) {
            const double r0 = e.rMajor + cut.joinSize;   // 45 degrees: the radius falls 1 for 1 along the shaft
            out.push_back(cone(at, r0, 0, rCore, r0 - rCore, -0.05, r0 - rCore));
        }
        if (e.fade[k]) {
            const double b0 = e.begin[k], slope = depth / lead;   // the crest at b0 to the root a turn on
            out.push_back(cone(at, e.rMajor, b0, e.root, b0 + lead, b0 + 0.02 * lead, b0 + (e.rMajor - rCore) / slope));
        }
    }
    return out;
}

std::vector<TopoDS_Shape> bevelOutside(const omamake::ThreadSite &s, const omamake::ThreadCut &cut) {
    std::vector<TopoDS_Shape> out;
    if (s.internal || !cut.ends)
        return out;
    const ShaftEnds e = shaftEnds(s, cut);
    for (int k = 0; k < 2; ++k) {
        const double r0 = e.rMajor + cut.joinSize;
        if (e.join[k] && r0 > s.radius + 1e-4)
            out.push_back(cone(endSite(s, k), r0, 0, s.radius, r0 - s.radius, -0.05, r0 - s.radius));
    }
    return out;
}

TopoDS_Shape chamferRing(const omamake::ThreadSite &s, double rEnd, double rOut, double from) {
    const double to = rOut - rEnd;                       // where the cone reaches rOut
    BRepAlgoAPI_Cut cut(cylinder(s, rOut, from, to), cone(s, rEnd, 0, rOut, to, from, to + 0.5));
    return cut.IsDone() ? cut.Shape() : TopoDS_Shape();
}

TopoDS_Shape tube(const omamake::ThreadSite &s, double rIn, double rOut, double from, double to) {
    BRepAlgoAPI_Cut cut(cylinder(s, rOut, from, to), cylinder(s, rIn, from - 1, to + 1));
    return cut.IsDone() ? cut.Shape() : TopoDS_Shape();
}

std::vector<Probe> probesFor(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo, double turn) {
    std::vector<Probe> out;
    const gp_Pnt o = pointOf(s.axisPoint);
    const gp_Dir d = dirOf(s.axisDir);
    const gp_Dir x = gp_Dir(gp_Vec(seamOf(s)).Rotated(gp_Ax1(o, d), 1.0));
    const double lead = cut.pitch * cut.starts;
    double rMin = 1e18, rMax = 0, yMin = 1e18, yMax = -1e18;
    for (const auto &p : cut.profile) {
        rMin = std::min(rMin, p.x);
        rMax = std::max(rMax, p.x);
        yMin = std::min(yMin, p.y);
        yMax = std::max(yMax, p.y);
    }
    const double y0 = trimFrom - lead - (yMax - yMin) - turn * lead;
    // The profile sits square across the helix where it starts (angle x), so a groove's middle is at angle x
    // every lead along; the tooth half a pitch on.
    const double r = s.internal ? (cut.radiusTo + rMax) / 2 : (rMin + cut.radiusTo) / 2;
    double first = trimFrom + 1.5 * lead, last = trimTo - 2 * lead;   // the trim may run a lead into the open
    if (!s.internal) {   // not where a shaft's end is chamfered, bevelled, grooved or faded
        const ShaftEnds e = shaftEnds(s, cut);
        first = std::max(first, e.plain[0]);
        last = std::min(last, s.length - e.plain[1]);
    }
    std::vector<double> at;
    for (int j = 0; y0 + j * lead <= last; ++j)
        if (y0 + j * lead >= first)
            at.push_back(y0 + j * lead);
    if (at.size() > 1)
        at = {at[at.size() / 2]};                          // one turn, the middle one: each point ~0.1 s
    // and past the size it's cut to, on a tooth: inside the bore / outside the turned shaft, air once cut
    const double past = s.internal ? cut.radiusTo - 0.25 * (cut.radiusTo - rMin) : (cut.radiusTo + rMax) / 2;
    for (const double a : at) {
        for (const bool air : {true, false}) {
            const gp_Pnt q = o.Translated(gp_Vec(x) * r + gp_Vec(d) * (a + (air ? 0 : cut.pitch / 2)));
            out.push_back({{q.X(), q.Y(), q.Z()}, air});
        }
        const gp_Pnt q = o.Translated(gp_Vec(x) * past + gp_Vec(d) * (a + cut.pitch / 2));
        out.push_back({{q.X(), q.Y(), q.Z()}, true, true});
    }
    return out;
}

std::vector<TopoDS_Shape> grooves(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo,
                                  std::string &why, double turn, std::vector<Probe> *probes) {
    std::vector<TopoDS_Shape> out;
    if (cut.profile.size() < 3 || !(cut.pitch > 0) || cut.starts < 1 || !(trimTo > trimFrom)) {
        why = "the thread has no shape";
        return out;
    }
    try {
        const gp_Pnt o = pointOf(s.axisPoint);
        const gp_Dir d = dirOf(s.axisDir);
        // The helix starts a part of a turn off the face's seam (1 radian round): begun ON the seam, the Boolean
        // missed every crossing with the wall and the cut took nothing away (2026-11-20).
        const gp_Dir x = gp_Dir(gp_Vec(seamOf(s)).Rotated(gp_Ax1(o, d), 1.0));
        const double lead = cut.pitch * cut.starts;
        double rMin = 1e18, rMax = 0, yMin = 1e18, yMax = -1e18;
        for (const auto &p : cut.profile) {
            rMin = std::min(rMin, p.x);
            rMax = std::max(rMax, p.x);
            yMin = std::min(yMin, p.y);
            yMax = std::max(yMax, p.y);
        }
        const double rh = (rMin + rMax) / 2;
        // The helix: a straight line on the cylinder's (u, v), u the turn, v along the axis. It starts a lead
        // and the profile's own height before the trim, and runs a lead past it, so the trim cuts full turns.
        const double y0 = trimFrom - lead - (yMax - yMin) - turn * lead;
        const double turns = (trimTo - y0 + lead) / lead + 1;   // y0 already a further `turn` back: still past the trim
        Handle(Geom_CylindricalSurface) surface = new Geom_CylindricalSurface(gp_Ax3(o, d, x), rh);
        const double du = cut.leftHand ? -2 * M_PI : 2 * M_PI;
        Handle(Geom2d_Line) line = new Geom2d_Line(gp_Pnt2d(0, y0), gp_Dir2d(du, lead));
        // One turn swept, then copied a lead along for every further turn: a turn moved a lead along the axis IS
        // the next turn (a screw), so the copies are exact and meet face to face. Small pieces the Boolean works
        // on side by side, instead of one surface wound fifty times round that it must follow end to end (owner,
        // 2026-11-20: "need it to run FAST"; an M1x0.2 took 4 s, a #12-32 ran out of memory).
        // Always one piece, every turn in it: each flank one face from end to end, as a real thread and Fusion's
        // are (owner, 2026-11-20: hovering the helix showed it "not one continuous smooth face all the way down").
        // Four pieces was quicker only for long fine threads (an M1x0.2 10 mm deep: 3.9 s as one, 2.3 as four);
        // a 1-8 UNC 2 in deep is quicker as one (1.8 s, 3.0 as four), and a hole is threaded once now and copied.
        const int per = int(std::ceil(turns));   // turns in the piece
        const double length = per * std::sqrt(du * du + lead * lead);
        TopoDS_Edge helix = BRepBuilderAPI_MakeEdge(line, surface, 0, length).Edge();
        BRepLib::BuildCurves3d(helix, 1e-7, GeomAbs_C2, 14, 2000);
        const TopoDS_Wire spine = BRepBuilderAPI_MakeWire(helix).Wire();
        const TopoDS_Shape trim = cylinder(s, rMax + 1, trimFrom, trimTo);
        if (probes)
            *probes = probesFor(s, cut, trimFrom, trimTo, turn);
        for (int k = 0; k < cut.starts; ++k) {
            BRepBuilderAPI_MakePolygon outline;
            for (const auto &p : cut.profile)
                outline.Add(o.Translated(gp_Vec(x) * p.x + gp_Vec(d) * (y0 + p.y + k * cut.pitch)));
            outline.Close();
            BRepOffsetAPI_MakePipeShell pipe(spine);
            pipe.SetMode(d);                         // binormal along the axis: a pure screw motion
            pipe.Add(outline.Wire(), false, false);
            pipe.Build();
            if (!pipe.IsDone() || !pipe.MakeSolid()) {
                why = "the thread's sweep couldn't be built";
                return {};
            }
            // Its faces turned to look out (OrientClosedSolid), not the solid merely marked reversed: a reversed
            // solid measured right but a Boolean took it as the space round it, and the cut took nothing away
            // (2026-11-20: every thread "made", none there).
            TopoDS_Shape swept = pipe.Shape();
            TopExp_Explorer solidOf(swept, TopAbs_SOLID);
            if (!solidOf.More()) {
                why = "the thread's sweep isn't a solid";
                return {};
            }
            TopoDS_Solid solid = TopoDS::Solid(solidOf.Current());
            solid.Orientation(TopAbs_FORWARD);
            if (!BRepLib::OrientClosedSolid(solid)) {
                why = "the thread's sweep couldn't be turned the right way out";
                return {};
            }
            swept = solid;
            GProp_GProps g;
            BRepGProp::VolumeProperties(swept, g);
            if (g.Mass() < 0) {                      // a big, flat sweep (R 6-11 BSPT) can still read inside out
                swept.Reverse();
                BRepGProp::VolumeProperties(swept, g);
            }
            if (!(g.Mass() > 0)) {
                why = "the thread's sweep came out inside out";
                return {};
            }
            const double low = y0 + yMin + k * cut.pitch, high = y0 + per * lead + yMax + k * cut.pitch;   // a piece's reach along
            for (int j = 0; j * per < int(std::ceil(turns)); ++j) {
                const double from = low + j * per * lead, to = high + j * per * lead;
                if (to <= trimFrom || from >= trimTo)
                    continue;                                       // wholly past an end: nothing of it is kept
                gp_Trsf along;
                along.SetTranslation(gp_Vec(d) * (j * per * lead));
                const TopoDS_Shape piece = swept.Moved(TopLoc_Location(along));
                if (from >= trimFrom && to <= trimTo) {
                    out.push_back(piece);                           // wholly inside: kept as it is
                    continue;
                }
                BRepAlgoAPI_Common within(piece, trim);
                if (!within.IsDone() || within.Shape().IsNull()) {
                    why = "the thread couldn't be trimmed to its length";
                    return {};
                }
                out.push_back(within.Shape());
            }
        }
        return out;
    } catch (const Standard_Failure &f) {
        why = std::string("the thread couldn't be built: ") + (f.GetMessageString() ? f.GetMessageString() : "");
        return {};
    }
}

GrooveMesh grooveTriangles(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo, double turn,
                           double deflection) {
    GrooveMesh out;
    if (cut.profile.size() < 3 || cut.pitch <= 0)
        return out;
    const gp_Pnt o = pointOf(s.axisPoint);
    const gp_Dir d = dirOf(s.axisDir);
    const gp_Dir x = gp_Dir(gp_Vec(seamOf(s)).Rotated(gp_Ax1(o, d), 1.0));   // as `grooves`: a radian off the seam
    const gp_Dir y = d.Crossed(x);
    out.origin[0] = o.X(), out.origin[1] = o.Y(), out.origin[2] = o.Z();
    out.dir[0] = d.X(), out.dir[1] = d.Y(), out.dir[2] = d.Z();
    const double lead = cut.pitch * cut.starts;
    double rMax = 0, yMin = 1e18, yMax = -1e18;
    for (const auto &p : cut.profile) {
        rMax = std::max(rMax, p.x);
        yMin = std::min(yMin, p.y);
        yMax = std::max(yMax, p.y);
    }
    const double y0 = trimFrom - lead - (yMax - yMin) - turn * lead;
    const double turns = (trimTo - y0 + lead) / lead + 1;
    const double step = 2 * std::acos(std::clamp(1 - deflection / rMax, -1.0, 1.0));   // radians a step
    const int rings = std::max(2, int(std::ceil(turns * 2 * M_PI / step)) + 1);
    const int n = int(cut.profile.size());
    const double hand = cut.leftHand ? -1 : 1;
    for (int k = 0; k < cut.starts; ++k) {
        Triangles t;
        t.points.reserve(std::size_t(rings) * std::size_t(n) * 3);
        for (int i = 0; i < rings; ++i) {
            const double u = turns * i / (rings - 1), a = hand * 2 * M_PI * u, z = y0 + lead * u + k * cut.pitch;
            const gp_Vec radial = gp_Vec(x) * std::cos(a) + gp_Vec(y) * std::sin(a);
            for (const auto &p : cut.profile) {
                const gp_Pnt q = o.Translated(radial * p.x + gp_Vec(d) * (z + p.y));
                t.points.insert(t.points.end(), {q.X(), q.Y(), q.Z()});
            }
        }
        const auto tri = [&t](std::uint64_t a, std::uint64_t b, std::uint64_t c) { t.corners.insert(t.corners.end(), {a, b, c}); };
        for (int i = 0; i + 1 < rings; ++i)
            for (int j = 0; j < n; ++j) {
                const std::uint64_t a = std::uint64_t(i * n + j), b = std::uint64_t(i * n + (j + 1) % n), c = a + std::uint64_t(n), e = b + std::uint64_t(n);
                tri(a, e, b);
                tri(a, c, e);
            }
        const std::uint64_t last = std::uint64_t(rings - 1) * std::uint64_t(n);
        for (int j = 1; j + 1 < n; ++j) {       // the ends: a fan (a thread's profile is convex)
            tri(0, std::uint64_t(j), std::uint64_t(j + 1));
            tri(last, last + std::uint64_t(j + 1), last + std::uint64_t(j));
        }
        out.starts.push_back(std::move(t));
    }
    return out;
}

// The threaded hole as one solid, built face by face (owner, 2026-11-20: Done "reliable and also as fast as
// possible"). OpenCascade's join of the bore and a long helical sweep was the slow, unsure step (the bore lost, the
// parts left apart, loose edges; tried from five starts round). Here nothing is joined: the outline of the hole in a
// half plane through the axis (the bore's size up to where a groove opens, the groove's outline out and back, the
// bore again up to the next groove: one pitch of it) is swept round by screw motion, each straight piece of it one
// face from end to end (a ruled surface between the two helices its ends run along: the true shape, since a screw
// motion moves a straight piece along such a surface); closed at each end, out past the body, by a helicoid down to
// the axis and the outline's own flat face. The thread starts where `grooves` starts it (the same probes hold).
// Holes and shafts, one start; threaded from trimFrom to trimTo along the axis (the engine's, past an open end: as
// `grooves` places it), cut square there when that's inside the body. Anything else: empty and why. A shaft's: from
// its thread out to a round wall where the engine's turn reaches.
static std::atomic<bool> g_parallel{true}, g_parallelChamfer{true};
void setParallel(bool parallel, bool chamferToo) {
    const bool oneCore = std::getenv("OMAMAKE_TOOL_ONE_CORE") != nullptr;   // test only
    g_parallel = parallel && !oneCore;
    g_parallelChamfer = parallel && chamferToo && !oneCore;
}

// OMAMAKE_THREAD_STAGES (test only): each Boolean of the tool's build, its time and the window's memory (and peak) after.
static void toolStage(const char *what, std::chrono::steady_clock::time_point since) {
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
    if (!say)
        return;
    long rss = 0, peak = 0;
    if (FILE *f = std::fopen("/proc/self/status", "r")) {
        char line[256];
        while (std::fgets(line, sizeof line, f)) {
            if (!std::strncmp(line, "VmRSS:", 6))
                rss = std::atol(line + 6) / 1024;
            else if (!std::strncmp(line, "VmHWM:", 6))
                peak = std::atol(line + 6) / 1024;
        }
        std::fclose(f);
    }
    std::fprintf(stderr, "thread: tool stage %s in %.2f s; memory %ld MB (peak %ld)\n", what,
                 std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count(), rss, peak);
}

TopoDS_Shape threadedHole(const omamake::ThreadSite &s, const omamake::ThreadCut &cut, double trimFrom, double trimTo,
                          const std::vector<TopoDS_Shape> &away, double turn, std::string &why) {
    try {
        if (cut.starts != 1) {   // one outline swept a lead a turn: the other starts' grooves would be missing
            why = "more than one start";
            return {};
        }
        const double len = s.length;
        if (cut.profile.size() < 3 || !(cut.pitch > 0) || cut.starts < 1 || !(trimTo > trimFrom)) {
            why = "no thread to build";
            return {};
        }
        const double rb = cut.radiusTo > 0 ? cut.radiusTo : s.radius;
        const double pitch = cut.pitch, lead = pitch * cut.starts;
        // Where the outline crosses the bore's size: the groove's mouth, low and high.
        const std::size_t n = cut.profile.size();
        std::vector<std::pair<double, std::size_t>> cross;   // y, the edge (from vertex i to i+1)
        std::vector<gp_Pnt2d> at;
        for (std::size_t i = 0; i < n; ++i) {
            const auto &a = cut.profile[i], &b = cut.profile[(i + 1) % n];
            if ((a.x - rb) * (b.x - rb) < 0) {
                const double t = (rb - a.x) / (b.x - a.x);
                cross.push_back({a.y + t * (b.y - a.y), i});
            } else if (std::abs(a.x - rb) < 1e-9) {
                why = "the thread's outline touches the bore exactly";
                return {};
            }
        }
        if (cross.size() != 2) {
            why = "the thread's outline doesn't cross the bore twice";
            return {};
        }
        if (cross[0].first > cross[1].first)
            std::swap(cross[0], cross[1]);
        const double yLow = cross[0].first, yHigh = cross[1].first;
        if (!(yHigh < yLow + pitch - 1e-6)) {
            why = "the grooves overlap";
            return {};
        }
        // The outline from the low mouth round the groove to the high one: the vertices past the bore's size (a hole),
        // inside the turned size (a shaft).
        const auto inGroove = [&](double x) { return s.internal ? x > rb : x < rb; };
        std::vector<gp_Pnt2d> chain{gp_Pnt2d(rb, yLow)};
        {
            std::size_t i = (cross[0].second + 1) % n;
            const bool forward = inGroove(cut.profile[i].x);
            if (!forward)
                i = cross[0].second;
            for (std::size_t k = 0; k < n && inGroove(cut.profile[i].x); ++k) {
                chain.push_back(gp_Pnt2d(cut.profile[i].x, cut.profile[i].y));
                i = forward ? (i + 1) % n : (i + n - 1) % n;
            }
        }
        chain.push_back(gp_Pnt2d(rb, yHigh));
        chain.push_back(gp_Pnt2d(rb, yLow + pitch));   // the bore again, to the next groove's mouth
        double yMin = 1e18, yMax = -1e18;
        for (const auto &p : chain) {
            yMin = std::min(yMin, p.Y());
            yMax = std::max(yMax, p.Y());
        }
        // Placed as `grooves` places it: the profile square across at a radian off the seam, y0 along.
        const gp_Pnt o = pointOf(s.axisPoint);
        const gp_Dir d = dirOf(s.axisDir);
        const gp_Dir x = gp_Dir(gp_Vec(seamOf(s)).Rotated(gp_Ax1(o, d), 1.0));
        const gp_Dir y = d.Crossed(x);
        const double hand = cut.leftHand ? -1 : 1;
        double pMin = 1e18, pMax = -1e18, rOut = 0;
        for (const auto &p : cut.profile) {
            pMin = std::min(pMin, p.y);
            pMax = std::max(pMax, p.y);
            rOut = std::max(rOut, p.x);
        }
        // Closed on the inside by the axis (a hole: all of it air), on the outside of a shaft by a round wall as far
        // out as the engine's turn reaches (its sleeve, a quarter pitch past the thread, and half a millimetre: not on the turn's own wall, a millimetre out).
        const double rc = s.internal ? 0 : std::max(rOut, s.radius) + 0.25 * pitch + 0.5;
        const double y0 = trimFrom - lead - (pMax - pMin) - turn * lead;
        const auto place = [&](double r, double z, double t) {   // (r, z) of the outline, t radians along
            const double a = hand * t;
            return o.Translated((gp_Vec(x) * std::cos(a) + gp_Vec(y) * std::sin(a)) * r + gp_Vec(d) * (y0 + z + lead * t / (2 * M_PI)));
        };
        // Out past each end by a millimetre and a bit, ends and all: the bottom end reaches up to yMax + a pitch's
        // worth of turn at ts, the top end down to yMin at te.
        const double dt = 2 * M_PI * pitch / lead;           // a pitch along, in turn
        const double ts = 2 * M_PI * (-1 - y0 - yMax) / lead - dt;
        const double te = 2 * M_PI * (len + 1 - y0 - yMin) / lead;
        const int perTurn = 64 * std::max(1, cut.starts);    // a whole number of steps in dt
        const auto helix = [&](double r, double z, double t0, double t1) -> Handle(Geom_BSplineCurve) {
            const int steps = std::max(4, int(std::ceil((t1 - t0) / (2 * M_PI) * perTurn)));
            Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, steps + 1);
            Handle(TColStd_HArray1OfReal) par = new TColStd_HArray1OfReal(1, steps + 1);
            for (int i = 0; i <= steps; ++i) {
                const double t = t0 + (t1 - t0) * i / steps;
                pts->SetValue(i + 1, place(r, z, t));
                par->SetValue(i + 1, t);
            }
            GeomAPI_Interpolate fit(pts, par, false, 1e-9);
            fit.Perform();
            return fit.IsDone() ? fit.Curve() : Handle(Geom_BSplineCurve)();
        };
        const auto ruled = [&](const Handle(Geom_BSplineCurve) &a, const Handle(Geom_BSplineCurve) &b) -> TopoDS_Face {
            if (a.IsNull() || b.IsNull())
                return {};
            const Handle(Geom_Surface) surface = GeomFill::Surface(a, b);
            if (surface.IsNull())
                return {};
            BRepBuilderAPI_MakeFace face(surface, 1e-7);
            return face.IsDone() ? face.Face() : TopoDS_Face();
        };
        BRepBuilderAPI_Sewing sew(1e-5);
        std::vector<TopoDS_Face> faces;
        // The sides: each straight piece of the outline swept its whole length.
        std::vector<Handle(Geom_BSplineCurve)> along(chain.size());
        for (std::size_t i = 0; i < chain.size(); ++i)
            along[i] = helix(chain[i].X(), chain[i].Y(), ts, te);
        for (std::size_t i = 0; i + 1 < chain.size(); ++i)
            faces.push_back(ruled(along[i], along[i + 1]));
        // The ends: a helicoid from the axis out to the bore, a pitch's turn, and the outline's flat face.
        const double zLow = chain.front().Y(), zHigh = chain.back().Y();
        faces.push_back(ruled(helix(rc, zLow, ts, ts + dt), helix(rb, zLow, ts, ts + dt)));
        faces.push_back(ruled(helix(rc, zHigh, te - dt, te), helix(rb, zHigh, te - dt, te)));
        const double zMid = (zLow + zHigh) / 2;
        if (rc > 0) {   // a shaft's outer wall, its length (a hole's axis has no area); in two, as sewing joins only
                        // different faces (its top meets its own bottom a turn along)
            faces.push_back(ruled(helix(rc, zHigh, ts, te), helix(rc, zMid, ts, te)));
            faces.push_back(ruled(helix(rc, zMid, ts, te), helix(rc, zLow, ts, te)));
        }
        for (const double t : {ts, te}) {
            BRepBuilderAPI_MakePolygon outline;
            outline.Add(place(rc, zLow, t));
            for (const auto &p : chain)
                outline.Add(place(p.X(), p.Y(), t));
            outline.Add(place(rc, zHigh, t));
            if (rc > 0)
                outline.Add(place(rc, zMid, t));
            outline.Close();
            BRepBuilderAPI_MakeFace flat(outline.Wire(), true);
            faces.push_back(flat.IsDone() ? flat.Face() : TopoDS_Face());
        }
        for (const TopoDS_Face &f : faces) {
            if (f.IsNull()) {
                why = "a face of the threaded hole couldn't be made";
                return {};
            }
            sew.Add(f);
        }
        sew.Perform();
        TopoDS_Shell shell;
        int shells = 0;
        for (TopExp_Explorer e(sew.SewedShape(), TopAbs_SHELL); e.More(); e.Next(), ++shells)
            shell = TopoDS::Shell(e.Current());
        if (shells != 1 || sew.NbFreeEdges() > 0) {
            why = "the threaded hole's faces didn't close (" + std::to_string(shells) + " shell(s), " + std::to_string(sew.NbFreeEdges()) + " free edge(s))";
            for (int i = 1; i <= sew.NbFreeEdges() && i <= 4; ++i) {   // where, in the axis' own terms (r, along)
                BRepAdaptor_Curve e(sew.FreeEdge(i));
                for (const double u : {e.FirstParameter(), e.LastParameter()}) {
                    const gp_Vec v(o, e.Value(u));
                    const double along = v.Dot(gp_Vec(d));
                    char at[64];
                    std::snprintf(at, sizeof at, " (r %.3f, %.3f)", (v - gp_Vec(d) * along).Magnitude(), along);
                    why += at;
                }
            }
            return {};
        }
        BRepBuilderAPI_MakeSolid made(shell);
        TopoDS_Solid solid = made.Solid();
        if (!BRepLib::OrientClosedSolid(solid)) {
            why = "the threaded hole couldn't be turned the right way out";
            return {};
        }
        // Ending inside the body (a blind hole, a shaft up to a shoulder, Start or End set, the clearance bore; owner,
        // 2026-11-20): the thread cut square where it ends, as Fusion's modelled threads end, joined with the plain
        // bore / turn past it (`away`, as the engine's other way joins them). The plain pieces are first cut back to
        // where the thread isn't, so the two only touch: overlapping, the join took 12 s for a 2 in blind hole,
        // touching 1.3 s, the same volume to 0.01 mm3 (history/tools/probes/threadbench/direct.cpp blind). Down a
        // clearance bore the thread starts on its floor. Small Booleans on this tool alone, never on the body.
        // A shaft's Start chamfered (owner, 2026-11-21): its ring (the engine's last `away`) joined whole, as the
        // countersink's cone is, so the thread runs out onto the chamfer.
        const std::size_t rings = s.internal ? 0 : std::min<std::size_t>(std::size_t(shaftEnds(s, cut).rings), away.size());
        const bool chamfered = rings > 0;
        // A big chamfer (owner, 2026-11-21: 0.4 in on 22 one-inch shafts ran out of memory): where its cone is already
        // inside the grooves' bottom, it takes every bit of metal the thread would, so the thread stops there (a
        // twentieth of a pitch further in, so its end lies wholly inside the chamfer's ring). The same solid; the
        // cut into the body then crosses the cone for under a turn, not three or more (56 s and 1.1 GB, one cut).
        double keepFrom = trimFrom, keepTo = trimTo;
        if (chamfered) {
            double grooveMin = 1e18;
            for (const auto &p : chain)
                grooveMin = std::min(grooveMin, p.X());
            const ShaftEnds e = shaftEnds(s, cut);
            const double z0 = grooveMin - e.chamferEnd - 0.05 * pitch;
            if (z0 > 0.1 * pitch) {
                if (e.chamfer[0])
                    keepFrom = std::max(keepFrom, z0);
                if (e.chamfer[1])
                    keepTo = std::min(keepTo, len - z0);
            }
        }
        const auto isRing = [&](const TopoDS_Shape &q) { return &q >= &away[away.size() - rings]; };
        const auto withChamfer = [&](const TopoDS_Shape &tool) -> TopoDS_Shape {
            if (!chamfered)
                return tool;
            BRepAlgoAPI_Fuse fuse;
            TopTools_ListOfShape a, t;
            a.Append(tool);
            for (std::size_t i = away.size() - rings; i < away.size(); ++i)
                t.Append(away[i]);
            fuse.SetArguments(a);
            fuse.SetTools(t);
            fuse.SetRunParallel(g_parallelChamfer);   // its own room (setParallel)
            fuse.SetUseOBB(true);
            Handle(omamake::BreakCheck) fuseCheck = new omamake::BreakCheck;   // a newer preview stops it at once
            const auto c0 = std::chrono::steady_clock::now();
            fuse.Build(fuseCheck->Start());
            toolStage(g_parallelChamfer ? "chamfer rings joined (every core)" : "chamfer rings joined (one core)", c0);
            if (!fuse.IsDone() || fuse.HasErrors())
                return {};
            return fuse.Shape();
        };
        if (!(s.openStart && s.openEnd && keepFrom < 1e-9 && keepTo > len - 1e-9)) {
            // Down a countersink the thread starts inside its cone, where the cone is just wider than the thread's
            // grooves (all air above), and the cone is joined to it whole: the cone runs into the thread's flanks
            // with no ring between (owner, 2026-11-21: "continous face from the countersunk face to the start of the thread").
            // (The thread starting at the countersink's floor: below it, in a clearance bore or the plain drilled
            // hole, the cone is cut back as the other bores are.)
            const double hd = cut.headEnd();
            const bool sunk = s.internal && cut.boreTopRadius > cut.boreRadius && hd > 1e-7 && hd >= cut.from - 1e-7;
            const double sunkFrom = sunk ? hd - (rOut + 0.05 - cut.boreRadius) * hd / (cut.boreTopRadius - cut.boreRadius) : 0;
            const double lo = sunk ? std::max(trimFrom, sunkFrom)
                            : s.internal && cut.boreRadius > 0 && cut.from > 1e-7 ? std::max(trimFrom, cut.from) : trimFrom, hi = trimTo;
            // the thread itself: to its length, short of a big chamfer (above); the plain bores past it: as before
            const double keepLo = std::max(lo, keepFrom), keepHi = std::min(hi, keepTo);
            const double rTrim = (rc > 0 ? rc : rOut) + 1;
            BRepAlgoAPI_Common keep;   // on every core (a countersunk 1/4-20 UNC's tool: 6.3 s one at a time, 3.4 s so)
            {
                TopTools_ListOfShape a, t;
                a.Append(solid);
                t.Append(cylinder(s, rTrim, keepLo, keepHi));
                keep.SetArguments(a);
                keep.SetTools(t);
                keep.SetRunParallel(g_parallel);
                keep.SetUseOBB(true);
                Handle(omamake::BreakCheck) keepCheck = new omamake::BreakCheck;   // a newer preview stops it at once
                const auto k0 = std::chrono::steady_clock::now();
                keep.Build(keepCheck->Start());
                toolStage("cut to its length", k0);
            }
            if (!keep.IsDone() || keep.HasErrors()) {
                why = "the thread couldn't be cut to its length";
                return {};
            }
            TopoDS_Shape tool = keep.Shape();
            TopTools_ListOfShape first, rest;
            first.Append(tool);
            for (const TopoDS_Shape &q : away) {
                if ((sunk && &q == &away.back()) || (chamfered && isRing(q))) {   // the countersink's cone, the chamfers: joined whole
                    rest.Append(q);
                    continue;
                }
                Bnd_Box b;
                BRepBndLib::Add(q, b);
                const double reach = std::sqrt(b.SquareExtent()) + rTrim;
                BRepAlgoAPI_Cut past(q, cylinder(s, reach, lo, hi));
                if (!past.IsDone() || past.HasErrors()) {
                    why = "the plain bore past the thread couldn't be cut back";
                    return {};
                }
                if (TopExp_Explorer(past.Shape(), TopAbs_SOLID).More())
                    rest.Append(past.Shape());
            }
            if (!rest.IsEmpty()) {
                BRepAlgoAPI_Fuse fuse;
                fuse.SetArguments(first);
                fuse.SetTools(rest);
                fuse.SetRunParallel(g_parallel);
                fuse.SetUseOBB(true);
                Handle(omamake::BreakCheck) fuseCheck = new omamake::BreakCheck;   // a newer preview stops it at once
                const auto f0 = std::chrono::steady_clock::now();
                fuse.Build(fuseCheck->Start());
                toolStage("joined to the rest", f0);
                if (!fuse.IsDone() || fuse.HasErrors()) {
                    why = "the thread and the plain bore past it didn't join";
                    return {};
                }
                tool = fuse.Shape();
            }
            int solids = 0;
            for (TopExp_Explorer e(tool, TopAbs_SOLID); e.More(); e.Next())
                ++solids;
            if (solids != 1 || !BRepCheck_Analyzer(tool).IsValid()) {
                why = "the thread cut to its length came out " + std::to_string(solids) + " solid(s), or not valid";
                return {};
            }
            return tool;
        }
        if (chamfered) {
            const TopoDS_Shape tool = withChamfer(solid);
            int solids = 0;
            for (TopExp_Explorer e(tool, TopAbs_SOLID); e.More(); e.Next())
                ++solids;
            if (tool.IsNull() || solids != 1 || !BRepCheck_Analyzer(tool).IsValid()) {
                why = "the thread and its chamfer didn't join as one valid solid";
                return {};
            }
            return tool;
        }
        return solid;
    } catch (const Standard_Failure &f) {
        why = std::string("the threaded hole couldn't be built: ") + (f.GetMessageString() ? f.GetMessageString() : "");
        return {};
    }
}

} // namespace thread
