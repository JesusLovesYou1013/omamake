#include "deleteedge.h"

// Delete Edge: see deleteedge.h. The way it was found (history/2026-12-11_delete-edge.md, probes/sprue/heal2.cpp):
// - The faces joined across deleted edges are a group; each group becomes one face.
// - Its surface: the group's "rails", the outer edges that touch no deleted edge (a split band's very top and very
//   bottom), with straight lines between them (OpenCascade's ruled surface: exact through both, no bow), named a true
//   plane, cylinder or cone where it is one to a millionth of a mm. No two rails (one side in many pieces): the group's
//   own face whose surface, carried on, the others lie nearest.
// - Where a corner is left with just two outer edges (the faces on both sides joined), those two become one edge: a
//   straight line where both were straight to 1 um, else a curve through their own points (it follows them; a curve
//   from the ends' slopes alone bowed 0.03 mm).
// - The faces sewn back together; the result must check out as a valid solid.
// OpenCascade's own defeaturing (BRepAlgoAPI_Defeaturing) was tried first and dropped: it gives up once a neighbour
// was joined already (the faces then meet exactly tangent), and a smooth patch (BRepOffsetAPI_MakeFilling) was a blend,
// which the owner ruled out.

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFill.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepTools_ReShape.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <ShapeAnalysis.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <cstdlib>
#include <TopLoc_Location.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <ElSLib.hxx>
#include <ShapeAnalysis_Edge.hxx>
#include <BRepLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRep_Builder.hxx>
#include <Geom_BoundedCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <GeomProjLib.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopTools_MapOfShape.hxx>
#include <gp_Vec2d.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <BRep_TVertex.hxx>
#include <gp_Dir2d.hxx>
#include <Geom2d_Curve.hxx>
#include <BRep_TEdge.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_Line.hxx>
#include <Geom_BSplineSurface.hxx>
#include <gp_Cone.hxx>
#include <TopAbs.hxx>
#include <Geom_SweptSurface.hxx>
#include <Geom_ElementarySurface.hxx>
#include <GeomConvert_SurfToAnaSurf.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <GeomLib.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomAPI_IntSS.hxx>
#include <GeomAPI_IntCS.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <ShapeAnalysis_CanonicalRecognition.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Shape.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <gp_Lin.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>

namespace deleteedge {
namespace {

constexpr double kStraight = 1e-3;     // mm: two joined pieces this near their chords become one straight line
constexpr double kKindTol = 1e-6;      // mm: a ruled surface this near a plane, cylinder or cone is that surface
constexpr double kSewTol = 1e-2;       // mm: sewing the new faces in (the faces move at most a few um)
// The most a face may move for a delete (owner, 2026-12-11): an eighth of an inch. A delete that needs more isn't a
// split line being tidied away but a change of shape, so it's refused with how far it would have been.
constexpr double kMostMove = 25.4 / 8;
bool tooFar(double moved, std::string &why) {
    if (moved <= kMostMove)
        return false;
    char line[200];
    std::snprintf(line, sizeof line, "joining these faces would move them %.4f in (%.3f mm); Delete Edge moves faces at most 1/8 in (0.125 in)",
                  moved / 25.4, moved);
    why = line;
    return true;
}
constexpr int kSamples = 20;

double volumeOf(const TopoDS_Shape &s) {
    GProp_GProps g;
    BRepGProp::VolumeProperties(s, g);
    return g.Mass();
}

gp_Pnt at(const BRepAdaptor_Curve &c, double t) { return c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * t); }

// How far the edge is from p (sampled: picking is by the edge's middle, so this only has to tell edges apart).
double gapTo(const TopoDS_Edge &e, const gp_Pnt &p) {
    BRepAdaptor_Curve c(e);
    double best = 1e300;
    for (int k = 0; k <= 64; ++k)
        best = std::min(best, p.Distance(at(c, k / 64.0)));
    return best;
}

bool straight(const TopoDS_Edge &e) {
    BRepAdaptor_Curve c(e);
    const gp_Pnt a = at(c, 0), b = at(c, 1);
    if (a.Distance(b) < 1e-9)
        return false;
    const gp_Lin l(a, gp_Vec(a, b));
    for (int j = 1; j < kSamples; ++j)
        if (l.Distance(at(c, double(j) / kSamples)) > kStraight)
            return false;
    return true;
}


// The faces, with the joined ones in place, sewn into a solid and checked: valid, and its volume near the old one.
// `room`: the most the volume can change, from the joined faces' area times how far they moved; a larger change
// means the faces closed up round something else.
TopoDS_Shape closeUp(const TopoDS_Shape &replaced, double before, double room, std::string &why) {
    char line[200];
    BRepBuilderAPI_Sewing sew(kSewTol);
    for (TopExp_Explorer x(replaced, TopAbs_FACE); x.More(); x.Next())
        sew.Add(x.Current());
    sew.Perform();
    if (sew.NbFreeEdges()) {
        std::snprintf(line, sizeof line, "the joined face doesn't meet its neighbours all round (%d gap(s) left; a line running into a round corner where it meets a flat exactly smooth isn't joined yet)", sew.NbFreeEdges());
        why = line;
        return {};
    }
    BRepBuilderAPI_MakeSolid make;
    for (TopExp_Explorer x(sew.SewedShape(), TopAbs_SHELL); x.More(); x.Next())
        make.Add(TopoDS::Shell(x.Current()));
    if (!make.IsDone()) {
        why = "the joined faces don't close round a solid";
        return {};
    }
    // Each edge's stated tolerance covers how far its curves on its faces really are from its own curve (a curve
    // OpenCascade projected can be further out than the edge says, and the fillet's walk breaks on that).
    {
        ShapeAnalysis_Edge check;
        for (TopExp_Explorer f(make.Solid(), TopAbs_FACE); f.More(); f.Next())
            for (TopExp_Explorer x(f.Current(), TopAbs_EDGE); x.More(); x.Next()) {
                double gap = 0;
                const TopoDS_Edge e = TopoDS::Edge(x.Current());
                if (check.CheckSameParameter(e, TopoDS::Face(f.Current()), gap) && gap > BRep_Tool::Tolerance(e))
                    BRep_Builder().UpdateEdge(e, gap * 1.01);
            }
        BRepLib::UpdateTolerances(make.Solid(), Standard_False);   // corners cover their edges (never tightened)
    }
    // Repaired only if it needs it: ShapeFix_Shape also moves round faces' curves a turn, which OpenCascade's fillet
    // then trips on (a cone face moved a turn failed its fillet at one corner where the untouched one didn't).
    TopoDS_Shape solid = make.Solid();
    if (!BRepCheck_Analyzer(solid).IsValid()) {
        ShapeFix_Shape fixAll(solid);
        fixAll.Perform();
        solid = fixAll.Shape();
    }
    if (!BRepCheck_Analyzer(solid).IsValid()) {
        why = "the result doesn't check out as a valid solid";
        return {};
    }
    const double after = volumeOf(solid);
    if (!(after > 0) || std::abs(after - before) > room) {
        std::snprintf(line, sizeof line, "the volume would change from %.5f to %.5f cubic in, more than the faces moving could (%.5f): not a join",
                      before / 16387.064, after / 16387.064, room / 16387.064);
        why = line;
        return {};
    }
    return solid;
}

TopoDS_Shape report(const TopoDS_Shape &solid, std::size_t pieces, std::size_t groups, int facesBefore, double moved, std::string &log) {
    char line[300];
    int nf = 0;
    for (TopExp_Explorer x(solid, TopAbs_FACE); x.More(); x.Next())
        ++nf;
    std::snprintf(line, sizeof line, "%zu edge piece(s) deleted, %zu face group(s) joined; faces %d -> %d; faces moved at most %.7f mm (%.8f in); volume -> %.6f mm3",
                  pieces, groups, facesBefore, nf, moved, moved / 25.4, volumeOf(solid));
    log += line;
    return solid;
}

// ---- Extending the long faces (2026-12-11, after the owner's real-world test) ----------------------------------------
// Each joined group keeps its LONG face's own exact surface (the biggest face: the drafted side, the cone of a lobe);
// the thin faces past the deleted edges (a split band) go, and the long face is carried on through to the face beyond
// (the top). Two long faces that met smoothly (an arm's flat into its round tip) still meet exactly so: their seam is
// the same curve carried on. A surface built new from a group's own outer edges (the first way) met its neighbours up
// to 0.07 degrees off smooth, and OpenCascade's fillet can't roll across such a kink (the owner's cut + 0.05 in round
// broke). New corners: the carried-on seam meets the face beyond; new edges: where the long surface meets that face.

// A copy of the curve under `e` that reaches past its ends (lines and circles already do; a spline is extended at
// both ends by `by` mm, smoothly).
Handle(Geom_Curve) reaching(const TopoDS_Edge &e, double by) {
    double f, l;
    Handle(Geom_Curve) c = BRep_Tool::Curve(e, f, l);
    if (c.IsNull())
        return c;
    while (auto t = Handle(Geom_TrimmedCurve)::DownCast(c))
        c = t->BasisCurve();
    // A spline that is a straight line (every control point on one line within 1e-9 mm, as a loft's corner gives):
    // carried on as that exact line, as a part made whole would have it (stretched as a spline, a fillet across it
    // failed where the whole part's didn't).
    if (auto sp = Handle(Geom_BSplineCurve)::DownCast(c)) {
        const gp_Pnt p0 = sp->Pole(1), p1 = sp->Pole(sp->NbPoles());
        bool line = p0.Distance(p1) > 1e-6;
        for (int i = 2; i < sp->NbPoles() && line; ++i)
            line = gp_Lin(p0, gp_Vec(p0, p1)).Distance(sp->Pole(i)) < 1e-9;
        if (line)
            return new Geom_Line(p0, gp_Vec(p0, p1));
    }
    if (c->IsKind(STANDARD_TYPE(Geom_BoundedCurve))) {
        Handle(Geom_BoundedCurve) b = Handle(Geom_BoundedCurve)::DownCast(c->Copy());
        const gp_Pnt p0 = b->StartPoint(), p1 = b->EndPoint();
        gp_Vec d0 = b->DN(b->FirstParameter(), 1), d1 = b->DN(b->LastParameter(), 1);
        if (d0.Magnitude() > 1e-12 && d1.Magnitude() > 1e-12) {
            GeomLib::ExtendCurveToPoint(b, p1.Translated(d1.Normalized() * by), 1, Standard_True);
            GeomLib::ExtendCurveToPoint(b, p0.Translated(-d0.Normalized() * by), 1, Standard_False);
        }
        return b;
    }
    return c;
}

// The parameter on `c` nearest `p` (and how far): the curve's own range for a bounded one.
bool paramOn(const Handle(Geom_Curve) &c, const gp_Pnt &p, double &t, double &gap) {
    GeomAPI_ProjectPointOnCurve pr(p, c);
    if (!pr.NbPoints())
        return false;
    t = pr.LowerDistanceParameter();
    gap = pr.LowerDistance();
    return true;
}

// An edge on `c` from `a` to `b` (in that direction), the part of `c` passing nearest `hint` when `c` is closed.
// The corners' tolerances grow to cover any gap to the curve.
TopoDS_Edge edgeOn(const Handle(Geom_Curve) &c, const TopoDS_Vertex &a, const TopoDS_Vertex &b, const gp_Pnt &hint, std::string &why) {
    double ta, tb, ga, gb;
    if (!paramOn(c, BRep_Tool::Pnt(a), ta, ga) || !paramOn(c, BRep_Tool::Pnt(b), tb, gb)) {
        why = "a new edge's corner isn't on its curve";
        return {};
    }
    BRep_Builder bb;
    bb.UpdateVertex(a, std::max(BRep_Tool::Tolerance(a), ga * 1.01 + 1e-7));
    bb.UpdateVertex(b, std::max(BRep_Tool::Tolerance(b), gb * 1.01 + 1e-7));
    bool backwards = ta > tb;
    if (c->IsPeriodic()) {
        const double T = c->Period();
        double hint_t, hg;
        paramOn(c, hint, hint_t, hg);
        // the arc a -> b going up (b lifted past a) or the arc b -> a going up; the one through the hint
        double b_up = tb;
        while (b_up <= ta)
            b_up += T;
        double h = hint_t;
        while (h < ta)
            h += T;
        backwards = !(h <= b_up);
        if (!backwards)
            tb = b_up;
        else {
            while (ta <= tb)
                ta += T;
        }
    }
    // A spline is cut down to just the piece used (an extended one reaches well past it), so the edge's curves on its
    // faces are made over that piece alone.
    Handle(Geom_Curve) use = c;
    if (auto sp = Handle(Geom_BSplineCurve)::DownCast(c)) {
        Handle(Geom_BSplineCurve) piece = Handle(Geom_BSplineCurve)::DownCast(sp->Copy());
        piece->Segment(std::min(ta, tb), std::max(ta, tb));
        use = piece;
    }
    BRepBuilderAPI_MakeEdge me = backwards ? BRepBuilderAPI_MakeEdge(use, b, a, tb, ta) : BRepBuilderAPI_MakeEdge(use, a, b, ta, tb);
    if (!me.IsDone()) {
        why = "a new edge couldn't be made on its curve";
        return {};
    }
    TopoDS_Edge e = me.Edge();
    return backwards ? TopoDS::Edge(e.Reversed()) : e;
}

// An edge's curve on a face's surface made here: 81 points of the edge's own curve placed exactly on the surface
// (an analytic one: plane, cylinder, cone; a point a few um off it goes to its nearest point there) and a 2D curve
// through them at the same parameters, so the edge and its curve on the face run in step to well under a millionth
// of a mm, or the edge's tolerance covers how far off the surface it runs (a seam carried on beside a band). OpenCascade's own projection (what MakeFace /
// ShapeFix use) left a seam carried up a cone 5e-5 mm out, and the fillet's walk broke on it.
void addCurveOn(const TopoDS_Edge &e, const TopoDS_Face &f) {
    double f3, l3;
    const Handle(Geom_Curve) c = BRep_Tool::Curve(e, f3, l3);
    TopLoc_Location loc;
    const Handle(Geom_Surface) S = BRep_Tool::Surface(f, loc);
    if (c.IsNull() || S.IsNull() || !loc.IsIdentity())
        return;
    GeomAdaptor_Surface su(S);
    if (su.GetType() != GeomAbs_Plane && su.GetType() != GeomAbs_Cylinder && su.GetType() != GeomAbs_Cone)
        return;
    double fx, lx;
    if (!BRep_Tool::CurveOnSurface(e, f, fx, lx).IsNull())
        return;
    constexpr int N = 81;
    Handle(TColgp_HArray1OfPnt2d) uvs = new TColgp_HArray1OfPnt2d(1, N);
    Handle(TColStd_HArray1OfReal) ats = new TColStd_HArray1OfReal(1, N);
    TColgp_Array1OfPnt2d &uv = uvs->ChangeArray1();
    TColStd_Array1OfReal &at = ats->ChangeArray1();
    double worst = 0;
    for (int i = 1; i <= N; ++i) {
        const double t = f3 + (l3 - f3) * (i - 1) / (N - 1);
        const gp_Pnt p = c->Value(t);
        double u = 0, v = 0;
        switch (su.GetType()) {
        case GeomAbs_Plane: ElSLib::Parameters(su.Plane(), p, u, v); break;
        case GeomAbs_Cylinder: ElSLib::Parameters(su.Cylinder(), p, u, v); break;
        default: ElSLib::Parameters(su.Cone(), p, u, v); break;
        }
        if (i > 1 && su.IsUPeriodic()) {   // one unbroken run of u
            const double prev = uv(i - 1).X();
            while (u - prev > M_PI)
                u -= 2 * M_PI;
            while (prev - u > M_PI)
                u += 2 * M_PI;
        }
        uv(i) = gp_Pnt2d(u, v);
        at(i) = t;
        worst = std::max(worst, p.Distance(S->Value(u, v)));
    }
    if (worst > kSewTol)   // the curve isn't along this surface: leave it to OpenCascade
        return;
    if (su.IsUPeriodic()) {   // the turn the face itself is drawn in
        double u0, u1, v0, v1;
        BRepTools::UVBounds(f, u0, u1, v0, v1);
        const double mid = (uv(1).X() + uv(N).X()) / 2;
        const double shift = 2 * M_PI * std::round(((u0 + u1) / 2 - mid) / (2 * M_PI));
        for (int i = 1; i <= N; ++i)
            uv(i).SetX(uv(i).X() + shift);
    }
    const auto gapOf = [&](const Handle(Geom2d_Curve) &pc) {
        double g = 0;
        for (int i = 0; i <= 4 * N; ++i) {
            const double t = f3 + (l3 - f3) * i / (4 * N);
            const gp_Pnt2d q = pc->Value(t);
            g = std::max(g, c->Value(t).Distance(S->Value(q.X(), q.Y())));
        }
        return g;
    };
    // The exact curve on the face where there is one (a line on a plane, a straight line along a round face, a circle
    // round one), as a part made whole would have: OpenCascade's fillet can fail along a fitted one where it doesn't on
    // the exact one (a slot's rim fillet on a joined 30-degree taper). Put in the face's own turn; a fitted curve
    // otherwise.
    Handle(Geom2d_Curve) pc;
    try {
        Handle(Geom2d_Curve) exact = GeomProjLib::Curve2d(c, f3, l3, S);
        while (!exact.IsNull() && !Handle(Geom2d_TrimmedCurve)::DownCast(exact).IsNull())
            exact = Handle(Geom2d_TrimmedCurve)::DownCast(exact)->BasisCurve();
        if (!exact.IsNull() && (exact->IsKind(STANDARD_TYPE(Geom2d_Line)) || exact->IsKind(STANDARD_TYPE(Geom2d_Circle)))) {
            if (su.IsUPeriodic()) {
                const double du = uv(1).X() - exact->Value(f3).X();
                if (std::abs(du) > 1e-9)
                    exact->Translate(gp_Vec2d(2 * M_PI * std::round(du / (2 * M_PI)), 0));
            }
            if (exact->Value(f3).Distance(uv(1)) < 1e-6 && exact->Value(l3).Distance(uv(N)) < 1e-6 && gapOf(exact) < 1e-7)
                pc = exact;
        }
    } catch (const Standard_Failure &) {
    }
    if (pc.IsNull()) {
        Geom2dAPI_Interpolate fit(uvs, ats, Standard_False, 1e-12);
        fit.Perform();
        if (!fit.IsDone())
            return;
        pc = fit.Curve();
    }
    const double gap = gapOf(pc);
    BRep_Builder bb;
    bb.UpdateEdge(e, pc, f, std::max(BRep_Tool::Tolerance(e), gap * 1.01 + 1e-9));
    bb.Range(e, f, f3, l3);
}

// A seam OpenCascade's face fixer made on a round face (cylinder or cone) is an approximation (a spline 1e-5 mm off),
// and its fillets and cuts trip on it: it is made exact again, the straight line it stands for, with exact straight
// curves on the face at both its turns.
void exactSeams(const TopoDS_Face &f) {
    GeomAdaptor_Surface su(BRep_Tool::Surface(f));
    if (su.GetType() != GeomAbs_Cylinder && su.GetType() != GeomAbs_Cone)
        return;
    TopLoc_Location loc;
    const Handle(Geom_Surface) S = BRep_Tool::Surface(f, loc);
    if (!loc.IsIdentity())
        return;
    for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        if (!BRep_Tool::IsClosed(e, f) || e.Orientation() != TopAbs_FORWARD)
            continue;
        double t0, t1;
        const Handle(Geom2d_Curve) c1 = BRep_Tool::CurveOnSurface(e, f, t0, t1);
        const Handle(Geom2d_Curve) c2 = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Reversed()), f, t0, t1);
        if (c1.IsNull() || c2.IsNull() || !(t1 > t0))
            continue;
        const gp_Pnt2d a1 = c1->Value(t0), b1 = c1->Value(t1), a2 = c2->Value(t0);
        if (std::abs(a1.X() - b1.X()) > 1e-9)   // not along the surface's straight lines
            continue;
        const double dv = (b1.Y() - a1.Y()) / (t1 - t0);
        const gp_Pnt p0 = S->Value(a1.X(), a1.Y()), p1 = S->Value(b1.X(), b1.Y());
        if (std::abs(std::abs(dv) - 1) > 1e-9 || std::abs(p0.Distance(p1) - (t1 - t0)) > 1e-9)   // its parameter isn't length
            continue;
        const gp_Dir d(gp_Vec(p0, p1));
        Handle(Geom_Line) line = new Geom_Line(gp_Pnt(p0.XYZ() - d.XYZ() * t0), d);
        BRep_Builder bb;
        bb.UpdateEdge(e, line, 1e-7);
        const gp_Dir2d up(0, dv > 0 ? 1 : -1);
        Handle(Geom2d_Line) l1 = new Geom2d_Line(gp_Pnt2d(a1.X(), a1.Y() - (dv > 0 ? 1 : -1) * t0), up);
        Handle(Geom2d_Line) l2 = new Geom2d_Line(gp_Pnt2d(a2.X(), a1.Y() - (dv > 0 ? 1 : -1) * t0), up);
        bb.UpdateEdge(e, l1, l2, f, 1e-7);
        bb.Range(e, t0, t1);
        Handle(BRep_TEdge)::DownCast(e.TShape())->Tolerance(1e-7);
        bb.SameParameter(e, Standard_True);
        bb.SameRange(e, Standard_True);
        // Its corners back to what their edges need (the fixer left them at its own 1e-5 mm).
        TopoDS_Vertex v0, v1;
        TopExp::Vertices(e, v0, v1);
        for (const TopoDS_Vertex &v : {v0, v1}) {
            double need = 1e-7;
            for (TopExp_Explorer y(f, TopAbs_EDGE); y.More(); y.Next()) {
                TopoDS_Vertex p, q;
                TopExp::Vertices(TopoDS::Edge(y.Current()), p, q);
                if (p.IsSame(v) || q.IsSame(v))
                    need = std::max(need, BRep_Tool::Tolerance(TopoDS::Edge(y.Current())));
            }
            Handle(BRep_TVertex)::DownCast(v.TShape())->Tolerance(need);
        }
    }
}

// Where `c` meets surface `s`, nearest `near` (within `reach` mm).
bool meets(const Handle(Geom_Curve) &c, const Handle(Geom_Surface) &s, const gp_Pnt &near, double reach, gp_Pnt &out) {
    GeomAPI_IntCS x(c, s);
    if (!x.IsDone())
        return false;
    double best = reach;
    bool found = false;
    for (int i = 1; i <= x.NbPoints(); ++i)
        if (const double d = x.Point(i).Distance(near); d < best)
            best = d, out = x.Point(i), found = true;
    return found;
}

// The curve where two surfaces meet that passes nearest `near` (within `reach`).
Handle(Geom_Curve) meeting(const Handle(Geom_Surface) &a, const Handle(Geom_Surface) &b, const gp_Pnt &near, double reach) {
    GeomAPI_IntSS x(a, b, 1e-7);
    Handle(Geom_Curve) best;
    if (!x.IsDone())
        return best;
    double gap = reach;
    for (int i = 1; i <= x.NbLines(); ++i) {
        double t, g;
        if (paramOn(x.Line(i), near, t, g) && g < gap)
            gap = g, best = x.Line(i);
    }
    while (!best.IsNull() && Handle(Geom_TrimmedCurve)::DownCast(best))
        best = Handle(Geom_TrimmedCurve)::DownCast(best)->BasisCurve();
    return best;
}

// Whether face b lies on face a's very surface, facing the same way: 9 x 9 points of b within 1e-7 mm of a's whole
// surface (as a split face leaves, or a file that wrote one surface twice). Exact, no blending.
bool onSameSurface(const TopoDS_Face &a, const TopoDS_Face &b) {
    Handle(Geom_Surface) sa = BRep_Tool::Surface(a);
    while (Handle(Geom_RectangularTrimmedSurface) t = Handle(Geom_RectangularTrimmedSurface)::DownCast(sa))
        sa = t->BasisSurface();
    BRepAdaptor_Surface sb(b);
    double u0, u1, v0, v1;
    BRepTools::UVBounds(b, u0, u1, v0, v1);
    for (int i = 0; i <= 8; ++i)
        for (int j = 0; j <= 8; ++j) {
            gp_Pnt p;
            gp_Vec du, dv;
            sb.D1(u0 + (u1 - u0) * i / 8, v0 + (v1 - v0) * j / 8, p, du, dv);
            GeomAPI_ProjectPointOnSurf on(p, sa);
            if (!on.NbPoints() || on.LowerDistance() > 1e-7)
                return false;
            double u, v;
            on.LowerDistanceParameters(u, v);
            gp_Pnt q;
            gp_Vec eu, ev;
            sa->D1(u, v, q, eu, ev);
            gp_Vec na = eu.Crossed(ev), nb = du.Crossed(dv);
            if (na.Magnitude() < 1e-12 || nb.Magnitude() < 1e-12)
                continue;   // a cone's tip
            if (a.Orientation() == TopAbs_REVERSED)
                na.Reverse();
            if (b.Orientation() == TopAbs_REVERSED)
                nb.Reverse();
            if (na.Normalized().Dot(nb.Normalized()) < 1 - 1e-9)
                return false;
        }
    return true;
}

gp_Pnt middleOf(const TopoDS_Edge &e) {
    BRepAdaptor_Curve c(e);
    return c.Value((c.FirstParameter() + c.LastParameter()) / 2);
}

// The joined groups' faces made again with their long faces carried on; the body with them in place (not yet sewn),
// or null and why (a shape this way doesn't cover yet). `moved`: how far the thin faces' surface was from the long one.
TopoDS_Shape extendJoin(const TopoDS_Shape &body, const TopTools_IndexedMapOfShape &faces, const TopTools_IndexedMapOfShape &edges,
                        const TopTools_IndexedDataMapOfShapeListOfShape &e2f, const TopTools_IndexedDataMapOfShapeListOfShape &v2e,
                        const std::set<int> &del, const std::map<int, std::vector<int>> &groups, std::string &why, std::string &log, double &moved,
                        bool &cannot) {
    char line[300];
    // The long face of each group, and which group each face is in.
    // The long face is the one meeting its neighbours smoothly along the most length (it is the one the part was
    // drawn with: a flat running into a round corner tangent, where a wedge planed off it meets that corner at a kink);
    // where none or all do alike, the largest.
    std::map<int, int> groupOf, longOf;   // face -> group; group -> its long face
    for (const auto &[g, fs] : groups)
        for (const int f : fs)
            groupOf[f] = g;
    const auto normalAt = [](const TopoDS_Edge &e, const TopoDS_Face &f, double t, gp_Vec &n) {
        double a, b;
        const Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(e, f, a, b);
        if (pc.IsNull())
            return false;
        const gp_Pnt2d uv = pc->Value(a + (b - a) * t);
        gp_Pnt p;
        gp_Vec du, dv;
        BRepAdaptor_Surface(f, Standard_False).D1(uv.X(), uv.Y(), p, du, dv);
        n = du.Crossed(dv);
        if (n.Magnitude() < 1e-12)
            return false;
        if (f.Orientation() == TopAbs_REVERSED)
            n.Reverse();
        return true;
    };
    for (const auto &[g, fs] : groups) {
        double bestSmooth = -1, bestArea = -1;
        for (const int f : fs) {
            double smooth = 0;
            for (TopExp_Explorer x(faces(f), TopAbs_EDGE); x.More(); x.Next()) {
                const TopoDS_Edge e = TopoDS::Edge(x.Current());
                const int ei = edges.FindIndex(e);
                if (!ei || del.count(ei) || BRep_Tool::Degenerated(e))
                    continue;
                int other = 0;
                for (const TopoDS_Shape &y : e2f.FindFromKey(e))
                    if (faces.FindIndex(y) != f)
                        other = faces.FindIndex(y);
                if (!other || (groupOf.count(other) && groupOf[other] == g))
                    continue;
                bool all = true;
                for (const double t : {0.25, 0.5, 0.75}) {
                    gp_Vec n1, n2;
                    if (!normalAt(e, TopoDS::Face(faces(f)), t, n1) || !normalAt(e, TopoDS::Face(faces(other)), t, n2) || n1.Angle(n2) > M_PI / 180)
                        all = false;
                }
                if (all) {
                    GProp_GProps l;
                    BRepGProp::LinearProperties(e, l);
                    smooth += l.Mass();
                }
            }
            GProp_GProps p;
            BRepGProp::SurfaceProperties(faces(f), p);
            if (smooth > bestSmooth + 1e-6 || (std::abs(smooth - bestSmooth) <= 1e-6 && p.Mass() > bestArea))
                bestSmooth = smooth, bestArea = p.Mass(), longOf[g] = f;
        }
    }
    const auto faceNo = [&faces](const TopoDS_Shape &f) { return faces.FindIndex(f); };
    const auto across = [&](const TopoDS_Shape &e, int f) {   // the face on the other side of edge e from face f
        for (const TopoDS_Shape &x : e2f.FindFromKey(e))
            if (faceNo(x) != f)
                return faceNo(x);
        return 0;
    };
    const auto thin = [&](int f) { return groupOf.count(f) && longOf[groupOf[f]] != f; };
    // A face's whole surface: a trimmed one (a loft's or another program's) is taken out of its trim, so it can be
    // carried on past where the face stopped.
    std::set<int> resurfaced;   // faces whose spline patch is taken as its true surface
    // A spline patch that is really a plane, cylinder or cone (within 1e-6 mm, as lofts and some programs' files
    // give) is taken as that true surface, which goes on past the patch's end; its face is made again on it.
    std::map<int, Handle(Geom_Surface)> trueSurface;
    const auto surfaceOf = [&](int f) {
        if (const auto it = trueSurface.find(f); it != trueSurface.end())
            return it->second;
        Handle(Geom_Surface) s = BRep_Tool::Surface(TopoDS::Face(faces(f)));
        // A trimmed surface's face is made again on the whole surface: kept on the trimmed one, a face carried on past
        // the trim (a ring joined across a split) would run off its own surface, and fillets and cuts there fail.
        while (Handle(Geom_RectangularTrimmedSurface) t = Handle(Geom_RectangularTrimmedSurface)::DownCast(s))
            s = t->BasisSurface(), resurfaced.insert(f);
        if (!s->IsKind(STANDARD_TYPE(Geom_ElementarySurface)) && !s->IsKind(STANDARD_TYPE(Geom_SweptSurface))) {
            // Only the face's own part of the patch is tried (a loft's patch can run on past the face, over a
            // neighbour of another shape), and the fit is measured here: 9 x 9 points of the face within 1e-6 mm.
            const TopoDS_Face face = TopoDS::Face(faces(f));
            double u0, u1, v0, v1;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            const Handle(Geom_Surface) own = BRep_Tool::Surface(face);
            Handle(Geom_Surface) part, a;
            if (Handle(Geom_BSplineSurface) b = Handle(Geom_BSplineSurface)::DownCast(own->Copy())) {
                b->Segment(u0, u1, v0, v1);   // OpenCascade's plane test can't take a trimmed spline
                part = b;
            } else {
                part = new Geom_RectangularTrimmedSurface(own, u0, u1, v0, v1);
            }
            try {
                GeomConvert_SurfToAnaSurf conv(part);
                a = conv.ConvertToAnalytical(1e-6);
            } catch (const Standard_Failure &) {
                a.Nullify();
            }
            while (!a.IsNull() && Handle(Geom_RectangularTrimmedSurface)::DownCast(a))
                a = Handle(Geom_RectangularTrimmedSurface)::DownCast(a)->BasisSurface();
            if (!a.IsNull()) {
                const GeomAbs_SurfaceType k = GeomAdaptor_Surface(a).GetType();
                double worst = 0;
                for (int i = 0; i <= 8; ++i)
                    for (int j = 0; j <= 8; ++j) {
                        GeomAPI_ProjectPointOnSurf pr(own->Value(u0 + (u1 - u0) * i / 8, v0 + (v1 - v0) * j / 8), a);
                        worst = std::max(worst, pr.NbPoints() ? pr.LowerDistance() : 1e9);
                    }
                if ((k == GeomAbs_Plane || k == GeomAbs_Cylinder || k == GeomAbs_Cone) && worst <= 1e-6)
                    s = a, resurfaced.insert(f);
            }
        }
        trueSurface[f] = s;
        return s;
    };
    const auto vtx = [](const TopoDS_Shape &v) { return BRep_Tool::Pnt(TopoDS::Vertex(v)); };

    std::set<int> dropped;                          // old edges that go (or are made again)
    std::map<int, std::vector<TopoDS_Edge>> gets;   // face -> new edges it takes
    std::map<const TopoDS_TShape *, TopoDS_Vertex> newCorner;   // an old top corner -> its new place
    std::map<const TopoDS_TShape *, TopoDS_Edge> carried;      // a split corner -> the seam carried on through it
    std::set<int> thinFaces;
    int corners = 0;

    for (const auto &[g, fs] : groups) {
        const int L = longOf[g];
        const Handle(Geom_Surface) S = surfaceOf(L);
        for (const int B : fs) {
            if (B == L)
                continue;
            thinFaces.insert(B);
            // The thin face's edges: the deleted one (to the long face), one side edge at each end, one edge beyond.
            std::vector<int> mine;
            for (TopExp_Explorer x(faces(B), TopAbs_EDGE); x.More(); x.Next())
                if (const int e = edges.FindIndex(x.Current()); std::find(mine.begin(), mine.end(), e) == mine.end())
                    mine.push_back(e);
            std::vector<int> d;
            for (const int e : mine)
                if (del.count(e))
                    d.push_back(e);
            if (d.size() != 1 || across(edges(d[0]), B) != L) {
                why = "a joined face meets the long face along more than one edge";
                return {};
            }
            const TopoDS_Edge D = TopoDS::Edge(edges(d[0]));
            TopoDS_Vertex ends[2];
            TopExp::Vertices(D, ends[0], ends[1]);
            int side[2] = {0, 0}, beyond = 0;
            TopoDS_Vertex tops[2];
            for (const int e : mine) {
                if (e == d[0])
                    continue;
                TopoDS_Vertex p, q;
                TopExp::Vertices(TopoDS::Edge(edges(e)), p, q);
                bool onSide = false;
                for (int k = 0; k < 2; ++k)
                    if (p.IsSame(ends[k]) || q.IsSame(ends[k])) {
                        if (side[k]) {
                            why = "a joined face has two edges at one corner";
                            return {};
                        }
                        side[k] = e;
                        tops[k] = p.IsSame(ends[k]) ? q : p;
                        onSide = true;
                    }
                if (!onSide) {
                    if (beyond) {
                        why = "a joined face meets more than one face beyond it";
                        return {};
                    }
                    beyond = e;
                }
            }
            // A three-sided thin face (a wedge's tip): its two other edges meet at one corner. One of them is taken as
            // the edge beyond; at that end the line already lies on the face beyond, so its corner stays where it is.
            int stays = -1;
            if (!beyond && side[0] && side[1] && side[0] != side[1] && tops[0].IsSame(tops[1])) {
                stays = 0;
                beyond = side[0];
                side[0] = 0;
            }
            if ((!side[0] && stays != 0) || !side[1] || !beyond) {
                why = "a joined face isn't a band between the long face and one face beyond it";
                return {};
            }
            const TopoDS_Edge F = TopoDS::Edge(edges(beyond));
            const int T = across(F, B);
            if (!T || groupOf.count(T)) {
                why = "the face beyond a joined face is being joined too";
                return {};
            }
            const Handle(Geom_Surface) top = surfaceOf(T);
            // How far the thin face is from the long surface (for the log, and the volume check after).
            {
                BRepAdaptor_Surface su(TopoDS::Face(faces(B)));
                double u0, u1, v0, v1;
                BRepTools::UVBounds(TopoDS::Face(faces(B)), u0, u1, v0, v1);
                for (int i = 0; i <= 8; ++i)
                    for (int k = 0; k <= 8; ++k) {
                        GeomAPI_ProjectPointOnSurf pr(su.Value(u0 + (u1 - u0) * i / 8, v0 + (v1 - v0) * k / 8), S);
                        if (pr.NbPoints())
                            moved = std::max(moved, pr.LowerDistance());
                    }
            }
            // A round corner (a cone) that tapers to its point before it reaches the face beyond can't be carried
            // on: the join isn't possible, so it's refused outright (the other way would only kink the corner).
            if (GeomAdaptor_Surface ad(S); ad.GetType() == GeomAbs_Cone) {
                const gp_Cone k = ad.Cone();
                const gp_Pnt apex = k.Apex();
                const gp_Vec ax(k.Axis().Direction());
                const double hD = gp_Vec(apex, middleOf(D)).Dot(ax), hF = gp_Vec(apex, middleOf(F)).Dot(ax);
                if (hD * hF <= 0 || std::abs(hF) * std::tan(std::abs(k.SemiAngle())) < 1e-3) {
                    char l[220];
                    std::snprintf(l, sizeof l, "a round corner (cone) on the long face narrows to a point %.4f in past the split line, before it reaches the face beyond",
                                  std::abs(hD) / std::cos(k.SemiAngle()) / 25.4);
                    why = l;
                    cannot = true;
                    return {};
                }
            }
            // A ring (a round band all the way round, as on a turned or lofted round part): no corners to carry on.
            // The long face's own round edge beyond is where its surface meets the face beyond; its seam goes, and the
            // long face gets it back the whole way up when it's made again.
            if (ends[0].IsSame(ends[1]) && side[0] == side[1] && BRep_Tool::IsClosed(TopoDS::Edge(edges(side[0])), TopoDS::Face(faces(B)))) {
                const Handle(Geom_Curve) c = meeting(S, top, middleOf(F), 4 * kMostMove);
                if (c.IsNull() || !c->IsClosed()) {
                    why = "the long face carried on doesn't meet the face beyond all the way round";
                    return {};
                }
                const TopoDS_Edge E = BRepBuilderAPI_MakeEdge(c).Edge();
                if (E.IsNull() || !BRep_Tool::IsClosed(E)) {
                    why = "the long face's new round edge couldn't be made";
                    return {};
                }
                for (TopExp_Explorer x(faces(L), TopAbs_EDGE); x.More(); x.Next())
                    if (BRep_Tool::IsClosed(TopoDS::Edge(x.Current()), TopoDS::Face(faces(L))))
                        dropped.insert(edges.FindIndex(x.Current()));
                gets[L].push_back(E);
                gets[T].push_back(E);
                dropped.insert(side[0]);
                dropped.insert(beyond);
                dropped.insert(d[0]);
                continue;
            }
            // Each end: the long face carried on up to the face beyond.
            for (int k = 0; k < 2; ++k) {
                if (k == stays)
                    continue;
                const TopoDS_Vertex a = ends[k], ta = tops[k];
                const TopoDS_Edge sideEdge = TopoDS::Edge(edges(side[k]));
                const int X = across(sideEdge, B);
                // The other edges at the split corner that stay.
                std::vector<int> stay;
                for (const TopoDS_Shape &e : v2e.FindFromKey(a))
                    if (const int i = edges.FindIndex(e); !del.count(i) && i != side[k] && std::find(stay.begin(), stay.end(), i) == stay.end())
                        stay.push_back(i);
                // The side edge itself also bounds X; is X's side edge X's own thin face's (both being joined)?
                // The seam carried on when the one edge staying at the split corner runs between this long face and
                // the long face across (X's own long face when X is being joined too; X itself when X already reaches
                // up past the corner: a face joined by an earlier Delete Edge).
                // The seam below: the one edge staying at the split corner that runs along the long face (others
                // there, such as the neighbour's own line when it isn't being deleted, don't count).
                int seamBelow = 0, seamsBelow = 0;
                int seamOther = 0;
                for (const int e : stay) {
                    const TopTools_ListOfShape &two = e2f.FindFromKey(edges(e));
                    if (two.Extent() != 2)
                        continue;
                    const int f0 = faceNo(two.First()), f1 = faceNo(two.Last());
                    if (f0 == L || f1 == L)
                        seamBelow = e, seamOther = f0 == L ? f1 : f0, ++seamsBelow;
                }
                if (seamsBelow != 1)
                    seamBelow = 0;
                const bool bothJoined = seamBelow && seamOther == (thin(X) ? longOf[groupOf[X]] : X);
                if (bothJoined) {
                    // The seam below (between the two long faces) carried on through the split corner up to the face
                    // beyond, made again as one edge (the split corner on it goes, as in Fusion).
                    if (!carried.count(a.TShape().get())) {
                        const int s = seamBelow;
                        const TopoDS_Edge seam = TopoDS::Edge(edges(s));
                        Handle(Geom_Curve) c;
                        if (c.IsNull())
                            c = reaching(seam, 2 * BRep_Tool::Pnt(ta).Distance(BRep_Tool::Pnt(a)) + 1);
                        gp_Pnt at;
                        if (c.IsNull() || !meets(c, top, vtx(ta), 4 * kMostMove, at)) {
                            why = "a seam carried on doesn't reach the face beyond";
                            return {};
                        }
                        TopoDS_Vertex corner = newCorner.count(ta.TShape().get()) ? newCorner[ta.TShape().get()]
                                                                                   : BRepBuilderAPI_MakeVertex(at).Vertex();
                        newCorner[ta.TShape().get()] = corner;
                        TopoDS_Vertex v0, v1;
                        TopExp::Vertices(seam, v0, v1);
                        const TopoDS_Vertex low = v0.IsSame(a) ? v1 : v0;
                        const TopoDS_Edge E = edgeOn(c, low, corner, middleOf(seam), why);
                        if (E.IsNull())
                            return {};
                        carried[a.TShape().get()] = E;
                        dropped.insert(s);
                        for (const TopoDS_Shape &f : e2f.FindFromKey(seam))
                            gets[faceNo(f)].push_back(E);
                        ++corners;
                    }
                } else {
                    // The neighbour stays as it is: the long surface carried on up its side, along where the two
                    // meet. Where they meet smoothly there's no clean crossing (a drafted flat beside a straight round
                    // band cuts into it in a sliver 0.005 mm deep and 0.17 mm wide, and its outline crosses itself), so
                    // a crossing landing more than 0.05 mm from the old corner isn't used: the seam below is carried on
                    // instead, exactly on the long face and within a few um of the neighbour (that band's own line,
                    // deleted later, makes it exact); further off than the sewing tolerance and it's refused.
                    // Where they meet at a clear angle (a sharp corner, over 30 degrees) the crossing is exact, and
                    // the new corner may land as far off as faces may move. (At 3 degrees, a tapered round corner
                    // beside a straight flat, the crossing is a shallow sliver and later fillets failed on it.)
                    Handle(Geom_Curve) c = meeting(S, surfaceOf(X), vtx(a), 1e-3);
                    bool crisp = false;
                    {
                        GeomAPI_ProjectPointOnSurf p1(vtx(a), S), p2(vtx(a), surfaceOf(X));
                        if (p1.NbPoints() && p2.NbPoints()) {
                            double u1, v1, u2, v2;
                            p1.LowerDistanceParameters(u1, v1);
                            p2.LowerDistanceParameters(u2, v2);
                            gp_Pnt q;
                            gp_Vec a1, b1, a2, b2;
                            S->D1(u1, v1, q, a1, b1);
                            surfaceOf(X)->D1(u2, v2, q, a2, b2);
                            const gp_Vec n1 = a1.Crossed(b1), n2 = a2.Crossed(b2);
                            crisp = n1.Magnitude() > 1e-12 && n2.Magnitude() > 1e-12 && n1.Angle(n2) > M_PI / 6 && n1.Angle(n2) < M_PI - M_PI / 6;
                        }
                    }
                    gp_Pnt at;
                    if ((c.IsNull() || !meets(c, top, vtx(ta), crisp ? 4 * kMostMove : 0.05, at)) && seamBelow) {
                        const TopoDS_Edge seam = TopoDS::Edge(edges(seamBelow));
                        c = reaching(seam, 2 * vtx(ta).Distance(vtx(a)) + 1);
                        if (!c.IsNull() && meets(c, top, vtx(ta), 0.05, at)) {
                            GeomAPI_ProjectPointOnSurf off(at, surfaceOf(X));
                            if (!off.NbPoints() || off.LowerDistance() > 0.9 * kSewTol)
                                c.Nullify();
                        } else
                            c.Nullify();
                    }
                    if (c.IsNull()) {
                        why = "the long face carried on doesn't meet its neighbour's side up to the face beyond";
                        return {};
                    }
                    if (newCorner.count(ta.TShape().get())) {
                        why = "a corner is reached two ways";
                        return {};
                    }
                    const TopoDS_Vertex corner = BRepBuilderAPI_MakeVertex(at).Vertex();
                    newCorner[ta.TShape().get()] = corner;
                    const TopoDS_Edge E = edgeOn(c, a, corner, middleOf(sideEdge), why);
                    if (E.IsNull())
                        return {};
                    gets[L].push_back(E);
                    gets[X].push_back(E);
                }
                dropped.insert(side[k]);
            }
            // The new edge beyond: where the long surface meets the face beyond, between the two new corners.
            const Handle(Geom_Curve) c = meeting(S, top, middleOf(F), 4 * kMostMove);
            if (c.IsNull()) {
                why = "the long face carried on doesn't meet the face beyond";
                return {};
            }
            const TopoDS_Vertex c0 = stays == 0 ? ends[0] : newCorner[tops[0].TShape().get()];
            const TopoDS_Edge E = edgeOn(c, c0, newCorner[tops[1].TShape().get()], middleOf(F), why);
            if (E.IsNull())
                return {};
            gets[L].push_back(E);
            gets[T].push_back(E);
            dropped.insert(beyond);
            dropped.insert(d[0]);
        }
    }
    // Edges that stay but had a corner moved: made again on their own curve to the new corner.
    for (const auto &[old, now] : newCorner) {
        for (int i = 1; i <= v2e.Extent(); ++i) {
            if (v2e.FindKey(i).TShape().get() != old)
                continue;
            for (const TopoDS_Shape &es : v2e(i)) {
                const int e = edges.FindIndex(es);
                if (dropped.count(e))
                    continue;
                bool onThin = false;
                for (const TopoDS_Shape &f : e2f.FindFromKey(es))
                    onThin = onThin || thinFaces.count(faceNo(f));
                if (onThin)
                    continue;
                const TopoDS_Edge ed = TopoDS::Edge(es);
                TopoDS_Vertex p, q;
                TopExp::Vertices(ed, p, q);
                const auto moved_ = [&](const TopoDS_Vertex &v) {
                    const auto it = newCorner.find(v.TShape().get());
                    return it == newCorner.end() ? v : it->second;
                };
                const Handle(Geom_Curve) c = reaching(ed, 1);
                const TopoDS_Edge E = c.IsNull() ? TopoDS_Edge() : edgeOn(c, moved_(p), moved_(q), middleOf(ed), why);
                if (E.IsNull()) {
                    why = "an edge at a moved corner couldn't be made again";
                    return {};
                }
                dropped.insert(e);
                for (const TopoDS_Shape &f : e2f.FindFromKey(es))
                    gets[faceNo(f)].push_back(ed.Orientation() == TopAbs_REVERSED ? TopoDS::Edge(E.Reversed()) : E);
            }
        }
    }
    // Every face that lost or gained an edge, made again on its own surface.
    std::set<int> touched;
    for (const int e : dropped)
        for (const TopoDS_Shape &f : e2f.FindFromKey(edges(e)))
            if (!thinFaces.count(faceNo(f)))
                touched.insert(faceNo(f));
    for (const auto &[f, _] : gets)
        touched.insert(f);
    BRepTools_ReShape reshape;
    for (const int f : thinFaces)
        reshape.Remove(faces(f));
    for (const int f : touched) {
        if (thinFaces.count(f))
            continue;
        Handle(TopTools_HSequenceOfShape) pieces = new TopTools_HSequenceOfShape, wires;
        std::set<const TopoDS_TShape *> seen;
        for (TopExp_Explorer x(faces(f), TopAbs_EDGE); x.More(); x.Next())
            if (!dropped.count(edges.FindIndex(x.Current())) && seen.insert(x.Current().TShape().get()).second)
                pieces->Append(x.Current());
        for (const TopoDS_Edge &e : gets[f])
            if (seen.insert(e.TShape().get()).second)
                pieces->Append(e);
        const TopoDS_Face old = TopoDS::Face(faces(f));
        // The face to make again: the old one emptied, on its own surface, or on its true surface (every edge then
        // gets its curve on that, and the face is turned if that surface faces the other way).
        BRep_Builder bb;
        bool flip = false;
        const auto emptied = [&]() {
            TopoDS_Face e;
            if (resurfaced.count(f)) {
                bb.MakeFace(e, surfaceOf(f), BRep_Tool::Tolerance(old));
            } else {
                e = TopoDS::Face(old.EmptyCopied());
            }
            e.Orientation(TopAbs_FORWARD);
            return e;
        };
        TopoDS_Face bare = emptied();
        if (resurfaced.count(f)) {
            BRepAdaptor_Surface was(old);
            double u0, u1, v0, v1;
            BRepTools::UVBounds(old, u0, u1, v0, v1);
            gp_Pnt p;
            gp_Vec du, dv;
            was.D1((u0 + u1) / 2, (v0 + v1) / 2, p, du, dv);
            gp_Vec n0 = du.Crossed(dv);
            if (old.Orientation() == TopAbs_REVERSED)
                n0.Reverse();
            GeomAPI_ProjectPointOnSurf on(p, surfaceOf(f));
            if (on.NbPoints()) {
                double u, v;
                on.LowerDistanceParameters(u, v);
                gp_Vec eu, ev;
                surfaceOf(f)->D1(u, v, p, eu, ev);
                flip = eu.Crossed(ev).Dot(n0) < 0;
            }
            for (int i = 1; i <= pieces->Length(); ++i)
                addCurveOn(TopoDS::Edge(pieces->Value(i)), bare);
        } else {
            for (const TopoDS_Edge &e : gets[f])
                addCurveOn(e, old);   // on the old face: the same surface the new face is made on
        }
        ShapeAnalysis_FreeBounds::ConnectEdgesToWires(pieces, 1e-6, Standard_True, wires);
        // The old face emptied and given its new outline, on its own surface: every edge already has its curve on that
        // surface (the old ones theirs, the new ones from addCurveOn), so nothing is projected or moved. (OpenCascade's
        // MakeFace moved a cone face round a full turn, rewriting the shared edges' curves, and its fillet then failed
        // at that face's corner.) ShapeFix_Face only turns an outline that runs the wrong way round, and fills in a
        // curve addCurveOn couldn't make (a surface other than plane, cylinder or cone).
        for (int w = 1; w <= wires->Length(); ++w)
            bb.Add(bare, wires->Value(w));
        bool allCurves = true;
        for (TopExp_Explorer x(bare, TopAbs_EDGE); x.More() && allCurves; x.Next()) {
            double a, b;
            allCurves = !BRep_Tool::CurveOnSurface(TopoDS::Edge(x.Current()), bare, a, b).IsNull();
        }
        TopoDS_Face made;
        if (allCurves && wires->Length() == 1) {
            if (!ShapeAnalysis::IsOuterBound(bare)) {   // the outline runs the wrong way round: turn it
                bare = emptied();
                bb.Add(bare, wires->Value(1).Reversed());
            }
            made = bare;
        } else {   // (ShapeFix_Face can move a round face's curves a turn; only used where it must make curves)
            ShapeFix_Face fix(bare);
            fix.SetPrecision(1e-7);
            fix.Perform();
            made = fix.Face();
            exactSeams(made);
        }
        made.Orientation(flip ? TopAbs::Reverse(old.Orientation()) : old.Orientation());
        reshape.Replace(old, made);
    }
    std::snprintf(line, sizeof line, "%zu thin face(s) gone, their long faces carried on through them; %d seam(s) carried on; %zu face(s) made again\n",
                  thinFaces.size(), corners, touched.size());
    log += line;
    return reshape.Apply(body);
}
} // namespace

static TopoDS_Shape healPicked(const TopoDS_Shape &given, const std::vector<std::array<double, 3>> &picks, std::string &why, std::string &log,
                               bool lastResort) {
    try {
        // Worked on a copy: making faces again writes curves onto the edges they share with the old ones, and the
        // body as it was must stay untouched (Undo, the Timeline and the other engine hold it).
        const TopoDS_Shape body = BRepBuilderAPI_Copy(given, Standard_True, Standard_False).Shape();
        const double before = volumeOf(given);
        TopTools_IndexedMapOfShape faces, edges;
        TopExp::MapShapes(body, TopAbs_FACE, faces);
        TopExp::MapShapes(body, TopAbs_EDGE, edges);
        TopTools_IndexedDataMapOfShapeListOfShape e2f, v2e;
        TopExp::MapShapesAndUniqueAncestors(body, TopAbs_EDGE, TopAbs_FACE, e2f);
        TopExp::MapShapesAndUniqueAncestors(body, TopAbs_VERTEX, TopAbs_EDGE, v2e);
        char line[400];

        // The edges: the one nearest each point, and every other piece between the same two faces (an edge shown as
        // one can be several pieces).
        std::set<int> del;
        std::vector<int> pickEdge;
        for (const auto &p : picks) {
            const gp_Pnt q(p[0], p[1], p[2]);
            int best = 0;
            double gap = 1e300;
            for (int i = 1; i <= edges.Extent(); ++i) {
                const double g = gapTo(TopoDS::Edge(edges(i)), q);
                if (g < gap)
                    gap = g, best = i;
            }
            if (!best || gap > 0.5) {   // the pick is the shown edge's middle: on a curve, off it by the drawing's sag
                std::snprintf(line, sizeof line, "no edge at (%.4f, %.4f, %.4f in)", p[0] / 25.4, p[1] / 25.4, p[2] / 25.4);
                why = line;
                return {};
            }
            pickEdge.push_back(best);
            const TopTools_ListOfShape &two = e2f.FindFromKey(edges(best));
            if (two.Extent() != 2 || two.First().IsSame(two.Last())) {
                why = "that edge doesn't have a face on each side (a seam or an open edge), so there's nothing to join";
                return {};
            }
            for (int i = 1; i <= edges.Extent(); ++i) {
                const TopTools_ListOfShape &f = e2f.FindFromKey(edges(i));
                if (f.Extent() == 2 && ((f.First().IsSame(two.First()) && f.Last().IsSame(two.Last()))
                                        || (f.First().IsSame(two.Last()) && f.Last().IsSame(two.First()))))
                    del.insert(i);
            }
        }

        // Groups: the faces joined across deleted edges.
        std::vector<int> up(std::size_t(faces.Extent()) + 1);
        for (int i = 0; i <= faces.Extent(); ++i)
            up[std::size_t(i)] = i;
        const auto root = [&up](int i) {
            while (up[std::size_t(i)] != i)
                i = up[std::size_t(i)] = up[std::size_t(up[std::size_t(i)])];
            return i;
        };
        for (const int e : del) {
            const TopTools_ListOfShape &l = e2f.FindFromKey(edges(e));
            up[std::size_t(root(faces.FindIndex(l.First())))] = root(faces.FindIndex(l.Last()));
        }
        std::map<int, std::vector<int>> groups;
        for (const int e : del)
            groups[root(faces.FindIndex(e2f.FindFromKey(edges(e)).First()))];
        for (int f = 1; f <= faces.Extent(); ++f)
            if (groups.count(root(f)))
                groups[root(f)].push_back(f);

        std::set<const TopoDS_TShape *> delV;
        for (const int e : del) {
            TopoDS_Vertex p, q;
            TopExp::Vertices(TopoDS::Edge(edges(e)), p, q);
            delV.insert(p.TShape().get());
            delV.insert(q.TShape().get());
        }

        // Faces that are one surface split in two (or more): joined on that very surface, nothing moves. OpenCascade's
        // merge (ShapeUpgrade_UnifySameDomain) is held to the picked lines: every other edge and corner is kept, so
        // nothing else on the body is merged. Lines between different surfaces then go on below, on the merged body.
        {
            std::set<int> same;
            for (const auto &[g, fs] : groups) {
                bool all = true;
                for (std::size_t k = 1; k < fs.size() && all; ++k)
                    all = onSameSurface(TopoDS::Face(faces(fs[0])), TopoDS::Face(faces(fs[k])));
                if (all)
                    same.insert(g);
            }
            if (!same.empty()) {
                TopTools_MapOfShape keep;
                int gone = 0;
                // An edge goes if it was picked, or if both its faces are in the same joined group (a round face also cut
                // along its seam line: that edge would be left inside the joined face).
                const auto inside = [&](int i) {
                    const TopTools_ListOfShape &l = e2f.FindFromKey(edges(i));
                    if (l.Extent() == 1)   // a round face's seam: the joined face gets its own
                        return same.count(root(faces.FindIndex(l.First()))) > 0
                               && BRep_Tool::IsClosed(TopoDS::Edge(edges(i)), TopoDS::Face(l.First()));
                    if (l.Extent() != 2)
                        return false;
                    const int g = root(faces.FindIndex(l.First()));
                    return same.count(g) && g == root(faces.FindIndex(l.Last()));
                };
                for (int i = 1; i <= edges.Extent(); ++i)
                    if (!inside(i))
                        keep.Add(edges(i));
                std::set<const TopoDS_TShape *> freeV;   // the corners of the lines going: their outer edges may join
                for (int i = 1; i <= edges.Extent(); ++i)
                    if (inside(i)) {
                        TopoDS_Vertex p, q;
                        TopExp::Vertices(TopoDS::Edge(edges(i)), p, q);
                        freeV.insert(p.TShape().get());
                        freeV.insert(q.TShape().get());
                    }
                for (int v = 1; v <= v2e.Extent(); ++v)
                    if (!freeV.count(v2e.FindKey(v).TShape().get()))
                        keep.Add(v2e.FindKey(v));
                for (const int g : same)
                    gone += int(groups[g].size()) - 1;
                ShapeUpgrade_UnifySameDomain unify(body, Standard_True, Standard_True, Standard_False);
                unify.SetLinearTolerance(1e-7);
                unify.SetAngularTolerance(1e-9);
                unify.KeepShapes(keep);
                unify.Build();
                const TopoDS_Shape merged = unify.Shape();
                TopTools_IndexedMapOfShape mf;
                TopExp::MapShapes(merged, TopAbs_FACE, mf);
                std::string sameWhy;
                if (mf.Extent() != faces.Extent() - gone) {
                    std::snprintf(line, sizeof line, "same-surface join: %d faces, %d expected", mf.Extent(), faces.Extent() - gone);
                    sameWhy = line;
                } else if (!BRepCheck_Analyzer(merged).IsValid()) {
                    sameWhy = "same-surface join: the result doesn't check out";
                } else if (std::abs(volumeOf(merged) - before) > 1e-6 * std::abs(before) + 1e-6) {
                    sameWhy = "same-surface join: the volume changed";
                }
                if (sameWhy.empty()) {
                    std::snprintf(line, sizeof line, "%zu group(s) on one surface each joined on it, nothing moved\n", same.size());
                    log += line;
                    std::vector<std::array<double, 3>> rest;
                    for (std::size_t k = 0; k < picks.size(); ++k)
                        if (!same.count(root(faces.FindIndex(e2f.FindFromKey(edges(pickEdge[k])).First()))))
                            rest.push_back(picks[k]);
                    if (rest.empty())
                        return report(merged, del.size(), groups.size(), faces.Extent(), 0, log);
                    std::string more;
                    const TopoDS_Shape done = heal(merged, rest, why, more);
                    log += more;
                    return done;
                }
                log += sameWhy + "; joined the other ways instead\n";
            }
        }

        // The long faces carried on (keeps every smooth meeting exactly smooth); the first way, a new surface from the
        // group's outer edges, only where this way can't be made.
        double moved = 0;
        std::string extWhy;
        bool cannot = false;
        TopoDS_Shape replaced = extendJoin(body, faces, edges, e2f, v2e, del, groups, extWhy, log, moved, cannot);
        if (cannot) {
            why = extWhy;
            return {};
        }
        int joins = 0, curvedJoins = 0;
        if (!replaced.IsNull() && tooFar(moved, why))
            return {};
        // The joined faces' area, for the volume check.
        double joinedArea = 0;
        for (const auto &[g, fs] : groups)
            for (const int f : fs) {
                GProp_GProps a;
                BRepGProp::SurfaceProperties(faces(f), a);
                joinedArea += a.Mass();
            }
        // (Four times over, plus 0.1 % of the body: the volume sameness OmaMake uses elsewhere.)
        const auto room = [&](double by) { return 4 * joinedArea * by + 1e-3 * std::abs(before); };
        if (!replaced.IsNull()) {
            if (TopoDS_Shape solid = closeUp(replaced, before, room(moved), why); !solid.IsNull())
                return report(solid, del.size(), groups.size(), faces.Extent(), moved, log);
            log += "long faces carried on: " + why + "; joined on a surface through the outer edges instead (smooth meetings may kink)\n";
            why.clear();
        } else {
            log += "long faces carried on: " + extWhy + "; joined on a surface through the outer edges instead (smooth meetings may kink)\n";
        }
        moved = 0;
        if (!lastResort) {   // the surface through the outer edges only once the smooth run has been tried too
            if (const auto at = log.rfind("long faces carried on: "); at != std::string::npos) {
                why = log.substr(at + 23);
                why = why.substr(0, why.find("; joined on a surface"));
            } else {
                why = "the long faces couldn't be carried on";
            }
            return {};
        }

        // A corner left with just two outer edges: they become one.
        std::map<int, TopoDS_Edge> joined;
        for (int v = 1; v <= v2e.Extent(); ++v) {
            std::vector<int> keep;
            int gone = 0;
            for (const TopoDS_Shape &e : v2e(v)) {
                const int i = edges.FindIndex(e);
                if (del.count(i))
                    ++gone;
                else if (std::find(keep.begin(), keep.end(), i) == keep.end())
                    keep.push_back(i);
            }
            if (!gone || keep.size() != 2)
                continue;
            const TopoDS_Vertex mid = TopoDS::Vertex(v2e.FindKey(v));
            TopoDS_Vertex far[2];
            for (int k = 0; k < 2; ++k) {
                TopoDS_Vertex a, b;
                TopExp::Vertices(TopoDS::Edge(edges(keep[std::size_t(k)])), a, b);
                far[k] = a.IsSame(mid) ? b : a;
            }
            TopoDS_Edge made;
            if (straight(TopoDS::Edge(edges(keep[0]))) && straight(TopoDS::Edge(edges(keep[1])))) {
                made = BRepBuilderAPI_MakeEdge(far[0], far[1]).Edge();
            } else {
                std::vector<gp_Pnt> pts;
                for (int k = 0; k < 2; ++k) {
                    const TopoDS_Edge e = TopoDS::Edge(edges(keep[std::size_t(k)]));
                    BRepAdaptor_Curve c(e);
                    TopoDS_Vertex a, b;
                    TopExp::Vertices(e, a, b);
                    // piece 0 from its far end to the corner, piece 1 from the corner on
                    const bool forward = k == 0 ? !a.IsSame(mid) : a.IsSame(mid);
                    for (int j = k ? 1 : 0; j <= kSamples; ++j)
                        pts.push_back(at(c, forward ? double(j) / kSamples : 1 - double(j) / kSamples));
                }
                TColgp_Array1OfPnt arr(1, int(pts.size()));
                for (std::size_t j = 0; j < pts.size(); ++j)
                    arr(int(j) + 1) = pts[j];
                GeomAPI_PointsToBSpline fit(arr, 3, 8, GeomAbs_C2, 1e-6);
                if (!fit.IsDone()) {
                    why = "two edges left at a corner couldn't be made one";
                    return {};
                }
                made = BRepBuilderAPI_MakeEdge(fit.Curve(), far[0], far[1]).Edge();
                ++curvedJoins;
            }
            joined[keep[0]] = made;
            joined[keep[1]] = made;
            ++joins;
        }

        BRepTools_ReShape reshape;
        int gi = 0;
        for (const auto &[g, fs] : groups) {
            std::map<int, int> count;
            for (const int f : fs)
                for (TopExp_Explorer x(faces(f), TopAbs_EDGE); x.More(); x.Next())
                    ++count[edges.FindIndex(x.Current())];
            std::vector<TopoDS_Edge> rails, outline;
            std::set<const TopoDS_TShape *> added;
            for (const auto &[e, n] : count) {
                if (n != 1 || del.count(e))
                    continue;
                const auto j = joined.find(e);
                if (j != joined.end()) {
                    if (added.insert(j->second.TShape().get()).second)
                        outline.push_back(j->second);
                    continue;
                }
                const TopoDS_Edge ed = TopoDS::Edge(edges(e));
                outline.push_back(ed);
                TopoDS_Vertex p, q;
                TopExp::Vertices(ed, p, q);
                if (!delV.count(p.TShape().get()) && !delV.count(q.TShape().get()))
                    rails.push_back(ed);
            }
            // The old faces' points: to pick the ruled surface that doesn't twist, and to say how far they move.
            std::vector<gp_Pnt> old;
            for (const int f : fs) {
                const TopoDS_Face fc = TopoDS::Face(faces(f));
                BRepAdaptor_Surface su(fc);
                double u0, u1, v0, v1;
                BRepTools::UVBounds(fc, u0, u1, v0, v1);
                BRepTopAdaptor_FClass2d inside(fc, 1e-9);
                for (int i = 0; i <= 16; ++i)
                    for (int k = 0; k <= 16; ++k) {
                        const gp_Pnt2d uv(u0 + (u1 - u0) * i / 16, v0 + (v1 - v0) * k / 16);
                        if (inside.Perform(uv) != TopAbs_OUT)
                            old.push_back(su.Value(uv.X(), uv.Y()));
                    }
            }
            const auto farthest = [&old](const Handle(Geom_Surface) &s) {
                double w = 0;
                for (const gp_Pnt &p : old) {
                    GeomAPI_ProjectPointOnSurf pr(p, s);
                    w = std::max(w, pr.NbPoints() ? pr.LowerDistance() : 1e300);
                }
                return w;
            };
            Handle(Geom_Surface) S;
            double dev = 1e300;
            const char *kind = "ruled";
            for (int flip = 0; flip < 2 && rails.size() == 2; ++flip) {
                TopoDS_Edge other = rails[1];
                if (flip)
                    other.Reverse();
                const TopoDS_Face ruled = BRepFill::Face(rails[0], other);
                if (ruled.IsNull())
                    continue;
                const Handle(Geom_Surface) s = BRep_Tool::Surface(ruled);
                const double w = farthest(s);
                if (w < dev)
                    dev = w, S = s;
            }
            if (S.IsNull()) {
                kind = "carried on";
                for (const int f : fs) {
                    const Handle(Geom_Surface) s = BRep_Tool::Surface(TopoDS::Face(faces(f)));
                    const double w = farthest(s);
                    if (w < dev)
                        dev = w, S = s;
                }
            } else {
                ShapeAnalysis_CanonicalRecognition named(BRepBuilderAPI_MakeFace(S, 1e-7).Face());
                gp_Pln pl;
                gp_Cylinder cy;
                gp_Cone co;
                if (named.IsPlane(kKindTol, pl))
                    S = new Geom_Plane(pl), kind = "plane";
                else if (named.IsCylinder(kKindTol, cy))
                    S = new Geom_CylindricalSurface(cy), kind = "cylinder";
                else if (named.IsCone(kKindTol, co))
                    S = new Geom_ConicalSurface(co), kind = "cone";
            }
            if (S.IsNull()) {
                why = "no surface to join those faces onto";
                return {};
            }
            Handle(TopTools_HSequenceOfShape) pieces = new TopTools_HSequenceOfShape, wires;
            for (const TopoDS_Edge &e : outline)
                pieces->Append(e);
            ShapeAnalysis_FreeBounds::ConnectEdgesToWires(pieces, 1e-3, Standard_False, wires);
            if (wires->Length() != 1) {
                std::snprintf(line, sizeof line, "the joined face's outline comes in %d pieces (a face with a hole in it isn't joined yet)",
                              wires->Length());
                why = line;
                return {};
            }
            BRepBuilderAPI_MakeFace mf(S, TopoDS::Wire(wires->Value(1)), Standard_True);
            if (!mf.IsDone()) {
                why = "the joined face couldn't be made";
                return {};
            }
            ShapeFix_Face fix(mf.Face());
            fix.SetPrecision(1e-7);
            fix.Perform();
            reshape.Replace(faces(fs[0]), fix.Face());
            for (std::size_t k = 1; k < fs.size(); ++k)
                reshape.Remove(faces(fs[k]));
            moved = std::max(moved, dev);
            std::snprintf(line, sizeof line, "group %d: %zu faces -> 1 %s; the old faces were within %.7f mm (%.8f in) of it\n", gi++, fs.size(),
                          kind, dev, dev / 25.4);
            log += line;
        }

        if (tooFar(moved, why))
            return {};
        replaced = reshape.Apply(body);
        const TopoDS_Shape solid = closeUp(replaced, before, room(moved), why);
        if (solid.IsNull())
            return {};
        std::snprintf(line, sizeof line, "%d corner(s) joined (%d curved); ", joins, curvedJoins);
        log += line;
        return report(solid, del.size(), groups.size(), faces.Extent(), moved, log);
    } catch (const Standard_Failure &f) {
        why = std::string("OpenCascade: ") + (f.GetMessageString() ? f.GetMessageString() : "failed");
        return {};
    }
}

// The picked lines, and where those can't be joined on their own, with the lines running on smoothly from them (the
// tangent chain Fusion selects from one click): a split band round a rounded part, one of its lines deleted alone,
// would leave the tapered flat cutting a sliver ridge into the straight round corner beside it. The chain: at each end
// of a line, a line going on in the same direction (within 1 degree) between two faces that meet at 30 degrees or under (as a crisp corner counts from)
// (a split, not a real corner), and so on.
static TopoDS_Shape healInner(const TopoDS_Shape &given, const std::vector<std::array<double, 3>> &picks, std::string &why, std::string &log);

TopoDS_Shape heal(const TopoDS_Shape &given, const std::vector<std::array<double, 3>> &picks, std::string &why, std::string &log) {
    const TopoDS_Shape out = healInner(given, picks, why, log);
    if (out.IsNull() || std::getenv("OMAMAKE_TEST_NO_ALIGN"))   // test only: the result as it was before the turns fix
        return out;
    int moved = 0;
    const TopoDS_Shape aligned = alignTurns(out, &moved);
    if (moved) {
        char line[160];
        std::snprintf(line, sizeof line, "%d face(s) written a whole turn off their circles set back in line (for the fillet)\n", moved);
        if (!log.empty() && log.back() != '\n')
            log += '\n';
        log += line;
    }
    return aligned;
}

// The shift (in whole periods) a face's circles ask of its curves, or 0. Every circle on the face whose angle runs with
// the face's own (same frame: its parameter minus the face's u a whole number of periods) must agree, or none is taken.
static int turnsOff(const TopoDS_Face &f, double period) {
    int want = 0;
    bool have = false;
    for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
        const TopoDS_Edge &ed = TopoDS::Edge(e.Current());
        if (BRep_Tool::Degenerated(ed) || BRepAdaptor_Curve(ed).GetType() != GeomAbs_Circle)
            continue;
        double c0, c1, p0, p1;
        const Handle(Geom_Curve) c3 = BRep_Tool::Curve(ed, c0, c1);
        const Handle(Geom2d_Curve) c2 = BRep_Tool::CurveOnSurface(ed, f, p0, p1);
        if (c3.IsNull() || c2.IsNull() || std::abs((c0 - p0)) > 1e-9 || std::abs(c1 - p1) > 1e-9)
            continue;   // its curve on the face must run on the same parameter as the circle
        const double t = (c0 + c1) / 2, u = c2->Value(t).X(), k = std::round((t - u) / period);
        if (std::abs((t - u) - k * period) > 1e-6)
            continue;   // another frame: says nothing
        if (have && int(k) != want)
            return 0;
        want = int(k);
        have = true;
    }
    return have ? want : 0;
}

TopoDS_Shape alignTurns(const TopoDS_Shape &body, int *moved) {
    if (moved)
        *moved = 0;
    if (body.IsNull())
        return body;
    try {
        const auto periodOf = [](const TopoDS_Face &f) { const BRepAdaptor_Surface a(f, false); return a.IsUPeriodic() ? a.UPeriod() : 0.0; };
        bool any = false;
        for (TopExp_Explorer x(body, TopAbs_FACE); x.More() && !any; x.Next()) {
            const TopoDS_Face &f = TopoDS::Face(x.Current());
            const double P = periodOf(f);
            any = P > 0 && turnsOff(f, P) != 0;
        }
        if (!any)
            return body;   // the usual case: nothing copied
        BRepBuilderAPI_Copy copy(body);
        const TopoDS_Shape out = copy.Shape();
        BRep_Builder bb;
        int n = 0;
        for (TopExp_Explorer x(out, TopAbs_FACE); x.More(); x.Next()) {
            const TopoDS_Face &f = TopoDS::Face(x.Current());
            const double P = periodOf(f);
            const int k = P > 0 ? turnsOff(f, P) : 0;
            if (!k)
                continue;
            const gp_Vec2d by(k * P, 0);
            TopTools_MapOfShape seen;
            for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge &ed = TopoDS::Edge(e.Current());
                if (!seen.Add(ed))
                    continue;   // a seam comes twice
                double p0, p1;
                const double tol = BRep_Tool::Tolerance(ed);
                if (BRep_Tool::IsClosed(ed, f)) {
                    const TopoDS_Edge fw = TopoDS::Edge(ed.Oriented(TopAbs_FORWARD)), rv = TopoDS::Edge(ed.Oriented(TopAbs_REVERSED));
                    Handle(Geom2d_Curve) a = Handle(Geom2d_Curve)::DownCast(BRep_Tool::CurveOnSurface(fw, f, p0, p1)->Copy());
                    Handle(Geom2d_Curve) b = Handle(Geom2d_Curve)::DownCast(BRep_Tool::CurveOnSurface(rv, f, p0, p1)->Copy());
                    a->Translate(by);
                    b->Translate(by);
                    bb.UpdateEdge(fw, a, b, f, tol);
                } else {
                    Handle(Geom2d_Curve) c = Handle(Geom2d_Curve)::DownCast(BRep_Tool::CurveOnSurface(ed, f, p0, p1)->Copy());
                    c->Translate(by);
                    bb.UpdateEdge(ed, c, f, tol);
                }
                bb.Range(ed, f, p0, p1);
            }
            ++n;
        }
        if (!BRepCheck_Analyzer(out).IsValid())
            return body;   // never hand back worse than given
        if (moved)
            *moved = n;
        return out;
    } catch (const Standard_Failure &) {
        return body;
    }
}

static TopoDS_Shape healInner(const TopoDS_Shape &given, const std::vector<std::array<double, 3>> &picks, std::string &why, std::string &log) {
    std::string firstLog;
    const TopoDS_Shape done = healPicked(given, picks, why, firstLog, false);
    if (!done.IsNull()) {
        log += firstLog;
        return done;
    }
    if (why.rfind("joining these faces would move them", 0) == 0 || why.find("narrows to a point") != std::string::npos) {
        log += firstLog;   // refused outright: over the limit, or can't be carried on at all
        return {};
    }
    // The last resort: the surface through the outer edges (it can kink where faces met smoothly).
    const auto lastResort = [&]() {
        std::string l2, w2;
        const TopoDS_Shape r = healPicked(given, picks, w2, l2, true);
        log += l2;
        why = r.IsNull() ? w2 : std::string();
        return r;
    };
    try {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(given, TopAbs_EDGE, edges);
        TopTools_IndexedDataMapOfShapeListOfShape e2f, v2e;
        TopExp::MapShapesAndUniqueAncestors(given, TopAbs_EDGE, TopAbs_FACE, e2f);
        TopExp::MapShapesAndUniqueAncestors(given, TopAbs_VERTEX, TopAbs_EDGE, v2e);
        const auto crease = [&](int i) {   // the angle the two faces meet at along edge i (pi when not two faces)
            const TopTools_ListOfShape &l = e2f.FindFromKey(edges(i));
            if (l.Extent() != 2)
                return M_PI;
            const TopoDS_Edge e = TopoDS::Edge(edges(i));
            gp_Vec n[2];
            int k = 0;
            for (const TopoDS_Shape &f : l) {
                double a, b;
                const Handle(Geom2d_Curve) pc = BRep_Tool::CurveOnSurface(e, TopoDS::Face(f), a, b);
                if (pc.IsNull())
                    return M_PI;
                const gp_Pnt2d uv = pc->Value((a + b) / 2);
                gp_Pnt p;
                gp_Vec du, dv;
                BRepAdaptor_Surface(TopoDS::Face(f), Standard_False).D1(uv.X(), uv.Y(), p, du, dv);
                n[k] = du.Crossed(dv);
                if (n[k].Magnitude() < 1e-12)
                    return M_PI;
                if (f.Orientation() == TopAbs_REVERSED)
                    n[k].Reverse();
                ++k;
            }
            return n[0].Angle(n[1]);
        };
        const auto tangentAt = [](const TopoDS_Edge &e, const TopoDS_Vertex &v) {
            BRepAdaptor_Curve c(e);
            gp_Pnt p;
            gp_Vec d;
            c.D1(BRep_Tool::Parameter(v, e), p, d);
            return d;
        };
        std::set<int> chain;
        std::vector<int> todo;
        for (const auto &q : picks) {
            int best = 0;
            double gap = 1e300;
            for (int i = 1; i <= edges.Extent(); ++i)
                if (const double g = gapTo(TopoDS::Edge(edges(i)), gp_Pnt(q[0], q[1], q[2])); g < gap)
                    gap = g, best = i;
            if (best && chain.insert(best).second)
                todo.push_back(best);
        }
        const std::size_t picked = chain.size();
        while (!todo.empty()) {
            const int i = todo.back();
            todo.pop_back();
            const TopoDS_Edge e = TopoDS::Edge(edges(i));
            TopoDS_Vertex ends[2];
            TopExp::Vertices(e, ends[0], ends[1]);
            for (const TopoDS_Vertex &v : ends) {
                if (v.IsNull() || !v2e.Contains(v))
                    continue;
                const gp_Vec t = tangentAt(e, v);
                for (const TopoDS_Shape &o : v2e.FindFromKey(v)) {
                    const int j = edges.FindIndex(o);
                    if (!j || chain.count(j) || BRep_Tool::Degenerated(TopoDS::Edge(o)))
                        continue;
                    const gp_Vec u = tangentAt(TopoDS::Edge(o), v);
                    if (t.Magnitude() < 1e-12 || u.Magnitude() < 1e-12)
                        continue;
                    const double a = t.Angle(u);
                    if (std::min(a, M_PI - a) > M_PI / 180 || crease(j) > M_PI / 6 + 1e-9)
                        continue;
                    chain.insert(j);
                    todo.push_back(j);
                }
            }
        }
        if (chain.size() == picked)
            return lastResort();
        std::vector<std::array<double, 3>> all;
        for (const int i : chain) {
            const gp_Pnt m = middleOf(TopoDS::Edge(edges(i)));
            all.push_back({m.X(), m.Y(), m.Z()});
        }
        std::string again, againWhy;
        const TopoDS_Shape out = healPicked(given, all, againWhy, again, false);
        if (out.IsNull())
            return lastResort();
        char line[300];
        std::snprintf(line, sizeof line, "the picked line(s) couldn't be joined alone (%s); %zu more line(s) running on smoothly from them deleted with them\n",
                      why.c_str(), chain.size() - picked);
        log += line + again;
        why.clear();
        return out;
    } catch (const Standard_Failure &) {
        return lastResort();
    }
}

} // namespace deleteedge
