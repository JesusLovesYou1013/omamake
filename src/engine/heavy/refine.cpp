#include "engine/heavy/refine.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <TopTools_MapOfShape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <Poly_Triangulation.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <cstdio>
#include <OSD_Parallel.hxx>
#include <cstdlib>
#include <Geom_Line.hxx>
#include <Geom2d_Curve.hxx>
#include <gp_Vec2d.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepLib.hxx>
#include <BRepLib_FuseEdges.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_TVertex.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <BRepGProp_Domain.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepGProp_VinertGK.hxx>
#include <Geom_Conic.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Plane.hxx>
#include <Precision.hxx>
#include <ShapeBuild_ReShape.hxx>
#include <ShapeExtend.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Edge.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <ShapeFix_Shell.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>

#include <algorithm>
#include <cmath>
#include <list>
#include <atomic>
#include <map>
#include <set>
#include <numeric>
#include <string>
#include <vector>

namespace refine {
namespace {

// Exactly one surface: FreeCAD's FaceTypedPlane/Cylinder::isEqual (modelRefine.cpp:354, 457), and a
// cone the same way (one apex, one axis line, one half-angle, either way along it).
// Only these three kinds: the faces are rebuilt from their outline below, which is right for them alone.
// GB-063 (owner, pt169u: a chamfer run into the hole fillets "inverted them to be internal fillets instead of
// external", the chamfer "seem[ing] to glitch through them"): two pieces of one hole's round (a torus, the
// very same surface object, so the old `sa == sb` shortcut took them for one) were rebuilt as a single face,
// and on a torus, closed both ways round, the outline bounded the rest of the ring instead: 1211.79 mm2 of
// it in place of the 209.44 left, the body's volume 12791 mm3 off, and OpenCascade's check still passed.
// Spheres, tori and free-form faces are left to OpenCascade's merge (ShapeUpgrade_UnifySameDomain), after.
bool sameSurface(const TopoDS_Face &a, const TopoDS_Face &b) {
    const Handle(Geom_Surface) sa = BRep_Tool::Surface(a), sb = BRep_Tool::Surface(b);
    const auto kind = [](const Handle(Geom_Surface) &s) {
        return !Handle(Geom_Plane)::DownCast(s).IsNull() || !Handle(Geom_CylindricalSurface)::DownCast(s).IsNull()
               || !Handle(Geom_ConicalSurface)::DownCast(s).IsNull();
    };
    if (!kind(sa) || !kind(sb))
        return false;
    if (sa == sb)
        return true;
    const auto pa = Handle(Geom_Plane)::DownCast(sa), pb = Handle(Geom_Plane)::DownCast(sb);
    if (pa && pb)
        return pa->Pln().Axis().Direction().IsParallel(pb->Pln().Axis().Direction(), Precision::Angular())
               && pa->Pln().Distance(pb->Pln().Location()) < Precision::Confusion();
    const auto ca = Handle(Geom_CylindricalSurface)::DownCast(sa), cb = Handle(Geom_CylindricalSurface)::DownCast(sb);
    if (ca && cb) {
        const gp_Cylinder x = ca->Cylinder(), y = cb->Cylinder();
        return std::abs(x.Radius() - y.Radius()) < Precision::Confusion()
               && (x.Axis().IsCoaxial(y.Axis(), Precision::Angular(), Precision::Confusion())
                   || x.Axis().IsCoaxial(y.Axis().Reversed(), Precision::Angular(), Precision::Confusion()));
    }
    const auto ka = Handle(Geom_ConicalSurface)::DownCast(sa), kb = Handle(Geom_ConicalSurface)::DownCast(sb);
    if (ka && kb) {
        const gp_Cone x = ka->Cone(), y = kb->Cone();
        const bool along = x.Axis().Direction().IsParallel(y.Axis().Direction(), Precision::Angular());
        const bool against = x.Axis().Direction().IsOpposite(y.Axis().Direction(), Precision::Angular());
        return x.Apex().Distance(y.Apex()) < Precision::Confusion()
               && ((along && std::abs(x.SemiAngle() - y.SemiAngle()) < Precision::Angular())
                   || (against && std::abs(x.SemiAngle() + y.SemiAngle()) < Precision::Angular()));
    }
    return false;
}

// The outward normal somewhere inside a face.
bool outward(const TopoDS_Face &f, gp_Dir &n) {
    double u0, u1, v0, v1;
    BRepTools::UVBounds(f, u0, u1, v0, v1);
    BRepTopAdaptor_FClass2d inside(f, 1e-9);
    BRepAdaptor_Surface s(f);
    for (int i = 1; i < 12; ++i)
        for (int j = 1; j < 12; ++j) {
            const gp_Pnt2d uv(u0 + (u1 - u0) * i / 12, v0 + (v1 - v0) * j / 12);
            if (inside.Perform(uv) != TopAbs_IN)
                continue;
            BRepLProp_SLProps p(s, uv.X(), uv.Y(), 1, 1e-9);
            if (!p.IsNormalDefined())
                continue;
            n = p.Normal();
            if (f.Orientation() == TopAbs_REVERSED)
                n.Reverse();
            return true;
        }
    return false;
}

// Does a wire go once round the axis (the rim of a whole ring)? FreeCAD's wireEncirclesAxis
// (modelRefine.cpp:515), by the angle swept round the axis instead of arc lengths.
bool goesRound(const TopoDS_Wire &w, const gp_Ax1 &axis) {
    const gp_Ax3 frame(axis.Location(), axis.Direction());
    double swept = 0, last = 0;
    bool first = true;
    for (TopExp_Explorer e(w, TopAbs_EDGE); e.More(); e.Next()) {
        const TopoDS_Edge edge = TopoDS::Edge(e.Current());
        BRepAdaptor_Curve c(edge);
        const bool reversed = edge.Orientation() == TopAbs_REVERSED;
        constexpr int kSteps = 16;
        for (int k = 0; k <= kSteps; ++k) {
            const double span = c.LastParameter() - c.FirstParameter();
            const double t = reversed ? c.LastParameter() - span * k / kSteps : c.FirstParameter() + span * k / kSteps;
            const gp_Vec d(frame.Location(), c.Value(t));
            const double a = std::atan2(d.Dot(gp_Vec(frame.YDirection())), d.Dot(gp_Vec(frame.XDirection())));
            if (!first) {
                double step = a - last;
                while (step > M_PI)
                    step -= 2 * M_PI;
                while (step < -M_PI)
                    step += 2 * M_PI;
                swept += step;
            }
            first = false;
            last = a;
        }
    }
    return std::abs(swept) > M_PI;
}

double areaOf(const TopoDS_Shape &s) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(s, p);
    return p.Mass();
}

// The same, worked to within a billionth (OpenCascade's error-controlled integration): the quick one is off by a few
// millionths on a face with many round holes (the owner's 15 x 10 in plate, 88 holes: 58185.87 mm2 measured as one
// face, 58185.77 as its 89 pieces), which failed the merge's check below and left lines on the face.
double preciseAreaOf(const TopoDS_Shape &s) {
    GProp_GProps p;
    BRepGProp::SurfaceProperties(s, p, 1e-9);
    return p.Mass();
}

// True if face(s) `was` and face `now` cover the same area within `tol` of it, by either of OpenCascade's integrations,
// each against itself (2026-12-09: the error-controlled one measured a crest strip wound 3.5 turns round a cylinder at
// 272.089 mm2 where the quick one and its 6581 triangles agree on 275.890, as the spline it replaced; the quick one is
// off by millionths on a plate with many holes, above). An outline taken the wrong way round is far off in both.
static bool areasAgree(const std::vector<TopoDS_Face> &was, const TopoDS_Shape &now, double tol, std::string &why) {
    double precise = 0, quick = 0;
    for (const TopoDS_Face &f : was)
        precise += preciseAreaOf(f), quick += areaOf(f);
    const double p1 = preciseAreaOf(now), q1 = areaOf(now);
    if (std::abs(p1 - precise) <= tol * std::max(precise, 1.0) || std::abs(q1 - quick) <= tol * std::max(quick, 1.0))
        return true;
    why = "area " + std::to_string(p1) + ", was " + std::to_string(precise) + " (quick " + std::to_string(q1) + ", was " + std::to_string(quick) + ")";
    return false;
}

// A joined face can come out facing the wrong way for its shell (BRepCheck's
// BadOrientationOfSubshape, though it faces out as the faces it replaced did): turned round
// together with its neighbours, as the converter does after its own merge (meshsolid.cpp).
TopoDS_Shape turnedRight(const TopoDS_Shape &shape) {
    if (shape.ShapeType() != TopAbs_SOLID)
        return shape;
    TopExp_Explorer one(shape, TopAbs_SHELL);
    if (!one.More())
        return shape;
    one.Next();
    if (one.More())
        return shape; // More than one shell: leave it.
    ShapeFix_Shell faces(TopoDS::Shell(TopExp_Explorer(shape, TopAbs_SHELL).Current()));
    faces.Perform();
    TopoDS_Solid turned;
    BRep_Builder().MakeSolid(turned);
    BRep_Builder().Add(turned, faces.Shell());
    if (!BRepLib::OrientClosedSolid(turned))
        return shape;
    return turned;
}

// Two faces of one surface, each one wire, joined across the edges they share: `a`'s wire with the run along
// `b` swapped for the rest of `b`'s wire, on `a`'s own surface; every edge kept as it is (a neighbour still
// shares it), `b`'s given their curves on `a`'s surface. Nothing is traced anew, so a ring keeps the straight
// wrap-around lines its pieces had (owner, 2026-11-21: a countersink cut in two by a thread cell's wall). Null
// unless it comes out a valid face.
TopoDS_Face spliced(const TopoDS_Face &a, const TopoDS_Face &b, bool overSeam = false) {
    const auto ordered = [](const TopoDS_Face &f, std::vector<TopoDS_Edge> &out) {
        int wires = 0;
        for (TopExp_Explorer w(f, TopAbs_WIRE); w.More(); w.Next(), ++wires)
            for (BRepTools_WireExplorer e(TopoDS::Wire(w.Current()), f); e.More(); e.Next())
                out.push_back(e.Current());
        return wires == 1;
    };
    if (a.Orientation() != b.Orientation())
        return {};
    const TopoDS_Face fa = TopoDS::Face(a.Oriented(TopAbs_FORWARD)), fb = TopoDS::Face(b.Oriented(TopAbs_FORWARD));
    std::vector<TopoDS_Edge> ea, eb;
    if (!ordered(fa, ea) || !ordered(fb, eb))
        return {};
    TopTools_IndexedMapOfShape inA, inB;
    for (const TopoDS_Edge &e : ea)
        inA.Add(e);
    for (const TopoDS_Edge &e : eb)
        inB.Add(e);
    const auto sharedEdge = [&](const TopoDS_Edge &e, const TopTools_IndexedMapOfShape &other, const TopoDS_Face &own) {
        // Over the seam the line they share is the seam itself: "closed" there only as both pieces stand on one surface.
        return other.Contains(e) && (overSeam || !BRep_Tool::IsClosed(e, own));
    };
    // Each wire turned to start just after its shared run, so the run is its tail.
    const auto rotated = [&](std::vector<TopoDS_Edge> &w, const TopTools_IndexedMapOfShape &other, const TopoDS_Face &own) {
        const std::size_t n = w.size();
        for (std::size_t i = 0; i < n; ++i)
            if (sharedEdge(w[(i + n - 1) % n], other, own) && !sharedEdge(w[i], other, own)) {
                std::rotate(w.begin(), w.begin() + long(i), w.end());
                std::size_t runs = 0;
                for (std::size_t k = 0; k < n; ++k)
                    runs += sharedEdge(w[k], other, own) && !sharedEdge(w[(k + 1) % n], other, own);
                return runs == 1;
            }
        return false;
    };
    if (!rotated(ea, inB, fa) || !rotated(eb, inA, fb))
        return {};
    TopLoc_Location where;
    Handle(Geom_Surface) surface = BRep_Tool::Surface(fa, where);
    // Over the seam (2026-12-02): two faces of one round surface meeting along its seam (a thread's chamfer, a strip
    // wrapping more than once round, cut there by OpenCascade into two; Lite has one). `b` lies a whole turn on from
    // `a` along the surface, so its edges take their curves on `a`'s, moved that turn on: one face, its outline
    // unbroken, running past the seam. On a copy of the surface, so `a` and `b` stay as they were if it fails.
    double turn = 0;
    bool across = false;
    if (overSeam) {
        if (!surface->IsUPeriodic())
            return {};
        for (const TopoDS_Edge &e : ea) {
            if (!sharedEdge(e, inB, fa))
                continue;
            double f1, l1, f2, l2;
            // As each face has it (its own way round: on a seam the way round picks which of its two curves).
            const auto inBAs = std::find_if(eb.begin(), eb.end(), [&](const TopoDS_Edge &x) { return x.IsSame(e); });
            const Handle(Geom2d_Curve) ca = BRep_Tool::CurveOnSurface(e, fa, f1, l1), cb = BRep_Tool::CurveOnSurface(*inBAs, fb, f2, l2);
            if (ca.IsNull() || cb.IsNull())
                return {};
            const double period = surface->UPeriod(), du = ca->Value((f1 + l1) / 2).X() - cb->Value((f2 + l2) / 2).X();
            turn = period * std::round(du / period);
            across = true;
            break;
        }
        // No turn between them: a piece of a strip met within the same turn (a two-start crest, joined turn by turn).
        if (!across)
            return {};
        surface = Handle(Geom_Surface)::DownCast(surface->Copy());
    }
    BRep_Builder build;
    TopoDS_Face face;
    build.MakeFace(face, surface, where, BRep_Tool::Tolerance(fa));
    TopoDS_Wire wire;
    build.MakeWire(wire);
    std::vector<TopoDS_Edge> chain;
    for (const TopoDS_Edge &e : ea)
        if (!sharedEdge(e, inB, fa))
            chain.push_back(e);
    for (const TopoDS_Edge &e : eb)
        if (!sharedEdge(e, inA, fb))
            chain.push_back(e);
    for (const TopoDS_Edge &e : chain)
        build.Add(wire, e);
    wire.Closed(true);
    build.Add(face, wire);
    if (overSeam) {
        // Each edge's curve on its own face, on the copy: `a`'s as they are, `b`'s a turn on.
        // A line "closed" on its face (two curves on the one surface the pieces share) takes the curve its way round
        // in the wire picks; a true seam inside a piece (met twice) keeps both.
        const auto carry = [&](const TopoDS_Edge &e, const TopoDS_Face &from, const std::vector<TopoDS_Edge> &wire, double du) {
            const auto moved = [&](const TopoDS_Edge &oriented, double &f, double &l) {
                const Handle(Geom2d_Curve) c = BRep_Tool::CurveOnSurface(oriented, from, f, l);
                return c.IsNull() ? c : Handle(Geom2d_Curve)::DownCast(c->Translated(gp_Vec2d(du, 0)));
            };
            double f, l;
            const long met = std::count_if(wire.begin(), wire.end(), [&](const TopoDS_Edge &x) { return x.IsSame(e); });
            if (met == 2 && BRep_Tool::IsClosed(e, from)) {
                double f2, l2;
                const Handle(Geom2d_Curve) c1 = moved(TopoDS::Edge(e.Oriented(TopAbs_FORWARD)), f, l),
                                           c2 = moved(TopoDS::Edge(e.Oriented(TopAbs_REVERSED)), f2, l2);
                if (c1.IsNull() || c2.IsNull())
                    return false;
                build.UpdateEdge(e, c1, c2, face, BRep_Tool::Tolerance(e));
            } else {
                const Handle(Geom2d_Curve) c = moved(e, f, l);
                if (c.IsNull())
                    return false;
                build.UpdateEdge(e, c, face, BRep_Tool::Tolerance(e));
            }
            build.Range(e, face, f, l);
            return true;
        };
        for (const TopoDS_Edge &e : ea)
            if (!sharedEdge(e, inB, fa) && !carry(e, fa, ea, 0))
                return {};
        for (const TopoDS_Edge &e : eb)
            if (!sharedEdge(e, inA, fb) && !carry(e, fb, eb, turn))
                return {};
    } else {
        // b's edges' curves on a's surface (a seam, met twice, both of its own)
        ShapeFix_Edge curves;
        for (const TopoDS_Edge &e : eb) {
            if (sharedEdge(e, inA, fb))
                continue;
            curves.FixAddPCurve(e, face, BRep_Tool::IsClosed(e, fb));
        }
    }
    BRepLib::SameParameter(face, 1e-7);
    if (!BRepCheck_Analyzer(face).IsValid()) {   // the seam's two curves the right way round
        ShapeFix_Face fix(face);
        fix.FixMissingSeamMode() = 0;
        fix.Perform();
        face = fix.Face();
    }
    face.Orientation(a.Orientation());
    if (!BRepCheck_Analyzer(face).IsValid())
        return {};
    return face;
}

// One face for a group on `ref`'s surface, or null. `context` gathers every edge the fix swaps, so
// the neighbours get the very same new edge (FreeCAD sews afterwards for the same reason).
TopoDS_Face unite(const std::vector<TopoDS_Face> &group, const TopoDS_Face &ref, const Handle(ShapeBuild_ReShape) &context) {
    // The group's outline: every edge one of its faces has once (FreeCAD's boundaryEdges,
    // modelRefine.cpp:88); an edge between two of them, and a seam inside one, cancel out.
    std::list<TopoDS_Edge> edges;
    for (const TopoDS_Face &f : group)
        for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(e.Current());
            const auto it = std::find_if(edges.begin(), edges.end(), [&](const TopoDS_Edge &x) { return x.IsSame(edge); });
            if (it != edges.end())
                edges.erase(it);
            else
                edges.push_back(edge);
        }
    // Chained into closed wires, end to start (FreeCAD's boundarySplit, modelRefine.cpp:265). Put
    // together as they are: BRepLib_MakeWire copies an edge whose ends it thinks merely close, and
    // the copy is no longer the one the neighbour has (the speaker mount's 0.02 mm edges).
    std::vector<TopoDS_Wire> wires;
    BRep_Builder build;
    while (!edges.empty()) {
        TopoDS_Wire wire;
        build.MakeWire(wire);
        const TopoDS_Edge head = edges.front();
        edges.pop_front();
        build.Add(wire, head);
        const TopoDS_Vertex start = TopExp::FirstVertex(head, true);
        TopoDS_Vertex end = TopExp::LastVertex(head, true);
        while (!end.IsSame(start)) {
            const auto it = std::find_if(edges.begin(), edges.end(), [&](const TopoDS_Edge &x) { return TopExp::FirstVertex(x, true).IsSame(end); });
            if (it == edges.end())
                return {};
            build.Add(wire, *it);
            end = TopExp::LastVertex(*it, true);
            edges.erase(it);
        }
        wire.Closed(true);
        wires.push_back(wire);
    }
    if (wires.empty())
        return {};
    // Biggest first: the outer boundary (FreeCAD's WireSort).
    std::sort(wires.begin(), wires.end(), [](const TopoDS_Wire &a, const TopoDS_Wire &b) {
        Bnd_Box x, y;
        BRepBndLib::Add(a, x);
        BRepBndLib::Add(b, y);
        return y.SquareExtent() < x.SquareExtent();
    });
    // A copy of the surface: an edge's curve on a face is kept per surface, so the fix below working
    // on the very surface the old faces stand on rewrote their rims' curves in place, and a ring it
    // then gave up on was left broken (hinge_female's countersinks, round 6).
    const Handle(Geom_Surface) surface = Handle(Geom_Surface)::DownCast(BRep_Tool::Surface(ref)->Copy());
    const auto cylinder = Handle(Geom_CylindricalSurface)::DownCast(surface);
    const auto cone = Handle(Geom_ConicalSurface)::DownCast(surface);
    std::vector<TopoDS_Wire> round, inner;
    for (const TopoDS_Wire &w : wires)
        ((cylinder || cone) && goesRound(w, cylinder ? cylinder->Axis() : cone->Axis()) ? round : inner).push_back(w);
    // A whole ring has its two rims and no outer boundary: holes go on first, as those across the
    // seam fail after the rims (FreeCAD's buildFace, modelRefine.cpp:649).
    if (!round.empty() && round.size() != 2)
        return {};
    std::vector<TopoDS_Wire> order = round.empty() ? wires : inner;
    order.insert(order.end(), round.begin(), round.end());
    BRepBuilderAPI_MakeFace make(surface, order[0], round.empty());
    for (std::size_t i = 1; make.IsDone() && i < order.size(); ++i)
        make.Add(order[i]);
    if (!make.IsDone())
        return {};
    // FreeCAD's fixFace: the missing seam, then the wires' orientation.
    ShapeFix_Face fix(make.Face());
    fix.SetContext(context);
    fix.Perform();
    if (fix.Status(ShapeExtend_FAIL))
        return {};
    fix.FixMissingSeam();
    fix.Perform();
    if (fix.Status(ShapeExtend_FAIL))
        return {};
    fix.FixOrientation();
    fix.Perform();
    if (fix.Status(ShapeExtend_FAIL))
        return {};
    TopoDS_Face face = fix.Face();
    // A whole ring's new wrap-around line must be the straight line along the surface. The fix can
    // trace it as a spline instead, and split a rim beside it into a piece of no length; OpenCascade's
    // Boolean then can't split the face, and a cut through hinge_female's countersinks came back
    // empty (round 6). Such a ring is left for OpenCascade's own merge, which keeps the line it had.
    if (round.size() == 2)
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(e.Current());
            if (!BRep_Tool::IsClosed(edge, face))
                continue;
            double a, b;
            const Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, a, b);
            if (curve.IsNull() || !curve->IsKind(STANDARD_TYPE(Geom_Line)))
                return {};
        }
    // Facing out the way the faces it replaces did.
    gp_Dir want, got;
    if (!outward(ref, want) || !outward(face, got))
        return {};
    if (want.Dot(got) < 0)
        face.Reverse();
    return face;
}

} // namespace

// A solid's volume, its faces' shares worked out on all cores and added (the same sum OpenCascade makes one face at
// a time): on a block with 20 threaded holes, one at a time took most of 4 s (2026-11-20).
static double volumeOf(const TopoDS_Shape &shape) {
    std::vector<TopoDS_Shape> faces;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
        faces.push_back(f.Current());
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    const gp_Pnt mid = box.IsVoid() ? gp_Pnt() : gp_Pnt((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
    std::vector<double> share(faces.size(), 0);
    OSD_Parallel::For(0, int(faces.size()), [&](int i) {
        GProp_GProps props(mid);
        BRepGProp::VolumeProperties(faces[std::size_t(i)], props);
        share[std::size_t(i)] = props.Mass();
    });
    double sum = 0;
    for (const double v : share)
        sum += v;
    return sum;
}

// A solid's volume, closely (2026-12-05; moved here from the Heavy engine 2026-12-10 so the merge checks use it too): each face integrated to
// 1e-9 by Gauss-Kronrod (see inside). OpenCascade's plain
// VolumeProperties was 109 mm3 off on b205d's fitted threads.
double preciseVolume(const TopoDS_Shape &shape) {
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    if (box.IsVoid())
        return 0;
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    const gp_Pnt from((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    double total = 0;
    try {
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
            const TopoDS_Face f = TopoDS::Face(e.Current());
            if (f.Orientation() != TopAbs_FORWARD && f.Orientation() != TopAbs_REVERSED)
                continue;
            TopLoc_Location where;
            if (BRep_Tool::Surface(f, where).IsNull())
                continue;
            // Every face by Gauss-Kronrod (2026-12-10). The quick fixed rule (BRepGProp_Vinert), once taken on a big
            // spline face running over its whole surface, read a tapered tooth's flank 490 mm3 off (the whole body
            // 2.2 % high, so Heavy's own join checks failed) and one of Fit's spoolscrew flanks 379 mm3 off, while
            // right on others; nothing on the face tells which. Gauss-Kronrod is 2-100 ms on such a face.
            BRepGProp_Face pf(true);
            pf.Load(f);
            BRepGProp_VinertGK g;
            g.SetLocation(from);
            if (f.NbChildren() == 0)
                g.Perform(pf, 1e-9);
            else {
                BRepGProp_Domain d(f);
                g.Perform(pf, d, 1e-9);
            }
            total += g.Mass();
        }
    } catch (const Standard_Failure &) {
        GProp_GProps props;
        BRepGProp::VolumeProperties(shape, props);
        return std::abs(props.Mass());
    }
    return std::abs(total);
}

// The same, measured as one solid: used only when the quick one says the merge changed it. preciseVolume since
// 2026-12-10: OpenCascade's own sum read a tapered tooth's flank -631 mm3 where it holds +1443 (its mesh 1442.9), so
// a sound merge was refused and the thread fell back to a cut that lost its tapered ends.
// The quick one, face by face, went 13000 mm3 out on 12 crossing counterbores (2026-11-21: cylinder walls split at
// their seams, merged right; measured whole, before and after agreed to 0.2 mm3 of 2.5 million).
static double wholeVolumeOf(const TopoDS_Shape &shape) {
    return preciseVolume(shape);
}

bool oneSurface(const TopoDS_Face &a, const TopoDS_Face &b) {
    return sameSurface(a, b);
}

static thread_local std::string t_why;
const std::string &lastWhy() {
    return t_why;
}

// OpenCascade's merge widens the corners and edges it shares with the shape it was given, in place: a merge
// refused afterwards still left that shape loose (2026-12-09: a bored thread's cut, sound as cut, failed its check
// at 23.8 mm loose after merges round its floor faces were turned down). Both merges below note the tolerances
// first; a merge that needed them looser than they were, or than its own tolerance, is refused and they are put
// back as they were.
namespace {
struct Tolerances {
    std::vector<std::pair<Handle(BRep_TVertex), double>> corners;
    std::vector<std::pair<Handle(BRep_TEdge), double>> edges;
    double loosest = 0;
    explicit Tolerances(const TopoDS_Shape &shape) {
        TopTools_IndexedMapOfShape map;
        TopExp::MapShapes(shape, TopAbs_VERTEX, map);
        for (int i = 1; i <= map.Extent(); ++i)
            if (Handle(BRep_TVertex) tv = Handle(BRep_TVertex)::DownCast(map(i).TShape()))
                corners.push_back({tv, tv->Tolerance()}), loosest = std::max(loosest, tv->Tolerance());
        map.Clear();
        TopExp::MapShapes(shape, TopAbs_EDGE, map);
        for (int i = 1; i <= map.Extent(); ++i)
            if (Handle(BRep_TEdge) te = Handle(BRep_TEdge)::DownCast(map(i).TShape()))
                edges.push_back({te, te->Tolerance()}), loosest = std::max(loosest, te->Tolerance());
    }
    static double loosestOf(const TopoDS_Shape &shape) {
        double t = 0;
        for (TopExp_Explorer v(shape, TopAbs_VERTEX); v.More(); v.Next())
            t = std::max(t, BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())));
        for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next())
            t = std::max(t, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
        return t;
    }
    // Null and the tolerances put back if `result` came out looser than allowed; `why` says how loose.
    TopoDS_Shape keepIfTight(const TopoDS_Shape &result, double own, std::string *why) {
        if (!result.IsNull()) {
            const double now = loosestOf(result), allowed = std::max(loosest, own);
            if (now <= allowed)
                return result;
            if (why)
                *why = "the merge left a corner " + std::to_string(now) + " mm loose (allowed " + std::to_string(allowed) + ")";
        }
        putBack();
        return {};
    }
    void putBack() const {
        for (const auto &[tv, tol] : corners)
            tv->Tolerance(tol);
        for (const auto &[te, tol] : edges)
            te->Tolerance(tol);
    }
};
}


// A merged solid is the same solid when it holds the same within 0.1 % (owner, 2026-12-10). OpenCascade's sums over
// spline faces wander about 0.002 % (a 3.9 mm thread, 0.086 mm3 in 4608); a join gone wrong (a face wound many turns)
// was 1.5 % and more.
static constexpr double kSameVolume = 1e-3;

static TopoDS_Shape sameSurfacesOn(const TopoDS_Shape &shape, int *united, const TopTools_IndexedMapOfShape *only, const TopTools_IndexedMapOfShape *leave) {
    if (united)
        *united = 0;
    t_why.clear();
    const auto note = [](const std::string &what) {
        if (!t_why.empty())
            t_why += "; ";
        t_why += what;
    };
    try {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        // Groups: faces joined across an edge they share with a face of the same surface.
        std::vector<int> parent(std::size_t(faces.Extent()) + 1);
        std::iota(parent.begin(), parent.end(), 0);
        const auto root = [&](int i) {
            while (parent[std::size_t(i)] != i)
                i = parent[std::size_t(i)] = parent[std::size_t(parent[std::size_t(i)])];
            return i;
        };
        for (int i = 1; i <= edgeFaces.Extent(); ++i) {
            const TopTools_ListOfShape &list = edgeFaces(i);
            if (list.Extent() != 2)
                continue;
            const TopoDS_Face a = TopoDS::Face(list.First()), b = TopoDS::Face(list.Last());
            if (leave && (leave->Contains(a) || leave->Contains(b)))
                continue;
            if (!a.IsSame(b) && sameSurface(a, b))
                parent[std::size_t(root(faces.FindIndex(a)))] = root(faces.FindIndex(b));
        }
        std::map<int, std::vector<TopoDS_Face>> groups;
        for (int i = 1; i <= faces.Extent(); ++i)
            groups[root(i)].push_back(TopoDS::Face(faces(i)));
        // Every group joined, then the whole solid checked. When the check fails, only the joins it found fault
        // with are left out and the rest made again (owner, 2026-12-02: one of 22 head bevels' joins left the
        // solid invalid, so all 22 were dropped and the one left in two at random by the merge after).
        std::set<int> skip;
        // Joined by outline, then found at fault in the solid: tried over the seam next round before being left out
        // (owner, 2026-12-02: a two-start thread's crest, a strip in a piece per turn, traced into one face facing
        // against its neighbours; joined piece by piece across the seam it comes out right, one crest one face as Lite).
        std::set<int> noOutline, outlined;
        // The tolerances as they came, for the edge join below (never put back between rounds: OpenCascade's own
        // in-place edge fixes stay, and their tolerances with them; put back, a 3.9 mm thread's merge came out
        // 0.09 mm3 off, 2026-12-10).
        const double tightAllowed = std::max(Tolerances(shape).loosest, 1e-4);
        std::map<int, TopoDS_Face> made;   // each joined group's new face
        Handle(ShapeBuild_ReShape) reshape;
        int joined = 0;
        TopoDS_Shape result;
        for (int round = 0;; ++round) {
        reshape = new ShapeBuild_ReShape();
        joined = 0;
        outlined.clear();
        made.clear();
        for (const auto &[key, group] : groups) {
            if (group.size() < 2 || skip.count(key))
                continue;
            // Pieces of one round surface are looked at even inside the cells: the cut can part a face the cells hold
            // at the seam (a left-hand thread's base cone, 2026-12-02; each cell's own merge sees one piece).
            const bool roundPair = BRep_Tool::Surface(group[0])->IsUPeriodic();
            if (only && !roundPair && std::none_of(group.begin(), group.end(), [&](const TopoDS_Face &f) { return only->Contains(f); }))
                continue;
            std::string why;
            TopoDS_Face madeNow;
            const auto join = [&](const std::vector<TopoDS_Face> &these, bool splice, bool overSeam = false) {
                // The biggest face's surface: the one the shape was built around, rather than a short
                // piece added beside it.
                const TopoDS_Face ref = *std::max_element(these.begin(), these.end(), [](const TopoDS_Face &a, const TopoDS_Face &b) { return areaOf(a) < areaOf(b); });
                TopoDS_Face one;
                // The outline join's edge fixes on a scratch record, kept only when the join is: a refused try left
                // its swaps behind, and the next way of joining these faces had every edge swapped for a copy without
                // its curve on the new face (owner, 2026-12-02: a part-length thread's crest refused for it).
                Handle(ShapeBuild_ReShape) trial = new ShapeBuild_ReShape();
                if (!splice)
                    one = unite(these, ref, trial);
                else {   // ring by ring onto the biggest, each across the circle it shares with what's joined so far
                    one = ref;
                    std::vector<TopoDS_Face> left;
                    for (const TopoDS_Face &f : these)
                        if (!f.IsSame(ref))
                            left.push_back(f);
                    while (!left.empty() && !one.IsNull()) {
                        TopTools_IndexedMapOfShape mine;
                        TopExp::MapShapes(one, TopAbs_EDGE, mine);
                        const auto touches = [&](const TopoDS_Face &f) {
                            for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next())
                                if (mine.Contains(e.Current()) && (overSeam || !BRep_Tool::IsClosed(TopoDS::Edge(e.Current()), f)))
                                    return true;
                            return false;
                        };
                        // Over the seam, the first piece that joins on: a piece meeting what's joined along two runs (a
                        // strip's last bit, between the seam and a cell's wall) goes on before its second run forms.
                        TopoDS_Face joinedNow;
                        auto next = left.end();
                        for (auto it = left.begin(); it != left.end(); ++it) {
                            if (!touches(*it))
                                continue;
                            joinedNow = spliced(one, *it, overSeam);
                            if (!joinedNow.IsNull() || !overSeam) {
                                next = it;
                                break;
                            }
                        }
                        if (next == left.end() || joinedNow.IsNull())
                            one.Nullify();
                        else {
                            one = joinedNow;
                            left.erase(next);
                        }
                    }
                }
                if (one.IsNull() || !BRepCheck_Analyzer(one).IsValid()) {
                    why = one.IsNull() ? "not made into one" : "made, not valid";
                    return false;
                }
                // GB-063: the face made must cover what the faces it replaces did, no more and no less (an
                // outline taken the wrong way round bounds the rest of the surface: valid, and wrong).
                // Over the seam the moved edge curves measure a little apart (17.342374 against 17.342348 mm2 on an M10
                // chamfer, 2026-12-02): 1e-5 there, still far below an outline taken the wrong way round.
                if (!areasAgree(std::vector<TopoDS_Face>(these.begin(), these.end()), one, overSeam ? 1e-5 : 1e-6, why))
                    return false;
                if (!splice)
                    for (const TopoDS_Face &f : these)
                        for (const TopAbs_ShapeEnum kind : {TopAbs_EDGE, TopAbs_VERTEX})
                            for (TopExp_Explorer x(f, kind); x.More(); x.Next()) {
                                TopoDS_Shape to;
                                if (trial->Status(x.Current(), to, Standard_False) != 0 && !reshape->IsRecorded(x.Current()))
                                    reshape->Replace(x.Current(), to);
                            }
                reshape->Replace(these[0], one);
                madeNow = one;
                for (std::size_t k = 1; k < these.size(); ++k)
                    reshape->Remove(these[k]);
                return true;
            };
            if (noOutline.count(key) || !join(group, false)) {
                // Those of them going all the way round, without the rest (owner, 2026-11-21: a countersink cut
                // in two by a thread cell's wall, with a sliver of it down in the thread lying across its
                // wrap-around line, which threw the outline of all three out; the two rings join on their own).
                std::vector<TopoDS_Face> rings;
                for (const TopoDS_Face &f : group) {
                    bool wraps = false;
                    for (TopExp_Explorer e(f, TopAbs_EDGE); e.More() && !wraps; e.Next())
                        wraps = BRep_Tool::IsClosed(TopoDS::Edge(e.Current()), f);
                    if (wraps)
                        rings.push_back(f);
                }
                // Joined edge by edge, as they are (`spliced`). All of them rings too: a thread's head bevel in two
                // rings at the filled shaft's rim, the whole new face's wrap-around line traced as a spline and so
                // refused above (owner, 2026-12-02: one of 22 bevels left in two).
                // Pieces of one round surface cut apart at its seam only (a thread chamfer's strip; a two-start thread's
                // crest, a strip going round and round, in a piece each turn): joined over the seam, one after another
                // (`spliced`, overSeam).
                if (join(group, true, true)) {
                    ++joined;
                    made[key] = madeNow;
                    continue;
                }
                if (rings.size() < 2 || !join(rings, true)) {
                    note(std::to_string(group.size()) + " faces of one surface not merged: " + why);
                    if (only)
                        std::fprintf(stderr, "refine: %zu faces of one surface not merged: %s\n", group.size(), why.c_str());
                    continue;
                }
            }
            if (!noOutline.count(key))
                outlined.insert(key);
            ++joined;
            made[key] = madeNow;
        }
        if (joined == 0)
            return shape;
        result = reshape->Apply(shape);
        // A joined face rebuilt by putting the faces back (another group's fix swapped an edge it shares, the
        // plate's rim circle under a head bevel) comes out without the curves on it of edges it was given them
        // for: the thread's rims round a bevel's top (owner, 2026-12-02: all 22 bevels' joins refused for it,
        // one of them left in two). Each such edge given its curve on the face again, as `spliced` did.
        int restored = 0, unrestored = 0;
        for (const auto &[key, face] : made) {
            const TopoDS_Shape nowShape = reshape->Value(face);
            if (nowShape.IsNull() || nowShape.ShapeType() != TopAbs_FACE)
                continue;
            const TopoDS_Face now = TopoDS::Face(nowShape);
            ShapeFix_Edge curves;
            for (TopExp_Explorer e(now, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(e.Current());
                Standard_Real f0, f1;
                if (!BRep_Tool::CurveOnSurface(edge, now, f0, f1).IsNull())
                    continue;
                if (!BRep_Tool::IsClosed(edge, now) && curves.FixAddPCurve(edge, now, false) &&
                    !BRep_Tool::CurveOnSurface(edge, now, f0, f1).IsNull()) {
                    BRepLib::SameParameter(edge, 1e-7);
                    ++restored;
                } else
                    ++unrestored;
            }
        }
        if (restored + unrestored > 0)
            note(std::to_string(restored) + " edge curve(s) on joined faces given back after rebuilding" +
                 (unrestored ? ", " + std::to_string(unrestored) + " couldn't be" : std::string()));
        if (!BRepCheck_Analyzer(result, true, kParallelCheck).IsValid()) {
            // Turned round only if it still holds what it held: a whole shell can come out inside
            // out and valid (the shelf bracket: -200% volume).
            const TopoDS_Shape turned = turnedRight(result);
            const double was = volumeOf(shape), now = volumeOf(turned);
            if (std::abs(now - was) <= kSameVolume * std::max(std::abs(was), 1.0))
                result = turned;
        }
        const BRepCheck_Analyzer check(result, true, kParallelCheck);
        if (check.IsValid()) {
            // Holding what it held, each join on its own tried when not (2026-12-09: a thread's floor and crest,
            // each joined from a piece per turn into one face wound many turns, valid and meshing right, threw
            // OpenCascade's volume out by 23 mm3 and more; volumes read wrong everywhere after, so such a join is
            // left out and its pieces stay as the cut made them).
            if (shape.ShapeType() != TopAbs_SOLID || made.empty())
                break;
            // OpenCascade's own sum over the whole solid: the faster one face by face read the unjoined cut 951.7 mm3
            // where it holds 1490 (its mesh 1489.7).
            const double was = wholeVolumeOf(shape), close = kSameVolume * std::max(std::abs(was), 1.0), now = wholeVolumeOf(result);
            if (std::abs(now - was) <= close || std::abs(now + was) <= close)
                break;
            std::set<int> off;
            for (const auto &[key, face] : made) {
                Handle(ShapeBuild_ReShape) one = new ShapeBuild_ReShape();
                const std::vector<TopoDS_Face> &g = groups[key];
                one->Replace(g[0], face);
                for (std::size_t k = 1; k < g.size(); ++k)
                    one->Remove(g[k]);
                const double v = wholeVolumeOf(one->Apply(shape));
                if (std::abs(v - was) > close && std::abs(v + was) > close)
                    off.insert(key);
            }
            if (off.empty() || round >= 3) {
                note("joined, the volume came out " + std::to_string(now) + " mm3, not " + std::to_string(was) +
                     (off.empty() ? " (no one join found at fault)" : " (still, after leaving joins out)"));
                return {};
            }
            for (const int key : off)
                skip.insert(key);
            note(std::to_string(off.size()) + " join(s) left out: each threw the solid's volume out (a face wound round many turns)");
            continue;
        }
        // The joins at fault: a new face, or an edge or corner of it, the check found fault with on its own (not
        // just as part of the shell, which marks every face of a shell it can't orient), or a new face facing the
        // other way from a neighbour: an edge it shares run the same way in both faces.
        BRepCheck_Status first = BRepCheck_NoError;
        const auto ownFault = [&](const TopoDS_Shape &sub) {
            const Handle(BRepCheck_Result) &r = check.Result(sub);
            if (r.IsNull())
                return false;
            for (const BRepCheck_Status st : r->Status())
                if (st != BRepCheck_NoError) {
                    if (first == BRepCheck_NoError)
                        first = st;
                    return true;
                }
            return false;
        };
        TopTools_IndexedDataMapOfShapeListOfShape edgeFacesNow;
        TopExp::MapShapesAndAncestors(result, TopAbs_EDGE, TopAbs_FACE, edgeFacesNow);
        TopTools_IndexedMapOfShape madeFaces;
        for (const auto &[key, face] : made)
            madeFaces.Add(reshape->Value(face));
        TopTools_IndexedMapOfShape faced;   // new faces facing the other way from a neighbour
        for (TopExp_Explorer f(result, TopAbs_FACE); f.More(); f.Next()) {
            if (!madeFaces.Contains(f.Current()))
                continue;
            const TopoDS_Face mine = TopoDS::Face(f.Current());
            for (TopExp_Explorer e(mine, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(e.Current());
                if (BRep_Tool::IsClosed(edge, mine) || !edgeFacesNow.Contains(edge))
                    continue;
                for (const TopoDS_Shape &other : edgeFacesNow.FindFromKey(edge)) {
                    if (other.IsSame(mine))
                        continue;
                    for (TopExp_Explorer o(result, TopAbs_FACE); o.More(); o.Next()) {   // as it lies in the shell
                        if (!o.Current().IsSame(other))
                            continue;
                        for (TopExp_Explorer oe(o.Current(), TopAbs_EDGE); oe.More(); oe.Next())
                            if (oe.Current().IsSame(edge) && oe.Current().Orientation() == edge.Orientation())
                                faced.Add(mine);
                        break;
                    }
                }
            }
        }
        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: the merge the check refused, and its input
            static std::atomic<int> calls{0};
            const std::string at = std::string(dump) + "/refused-" + std::to_string(++calls);
            BRepTools::Write(result, (at + "-round" + std::to_string(round) + ".brep").c_str());
            BRepTools::Write(shape, (at + "-input.brep").c_str());
        }
        std::set<int> guilty;
        for (const auto &[key, face] : made) {
            const TopoDS_Shape now = reshape->Value(face);
            bool bad = faced.Contains(now) || ownFault(now);
            for (const TopAbs_ShapeEnum kind : {TopAbs_EDGE, TopAbs_VERTEX})
                for (TopExp_Explorer e(now, kind); e.More() && !bad; e.Next())
                    bad = ownFault(e.Current());
            if (bad)
                guilty.insert(key);
        }
        if (first == BRepCheck_NoError && !faced.IsEmpty())
            first = BRepCheck_BadOrientationOfSubshape;
        if (guilty.empty() || round >= 3) {
            note("the merged solid isn't valid (" + std::to_string(joined) + " group(s) joined, check status " + std::to_string(int(first)) +
                 (guilty.empty() ? ", no one join found at fault)" : ", still after leaving out joins)"));
            return {};
        }
        int retried = 0;
        for (const int key : guilty)
            if (outlined.count(key)) {
                noOutline.insert(key);
                ++retried;
            } else
                skip.insert(key);
        note(std::to_string(guilty.size()) + " join(s) not valid in the solid (check status " + std::to_string(int(first)) + "): " +
             std::to_string(guilty.size() - std::size_t(retried)) + " left out, " + std::to_string(retried) + " tried again over the seam");
        }
        // Straight edges cut in two at a corner that's gone (FreeCAD's process, modelRefine.cpp:1326:
        // BRepLib_FuseEdges, circles and seams left alone). Asking for the faces it touches first
        // builds its chains; Perform() alone found none.
        TopTools_IndexedMapOfShape avoid;
        for (TopExp_Explorer f(result, TopAbs_FACE); f.More(); f.Next())
            for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge edge = TopoDS::Edge(e.Current());
                double a, b;
                const Handle(Geom_Curve) c = BRep_Tool::Curve(edge, a, b);
                if (BRep_Tool::IsClosed(edge, TopoDS::Face(f.Current())) || (!c.IsNull() && c->IsKind(STANDARD_TYPE(Geom_Conic)))
                    || (leave && leave->Contains(f.Current())))
                    avoid.Add(edge);
            }
        // OpenCascade's edge join widens the solid's own corners in place, even where its result isn't kept
        // (2026-12-10: a tapered tooth's, 8.8 mm, and the cut refused for it): put back unless it is.
        const Tolerances beforeFuse(result);
        BRepLib_FuseEdges fuse(result, Standard_True);
        fuse.AvoidEdges(avoid);
        TopTools_DataMapOfShapeShape touched;
        fuse.Faces(touched);
        if (!touched.IsEmpty()) {
            const TopoDS_Shape fused = fuse.Shape();
            // Kept only holding what it held (2026-12-09: edges joined along a face wound round many turns: valid,
            // the solid's volume 17 times over and its faces never meshed).
            const bool solid = shape.ShapeType() == TopAbs_SOLID;
            const double before = solid ? wholeVolumeOf(result) : 0, after = solid ? wholeVolumeOf(fused) : 0;
            const double loose = Tolerances::loosestOf(fused);
            const bool holds = std::abs(after - before) <= kSameVolume * std::max(std::abs(before), 1.0);
            if (BRepCheck_Analyzer(fused, true, kParallelCheck).IsValid() && holds && loose <= tightAllowed)
                result = fused;
            else {
                beforeFuse.putBack();
                if (!holds)
                    note("straight edges left unjoined: joined, the volume came out " + std::to_string(after) + " mm3, not " + std::to_string(before));
                else if (loose > tightAllowed)
                    note("straight edges left unjoined: joined, an edge or corner came out " + std::to_string(loose) + " mm loose");
            }
        } else
            beforeFuse.putBack();
        // Joined faces must hold what the faces they replace held. A shell joined valid but inside
        // out (the converted shelf bracket, -200% volume after the merge) is turned back; anything
        // else that changed what it holds isn't the same solid.
        if (shape.ShapeType() == TopAbs_SOLID) {
            double was = volumeOf(shape), now = volumeOf(result);
            if (std::abs(now - was) > kSameVolume * std::max(std::abs(was), 1.0)) {
                was = wholeVolumeOf(shape);
                now = wholeVolumeOf(result);
            }
            const double close = kSameVolume * std::max(std::abs(was), 1.0);
            if (std::abs(now + was) <= close && std::abs(was) > close) {
                // Its faces turned round as a whole solid would be: a solid merely flagged reversed
                // isn't valid, and OpenCascade's merge after this one then refused it (hinge_female's
                // countersinks stayed in halves, round 6).
                const TopoDS_Shape turned = turnedRight(result);
                if (std::abs(volumeOf(turned) - was) > close || !BRepCheck_Analyzer(turned, true, kParallelCheck).IsValid()) {
                    note("the merged solid came out inside out and couldn't be turned back");
                    return {};
                }
                result = turned;
            } else if (std::abs(now - was) > close) {
                note("the volume changed: " + std::to_string(now) + " mm3, was " + std::to_string(was));
                return {};
            }
        }
        if (united)
            *united = joined;
        return result;
    } catch (const Standard_Failure &e) {
        note(std::string("OpenCascade stopped: ") + (e.GetMessageString() ? e.GetMessageString() : "no message"));
        return {};
    }
}

TopoDS_Shape sameSurfaces(const TopoDS_Shape &shape, int *united, const TopTools_IndexedMapOfShape *only, const TopTools_IndexedMapOfShape *leave) {
    Tolerances was(shape);
    const TopoDS_Shape made = sameSurfacesOn(shape, united, only, leave);
    if (made.IsSame(shape))
        return made;
    std::string why;
    const TopoDS_Shape result = was.keepIfTight(made, 1e-4, &why);
    if (!why.empty()) {
        if (united)
            *united = 0;
        t_why += (t_why.empty() ? "" : "; ") + why;
    }
    return result;
}

// Why onShaftSurfaces left a face lying on a cylinder as it was (2026-12-09: a cap's crest strip lay 1e-8 mm on its
// bore and stayed a spline, unsaid): each reason, the last call's, for its callers' logs.
static thread_local std::string g_onShaftWhy;
const std::string &onShaftWhy() { return g_onShaftWhy; }

TopoDS_Shape onShaftSurfaces(const TopoDS_Shape &shape, int *rebuilt) {
    if (rebuilt)
        *rebuilt = 0;
    g_onShaftWhy.clear();
    const auto said = [](int face, const char *why) {
        g_onShaftWhy += (g_onShaftWhy.empty() ? "" : "; ") + std::string("face ") + std::to_string(face) + ": " + why;
    };
    try {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(shape, TopAbs_FACE, faces);
        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        Handle(ShapeBuild_ReShape) reshape = new ShapeBuild_ReShape();
        int count = 0;
        for (int i = 1; i <= faces.Extent(); ++i) {
            const TopoDS_Face face = TopoDS::Face(faces(i));
            const BRepAdaptor_Surface spline(face);
            if (spline.GetType() != GeomAbs_BSplineSurface)
                continue;
            double u0, u1, v0, v1;
            BRepTools::UVBounds(face, u0, u1, v0, v1);
            // Each cylinder beside it, once, with where it's placed.
            std::vector<std::pair<Handle(Geom_CylindricalSurface), TopLoc_Location>> beside;
            for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
                const int at = edgeFaces.FindIndex(e.Current());
                if (at == 0)
                    continue;
                for (const TopoDS_Shape &other : edgeFaces(at)) {
                    if (other.IsSame(face))
                        continue;
                    TopLoc_Location where;
                    const auto c = Handle(Geom_CylindricalSurface)::DownCast(BRep_Tool::Surface(TopoDS::Face(other), where));
                    if (c && std::none_of(beside.begin(), beside.end(), [&](const auto &b) { return b.first == c && b.second == where; }))
                        beside.emplace_back(c, where);
                }
            }
            for (const auto &[c, where] : beside) {
                const gp_Cylinder cy = c->Cylinder().Transformed(where.Transformation());
                const gp_Vec axis(cy.Axis().Direction());
                const auto off = [&](const gp_Pnt &x) {
                    const gp_Vec w(cy.Location(), x);
                    return std::abs((w - axis * w.Dot(axis)).Magnitude() - cy.Radius());
                };
                double worst = 0;
                for (int p = 0; p <= 24 && worst <= 1e-5; ++p)
                    for (int q = 0; q <= 24 && worst <= 1e-5; ++q)
                        worst = std::max(worst, off(spline.Value(u0 + (u1 - u0) * p / 24, v0 + (v1 - v0) * q / 24)));
                for (TopExp_Explorer e(face, TopAbs_EDGE); e.More() && worst <= 1e-5; e.Next()) {
                    const BRepAdaptor_Curve curve(TopoDS::Edge(e.Current()));
                    for (int p = 0; p <= 24; ++p)
                        worst = std::max(worst, off(curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * p / 24)));
                }
                if (worst > 1e-5)
                    continue;
                // The face on the cylinder, its wires as they are; their curves on it fitted anew. On an exact copy of it:
                // an edge holds one curve per surface, and the crest's run turns on from the shaft face's (on the shaft's
                // own object the fit overwrote the curve the face above had on their shared edge, and the solid failed).
                BRep_Builder build;
                TopoDS_Face onIt;
                build.MakeFace(onIt, Handle(Geom_Surface)::DownCast(c->Copy()), where, BRep_Tool::Tolerance(face));
                for (TopExp_Explorer w(face.Oriented(TopAbs_FORWARD), TopAbs_WIRE); w.More(); w.Next())
                    build.Add(onIt, w.Current());
                ShapeFix_Face fix(onIt);
                fix.FixMissingSeamMode() = 0;
                fix.Perform();
                onIt = fix.Face();
                // Facing out where the spline did: its outward normal against the cylinder's own.
                gp_Dir was, now;
                if (!outward(face, was)) {
                    said(i, "its outward side couldn't be found");
                    break;
                }
                onIt.Orientation(TopAbs_FORWARD);
                if (!outward(onIt, now)) {
                    said(i, "the rebuilt face's outward side couldn't be found");
                    break;
                }
                if (was.Dot(now) < 0)
                    onIt.Orientation(TopAbs_REVERSED);
                if (!BRepCheck_Analyzer(onIt).IsValid()) {
                    said(i, "rebuilt on the cylinder it wasn't a valid face");
                    break;
                }
                if (std::string whyArea; !areasAgree({face}, onIt, 1e-5, whyArea)) {
                    said(i, ("rebuilt on the cylinder its " + whyArea + " mm2").c_str());
                    break;
                }
                reshape->Replace(face, onIt);
                ++count;
                break;
            }
        }
        if (count == 0)
            return {};
        const TopoDS_Shape result = reshape->Apply(shape);
        if (!BRepCheck_Analyzer(result, true, kParallelCheck).IsValid()) {
            said(0, ("with " + std::to_string(count) + " face(s) rebuilt the shape wasn't valid").c_str());
            return {};
        }
        if (rebuilt)
            *rebuilt = count;
        return result;
    } catch (const Standard_Failure &f) {
        g_onShaftWhy += std::string("; OpenCascade stopped it: ") + (f.GetMessageString() ? f.GetMessageString() : "");
        return {};
    }
}

bool roundsDraw(const TopoDS_Shape &shape) {
    try {
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
            const TopoDS_Face face = TopoDS::Face(e.Current());
            const BRepAdaptor_Surface surface(face, false);
            if (surface.GetType() != GeomAbs_Cylinder && surface.GetType() != GeomAbs_Cone)
                continue;
            bool wraps = false;
            for (TopExp_Explorer x(face, TopAbs_EDGE); x.More() && !wraps; x.Next())
                wraps = BRep_Tool::IsClosed(TopoDS::Edge(x.Current()), face);
            if (!wraps)
                continue;
            const TopoDS_Face alone = TopoDS::Face(BRepBuilderAPI_Copy(face, true, false).Shape());
            Bnd_Box box;
            BRepBndLib::Add(alone, box);
            BRepMesh_IncrementalMesh(alone, std::max(1e-3, std::sqrt(box.SquareExtent()) * 0.01), false, 0.5, false);
            TopLoc_Location where;
            const Handle(Poly_Triangulation) drawn = BRep_Tool::Triangulation(alone, where);
            if (drawn.IsNull() || drawn->NbTriangles() == 0)
                return false;
        }
        return true;
    } catch (const Standard_Failure &) {
        return false;
    }
}

// One wrapped round face drawn on its own; the triangles, or -1.
static int drawnTriangles(const TopoDS_Face &face) {
    const TopoDS_Face alone = TopoDS::Face(BRepBuilderAPI_Copy(face, true, false).Shape());
    Bnd_Box box;
    BRepBndLib::Add(alone, box);
    BRepMesh_IncrementalMesh(alone, std::max(1e-3, std::sqrt(box.SquareExtent()) * 0.01), false, 0.5, false);
    TopLoc_Location where;
    const Handle(Poly_Triangulation) drawn = BRep_Tool::Triangulation(alone, where);
    return drawn.IsNull() ? -1 : drawn->NbTriangles();
}

// Every round face that can't be drawn, built again from its rims (its edges other than the
// wrap-around one) on the same surface, the wrap-around line added by ShapeFix_Face as a made
// cylinder or cone has it. The edges it re-makes are swapped in its neighbours too. Null unless
// every such face then draws, keeps its area, and the body stays valid with its volume.
static TopoDS_Shape reseamed(const TopoDS_Shape &shape) {
    Handle(ShapeBuild_ReShape) context = new ShapeBuild_ReShape;
    BRep_Builder builder;
    bool any = false;
    for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
        const TopoDS_Face face = TopoDS::Face(e.Current());
        const GeomAbs_SurfaceType kind = BRepAdaptor_Surface(face, false).GetType();
        if ((kind != GeomAbs_Cylinder && kind != GeomAbs_Cone) || drawnTriangles(face) > 0)
            continue;
        Handle(TopTools_HSequenceOfShape) rims = new TopTools_HSequenceOfShape, wires;
        for (TopExp_Explorer x(face, TopAbs_EDGE); x.More(); x.Next())
            if (!BRep_Tool::IsClosed(TopoDS::Edge(x.Current()), face))
                rims->Append(x.Current());
        ShapeAnalysis_FreeBounds::ConnectEdgesToWires(rims, Precision::Confusion(), false, wires);
        TopLoc_Location where;
        const Handle(Geom_Surface) surface = BRep_Tool::Surface(face, where);
        TopoDS_Face bare = BRepBuilderAPI_MakeFace(surface, Precision::Confusion()).Face();
        bare.Location(where);
        TopoDS_Face rebuilt = TopoDS::Face(bare.EmptyCopied());
        for (int k = 1; k <= wires->Length(); ++k)
            builder.Add(rebuilt, wires->Value(k));
        ShapeFix_Face fix(rebuilt);
        fix.SetContext(context);
        fix.FixMissingSeamMode() = 1;
        fix.FixOrientationMode() = 1;
        fix.Perform();
        TopoDS_Face made = fix.Face();
        made.Orientation(face.Orientation());
        GProp_GProps was, now;
        BRepGProp::SurfaceProperties(face, was);
        BRepGProp::SurfaceProperties(made, now);
        if (drawnTriangles(made) <= 0 || std::abs(now.Mass() - was.Mass()) > 1e-6 * std::max(1.0, was.Mass()))
            return {};
        context->Replace(face, made);
        any = true;
    }
    if (!any)
        return {};
    const TopoDS_Shape result = context->Apply(shape);
    GProp_GProps was, now;
    BRepGProp::VolumeProperties(shape, was);
    BRepGProp::VolumeProperties(result, now);
    if (!BRepCheck_Analyzer(result).IsValid() || std::abs(now.Mass() - was.Mass()) > 1e-6 * std::max(1.0, std::abs(was.Mass()))
        || !roundsDraw(result))
        return {};
    return result;
}

static TopoDS_Shape unifyDrawableOn(const TopoDS_Shape &shape, double linear, double angular, const TopTools_IndexedMapOfShape *leave) {
    try {
        TopTools_MapOfShape left;   // `leave`'s edges and corners
        if (leave)
            for (int i = 1; i <= leave->Extent(); ++i) {
                for (TopExp_Explorer e(leave->FindKey(i), TopAbs_EDGE); e.More(); e.Next())
                    left.Add(e.Current());
                for (TopExp_Explorer v(leave->FindKey(i), TopAbs_VERTEX); v.More(); v.Next())
                    left.Add(v.Current());
            }
        ShapeUpgrade_UnifySameDomain unify(shape, true, true, false);
        unify.SetLinearTolerance(linear);
        unify.SetAngularTolerance(angular);
        unify.KeepShapes(left);
        unify.Build();
        if (roundsDraw(unify.Shape()))
            return unify.Shape();
        // The merge can leave a round's merged face with no wrap-around line it can be drawn
        // along (hinge_female's countersinks, round 6): built again on its own surface from its
        // rims, with OpenCascade's healing adding the wrap-around line, as a made cone has one.
        if (const TopoDS_Shape again = reseamed(unify.Shape()); !again.IsNull())
            return again;
        // Again, the halves of every round left as they are.
        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        TopTools_MapOfShape keep = left;
        for (int i = 1; i <= edgeFaces.Extent(); ++i) {
            const TopTools_ListOfShape &list = edgeFaces(i);
            if (list.Extent() != 2)
                continue;
            const TopoDS_Face a = TopoDS::Face(list.First()), b = TopoDS::Face(list.Last());
            const GeomAbs_SurfaceType kind = BRepAdaptor_Surface(a, false).GetType();
            if ((kind == GeomAbs_Cylinder || kind == GeomAbs_Cone) && !a.IsSame(b) && sameSurface(a, b))
                keep.Add(edgeFaces.FindKey(i));
        }
        ShapeUpgrade_UnifySameDomain again(shape, true, true, false);
        again.SetLinearTolerance(linear);
        again.SetAngularTolerance(angular);
        again.KeepShapes(keep);
        again.Build();
        return roundsDraw(again.Shape()) ? again.Shape() : TopoDS_Shape();
    } catch (const Standard_Failure &) {
        return {};
    }
}

TopoDS_Shape unifyDrawable(const TopoDS_Shape &shape, double linear, double angular, const TopTools_IndexedMapOfShape *leave) {
    Tolerances was(shape);
    std::string why;
    const TopoDS_Shape result = was.keepIfTight(unifyDrawableOn(shape, linear, angular, leave), linear, &why);
    if (!why.empty())
        std::fprintf(stderr, "refine: faces of one surface not merged for drawing: %s\n", why.c_str());
    return result;
}


} // namespace refine
