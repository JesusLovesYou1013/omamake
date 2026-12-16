// STEP from an exact shape (engine/exactstep.h) and the one STEP writer (stepwrite.h); 2026-12-10, parity item 4.

#include "engine/exactstep.h"
#include "engine/heavy/stepwrite.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepCheck.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <ElCLib.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_SphericalSurface.hxx>
#include <Geom_ToroidalSurface.hxx>
#include <IFSelect_ReturnStatus.hxx>
#include <Interface_Static.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeCustom.hxx>
#include <ShapeFix_Face.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_Solid.hxx>
#include <Standard_Failure.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <BinTools.hxx>
#include <type_traits>

namespace omamake {
namespace heavy {

bool writeStepShape(const TopoDS_Shape &shape, const std::string &path, std::string &why) {
    try {
        Interface_Static::SetCVal("write.step.unit", "MM");
        // A tight fillet is a torus whose tube is wider than its ring. Written as a revolved
        // circle, Fusion takes the wrong branch of it and dents the surface in. As an exact
        // spline there's only the patch itself to read.
        const TopoDS_Shape splines = ShapeCustom::ConvertToBSpline(shape, false, true, false, false);
        STEPControl_Writer writer;
        if (writer.Transfer(splines, STEPControl_AsIs) != IFSelect_RetDone) {
            why = "That body couldn't be put in a STEP file.";
            return false;
        }
        if (writer.Write(path.c_str()) != IFSelect_RetDone) {
            why = "Couldn't write that file.";
            return false;
        }
        return true;
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
}

} // namespace heavy

namespace {

gp_Pnt pnt(const double *x) { return gp_Pnt(x[0], x[1], x[2]); }
gp_Pnt pnt(const std::array<double, 3> &x) { return gp_Pnt(x[0], x[1], x[2]); }

// How far `p` lies from the whole of surface `x` (mm); 0 for a kind with no formula here (such a face isn't written).
double offSurface(const ExactSurface &x, const gp_Pnt &p) {
    const gp_Vec d = gp_Vec(x.d[0], x.d[1], x.d[2]).Normalized();
    const gp_Vec v(gp_Pnt(x.c[0], x.c[1], x.c[2]), p);
    const double h = v.Dot(d), rho = (v - d * h).Magnitude();
    switch (x.kind) {
    case ExactSurface::Plane: return std::abs(h);
    case ExactSurface::Cylinder: return std::abs(rho - x.r);
    case ExactSurface::Cone: return std::abs(rho * std::cos(x.half) - h * std::sin(x.half));
    case ExactSurface::Sphere: return std::abs(v.Magnitude() - x.r);
    case ExactSurface::Torus: return std::abs(std::hypot(rho - x.R, h) - x.r);
    default: return 0;
    }
}

// The farthest `n` points along curve `c` lie from either of edge `e`'s two faces' true surfaces.
template <class Curve>
double onSurfacesOf(const std::vector<ExactSurface> &faces, const ExactCurve &e, const Curve &c, double first, double last, int n) {
    double worst = 0;
    for (int k = 0; k <= n; ++k) {
        gp_Pnt q;
        c.D0(first + (last - first) * k / n, q);
        for (const int f : e.faces)
            if (f >= 0 && std::size_t(f) < faces.size())
                worst = std::max(worst, offSurface(faces[std::size_t(f)], q));
    }
    return worst;
}

// One body's solid from its exact shape. Tolerance: the gap allowed where edges and faces meet (mm).
bool solidOf(const ExactStepBody &b, std::size_t index, TopoDS_Shape &out, std::string &why, std::string &log) {
    constexpr double tol = 1e-6;
    const ExactShape &s = b.shape;
    // How long each stage took (ms), for the log.
    std::string stages;
    auto lap = std::chrono::steady_clock::now();
    const auto stage = [&](const char *name) {
        const auto now = std::chrono::steady_clock::now();
        stages += std::string(stages.empty() ? "" : ", ") + name + " " + std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(now - lap).count());
        lap = now;
    };
    const auto fail = [&](const std::string &w) {
        why = "body " + std::to_string(index + 1) + ": " + w;
        return false;
    };
    // Corners.
    std::vector<TopoDS_Vertex> corner(s.corners.size());
    for (std::size_t i = 0; i < s.corners.size(); ++i)
        corner[i] = BRepBuilderAPI_MakeVertex(gp_Pnt(s.corners[i][0], s.corners[i][1], s.corners[i][2]));
    const auto onSurfaces = [&](const ExactCurve &e, const auto &curve, int n) -> double {
        if constexpr (std::is_same_v<std::decay_t<decltype(curve)>, BRepAdaptor_Curve>)
            return onSurfacesOf(s.faces, e, curve, curve.FirstParameter(), curve.LastParameter(), n);
        else
            return onSurfacesOf(s.faces, e, *curve, curve->FirstParameter(), curve->LastParameter(), n);
    };
    // Edges, each made once and shared by the two faces either side of it.
    std::vector<TopoDS_Edge> edge(s.edges.size());
    double fitted = 0;   // the farthest any edge's true points lie from the curve made through them
    for (std::size_t i = 0; i < s.edges.size(); ++i) {
        const ExactCurve &e = s.edges[i];
        const std::string what = "edge " + std::to_string(i);
        if (e.faces[0] < 0 || e.faces[1] < 0)
            return fail(what + " has a face on one side only");
        const bool ends = e.corners[0] >= 0 && e.corners[1] >= 0 && std::size_t(e.corners[0]) < corner.size() && std::size_t(e.corners[1]) < corner.size();
        const bool closed = e.closed || !ends;
        const std::vector<std::array<double, 3>> &pts = i < b.edgePoints.size() ? b.edgePoints[i] : std::vector<std::array<double, 3>>{};
        BRepBuilderAPI_MakeEdge made;
        if (e.kind == ExactCurve::Line) {
            if (!ends)
                return fail(what + " is a line without two corners");
            made.Init(new Geom_Line(gp_Lin(pnt(e.a), gp_Dir(e.d[0], e.d[1], e.d[2]))), corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
        } else if (e.kind == ExactCurve::Circle) {
            gp_Dir axis(e.d[0], e.d[1], e.d[2]);
            gp_Circ circle(gp_Ax2(pnt(e.c), axis), e.r);
            if (closed) {
                made.Init(new Geom_Circle(circle));
            } else {
                // The way round from a to b that passes the edge's middle point.
                if (pts.size() >= 3) {
                    const double ua = ElCLib::Parameter(circle, pnt(e.a)), ub = ElCLib::Parameter(circle, pnt(e.b)),
                                 um = ElCLib::Parameter(circle, pnt(pts[pts.size() / 2]));
                    const auto ahead = [](double from, double to) { double d = to - from; while (d < 0) d += 2 * M_PI; while (d >= 2 * M_PI) d -= 2 * M_PI; return d; };
                    if (ahead(ua, um) > ahead(ua, ub))
                        circle = gp_Circ(gp_Ax2(pnt(e.c), axis.Reversed()), e.r);
                } else {
                    return fail(what + " is an arc without points along it");
                }
                made.Init(new Geom_Circle(circle), corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
            }
        } else {
            // Any other curve (Lite's edges between two curved faces): a smooth spline through points on its true
            // curve about 0.5 mm apart, more of them until it lies on both its faces' true surfaces within 0.00002 mm
            // all along (checked between the points, not only at them).
            std::vector<gp_Pnt> p;
            for (const auto &q : pts)
                if (p.empty() || p.back().Distance(pnt(q)) > tol)
                    p.push_back(pnt(q));
            if (closed && p.size() > 2 && p.front().Distance(p.back()) <= 1e-4)
                p.pop_back();
            if (p.size() < (closed ? 3u : 2u))
                return fail(what + " has too few points on its true curve (" + std::to_string(pts.size()) + ")");
            if (!closed) {   // its ends exactly the corners
                p.front() = BRep_Tool::Pnt(corner[std::size_t(e.corners[0])]);
                p.back() = BRep_Tool::Pnt(corner[std::size_t(e.corners[1])]);
            }
            double length = 0;
            for (std::size_t k = 1; k < p.size(); ++k)
                length += p[k - 1].Distance(p[k]);
            std::size_t every = std::max<std::size_t>(1, std::size_t(0.5 / std::max(1e-9, length / double(p.size()))));
            Handle(Geom_BSplineCurve) curve;
            double off = 0;
            for (;;) {
                std::vector<gp_Pnt> use;
                for (std::size_t k = 0; k < p.size(); k += every)
                    use.push_back(p[k]);
                if (!closed && use.back().Distance(p.back()) > 0) {   // its last point the corner, never one just short of it
                    if (use.size() > 2 && use.back().Distance(p.back()) < 0.125)
                        use.back() = p.back();
                    else
                        use.push_back(p.back());
                }
                if (use.size() < (closed ? 3u : 2u)) {
                    every = 1;
                    continue;
                }
                Handle(TColgp_HArray1OfPnt) arr = new TColgp_HArray1OfPnt(1, int(use.size()));
                for (std::size_t k = 0; k < use.size(); ++k)
                    arr->SetValue(int(k) + 1, use[k]);
                GeomAPI_Interpolate through(arr, closed ? Standard_True : Standard_False, tol);
                through.Perform();
                if (!through.IsDone())
                    return fail(what + ": no curve could be made through its points");
                curve = through.Curve();
                off = onSurfaces(e, curve, int(use.size()) * 8);
                if (off <= 2e-5 || every == 1)
                    break;
                every = std::max<std::size_t>(1, every / 2);
            }
            if (closed)
                made.Init(curve);
            else
                made.Init(curve, corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
            fitted = std::max(fitted, off);
        }
        if (e.kind == ExactCurve::Line || e.kind == ExactCurve::Circle) {
            if (made.IsDone()) {
                BRepAdaptor_Curve on(made.Edge());
                fitted = std::max(fitted, onSurfaces(e, on, 64));
            }
        }
        if (!made.IsDone())
            return fail(what + " couldn't be made (" + std::to_string(int(made.Error())) + ")");
        edge[i] = made.Edge();
    }
    if (fitted > 1e-4)
        return fail("an edge's curve is " + std::to_string(fitted) + " mm off its faces' true surfaces (over 0.0001 mm)");
    stage("edges");
    // Faces: each on its true surface, bounded by its edges.
    BRepBuilderAPI_Sewing sew(tol);
    for (std::size_t f = 0; f < s.faces.size(); ++f) {
        const ExactSurface &x = s.faces[f];
        const std::string what = "face " + std::to_string(f);
        const gp_Dir d(x.d[0], x.d[1], x.d[2]);
        Handle(Geom_Surface) surface;
        switch (x.kind) {
        case ExactSurface::Plane: surface = new Geom_Plane(gp_Pln(pnt(x.c), d)); break;
        case ExactSurface::Cylinder: surface = new Geom_CylindricalSurface(gp_Cylinder(gp_Ax3(pnt(x.c), d), x.r)); break;
        case ExactSurface::Cone: surface = new Geom_ConicalSurface(gp_Cone(gp_Ax3(pnt(x.c), d), x.half, 0.0)); break;
        case ExactSurface::Sphere: surface = new Geom_SphericalSurface(gp_Sphere(gp_Ax3(pnt(x.c), gp::DZ()), x.r)); break;
        // R < 0 (2026-12-16, Lite's round turned past its arc's axis: the tube's middle on the far side): the same
        // spindle torus, whose inner part that face is.
        case ExactSurface::Torus: surface = new Geom_ToroidalSurface(gp_Torus(gp_Ax3(pnt(x.c), d), std::abs(x.R), x.r)); break;
        default: {
            static const char *names[] = {"plane", "cylinder", "cone", "sphere", "torus", "other", "extrusion", "revolution", "helical", "spline"};
            return fail(what + " is a " + std::string(x.kind >= 0 && x.kind <= ExactSurface::Spline ? names[x.kind] : "?") +
                        " surface, not yet written straight from Lite");
        }
        }
        Handle(TopTools_HSequenceOfShape) mine = new TopTools_HSequenceOfShape, wires;
        for (std::size_t i = 0; i < s.edges.size(); ++i)
            if (s.edges[i].faces[0] == int(f) || s.edges[i].faces[1] == int(f))
                mine->Append(edge[i]);
        TopoDS_Face face;
        if (mine->IsEmpty()) {   // a whole sphere or torus: its own natural bounds
            BRepBuilderAPI_MakeFace whole(surface, tol);
            if (!whole.IsDone())
                return fail(what + " (whole) couldn't be made");
            face = whole.Face();
        } else {
            ShapeAnalysis_FreeBounds::ConnectEdgesToWires(mine, tol, Standard_True, wires);
            if (wires.IsNull() || wires->IsEmpty())
                return fail(what + ": its edges don't join into loops");
            BRepBuilderAPI_MakeFace mk(surface, TopoDS::Wire(wires->Value(1)), Standard_True);
            for (int w = 2; w <= wires->Length() && mk.IsDone(); ++w)
                mk.Add(TopoDS::Wire(wires->Value(w)));
            if (!mk.IsDone())
                return fail(what + " couldn't be made on its surface (" + std::to_string(int(mk.Error())) + ")");
            ShapeFix_Face fix(mk.Face());
            fix.SetPrecision(tol);
            fix.SetMaxTolerance(1e-4);
            fix.Perform();
            face = fix.Face();
        }
        sew.Add(face);
    }
    stage("faces");
    sew.Perform();
    stage("sewing");
    if (sew.NbFreeEdges() > 0)
        return fail(std::to_string(sew.NbFreeEdges()) + " edge(s) left open where the faces meet");
    // One solid from each closed shell; a shell inside another is a hollow in it (a body may be several pieces, and a
    // piece may hold a sealed hollow).
    std::vector<TopoDS_Solid> pieces;
    std::vector<double> sizes;
    for (TopExp_Explorer ex(sew.SewedShape(), TopAbs_SHELL); ex.More(); ex.Next()) {
        const TopoDS_Solid one = ShapeFix_Solid().SolidFromShell(TopoDS::Shell(ex.Current()));
        if (one.IsNull())
            return fail("a shell of its faces didn't close into a solid");
        GProp_GProps p;
        BRepGProp::VolumeProperties(one, p);
        pieces.push_back(one);
        sizes.push_back(std::abs(p.Mass()));
    }
    if (pieces.empty())
        return fail("its faces didn't join into a shell");
    std::vector<std::size_t> order(pieces.size());
    for (std::size_t k = 0; k < order.size(); ++k)
        order[k] = k;
    std::sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return sizes[x] > sizes[y]; });
    std::vector<TopoDS_Solid> outer;
    for (const std::size_t k : order) {
        TopExp_Explorer v(pieces[k], TopAbs_VERTEX);
        const gp_Pnt at = v.More() ? BRep_Tool::Pnt(TopoDS::Vertex(v.Current())) : gp_Pnt();
        bool hollow = false;
        for (TopoDS_Solid &o : outer) {
            BRepClass3d_SolidClassifier in(o, at, tol);
            if (in.State() == TopAbs_IN) {   // a hollow: its shell, facing in, added to the piece round it
                TopExp_Explorer sh(pieces[k], TopAbs_SHELL);
                BRep_Builder bb;
                TopoDS_Solid with = TopoDS::Solid(o.EmptyCopied());
                for (TopExp_Explorer os(o, TopAbs_SHELL); os.More(); os.Next())
                    bb.Add(with, os.Current());
                bb.Add(with, sh.Current().Reversed());
                o = with;
                hollow = true;
                break;
            }
        }
        if (!hollow)
            outer.push_back(pieces[k]);
    }
    TopoDS_Shape made;
    if (outer.size() == 1) {
        made = outer.front();
    } else {
        BRep_Builder bb;
        TopoDS_Compound all;
        bb.MakeCompound(all);
        for (const TopoDS_Solid &o : outer)
            bb.Add(all, o);
        made = all;
    }
    stage("pieces");
    if (!BRepCheck_Analyzer(made).IsValid()) {   // OpenCascade's own repair once (a hole's wires turned the wrong way)
        ShapeFix_Shape repair(made);
        repair.SetPrecision(tol);
        repair.SetMaxTolerance(1e-4);
        repair.Perform();
        made = repair.Shape();
        stage("repair");
    }
    if (BRepCheck_Analyzer check(made); !check.IsValid()) {
        // What's wrong, and where: each face and edge the checker refuses, with its kind and its first problem.
        std::string what;
        int bad = 0;
        const auto look = [&](TopAbs_ShapeEnum type, const char *name) {
            int n = 0;
            for (TopExp_Explorer ex(made, type); ex.More(); ex.Next(), ++n) {
                const Handle(BRepCheck_Result) r = check.Result(ex.Current());
                if (r.IsNull())
                    continue;
                for (r->InitContextIterator(); r->MoreShapeInContext(); r->NextShapeInContext())
                    for (const BRepCheck_Status st : r->StatusOnShape())
                        if (st != BRepCheck_NoError && ++bad <= 6) {
                            std::ostringstream o;
                            BRepCheck::Print(st, o);
                            std::string t = o.str();
                            while (!t.empty() && (t.back() == '\n' || t.back() == ' '))
                                t.pop_back();
                            what += std::string(bad > 1 ? "; " : "") + name + " " + std::to_string(n) + ": " + t;
                        }
                for (const BRepCheck_Status st : r->Status())
                    if (st != BRepCheck_NoError && ++bad <= 6) {
                        std::ostringstream o;
                        BRepCheck::Print(st, o);
                        std::string t = o.str();
                        while (!t.empty() && (t.back() == '\n' || t.back() == ' '))
                            t.pop_back();
                        what += std::string(bad > 1 ? "; " : "") + name + " " + std::to_string(n) + ": " + t;
                    }
            }
        };
        look(TopAbs_EDGE, "edge");
        look(TopAbs_FACE, "face");
        look(TopAbs_SHELL, "shell");
        look(TopAbs_SOLID, "solid");
        return fail("the solid made doesn't check out (OpenCascade's checker, " + std::to_string(bad) + " problem(s): " + what + ")");
    }
    int faces = 0;
    for (TopExp_Explorer ex(made, TopAbs_FACE); ex.More(); ex.Next())
        ++faces;
    GProp_GProps props;
    BRepGProp::VolumeProperties(made, props);
    stage("volume");
    const double vol = props.Mass(), off = b.volume > 0 ? std::abs(vol - b.volume) / b.volume : 1;
    char line[240];
    std::snprintf(line, sizeof line, "body %zu: %zu piece(s), %d faces (%zu in Lite), %zu edges, volume %.9f mm3 (Lite %.9f, %.2e off), edges on their true surfaces within %.2e mm",
                  index + 1, outer.size(), faces, s.faces.size(), s.edges.size(), vol, b.volume, off, fitted);
    log += (log.empty() ? "" : "; ") + std::string(line) + " (ms: " + stages + ")";
    if (faces != int(s.faces.size()))
        return fail(std::string(line) + ": the face count changed");
    if (off > 1e-5)
        return fail(std::string(line) + ": the volume is more than 0.001 % off");
    out = made;
    return true;
}

} // namespace

bool writeExactStep(const std::vector<ExactStepBody> &bodies, const std::string &path, std::string &why, std::string &log) {
    if (bodies.empty()) {
        why = "no bodies";
        return false;
    }
    try {
        BRep_Builder builder;
        TopoDS_Compound all;
        builder.MakeCompound(all);
        for (std::size_t i = 0; i < bodies.size(); ++i) {
            TopoDS_Shape solid;
            if (!solidOf(bodies[i], i, solid, why, log))
                return false;
            builder.Add(all, solid);
        }
        const TopoDS_Shape shape = bodies.size() == 1 ? TopoDS_Shape(TopoDS_Iterator(all).Value()) : TopoDS_Shape(all);
        return heavy::writeStepShape(shape, path, why);
    } catch (const Standard_Failure &failure) {
        why = std::string("OpenCascade: ") + failure.GetMessageString();
        return false;
    }
}

// The body's solid from its exact shape as the Heavy engine saves a body (saveBody's bytes): Delete Edge in the Lite
// engine runs the Heavy engine's code on it (2026-12-11).
bool exactSolidBytes(const ExactStepBody &body, std::string &bytes, std::string &why, std::string &log) {
    try {
        TopoDS_Shape solid;
        if (!solidOf(body, 0, solid, why, log))
            return false;
        std::ostringstream out(std::ios::binary);
        BinTools::Write(solid, out, false, false, BinTools_FormatVersion_CURRENT);
        bytes = out.str();
        return true;
    } catch (const Standard_Failure &failure) {
        why = std::string("OpenCascade: ") + failure.GetMessageString();
        return false;
    }
}

} // namespace omamake
