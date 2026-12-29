// STEP from an exact shape (engine/exactstep.h) and the one STEP writer (stepwrite.h); 2026-12-10, parity item 4.

#include "engine/exactstep.h"
#include "engine/heavy/stepwrite.h"
#include "engine/splinepatch.h"
#include <Geom_BSplineSurface.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColStd_Array2OfReal.hxx>
#include <TColgp_Array2OfPnt.hxx>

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
#include <cstdlib>
#include <BRepTools.hxx>
#include <ElCLib.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_PointsToBSpline.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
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
#include <TopLoc_Location.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <TColStd_HArray1OfReal.hxx>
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

// A thread's flank as Lite keeps it (ExactSurface::Helical with e set): its point at turn q (right hand about d) and
// at s along its section line (0 at prof[0], 1 at prof[1]).
bool screwFrame(const ExactSurface &x, gp_Vec &d, gp_Vec &e, gp_Vec &f) {
    if (x.kind != ExactSurface::Helical || x.prof.size() != 2 || !(x.lead > 0))
        return false;
    d = gp_Vec(x.d[0], x.d[1], x.d[2]);
    e = gp_Vec(x.e[0], x.e[1], x.e[2]);
    if (d.Magnitude() < 1e-12 || e.Magnitude() < 1e-12)
        return false;
    d.Normalize();
    e = e - d * e.Dot(d);
    if (e.Magnitude() < 1e-12)
        return false;
    e.Normalize();
    f = d.Crossed(e);
    return true;
}
gp_Pnt screwPoint(const ExactSurface &x, double q, double s) {
    gp_Vec d, e, f;
    screwFrame(x, d, e, f);
    const double rho = x.prof[0][0] + s * (x.prof[1][0] - x.prof[0][0]);
    const double h = x.prof[0][1] + s * (x.prof[1][1] - x.prof[0][1]) + x.hand * x.lead * q / (2 * M_PI);
    return gp_Pnt(x.c[0], x.c[1], x.c[2]).Translated(d * h + (e * std::cos(q) + f * std::sin(q)) * rho);
}
// Where p is in that frame: its turn q (unwound by its height, so it runs on past one turn) and s.
bool screwAt(const ExactSurface &x, const gp_Pnt &p, double &q, double &s) {
    gp_Vec d, e, f;
    if (!screwFrame(x, d, e, f))
        return false;
    const gp_Vec v(gp_Pnt(x.c[0], x.c[1], x.c[2]), p);
    const double h = v.Dot(d);
    const gp_Vec w = v - d * h;
    const double rho = w.Magnitude(), dr = x.prof[1][0] - x.prof[0][0], dz = x.prof[1][1] - x.prof[0][1];
    if (std::abs(dr) < 1e-9) {
        // A section along the axis (a thread's crest or root strip, 2026-12-28): the turn that puts p's height
        // nearest the section's start, within half a lead; s along it.
        if (std::abs(dz) < 1e-12)
            return false;
        const double angle = std::atan2(w.Dot(f), w.Dot(e)), lead = x.hand * x.lead;
        const double z0 = h - lead * angle / (2 * M_PI), k = std::round((z0 - x.prof[0][1]) / lead);
        q = angle + 2 * M_PI * k;
        s = (z0 - lead * k - x.prof[0][1]) / dz;
        return true;
    }
    s = (rho - x.prof[0][0]) / dr;
    const double base = x.prof[0][1] + s * (x.prof[1][1] - x.prof[0][1]);
    // The turn that puts the section through p: its angle, and the whole turns its height says.
    const double angle = std::atan2(w.Dot(f), w.Dot(e));
    const double turns = (h - base) / (x.hand * x.lead) - angle / (2 * M_PI);
    q = angle + 2 * M_PI * std::round(turns);
    return true;
}

// How far `p` lies from the whole of surface `x` (mm); 0 for a kind with no formula here (such a face isn't written).
// A Spline's from its own NURBS surface (`patch`, read once per face).
double offSurface(const ExactSurface &x, const gp_Pnt &p, const spline::Patch *patch = nullptr) {
    if (x.kind == ExactSurface::Spline)
        return patch ? patch->off({p.X(), p.Y(), p.Z()}) : 0;
    if (x.kind == ExactSurface::Helical) {
        // In the plane through the axis and p, to the nearest copy of the section (the distance across the surface
        // is at most this: the flank leans by the thread's helix angle), as Lite measures it.
        gp_Vec d, e, f;
        if (!screwFrame(x, d, e, f))
            return 0;
        const gp_Vec v(gp_Pnt(x.c[0], x.c[1], x.c[2]), p);
        const double h = v.Dot(d);
        const gp_Vec w = v - d * h;
        const double rho = w.Magnitude(), turn = std::atan2(w.Dot(f), w.Dot(e));
        const double tx = x.prof[1][0] - x.prof[0][0], ty = x.prof[1][1] - x.prof[0][1], tl = std::hypot(tx, ty);
        if (!(tl > 0))
            return 0;
        const double nx = -ty / tl, ny = tx / tl;
        double gap = (rho - x.prof[0][0]) * nx + (h - x.hand * x.lead * turn / (2 * M_PI) - x.prof[0][1]) * ny;
        const double period = std::abs(x.lead * ny);
        if (period > 0)
            gap = std::remainder(gap, period);
        return std::abs(gap);
    }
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
double onSurfacesOf(const std::vector<ExactSurface> &faces, const std::vector<std::shared_ptr<spline::Patch>> &patches, const ExactCurve &e,
                    const Curve &c, double first, double last, int n) {
    double worst = 0;
    for (int k = 0; k <= n; ++k) {
        gp_Pnt q;
        c.D0(first + (last - first) * k / n, q);
        for (const int f : e.faces)
            if (f >= 0 && std::size_t(f) < faces.size())
                worst = std::max(worst, offSurface(faces[std::size_t(f)], q, patches[std::size_t(f)].get()));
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
    // Spline faces' own NURBS surfaces (2026-12-28), read once: what their edges are checked against and what the
    // face is made on. A Spline face without one isn't written (the Heavy engine makes the file).
    std::vector<std::shared_ptr<spline::Patch>> patches(s.faces.size());
    for (std::size_t f = 0; f < s.faces.size(); ++f)
        if (s.faces[f].kind == ExactSurface::Spline) {
            auto patch = std::make_shared<spline::Patch>();
            if (s.faces[f].nurbs.empty() || !spline::Patch::fromBytes(s.faces[f].nurbs, *patch) || !patch->valid())
                return fail("face " + std::to_string(f) + " is a spline surface whose own NURBS isn't known");
            patches[f] = std::move(patch);
        }
    // Corners.
    std::vector<TopoDS_Vertex> corner(s.corners.size());
    for (std::size_t i = 0; i < s.corners.size(); ++i)
        corner[i] = BRepBuilderAPI_MakeVertex(gp_Pnt(s.corners[i][0], s.corners[i][1], s.corners[i][2]));
    // How far past what it may an edge's curve lies off its faces: beside a NURBS face from a file, that file's own
    // gap between the face and its edges is allowed (spline::Patch::gap, as the Heavy engine writes such an edge
    // with that tolerance); 0 elsewhere.
    // An edge that ends at a corner of such a face too: that corner is only as exact as the file's gap there.
    std::vector<double> cornerGap(s.corners.size(), 0.0);
    for (const ExactCurve &e : s.edges)
        for (const int f : e.faces)
            if (f >= 0 && std::size_t(f) < patches.size() && patches[std::size_t(f)])
                for (const int c : e.corners)
                    if (c >= 0 && std::size_t(c) < cornerGap.size())
                        cornerGap[std::size_t(c)] = std::max(cornerGap[std::size_t(c)], patches[std::size_t(f)]->gap);
    const auto allowed = [&](const ExactCurve &e) {
        double a = 0;
        for (const int f : e.faces)
            if (f >= 0 && std::size_t(f) < patches.size() && patches[std::size_t(f)])
                a = std::max(a, 1.5 * patches[std::size_t(f)]->gap);
        for (const int c : e.corners)
            if (c >= 0 && std::size_t(c) < cornerGap.size())
                a = std::max(a, 1.5 * cornerGap[std::size_t(c)]);
        return a;
    };
    const auto onSurfaces = [&](const ExactCurve &e, const auto &curve, int n) -> double {
        double off;
        if constexpr (std::is_same_v<std::decay_t<decltype(curve)>, BRepAdaptor_Curve>)
            off = onSurfacesOf(s.faces, patches, e, curve, curve.FirstParameter(), curve.LastParameter(), n);
        else
            off = onSurfacesOf(s.faces, patches, e, *curve, curve->FirstParameter(), curve->LastParameter(), n);
        return std::max(0.0, off - allowed(e));
    };
    // Edges, each made once and shared by the two faces either side of it.
    std::vector<TopoDS_Edge> edge(s.edges.size());
    double fitted = 0;   // the farthest any edge's true points lie from the curve made through them
    std::size_t worst = 0;   // which edge that is
    const auto keep = [&](double off, std::size_t i) {
        if (off > fitted)
            fitted = off, worst = i;
    };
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
            // Through its two corners (2026-12-28: a corner where faces meet only to a file's gap lay 3e-6 mm off the
            // line through e.a, past OpenCascade's 1e-7, and the edge couldn't be made). The same line wherever the
            // corners agree with it; its faces' check below still holds it to them.
            const gp_Pnt c0 = BRep_Tool::Pnt(corner[std::size_t(e.corners[0])]), c1 = BRep_Tool::Pnt(corner[std::size_t(e.corners[1])]);
            const gp_Dir given(e.d[0], e.d[1], e.d[2]);
            if (c0.Distance(c1) > tol && std::abs(gp_Vec(c0, c1).Normalized().Dot(gp_Vec(given))) > 1 - 1e-6)
                made.Init(new Geom_Line(gp_Lin(c0, gp_Dir(gp_Vec(c0, c1)))), corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
            else
                made.Init(new Geom_Line(gp_Lin(pnt(e.a), given)), corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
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
            // Beside a file's NURBS face (a gap allowed) and still past it: its points scatter across the gap, so
            // a curve through them may wiggle (2026-12-28: the speaker, 0.0096 mm past). A curve smoothed through
            // all of them, to a third of the gap, kept instead when it lies nearer its faces.
            if (!closed && off > 0 && allowed(e) > 0 && p.size() >= 4) {
                TColgp_Array1OfPnt arr(1, int(p.size()));
                for (std::size_t k = 0; k < p.size(); ++k)
                    arr.SetValue(int(k) + 1, p[k]);
                try {
                    GeomAPI_PointsToBSpline smooth(arr, 3, 8, GeomAbs_C2, std::max(1e-5, allowed(e) / 3));
                    if (smooth.IsDone() && smooth.Curve()->StartPoint().Distance(p.front()) <= tol &&
                        smooth.Curve()->EndPoint().Distance(p.back()) <= tol) {
                        const double soft = onSurfaces(e, smooth.Curve(), int(p.size()) * 4);
                        if (soft < off)
                            curve = smooth.Curve(), off = soft;
                    }
                } catch (const Standard_Failure &) {
                }
            }
            if (closed)
                made.Init(curve);
            else
                made.Init(curve, corner[std::size_t(e.corners[0])], corner[std::size_t(e.corners[1])]);
            keep(off, i);
        }
        if (e.kind == ExactCurve::Line || e.kind == ExactCurve::Circle) {
            if (made.IsDone()) {
                BRepAdaptor_Curve on(made.Edge());
                keep(onSurfaces(e, on, 64), i);
            }
        }
        if (!made.IsDone()) {
            static const char *kinds[] = {"line", "circle", "other", "ellipse", "helix", "spline"};
            const auto gapOf = [&](const gp_Pnt &q) {   // how far a corner is off the curve's own line or circle
                const gp_Vec v(pnt(e.c), q), d(e.d[0], e.d[1], e.d[2]);
                const double h = v.Dot(d.Normalized());
                return e.kind == ExactCurve::Line ? (v - d.Normalized() * h).Magnitude() + 0 * h
                       : e.kind == ExactCurve::Circle ? std::hypot((v - d.Normalized() * h).Magnitude() - e.r, h) : -1.0;
            };
            std::string at;
            if (ends) {
                char b[160];
                std::snprintf(b, sizeof b, "; its corners %.2e and %.2e mm off its curve", gapOf(BRep_Tool::Pnt(corner[std::size_t(e.corners[0])])),
                              gapOf(BRep_Tool::Pnt(corner[std::size_t(e.corners[1])])));
                at = b;
            }
            return fail(what + " (a " + std::string(e.kind >= 0 && e.kind <= 5 ? kinds[e.kind] : "?") + ") couldn't be made (" +
                        std::to_string(int(made.Error())) + at + ")");
        }
        edge[i] = made.Edge();
    }
    if (fitted > 1e-4) {
        static const char *names[] = {"plane", "cylinder", "cone", "sphere", "torus", "other", "extrusion", "revolution", "helical", "spline"};
        const ExactCurve &e = s.edges[worst];
        const auto faceName = [&](int f) {
            return f >= 0 && std::size_t(f) < s.faces.size() && s.faces[std::size_t(f)].kind <= ExactSurface::Spline ? names[s.faces[std::size_t(f)].kind] : "?";
        };
        char at[200];
        std::snprintf(at, sizeof at, " (edge %zu, a %s, between a %s and a %s, from (%.3f %.3f %.3f))", worst,
                      e.kind == ExactCurve::Line ? "line" : e.kind == ExactCurve::Circle ? "circle" : "curve", faceName(e.faces[0]), faceName(e.faces[1]),
                      e.a[0], e.a[1], e.a[2]);
        return fail("an edge's curve is " + std::to_string(fitted) + " mm off its faces' true surfaces (over 0.0001 mm, or its file's own gap)" + at);
    }
    stage("edges");
    double screwFit = -1;   // the farthest any thread surface's fitted B-spline lies from the true one (-1: none)
    std::vector<std::array<double, 2>> screwSpan(s.faces.size());   // a thread face's s from edge to edge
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
        case ExactSurface::Helical: {
            // A thread's flank (2026-12-28): no closed form in STEP, so a B-spline surface through its exact points,
            // as the Heavy engine's own thread faces are, over as far round and out as the face's own points run
            // (a little past), 48 a turn; then measured against the true surface between them, within 0.00001 mm.
            double q0 = 1e300, q1 = -1e300, s0 = 1e300, s1 = -1e300;
            for (const auto &w : x.pts) {
                double q, sv;
                if (!screwAt(x, gp_Pnt(w[0], w[1], w[2]), q, sv))
                    return fail(what + ": a thread surface whose section runs straight out from its axis isn't written yet");
                q0 = std::min(q0, q), q1 = std::max(q1, q), s0 = std::min(s0, sv), s1 = std::max(s1, sv);
            }
            if (!(q1 > q0) || !(s1 > s0))
                return fail(what + ": a thread surface with too few points of its own");
            // Round the way a little past its ends; across, exactly from its one edge to its other (its root and
            // crest helices, each then a line of the surface's own: v = s0 or s1).
            const double dq = (q1 - q0) * 0.02 + 0.05;
            q0 -= dq, q1 += dq;
            screwSpan[f] = {s0, s1};
            // Ruled, as the shape is (its section a straight line) and as the Heavy engine's own thread faces are:
            // the true helix at each end of the section, each through the same turns (so the same knots), joined
            // straight across. Degree 1 across keeps it exact there and lets the STEP file's measures read it.
            const int nq = std::max(9, int(std::ceil((q1 - q0) / (2 * M_PI) * 96)) + 1), ns = 3;
            Handle(TColgp_HArray1OfPnt) lo = new TColgp_HArray1OfPnt(1, nq), hi = new TColgp_HArray1OfPnt(1, nq);
            Handle(TColStd_HArray1OfReal) at = new TColStd_HArray1OfReal(1, nq);
            for (int i = 0; i < nq; ++i) {
                const double q = q0 + (q1 - q0) * i / (nq - 1);
                lo->SetValue(i + 1, screwPoint(x, q, s0));
                hi->SetValue(i + 1, screwPoint(x, q, s1));
                at->SetValue(i + 1, q);
            }
            try {
                GeomAPI_Interpolate a(lo, at, Standard_False, 1e-9), b(hi, at, Standard_False, 1e-9);
                a.Perform();
                b.Perform();
                if (a.IsDone() && b.IsDone()) {
                    const Handle(Geom_BSplineCurve) ca = a.Curve(), cb = b.Curve();
                    if (ca->NbPoles() == cb->NbPoles() && ca->NbKnots() == cb->NbKnots()) {
                        TColgp_Array2OfPnt poles(1, ca->NbPoles(), 1, 2);
                        for (int i = 1; i <= ca->NbPoles(); ++i)
                            poles.SetValue(i, 1, ca->Pole(i)), poles.SetValue(i, 2, cb->Pole(i));
                        TColStd_Array1OfReal ku(1, ca->NbKnots()), kv(1, 2);
                        TColStd_Array1OfInteger mu(1, ca->NbKnots()), mv(1, 2);
                        ca->Knots(ku);
                        ca->Multiplicities(mu);
                        kv.SetValue(1, s0), kv.SetValue(2, s1), mv.SetValue(1, 2), mv.SetValue(2, 2);
                        surface = new Geom_BSplineSurface(poles, ku, kv, mu, mv, ca->Degree(), 1);
                    }
                }
            } catch (const Standard_Failure &) {
                surface.Nullify();
            }
            if (surface.IsNull())
                return fail(what + ": no B-spline surface could be fitted to its thread surface");
            // Between the grid's points: the fitted surface's point there, from the true surface.
            double worst = 0;
            double u0, u1, v0, v1;
            surface->Bounds(u0, u1, v0, v1);
            for (int i = 0; i < 2 * (nq - 1); ++i)
                for (int j = 0; j <= 2 * (ns - 1); ++j) {
                    const gp_Pnt on = surface->Value(u0 + (u1 - u0) * (i + 0.5) / (2 * (nq - 1)), v0 + (v1 - v0) * j / (2.0 * (ns - 1)));
                    worst = std::max(worst, offSurface(x, on));
                }
            if (worst > 1e-5)
                return fail(what + ": its fitted thread surface lies " + std::to_string(worst) + " mm off the true one (over 0.00001 mm)");
            screwFit = std::max(screwFit, worst);
            break;
        }
        case ExactSurface::Spline: {
            // Its own NURBS surface as it is: the same degrees, knots, poles and weights.
            const spline::Patch &q = *patches[f];
            const auto group = [](const std::vector<double> &all, TColStd_Array1OfReal *&knots, TColStd_Array1OfInteger *&mults) {
                std::vector<double> k;
                std::vector<int> m;
                for (const double v : all) {
                    if (!k.empty() && std::abs(v - k.back()) <= 1e-12 * std::max(1.0, std::abs(v)))
                        ++m.back();
                    else
                        k.push_back(v), m.push_back(1);
                }
                knots = new TColStd_Array1OfReal(1, int(k.size()));
                mults = new TColStd_Array1OfInteger(1, int(m.size()));
                for (std::size_t i = 0; i < k.size(); ++i)
                    knots->SetValue(int(i) + 1, k[i]), mults->SetValue(int(i) + 1, m[i]);
            };
            TColStd_Array1OfReal *ku = nullptr, *kv = nullptr;
            TColStd_Array1OfInteger *mu = nullptr, *mv = nullptr;
            group(q.knotsU, ku, mu);
            group(q.knotsV, kv, mv);
            TColgp_Array2OfPnt poles(1, q.nU, 1, q.nV);
            TColStd_Array2OfReal weights(1, q.nU, 1, q.nV);
            for (int i = 0; i < q.nU; ++i)
                for (int j = 0; j < q.nV; ++j) {
                    const auto &w = q.poles[std::size_t(i * q.nV + j)];
                    poles.SetValue(i + 1, j + 1, gp_Pnt(w[0], w[1], w[2]));
                    weights.SetValue(i + 1, j + 1, w[3]);
                }
            try {
                surface = new Geom_BSplineSurface(poles, weights, *ku, *kv, *mu, *mv, q.degU, q.degV);
            } catch (const Standard_Failure &) {
                surface.Nullify();
            }
            delete ku;
            delete kv;
            delete mu;
            delete mv;
            if (surface.IsNull())
                return fail(what + ": its NURBS surface couldn't be made from its poles and knots");
            break;
        }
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
        // A thread face's edges on it (2026-12-28): their own (turn, s), which is where they are on the surface made
        // above (u the turn, v = s), instead of OpenCascade projecting them (6000-pole curves for a 16-turn M8, its
        // measures then taking minutes). A root or crest edge lies at one s: exactly its edge's.
        if (x.kind == ExactSurface::Helical) {
            BRep_Builder bb;
            const double s0 = screwSpan[f][0], s1 = screwSpan[f][1], near = 1e-7 * std::max(1.0, std::abs(s1 - s0));
            for (int i = 1; i <= mine->Length(); ++i) {
                const TopoDS_Edge &ed = TopoDS::Edge(mine->Value(i));
                double a, b;
                const Handle(Geom_Curve) c3 = BRep_Tool::Curve(ed, a, b);
                if (c3.IsNull())
                    continue;
                double qa, sa, qb, sb;
                if (!screwAt(x, c3->Value(a), qa, sa) || !screwAt(x, c3->Value(b), qb, sb))
                    continue;
                const int n = std::max(8, int(std::ceil(std::abs(qb - qa) / (2 * M_PI) * 32)) + 1);
                Handle(TColgp_HArray1OfPnt2d) uv = new TColgp_HArray1OfPnt2d(1, n);
                Handle(TColStd_HArray1OfReal) ts = new TColStd_HArray1OfReal(1, n);
                bool ok = true, atS0 = true, atS1 = true;
                for (int k = 0; k < n && ok; ++k) {
                    const double tk = a + (b - a) * k / (n - 1);
                    double q, sv;
                    ok = screwAt(x, c3->Value(tk), q, sv);
                    atS0 = atS0 && std::abs(sv - s0) <= near, atS1 = atS1 && std::abs(sv - s1) <= near;
                    uv->SetValue(k + 1, gp_Pnt2d(q, sv));
                    ts->SetValue(k + 1, tk);
                }
                if (!ok)
                    continue;
                if (atS0 || atS1)
                    for (int k = 1; k <= n; ++k)
                        uv->ChangeValue(k).SetY(atS0 ? s0 : s1);
                try {
                    Geom2dAPI_Interpolate through(uv, ts, Standard_False, 1e-12);
                    through.Perform();
                    if (through.IsDone())
                        bb.UpdateEdge(ed, through.Curve(), surface, TopLoc_Location(), BRep_Tool::Tolerance(ed));
                } catch (const Standard_Failure &) {
                }
            }
        }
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
            fix.SetMaxTolerance(std::max(1e-4, patches[f] ? 1.5 * patches[f]->gap : 0.0));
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
    double vol = props.Mass(), off = b.volume > 0 ? std::abs(vol - b.volume) / b.volume : 1;
    if (off > 1e-5) {
        // Measured again to 1e-7 before it counts (2026-12-28): the quick measure's fixed points per face misread a
        // B-spline face winding round many times (an M8 thread's 16 turns: 798.15 mm3 for 797.954; to 1e-7, 797.95391).
        GProp_GProps fine;
        BRepGProp::VolumeProperties(made, fine, 1e-7);
        vol = fine.Mass();
        off = b.volume > 0 ? std::abs(vol - b.volume) / b.volume : 1;
    }
    stage("volume");
    char line[240];
    std::snprintf(line, sizeof line, "body %zu: %zu piece(s), %d faces (%zu in Lite), %zu edges, volume %.9f mm3 (Lite %.9f, %.2e off), edges on their true surfaces within %.2e mm",
                  index + 1, outer.size(), faces, s.faces.size(), s.edges.size(), vol, b.volume, off, fitted);
    log += (log.empty() ? "" : "; ") + std::string(line) + (screwFit >= 0 ? ", thread surfaces fitted within " + std::to_string(screwFit) + " mm" : std::string()) +
           " (ms: " + stages + ")";
    // Tests (2026-12-28): OMAMAKE_DEBUG_EXACTSTEP_DUMP=<folder> keeps each solid made, as body<n>.brep, to look at one
    // refused below.
    if (const char *dump = std::getenv("OMAMAKE_DEBUG_EXACTSTEP_DUMP"); dump && *dump)
        BRepTools::Write(made, (std::string(dump) + "/body" + std::to_string(index + 1) + ".brep").c_str());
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
