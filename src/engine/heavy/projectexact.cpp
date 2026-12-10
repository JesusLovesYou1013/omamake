#include "engine/heavy/projectexact.h"
#include "engine/exactflat.h"

#include "document/projection.h"

#include <BRepAdaptor_Curve.hxx>
#include <TopLoc_Location.hxx>
#include <GeomAdaptor_Surface.hxx>
#include <ElSLib.hxx>
#include <GeomAPI_IntCS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <IMeshTools_Parameters.hxx>
#include <BRepTools.hxx>
#include <OSD_Parallel.hxx>
#include <unordered_map>
#include <Bnd_Box2d.hxx>
#include <BndLib_Add2dCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2dAdaptor_Curve.hxx>
#include <TColStd_ListOfInteger.hxx>
#include <Bnd_HArray1OfBox.hxx>
#include <Bnd_BoundSortBox.hxx>
#include <BndLib_Add3dCurve.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <Geom2dAPI_InterCurveCurve.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <GeomAPI.hxx>
#include <IntRes2d_IntersectionSegment.hxx>
#include <ElCLib.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomProjLib.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_Circle.hxx>
#include <math_Gauss.hxx>
#include <math_Matrix.hxx>
#include <math_Vector.hxx>
#include <Geom_Ellipse.hxx>
#include <Geom_Line.hxx>
#include <Geom_Plane.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <GeomAdaptor_Curve.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <Message_Report.hxx>
#include <TopoDS_AlertWithShape.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <ShapeAnalysis_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Elips.hxx>
#include <gp_Lin.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <sstream>
#include <memory>
#include <set>

namespace projectexact {

using omamake::FlatPiece;
using omamake::Point2;

namespace {

constexpr double kSame = 1e-9;         // two flat points closer than this (mm) are one
constexpr double kOutlineReach = 1e-4; // a curved face's outline end is joined to an edge this close (mm)
constexpr double kExactJoin = 1e-6;    // outline pieces whose ends are this close (mm) meet exactly
// How far to either side of a piece (mm) to see whether the model is there: past OpenCascade's own
// face classifier, which answers "on the boundary" up to about 1e-5 mm either side of a spline edge
// whatever the edge's tolerance; still under the 0.00001 inch (0.000254 mm) asked for.
constexpr double kSideStep = 1e-4;
constexpr double kCrumb = 1e-6;     // a piece shorter than this (mm) is no piece: a hundredth of the accuracy asked for

// The nearest point of each of many curves to a point, quickly (2026-12-07: projecting a threaded spool screw spent most
// of its 17 s here). A thread's edge laid flat is one long wave of a spline, its box the whole thread's: every point
// looked at every one of them, and found its foot on the whole of it. So each curve goes in stretches (a long spline's
// every 16 knot spans, as the crossings below), each with its own box; a point looks only at the stretches whose box,
// grown by how near it asks, holds it, and finds its foot on just those. The same nearest point as the whole curve's:
// it lies inside a stretch or at a stretch's end, and both are looked at.
class NearestOnCurves {
public:
    struct Foot {
        double t = 0, d = std::numeric_limits<double>::max();
        gp_Pnt at;
    };
    // A located 3D curve from f to l; its number is its order of adding.
    void add(const Handle(Geom_Curve) &c, double f, double l) {
        const std::size_t n = m_curves.size();
        m_curves.push_back({c, f, l, {}});
        if (c.IsNull() || !(l > f))
            return;
        Handle(Geom_Curve) basis = c;
        while (const Handle(Geom_TrimmedCurve) tc = Handle(Geom_TrimmedCurve)::DownCast(basis))
            basis = tc->BasisCurve();
        std::vector<double> at{f};
        if (const Handle(Geom_BSplineCurve) b = Handle(Geom_BSplineCurve)::DownCast(basis); !b.IsNull() && b->NbKnots() > 32)
            for (int k = 1; k <= b->NbKnots(); k += 16)
                if (b->Knot(k) > at.back() && b->Knot(k) < l)
                    at.push_back(b->Knot(k));
        at.push_back(l);
        for (std::size_t k = 0; k + 1 < at.size(); ++k) {
            Stretch st{n, at[k], at[k + 1], {}};
            BndLib_Add3dCurve::Add(GeomAdaptor_Curve(c, st.t0, st.t1), 0.0, st.box);
            m_curves[n].stretches.push_back(m_stretches.size());
            m_stretches.push_back(st);
        }
    }
    // Ready to ask, for points within `grow` of a curve at most. The stretches' boxes, grown by that, go in a grid
    // across the sketch plane (x, y): about one cell a stretch. Not OpenCascade's Bnd_BoundSortBox: it missed a point
    // plainly inside a flat box (2026-12-08: a circle's box, z 0, the only box; the point 3.7e-8 mm off the circle).
    void ready(double grow) {
        m_grow = grow;
        m_cells.clear();
        m_big.clear();
        if (m_stretches.empty())
            return;
        Bnd_Box all;
        for (Stretch &st : m_stretches) {
            st.grown = st.box;
            st.grown.Enlarge(grow);
            all.Add(st.grown);
        }
        double z0, z1;
        all.Get(m_x0, m_y0, z0, m_x1, m_y1, z1);
        m_n = std::clamp(int(std::sqrt(double(m_stretches.size()))), 1, 1024);
        m_cells.assign(std::size_t(m_n) * std::size_t(m_n), {});
        for (std::size_t k = 0; k < m_stretches.size(); ++k) {
            double x0, y0, x1, y1;
            m_stretches[k].grown.Get(x0, y0, z0, x1, y1, z1);
            const int i0 = cellOf(x0, m_x0, m_x1), i1 = cellOf(x1, m_x0, m_x1), j0 = cellOf(y0, m_y0, m_y1), j1 = cellOf(y1, m_y0, m_y1);
            if ((i1 - i0 + 1) * (j1 - j0 + 1) > 64) {   // a stretch across much of the model: looked at always
                m_big.push_back(k);
                continue;
            }
            for (int i = i0; i <= i1; ++i)
                for (int j = j0; j <= j1; ++j)
                    m_cells[std::size_t(i) * std::size_t(m_n) + std::size_t(j)].push_back(k);
        }
    }
    // Every curve whose stretches come within `grow` of p, its nearest point to p: fn(curve, foot). In curve order.
    // ends: a curve's own two ends count as nearest points too; without, only feet found on it (as
    // GeomAPI_ProjectPointOnCurve on the whole curve: an end touching another edge isn't lying on it).
    template <class Fn> void near(const gp_Pnt &p, bool ends, Fn fn) const {
        if (m_stretches.empty() || p.X() < m_x0 || p.X() > m_x1 || p.Y() < m_y0 || p.Y() > m_y1)
            return;
        std::map<std::size_t, Foot> best;
        const auto look = [&](std::size_t k) {
            const Stretch &st = m_stretches[k];
            if (!st.grown.IsOut(p))
                footOn(st, p, best[st.curve], ends);
        };
        for (const std::size_t k : m_cells[std::size_t(cellOf(p.X(), m_x0, m_x1)) * std::size_t(m_n) + std::size_t(cellOf(p.Y(), m_y0, m_y1))])
            look(k);
        for (const std::size_t k : m_big)
            look(k);
        for (const auto &[curve, foot] : best)
            fn(curve, foot);
    }
    // One curve's nearest point to p, looking only at its stretches within `reach` of p (none: d stays at max).
    Foot nearestOn(std::size_t curve, const gp_Pnt &p, double reach, bool ends) const {
        Foot best;
        for (const std::size_t k : m_curves[curve].stretches) {
            Bnd_Box b = m_stretches[k].box;
            b.Enlarge(reach);
            if (!b.IsOut(p))
                footOn(m_stretches[k], p, best, ends);
        }
        return best;
    }

private:
    struct Stretch {
        std::size_t curve = 0;
        double t0 = 0, t1 = 0;
        Bnd_Box box, grown;
    };
    struct Curve {
        Handle(Geom_Curve) c;
        double f = 0, l = 0;
        std::vector<std::size_t> stretches;
    };
    void footOn(const Stretch &st, const gp_Pnt &p, Foot &best, bool ends) const {
        const Curve &c = m_curves[st.curve];
        const auto consider = [&](double t, const gp_Pnt &q) {
            const double d = q.Distance(p);
            if (d < best.d)
                best = {t, d, q};
        };
        GeomAPI_ProjectPointOnCurve on(p, c.c, st.t0, st.t1);
        for (int n = 1; n <= on.NbPoints(); ++n)
            consider(on.Parameter(n), on.Point(n));
        // Where two stretches meet is inside the curve, and its nearest point can be there.
        if (ends || st.t0 > c.f)
            consider(st.t0, c.c->Value(st.t0));
        if (ends || st.t1 < c.l)
            consider(st.t1, c.c->Value(st.t1));
    }
    std::vector<Curve> m_curves;
    std::vector<Stretch> m_stretches;
    int cellOf(double v, double lo, double hi) const {
        return hi > lo ? std::clamp(int((v - lo) / (hi - lo) * m_n), 0, m_n - 1) : 0;
    }
    double m_grow = 0;
    double m_x0 = 0, m_y0 = 0, m_x1 = 0, m_y1 = 0;
    int m_n = 1;
    std::vector<std::vector<std::size_t>> m_cells;   // by x cell, then y cell
    std::vector<std::size_t> m_big;
};

// OMAMAKE_PROJECT_TIMES set: each step's time on stderr (probes).
void stage(const char *what) {
    static auto last = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    if (getenv("OMAMAKE_PROJECT_TIMES"))
        fprintf(stderr, "project: %-28s %.3f s\n", what, std::chrono::duration<double>(now - last).count());
    last = now;
}

// The plane's own frame: a point's x and y there are its (u, v) on the sketch, z its height off it.
gp_Trsf toPlane(const omamake::Placement &plane) {
    const gp_Dir x(plane.x[0], plane.x[1], plane.x[2]), y(plane.y[0], plane.y[1], plane.y[2]);
    gp_Trsf t;
    t.SetTransformation(gp_Ax3(gp_Pnt(plane.origin[0], plane.origin[1], plane.origin[2]), x.Crossed(y), x));
    return t;
}
TopoDS_Shape onPlane(const TopoDS_Shape &shape, const gp_Trsf &t) {
    return BRepBuilderAPI_Transform(shape, t, false).Shape();
}
gp_Pnt down(const gp_Pnt &p) { return gp_Pnt(p.X(), p.Y(), 0); }
Point2 two(const gp_Pnt &p) { return {p.X(), p.Y()}; }
double apart(const Point2 &a, const Point2 &b) { return std::hypot(a.x - b.x, a.y - b.y); }

// An edge's curve laid flat (z = 0 in the plane's frame), over the edge's own parameters.
struct Laid {
    enum Kind { Gone, Point, Segment, Curve } kind = Gone;
    gp_Pnt p, q;                    // Point: p. Segment: from p to q (seen edge on: its farthest points).
    Handle(Geom_Curve) curve;       // Curve: flat, same parameters as the edge
    double first = 0, last = 0;
    bool wraps = false;             // Curve: a whole circle standing for an edge that goes round it (onOneCircle):
                                    // its end is somewhere on the circle, not at the circle's end
    bool exact = false;             // Curve: the edge's own circle, facing the sheet
    Handle(Geom_Curve) fitted;      // Curve found on a circle by onOneCircle: the edge's curve (fittedF to fittedL), so
    double fittedF = 0, fittedL = 0; //   shareCircles can try it on another circle
};

// Whether the curve c from f to l, laid flat, runs along one circle to kProjectFit, going round one way only; if so,
// that circle (in the sheet, starting at the curve's start, turning its way) and the stretch of it covered: 0 to the
// angle gone round, or 0 to 2 pi (wraps) when it goes all the way round. Fitted by least squares (Kasa) over samples
// close enough that no step turns half way round, worked out from the first sample (far from the origin the squares
// would lose the digits otherwise).
bool onOneCircle(const Handle(Geom_Curve) &c, double f, double l, Handle(Geom_Circle) &round, double &first, double &last, bool &wraps) {
    int n = 1024;
    if (const Handle(Geom_BSplineCurve) b = Handle(Geom_BSplineCurve)::DownCast(c); !b.IsNull())
        n = std::clamp(32 * b->NbKnots(), 1024, 65536);
    const gp_Pnt o = down(c->Value(f));
    const auto at = [&](int i) { const gp_Pnt p = down(c->Value(f + (l - f) * i / n)); return std::pair{p.X() - o.X(), p.Y() - o.Y()}; };
    // A circle through a few samples first: most curves fail here, before the long look.
    const auto fits = [&](int step, double &cx, double &cy, double &r) {
        double sxx = 0, sxy = 0, syy = 0, sx = 0, sy = 0, s1 = 0, sxz = 0, syz = 0, sz = 0;
        for (int i = 0; i <= n; i += step) {
            const auto [x, y] = at(i);
            const double z = x * x + y * y;
            sxx += x * x; sxy += x * y; syy += y * y; sx += x; sy += y; s1 += 1; sxz += x * z; syz += y * z; sz += z;
        }
        // x^2 + y^2 + D x + E y + F = 0, least squares: the normal equations, by Cramer's rule.
        const math_Matrix m = [&] { math_Matrix a(1, 3, 1, 3); a(1, 1) = sxx; a(1, 2) = sxy; a(1, 3) = sx; a(2, 1) = sxy; a(2, 2) = syy; a(2, 3) = sy;
                                    a(3, 1) = sx; a(3, 2) = sy; a(3, 3) = s1; return a; }();
        math_Vector rhs(1, 3);
        rhs(1) = -sxz; rhs(2) = -syz; rhs(3) = -sz;
        math_Gauss solve(m);
        if (!solve.IsDone())
            return false;
        math_Vector d(1, 3);
        solve.Solve(rhs, d);
        cx = -d(1) / 2; cy = -d(2) / 2;
        const double rr = cx * cx + cy * cy - d(3);
        if (!(rr > 0))
            return false;
        r = std::sqrt(rr);
        for (int i = 0; i <= n; i += step) {
            const auto [x, y] = at(i);
            if (std::abs(std::hypot(x - cx, y - cy) - r) > omamake::kProjectFit)
                return false;
        }
        return r > 100 * omamake::kProjectFit;
    };
    double cx = 0, cy = 0, r = 0;
    if (!fits(n / 16, cx, cy, r) || !fits(1, cx, cy, r))
        return false;
    // Round one way only, never back: then the angle gone round tells the stretch covered.
    double turned = 0, prev = 0, sense = 0;
    for (int i = 0; i <= n; ++i) {
        const auto [x, y] = at(i);
        const double a = std::atan2(y - cy, x - cx);
        if (i > 0) {
            double d = a - prev;
            while (d > M_PI) d -= 2 * M_PI;
            while (d <= -M_PI) d += 2 * M_PI;
            if (std::abs(d) > M_PI / 2)
                return false;               // samples too far apart to tell
            if (std::abs(d) > 1e-12) {
                if (sense == 0)
                    sense = d > 0 ? 1 : -1;
                else if (d * sense < 0)
                    return false;           // turns back
            }
            turned += d;
        }
        prev = a;
    }
    if (sense == 0)
        return false;
    const auto [sx0, sy0] = at(0);
    const gp_Ax2 axes(gp_Pnt(o.X() + cx, o.Y() + cy, 0), gp_Dir(0, 0, sense), gp_Dir(sx0 - cx, sy0 - cy, 0));
    round = new Geom_Circle(axes, r);
    first = 0;
    wraps = std::abs(turned) >= 2 * M_PI - omamake::kProjectFit / r;
    last = wraps ? 2 * M_PI : std::abs(turned);
    return true;
}

// The farthest a flat curve reaches each way along `way`, worked out on the curve itself.
void extremes(const Handle(Geom_Curve) &c, double f, double l, const gp_Dir &way, gp_Pnt &low, gp_Pnt &high) {
    const auto along = [&](double t) { return gp_Vec(down(c->Value(t)).XYZ()).Dot(gp_Vec(way)); };
    const auto refine = [&](double t, double sign) {
        double step = (l - f) / 512;
        for (int i = 0; i < 200 && step > (l - f) * 1e-15; ++i) {
            const double here = sign * along(t);
            if (t + step <= l && sign * along(t + step) > here) t += step;
            else if (t - step >= f && sign * along(t - step) > here) t -= step;
            else step /= 2;
        }
        return t;
    };
    double tl = f, th = f;
    for (int i = 0; i <= 512; ++i) {
        const double t = f + (l - f) * i / 512;
        if (along(t) < along(tl)) tl = t;
        if (along(t) > along(th)) th = t;
    }
    low = down(c->Value(refine(tl, -1)));
    high = down(c->Value(refine(th, 1)));
}

Laid lay(const TopoDS_Edge &edge) {
    Laid out;
    if (BRep_Tool::Degenerated(edge))
        return out;
    double f = 0, l = 0;
    const Handle(Geom_Curve) c3 = BRep_Tool::Curve(edge, f, l);
    if (c3.IsNull())
        return out;
    const BRepAdaptor_Curve a(edge);
    out.first = f;
    out.last = l;
    if (a.GetType() == GeomAbs_Line) {
        out.p = down(a.Value(f));
        out.q = down(a.Value(l));
        out.kind = out.p.Distance(out.q) < omamake::kProjectFit ? Laid::Point : Laid::Segment;
        return out;
    }
    // A circle facing the sheet is drawn as its circle when its tilt shows less than the accuracy
    // every projected curve is drawn to: r (1 - |cos tilt|) is how far its true shadow is off round.
    if (a.GetType() == GeomAbs_Circle && a.Circle().Radius() * (1 - std::abs(a.Circle().Axis().Direction().Z())) <= omamake::kProjectFit) {
        const gp_Circ k = a.Circle();
        gp_Ax2 axes(down(k.Location()), gp_Dir(0, 0, k.Axis().Direction().Z() > 0 ? 1 : -1), gp_Dir(k.XAxis().Direction().X(), k.XAxis().Direction().Y(), 0));
        out.curve = new Geom_Circle(axes, k.Radius());
        out.kind = Laid::Curve;
        out.exact = true;
        return out;
    }
    Handle(Geom_Curve) flat;
    try {
        flat = GeomProjLib::ProjectOnPlane(new Geom_TrimmedCurve(c3, f, l), new Geom_Plane(gp::XOY()), gp::DZ(), true);
    } catch (const Standard_Failure &) {
    }
    // Seen edge on, or end on: no flat curve, or one with no width. Its farthest points then. End on and edge
    // on are judged to the accuracy every projected curve is drawn to (kProjectFit), not exactly: an edge a
    // hair off square to the sketch (a circle's axis 1e-6 mm off, laid flat 0.000003 mm wide) is that point
    // or line, not a stub or a spline it can't be drawn as.
    gp_Pnt lo = down(c3->Value(f)), hi = lo;
    for (int i = 1; i <= 64; ++i) {
        const gp_Pnt p = down(c3->Value(f + (l - f) * i / 64));
        if (p.Distance(lo) > hi.Distance(lo)) hi = p;
    }
    gp_Pnt far = hi;
    for (int i = 0; i <= 64; ++i) {
        const gp_Pnt p = down(c3->Value(f + (l - f) * i / 64));
        if (p.Distance(hi) > far.Distance(hi)) far = p;
    }
    if (far.Distance(hi) < omamake::kProjectFit) {
        out.p = hi;
        out.kind = Laid::Point;
        return out;
    }
    const gp_Lin across(far, gp_Dir(gp_Vec(far, hi)));
    bool straight = true;
    for (int i = 0; i <= 256 && straight; ++i)
        straight = across.Distance(down(c3->Value(f + (l - f) * i / 256))) < omamake::kProjectFit;
    if (straight || flat.IsNull()) {
        if (!straight)
            return out;     // can't be laid flat: left out
        extremes(c3, f, l, across.Direction(), out.p, out.q);
        out.kind = Laid::Segment;
        return out;
    }
    // A curve whose shadow runs along one circle (a thread's helix seen along its axis: 2026-11-28, Project of a
    // threaded shaft from its end never finished, stable OmaMake too) is laid as that circle: the whole circle once
    // when it goes all the way round, else the arc it covers. Laid as the projected spline, a 13-turn helix went
    // round over itself 13 times, and every pair of such edges then overlapped along its whole length, which the
    // crossings step (Geom2dAPI_InterCurveCurve) didn't finish. Judged to kProjectFit, as the circles and lines above.
    if (Handle(Geom_Circle) round; onOneCircle(c3, f, l, round, out.first, out.last, out.wraps)) {
        out.curve = round;
        out.kind = Laid::Curve;
        out.fitted = c3;
        out.fittedF = f;
        out.fittedL = l;
        return out;
    }
    out.curve = flat;
    out.first = flat->FirstParameter();
    out.last = flat->LastParameter();
    out.kind = Laid::Curve;
    return out;
}

// Arcs found by onOneCircle that lie on one circle drawn as that one circle (2026-12-01, the owner's extrude of a
// projected thread's end failed): a short arc's own fit can lean to another circle just as close to its few degrees
// (1 mm of a thread's root circle r 10.7217 came out r 10.7198, its centre 0.0019 mm off). The two then met almost
// tangent, and the extrude put their corner 0.002 mm off one of them: "BRep_API: command not done". So each fitted
// arc is tried, longest first, on the circles already settled (an edge's own circle before any fitted one, then the
// longest): when its curve runs along one of those to kProjectFit, the same test that found its own circle, it takes
// that circle's centre and radius exactly. The sketch's circles (`known`) are settled before any.
void shareCircles(std::vector<Laid> &laid, const std::vector<omamake::FlatCurve> &known) {
    std::vector<std::size_t> order;
    for (std::size_t i = 0; i < laid.size(); ++i)
        if (laid[i].kind == Laid::Curve && (laid[i].exact || !laid[i].fitted.IsNull()) && !Handle(Geom_Circle)::DownCast(laid[i].curve).IsNull())
            order.push_back(i);
    const auto span = [&](std::size_t i) { return Handle(Geom_Circle)::DownCast(laid[i].curve)->Radius() * (laid[i].last - laid[i].first); };
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
        return laid[a].exact != laid[b].exact ? laid[a].exact : span(a) > span(b);
    });
    // the sketch's own circles first (an earlier Project's, or drawn): faces projected one after another share them
    std::vector<gp_Circ> settled;
    for (const omamake::FlatCurve &k : known)
        if (k.round && k.r > 0)
            settled.push_back(gp_Circ(gp_Ax2(gp_Pnt(k.c.x, k.c.y, 0), gp::DZ()), k.r));
    for (std::size_t i : order) {
        Laid &l = laid[i];
        const gp_Circ own = Handle(Geom_Circle)::DownCast(l.curve)->Circ();
        if (l.exact) {
            settled.push_back(own);
            continue;
        }
        const auto along = [&](const gp_Circ &k, int n) {
            for (int s = 0; s <= n; ++s) {
                const gp_Pnt p = down(l.fitted->Value(l.fittedF + (l.fittedL - l.fittedF) * s / n));
                if (std::abs(p.Distance(k.Location()) - k.Radius()) > omamake::kProjectFit)
                    return false;
            }
            return true;
        };
        const gp_Circ *home = nullptr;
        for (const gp_Circ &k : settled)
            if (along(k, 8) && along(k, 1024)) {
                home = &k;
                break;
            }
        if (!home) {
            settled.push_back(own);
            continue;
        }
        // Its circle: the settled one's centre and radius, turning its own way, starting where it starts.
        const gp_Pnt c = home->Location(), start = down(l.fitted->Value(l.fittedF)), end = down(l.fitted->Value(l.fittedL));
        const gp_Dir up = own.Axis().Direction();
        const gp_Vec from(c, start), to(c, end);
        if (from.Magnitude() < omamake::kProjectFit)
            continue;
        const gp_Ax2 axes(c, up, gp_Dir(from));
        if (!l.wraps) {
            double turned = gp_Vec(axes.XDirection()).AngleWithRef(to, gp_Vec(up));
            if (turned < 0)
                turned += 2 * M_PI;
            // the stretch nearest what its own circle covered (an end near the start: none, or all the way round)
            while (turned - l.last > M_PI)
                turned -= 2 * M_PI;
            while (l.last - turned > M_PI)
                turned += 2 * M_PI;
            if (!(turned > 0))
                continue;
            l.last = turned;
        }
        l.first = 0;
        l.curve = new Geom_Circle(axes, home->Radius());
    }
}

// A clamped cubic B-spline on uniform knots over [0, 1] (the sketch's Control Point Spline) through
// `start` and `end`, within omamake::kProjectFit of the curve c from t0 to t1 (either way round).
// Least squares with more poles until it is close enough.
bool fit(const Handle(Geom_Curve) &c, double t0, double t1, const Point2 &startAt, const Point2 &endAt, std::vector<Point2> &poles,
         double &missed) {
    // Worked out from the curve's own start: far from the model's origin (a part placed 25 m out) the
    // least squares would otherwise lose the last digits it needs to the size of the coordinates.
    const Point2 origin = startAt, start{0, 0}, end{endAt.x - startAt.x, endAt.y - startAt.y};
    missed = 0;
    // Arc length decides where along the spline each point of the curve goes, from a table fine enough
    // (steps of 0.01 mm at most) that reading between its entries slides no point along the curve by
    // anything near kProjectFit: the spline is held to the curve point for point, in order, so it can
    // never cut across a bend.
    //
    // The table's steps are laid out stretch by stretch, a stretch running between the curve's own
    // breaks in smoothness (a spline's knots where it is less than C2): a spline whose speed jumps a
    // hundredfold at a knot (a tiny first span holding 0.004 mm of the curve) would otherwise have that
    // whole span inside one step, and reading between the step's ends would put points in the wrong place.
    const double lo = std::min(t0, t1), hi = std::max(t0, t1);
    std::vector<double> breaks{lo};
    {
        GeomAdaptor_Curve along(c, lo, hi);
        const int nb = along.NbIntervals(GeomAbs_C2);
        if (nb > 1) {
            TColStd_Array1OfReal at(1, nb + 1);
            along.Intervals(at, GeomAbs_C2);
            for (int i = 2; i <= nb; ++i)
                if (at(i) > breaks.back() && at(i) < hi) breaks.push_back(at(i));
        }
        breaks.push_back(hi);
    }
    if (t0 > t1) std::reverse(breaks.begin(), breaks.end());
    std::vector<double> rough(breaks.size() - 1, 0);
    double roughAll = 0;
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        gp_Pnt last = c->Value(breaks[k]);
        for (int i = 1; i <= 64; ++i) {
            const gp_Pnt p = c->Value(breaks[k] + (breaks[k + 1] - breaks[k]) * i / 64);
            rough[k] += p.Distance(last);
            last = p;
        }
        roughAll += rough[k];
    }
    // At least 256 entries: a short piece needs no more to keep each step within 0.01 mm.
    const int kTable = std::clamp(int(std::ceil(roughAll / 0.01)), 256, 1 << 20);
    std::vector<double> ts{t0};
    for (std::size_t k = 0; k + 1 < breaks.size(); ++k) {
        const int steps = std::max(16, int(std::ceil(kTable * (roughAll > 0 ? rough[k] / roughAll : 1.0))));
        for (int i = 1; i <= steps; ++i)
            ts.push_back(i == steps ? breaks[k + 1] : breaks[k] + (breaks[k + 1] - breaks[k]) * i / steps);
    }
    const std::size_t kLast = ts.size() - 1;
    std::vector<double> len(ts.size(), 0);
    gp_Pnt was = c->Value(ts[0]);           // each point worked out once, not twice
    for (std::size_t i = 1; i <= kLast; ++i) {
        const gp_Pnt p = c->Value(ts[i]);
        len[i] = len[i - 1] + was.Distance(p);
        was = p;
    }
    if (len.back() < kSame) {
        missed = -1;            // no curve left at all: the caller draws a straight line between the ends
        return false;
    }
    // A model whose faces meet loosely can have a corner a little off the curve's own end: the spline
    // goes to the corner, the difference taken up evenly along it (on an exact model there is none).
    const gp_Vec shift0(c->Value(t0), gp_Pnt(startAt.x, startAt.y, 0)), shift1(c->Value(t1), gp_Pnt(endAt.x, endAt.y, 0));
    const auto target = [&](double s, double t) {
        const gp_Pnt p = c->Value(t).Translated(gp_Vec(-origin.x, -origin.y, 0));
        return gp_Pnt(p.X() + (1 - s) * shift0.X() + s * shift1.X(), p.Y() + (1 - s) * shift0.Y() + s * shift1.Y(), 0);
    };
    const auto paramAt = [&](double s) {    // the curve's parameter at share s of its length
        const double want = s * len.back();
        const auto it = std::lower_bound(len.begin(), len.end(), want);
        const std::size_t i = std::min<std::size_t>(std::size_t(it - len.begin()), kLast);
        if (i == 0) return ts[0];
        const double span = len[i] - len[i - 1];
        return ts[i - 1] + (ts[i] - ts[i - 1]) * (span > 0 ? (want - len[i - 1]) / span : 0);
    };
    for (int n = 4; n <= 4096; n *= 2) {
        // Basis on clamped uniform knots: knots 0,0,0,0, 1/(n-3), ..., 1,1,1,1.
        std::vector<double> knot;
        for (int i = 0; i < 4; ++i) knot.push_back(0);
        for (int i = 1; i < n - 3; ++i) knot.push_back(double(i) / (n - 3));
        for (int i = 0; i < 4; ++i) knot.push_back(1);
        const auto basis = [&](double s, int &span, double N[4]) {
            span = std::min(n - 1, std::max(3, int(std::upper_bound(knot.begin(), knot.end(), s) - knot.begin()) - 1));
            double left[4], right[4];
            N[0] = 1;
            for (int j = 1; j <= 3; ++j) {
                left[j] = s - knot[std::size_t(span + 1 - j)];
                right[j] = knot[std::size_t(span + j)] - s;
                double saved = 0;
                for (int r = 0; r < j; ++r) {
                    const double d = right[r + 1] + left[j - r];
                    const double temp = d != 0 ? N[r] / d : 0;
                    N[r] = saved + right[r + 1] * temp;
                    saved = left[j - r] * temp;
                }
                N[j] = saved;
            }
        };
        const int m = 16 * n, unknown = n - 2;
        // Banded normal equations (half width 3) for poles 1..n-2, poles 0 and n-1 held at the ends.
        std::vector<double> A(std::size_t(unknown) * 4, 0), bx(std::size_t(unknown), 0), by(std::size_t(unknown), 0);
        std::vector<gp_Pnt> fitTo(std::size_t(m + 1));
        std::vector<double> sAt(std::size_t(m + 1));
        for (int k = 0; k <= m; ++k) {
            const double s = double(k) / m;
            sAt[std::size_t(k)] = s;
            fitTo[std::size_t(k)] = target(s, paramAt(s));
            int span;
            double N[4];
            basis(s, span, N);
            double rx = fitTo[std::size_t(k)].X(), ry = fitTo[std::size_t(k)].Y();
            for (int j = 0; j < 4; ++j) {
                const int pole = span - 3 + j;
                if (pole == 0) { rx -= N[j] * start.x; ry -= N[j] * start.y; }
                if (pole == n - 1) { rx -= N[j] * end.x; ry -= N[j] * end.y; }
            }
            for (int j = 0; j < 4; ++j) {
                const int pj = span - 3 + j - 1;
                if (pj < 0 || pj >= unknown) continue;
                bx[std::size_t(pj)] += N[j] * rx;
                by[std::size_t(pj)] += N[j] * ry;
                for (int i = j; i < 4; ++i) {
                    const int pi = span - 3 + i - 1;
                    if (pi < 0 || pi >= unknown) continue;
                    A[std::size_t(pj) * 4 + std::size_t(pi - pj)] += N[j] * N[i];
                }
            }
        }
        // Banded Cholesky: A = L Lt, L stored by row with the diagonal and three below it.
        std::vector<double> L(std::size_t(unknown) * 4, 0);
        bool ok = true;
        for (int i = 0; i < unknown && ok; ++i)
            for (int j = std::max(0, i - 3); j <= i; ++j) {
                double sum = A[std::size_t(j) * 4 + std::size_t(i - j)];
                for (int k = std::max(0, i - 3); k < j; ++k)
                    sum -= L[std::size_t(i) * 4 + std::size_t(i - k)] * L[std::size_t(j) * 4 + std::size_t(j - k)];
                if (i == j) {
                    if (sum <= 0) { ok = false; break; }
                    L[std::size_t(i) * 4] = std::sqrt(sum);
                } else {
                    L[std::size_t(i) * 4 + std::size_t(i - j)] = sum / L[std::size_t(j) * 4];
                }
            }
        if (!ok)
            continue;
        const auto solve = [&](std::vector<double> b) {
            for (int i = 0; i < unknown; ++i) {
                for (int k = std::max(0, i - 3); k < i; ++k) b[std::size_t(i)] -= L[std::size_t(i) * 4 + std::size_t(i - k)] * b[std::size_t(k)];
                b[std::size_t(i)] /= L[std::size_t(i) * 4];
            }
            for (int i = unknown - 1; i >= 0; --i) {
                for (int k = i + 1; k <= std::min(unknown - 1, i + 3); ++k) b[std::size_t(i)] -= L[std::size_t(k) * 4 + std::size_t(k - i)] * b[std::size_t(k)];
                b[std::size_t(i)] /= L[std::size_t(i) * 4];
            }
            return b;
        };
        const std::vector<double> x = solve(bx), y = solve(by);
        poles.assign(std::size_t(n), {});
        poles.front() = start;
        poles.back() = end;
        for (int i = 0; i < unknown; ++i)
            poles[std::size_t(i + 1)] = {x[std::size_t(i)], y[std::size_t(i)]};
        // Checked between the fitted points too: the worst of every point, and half way between each.
        double worst = 0;
        for (int k = 0; k <= 2 * m && worst <= omamake::kProjectFit; ++k) {
            const double s = double(k) / (2 * m);
            const gp_Pnt want = target(s, paramAt(s));
            int span;
            double N[4];
            basis(s, span, N);
            double px = 0, py = 0;
            for (int j = 0; j < 4; ++j) {
                const Point2 &p = poles[std::size_t(span - 3 + j)];
                px += N[j] * p.x;
                py += N[j] * p.y;
            }
            const double off = std::hypot(px - want.X(), py - want.Y());
            worst = std::max(worst, off);
        }
        missed = worst;
        if (worst <= omamake::kProjectFit) {
            for (Point2 &p : poles) {
                p.x += origin.x;
                p.y += origin.y;
            }
            poles.front() = startAt;
            poles.back() = endAt;
            return true;
        }
    }
    return false;
}

// A piece of an outline while it's being put together, in the way it is travelled.
struct Run {
    FlatPiece::Kind kind = FlatPiece::Line;
    Point2 from, to;
    Point2 centre;
    double radius = 0;
    bool ccw = true;                // round: travelled counter-clockwise
    gp_Elips ellipse;               // a whole ellipse
    Handle(Geom_Curve) curve;       // anything else: the flat curve, travelled from t0 to t1
    double t0 = 0, t1 = 0;
    double fromRoom = 0, toRoom = 0;    // how loose the model's corner at each end is (its tolerance)
};

Run runOf(const TopoDS_Edge &e) {
    Run r;
    const BRepAdaptor_Curve a(e);
    const bool forward = e.Orientation() != TopAbs_REVERSED;
    r.from = two(BRep_Tool::Pnt(TopExp::FirstVertex(e, true)));
    r.to = two(BRep_Tool::Pnt(TopExp::LastVertex(e, true)));
    r.fromRoom = BRep_Tool::Tolerance(TopExp::FirstVertex(e, true));
    r.toRoom = BRep_Tool::Tolerance(TopExp::LastVertex(e, true));
    const bool closed = TopExp::FirstVertex(e, true).IsSame(TopExp::LastVertex(e, true));
    if (a.GetType() == GeomAbs_Line) {
        r.kind = FlatPiece::Line;
    } else if (a.GetType() == GeomAbs_Circle) {
        const gp_Circ k = a.Circle();
        r.kind = closed ? FlatPiece::Circle : FlatPiece::Arc;
        r.centre = two(k.Location());
        r.radius = k.Radius();
        r.ccw = (k.Axis().Direction().Z() > 0) == forward;
    } else if (a.GetType() == GeomAbs_Ellipse && closed) {
        r.kind = FlatPiece::Ellipse;
        r.ellipse = a.Ellipse();
    } else {
        r.kind = FlatPiece::Spline;
        double f, l;
        r.curve = BRep_Tool::Curve(e, f, l);
        r.t0 = forward ? f : l;
        r.t1 = forward ? l : f;
    }
    return r;
}

bool sameLine(const Run &a, const Run &b) {
    if (a.kind != FlatPiece::Line || b.kind != FlatPiece::Line)
        return false;
    const double dx = a.to.x - a.from.x, dy = a.to.y - a.from.y, l = std::hypot(dx, dy);
    const double ex = b.to.x - b.from.x, ey = b.to.y - b.from.y, m = std::hypot(ex, ey);
    if (l < kSame || m < kSame || (dx * ex + dy * ey) <= 0)
        return false;
    return std::abs((b.to.x - a.from.x) * dy - (b.to.y - a.from.y) * dx) / l < kSame
        && std::abs(dx / l * ey / m - dy / l * ex / m) < 1e-12;
}
bool sameCircle(const Run &a, const Run &b) {
    return a.kind == FlatPiece::Arc && b.kind == FlatPiece::Arc && a.ccw == b.ccw && apart(a.centre, b.centre) < kSame
        && std::abs(a.radius - b.radius) < kSame;
}
bool sameCurve(const Run &a, const Run &b) {
    return a.kind == FlatPiece::Spline && b.kind == FlatPiece::Spline && a.curve == b.curve && std::abs(a.t1 - b.t0) < 1e-12;
}
Point2 ontoCircle(const Run &r, const Point2 &p) {
    const double dx = p.x - r.centre.x, dy = p.y - r.centre.y, l = std::hypot(dx, dy);
    return l < kSame ? p : Point2{r.centre.x + dx / l * r.radius, r.centre.y + dy / l * r.radius};
}

// The point at share j/n along a run, the way it is travelled (a whole ellipse: round its own axis).
gp_Pnt2d pointOn(const Run &r, int j, int n) {
    if (r.kind == FlatPiece::Spline) {
        const gp_Pnt q = r.curve->Value(r.t0 + (r.t1 - r.t0) * j / n);
        return gp_Pnt2d(q.X(), q.Y());
    }
    if (r.kind == FlatPiece::Arc || r.kind == FlatPiece::Circle) {
        double a0 = std::atan2(r.from.y - r.centre.y, r.from.x - r.centre.x), a1 = std::atan2(r.to.y - r.centre.y, r.to.x - r.centre.x);
        if (r.ccw) { while (a1 <= a0 + 1e-12) a1 += 2 * M_PI; } else { while (a1 >= a0 - 1e-12) a1 -= 2 * M_PI; }
        const double a = a0 + (a1 - a0) * j / n;
        return gp_Pnt2d(r.centre.x + r.radius * std::cos(a), r.centre.y + r.radius * std::sin(a));
    }
    if (r.kind == FlatPiece::Ellipse) {
        const gp_Pnt q = ElCLib::Value(2 * M_PI * j / n, r.ellipse);
        return gp_Pnt2d(q.X(), q.Y());
    }
    return gp_Pnt2d(r.from.x + (r.to.x - r.from.x) * j / n, r.from.y + (r.to.y - r.from.y) * j / n);
}

// Twice the area a run sweeps round the origin (the shoelace sum; enough to tell which way a loop goes).
double sweep(const Run &r) {
    double area = 0;
    for (int k = 0; k < 16; ++k) {
        const gp_Pnt2d p = pointOn(r, k, 16), q = pointOn(r, k + 1, 16);
        area += p.X() * q.Y() - q.X() * p.Y();
    }
    return area;
}

// The same run travelled the other way.
Run reversed(Run r) {
    std::swap(r.from, r.to);
    std::swap(r.t0, r.t1);
    std::swap(r.fromRoom, r.toRoom);
    r.ccw = !r.ccw;
    if (r.kind == FlatPiece::Ellipse)
        r.ellipse.SetPosition(gp_Ax2(r.ellipse.Location(), r.ellipse.Axis().Direction().Reversed(), r.ellipse.XAxis().Direction()));
    return r;
}

// Runs joined where one curve was cut in two, corners put exactly on the curves they join, and the
// pieces made: what the sketch gets for one loop.
bool finish(std::vector<Run> runs, std::vector<FlatPiece> &out, std::string &why) {
    // One loop that is one closed curve: nothing to join.
    if (runs.size() > 1) {
        // Start where a new curve starts, so nothing that wraps round the start is left in two.
        std::size_t start = 0;
        for (; start < runs.size(); ++start) {
            const Run &before = runs[(start + runs.size() - 1) % runs.size()], &here = runs[start];
            if (!sameLine(before, here) && !sameCircle(before, here) && !sameCurve(before, here))
                break;
        }
        if (start < runs.size()) {
            std::rotate(runs.begin(), runs.begin() + std::ptrdiff_t(start), runs.end());
            std::vector<Run> joined;
            for (const Run &r : runs) {
                if (!joined.empty() && (sameLine(joined.back(), r) || sameCircle(joined.back(), r) || sameCurve(joined.back(), r))) {
                    joined.back().to = r.to;
                    joined.back().t1 = r.t1;
                    joined.back().toRoom = r.toRoom;
                    continue;
                }
                joined.push_back(r);
            }
            runs = std::move(joined);
        }
        for (Run &r : runs)
            if (r.kind == FlatPiece::Arc && runs.size() == 1)
                r.kind = FlatPiece::Circle;
    }
    // Crumbs far below any accuracy asked for (where several edges almost meet): gone, their two
    // neighbours meeting where they were.
    if (runs.size() > 1) {
        std::vector<Run> kept;
        for (const Run &r : runs) {
            bool crumb = apart(r.from, r.to) < kCrumb && r.kind != FlatPiece::Circle && r.kind != FlatPiece::Ellipse;
            if (crumb && r.kind == FlatPiece::Spline) {
                double length = 0;
                gp_Pnt last = r.curve->Value(r.t0);
                for (int k = 1; k <= 16; ++k) {
                    const gp_Pnt p = r.curve->Value(r.t0 + (r.t1 - r.t0) * k / 16);
                    length += p.Distance(last);
                    last = p;
                }
                crumb = length < kCrumb;
            }
            if (!crumb)
                kept.push_back(r);
        }
        if (!kept.empty())
            runs = std::move(kept);
    }
    // Each corner on both curves it joins (a round one decides; a line just takes it).
    const std::size_t n = runs.size();
    const auto turn = [](const Run &r) {        // how far an arc turns, from its start to its end
        double a0 = std::atan2(r.from.y - r.centre.y, r.from.x - r.centre.x), a1 = std::atan2(r.to.y - r.centre.y, r.to.x - r.centre.x);
        double t = r.ccw ? a1 - a0 : a0 - a1;
        while (t < 0) t += 2 * M_PI;
        return t;
    };
    std::vector<double> turnBefore(n, 0);
    std::vector<bool> bridge(n, false);     // a line from run i's end to run i+1's start
    for (std::size_t i = 0; i < n; ++i)
        if (runs[i].kind == FlatPiece::Arc)
            turnBefore[i] = turn(runs[i]);
    if (n > 1)
        for (std::size_t i = 0; i < n; ++i) {
            Run &a = runs[i], &b = runs[(i + 1) % n];
            Point2 p = a.to;
            const bool ra = a.kind == FlatPiece::Arc, rb = b.kind == FlatPiece::Arc;
            if (ra && rb && apart(a.centre, b.centre) > kSame) {
                // Where the two circles cross, nearest the corner; else on the first.
                const double dx = b.centre.x - a.centre.x, dy = b.centre.y - a.centre.y, d = std::hypot(dx, dy);
                const double s = (a.radius * a.radius - b.radius * b.radius + d * d) / (2 * d), h2 = a.radius * a.radius - s * s;
                // Where the model's corner is loose (a valid solid allows it within the corner's
                // tolerance), the crossing may be that far off it. Past that, both circles keep their
                // own ends and a line bridges them, so the outline is closed as the face is.
                const Point2 corner = p;
                p = ontoCircle(a, p);
                bool crossed = false;
                if (h2 >= 0) {
                    const double h = std::sqrt(h2), mx = a.centre.x + dx * s / d, my = a.centre.y + dy * s / d;
                    const Point2 one{mx - dy * h / d, my + dx * h / d}, other{mx + dy * h / d, my - dx * h / d};
                    const Point2 &best = apart(one, corner) < apart(other, corner) ? one : other;
                    if (apart(best, corner) < std::max(1e-6, std::max(a.toRoom, b.fromRoom))) {
                        p = best;
                        crossed = true;
                    }
                }
                if (!crossed) {
                    const Point2 q = ontoCircle(b, corner);
                    if (apart(p, q) > kSame) {
                        bridge[i] = true;
                        a.to = p;
                        b.from = q;
                        continue;
                    }
                }
            } else if (ra) {
                p = ontoCircle(a, p);
            } else if (rb) {
                p = ontoCircle(b, p);
            } else if ((a.kind == FlatPiece::Spline) != (b.kind == FlatPiece::Spline)) {
                // A curve meeting a line: the corner on the curve, nearest where it was; the line takes it.
                // Only as far as the gap it closes: a foot farther off is some other stretch of the curve,
                // and the corner then stays at the curve's own end.
                Run &k = a.kind == FlatPiece::Spline ? a : b;
                const double t = &k == &a ? k.t1 : k.t0;
                const double gap = apart(a.to, b.from) + kExactJoin;
                p = two(k.curve->Value(t));
                const Point2 lineEnd = &k == &a ? b.from : a.to;
                GeomAPI_ProjectPointOnCurve onto(gp_Pnt(lineEnd.x, lineEnd.y, 0), k.curve, std::min(k.t0, k.t1), std::max(k.t0, k.t1));
                double best = 1e300;
                for (int j = 1; j <= onto.NbPoints(); ++j)
                    if (onto.Distance(j) <= gap && apart(two(onto.Point(j)), p) <= gap && std::abs(onto.Parameter(j) - t) < best) {
                        best = std::abs(onto.Parameter(j) - t);
                        p = two(onto.Point(j));
                        (&k == &a ? k.t1 : k.t0) = onto.Parameter(j);
                    }
            }
            a.to = p;
            b.from = p;
        }
    // A short arc whose neighbours' corners closed in on it from both sides (where their circles cross)
    // is gone: its ends met or passed each other, which would read as the whole circle the other way.
    // Its neighbours already meet there.
    std::vector<bool> gone(n, false);
    for (std::size_t i = 0; i < n; ++i)
        if (n > 1 && runs[i].kind == FlatPiece::Arc && std::abs(turn(runs[i]) - turnBefore[i]) > M_PI)
            gone[i] = true;
    const auto bridgeAfter = [&](std::size_t i) {
        FlatPiece line;
        line.kind = FlatPiece::Line;
        line.a = runs[i].to;
        line.b = runs[(i + 1) % n].from;
        out.push_back(line);
    };
    for (std::size_t i = 0; i < n; ++i) {
        if (i > 0 && bridge[i - 1])
            bridgeAfter(i - 1);
        if (gone[i])
            continue;
        const Run &r = runs[i];
        FlatPiece f;
        f.kind = r.kind;
        switch (r.kind) {
        case FlatPiece::Line:
            if (apart(r.from, r.to) < kSame)
                continue;
            f.a = r.from;
            f.b = r.to;
            break;
        case FlatPiece::Arc:
            f.c = r.centre;
            f.a = r.ccw ? r.from : r.to;
            f.b = r.ccw ? r.to : r.from;
            if (apart(f.a, f.b) < kSame)
                continue;
            break;
        case FlatPiece::Circle:
            f.c = r.centre;
            f.a = {r.centre.x + r.radius, r.centre.y};
            f.b = f.a;
            break;
        case FlatPiece::Ellipse: {
            const gp_Pnt c = r.ellipse.Location();
            f.c = two(c);
            f.major = two(c.Translated(gp_Vec(r.ellipse.XAxis().Direction()) * r.ellipse.MajorRadius()));
            f.minor = two(c.Translated(gp_Vec(r.ellipse.YAxis().Direction()) * r.ellipse.MinorRadius()));
            break;
        }
        case FlatPiece::Spline: {
            // The sketch's spline is smooth to its curvature (a cubic on even knots) and can't follow a
            // curve that isn't. A sharp corner (a B-spline's knot repeated degree times) always ends one spline
            // and starts the next. Where only the bend jumps (degree - 1 times) the stretch is first tried as one
            // spline: an approximated curve (a thread's edges, 2026-11-28) jumps a hair at nearly every knot
            // while the true curve is smooth, and split there one spiral came as 46 splines, a point at each
            // joint. Only a stretch one spline can't follow to kProjectFit is split at its bend jumps, each part
            // then fitting with a handful of poles where one spline over real jumps would need thousands.
            Handle(Geom_Curve) basis = r.curve;
            if (const Handle(Geom_TrimmedCurve) trimmed = Handle(Geom_TrimmedCurve)::DownCast(basis); !trimmed.IsNull())
                basis = trimmed->BasisCurve();
            std::vector<double> corners{r.t0}, jumps;      // jumps: where only the bend jumps, in r's direction
            if (const Handle(Geom_BSplineCurve) b = Handle(Geom_BSplineCurve)::DownCast(basis); !b.IsNull()) {
                const double lo = std::min(r.t0, r.t1), hi = std::max(r.t0, r.t1), gap = (hi - lo) * 1e-9;
                std::vector<double> sharp;
                for (int k = 1; k <= b->NbKnots(); ++k)
                    if (b->Multiplicity(k) >= b->Degree() - 1 && b->Knot(k) > lo + gap && b->Knot(k) < hi - gap)
                        (b->Multiplicity(k) >= b->Degree() ? sharp : jumps).push_back(b->Knot(k));
                if (r.t1 < r.t0) {
                    std::reverse(sharp.begin(), sharp.end());
                    std::reverse(jumps.begin(), jumps.end());
                }
                corners.insert(corners.end(), sharp.begin(), sharp.end());
            }
            corners.push_back(r.t1);
            const bool tracing = getenv("OMAMAKE_PROJECT_TRACE");
            // One spline from s0 to s1 (ends a and b), or false and how far it missed.
            const auto fitOne = [&](double s0, double s1, const Point2 &a, const Point2 &b, FlatPiece &one, double &missed) {
                one = FlatPiece();
                one.kind = FlatPiece::Spline;
                one.a = a;
                one.b = b;
                missed = 0;
                const bool fitted = fit(r.curve, s0, s1, one.a, one.b, one.poles, missed);
                if (tracing)
                    fprintf(stderr, "heavy:   spline run t %.9g .. %.9g (%.4f, %.4f) .. (%.4f, %.4f) %s missed %.3g\n", s0, s1, one.a.x, one.a.y,
                            one.b.x, one.b.y, fitted ? "fitted" : "NOT fitted", missed);
                return fitted;
            };
            const auto between = [&](double t, double s0, double s1) { return std::min(s0, s1) < t && t < std::max(s0, s1); };
            for (std::size_t k = 0; k + 1 < corners.size(); ++k) {
                const Point2 a = k == 0 ? r.from : two(r.curve->Value(corners[k]));
                const Point2 b = k + 2 == corners.size() ? r.to : two(r.curve->Value(corners[k + 1]));
                FlatPiece whole;
                double missed = 0;
                std::vector<double> at{corners[k]};
                for (const double t : jumps)
                    if (between(t, corners[k], corners[k + 1]))
                        at.push_back(t);
                at.push_back(corners[k + 1]);
                if (at.size() > 2 && fitOne(corners[k], corners[k + 1], a, b, whole, missed)) {
                    out.push_back(whole);
                    continue;
                }
                for (std::size_t m = 0; m + 1 < at.size(); ++m) {
                    FlatPiece one;
                    const Point2 pa = m == 0 ? a : two(r.curve->Value(at[m]));
                    const Point2 pb = m + 2 == at.size() ? b : two(r.curve->Value(at[m + 1]));
                    const bool fitted = fitOne(at[m], at[m + 1], pa, pb, one, missed);
                    if (!fitted && missed < 0) {
                        // A curve of no length between two corners a little apart (a loose model): the line between.
                        if (apart(one.a, one.b) >= kSame) {
                            one.kind = FlatPiece::Line;
                            one.poles.clear();
                            out.push_back(one);
                        }
                        continue;
                    }
                    if (!fitted) {
                        char said[300];
                        const Handle(Geom_BSplineCurve) bs = Handle(Geom_BSplineCurve)::DownCast(basis);
                        snprintf(said, sizeof said, "a %s (%d poles, degree %d, %d knots) from (%.4f, %.4f) to (%.4f, %.4f) couldn't be drawn "
                                 "as a spline within %g mm (best %.2g mm)", basis->DynamicType()->Name(), bs.IsNull() ? 0 : bs->NbPoles(),
                                 bs.IsNull() ? 0 : bs->Degree(), bs.IsNull() ? 0 : bs->NbKnots(), one.a.x, one.a.y, one.b.x, one.b.y,
                                 omamake::kProjectFit, missed);
                        why = said;
                        return false;
                    }
                    out.push_back(one);
                }
            }
            continue;
        }
        case FlatPiece::Point:
            continue;
        }
        out.push_back(f);
    }
    if (n > 1 && bridge[n - 1])
        bridgeAfter(n - 1);
    return true;
}

// Whether a point (u, v) of a face's surface is inside the face, judged on the face's own boundary: each
// edge's curve on the face as chords within kInsideFit of it (in mm on the model), and the points where a
// line from (u, v) crosses them counted. OpenCascade's face classifiers judge on a coarser boundary: along
// a long spline edge they can be a few thousandths of a mm off, far more than the accuracy asked for.
constexpr double kInsideFit = 1e-7;
class FaceInside {
public:
    explicit FaceInside(const TopoDS_Face &face) {
        const BRepAdaptor_Surface s(face, false);
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        uLow = u0;
        vLow = v0;
        uPeriod = s.IsUPeriodic() ? s.UPeriod() : 0;
        vPeriod = s.IsVPeriodic() ? s.VPeriod() : 0;
        // A chord within kInsideFit on the model is within this in (u, v): the surface's fastest stretch.
        gp_Pnt p;
        gp_Vec du, dv;
        double stretch = 1e-12;
        for (int i = 0; i <= 4; ++i)
            for (int j = 0; j <= 4; ++j) {
                s.D1(u0 + (u1 - u0) * i / 4, v0 + (v1 - v0) * j / 4, p, du, dv);
                stretch = std::max({stretch, du.Magnitude(), dv.Magnitude()});
            }
        // (No finer than OpenCascade's own smallest length, which its chord maker refuses below.)
        const double fit = std::max(kInsideFit / stretch, 2 * Precision::Confusion());
        tolOn = fit;
        double vlo = std::numeric_limits<double>::max(), vhi = -vlo;
        const auto add = [&](const gp_Pnt2d &a, const gp_Pnt2d &b) {
            if (a.SquareDistance(b) == 0)
                return;
            segs.push_back({a.X(), a.Y(), b.X(), b.Y()});
            vlo = std::min({vlo, a.Y(), b.Y()});
            vhi = std::max({vhi, a.Y(), b.Y()});
        };
        // One edge's boundary curve in chords, in the order the wire travels it.
        const auto chordsOf = [&](const TopoDS_Edge &edge) {
            std::vector<gp_Pnt2d> at;
            double f, l;
            const Handle(Geom2d_Curve) c = BRep_Tool::CurveOnSurface(edge, face, f, l);
            if (c.IsNull())
                return at;
            const Geom2dAdaptor_Curve a(c, f, l);
            if (a.GetType() == GeomAbs_Line) {
                at = {a.Value(f), a.Value(l)};
            } else {
                GCPnts_TangentialDeflection chords(a, f, l, 0.05, fit, 2, Precision::PConfusion(), 0);
                for (int k = 1; k <= chords.NbPoints(); ++k)
                    at.push_back(a.Value(chords.Parameter(k)));
            }
            if (edge.Orientation() == TopAbs_REVERSED)
                std::reverse(at.begin(), at.end());
            return at;
        };
        // Each boundary loop edge after edge, as the wire runs. On a loosely made model one edge's curve
        // can stop short of where the next one starts (by up to the corner's looseness): the gap is closed
        // straight across, so the loop is always closed and a line across it always crosses it an even
        // number of times. (OpenCascade's own face classifiers close these gaps the same way.) A wire that
        // can't be walked in order (a broken one) goes in edge by edge, unjoined.
        for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
            const TopoDS_Wire &wire = TopoDS::Wire(w.Current());
            int inWire = 0, walked = 0;
            for (TopExp_Explorer e(wire, TopAbs_EDGE); e.More(); e.Next())
                ++inWire;
            std::vector<std::vector<gp_Pnt2d>> loop;
            for (BRepTools_WireExplorer x(wire, face); x.More(); x.Next()) {
                ++walked;
                std::vector<gp_Pnt2d> at = chordsOf(x.Current());
                if (!at.empty())
                    loop.push_back(std::move(at));
            }
            if (walked == inWire) {
                for (std::size_t k = 0; k < loop.size(); ++k) {
                    for (std::size_t i = 0; i + 1 < loop[k].size(); ++i)
                        add(loop[k][i], loop[k][i + 1]);
                    add(loop[k].back(), loop[(k + 1) % loop.size()].front());
                }
            } else {
                for (TopExp_Explorer e(wire, TopAbs_EDGE); e.More(); e.Next()) {
                    const std::vector<gp_Pnt2d> at = chordsOf(TopoDS::Edge(e.Current()));
                    for (std::size_t i = 0; i + 1 < at.size(); ++i)
                        add(at[i], at[i + 1]);
                }
            }
        }
        if (segs.empty())
            return;
        low = vlo;
        bins = int(std::clamp<std::size_t>(segs.size() / 4, 1, 4096));
        width = std::max(vhi - vlo, 1e-300) / bins;
        inBin.assign(std::size_t(bins), {});
        for (std::size_t k = 0; k < segs.size(); ++k) {
            const int a = binOf(std::min(segs[k].v0, segs[k].v1)), b = binOf(std::max(segs[k].v0, segs[k].v1));
            for (int i = a; i <= b; ++i)
                inBin[std::size_t(i)].push_back(int(k));
        }
    }
    TopAbs_State operator()(double u, double v) const {
        if (segs.empty())
            return TopAbs_OUT;
        if (uPeriod > 0)
            u = uLow + std::fmod(std::fmod(u - uLow, uPeriod) + uPeriod, uPeriod);
        if (vPeriod > 0)
            v = vLow + std::fmod(std::fmod(v - vLow, vPeriod) + vPeriod, vPeriod);
        if (v < low || v > low + width * bins)
            return TopAbs_OUT;
        for (const int k : inBin[std::size_t(binOf(v))]) {
            // Right on the boundary: can't tell.
            const Seg &g = segs[std::size_t(k)];
            const double du = g.u1 - g.u0, dv = g.v1 - g.v0, len = du * du + dv * dv;
            const double t = len > 0 ? std::clamp(((u - g.u0) * du + (v - g.v0) * dv) / len, 0.0, 1.0) : 0;
            if (std::hypot(g.u0 + du * t - u, g.v0 + dv * t - v) <= tolOn)
                return TopAbs_ON;
        }
        // The crossings of a line along u through the point, either side of it. The point is farther than
        // tolOn from every chord, so moving it less than that along v can't change the answer; it is moved
        // so the line passes no chord's end: a curve's two ends (a circle's seam) differ by a rounding hair,
        // and a line right through them counts that curve once too often or not at all. (Two such miscounts
        // on one line even out, so the total's evenness can't catch them.) Should every place be crowded,
        // an odd total still gives "can't tell".
        constexpr double kShifts[] = {0, 0.5, -0.5, 0.25, -0.25, 0.375, -0.375, 0.125, -0.125, 0.4375, -0.4375, 0.3125, -0.3125, 0.1875, -0.1875, 0.0625, -0.0625};
        const double clear = tolOn * 1e-3;
        for (const double shift : kShifts) {
            const double at = v + shift * tolOn;
            const std::vector<int> &near = inBin[std::size_t(binOf(at))];
            const bool throughEnd = std::any_of(near.begin(), near.end(), [&](int k) {
                const Seg &g = segs[std::size_t(k)];
                return std::abs(g.v0 - at) <= clear || std::abs(g.v1 - at) <= clear;
            });
            if (throughEnd)
                continue;
            int after = 0, before = 0;
            for (const int k : near) {
                const Seg &g = segs[std::size_t(k)];
                if ((g.v0 > at) != (g.v1 > at))
                    ++(u < g.u0 + (at - g.v0) * (g.u1 - g.u0) / (g.v1 - g.v0) ? after : before);
            }
            if ((after + before) % 2 == 0)
                return after % 2 ? TopAbs_IN : TopAbs_OUT;
        }
        return TopAbs_ON;
    }

private:
    struct Seg {
        double u0, v0, u1, v1;
    };
    int binOf(double v) const { return std::clamp(int((v - low) / width), 0, bins - 1); }
    std::vector<Seg> segs;
    std::vector<std::vector<int>> inBin;
    double low = 0, width = 1, uLow = 0, vLow = 0, uPeriod = 0, vPeriod = 0, tolOn = 0;
    int bins = 1;
};

// Does a curved face fold over as seen straight down (its normal turning from up to down across it)?
// Only then does it have an outline of its own, beside its edges.
bool folds(const TopoDS_Face &face) {
    const BRepAdaptor_Surface s(face);
    switch (s.GetType()) {
    case GeomAbs_Plane:
        return false;
    case GeomAbs_Cylinder:
        if (std::abs(s.Cylinder().Axis().Direction().Z()) > 1 - 1e-12) return false;   // its walls stand straight up
        break;
    case GeomAbs_Cone:
        if (std::abs(s.Cone().Axis().Direction().Z()) > 1 - 1e-12) return false;       // its slope never turns over
        break;
    default:
        break;
    }
    double u0, u1, v0, v1;
    BRepTools::UVBounds(face, u0, u1, v0, v1);
    double low = 2, high = -2;
    constexpr int kSteps = 24;
    BRepLProp_SLProps props(s, 1, 1e-9);
    for (int i = 0; i <= kSteps; ++i)
        for (int j = 0; j <= kSteps; ++j) {
            props.SetParameters(u0 + (u1 - u0) * i / kSteps, v0 + (v1 - v0) * j / kSteps);
            if (!props.IsNormalDefined())
                continue;
            const double z = props.Normal().Z();
            low = std::min(low, z);
            high = std::max(high, z);
        }
    // Turning through level anywhere (or too little known to say): give it its outline.
    return low > high || (low < 1e-7 && high > -1e-7 && !(std::abs(low) < 1e-7 && std::abs(high) < 1e-7));
}

} // namespace

FlatPiece corner(const TopoDS_Vertex &vertex, const omamake::Placement &plane) {
    FlatPiece p;
    p.kind = FlatPiece::Point;
    p.a = two(BRep_Tool::Pnt(vertex).Transformed(toPlane(plane)));
    return p;
}

bool edge(const TopoDS_Edge &edge, const omamake::Placement &plane, std::vector<FlatPiece> &pieces, std::string &why) {
    try {
        const TopoDS_Edge e = TopoDS::Edge(onPlane(edge, toPlane(plane)));
        const Laid l = lay(e);
        if (l.kind == Laid::Gone) {
            why = "that edge can't be laid flat on this sketch";
            return false;
        }
        TopoDS_Vertex v0, v1;
        TopExp::Vertices(e, v0, v1);
        if (l.kind == Laid::Point) {
            FlatPiece p;
            p.kind = FlatPiece::Point;
            p.a = two(l.p);
            pieces.push_back(p);
            return true;
        }
        if (l.kind == Laid::Segment) {
            FlatPiece p;
            p.a = two(l.p);
            p.b = two(l.q);
            pieces.push_back(p);
            return true;
        }
        // Its own ends: the edge's corners laid flat.
        BRepBuilderAPI_MakeEdge flat(l.curve, l.first, l.last);
        if (!flat.IsDone()) {
            why = "that edge can't be laid flat on this sketch";
            return false;
        }
        Run r = runOf(flat.Edge());
        if (!v0.IsNull() && !v1.IsNull() && r.kind != FlatPiece::Circle && r.kind != FlatPiece::Ellipse) {
            r.from = two(down(BRep_Tool::Pnt(v0)));
            r.to = two(down(BRep_Tool::Pnt(v1)));
            if (r.kind == FlatPiece::Arc) {
                r.from = ontoCircle(r, r.from);
                r.to = ontoCircle(r, r.to);
            }
        }
        return finish({r}, pieces, why);
    } catch (const Standard_Failure &failure) {
        why = std::string("that edge can't be laid flat (") + failure.GetMessageString() + ")";
        return false;
    }
}

static bool outline(const std::vector<TopoDS_Shape> &shapes, const omamake::Placement &plane,
                    std::vector<std::vector<FlatPiece>> &loops, std::string &why, const std::vector<omamake::FlatCurve> &known);

// A loop laid out as a closed polygon (GB-095): its pieces' ends, arcs and circles every 1/32 turn, a
// whole ellipse in 64 points, a spline by its poles. Empty when the loop doesn't close (within 0.001 mm).
static std::vector<projection::Flat> polygonOf(const std::vector<FlatPiece> &loop) {
    std::vector<projection::Flat> p;
    for (const FlatPiece &q : loop) {
        switch (q.kind) {
        case FlatPiece::Point:
        case FlatPiece::Line:
            p.push_back({q.a.x, q.a.y});
            break;
        case FlatPiece::Spline:
            for (std::size_t i = 0; i + 1 < q.poles.size(); ++i)
                p.push_back({q.poles[i].x, q.poles[i].y});
            break;
        case FlatPiece::Ellipse:
            for (int i = 0; i < 64; ++i) {
                const double t = 2 * M_PI * i / 64, c = std::cos(t), s = std::sin(t);
                p.push_back({q.c.x + c * (q.major.x - q.c.x) + s * (q.minor.x - q.c.x), q.c.y + c * (q.major.y - q.c.y) + s * (q.minor.y - q.c.y)});
            }
            break;
        case FlatPiece::Arc:
        case FlatPiece::Circle: {
            const double r = std::hypot(q.a.x - q.c.x, q.a.y - q.c.y), t0 = std::atan2(q.a.y - q.c.y, q.a.x - q.c.x);
            double turn = 2 * M_PI;
            if (q.kind == FlatPiece::Arc) {
                turn = std::fmod(std::atan2(q.b.y - q.c.y, q.b.x - q.c.x) - t0 + 4 * M_PI, 2 * M_PI);
                if (turn < 1e-12)
                    turn = 2 * M_PI;
            }
            for (int i = 0; i < 32; ++i)
                p.push_back({q.c.x + r * std::cos(t0 + turn * i / 32), q.c.y + r * std::sin(t0 + turn * i / 32)});
            break;
        }
        }
    }
    const FlatPiece &first = loop.front(), &last = loop.back();
    const bool closedAlone = loop.size() == 1 && (first.kind == FlatPiece::Circle || first.kind == FlatPiece::Ellipse);
    if (!closedAlone && std::hypot(last.b.x - first.a.x, last.b.y - first.a.y) > 1e-3)
        p.clear();
    return p;
}

// The whole model (GB-095, owner 2026-11-17: "projecting the whole body has no interior lines at all,
// only the exterior"): the outside of its shadow only, one loop for each separate region of it. The
// shadow's holes (a bore straight through), any island inside a hole, and the stray pieces the side
// test keeps inside the shadow (a line there and back, of no area) all go. One face asked for on its own
// is its outline, holes included, as before. Until GB-095 the whole model also gave its holes, and the
// loops of its own flat faces lying in the sketch's plane (GB-072 round 7 turn 34, the blind bore's
// rim); those were interior lines by definition and are no longer added.
bool shadow(const std::vector<TopoDS_Shape> &shapes, const omamake::Placement &plane,
            std::vector<std::vector<FlatPiece>> &loops, std::string &why, const std::vector<omamake::FlatCurve> &known) {
    if (!outline(shapes, plane, loops, why, known))
        return false;
    const bool oneFace = std::any_of(shapes.begin(), shapes.end(), [](const TopoDS_Shape &s) { return s.ShapeType() == TopAbs_FACE; });
    if (oneFace)
        return true;
    std::vector<std::vector<projection::Flat>> polygons;
    for (const auto &l : loops)
        polygons.push_back(l.empty() ? std::vector<projection::Flat>{} : polygonOf(l));
    std::vector<std::vector<FlatPiece>> outside;
    // A region under 0.000001 mm2, or on average under 0.001 mm wide, is no region: a piece there and back.
    for (const std::size_t i : projection::outermost(polygons, 1e-6, 1e-3))
        outside.push_back(std::move(loops[i]));
    loops = std::move(outside);
    return !loops.empty() || (why = "that throws no outline on this sketch", false);
}

static bool outline(const std::vector<TopoDS_Shape> &shapes, const omamake::Placement &plane,
                    std::vector<std::vector<FlatPiece>> &loops, std::string &why, const std::vector<omamake::FlatCurve> &known) {
    try {
        stage("start");
        const gp_Trsf t = toPlane(plane);
        TopoDS_Compound all;
        BRep_Builder build;
        build.MakeCompound(all);
        for (const TopoDS_Shape &s : shapes)
            build.Add(all, onPlane(s, t));

        // 1. Every edge laid flat. Edges that met at a corner meet at that corner laid flat: on a model
        //    whose faces meet loosely the curve's own end can be a little off it, and the corner's
        //    tolerance takes that in, just where it is (the model's own tolerance says it may).
        TopTools_IndexedMapOfShape edges, corners;
        TopExp::MapShapes(all, TopAbs_EDGE, edges);
        TopExp::MapShapes(all, TopAbs_VERTEX, corners);
        TopTools_IndexedDataMapOfShapeListOfShape facesOf;
        TopExp::MapShapesAndAncestors(all, TopAbs_EDGE, TopAbs_FACE, facesOf);
        std::vector<Laid> laid(std::size_t(edges.Extent()));
        std::vector<double> reach(std::size_t(corners.Extent()), Precision::Confusion());
        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge &e = TopoDS::Edge(edges(i));
            Laid &l = laid[std::size_t(i - 1)];
            l = lay(e);
        }
        shareCircles(laid, known);
        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge &e = TopoDS::Edge(edges(i));
            const Laid &l = laid[std::size_t(i - 1)];
            if (l.kind != Laid::Curve)
                continue;
            TopoDS_Vertex v0, v1;
            TopExp::Vertices(e, v0, v1);
            if (v0.IsNull() || v1.IsNull())
                continue;
            const auto stretch = [&](const TopoDS_Vertex &v, double at) {
                double &r = reach[std::size_t(corners.FindIndex(v) - 1)];
                r = std::max(r, down(BRep_Tool::Pnt(v)).Distance(l.curve->Value(at)) * 1.001 + 1e-9);
            };
            stretch(v0, l.first);
            if (!l.wraps)       // a whole circle for an edge going round it: its end is on the circle, not at the start
                stretch(v1, l.last);
        }
        std::vector<TopoDS_Vertex> flatCorner(std::size_t(corners.Extent()));
        for (int i = 1; i <= corners.Extent(); ++i)
            build.MakeVertex(flatCorner[std::size_t(i - 1)], down(BRep_Tool::Pnt(TopoDS::Vertex(corners(i)))), reach[std::size_t(i - 1)]);
        TopTools_ListOfShape tools;
        Bnd_Box box;
        int left = 0;
        // How loose the model is where each flat edge came from: its edge's and corners' tolerances, or
        // how far the edge's curves on its faces really stray from it, if more (a model can claim less
        // than it has; the faces end where those curves say, so the true boundary lies anywhere that
        // close to the edge).
        std::map<const void *, double> looseOf;
        double looseNow = Precision::Confusion();
        const auto add = [&](const TopoDS_Edge &flat) {
            looseOf[flat.TShape().get()] = looseNow;
            tools.Append(flat);
            BRepBndLib::Add(flat, box, Standard_False);
        };
        std::vector<TopoDS_Edge> flatOf(std::size_t(edges.Extent()));    // each model edge laid flat (null: none)
        for (int i = 1; i <= edges.Extent(); ++i) {
            const TopoDS_Edge &e = TopoDS::Edge(edges(i));
            const Laid &l = laid[std::size_t(i - 1)];
            if (l.kind == Laid::Gone && !BRep_Tool::Degenerated(e)) {
                ++left;
                continue;
            }
            if (l.kind == Laid::Gone || l.kind == Laid::Point)
                continue;
            looseNow = BRep_Tool::Tolerance(e);
            for (TopoDS_Iterator v(e); v.More(); v.Next())
                if (v.Value().ShapeType() == TopAbs_VERTEX)
                    looseNow = std::max(looseNow, BRep_Tool::Tolerance(TopoDS::Vertex(v.Value())));
            if (const TopTools_ListOfShape *faces = facesOf.Seek(e)) {
                ShapeAnalysis_Edge check;
                for (const TopoDS_Shape &f : *faces) {
                    double strays = 0;
                    check.CheckSameParameter(e, TopoDS::Face(f), strays);
                    looseNow = std::max(looseNow, strays);
                }
            }
            TopoDS_Vertex v0, v1;
            TopExp::Vertices(e, v0, v1);
            const auto mine = [&](const TopoDS_Vertex &v, const gp_Pnt &at) {
                if (!v.IsNull() && down(BRep_Tool::Pnt(v)).Distance(at) <= reach[std::size_t(corners.FindIndex(v) - 1)])
                    return flatCorner[std::size_t(corners.FindIndex(v) - 1)];
                TopoDS_Vertex own;
                build.MakeVertex(own, at, Precision::Confusion());
                return own;
            };
            if (l.kind == Laid::Segment) {
                const TopoDS_Vertex a = mine(v0, l.p), b = mine(v1, l.q);
                const gp_Pnt pa = BRep_Tool::Pnt(a), pb = BRep_Tool::Pnt(b);
                if (getenv("OMAMAKE_PROJECT_TRACE"))
                    fprintf(stderr, "heavy:   edge on: type %d extremes (%.5f, %.5f) (%.5f, %.5f) -> line (%.5f, %.5f) (%.5f, %.5f)\n", int(BRepAdaptor_Curve(e).GetType()),
                            l.p.X(), l.p.Y(), l.q.X(), l.q.Y(), pa.X(), pa.Y(), pb.X(), pb.Y());
                if (pa.Distance(pb) < kSame)
                    continue;
                BRepBuilderAPI_MakeEdge make(a, b);
                if (!make.IsDone()) { ++left; continue; }
                add(make.Edge());
                flatOf[std::size_t(i - 1)] = make.Edge();
            } else {
                const TopoDS_Vertex a = mine(v0, l.curve->Value(l.first));
                // Ends that land on one spot (a half round seen from the side goes out and back) are one corner:
                // OpenCascade takes ends that close as one point and won't give them two.
                const bool home = v0.IsSame(v1) || l.curve->Value(l.first).Distance(l.curve->Value(l.last)) <= Precision::Confusion();
                const TopoDS_Vertex b = home ? a : mine(v1, l.curve->Value(l.last));
                BRepBuilderAPI_MakeEdge make(l.curve, a, b, l.first, l.last);
                if (!make.IsDone()) { ++left; continue; }
                add(make.Edge());
                flatOf[std::size_t(i - 1)] = make.Edge();
            }
        }
        if (left) {
            why = std::to_string(left) + " of the model's edges couldn't be laid flat";
            return false;
        }

        stage("edges laid flat");
        // 2. The outline of every curved face that folds over (a cylinder lying down, a ball), exactly.
        TopoDS_Compound folding;
        build.MakeCompound(folding);
        int foldCount = 0;
        for (TopExp_Explorer f(all, TopAbs_FACE); f.More(); f.Next())
            if (folds(TopoDS::Face(f.Current()))) {
                build.Add(folding, f.Current());
                ++foldCount;
            }
        // One face that doesn't fold over as seen from the sketch covers its own area once: its shadow is
        // its own boundary, each wire laid flat in the wire's order, the outer one going round
        // anticlockwise and the holes the other way. Exact whatever the model's looseness, and nothing
        // to work out. (Seen edge on it covers nothing: that is left to the general way below.)
        // A flat face seen exactly edge on is not one: its round edges lie flat as the straight stretch each covers,
        // not end to end round a loop, and joined as one they gave a wrong stretch (the ring's top seen from the
        // front: -10 to 5.86 where it covers -10 to 10). It goes the general way, to the edge-on lines (2026-11-27).
        const auto edgeOn = [&]() {
            const BRepAdaptor_Surface sf(TopoDS::Face(TopExp_Explorer(all, TopAbs_FACE).Current()));
            return sf.GetType() == GeomAbs_Plane && std::abs(sf.Plane().Axis().Direction().Z()) < 1e-12;
        };
        if (!foldCount && shapes.size() == 1 && shapes[0].ShapeType() == TopAbs_FACE && !edgeOn()) {
            const TopoDS_Face face = TopoDS::Face(TopExp_Explorer(all, TopAbs_FACE).Current());
            const TopoDS_Wire outer = BRepTools::OuterWire(face);
            std::vector<std::vector<FlatPiece>> own;
            double outerArea = 0;
            bool whole = true;
            for (TopExp_Explorer w(face, TopAbs_WIRE); w.More() && whole; w.Next()) {
                std::vector<Run> runs;
                double area = 0;
                for (BRepTools_WireExplorer x(TopoDS::Wire(w.Current()), face); x.More(); x.Next()) {
                    const TopoDS_Edge &e = x.Current();
                    if (BRep_Tool::Degenerated(e) || BRep_Tool::IsClosed(e, face))
                        continue;           // a seam: crossed there and back, it bounds nothing
                    const int i = edges.FindIndex(e);
                    if (i == 0 || flatOf[std::size_t(i - 1)].IsNull())
                        continue;           // seen end on: a point
                    runs.push_back(runOf(TopoDS::Edge(flatOf[std::size_t(i - 1)].Oriented(e.Orientation()))));
                    area += sweep(runs.back());
                }
                if (runs.empty())
                    continue;
                const bool isOuter = w.Current().IsSame(outer);
                if ((area > 0) != isOuter) {
                    std::reverse(runs.begin(), runs.end());
                    for (Run &r : runs)
                        r = reversed(r);
                }
                if (isOuter)
                    outerArea = std::abs(area) / 2;
                std::vector<FlatPiece> pieces;
                whole = finish(runs, pieces, why);
                if (whole && !pieces.empty())
                    own.insert(isOuter ? own.begin() : own.end(), std::move(pieces));
            }
            if (whole && !own.empty() && outerArea > kExactJoin) {
                loops = std::move(own);
                stage("one face: its own wires");
                return true;
            }
            why.clear();
        }
        if (foldCount) {
            std::vector<TopoDS_Edge> outlineEdges;
            Handle(HLRBRep_Algo) hlr = new HLRBRep_Algo();
            hlr->Add(folding);
            hlr->Projector(HLRAlgo_Projector(gp_Ax2(gp::Origin(), gp::DZ(), gp::DX())));
            hlr->Update();
            stage("outlines found");
            // Every outline, hidden or not, is wanted (the side test decides what is covered), so nothing is
            // hidden: working out what hides what across hundreds of faces is most of HLR's time.
            hlr->ShowAll();
            HLRBRep_HLRToShape outlines(hlr);
            for (const TopoDS_Shape &part : {outlines.OutLineVCompound(), outlines.OutLineHCompound()})
                if (!part.IsNull() && BRepLib::BuildCurves3d(part, 1e-7, GeomAbs_C2, 14, 0))  // they come with flat curves only
                    for (TopExp_Explorer x(part, TopAbs_EDGE); x.More(); x.Next())
                        outlineEdges.push_back(TopoDS::Edge(x.Current()));
            stage("outlines given 3D curves");
            // OMAMAKE_PROJECT_TRACE: each outline HLR gave (its ends and middle, as laid flat).
            const bool tracing = getenv("OMAMAKE_PROJECT_TRACE");
            const auto traceOutlines = [&](const char *when) {
                if (!tracing)
                    return;
                fprintf(stderr, "heavy: project outlines %s: %zu\n", when, outlineEdges.size());
                for (const TopoDS_Edge &o : outlineEdges) {
                    const BRepAdaptor_Curve c(o);
                    const double f = c.FirstParameter(), l = c.LastParameter();
                    const gp_Pnt a = c.Value(f), m = c.Value((f + l) / 2), z = c.Value(l);
                    fprintf(stderr, "heavy:   type %d (%.6f, %.6f) .. (%.6f, %.6f) .. (%.6f, %.6f)\n", int(c.GetType()), a.X(), a.Y(), m.X(), m.Y(), z.X(), z.Y());
                }
            };
            traceOutlines("found");
            // An outline that only runs along edges already laid flat (a round meeting a wall just at
            // level, or a wall that leans a hair either way) adds nothing: within the model's own
            // tolerance there it is that edge. Kept, it would lie a hair beside it and cut slivers.
            // The flat edges' boxes, worked out once and sorted, so each point below only looks at the edges
            // that could be within reach of it (the farthest any reach goes: kOutlineReach or the loosest edge).
            std::vector<TopoDS_Edge> flatEdges;
            for (const TopoDS_Shape &t : tools)
                flatEdges.push_back(TopoDS::Edge(t));
            // Each flat edge's curve, located, in stretches (NearestOnCurves), and how loose the model is there.
            const auto located = [](const TopoDS_Edge &e, double &f, double &l) {
                TopLoc_Location loc;
                Handle(Geom_Curve) c = BRep_Tool::Curve(e, loc, f, l);
                if (!c.IsNull() && !loc.IsIdentity())
                    c = Handle(Geom_Curve)::DownCast(c->Transformed(loc.Transformation()));
                return c;
            };
            NearestOnCurves flatNear;
            std::vector<double> flatLoose;
            double widest = kOutlineReach;
            for (const auto &[shape, loose] : looseOf)
                widest = std::max(widest, loose);
            for (const TopoDS_Edge &e : flatEdges) {
                double f = 0, l = 0;
                const Handle(Geom_Curve) c = located(e, f, l);
                flatNear.add(c, f, l);
                const auto loose = looseOf.find(e.TShape().get());
                flatLoose.push_back(loose == looseOf.end() ? 0.0 : loose->second);
            }
            flatNear.ready(widest);
            const auto distanceToEdges = [&](const gp_Pnt &p, double reachAt) {
                double best = std::numeric_limits<double>::max();
                flatNear.near(p, true, [&](std::size_t k, const NearestOnCurves::Foot &foot) {
                    if (foot.d <= std::max(reachAt, flatLoose[k]))
                        best = std::min(best, foot.d);
                });
                return best;
            };
            {
                std::vector<TopoDS_Edge> real;
                for (const TopoDS_Edge &o : outlineEdges) {
                    const BRepAdaptor_Curve c(o);
                    bool along = true;
                    for (int k = 0; k <= 32 && along; ++k)
                        along = distanceToEdges(c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * k / 32), kOutlineReach)
                                < std::numeric_limits<double>::max();
                    if (!along)
                        real.push_back(o);
                }
                outlineEdges = real;
            }
            stage("outlines along edges dropped");
            traceOutlines("kept");
            // HLR works a curved face's outline out numerically and hands it back as a spline, a hair off the
            // true one: on the torus's inner rim seen from above (r 16) 0.0015 mm inside it, more than the side
            // test's step (kSideStep), so the rim read as having no shadow either side and was dropped (a chord
            // closed the gap). Where the outline has an exact form it is used instead (2026-11-27): a cylinder's
            // or cone's two side lines, a sphere's rim circle, a torus seen down its axis (its two rims) or from
            // square to it (two side lines and two end circles). HLR's outline then only says which stretch of
            // that curve is wanted: the exact curve is drawn over it and a little past each end (kSnapPast), and
            // where it crosses the face's edges cuts it exactly; the bit past the end has no shadow on one side
            // only and goes. Outlines with no exact form (a torus seen at a slant, a free-form face) stay HLR's.
            std::vector<TopoDS_Edge> exactEdges;
            {
                constexpr double kSnapNear = 0.01;    // an HLR outline this close to an exact one all along is that one (mm)
                constexpr double kSnapPast = 0.02;    // drawn this far past HLR's ends (mm)
                struct Exact { bool circle = false; gp_Pnt2d p; gp_Dir2d d; double lo = -1e100, hi = 1e100; double r = 0;
                               std::vector<std::pair<double, double>> spans; };
                std::vector<Exact> exact;
                const gp_Vec Z(0, 0, 1);
                const auto flat2 = [](const gp_Pnt &q) { return gp_Pnt2d(q.X(), q.Y()); };
                const auto line = [&](const gp_Pnt &q, const gp_Vec &d, double lo = -1e100, double hi = 1e100) {
                    if (std::hypot(d.X(), d.Y()) < 1e-9)
                        return;
                    Exact x;
                    x.p = flat2(q);
                    x.d = gp_Dir2d(d.X(), d.Y());
                    x.lo = lo;
                    x.hi = hi;
                    exact.push_back(x);
                };
                const auto circle = [&](const gp_Pnt &c, double r) {
                    Exact x;
                    x.circle = true;
                    x.p = flat2(c);
                    x.r = r;
                    exact.push_back(x);
                };
                for (TopExp_Explorer f(folding, TopAbs_FACE); f.More(); f.Next()) {
                    const BRepAdaptor_Surface sf(TopoDS::Face(f.Current()));
                    switch (sf.GetType()) {
                    case GeomAbs_Cylinder: {
                        const gp_Cylinder k = sf.Cylinder();
                        const gp_Vec d(k.Axis().Direction());
                        gp_Vec w = d.Crossed(Z);
                        if (w.Magnitude() < 1e-9)
                            break;
                        w.Normalize();
                        for (const double side : {1.0, -1.0})
                            line(k.Location().Translated(w * side * k.Radius()), d);
                        break;
                    }
                    case GeomAbs_Cone: {
                        // Its side lines through the tip, where the surface turns side on: the line out from the tip
                        // g = cos a d + sin a p (p across the axis) with p.Z = tan a d.Z.
                        const gp_Cone k = sf.Cone();
                        const gp_Vec d(k.Axis().Direction());
                        const double a = k.SemiAngle(), dz = d.Z();
                        gp_Vec across = Z - d * dz;
                        if (across.Magnitude() < 1e-9)
                            break;
                        const double t = std::tan(a) * dz / across.Magnitude();
                        if (std::abs(t) > 1)
                            break;
                        across.Normalize();
                        const gp_Vec other = d.Crossed(across);
                        for (const double side : {1.0, -1.0}) {
                            const gp_Vec p = across * t + other * (side * std::sqrt(std::max(0.0, 1 - t * t)));
                            line(k.Apex(), d * std::cos(a) + p * std::sin(a));
                        }
                        break;
                    }
                    case GeomAbs_Sphere:
                        circle(sf.Sphere().Location(), sf.Sphere().Radius());
                        break;
                    case GeomAbs_Torus: {
                        const gp_Torus k = sf.Torus();
                        const gp_Vec d(k.Axis().Direction());
                        const gp_Pnt c = k.Location();
                        const double R = k.MajorRadius(), r = k.MinorRadius();
                        if (std::abs(d.Z()) > 1 - 1e-12) {
                            circle(c, R + r);
                            if (R - r > 1e-9)
                                circle(c, R - r);
                        } else if (std::abs(d.Z()) < 1e-12) {
                            gp_Vec e = d.Crossed(Z);
                            e.Normalize();
                            for (const double side : {1.0, -1.0}) {
                                circle(c.Translated(e * side * R), r);
                                line(c.Translated(d * side * r), e, -R, R);
                            }
                        }
                        break;
                    }
                    default:
                        break;
                    }
                }
                // Where along an exact outline a point is (a line: from p; a circle: its angle) and how far off it.
                const auto onExact = [](const Exact &x, const gp_Pnt2d &q, double &at) {
                    const gp_Vec2d v(x.p, q);
                    if (x.circle) {
                        at = std::atan2(v.Y(), v.X());
                        return std::abs(v.Magnitude() - x.r);
                    }
                    at = v.Dot(gp_Vec2d(x.d));
                    const double beyond = std::max({0.0, x.lo - at, at - x.hi});
                    return std::hypot(v.Crossed(gp_Vec2d(x.d)), beyond);
                };
                std::vector<TopoDS_Edge> left;
                for (const TopoDS_Edge &o : outlineEdges) {
                    const BRepAdaptor_Curve c(o);
                    const double f = c.FirstParameter(), l = c.LastParameter();
                    constexpr int kLooks = 64;
                    std::vector<gp_Pnt2d> pts;
                    for (int k = 0; k <= kLooks; ++k)
                        pts.push_back(flat2(c.Value(f + (l - f) * k / kLooks)));
                    Exact *best = nullptr;
                    double bestOff = kSnapNear;
                    for (Exact &x : exact) {
                        double worst = 0, at = 0;
                        for (const gp_Pnt2d &q : pts)
                            worst = std::max(worst, onExact(x, q, at));
                        if (worst <= bestOff) {
                            bestOff = worst;
                            best = &x;
                        }
                    }
                    if (!best) {
                        left.push_back(o);
                        continue;
                    }
                    // The stretch HLR's outline covers, along the exact one, and a little past each end.
                    std::vector<double> ats;
                    for (const gp_Pnt2d &q : pts) {
                        double at = 0;
                        onExact(*best, q, at);
                        if (best->circle && !ats.empty())   // unwrapped, step by step
                            at = ats.back() + std::remainder(at - ats.back(), 2 * M_PI);
                        ats.push_back(at);
                    }
                    double lo = *std::min_element(ats.begin(), ats.end()), hi = *std::max_element(ats.begin(), ats.end());
                    const double past = best->circle ? kSnapPast / best->r : kSnapPast;
                    lo -= past;
                    hi += past;
                    if (best->circle && pts.front().Distance(pts.back()) <= kExactJoin && hi - lo > M_PI)
                        lo = 0, hi = 2 * M_PI;      // HLR's outline went right round
                    if (!best->circle) {
                        lo = std::max(lo, best->lo);
                        hi = std::min(hi, best->hi);
                    }
                    best->spans.push_back({lo, hi});
                    if (tracing)
                        fprintf(stderr, "heavy:   outline exact: %s, HLR's %.3g mm off it, %.6f .. %.6f\n", best->circle ? "circle" : "line", bestOff, lo, hi);
                }
                outlineEdges = std::move(left);
                // Each exact outline's stretches joined where they overlap, one edge each.
                for (Exact &x : exact) {
                    if (x.spans.empty())
                        continue;
                    if (x.circle)
                        for (auto &[lo, hi] : x.spans) {
                            const double shift = 2 * M_PI * std::floor(lo / (2 * M_PI));
                            lo -= shift;
                            hi -= shift;
                        }
                    std::sort(x.spans.begin(), x.spans.end());
                    std::vector<std::pair<double, double>> joined;
                    for (const auto &sp : x.spans)
                        if (!joined.empty() && sp.first <= joined.back().second)
                            joined.back().second = std::max(joined.back().second, sp.second);
                        else
                            joined.push_back(sp);
                    if (x.circle && joined.size() > 1 && joined.back().second >= joined.front().first + 2 * M_PI) {
                        joined.front().second = std::max(joined.front().second + 2 * M_PI, joined.back().second);
                        joined.front().first = joined.back().first;      // the last runs on round into the first
                        joined.pop_back();
                        if (joined.front().second - joined.front().first > 2 * M_PI)
                            joined.front().first -= 2 * M_PI;
                    }
                    for (const auto &[lo, hi] : joined) {
                        if (x.circle) {
                            const gp_Circ k(gp_Ax2(gp_Pnt(x.p.X(), x.p.Y(), 0), gp::DZ(), gp::DX()), x.r);
                            exactEdges.push_back(hi - lo >= 2 * M_PI ? BRepBuilderAPI_MakeEdge(k).Edge() : BRepBuilderAPI_MakeEdge(k, lo, hi).Edge());
                        } else {
                            const gp_Lin k(gp_Pnt(x.p.X(), x.p.Y(), 0), gp_Dir(x.d.X(), x.d.Y(), 0));
                            exactEdges.push_back(BRepBuilderAPI_MakeEdge(k, lo, hi).Edge());
                        }
                    }
                }
            }
            stage("outlines made exact");
            // An outline ends where its face does, worked out on the face's surface; the edge there can be off
            // that by a hair (a few 1e-7), or on a loose model by as much as the model says it is loose
            // (its edge's tolerance). Its end is bridged to the nearest point of the flat edges within
            // that, so the shadow's rim has no gap there.
            // The outlines too, in stretches, to look at quickly (NearestOnCurves).
            NearestOnCurves outlineNear;
            for (const TopoDS_Edge &o : outlineEdges) {
                double f = 0, l = 0;
                const Handle(Geom_Curve) c = located(o, f, l);
                outlineNear.add(c, f, l);
            }
            outlineNear.ready(widest);
            for (std::size_t n = 0; n < outlineEdges.size(); ++n) {
                const TopoDS_Edge &o = outlineEdges[n];
                TopoDS_Vertex ends[2];
                TopExp::Vertices(o, ends[0], ends[1]);
                for (const TopoDS_Vertex &v : ends) {
                    if (v.IsNull())
                        continue;
                    const gp_Pnt p = BRep_Tool::Pnt(v);
                    double best = std::numeric_limits<double>::max();
                    bool found = false;
                    const auto consider = [&](const NearestOnCurves::Foot &foot, double loose) {
                        if (foot.d < best && foot.d <= std::max(kOutlineReach, loose))
                            best = foot.d, found = true;
                    };
                    flatNear.near(p, true, [&](std::size_t k, const NearestOnCurves::Foot &foot) {
                        if (!flatEdges[k].IsSame(o))
                            consider(foot, flatLoose[k]);
                    });
                    outlineNear.near(p, true, [&](std::size_t k, const NearestOnCurves::Foot &foot) {
                        if (k != n) {
                            const auto loose = looseOf.find(outlineEdges[k].TShape().get());
                            consider(foot, loose == looseOf.end() ? 0.0 : loose->second);
                        }
                    });
                    // Joined the way corners are: the end's tolerance takes the gap in.
                    if (found && best > BRep_Tool::Tolerance(v))
                        build.UpdateVertex(v, best * 1.001 + 1e-9);
                }
            }
            for (const TopoDS_Edge &o : outlineEdges)
                add(o);
            {
                const double was = looseNow;
                looseNow = Precision::Confusion();
                for (const TopoDS_Edge &o : exactEdges)
                    add(o);
                looseNow = was;
            }

        }
        stage("curved faces' outlines");
        if (tools.IsEmpty() || box.IsVoid()) {
            why = "the model throws nothing on this sketch";
            return false;
        }

        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);

        // Only edges that can be on the outline go on: those that come within reach of the shadow the
        // drawn triangles throw, which is never farther from the true one than the triangles stray from
        // the true surface. The rest lie well inside it and only make the cutting slow (a thread's
        // turns all on one circle). What is kept is still each exact edge, whole.
        std::vector<std::vector<projection::Flat>> rough;
        double reachOut = 0;
        double stray = 0;   // how far the drawn triangles stray from the true surfaces (mm)
        std::map<std::pair<long long, long long>, std::vector<std::pair<projection::Flat, projection::Flat>>> grid;
        const auto key = [&](double x, double y) { return std::pair{(long long)std::floor(x / reachOut), (long long)std::floor(y / reachOut)}; };
        const auto near = [&](const gp_Pnt &p) {
            const auto [gx, gy] = key(p.X(), p.Y());
            for (long long dx = -1; dx <= 1; ++dx)
                for (long long dy = -1; dy <= 1; ++dy) {
                    const auto it = grid.find({gx + dx, gy + dy});
                    if (it == grid.end())
                        continue;
                    for (const auto &[a, b] : it->second) {
                        const double ux = b.u - a.u, uy = b.v - a.v, L = ux * ux + uy * uy;
                        const double s = L > 0 ? std::clamp(((p.X() - a.u) * ux + (p.Y() - a.v) * uy) / L, 0.0, 1.0) : 0;
                        if (std::hypot(a.u + ux * s - p.X(), a.v + uy * s - p.Y()) <= reachOut)
                            return true;
                    }
                }
            return false;
        };
        // Inside the drawn shadow (even-odd over its outlines)?
        const auto insideRough = [&](const gp_Pnt &p) {
            bool in = false;
            for (const auto &loop : rough)
                for (std::size_t i = 0, j = loop.size() - 1; i < loop.size(); j = i++)
                    if ((loop[i].v > p.Y()) != (loop[j].v > p.Y())
                        && p.X() < loop[i].u + (p.Y() - loop[i].v) * (loop[j].u - loop[i].u) / (loop[j].v - loop[i].v))
                        in = !in;
            return in;
        };
        {
            std::vector<std::array<projection::Flat, 3>> drawn;
            stray = std::clamp(std::hypot(std::hypot(x1 - x0, y1 - y0), z1 - z0) / 50000, 0.01, 0.5);
            bool meshed = false;
            // A closed body (each edge between two faces, or a seam twice in one) casts the same shadow from just
            // its triangles that face one way: a line through its shadow goes in through one and out through one
            // facing the other way. From above a thread's 30 turns lie over each other and joining them all was most
            // of the time (2026-12-07: 2.2 s of 3.1 s, top of a spool screw); this joins half. Facing is the
            // triangle's turn laid flat, its face's way round; which half doesn't matter, so a mirrored view is fine.
            bool closed = true;
            {
                std::unordered_map<const TopoDS_TShape *, int> uses;
                for (TopExp_Explorer f(all, TopAbs_FACE); f.More(); f.Next())
                    for (TopExp_Explorer e(f.Current(), TopAbs_EDGE); e.More(); e.Next())
                        if (!BRep_Tool::Degenerated(TopoDS::Edge(e.Current())))
                            ++uses[e.Current().TShape().get()];
                for (const auto &[edge, n] : uses)
                    if (n != 2) { closed = false; break; }
            }
            for (TopExp_Explorer f(all, TopAbs_FACE); f.More(); f.Next()) {
                TopLoc_Location loc;
                Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), loc);
                if (tri.IsNull() && !meshed) {
                    // Delabella, on every core, inside each face as close as on its edges (2026-12-07: OpenCascade's
                    // own mesher took 5.6 s and 712 MB on a 52 mm threaded spool screw, strayed 0.054 mm; this 2.3 s,
                    // 94 MB, 0.043 mm). Each face's triangles say how far they really stray, and the reach below
                    // takes that, so the shadow is as safe as before. A face Delabella leaves bare (it does, quietly,
                    // as meshShape says) gets OpenCascade's own: a bare face would leave a hole in the shadow.
                    IMeshTools_Parameters mesher;
                    mesher.Deflection = stray;
                    mesher.Angle = 0.5;
                    mesher.DeflectionInterior = stray;
                    mesher.MinSize = stray;
                    mesher.InParallel = true;
                    mesher.MeshAlgo = IMeshTools_MeshAlgoType_Delabella;
                    BRepMesh_IncrementalMesh(all, mesher);
                    for (TopExp_Explorer g(all, TopAbs_FACE); g.More(); g.Next()) {
                        TopLoc_Location at;
                        if (BRep_Tool::Triangulation(TopoDS::Face(g.Current()), at).IsNull())
                            BRepMesh_IncrementalMesh(g.Current(), stray, false, 0.5, false);
                    }
                    meshed = true;
                    tri = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), loc);
                }
                if (tri.IsNull())
                    continue;
                stray = std::max(stray, tri->Deflection());
                const gp_Trsf place = loc.Transformation();
                const bool reversed = f.Current().Orientation() == TopAbs_REVERSED;
                for (int k = 1; k <= tri->NbTriangles(); ++k) {
                    int a, b, c;
                    tri->Triangle(k).Get(a, b, c);
                    const gp_Pnt pa = tri->Node(a).Transformed(place), pb = tri->Node(b).Transformed(place), pc = tri->Node(c).Transformed(place);
                    if (closed && ((pb.X() - pa.X()) * (pc.Y() - pa.Y()) - (pb.Y() - pa.Y()) * (pc.X() - pa.X()) < 0) != reversed)
                        continue;
                    drawn.push_back({projection::Flat{pa.X(), pa.Y()}, projection::Flat{pb.X(), pb.Y()}, projection::Flat{pc.X(), pc.Y()}});
                }
            }
            stage("  triangles");
            rough = projection::covering(drawn, 1e-6);
            stage("  drawn shadow");
            reachOut = 3 * stray + 1e-4;
            if (!rough.empty()) {
                for (const auto &loop : rough)
                    for (std::size_t i = 0; i < loop.size(); ++i) {
                        const projection::Flat &a = loop[i], &b = loop[(i + 1) % loop.size()];
                        const double l = std::hypot(b.u - a.u, b.v - a.v);
                        const int steps = std::max(1, int(std::ceil(l / reachOut)));
                        std::set<std::pair<long long, long long>> cellsOn;
                        for (int k = 0; k <= steps; ++k)
                            cellsOn.insert(key(a.u + (b.u - a.u) * k / steps, a.v + (b.v - a.v) * k / steps));
                        for (const auto &c : cellsOn)
                            grid[c].push_back({a, b});
                    }
                TopTools_ListOfShape onOutline;
                for (const TopoDS_Shape &e : tools) {
                    const BRepAdaptor_Curve c(TopoDS::Edge(e));
                    const double f = c.FirstParameter(), l = c.LastParameter();
                    double length = 0;
                    gp_Pnt last = c.Value(f);
                    for (int k = 1; k <= 64; ++k) {
                        const gp_Pnt p = c.Value(f + (l - f) * k / 64);
                        length += p.Distance(last);
                        last = p;
                    }
                    const int steps = std::clamp(int(std::ceil(length * 1.5 / (reachOut / 2))) + 1, 2, 400000);
                    bool keep = false;
                    for (int k = 0; k <= steps && !keep; ++k)
                        keep = near(c.Value(f + (l - f) * k / steps));
                    if (keep)
                        onOutline.Append(e);
                }
                tools = onOutline;
            }
        }
        stage("edges near the outline");

        // 3. Each flat edge cut where another crosses it, touches it, or ends on it (within how loose
        //    the model is there), into pieces that have the same shadow along their whole length.
        struct Flat {
            TopoDS_Edge edge;
            Handle(Geom_Curve) curve;      // located, in the sketch plane (z 0)
            Handle(Geom2d_Curve) flat;     // the same, as a 2D curve
            double f = 0, l = 0;
            double loose = Precision::Confusion();
            Bnd_Box box;
            std::vector<double> cuts;
        };
        std::vector<Flat> flats;
        for (const TopoDS_Shape &t : tools) {
            Flat x;
            x.edge = TopoDS::Edge(t);
            TopLoc_Location loc;
            x.curve = BRep_Tool::Curve(x.edge, loc, x.f, x.l);
            if (x.curve.IsNull() || x.l - x.f <= 0)
                continue;
            if (!loc.IsIdentity())
                x.curve = Handle(Geom_Curve)::DownCast(x.curve->Transformed(loc.Transformation()));
            x.flat = GeomAPI::To2d(x.curve, gp_Pln(gp::XOY()));
            if (x.flat.IsNull())
                continue;
            const auto loose = looseOf.find(x.edge.TShape().get());
            x.loose = loose == looseOf.end() ? Precision::Confusion() : std::max(loose->second, Precision::Confusion());
            BRepBndLib::Add(x.edge, x.box, Standard_False);
            x.box.Enlarge(x.loose);
            x.cuts = {x.f, x.l};
            // A curve seen nearly end on can fold back on itself, laid flat (out, and back over itself):
            // the shadow changes sides there, so a fold cuts it too. Found where the flat tangent turns
            // back between two neighbouring samples, then exactly where its speed is least between them.
            {
                const Geom2dAdaptor_Curve along(x.flat, x.f, x.l);
                const GeomAbs_CurveType type = along.GetType();
                if (type != GeomAbs_Line && type != GeomAbs_Circle && type != GeomAbs_Ellipse) {
                    std::vector<double> stretch{x.f};
                    const int nb = along.NbIntervals(GeomAbs_C2);
                    if (nb > 1) {
                        TColStd_Array1OfReal at(1, nb + 1);
                        along.Intervals(at, GeomAbs_C2);
                        for (int i = 2; i <= nb; ++i)
                            if (at(i) > stretch.back() && at(i) < x.l) stretch.push_back(at(i));
                    }
                    stretch.push_back(x.l);
                    const auto speed2 = [&](double t) { gp_Pnt2d p; gp_Vec2d d; x.flat->D1(t, p, d); return d.SquareMagnitude(); };
                    for (std::size_t k = 0; k + 1 < stretch.size(); ++k) {
                        constexpr int kSteps = 32;
                        gp_Vec2d last;
                        double lastT = stretch[k];
                        for (int i = 0; i <= kSteps; ++i) {
                            const double t = stretch[k] + (stretch[k + 1] - stretch[k]) * i / kSteps;
                            gp_Pnt2d p;
                            gp_Vec2d d;
                            x.flat->D1(t, p, d);
                            if (i > 0 && last.Dot(d) < 0) {
                                double a = lastT, b = t;            // least speed between: golden section
                                const double g = (std::sqrt(5.0) - 1) / 2;
                                for (int it = 0; it < 100 && b - a > 1e-15 * std::max(1.0, std::abs(a)); ++it) {
                                    const double c = b - g * (b - a), e = a + g * (b - a);
                                    if (speed2(c) < speed2(e)) b = e; else a = c;
                                }
                                x.cuts.push_back((a + b) / 2);
                            }
                            last = d;
                            lastT = t;
                        }
                    }
                }
            }
            flats.push_back(std::move(x));
        }
        long crossings = 0;
        std::set<std::pair<std::size_t, std::size_t>> along;   // edges that lie along each other somewhere
        {
            // Every pair whose boxes meet, worked out side by side (each pair on its own; a thread's flanks
            // laid flat cross hundreds of times), then taken in, in order.
            // A long spline (a thread's flank, thousands of poles) goes in stretches of 16 knot spans, each
            // with its own box, so only stretches that come near each other are worked on.
            struct Stretch {
                std::size_t edge = 0;
                double t0 = 0, t1 = 0;
                Bnd_Box2d box;
            };
            std::vector<std::vector<Stretch>> stretches(flats.size());
            for (std::size_t i = 0; i < flats.size(); ++i) {
                const Flat &F = flats[i];
                std::vector<double> at{F.f};
                if (const Handle(Geom2d_BSplineCurve) b = Handle(Geom2d_BSplineCurve)::DownCast(F.flat); !b.IsNull() && b->NbKnots() > 32)
                    for (int k = 1; k <= b->NbKnots(); k += 16)
                        if (b->Knot(k) > at.back() && b->Knot(k) < F.l)
                            at.push_back(b->Knot(k));
                at.push_back(F.l);
                for (std::size_t k = 0; k + 1 < at.size(); ++k) {
                    Stretch st;
                    st.edge = i;
                    st.t0 = at[k];
                    st.t1 = at[k + 1];
                    BndLib_Add2dCurve::Add(Geom2dAdaptor_Curve(F.flat, st.t0, st.t1), 0.0, st.box);
                    st.box.Enlarge(2 * Precision::Confusion());
                    stretches[i].push_back(st);
                }
            }
            struct Meeting {
                std::size_t i = 0, j = 0;
                double ti0 = 0, ti1 = 0, tj0 = 0, tj1 = 0;
                std::vector<std::pair<double, double>> points;  // parameters on i and on j
                bool alongside = false;
            };
            std::vector<Meeting> pairs;
            for (std::size_t i = 0; i < flats.size(); ++i)
                for (std::size_t j = i + 1; j < flats.size(); ++j) {
                    if (flats[i].box.IsOut(flats[j].box))
                        continue;
                    for (const Stretch &si : stretches[i])
                        for (const Stretch &sj : stretches[j])
                            if (!si.box.IsOut(sj.box))
                                pairs.push_back({i, j, si.t0, si.t1, sj.t0, sj.t1, {}, false});
                }
            OSD_Parallel::For(0, int(pairs.size()), [&](int k) {
                Meeting &w = pairs[std::size_t(k)];
                const Flat &A = flats[w.i], &B = flats[w.j];
                const Handle(Geom2d_TrimmedCurve) ta = new Geom2d_TrimmedCurve(A.flat, w.ti0, w.ti1);
                const Handle(Geom2d_TrimmedCurve) tb = new Geom2d_TrimmedCurve(B.flat, w.tj0, w.tj1);
                Geom2dAPI_InterCurveCurve meet(ta, tb, Precision::Confusion());
                const Geom2dInt_GInter &found = meet.Intersector();
                if (!found.IsDone())
                    return;
                for (int n = 1; n <= found.NbPoints(); ++n)
                    w.points.push_back({found.Point(n).ParamOnFirst(), found.Point(n).ParamOnSecond()});
                w.alongside = found.NbSegments() > 0;
                for (int n = 1; n <= found.NbSegments(); ++n) {
                    const IntRes2d_IntersectionSegment &seg = found.Segment(n);
                    for (const IntRes2d_IntersectionPoint *pt : {seg.HasFirstPoint() ? &seg.FirstPoint() : nullptr, seg.HasLastPoint() ? &seg.LastPoint() : nullptr})
                        if (pt)
                            w.points.push_back({pt->ParamOnFirst(), pt->ParamOnSecond()});
                }
            });
            for (const Meeting &w : pairs) {
                for (const auto &[ti, tj] : w.points) {
                    flats[w.i].cuts.push_back(ti);
                    flats[w.j].cuts.push_back(tj);
                }
                crossings += long(w.points.size());
                if (w.alongside) {
                    along.insert({w.i, w.j});
                    along.insert({w.j, w.i});
                }
            }
        }
        stage("  crossings");
        // An end of one edge on (or, on a loose model, within its looseness of) another: cut there too. Each
        // edge's nearest point found on just its stretches near the end (NearestOnCurves: a thread's flanks laid
        // flat were looked at whole, for every end).
        NearestOnCurves flatsNear;
        double loosest = Precision::Confusion();
        for (const Flat &x : flats) {
            flatsNear.add(x.curve, x.f, x.l);
            loosest = std::max(loosest, x.loose);
        }
        flatsNear.ready(loosest);
        for (std::size_t i = 0; i < flats.size(); ++i)
            for (const double t : {flats[i].f, flats[i].l}) {
                const gp_Pnt p = flats[i].curve->Value(t);
                flatsNear.near(p, false, [&](std::size_t j, const NearestOnCurves::Foot &foot) {
                    Flat &B = flats[j];
                    if (j == i || B.box.IsOut(p))
                        return;
                    if (foot.d <= std::max(flats[i].loose, B.loose)) {
                        B.cuts.push_back(foot.t);
                        along.insert({i, j});
                        along.insert({j, i});
                    }
                });
            }
        stage("  ends on edges");
        // Edges lying on each other (a row of circles seen edge on, all on one line) must be cut at the same
        // places, or their pieces overlap without matching and none can stand for the other: every cut of
        // one edge (where something crossed or ended on it) also cuts each other edge it lies along, within
        // how loose the model is there. (Edges that only cross already share that cut.)
        {
            std::vector<std::vector<double>> was(flats.size());
            for (std::size_t i = 0; i < flats.size(); ++i)
                was[i] = flats[i].cuts;
            for (const auto &[i, j] : along)
                for (const double t : was[i]) {
                    const gp_Pnt p = flats[i].curve->Value(t);
                    {
                        Flat &B = flats[j];
                        if (B.box.IsOut(p))
                            continue;
                        const double reach = std::max(flats[i].loose, B.loose);
                        const NearestOnCurves::Foot foot = flatsNear.nearestOn(j, p, reach, false);
                        if (foot.d <= reach)
                            B.cuts.push_back(foot.t);
                    }
                }
        }
        stage("edges cut where they meet");

        // 4. Which pieces are outline: a line straight through a point just to each side of the piece's
        //    middle meets the model on one side only. The point is clear of the model's looseness there,
        //    so the side is the side, and the model is asked with no tolerance at its faces' boundaries.
        struct FaceTest {
            TopoDS_Face face;
            Bnd_Box box;
            Handle(Geom_Surface) surface;   // untrimmed, in the face's place
            bool plane = false;
            bool upright = false;           // stands straight up: seen edge on, covers nothing
            gp_Pln pln;
            std::shared_ptr<FaceInside> inside;   // made when first asked
            // A free-form face's drawn triangles, flat, each with its corners' (u, v), by grid cell: where a
            // line straight down can meet the surface (a true point is within `stray` of a triangle).
            struct Tri { gp_Pnt2d p[3]; gp_Pnt2d uv[3]; };
            std::vector<Tri> tris;
            std::map<std::pair<long long, long long>, std::vector<int>> cells;
            double cell = 0;
        };
        std::vector<FaceTest> faceTests;
        for (TopExp_Explorer f(all, TopAbs_FACE); f.More(); f.Next()) {
            FaceTest t;
            t.face = TopoDS::Face(f.Current());
            // From the exact surfaces: a box from the drawn triangles is smaller wherever their chords cut
            // inside a curved edge, and would hide the face from points just inside that edge.
            BRepBndLib::Add(t.face, t.box, Standard_False);
            t.box.Enlarge(Precision::Confusion());
            {
                TopLoc_Location at;
                const Handle(Geom_Surface) own = BRep_Tool::Surface(t.face, at);
                t.surface = Handle(Geom_Surface)::DownCast(own->Transformed(at.Transformation()));
                const GeomAdaptor_Surface kind(t.surface);
                if (kind.GetType() == GeomAbs_Plane) {
                    t.plane = true;
                    t.pln = kind.Plane();
                }
                // A wall swept straight up (a round one, or any profile drawn up) is only a curve from
                // above, like a flat face seen edge on. A line straight down runs along it rather than
                // through it, which also makes meeting it slow to work out.
                const auto up = [](const gp_Dir &d) { return std::abs(d.Z()) > 1 - 1e-12; };
                if (kind.GetType() == GeomAbs_Cylinder)
                    t.upright = up(kind.Cylinder().Axis().Direction());
                else if (kind.GetType() == GeomAbs_SurfaceOfExtrusion)
                    t.upright = up(kind.Direction());
            }
            {
                TopLoc_Location at;
                const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(t.face, at);
                if (!t.plane && !t.upright && !tri.IsNull() && tri->HasUVNodes() && tri->NbTriangles() > 0) {
                    const gp_Trsf place = at.Transformation();
                    const double w = std::sqrt(t.box.SquareExtent());
                    t.cell = std::max(4 * stray, w / std::sqrt(double(tri->NbTriangles())));
                    for (int k = 1; k <= tri->NbTriangles(); ++k) {
                        int n[3];
                        tri->Triangle(k).Get(n[0], n[1], n[2]);
                        FaceTest::Tri one;
                        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
                        for (int c = 0; c < 3; ++c) {
                            const gp_Pnt q = tri->Node(n[c]).Transformed(place);
                            one.p[c] = gp_Pnt2d(q.X(), q.Y());
                            one.uv[c] = tri->UVNode(n[c]);
                            lo[0] = std::min(lo[0], q.X()), lo[1] = std::min(lo[1], q.Y());
                            hi[0] = std::max(hi[0], q.X()), hi[1] = std::max(hi[1], q.Y());
                        }
                        t.tris.push_back(one);
                        const double r = 2 * stray;
                        for (long long gx = (long long)std::floor((lo[0] - r) / t.cell); gx <= (long long)std::floor((hi[0] + r) / t.cell); ++gx)
                            for (long long gy = (long long)std::floor((lo[1] - r) / t.cell); gy <= (long long)std::floor((hi[1] + r) / t.cell); ++gy)
                                t.cells[{gx, gy}].push_back(int(t.tris.size()) - 1);
                    }
                }
            }
            faceTests.push_back(std::move(t));
        }
        // Where a line straight down through m meets a free-form face, from its drawn triangles: each
        // triangle within reach gives a start, and Newton's method on the surface's own (x, y) finds the
        // exact point from it. False when a start doesn't settle (then the general intersection answers).
        const auto quickHits = [&](const FaceTest &t, const gp_Pnt &m, std::vector<std::pair<double, double>> &hits) {
            hits.clear();
            const auto it = t.cells.find({(long long)std::floor(m.X() / t.cell), (long long)std::floor(m.Y() / t.cell)});
            if (it == t.cells.end())
                return true;   // no triangle within reach: the line misses the face
            const gp_Pnt2d at(m.X(), m.Y());
            const double reach = 2 * stray;
            double u0, u1, v0, v1;
            t.surface->Bounds(u0, u1, v0, v1);
            for (const int k : it->second) {
                const FaceTest::Tri &tr = t.tris[std::size_t(k)];
                // The triangle's nearest point to m, as weights of its corners (inside it, or on its nearest side).
                const gp_XY a = tr.p[0].XY(), e1 = tr.p[1].XY() - a, e2 = tr.p[2].XY() - a, d = at.XY() - a;
                const double det = e1.X() * e2.Y() - e1.Y() * e2.X();
                double b1 = (d.X() * e2.Y() - d.Y() * e2.X()) / det, b2 = (e1.X() * d.Y() - e1.Y() * d.X()) / det;
                if (!(std::abs(det) > 1e-300 && b1 >= 0 && b2 >= 0 && b1 + b2 <= 1)) {
                    double best = 1e300;
                    const gp_XY c[3] = {a, tr.p[1].XY(), tr.p[2].XY()};
                    const double w[3][2] = {{0, 0}, {1, 0}, {0, 1}};
                    for (int s0 = 0; s0 < 3; ++s0) {
                        const int s1 = (s0 + 1) % 3;
                        const gp_XY side = c[s1] - c[s0];
                        const double l2 = side.SquareModulus();
                        const double f = l2 > 0 ? std::clamp((at.XY() - c[s0]).Dot(side) / l2, 0.0, 1.0) : 0;
                        const double gap = (c[s0] + side * f - at.XY()).Modulus();
                        if (gap < best) {
                            best = gap;
                            b1 = w[s0][0] + (w[s1][0] - w[s0][0]) * f;
                            b2 = w[s0][1] + (w[s1][1] - w[s0][1]) * f;
                        }
                    }
                    if (best > reach)
                        continue;
                }
                double u = tr.uv[0].X() + (tr.uv[1].X() - tr.uv[0].X()) * b1 + (tr.uv[2].X() - tr.uv[0].X()) * b2;
                double v = tr.uv[0].Y() + (tr.uv[1].Y() - tr.uv[0].Y()) * b1 + (tr.uv[2].Y() - tr.uv[0].Y()) * b2;
                // Newton's step, halved until it brings the point closer: where it can't (beyond a fold, or
                // past the surface's own edge) the line passes the surface by the distance left.
                const auto off = [&](double uu, double vv) {
                    const gp_Pnt p = t.surface->Value(uu, vv);
                    return std::hypot(p.X() - m.X(), p.Y() - m.Y());
                };
                bool settled = false, stuck = false;
                double gap = off(u, v);
                for (int step = 0; step < 40 && !settled && !stuck; ++step) {
                    gp_Pnt p;
                    gp_Vec du, dv;
                    t.surface->D1(u, v, p, du, dv);
                    const double fx = p.X() - m.X(), fy = p.Y() - m.Y();
                    const double j = du.X() * dv.Y() - du.Y() * dv.X();
                    if (std::abs(j) < 1e-300) {
                        stuck = true;
                        break;
                    }
                    const double su = -(fx * dv.Y() - fy * dv.X()) / j, sv = -(du.X() * fy - du.Y() * fx) / j;
                    stuck = true;
                    for (double k = 1; k > 1e-6; k /= 2) {
                        const double nu = t.surface->IsUPeriodic() ? u + k * su : std::clamp(u + k * su, u0, u1);
                        const double nv = t.surface->IsVPeriodic() ? v + k * sv : std::clamp(v + k * sv, v0, v1);
                        const double g = off(nu, nv);
                        if (g < gap) {
                            u = nu, v = nv, gap = g, stuck = false;
                            break;
                        }
                    }
                    settled = gap < 1e-9;
                }
                if (!settled && stuck && gap > 1e-6)
                    continue;   // the line misses the surface near this start
                if (!settled)
                    return false;   // no clean answer here: the exact intersection decides
                hits.push_back({u, v});
            }
            return true;
        };
        // Any face the line is inside answers, so the quick ones are asked first: flat faces, then the
        // simple round ones, the free-form ones (a thread's flanks) last.
        {
            const auto cost = [](const TopoDS_Face &f) {
                switch (BRepAdaptor_Surface(f, Standard_False).GetType()) {
                case GeomAbs_Plane: return 0;
                case GeomAbs_Cylinder: case GeomAbs_Cone: case GeomAbs_Sphere: case GeomAbs_Torus: return 1;
                default: return 2;
                }
            };
            std::stable_sort(faceTests.begin(), faceTests.end(), [&](const FaceTest &a, const FaceTest &b) { return cost(a.face) < cost(b.face); });
        }
        // 1: the model is there (inside a face); 0: not; -1: only on a face's boundary, can't tell.
        const auto meetsModel = [&](const gp_Pnt &m) {
            int on = 0;
            const gp_Lin line(m, gp::DZ());
            for (FaceTest &t : faceTests) {
                if (t.upright || t.box.IsOut(gp_Pnt(m.X(), m.Y(), t.box.CornerMin().Z())))
                    continue;
                // Where the line meets the face's whole surface, then whether that is inside the face,
                // judged on the face's own boundary curves (FaceInside).
                // Inside, not merely on its boundary: a side point a hair outside can read as on it.
                if (!t.inside)
                    t.inside = std::make_shared<FaceInside>(t.face);
                const auto judge = [&](double u, double v) { return (*t.inside)(u, v); };
                if (t.plane) {
                    const gp_Dir n = t.pln.Axis().Direction();
                    if (std::abs(n.Z()) < 1e-12)
                        continue;   // seen edge on: covers nothing
                    const double z = t.pln.Location().Z() - ((m.X() - t.pln.Location().X()) * n.X() + (m.Y() - t.pln.Location().Y()) * n.Y()) / n.Z();
                    double u, v;
                    ElSLib::Parameters(t.pln, gp_Pnt(m.X(), m.Y(), z), u, v);
                    const TopAbs_State st = judge(u, v);
                    if (st == TopAbs_IN)
                        return 1;
                    if (st == TopAbs_ON)
                        on = -1;
                    continue;
                }
                std::vector<std::pair<double, double>> quick;
                if (!t.tris.empty() && quickHits(t, m, quick)) {
                    for (const auto &[u, v] : quick) {
                        const TopAbs_State st = judge(u, v);
                        if (st == TopAbs_IN)
                            return 1;
                        if (st == TopAbs_ON)
                            on = -1;
                    }
                    continue;
                }
                GeomAPI_IntCS hits(new Geom_Line(line), t.surface);
                if (!hits.IsDone())
                    continue;
                for (int k = 1; k <= hits.NbPoints(); ++k) {
                    double u, v, w;
                    hits.Parameters(k, u, v, w);
                    const TopAbs_State st = judge(u, v);
                    if (st == TopAbs_IN)
                        return 1;
                    if (st == TopAbs_ON)
                        on = -1;
                }
            }
            return on;
        };
        const auto covered = [&](const gp_Pnt &m) { return !rough.empty() && !near(m) ? int(insideRough(m)) : meetsModel(m); };
        struct Bit {
            Run run;
            gp_Pnt2d from, to, middle;
            double loose = 0;
            Handle(Geom_Curve) curve;    // its flat curve, from ta to tb, travelled forward or back
            double ta = 0, tb = 0, tm = 0;  // tm: its middle along its length
            bool forward = true;
            double length = 0;           // about (through its middle)
        };
        std::vector<Bit> bits;
        int pieceCount = 0;
        // Each piece's two sides are looked at all at once, over every core (each look only reads the
        // model and its tables; the faces' inside tests are made first): the side test was most of
        // Project's time (owner, 2026-11-13: every step under 5 s). The pieces keep their order.
        for (FaceTest &t : faceTests)
            if (!t.upright && !t.inside)
                t.inside = std::make_shared<FaceInside>(t.face);
        struct Job { const Flat *x; double ta, tb, tm, side; bool whole; int way = 0; };   // way: 1 forward, 2 back, 0 none
        std::vector<Job> jobs;
        for (Flat &x : flats) {
            std::sort(x.cuts.begin(), x.cuts.end());
            std::vector<double> at;
            for (const double t : x.cuts) {
                const double c = std::clamp(t, x.f, x.l);
                // Two cuts closer than the edge's own looseness are one place where it meets something
                // (on a loose model a crossing comes twice, a hair apart): a piece between them would be
                // a crumb with no shape of its own.
                // (Judged by the curve between them too: a closed edge starts and ends at one point.)
                const double tol = std::max(kSame, x.loose);
                if (at.empty() || x.curve->Value(c).Distance(x.curve->Value(at.back())) > tol ||
                    x.curve->Value((c + at.back()) / 2).Distance(x.curve->Value(c)) > tol)
                    at.push_back(c);
            }
            if (at.size() < 2)
                continue;
            at.back() = x.l;
            const GeomAdaptor_Curve kind(x.curve);
            const bool whole = at.size() == 2 && x.curve->Value(x.f).Distance(x.curve->Value(x.l)) <= kExactJoin;
            const double side = std::max(10 * x.loose, kSideStep);
            for (std::size_t k = 0; k + 1 < at.size(); ++k) {
                const double ta = at[k], tb = at[k + 1];
                // Its middle along its length, not its parameter: a curve seen nearly end on crawls through
                // most of its parameter in a hair of length (and may scribble there, within the model's
                // looseness), so the parameter's middle can sit at the piece's very end, facing back.
                double tm = (ta + tb) / 2;
                if (kind.GetType() != GeomAbs_Line && kind.GetType() != GeomAbs_Circle) {
                    // (Only a point to look from: 64 chords find it well enough.)
                    constexpr int kChords = 64;
                    double run[kChords + 1] = {0};
                    gp_Pnt last = x.curve->Value(ta);
                    for (int i = 1; i <= kChords; ++i) {
                        const gp_Pnt q = x.curve->Value(ta + (tb - ta) * i / kChords);
                        run[i] = run[i - 1] + q.Distance(last);
                        last = q;
                    }
                    const double half = run[kChords] / 2;
                    for (int i = 1; i <= kChords && run[kChords] > 0; ++i)
                        if (run[i] >= half) {
                            const double f = run[i] > run[i - 1] ? (half - run[i - 1]) / (run[i] - run[i - 1]) : 0;
                            tm = ta + (tb - ta) * (i - 1 + f) / kChords;
                            break;
                        }
                }
                jobs.push_back({&x, ta, tb, tm, side, whole});
            }
        }
        pieceCount = int(jobs.size());
        OSD_Parallel::For(0, int(jobs.size()), [&](int jk) {
            Job &job = jobs[std::size_t(jk)];
            const Flat &x = *job.x;
            const double ta = job.ta, tb = job.tb, tm = job.tm, side = job.side;
            job.way = [&]() -> int {
                gp_Pnt m;
                gp_Vec d;
                x.curve->D1(tm, m, d);
                const gp_Vec2d along(d.X(), d.Y());
                if (along.Magnitude() < 1e-15)
                    return 0;
                // Looked at from 10 times the model's looseness there in to kSideStep (kSideStep to 10 times
                // it on an exact model), but no farther out than half the piece is long, or twice the
                // looseness if that is more: the piece is cut where anything meets it, so the nearest corner
                // is at its end, and a step longer than that can reach round the corner into the shadow
                // beyond. Shadow on both sides at any size no finer than the looseness puts it inside
                // (finer, a face reaching a hair past the rim can cover both; a crack between loosely
                // meeting faces can leave one bare); else the first size with shadow on one side only
                // decides. A side point only on some face's boundary can't tell: that size is skipped.
                const gp_Vec2d across = gp_Vec2d(-along.Y(), along.X()).Normalized();
                double reachOver = 0;
                {
                    const gp_Pnt a0 = x.curve->Value(ta), a1 = x.curve->Value(tb);
                    reachOver = std::max(std::min(m.Distance(a0), m.Distance(a1)), 2 * x.loose);
                }
                std::vector<double> steps;                  // largest first
                for (double step = side; step >= kSideStep * 0.999; step /= 2)
                    if (step <= reachOver || step <= kSideStep * 1.001)
                        steps.push_back(step);
                if (side <= kSideStep * 1.001)
                    for (const double more : {3 * kSideStep, 10 * kSideStep})
                        if (more <= reachOver)
                            steps.push_back(more);
                int l = 0, rr = 0;
                bool decided = false, inside = false;
                // A side point in a crack narrower than twice the looseness, measured along the same line
                // (shadow both nearer the piece and farther out, within the looseness), is in the shadow:
                // the model is only that exact there. Both points stay on the same side of the piece.
                const auto sideAt = [&](double step, double sign) {
                    const auto at = [&](double r) {
                        return covered(gp_Pnt(m.X() + across.X() * r * sign, m.Y() + across.Y() * r * sign, 0));
                    };
                    const int c = at(step);
                    const double h = std::min(x.loose, 0.9 * step);
                    if (c != 0 || h < kSideStep)
                        return c;
                    return at(step - h) == 1 && at(step + h) == 1 ? 1 : 0;
                };
                for (const double step : steps) {
                    const int sl = sideAt(step, 1);
                    const int sr = sideAt(step, -1);
                    if (sl < 0 || sr < 0)
                        return 0;
                    if (sl == 1 && sr == 1) {
                        if (step >= x.loose) {
                            inside = true;
                            break;
                        }
                        return 0;
                    }
                    if (sl != sr && !decided) {
                        decided = true;
                        l = sl;
                        rr = sr;
                    }
                }
                if (!decided || inside)
                    l = rr = 0;
                const bool onLeft = l == 1, onRight = rr == 1;
                if (onLeft == onRight)
                    return 0;
                return onLeft ? 1 : 2;
            }();
        });
        if (getenv("OMAMAKE_PROJECT_TRACE"))
            for (const Job &job : jobs) {
                const gp_Pnt a = job.x->curve->Value(job.ta), m = job.x->curve->Value(job.tm), z = job.x->curve->Value(job.tb);
                fprintf(stderr, "heavy:   piece type %d (%.5f, %.5f) .. (%.5f, %.5f) .. (%.5f, %.5f) way %d\n", int(GeomAdaptor_Curve(job.x->curve).GetType()),
                        a.X(), a.Y(), m.X(), m.Y(), z.X(), z.Y(), job.way);
            }
        for (const Job &job : jobs) {
            if (!job.way)
                continue;
            {
                const Flat &x = *job.x;
                const double ta = job.ta, tb = job.tb, tm = job.tm;
                const bool whole = job.whole;
                const GeomAdaptor_Curve kind(x.curve);
                const gp_Pnt m = x.curve->Value(tm);
                // Travelled with the shadow on its left.
                const bool forward = job.way == 1;
                Bit bit;
                bit.loose = x.loose;
                bit.curve = x.curve;
                bit.ta = ta;
                bit.tb = tb;
                bit.tm = tm;
                bit.forward = forward;
                const double t0 = forward ? ta : tb, t1 = forward ? tb : ta;
                const gp_Pnt p0 = x.curve->Value(t0), p1 = x.curve->Value(t1);
                bit.from = gp_Pnt2d(p0.X(), p0.Y());
                bit.to = gp_Pnt2d(p1.X(), p1.Y());
                bit.middle = gp_Pnt2d(m.X(), m.Y());
                bit.length = bit.from.Distance(bit.middle) + bit.middle.Distance(bit.to);
                Run &r = bit.run;
                r.from = Point2{p0.X(), p0.Y()};
                r.to = Point2{p1.X(), p1.Y()};
                if (kind.GetType() == GeomAbs_Line) {
                    r.kind = FlatPiece::Line;
                } else if (kind.GetType() == GeomAbs_Circle) {
                    const gp_Circ c = kind.Circle();
                    r.kind = whole ? FlatPiece::Circle : FlatPiece::Arc;
                    r.centre = two(c.Location());
                    r.radius = c.Radius();
                    r.ccw = (c.Axis().Direction().Z() > 0) == forward;
                } else if (kind.GetType() == GeomAbs_Ellipse && whole) {
                    r.kind = FlatPiece::Ellipse;
                    r.ellipse = kind.Ellipse();
                } else {
                    r.kind = FlatPiece::Spline;
                    r.curve = x.curve;
                    r.t0 = t0;
                    r.t1 = t1;
                }
                bits.push_back(std::move(bit));
            }
        }
        // On a loose model one boundary can come as two curves a hair apart (the rims of two faces that
        // meet loosely), and both pass: the side points have to step past the looseness. The outer one
        // is the outline; one lying within that looseness on the shadow side of another, going the same
        // way, with the model between them, is its copy.
        {
            std::vector<Bnd_Box> boxes(bits.size());
            for (std::size_t i = 0; i < bits.size(); ++i) {
                boxes[i].Add(gp_Pnt(bits[i].from.X(), bits[i].from.Y(), 0));
                boxes[i].Add(gp_Pnt(bits[i].to.X(), bits[i].to.Y(), 0));
                boxes[i].Add(gp_Pnt(bits[i].middle.X(), bits[i].middle.Y(), 0));
                BRepBndLib::Add(BRepBuilderAPI_MakeEdge(bits[i].curve, bits[i].ta, bits[i].tb).Edge(), boxes[i], Standard_False);
            }
            std::vector<bool> copy(bits.size(), false);
            std::vector<std::size_t> copyOf(bits.size(), bits.size());
            // The loosest pieces are tried as copies first, so where two lie along each other the one kept
            // is the model's more exact curve: a fitted body's 0.027 mm loose straight edge laid over its
            // exact outer circle (sag 0.026 mm) was kept instead of the circle, and the cut from that
            // outline left a sliver of wall behind (owner, 2026-11-13: Project must match the real geometry).
            std::vector<std::size_t> order(bits.size());
            for (std::size_t k = 0; k < order.size(); ++k)
                order[k] = k;
            std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return bits[a].loose > bits[b].loose; });
            for (const std::size_t i : order) {
                const gp_Pnt m(bits[i].middle.X(), bits[i].middle.Y(), 0);
                for (std::size_t j = 0; j < bits.size() && !copy[i]; ++j) {
                    if (j == i || copy[j])
                        continue;
                    const double reach = std::max(10 * std::max(bits[i].loose, bits[j].loose), kSideStep);
                    Bnd_Box b = boxes[j];
                    b.Enlarge(reach);
                    if (b.IsOut(m))
                        continue;
                    GeomAPI_ProjectPointOnCurve on(m, bits[j].curve, bits[j].ta, bits[j].tb);
                    if (on.NbPoints() == 0 || on.LowerDistance() > reach)
                        continue;
                    {
                        // Alongside j itself, not past its end (a line's foot can come back from beyond it),
                        // and so are both of i's ends: i lies along j's length, whole. (Then dropping copies
                        // never loses ground, whatever the order: a copy of a copy is still within j.)
                        const double lo = std::min(bits[j].ta, bits[j].tb), hi = std::max(bits[j].ta, bits[j].tb);
                        const double u = on.LowerDistanceParameter();
                        if (u <= lo || u >= hi)
                            continue;
                        const auto along = [&](const gp_Pnt2d &q) {
                            const gp_Pnt p(q.X(), q.Y(), 0);
                            if (p.Distance(gp_Pnt(bits[j].from.X(), bits[j].from.Y(), 0)) <= reach ||
                                p.Distance(gp_Pnt(bits[j].to.X(), bits[j].to.Y(), 0)) <= reach)
                                return true;
                            GeomAPI_ProjectPointOnCurve foot(p, bits[j].curve, lo, hi);
                            return foot.NbPoints() > 0 && foot.LowerDistance() <= reach && foot.LowerDistanceParameter() > lo &&
                                   foot.LowerDistanceParameter() < hi;
                        };
                        if (!along(bits[i].from) || !along(bits[i].to))
                            continue;
                    }
                    gp_Pnt foot;
                    gp_Vec d;
                    bits[j].curve->D1(on.LowerDistanceParameter(), foot, d);
                    if (!bits[j].forward)
                        d.Reverse();
                    const double side = d.X() * (m.Y() - foot.Y()) - d.Y() * (m.X() - foot.X());
                    // On j's left, going the same way, and the model there between them: inside the shadow
                    // j already bounds. (Going the other way, the two bound a strip from either side;
                    // nothing between them is a real gap, however narrow: both bound it.)
                    gp_Pnt at;
                    gp_Vec mine;
                    bits[i].curve->D1(bits[i].tm, at, mine);
                    if (!bits[i].forward)
                        mine.Reverse();
                    // A copy runs alongside: the two within 30 degrees of each other (a piece meeting j at a
                    // corner, square to it, is never its copy however short and close it is).
                    const bool alongside = mine.Magnitude() > 0 && d.Magnitude() > 0 && mine.Dot(d) > 0.866 * mine.Magnitude() * d.Magnitude();
                    // (Closer than the looseness, a bare hair between them is no gap: the model is only that
                    // exact there, as with a crack the side points step over.)
                    // Within the looseness of both together (each is within its own of where the model really is;
                    // or on top of each other) the two are one boundary,
                    // whichever side of j the hair puts i: i, lying along j's length, is its copy.
                    const bool same = on.LowerDistance() <= std::max(bits[i].loose + bits[j].loose, kSame);
                    const bool between = same || covered(gp_Pnt((m.X() + foot.X()) / 2, (m.Y() + foot.Y()) / 2, 0)) != 0;
                    if ((side > 0 || same) && alongside && between) {
                        copy[i] = true;
                        copyOf[i] = j;
                    }
                }
            }
            // The piece kept stands for its copies, so it is as loose as they are: they agree with it only
            // that closely, and what meets a copy's ends must still meet it.
            for (std::size_t i = 0; i < bits.size(); ++i) {
                std::size_t r = i;
                for (std::size_t hops = 0; copy[r] && copyOf[r] < bits.size() && hops < bits.size(); ++hops)
                    r = copyOf[r];
                if (r != i && !copy[r])
                    bits[r].loose = std::max(bits[r].loose, bits[i].loose);
            }
            std::vector<Bit> outer;
            for (std::size_t i = 0; i < bits.size(); ++i)
                if (!copy[i])
                    outer.push_back(std::move(bits[i]));
            bits = std::move(outer);
        }
        // The same piece twice (two edges lying on each other): once.
        {
            std::vector<Bit> once;
            // (the most exact of twins first, so it is the one kept)
            std::stable_sort(bits.begin(), bits.end(), [](const Bit &a, const Bit &b) { return a.loose < b.loose; });
            for (Bit &b : bits) {
                const double tol = std::max(b.loose, Precision::Confusion());
                // The one kept stands for both, so it is as loose as the looser: they agree only that
                // closely, and what meets the other's ends must still meet it.
                const auto twin = std::find_if(once.begin(), once.end(), [&](const Bit &o) {
                    const double t = std::max(tol, o.loose);
                    return o.from.Distance(b.from) <= t && o.to.Distance(b.to) <= t && o.middle.Distance(b.middle) <= 2 * t;
                });
                if (twin == once.end())
                    once.push_back(std::move(b));
                else
                    twin->loose = std::max(twin->loose, b.loose);
            }
            bits = std::move(once);
        }
        if (getenv("OMAMAKE_PROJECT_TIMES"))
            fprintf(stderr, "project: %zu flat edges, %ld crossings, %d pieces, %zu outline\n", flats.size(), crossings, pieceCount, bits.size());
        stage("pieces on the outline");

        // Nothing covered on one side only: a face seen edge on. Its edges, laid flat, each on its own; the straight
        // ones on one line joined where they overlap or touch (the stretch of line the face covers, 2026-11-27: they
        // came as loose pieces over each other, the same as Lite's Project now draws it: joinedLines).
        if (bits.empty()) {
            std::vector<FlatPiece> straight;
            for (const Flat &x : flats) {
                std::vector<FlatPiece> one;
                if (!finish({runOf(TopoDS::Edge(x.edge.Oriented(TopAbs_FORWARD)))}, one, why))
                    return false;
                std::vector<FlatPiece> curved;
                for (const FlatPiece &f : one)
                    (f.kind == FlatPiece::Line ? straight : curved).push_back(f);
                if (!curved.empty())
                    loops.push_back(curved);
            }
            double x0, y0, z0, x1, y1, z1;
            box.Get(x0, y0, z0, x1, y1, z1);
            const double size = std::hypot(std::hypot(x1 - x0, y1 - y0), z1 - z0);
            for (const FlatPiece &f : joinedLines(straight, std::max(1e-6, size * 1e-9)))
                loops.push_back({f});
            if (loops.empty()) {
                why = "that throws no outline on this sketch";
                return false;
            }
            return true;
        }

        // 5. The pieces chained end to start into closed outlines, the shadow on their left; where a
        //    loose model's curves stop short of each other, the nearest start within its looseness.
        std::vector<bool> used(bits.size(), false), taken(bits.size(), false);   // taken: by an earlier chain
        std::vector<bool> inLoop(bits.size(), false);
        std::vector<std::pair<std::vector<std::size_t>, std::vector<Run>>> leftover;   // chains that didn't close: their pieces, in order
        std::vector<std::vector<FlatPiece>> outside, holes;
        for (std::size_t s = 0; s < bits.size(); ++s) {
            if (used[s])
                continue;
            std::vector<Run> runs;
            double area = 0;
            std::size_t at = s;
            bool closed = false;
            for (;;) {
                used[at] = true;
                const Bit &b = bits[at];
                runs.push_back(b.run);
                area += sweep(b.run);     // outside or hole, by the way it goes round
                // Where it goes on: a start exactly at its end (pieces that meet at a crossing share the
                // point) before anything merely within the model's looseness.
                const auto nearest = [&](double within, bool loose) {
                    std::size_t next = bits.size();
                    double best = std::numeric_limits<double>::max();
                    for (std::size_t k = 0; k < bits.size(); ++k) {
                        if (used[k])
                            continue;
                        const double d = bits[k].from.Distance(b.to);
                        if (d < best && d <= (loose ? std::max(within, 2 * bits[k].loose) : within)) {
                            best = d;
                            next = k;
                        }
                    }
                    return next;
                };
                if (b.run.kind == FlatPiece::Circle || b.run.kind == FlatPiece::Ellipse) {
                    closed = true;
                    break;
                }
                const double home = b.to.Distance(bits[s].from);
                if (runs.size() > 1 && home <= kExactJoin) {
                    closed = true;
                    break;
                }
                std::size_t next = nearest(kExactJoin, false);
                if (next == bits.size()) {
                    const double reach = std::max(2 * b.loose, kExactJoin);
                    if (runs.size() > 1 && home <= std::max(reach, 2 * bits[s].loose)) {
                        closed = true;
                        break;
                    }
                    next = nearest(reach, true);
                }
                if (next == bits.size())
                    break;
                at = next;
            }
            if (!closed) {
                // Left over: judged once every outline is found (below).
                std::vector<std::size_t> mine;
                for (std::size_t k = 0; k < bits.size(); ++k)
                    if (used[k] && !taken[k]) {
                        mine.push_back(k);
                        taken[k] = true;
                    }
                leftover.push_back({std::move(mine), runs});
                continue;
            }
            for (std::size_t k = 0; k < bits.size(); ++k)
                if (used[k] && !taken[k])
                    taken[k] = inLoop[k] = true;
            std::vector<FlatPiece> pieces;
            if (!finish(runs, pieces, why))
                return false;
            if (!pieces.empty())
                (area >= 0 ? outside : holes).push_back(std::move(pieces));
        }
        // What didn't close. On a loose model the shadow's edge is only known to within its looseness:
        // a stub where faces overlap a hair past the outline, or a copy the copy check couldn't see (past
        // the end of the curve it copies), is no shape if all of it lies within the looseness of an
        // outline found. Anything else is outline whose ends the tracing above couldn't match (the edges
        // of a loose model, or a curved face's outline and its edges, can stop that far apart). A shadow
        // is always closed, so each such chain goes on to the nearest start left (its own or another
        // chain's), a straight line across any gap, until every one is round: never a refusal.
        std::vector<std::vector<Run>> open;
        for (const auto &[chain, chainRuns] : leftover) {
            bool stub = true;
            for (std::size_t c = 0; c < chain.size() && stub; ++c) {
                const std::size_t k = chain[c];
                for (const gp_Pnt2d &q : {bits[k].from, bits[k].middle, bits[k].to}) {
                    bool near = false;
                    for (std::size_t j = 0; j < bits.size() && !near; ++j) {
                        if (!inLoop[j])
                            continue;
                        const double reach = std::max(10 * std::max(bits[j].loose, bits[k].loose), kSideStep);
                        if (q.Distance(bits[j].from) <= reach || q.Distance(bits[j].to) <= reach) {
                            near = true;
                            break;
                        }
                        GeomAPI_ProjectPointOnCurve on(gp_Pnt(q.X(), q.Y(), 0), bits[j].curve, bits[j].ta, bits[j].tb);
                        near = on.NbPoints() > 0 && on.LowerDistance() <= reach;
                    }
                    if (!near) {
                        stub = false;
                        break;
                    }
                }
            }
            if (!stub)
                open.push_back(chainRuns);
        }
        while (!open.empty()) {
            std::vector<Run> runs = std::move(open.back());
            open.pop_back();
            for (;;) {
                const Point2 end = runs.back().to;
                std::size_t next = open.size();
                bool back = false;   // the nearest is that chain's end: it was read the wrong way round
                double best = apart(end, runs.front().from);
                for (std::size_t k = 0; k < open.size(); ++k)
                    for (const bool b : {false, true})
                        if (apart(end, b ? open[k].back().to : open[k].front().from) < best) {
                            best = apart(end, b ? open[k].back().to : open[k].front().from);
                            next = k;
                            back = b;
                        }
                if (back) {
                    std::reverse(open[next].begin(), open[next].end());
                    for (Run &r : open[next])
                        r = reversed(r);
                }
                const Point2 to = next < open.size() ? open[next].front().from : runs.front().from;
                if (best > kExactJoin) {
                    Run line;
                    line.from = end;
                    line.to = to;
                    runs.push_back(line);
                }
                if (next == open.size())
                    break;
                runs.insert(runs.end(), open[next].begin(), open[next].end());
                open.erase(open.begin() + std::ptrdiff_t(next));
            }
            double area = 0;
            for (const Run &r : runs)
                area += sweep(r);
            std::vector<FlatPiece> pieces;
            if (!finish(runs, pieces, why))
                return false;
            if (!pieces.empty())
                (area >= 0 ? outside : holes).push_back(std::move(pieces));
        }
        loops = std::move(outside);
        loops.insert(loops.end(), holes.begin(), holes.end());
        return !loops.empty() || (why = "that throws no outline on this sketch", false);
    } catch (const Standard_Failure &failure) {
        why = std::string("the outline couldn't be worked out (") + failure.GetMessageString() + ")";
        return false;
    }
}

} // namespace projectexact
