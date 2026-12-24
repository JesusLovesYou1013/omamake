#pragma once
// OpenCascade's fillet of several edges at once hangs on the order the edges are given in (fillet campaign,
// 2026-12-24, 480 made parts): where two picked edges meet in a sharp inside corner of a face, the two rounds are
// trimmed against each other one way or the other, and one way leaves a lump the other round should have cut
// (valid all the same: 11.07 mm3 cut where 11.84 is right). These tell when that can happen.
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_MapOfShape.hxx>
#include <TopoDS.hxx>
#include <cmath>
#include <vector>

namespace filletorder {

// The tangent of an edge as it runs in its wire (its orientation kept), at its start or end.
inline gp_Vec runningTangent(const TopoDS_Edge &e, bool atEnd) {
    BRepAdaptor_Curve c(e);
    const bool fwd = e.Orientation() != TopAbs_REVERSED;
    const double t = (atEnd == fwd) ? c.LastParameter() : c.FirstParameter();
    gp_Pnt p;
    gp_Vec d;
    c.D1(t, p, d);
    return fwd ? d : -d;
}

// Whether any two of `picked`, one after the other round a face they both bound, turn into that face by more than
// a degree: an inside (reflex) corner, where their rounds cut each other.
inline bool insideCorner(const TopoDS_Shape &body, const std::vector<TopoDS_Edge> &picked) {
    TopTools_MapOfShape mine;
    for (const TopoDS_Edge &e : picked)
        mine.Add(e);
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(body, TopAbs_EDGE, TopAbs_FACE, ef);
    TopTools_MapOfShape faces;
    for (const TopoDS_Edge &e : picked)
        if (ef.Contains(e))
            for (const TopoDS_Shape &f : ef.FindFromKey(e))
                faces.Add(f);
    const double turn = std::sin(M_PI / 180);
    for (TopTools_MapOfShape::Iterator it(faces); it.More(); it.Next()) {
        const TopoDS_Face face = TopoDS::Face(it.Value());
        for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
            std::vector<TopoDS_Edge> ring;
            for (BRepTools_WireExplorer x(TopoDS::Wire(w.Current()), face); x.More(); x.Next())
                ring.push_back(x.Current());
            for (std::size_t i = 0; i < ring.size(); ++i) {
                const TopoDS_Edge &a = ring[i], &b = ring[(i + 1) % ring.size()];
                if (!mine.Contains(a) || !mine.Contains(b) || a.IsSame(b) || BRep_Tool::Degenerated(a) || BRep_Tool::Degenerated(b))
                    continue;
                const gp_Vec ta = runningTangent(a, true), tb = runningTangent(b, false);
                if (ta.Magnitude() < 1e-12 || tb.Magnitude() < 1e-12)
                    continue;
                // the face's normal where they meet (pointing out of the material)
                BRepAdaptor_Curve ca(a);
                const gp_Pnt at = ca.Value(a.Orientation() != TopAbs_REVERSED ? ca.LastParameter() : ca.FirstParameter());
                BRepAdaptor_Surface s(face);
                double u0, u1, v0, v1;
                BRepTools::UVBounds(face, u0, u1, v0, v1);
                // the normal at the face's middle is enough for a flat face; for others take it near the corner
                gp_Vec n;
                if (s.GetType() == GeomAbs_Plane)
                    n = gp_Vec(s.Plane().Axis().Direction());
                else {
                    BRepLProp_SLProps pr(s, (u0 + u1) / 2, (v0 + v1) / 2, 1, 1e-9);
                    if (!pr.IsNormalDefined())
                        continue;
                    n = gp_Vec(pr.Normal());
                }
                if (face.Orientation() == TopAbs_REVERSED)
                    n.Reverse();
                (void)at;
                // walking a wire with the face on the left, a turn to the right (against the normal) is an inside corner
                if (ta.Normalized().Crossed(tb.Normalized()).Dot(n.Normalized()) < -turn)
                    return true;
            }
        }
    }
    return false;
}

} // namespace filletorder
