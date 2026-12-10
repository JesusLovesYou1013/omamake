#pragma once
#include <string>

// Faces lying in one surface made one face, the way FreeCAD's Refine does it (src/Mod/Part/App/
// modelRefine.cpp), our own way. OpenCascade's ShapeUpgrade_UnifySameDomain gave up on a whole shell
// when one group failed, and couldn't join a wall built turning one way to one turning the other
// (owner, 2026-11-04: a face cut out and put back left its line). Heavy engine only.

#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>

namespace refine {

// A solid's volume, each face by Gauss-Kronrod to 1e-9 (refine.cpp): the Heavy engine's volume and every merge check.
double preciseVolume(const TopoDS_Shape &shape);

// OpenCascade's shape check one face and edge at a time, never on every core (2026-12-07): its parallel mode crashed
// the app with the heap corrupted (malloc: unaligned tcache chunk) while two of its worker threads were checking one
// Fit result, a bicycle-pump cap's rebuilt thread (BRepCheck_Edge and BRepCheck_Face side by side, OpenCascade
// 7.9.3). A crash loses the open file; a slower check doesn't. Every Heavy check goes through this.
constexpr bool kParallelCheck = false;

// The shape with every group of neighbouring faces on exactly one plane, cylinder or cone made one
// face, and straight edges left cut in two by a corner that's gone made one edge. Exactly means
// within 0.0000001 mm and 0.0000000001 rad (Precision::Confusion and Angular, as FreeCAD): no face
// moves. Null if the result doesn't check out; `united` counts the groups joined.
// `only`, when given: just the groups holding one of those faces (Thread's pieces put back: the faces across where
// the part was split; each piece's own were merged already, on its own core).
// `leave`, when given: those faces left exactly as they are, never joined to another and their edges never joined
// (Thread's piece: the walls it was split at must come out as they went in, to be sewn back face for face).
TopoDS_Shape sameSurfaces(const TopoDS_Shape &shape, int *united = nullptr, const TopTools_IndexedMapOfShape *only = nullptr,
                          const TopTools_IndexedMapOfShape *leave = nullptr);

// The shape with every spline face that lies on a cylinder of a face beside it (one it shares an edge with) rebuilt
// on that very cylinder, its edges as they are: a thread's crest made by the sweep, which is the shaft's own surface
// only as nearly as the sweep's fit (1e-6 mm), so sameSurfaces can join it to the shaft. Lying on it: every point
// tried within 1e-5 mm. Null if it changed nothing or the result doesn't check out; `rebuilt` counts the faces.
TopoDS_Shape onShaftSurfaces(const TopoDS_Shape &shape, int *rebuilt = nullptr);
// Why the last onShaftSurfaces on this thread left a face lying on a cylinder as it was: empty if none.
const std::string &onShaftWhy();

// Why the last sameSurfaces on this thread left faces of one surface apart, or merged nothing: empty if it merged all.
const std::string &lastWhy();

// True if the two faces lie on exactly one plane, cylinder or cone (the test sameSurfaces groups faces by).
bool oneSurface(const TopoDS_Face &a, const TopoDS_Face &b);

// True if every face that goes all the way round (a cylinder or cone with a wrap-around line) can be
// cut into triangles to be drawn. OpenCascade's merge can join a hole's two halves into one face that
// checks out valid yet can't be drawn (hinge_female's countersinks, round 6): a merge that makes such
// a face isn't used. Each such face is tried alone, as a copy, at a coarse size.
bool roundsDraw(const TopoDS_Shape &shape);

// OpenCascade's merge (ShapeUpgrade_UnifySameDomain) at the given tolerances, every edge kept that
// lies between two faces of one cylinder or cone, when merging those would leave a round face that
// can't be drawn (roundsDraw); everything else merged as usual. Null if the merge failed. `leave`: as sameSurfaces'
// (every edge and corner of those faces kept).
TopoDS_Shape unifyDrawable(const TopoDS_Shape &shape, double linear, double angular, const TopTools_IndexedMapOfShape *leave = nullptr);

} // namespace refine
