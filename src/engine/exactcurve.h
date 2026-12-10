#pragma once
// What curve an edge is and what surface a face is, worked out from points on it (owner, 2026-12-03: every curved
// edge and face named the same in both engines). Both engines hand over points on an edge's true curve (GeometryEngine::exactEdgePoints) and this one
// function names it, so Lite and Heavy can't name one curve two ways: Heavy keeps a thread's helices and a taper's
// grown outline as B-splines (OpenCascade's own type says only "B-spline"), Lite as the two surfaces they lie on.

#include "engine/engine.h"

#include <array>
#include <vector>

namespace omamake {

// A line, circle, ellipse or helix when every point is within `tol` (mm) of it; anything else a Spline carrying 257 of
// the points along it (ExactCurve::pts), about evenly spaced. Its ends are the first and last point. Other when fewer
// than 3 points.
ExactCurve recognizeCurve(const std::vector<std::array<double, 3>> &pts, bool closed, double tol);

// What surface a face is, from points on it with their normals (x, y, z, nx, ny, nz): a plane, cylinder or cone, or a
// curve pushed along a line (Extrusion), turned about an axis (Revolution) or screwed along one (Helical), found as the
// one motion that keeps the face on itself (every normal square to that motion's movement, to `angleTol` radians;
// Pottmann's kinematic surfaces); anything else a Spline carrying its points. `tol` (mm) for the plane, cylinder and
// cone checks. Other when fewer than 12 points.
ExactSurface recognizeSurface(const std::vector<std::array<double, 6>> &pts, double tol, double angleTol);

// A face screwed about a known axis (a point on it, its direction) by a known lead (2026-12-04, the engines' maths
// item 3: a thread's own axis and lead, from its step): true when every normal is square to that screw motion (either
// hand) to `angleTol` radians, and `s` the Helical face as recognizeSurface writes one, with those exact numbers and
// only its section read off the points. A small piece of a thread (a slot cut through it) leaves the free fit too
// little to find the axis and lead to 0.001 mm; known, they're exact. `worst`: the largest angle off (for the log).
bool screwAbout(const std::vector<std::array<double, 6>> &pts, const double at[3], const double along[3], double lead,
                double angleTol, ExactSurface &s, double *worst = nullptr);

} // namespace omamake
