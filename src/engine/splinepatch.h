#pragma once
// A face's own NURBS surface, plain math, no engine types (2026-12-11, Fillet corners: the corner patch OpenCascade's
// Fillet makes where rounds of different sizes, or an inside and an outside round, meet). The Heavy engine hands over
// its Geom_BSplineSurface as it is (degrees up to 25, knots, poles, weights); the Lite engine marks its triangles with it, so
// the patch is one face on its true surface in both, and Lite's volume, edges and Save know it exactly.

#include <array>
#include <string>
#include <vector>

namespace omamake::spline {

using P3 = std::array<double, 3>;

struct Patch {
    int degU = 3, degV = 3, nU = 0, nV = 0;
    std::vector<double> knotsU, knotsV;              // every knot (nU + degU + 1, nV + degV + 1), multiplicities spelled out
    std::vector<std::array<double, 4>> poles;        // nU x nV (u by u, v within), x y z and weight
    double u0 = 0, u1 = 1, v0 = 0, v1 = 1;           // the face's own stretch of (u, v)
    bool flip = false;                               // the body lies on the side the u x v normal points to
    double size = 1;                                 // across its poles' box
    // How far its edges may lie off the faces beside it (OpenCascade's own tolerance on the face's edges: a fillet's
    // patch meets the rounds and faces within its approximation, not exactly).
    double gap = 0;
    // Points on a (kSeeds + 1)^2 grid over the face's stretch (not saved; made by fromBytes and moved): where param's
    // Newton steps start from, so a foot costs a few evaluations, not a grid's.
    static constexpr int kSeeds = 24;
    std::vector<P3> seeds;
    void prepare();

    bool valid() const;
    // The point at (u, v) (clamped to the knots' range), and its slopes along u and v.
    P3 point(double u, double v, P3 *du = nullptr, P3 *dv = nullptr) const;
    // Out of the body at (u, v) (unit).
    P3 normal(double u, double v) const;
    // (u, v) of the surface's point nearest p within the face's stretch (a grid's nearest, then Newton steps).
    std::array<double, 2> param(const P3 &p) const;
    // How far p is from the surface, and the normal out of the body there.
    double off(const P3 &p, P3 *normal = nullptr) const;
    // How evenly the surface spreads at p's foot: the shorter slope over the longer (1 = square, 0 = a pinched
    // point, where one side of the patch shrinks to a point and the normal there swings with the smallest step).
    double spread(const P3 &p) const;
    bool same(const Patch &o, double tol) const;
    // Moved by the affine map m (rows of a 3 x 4 matrix): a NURBS surface moves with its poles. A mirror turns `flip`.
    Patch moved(const double m[12]) const;
    // As bytes (a version, the counts, then doubles in a row) and back; false on anything short or out of shape.
    std::string bytes() const;
    static bool fromBytes(const std::string &in, Patch &out);
};

} // namespace omamake::spline
