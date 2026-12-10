#pragma once
// Chamfer's Blend corner (2026-12-10), the same surface for both engines: where three or four bevels meet, the flat
// corner patch (Chamfer corner) made a smooth bump that meets each face beside it at that face's own slope, so no
// crease along its edges. Plain math, no engine types: one cubic B-spline that the Heavy engine builds as its own
// Geom_BSplineSurface (same knots, same control points) and the Lite engine marks its triangles with.
//
// The patch is laid on the B-spline's square (s, t) in [0, 1]^2 so its edges are the square's sides: a triangle C0 C1
// C2 as X = C0 + s ((1 - t) C1 + t C2 - C0) (the side s = 0 folded into C0), a four-sided one C0..C3 stretched
// (bilinear). Over it, a height h(s, t) along the patch's normal: zero on every side (so its edges are exactly the
// patch's straight edges), its slope across each edge the face beside's (faded to flat over the last tenth toward each
// patch corner, where no smooth surface can hold every face's slope), and between them as near as it comes to the
// blend target sum_i W_i H_i (H_i: how high face i stands above the patch; W_i = prod_{j != i} d_j^2 / sum_k
// prod_{l != k} d_l^2, d_j the distance to edge j), never below the patch.

#include <array>
#include <memory>
#include <string>
#include <vector>

namespace omamake::blend {

using P3 = std::array<double, 3>;
using P2 = std::array<double, 2>;

struct Patch {
    P3 o{0, 0, 0}, u{1, 0, 0}, v{0, 1, 0}, n{0, 0, 1};   // the flat patch's plane: origin, axes, normal (out of the body)
    std::vector<P2> corners;                               // the patch in (x, y) on that plane, anticlockwise seen from n
    std::vector<P3> rise;                                  // per edge i (corner i to i + 1): H_i = a x + b y + c
    std::vector<P3> edge;                                  // per edge: its line, a x + b y + c = distance in (inside > 0)
    double size = 1;                                       // the patch's longest edge
    // The height: a clamped cubic B-spline in s and t, `spans` equal spans each, its (spans + 3)^2 control heights
    // `coef` (by s, then t); the outer ones are 0. With X(s, t) bilinear, the surface is itself a cubic B-spline whose
    // control point (i, j) is X at the Greville spots (g_i, g_j) lifted by coef (Heavy builds exactly that).
    int spans = 24;
    std::vector<double> coef;
    double fitOff = 0, slopeOff = 0;                       // logged: from the blend target, slope across the edges (rad)

    bool triangle() const { return corners.size() == 3; }
    int poles() const { return spans + 3; }
    double greville(int i) const;                          // where control row i stands, in [0, 1]
    double target(double x, double y) const;               // the blend target on the plane
    P2 flatAt(double s, double t, P2 *ds = nullptr, P2 *dt = nullptr) const;   // X(s, t) on the plane, and its slopes
    double height(double s, double t, double *hs = nullptr, double *ht = nullptr) const;
    P3 point(double s, double t) const;
    P3 point(double s, double t, P3 &ps, P3 &pt) const;   // and its slopes along s and t
    P2 param(const P3 &p) const;                           // (s, t) of p's foot on the plane
    // How far p is from the surface (Newton from its foot), and its normal there.
    double off(const P3 &p, P3 *normal = nullptr) const;
    bool same(const Patch &o, double tol) const;
    // The surface cut into triangles on a `level` x `level` grid of (s, t) (a triangle's folded side made one point),
    // anticlockwise seen from n; `rim` its outline anticlockwise, `rimEdge` the patch edge each rim step runs along.
    void triangles(int level, std::vector<P2> &st, std::vector<std::array<int, 3>> &tris, std::vector<int> &rim,
                   std::vector<int> &rimEdge) const;
    // As bytes (doubles in a row) and back; false on anything short or out of shape.
    std::string bytes() const;
    static bool fromBytes(const std::string &in, Patch &out);
};

// From the flat patch's corners in 3D, in order round it, and per edge (corner i to i + 1) the outward normal of the
// face beside it (a plane). False, with why, when the patch hasn't three or four edges, isn't flat (within 1e-6 of its
// size) or convex, or a face beside it doesn't stand above it inside the patch (a hollow corner).
bool make(const std::vector<P3> &corners, const std::vector<P3> &besideNormals, Patch &out, std::string &why);

} // namespace omamake::blend
