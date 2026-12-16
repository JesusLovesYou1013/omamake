#pragma once

#include "engine/blendcorner.h"
#include "engine/splinepatch.h"
// TrueCurve stage 1 (2026-11-27): which of a Lite body's triangles stand for a true curved surface (a cylinder,
// cone, sphere or torus) and which are meant to be flat, kept where the engine already carries a mark through every
// Boolean, move, pattern and mirror: each triangle's face ID (Manifold's TriRef.faceID). Each shape Lite makes gets a
// small table (its surfaces, exactly, in the shape's own coordinates) under its shape ID (Manifold's original ID);
// a triangle's face ID is its row in that table, and the shape's move since it was made comes out of the engine with
// the triangles (MeshGL64::runTransform). A line between two different surfaces is where one ends: no mark of its own.
//
// Hidden from the person using the app. Two switches for testing, read once:
//   OMAMAKE_CURVE_CHECK=1  every made body checked and the counts logged ("truecurve: ..." lines)
//   OMAMAKE_DEBUG_CURVES=1 bodies drawn tinted: green flat, blue a true curve, red unknown
// Saved with each Lite body since 2026-11-27 (writeMarks/readMarks, after face splitting: a reopened design's faces
// must split as they did when it was made, or its references move).

#include "engine/engine.h"

#include <manifold/manifold.h>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace omamake::lite::curves {

// A sketch's curve exactly (2026-12-02, owner: every curved surface and edge truly curved in Lite, as in Heavy): an
// ellipse, or a (rational) B-spline as the sketch gives it (Profile::Curve: knots with their counts, not periodic),
// made as the Heavy engine makes it (heavyengine.cpp flatCurve: the ellipse on its long axis and that turned a quarter
// left; Geom2d_BSplineCurve). Lite works it out itself (no OpenCascade in Lite).
struct Curve2 {
    bool ellipse = false;
    manifold::vec2 centre{0, 0}, axis{1, 0};   // ellipse: centre and its long axis (unit)
    double ra = 0, rb = 0;                      // ellipse: long and short radius
    int degree = 3;
    std::vector<manifold::vec2> poles;
    std::vector<double> weights;                // empty: all 1
    std::vector<double> knots;                  // each knot as many times as it counts
    double t0 = 0, t1 = 0;                      // its parameter's range (ellipse: 0 to 2 pi, closed)
    double extent = 0;                          // half its widest span: the radius a facet's sag is measured by
    manifold::vec2 at(double t) const;
    manifold::vec2 tangent(double t) const;     // the derivative (not unit)
    // The nearest point on it to p: the distance, and (if asked) its parameter and the point.
    // `runOn`: a spline also carried on past its ends (its end spans' own polynomials, as the Heavy engine's rounds
    // run on past a spline's end; 2026-12-02).
    double nearest(manifold::vec2 p, double *t = nullptr, manifold::vec2 *foot = nullptr, bool runOn = false) const;
    bool sameAs(const Curve2 &o, double tol) const;
    std::string bytes() const;
    static std::shared_ptr<const Curve2> fromBytes(std::string_view b, std::size_t &used);
    static std::shared_ptr<const Curve2> from(const Profile::Curve &c);
    // Moved rigidly (a turn, and maybe a mirror) in its plane: each point p to o + X p.x + Y p.y (X, Y unit, square).
    std::shared_ptr<const Curve2> movedBy(manifold::vec2 o, manifold::vec2 X, manifold::vec2 Y) const;
private:
    std::vector<double> m_sampleT;              // where to start looking for the nearest point
    std::vector<manifold::vec2> m_samplePt;
    void prepare();
};

struct Surface {
    // Unknown: nothing says what it is (an outline read off a face, a spline's side so far): never guessed.
    // Helix (2026-12-01): a screw surface, a thread's flank: a straight side of a profile turned about the axis while
    // moving along it by `lead` a turn. Saved since TCMARKS2 (files before hold only the first five).
    // Extrusion (2026-12-02): a sketch curve swept straight along d: (x, y) in its plane = (along e, along lead x d x e)
    // from c (lead +1 or -1: -1 after a mirror). Revolution: a sketch curve turned about the axis (c, d): (x, y) =
    // (out from the axis, along it from c). Both hold the curve (`curve`); saved since TCMARKS3.
    // Swept (2026-12-02): a round or bevel along a sketch curve's edge, where its side (an Extrusion's: frame c, d, e,
    // lead and curve as one) meets a face square across it: in (w, z) = (out from the curve in its plane, to the left
    // of its direction; along d from c) the section is the circle round `a` of radius r, or (r 0) the line through
    // `a` along `t`. The curve carried on past a spline's ends (Curve2::nearest runOn), as Heavy's round runs on.
    // Blend (2026-12-10): Chamfer's Blend corner, the shared surface (engine/blendcorner) both engines use: `blend`.
    // Numbered after Unknown so every kind before keeps its number (saved files); saved since TCMARKS4.
    // Spline (2026-12-11): a face's own NURBS surface (engine/splinepatch), Fillet's corner patch as OpenCascade makes
    // it: `spline`. Saved since TCMARKS5.
    enum Kind : std::uint8_t { Plane, Cylinder, Cone, Sphere, Torus, Helix, Extrusion, Revolution, Swept, Unknown, Blend, Spline };
    Kind kind = Unknown;
    manifold::vec3 c{0, 0, 0};   // plane: a point on it; cylinder, cone, torus: a point on the axis; sphere: centre
    manifold::vec3 d{0, 0, 1};   // plane: its normal; cylinder, cone, torus: the axis (unit)
    double r = 0;                // cylinder, sphere: radius; torus: the tube's radius
    double R = 0;                // torus: from the axis to the tube's middle
    double half = 0;             // cone: the half angle (radians); c is then its tip, d pointing to where it widens
    // Helix: c a point on the axis, d the axis; at the turn `e` (square to d) the side is the line through `a` along `t`,
    // both as (out from the axis, along it); turned by angle q about d (right hand) it has moved lead x q / 2 pi along d
    // (lead < 0: a left-hand thread). The surface is that line's every copy one lead apart.
    // Cylinder (2026-12-02): when `lead` is 1, `e` is its seam (where the Heavy engine's same cylinder starts round: a
    // drawn whole circle's first point, else the sketch's x) and `d` its axis the way Heavy's runs; a thread starts
    // from there, as Heavy's does. Else neither is known.
    manifold::vec3 e{1, 0, 0};
    double lead = 0;
    manifold::vec2 a{0, 0}, t{1, 0};
    std::shared_ptr<const Curve2> curve;   // Extrusion, Revolution, Swept
    std::shared_ptr<const omamake::blend::Patch> blend;   // Blend (c its plane's origin, d its normal)
    std::shared_ptr<const omamake::spline::Patch> spline; // Spline

    // Extrusion, Swept: p in the curve's plane (x, y), and how far along d from c.
    manifold::vec2 flat(manifold::vec3 p, double *z = nullptr) const;
    // Swept: p as (w, z) (above), the curve's parameter at its foot and its direction there in 3D (unit).
    manifold::vec2 across(manifold::vec3 p, double *t = nullptr, manifold::vec3 *along = nullptr, manifold::vec3 *out = nullptr) const;

    const char *name() const;
    bool curved() const { return kind != Plane && kind != Unknown; }
    Surface moved(const manifold::mat3x4 &m) const;
    // How far p is from the surface, and its normal there (either way out).
    double off(manifold::vec3 p, manifold::vec3 *normal = nullptr) const;
    // The same surface (a table keeps one row each).
    bool same(const Surface &o, double tol) const;
};

// A table being made for one new shape: rows added once each (add gives the row).
struct Table {
    std::vector<Surface> rows;
    std::uint32_t add(const Surface &s);
};

// The shape with each triangle's row set (rowOf: one per triangle in the shape's own triangle order, as
// GetMeshGL64 gives them) and its table kept under its shape ID. Same triangles, same shape ID; on any mismatch the
// shape comes back unchanged and why is logged.
manifold::Manifold tagged(const manifold::Manifold &shape, Table table, const std::vector<std::uint32_t> &rowOf,
                          const char *what);

// Box, Extrude and Revolve as Lite makes them, marked. Each takes the shape just made in its own coordinates (before
// it is placed) and what it was made from.
manifold::Manifold tagBox(const manifold::Manifold &box, manifold::vec3 size);
// `pushedDown`: the profile was pushed toward -z (its cylinders' axes then run +z, Heavy's way: against the push).
manifold::Manifold tagExtrude(const manifold::Manifold &prism, const Profile &profile, double from, double to, bool pushedDown = false);
// Extrude with a taper (2026-12-03): the profile's outline at zSketch, grown by `grow` mm by zGrown (negative shrinks),
// each side leaning (a straight step a plane, an arc a cone, a sketch curve's step Swept), each far corner where its
// two sides truly meet; marked. Empty, and why, when the sides can't be made.
manifold::Manifold taperedExtrude(const Profile &profile, double zSketch, double zGrown, double grow, std::string &why);
// Revolve's own frame: the profile as (out from the axis, along it) = (x, z) at angle 0, turned about Z through
// `span` degrees. `rz` is the profile as given to Revolve, `centres` its arc centres in that frame (NaN: straight).
manifold::Manifold tagRevolve(const manifold::Manifold &turned, const std::vector<std::vector<manifold::vec2>> &rz,
                              const std::vector<std::vector<manifold::vec2>> &centres, double span,
                              const std::vector<std::vector<double>> &radii = {},
                              const std::vector<std::shared_ptr<const Curve2>> &curves = {}, const std::vector<std::vector<int>> &onCurve = {});

// Stage 2 (2026-12-01): a shape made by Fillet or Chamfer (a tool, before it is trimmed, moved or used), marked by the
// exact surfaces it was built from. A triangle gets the first of `fits` that it lies on: every corner within that
// fit's `tol` (the facets' own sag and the rounds' volume fix) and its normal along the surface's there (to within
// `turn` radians); a triangle on none gets its own exact plane when `flatRest` (a tool whose every other side is
// truly flat: a straight edge's sweep, a ball corner's pyramid) or no mark. Made a new shape first (AsOriginal), so
// its rows are in the coordinates it has now. On any mismatch the shape comes back unmarked and why is logged.
struct Fit {
    Surface surface;
    double tol = 0;
    double turn = 0.35;
};
manifold::Manifold tagFitted(const manifold::Manifold &shape, const std::vector<Fit> &fits, bool flatRest, const char *what);

// True-curve cuts (owner, 2026-12-01: "the faceted rendering doesn't actually effect the level of accuracy"): the
// shape's marked triangles (and the ones sharing a split line with them) split until every line's middle
// and every triangle's centre lies within `tol` of its true surface, each new point put exactly on the surface(s) of
// the triangles round it (two different ones: on the curve where they meet). Only where `other`'s surface passes between
// a facet and its true surface (a grazing or near-touching cut): a cut straight across gets its edges from the marks.
// Faces, marks and shape IDs kept. Unchanged when nothing is unsure there (or on any mismatch, logged).
manifold::Manifold trueNear(const manifold::Manifold &shape, const manifold::Manifold &other, double tol, const char *what);

// The point where three marked surfaces meet nearest p (Newton steps on all three), to `tol`; false if they don't meet
// within `reach` of it. A body's corners are worked out with it (litetopo.h, Topo::at).
bool cornerOf(const Surface &s1, const Surface &s2, const Surface &s3, manifold::vec3 &p, double tol, double reach);
// Thread side views (owner, 2026-12-02: threads exact, as Heavy's). A screw surface's outline seen along `v` (unit):
// where its normal is square to v, worked out in closed form (no search) at `samples` points across the radii
// rhoLo..rhoHi of each turn's two branches, kept where its height along the axis (from c) is within zLo..zHi. Each
// branch is cut where it leaves that range.
std::vector<std::vector<manifold::vec3>> helixOutline(const Surface &h, manifold::vec3 v, double rhoLo, double rhoHi, double zLo,
                                                      double zHi, int samples);
// The edge where two marked surfaces meet, through `chain` (corners on it, in order): points at most `step` apart, each
// put on both surfaces (Newton steps on both). Empty if any doesn't land on both to `tol`. `sag` (if given): how far the
// chain's flats stray from it (the farthest flat middle from its point on the edge). With `flat` (a drawing's 2D place
// for a point): more points between where the drawn line between two strays more than `flatTol` from the edge's own
// (its point half way), so the points are dense only where the edge, as drawn, bends (2026-12-02).
std::vector<manifold::vec3> edgeExact(const Surface &s1, const Surface &s2, const std::vector<manifold::vec3> &chain, double step,
                                      double tol, double *sag = nullptr,
                                      const std::function<manifold::vec2(const manifold::vec3 &)> &flat = {}, double flatTol = 0,
                                      const std::vector<Surface> *endsOn = nullptr);   // endsOn[0], [1]: other surfaces at each end
// Each triangle's surface, placed (unknown where the triangle has none), in GetMeshGL64's triangle order.
std::vector<Surface> surfacesOf(const manifold::Manifold &body);
bool hasTable(std::uint32_t shape);
// True when the shape's table has a Blend corner (Chamfer's Corner Type: Blend) with its surface.
bool hasBlend(std::uint32_t shape);
// A loaded shape's table (its rows already placed: a shape read from a file has no move of its own).
void keepTable(std::uint32_t shape, std::vector<Surface> rows);

// A body's marks as bytes ("TCMARKS1", the distinct surfaces, then each triangle's row or none, in GetMeshGL64's
// order); empty when it has none. readMarks reads them back (each triangle's surface, Unknown where none); false if
// the bytes aren't marks or are cut short. `used` gives how many bytes they took.
std::string writeMarks(const manifold::Manifold &body);
// `row`: each triangle's row among the saved surfaces (UINT32_MAX: none).
bool readMarks(std::string_view bytes, std::size_t triangles, std::vector<Surface> &each, std::vector<std::uint32_t> &row,
               std::size_t &used);

// A marked surface as the engines share it (ExactSurface); unknown -> Other.
ExactSurface exact(const Surface &s);
// And back (2026-12-01: an imported or fitted solid's faces, as OpenCascade names them); Other -> Unknown.
Surface fromExact(const ExactSurface &s);
// The exact curve where two marked surfaces meet, for the line between them running through `pts` (its vertices in
// order; a loop ends on its first again): a line (two planes; a plane along a cylinder's axis or touching it; two cylinders side by side), a circle (a plane
// square to a cylinder's, cone's or torus's axis; a plane through a sphere; a cylinder meeting a cone, sphere or torus
// on its axis). Anything else is Other: worked out from the surfaces alone, never fitted to the points.
ExactCurve curveBetween(const Surface &s1, const Surface &s2, const std::vector<manifold::vec3> &pts);
// Where curve `e` (a line or circle) crosses surface `s`, nearest `near` within `window` mm along it, exactly (the
// surfaces' own distance brought to nothing, not the mesh's corner); false when it doesn't cross there.
bool meetOn(const ExactCurve &e, const Surface &s, manifold::vec3 near, double window, manifold::vec3 &at);

// OMAMAKE_CURVE_CHECK: the body checked as the feasibility probe did (every marked triangle's corners on its surface
// within the facets' sag, its normal within 6 degrees; every line between two surfaces, one curved, on both), one log
// line. Nothing when the switch is off.
void check(const manifold::Manifold &body, const char *what);
bool checking();
bool tinting();

} // namespace omamake::lite::curves
