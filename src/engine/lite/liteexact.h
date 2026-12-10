#pragma once
// Lite's Project on a body's exact solid (owner, 2026-11-26: Lite's Project must give "real curves" — lines, arcs,
// circles and curves — as the Heavy engine's does). A Lite body opened or imported from an exact solid (Import STEP,
// a Heavy-saved body, Fit Curved Surfaces) is drawn from that solid's own triangles, so its faces, edges and corners
// lie where the solid's do. These find, by where they lie, which of the solid's (numbered as the Heavy engine's mesh
// numbers them) is the one the person clicked in Lite's mesh.

#include "engine/engine.h"

#include <vector>

namespace omamake::lite {

// How far (mm) a part may lie from the one it's taken for: the two drawings of one face can differ by the drawing's
// own sag on a curve.
double matchTolerance(const Mesh &exact);

// The exact mesh's face covering the same ground as Lite's face `face` (each lies within tol of the other), or -1.
int matchFace(const Mesh &lite, int face, const Mesh &exact, double tol);

// The exact mesh's edges that together run along Lite's edge `edge` (every point of each on it, and every point of it
// on one of them): usually one, more where Lite drew two exact edges as one. Empty when they don't cover it.
std::vector<int> matchEdges(const Mesh &lite, int edge, const Mesh &exact, double tol);

// The exact mesh's corner at Lite's corner `corner`, or -1.
int matchCorner(const Mesh &lite, int corner, const Mesh &exact, double tol);

// A Lite-made body (no exact solid): its corners are where its tools put them, at full precision, so a curve drawn as
// flats has every corner on the true line or circle. A run of such corners laid flat on a sketch (closed: a loop),
// read back as the lines, arcs and circles it was made from: each as long as every corner stays within `eps` of it
// (an arc needs 4 corners, one way round, and a radius under `most`). `smooth` (if given): how many runs of 3 or more
// short flats bending gently none of those fit (a curve that is no circle, drawn as flats; they come out as lines).
// `curves` > 0 (2026-11-26): each such run is splines instead, each turning at most a quarter turn (a clamped cubic B-spline on uniform knots through
// its corners within kProjectFit, never more than `curves` off the flats between them); a run no spline fits stays lines.
std::vector<FlatPiece> flatPieces(std::vector<Point2> pts, bool closed, double eps, double most, int *smooth = nullptr, double curves = 0);

// A shadow's loops (corners joined from more than one drawing of a curve, as where a body's wall and another's lie on
// one outline) read back onto the curves the bodies' own edges are: `edges` each edge's corners laid flat (`closed`
// per edge), read exactly (flatPieces, `eps`) into a catalogue of lines, arcs and circles with their corners. Each run of
// a loop lying along one of those within `tol` (the drawing's own stray) is that curve, ending where the next one
// starts: at a corner of both, else where the two cross. Runs along no edge (a curved wall's outline seen from the
// side) are read off their own corners (flatPieces at `tol`). `free` (if given): how many runs lay along no edge.
// `outlines` (2026-11-27): curves no edge draws but a round face's outline follows (a sphere's rim seen from any side,
// a cylinder's side lines, a torus's), each exact, with how far the face's flats lie inside it (`room`); a run along
// one within that is that curve. `exact` (2026-11-27, TrueCurve): per edge, its pieces worked out from its exact curve
// (flatOfCurve); an edge with some is read so, not off its corners.
struct Outline {
    bool round = false;    // a whole circle (c, r), else the line a to b
    Point2 a, b, c;
    double r = 0;
    double room = 0;
};
// A curve that is no line or circle, known exactly as points along it (a thread's helix edge, a screw surface's outline
// seen from the side; 2026-12-02): a run along it within `room` is that curve, drawn as a spline through its own
// points between where the run starts and ends. `edge`: a body's edge (its ends are corners).
struct Path {
    std::vector<Point2> pts;
    double room = 0;
    bool edge = false;
};
std::vector<std::vector<FlatPiece>> snapLoops(const std::vector<std::vector<Point2>> &loops, const std::vector<std::vector<Point2>> &edges,
                                              const std::vector<bool> &closed, double eps, double tol, double most, int *free = nullptr,
                                              const std::vector<Outline> &outlines = {},
                                              const std::vector<std::vector<FlatPiece>> *exact = nullptr,
                                              const std::vector<Path> *paths = nullptr);

} // namespace omamake::lite
