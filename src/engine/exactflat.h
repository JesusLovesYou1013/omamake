#pragma once
// Plan step 2 (2026-11-27, owner: the engines a black box, the tools OmaMake's own): an exact edge (ExactCurve, from
// either engine's exactShape) laid flat on a sketch, worked out from the curve alone, the same for both engines.

#include "engine/engine.h"

#include <vector>

namespace omamake {

// The edge seen straight down on the plane, in the plane's (u, v): a line -> a line (a point when it runs along the
// plane's normal); a circle seen down its axis -> a circle, or the arc from a round to b counter-clockwise (the side
// `mid`, any point of the edge, lies on); a circle seen edge on -> the straight line it covers. False (nothing added)
// for anything else (a circle seen at a slant is part of an ellipse; Other): the caller reads it some other way.
bool flatOfCurve(const ExactCurve &e, const double mid[3], const Placement &plane, std::vector<FlatPiece> &out);

// A face seen edge on is the stretch of line it covers: its edges' straight shadows that lie on one line (within eps)
// joined where they overlap or touch, one line each, in the order their first piece came (2026-11-27, both engines).
std::vector<FlatPiece> joinedLines(const std::vector<FlatPiece> &lines, double eps);

} // namespace omamake
