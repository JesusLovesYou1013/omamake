#pragma once
// GB-093 wall clearance for a cut's profile (GeometryEngine::clearWalls, engine.h), one piece of code for both engines
// (2026-11-26, owner: "the 2 engines mirror each other"): each engine hands over its bodies' triangles, this moves
// the profile's steps that lie on their walls into the empty side. Moved unchanged from the Heavy engine.

#include "engine/engine.h"

#include <chrono>
#include <cstddef>
#include <string>
#include <vector>

namespace omamake {

// A triangle of a body (mm, the model's own frame), anticlockwise seen from outside the material. `flat`: it lies on a
// flat face (only those make a wall); `pad`: how far the true surface may stand off it (a curved face's deflection).
struct WallTriangle {
    double p[3][3] = {};
    bool flat = true;
    double pad = 0;
};
// A face the engine has no triangles for, as its box (mm): it stops a move across it and is on no wall.
struct WallBox {
    double lo[3] = {}, hi[3] = {};
};

// As clearWalls: `profile` changed in place, the log line back (empty when no step lay on a wall). `bodyCount`: how
// many bodies the triangles came from (for the line); `started`: when the engine began collecting them (for its time).
std::string clearWallsOn(Profile &profile, const Placement &place, double from, double to, std::size_t bodyCount,
                         const std::vector<WallTriangle> &triangles, const std::vector<WallBox> &boxes, double gap,
                         std::chrono::steady_clock::time_point started);

} // namespace omamake
