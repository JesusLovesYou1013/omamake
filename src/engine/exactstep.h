#pragma once
// STEP written straight from a body's exact faces, edges and corners (ExactShape, engine.h; parity item 4, 2026-12-10).
// The Lite engine knows each face's true surface and each edge's true curve; this builds the solid from them and
// writes it the way the Heavy engine writes its own (the same STEP writer, every surface as an exact spline), so Lite
// needn't make the whole design again in the Heavy engine to export it. OpenCascade only writes the file here, as it
// only reads one on Import STEP (steptriangles.h). Defined in heavy/exactstep.cpp.

#include "engine/engine.h"

#include <array>
#include <string>
#include <vector>

namespace omamake {

struct ExactStepBody {
    ExactShape shape;
    // Points on each edge's true curve from its end a to its end b (GeometryEngine::exactEdgePoints), one list for
    // each of shape.edges; an edge that is neither a line nor a circle is made from them.
    std::vector<std::vector<std::array<double, 3>>> edgePoints;
    double volume = 0;   // the engine's own volume of the body (mm3): the written solid must hold the same
};

// The bodies written to `path` (in mm) as one shape. False, and why (which face or edge, and what about it), when a
// face's surface or an edge's curve isn't one this can make exactly, or the solid made doesn't check out (not closed,
// not valid, or its volume more than 0.001 % off the engine's): nothing is written then, and the caller exports
// another way. `log` gets a line on what was made and how close it came.
bool writeExactStep(const std::vector<ExactStepBody> &bodies, const std::string &path, std::string &why, std::string &log);
// One body's solid made the same way, as the Heavy engine's saved bytes (saveBody). False, and why, as above.
bool exactSolidBytes(const ExactStepBody &body, std::string &bytes, std::string &why, std::string &log);

} // namespace omamake
