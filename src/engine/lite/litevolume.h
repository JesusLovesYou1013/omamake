#pragma once
// A Lite body's volume from its true surfaces, not its triangles (owner, 2026-12-03: "calculating its volume based on
// the logical dimensions rather than the rendered dimensions"). The divergence theorem: the volume is a third of the
// flux of (p - o) out through every face, worked out on each face's own true surface (its mark), the triangles only
// cutting it into pieces. Each piece is its triangle carried onto the surface in the surface's own (u, v), integrated
// there (Gauss, 16 points); where the triangle's side is a face's border, the thin strip between that side carried
// onto the surface and the true edge (where the two surfaces meet) is added too (Green's theorem round it), so the
// faces close up on the true edges and corners. Exact to rounding for planes, cylinders, cones, spheres and tori;
// thread flanks and swept or turned sketch curves to their curves' own accuracy.

#include "engine/lite/litecurves.h"
#include "engine/lite/litetopo.h"

#include <string>
#include <vector>

namespace omamake::lite {

// The volume (mm3) of a closed body whose every triangle carries a mark (`marks`, one per triangle, as marksOf gives
// them). False, with why, when one can't be done this way (an unknown or swept round surface, a side with no
// neighbour, a point that won't settle onto two surfaces): then use the triangles' way.
bool surfaceVolume(const Topo &topo, const std::vector<curves::Surface> &marks, double &volume, std::string &why);

} // namespace omamake::lite
