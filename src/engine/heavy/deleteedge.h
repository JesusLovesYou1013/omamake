#pragma once

// Delete Edge (2026-12-11; an OmaMake extra): edges picked and deleted, the faces either
// side of each become ONE surface. Not a blend and not a fillet, and no bow: the surface the group's very outer edges
// make (its top and bottom edges, so a taper stays a taper and faces that were flat together stay
// flat. A split line from another CAD program (a 0.03 in straight band over a 0.40 degree draft, the owner's sprue)
// moves the faces 0.00025 in, far under what a 3D print shows. Both engines run this one code (the Lite engine through
// its exact solid, as Fit does).

#include <TopoDS_Shape.hxx>

#include <array>
#include <string>
#include <vector>

namespace deleteedge {

// `body` with the edges nearest each point of `at` (mm) deleted. Null, and why, when it can't be done (no edge near a
// point, an edge with a face on one side only, the outline of a joined face not closing, or a result that isn't a
// valid solid). `log`: what was done, a line a group.
TopoDS_Shape heal(const TopoDS_Shape &body, const std::vector<std::array<double, 3>> &at, std::string &why, std::string &log);

// Faces on a surface that turns (cone, cylinder, torus, ...) whose outline sits whole turns away from the angles of the
// circles on them: `body` with those outlines moved back by the whole turns (a copy; `body` itself is never changed),
// and how many faces moved. OpenCascade's fillet places its corner rounds at a circle's own angle, so a face a turn
// off gave an invalid round (owner's speaker mount v3, 2026-12-22: Delete Edge on the band under the top left four hub
// faces 2 pi off and the top's fillet came out chopped). The shape is the same; only how its faces are written changes.
TopoDS_Shape alignTurns(const TopoDS_Shape &body, int *moved = nullptr);

} // namespace deleteedge
