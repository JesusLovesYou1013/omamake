#pragma once
// Import Mesh and Import STEP in the Lite engine (owner, 2026-11-26: "do step and mesh import next").
//
// Mesh (STL binary or text, OBJ): read here, Manifold and this file only. Cleaned as the Heavy engine's Import Mesh
// cleans it (meshsolid.cpp `read`): points closer than a hundred-millionth of the model joined, doubled triangles and
// slivers gone, every triangle turned to agree with its neighbours and outward, floating specks under kDetachedSpeck
// dropped. Faces as the Heavy engine makes them: joined triangles within 1 degree of an area's first triangle and
// 0.02 mm (or a hundred-thousandth of the model) of its plane are one flat face; every other facet is a face of its
// own. The points are kept exactly (the Heavy engine also lays each flat face onto its averaged plane: at most that
// 0.02 mm apart).
// STEP: read through the Heavy engine's own reader (steptriangles.h, "OpenCascade for reading only"), its faces kept.
//
// Either way the body is one Lite shape whose faces are the file's (litetopo.h, faceted shapes).

#include "engine/heavy/steptriangles.h"

#include <manifold/manifold.h>

#include <string>

namespace omamake::lite {

constexpr double kMeshFlatDegrees = 1.0;    // as the Heavy engine's flatAreas
constexpr double kDetachedSpeck = 0.02;     // mm, as meshsolid.h

// False, and why, if the file can't be read or holds no triangles. `out`: the faces the Heavy engine's Import Mesh
// makes (meshsolid::flatLayout, 2026-12-04: the same code, so both engines give the same faces, planes and points),
// each face marked as its plane. `source`: the file's own triangles as cleaned, before any point was moved (what Fit
// Curved Surfaces works from, as the Heavy engine's does).
bool readMeshFile(const std::string &path, FacedTriangles &out, std::string &why, FacedTriangles *source = nullptr);
// Triangles with faces made a Lite body: one faceted shape. Empty, and why, if they don't close round a solid.
manifold::Manifold facedBody(FacedTriangles &&triangles, std::string &why);

} // namespace omamake::lite
