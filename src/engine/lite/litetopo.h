#pragma once
// A Lite body's faces, edges and points, read from its triangles (Lite bodies are triangles only; a mesh has no true
// faces, so they are rebuilt). Shared by the drawing (LiteEngine::mesh) and the tools that work on edges and faces
// (Chamfer, Fillet, Thread).
//
//   face  = triangles joined across smooth edges (bending under 20 degrees) that come from the same shape (Manifold's
//           original ID: one extrude's round side, one fillet's round), or that lie flat on each other. A round
//           added by Fillet is a face of its own beside the flat faces it touches, as the Heavy engine's (2026-11-26).
//   edge  = a chain of the lines between two faces (or a free line) from corner point to corner point, or a loop
//   point = a corner: where 1 or 3 or more of those lines meet
//
// Numbered by where they are, never by the triangles' order (Manifold sorts triangles as it builds, so a body saved
// and loaded, or handed to another engine, comes back with them in another order): faces by their smallest corner,
// their middle, their triangle count; points by their place (x, then y, then z); edges by their first point, then
// their second (each edge read from its smaller end; a loop from its smallest point, toward its smaller neighbour).

#include "engine/engine.h"

#include <manifold/manifold.h>

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace omamake::lite {

constexpr double kOutlineAngleDeg = 20.0;

struct Topo {
    std::vector<manifold::vec3> pos;        // each vertex
    std::vector<std::uint32_t> tri;         // 3 corners a triangle
    std::vector<manifold::vec3> normal;     // each triangle's
    std::vector<std::uint32_t> source;      // each triangle's shape (Manifold's original ID)
    std::vector<std::uint32_t> face;        // each triangle's face number
    std::uint32_t faceCount = 0;
    double size = 0;                        // the body's box diagonal (mm): how finely its rounds are made
    int rule = 2;                           // the face rule it was grouped by (setFaceRule)
    std::vector<std::vector<std::uint64_t>> edges;   // vertex chains; a loop ends on its first vertex again
    std::vector<std::uint64_t> points;
    // A corner's true place (2026-12-02): where the three marked surfaces round it meet, worked out on them
    // (curves::cornerOf), as Heavy's exact corner; only those that differ from their vertex are kept. A thread's flank
    // meets a circle almost edge on, so its triangles' 0.015 mm sag slides the vertex about 0.3 mm round the circle;
    // the corner a person sees, picks and measures is this one. at() gives it (the vertex itself if none).
    std::unordered_map<std::uint64_t, manifold::vec3> corner;
    // Sliver triangles joined to a neighbouring face (2026-12-02): each takes the true surface of the triangle named
    // here (litetopo.cpp, "Slivers"). Read a body's marks through marksOf (liteengine.cpp), never surfacesOf alone.
    std::unordered_map<std::uint32_t, std::uint32_t> markFrom;
    manifold::vec3 at(std::uint64_t v) const {
        const auto found = corner.find(v);
        return found == corner.end() ? pos[v] : found->second;
    }
    // The triangles on the line between two vertices (one each side; one alone on a free line).
    std::vector<std::size_t> trianglesOn(std::uint64_t a, std::uint64_t b) const;
    // The triangles round a vertex.
    std::vector<std::size_t> trianglesAt(std::uint64_t v) const;

    // The triangles round each vertex (CSR), in triangle order. 32-bit, and no table of lines kept (the line's
    // triangles are found among its first vertex's): a body's topology is held beside it while it is drawn and picked,
    // so it is kept small (2026-11-26: about 70 bytes a triangle, was 140).
    std::vector<std::uint32_t> vertexTriStart, vertexTris;
    std::uint64_t key(std::uint64_t a, std::uint64_t b) const {
        return a < b ? (a << 32) | b : (b << 32) | a;
    }
};

// Faceted shapes (2026-11-26, Import STEP and Import Mesh in Lite): an imported body's faces are the file's own (a
// STEP file's faces; a mesh's flat areas, each other facet its own face, as the Heavy engine imports them), carried
// as Manifold's face IDs on one shape ID marked here. Their triangles join only within one face, whatever they bend.
// Marked for the run of the program (shape IDs are never reused); a body loaded from bytes marks its own new ID.
void markFaceted(std::uint32_t shape);
bool isFaceted(std::uint32_t shape);

Topo topology(const manifold::Manifold &body);
// A flat face as GeometryEngine::faceProfile gives one (the Heavy engine's from its exact face): the sheet it lies on,
// its normal out of the body, its outline in that sheet (the outside first, then its holes), here the lines round the
// edge of its own triangles, every point as it is. Flat as Lite's imported flats are (liteimport.cpp, flatAreas): every
// triangle within kMeshFlatDegrees of the face's normal, every corner within max(0.02 mm, size / 100000) of its plane.
// False, and why in words for the log, when it is curved or can't be read.
bool faceOutline(const Topo &t, int face, Placement &place, Profile &profile, std::string &why);
// The drawing: flat-shaded triangles, the lines between faces, faces, edges and points as Topo numbers them.
Mesh meshOf(const Topo &t);

} // namespace omamake::lite
