#pragma once
// Model Chamfer and Model Fillet in the Lite engine (owner, 2026-11-26: "implement fillet and Chamfer in Lite, and
// make sure it stays fast"): Manifold only, never OpenCascade. The Heavy engine's own way for an edge its native
// chamfer can't do (chamfer.h, "runs through"), used for every edge here: the cross-section the bevel or round has
// (the corner, its ends on each face; a round's arc between them) swept along the edge, or turned about a round rim's
// axis, and cut away (added, on an inside edge); past an end another face closes, trimmed by that face. Corners where
// three or more done edges meet: a flat patch (Chamfer corner) or a ball (rounds), as the exact engine makes them.
// A point (corner) picked: a flat across its equal-angle axis, or a ball tangent to its faces.
// Lite's bodies are triangles: a round is stepped as the Heavy engine draws its own, its volume kept true (litechamfer.cpp,
// roundStep, fairRadius); viewing and editing only (Lite in low-power mode); an export
// will be worked out again in full as a true solid (planned, see ENGINE-HANDOFF "Low-power mode").

#include "engine/engine.h"
#include "engine/lite/litetopo.h"

#include <manifold/manifold.h>

#include <string>
#include <vector>

namespace omamake::lite {

// `body` (its topology `topo`) with the edges and points done; empty and why when nothing could be done.
manifold::Manifold chamfer(const manifold::Manifold &body, const Topo &topo, const std::vector<ChamferEdge> &edges,
                           ChamferCorner corner, ChamferReport &report, std::string &why);
// As GeometryEngine::chamferSections.
std::vector<std::vector<double>> chamferSections(const Topo &topo, const std::vector<ChamferEdge> &edges);
std::vector<int> faceEdges(const Topo &topo, int face);
std::vector<int> tangentChain(const Topo &topo, const std::vector<int> &edges);
// The edges of `now` on faces lying where `after` has a face `before` hadn't (before null: all of after's).
std::vector<int> featureEdges(const Topo &now, const Topo *before, const Topo &after);

} // namespace omamake::lite
