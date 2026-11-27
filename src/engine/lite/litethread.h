#pragma once
// Thread in the Lite engine (owner, 2026-11-25): Manifold only, never OpenCascade. The same thread as the Heavy
// engine's: its quick preview already cut the grooves with Manifold from the profile swept along the helix
// (thread::grooveTriangles); here the rest is made with Manifold too: the round face read from the triangles, the bores,
// countersinks, turn-downs, chamfer rings and end cones as Manifold shapes. Lite's bodies are triangles, so the thread
// is too (96 sides a circle, 48 steps a turn); viewing and editing only: an export will be worked out again in full as
// a true solid with real curves, matched against the Heavy engine's output (planned; see engine/cores.h).

#include "engine/engine.h"

#include <manifold/manifold.h>

#include <string>
#include <vector>

namespace omamake::lite {

// The round face `face` of `body` (as `shown`, the body's own Lite mesh, numbers its faces): a whole cylinder of
// triangles round one axis. False and why if it isn't one.
bool threadSite(const manifold::Manifold &body, const Mesh &shown, int face, bool fromEnd, ThreadSite &out, std::string &why);

// Every cut's values as text: the same text, the same threads (each site's shapes made once a kind, and the engine's
// last threaded body taken again for the same cuts).
std::string cutsKey(const std::vector<ThreadCut> &cuts);

// `body` with every cut's thread made, or an empty Manifold and why.
manifold::Manifold thread(const manifold::Manifold &body, const Mesh &shown, const std::vector<ThreadCut> &cuts, std::string &why);

} // namespace omamake::lite
