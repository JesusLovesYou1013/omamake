#pragma once

#include <cstddef>
#include <functional>
#include <vector>

// The profile finder (owner, 2026-10-30): which areas a sketch's lines, arcs and curves close
// off, as Fusion's profiles (two overlapping circles: three profiles; a circle inside a
// rectangle: the ring and the disc), and where lines nearly meet but don't (Find Profile Gaps).
// Works on plain point chains in the sketch's own flat coordinates (mm), so it knows nothing
// of the engine or the solver.
namespace profiles {

struct P {
    double u = 0, v = 0;
};
using Path = std::vector<P>;
// The exact line, arc or curve behind a path (2026-12-01): the point at s, its place among the path's points (point
// k at s = k, part way between two a fraction, on the true curve). Empty: the path is taken as drawn (straight).
using Exact = std::function<P(double)>;

// A closed area: its outline (anticlockwise) and the islands cut out of it (each its own
// profile too). area: what's left, in mm².
struct Profile {
    Path outer;
    std::vector<Path> holes;
    double area = 0;
};

// Where two lines come within the gap distance of each other without touching, and aren't
// joined to each other nearby either: the nearest point of each (a, b).
struct Gap {
    P a, b;
    double size = 0;
};

struct Result {
    std::vector<Profile> profiles;
    std::vector<Gap> gaps;
    // The sketch had more than kMostClosePairs pairs of segments within the gap distance of each other, or needed
    // more than kMostWalked steps to check them (thousands of projected curves, 2026-11-26), so only loose ends were
    // looked at for gaps, not two lines running close.
    bool onlyEnds = false;
    // Points put on curves where two crossed only as drawn (exact given to find()), and how many rounds that took.
    std::size_t added = 0;
    int rounds = 0;
    std::size_t copies = 0;     // pieces left out as copies of another (withoutCopies, profiles.cpp)
};
// How many pairs of segments within the gap distance find() will look at for gaps between two lines (each may need a
// walk along the lines); past that, loose ends only (Result::onlyEnds).
constexpr std::size_t kMostClosePairs = 200000;
// How many points the walks along the lines (is this close pair joined near by?) may step through, all told, before
// find() gives up on gaps between two lines and looks at loose ends only: about a second on the test machine (34
// million a second; the 5000-piece bottom face of a big model takes 15 million).
constexpr std::size_t kMostWalked = 40000000;

// paths: every normal (not construction, not helper) line, arc and curve as a chain of
// points. Closer than `touching` counts as joined; gaps are up to `gapMax` across.
// groups (one per path, or empty): paths sharing a group above 0 are never a gap to each
// other (one piece of text: its letters' own narrow strokes and spacing aren't for fixing).
// gapMax 0: profiles only, no gaps looked for (quicker, for the shading).
// exact (one per path, or empty): each path's true curve. Where two paths' straight steps cross but their true
// curves don't (two curves that touch, a thread's runout blending into its crest circle; two copies of one circle),
// those steps are split at true points of their curves, again until they no longer cross: no false corner, no
// sliver area of a step's bow. A true crossing is kept as drawn.
Result find(const std::vector<Path> &paths, double gapMax = 1.0, double touching = 1e-4,
            const std::vector<int> &groups = {}, const std::vector<Exact> &exact = {});

// A profile cut into triangles (its holes left out), as indices into its points: the outline's
// first, then each hole's in turn. Empty if it can't be (a self-crossing outline).
std::vector<int> triangles(const Profile &profile);

// Is p inside the profile (in its outline, not in a hole)?
bool contains(const Profile &profile, P p);

} // namespace profiles
