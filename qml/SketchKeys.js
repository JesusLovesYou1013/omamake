.pragma library

// Sketch tools' search letters (owner, 2026-10-30): `letter` is what that one letter typed in the search
// picks first (a tool's own plain key, so typing "l" picks Line as L does). The keys themselves are in
// DefaultKeys.js, the one table of default keys.
var keys = {
    "Line": { letter: "l" },
    "Sketch Dimension": { letter: "d" },
    "Conic Curve": { letter: "q" },
    "Fillet": { letter: "f" },
    "Offset": { letter: "o" },
    "Trim": { letter: "t" },
    "Break": { letter: "k" },
    "Move/Copy": { letter: "m" },
    "Toggle Construction": { letter: "x" },
    "Horizontal/Vertical": { letter: "h" },
    "Coincident": { letter: "" },
    "Tangent": { letter: "" },
    "Curvature": { letter: "" },
    "Equal": { letter: "" },
    "Parallel": { letter: "" },
    "Perpendicular": { letter: "" },
    "Fix/UnFix": { letter: "" },
    "Midpoint": { letter: "" },
    "Concentric": { letter: "" },
    "Collinear": { letter: "" },
    "Symmetry": { letter: "" }
}

// A command with its search letter put in (the rest left as they are).
function apply(command) {
    var k = keys[command.name]
    if (!k)
        return command
    var out = Object.assign({}, command)
    if (k.letter !== undefined)
        out.letter = k.letter || undefined
    return out
}
