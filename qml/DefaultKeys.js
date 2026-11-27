.pragma library

// Default key bindings: edit here to change a default
//
// The one table of OmaMake's default keys (GB-097). Every Shortcut, the command search's key column and the
// Keyboard Bindings window read their keys through Main.qml's keysOf(), which takes the owner's own binding
// (omamake.conf, [keys]) when there is one and otherwise the default from here. So a first run (nothing saved
// yet) and Restore Defaults (everything saved is dropped) both use exactly this table.
//
// Keys are written as a Shortcut's sequence: "Ctrl+Shift+S", "Alt+P", "Shift+H", "P", "Space". A function
// left out has no key by default. A function that works in both modes can have its own keys in each, written
// { model: "Ctrl+E", sketch: "E" } (the window's "Same" then starts unticked); a plain string is the same keys in
// every mode it works in. Each function is named by its id (Main.qml commandId()):
//   - a command's name ("Extrude", "Save As");
//   - "sketch:" + the name for a sketch-only command ("sketch:Line"); the sketch's Fillet and Chamfer share
//     names with the model's, so the prefix keeps them apart;
//   - "sketch:" + a family's name for that family's default kind ("sketch:Rectangle", Families.js);
//   - Undo, Redo, Command Search and Repeat Last Tool (Main.qml keyExtras).
// No two functions may share a key in the same mode; one Model only and one Sketch only may share one, as
// Shift+C and Shift+F below (the Keyboard Bindings window checks each mode on its own). Esc is never a binding; Ctrl+Space, Delete and Backspace stay fixed.
//
// Sketch keys (owner, 2026-10-30): every drawing tool and constraint has one; they work only inside a sketch.
//   plain letter   drawing and modifying (Fusion's own where it has one: L R C D T O X M, P Project)
//   Shift+letter   constraints
//   Alt+letter     the less used drawing and modifying tools
// Ellipse has no key, as in Fusion (search only). Free on purpose: I (Fusion's Measure), V (Fusion's Toggle
// Visibility); Alt+V is the desktop's dictation key.
var defaults = {
    // Both modes
    "Load": "Ctrl+O",
    "Save": "Ctrl+S",
    "Save As": "Ctrl+Shift+S",
    "Quit OmaMake": "Ctrl+Q",
    "Undo": "Ctrl+Z",
    "Redo": "Ctrl+Y",
    "Command Search": "S",                 // Ctrl+Space also opens it, always (fixed)
    // E is Extrude, as in Fusion, in the model and in a sketch (owner, GB-083: in a sketch it finishes the
    // sketch and starts Extrude with the profile areas selected in it).
    "Extrude": "E",

    // Model (owner, pt157u, GB-055: Fusion has F for Fillet and none for Chamfer; F is the sketch's Fillet here)
    "Fillet": "Shift+F",
    "Chamfer": "Shift+C",
    // Revolve (owner, GB-098): Fusion gives it no key. R itself, Shift+R and Alt+R are the sketch's (Rectangle,
    // Perpendicular, Rectangular Pattern); Ctrl+R is bound nowhere else, in either mode.
    "Revolve": "Ctrl+R",

    // Sketch: drawing and modifying
    "sketch:Line": "L",
    "sketch:Project": "P",                 // Fusion's P (owner, 2026-11-18)
    "sketch:Sketch Dimension": "D",
    "sketch:Conic Curve": "Q",
    "sketch:Fillet": "F",
    "sketch:Offset": "O",
    "sketch:Trim": "T",
    "sketch:Break": "K",
    "sketch:Move/Copy": "M",
    "sketch:Toggle Construction": "X",
    "sketch:Midpoint Line": "Alt+L",
    "sketch:Point": "Alt+P",
    "sketch:Text": "Alt+T",
    "sketch:Mirror": "Alt+M",
    "sketch:Circular Pattern": "Alt+C",
    "sketch:Rectangular Pattern": "Alt+R",
    "sketch:Extend": "Alt+E",
    "sketch:Sketch Scale": "Alt+S",
    "sketch:Blend Curve": "Alt+B",
    "sketch:Find Profile Gaps": "Alt+G",
    "Repeat Last Tool": "Space",           // the last sketch tool or constraint again (Fusion's Repeat Last Command)

    // Sketch: a family's key draws its default kind (Families.js)
    "sketch:Rectangle": "R",
    "sketch:Circle": "C",
    "sketch:Arc": "A",
    "sketch:Polygon": "G",
    "sketch:Slot": "U",
    "sketch:Spline": "B",
    "sketch:Chamfer": "Alt+F",

    // Sketch: constraints
    "sketch:Horizontal/Vertical": "Shift+H",
    "sketch:Coincident": "Shift+C",
    "sketch:Tangent": "Shift+T",
    "sketch:Curvature": "Shift+U",         // a bend that carries on
    "sketch:Equal": "Shift+E",
    "sketch:Parallel": "Shift+P",
    "sketch:Perpendicular": "Shift+R",     // a Right angle
    "sketch:Fix/UnFix": "Shift+F",
    "sketch:Midpoint": "Shift+M",
    "sketch:Concentric": "Shift+O",        // O inside O
    "sketch:Collinear": "Shift+I",         // In line
    "sketch:Symmetry": "Shift+S"
}

// A function's default keys: a sequence ("" for none), or { model, sketch }.
function of(id) {
    return defaults[id] || ""
}
