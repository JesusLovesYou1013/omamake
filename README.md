# OmaMake

A parametric 3D CAD program made for [Omarchy](https://omarchy.org), and for any Linux system.

**Status: version 0.54.** Sketch mode is about 95% done. Extrude, Revolve, Chamfer, Fillet and Thread are the modelling tools so far, with all of Fusion 360's construction planes, and any step can be edited from the Timeline. A low-power mode on a second, lighter geometry engine is being built. The Timeline scrubs back and forth over every step, also in files opened from disk, and shows a chamfer, fillet or extrude growing as you drag. The other modelling tools are next.

## What works so far

- **The view.** Orbit, pan and zoom, a view cube, a floor grid, studio-style lighting, dark and light looks (or the current Omarchy theme), and see-through backgrounds that follow OmaSkins.
- **Search for every command** with S (when no text box has the cursor) or Ctrl+Space (anywhere, also while typing; again to close it). It offers only what fits the mode you're in, shows nothing until you type, and puts the likeliest first, so one letter is usually enough (in a sketch, L then Enter draws a Line, R a rectangle).
- **The Browser**, the design's tree on the left: nested components, bodies, sketches and each component's origin, with an eye on every row to show or hide it.
- **The origin**: centre point, axes and planes you can hover and select. Planes come in two styles, Cross (full size, through the centre) or Cube Corner (smaller, plus side only), for all of them or each one.
- **Sketches.** Triple-click an origin plane, a flat face or empty space to start one; two quick Esc presses or Finish Sketch to leave, and the view flies back to where it was. Double-click a sketch in the Timeline or the Browser to go back into it. Inside: every Fusion 360 sketch drawing tool, each under Fusion's own name: Line, Midpoint Line, 2-Point, 3-Point and Center Rectangle, Center Diameter, 2-Point, 3-Point, 2-Tangent and 3-Tangent Circle, 3-Point, Center Point and Tangent Arc, Inscribed, Circumscribed and Edge Polygon, the five Slots, Fit Point and Control Point Spline, Conic Curve, Ellipse, Point, Text, Mirror (across any line or axis, held by Symmetry), Circular and Rectangular Pattern, Fillet, the three Chamfers (click corner after corner, or select a shape and do every corner at once), Offset (drag its arrow out or in, or type the distance), Trim, Extend, Break, Sketch Scale, Blend Curve and Move/Copy. Each makes the constraints that keep its shape, and options like a fillet's radius or a polygon's sides sit in a small box under the sketch bar. Drag a circle's edge to resize it. Snapping onto points, the origin, the middles of lines (a small triangle shows) and anywhere along lines, arcs and axes (and lines within 2° of level or upright), with the matching constraints made for you; drag points, lines or whole selected shapes (double-click a line to select its shape) and the rest follows as little as it must, snapping onto points, corners, middles and lines just as drawing does and staying held where you drop them; constraints Coincident, Collinear, Midpoint, Fix/UnFix, Parallel, Perpendicular, Horizontal/Vertical, Equal, Symmetry, Tangent and Concentric (pick before or after choosing one; the origin point and axes count too, which is how a sketch gets locked in place); Sketch Dimension for a line's length, an arc's radius, a circle's diameter, the distance between two points or a point and a line, the gap between two parallel lines or the angle between two lines, in inches unless you type another unit (`2.5`, `1 1/2`, `3in`, `60 mm`, `1' 6"`). Fully constrained lines turn grey, and selecting a point or line shows the constraints on it as small badges (hover one for its name; click badges to pick them and press Delete to take those constraints off, leaving the lines; Ctrl+Z brings them back).
- **Drawing and constraining.** Fusion 360's sketch tools and constraints by their Fusion names, sketch dimensions, a solver, closed profiles shaded as you draw, and construction lines.
- **Project.** Throw the whole model's outline, or any face's, flat or curved, straight onto a sketch as lines, arcs and circles. The whole model gives only its outside edge (one closed outline per separate piece, no holes or inner lines); a single face keeps its holes.
- **Importing.** STEP, STL and OBJ files come in as solids. Fit Curved Surfaces turns a mesh's facets into true cylinders, cones, spheres, fillets and threads, and asks whether the mesh is Low Poly or Low Res. Every real triangle is kept; only loose specks under 0.02 mm, not attached to the model, are dropped. It's been proven on one threaded part and a set of test models so far.
- **Extrude** (E in a sketch). Pull a closed sketch profile or a flat face into a new body, or join, cut or intersect with the bodies already there. A cut shows the solid it will leave while you drag, and keeps up on large imported parts. When a cut's outline lies right on a body's walls, the edges on a wall move 0.01 mm into empty space so the cut comes out clean, against every body it reaches.
- **Chamfer and Fillet** (Shift+C, Shift+F). Bevel or round edges, every edge of a face, or a single corner or cone tip, with a live preview you drag or type into. Equal, Two Distances and Distance and Angle chamfers; Constant Radius and Chord Length fillets. Sizes too big for the space keep cutting evenly until the cuts meet (a cylinder's two rims rounded to its radius make a sphere), and chamfers and fillets that run into each other blend in either order.
- **Revolve.** Turn a sketch profile or a face about an axis into a new body, or join, cut or intersect, like Extrude.
- **Thread.** Real modelled threads in holes or on shafts, picked from over 650 threads in 32 families (metric, unified, pipe, ACME, hose and hydraulic), with classes of fit and an extra 3D printing clearance on top.
- **Construction planes.** All eight of Fusion 360's kinds, plus a plane at right angles to an edge.
- **Editing the history.** Double-click a step in the Timeline to change it; every step after it is made again.
- **The Browser** can rename, delete and drag things into components, and a star on the Timeline makes a component the active one.
- **Keyboard Bindings.** Every function's keys, one set for Model Mode and one for Sketch Mode, recorded right in the window.
- **Two engines.** OpenCascade (exact surfaces) is the main engine; a lighter one built on Manifold (triangles) is coming for low-power machines. Each one opens the other's files. Both are frozen copies kept in `third_party/`, so a system update can't change OmaMake's results.
- **Exporting** a body, a component or the whole design as a STEP file (pick it first), and sketches as a DXF file for cutting shops: pick the side that faces you and which way is down, or just export as drawn, with the dimensions placed exactly where the sketch shows them if you like.
- **Esc.** One Esc steps out of the part of a tool you're in (a text box, a pick) without undoing or confirming anything; two quick presses leave the tool, and in a sketch they finish it.
- **Low memory guard.** If the system runs low on memory during heavy work, OmaMake stops, closes itself to protect the system, and offers the design back the next time it starts.
- **Saving.** Save and Save As (Ctrl+S, Ctrl+Shift+S, or search) write the whole design, its sketches, constraints and history to a packed `.omamake` file, in `~/Documents/OmaMake` unless you pick another folder, and open it again.
- **One history.** Every action is kept in order and Ctrl+Z steps back through all of them, in and out of sketches. The Timeline along the bottom shows it: a sketch is one point there, and inside a sketch you see only that sketch's own steps. Drag the marker back and forth to see the design as it was at any step; in an opened file the steps are rebuilt in the background while you keep working, and a faint fill shows how far they're ready.

## Building

Needs Qt 6 (base, declarative, quick3d, shadertools), oneTBB, zstd, ccache and mold. The two geometry engines, [OpenCascade](https://dev.opencascade.org) 7.9.3 and [Manifold](https://github.com/elalish/manifold) 3.4.1, come with OmaMake in `third_party/` and are built once (OpenCascade takes about an hour; see `third_party/README.md`):

```sh
third_party/build.sh
mkdir -p build && cd build
qmake6 .. && make -j2
./omamake
```

A new design starts empty. `OMAMAKE_TEST_CUBE=1 ./omamake` places a 12 inch cube to try faces on.

## Goals

- **Simple to look at, powerful underneath.** A near-empty screen like SolveSpace, with every feature you'd expect from Fusion 360 one search away.
- **Parametric history.** Every step is kept and can be edited later. No code to write.
- **Assemblies.** Nested components, joints between parts, and reference images, decals and notes kept right in the component tree.
- **Opens almost anything.** STEP, IGES, STL, 3MF, OBJ and more, with Fusion 360 `.f3d` files as a top priority.
- **Made for making.** 3D printing first, basic CAM later. Threads are real modelled geometry by default.
- **Looks good, runs light.** A pretty viewport with a simple-look switch for older hardware.
- **Extensible.** Features are plugins, and the geometry engine can be swapped behind one interface.

## License

GPL-3.0-or-later. See [LICENSE](LICENSE).
