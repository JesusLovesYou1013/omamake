# OmaMake's frozen engines

OmaMake carries its own copies of its two geometry engines. A system update cannot change them, so OmaMake's results change only when we change them on purpose.

| Engine | Version | Source | License |
|---|---|---|---|
| Lite: TrueCurve, our derivative of Manifold | Manifold 3.4.1 (tag `v3.4.1`) | `truecurve/` | Manifold's code Apache-2.0 (`truecurve/LICENSE`, kept); our changes GPL-3.0-or-later (`truecurve/TRUECURVE.md`) |
| Lite: Clipper2 (Manifold's 2D library) | commit `46f6391` (2026-03-05), the one Manifold 3.4.1 pins | `clipper2/` | Boost Software License 1.0 (`clipper2/LICENSE`) |
| Heavy: OpenCascade | 7.9.3 (tag `V7_9_3`) | `occt-7.9.3/` | LGPL-2.1 with the OCCT exception (`occt-7.9.3/LICENSE_LGPL_21.txt`, `OCCT_LGPL_EXCEPTION.txt`) |

Only the parts OmaMake builds are kept: Manifold's `include/` and `src/`, Clipper2's C++ library, and OpenCascade's toolkits that OmaMake links plus everything they need, including three folders of built-in text their code includes by path (`SHMessage`, `XSMessage`, `Shaders`).

## Building

```
third_party/build.sh      # once; OpenCascade takes about an hour on 3 cores
```

This writes `build/third_party/truecurve/libtruecurve.a` and `build/third_party/occt/libocct-frozen.a`; `omamake.pro` links both into the program. The build uses plain qmake and make, like OmaMake itself:

- `truecurve.pro`: Manifold's own Release settings: `-O3 -ffp-contract=off -fexcess-precision=standard`, parallel with TBB (`MANIFOLD_PAR=1`), and CrossSection with Clipper2.
- `occt-frozen/generate.py`: OpenCascade's toolkits from each toolkit's `EXTERNLIB` and `PACKAGES` (sources `.cxx`, `.cpp` and `.c`), plus a header folder as OpenCascade's install makes. The flags match its CMake Release build (`-O3 -DNDEBUG -DOCC_CONVERT_SIGNALS`), without FreeType and Xlib (2026-11-26): OmaMake never uses OpenCascade's text or window code, so it links no font or X11 library of its own. `occt-frozen/Standard_Version.hxx` is the version header for 7.9.3.
- Both add `-fno-ipa-cp-clone`. GCC 16.2 at `-O3`, without link-time optimisation, compiles `BRepClass3d_SClassifier::Perform` wrongly: one specialised copy of the bounding-box tree walk, with the line test built in, serves the point test too. A point check then runs the line test on memory that was never set up, and Heavy crashed while threading the 22-shaft plate. Arch's own build links with LTO and comes out right. Without this one cloning step the walk keeps both tests; `history/tools/probes/shared-format/check-select.py` (run on the compiled file) shows which test each search calls.

To compare against the system's engines, set `OMAMAKE_SYSTEM_ENGINES=1` when running qmake.

## Changes to OpenCascade's own code

- 2026-11-27, TrueCurve copy only: exact torus outlines in HLR (`occt-7.9.3/src/Contap/Contap_ContAna.hxx/.cxx`, `Contap_Contour.cxx`; originals in `history/occt-torus-outline/orig/`). A torus seen along or square to its axis gets exact circles instead of fitted B-splines. Under OpenCascade's LGPL-2.1 with its exception; not offered upstream (decided 2026-11-28).
- 2026-12-02, TrueCurve copy only: Delabella no longer reads memory it never set (`occt-7.9.3/src/BRepMesh/delabella.cpp`; original in `history/occt-delabella-silhouette/orig/`). When the faces a new point sees aren't one patch (on some faces of the slot-and-chamfer test, 3 crashes in 3 runs), the hull walk followed a vertex's `sew` that was never set and the program crashed in `CDelaBella::Triangulate`. Now each point checks that its cone has two faces more than it replaces and that its silhouette is one closed loop of its own vertices; if not, that face's triangulation is given up (`[ERR] triangulation given up at point N of M: why`) and OmaMake meshes the face with the standard Watson mesher (`meshShape`). Under OpenCascade's LGPL-2.1 with its exception.
- Building after changing OpenCascade code: `history/occt-torus-outline/build-occt.sh` (about 8 s). `build/third_party/occt` is this copy's own folder (it was a link to the stable OmaMake's build): the script copies the stable library, recompiles only the `.cxx` files that differ from the stable copy with the same flags, and replaces them in the library. Then `make` in `build/` relinks OmaMake.

## Still from the system

oneTBB (Manifold's threads, and OmaMake's own) and the C and C++ runtime, as most Linux apps take them. Besides Qt, OmaMake also links the system's zstd, which Qt itself uses, to pack saved bodies.

## Changes to the engines' own code

Any change made here is listed below: file, what, why, date.

- TrueCurve, `include/manifold/manifold.h` and `src/manifold.cpp`: new `Manifold::WithFaceIDs`, which sets each triangle's face ID on a newly made shape and changes nothing else. Why: Lite records which surface each triangle belongs to (a plane, cylinder, cone, sphere or torus) in the face ID, which the engine already carries through every Boolean and move. Stock Manifold can only set face IDs by rebuilding the shape from a mesh, and that gives it a new identity. 2026-11-27.
