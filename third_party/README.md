# OmaMake's frozen engines

OmaMake carries its own copies of its two geometry engines. A system update cannot change them, so OmaMake's results change only when we change them on purpose.

| Engine | Version | Source | License |
|---|---|---|---|
| Lite: Manifold | 3.4.1 (tag `v3.4.1`) | `manifold-3.4.1/` | Apache-2.0 (`manifold-3.4.1/LICENSE`) |
| Lite: Clipper2 (Manifold's 2D library) | commit `46f6391` (2026-03-05), the one Manifold 3.4.1 pins | `clipper2/` | Boost Software License 1.0 (`clipper2/LICENSE`) |
| Heavy: OpenCascade | 7.9.3 (tag `V7_9_3`) | `occt-7.9.3/` | LGPL-2.1 with the OCCT exception (`occt-7.9.3/LICENSE_LGPL_21.txt`, `OCCT_LGPL_EXCEPTION.txt`) |

Only the parts OmaMake builds are kept: Manifold's `include/` and `src/`, Clipper2's C++ library, and OpenCascade's toolkits that OmaMake links plus everything they need, including three folders of built-in text their code includes by path (`SHMessage`, `XSMessage`, `Shaders`).

## Building

```
third_party/build.sh      # once; OpenCascade takes about an hour on 3 cores
```

This writes `build/third_party/manifold/libmanifold-frozen.a` and `build/third_party/occt/libocct-frozen.a`; `omamake.pro` links both into the program. The build uses plain qmake and make, like OmaMake itself:

- `manifold.pro`: Manifold's own Release settings: `-O3 -ffp-contract=off -fexcess-precision=standard`, parallel with TBB (`MANIFOLD_PAR=1`), and CrossSection with Clipper2.
- `occt-frozen/generate.py`: OpenCascade's toolkits from each toolkit's `EXTERNLIB` and `PACKAGES` (sources `.cxx`, `.cpp` and `.c`), plus a header folder as OpenCascade's install makes. The flags match its CMake Release build (`-O3 -DNDEBUG -DOCC_CONVERT_SIGNALS`), without FreeType and Xlib (2026-11-26): OmaMake never uses OpenCascade's text or window code, so it links no font or X11 library of its own. `occt-frozen/Standard_Version.hxx` is the version header for 7.9.3.
- Both add `-fno-ipa-cp-clone`. GCC 16.2 at `-O3`, without link-time optimisation, compiles `BRepClass3d_SClassifier::Perform` wrongly: one specialised copy of the bounding-box tree walk, with the line test built in, serves the point test too. A point check then runs the line test on memory that was never set up, and Heavy crashed while threading the 22-shaft plate. Arch's own build links with LTO and comes out right. Without this one cloning step the walk keeps both tests; `history/tools/probes/shared-format/check-select.py` (run on the compiled file) shows which test each search calls.

To compare against the system's engines, set `OMAMAKE_SYSTEM_ENGINES=1` when running qmake.

## Still from the system

oneTBB (Manifold's threads, and OmaMake's own) and the C and C++ runtime, as most Linux apps take them. Besides Qt, OmaMake also links the system's zstd, which Qt itself uses, to pack saved bodies.

## Changes to the engines' own code

None. Any change made here is listed below: file, what, why, date.
