# TrueCurve

TrueCurve is OmaMake's Lite geometry engine: a derivative of [Manifold](https://github.com/elalish/manifold) 3.4.1 (tag `v3.4.1`). It is named apart from Manifold because it is changed from it; it is not an official Manifold release.

Its purpose: knowing which triangles stand for a true curve (a cylinder, cone, sphere or torus) and which are meant to be faceted, so curves come out as true curves when projected, exported or opened in the exact engine.

## Licence

- Manifold's code stays under the Apache License 2.0. Its licence (`LICENSE`) and every copyright notice in its files are kept.
- TrueCurve's own changes are under the GNU General Public License, version 3 or later, like the rest of OmaMake (`../../LICENSE`). The whole TrueCurve, as part of OmaMake, is therefore distributed under GPL-3.0-or-later.
- Inside the code, Manifold's own names (`manifold::`, `include/manifold/`) are left as they are.

## Changes from Manifold 3.4.1

- `Manifold::WithFaceIDs` (include/manifold/manifold.h, src/manifold.cpp, 2026-11-27): an original shape with each triangle's face ID set in place, nothing else changed. OmaMake stores each triangle's surface row there (src/engine/lite/litecurves.cpp).

Every change is listed in `../README.md`, under "Changes to the engines' own code": file, what, why, date.
