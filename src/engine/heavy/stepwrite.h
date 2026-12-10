#pragma once
// The one STEP writer (2026-12-10, parity item 4): the Heavy engine's Export STEP and the file written from an exact
// shape (exactstep.h) both write through this, so a file is the same whichever engine made the body. Defined in
// exactstep.cpp.

#include <TopoDS_Shape.hxx>

#include <string>

namespace omamake::heavy {

// `shape` written to `path` in mm, every surface as an exact spline (a tight fillet's torus, its tube wider than its
// ring, written as a revolved circle reads wrong in Fusion). False, and why, if it can't be.
bool writeStepShape(const TopoDS_Shape &shape, const std::string &path, std::string &why);

} // namespace omamake::heavy
