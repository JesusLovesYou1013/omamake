#!/usr/bin/env python3
# OpenCascade 7.9.3 (the Heavy engine), frozen into OmaMake (owner, 2026-11-26: engines made part of our own code).
# There is no CMake here, so this writes OmaMake's own build of it: the toolkits OmaMake links and everything they
# need (from each toolkit's EXTERNLIB), every package's FILES. Writes <build>/inc (links to the headers, as
# OpenCascade's install does) and <build>/occt-frozen.pro (one static library). Usage: generate.py <build dir>
import os, sys
here = os.path.dirname(os.path.abspath(__file__))
src = os.path.join(here, "..", "occt-7.9.3", "src")
out = os.path.abspath(sys.argv[1])
WANT = ("TKernel TKMath TKG2d TKG3d TKGeomBase TKBRep TKGeomAlgo TKTopAlgo TKPrim TKFeat TKFillet TKOffset TKBO "
        "TKBool TKHLR TKMesh TKShHealing TKDESTEP TKDESTL").split()
order = []
def visit(t):
    if t in order or not os.path.isdir(os.path.join(src, t)):
        return
    for d in open(os.path.join(src, t, "EXTERNLIB")).read().split():
        visit(d)
    order.append(t)
for t in WANT:
    visit(t)
inc = os.path.join(out, "inc")
os.makedirs(inc, exist_ok=True)
sources = []
for t in order:
    for p in open(os.path.join(src, t, "PACKAGES")).read().split():
        for f in open(os.path.join(src, p, "FILES")).read().split():
            path = os.path.join(src, p, f)
            if f.endswith((".cxx", ".cpp", ".c")):
                sources.append(os.path.relpath(path, out))
            else:
                link = os.path.join(inc, f)
                if not os.path.lexists(link):
                    os.symlink(os.path.relpath(path, inc), link)
ver = os.path.join(inc, "Standard_Version.hxx")
if not os.path.lexists(ver):
    os.symlink(os.path.relpath(os.path.join(here, "Standard_Version.hxx"), inc), ver)
with open(os.path.join(out, "occt-frozen.pro"), "w") as pro:
    pro.write("# Written by third_party/occt-frozen/generate.py; toolkits: " + " ".join(order) + "\n")
    pro.write("TEMPLATE = lib\nCONFIG += staticlib c++17 release warn_off\nCONFIG -= qt\nTARGET = occt-frozen\n")
    # No HAVE_FREETYPE / HAVE_XLIB (2026-11-26): OmaMake never uses OpenCascade's text (Font_*, StdPrs_BRepFont) or
    # window (Xw_*, Aspect_DisplayConnection) code, so the program needs no FreeType, fontconfig or X11 from the system;
    # built this way those classes are stubs that report "not available".
    pro.write("INCLUDEPATH += inc\n")
    pro.write("DEFINES += NDEBUG OCC_CONVERT_SIGNALS\n")
    # -fno-ipa-cp-clone (2026-11-26): GCC 16.2 at -O3 without link-time optimisation compiles
    # BRepClass3d_SClassifier::Perform wrongly: one specialised copy of NCollection_UBTree::Select, with the line
    # selector's Reject and Accept called directly, serves the point search too, so a point check runs the line test on
    # a point selector and reads unbuilt memory (crash in Extrema_ExtCC::Perform on a threaded plate). Arch's own build
    # links with LTO and comes out right. Without this one cloning step the walk keeps both tests.
    pro.write("QMAKE_CXXFLAGS_RELEASE -= -O2\nQMAKE_CXXFLAGS_RELEASE += -O3 -fno-ipa-cp-clone\nQMAKE_CFLAGS_RELEASE -= -O2\nQMAKE_CFLAGS_RELEASE += -O3 -fno-ipa-cp-clone\n")
    pro.write("SOURCES += \\\n" + " \\\n".join("    " + s for s in sources) + "\n")
print(len(order), "toolkits,", len(sources), "sources")
