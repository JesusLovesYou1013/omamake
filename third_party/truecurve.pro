# TrueCurve (the Lite engine): our derivative of Manifold 3.4.1, frozen into OmaMake (owner, 2026-11-26: engines made part of our own code, so an
# upstream update can't change OmaMake's results). Built as Manifold's own CMake builds it: Release flags, parallel
# (TBB), CrossSection with its pinned Clipper2 (46f6391, 2026-03-05). Sources unchanged; any change is logged in
# third_party/README.md.
TEMPLATE = lib
CONFIG += staticlib c++17 release warn_off
CONFIG -= qt
TARGET = truecurve
M = $$PWD/truecurve
C = $$PWD/clipper2/CPP/Clipper2Lib
INCLUDEPATH += $$M/include $$M/src $$C/include
DEFINES += MANIFOLD_PAR=1 MANIFOLD_CROSS_SECTION
QMAKE_CXXFLAGS_RELEASE -= -O2
# -fno-ipa-cp-clone: see occt-frozen/generate.py (a GCC 16.2 -O3 miscompile found in OpenCascade; kept off here too).
QMAKE_CXXFLAGS_RELEASE += -O3 -ffp-contract=off -fexcess-precision=standard -fno-ipa-cp-clone
SOURCES += $$files($$M/src/*.cpp) $$M/src/cross_section/cross_section.cpp $$files($$C/src/*.cpp)
