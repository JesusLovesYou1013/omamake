QT += core core-private gui gui-private qml quick quick3d

CONFIG += c++20 release
TARGET = omamake
TEMPLATE = app
# Build out of tree: cd build && qmake6 .. && make -j2

# Fast rebuilds: ccache skips anything compiled before, mold links in a blink.
QMAKE_CXX = ccache g++
QMAKE_LINK = g++
QMAKE_LFLAGS += -fuse-ld=mold

INCLUDEPATH += src

# Every header a file includes rebuilds it when it changes (2026-12-02). qmake lists each file's headers only when qmake
# runs, so a file that gains an #include later isn't rebuilt when that header changes: litethread.cpp took
# litecurves.h on 12-01, the Makefile never listed it, and after Surface changed the program mixed the old and new
# layouts (every Lite thread died in tagFitted, bad_alloc). The compiler writes each object's real list (name.d, -MMD;
# -MP: a removed header no error) and GNU make reads them all: it reads GNUmakefile first, which takes in qmake's
# Makefile and the lists.
QMAKE_CXXFLAGS += -MMD -MP
DEPEND_LINES = "include Makefile" "-include $(wildcard *.d)"
write_file($$OUT_PWD/GNUmakefile, DEPEND_LINES)|error("couldn't write $$OUT_PWD/GNUmakefile")

# The two engines are OmaMake's own frozen copies (owner, 2026-11-26: "hard fork the engines and keep their current
# states so that we won't be getting unexpected bugs due to upstreamed updates"), built into the program from
# third_party/ (third_party/build.sh first; third_party/README.md says what and how): Manifold 3.4.1 (Lite) and
# OpenCascade 7.9.3 (Heavy). A system update can't change them. OMAMAKE_SYSTEM_ENGINES=1 at qmake time: the system's
# instead (to compare).
isEmpty(OMAMAKE_SYSTEM_ENGINES):OMAMAKE_SYSTEM_ENGINES = $$(OMAMAKE_SYSTEM_ENGINES)
isEmpty(OMAMAKE_SYSTEM_ENGINES) {
    FROZEN = $$PWD/build/third_party
    INCLUDEPATH += $$PWD/third_party/truecurve/include $$FROZEN/occt/inc
    LIBS += $$FROZEN/truecurve/libtruecurve.a $$FROZEN/occt/libocct-frozen.a
    PRE_TARGETDEPS += $$FROZEN/truecurve/libtruecurve.a $$FROZEN/occt/libocct-frozen.a
    LIBS += -ltbb   # the one library they take from the system (threads across cores, as most Linux apps)
} else {
    LIBS += -lmanifold -ltbb
    INCLUDEPATH += /usr/include/opencascade
    LIBS += -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo -lTKTopAlgo -lTKPrim -lTKFeat -lTKFillet -lTKOffset -lTKBO -lTKBool -lTKHLR -lTKMesh -lTKShHealing -lTKDESTEP -lTKDESTL -lTKXSBase
}
# Lite thread: Manifold held to every core but one (tbb::task_arena).
# Saved bodies packed with zstd (src/document/pack.h); the system's, which Qt itself uses.
LIBS += -lzstd

# The app's icon (owner, GB-064): the window icon, built in; resources/icons/hicolor/ holds the sizes the
# desktop entry's Icon=omamake finds once installed (resources/icons/omamake.png is the full-size source).
RESOURCES += resources/omamake.qrc

# The QML files are read from the source tree at startup (no compile for UI changes).
DEFINES += OMAMAKE_SOURCE_QML_DIR=\\\"$$PWD/qml\\\"
# Failed operations' logs go in this folder's logs/ (dev builds; gitignored).
DEFINES += OMAMAKE_SOURCE_DIR=\\\"$$PWD\\\"

HEADERS += \
    src/engine/lite/litethread.h \
    src/engine/lite/liteexact.h \
    src/engine/lite/litetopo.h \
    src/engine/lite/litechamfer.h \
    src/engine/lite/litecurves.h \
    src/engine/lite/litevolume.h \
    src/engine/exactflat.h \
    src/engine/blendcorner.h \
    src/engine/splinepatch.h \
    src/engine/exactcurve.h \
    src/document/document.h \
    src/document/expression.h \
    src/document/parameterfile.h \
    src/document/sketchgeometry.h \
    src/document/profiles.h \
    src/document/projection.h \
    src/document/recovery.h \
    src/document/pack.h \
    src/engine/stop.h \
    src/engine/wallclear.h \
    src/engine/cores.h \
    src/engine/engine.h \
    src/engine/heavy/meshsolid.h \
    src/engine/heavy/steptriangles.h \
    src/engine/heavy/stepwrite.h \
    src/engine/exactstep.h \
    src/engine/lite/liteimport.h \
    src/engine/heavy/refine.h \
    src/engine/heavy/pushface.h \
    src/engine/heavy/deleteedge.h \
    src/engine/heavy/filletorder.h \
    src/engine/heavy/chamfer.h \
    src/engine/heavy/projectexact.h \
    src/engine/heavy/taper.h \
    src/engine/heavy/thread.h \
    src/engine/heavy/breakcheck.h \
    src/theme/dialoglook.h \
    src/theme/omarchytheme.h \
    src/theme/transparency.h \
    src/view/meshgeometry.h \
    src/view/modifierkeys.h \
    src/view/framemeter.h \
    src/view/machinecheck.h \
    src/view/esckeys.h \
    src/view/keytext.h \
    src/view/regionmask.h

SOURCES += \
    src/main.cpp \
    src/document/document.cpp \
    src/document/constructionplanes.cpp \
    src/document/timelineedit.cpp \
    src/document/browseredits.cpp \
    src/document/expression.cpp \
    src/document/parameterfile.cpp \
    src/document/sketchgeometry.cpp \
    src/document/profiles.cpp \
    src/document/projection.cpp \
    src/document/recovery.cpp \
    src/document/pack.cpp \
    src/document/filejob.cpp \
    src/document/memoryspill.cpp \
    src/engine/stop.cpp \
    src/engine/wallclear.cpp \
    src/engine/lite/liteengine.cpp \
    src/engine/lite/litethread.cpp \
    src/engine/lite/liteexact.cpp \
    src/engine/lite/litetopo.cpp \
    src/engine/lite/litechamfer.cpp \
    src/engine/lite/litecurves.cpp \
    src/engine/lite/litevolume.cpp \
    src/engine/exactflat.cpp \
    src/engine/blendcorner.cpp \
    src/engine/splinepatch.cpp \
    src/engine/exactcurve.cpp \
    src/engine/lite/liteimport.cpp \
    src/engine/heavy/heavyengine.cpp \
    src/engine/heavy/exactstep.cpp \
    src/engine/heavy/meshsolid.cpp \
    src/engine/heavy/refine.cpp \
    src/engine/heavy/pushface.cpp \
    src/engine/heavy/deleteedge.cpp \
    src/engine/heavy/chamfer.cpp \
    src/engine/heavy/projectexact.cpp \
    src/engine/heavy/taper.cpp \
    src/engine/heavy/thread.cpp \
    src/theme/dialoglook.cpp \
    src/theme/omarchytheme.cpp \
    src/theme/transparency.cpp \
    src/view/meshgeometry.cpp \
    src/view/modifierkeys.cpp \
    src/view/framemeter.cpp \
    src/view/machinecheck.cpp \
    src/view/esckeys.cpp \
    src/view/keytext.cpp \
    src/view/regionmask.cpp

# Qt Quick shaders (2D effects) are compiled to .qsb beside their source, where the QML reads them.
QSB_SOURCES = $$PWD/qml/shaders/crossfade.frag
qsb.input = QSB_SOURCES
qsb.output = $$PWD/qml/shaders/${QMAKE_FILE_BASE}.frag.qsb
qsb.commands = $$[QT_HOST_BINS]/qsb --glsl \"100 es,120,150\" --hlsl 50 --msl 12 -o ${QMAKE_FILE_OUT} ${QMAKE_FILE_IN}
qsb.CONFIG += no_link target_predeps
QMAKE_EXTRA_COMPILERS += qsb
