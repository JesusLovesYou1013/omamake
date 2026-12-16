#include "document/document.h"
#include "document/recovery.h"
#include "engine/engine.h"
#include "theme/dialoglook.h"
#include "theme/omarchytheme.h"
#include "theme/transparency.h"
#include "view/meshgeometry.h"
#include "view/modifierkeys.h"
#include "view/framemeter.h"
#include "view/esckeys.h"
#include "view/keytext.h"
#include "view/regionmask.h"
#include "view/machinecheck.h"
#include "engine/cores.h"

#include <OSD_ThreadPool.hxx>

#include <QDir>
#include <cstdio>
#include <QGuiApplication>
#include <QIcon>
#include <QQmlApplicationEngine>
#include <QQmlContext>
#include <QRegularExpression>
#include <QQuickWindow>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QUrl>

namespace {

constexpr double kInch = 25.4;

// The interface is plain QML files read at startup, so UI changes need no compile:
// edit, relaunch. OMAMAKE_QML_DIR points elsewhere (an installed copy, a test tree).
QString qmlDir() {
    const QString fromEnv = qEnvironmentVariable("OMAMAKE_QML_DIR");
    return fromEnv.isEmpty() ? QStringLiteral(OMAMAKE_SOURCE_QML_DIR) : fromEnv;
}

} // namespace

#ifdef QT_QML_DEBUG   // a profiling build only (qmake CONFIG+=qml_debug): Qt's QML profiler may attach
#include <QQmlDebuggingEnabler>
#endif

int main(int argc, char *argv[]) {
#ifdef QT_QML_DEBUG
    QQmlDebuggingEnabler::enableDebugging(true);
#endif
    QQuickWindow::setGraphicsApi(QSGRendererInterface::OpenGL);
    QSurfaceFormat format = QSurfaceFormat::defaultFormat();
    format.setSamples(4);
    // OMAMAKE_UNCAPPED=1 (test only): frames not held to the display's refresh, to measure how many OmaMake itself
    // can make (owner, 2026-11-24: "well above 60 ... that the efficiency of OmaMake can do that many").
    if (qEnvironmentVariableIntValue("OMAMAKE_UNCAPPED"))
        format.setSwapInterval(0);
    QSurfaceFormat::setDefaultFormat(format);
    // The 3D space's background can be see-through (OmaSkins), so windows get an alpha channel.
    QQuickWindow::setDefaultAlphaBuffer(true);

    QGuiApplication app(argc, argv);
    // OpenCascade's helper threads: one core left for the window (cores.h; its own count is every core).
    OSD_ThreadPool::DefaultPool(omamake::workCores());
    QGuiApplication::setApplicationName(QStringLiteral("OmaMake"));
    QGuiApplication::setDesktopFileName(QStringLiteral("omamake"));
    // The app's icon (owner, GB-064). On Wayland the bar and launcher take it from omamake.desktop (Icon=omamake).
    QGuiApplication::setWindowIcon(QIcon(QStringLiteral(":/icons/omamake.png")));

    qmlRegisterType<MeshGeometry>("OmaMake", 1, 0, "MeshGeometry");
    qmlRegisterType<RegionMask>("OmaMake", 1, 0, "RegionMask");     // Extrude's cut region (GB-084)

    Transparency transparency;
    ModifierKeys modifierKeys;
    OmarchyTheme omarchyTheme;
    DialogLook dialogLook;
    EscKeys escKeys;                     // Esc once / twice (GB-081)
    // Low-power mode (owner, 2026-11-25; machinecheck.h): a slow machine runs the Lite engine (Manifold) only and the
    // Simple Look; any other the Heavy engine (OpenCascade, exact surfaces) and the full look. Decided on the first
    // start by a short check, remembered after. OMAMAKE_ENGINE=lite or heavy (tests) picks the engine over the mode.
    MachineCheck machine;
    machine.decide(qmlDir());
    omamake::machineSlowness() = machine.slowness();
    omamake::machineCpuScore() = machine.cpu();
    const QString engineAsked = qEnvironmentVariable("OMAMAKE_ENGINE");
    const bool lite = engineAsked == QLatin1String("lite") || (engineAsked != QLatin1String("heavy") && machine.lowPower());
    omamake::liteLowPower() = lite && machine.lowPower();   // lighter drawing while viewing and editing (cores.h)
    if (lite)   // TrueCurve's collision boxes kept for the solids tools used last, sized to this machine (2026-12-11)
        omamake::liteMemoryLimit(Recovery::limitKb() / 1024);
    Document document(lite ? omamake::makeLiteEngine() : omamake::makeHeavyEngine());
    std::fprintf(stderr, "machine: running the %s engine\n", lite ? "Lite (Manifold)" : "Heavy (OpenCascade)");
    // A new design starts empty: sketches start on the origin planes (owner, 2026-10-29).
    // OMAMAKE_TEST_CUBE=1 places the old 12 in cube, for testing faces until bodies can be made.
    if (qEnvironmentVariableIntValue("OMAMAKE_TEST_CUBE"))
        document.addCube(12 * kInch);
    // The memory guard and the recovery file (GB-089): a design left by a memory stop is offered at start.
    Recovery recovery(&document);
    // Solids moved to disk at a memory stop (memoryspill.cpp): this window's go when it closes; a gone window's now.
    Document::clearDiskFolders();
    QObject::connect(&app, &QCoreApplication::aboutToQuit, [] { Document::clearDiskFolders(); });

    // A pressed key as a shortcut's text, for the Keyboard Bindings window (GB-097).
    KeyText keyText;
    FrameMeter frameMeter;   // frame times (OMAMAKE_FRAME_METER=1; off: nothing measured); made before the engine, gone after it

    QQmlApplicationEngine engine;
    engine.rootContext()->setContextProperty(QStringLiteral("doc"), &document);
    engine.rootContext()->setContextProperty(QStringLiteral("transparency"), &transparency);
    engine.rootContext()->setContextProperty(QStringLiteral("modifierKeys"), &modifierKeys);
    engine.rootContext()->setContextProperty(QStringLiteral("omarchyTheme"), &omarchyTheme);
    engine.rootContext()->setContextProperty(QStringLiteral("dialogLook"), &dialogLook);
    engine.rootContext()->setContextProperty(QStringLiteral("escKeys"), &escKeys);
    engine.rootContext()->setContextProperty(QStringLiteral("recovery"), &recovery);
    engine.rootContext()->setContextProperty(QStringLiteral("keyText"), &keyText);
    engine.rootContext()->setContextProperty(QStringLiteral("frameMeter"), &frameMeter);
    engine.rootContext()->setContextProperty(QStringLiteral("machine"), &machine);
    // Where Save As starts: Documents/OmaMake, or OMAMAKE_SAVE_DIR (test windows run with a
    // made-up home, and their saves should still land in the real one).
    QString saveDir = qEnvironmentVariable("OMAMAKE_SAVE_DIR");
    if (saveDir.isEmpty())
        saveDir = QDir(QStandardPaths::writableLocation(QStandardPaths::DocumentsLocation)).filePath(QStringLiteral("OmaMake"));
    QDir().mkpath(saveDir);
    engine.rootContext()->setContextProperty(QStringLiteral("saveFolder"), QUrl::fromLocalFile(saveDir));
    // A design named on the command line (Load while a window holds work, or a file opened
    // from the file manager once installed) opens straight away; what went wrong is said at start.
    QString openNote;
    const QStringList args = app.arguments();
    const bool stepFile = args.size() > 1 && QRegularExpression(QStringLiteral("\\.(ste?p|stl|obj)$"), QRegularExpression::CaseInsensitiveOption).match(args.at(1)).hasMatch();
    if (args.size() > 1 && !stepFile) {
        openNote = document.openFrom(args.at(1));
        if (!openNote.isEmpty())
            qWarning().noquote() << "open:" << openNote;
    }
    engine.rootContext()->setContextProperty(QStringLiteral("openNote"), openNote);
    engine.load(QUrl::fromLocalFile(QDir(qmlDir()).filePath(QStringLiteral("Main.qml"))));
    if (engine.rootObjects().isEmpty())
        return 1;
    frameMeter.attach(qobject_cast<QQuickWindow *>(engine.rootObjects().first()));
    if (stepFile)
        document.importFile(args.at(1));
    return app.exec();
}
