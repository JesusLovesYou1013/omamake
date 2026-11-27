#include "machinecheck.h"

#include "framemeter.h"
#include "engine/cores.h"

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QFileInfo>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QQuickView>
#include <QSettings>
#include <QStandardPaths>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <thread>
#include <vector>

namespace {

// The reference: the development VM (4 cores of the host's Core Ultra, graphics shared with its Intel Arc 140T), where
// the full app runs well (2026-11-25). Measured with this file's own tests; see ENGINE-HANDOFF.md, "Low-power mode".
constexpr double kRefCpu = 115;       // processor score (work units a ms, every core together): 104 to 139 measured
constexpr double kRefGpuMs = 10.5;    // the graphics test's GPU time a frame: 9.8 to 11.2 ms measured
// Low power when any is past its line. Processor: under 0.7 of the reference (the N200 stand-in, 4 cores at half
// speed, measured 43 to 79: 0.4 to 0.7). Graphics: over 2.5x the reference's time (the N200's built-in graphics are 3 to 12x
// slower than the reference's by their specifications). Memory: under 6.2 GB reported (an 8 GB machine reports 7.x
// and is not low by memory; smaller devices are).
constexpr double kLowCpu = 0.7;
constexpr double kLowGpu = 2.5;
constexpr double kLowMemoryMb = 6200;

double memoryMb() {
    QFile f(QStringLiteral("/proc/meminfo"));
    if (!f.open(QIODevice::ReadOnly))
        return 0;
    const QList<QByteArray> words = f.readLine().simplified().split(' ');   // "MemTotal: 16384000 kB"
    return words.size() >= 2 ? words.at(1).toDouble() / 1024 : 0;
}

// A fixed piece of arithmetic and memory traffic, like geometry work; the compiler can't drop it (the sum is used).
double workUnit(int round) {
    static thread_local std::vector<double> v(4096, 1.0);
    double sum = 0;
    for (std::size_t i = 0; i < v.size(); ++i) {
        v[i] = std::sqrt(v[i] * 0.5 + double(i) * 1e-3 + double(round));
        sum += v[i];
    }
    return sum;
}

} // namespace

// Work units a ms with every usable core busy, the best of five tries of about 0.1 s each here: long enough that what
// else runs on the machine shares each try, as it would share real work; the best, as one try can be unlucky.
double MachineCheck::cpuScore() {
    const int cores = omamake::usableCores();
    constexpr int kUnits = 2500;   // per core per try
    double best = 0;
    for (int attempt = 0; attempt < 5; ++attempt) {
        std::vector<std::thread> threads;
        std::vector<double> sums(std::size_t(cores), 0.0);
        QElapsedTimer clock;
        clock.start();
        for (int c = 0; c < cores; ++c)
            threads.emplace_back([&sums, c] { for (int r = 0; r < kUnits; ++r) sums[std::size_t(c)] += workUnit(r); });
        for (std::thread &t : threads)
            t.join();
        const double ms = double(clock.nsecsElapsed()) / 1e6;
        double total = 0;
        for (const double s : sums)
            total += s;
        if (total > 0 && ms > 0)
            best = std::max(best, double(cores * kUnits) / ms);
    }
    return best;
}

// The graphics test: MachineCheck.qml (a field of shapes with the full look: shadows, MSAA) drawn until 30 frames and
// at least a second have been measured, starting 0.4 s after its first frame (shaders made by then), 6 s at most; the
// GPU's own time a frame (timer queries, FrameMeter). On a slow machine the time includes the processor's delay in
// handing the work over, which is what the user would wait for too. -1: the graphics can't say.
double MachineCheck::gpuMs(const QString &qmlDir, QString *renderer) {
    QQuickView view;
    view.setTitle(QStringLiteral("OmaMake"));
    view.setResizeMode(QQuickView::SizeRootObjectToView);
    view.resize(800, 500);
    FrameMeter meter;
    meter.measureQuietly();
    meter.attach(&view);
    QObject::connect(&view, &QQuickWindow::sceneGraphInitialized, &view, [renderer] {
        if (QOpenGLContext *gl = QOpenGLContext::currentContext())
            *renderer = QString::fromLatin1(reinterpret_cast<const char *>(gl->functions()->glGetString(GL_RENDERER)));
    }, Qt::DirectConnection);
    view.setSource(QUrl::fromLocalFile(QDir(qmlDir).filePath(QStringLiteral("MachineCheck.qml"))));
    if (view.status() != QQuickView::Ready)
        return -1;
    QElapsedTimer clock;
    clock.start();
    view.show();
    QEventLoop wait;
    double markedAt = -1;
    QTimer poll;
    poll.setInterval(100);
    QObject::connect(&poll, &QTimer::timeout, &wait, [&] {
        const QVariantMap s = meter.since();
        if (markedAt < 0) {
            if (s.value(QStringLiteral("frames")).toInt() > 0 && clock.elapsed() > 400) {
                meter.mark();
                markedAt = double(clock.elapsed());
            }
        } else if ((s.value(QStringLiteral("frames")).toInt() >= 30 && s.value(QStringLiteral("gpuMs"), -1.0).toDouble() > 0 &&
                    double(clock.elapsed()) - markedAt >= 1000)) {
            wait.quit();
        }
        if (clock.elapsed() > 6000)
            wait.quit();
    });
    poll.start();
    wait.exec();
    const double ms = meter.since().value(QStringLiteral("gpuMs"), -1.0).toDouble();
    view.hide();
    return ms;
}

void MachineCheck::decide(const QString &qmlDir) {
    const QString forced = qEnvironmentVariable("OMAMAKE_MACHINE");
    if (forced == QLatin1String("low") || forced == QLatin1String("full")) {
        m_low = forced == QLatin1String("low");
        // The processor still measured (about 0.5 s, no window), so time limits grow on a slow machine here too.
        const double cpu = cpuScore();
        m_slowness = cpu > 0 ? std::clamp(kRefCpu / cpu, 1.0, 4.0) : 1.0;
        m_summary = QStringLiteral("%1 power (OMAMAKE_MACHINE); processor %2, time limits x%3")
                        .arg(m_low ? QStringLiteral("low") : QStringLiteral("full")).arg(cpu, 0, 'f', 2).arg(m_slowness, 0, 'f', 2);
        std::fprintf(stderr, "machine: %s\n", qPrintable(m_summary));
        return;
    }
    QSettings conf(QStandardPaths::writableLocation(QStandardPaths::ConfigLocation) + QStringLiteral("/omamake/omamake.conf"),
                   QSettings::IniFormat);
    conf.beginGroup(QStringLiteral("machine"));
    const QFileInfo program(QCoreApplication::applicationFilePath());
    const QString build = program.lastModified().toString(Qt::ISODate);
    const int cores = omamake::usableCores();
    const double memory = memoryMb();
    // Remembered, and nothing changed since: as before. (The graphics' name is only known once something is drawn,
    // so a changed graphics card shows at the next start that checks; the cores and memory catch a moved disk.)
    if (conf.value(QStringLiteral("build")).toString() == build && conf.value(QStringLiteral("cores")).toInt() == cores &&
        std::abs(conf.value(QStringLiteral("memoryMb")).toDouble() - memory) < 256 && conf.contains(QStringLiteral("low"))) {
        m_low = conf.value(QStringLiteral("low")).toBool();
        m_slowness = std::clamp(conf.value(QStringLiteral("slowness"), 1.0).toDouble(), 1.0, 4.0);
        m_summary = conf.value(QStringLiteral("summary")).toString();
        std::fprintf(stderr, "machine: %s (remembered)\n", qPrintable(m_summary));
        return;
    }
    QElapsedTimer clock;
    clock.start();
    double cpu = cpuScore();
    QString renderer;
    double gpu = gpuMs(qmlDir, &renderer);
    // Slow by processor or graphics: once more, keeping the better of each (2026-11-25: one of six checks on the full
    // VM came out slow, the whole machine busy for a moment; remembered, it would have held it in low power).
    if (cpu / kRefCpu < kLowCpu || gpu / kRefGpuMs > kLowGpu) {
        cpu = std::max(cpu, cpuScore());
        const double again = gpuMs(qmlDir, &renderer);
        if (again > 0 && (gpu <= 0 || again < gpu))
            gpu = again;
    }
    const double cpuShare = cpu / kRefCpu, gpuTimes = gpu > 0 ? gpu / kRefGpuMs : 0;
    QStringList why;
    if (memory > 0 && memory < kLowMemoryMb)
        why << QStringLiteral("memory %1 GB").arg(memory / 1024, 0, 'f', 1);
    if (cpuShare < kLowCpu)
        why << QStringLiteral("processor %1 of the reference").arg(cpuShare, 0, 'f', 2);
    if (gpuTimes > kLowGpu)
        why << QStringLiteral("graphics %1x the reference's time").arg(gpuTimes, 0, 'f', 1);
    m_low = !why.isEmpty();
    m_slowness = cpuShare > 0 ? std::clamp(1.0 / cpuShare, 1.0, 4.0) : 1.0;
    m_summary = QStringLiteral("%1 power: processor %2 (%3 cores), graphics %4 ms a frame (%5), memory %6 GB%7")
                    .arg(m_low ? QStringLiteral("low") : QStringLiteral("full"))
                    .arg(cpu, 0, 'f', 2).arg(cores)
                    .arg(gpu, 0, 'f', 2).arg(renderer.isEmpty() ? QStringLiteral("graphics unnamed") : renderer)
                    .arg(memory / 1024, 0, 'f', 1)
                    .arg(m_low ? QStringLiteral("; low by ") + why.join(QStringLiteral(", ")) : QString());
    std::fprintf(stderr, "machine: %s; time limits x%.2f; checked in %.2f s\n", qPrintable(m_summary), m_slowness,
                 double(clock.elapsed()) / 1000);
    conf.setValue(QStringLiteral("build"), build);
    conf.setValue(QStringLiteral("cores"), cores);
    conf.setValue(QStringLiteral("memoryMb"), memory);
    conf.setValue(QStringLiteral("cpu"), cpu);
    conf.setValue(QStringLiteral("gpuMs"), gpu);
    conf.setValue(QStringLiteral("renderer"), renderer);
    conf.setValue(QStringLiteral("low"), m_low);
    conf.setValue(QStringLiteral("slowness"), m_slowness);
    conf.setValue(QStringLiteral("summary"), m_summary);
}
