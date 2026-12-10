#pragma once

#include <QObject>
#include <QString>

// Low-power mode (owner, 2026-11-25): a machine too slow for the full app (the target: an Intel N200, 4 cores, 8 GB,
// built-in graphics) runs the Lite engine (Manifold) only, never OpenCascade, and the Simple Look (no shadows, no
// MSAA, no studio reflections, plain metal). Any other machine runs the Heavy engine (OpenCascade) with the full look,
// exactly as before.
//
// Decided once, before the main window opens, by a short check on the first start (memory, a processor test, and a
// graphics test in a small window for about two seconds), and remembered in omamake.conf [machine]. Checked again
// when the program file changes (an update), or the graphics, cores or memory differ from the remembered ones.
//
// OMAMAKE_MACHINE=low or full: that mode, no check, nothing remembered (tests; live-test.sh sets full unless told).
// OMAMAKE_ENGINE=lite or heavy still picks the engine on its own (tests), over the mode's.
class MachineCheck : public QObject {
    Q_OBJECT
    Q_PROPERTY(bool lowPower READ lowPower CONSTANT)
    Q_PROPERTY(QString summary READ summary CONSTANT)
public:
    explicit MachineCheck(QObject *parent = nullptr) : QObject(parent) {}
    void decide(const QString &qmlDir);
    bool lowPower() const { return m_low; }
    QString summary() const { return m_summary; }
    // How much slower than the reference machine the processor measured (1 = as fast or faster, up to 4): long Heavy
    // steps' time limits grow by it (Thread: 60 s here).
    double slowness() const { return m_slowness; }
    double cpu() const { return m_cpu; }   // the processor score measured or remembered (0: unknown)

private:
    static double cpuScore();
    static double gpuMs(const QString &qmlDir, QString *renderer);
    bool m_low = false;
    double m_slowness = 1;
    double m_cpu = 0;
    QString m_summary;
};
