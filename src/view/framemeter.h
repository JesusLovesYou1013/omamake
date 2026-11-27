#pragma once

#include <QElapsedTimer>
#include <QObject>
#include <QTimer>
#include <QVariantMap>

#include <atomic>
#include <mutex>
#include <vector>

class QQuickWindow;

// Frame times, the way games measure them (owner, 2026-11-24: "measure actual frame times, just like any video game";
// 60 fps for almost every model, 30 at the very least). Every frame the window puts on screen is timestamped on the
// render thread (frameSwapped); each frame's time preparing (sync: the window's thread hands its changes over) and
// drawing (render, on the CPU) is kept, and the GPU's own time where OpenGL can say (timer queries, read a few frames
// late so nothing waits for them).
//
// Qt Quick only draws when something changes: a still window shows no frames, which is right, not slow. A gap over
// 1 s starts a new run of frames (the window was still); anything shorter counts, so a stall while the view moves
// shows as one long frame.
//
// OMAMAKE_FRAME_METER=1: the numbers on screen (top left) and in the log once a second; 2: each frame's time too. Off: nothing is measured
// and nothing shown. Tests: mark(), then since() for every frame from the mark (the probe keeps the view moving).
class FrameMeter : public QObject {
    Q_OBJECT
    Q_PROPERTY(bool on READ on CONSTANT)
    Q_PROPERTY(QString line READ line NOTIFY updated)   // the last second, for the on-screen counter
    // Test only: OMAMAKE_FRAME_TEST (with the meter on) turns parts of the drawing off to see what each costs:
    // "noshadow", "noaa", "noprobe", "noedges" (any of them, comma separated). Empty otherwise.
    Q_PROPERTY(QString test READ test CONSTANT)
public:
    explicit FrameMeter(QObject *parent = nullptr);
    void attach(QQuickWindow *window);
    // On whatever OMAMAKE_FRAME_METER says, nothing logged: the first-start machine check's graphics test (machinecheck.h).
    void measureQuietly() { m_on = true; m_quiet = true; }
    bool on() const { return m_on; }
    QString line() const { return m_line; }
    QString test() const { return m_on ? qEnvironmentVariable("OMAMAKE_FRAME_TEST") : QString(); }

    // From now on, for since().
    Q_INVOKABLE void mark();
    // Every frame since mark(): frames, seconds, fps, low1 (the worst 1 % of frames as fps), worstMs, over16 / over33
    // (% of frames over 16.7 / 33.3 ms), syncMs / renderMs / gpuMs (each frame's average), syncWorstMs, renderWorstMs.
    Q_INVOKABLE QVariantMap since() const;

signals:
    void updated();

private:
    struct Frame {
        double at = 0;        // ms since start, when it was shown
        double gap = 0;       // ms since the frame before (0: the first after a still window)
        double sync = 0, render = 0;
    };
    static QVariantMap stats(const std::vector<Frame> &frames, const std::vector<double> &gpu);
    void everySecond();
    void readGpu();           // render thread

    bool m_on = false;
    bool m_everyFrame = false;
    bool m_quiet = false;
    QElapsedTimer m_clock;
    mutable std::mutex m_lock;
    std::vector<Frame> m_frames;      // since the mark (tests), or the last few seconds (the counter)
    std::vector<double> m_gpu;        // GPU ms per frame, as the queries come back
    double m_markAt = 0;
    bool m_marked = false;
    // render thread only
    double m_syncFrom = 0, m_renderFrom = 0, m_sync = 0, m_render = 0, m_lastSwap = -1;
    // OMAMAKE_FRAME_TEST=stages (test only, 2026-11-25): each frame's stages as times since the last frame shown, in
    // the log ("stages ..."): animated (the window's thread ticked its animations), frame begun on the render thread,
    // sync start / end, render start / end, frame ended (handed to the screen), shown. Written from both threads.
    bool m_stages = false;
    std::atomic<double> m_animated{-1};
    double m_begun = -1, m_syncStart = -1, m_ended = -1;
    bool m_sameThread = false;
    unsigned m_queries[4] = {0, 0, 0, 0};
    bool m_queryOpen[4] = {false, false, false, false};
    int m_query = 0;
    int m_gpuState = 0;               // 0 not tried, 1 timer queries work, -1 none
    QTimer m_second;
    QString m_line;
};
