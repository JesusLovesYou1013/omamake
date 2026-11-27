#include "framemeter.h"

#include <QCoreApplication>
#include <QThread>

#include <QOpenGLContext>
#include <QOpenGLExtraFunctions>
#include <QQuickWindow>

#include <algorithm>
#include <cstdio>

namespace {
constexpr unsigned kTimeElapsed = 0x88BF;          // GL_TIME_ELAPSED
constexpr unsigned kQueryResult = 0x8866;          // GL_QUERY_RESULT
constexpr unsigned kQueryResultAvailable = 0x8867; // GL_QUERY_RESULT_AVAILABLE
constexpr double kStill = 1000;                    // ms: a longer gap starts a new run of frames
}

FrameMeter::FrameMeter(QObject *parent) : QObject(parent) {
    m_on = qEnvironmentVariableIntValue("OMAMAKE_FRAME_METER") != 0;
    m_everyFrame = qEnvironmentVariableIntValue("OMAMAKE_FRAME_METER") == 2;
    m_clock.start();
    m_second.setInterval(1000);
    connect(&m_second, &QTimer::timeout, this, &FrameMeter::everySecond);
}

void FrameMeter::attach(QQuickWindow *window) {
    if (!m_on || !window)
        return;
    // All on the render thread (Qt::DirectConnection): its own clock, never waiting on the window's thread.
    m_stages = m_everyFrame && !m_quiet && qEnvironmentVariable("OMAMAKE_FRAME_TEST").contains(QLatin1String("stages"));
    if (m_stages) {
        connect(window, &QQuickWindow::afterAnimating, this, [this] { m_animated = double(m_clock.nsecsElapsed()) / 1e6; },
                Qt::DirectConnection);
        connect(window, &QQuickWindow::beforeFrameBegin, this, [this] {
            m_begun = double(m_clock.nsecsElapsed()) / 1e6;
            m_sameThread = QThread::currentThread() == qApp->thread();
        }, Qt::DirectConnection);
        connect(window, &QQuickWindow::afterFrameEnd, this, [this] { m_ended = double(m_clock.nsecsElapsed()) / 1e6; },
                Qt::DirectConnection);
    }
    connect(window, &QQuickWindow::beforeSynchronizing, this, [this] { m_syncFrom = double(m_clock.nsecsElapsed()) / 1e6; },
            Qt::DirectConnection);
    connect(window, &QQuickWindow::afterSynchronizing, this, [this] { m_sync = double(m_clock.nsecsElapsed()) / 1e6 - m_syncFrom; },
            Qt::DirectConnection);
    connect(window, &QQuickWindow::beforeRendering, this, [this, window] {
        m_renderFrom = double(m_clock.nsecsElapsed()) / 1e6;
        if (m_gpuState < 0)
            return;
        QOpenGLContext *gl = QOpenGLContext::currentContext();
        if (!gl)
            return;
        if (m_gpuState == 0) {
            const bool can = (!gl->isOpenGLES() && gl->format().version() >= qMakePair(3, 3)) ||
                             gl->hasExtension("GL_ARB_timer_query") || gl->hasExtension("GL_EXT_disjoint_timer_query");
            m_gpuState = can ? 1 : -1;
            if (!can)
                return;
            window->beginExternalCommands();
            gl->extraFunctions()->glGenQueries(4, m_queries);
            window->endExternalCommands();
        }
        readGpu();
        if (m_queryOpen[m_query])   // still not back after 4 frames: skip this one
            return;
        window->beginExternalCommands();
        gl->extraFunctions()->glBeginQuery(kTimeElapsed, m_queries[m_query]);
        window->endExternalCommands();
        m_queryOpen[m_query] = true;
    }, Qt::DirectConnection);
    connect(window, &QQuickWindow::afterRendering, this, [this, window] {
        m_render = double(m_clock.nsecsElapsed()) / 1e6 - m_renderFrom;
        if (m_gpuState == 1 && m_queryOpen[m_query]) {
            if (QOpenGLContext *gl = QOpenGLContext::currentContext()) {
                window->beginExternalCommands();
                gl->extraFunctions()->glEndQuery(kTimeElapsed);
                window->endExternalCommands();
            }
            m_query = (m_query + 1) % 4;
        }
    }, Qt::DirectConnection);
    connect(window, &QQuickWindow::frameSwapped, this, [this] {
        const double now = double(m_clock.nsecsElapsed()) / 1e6;
        const double gap = m_lastSwap < 0 || now - m_lastSwap > kStill ? 0 : now - m_lastSwap;
        m_lastSwap = now;
        if (m_everyFrame && !m_quiet && gap > 0)   // OMAMAKE_FRAME_METER=2: each frame's time in the log too (each stage's exact 1 % low)
            std::fprintf(stderr, "frame %.2f sync %.2f render %.2f\n", gap, m_sync, m_render);
        if (m_stages && gap > 0) {   // each stage as ms after the last frame shown (negative: before it)
            const double from = now - gap, an = m_animated;
            std::fprintf(stderr, "stages %.2f animated %.2f begun %.2f sync %.2f-%.2f render %.2f-%.2f ended %.2f %s\n", gap,
                         an - from, m_begun - from, m_syncFrom - from, m_syncFrom + m_sync - from, m_renderFrom - from,
                         m_renderFrom + m_render - from, m_ended - from, m_sameThread ? "one-thread" : "two-threads");
        }
        const std::lock_guard<std::mutex> hold(m_lock);
        m_frames.push_back({now, gap, m_sync, m_render});
        if (!m_marked) {   // the counter: the last 5 s
            const auto old = std::find_if(m_frames.begin(), m_frames.end(), [now](const Frame &f) { return f.at > now - 5000; });
            m_frames.erase(m_frames.begin(), old);
            if (m_gpu.size() > 2000)
                m_gpu.erase(m_gpu.begin(), m_gpu.begin() + 1000);
        }
    }, Qt::DirectConnection);
    if (!m_quiet)
        m_second.start();
}

void FrameMeter::readGpu() {
    QOpenGLContext *gl = QOpenGLContext::currentContext();
    if (!gl)
        return;
    QOpenGLExtraFunctions *f = gl->extraFunctions();
    for (int i = 0; i < 4; ++i) {
        if (!m_queryOpen[i] || i == m_query)
            continue;
        unsigned ready = 0;
        f->glGetQueryObjectuiv(m_queries[i], kQueryResultAvailable, &ready);
        if (!ready)
            continue;
        unsigned ns = 0;
        f->glGetQueryObjectuiv(m_queries[i], kQueryResult, &ns);
        m_queryOpen[i] = false;
        const std::lock_guard<std::mutex> hold(m_lock);
        m_gpu.push_back(double(ns) / 1e6);
    }
}

void FrameMeter::mark() {
    const std::lock_guard<std::mutex> hold(m_lock);
    m_frames.clear();
    m_gpu.clear();
    m_marked = true;
    m_markAt = double(m_clock.nsecsElapsed()) / 1e6;
}

QVariantMap FrameMeter::since() const {
    const std::lock_guard<std::mutex> hold(m_lock);
    QVariantMap out = stats(m_frames, m_gpu);
    out.insert(QStringLiteral("seconds"), (double(m_clock.nsecsElapsed()) / 1e6 - m_markAt) / 1000);
    return out;
}

QVariantMap FrameMeter::stats(const std::vector<Frame> &frames, const std::vector<double> &gpu) {
    std::vector<double> gaps, syncs, renders;
    double sync = 0, render = 0;
    for (const Frame &f : frames) {
        sync += f.sync;
        render += f.render;
        syncs.push_back(f.sync);
        renders.push_back(f.render);
        if (f.gap > 0)
            gaps.push_back(f.gap);
    }
    QVariantMap out;
    out.insert(QStringLiteral("frames"), int(frames.size()));
    if (gaps.empty())
        return out;
    double total = 0;
    int over16 = 0, over33 = 0;
    for (const double g : gaps) {
        total += g;
        over16 += g > 1000.0 / 60 + 0.5;   // half a ms over: a frame on time at 60 Hz can land a little late
        over33 += g > 1000.0 / 30 + 0.5;
    }
    std::vector<double> sorted = gaps;
    std::sort(sorted.begin(), sorted.end());
    const double p99 = sorted[std::min(sorted.size() - 1, std::size_t(double(sorted.size()) * 0.99))];
    double gpuMs = 0;
    for (const double g : gpu)
        gpuMs += g;
    out.insert(QStringLiteral("fps"), 1000.0 * double(gaps.size()) / total);
    out.insert(QStringLiteral("low1"), 1000.0 / p99);
    out.insert(QStringLiteral("worstMs"), sorted.back());
    out.insert(QStringLiteral("over16"), 100.0 * over16 / double(gaps.size()));
    out.insert(QStringLiteral("over33"), 100.0 * over33 / double(gaps.size()));
    out.insert(QStringLiteral("syncMs"), sync / double(frames.size()));
    out.insert(QStringLiteral("renderMs"), render / double(frames.size()));
    out.insert(QStringLiteral("syncWorstMs"), *std::max_element(syncs.begin(), syncs.end()));
    out.insert(QStringLiteral("renderWorstMs"), *std::max_element(renders.begin(), renders.end()));
    out.insert(QStringLiteral("gpuMs"), gpu.empty() ? -1.0 : gpuMs / double(gpu.size()));
    return out;
}

void FrameMeter::everySecond() {
    QVariantMap s;
    {
        const std::lock_guard<std::mutex> hold(m_lock);
        const double now = double(m_clock.nsecsElapsed()) / 1e6;
        std::vector<Frame> last;
        for (const Frame &f : m_frames)
            if (f.at > now - 1000)
                last.push_back(f);
        std::vector<double> gpu(m_gpu.end() - std::min<std::ptrdiff_t>(std::ptrdiff_t(m_gpu.size()), std::ptrdiff_t(last.size())), m_gpu.end());
        s = stats(last, gpu);
    }
    if (!s.contains(QStringLiteral("fps"))) {
        if (m_line != QStringLiteral("still")) {
            m_line = QStringLiteral("still");
            emit updated();
        }
        return;
    }
    const double gpu = s.value(QStringLiteral("gpuMs")).toDouble();
    m_line = QStringLiteral("%1 fps  1%% low %2  worst %3 ms  sync %4  render %5  gpu %6 ms")
                 .arg(s.value(QStringLiteral("fps")).toDouble(), 0, 'f', 0)
                 .arg(s.value(QStringLiteral("low1")).toDouble(), 0, 'f', 0)
                 .arg(s.value(QStringLiteral("worstMs")).toDouble(), 0, 'f', 0)
                 .arg(s.value(QStringLiteral("syncMs")).toDouble(), 0, 'f', 1)
                 .arg(s.value(QStringLiteral("renderMs")).toDouble(), 0, 'f', 1)
                 .arg(gpu < 0 ? QStringLiteral("?") : QString::number(gpu, 'f', 1));
    m_line.replace(QStringLiteral("%%"), QStringLiteral("%"));
    std::fprintf(stderr, "frames: %s\n", qPrintable(m_line));
    emit updated();
}
