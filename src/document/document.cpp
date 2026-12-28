#include <chrono>
#include <cstdio>
#include <QVector4D>
#include <cstring>
#include <QBuffer>
#include <QCryptographicHash>
#include <QQuickWindow>
#include <QKeyEvent>
#include <qpa/qwindowsysteminterface.h>
#include <QMouseEvent>
#include <QCoreApplication>
#include "document/document.h"
#include "document/pack.h"
#include "engine/cores.h"
#include "engine/exactcurve.h"
#include "engine/stop.h"
#include "view/regionmask.h"

#include "view/meshgeometry.h"
#include "document/profiles.h"
#include "document/projection.h"
#include "document/expression.h"
#include "document/parameterfile.h"
#include <QRegularExpression>
#include <QSignalBlocker>

#include <QDateTime>
#include <QTimeZone>
#include <QLocale>
#include <QFontDatabase>
#include <QElapsedTimer>
#include <QThread>
#include <QThreadPool>
static void giveBackOffUiThread(const char *after);   // defined beside runChamfer
#include <QImage>
#include <manifold/manifold.h>
#include <unordered_map>
#include <numeric>
#include <QEventLoop>
#include <QTimer>
#include <QPointer>
#include <QDir>
#include <QFileInfo>
#include <QJsonDocument>
#include <unordered_set>
#include <QSaveFile>
#include <QCoreApplication>
#include <QFile>
#include <QProcess>
#include <QUrl>
#include <QDebug>
#include <QJsonObject>
#include <QJSEngine>

#include <algorithm>
#include <functional>
#include <cmath>
#include <limits>
#include <map>
#include <array>
#include <set>

#include <typeinfo>

// A background job that fails (an exception) is said in the log in full and skipped; the app stays open. Unhandled,
// it closed the app: Qt ends the program on one thrown from a pool's thread (owner, 2026-12-02: "fix the crashes";
// an opened file's body meshed that the engine didn't hold yet, std::out_of_range).
template <typename Job> static auto guarded(const char *what, Job job) {
    return [what, job = std::move(job)]() mutable {
        try {
            job();
        } catch (const std::exception &e) {
            std::fprintf(stderr, "background job failed (%s): %s: %s; skipped, OmaMake stays open\n", what, typeid(e).name(), e.what());
        } catch (...) {
            std::fprintf(stderr, "background job failed (%s): an error of a kind not known here; skipped, OmaMake stays open\n", what);
        }
    };
}


static std::size_t sketchStamp(const SketchGeometry &g);   // what a sketch is, for what is kept from it

Document::Document(std::unique_ptr<omamake::GeometryEngine> engine, QObject *parent, bool background)
    : QObject(parent), m_engine(std::move(engine)) {
    m_background = background;
    if (background)
        return;
    omamake::setFaceRule(m_faceRule);
    m_buildTimer = new QTimer(this);
    m_buildTimer->setInterval(12);
    connect(m_buildTimer, &QTimer::timeout, this, &Document::loadSome);
    // The background walk: a few ms at a time while there's something to work out, so the window never waits.
    m_walkTimer = new QTimer(this);
    m_walkTimer->setInterval(12);
    connect(m_walkTimer, &QTimer::timeout, this, &Document::walkSome);
    connect(this, &Document::historyChanged, this, [this] { if (!m_walkTimer->isActive()) m_walkTimer->start(); });
}

QString Document::engineName() const {
    return QString::fromStdString(m_engine->name());
}

// A model this big or bigger is packed for the screen off the window's thread (Document::fillSplit). 100k vertices
// pack in about a ms on a quiet machine, but fresh memory can cost far more at times (2026-11-24: 465k vertices took
// 3 ms at opening and 70 to 220 ms at Done).
static constexpr std::size_t kOffThreadVertices = 100000;

Document::~Document() {
    // Every job still running (a background rebuild, a preview, Done, a made-ahead Thread): stopped, mid-step too, and
    // waited for before anything it uses goes (owner, 2026-12-02: closed while Done worked, a crash in the face merge).
    // Only the window's own: a background rebuild's document (one of its own, `background`) goes when the rebuild
    // ends, and stopping every job then stopped each Thread preview after it (2026-12-03).
    if (!m_background)
        omamake::requestQuitStop();
    if (m_buildCancel)
        *m_buildCancel = true;
    for (const QPointer<QThread> &worker : m_buildWorkers)
        if (worker)
            worker->wait();
    if (m_fileJob)                       // a Save or Export still running (filejob.cpp): stopped, its file thrown away
        m_fileJob->stop->store(true);
    if (m_fileWorker.joinable())
        m_fileWorker.join();
    waitForPacking();                    // a worker may still be reading m_mesh
    m_drawPool.waitForDone();            // and sketch lines or areas still being made
}

void Document::keepWorker(QThread *worker) {
    m_buildWorkers.erase(std::remove_if(m_buildWorkers.begin(), m_buildWorkers.end(), [](const QPointer<QThread> &w) { return w.isNull(); }), m_buildWorkers.end());
    m_buildWorkers.push_back(worker);
}

void Document::waitForPacking() const {
    if (m_packing.valid())
        m_packing.wait();
}

void Document::fill(MeshGeometry *faces, MeshGeometry *edges) const {
    if (faces)
        faces->setMesh(m_mesh);
    if (edges)
        edges->setMesh(m_mesh);
}

namespace {
// One CNC thread's skin (Document::fillThreadMarks, fillThreadSpecMarks): a ring of quads round its drilled or turned
// face from Start to End, each corner's place across the bands in pitches (along / pitch less the turn round, so a band
// follows the helix and meets itself after a turn). `set` the Thread step's set, `site` its face's axis. False (said
// why) when it can't be drawn.
bool addThreadSkin(const QVariantMap &set, const QVariantMap &site, std::vector<float> &skin, std::vector<std::uint32_t> &tris,
                   float lo[3], float hi[3], QString &why) {
    const QVariantList p = site.value(QStringLiteral("p")).toList(), d = site.value(QStringLiteral("d")).toList(), sm = site.value(QStringLiteral("seam")).toList();
    const double pitch = set.value(QStringLiteral("pitch")).toDouble(), len = site.value(QStringLiteral("length")).toDouble();
    if (p.size() != 3 || d.size() != 3 || !(pitch > 0) || !(len > 0)) {
        why = QStringLiteral("without its axis (%1, %2), pitch %3 or length %4").arg(p.size()).arg(d.size()).arg(pitch).arg(len);
        return false;
    }
    double ax[3], u[3] = {0, 0, 0}, v[3], o[3];
    for (int i = 0; i < 3; ++i)
        ax[i] = d[i].toDouble(), o[i] = p[i].toDouble();
    const double al = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
    for (double &c : ax)
        c /= al;
    // Its seam where kept (the Thread tool's); a Fit thread's site has none (2026-12-10: a Fit thread made CNC drew
    // nothing): any way square to the axis, a drawing's start round the hole only.
    if (sm.size() == 3)
        for (int i = 0; i < 3; ++i)
            u[i] = sm[i].toDouble();
    const auto square = [&] {
        const double ud = u[0] * ax[0] + u[1] * ax[1] + u[2] * ax[2];
        for (int i = 0; i < 3; ++i)
            u[i] -= ud * ax[i];
        return std::sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2]);
    };
    double ul = square();
    if (!(ul > 1e-9)) {
        u[0] = u[1] = u[2] = 0;
        u[std::abs(ax[0]) < 0.9 ? 0 : 1] = 1;
        ul = square();
    }
    for (double &c : u)
        c /= ul;
    v[0] = ax[1] * u[2] - ax[2] * u[1], v[1] = ax[2] * u[0] - ax[0] * u[2], v[2] = ax[0] * u[1] - ax[1] * u[0];
    const bool internal = site.value(QStringLiteral("internal")).toBool();
    const double radiusTo = set.value(QStringLiteral("radiusTo")).toDouble(), r0 = radiusTo > 0 ? radiusTo : site.value(QStringLiteral("r")).toDouble();
    // just off the face, on the air's side, so the face never hides it
    const double r = r0 + (internal ? -1 : 1) * std::min(0.02, 0.002 * r0);
    const double from = std::clamp(set.value(QStringLiteral("from")).toDouble(), 0.0, len), toSet = set.value(QStringLiteral("to")).toDouble();
    const double to = toSet > 0 ? std::min(toSet, len) : len;
    if (!(to > from + 1e-6)) {
        why = QStringLiteral("no length to it (from %1 to %2 mm)").arg(from).arg(to);
        return false;
    }
    const int starts = std::max(1, set.value(QStringLiteral("starts"), 1).toInt());
    const double hand = set.value(QStringLiteral("left")).toBool() ? -1 : 1;
    const int round = 96;
    const auto base = std::uint32_t(skin.size() / 8);
    for (const double z : {from, to})
        for (int s = 0; s <= round; ++s) {
            const double a = 2 * M_PI * s / round, c = std::cos(a), sn = std::sin(a);
            float q[3], n[3];
            for (int i = 0; i < 3; ++i) {
                const double out = c * u[i] + sn * v[i];
                q[i] = float(o[i] + z * ax[i] + r * out);
                n[i] = float(internal ? -out : out);
                lo[i] = std::min(lo[i], q[i]), hi[i] = std::max(hi[i], q[i]);
            }
            skin.insert(skin.end(), {q[0], q[1], q[2], n[0], n[1], n[2], float(z / pitch - hand * starts * a / (2 * M_PI)), 0.0f});
        }
    for (int s = 0; s < round; ++s) {
        const std::uint32_t a0 = base + std::uint32_t(s), a1 = a0 + 1, b0 = a0 + std::uint32_t(round + 1), b1 = b0 + 1;
        tris.insert(tris.end(), {a0, a1, b1, a0, b1, b0});
    }
    return true;
}
}   // namespace

void Document::fillThreadMarks(MeshGeometry *target) const {
    if (!target)
        return;
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<float> skin;            // per corner: x y z, normal, band, 0
    std::vector<std::uint32_t> tris;
    bool any = false;   // only a design with a CNC thread asks threadTagsOf (it reads faces)
    for (const QJsonValue &av : m_actions) {
        const QJsonObject act = av.toObject();
        if (act.value(QStringLiteral("type")).toString() == QLatin1String("thread"))
            for (const QJsonValue &sv : act.value(QStringLiteral("spec")).toObject().value(QStringLiteral("sets")).toArray())
                any = any || !sv.toObject().value(QStringLiteral("modeled")).toBool(true);
    }
    int drawn = 0;
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    for (const auto &entry : m_bodies) {
        if (!any)
            break;
        if (m_shownSet && !m_shown.count(entry.first))
            continue;
        for (const QVariant &tv : threadTagsOf(entry.first, -1).value(QStringLiteral("threads")).toList()) {
            const QVariantMap info = tv.toMap(), set = info.value(QStringLiteral("settings")).toMap();
            if (set.value(QStringLiteral("modeled"), true).toBool())
                continue;
            QString why;
            if (addThreadSkin(set, info.value(QStringLiteral("site")).toMap(), skin, tris, lo, hi, why))
                ++drawn;
            else
                std::fprintf(stderr, "thread marks: body %d: a CNC thread (%s) %s: not drawn\n", entry.first,
                             qPrintable(set.value(QStringLiteral("name")).toString()), qPrintable(why));
        }
    }
    target->setSkin(skin, tris, drawn ? QVector3D(lo[0], lo[1], lo[2]) : QVector3D(), drawn ? QVector3D(hi[0], hi[1], hi[2]) : QVector3D());
    if (any)
        std::fprintf(stderr, "thread marks: %d CNC thread(s) drawn, %zu triangles, %.1f ms\n", drawn, tris.size() / 3,
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
}

void Document::fillThreadSpecMarks(MeshGeometry *target, const QVariantMap &spec) const {
    if (!target)
        return;
    std::vector<float> skin;
    std::vector<std::uint32_t> tris;
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    int drawn = 0;
    for (const QVariant &sv : spec.value(QStringLiteral("sets")).toList()) {
        const QVariantMap set = sv.toMap();
        if (set.value(QStringLiteral("modeled"), true).toBool())
            continue;
        QVariantList sites;
        // its new faces: each one's axis read now, as the step will keep it
        for (const QVariant &fv : set.value(QStringLiteral("faces")).toList()) {
            const QVariantMap ref = fv.toMap();
            omamake::ThreadSite site;
            const int body = ref.value(QStringLiteral("body")).toInt();
            if (m_bodies.count(body) && m_engine->threadSite(omamake::BodyId(body), ref.value(QStringLiteral("face"), -1).toInt(),
                                                             ref.value(QStringLiteral("fromEnd")).toBool(), site))
                sites << QVariantMap{{QStringLiteral("p"), QVariantList{site.axisPoint[0], site.axisPoint[1], site.axisPoint[2]}},
                                     {QStringLiteral("d"), QVariantList{site.axisDir[0], site.axisDir[1], site.axisDir[2]}},
                                     {QStringLiteral("r"), site.radius}, {QStringLiteral("length"), site.length},
                                     {QStringLiteral("internal"), site.internal},
                                     {QStringLiteral("seam"), QVariantList{site.seamDir[0], site.seamDir[1], site.seamDir[2]}}};
            else
                std::fprintf(stderr, "thread marks: preview: face %d of body %d isn't a round face now: not drawn\n", ref.value(QStringLiteral("face"), -1).toInt(), body);
        }
        // a thread being changed: its own axis, as kept
        for (const QVariant &ev : set.value(QStringLiteral("edits")).toList())
            sites << ev.toMap().value(QStringLiteral("site"));
        for (const QVariant &site : sites) {
            QString why;
            if (addThreadSkin(set, site.toMap(), skin, tris, lo, hi, why))
                ++drawn;
            else
                std::fprintf(stderr, "thread marks: preview: a CNC thread (%s) %s: not drawn\n", qPrintable(set.value(QStringLiteral("name")).toString()), qPrintable(why));
        }
    }
    target->setSkin(skin, tris, drawn ? QVector3D(lo[0], lo[1], lo[2]) : QVector3D(), drawn ? QVector3D(hi[0], hi[1], hi[2]) : QVector3D());
}

void Document::fillSplit(MeshGeometry *faces, MeshGeometry *edges, MeshGeometry *outFaces, MeshGeometry *outEdges) const {
    QVariantList in, out;
    for (const auto &entry : m_bodies) {
        if (m_shownSet && !m_shown.count(entry.first))
            continue;
        (inActive(entry.second.component) ? in : out) << entry.first;
    }
    MeshGeometry *const to[4] = {faces, edges, outFaces, outEdges};
    const auto sameTargets = [&] {
        return std::equal(std::begin(to), std::end(to), std::begin(m_handedTo),
                          [](MeshGeometry *a, const QPointer<MeshGeometry> &b) { return a == b.data(); });
    };
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
    if (out.isEmpty()) {                 // the usual case: all of it, as it always was
        const bool same = m_meshRevision != 0 && sameTargets()
                       && (m_handing ? m_handingRev == m_meshRevision : m_meshHanded == m_meshRevision);
        if (same) {
            if (say)
                std::fprintf(stderr, "model: as handed over, kept\n");
            return;
        }
        const std::uint64_t gen = ++m_handGen, rev = m_meshRevision;
        for (int i = 0; i < 4; ++i)
            m_handedTo[i] = to[i];
        const auto t0 = std::chrono::steady_clock::now();
        if (m_mesh.positions.size() / 3 < kOffThreadVertices) {   // small: here, at once (well under a ms or two)
            fill(faces, edges);
            fillBodies(outFaces, outEdges, {});
            m_meshHanded = rev;
            m_handingRev = 0;
            if (m_handing) {             // a bigger one on its way is now older: dropped when it lands
                m_handing = false;
                emit const_cast<Document *>(this)->modelHandingChanged();
            }
            if (say)
                std::fprintf(stderr, "model: handed over here in %.1f ms (%zu triangles)\n",
                             std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(),
                             m_mesh.indices.size() / 3);
            return;
        }
        // Big: packed on a worker (it only reads m_mesh; refreshMesh waits for it), handed over when it lands. The
        // old triangles show until then.
        waitForPacking();
        auto done = std::make_shared<std::promise<void>>();
        m_packing = done->get_future().share();
        m_handingRev = rev;
        if (!m_handing) {
            m_handing = true;
            emit const_cast<Document *>(this)->modelHandingChanged();
        }
        const bool facesLines = faces && faces->lines(), edgesLines = edges && edges->lines();
        const bool wantFaces = faces, wantEdges = edges;
        Document *self = const_cast<Document *>(this);
        const omamake::Mesh *mesh = &m_mesh;
        QThreadPool::globalInstance()->start(guarded("mesh lines drawn", [self, mesh, done, gen, rev, facesLines, edgesLines, wantFaces, wantEdges, t0] {
            auto packedFaces = std::make_shared<MeshGeometry::Packed>(), packedEdges = std::make_shared<MeshGeometry::Packed>();
            if (wantFaces)
                *packedFaces = MeshGeometry::pack(*mesh, facesLines);
            if (wantEdges)
                *packedEdges = MeshGeometry::pack(*mesh, edgesLines);
            const double packedMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            // Posted first, then said done: ~Document waits for done, so self is alive while posting.
            QMetaObject::invokeMethod(self, [self, gen, rev, packedFaces, packedEdges, packedMs, t0] {
                if (gen != self->m_handGen)
                    return;              // a newer hand-over began after this one
                const auto l0 = std::chrono::steady_clock::now();
                if (MeshGeometry *f = self->m_handedTo[0].data(); f && packedFaces->vertices.size() + packedFaces->indices.size() > 0)
                    f->setPacked(*packedFaces);
                if (MeshGeometry *e = self->m_handedTo[1].data(); e && packedEdges->vertices.size() > 0)
                    e->setPacked(*packedEdges);
                self->fillBodies(self->m_handedTo[2].data(), self->m_handedTo[3].data(), {});
                self->m_meshHanded = rev;
                self->m_handingRev = 0;
                self->m_handing = false;
                emit self->modelHandingChanged();
                if (say)
                    std::fprintf(stderr, "model: packed off the window's thread in %.1f ms, landed %.1f ms after, handed over %.1f ms\n",
                                 packedMs,
                                 std::chrono::duration<double, std::milli>(l0 - t0).count() - packedMs,
                                 std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - l0).count());
            }, Qt::QueuedConnection);
            done->set_value();           // m_mesh read through: refreshMesh may write it again
        }));
        return;
    }
    ++m_handGen;                         // split: made each time, here; anything on its way is older
    m_meshHanded = 0;
    if (m_handing) {
        m_handing = false;
        m_handingRev = 0;
        emit const_cast<Document *>(this)->modelHandingChanged();
    }
    fillBodies(faces, edges, in);
    fillBodies(outFaces, outEdges, out);
}

// Model Chamfer and Model Fillet are one pipeline (GB-051): a spec whose sets are Fillet's ("radius" / "chord")
// rounds, and its Timeline step is a "fillet"; everything else about the two steps is the same.
static bool filletSpec(const QVariantMap &spec) {
    for (const QVariant &v : spec.value(QStringLiteral("sets")).toList()) {
        const QString type = v.toMap().value(QStringLiteral("type")).toString();
        return type == QLatin1String("radius") || type == QLatin1String("chord");
    }
    return spec.value(QStringLiteral("feature")).toString() == QLatin1String("fillet");
}
static bool edgeStep(const QString &type) { return type == QLatin1String("chamfer") || type == QLatin1String("fillet") || type == QLatin1String("thread"); }
// Delete Edge (2026-12-11): a step that swaps bodies as an edge step does, its spec only edge refs.
static bool deleteEdgeStep(const QString &type) { return type == QLatin1String("delete_edge"); }

namespace {

// Fit Curved Surfaces keeps every point of the source within this share of its surface's radius
// (owner, 2026-10-30: "not past the facets by more than 1%").
constexpr double kFitShare = 0.01;


// Two lines dimensioned against each other must be parallel (owner, 2026-10-29): otherwise the
// distance changes along them and the number means nothing.
QString notParallel() {
    return QStringLiteral("Those lines aren't parallel. Make them Parallel first, then dimension the gap.");
}

} // namespace

// A sketch plane at full precision: its "exact" origin and axes when it has them (a plane on a
// body's face, since 2026-11-03), else its vectors, which are only floats (exact for the origin
// planes). An extrude up to a face reached 126.999997 for 127 from the floats, and the join left
// a line where it should have been one face (owner, 2026-11-03).
void planeAxes(const QVariantMap &plane, double o[3], double x[3], double y[3]) {
    const QVariantList exact = plane.value(QStringLiteral("exact")).toList();
    if (exact.size() == 9) {
        for (int k = 0; k < 3; ++k) {
            o[k] = exact[k].toDouble();
            x[k] = exact[3 + k].toDouble();
            y[k] = exact[6 + k].toDouble();
        }
    } else {
        const QVector3D fo = plane.value(QStringLiteral("origin")).value<QVector3D>();
        const QVector3D fx = plane.value(QStringLiteral("xAxis")).value<QVector3D>();
        const QVector3D fy = plane.value(QStringLiteral("yAxis")).value<QVector3D>();
        for (int k = 0; k < 3; ++k) {
            o[k] = fo[k];
            x[k] = fx[k];
            y[k] = fy[k];
        }
    }
    // Unit length and square to each other, in full precision (2026-12-04): a tilted plane's directions kept as floats
    // are a few parts in 100 million off length 1. Heavy made them unit itself, Lite took them as they were, so a
    // tilted model came out that much smaller in Lite (0.0009 mm3 on two threaded shafts). Now both get the same frame.
    const auto unit = [](double v[3]) {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (l > 0)
            for (int k = 0; k < 3; ++k)
                v[k] /= l;
    };
    unit(x);
    const double along = x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
    for (int k = 0; k < 3; ++k)
        y[k] -= along * x[k];
    unit(y);
}

namespace {


// A sketch plane for the file: its vectors as [x, y, z] in mm (JSON has no vector type).
QJsonObject planeJson(const QVariantMap &plane) {
    QJsonObject out;
    for (auto it = plane.begin(); it != plane.end(); ++it) {
        if (it.value().canConvert<QVector3D>() && it.value().typeId() == QMetaType::QVector3D) {
            const QVector3D v = it.value().value<QVector3D>();
            out.insert(it.key(), QJsonArray{v.x(), v.y(), v.z()});
        } else {
            out.insert(it.key(), QJsonValue::fromVariant(it.value()));
        }
    }
    return out;
}

} // namespace

// A sketch's drawing as saved (also each shape tool's record of what it changed: sketchDiff). `s`: the sketch,
// for each point's place in the model too (null: left out).
QJsonObject Document::geometryJson(const SketchGeometry &g, const Named *s) const {
    const std::set<int> full = g.fullyConstrained();
    QJsonArray points, lines, arcs, curves, constraints;
    for (const auto &[kid, k] : g.curves) {
        QJsonArray ids;
        for (int p : k.points)
            ids.append(p);
        QJsonObject o{{QStringLiteral("id"), kid}, {QStringLiteral("type"), k.type}, {QStringLiteral("points"), ids},
                      {QStringLiteral("construction"), bool(g.constructionCurves.count(kid))}};
        if (k.type == QLatin1String("conic"))
            o.insert(QStringLiteral("rho"), k.value);
        if (k.type == QLatin1String("text")) {
            o.insert(QStringLiteral("text"), k.text);
            o.insert(QStringLiteral("height_mm"), k.value);
            o.insert(QStringLiteral("font"), k.font);
            o.insert(QStringLiteral("flags"), k.flags);
            if (k.flags & SketchGeometry::TextAnchored)
                o.insert(QStringLiteral("anchor"), k.anchor);
            if (!k.path.empty()) {
                QJsonArray along;
                for (int code : k.path)
                    along.append(code);
                o.insert(QStringLiteral("path"), along);
            }
        }
        curves.append(o);
    }
    for (const auto &[aid, k] : g.arcs)
        arcs.append(QJsonObject{{QStringLiteral("id"), aid}, {QStringLiteral("centre"), k.c}, {QStringLiteral("a"), k.a},
                                {QStringLiteral("b"), k.b}, {QStringLiteral("circle"), k.circle()},
                                {QStringLiteral("helper"), bool(g.helperArcs.count(aid))},
                                {QStringLiteral("construction"), bool(g.constructionArcs.count(aid))},
                                {QStringLiteral("radius_mm"), g.radius(aid)},
                                {QStringLiteral("fully_constrained"), full.count(k.c) && full.count(k.a) && full.count(k.b)}});
    for (const auto &[pid, p] : g.points) {
        QJsonObject one{{QStringLiteral("id"), pid}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v},
                                  {QStringLiteral("fixed"), g.isFixed(pid)}, {QStringLiteral("circle_rim"), g.isRim(pid)},
                                  {QStringLiteral("helper"), bool(g.helperPoints.count(pid))},
                                  {QStringLiteral("projected"), bool(g.projectedPoints.count(pid))},
                                  {QStringLiteral("fully_constrained"), bool(full.count(pid))}};
        if (s) {
            const QVector3D at = onSketch(*s, p.u, p.v);
            one.insert(QStringLiteral("xyz_mm"), QJsonArray{at.x(), at.y(), at.z()});
        }
        points.append(one);
    }
    for (const auto &[lid, l] : g.lines) {
        const auto &a = g.points.at(l.a), &b = g.points.at(l.b);
        lines.append(QJsonObject{{QStringLiteral("id"), lid}, {QStringLiteral("a"), l.a}, {QStringLiteral("b"), l.b},
                                 {QStringLiteral("helper"), bool(g.helperLines.count(lid))},
                                 {QStringLiteral("construction"), bool(g.constructionLines.count(lid))},
                                 {QStringLiteral("length_mm"), std::hypot(b.u - a.u, b.v - a.v)},
                                 {QStringLiteral("fully_constrained"), full.count(l.a) && full.count(l.b)}});
    }
    for (const auto &[cid, c] : g.constraints) {
        QJsonObject o{{QStringLiteral("id"), cid}, {QStringLiteral("type"), c.type},
                      {QStringLiteral("first"), c.first}, {QStringLiteral("second"), c.second}};
        if (c.third)
            o.insert(QStringLiteral("third"), c.third);
        if (c.type == QLatin1String("symmetrylines"))
            o.insert(QStringLiteral("ends_swapped"), c.u > 0.5);
        // u, v as kept (what Open reads back; the named fields below say what they mean).
        if (c.u != 0 || c.v != 0 || c.type == QLatin1String("fix") || c.type == QLatin1String("translation")) {
            o.insert(QStringLiteral("u"), c.u);
            o.insert(QStringLiteral("v"), c.v);
        }
        if (c.type == QLatin1String("rotation"))
            o.insert(QStringLiteral("angle_rad"), c.value);
        if (c.type == QLatin1String("tangentarcs"))
            o.insert(QStringLiteral("outside"), c.u > 0.5);
        if (c.type == QLatin1String("offset") || c.type == QLatin1String("offsetarcs"))
            o.insert(QStringLiteral("side"), c.u ? c.u : 1);
        if (c.follows())
            o.insert(QStringLiteral("follows"), c.third);
        if (c.driven)
            o.insert(QStringLiteral("driven"), true);
        if (c.isDimension()) {
            double now = 0;
            SketchGeometry::Point a, b;
            g.measure(c.type, c.first, c.second, now, a, b);
            if (c.type == QLatin1String("angle") && c.u < 0)
                now = M_PI - now;
            o.insert(c.type == QLatin1String("angle") ? QStringLiteral("value_rad") : QStringLiteral("value_mm"), g.valueOf(c));
            o.insert(QStringLiteral("unit"), c.unit);
            if (!c.expr.isEmpty()) {
                o.insert(QStringLiteral("expr"), c.expr);
                if (c.exprFlip)
                    o.insert(QStringLiteral("expr_flip"), true);
            }
            o.insert(QStringLiteral("measured_mm"), now);   // what it really is (differs only if it didn't solve)
            if (c.labelPlaced)
                o.insert(c.type == QLatin1String("angle") ? QStringLiteral("label_along_lines_mm") : QStringLiteral("label_offset_mm"),
                         QJsonArray{c.labelU, c.labelV});
        }
        constraints.append(o);
    }
    return {{QStringLiteral("origin_uv"), QJsonArray{g.origin.u, g.origin.v}},
            {QStringLiteral("points"), points}, {QStringLiteral("lines"), lines}, {QStringLiteral("arcs"), arcs},
            {QStringLiteral("curves"), curves}, {QStringLiteral("constraints"), constraints},
            {QStringLiteral("links"), linksJson(g)},
            {QStringLiteral("unsolved_error"), g.error()},
            {QStringLiteral("next"), QJsonObject{{QStringLiteral("point"), g.nextPoint}, {QStringLiteral("line"), g.nextLine},
                                                 {QStringLiteral("arc"), g.nextArc}, {QStringLiteral("curve"), g.nextCurve},
                                                 {QStringLiteral("constraint"), g.nextConstraint}}}};
}

QJsonObject Document::toJson() const {
    return toJson(nullptr);
}

quint64 Document::newBlobKey() {
    static std::atomic<quint64> next{1};
    return next++;
}

QString Document::blobMarker(quint64 key) {
    return QString(QChar(0x01)) + QStringLiteral("blob:") + QString::number(key);
}

// The marker as the JSON text holds it: a quoted string starting "\u0001blob:" (the control character escaped).
static const QByteArray kBlobMark = QByteArrayLiteral("\"\\u0001blob:");

bool Document::writeSpliced(const QByteArray &json, const std::function<QByteArray(quint64)> &blob, QIODevice &out) {
    qsizetype at = 0;
    for (qsizetype m; (m = json.indexOf(kBlobMark, at)) >= 0;) {
        const qsizetype from = m + kBlobMark.size(), end = json.indexOf('"', from);
        if (end < 0)
            break;
        bool ok = false;
        const quint64 key = json.mid(from, end - from).toULongLong(&ok);
        const QByteArray text = ok ? blob(key) : QByteArray();
        if (text.isEmpty())
            return false;
        if (out.write(json.constData() + at, m + 1 - at) < 0 || out.write(text) != text.size())   // up to and with the opening quote
            return false;
        at = end;                                                                                 // the closing quote next
    }
    return out.write(json.constData() + at, json.size() - at) >= 0;
}

std::vector<quint64> Document::blobKeysIn(const QByteArray &json) {
    std::vector<quint64> keys;
    for (qsizetype m = 0; (m = json.indexOf(kBlobMark, m)) >= 0;) {
        m += kBlobMark.size();
        const qsizetype end = json.indexOf('"', m);
        if (end < 0)
            break;
        bool ok = false;
        if (const quint64 key = json.mid(m, end - m).toULongLong(&ok); ok)
            keys.push_back(key);
    }
    return keys;
}

QJsonValue Document::bigText(const QByteArray &base64, quint64 &key) const {
    if (!key)
        key = newBlobKey();
    if (!m_blobsOut)
        return QString::fromLatin1(base64);
    (*m_blobsOut)[key] = base64;   // shared, not copied
    return blobMarker(key);
}

QJsonObject Document::toJson(std::map<quint64, QByteArray> *blobs) const {
    m_blobsOut = blobs;
    struct Reset { std::map<quint64, QByteArray> *&p; ~Reset() { p = nullptr; } } reset{m_blobsOut};
    auto ids = [](const std::vector<int> &v) {
        QJsonArray out;
        for (int id : v)
            out.append(id);
        return out;
    };
    QJsonArray components;
    for (const Component &c : m_components)
        components.append(QJsonObject{{QStringLiteral("id"), c.id}, {QStringLiteral("parent"), c.parent},
                                      {QStringLiteral("name"), c.name}, {QStringLiteral("next_sketch"), c.nextSketch},
                                      {QStringLiteral("components"), ids(c.components)},
                                      {QStringLiteral("bodies"), ids(c.bodies)},
                                      {QStringLiteral("sketches"), ids(c.sketches)}});

    // Bodies: what they are made of, and the mesh as numbers (enough to check a shape by
    // reading). For now the only body is the starting cube, made by the history's "cube".
    QJsonArray bodies;
    for (const auto &[id, b] : m_bodies) {
        QJsonObject body{{QStringLiteral("id"), id}, {QStringLiteral("component"), b.component},
                         {QStringLiteral("name"), b.name}, {QStringLiteral("key"), QStringLiteral("b%1").arg(id)},
                         {QStringLiteral("shown"), !m_hidden.count(QStringLiteral("b%1").arg(id))}};
        if (b.imported)
            body.insert(QStringLiteral("imported"), true);
        if (id == int(m_body)) {   // (the whole drawn model's numbers, on the newest body)
            body.insert(QStringLiteral("mesh"), QJsonObject{
                {QStringLiteral("triangles"), int(m_mesh.indices.size() / 3)},
                {QStringLiteral("faces"), int(m_mesh.faceCount)},
                {QStringLiteral("edges"), int(m_mesh.edges.size())},
                {QStringLiteral("points"), int(m_mesh.points.size() / 3)},
                {QStringLiteral("bounds_min_mm"), QJsonArray{m_boundsMin.x(), m_boundsMin.y(), m_boundsMin.z()}},
                {QStringLiteral("bounds_max_mm"), QJsonArray{m_boundsMax.x(), m_boundsMax.y(), m_boundsMax.z()}}});
        }
        bodies.append(body);
    }

    QJsonArray sketches;
    for (const auto &[id, s] : m_sketches) {
        QJsonObject o = geometryJson(s.geometry, &s);
        o.insert(QStringLiteral("id"), id);
        o.insert(QStringLiteral("component"), s.component);
        o.insert(QStringLiteral("name"), s.name);
        o.insert(QStringLiteral("key"), QStringLiteral("s%1").arg(id));
        o.insert(QStringLiteral("shown"), !m_hidden.count(QStringLiteral("s%1").arg(id)));
        o.insert(QStringLiteral("open"), id == m_openSketch);
        o.insert(QStringLiteral("plane"), planeJson(s.plane));
        sketches.append(o);
    }

    QJsonArray planes;       // construction planes (owner, 2026-11-19)
    for (const auto &[id, s] : m_planes)
        planes.append(QJsonObject{{QStringLiteral("id"), id}, {QStringLiteral("component"), s.component},
                                  {QStringLiteral("name"), s.name}, {QStringLiteral("key"), QStringLiteral("p%1").arg(id)},
                                  {QStringLiteral("shown"), !m_hidden.count(QStringLiteral("p%1").arg(id))},
                                  {QStringLiteral("plane"), planeJson(s.plane)}});

    QJsonArray hidden;
    for (const QString &k : m_hidden)
        hidden.append(k);

    // The meshes imported bodies came in as, each once, named by every solid saved from one (so a
    // Fit after reopening reads the file's own triangles, as it did before saving).
    std::map<std::string, std::string> sources;
    QJsonObject out{{QStringLiteral("format"), QStringLiteral("omamake")},
            {QStringLiteral("version"), 1},
            {QStringLiteral("faces"), m_faceRule},
            {QStringLiteral("saved_at"), QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)},
            {QStringLiteral("engine"), engineName()},
            {QStringLiteral("units"), QStringLiteral("mm (shown in inches unless a dimension says otherwise)")},
            {QStringLiteral("name"), m_components.front().name},
            {QStringLiteral("active_component"), m_active},
            {QStringLiteral("open_sketch"), m_openSketch},
            {QStringLiteral("next"), QJsonObject{{QStringLiteral("component"), m_nextComponent},
                                                 {QStringLiteral("sketch"), m_nextSketch},
                                                 {QStringLiteral("body"), m_nextBody}}},
            {QStringLiteral("components"), components},
            {QStringLiteral("bodies"), bodies},
            {QStringLiteral("sketches"), sketches},
            {QStringLiteral("construction_planes"), planes},
            {QStringLiteral("next_plane"), m_nextPlane},
            {QStringLiteral("hidden"), hidden},
            {QStringLiteral("parameters"), [&] {
                 QJsonArray all;
                 for (const Parameter &p : m_params)
                     all.append(QJsonObject{{QStringLiteral("id"), p.id}, {QStringLiteral("name"), p.name},
                                            {QStringLiteral("unit"), p.unit}, {QStringLiteral("expr"), p.expr},
                                            {QStringLiteral("comment"), p.comment}});
                 return all;
             }()},
            {QStringLiteral("next_parameter"), m_nextParameter},
            {QStringLiteral("dxf_exports"), m_dxfExports},
            {QStringLiteral("sketch_changed_at"), [&] {      // when each sketch last changed (Export DXF's out-of-date mark)
                 stampSketches();
                 QJsonObject all;
                 for (const auto &[id, c] : m_sketchChanged)
                     if (c.second.isValid() && m_sketches.count(id))
                         all.insert(QString::number(id), c.second.toString(Qt::ISODateWithMs));
                 return all;
             }()},
            {QStringLiteral("history"), [&] {          // a Project run still open is saved as done
                 QJsonArray all = m_actions;
                 for (int i = 0; i < all.size(); ++i) {
                     QJsonObject a = all[i].toObject();
                     if (a.contains(QStringLiteral("pending"))) {
                         a.remove(QStringLiteral("pending"));
                         all[i] = a;
                     }
                     // An import's solid, for the background rebuild of the Timeline, only when nothing else in
                     // the file holds it: the body unchanged since (it's in "solids") or the last import (body_file).
                     const auto own = m_importSolids.find(a.value(QStringLiteral("at")).toString());
                     if (own != m_importSolids.end() && !m_bodies.count(a.value(QStringLiteral("body")).toInt()) && own->second != m_bodyFile) {
                         const PackedText &packed = packedText(m_importText[own->first], own->second, true);   // GB-089: made once
                         a.insert(QStringLiteral("solid"), bigText(packed.text, packed.key));
                         if (!packed.source.isEmpty()) {
                             a.insert(QStringLiteral("solid_source"), packed.source);
                             if (!sources.count(packed.source.toStdString()))
                                 sources[packed.source.toStdString()];   // its mesh made below, once
                         }
                         all[i] = a;
                     }
                     // A fit's other bodies (2026-12-07), each in its own place in "fits", the same way.
                     if (a.value(QStringLiteral("type")).toString() == QLatin1String("fit_surfaces") && a.contains(QStringLiteral("fits"))) {
                         QJsonArray fits = a.value(QStringLiteral("fits")).toArray();
                         for (int k = 1; k < fits.size(); ++k) {
                             QJsonObject f = fits[k].toObject();
                             const auto kept = m_importSolids.find(fitSolidKey(a.value(QStringLiteral("at")).toString(), k));
                             if (kept == m_importSolids.end() || m_bodies.count(f.value(QStringLiteral("body")).toInt()))
                                 continue;
                             const PackedText &packed = packedText(m_importText[kept->first], kept->second, true);
                             f.insert(QStringLiteral("solid"), bigText(packed.text, packed.key));
                             if (!packed.source.isEmpty()) {
                                 f.insert(QStringLiteral("solid_source"), packed.source);
                                 if (!sources.count(packed.source.toStdString()))
                                     sources[packed.source.toStdString()];
                             }
                             fits[k] = f;
                         }
                         a.insert(QStringLiteral("fits"), fits);
                         all[i] = a;
                     }
                 }
                 return all;
             }()},
            {QStringLiteral("solids"), [&] {           // every body's solid (Heavy: exact; Lite: its triangles)
                 QJsonArray all;
                 // GB-089: each solid's text made once and kept (a body's solid never changes: an operation makes a
                 // new one with a new number), so the recovery file, written after every step, costs little.
                 for (const auto &entry : m_bodies) {
                     auto kept = m_solidText.find(entry.first);
                     if (kept == m_solidText.end() && m_laterSolids) {   // the recovery's writer makes it (GB-089)
                         m_laterSolids->push_back({entry.first, m_engine->saveBodyLater(omamake::BodyId(entry.first))});
                         continue;
                     }
                     if (kept == m_solidText.end()) {
                         SolidText made;
                         const std::string bytes = m_engine->saveBody(omamake::BodyId(entry.first));
                         if (!bytes.empty()) {
                             made.file = omamake::packBytes(QByteArray::fromRawData(bytes.data(), qsizetype(bytes.size()))).toBase64();
                             made.source = QString::fromStdString(m_engine->sourceOf(bytes));
                         }
                         kept = m_solidText.emplace(entry.first, std::move(made)).first;
                     }
                     if (kept->second.file.isEmpty())
                         continue;
                     QJsonObject one{{QStringLiteral("id"), entry.first}, {QStringLiteral("file"), bigText(kept->second.file, kept->second.key)}};
                     if (const QString &source = kept->second.source; !source.isEmpty()) {
                         one.insert(QStringLiteral("source"), source);
                         if (!sources.count(source.toStdString()))
                             sources[source.toStdString()];   // its mesh made below, once
                     }
                     all.append(one);
                 }
                 for (auto it = m_solidText.begin(); it != m_solidText.end();)
                     it = m_bodies.count(it->first) ? std::next(it) : m_solidText.erase(it);
                 return all;
             }()},
            {QStringLiteral("body_file"), [&] { const PackedText &t = packedText(m_bodyFileText, m_bodyFile, true); return t.text.isEmpty() ? QJsonValue(QString()) : bigText(t.text, t.key); }()},
            {QStringLiteral("step_file"), [&] { const PackedText &t = packedText(m_stepFileText, m_stepFile, false); return t.text.isEmpty() ? QJsonValue(QString()) : bigText(t.text, t.key); }()}};
    if (const QString source = m_bodyFileText.source; !source.isEmpty()) {
        out.insert(QStringLiteral("body_file_source"), source);
        if (!sources.count(source.toStdString()))
            sources[source.toStdString()];   // its mesh made below, once
    }
    if (!sources.empty()) {
        QJsonArray all;
        for (const auto &entry : sources) {
            const std::string &name = entry.first;
            auto &text = m_sourceText[name];      // GB-089: made once per imported mesh
            if (text.text.isEmpty()) {
                const std::string mesh = m_engine->sourceBytes(name);
                text = {omamake::packBytes(QByteArray::fromRawData(mesh.data(), qsizetype(mesh.size()))).toBase64(), 0};
            }
            all.append(QJsonObject{{QStringLiteral("name"), QString::fromStdString(name)}, {QStringLiteral("mesh"), bigText(text.text, text.key)}});
        }
        out.insert(QStringLiteral("sources"), all);
    }
    return out;
}

QString Document::saveTo(const QString &path) {
    if (m_importing || m_working)
        return QStringLiteral("Wait for the import to finish.");
    if (!m_awaitingWhy.isEmpty())   // see saveInBackground
        return QStringLiteral("%1 bodies of this Lite design couldn't be made by the Heavy engine (%2); saving now would lose them.")
            .arg(m_awaiting.size()).arg(m_awaitingWhy);
    // The Timeline's marker back (until the steps behind it are saved too, history/2026-11-07_timeline-rewind.md
    // phase 4): the whole design is saved, with the marker put back where it was afterwards.
    if (!m_future.empty()) {
        if (futureStale())
            return QStringLiteral("A step was made with the Timeline's marker back, and the steps after it can't be "
                                  "built again on top of it yet, so the design can't be saved whole. Ctrl+Z that step first.");
        const int here = int(m_actions.size());
        rewindTo(here + int(m_future.size()));
        const QString why = saveTo(path);
        rewindTo(here);
        return why;
    }
    QString target = path;
    if (target.startsWith(QLatin1String("file://")))
        target = QUrl(target).toLocalFile();
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".omamake"), Qt::CaseInsensitive))
        target += QStringLiteral(".omamake");
    const QString oldName = m_components.front().name;
    m_components.front().name = QFileInfo(target).completeBaseName();   // the design is named after its file
    QSaveFile file(target);
    if (!QDir().mkpath(QFileInfo(target).absolutePath()) || !file.open(QIODevice::WriteOnly)) {
        m_components.front().name = oldName;
        return QStringLiteral("Couldn't write %1: %2").arg(target, file.errorString());
    }
    // The big texts (each kept, base64) go straight from memory into the file, never through the JSON (fast-save,
    // 2026-11-26): the same file as before, without a copy of every solid made and written twice.
    std::map<quint64, QByteArray> blobs;
    const QByteArray json = QJsonDocument(toJson(&blobs)).toJson(QJsonDocument::Indented);
    if (!writeSpliced(json, [&](quint64 key) { const auto it = blobs.find(key); return it == blobs.end() ? QByteArray() : it->second; }, file))
        file.cancelWriting();
    if (!file.commit()) {
        m_components.front().name = oldName;
        return QStringLiteral("Couldn't write %1: %2").arg(target, file.errorString());
    }
    qInfo().noquote() << "saved:" << target;
    if (target != m_filePath) {
        m_filePath = target;
        emit fileChanged();
    }
    if (oldName != m_components.front().name)
        emit structureChanged();
    return {};
}

QString Document::exportName() const {
    return m_body ? m_bodies.at(int(m_body)).name : m_components.front().name;
}

QString Document::exportTo(const QString &path, const QVariantList &bodies) {
    if (m_importing || m_working)
        return QStringLiteral("Wait for the import to finish.");
    if (!m_body || m_bodies.empty())
        return QStringLiteral("There's no body to export.");
    // The bodies asked for (Export STEP's pick, GB-082), taken in the design's own order, so the whole
    // design picked gives exactly the file every body always gave.
    std::set<int> wanted;
    for (const QVariant &b : bodies)
        wanted.insert(b.toInt());
    const auto counts = [&](int id) { return wanted.empty() || wanted.count(id) > 0; };
    if (!wanted.empty() && std::none_of(m_bodies.begin(), m_bodies.end(), [&](const auto &e) { return wanted.count(e.first) > 0; }))
        return QStringLiteral("That has no bodies to export.");
    QString target = path;
    if (target.startsWith(QLatin1String("file://")))
        target = QUrl(target).toLocalFile();
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".step"), Qt::CaseInsensitive) && !target.endsWith(QLatin1String(".stp"), Qt::CaseInsensitive))
        target += QStringLiteral(".step");
    std::string why;
    // Every body, joined into one solid for the file (STEP here holds a single shape).
    omamake::BodyId all = 0;
    for (const auto &entry : m_bodies) {
        if (!counts(entry.first))
            continue;
        const omamake::BodyId one = omamake::BodyId(entry.first);
        if (!all) {
            all = one;
            continue;
        }
        const omamake::BodyId joined = m_engine->combine(all, one, omamake::Combine::Join);
        if (all != m_body && !m_bodies.count(int(all)))
            m_engine->release(all);
        if (!joined) {
            why = "Couldn't join the bodies for the file.";
            return QString::fromStdString(why);
        }
        all = joined;
    }
    const bool ok = m_engine->exportStep(all, target.toStdString(), why);
    if (!m_bodies.count(int(all)))
        m_engine->release(all);
    if (!ok)
        return QString::fromStdString(why);
    return {};
}

// The answers asked on Fit Curved Surfaces, as the engine takes them.
// A thread Fit found, as its step keeps it (owner, 2026-12-05): kept with the step, as fitted; threadTagsOf knows its
// faces from it, Thread changes it, Threads.js names the closest standard. Built again by the Thread tool (2026-12-06):
// what with, so clicking it opens the Thread tool on it.
static QVariantMap fitThreadFields(const omamake::FitThread &t, int body) {
    QVariantMap one{{QStringLiteral("at"), QVariantList{t.at[0], t.at[1], t.at[2]}},
                    {QStringLiteral("along"), QVariantList{t.along[0], t.along[1], t.along[2]}},
                    {QStringLiteral("length"), t.length}, {QStringLiteral("lead"), t.lead}, {QStringLiteral("left"), t.left},
                    {QStringLiteral("major"), t.major}, {QStringLiteral("minor"), t.minor},
                    {QStringLiteral("internal"), t.internal}, {QStringLiteral("starts"), t.starts},
                    {QStringLiteral("taper"), t.taper}, {QStringLiteral("body"), body}};
    if (t.rebuilt)
        one.insert(QVariantMap{{QStringLiteral("rebuilt"), true}, {QStringLiteral("wall"), t.wall}, {QStringLiteral("teeth"), t.teeth},
                               {QStringLiteral("from"), t.from}, {QStringLiteral("to"), t.to}, {QStringLiteral("chamfer"), t.chamfer},
                               {QStringLiteral("chamferSize"), t.chamferSize}, {QStringLiteral("headJoin"), t.headJoin},
                               {QStringLiteral("joinSize"), t.joinSize}, {QStringLiteral("runoutDepth"), t.runoutDepth},
                               {QStringLiteral("runoutWidth"), t.runoutWidth}, {QStringLiteral("sinkRadius"), t.sinkRadius},
                               {QStringLiteral("sinkSlope"), t.sinkSlope}, {QStringLiteral("blind"), t.blind},
                               {QStringLiteral("clearRadius"), t.clearRadius}, {QStringLiteral("shoulder"), t.shoulder}});
    // Where its tooth stops, and over how far round it tapers before (2026-12-09: the tapering tooth's faces, neither
    // turned nor screwed, marked it "modified by another operation"; threadTagsOf knows them by these).
    // Where its grooves sit (a groove's middle runs through it): kept, so changing it with Thread keeps the thread where
    // it was (2026-12-10: the edit cut it at the Thread tool's own angle, its tooth's start turned 2.3 rad round).
    if (t.rebuilt)
        one.insert(QStringLiteral("anchor"), QVariantList{t.anchor[0], t.anchor[1], t.anchor[2]});
    if (t.rebuilt && t.toothStops > 0) {
        QVariantList stops;
        for (int k = 0; k < std::min(t.toothStops, 2); ++k)
            stops << QVariantMap{{QStringLiteral("at"), QVariantList{t.stopAxis[k][0], t.stopAxis[k][1], t.stopAxis[k][2]}},
                                 {QStringLiteral("out"), QVariantList{t.stopOut[k][0], t.stopOut[k][1], t.stopOut[k][2]}},
                                 {QStringLiteral("fade"), t.stopFade[k]}};
        one.insert(QStringLiteral("stops"), stops);
    }
    return one;
}

static omamake::MeshStyle meshStyleOf(const QString &style) {
    return style == QLatin1String("low_poly") ? omamake::MeshStyle::LowPoly
           : style == QLatin1String("low_res") ? omamake::MeshStyle::LowRes
                                               : omamake::MeshStyle::Detailed;
}

void Document::importFile(const QString &path) {
    const QString file = path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
    if (m_importing || m_working)
        return;
    m_importing = true;
    m_importName = QFileInfo(file).completeBaseName();
    m_importStage = QStringLiteral("Reading the file");
    emit importChanged();

    // Off the main thread so the window stays alive; the engine is left alone until it's back
    // (undo, save and load wait while `importing`).
    QThread *worker = QThread::create([this, file] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        QElapsedTimer clock;
        clock.start();
        auto stage = [this](const char *text) {
            QMetaObject::invokeMethod(this, [this, what = QString::fromUtf8(text)] {
                m_importStage = what;
                emit importChanged();
            }, Qt::QueuedConnection);
        };
        std::string why;
        const bool meshFile = QRegularExpression(QStringLiteral("\\.(stl|obj)$"), QRegularExpression::CaseInsensitiveOption).match(file).hasMatch();
        const omamake::BodyId body = meshFile ? m_engine->importMesh(file.toStdString(), why, stage)
                                              : m_engine->importStep(file.toStdString(), why, stage);
        omamake::Mesh mesh;
        QByteArray packed;
        if (body) {
            stage("Making the triangles to draw");
            mesh = m_engine->mesh(body);
            const std::string bytes = m_engine->saveBody(body);
            packed = omamake::packBytes(QByteArray::fromRawData(bytes.data(), qsizetype(bytes.size())));
        }
        const double seconds = clock.elapsed() / 1000.0;
        QMetaObject::invokeMethod(this, [this, file, body, meshFile, mesh = std::move(mesh), packed, seconds, why] {
            m_importing = false;
            emit importChanged();
            if (!body) {
                emit importFinished(QString::fromStdString(why), seconds, 0, 0);
                return;
            }
            m_bodyFile = packed;
            placeImport(body, m_importName);
            m_importSolids[QString()] = packed;           // keyed by the record's time stamp just below
            QJsonObject step{{QStringLiteral("type"), meshFile ? QStringLiteral("import_mesh") : QStringLiteral("import_step")},
                             {QStringLiteral("body"), int(body)},
                             {QStringLiteral("name"), m_importName}};
            record(step, QStringLiteral("Imported %1").arg(m_importName));
            m_importSolids[m_actions.last().toObject().value(QStringLiteral("at")).toString()] = m_importSolids[QString()];
            m_importSolids.erase(QString());
            m_meshCache[int(body)] = std::move(mesh);     // already made off the main thread
            refreshMesh();
            emit changed();
            emit importFinished({}, seconds, int(m_mesh.faceCount), int(m_mesh.indices.size() / 3));
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

std::vector<Document::FitPair> Document::fitPairs(const QJsonObject &act) {
    std::vector<FitPair> out;
    for (const QJsonValue &v : act.value(QStringLiteral("fits")).toArray())
        out.push_back({v.toObject().value(QStringLiteral("from")).toInt(-1), v.toObject().value(QStringLiteral("body")).toInt()});
    if (out.empty())
        out.push_back({-1, act.value(QStringLiteral("body")).toInt()});
    return out;
}

QVariantList Document::fitBodiesOf(const QStringList &keys) const {
    QVariantList out;
    const auto add = [&out](int id) {
        if (!out.contains(id))
            out << id;
    };
    for (const QString &k : keys) {
        if (k.startsWith(QLatin1Char('b')) && m_bodies.count(k.mid(1).toInt()))
            add(k.mid(1).toInt());
        else if (k.startsWith(QLatin1Char('c')))
            for (const QVariant &b : bodiesUnder(k.mid(1).toInt()))
                add(b.toInt());
    }
    return out;
}

QString Document::fitName(const QVariantList &bodies) const {
    if (bodies.size() > 1)
        return QStringLiteral("%1 bodies").arg(bodies.size());
    if (bodies.size() == 1 && m_bodies.count(bodies[0].toInt()))
        return m_bodies.at(bodies[0].toInt()).name;
    return {};
}

void Document::fitSurfaces(const QString &style, const QVariantList &bodies) {
    if (m_importing || m_working)
        return;
    // The bodies picked (owner, 2026-12-07), each once; none given (a redo from before): the newest, as it was.
    std::vector<omamake::BodyId> picked;
    for (const QVariant &v : bodies)
        if (m_bodies.count(v.toInt()) && std::find(picked.begin(), picked.end(), omamake::BodyId(v.toInt())) == picked.end())
            picked.push_back(omamake::BodyId(v.toInt()));
    if (bodies.isEmpty() && m_body)
        picked.push_back(m_body);
    if (picked.empty()) {
        emit fitFinished(QStringLiteral("There's no body to fit."), 0, 0, 0, 0, 0, 0, 0);
        return;
    }
    // Fitting a fit only blurs it: the first went from the facets, the second from its own drawing.
    QStringList already;
    for (const QJsonValue &v : m_actions)
        if (v.toObject().value(QStringLiteral("type")).toString() == QLatin1String("fit_surfaces"))
            for (const FitPair &f : fitPairs(v.toObject()))
                if (std::find(picked.begin(), picked.end(), omamake::BodyId(f.body)) != picked.end()) {
                    already << m_bodies.at(f.body).name;
                    picked.erase(std::find(picked.begin(), picked.end(), omamake::BodyId(f.body)));
                }
    if (picked.empty()) {
        emit fitFinished(already.size() > 1 ? QStringLiteral("These bodies are already fitted (%1); undo that to fit them again.").arg(already.join(QStringLiteral(", ")))
                                            : QStringLiteral("This body is already fitted; undo that to fit it again."), 0, 0, 0, 0, 0, 0, 0);
        return;
    }
    m_importing = true;
    m_importName = m_bodies[int(picked.front())].name;
    m_importStage = QStringLiteral("Reading the facets");
    emit importChanged();

    struct One {
        omamake::BodyId from = 0, body = 0;
        QString name;
        omamake::FitResult result;
        omamake::Mesh mesh;
        QByteArray packed;
        std::string why;
    };
    std::vector<One> jobs;
    for (const omamake::BodyId b : picked)
        jobs.push_back({b, 0, m_bodies.at(int(b)).name, {}, {}, {}, {}});
    const QString kept = meshStyleOf(style) == omamake::MeshStyle::Detailed ? QStringLiteral("detailed") : style;
    QThread *worker = QThread::create([this, jobs = std::move(jobs), kept, already, style = meshStyleOf(kept)]() mutable {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        QElapsedTimer clock;
        clock.start();
        QString prefix;
        auto stage = [this, &prefix](const char *text) {
            QMetaObject::invokeMethod(this, [this, what = prefix + QString::fromUtf8(text)] {
                m_importStage = what;
                emit importChanged();
            }, Qt::QueuedConnection);
        };
        for (std::size_t i = 0; i < jobs.size(); ++i) {
            One &j = jobs[i];
            // Several: which one it is on, before each stage (one body: as before).
            prefix = jobs.size() > 1 ? QStringLiteral("%1 (%2 of %3): ").arg(j.name).arg(i + 1).arg(jobs.size()) : QString();
            j.result.threadsLater = true;
            j.body = m_engine->fitSurfaces(j.from, kFitShare, style, j.result, j.why, stage);
            if (j.body && j.result.threadsLater) {
                stage("Cutting the threads");
                const omamake::BodyId plain = j.body;
                j.body = fitThreadsCut(plain, j.result, j.why);
                m_engine->release(plain);
            }
            if (j.body) {
                stage("Making the triangles to draw");
                j.mesh = m_engine->mesh(j.body);
                const std::string bytes = m_engine->saveBody(j.body);
                j.packed = omamake::packBytes(QByteArray::fromRawData(bytes.data(), qsizetype(bytes.size())));
            }
            if (omamake::stopAsked())
                break;
        }
        const double seconds = clock.elapsed() / 1000.0;
        QMetaObject::invokeMethod(this, [this, jobs = std::move(jobs), kept, already, seconds]() mutable {
            m_importing = false;
            emit importChanged();
            // Those it couldn't fit, each with why (no silent failures); those it could are fitted all the same.
            QStringList failed;
            for (const One &j : jobs)
                if (!j.body)
                    failed << (jobs.size() > 1 ? j.name + QStringLiteral(": ") : QString()) + QString::fromStdString(j.why.empty() ? std::string("it was stopped") : j.why);
            for (const QString &name : already)
                failed << name + QStringLiteral(": already fitted");
            if (std::none_of(jobs.begin(), jobs.end(), [](const One &j) { return j.body != 0; })) {
                emit fitFinished(failed.join(QStringLiteral("; ")), seconds, 0, 0, 0, 0, 0, 0);
                return;
            }
            QJsonArray fits;
            QVariantList threads;
            omamake::FitResult sum;
            bool first = true;
            for (One &j : jobs) {
                if (!j.body)
                    continue;
                m_beforeFit.push_back({j.from, first ? m_bodyFile : QByteArray(), j.body});
                // Its drawing (made off the main thread) kept first, so swapBody's sliver check draws it again if it
                // takes slivers out (2026-12-07: kept after, the drawing from before numbered the faces otherwise than
                // the body, and Lite-built thread faces pointed at another thread).
                m_meshCache[int(j.body)] = std::move(j.mesh);
                swapBody(int(j.from), j.body, true);
                if (first)
                    m_bodyFile = j.packed;
                first = false;
                fits.append(QJsonObject{{QStringLiteral("from"), int(j.from)}, {QStringLiteral("body"), int(j.body)}});
                // The threads it found and built (owner, 2026-12-05): kept with the step, as fitted (no step of their own);
                // threadTagsOf knows their faces from these, Thread changes them, Threads.js names the closest standard.
                for (const omamake::FitThread &t : j.result.threads) {
                    QVariantMap one = fitThreadFields(t, int(j.body));
                    threads << one;
                }
                sum.cylinders += j.result.cylinders, sum.cones += j.result.cones, sum.spheres += j.result.spheres;
                sum.bowls += j.result.bowls, sum.trianglesLeft += j.result.trianglesLeft;
                sum.worstMm = std::max(sum.worstMm, j.result.worstMm);
            }
            emit structureChanged();
            const int firstBody = fits[0].toObject().value(QStringLiteral("body")).toInt();
            QJsonObject act{{QStringLiteral("type"), QStringLiteral("fit_surfaces")}, {QStringLiteral("body"), firstBody},
                            {QStringLiteral("from"), fits[0].toObject().value(QStringLiteral("from"))}, {QStringLiteral("fits"), fits},
                            {QStringLiteral("style"), kept}};
            if (!threads.isEmpty())
                act.insert(QStringLiteral("threads"), QJsonArray::fromVariantList(threads));
            record(act, fits.size() > 1 ? QStringLiteral("Fit Curved Surfaces (%1 bodies)").arg(fits.size()) : QStringLiteral("Fit Curved Surfaces"));
            // Its results, for the Timeline's background rebuild of an opened file: Fit works from the triangles the
            // mesh came in as, which a file doesn't keep, so the rebuild takes each fitted body as it was made (the
            // first by the step's time stamp, the others by it and their place, fitSolidKey).
            const QString at = m_actions.last().toObject().value(QStringLiteral("at")).toString();
            int k = 0;
            for (One &j : jobs)
                if (j.body) {
                    m_importSolids[fitSolidKey(at, k++)] = j.packed;
                }
            refreshMesh();
            emit changed();
            emit fitFinished(failed.join(QStringLiteral("; ")), seconds, sum.cylinders, sum.cones, sum.spheres, sum.bowls, sum.trianglesLeft, sum.worstMm, threads, int(fits.size()));
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

// The same body in the tree, a different solid behind it. The old solid is left to the caller.
void Document::swapBody(int was, omamake::BodyId body, bool quiet) {
    const int now = int(body);
    dropSlivers(now);
    m_bodies[now] = m_bodies[was];
    m_bodies.erase(was);
    for (Component &c : m_components)
        std::replace(c.bodies.begin(), c.bodies.end(), was, now);
    if (m_hidden.erase(QStringLiteral("b%1").arg(was)))
        m_hidden.insert(QStringLiteral("b%1").arg(now));
    m_body = body;
    // The old solid's mesh stays cached (owner, 2026-11-07): the Timeline's marker, undo and redo
    // show it again without meshing it again. It goes when the solid is released (releaseBody).
    if (!quiet)
        emit structureChanged();
}

void Document::placeImport(omamake::BodyId body, const QString &name) {
    addBody(body, m_active, name);
    m_bodies.at(int(body)).imported = true;          // the Browser's arrow (GB-106)
    emit structureChanged();
}

void Document::addCube(double sizeMm) {
    buildCube(sizeMm);
    record({{QStringLiteral("type"), QStringLiteral("cube")}, {QStringLiteral("size_mm"), sizeMm},
            {QStringLiteral("body"), int(m_body)},
            {QStringLiteral("undoable"), false}},   // the starting model, until real modelling exists
           QStringLiteral("Placed a %1 mm cube (Body1)").arg(sizeMm));
    refreshMesh();
    emit changed();
}

QJsonObject Document::recoveryState(std::vector<LaterSolid> &later, std::map<quint64, QByteArray> &blobs) {
    if (m_importing || m_working)
        return {};
    std::unique_lock<std::mutex> turn(m_engineLock, std::try_to_lock);   // a worker on the engine: not now
    if (!turn.owns_lock())
        return {};
    // A solid not made into text before (the new body of the step just made) is written by the recovery's writer,
    // off this thread: its work is taken here, the solid itself is never changed.
    std::vector<std::pair<int, std::function<std::string()>>> missing;
    m_laterSolids = &missing;
    QJsonObject out = toJson(&blobs);
    m_laterSolids = nullptr;
    for (auto &[body, write] : missing)
        if (write)
            later.push_back({body, std::move(write)});
    return out;
}

const Document::PackedText &Document::packedText(PackedText &kept, const QByteArray &bytes, bool withSource) const {
    if (kept.of.constData() != bytes.constData() || kept.of.size() != bytes.size() || (kept.text.isEmpty() && !bytes.isEmpty())) {
        kept.of = bytes;
        kept.text = bytes.toBase64();
        kept.key = 0;   // new bytes: a new key
        kept.source = withSource && !bytes.isEmpty() ? QString::fromStdString(m_engine->sourceOf(omamake::unpackBytes(bytes).toStdString())) : QString();
    }
    return kept;
}

int Document::recoveryRows(int steps) const {
    int rows = 0;
    for (int i = 0; i < std::min(steps, int(m_actions.size())); ++i) {
        const QJsonObject a = m_actions[i].toObject();
        const QString type = a.value(QStringLiteral("type")).toString();
        rows += !(a.contains(QStringLiteral("in_sketch")) || type == QLatin1String("finish_sketch") || type == QLatin1String("edit_sketch"));
    }
    return rows;
}

int Document::recoveryRewindTo() const {
    std::vector<int> rows;            // the design row's items (HistoryTimeline.fresh): a sketch's own steps aren't
    for (int i = 0; i < int(m_actions.size()); ++i) {
        const QJsonObject a = m_actions[i].toObject();
        const QString type = a.value(QStringLiteral("type")).toString();
        if (a.contains(QStringLiteral("in_sketch")) || type == QLatin1String("finish_sketch") || type == QLatin1String("edit_sketch"))
            continue;
        rows.push_back(i);
    }
    if (rows.size() < 2)
        return int(m_actions.size());
    return rows[std::max<std::size_t>(1, rows.size() - 2)];   // the history before the second-to-last item
}

QString Document::openRecovered(const QString &path, const QString &filePath, const QString &name) {
    const QString why = openFrom(path);
    if (!why.isEmpty())
        return why;
    m_filePath = filePath;
    if (!name.isEmpty())
        m_components.front().name = name;
    qInfo().noquote() << "recovered:" << path << "as" << (filePath.isEmpty() ? QStringLiteral("(not saved)") : filePath);
    emit fileChanged();
    emit structureChanged();
    return {};
}

bool Document::untouched() const {
    if (!m_filePath.isEmpty())
        return false;
    for (const QJsonValue &v : m_actions)
        if (v.toObject().value(QStringLiteral("undoable")).toBool(true))
            return false;
    return true;
}

void Document::openInNewWindow(const QString &path) const {
    const QString file = path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
    QProcess::startDetached(QCoreApplication::applicationFilePath(), {file});
}

// What a step changed in a sketch, small enough to keep in its record (owner, 2026-11-07: the Timeline works from
// what's saved, no shapes): every point, line, arc, curve and constraint as it was before (`put`) where it differs
// from after, the ids only after has (`drop`), and the counters, links and origin as they were. Measured fields
// (lengths, fully constrained...) aren't compared: they follow from the rest.
static QJsonObject leanElement(QJsonObject o) {
    for (const char *k : {"fully_constrained", "length_mm", "radius_mm", "measured_mm", "fixed", "circle_rim", "xyz_mm"})
        o.remove(QLatin1String(k));
    return o;
}

QJsonObject Document::sketchDiff(const SketchGeometry &before, const SketchGeometry &after) const {
    const QJsonObject b = geometryJson(before, nullptr), a = geometryJson(after, nullptr);
    QJsonObject put, drop;
    for (const char *kind : {"points", "lines", "arcs", "curves", "constraints"}) {
        const QString key = QLatin1String(kind);
        std::map<int, QJsonObject> was, now;
        for (const QJsonValue &v : b.value(key).toArray())
            was[v.toObject().value(QStringLiteral("id")).toInt()] = leanElement(v.toObject());
        for (const QJsonValue &v : a.value(key).toArray())
            now[v.toObject().value(QStringLiteral("id")).toInt()] = leanElement(v.toObject());
        QJsonArray puts, drops;
        for (const auto &[id, o] : was) {
            const auto it = now.find(id);
            if (it == now.end() || it->second != o)
                puts.append(o);
        }
        for (const auto &[id, o] : now)
            if (!was.count(id))
                drops.append(id);
        if (!puts.isEmpty())
            put.insert(key, puts);
        if (!drops.isEmpty())
            drop.insert(key, drops);
    }
    QJsonObject out{{QStringLiteral("next"), b.value(QStringLiteral("next"))}};
    if (!put.isEmpty())
        out.insert(QStringLiteral("put"), put);
    if (!drop.isEmpty())
        out.insert(QStringLiteral("drop"), drop);
    if (b.value(QStringLiteral("links")) != a.value(QStringLiteral("links")))
        out.insert(QStringLiteral("links"), b.value(QStringLiteral("links")));
    if (b.value(QStringLiteral("origin_uv")) != a.value(QStringLiteral("origin_uv")))
        out.insert(QStringLiteral("origin_uv"), b.value(QStringLiteral("origin_uv")));
    return out;
}

// Back from after to before with a sketchDiff.
void Document::unDiff(SketchGeometry &g, const QJsonObject &d) {
    const QJsonObject drop = d.value(QStringLiteral("drop")).toObject(), put = d.value(QStringLiteral("put")).toObject();
    const auto forget = [&](const QString &kind, int id) {
        if (kind == QLatin1String("points")) { g.points.erase(id); g.helperPoints.erase(id); g.projectedPoints.erase(id); }
        else if (kind == QLatin1String("lines")) { g.lines.erase(id); g.helperLines.erase(id); g.constructionLines.erase(id); }
        else if (kind == QLatin1String("arcs")) { g.arcs.erase(id); g.helperArcs.erase(id); g.constructionArcs.erase(id); }
        else if (kind == QLatin1String("curves")) { g.curves.erase(id); g.constructionCurves.erase(id); }
        else if (kind == QLatin1String("constraints")) g.constraints.erase(id);
    };
    for (auto it = drop.begin(); it != drop.end(); ++it)
        for (const QJsonValue &v : it.value().toArray())
            forget(it.key(), v.toInt());
    QJsonObject read;
    for (auto it = put.begin(); it != put.end(); ++it) {
        for (const QJsonValue &v : it.value().toArray())
            forget(it.key(), v.toObject().value(QStringLiteral("id")).toInt());
        read.insert(it.key(), it.value());
    }
    // readGeometry adds what's listed; the counters and links come from the diff (as they were before).
    const std::vector<SketchGeometry::Link> links = g.links;
    const int nl = g.nextLink;
    read.insert(QStringLiteral("next"), d.value(QStringLiteral("next")));
    readGeometry(g, read);
    g.links = links;
    g.nextLink = nl;
    if (d.contains(QStringLiteral("links"))) {
        g.links.clear();
        readLinks(g, d.value(QStringLiteral("links")).toArray());
    }
    const QJsonArray o = d.value(QStringLiteral("origin_uv")).toArray();
    if (o.size() == 2)
        g.origin = {o[0].toDouble(), o[1].toDouble()};
}

// Reads what geometryJson wrote (origin_uv apart: older files work it out from the plane).
void Document::readGeometry(SketchGeometry &g, const QJsonObject &o) {
    auto ints = [](const QJsonValue &v) {
        std::vector<int> out;
        for (const QJsonValue &x : v.toArray())
            out.push_back(x.toInt());
        return out;
    };
    for (const QJsonValue &x : o.value(QStringLiteral("points")).toArray()) {
        const QJsonObject p = x.toObject();
        const int id = p.value(QStringLiteral("id")).toInt();
        g.points[id] = {p.value(QStringLiteral("u")).toDouble(), p.value(QStringLiteral("v")).toDouble()};
        if (p.value(QStringLiteral("helper")).toBool())
            g.helperPoints.insert(id);
        if (p.value(QStringLiteral("projected")).toBool())
            g.projectedPoints.insert(id);
    }
    for (const QJsonValue &x : o.value(QStringLiteral("lines")).toArray()) {
        const QJsonObject l = x.toObject();
        const int id = l.value(QStringLiteral("id")).toInt();
        g.lines[id] = {l.value(QStringLiteral("a")).toInt(), l.value(QStringLiteral("b")).toInt()};
        if (l.value(QStringLiteral("helper")).toBool())
            g.helperLines.insert(id);
        if (l.value(QStringLiteral("construction")).toBool())
            g.constructionLines.insert(id);
    }
    for (const QJsonValue &x : o.value(QStringLiteral("arcs")).toArray()) {
        const QJsonObject k = x.toObject();
        const int id = k.value(QStringLiteral("id")).toInt();
        g.arcs[id] = {k.value(QStringLiteral("centre")).toInt(), k.value(QStringLiteral("a")).toInt(), k.value(QStringLiteral("b")).toInt()};
        if (k.value(QStringLiteral("helper")).toBool())
            g.helperArcs.insert(id);
        if (k.value(QStringLiteral("construction")).toBool())
            g.constructionArcs.insert(id);
    }
    for (const QJsonValue &x : o.value(QStringLiteral("curves")).toArray()) {
        const QJsonObject k = x.toObject();
        const int id = k.value(QStringLiteral("id")).toInt();
        SketchGeometry::Curve c;
        c.type = k.value(QStringLiteral("type")).toString();
        c.points = ints(k.value(QStringLiteral("points")));
        c.value = k.contains(QStringLiteral("rho")) ? k.value(QStringLiteral("rho")).toDouble() : k.value(QStringLiteral("height_mm")).toDouble();
        c.text = k.value(QStringLiteral("text")).toString();
        c.font = k.value(QStringLiteral("font")).toString();
        c.flags = k.value(QStringLiteral("flags")).toInt();
        c.path = ints(k.value(QStringLiteral("path")));
        c.anchor = k.value(QStringLiteral("anchor")).toDouble();
        g.curves[id] = c;
        if (k.value(QStringLiteral("construction")).toBool())
            g.constructionCurves.insert(id);
    }
    for (const QJsonValue &x : o.value(QStringLiteral("constraints")).toArray()) {
        const QJsonObject k = x.toObject();
        SketchGeometry::Constraint c(k.value(QStringLiteral("type")).toString(), k.value(QStringLiteral("first")).toInt(),
                                     k.value(QStringLiteral("second")).toInt(), k.value(QStringLiteral("u")).toDouble(),
                                     k.value(QStringLiteral("v")).toDouble());
        c.third = k.value(QStringLiteral("third")).toInt();
        // Files saved before u was always written: from the fields that say what it means.
        if (!k.contains(QStringLiteral("u"))) {
            if (k.contains(QStringLiteral("ends_swapped")))
                c.u = k.value(QStringLiteral("ends_swapped")).toBool() ? 1 : 0;
            else if (k.contains(QStringLiteral("outside")))
                c.u = k.value(QStringLiteral("outside")).toBool() ? 1 : 0;
            else if (k.contains(QStringLiteral("side")))
                c.u = k.value(QStringLiteral("side")).toDouble();
        }
        c.value = k.contains(QStringLiteral("value_mm")) ? k.value(QStringLiteral("value_mm")).toDouble()
                : k.contains(QStringLiteral("value_rad")) ? k.value(QStringLiteral("value_rad")).toDouble()
                : k.value(QStringLiteral("angle_rad")).toDouble();
        c.unit = k.value(QStringLiteral("unit")).toString();
        c.driven = k.value(QStringLiteral("driven")).toBool();
        c.expr = k.value(QStringLiteral("expr")).toString();
        c.exprFlip = k.value(QStringLiteral("expr_flip")).toBool();
        const QJsonArray label = k.contains(QStringLiteral("label_offset_mm")) ? k.value(QStringLiteral("label_offset_mm")).toArray()
                                                                               : k.value(QStringLiteral("label_along_lines_mm")).toArray();
        if (label.size() == 2) {
            c.labelPlaced = true;
            c.labelU = label[0].toDouble();
            c.labelV = label[1].toDouble();
        }
        g.constraints[k.value(QStringLiteral("id")).toInt()] = c;
    }
    readLinks(g, o.value(QStringLiteral("links")).toArray());
    const QJsonObject n = o.value(QStringLiteral("next")).toObject();
    g.nextPoint = n.value(QStringLiteral("point")).toInt(1);
    g.nextLine = n.value(QStringLiteral("line")).toInt(1);
    g.nextArc = n.value(QStringLiteral("arc")).toInt(1);
    g.nextCurve = n.value(QStringLiteral("curve")).toInt(1);
    g.nextConstraint = n.value(QStringLiteral("constraint")).toInt(1);
}

QString Document::openFrom(const QString &path) {
    if (m_importing || m_working)
        return QStringLiteral("Wait for the import to finish.");
    const QString source = path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
    QFile file(source);
    if (!file.open(QIODevice::ReadOnly))
        return QStringLiteral("Couldn't open %1: %2").arg(source, file.errorString());
    // Test only (OMAMAKE_THREAD_STAGES): how long each part of opening holds the window's thread.
    static const bool sayOpen = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
    QElapsedTimer openClock;
    openClock.start();
    double openLap = 0;
    const auto lapOpen = [&](const char *what) {
        if (!sayOpen)
            return;
        const double now = openClock.nsecsElapsed() / 1e6;
        std::fprintf(stderr, "open stage %s %.1f ms\n", what, now - openLap);
        openLap = now;
    };
    QJsonParseError bad;
    QByteArray raw = file.readAll();
    // A recovery file: its big texts (solids, meshes) are files of their own, in "<its stem>.blobs" beside it.
    if (raw.contains(kBlobMark)) {
        const QFileInfo info(source);
        QString stem = info.fileName();
        if (const qsizetype dot = stem.lastIndexOf(QLatin1String(".s")); dot > 0)
            stem.truncate(dot);
        const QDir blobs(info.absoluteDir().filePath(stem + QStringLiteral(".blobs")));
        QBuffer whole;
        whole.open(QIODevice::WriteOnly);
        const bool ok = writeSpliced(raw, [&](quint64 key) {
            QFile f(blobs.filePath(QString::number(key)));
            return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
        }, whole);
        if (!ok)
            return QStringLiteral("%1: part of the saved design is missing.").arg(info.fileName());
        raw = whole.buffer();
    }
    const QJsonDocument parsed = QJsonDocument::fromJson(raw, &bad);
    raw.clear();
    const QJsonObject d = parsed.object();
    if (parsed.isNull() || d.value(QStringLiteral("format")).toString() != QLatin1String("omamake"))
        return QStringLiteral("%1 isn't an OmaMake design.").arg(QFileInfo(source).fileName());
    if (d.value(QStringLiteral("version")).toInt() > 1)
        return QStringLiteral("%1 was saved by a newer OmaMake.").arg(QFileInfo(source).fileName());
    // Each body's saved bytes, read once here. Bodies saved by the other engine (owner, 2026-11-26: the two engines
    // "need to understand eachother"): Lite reads the Heavy engine's exact solids itself (cut into triangles, the
    // exact solid kept for the next Save); the Heavy engine reads the exact solid a Lite body carries (one Lite opened
    // or imported, unchanged since), and makes the bodies Lite made itself again from the design's steps (m_awaiting).
    std::vector<std::pair<QJsonObject, std::string>> savedSolids;
    const bool fileLite = d.value(QStringLiteral("engine")).toString().startsWith(QLatin1String("Lite"));
    m_numberedBy = d.contains(QStringLiteral("engine")) ? (fileLite ? QStringLiteral("Lite") : QStringLiteral("Heavy")) : QString();
    const bool hereLite = m_engine->name().rfind("Lite", 0) == 0;
    int lacking = 0;
    for (const QJsonValue &v : d.value(QStringLiteral("solids")).toArray()) {
        const QJsonObject o = v.toObject();
        std::string bytes = omamake::unpackBytes(QByteArray::fromBase64(o.value(QStringLiteral("file")).toString().toLatin1())).toStdString();
        if (fileLite && !hereLite && omamake::exactInside(bytes).empty())
            ++lacking;
        savedSolids.emplace_back(o, std::move(bytes));
    }
    // A file with its steps but none of its bodies' solids (owner, 2026-12-02: such a file opened to an empty model in
    // Heavy, and closed the program before that): every body made again from the steps, as for a Lite body the Heavy
    // engine can't read (m_awaiting, the window waits under the popup). Only the oldest files (a cube, an import)
    // are built from their own records below.
    bool noneSaved = false;
    if (savedSolids.empty() && !d.value(QStringLiteral("bodies")).toArray().isEmpty())
        for (const QJsonValue &v : d.value(QStringLiteral("history")).toArray()) {
            const QString kind = v.toObject().value(QStringLiteral("type")).toString();
            if (kind != QLatin1String("cube") && kind != QLatin1String("import_step") && kind != QLatin1String("import_mesh")) {
                noneSaved = true;
                lacking = int(d.value(QStringLiteral("bodies")).toArray().size());
                qInfo().noquote() << "open:" << QFileInfo(source).fileName() << "holds no solids:" << lacking << "bodies made again from the design's steps";
                break;
            }
        }
    if (fileLite != hereLite && !savedSolids.empty())
        qInfo().noquote() << "open:" << QFileInfo(source).fileName() << "was saved by the" << (fileLite ? "Lite" : "Heavy") << "engine;"
                          << savedSolids.size() << "bodies, read by this one's"
                          << (hereLite ? "(exact solids cut into triangles)" : "(the exact solids they carry)")
                          << (lacking ? QStringLiteral("; %1 carry none: made again from the design's steps").arg(lacking) : QString());

    auto ints = [](const QJsonValue &v) {
        std::vector<int> out;
        for (const QJsonValue &x : v.toArray())
            out.push_back(x.toInt());
        return out;
    };
    // Everything here goes; the file's design takes its place.
    cancelBuild();
    m_faceRule = d.value(QStringLiteral("faces")).toInt(1);
    if (!m_background)
        omamake::setFaceRule(m_faceRule);
    m_awaiting.clear();
    m_awaitingWhy.clear();
    m_importSolids.clear();
    for (const auto &entry : m_bodies)
        m_engine->release(omamake::BodyId(entry.first));
    if (m_body && !m_bodies.count(int(m_body)))
        m_engine->release(m_body);
    m_body = 0;
    m_shownSet = false;
    m_nextBody = 1;
    m_stepFile.clear();
    m_bodyFile.clear();
    for (const Fitted &before : m_beforeFit)
        m_engine->release(before.body);
    m_beforeFit.clear();
    m_components.clear();
    m_bodies.clear();
    m_sketches.clear();
    m_planes.clear();
    m_nextPlane = 1;
    m_hidden.clear();
    m_snapshots.clear();
    m_dragBefore.clear();
    m_openSketch = 0;
    m_tween.reset();
    m_liveSketch = 0;
    m_liveWaiting = false;
    m_actions = {};
    m_edit = EditState{};                // GB-102: kept Timeline edits go with the old design
    dropEditStates(m_editUndo, 0);
    dropEditStates(m_editRedo, 0);
    clearRedo();
    for (const Redo &r : m_future)
        for (const omamake::BodyId b : r.parked)
            m_engine->release(b);
    m_future.clear();
    m_meshCache.clear();
    m_params.clear();
    m_nextParameter = 1;
    m_dxfExports = d.value(QStringLiteral("dxf_exports")).toArray();
    m_sketchChanged.clear();
    m_savedChanged.clear();
    {
        const QJsonObject at = d.value(QStringLiteral("sketch_changed_at")).toObject();
        for (auto it = at.begin(); it != at.end(); ++it)
            m_savedChanged.insert(it.key().toInt(), QDateTime::fromString(it.value().toString(), Qt::ISODateWithMs));
    }
    m_stampsFromFile = true;

    // Bodies: made again by their history (so far only the starting cube), then the file's
    // components and bodies take over; the engine may number bodies differently, so their keys follow.
    m_components = {rootComponent()};
    // A design saved with every body's solid (several bodies): they come back as they were; the
    // saved ids stand for the new ones. Older files rebuild their one body from the history below.
    std::map<QString, std::string> sources;          // the meshes imported bodies came in as (see toJson)
    for (const QJsonValue &v : d.value(QStringLiteral("sources")).toArray()) {
        const QJsonObject o = v.toObject();
        sources[o.value(QStringLiteral("name")).toString()] = omamake::unpackBytes(QByteArray::fromBase64(o.value(QStringLiteral("mesh")).toString().toLatin1())).toStdString();
    }
    const auto tieSource = [&](const std::string &bytes, const QString &name) {
        if (const auto found = sources.find(name); !name.isEmpty() && found != sources.end())
            m_engine->addSource(bytes, name.toStdString(), found->second);
    };
    std::map<int, int> solidOf;
    for (auto &[o, bytes] : savedSolids) {
        // A Lite body with no exact solid is made from the design's steps, always: its triangles alone would give a
        // faceted body (Lite's triangles stand for a body only as an Import Mesh step's own solid, read in the rebuild).
        if (fileLite && !hereLite && omamake::exactInside(bytes).empty())
            continue;
        tieSource(bytes, o.value(QStringLiteral("source")).toString());
        const omamake::BodyId id = m_engine->loadBody(bytes);
        if (id)
            solidOf[o.value(QStringLiteral("id")).toInt()] = int(id);
        else
            qWarning().noquote() << "open: saved body" << o.value(QStringLiteral("id")).toInt() << "couldn't be read (" << bytes.size()
                                 << "bytes); it is left out";
        std::string().swap(bytes);
    }
    savedSolids.clear();
    lapOpen("read, parsed and the solids loaded");
    const bool haveSolids = !solidOf.empty() || lacking;   // (every body Lite's own: all of them made from the steps)
    // The file's last imported body (body_file), read once: it was read again for every history step (decoded and
    // unpacked each time; with no import, an empty text that printed "qUncompress: Input data is corrupted" per step).
    m_bodyFile = QByteArray::fromBase64(d.value(QStringLiteral("body_file")).toString().toLatin1());
    if (!m_bodyFile.isEmpty())
        tieSource(omamake::unpackBytes(m_bodyFile).toStdString(), d.value(QStringLiteral("body_file_source")).toString());
    for (const QJsonValue &v : d.value(QStringLiteral("history")).toArray()) {
        QJsonObject a = v.toObject();
        if (!haveSolids && a.value(QStringLiteral("type")).toString() == QLatin1String("cube"))
            buildCube(a.value(QStringLiteral("size_mm")).toDouble());
        const QString kind = a.value(QStringLiteral("type")).toString();
        if (haveSolids) {
            // the solids are already back
        } else if ((kind == QLatin1String("import_step") || kind == QLatin1String("import_mesh")) && !m_bodyFile.isEmpty()) {
            m_body = m_engine->loadBody(omamake::unpackBytes(m_bodyFile).toStdString());
            if (!m_body)
                qWarning().noquote() << "open: the saved body couldn't be read";
        } else if (kind == QLatin1String("import_step")) {
            m_stepFile = QByteArray::fromBase64(d.value(QStringLiteral("step_file")).toString().toLatin1());
            const QString temp = QDir::temp().filePath(QStringLiteral("omamake-%1.step").arg(QCoreApplication::applicationPid()));
            QFile out(temp);
            std::string why;
            if (out.open(QIODevice::WriteOnly) && out.write(omamake::unpackBytes(m_stepFile)) > 0) {
                out.close();
                m_body = m_engine->importStep(temp.toStdString(), why, [](const char *) {});
            }
            QFile::remove(temp);
            if (!m_body)
                qWarning().noquote() << "open: the imported STEP file couldn't be rebuilt:" << QString::fromStdString(why);
        }
        // Body ids in the records: the file's bodies take this window's ids; a body gone before the save gets
        // its id negated, so it can never be taken for one of this window's (the background rebuild follows
        // bodies by these ids, step by step).
        if (haveSolids) {
            const auto id = [&solidOf](int was) { return solidOf.count(was) ? solidOf.at(was) : (was > 0 ? -was : was); };
            renumberRecord(a, id);
        }
        if (a.contains(QStringLiteral("solid"))) {      // an import's own solid (see save)
            m_importSolids[a.value(QStringLiteral("at")).toString()] = QByteArray::fromBase64(a.value(QStringLiteral("solid")).toString().toLatin1());
            tieSource(omamake::unpackBytes(m_importSolids[a.value(QStringLiteral("at")).toString()]).toStdString(), a.value(QStringLiteral("solid_source")).toString());
            a.remove(QStringLiteral("solid"));
            a.remove(QStringLiteral("solid_source"));
        }
        if (a.contains(QStringLiteral("fits"))) {        // a fit's other bodies' own solids (see save)
            QJsonArray fits = a.value(QStringLiteral("fits")).toArray();
            for (int k = 1; k < fits.size(); ++k) {
                QJsonObject f = fits[k].toObject();
                if (!f.contains(QStringLiteral("solid")))
                    continue;
                const QString key = fitSolidKey(a.value(QStringLiteral("at")).toString(), k);
                m_importSolids[key] = QByteArray::fromBase64(f.value(QStringLiteral("solid")).toString().toLatin1());
                tieSource(omamake::unpackBytes(m_importSolids[key]).toStdString(), f.value(QStringLiteral("solid_source")).toString());
                f.remove(QStringLiteral("solid"));
                f.remove(QStringLiteral("solid_source"));
                fits[k] = f;
            }
            a.insert(QStringLiteral("fits"), fits);
        }
        a.insert(QStringLiteral("undoable"), false);     // done before it was saved
        m_actions.append(a);
    }
    m_components.clear();
    m_bodies.clear();

    for (const QJsonValue &v : d.value(QStringLiteral("components")).toArray()) {
        const QJsonObject o = v.toObject();
        Component c;
        c.id = o.value(QStringLiteral("id")).toInt();
        c.parent = o.value(QStringLiteral("parent")).toInt(-1);
        c.name = o.value(QStringLiteral("name")).toString();
        c.nextSketch = o.value(QStringLiteral("next_sketch")).toInt(1);
        c.components = ints(o.value(QStringLiteral("components")));
        c.bodies = ints(o.value(QStringLiteral("bodies")));
        c.sketches = ints(o.value(QStringLiteral("sketches")));
        m_components.push_back(c);
    }
    if (m_components.empty())
        m_components.push_back(rootComponent());
    m_active = d.value(QStringLiteral("active_component")).toInt();
    const QJsonObject next = d.value(QStringLiteral("next")).toObject();
    m_nextComponent = next.value(QStringLiteral("component")).toInt(1);
    m_nextSketch = next.value(QStringLiteral("sketch")).toInt(1);
    m_nextBody = next.value(QStringLiteral("body")).toInt(1);
    for (const QJsonValue &v : d.value(QStringLiteral("hidden")).toArray())
        m_hidden.insert(v.toString());
    for (const QJsonValue &v : d.value(QStringLiteral("parameters")).toArray()) {
        const QJsonObject o = v.toObject();
        Parameter p;
        p.id = o.value(QStringLiteral("id")).toInt();
        p.name = o.value(QStringLiteral("name")).toString();
        p.unit = o.value(QStringLiteral("unit")).toString(QStringLiteral("in"));
        p.expr = o.value(QStringLiteral("expr")).toString();
        p.comment = o.value(QStringLiteral("comment")).toString();
        m_params.push_back(p);
        m_nextParameter = std::max(m_nextParameter, p.id + 1);
    }
    m_nextParameter = std::max(m_nextParameter, d.value(QStringLiteral("next_parameter")).toInt(1));

    std::map<int, int> renumbered;        // saved id -> id now (engine numbers differ between runs)
    for (const QJsonValue &v : d.value(QStringLiteral("bodies")).toArray()) {
        const QJsonObject o = v.toObject();
        const int was = o.value(QStringLiteral("id")).toInt();
        const int now = haveSolids ? (solidOf.count(was) ? solidOf.at(was) : -1) : (m_body ? int(m_body) : was);
        if (now < 0 && lacking) {    // a body Lite made itself: made again from the steps (m_awaiting)
            Awaiting w;
            w.was = was;
            w.component = o.value(QStringLiteral("component")).toInt();
            w.name = o.value(QStringLiteral("name")).toString();
            w.imported = o.value(QStringLiteral("imported")).toBool();
            m_awaiting.push_back(w);
            continue;
        }
        if (now < 0)
            continue;      // its solid couldn't be read
        dropSlivers(now);  // one saved before the sliver check is put right as it is read
        m_bodies[now] = {o.value(QStringLiteral("component")).toInt(), o.value(QStringLiteral("name")).toString(), {}, {},
                         o.value(QStringLiteral("imported")).toBool()};
        renumbered[was] = now;
    }
    for (Component &c : m_components) {
        std::vector<int> kept;
        for (int id : c.bodies) {
            if (renumbered.count(id))
                kept.push_back(renumbered.at(id));
            for (Awaiting &w : m_awaiting)
                if (w.was == id && w.component == c.id)
                    w.position = int(kept.size());
        }
        c.bodies = kept;
    }
    {
        std::set<QString> hidden;
        for (const QString &key : m_hidden) {
            bool waiting = false;
            for (Awaiting &w : m_awaiting)
                if (key == QStringLiteral("b%1").arg(w.was))
                    waiting = w.hidden = true;
            if (waiting)
                continue;
            if (key.startsWith(QLatin1Char('b')) && renumbered.count(key.mid(1).toInt()))
                hidden.insert(QStringLiteral("b%1").arg(renumbered.at(key.mid(1).toInt())));
            else
                hidden.insert(key);
        }
        m_hidden = hidden;
    }
    if (!m_bodies.empty() && !m_body)
        m_body = omamake::BodyId(m_bodies.rbegin()->first);

    for (const QJsonValue &v : d.value(QStringLiteral("construction_planes")).toArray()) {
        const QJsonObject o = v.toObject();
        Named s;
        s.component = o.value(QStringLiteral("component")).toInt();
        s.name = o.value(QStringLiteral("name")).toString();
        const QJsonObject plane = o.value(QStringLiteral("plane")).toObject();
        for (auto it = plane.begin(); it != plane.end(); ++it) {
            const QJsonArray a = it.value().toArray();
            if (it.value().isArray() && a.size() == 3)
                s.plane.insert(it.key(), QVector3D(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble())));
            else
                s.plane.insert(it.key(), it.value().toVariant());
        }
        m_planes[o.value(QStringLiteral("id")).toInt()] = s;
    }
    m_nextPlane = std::max(d.value(QStringLiteral("next_plane")).toInt(1), m_planes.empty() ? 1 : m_planes.rbegin()->first + 1);
    for (const QJsonValue &v : d.value(QStringLiteral("sketches")).toArray()) {
        const QJsonObject o = v.toObject();
        Named s;
        s.component = o.value(QStringLiteral("component")).toInt();
        s.name = o.value(QStringLiteral("name")).toString();
        // The plane's vectors were written as [x, y, z].
        const QJsonObject plane = o.value(QStringLiteral("plane")).toObject();
        for (auto it = plane.begin(); it != plane.end(); ++it) {
            const QJsonArray a = it.value().toArray();
            if (it.value().isArray() && a.size() == 3)
                s.plane.insert(it.key(), QVector3D(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble())));
            else
                s.plane.insert(it.key(), it.value().toVariant());
        }
        SketchGeometry &g = s.geometry;
        const QJsonArray origin = o.value(QStringLiteral("origin_uv")).toArray();
        if (origin.size() == 2) {
            g.origin = {origin[0].toDouble(), origin[1].toDouble()};
        } else {                                         // saved before 2026-10-30: as addSketch works it out
            const QVector3D toOrigin = -s.plane.value(QStringLiteral("origin")).value<QVector3D>();
            g.origin = {QVector3D::dotProduct(toOrigin, s.plane.value(QStringLiteral("xAxis")).value<QVector3D>()),
                        QVector3D::dotProduct(toOrigin, s.plane.value(QStringLiteral("yAxis")).value<QVector3D>())};
        }
        readGeometry(g, o);
        m_sketches[o.value(QStringLiteral("id")).toInt()] = s;
    }

    workOutAreasLater();
    lapOpen("history, bodies and sketches read");
    m_filePath = source;
    restartWalk();         // the sketches' earlier states, worked out in the background from here
    // The design's steps from the file: built again in the background once the sketches' states are known.
    m_loaded = int(m_actions.size());
    m_buildDone = true;
    for (const QJsonValue &v : m_actions)
        if (changesBodies(v.toObject()) && v.toObject().value(QStringLiteral("type")).toString() != QLatin1String("cube"))
            m_buildDone = false;
    m_builtTo = m_buildDone ? m_loaded : 0;
    emit buildChanged();
    m_components.front().name = QFileInfo(source).completeBaseName();
    qInfo().noquote() << "opened:" << source;
    lapOpen("walk started");
    static const bool syncOpen = [] { const char *t = std::getenv("OMAMAKE_CPU_TEST"); return t && std::strstr(t, "syncopen"); }();
    if (!syncOpen)                       // test only: the old way, meshed here (A/B runs)
        meshOpenedLater();
    refreshMesh();
    lapOpen("model mesh");
    emit changed();
    lapOpen("changed told");
    emit structureChanged();
    lapOpen("structure told");
    sketchesEdited();
    lapOpen("sketches told");
    emit historyChanged();
    lapOpen("history told");
    emit fileChanged();
    lapOpen("file told");
    if (!m_awaiting.empty())
        startTranslation(QFileInfo(source).fileName(), noneSaved ? QStringLiteral("saved-without-bodies") : fileLite ? QStringLiteral("Lite") : QStringLiteral("Heavy"));
    return {};
}

void Document::buildCube(double sizeMm) {
    const omamake::BodyId box = m_engine->box(sizeMm, sizeMm, sizeMm);
    const omamake::BodyId placed = m_engine->translate(box, -sizeMm / 2, -sizeMm / 2, 0);
    m_engine->release(box);
    if (m_body) {
        const omamake::BodyId joined = m_engine->combine(m_body, placed, omamake::Combine::Join);
        m_engine->release(m_body);
        m_engine->release(placed);
        m_body = joined;
    } else {
        addBody(placed, 0);
        emit structureChanged();
    }
}

namespace {

QJsonArray xyz(const QVariant &v) {
    const QVector3D p = v.value<QVector3D>();
    return {p.x(), p.y(), p.z()};
}

} // namespace

int Document::addSketch(const QVariantMap &plane) {
    const int id = m_nextSketch++;
    Component *owner = component(m_active);
    const QString name = QStringLiteral("Sketch%1").arg(owner->nextSketch++);
    owner->sketches.push_back(id);
    m_sketches[id] = {owner->id, name, plane, {}};
    // Where the model's origin falls on the plane (square onto it, for a face that doesn't
    // pass through it): the sketch's Origin, which constraints can tie the sketch to.
    {
        double o[3], x[3], y[3];
        planeAxes(plane, o, x, y);
        m_sketches[id].geometry.origin = {-(o[0] * x[0] + o[1] * x[1] + o[2] * x[2]), -(o[0] * y[0] + o[1] * y[1] + o[2] * y[2])};
    }
    const QString on = plane.value(QStringLiteral("label")).toString();
    record({{QStringLiteral("type"), QStringLiteral("sketch")},
            {QStringLiteral("id"), id},
            {QStringLiteral("name"), name},
            {QStringLiteral("component"), owner->id},
            {QStringLiteral("origin"), xyz(plane.value(QStringLiteral("origin")))},
            {QStringLiteral("normal"), xyz(plane.value(QStringLiteral("normal")))},
            {QStringLiteral("x_axis"), xyz(plane.value(QStringLiteral("xAxis")))},
            {QStringLiteral("y_axis"), xyz(plane.value(QStringLiteral("yAxis")))},
            {QStringLiteral("on"), on},
            {QStringLiteral("active_component"), m_active}},
           QStringLiteral("Created %1 in %2 on %3").arg(name, owner->name, on.isEmpty() ? QStringLiteral("a plane") : on));
    m_openSketch = id;
    emit structureChanged();
    return id;
}

void Document::finishSketch(int id) {
    const auto found = m_sketches.find(id);
    if (found == m_sketches.end())
        return;
    record({{QStringLiteral("type"), QStringLiteral("finish_sketch")}, {QStringLiteral("sketch"), id},
            {QStringLiteral("name"), found->second.name}},
           QStringLiteral("Finished %1").arg(found->second.name));
    m_openSketch = 0;
    emit structureChanged();            // what was made after it comes back
}

void Document::editSketch(int id) {
    const auto found = m_sketches.find(id);
    if (found == m_sketches.end() || m_openSketch == id)
        return;
    // A hidden sketch shows again to be edited (its eye can hide it once inside); Ctrl+Z hides
    // it again.
    const bool wasHidden = m_hidden.erase(QStringLiteral("s%1").arg(id)) > 0;
    record({{QStringLiteral("type"), QStringLiteral("edit_sketch")}, {QStringLiteral("sketch"), id},
            {QStringLiteral("name"), found->second.name}, {QStringLiteral("was_hidden"), wasHidden}},
           QStringLiteral("Edited %1").arg(found->second.name));
    m_openSketch = id;
    emit structureChanged();            // what was made after it goes out of sight
}

QVariantMap Document::sketchPlane(int id) const {
    const auto found = m_sketches.find(id);
    return found == m_sketches.end() ? QVariantMap{} : found->second.plane;
}

QVariantMap Document::undo() {
    if (editUndoReady())
        return swapEdit(m_editUndo, m_editRedo, QStringLiteral("undid"));
    QJsonObject undone;
    return undoInto(m_redo, undone) ? undone.toVariantMap() : QVariantMap{};
}

QString Document::undoWait() const {
    if (m_importing || m_working)
        return QStringLiteral("busy");
    if (editUndoReady())
        return {};
    if (m_actions.isEmpty())
        return QStringLiteral("none");
    const QJsonObject last = m_actions.last().toObject();
    if (last.value(QStringLiteral("undoable")).toBool(true))
        return {};
    // the same tests undoInto makes, in its order
    if (last.value(QStringLiteral("type")).toString() == QLatin1String("cube") || int(m_actions.size()) > m_loaded)
        return QStringLiteral("none");
    if (changesBodies(last) && !builtAt(int(m_actions.size()) - 1))
        return m_buildDone ? QStringLiteral("failed") : QStringLiteral("building");
    return {};
}

// A sketch step taken back on the sketches `sketchOf` gives (Ctrl+Z on the document's own, the Timeline's
// working out on copies): 1 done, 0 not a step that changes a sketch's drawing, -1 it can't be (nothing kept).
// `snapshots`: whole copies kept in memory this session (null: only what the records hold).
int Document::unstepSketch(const QJsonObject &last, const std::function<SketchGeometry *(int)> &sketchOf,
                           std::map<int, SketchGeometry> *snapshots) {
    const QString type = last.value(QStringLiteral("type")).toString();
    if (last.contains(QStringLiteral("snapshot"))) {
        // Kept whole before the edit (every tool from Midpoint Line on): put back exactly that.
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        const auto kept = snapshots ? snapshots->find(last.value(QStringLiteral("snapshot")).toInt()) : std::map<int, SketchGeometry>::iterator{};
        if (found && snapshots && kept != snapshots->end()) {
            (*found) = kept->second;
            snapshots->erase(kept);
        } else if (found && last.contains(QStringLiteral("before"))) {
            unDiff((*found), last.value(QStringLiteral("before")).toObject());   // opened from a file
        } else {
            return -1;                       // made before this file was opened, by an older OmaMake: nothing kept
        }
    } else if (type == QLatin1String("line") || type == QLatin1String("rectangle") || type == QLatin1String("shape")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found)
            forgetSketchLines(*found, last);
    } else if (type == QLatin1String("text_edit")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found) {
            const QJsonObject was = last.value(QStringLiteral("was")).toObject();
            const auto k = (*found).curves.find(was.value(QStringLiteral("id")).toInt());
            if (k != (*found).curves.end()) {
                k->second.text = was.value(QStringLiteral("text")).toString();
                k->second.font = was.value(QStringLiteral("font")).toString();
                k->second.flags = was.value(QStringLiteral("flags")).toInt();
                k->second.anchor = was.value(QStringLiteral("anchor")).toDouble();
                k->second.value = was.value(QStringLiteral("height_mm")).toDouble();
            }
        }
    } else if (type == QLatin1String("parameters")) {
        for (const QJsonValue &v : last.value(QStringLiteral("dims")).toArray()) {
            const QJsonObject o = v.toObject();
            SketchGeometry *found = sketchOf(o.value(QStringLiteral("sketch")).toInt());
            if (!found)
                continue;
            const auto c = (*found).constraints.find(o.value(QStringLiteral("id")).toInt());
            if (c == (*found).constraints.end())
                continue;
            c->second.value = o.value(QStringLiteral("value")).toDouble();
            c->second.unit = o.value(QStringLiteral("unit")).toString();
            c->second.expr = o.value(QStringLiteral("expr")).toString();
            c->second.exprFlip = o.value(QStringLiteral("expr_flip")).toBool();
        }
        for (const QJsonValue &v : last.value(QStringLiteral("moved")).toArray()) {
            const QJsonObject o = v.toObject();
            SketchGeometry *found = sketchOf(o.value(QStringLiteral("sketch")).toInt());
            if (found)
                (*found).points[o.value(QStringLiteral("id")).toInt()] = {o.value(QStringLiteral("u")).toDouble(),
                                                                                        o.value(QStringLiteral("v")).toDouble()};
        }
    } else if (type == QLatin1String("dimension_value")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found) {
            SketchGeometry &g = (*found);
            const auto c = g.constraints.find(last.value(QStringLiteral("id")).toInt());
            if (c != g.constraints.end()) {
                c->second.value = last.value(QStringLiteral("value")).toDouble();
                c->second.unit = last.value(QStringLiteral("unit")).toString();
                c->second.expr = last.value(QStringLiteral("expr")).toString();
                c->second.exprFlip = last.value(QStringLiteral("expr_flip")).toBool();
            }
            for (const QJsonValue &v : last.value(QStringLiteral("moved")).toArray()) {
                const QJsonObject m = v.toObject();
                g.points[m.value(QStringLiteral("id")).toInt()] = {m.value(QStringLiteral("u")).toDouble(),
                                                                    m.value(QStringLiteral("v")).toDouble()};
            }
        }
    } else if (type == QLatin1String("drag") || type == QLatin1String("fix")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found) {
            SketchGeometry &g = (*found);
            for (const QJsonValue &v : last.value(QStringLiteral("moved")).toArray()) {
                const QJsonObject m = v.toObject();
                g.points[m.value(QStringLiteral("id")).toInt()] = {m.value(QStringLiteral("u")).toDouble(),
                                                                    m.value(QStringLiteral("v")).toDouble()};
            }
            for (const QJsonValue &v : last.value(QStringLiteral("added")).toArray())
                g.constraints.erase(v.toInt());
            for (const QJsonValue &v : last.value(QStringLiteral("removed")).toArray()) {
                const QJsonObject c = v.toObject();
                g.constraints[c.value(QStringLiteral("id")).toInt()] = {
                    QStringLiteral("fix"), c.value(QStringLiteral("point")).toInt(), 0,
                    c.value(QStringLiteral("u")).toDouble(), c.value(QStringLiteral("v")).toDouble()};
            }
        }
    } else if (type == QLatin1String("delete_constraints")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found) {
            SketchGeometry &g = (*found);
            for (const QJsonValue &v : last.value(QStringLiteral("removed")).toArray()) {
                const QJsonObject o = v.toObject();
                SketchGeometry::Constraint c(o.value(QStringLiteral("type")).toString(), o.value(QStringLiteral("first")).toInt(),
                                             o.value(QStringLiteral("second")).toInt(), o.value(QStringLiteral("u")).toDouble(),
                                             o.value(QStringLiteral("v")).toDouble());
                c.third = o.value(QStringLiteral("third")).toInt();
                c.value = o.value(QStringLiteral("value")).toDouble();
                c.unit = o.value(QStringLiteral("unit")).toString();
                g.constraints[o.value(QStringLiteral("id")).toInt()] = c;
            }
        }
    } else if (type == QLatin1String("constraint")) {
        SketchGeometry *found = sketchOf(last.value(QStringLiteral("sketch")).toInt());
        if (found) {
            SketchGeometry &g = (*found);
            g.constraints.erase(last.value(QStringLiteral("id")).toInt());
            for (const QJsonValue &v : last.value(QStringLiteral("moved")).toArray()) {
                const QJsonObject m = v.toObject();
                g.points[m.value(QStringLiteral("id")).toInt()] = {m.value(QStringLiteral("u")).toDouble(),
                                                                    m.value(QStringLiteral("v")).toDouble()};
            }
        }
    }
    else
        return 0;
    return 1;
}

bool Document::undoInto(std::vector<Redo> &into, QJsonObject &undone) {
    if (m_actions.isEmpty())
        return false;
    if (m_importing || m_working)
        return false;
    const QJsonObject last = m_actions.last().toObject();
    const QString type = last.value(QStringLiteral("type")).toString();
    // A step from an opened file (or the starting cube): one that changed bodies goes back to the design the
    // background rebuild made for before it; any other by its own record (a sketch step by its diff).
    const Built *built = nullptr;
    if (!last.value(QStringLiteral("undoable")).toBool(true)) {
        if (type == QLatin1String("cube") || int(m_actions.size()) > m_loaded)
            return false;
        if (changesBodies(last) && !(built = builtAt(int(m_actions.size()) - 1)))
            return false;
    }
    // The document as it is now, kept whole for Ctrl+Y; what the undo lets go of is parked in it.
    Redo kept{last, m_components, m_bodies, m_sketches, m_hidden, m_active, m_openSketch, m_nextComponent, m_nextBody,
              m_snapshots, m_params, m_extrudeKeep, m_beforeFit, m_body, m_stepFile, m_bodyFile, {}, m_planes};
    m_parking = &kept;
    struct Unpark { Redo *&p; ~Unpark() { p = nullptr; } } unpark{m_parking};
    if (built) {
        applyBuilt(*built);
        // The bodies put back are the rebuild's, numbered afresh; the steps left (and this one, for Ctrl+Y)
        // name them as the file did (a body gone before the save negated). Renumbered to the ones put back, or
        // a step made after this undo names bodies the earlier steps don't, and the file it's saved in can't
        // be built again (owner, 2026-11-21: a reopened model's thread undone and made again: no Ctrl+Z, no
        // Timeline delete or drag back past the new one).
        const std::map<int, int> &records = built->records;
        const auto id = [&records](int b) { const auto f = records.find(b); return f == records.end() ? b : f->second; };
        for (int k = 0; k + 1 < int(m_actions.size()); ++k) {
            QJsonObject a = m_actions[k].toObject();
            renumberRecord(a, id);
            m_actions[k] = a;
        }
        QJsonObject parked = last;
        renumberRecord(parked, id);
        kept.action = parked;
        if (type == QLatin1String("remove")) {      // GB-106: sketches and planes aren't in the rebuilt design
            putBack(last, true);
            sketchesEdited();
        }
    } else if (type == QLatin1String("rename")) {      // GB-106
        const QString key = last.value(QStringLiteral("key")).toString();
        const int id = key.mid(1).toInt();
        const QString was = last.value(QStringLiteral("from")).toString();
        if (key.startsWith(QLatin1Char('b')) && m_bodies.count(id))
            m_bodies.at(id).name = was;
        else if (key.startsWith(QLatin1Char('s')) && m_sketches.count(id))
            m_sketches.at(id).name = was;
        else if (key.startsWith(QLatin1Char('p')) && m_planes.count(id))
            m_planes.at(id).name = was;
        else if (key.startsWith(QLatin1Char('c')) && component(id)->id == id)
            component(id)->name = was;
        emit structureChanged();
    } else if (type == QLatin1String("remove")) {      // GB-106
        putBack(last, false);
        refreshMesh();
        sketchesEdited();
        emit changed();
        emit structureChanged();
    } else if (type == QLatin1String("sketch")) {
        removeSketch(last.value(QStringLiteral("id")).toInt());
        m_openSketch = 0;
    } else if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh")) {
        dropBody(last.contains(QStringLiteral("body")) ? last.value(QStringLiteral("body")).toInt() : int(m_body));
        m_stepFile.clear();
        m_bodyFile.clear();
        refreshMesh();
        emit changed();
        emit structureChanged();
    } else if (type == QLatin1String("fit_surfaces")) {
        // Every body it fitted (several since 2026-12-07), the last first; the first's file is the one kept before.
        const std::size_t n = std::min(fitPairs(last).size(), m_beforeFit.size());
        for (std::size_t i = 0; i < n; ++i) {
            const Fitted before = m_beforeFit.back();
            m_beforeFit.pop_back();
            const omamake::BodyId fitted = before.fitted ? before.fitted : m_body;
            if (!m_bodies.count(int(fitted)))
                continue;
            swapBody(int(fitted), before.body, true);
            releaseBody(fitted);
            if (i + 1 == n)
                m_bodyFile = before.file;
        }
        emit structureChanged();
        refreshMesh();
        emit changed();
    } else if (type == QLatin1String("extrude") || edgeStep(type) || deleteEdgeStep(type)) {
        const auto kept = m_extrudeKeep.find(last.value(QStringLiteral("token")).toInt());
        if (kept == m_extrudeKeep.end())
            return false;                    // made before this file was opened: the old solids aren't kept
        for (const QJsonValue &b : last.value(QStringLiteral("created")).toArray())
            dropBody(b.toInt());
        for (const QJsonValue &c : last.value(QStringLiteral("components")).toArray())
            removeComponent(c.toInt());
        // Bodies it joined into another (joinAll) back as they were, where they were.
        const QJsonArray absorbedList = last.value(QStringLiteral("absorbed")).toArray();
        for (int k = int(absorbedList.size()) - 1; k >= 0; --k) {   // last taken out, first put back: each at its place
            const QJsonObject o = absorbedList[k].toObject();
            const int id = o.value(QStringLiteral("id")).toInt(), component = o.value(QStringLiteral("component")).toInt();
            m_bodies[id] = {component, o.value(QStringLiteral("name")).toString(), {}, {}, o.value(QStringLiteral("imported")).toBool()};
            for (Component &c : m_components)
                if (c.id == component)
                    c.bodies.insert(c.bodies.begin() + std::clamp(o.value(QStringLiteral("at")).toInt(), 0, int(c.bodies.size())), id);
            if (o.value(QStringLiteral("hidden")).toBool())
                m_hidden.insert(QStringLiteral("b%1").arg(id));
        }
        for (const auto &[old, now] : kept->second) {
            if (!now)
                continue;                    // a body joined into another: put back above
            swapBody(now, omamake::BodyId(old));
            releaseBody(omamake::BodyId(now));
        }
        m_extrudeKeep.erase(kept);
        refreshMesh();
        emit changed();
        emit structureChanged();
    } else if (type == QLatin1String("component")) {
        removeComponent(last.value(QStringLiteral("id")).toInt());
        m_active = last.value(QStringLiteral("previous_active")).toInt();
        emit structureChanged();
    } else if (type == QLatin1String("visibility")) {
        const QString key = last.value(QStringLiteral("key")).toString();
        if (last.value(QStringLiteral("shown")).toBool())
            m_hidden.insert(key);
        else
            m_hidden.erase(key);
        emit structureChanged();
    } else if (type == QLatin1String("activate")) {
        m_active = last.value(QStringLiteral("from")).toInt();
        emit structureChanged();
    } else if (type == QLatin1String("move")) {
        placeInto(last.value(QStringLiteral("key")).toString(), last.value(QStringLiteral("from")).toInt(),
                  last.value(QStringLiteral("from_index")).toInt(-1));
        refreshMesh();
        emit changed();
    } else if (type == QLatin1String("finish_sketch")) {
        m_openSketch = last.value(QStringLiteral("sketch")).toInt();   // the window goes back into it
        emit structureChanged();
    } else if (type == QLatin1String("edit_sketch")) {
        m_openSketch = 0;                                               // the window leaves it
        if (last.value(QStringLiteral("was_hidden")).toBool())
            m_hidden.insert(QStringLiteral("s%1").arg(last.value(QStringLiteral("sketch")).toInt()));
        emit structureChanged();
    } else if (type == QLatin1String("construction_plane")) {
        removePlane(last.value(QStringLiteral("id")).toInt());
        emit structureChanged();
    } else if (const int done = unstepSketch(last, [this](int id) -> SketchGeometry * {
                   const auto found = m_sketches.find(id);
                   return found == m_sketches.end() ? nullptr : &found->second.geometry;
               }, &m_snapshots); done != 0) {
        if (done < 0)
            return false;
        if (type == QLatin1String("parameters")) {
            m_params.clear();
            for (const QJsonValue &v : last.value(QStringLiteral("was")).toArray()) {
                const QJsonObject o = v.toObject();
                m_params.push_back({o.value(QStringLiteral("id")).toInt(), o.value(QStringLiteral("name")).toString(),
                                    o.value(QStringLiteral("unit")).toString(), o.value(QStringLiteral("expr")).toString(),
                                    o.value(QStringLiteral("comment")).toString()});
            }
            emit parametersChanged();
        }
        sketchesEdited();
    }
    m_actions.removeLast();
    m_lowSeen = std::min(m_lowSeen, int(m_actions.size()));
    if (m_runStart > int(m_actions.size()))
        m_runStart = int(m_actions.size());
    m_parking = nullptr;
    into.push_back(std::move(kept));
    if (!m_quietSteps)
        qInfo().noquote() << "history: undid:" << last.value(QStringLiteral("summary")).toString();
    emit historyChanged();
    undone = last;
    return true;
}

QVariantMap Document::redo() {
    if (editRedoReady())
        return swapEdit(m_editRedo, m_editUndo, QStringLiteral("redid"));
    QJsonObject redone;
    return redoFrom(m_redo, redone) ? redone.toVariantMap() : QVariantMap{};
}

bool Document::redoFrom(std::vector<Redo> &from, QJsonObject &redone) {
    if (from.empty() || m_importing || m_working)
        return false;
    Redo r = std::move(from.back());
    from.pop_back();
    m_components = std::move(r.components);
    m_bodies = std::move(r.bodies);
    m_sketches = std::move(r.sketches);
    m_planes = std::move(r.planes);
    m_hidden = std::move(r.hidden);
    m_active = r.active;
    m_openSketch = r.openSketch;
    m_nextComponent = r.nextComponent;
    m_nextBody = r.nextBody;
    m_snapshots = std::move(r.snapshots);
    m_params = std::move(r.params);
    m_extrudeKeep = std::move(r.extrudeKeep);
    m_beforeFit = std::move(r.beforeFit);
    m_body = r.body;
    m_stepFile = std::move(r.stepFile);
    m_bodyFile = std::move(r.bodyFile);
    m_actions.append(r.action);
    m_textEditItem = -1;                        // a redone step is never added to by what comes next
    m_paramItem = -1;
    redone = r.action.toObject();
    if (!m_quietSteps)
        qInfo().noquote() << "history: redid:" << redone.value(QStringLiteral("summary")).toString();
    announceAll();
    return true;
}

QVariantMap Document::rewindStep(int actions) {
    if (actions < 1 || std::size_t(actions) > m_future.size())
        return {};
    const Redo &after = m_future[m_future.size() - std::size_t(actions)];
    const auto shown = [this](const std::map<int, Named> &bodies, const std::set<QString> &hidden) {
        QVariantList ids;
        for (const auto &entry : bodies)
            if (!hidden.count(QStringLiteral("b%1").arg(entry.first)) && (m_meshCache.count(entry.first) || m_meshOnDisk.count(entry.first)))
                ids << entry.first;
        return ids;
    };
    const QVariantList before = shown(m_bodies, m_hidden), then = shown(after.bodies, after.hidden);
    const QJsonObject last = after.action.toObject();
    QVariantMap out{{QStringLiteral("before"), before}, {QStringLiteral("after"), then},
                    {QStringLiteral("type"), last.value(QStringLiteral("type")).toString()}};
    // A construction plane: its spec, worked out by the Timeline (Document::planeFrame) with the design as it was
    // just before it, so it grows from what it was made from.
    if (last.value(QStringLiteral("type")).toString() == QLatin1String("construction_plane")) {
        out.insert(QStringLiteral("spec"), last.value(QStringLiteral("spec")).toObject().toVariantMap());
        return out;
    }
    if (last.value(QStringLiteral("type")).toString() != QLatin1String("extrude"))
        return out;
    // The extrude's plane, read the way it was made: the design is as it was just before it.
    ExtrudeJob job;
    QString why;
    // GB-098: a revolve has no straight slab to move along; the window then shows the step without one.
    if (!readExtrude(last.value(QStringLiteral("spec")).toObject().toVariantMap(), job, why) || job.places.empty() || job.revolve)
        return out;
    const omamake::Placement &place = job.places.front();
    const QVector3D origin(float(place.origin[0]), float(place.origin[1]), float(place.origin[2]));
    const QVector3D axis = QVector3D::crossProduct(QVector3D(float(place.x[0]), float(place.x[1]), float(place.x[2])),
                                                   QVector3D(float(place.y[0]), float(place.y[1]), float(place.y[2]))).normalized();
    // How far the extrude goes from its plane: its own length each side, as it was worked out (To Object
    // and All included). Only when that says nothing, how far the bodies that changed reach.
    // `low` and `high`: the span it fills along the axis (negative: the other side of the plane), so
    // the rewind only moves on the extrude's own side(s).
    float low = 0, high = 0;
    for (const ExtrudeSide &side : job.sides)
        for (std::size_t i = 0; i < side.from.size() && i < side.to.size(); ++i)
            for (const double d : {side.from[i], side.to[i]}) {
                low = std::min(low, float(d));
                high = std::max(high, float(d));
            }
    if (high - low > 0) {
        out.insert(QStringLiteral("origin"), origin);
        out.insert(QStringLiteral("axis"), axis);
        out.insert(QStringLiteral("low"), low);
        out.insert(QStringLiteral("high"), high);
        // Where on the plane it happens: the areas' box in the plane's own directions, grown by as much as
        // a taper can widen them over the length, so the split and its glow stay on what changes.
        double widen = 0;
        for (const ExtrudeSide &side : job.sides)
            widen = std::max(widen, std::abs(std::tan(side.taper * M_PI / 180)) * double(std::max(-low, high)));
        double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300;
        for (std::size_t a = 0; a < job.profiles.size() && a < job.places.size(); ++a) {
            // Each area's own placement, measured in the first one's directions (all lie on one plane).
            const omamake::Placement &pl = job.places[a];
            for (const auto &loop : job.profiles[a].loops)
                for (const omamake::Point2 &p : loop) {
                    double w[3];
                    for (int k = 0; k < 3; ++k)
                        w[k] = pl.origin[k] + p.x * pl.x[k] + p.y * pl.y[k] - place.origin[k];
                    const double u = w[0] * place.x[0] + w[1] * place.x[1] + w[2] * place.x[2];
                    const double v = w[0] * place.y[0] + w[1] * place.y[1] + w[2] * place.y[2];
                    u0 = std::min(u0, u); u1 = std::max(u1, u);
                    v0 = std::min(v0, v); v1 = std::max(v1, v);
                }
        }
        if (u0 <= u1) {
            const double margin = widen + 0.01 * std::max(u1 - u0, v1 - v0) + 0.05;
            out.insert(QStringLiteral("xAxis"), QVector3D(float(place.x[0]), float(place.x[1]), float(place.x[2])));
            out.insert(QStringLiteral("yAxis"), QVector3D(float(place.y[0]), float(place.y[1]), float(place.y[2])));
            out.insert(QStringLiteral("box"), QVariantList{u0 - margin, u1 + margin, v0 - margin, v1 + margin});
        }
        return out;
    }
    std::set<int> was, now;
    for (const QVariant &v : before)
        was.insert(v.toInt());
    for (const QVariant &v : then)
        now.insert(v.toInt());
    float reach = 0;
    const auto measure = [&](int id) {
        const omamake::Mesh &m = m_meshCache.at(id);
        for (std::size_t i = 0; i + 2 < m.positions.size(); i += 3)
            reach = std::max(reach, std::abs(QVector3D::dotProduct(QVector3D(m.positions[i], m.positions[i + 1], m.positions[i + 2]) - origin, axis)));
    };
    for (const int id : was)
        if (!now.count(id))
            measure(id);
    for (const int id : now)
        if (!was.count(id))
            measure(id);
    out.insert(QStringLiteral("origin"), origin);
    out.insert(QStringLiteral("axis"), axis);
    out.insert(QStringLiteral("low"), -reach);
    out.insert(QStringLiteral("high"), reach);
    return out;
}

void Document::fillBodies(MeshGeometry *faces, MeshGeometry *edges, const QVariantList &ids) const {
    omamake::Mesh joined;
    bool first = true;
    for (const QVariant &v : ids) {
        const auto found = m_meshCache.find(v.toInt());
        if (found == m_meshCache.end())
            continue;
        const omamake::Mesh &one = found->second;
        const auto base = std::uint32_t(joined.positions.size() / 3);
        joined.positions.insert(joined.positions.end(), one.positions.begin(), one.positions.end());
        joined.normals.insert(joined.normals.end(), one.normals.begin(), one.normals.end());
        for (const std::uint32_t i : one.indices)
            joined.indices.push_back(i + base);
        joined.edgeLines.insert(joined.edgeLines.end(), one.edgeLines.begin(), one.edgeLines.end());
        for (int k = 0; k < 3; ++k) {
            joined.min[k] = first ? one.min[k] : std::min(joined.min[k], one.min[k]);
            joined.max[k] = first ? one.max[k] : std::max(joined.max[k], one.max[k]);
        }
        first = false;
    }
    if (faces)
        faces->setMesh(joined);
    if (edges)
        edges->setMesh(joined);
}

void Document::announceAll() {
    refreshMesh();
    sketchesEdited();
    emit changed();
    emit structureChanged();
    emit parametersChanged();
    emit historyChanged();
}

int Document::rewindTo(int count, bool inSketch) {
    count = std::max(0, count);
    if (m_importing || m_working || count == int(m_actions.size()))
        return int(m_actions.size());
    const int open = m_openSketch;
    {
        // Every step's own announcements held back: one of each at the end, so a sketch of fifty
        // steps costs one redraw.
        const QSignalBlocker quiet(this);
        QJsonObject step;
        if (m_future.empty())
            m_staleAt = 0;
        // Steps Ctrl+Z took back with the marker at the end came after every step going behind the marker
        // now: they can't come back first going forward (that put them out of order), so they're let go,
        // as making a step lets them go (GB-106).
        if (m_future.empty() && int(m_actions.size()) > count && !m_redo.empty())
            clearRedo();
        while (int(m_actions.size()) > count && undoInto(m_future, step)) {}
        // Forward: anything Ctrl+Z took back before the marker comes back first (the steps behind
        // the marker were kept on top of it), and nothing goes forward over a step made meanwhile.
        if (int(m_actions.size()) < count && !futureStale()) {
            // Not a step made while the marker was back and taken back since: that one is another way
            // the design could have gone, and is dropped once the steps behind the marker come forward.
            while (!m_redo.empty() && (!m_staleAt || int(m_actions.size()) + 1 < m_staleAt) && redoFrom(m_redo, step)) {}
            if (!m_redo.empty())
                clearRedo();
            m_staleAt = 0;
            while (int(m_actions.size()) < count && !futureStale() && redoFrom(m_future, step)) {}
        }
        // A sketch's steps go together: never left inside one, unless the marker is in the open
        // sketch's own row (its steps only, so it stays open).
        m_openSketch = inSketch ? open : 0;
    }
    if (m_tween && m_tween->actions)
        m_tween.reset();         // the marker's in-between was for where the design was
    announceAll();
    return int(m_actions.size());
}

void Document::releaseBody(omamake::BodyId body) {
    if (m_builtOwned.count(int(body)))
        return;                          // kept for the opened file's earlier steps (m_built)
    if (m_parking) {
        m_parking->parked.push_back(body);
    } else {
        m_engine->release(body);
        m_meshCache.erase(int(body));
    }
}

void Document::clearRedo() {
    std::set<int> edits;                 // a kept Timeline edit's solids stay (GB-102)
    for (const auto *list : {&m_editUndo, &m_editRedo})
        for (const EditUndo &e : *list)
            for (const Redo &r : e.future) {
                for (const auto &[id, named] : r.bodies)
                    edits.insert(id);
                for (const omamake::BodyId b : r.parked)
                    edits.insert(int(b));
            }
    for (const Redo &r : m_redo)
        for (const omamake::BodyId b : r.parked) {
            if (edits.count(int(b)))
                continue;
            m_engine->release(b);
            m_meshCache.erase(int(b));
        }
    m_redo.clear();
}

// Every point's neighbours through what's drawn: lines, arcs and circles, curves.
static std::map<int, std::vector<int>> joined(const SketchGeometry &g) {
    std::map<int, std::vector<int>> out;
    const auto tie = [&](int a, int b) {
        if (a == b)
            return;
        out[a].push_back(b);
        out[b].push_back(a);
    };
    for (const auto &[id, l] : g.lines)
        tie(l.a, l.b);
    for (const auto &[id, k] : g.arcs) {
        tie(k.c, k.a);
        tie(k.c, k.b);
    }
    for (const auto &[id, k] : g.curves)
        for (std::size_t i = 1; i < k.points.size(); ++i)
            tie(k.points[i - 1], k.points[i]);
    return out;
}

// Where each point `born` (in `in`, not in the other state) starts from: the point its shape was
// started at. A shape drawn on from something already there (a line from an existing end, a rectangle
// on an existing corner) starts there; one drawn by itself starts at its own first point, the first
// click (the lowest id: points are numbered as they are made). Text is simply there (laid out in a box
// shrunk to nothing it would only jumble): its points start where they end.
static std::map<int, int> startsOf(const SketchGeometry &in, const std::set<int> &born) {
    const auto near = joined(in);
    std::set<int> text;
    for (const auto &[id, k] : in.curves)
        if (k.type == QLatin1String("text"))
            text.insert(k.points.begin(), k.points.end());
    std::map<int, int> out;
    for (const int seed : born) {               // lowest id first: each group's first click
        if (out.count(seed))
            continue;
        if (text.count(seed)) {
            out[seed] = seed;
            continue;
        }
        // The group of new points joined to it, and the oldest point already there that it touches.
        std::vector<int> group{seed}, todo{seed};
        std::set<int> seen{seed};
        int existing = 0;
        bool touches = false;
        while (!todo.empty()) {
            const int at = todo.back();
            todo.pop_back();
            const auto n = near.find(at);
            if (n == near.end())
                continue;
            for (const int next : n->second) {
                if (seen.count(next))
                    continue;
                seen.insert(next);
                if (born.count(next) && !text.count(next)) {
                    group.push_back(next);
                    todo.push_back(next);
                } else if (!born.count(next) && (!touches || next < existing)) {
                    existing = next;
                    touches = true;
                }
            }
        }
        for (const int p : group)
            out[p] = touches ? existing : seed;
    }
    return out;
}

// Nothing added or taken away between two states of a sketch (only moved).
static bool sameShape(const SketchGeometry &a, const SketchGeometry &b) {
    const auto same = [](const auto &x, const auto &y) {
        return x.size() == y.size() && std::equal(x.begin(), x.end(), y.begin(), [](const auto &p, const auto &q) { return p.first == q.first; });
    };
    return same(a.points, b.points) && same(a.lines, b.lines) && same(a.arcs, b.arcs) && same(a.curves, b.curves);
}

void Document::blendTween() {
    SketchTween &w = *m_tween;
    const double e = std::clamp(w.t, 0.0, 1.0);
    const auto lerp = [e](const SketchGeometry::Point &a, const SketchGeometry::Point &b) {
        return SketchGeometry::Point{a.u + (b.u - a.u) * e, a.v + (b.v - a.v) * e};
    };
    SketchGeometry g = w.to;
    std::set<int> born, gone;
    for (const auto &[id, p] : w.to.points)
        if (!w.from.points.count(id))
            born.insert(id);
    if (w.grow)
        for (const auto &[id, p] : w.from.points)
            if (!w.to.points.count(id))
                gone.insert(id);
    // Points in both glide.
    for (auto &[id, p] : g.points) {
        const auto was = w.from.points.find(id);
        if (was != w.from.points.end())
            p = lerp(was->second, p);
    }
    if (w.grow) {
        // What goes away shrinks back to where it was started, drawn from the state it's still in.
        for (const auto &[id, l] : w.from.lines)
            if (!g.lines.count(id))
                g.lines[id] = l;
        for (const auto &[id, k] : w.from.arcs)
            if (!g.arcs.count(id))
                g.arcs[id] = k;
        for (const auto &[id, k] : w.from.curves)
            if (!g.curves.count(id))
                g.curves[id] = k;
        g.helperLines.insert(w.from.helperLines.begin(), w.from.helperLines.end());
        g.helperPoints.insert(w.from.helperPoints.begin(), w.from.helperPoints.end());
        g.helperArcs.insert(w.from.helperArcs.begin(), w.from.helperArcs.end());
        g.constructionLines.insert(w.from.constructionLines.begin(), w.from.constructionLines.end());
        g.constructionArcs.insert(w.from.constructionArcs.begin(), w.from.constructionArcs.end());
        g.constructionCurves.insert(w.from.constructionCurves.begin(), w.from.constructionCurves.end());
        g.projectedPoints.insert(w.from.projectedPoints.begin(), w.from.projectedPoints.end());
        const auto from = startsOf(w.from, gone);
        for (const int id : gone) {
            const int start = from.at(id);
            const SketchGeometry::Point end = start == id ? w.from.points.at(id)
                                            : g.points.count(start) ? g.points.at(start) : w.from.points.at(start);
            const SketchGeometry::Point was = w.from.points.at(id);
            g.points[id] = {was.u + (end.u - was.u) * e, was.v + (end.v - was.v) * e};
        }
        // What's new grows out of where it was started.
        const auto to = startsOf(w.to, born);
        for (const int id : born) {
            const int start = to.at(id);
            const SketchGeometry::Point at = start == id ? w.to.points.at(id) : g.points.at(start);
            const SketchGeometry::Point end = w.to.points.at(id);
            g.points[id] = {at.u + (end.u - at.u) * e, at.v + (end.v - at.v) * e};
        }
    }
    w.shown = std::move(g);
}

bool Document::setSketchTween(int sketch, int actions, double t) {
    if (!sketch || actions < 1 || t <= 0 || t >= 1 || std::size_t(actions) > m_future.size()) {
        if (m_tween && m_tween->actions)
            m_tween.reset();
        return false;
    }
    const auto now = m_sketches.find(sketch);
    if (now == m_sketches.end())
        return false;
    if (!m_tween || m_tween->sketch != sketch || m_tween->actions != actions) {
        const Redo &after = m_future[m_future.size() - std::size_t(actions)];
        const auto then = after.sketches.find(sketch);
        if (then == after.sketches.end()) {
            m_tween.reset();
            return false;
        }
        SketchTween w;
        w.sketch = sketch;
        w.actions = actions;
        w.grow = true;
        w.from = now->second.geometry;
        w.to = then->second.geometry;
        w.heldFrom = w.from.fullyConstrained();
        w.heldTo = w.to.fullyConstrained();
        w.sameShape = sameShape(w.from, w.to);
        m_tween = std::move(w);
    }
    m_tween->t = t;
    blendTween();
    return true;
}

void Document::restartWalk() {
    const int n = int(m_actions.size());
    m_before.assign(std::size_t(n), {});
    m_walkAt = n;
    m_beforeTop = n;
    m_walkStuck = false;
    m_walkCur.clear();
    for (const auto &[id, sk] : m_sketches)
        m_walkCur[id] = sk.geometry;
    m_lowSeen = m_dirtyFrom = INT_MAX;
    if (m_walkTimer)
        m_walkTimer->start();
    emit walkChanged();
}

// Step i taken back on `cur` (the sketches when the history was i + 1 long), keeping what it changed as it was before.
bool Document::stepBack(int i, std::map<int, SketchGeometry> &cur) {
    const QJsonObject a = m_actions[i].toObject();
    Before b;
    b.at = a.value(QStringLiteral("at")).toString();
    if (a.value(QStringLiteral("type")).toString() == QLatin1String("sketch")) {
        const int id = a.value(QStringLiteral("id")).toInt();
        b.sketches[id] = std::nullopt;
        cur.erase(id);
    } else {
        std::set<int> touched;
        const int done = unstepSketch(a, [&](int id) -> SketchGeometry * {
            const auto found = cur.find(id);
            if (found == cur.end())
                return nullptr;
            touched.insert(id);
            return &found->second;
        }, nullptr);
        if (done < 0)
            return false;
        for (const int id : touched)
            b.sketches[id] = cur.at(id);
    }
    m_before[std::size_t(i)] = std::move(b);
    return true;
}

// What the history did since: steps gone, changed or added. What was worked out for steps still there stays (a step's
// before depends only on the steps before it).
void Document::syncWalk() {
    const int n = int(m_actions.size());
    int top = std::min({m_beforeTop, n, m_dirtyFrom});
    for (int i = std::max(m_walkAt, std::min(m_lowSeen, top)); i < top; ++i)
        if (m_before[std::size_t(i)].at != m_actions[i].toObject().value(QStringLiteral("at")).toString()) {
            top = i;
            break;
        }
    m_lowSeen = m_dirtyFrom = INT_MAX;
    if (top < m_walkAt || n < m_walkAt) {
        restartWalk();       // the walk's own starting point is gone
        return;
    }
    m_before.resize(std::size_t(n));
    if (top < n) {
        // New steps on top: from the sketches as they are now, back to the ones already known.
        std::map<int, SketchGeometry> cur;
        for (const auto &[id, sk] : m_sketches)
            cur[id] = sk.geometry;
        for (int i = n - 1; i >= top; --i)
            if (!stepBack(i, cur)) {
                restartWalk();
                m_walkStuck = true;
                return;
            }
    }
    m_beforeTop = n;
}

void Document::walkSome() {
    if (m_importing || m_working)
        return;
    const int was = m_walkAt;
    syncWalk();
    QElapsedTimer clock;
    clock.start();
    while (!m_walkStuck && m_walkAt > 0 && clock.elapsed() < 4) {
        if (!stepBack(m_walkAt - 1, m_walkCur)) {
            m_walkStuck = true;
            qInfo().noquote() << "timeline: sketches worked out back to step" << m_walkAt << "(the one before can't be taken back)";
            break;
        }
        --m_walkAt;
    }
    if (m_walkAt == 0 || m_walkStuck) {
        m_walkCur.clear();
        m_walkTimer->stop();
        if (!m_buildDone && !m_buildStarted && !qEnvironmentVariableIsSet("OMAMAKE_NO_BUILD"))   // (that: a test's baseline)
            startBuild();
    }
    if (m_walkAt != was)
        emit walkChanged();
}

static QVariantMap pointsOf(const SketchGeometry &g) {
    QVariantMap out;
    for (const auto &[id, p] : g.points)
        out[QString::number(id)] = QVariantList{p.u, p.v};
    return out;
}

QVariantMap Document::walkedSketchPoints(int sketch, int count) const {
    SketchGeometry g;
    return sketchAt(sketch, count, g) ? pointsOf(g) : QVariantMap{};
}

QVariantMap Document::shownSketchPoints(int sketch) const {
    const auto found = m_sketches.find(sketch);
    return found == m_sketches.end() ? QVariantMap{} : pointsOf(shownGeometry(sketch, found->second.geometry));
}

bool Document::sketchAt(int sketch, int count, SketchGeometry &out) const {
    const int n = int(m_actions.size());
    if (count < m_walkAt || count > n || m_beforeTop < n)
        return false;
    for (int j = count; j < n; ++j) {
        const auto found = m_before[std::size_t(j)].sketches.find(sketch);
        if (found != m_before[std::size_t(j)].sketches.end()) {
            if (!found->second)
                return false;
            out = *found->second;
            return true;
        }
    }
    const auto now = m_sketches.find(sketch);
    if (now == m_sketches.end())
        return false;
    out = now->second.geometry;
    return true;
}

// ---- The background rebuild of an opened file's design steps (modelBuiltTo) ----

struct Document::BuildStep {
    QJsonObject action; int count; std::map<int, Named> sketches; std::string solid; QByteArray step;
    std::vector<std::string> more;   // a fit step's other bodies, as fitted (fitPairs, from its second on)
};

struct Document::Arrived {
    std::map<int, Built> states;            // the rebuild's own solid ids
    std::map<int, Named> finalBodies;       // its bodies after the last step: the file's own bodies here
    struct Solid { std::string bytes; omamake::Mesh mesh; };
    std::map<int, Solid> solids;            // every other solid a state uses
    std::map<int, Solid> finalSolids;       // the last state's, when bodies are awaited (m_awaiting): sent too
    std::map<int, int> recordRename;        // an awaited body's record id (-was) -> its id here
    std::vector<int> order;                 // to load here, oldest state first
    std::size_t next = 0;
    std::map<int, int> toHere;              // its solid id -> this Document's
    bool matched = false;
    QString why;                            // set: it stopped (states only before `stoppedAt`)
    // A Thread, Chamfer or Fillet step's faces, kept by where they are (faceWhere) where the file had only their
    // numbers and this engine numbered them: the step's place in the history, its time, its spec so. Put in the
    // history here, so the next Save carries them and the other engine can find the faces (2026-11-26).
    struct Placed { int index; QString at; QJsonObject spec; };
    std::vector<Placed> placed;
};

// A chamfer's spec with every body it names (edges, faces, features' edges) passed through `id`.
// A step's record with its body ids renumbered by `id` (every place a record names a body).
void Document::renumberRecord(QJsonObject &a, const std::function<int(int)> &id) {
    const QString kind = a.value(QStringLiteral("type")).toString();
    const auto ids = [&id](const QJsonArray &list) { QJsonArray out; for (const QJsonValue &v : list) out.append(id(v.toInt())); return out; };
    // Fit's body (2026-12-06): a Thread step changing one of its threads names it.
    if (kind == QLatin1String("fit_surfaces")) {
        if (a.contains(QStringLiteral("body")))
            a.insert(QStringLiteral("body"), id(a.value(QStringLiteral("body")).toInt()));
        // Each body it fitted, the body before, and the body each thread is on (several since 2026-12-07).
        if (a.contains(QStringLiteral("from")))
            a.insert(QStringLiteral("from"), id(a.value(QStringLiteral("from")).toInt()));
        QJsonArray fits;
        for (const QJsonValue &v : a.value(QStringLiteral("fits")).toArray()) {
            QJsonObject f = v.toObject();
            f.insert(QStringLiteral("body"), id(f.value(QStringLiteral("body")).toInt()));
            f.insert(QStringLiteral("from"), id(f.value(QStringLiteral("from")).toInt()));
            fits.append(f);
        }
        if (!fits.isEmpty())
            a.insert(QStringLiteral("fits"), fits);
        QJsonArray threads;
        for (const QJsonValue &v : a.value(QStringLiteral("threads")).toArray()) {
            QJsonObject t = v.toObject();
            if (t.contains(QStringLiteral("body")))
                t.insert(QStringLiteral("body"), id(t.value(QStringLiteral("body")).toInt()));
            threads.append(t);
        }
        if (!threads.isEmpty())
            a.insert(QStringLiteral("threads"), threads);
    }
    if (kind == QLatin1String("extrude") || edgeStep(kind) || deleteEdgeStep(kind) || kind == QLatin1String("cube")
        || kind == QLatin1String("import_step") || kind == QLatin1String("import_mesh")) {
        if (a.contains(QStringLiteral("body")))
            a.insert(QStringLiteral("body"), id(a.value(QStringLiteral("body")).toInt()));
        a.insert(QStringLiteral("created"), ids(a.value(QStringLiteral("created")).toArray()));
        QJsonArray swaps;
        for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray())
            swaps.append(ids(v.toArray()));
        a.insert(QStringLiteral("swaps"), swaps);
        if (a.contains(QStringLiteral("absorbed"))) {   // joinAll: the bodies joined into another
            QJsonArray absorbed;
            for (const QJsonValue &v : a.value(QStringLiteral("absorbed")).toArray()) {
                QJsonObject o = v.toObject();
                o.insert(QStringLiteral("id"), id(o.value(QStringLiteral("id")).toInt()));
                o.insert(QStringLiteral("into"), id(o.value(QStringLiteral("into")).toInt()));
                absorbed.append(o);
            }
            a.insert(QStringLiteral("absorbed"), absorbed);
        }
        if (a.contains(QStringLiteral("frozen"))) {     // GB-102: a kept shape's ids too
            QJsonArray frozen;
            for (const QJsonValue &v : a.value(QStringLiteral("frozen")).toArray()) {
                QJsonObject o = v.toObject();
                o.insert(QStringLiteral("id"), id(o.value(QStringLiteral("id")).toInt()));
                if (o.value(QStringLiteral("was")).toInt())
                    o.insert(QStringLiteral("was"), id(o.value(QStringLiteral("was")).toInt()));
                frozen.append(o);
            }
            a.insert(QStringLiteral("frozen"), frozen);
        }
        if (kind == QLatin1String("extrude")) {
            QJsonObject spec = a.value(QStringLiteral("spec")).toObject();
            spec.insert(QStringLiteral("skip1"), ids(spec.value(QStringLiteral("skip1")).toArray()));
            spec.insert(QStringLiteral("skip2"), ids(spec.value(QStringLiteral("skip2")).toArray()));
            a.insert(QStringLiteral("spec"), spec);
        } else if (edgeStep(kind)) {
            a.insert(QStringLiteral("spec"), chamferBodies(a.value(QStringLiteral("spec")).toObject(), id));
        } else if (deleteEdgeStep(kind)) {
            QJsonObject spec = a.value(QStringLiteral("spec")).toObject();
            QJsonArray refs;
            for (const QJsonValue &v : spec.value(QStringLiteral("edges")).toArray()) {
                QJsonObject r = v.toObject();
                r.insert(QStringLiteral("body"), id(r.value(QStringLiteral("body")).toInt()));
                refs.append(r);
            }
            spec.insert(QStringLiteral("edges"), refs);
            a.insert(QStringLiteral("spec"), spec);
        }
    } else if ((kind == QLatin1String("visibility") || kind == QLatin1String("move") || kind == QLatin1String("rename")
                || kind == QLatin1String("remove"))
               && a.value(QStringLiteral("key")).toString().startsWith(QLatin1Char('b'))) {
        a.insert(QStringLiteral("key"), QStringLiteral("b%1").arg(id(a.value(QStringLiteral("key")).toString().mid(1).toInt())));
    }
    if (kind == QLatin1String("remove")) {          // GB-106: the bodies it took out, on this window's ids
        QJsonArray items;
        for (const QJsonValue &v : a.value(QStringLiteral("items")).toArray()) {
            QJsonObject o = v.toObject();
            if (o.value(QStringLiteral("k")).toString() == QLatin1String("b"))
                o.insert(QStringLiteral("id"), id(o.value(QStringLiteral("id")).toInt()));
            items.append(o);
        }
        a.insert(QStringLiteral("items"), items);
    }
    // GB-102: the parts a step was made from, held by their bodies (Timeline edit), on this window's.
    if (a.value(QStringLiteral("spec")).isObject())
        a.insert(QStringLiteral("spec"), heldBodies(a.value(QStringLiteral("spec")).toObject(), id));
    if (a.value(QStringLiteral("follow")).isObject())
        a.insert(QStringLiteral("follow"), heldBodies(a.value(QStringLiteral("follow")).toObject(), id));
}

QJsonObject Document::chamferBodies(const QJsonObject &spec, const std::function<int(int)> &id) {
    const auto refs = [&id](const QJsonArray &list) {
        QJsonArray out;
        for (const QJsonValue &v : list) {
            QJsonObject ref = v.toObject();
            ref.insert(QStringLiteral("body"), id(ref.value(QStringLiteral("body")).toInt()));
            out.append(ref);
        }
        return out;
    };
    QJsonObject out = spec;
    QJsonArray sets;
    for (const QJsonValue &v : spec.value(QStringLiteral("sets")).toArray()) {
        QJsonObject set = v.toObject();
        set.insert(QStringLiteral("edges"), refs(set.value(QStringLiteral("edges")).toArray()));
        set.insert(QStringLiteral("faces"), refs(set.value(QStringLiteral("faces")).toArray()));
        if (set.contains(QStringLiteral("edits")))
            set.insert(QStringLiteral("edits"), refs(set.value(QStringLiteral("edits")).toArray()));
        if (set.contains(QStringLiteral("points")))
            set.insert(QStringLiteral("points"), refs(set.value(QStringLiteral("points")).toArray()));
        QJsonArray features;
        for (const QJsonValue &f : set.value(QStringLiteral("features")).toArray()) {
            QJsonObject feature = f.toObject();
            feature.insert(QStringLiteral("edges"), refs(feature.value(QStringLiteral("edges")).toArray()));
            features.append(feature);
        }
        set.insert(QStringLiteral("features"), features);
        sets.append(set);
    }
    out.insert(QStringLiteral("sets"), sets);
    return out;
}

bool Document::changesBodies(const QJsonObject &a) {
    const QString type = a.value(QStringLiteral("type")).toString();
    return type == QLatin1String("extrude") || edgeStep(type) || deleteEdgeStep(type) || type == QLatin1String("import_step") || type == QLatin1String("import_mesh")
        || type == QLatin1String("fit_surfaces") || type == QLatin1String("cube")
        || ((type == QLatin1String("visibility") || type == QLatin1String("move") || type == QLatin1String("rename"))
            && a.value(QStringLiteral("key")).toString().startsWith(QLatin1Char('b')))
        || (type == QLatin1String("remove") && [&] {
               const QJsonArray items = a.value(QStringLiteral("items")).toArray();     // one array (begin and end of the same one)
               return std::any_of(items.begin(), items.end(), [](const QJsonValue &v) {
                   const QString k = v.toObject().value(QStringLiteral("k")).toString();
                   return k == QLatin1String("b") || k == QLatin1String("c"); });
           }());
}

void Document::cancelBuild() {
    if (m_buildCancel)
        *m_buildCancel = true;
    m_buildCancel.reset();
    ++m_buildGen;
    m_arrived.reset();
    if (m_buildTimer)
        m_buildTimer->stop();
    for (const int id : m_builtOwned)
        if (!m_bodies.count(id))
            m_engine->release(omamake::BodyId(id));
    m_builtOwned.clear();
    m_built.clear();
    m_buildStarted = false;
    m_buildDone = true;
    m_buildWhy.clear();
    m_builtTo = -1;
    m_buildingTo = -1;
    m_loaded = 0;
}

// The steps of the design up to `upTo` as a rebuild takes them (the open-time rebuild, startBuild; Lite's STEP
// export, which makes the design again in the Heavy engine): each step's record; a new sketch's plane; for an extrude,
// every sketch as it was then (from the walk); an import's solid. False (and why) when one can't be made again.
bool Document::buildPlan(int upTo, std::vector<BuildStep> &plan, QString &why) {
    const auto fail = [&why](const QString &w) { why = w; return false; };
    // What the thread needs, taken here: each step's record; a new sketch's plane; for an extrude, every sketch as
    // it was then (from the walk).
    std::set<int> made;
    const int n = std::min(upTo, int(m_actions.size()));
    for (int i = 0; i < n; ++i) {
        BuildStep s{m_actions[i].toObject(), i + 1, {}, {}, {}};
        const QString type = s.action.value(QStringLiteral("type")).toString();
        if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh") || type == QLatin1String("fit_surfaces")) {
            // The imported solid: its own (kept with the step), the body itself when nothing has changed it
            // since, the file's last import (body_file, when no Fit came after), or an older file's STEP file.
            bool last = true;
            for (int j = i + 1; j < n; ++j) {
                const QString later = m_actions[j].toObject().value(QStringLiteral("type")).toString();
                last = last && later != QLatin1String("import_step") && later != QLatin1String("import_mesh") && later != QLatin1String("fit_surfaces");
            }
            const int body = s.action.value(QStringLiteral("body")).toInt();
            const auto own = m_importSolids.find(s.action.value(QStringLiteral("at")).toString());
            if (own != m_importSolids.end())
                s.solid = omamake::unpackBytes(own->second).toStdString();
            else if (m_bodies.count(body))
                s.solid = m_engine->saveBody(omamake::BodyId(body));
            else if (last && !m_bodyFile.isEmpty())
                s.solid = omamake::unpackBytes(m_bodyFile).toStdString();
            else if (last && !m_stepFile.isEmpty() && type != QLatin1String("fit_surfaces"))
                s.step = omamake::unpackBytes(m_stepFile);
            if (s.solid.empty() && s.step.isEmpty())
                return fail(QStringLiteral("step %1 (%2): the imported body isn't in the file as it was imported")
                                .arg(i + 1).arg(s.action.value(QStringLiteral("summary")).toString()));
            // A fit of several bodies (2026-12-07): each other one as it was fitted, kept the same ways.
            if (type == QLatin1String("fit_surfaces")) {
                const std::vector<FitPair> pairs = fitPairs(s.action);
                for (std::size_t k = 1; k < pairs.size(); ++k) {
                    const auto kept = m_importSolids.find(fitSolidKey(s.action.value(QStringLiteral("at")).toString(), int(k)));
                    s.more.push_back(kept != m_importSolids.end() ? omamake::unpackBytes(kept->second).toStdString()
                                     : m_bodies.count(pairs[k].body) ? m_engine->saveBody(omamake::BodyId(pairs[k].body)) : std::string());
                    if (s.more.back().empty())
                        return fail(QStringLiteral("step %1 (%2): a fitted body isn't in the file as it was fitted")
                                        .arg(i + 1).arg(s.action.value(QStringLiteral("summary")).toString()));
                }
            }
        } else if (type == QLatin1String("sketch")) {
            const int id = s.action.value(QStringLiteral("id")).toInt();
            const auto found = m_sketches.find(id);
            if (found == m_sketches.end())
                return fail(QStringLiteral("sketch %1 isn't in the file").arg(id));
            Named named = found->second;
            named.geometry = {};
            s.sketches[id] = named;
            made.insert(id);
        } else if (type == QLatin1String("extrude") && s.action.contains(QStringLiteral("frozen"))) {
            // GB-102: kept as it was (its solids are in the record)
        } else if (type == QLatin1String("extrude")) {
            for (const int id : made) {
                Named named = m_sketches.at(id);
                if (!sketchAt(id, i, named.geometry))
                    continue;
                s.sketches[id] = std::move(named);
            }
            for (const QVariant &v : s.action.value(QStringLiteral("spec")).toObject().toVariantMap().value(QStringLiteral("areas")).toList()) {
                const QVariantMap area = v.toMap();
                if (area.value(QStringLiteral("kind")).toString() != QLatin1String("face") && !s.sketches.count(area.value(QStringLiteral("sketch")).toInt()))
                    return fail(QStringLiteral("the sketch of step %1 isn't known as it was then").arg(i + 1));
            }
        } else if (!changesBodies(s.action) && type != QLatin1String("component") && type != QLatin1String("activate")
                   && type != QLatin1String("visibility") && type != QLatin1String("move")
                   && type != QLatin1String("rename") && type != QLatin1String("remove")) {
            continue;                    // sketch steps: the sketches come with each extrude
        }
        plan.push_back(std::move(s));
    }
    return true;
}

// The plan's steps made again, oldest first, in `r` (a Document of its own engine, on a worker): `toR` follows the
// design's body ids to r's; `snap` is told after each step that changes bodies, `tell` how far it has got (at most
// every 120 ms). A step that can't be made stops it, `out.why` saying which and why. False: given up (`gone`).
bool Document::runPlan(Document &r, const std::vector<BuildStep> &plan, bool lite, const QString &numberedBy, Arrived &arrived,
                       std::map<int, int> &toR, const std::function<bool()> &gone, const std::function<void(int)> &tell,
                       const std::function<void(int, const QString &)> &snap) {
    Arrived *out = &arrived;
    QElapsedTimer told;
    told.start();
    std::map<int, int> stepToR;   // a thread step's number in the file -> in the rebuild (a thread changed later names it)
    for (const BuildStep &s : plan) {
        if (gone())
            return false;
        if (told.elapsed() > 120) {
            told.restart();
            tell(s.count - 1);
        }
        if (!out->why.isEmpty())
            break;
        const QJsonObject &a = s.action;
        const QString type = a.value(QStringLiteral("type")).toString();
        const QString at = a.value(QStringLiteral("at")).toString();
        if (gone())
            return false;
        const auto fail = [&](const QString &why) {
            out->why = QStringLiteral("%1 (%2)").arg(why, a.value(QStringLiteral("summary")).toString());
        };
        if (type == QLatin1String("sketch")) {
            const int id = a.value(QStringLiteral("id")).toInt();
            const int was = r.m_active;
            r.m_active = a.value(QStringLiteral("component")).toInt();
            r.m_nextSketch = id;
            r.component(r.m_active)->nextSketch = 0;   // set from the name below
            const QString name = a.value(QStringLiteral("name")).toString();
            bool okNumber = false;
            const int number = name.mid(6).toInt(&okNumber);
            r.component(r.m_active)->nextSketch = okNumber ? number : 1;
            r.addSketch(s.sketches.at(id).plane);
            r.m_openSketch = 0;
            r.m_active = was;
        } else if (type == QLatin1String("component")) {
            r.m_nextComponent = a.value(QStringLiteral("id")).toInt();
            r.m_active = a.value(QStringLiteral("previous_active")).toInt(a.value(QStringLiteral("parent")).toInt());
            r.newComponent(a.value(QStringLiteral("parent")).toInt(), a.value(QStringLiteral("made_active")).toBool(true));
        } else if (type == QLatin1String("activate")) {
            r.m_active = a.value(QStringLiteral("to")).toInt();
        } else if (type == QLatin1String("rename")) {      // GB-106: bodies and components carry their names
            const QString key = a.value(QStringLiteral("key")).toString();
            const QString to = a.value(QStringLiteral("to")).toString();
            if (key.startsWith(QLatin1Char('b'))) {
                const auto found = toR.find(key.mid(1).toInt());
                if (found == toR.end() || !r.m_bodies.count(found->second)) {
                    fail(QStringLiteral("a body renamed that can't be followed"));
                    continue;
                }
                r.m_bodies.at(found->second).name = to;
            } else if (key.startsWith(QLatin1Char('c')) && r.component(key.mid(1).toInt())->id == key.mid(1).toInt()) {
                r.component(key.mid(1).toInt())->name = to;
            }
        } else if (type == QLatin1String("remove")) {      // GB-106: what it took out
            bool lost = false;
            for (const QJsonValue &v : a.value(QStringLiteral("items")).toArray()) {
                const QJsonObject o = v.toObject();
                const QString k = o.value(QStringLiteral("k")).toString();
                const int id = o.value(QStringLiteral("id")).toInt();
                if (k == QLatin1String("b")) {
                    const auto found = toR.find(id);
                    if (found == toR.end() || !r.m_bodies.count(found->second)) {
                        lost = true;
                        continue;
                    }
                    for (Component &c : r.m_components)
                        c.bodies.erase(std::remove(c.bodies.begin(), c.bodies.end(), found->second), c.bodies.end());
                    r.m_bodies.erase(found->second);
                    toR.erase(found);
                } else if (k == QLatin1String("c") && id && r.component(id)->id == id) {
                    r.removeComponent(id);
                } else if (k == QLatin1String("s")) {
                    if (r.m_sketches.count(id))
                        r.removeSketch(id);
                } else if (k == QLatin1String("p")) {
                    r.m_planes.erase(id);
                }
            }
            if (lost) {
                fail(QStringLiteral("a body removed that can't be followed"));
                continue;
            }
        } else if (type == QLatin1String("move")) {
            QString key = a.value(QStringLiteral("key")).toString();
            if (key.startsWith(QLatin1Char('b'))) {
                const auto found = toR.find(key.mid(1).toInt());
                if (found == toR.end()) {
                    fail(QStringLiteral("a body moved that can't be followed"));
                    continue;
                }
                key = QStringLiteral("b%1").arg(found->second);
            }
            // A sketch or construction plane isn't in the rebuild unless an extrude used it: only bodies
            // and components have to be where the file has them.
            if (!r.placeInto(key, a.value(QStringLiteral("to")).toInt()) && (key.startsWith(QLatin1Char('b')) || key.startsWith(QLatin1Char('c')))) {
                fail(QStringLiteral("something moved that isn't there"));
                continue;
            }
        } else if (type == QLatin1String("visibility")) {
            QString key = a.value(QStringLiteral("key")).toString();
            if (key.startsWith(QLatin1Char('b'))) {
                const auto found = toR.find(key.mid(1).toInt());
                if (found == toR.end()) {
                    fail(QStringLiteral("a body shown or hidden that can't be followed"));
                    continue;
                }
                key = QStringLiteral("b%1").arg(found->second);
            }
            if (a.value(QStringLiteral("shown")).toBool())
                r.m_hidden.erase(key);
            else
                r.m_hidden.insert(key);
        } else if (type == QLatin1String("cube")) {
            r.addCube(a.value(QStringLiteral("size_mm")).toDouble());
            toR[a.value(QStringLiteral("body")).toInt()] = int(r.m_body);
        } else if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh")) {
            omamake::BodyId body = 0;
            std::string why;
            if (!s.solid.empty()) {
                body = r.m_engine->loadBody(s.solid);
            } else {
                const QString temp = QDir::temp().filePath(QStringLiteral("omamake-rebuild-%1.step").arg(QCoreApplication::applicationPid()));
                QFile file(temp);
                if (file.open(QIODevice::WriteOnly) && file.write(s.step) > 0) {
                    file.close();
                    body = r.m_engine->importStep(temp.toStdString(), why, [](const char *) {});
                }
                QFile::remove(temp);
            }
            if (!body) {
                fail(QStringLiteral("the imported body couldn't be read back ") + QString::fromStdString(why));
                continue;
            }
            r.placeImport(body, a.value(QStringLiteral("name")).toString());
            toR[a.value(QStringLiteral("body")).toInt()] = int(body);
        } else if (type == QLatin1String("fit_surfaces")) {
            // Each body it was run on takes the fitted solid as it was made: the bodies it names (several since
            // 2026-12-07), followed through the rebuild; a record from before, the newest body (as then).
            const std::vector<FitPair> pairs = fitPairs(a);
            QJsonObject mine = a;
            QJsonArray fits;
            std::map<int, int> fittedAs;   // the record's fitted body -> the rebuild's
            bool ok = true;
            QString fitAgainWhy;
            std::map<int, std::vector<omamake::FitThread>> foundAgain;   // a fitted body Fit was run again for -> its threads
            for (std::size_t k = 0; k < pairs.size() && ok; ++k) {
                const auto mapped = toR.find(pairs[k].from);
                const omamake::BodyId from = pairs[k].from < 0 ? r.m_body : mapped != toR.end() ? omamake::BodyId(mapped->second) : omamake::BodyId(0);
                omamake::BodyId body = from && r.m_bodies.count(int(from)) ? r.m_engine->loadBody(k ? s.more[k - 1] : s.solid) : 0;
                if (!body && from && r.m_bodies.count(int(from))) {
                    // No fitted solid this engine can read (2026-12-08: Lite builds Fit's threads itself since 2026-12-07,
                    // so a Lite file's Fit step carries none, and the Heavy engine opened it to no body at all): Fit run
                    // again on the body it was run on, as the step did, with its own Mesh Style.
                    const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
                    omamake::FitResult again;
                    std::string why;
                    again.threadsLater = true;
                    body = r.m_engine->fitSurfaces(from, kFitShare, meshStyleOf(a.value(QStringLiteral("style")).toString()), again, why, [](const char *) {});
                    if (body && again.threadsLater) {   // cut as Fit cuts them (fitThreadsCut)
                        const omamake::BodyId plain = body;
                        body = r.fitThreadsCut(plain, again, why);
                        r.m_engine->release(plain);
                    }
                    qInfo().noquote() << "open: Fit Curved Surfaces" << (k + 1) << "of" << pairs.size()
                                      << (body ? QStringLiteral("run again (no solid this engine reads)") : QStringLiteral("couldn't be run again: ") + QString::fromStdString(why));
                    if (!body)
                        fitAgainWhy = QString::fromStdString(why);
                    else
                        foundAgain[int(body)] = again.threads;
                }
                if (!body) {
                    ok = false;
                    break;
                }
                for (auto &[was, now] : toR)
                    if (now == int(from))
                        now = int(body);
                // And by its own id (2026-12-06: a Thread step changing one of Fit's threads names the fitted body).
                toR[pairs[k].body] = int(body);
                fittedAs[pairs[k].body] = int(body);
                r.swapBody(int(from), body);
                fits.append(QJsonObject{{QStringLiteral("from"), int(from)}, {QStringLiteral("body"), int(body)}});
            }
            if (!ok) {
                fail(fitAgainWhy.isEmpty() ? QStringLiteral("the fitted body couldn't be read back")
                                           : QStringLiteral("the fitted body couldn't be read back, nor Fit run again: ") + fitAgainWhy);
                continue;
            }
            // Its record too, with its threads (fitThreadRecord reads them when one is changed later).
            mine.insert(QStringLiteral("body"), fits[0].toObject().value(QStringLiteral("body")));
            if (a.contains(QStringLiteral("fits"))) {
                mine.insert(QStringLiteral("fits"), fits);
                mine.insert(QStringLiteral("from"), fits[0].toObject().value(QStringLiteral("from")));
            }
            QJsonArray threads;
            for (const QJsonValue &v : a.value(QStringLiteral("threads")).toArray()) {
                QJsonObject t = v.toObject();
                if (t.contains(QStringLiteral("body")) && fittedAs.count(t.value(QStringLiteral("body")).toInt()))
                    t.insert(QStringLiteral("body"), fittedAs.at(t.value(QStringLiteral("body")).toInt()));
                // Fit run again here (a Lite file, 2026-12-08): this engine's own reading of the thread, the one on the
                // same axis, so changing it takes off what this engine built (Lite's reading, a hair apart, left the
                // Heavy engine's cut with an 11.7 mm loose edge on the Flexium cap, and the file opened to no body).
                const auto mine = foundAgain.find(t.value(QStringLiteral("body")).toInt());
                if (mine != foundAgain.end()) {
                    const QJsonArray at = t.value(QStringLiteral("at")).toArray(), al = t.value(QStringLiteral("along")).toArray();
                    const omamake::FitThread *best = nullptr;
                    double bestOff = 0.1 * std::max(0.1, std::abs(t.value(QStringLiteral("major")).toDouble() - t.value(QStringLiteral("minor")).toDouble()));
                    for (const omamake::FitThread &f : mine->second) {
                        if (at.size() != 3 || al.size() != 3 || f.internal != t.value(QStringLiteral("internal")).toBool())
                            continue;
                        double d[3], dot = 0, off = 0;
                        for (int i = 0; i < 3; ++i)
                            d[i] = at[i].toDouble() - f.at[i], dot += d[i] * f.along[i];
                        for (int i = 0; i < 3; ++i)
                            off += (d[i] - dot * f.along[i]) * (d[i] - dot * f.along[i]);
                        double turn = 0;
                        for (int i = 0; i < 3; ++i)
                            turn += al[i].toDouble() * f.along[i];
                        if (std::sqrt(off) < bestOff && std::abs(turn) > 1 - 1e-4)
                            best = &f, bestOff = std::sqrt(off);
                    }
                    if (best)
                        t = QJsonObject::fromVariantMap(fitThreadFields(*best, mine->first));
                    else
                        qInfo().noquote() << "open: a thread Fit found in the file has none like it in this engine's Fit, kept as the file had it";
                }
                threads.append(t);
            }
            if (!threads.isEmpty())
                mine.insert(QStringLiteral("threads"), threads);
            r.m_actions.append(mine);
            stepToR[s.count - 1] = int(r.m_actions.size()) - 1;
        } else if (a.contains(QStringLiteral("frozen"))) {
            // GB-102: a step a Timeline edit couldn't make again keeps its old shape, carried in the record.
            for (const QJsonValue &v : a.value(QStringLiteral("frozen")).toArray()) {
                const QJsonObject o = v.toObject();
                const omamake::BodyId body = r.m_engine->loadBody(omamake::unpackBytes(QByteArray::fromBase64(o.value(QStringLiteral("solid")).toString().toLatin1())).toStdString());
                if (!body) {
                    fail(QStringLiteral("a kept shape couldn't be read back"));
                    break;
                }
                const auto from = toR.find(o.value(QStringLiteral("was")).toInt());
                if (o.value(QStringLiteral("was")).toInt() && from != toR.end() && r.m_bodies.count(from->second))
                    r.swapBody(from->second, body);
                else
                    r.addBody(body, o.value(QStringLiteral("component")).toInt(), o.value(QStringLiteral("name")).toString());
                toR[o.value(QStringLiteral("id")).toInt()] = int(body);
            }
        } else if (deleteEdgeStep(type)) {
            // Delete Edge: the same edges, by where they are, on this rebuild's bodies.
            QVariantList refs;
            bool lost = false;
            for (const QJsonValue &v : a.value(QStringLiteral("spec")).toObject().value(QStringLiteral("edges")).toArray()) {
                QVariantMap ref = v.toObject().toVariantMap();
                const auto found = toR.find(ref.value(QStringLiteral("body")).toInt());
                lost = lost || found == toR.end();
                if (found != toR.end())
                    ref.insert(QStringLiteral("body"), found->second);
                refs << ref;
            }
            if (lost) {
                fail(QStringLiteral("a body it deleted edges on can't be followed"));
                continue;
            }
            const QVariantMap done = r.deleteEdges(refs);
            if (!done.value(QStringLiteral("ok")).toBool()) {
                fail(QStringLiteral("a Delete Edge couldn't be made again: ") + done.value(QStringLiteral("why")).toString());
                continue;
            }
            stepToR[s.count - 1] = int(r.m_actions.size()) - 1;
            const auto &swaps = r.m_extrudeKeep.at(r.m_extrudeToken - 1);
            for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray()) {
                const QJsonArray pair = v.toArray();
                const auto from = toR.find(pair[0].toInt());
                if (from == toR.end())
                    continue;
                for (const auto &[old, now] : swaps)
                    if (old == from->second)
                        toR[pair[1].toInt()] = now;
            }
        } else if (edgeStep(type)) {
            bool lost = false;
            const QJsonObject spec = chamferBodies(a.value(QStringLiteral("spec")).toObject(), [&](int was) {
                const auto found = toR.find(was);
                lost = lost || found == toR.end();
                return found == toR.end() ? 0 : found->second;
            });
            if (lost) {
                fail(type == QLatin1String("fillet") ? QStringLiteral("a filleted body that can't be followed") : QStringLiteral("a chamfered body that can't be followed"));
                continue;
            }
            // Its faces by where they are (the other engine numbers them otherwise); kept from the faces
            // themselves when only numbers were, and this engine numbered them.
            const bool sameEngine = numberedBy.isEmpty() || (numberedBy == QLatin1String("Lite")) == lite;
            QJsonObject kept = a.value(QStringLiteral("spec")).toObject(), placedSpec = spec;
            bool unplaced = false, otherEngine = false, added = false;
            {
                QJsonArray keptSets = kept.value(QStringLiteral("sets")).toArray(), sets = placedSpec.value(QStringLiteral("sets")).toArray();
                for (int k = 0; k < sets.size() && k < keptSets.size(); ++k) {
                    QJsonObject set = sets[k].toObject(), keptSet = keptSets[k].toObject();
                    QJsonArray faces = set.value(QStringLiteral("faces")).toArray(), keptFaces = keptSet.value(QStringLiteral("faces")).toArray();
                    for (int j = 0; j < faces.size() && j < keptFaces.size(); ++j) {
                        QJsonObject ref = faces[j].toObject();
                        const int body = ref.value(QStringLiteral("body")).toInt(), face = ref.value(QStringLiteral("face")).toInt(-1);
                        const QJsonObject where = ref.value(QStringLiteral("where")).toObject();
                        if (!where.isEmpty()) {
                            const int g = r.faceByWhere(body, face, where.toVariantMap());
                            if (g < 0)
                                unplaced = true;
                            else
                                ref.insert(QStringLiteral("face"), g);
                            if (std::getenv("OMAMAKE_THREAD_STAGES") && g >= 0) {   // test only: how alike
                                const QJsonObject here = r.faceWhere(body, g);
                                const QJsonArray c0 = where.value(QStringLiteral("c")).toArray(), c1 = here.value(QStringLiteral("c")).toArray();
                                const double gap = std::hypot(c0[0].toDouble() - c1[0].toDouble(), c0[1].toDouble() - c1[1].toDouble(), c0[2].toDouble() - c1[2].toDouble());
                                std::fprintf(stderr, "timeline: face %d found as %d: middles %.6f mm apart, area x%.5f\n", face, g, gap,
                                             here.value(QStringLiteral("area")).toDouble() / where.value(QStringLiteral("area")).toDouble());
                            }
                        } else if (!sameEngine) {
                            otherEngine = true;
                        } else if (const QJsonObject w = r.faceWhere(body, face); !w.isEmpty()) {
                            QJsonObject keptRef = keptFaces[j].toObject();
                            keptRef.insert(QStringLiteral("where"), w);
                            keptFaces[j] = keptRef;
                            added = true;
                        }
                        faces[j] = ref;
                    }
                    set.insert(QStringLiteral("faces"), faces);
                    keptSet.insert(QStringLiteral("faces"), keptFaces);
                    sets[k] = set;
                    keptSets[k] = keptSet;
                }
                placedSpec.insert(QStringLiteral("sets"), sets);
                kept.insert(QStringLiteral("sets"), keptSets);
            }
            if (otherEngine) {
                fail(QStringLiteral("it was made with the %1 engine before steps kept where their faces are, so this engine can't tell which "
                                    "faces it works on. Open and save the file once with the %1 engine, then this one can make it").arg(numberedBy));
                continue;
            }
            if (unplaced) {
                fail(QStringLiteral("a face it works on can't be found on the model now"));
                continue;
            }
            // A thread changed later names the step that made it by the file's step number: the rebuild's own here.
            {
                QJsonArray sets = placedSpec.value(QStringLiteral("sets")).toArray();
                bool moved = false;
                for (int k = 0; k < sets.size(); ++k) {
                    QJsonObject set = sets[k].toObject();
                    QJsonArray edits = set.value(QStringLiteral("edits")).toArray();
                    for (int e = 0; e < edits.size(); ++e) {
                        QJsonObject ref = edits[e].toObject();
                        const auto made = stepToR.find(ref.value(QStringLiteral("step")).toInt());
                        ref.insert(QStringLiteral("step"), made == stepToR.end() ? -1 : made->second);
                        edits[e] = ref;
                        moved = true;
                    }
                    set.insert(QStringLiteral("edits"), edits);
                    sets[k] = set;
                }
                if (moved)
                    placedSpec.insert(QStringLiteral("sets"), sets);
            }
            const QVariantMap done = r.chamfer(placedSpec.toVariantMap());
            if (!done.value(QStringLiteral("ok")).toBool()) {
                fail((type == QLatin1String("fillet") ? QStringLiteral("a fillet couldn't be made again: ") : QStringLiteral("a chamfer couldn't be made again: ")) + done.value(QStringLiteral("why")).toString());
                continue;
            }
            stepToR[s.count - 1] = int(r.m_actions.size()) - 1;
            if (added)                       // only once its numbers made it: then they were this engine's own
                out->placed.push_back({s.count - 1, at, kept});
            const auto &swaps = r.m_extrudeKeep.at(r.m_extrudeToken - 1);
            for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray()) {
                const QJsonArray pair = v.toArray();
                const auto from = toR.find(pair[0].toInt());
                if (from == toR.end())
                    continue;
                for (const auto &[old, now] : swaps)
                    if (old == from->second)
                        toR[pair[1].toInt()] = now;
            }
        } else if (type == QLatin1String("extrude")) {
            for (const auto &[id, named] : s.sketches) {
                const auto found = r.m_sketches.find(id);
                if (found != r.m_sketches.end())
                    found->second.geometry = named.geometry;
            }
            r.m_profiles.clear();
            QVariantMap spec = a.value(QStringLiteral("spec")).toObject().toVariantMap();
            bool lost = false;
            for (const char *key : {"skip1", "skip2"}) {
                QVariantList ids;
                for (const QVariant &v : spec.value(QLatin1String(key)).toList()) {
                    const auto found = toR.find(v.toInt());
                    lost = lost || found == toR.end();
                    ids << (found == toR.end() ? 0 : found->second);
                }
                spec.insert(QLatin1String(key), ids);
            }
            if (lost) {
                fail(QStringLiteral("a body left out of an extrude that can't be followed"));
                continue;
            }
            QJsonObject keptSpec;
            // Each face it starts from found again by where it was (the two engines number a body's faces differently);
            // one kept by number only is right only in the engine that numbered it.
            {
                const bool sameEngine = numberedBy.isEmpty() || (numberedBy == QLatin1String("Lite")) == lite;
                bool unplaced = false, otherEngine = false;
                QVariantList areas = spec.value(QStringLiteral("areas")).toList();
                // An older file's faces by number only, made again by the engine that numbered them: their places
                // kept now, so the step is right in either engine from the next save on.
                QJsonObject kept = a.value(QStringLiteral("spec")).toObject();
                QJsonArray keptAreas = kept.value(QStringLiteral("areas")).toArray();
                bool added = false;
                for (int k = 0; k < areas.size(); ++k) {
                    QVariant &v = areas[k];
                    QVariantMap area = v.toMap();
                    if (area.value(QStringLiteral("kind")).toString() != QLatin1String("face"))
                        continue;
                    const QVariantMap where = area.value(QStringLiteral("where")).toMap();
                    if (where.isEmpty()) {
                        otherEngine = otherEngine || !sameEngine;
                        if (sameEngine && k < keptAreas.size()) {
                            const int face = area.value(QStringLiteral("face"), -1).toInt();
                            const int body = r.bodyOfPart(QStringLiteral("face"), face), base = body ? r.partBase(QStringLiteral("face"), body) : -1;
                            const QJsonObject w = base < 0 ? QJsonObject() : r.faceWhere(body, face - base);
                            if (!w.isEmpty()) {
                                QJsonObject keptArea = keptAreas[k].toObject();
                                keptArea.insert(QStringLiteral("where"), w);
                                keptAreas[k] = keptArea;
                                added = true;
                            }
                        }
                        continue;
                    }
                    // The body it was on, by the step's own record (held), as the rebuild numbers it; a whole-model face
                    // number is the other engine's numbering too, so it only says which body when nothing else does.
                    const int face = area.value(QStringLiteral("face"), -1).toInt();
                    const QVariantMap held = area.value(QStringLiteral("held")).toMap();
                    int body = 0, hint = -1;
                    if (!held.isEmpty()) {
                        const int was = held.value(QStringLiteral("body")).toInt();
                        const auto mapped = toR.find(was);
                        body = mapped != toR.end() ? mapped->second : was;
                        hint = held.value(QStringLiteral("face"), -1).toInt();
                    }
                    if (!body || !r.m_bodies.count(body)) {
                        body = r.bodyOfPart(QStringLiteral("face"), face);
                        hint = -1;
                    }
                    int base = body ? r.partBase(QStringLiteral("face"), body) : -1;
                    if (hint < 0 && base >= 0)
                        hint = face - base;
                    int g = base < 0 ? -1 : r.faceByWhere(body, hint, where);
                    if (g < 0)                       // not on that body (an older step with no record of its body): any body
                        for (const auto &entry : r.m_bodies) {
                            const int b = entry.first, bb = r.partBase(QStringLiteral("face"), b);
                            const int found = bb < 0 ? -1 : r.faceByWhere(b, -1, where);
                            if (found >= 0) {
                                body = b;
                                base = bb;
                                g = found;
                                break;
                            }
                        }
                    if (g < 0) {
                        unplaced = true;
                        // For the log: what it looked for, and the faces nearest it that face the same way.
                        if (const omamake::Mesh *m = body ? r.meshIfAlive(body) : nullptr) {
                            const QVariantList c = where.value(QStringLiteral("c")).toList(), nn = where.value(QStringLiteral("n")).toList();
                            std::vector<std::pair<double, QString>> near;
                            for (std::size_t i = 0; i < m->faceCount; ++i) {
                                const QJsonObject q = r.faceWhere(body, int(i));
                                const QJsonArray qc = q.value(QStringLiteral("c")).toArray(), qn = q.value(QStringLiteral("n")).toArray();
                                if (qc.size() != 3 || qn.size() != 3 || c.size() != 3 || nn.size() != 3)
                                    continue;
                                if (qn[0].toDouble() * nn[0].toDouble() + qn[1].toDouble() * nn[1].toDouble() + qn[2].toDouble() * nn[2].toDouble() < 0.99)
                                    continue;
                                const double d = std::hypot(qc[0].toDouble() - c[0].toDouble(), qc[1].toDouble() - c[1].toDouble(), qc[2].toDouble() - c[2].toDouble());
                                near.push_back({d, QStringLiteral("face %1 at (%2 %3 %4) area %5").arg(i).arg(qc[0].toDouble(), 0, 'f', 3).arg(qc[1].toDouble(), 0, 'f', 3)
                                                       .arg(qc[2].toDouble(), 0, 'f', 3).arg(q.value(QStringLiteral("area")).toDouble(), 0, 'f', 4)});
                            }
                            std::sort(near.begin(), near.end(), [](const auto &x, const auto &y) { return x.first < y.first; });
                            QStringList said;
                            for (std::size_t i = 0; i < near.size() && i < 3; ++i)
                                said << near[i].second;
                            qInfo().noquote() << "timeline: an extrude's face not found by where it was: wanted"
                                              << QString::fromUtf8(QJsonDocument(QJsonObject::fromVariantMap(where)).toJson(QJsonDocument::Compact))
                                              << "| nearest facing the same way:" << (said.isEmpty() ? QStringLiteral("none") : said.join(QStringLiteral("; ")));
                        }
                        continue;
                    }
                    area.insert(QStringLiteral("face"), base + g);
                    area.remove(QStringLiteral("held"));
                    v = area;
                }
                if (otherEngine) {
                    fail(QStringLiteral("it was made with the %1 engine before extrudes kept where their faces are, so this engine can't tell "
                                        "which face it starts from. Open and save the file once with the %1 engine, then this one can make it").arg(numberedBy));
                    continue;
                }
                if (unplaced) {
                    fail(QStringLiteral("a face an extrude starts from can't be found on the model now"));
                    continue;
                }
                spec.insert(QStringLiteral("areas"), areas);
                if (added) {
                    kept.insert(QStringLiteral("areas"), keptAreas);
                    keptSpec = kept;
                }
            }
            const QVariantMap done = r.extrude(spec);
            if (!done.value(QStringLiteral("ok")).toBool()) {
                fail(QStringLiteral("an extrude couldn't be made again: ") + done.value(QStringLiteral("why")).toString());
                continue;
            }
            if (!keptSpec.isEmpty())             // only once its numbers made it: then they were this engine's own
                out->placed.push_back({s.count - 1, at, keptSpec});
            const QVariantList made = done.value(QStringLiteral("created")).toList();
            const QJsonArray was = a.value(QStringLiteral("created")).toArray();
            if (made.size() != was.size()) {
                fail(QStringLiteral("an extrude made a different number of bodies"));
                continue;
            }
            for (int k = 0; k < was.size(); ++k)
                toR[was[k].toInt()] = made[k].toInt();
            const auto &swaps = r.m_extrudeKeep.at(r.m_extrudeToken - 1);
            for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray()) {
                const QJsonArray pair = v.toArray();
                const auto from = toR.find(pair[0].toInt());
                if (from == toR.end())
                    continue;
                for (const auto &[old, now] : swaps)
                    if (old == from->second)
                        toR[pair[1].toInt()] = now;
            }
        }
        if (out->why.isEmpty() && changesBodies(a))
            snap(s.count, at);
    }
    return true;
}

// Lite's STEP export (owner, 2026-11-26: Lite's exports through the Heavy engine): every step of the design as the
// rebuild takes it, made here on the window's thread; null (and why) when one can't be.
std::shared_ptr<const void> Document::planDesign(QString &why) {
    auto plan = std::make_shared<std::vector<BuildStep>>();
    if (!buildPlan(int(m_actions.size()), *plan, why))
        return nullptr;
    return plan;
}

// On the export's worker: the bodies asked for, in the Heavy engine, joined and handed to `write`. A body carrying
// its exact solid (`exact` not empty: opened from a Heavy file, or imported from STEP) is that solid; one Lite made
// itself is the same body made again from the design's steps (`plan`), as Heavy makes a Lite file's bodies when it
// opens one. Returns why not; empty also when `stopped` (the caller says why).
QString Document::heavyExport(const std::shared_ptr<const void> &plan, const QString &numberedBy,
                              const std::vector<ExportBody> &bodies, const std::function<bool()> &stopped,
                              const std::function<void(const QString &)> &stage,
                              const std::function<QString(omamake::GeometryEngine &, omamake::BodyId)> &write) {
    Document r(omamake::makeHeavyEngine(), nullptr, true);
    std::map<int, int> toR;
    if (plan) {
        const auto &steps = *static_cast<const std::vector<BuildStep> *>(plan.get());
        const omamake::NoTimeLimitScope madeBefore;   // every step here was made once (as the open-time rebuild)
        const int total = steps.empty() ? 0 : steps.back().count;
        stage(QStringLiteral("Making the design with exact surfaces"));
        Arrived out;
        const bool done = runPlan(r, steps, false, numberedBy, out, toR, stopped,
                                  [&](int count) { stage(QStringLiteral("Making step %1 of %2 with exact surfaces").arg(count).arg(total)); },
                                  [](int, const QString &) {});
        if (!done)
            return QString();
        if (!out.why.isEmpty())
            return QStringLiteral("The design couldn't be made with exact surfaces for the STEP file: %1").arg(out.why);
        qInfo().noquote() << "export: the design made again in the Heavy engine," << steps.size() << "steps";
    }
    // A body made again: by its name and component, as Heavy places a Lite file's bodies when it opens one
    // (placeAwaiting; rename steps are made again too, so the names agree). Two alike: the one the steps followed
    // its id to (toR), else the first not taken. 0: none.
    std::set<int> taken;
    const auto sameBody = [&](const ExportBody &b) {
        std::vector<int> alike;
        for (const auto &[id, named] : r.m_bodies)
            if (named.name == b.name && named.component == b.component && !taken.count(id))
                alike.push_back(id);
        int pick = alike.empty() ? 0 : alike.front();
        if (const auto followed = toR.find(b.id); alike.size() > 1 && followed != toR.end()
                && std::find(alike.begin(), alike.end(), followed->second) != alike.end())
            pick = followed->second;
        if (pick)
            taken.insert(pick);
        return pick;
    };
    omamake::BodyId all = 0;
    const int count = int(bodies.size());
    for (int i = 0; i < count; ++i) {
        if (stopped())
            return QString();
        stage(count == 1 ? QStringLiteral("Reading the body") : QStringLiteral("Reading body %1 of %2").arg(i + 1).arg(count));
        const ExportBody &b = bodies[std::size_t(i)];
        omamake::BodyId one = 0;
        if (!b.exact.empty())
            one = r.m_engine->loadBody(b.exact);
        else
            one = omamake::BodyId(sameBody(b));
        if (!one)
            return QStringLiteral("Body %1 of %2 couldn't be made with exact surfaces for the file.").arg(i + 1).arg(count);
        if (!all) {
            all = one;
            continue;
        }
        stage(QStringLiteral("Joining body %1 of %2").arg(i + 1).arg(count));
        const omamake::BodyId joined = r.m_engine->combine(all, one, omamake::Combine::Join);
        if (stopped())
            return QString();
        if (!joined)
            return QStringLiteral("Couldn't join the bodies for the file (body %1 of %2).").arg(i + 1).arg(count);
        all = joined;
    }
    return write(*r.m_engine, all);
}

void Document::startBuild() {
    m_buildStarted = true;
    const auto stop = [this](const QString &why) {
        m_buildWhy = why;
        m_buildDone = true;
        qInfo().noquote() << "timeline: the opened file's design steps can't be built again:" << why;
        emit buildChanged();
    };
    std::vector<BuildStep> plan;
    if (QString why; !buildPlan(m_loaded, plan, why))
        return stop(why);
    const bool lite = m_engine->name().rfind("Lite", 0) == 0;
    const bool translating = !m_awaiting.empty();
    auto cancel = std::make_shared<std::atomic_bool>(false);
    m_buildCancel = cancel;
    const int gen = m_buildGen;
    QPointer<Document> self(this);
    qInfo().noquote() << "timeline: building the opened file's" << plan.size() << "design steps again in the background";
    const QString numberedBy = m_numberedBy;
    QThread *worker = QThread::create([self, gen, cancel, lite, translating, numberedBy, plan = std::move(plan)] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        const omamake::CancelScope dropped(cancel);   // a cancel (a new opening, the window closing) stops a step part way
        const omamake::NoTimeLimitScope madeBefore;   // every step here was made once: no time limit (stop.h)
        QElapsedTimer clock;
        clock.start();
        auto out = std::make_shared<Arrived>();
        Document r(lite ? omamake::makeLiteEngine() : omamake::makeHeavyEngine(), nullptr, true);
        std::map<int, int> toR;          // the file's body ids (as they were then) -> the rebuild's
        const auto snap = [&](int count, const QString &at) {
            Built b;
            b.at = at;
            b.components = r.m_components;
            b.bodies = r.m_bodies;
            for (const QString &h : r.m_hidden)
                if (h.startsWith(QLatin1Char('b')))
                    b.hiddenBodies.insert(h);
            b.nextBody = r.m_nextBody;
            b.nextComponent = r.m_nextComponent;
            b.body = r.m_body;
            for (const auto &[was, now] : toR)
                if (r.m_bodies.count(now))
                    b.records[was] = now;
            out->states[count] = std::move(b);
        };
        snap(0, {});
        // How far it has got, told to the Timeline's progress fill (GB-062) at most every 120 ms.
        const auto tell = [&self, gen](int count) {
            if (self.isNull())
                return;
            QMetaObject::invokeMethod(self.data(), [self, gen, count] {
                if (self.isNull() || self->m_buildGen != gen || self->m_buildDone)
                    return;
                self->m_buildingTo = std::max(self->m_buildingTo, count);
                if (self->m_fileJob && self->m_fileJob->kind == QLatin1String("open")) {
                    self->m_fileJob->stage = QStringLiteral("Making step %1 of %2 again").arg(count).arg(self->m_loaded);
                    emit self->fileJobStageChanged();
                }
                emit self->buildChanged();
            }, Qt::QueuedConnection);
        };
        if (!runPlan(r, plan, lite, numberedBy, *out, toR, [&] { return *cancel || self.isNull(); }, tell, snap))
            return;
        if (!plan.empty())
            tell(plan.back().count);
        if (std::getenv("OMAMAKE_THREAD_STAGES"))   // test only: what this engine made of the last step
            for (const auto &[id, named] : r.m_bodies)
                std::fprintf(stderr, "timeline: rebuilt body %d volume %.4f\n", id, r.volumeOf(id));
        // The solids the states use: the last state's bodies are the file's own; the others travel as bytes.
        out->finalBodies = r.m_bodies;
        if (translating && out->why.isEmpty())
            for (const auto &[id, named] : r.m_bodies)
                out->finalSolids[id] = {r.m_engine->saveBody(omamake::BodyId(id)), r.bodyMesh(id)};
        if (!out->why.isEmpty())
            out->states.clear();
        std::set<int> seen;
        for (const auto &[c, b] : out->states)
            for (const auto &[id, named] : b.bodies)
                if (seen.insert(id).second) {
                    out->order.push_back(id);
                    if (!r.m_bodies.count(id))
                        out->solids[id] = {r.m_engine->saveBody(omamake::BodyId(id)), r.bodyMesh(id)};
                }
        const double seconds = clock.elapsed() / 1000.0;
        if (self.isNull())
            return;
        QMetaObject::invokeMethod(self.data(), [self, gen, out, seconds] {
            if (self.isNull() || self->m_buildGen != gen)
                return;
            qInfo().noquote() << "timeline: built again in" << seconds << "s;" << out->states.size() << "states,"
                              << out->solids.size() << "earlier solids to load" << (out->why.isEmpty() ? QString() : QStringLiteral("; stopped: ") + out->why);
            for (const Arrived::Placed &p : out->placed)   // the step still as it was (its time the same): its faces' places in
                if (p.index < self->m_actions.size()) {
                    QJsonObject a = self->m_actions[p.index].toObject();
                    if (a.value(QStringLiteral("at")).toString() == p.at) {
                        a.insert(QStringLiteral("spec"), p.spec);
                        self->m_actions[p.index] = a;
                    }
                }
            if (!out->placed.empty())
                qInfo().noquote() << "timeline:" << out->placed.size() << "steps' faces kept by where they are too (either engine finds them)";
            self->m_arrived = out;
            self->m_buildTimer->start();
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    worker->setPriority(QThread::LowPriority);
    keepWorker(worker);
    worker->start();
    m_buildDone = false;
    emit buildChanged();
}

// The rebuild's solids loaded here a few ms at a time (never while an extrude or import has the engine); each
// state is handed over once every solid it uses is here, oldest first.
void Document::loadSome() {
    QElapsedTimer whole;
    whole.start();
    struct Took { QElapsedTimer &w; ~Took() { if (w.elapsed() > 8) qInfo().noquote() << "timeline: a load tick took" << w.elapsed() << "ms"; } } took{whole};
    if (!m_arrived) {
        m_buildTimer->stop();
        return;
    }
    if (m_importing || m_working)
        return;
    Arrived &a = *m_arrived;
    // GB-089: `why` taken as a copy: a.why lives in *m_arrived, freed by the reset below (it was read after being
    // freed; seen as a crash a few seconds after opening a file whose steps can't be built again, e.g. a recovery).
    const auto stop = [this](const QString why) {
        m_arrived.reset();
        m_buildTimer->stop();
        m_buildWhy = why;
        m_buildDone = true;
        qInfo().noquote() << "timeline: the opened file's design steps can't be built again:" << why;
        if (!m_awaiting.empty())
            endTranslation(why);
        emit buildChanged();
    };
    if (!a.why.isEmpty())
        return stop(a.why);
    if (!a.matched && !m_awaiting.empty()) {
        QString why;
        if (!placeAwaiting(a, why))
            return stop(why);
    }
    if (!a.matched) {
        // The bodies it ended with are the file's own: matched by name and component, all of them.
        if (a.finalBodies.size() != m_bodies.size())
            return stop(QStringLiteral("it ended with %1 bodies, the file has %2").arg(a.finalBodies.size()).arg(m_bodies.size()));
        std::set<int> taken;                 // GB-106: names can repeat (renamed): each body of the file once
        for (const auto &[id, named] : a.finalBodies) {
            int here = 0;
            for (const auto &[mine, n] : m_bodies)
                if (n.name == named.name && n.component == named.component && !taken.count(mine))
                    here = mine;
            taken.insert(here);
            if (!here)
                return stop(QStringLiteral("it made %1, which the file doesn't have").arg(named.name));
            a.toHere[id] = here;
        }
        a.matched = true;
    }
    QElapsedTimer clock;
    clock.start();
    while (a.next < a.order.size() && clock.elapsed() < 4) {
        const int id = a.order[a.next];
        if (!a.toHere.count(id)) {
            auto &solid = a.solids.at(id);
            const omamake::BodyId here = m_engine->loadBody(solid.bytes);
            if (!here)
                return stop(QStringLiteral("an earlier body couldn't be read back"));
            m_builtOwned.insert(int(here));
            m_meshCache[int(here)] = std::move(solid.mesh);
            a.toHere[id] = int(here);
            a.solids.erase(id);
        }
        ++a.next;
    }
    // Hand over the states whose solids are all here.
    const int was = m_builtTo;
    while (!a.states.empty()) {
        auto first = a.states.begin();
        Built &b = first->second;
        bool ready = true;
        for (const auto &[id, named] : b.bodies)
            ready = ready && a.toHere.count(id);
        if (!ready)
            break;
        const auto map = [&a](int id) { return a.toHere.count(id) ? a.toHere.at(id) : id; };
        Built mine;
        mine.at = b.at;
        mine.components = b.components;
        for (Component &c : mine.components)
            for (int &body : c.bodies)
                body = map(body);
        for (const auto &[id, named] : b.bodies)
            mine.bodies[map(id)] = named;
        for (const QString &h : b.hiddenBodies)
            mine.hiddenBodies.insert(QStringLiteral("b%1").arg(map(h.mid(1).toInt())));
        mine.nextBody = b.nextBody;
        mine.nextComponent = b.nextComponent;
        mine.body = omamake::BodyId(map(int(b.body)));
        for (const auto &[was, now] : b.records)
            mine.records[a.recordRename.count(was) ? a.recordRename.at(was) : was] = map(now);
        const int count = first->first;
        m_built[count] = std::move(mine);
        a.states.erase(first);
        // Every history length up to the next state (or the file's end) now has its design.
        m_builtTo = a.states.empty() ? m_loaded : a.states.begin()->first - 1;
    }
    if (a.states.empty() && a.next >= a.order.size()) {
        m_arrived.reset();
        m_buildTimer->stop();
        m_buildDone = true;
        m_builtTo = m_loaded;
        qInfo().noquote() << "timeline: the opened file's design steps are all ready to go back over";
        emit buildChanged();
        return;
    }
    if (m_builtTo != was)
        emit buildChanged();
}

// A file the Lite engine saved, opened by the Heavy engine (m_awaiting): the window waits under the popup while the
// background rebuild makes the bodies Lite made itself again, as exact solids (owner, 2026-11-26: translating "from
// Lite into Heavy taking forever would equally suck", so it is the rebuild every opened file gets anyway, started at
// once). No Stop: the design isn't whole until they are here.
void Document::startTranslation(const QString &file, const QString &fromEngine) {
    auto job = std::make_shared<FileJob>();
    job->kind = QStringLiteral("open");
    job->title = QStringLiteral("Opening ");
    job->name = file;
    job->target = m_filePath;
    job->stage = QStringLiteral("Making %1 of its bodies exact from the design's steps").arg(m_awaiting.size());
    job->count = int(m_awaiting.size());
    job->started = std::chrono::steady_clock::now();
    m_fileJob = job;
    qInfo().noquote() << "open: translating" << file << "from the" << fromEngine << "engine:" << m_awaiting.size()
                      << "bodies made again from the design's" << m_loaded << "steps";
    if (m_buildDone) {      // nothing in the steps makes bodies: they can't come
        endTranslation(QStringLiteral("its steps don't make those bodies"));
        return;
    }
    emit fileJobChanged();
}

void Document::endTranslation(const QString &why) {
    const auto job = m_fileJob;
    const double seconds = job ? std::chrono::duration<double>(std::chrono::steady_clock::now() - job->started).count() : 0;
    const int count = int(m_awaiting.size());
    if (why.isEmpty()) {
        m_awaiting.clear();
        qInfo().noquote() << "open: translated in" << seconds << "s:" << (job ? job->count : 0) << "bodies made exact from the steps";
    } else {
        m_awaitingWhy = why;
        qWarning().noquote() << "open: FAILED to translate" << (job ? job->name : QString()) << "after" << seconds << "s:" << why << "|"
                             << count << "bodies Lite made aren't here; Save refuses so they aren't lost";
    }
    if (job && job->kind == QLatin1String("open")) {
        m_fileJob.reset();
        emit fileJobChanged();
        emit fileJobFinished(QStringLiteral("open"), why, false, job->name, job->count, seconds);
    }
}

// The rebuild's last bodies that the file's open bodies don't account for are the awaited ones (by name and
// component); each is loaded here, put where it stood, and the steps' records follow it (-was -> its id here).
bool Document::placeAwaiting(Arrived &a, QString &why) {
    if (a.finalBodies.size() != m_bodies.size() + m_awaiting.size()) {
        why = QStringLiteral("it ended with %1 bodies, the file has %2").arg(a.finalBodies.size()).arg(m_bodies.size() + m_awaiting.size());
        return false;
    }
    std::set<int> taken;
    std::vector<std::pair<int, std::size_t>> found;    // the rebuild's id -> m_awaiting's index
    std::set<std::size_t> placed;
    for (const auto &[id, named] : a.finalBodies) {
        bool mine = false;
        for (const auto &[here, n] : m_bodies)
            if (n.name == named.name && n.component == named.component && !taken.count(here)) {
                mine = true;
                taken.insert(here);
                break;
            }
        if (mine)
            continue;
        for (std::size_t k = 0; k < m_awaiting.size(); ++k)
            if (!placed.count(k) && m_awaiting[k].name == named.name && m_awaiting[k].component == named.component) {
                placed.insert(k);
                found.emplace_back(id, k);
                break;
            }
    }
    if (found.size() != m_awaiting.size()) {
        why = QStringLiteral("it made %1 of the %2 bodies Lite made").arg(found.size()).arg(m_awaiting.size());
        return false;
    }
    // Put back where each stood in its component (position: among the bodies the file's open ones; the same place
    // for two side by side, in the file's order), so the browser lists them as the file did.
    std::sort(found.begin(), found.end(), [this](const auto &x, const auto &y) {
        return std::make_pair(m_awaiting[x.second].position, x.second) < std::make_pair(m_awaiting[y.second].position, y.second);
    });
    std::map<int, int> rename, insertedIn;
    for (const auto &[id, k] : found) {
        const auto solid = a.finalSolids.find(id);
        const omamake::BodyId here = solid == a.finalSolids.end() ? 0 : m_engine->loadBody(solid->second.bytes);
        if (!here) {
            why = QStringLiteral("%1, made again, couldn't be read back").arg(m_awaiting[k].name);
            return false;
        }
        const Awaiting &w = m_awaiting[k];
        m_bodies[int(here)] = {w.component, w.name, {}, {}, w.imported};
        m_meshCache[int(here)] = std::move(solid->second.mesh);
        rename[-w.was] = int(here);
        a.recordRename[-w.was] = int(here);
        if (w.hidden)
            m_hidden.insert(QStringLiteral("b%1").arg(int(here)));
        Component *c = component(w.component);
        const std::size_t at = std::size_t(std::max(0, w.position) + insertedIn[c->id]++);
        c->bodies.insert(c->bodies.begin() + std::min(at, c->bodies.size()), int(here));
        qInfo().noquote() << "open:" << w.name << "made exact from the steps (file id" << w.was << ", here" << int(here) << ")";
    }
    QJsonArray actions;
    for (const QJsonValue &v : m_actions) {
        QJsonObject rec = v.toObject();
        renumberRecord(rec, [&rename](int id) { return rename.count(id) ? rename.at(id) : id; });
        actions.append(rec);
    }
    m_actions = actions;
    if (!m_body && !m_bodies.empty())
        m_body = omamake::BodyId(m_bodies.rbegin()->first);
    endTranslation({});
    refreshMesh();
    emit changed();
    emit structureChanged();
    return true;
}

// The opened file's design as it was when the history was `count` long, if it's here and still the same.
const Document::Built *Document::builtAt(int count) const {
    if (count > m_builtTo || count < 0)
        return nullptr;
    auto it = m_built.upper_bound(count);
    if (it == m_built.begin())
        return nullptr;
    --it;
    if (it->first > 0 && (it->first > int(m_actions.size())
                          || m_actions[it->first - 1].toObject().value(QStringLiteral("at")).toString() != it->second.at))
        return nullptr;
    return &it->second;
}

// Taking back a step of the opened file that changed bodies: the bodies and components as they were (the sketches
// and everything else are taken back by their own steps). What goes is parked for Ctrl+Y, as any undo's.
void Document::applyBuilt(const Built &b) {
    for (const auto &[id, named] : std::map<int, Named>(m_bodies))
        if (!b.bodies.count(id))
            releaseBody(omamake::BodyId(id));
    std::vector<Component> components = b.components;
    for (Component &c : components)
        for (const Component &now : m_components)
            if (now.id == c.id) {
                c.sketches = now.sketches;
                c.nextSketch = now.nextSketch;
            }
    m_components = std::move(components);
    m_bodies = b.bodies;
    for (auto it = m_hidden.begin(); it != m_hidden.end();)
        it = it->startsWith(QLatin1Char('b')) ? m_hidden.erase(it) : std::next(it);
    m_hidden.insert(b.hiddenBodies.begin(), b.hiddenBodies.end());
    m_nextBody = b.nextBody;
    m_nextComponent = b.nextComponent;
    m_body = b.body;
    refreshMesh();
    emit changed();
    emit structureChanged();
}

// The states of a sketch for its Timeline row before this opening (the document stays where it is): from the
// background walk, newest first. Returns how many of the newest of `counts` are known (they are the last ones).
int Document::prepareSketchPast(int sketch, const QVariantList &counts) {
    syncWalk();
    m_pastSketch = sketch;
    m_past.assign(std::size_t(counts.size()), SketchGeometry{});
    m_pastFrom = int(counts.size());
    for (int k = int(counts.size()) - 1; k >= 0; --k) {
        if (!sketchAt(sketch, counts[k].toInt(), m_past[std::size_t(k)]))
            break;
        m_pastFrom = k;
    }
    return int(counts.size()) - m_pastFrom;
}

bool Document::showSketchPast(int sketch, int k, double t) {
    const auto now = m_sketches.find(sketch);
    if (k < m_pastFrom || sketch != m_pastSketch || std::size_t(k) >= m_past.size() || now == m_sketches.end()) {
        if (m_tween && m_tween->actions < 0)
            m_tween.reset();
        return false;
    }
    // Resting on a state (t 0): exactly it. Part way: towards the next (the last: as it is now).
    const bool between = t > 0;
    const int key = -1 - 2 * k - (between ? 1 : 0);          // below 0: a past state (the document doesn't move)
    if (!m_tween || m_tween->sketch != sketch || m_tween->actions != key) {
        SketchTween w;
        w.sketch = sketch;
        w.actions = key;
        w.grow = true;
        w.from = m_past[std::size_t(k)];
        w.to = !between ? w.from : std::size_t(k) + 1 < m_past.size() ? m_past[std::size_t(k) + 1] : now->second.geometry;
        w.heldFrom = w.from.fullyConstrained();
        w.heldTo = w.to.fullyConstrained();
        w.sameShape = sameShape(w.from, w.to);
        m_tween = std::move(w);
    }
    m_tween->t = std::clamp(t, 0.0, 1.0);
    blendTween();
    return true;
}

void Document::noteLiveMove() {
    const auto open = m_sketches.find(m_openSketch);
    if (!m_openSketch || open == m_sketches.end()) {
        m_liveSketch = 0;
        if (m_tween && !m_tween->actions)
            m_tween.reset();
        return;
    }
    const SketchGeometry &now = open->second.geometry;
    // The mouse moving it (a drag, text slid along its path) is followed at once; so is the marker.
    const bool mouse = !m_dragBefore.empty() || m_slide.on;
    if (m_liveSketch == m_openSketch && !mouse && !m_liveHeld && !(m_tween && m_tween->actions)) {
        // Starts from what's on show (part way through a glide still running: from there).
        const SketchGeometry &shown = m_tween && m_tween->sketch == m_openSketch ? m_tween->shown : m_liveLast;
        bool moved = false;
        for (const auto &[id, p] : now.points) {
            const auto was = shown.points.find(id);
            if (was != shown.points.end() && (std::abs(was->second.u - p.u) > 1e-7 || std::abs(was->second.v - p.v) > 1e-7)) {
                moved = true;
                break;
            }
        }
        if (moved) {
            SketchTween w;
            w.sketch = m_openSketch;
            w.from = shown;
            w.to = now;
            w.heldFrom = w.from.fullyConstrained();
            w.heldTo = w.to.fullyConstrained();
            w.sameShape = sameShape(w.from, w.to);
            w.t = 0;
            m_tween = std::move(w);
            blendTween();
            m_liveWaiting = true;
        } else if (m_tween && !m_tween->actions) {
            m_tween.reset();
            m_liveWaiting = false;
        }
    } else if (m_tween && !m_tween->actions) {
        m_tween.reset();
        m_liveWaiting = false;
    }
    m_liveSketch = m_openSketch;
    m_liveLast = now;
}

bool Document::takeLiveTween() {
    const bool waiting = m_liveWaiting && m_tween && !m_tween->actions;
    m_liveWaiting = false;
    return waiting;
}

void Document::liveTween(double t) {
    if (!m_tween || m_tween->actions)
        return;
    if (t >= 1) {
        m_tween.reset();
        return;
    }
    m_tween->t = t;
    blendTween();
}

void Document::removeSketch(int id) {
    const auto found = m_sketches.find(id);
    if (found == m_sketches.end())
        return;
    // Undoing the newest sketch hands its number back, so the next is named the same.
    Component *owner = component(found->second.component);
    auto &list = owner->sketches;
    if (!list.empty() && list.back() == id)
        --owner->nextSketch;
    list.erase(std::remove(list.begin(), list.end(), id), list.end());
    m_sketches.erase(found);
    emit structureChanged();
}

void Document::removeComponent(int id) {
    if (id == 0)
        return;
    Component *gone = component(id);
    auto &siblings = component(gone->parent)->components;
    siblings.erase(std::remove(siblings.begin(), siblings.end(), id), siblings.end());
    m_components.erase(std::remove_if(m_components.begin(), m_components.end(),
                                      [id](const Component &c) { return c.id == id; }),
                       m_components.end());
    if (id == m_nextComponent - 1)
        --m_nextComponent;   // the next new one gets the same number again
}

QString Document::componentName(int id) const {
    for (const Component &c : m_components)
        if (c.id == id)
            return c.name;
    return {};
}

Document::Component *Document::component(int id) {
    for (Component &c : m_components)
        if (c.id == id)
            return &c;
    return &m_components[0];
}

void Document::setActiveComponent(int id) {
    if (id != m_active && component(id)->id == id) {
        record({{QStringLiteral("type"), QStringLiteral("activate")}, {QStringLiteral("from"), m_active},
                {QStringLiteral("to"), id}},
               QStringLiteral("Activated %1 (was %2)").arg(componentName(id), componentName(m_active)));
        m_active = id;
        emit structureChanged();
    }
}

QString Document::moveWhy(const QString &key, int to) const {
    const auto has = [this](int id) { for (const Component &c : m_components) if (c.id == id) return true; return false; };
    if (!has(to))
        return QStringLiteral("That component isn't there.");
    const int id = key.mid(1).toInt();
    const QChar k = key.isEmpty() ? QChar() : key.at(0);
    int now = -1;
    if (k == QLatin1Char('b') && m_bodies.count(id))
        now = m_bodies.at(id).component;
    else if (k == QLatin1Char('s') && m_sketches.count(id))
        now = m_sketches.at(id).component;
    else if (k == QLatin1Char('p') && m_planes.count(id))
        now = m_planes.at(id).component;
    else if (k == QLatin1Char('c') && id != 0 && has(id)) {
        for (int up = to; up >= 0;) {              // not into itself or anything inside it
            if (up == id)
                return QStringLiteral("A component can't go inside itself.");
            int next = -1;
            for (const Component &c : m_components)
                if (c.id == up)
                    next = c.parent;
            up = next;
        }
        for (const Component &c : m_components)
            if (c.id == id)
                now = c.parent;
    } else
        return QStringLiteral("Only bodies, sketches, construction planes and components can be moved.");
    if (now == to)
        return QStringLiteral("It's already in there.");
    return {};
}

bool Document::placeInto(const QString &key, int to, int index, int *from, int *fromIndex) {
    const int id = key.mid(1).toInt();
    const QChar k = key.at(0);
    const auto take = [&](std::vector<int> &list) {
        const auto at = std::find(list.begin(), list.end(), id);
        if (fromIndex)
            *fromIndex = at == list.end() ? -1 : int(at - list.begin());
        if (at != list.end())
            list.erase(at);
    };
    const auto put = [&](std::vector<int> &list) {
        list.insert(index < 0 || index > int(list.size()) ? list.end() : list.begin() + index, id);
    };
    if (k == QLatin1Char('b') || k == QLatin1Char('s')) {
        auto &named = k == QLatin1Char('b') ? m_bodies : m_sketches;
        const auto found = named.find(id);
        if (found == named.end())
            return false;
        Component *was = component(found->second.component);
        if (from)
            *from = was->id;
        take(k == QLatin1Char('b') ? was->bodies : was->sketches);
        found->second.component = to;
        Component *into = component(to);
        put(k == QLatin1Char('b') ? into->bodies : into->sketches);
    } else if (k == QLatin1Char('p')) {
        const auto found = m_planes.find(id);
        if (found == m_planes.end())
            return false;
        if (from)
            *from = found->second.component;
        if (fromIndex)
            *fromIndex = -1;
        found->second.component = to;
    } else if (k == QLatin1Char('c')) {
        Component *c = component(id);
        if (id == 0 || c->id != id)
            return false;
        if (from)
            *from = c->parent;
        take(component(c->parent)->components);
        c->parent = to;
        put(component(to)->components);
    } else {
        return false;
    }
    emit structureChanged();
    return true;
}

QString Document::moveInto(const QString &key, int to) {
    const QString why = moveWhy(key, to);
    if (!why.isEmpty())
        return why;
    QString name;
    const int id = key.mid(1).toInt();
    if (key.startsWith(QLatin1Char('b')))
        name = m_bodies.at(id).name;
    else if (key.startsWith(QLatin1Char('s')))
        name = m_sketches.at(id).name;
    else if (key.startsWith(QLatin1Char('p')))
        name = m_planes.at(id).name;
    else
        name = componentName(id);
    int from = 0, fromIndex = -1;
    placeInto(key, to, -1, &from, &fromIndex);
    record({{QStringLiteral("type"), QStringLiteral("move")}, {QStringLiteral("key"), key}, {QStringLiteral("to"), to},
            {QStringLiteral("from"), from}, {QStringLiteral("from_index"), fromIndex}},
           QStringLiteral("Moved %1 into %2").arg(name, componentName(to)));
    refreshMesh();                       // what is faded can change with it
    emit changed();
    return {};
}

bool Document::inActive(int id) const {
    for (int up = id; up >= 0;) {
        if (up == m_active)
            return true;
        int next = -1;
        for (const Component &c : m_components)
            if (c.id == up)
                next = c.parent;
        up = next;
    }
    return false;
}

bool Document::holdsActive(int id) const {
    for (int up = m_active; up >= 0;) {
        if (up == id)
            return true;
        int next = -1;
        for (const Component &c : m_components)
            if (c.id == up)
                next = c.parent;
        up = next;
    }
    return false;
}

bool Document::sketchInActive(int sketch) const {
    const auto found = m_sketches.find(sketch);
    return found == m_sketches.end() || inActive(found->second.component);
}

bool Document::bodyInActive(int body) const {
    const auto found = m_bodies.find(body);
    return found != m_bodies.end() && inActive(found->second.component);
}

int Document::newComponent(int parent, bool makeActive) {
    if (parent < 0 || !component(parent))
        parent = m_active;
    const int id = m_nextComponent++;
    Component c;
    c.id = id;
    c.parent = parent;
    c.name = QStringLiteral("Component%1:1").arg(id);   // name:occurrence, as Fusion shows it
    component(parent)->components.push_back(id);
    m_components.push_back(c);
    m_hidden.insert(QStringLiteral("c%1/origin").arg(id));   // origins start hidden, as in Fusion
    record({{QStringLiteral("type"), QStringLiteral("component")}, {QStringLiteral("id"), id},
            {QStringLiteral("name"), c.name}, {QStringLiteral("parent"), c.parent},
            {QStringLiteral("previous_active"), m_active}, {QStringLiteral("made_active"), makeActive}},
           QStringLiteral("New Component %1 inside %2%3").arg(c.name, componentName(c.parent), makeActive ? QStringLiteral(", made active") : QString()));
    if (makeActive)
        m_active = id;
    emit structureChanged();
    return id;
}

QVariantMap Document::visibleKeys() const {
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only: how long each part takes
    const auto t0 = std::chrono::steady_clock::now();
    const QVariantMap tree = browser();
    const auto t1 = std::chrono::steady_clock::now();
    QVariantMap out;
    const std::function<void(const QVariantMap &)> walk = [&](const QVariantMap &node) {
        out.insert(node.value(QStringLiteral("key")).toString(), node.value(QStringLiteral("visible")));
        for (const QVariant &child : node.value(QStringLiteral("children")).toList())
            walk(child.toMap());
    };
    walk(tree);
    if (say)
        std::fprintf(stderr, "visible keys: tree %.1f ms, flattened %.1f ms, %lld keys\n",
                     std::chrono::duration<double, std::milli>(t1 - t0).count(),
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count(), (long long)out.size());
    return out;
}

QVariantMap Document::browser() const {
    return markVisible(componentNode(m_components[0]), true, futureKeys());
}

bool Document::rewinds(int sketch) const {
    return !futureKeys(sketch == 0 ? -1 : sketch).empty();
}

std::set<QString> Document::futureKeys(int sketch) const {
    std::set<QString> out;
    if (sketch < 0)
        sketch = m_openSketch;
    if (!sketch)
        return out;
    // The row each action made, and where in the history it was made.
    int opened = -1;
    std::map<QString, int> born;
    for (int i = 0; i < m_actions.size(); ++i) {
        const QJsonObject a = m_actions[i].toObject();
        const QString type = a.value(QStringLiteral("type")).toString();
        if (type == QLatin1String("sketch")) {
            const QString key = QStringLiteral("s%1").arg(a.value(QStringLiteral("id")).toInt());
            born[key] = i;
            if (a.value(QStringLiteral("id")).toInt() == sketch)
                opened = i;
        } else if (type == QLatin1String("component")) {
            born[QStringLiteral("c%1").arg(a.value(QStringLiteral("id")).toInt())] = i;
        } else if (type == QLatin1String("construction_plane")) {
            born[QStringLiteral("p%1").arg(a.value(QStringLiteral("id")).toInt())] = i;
        } else if (type == QLatin1String("extrude")) {
            for (const QJsonValue &b : a.value(QStringLiteral("created")).toArray())
                born[QStringLiteral("b%1").arg(b.toInt())] = i;
            for (const QJsonValue &c : a.value(QStringLiteral("components")).toArray())
                born[QStringLiteral("c%1").arg(c.toInt())] = i;
        } else if ((type == QLatin1String("import_step") || type == QLatin1String("import_mesh") || type == QLatin1String("cube"))
                   && m_body) {
            born[QStringLiteral("b%1").arg(a.contains(QStringLiteral("body")) ? a.value(QStringLiteral("body")).toInt() : int(m_body))] = i;
        }
    }
    if (opened < 0)
        return out;
    for (const auto &[key, at] : born)
        if (at > opened)
            out.insert(key);
    return out;
}

bool Document::bodyIsFuture() const {
    if (m_bodies.empty())
        return false;
    const std::set<QString> later = futureKeys();
    for (const auto &entry : m_bodies)
        if (!later.count(QStringLiteral("b%1").arg(entry.first)))
            return false;
    return true;      // every body was made after the open sketch
}

QVariantMap Document::markVisible(QVariantMap node, bool parentVisible, const std::set<QString> &future) const {
    const QString key = node.value(QStringLiteral("key")).toString();
    const bool later = future.count(key) > 0;
    const bool shown = key == QLatin1String("c0") || (!m_hidden.count(key) && !later);
    const bool visible = parentVisible && shown;
    node.insert(QStringLiteral("shown"), shown);
    node.insert(QStringLiteral("visible"), visible);
    node.insert(QStringLiteral("future"), later);       // made after the sketch being edited
    QVariantList children;
    for (const QVariant &child : node.value(QStringLiteral("children")).toList())
        children << markVisible(child.toMap(), visible, future);
    node.insert(QStringLiteral("children"), children);
    return node;
}

void Document::setShown(const QString &key, bool shown) {
    if (key == QLatin1String("c0") || shown == !m_hidden.count(key))
        return;
    if (shown)
        m_hidden.erase(key);
    else
        m_hidden.insert(key);
    // The row's name, and the component it sits in, for the summary.
    QString name = key, inside;
    std::function<void(const QVariantMap &, const QString &)> find = [&](const QVariantMap &n, const QString &comp) {
        const bool isComp = n.value(QStringLiteral("kind")).toString() == QLatin1String("component");
        const QString here = isComp ? n.value(QStringLiteral("name")).toString() : comp;
        if (n.value(QStringLiteral("key")).toString() == key) {
            name = n.value(QStringLiteral("name")).toString();
            inside = comp;
        }
        for (const QVariant &child : n.value(QStringLiteral("children")).toList())
            find(child.toMap(), here);
    };
    find(componentNode(m_components[0]), QString());
    // Hiding something and showing it again straight away (or the reverse), with nothing else done
    // in between, was only a look, not an edit: neither goes in the history (owner, 2026-11-02).
    if (!m_actions.isEmpty()) {
        const QJsonObject last = m_actions.last().toObject();
        if (last.value(QStringLiteral("type")).toString() == QLatin1String("visibility")
            && last.value(QStringLiteral("key")).toString() == key
            && last.value(QStringLiteral("shown")).toBool() != shown
            && last.value(QStringLiteral("in_sketch")).toInt() == m_openSketch) {
            m_actions.removeLast();
            m_lowSeen = std::min(m_lowSeen, int(m_actions.size()));
            if (m_runStart > int(m_actions.size()))
                m_runStart = int(m_actions.size());
            qInfo().noquote() << "history: hide and show cancelled each other:" << name;
            emit historyChanged();
            emit structureChanged();
            return;
        }
    }
    record({{QStringLiteral("type"), QStringLiteral("visibility")}, {QStringLiteral("key"), key},
            {QStringLiteral("name"), name}, {QStringLiteral("shown"), shown}},
           QStringLiteral("%1 %2%3").arg(shown ? QStringLiteral("Showed") : QStringLiteral("Hid"), name,
                                         inside.isEmpty() ? QString() : QStringLiteral(" in ") + inside));
    emit structureChanged();
}

QVariantMap Document::componentNode(const Component &c) const {
    auto node = [](const QString &key, const char *kind, const QString &name, QVariantList children = {}) {
        return QVariantMap{{QStringLiteral("key"), key}, {QStringLiteral("kind"), QString::fromLatin1(kind)},
                           {QStringLiteral("name"), name}, {QStringLiteral("children"), children}};
    };
    const QString k = QStringLiteral("c%1").arg(c.id);
    QVariantList children;

    // Fusion's origin: the centre point, the three axes and the three planes.
    QVariantList origin;
    origin << node(k + QStringLiteral("/O"), "point", QStringLiteral("O"));
    for (const char *axis : {"X", "Y", "Z"})
        origin << node(k + QStringLiteral("/") + QLatin1String(axis), "axis", QString::fromLatin1(axis));
    for (const char *plane : {"XY", "XZ", "YZ"})
        origin << node(k + QStringLiteral("/") + QLatin1String(plane), "plane", QString::fromLatin1(plane));
    children << node(k + QStringLiteral("/origin"), "origin", QStringLiteral("Origin"), origin);

    // Folders show only once they hold something, as in Fusion.
    QVariantList bodies, sketches;
    for (int id : c.bodies) {
        QVariantMap row = node(QStringLiteral("b%1").arg(id), "body", m_bodies.at(id).name);
        if (m_bodies.at(id).imported)
            row.insert(QStringLiteral("imported"), true);     // the Browser's arrow (GB-106)
        bodies << row;
    }
    for (int id : c.sketches) {
        QVariantList exports;           // Export DXF's rows, under the sketch they came from (double-click: again)
        for (int i = 0; i < m_dxfExports.size(); ++i) {
            const QJsonObject e = m_dxfExports[i].toObject();
            if (e.value(QStringLiteral("sketch")).toInt() != id)
                continue;
            QVariantMap row = node(QStringLiteral("x%1").arg(i), "dxf", QFileInfo(e.value(QStringLiteral("path")).toString()).fileName());
            row.insert(QStringLiteral("row"), i);
            row.insert(QStringLiteral("path"), e.value(QStringLiteral("path")).toString());
            exports << row;
        }
        sketches << node(QStringLiteral("s%1").arg(id), "sketch", m_sketches.at(id).name, exports);
    }
    // Construction planes (owner, 2026-11-19): Fusion's Construction folder, above Bodies.
    QVariantList planes;
    for (const auto &[id, p] : m_planes)
        if (p.component == c.id) {
            QVariantMap row = node(QStringLiteral("p%1").arg(id), "cplane", p.name);
            row.insert(QStringLiteral("id"), id);
            planes << row;
        }
    if (!planes.isEmpty())
        children << node(k + QStringLiteral("/construction"), "folder", QStringLiteral("Construction"), planes);
    if (!bodies.isEmpty())
        children << node(k + QStringLiteral("/bodies"), "folder", QStringLiteral("Bodies"), bodies);
    if (!sketches.isEmpty())
        children << node(k + QStringLiteral("/sketches"), "folder", QStringLiteral("Sketches"), sketches);

    for (int id : c.components)
        for (const Component &sub : m_components)
            if (sub.id == id)
                children << componentNode(sub);

    QVariantMap me = node(k, "component", c.name, children);
    me.insert(QStringLiteral("id"), c.id);
    return me;
}

// A step undone from a whole copy of the sketch kept in memory (`snapshot`) also keeps what it changed in its record
// (`before`, a sketchDiff), so it can still be taken back, and shown on the Timeline, after the file is opened again.
void Document::keepBefore(QJsonObject &entry) const {
    if (!entry.contains(QStringLiteral("snapshot")))
        return;
    const auto kept = m_snapshots.find(entry.value(QStringLiteral("snapshot")).toInt());
    const auto now = m_sketches.find(entry.value(QStringLiteral("sketch")).toInt());
    if (kept != m_snapshots.end() && now != m_sketches.end())
        entry.insert(QStringLiteral("before"), sketchDiff(kept->second, now->second.geometry));
}

void Document::record(const QJsonObject &action, const QString &summary) {
    clearRedo();           // something new: what was taken back can't be put back any more
    if (!m_edit.on && !m_replaying) {    // GB-102: a Timeline edit past here can't be taken back as one now
        dropEditStates(m_editRedo, 0);
        std::size_t keep = 0;
        while (keep < m_editUndo.size() && m_editUndo[keep].at <= int(m_actions.size()))
            ++keep;
        dropEditStates(m_editUndo, keep);
    }
    if (!m_future.empty())  // made while the marker is back: the steps behind it now need building again
        m_staleAt = m_staleAt ? std::min(m_staleAt, int(m_actions.size()) + 1) : int(m_actions.size()) + 1;
    m_textEditItem = -1;   // anything recorded ends the run of edits of one text (see editSketchText)
    QJsonObject entry = action;
    // Done inside a sketch: that sketch's own history (its own row in the Timeline). Starting,
    // finishing and editing it belong to the design's history, where the sketch is one point.
    const QString type = action.value(QStringLiteral("type")).toString();
    if (m_openSketch && type != QLatin1String("sketch") && type != QLatin1String("finish_sketch")
        && type != QLatin1String("edit_sketch") && type != QLatin1String("parameters"))
        entry.insert(QStringLiteral("in_sketch"), m_openSketch);
    entry.insert(QStringLiteral("at"), QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs));
    entry.insert(QStringLiteral("summary"), summary);
    // A Project run is ONE history item from its first projection on (owner, 2026-11-02, t36u):
    // the later projections of the run are added to that item, never made as steps of their own.
    // The item keeps the snapshot of the state before the run, so one undo takes the whole run back.
    const bool runProjection = m_runStart >= 0 && type == QLatin1String("shape")
        && entry.contains(QStringLiteral("link")) && entry.contains(QStringLiteral("snapshot"))
        && !entry.contains(QStringLiteral("break_link")) && summary.startsWith(QLatin1String("Projected"))
        && entry.value(QStringLiteral("sketch")).toInt() == m_runSketch;
    // Anything else done while a run's item is waiting for Done commits it first (it was made before).
    if (!runProjection && m_runStart >= 0 && m_runStart < int(m_actions.size())) {
        QJsonObject waiting = m_actions[m_runStart].toObject();
        if (waiting.contains(QStringLiteral("pending"))) {
            waiting.remove(QStringLiteral("pending"));
            m_actions[m_runStart] = waiting;
        }
    }
    if (runProjection && m_runStart < int(m_actions.size()) - 1)   // something came after the item: a new one
        m_runStart = int(m_actions.size());
    if (runProjection && m_runStart == int(m_actions.size()))
        entry.insert(QStringLiteral("pending"), true);   // the run's item: in the history only from Done on
    if (runProjection && m_runStart < int(m_actions.size())) {
        QJsonObject run = m_actions[m_runStart].toObject();
        if (run.value(QStringLiteral("type")).toString() == QLatin1String("shape")
            && run.value(QStringLiteral("sketch")).toInt() == m_runSketch && run.contains(QStringLiteral("snapshot"))
            && !run.contains(QStringLiteral("break_link"))
            && run.value(QStringLiteral("summary")).toString().startsWith(QLatin1String("Projected"))) {
            QJsonArray links = run.value(QStringLiteral("links")).toArray(), parts = run.value(QStringLiteral("parts")).toArray();
            if (links.isEmpty())
                links.append(run.value(QStringLiteral("link")).toInt());
            if (parts.isEmpty())
                parts.append(run.value(QStringLiteral("summary")).toString());
            links.append(entry.value(QStringLiteral("link")).toInt());
            parts.append(summary);
            m_snapshots.erase(entry.value(QStringLiteral("snapshot")).toInt());   // the first one is the run's
            run.insert(QStringLiteral("links"), links);
            run.insert(QStringLiteral("parts"), parts);
            run.insert(QStringLiteral("summary"), QStringLiteral("Projected %1 items onto the sketch").arg(parts.size()));
            keepBefore(run);
            m_dirtyFrom = std::min(m_dirtyFrom, m_runStart);
            m_actions[m_runStart] = run;
            qInfo().noquote() << "history: added to the Project run:" << summary;
            emit historyChanged();
            return;
        }
    }
    keepBefore(entry);
    // GB-102: each model part a spec names, held by its body too (a Timeline edit finds it again after the
    // bodies change); a sketch on a construction plane or a face notes which, to follow it.
    if (type == QLatin1String("extrude") || type == QLatin1String("construction_plane"))
        entry.insert(QStringLiteral("spec"), heldRefs(entry.value(QStringLiteral("spec")).toObject()));
    if (type == QLatin1String("sketch")) {
        const auto s = m_sketches.find(entry.value(QStringLiteral("id")).toInt());
        if (s != m_sketches.end() && !entry.contains(QStringLiteral("follow"))) {
            const QVariantMap &pl = s->second.plane;
            if (pl.contains(QStringLiteral("cplane")))
                entry.insert(QStringLiteral("follow"), QJsonObject{{QStringLiteral("kind"), QStringLiteral("cplane")},
                                                                   {QStringLiteral("id"), pl.value(QStringLiteral("cplane")).toInt()}});
            else if (pl.contains(QStringLiteral("face")))
                entry.insert(QStringLiteral("follow"), heldRefs(QJsonObject{{QStringLiteral("kind"), QStringLiteral("face")},
                                                                            {QStringLiteral("face"), pl.value(QStringLiteral("face")).toInt()}}));
        }
    }
    if (!m_background)
        qInfo().noquote() << "history:" << (entry.contains(QStringLiteral("in_sketch"))
                                            ? QStringLiteral("[in %1] %2").arg(m_sketches[m_openSketch].name, summary) : summary);
    m_actions.append(entry);
    emit historyChanged();
}

void Document::dropSlivers(int id) {
    std::string said;
    const bool changed = m_engine->withoutSlivers(omamake::BodyId(id), said);
    if (said.empty())
        return;
    qInfo().noquote() << "slivers:" << QString::fromStdString(said);
    if (changed && m_meshCache.count(id))
        m_meshCache[id] = m_engine->mesh(omamake::BodyId(id));
}

int Document::addBody(omamake::BodyId solid, int component, const QString &name) {
    const int id = int(solid);
    dropSlivers(id);
    m_bodies[id] = {component, name.isEmpty() ? QStringLiteral("Body%1").arg(m_nextBody++) : name, {}, {}};
    for (Component &c : m_components)
        if (c.id == component)
            c.bodies.push_back(id);
    m_body = solid;
    return id;
}

void Document::dropBody(int id) {
    for (Component &c : m_components)
        c.bodies.erase(std::remove(c.bodies.begin(), c.bodies.end(), id), c.bodies.end());
    m_bodies.erase(id);
    m_hidden.erase(QStringLiteral("b%1").arg(id));
    releaseBody(omamake::BodyId(id));
    if (int(m_body) == id)
        m_body = m_bodies.empty() ? 0 : omamake::BodyId(m_bodies.rbegin()->first);
}

void Document::showBodies(const QVariantList &ids) {
    std::set<int> now;
    for (const QVariant &v : ids)
        now.insert(v.toInt());
    if (m_replaying) {                   // a Timeline edit's rebuild numbers every body's parts: after it
        m_shownWaiting = now;
        m_shownAsked = true;
        return;
    }
    if (m_shownSet && now == m_shown)
        return;
    m_shown = now;
    m_shownSet = true;
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
    const auto t0 = std::chrono::steady_clock::now();
    refreshMesh();
    const auto t1 = std::chrono::steady_clock::now();
    emit changed();
    if (say)
        std::fprintf(stderr, "shown bodies: model mesh joined %.1f ms (%zu triangles), the interface told %.1f ms\n",
                     std::chrono::duration<double, std::milli>(t1 - t0).count(), m_mesh.indices.size() / 3,
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count());
}

int Document::bodyOfPart(const QString &kind, int index) const {
    const std::vector<int> *map = kind == QLatin1String("face") ? &m_faceBody
                                : kind == QLatin1String("edge") ? &m_edgeBody
                                : kind == QLatin1String("point") ? &m_pointBody : nullptr;
    if (!map || index < 0 || std::size_t(index) >= map->size())
        return 0;
    return (*map)[std::size_t(index)];
}

void Document::refreshMesh() {
    if (!m_bodies.count(int(m_body)))
        m_body = m_bodies.empty() ? 0 : omamake::BodyId(m_bodies.rbegin()->first);
    // Every shown body's mesh, joined end to end (faces, edges and corners numbered on through).
    waitForPacking();                    // a worker may still be reading the one shown last
    m_mesh = omamake::Mesh{};
    ++m_meshRevision;
    m_faceBody.clear();
    m_edgeBody.clear();
    m_pointBody.clear();
    // Room for every shown body's mesh made first (2026-12-11, low memory): grown a body at a time, the joined model
    // took up to twice its size (4 threaded plates: 254 MB for 192).
    {
        std::size_t pos = 0, idx = 0, lines = 0, faces = 0, edges = 0, points = 0;
        for (const auto &entry : m_bodies) {
            if (m_shownSet && !m_shown.count(entry.first))
                continue;
            const auto cached = m_meshCache.find(entry.first);
            if (cached == m_meshCache.end())
                continue;
            const omamake::Mesh &one = cached->second;
            pos += one.positions.size(), idx += one.indices.size(), lines += one.edgeLines.size();
            faces += one.triangleFace.size(), edges += one.edges.size(), points += one.points.size();
        }
        m_mesh.positions.reserve(pos);
        m_mesh.normals.reserve(pos);
        m_mesh.indices.reserve(idx);
        m_mesh.edgeLines.reserve(lines);
        m_mesh.triangleFace.reserve(faces);
        m_mesh.edges.reserve(edges);
        m_mesh.points.reserve(points);
    }
    bool first = true;
    for (const auto &entry : m_bodies) {
        if (m_shownSet && !m_shown.count(entry.first))
            continue;
        auto cached = m_meshCache.find(entry.first);
        if (cached == m_meshCache.end() && m_openMeshComing)
            continue;                    // an opened file's body, on its way (meshOpenedLater)
        if (cached == m_meshCache.end())
            cached = m_meshCache.emplace(entry.first, m_engine->mesh(omamake::BodyId(entry.first))).first;
        const omamake::Mesh &one = cached->second;
        const auto vertexBase = std::uint32_t(m_mesh.positions.size() / 3);
        const std::uint32_t faceBase = m_mesh.faceCount;
        m_mesh.positions.insert(m_mesh.positions.end(), one.positions.begin(), one.positions.end());
        m_mesh.normals.insert(m_mesh.normals.end(), one.normals.begin(), one.normals.end());
        for (std::uint32_t i : one.indices)
            m_mesh.indices.push_back(i + vertexBase);
        m_mesh.edgeLines.insert(m_mesh.edgeLines.end(), one.edgeLines.begin(), one.edgeLines.end());
        for (std::uint32_t f : one.triangleFace)
            m_mesh.triangleFace.push_back(f + faceBase);
        if (!one.curveTint.empty() || !m_mesh.curveTint.empty()) {   // TrueCurve debug tint (Lite, a test switch)
            m_mesh.curveTint.resize(m_mesh.indices.size() / 3 - one.indices.size() / 3, 0);
            m_mesh.curveTint.insert(m_mesh.curveTint.end(), one.curveTint.begin(), one.curveTint.end());
            m_mesh.curveTint.resize(m_mesh.indices.size() / 3, 0);
        }
        m_mesh.faceCount += one.faceCount;
        m_mesh.edges.insert(m_mesh.edges.end(), one.edges.begin(), one.edges.end());
        m_mesh.points.insert(m_mesh.points.end(), one.points.begin(), one.points.end());
        m_faceBody.insert(m_faceBody.end(), one.faceCount, entry.first);
        m_edgeBody.insert(m_edgeBody.end(), one.edges.size(), entry.first);
        m_pointBody.insert(m_pointBody.end(), one.points.size() / 3, entry.first);
        for (int k = 0; k < 3; ++k) {
            m_mesh.min[k] = first ? one.min[k] : std::min(m_mesh.min[k], one.min[k]);
            m_mesh.max[k] = first ? one.max[k] : std::max(m_mesh.max[k], one.max[k]);
        }
        first = false;
    }
    m_bvh.clear();
    m_chamferLook.clear();              // numbered as the model was
    m_boundsMin = QVector3D(m_mesh.min[0], m_mesh.min[1], m_mesh.min[2]);
    m_boundsMax = QVector3D(m_mesh.max[0], m_mesh.max[1], m_mesh.max[2]);
}

namespace {

QVector3D at(const std::vector<float> &xyz, std::size_t i) {
    return QVector3D(xyz[i * 3], xyz[i * 3 + 1], xyz[i * 3 + 2]);
}

// Distance along the ray to a triangle, or infinity (Möller–Trumbore, both sides).
float rayTriangle(const QVector3D &o, const QVector3D &d, const QVector3D &a, const QVector3D &b, const QVector3D &c) {
    const QVector3D e1 = b - a, e2 = c - a;
    const QVector3D p = QVector3D::crossProduct(d, e2);
    const float det = QVector3D::dotProduct(e1, p);
    if (std::abs(det) < 1e-9f)
        return INFINITY;
    const QVector3D s = o - a;
    const float u = QVector3D::dotProduct(s, p) / det;
    if (u < 0 || u > 1)
        return INFINITY;
    const QVector3D q = QVector3D::crossProduct(s, e1);
    const float v = QVector3D::dotProduct(d, q) / det;
    if (v < 0 || u + v > 1)
        return INFINITY;
    const float t = QVector3D::dotProduct(e2, q) / det;
    return t > 0 ? t : INFINITY;
}

// Closest approach between the ray (o + t·d, d unit length) and the segment a→b:
// {distance along the ray, gap between them}.
std::pair<float, float> raySegment(const QVector3D &o, const QVector3D &d, const QVector3D &a, const QVector3D &b) {
    const QVector3D u = b - a, w = o - a;
    const float uu = QVector3D::dotProduct(u, u), ud = QVector3D::dotProduct(u, d);
    const float uw = QVector3D::dotProduct(u, w), dw = QVector3D::dotProduct(d, w);
    const float denom = uu - ud * ud;
    float s = denom > 1e-9f ? (uw - ud * dw) / denom : 0.0f;   // 0 = at a, 1 = at b
    s = std::clamp(s, 0.0f, 1.0f);
    const QVector3D onSeg = a + u * s;
    const float t = std::max(0.0f, QVector3D::dotProduct(onSeg - o, d));
    return {t, (o + d * t - onSeg).length()};
}


void addTriangle(omamake::Mesh &m, const QVector3D &a, const QVector3D &b, const QVector3D &c,
                 const QVector3D &na, const QVector3D &nb, const QVector3D &nc) {
    const QVector3D v[3] = {a, b, c}, n[3] = {na, nb, nc};
    for (int k = 0; k < 3; ++k) {
        m.indices.push_back(std::uint32_t(m.positions.size() / 3));
        for (int i = 0; i < 3; ++i) {
            m.positions.push_back(v[k][i]);
            m.normals.push_back(n[k][i]);
            m.min[i] = std::min(m.min[i], v[k][i]);
            m.max[i] = std::max(m.max[i], v[k][i]);
        }
    }
}

// Two unit vectors at right angles to d.
std::pair<QVector3D, QVector3D> sideways(const QVector3D &d) {
    const QVector3D helper = std::abs(d.z()) < 0.9f ? QVector3D(0, 0, 1) : QVector3D(1, 0, 0);
    const QVector3D x = QVector3D::crossProduct(d, helper).normalized();
    return {x, QVector3D::crossProduct(d, x).normalized()};
}

void addTube(omamake::Mesh &m, const QVector3D &a, const QVector3D &b, float r, int sides = 8) {
    const QVector3D d = (b - a).normalized();
    if ((b - a).length() < 1e-6f)
        return;
    const auto [x, y] = sideways(d);
    for (int i = 0; i < sides; ++i) {
        const float a0 = float(2 * M_PI * i / sides), a1 = float(2 * M_PI * (i + 1) / sides);
        const QVector3D n0 = x * std::cos(a0) + y * std::sin(a0), n1 = x * std::cos(a1) + y * std::sin(a1);
        addTriangle(m, a + n0 * r, b + n1 * r, b + n0 * r, n0, n1, n0);
        addTriangle(m, a + n0 * r, a + n1 * r, b + n1 * r, n0, n1, n1);
    }
}

// Sketch curves sized to the screen (2026-11-25; the Lite engine in low-power mode only, omamake::liteLowPower in
// cores.h). An arc, circle or curve is drawn from fewer of its points: only those needed to keep the drawn line within
// `tol` of the curve (Douglas-Peucker; tol is a fraction of the line's own half width, which follows the zoom, so
// zooming in draws again with more). A one-inch circle at the home view: 96 pieces down to about 16-24. Viewing and
// editing only: the sketch itself, its areas and every body made from it keep every point, and an export will be
// worked out again in full as a true solid with real curves (planned; see cores.h). Never with the Heavy engine or a
// full-power machine. OMAMAKE_FRAME_TEST=oldcurves: every point, as before (A/B test).
std::vector<QVector3D> screenSized(const std::vector<QVector3D> &at, float tol) {
    static const bool old = qEnvironmentVariable("OMAMAKE_FRAME_TEST").contains(QLatin1String("oldcurves"));
    if (!omamake::liteLowPower() || old || at.size() < 4 || tol <= 0)
        return at;
    std::vector<char> keep(at.size(), 0);
    const auto simplify = [&](auto &&self, std::size_t a, std::size_t b) -> void {
        keep[a] = keep[b] = 1;
        if (b <= a + 1)
            return;
        const QVector3D p = at[a], d = at[b] - p;
        const float len2 = d.lengthSquared();
        float worst = -1;
        std::size_t at_worst = a;
        for (std::size_t i = a + 1; i < b; ++i) {
            const QVector3D w = at[i] - p;
            const float t = len2 > 0 ? std::clamp(QVector3D::dotProduct(w, d) / len2, 0.0f, 1.0f) : 0.0f;
            const float gap = (w - d * t).length();
            if (gap > worst) {
                worst = gap;
                at_worst = i;
            }
        }
        if (worst > tol) {
            self(self, a, at_worst);
            self(self, at_worst, b);
        }
    };
    // A closed path (a circle) has its ends on one point: split it at the point furthest from there first.
    std::size_t far = 0;
    float farthest = -1;
    for (std::size_t i = 1; i + 1 < at.size(); ++i)
        if (const float g = (at[i] - at[0]).length(); g > farthest) {
            farthest = g;
            far = i;
        }
    simplify(simplify, 0, far);
    simplify(simplify, far, at.size() - 1);
    std::vector<QVector3D> out;
    for (std::size_t i = 0; i < at.size(); ++i)
        if (keep[i])
            out.push_back(at[i]);
    return out;
}

// A sketch path (an arc, circle or curve: its points in order) as one tube whose neighbouring pieces share their ring
// of points (2026-11-25): a ring of `sides` points at each point of the path, at right angles to the path there (the
// mean of the two pieces' directions), turned along with the path (each ring's first direction is the last one's,
// straightened onto the new ring), so one ring joins two pieces. The same tube as addTube on every piece, about 6x
// fewer vertices: a 96-piece circle is 768, not 4,608. A sharp turn (over 30 degrees between pieces: a box's corner)
// starts a new tube, as a ring there would pinch the line. A closed path (its last point on its first) joins its last
// piece to the first ring. OMAMAKE_FRAME_TEST=oldtubes: a tube a piece, as before (A/B test).
void addTubePath(omamake::Mesh &m, const std::vector<QVector3D> &at, float r, int sides = 8) {
    static const bool old = qEnvironmentVariable("OMAMAKE_FRAME_TEST").contains(QLatin1String("oldtubes"));
    if (at.size() < 2)
        return;
    if (old) {
        for (std::size_t i = 1; i < at.size(); ++i)
            addTube(m, at[i - 1], at[i], r, sides);
        return;
    }
    const float sharp = std::cos(float(30 * M_PI / 180));
    std::size_t start = 0;
    while (start + 1 < at.size()) {
        // One run: from `start` while each turn is gentle.
        std::size_t end = start + 1;
        while (end + 1 < at.size() &&
               QVector3D::dotProduct((at[end] - at[end - 1]).normalized(), (at[end + 1] - at[end]).normalized()) >= sharp)
            ++end;
        const bool closed = start == 0 && end + 1 == at.size() && at.size() > 3 && (at.front() - at.back()).length() < 0.01f * r + 1e-4f &&
                            QVector3D::dotProduct((at[end] - at[end - 1]).normalized(), (at[1] - at[0]).normalized()) >= sharp;
        const std::size_t rings = closed ? end - start : end - start + 1;   // closed: the last point is the first ring
        const auto along = [&](std::size_t i) {                             // the path's direction at point i
            const std::size_t k = start + i;
            const QVector3D in = k > start ? (at[k] - at[k - 1]).normalized() : closed ? (at[end] - at[end - 1]).normalized() : QVector3D();
            const QVector3D out = k < end ? (at[k + 1] - at[k]).normalized() : QVector3D();
            const QVector3D d = in + out;
            return d.lengthSquared() > 1e-12f ? d.normalized() : (out.lengthSquared() > 0 ? out : in);
        };
        const std::uint32_t first = std::uint32_t(m.positions.size() / 3);
        QVector3D x = sideways(along(0)).first;
        for (std::size_t i = 0; i < rings; ++i) {
            const QVector3D d = along(i);
            x = (x - d * QVector3D::dotProduct(x, d));
            if (x.lengthSquared() < 1e-12f)
                x = sideways(d).first;
            x.normalize();
            const QVector3D y = QVector3D::crossProduct(d, x).normalized();
            const QVector3D c = at[start + i];
            for (int j = 0; j < sides; ++j) {
                const float a = float(2 * M_PI * j / sides);
                const QVector3D n = x * std::cos(a) + y * std::sin(a), v = c + n * r;
                for (int q = 0; q < 3; ++q) {
                    m.positions.push_back(v[q]);
                    m.normals.push_back(n[q]);
                    m.min[q] = std::min(m.min[q], v[q]);
                    m.max[q] = std::max(m.max[q], v[q]);
                }
            }
        }
        const std::size_t pieces = end - start;
        for (std::size_t i = 0; i < pieces; ++i) {
            const std::uint32_t a = first + std::uint32_t(i * sides), b = first + std::uint32_t(((i + 1) % rings) * sides);
            for (int j = 0; j < sides; ++j) {
                const std::uint32_t j1 = std::uint32_t((j + 1) % sides);
                // As addTube: (a0, b1, b0) and (a0, a1, b1).
                m.indices.insert(m.indices.end(), {a + std::uint32_t(j), b + j1, b + std::uint32_t(j)});
                m.indices.insert(m.indices.end(), {a + std::uint32_t(j), a + j1, b + j1});
            }
        }
        start = end;
    }
}

void addBall(omamake::Mesh &m, const QVector3D &c, float r, int rings = 6, int segments = 10) {
    auto p = [&](int ring, int seg) {
        const float th = float(M_PI * ring / rings), ph = float(2 * M_PI * seg / segments);
        return QVector3D(std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th));
    };
    for (int i = 0; i < rings; ++i)
        for (int j = 0; j < segments; ++j) {
            const QVector3D a = p(i, j), b = p(i + 1, j), cc = p(i + 1, j + 1), d = p(i, j + 1);
            addTriangle(m, c + a * r, c + b * r, c + cc * r, a, b, cc);
            addTriangle(m, c + a * r, c + cc * r, c + d * r, a, cc, d);
        }
}

// A path as dashes and dots, Fusion's construction look in the owner's pattern (2026-10-30):
// dash, gap, dot, gap, measured in the line's own thickness so it reads the same at any zoom.
// The pattern carries on round corners and along curves.
void addDashed(omamake::Mesh &m, const std::vector<QVector3D> &path, float r) {
    const float pattern[4] = {11 * r, 4 * r, 2 * r, 4 * r};
    int k = 0;
    float left = pattern[0];
    for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const QVector3D a = path[i], d = path[i + 1] - path[i];
        const float length = d.length();
        float t = 0;
        while (length - t > 1e-6f) {
            const float step = std::min(left, length - t);
            if (k % 2 == 0)
                addTube(m, a + d * (t / length), a + d * ((t + step) / length), r);
            t += step;
            left -= step;
            if (left <= 1e-6f) {
                k = (k + 1) % 4;
                left = pattern[k];
            }
        }
    }
}

} // namespace

int Document::faceAt(QVector3D origin, QVector3D direction) const {
    const QVector3D d = direction.normalized();
    float nearest = INFINITY;
    int face = -1;
    for (std::size_t t = 0; t < m_mesh.indices.size() / 3; ++t) {
        const float h = rayTriangle(origin, d, at(m_mesh.positions, m_mesh.indices[t * 3]),
                                    at(m_mesh.positions, m_mesh.indices[t * 3 + 1]),
                                    at(m_mesh.positions, m_mesh.indices[t * 3 + 2]));
        if (h < nearest) {
            nearest = h;
            face = int(m_mesh.triangleFace[t]);
        }
    }
    return face;
}

QVariantMap Document::pick(QVector3D origin, QVector3D direction, float pointReach, float edgeReach, bool through) const {
    const QVector3D d = direction.normalized();
    // Under Chamfer's preview a previewed body is picked as the preview draws it (owner, 2026-11-09, GB-050):
    // its faces hide what's behind them, a part the chamfer takes away can't be hovered or picked, and an edge
    // it trims is picked along what's left of it. Each previewed body's first face / edge / point number.
    std::map<int, std::array<int, 3>> previewed;
    if (m_chamferPreviewShown)
        for (const auto &[body, look] : m_chamferLook) {
            mapLook(body, look);
            const auto first = [&](const std::vector<int> &owner) {
                const auto it = std::find(owner.begin(), owner.end(), body);
                return it == owner.end() ? -1 : int(it - owner.begin());
            };
            previewed[body] = {first(m_faceBody), first(m_edgeBody), first(m_pointBody)};
        }
    const auto underPreview = [&](const std::vector<int> &owner, std::size_t i) {
        return !previewed.empty() && i < owner.size() && previewed.count(owner[i]);
    };

    // The nearest solid surface along the ray hides anything behind it.
    float hitT = INFINITY;
    int hitFace = 0;
    const std::size_t triCount = m_mesh.indices.size() / 3;
    for (std::size_t t = 0; t < triCount; ++t) {
        if (underPreview(m_faceBody, m_mesh.triangleFace[t]))
            continue;
        const float h = rayTriangle(origin, d, at(m_mesh.positions, m_mesh.indices[t * 3]),
                                    at(m_mesh.positions, m_mesh.indices[t * 3 + 1]),
                                    at(m_mesh.positions, m_mesh.indices[t * 3 + 2]));
        if (h < hitT) {
            hitT = h;
            hitFace = int(m_mesh.triangleFace[t]);
        }
    }
    for (const auto &[body, first] : previewed) {
        const ChamferLook &look = m_chamferLook.at(body);
        const omamake::Mesh &m = look.mesh;
        for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
            const float h = rayTriangle(origin, d, at(m.positions, m.indices[t * 3]), at(m.positions, m.indices[t * 3 + 1]),
                                        at(m.positions, m.indices[t * 3 + 2]));
            if (h < hitT) {
                hitT = h;
                const int was = m.triangleFace[t] < look.faceOf.size() ? look.faceOf[m.triangleFace[t]] : -1;
                hitFace = was >= 0 && first[0] >= 0 ? first[0] + was : -1;     // -1: a bevel, not a face of the body
            }
        }
    }
    auto visible = [&](float t, float reach) { return through || t <= hitT + reach * 2; };

    // depth: how far along the ray the nearest surface is (none: -1), so the origin's
    // planes (Selection.qml) can tell whether they're in front of the model or behind it.
    auto result = [&](const char *kind, int index) {
        return QVariantMap{{QStringLiteral("kind"), QString::fromLatin1(kind)}, {QStringLiteral("index"), index},
                           {QStringLiteral("body"), bodyOfPart(QString::fromLatin1(kind), index)},
                           {QStringLiteral("depth"), std::isfinite(hitT) ? hitT : -1.0f}};
    };

    int best = -1;
    float bestT = INFINITY;
    for (std::size_t i = 0; i < m_mesh.points.size() / 3; ++i) {
        const QVector3D p = at(m_mesh.points, i);
        if (underPreview(m_pointBody, i)) {     // a corner of the body: only where the preview still has one
            const ChamferLook &look = m_chamferLook.at(m_pointBody[i]);
            const float reach = 0.003f * QVector3D(look.mesh.max[0] - look.mesh.min[0], look.mesh.max[1] - look.mesh.min[1], look.mesh.max[2] - look.mesh.min[2]).length();
            bool kept = false;
            for (std::size_t k = 0; !kept && k < look.mesh.points.size() / 3; ++k)
                kept = (at(look.mesh.points, k) - p).length() <= reach;
            if (!kept)
                continue;
        }
        const float t = QVector3D::dotProduct(p - origin, d);
        const float reach = std::max(t, 1.0f) * pointReach;
        if (t > 0 && (origin + d * t - p).length() <= reach && visible(t, reach) && t < bestT) {
            best = int(i);
            bestT = t;
        }
    }
    if (best >= 0)
        return result("point", best);

    // The nearest to the pointer wins; edges about as near (an edge exactly behind another, seen
    // end-on, with Select Through on) go to the one nearer the camera (owner, 2026-11-02).
    float bestGap = INFINITY, bestEdgeT = INFINITY;
    std::vector<const std::vector<float> *> lines;
    for (std::size_t e = 0; e < m_mesh.edges.size(); ++e) {
        lines.assign(1, &m_mesh.edges[e]);
        if (underPreview(m_edgeBody, e)) {     // along what the preview leaves of it, or not at all
            const auto &[body, first] = *previewed.find(m_edgeBody[e]);
            const ChamferLook &look = m_chamferLook.at(body);
            const std::size_t local = e - std::size_t(first[1]);
            lines.clear();
            if (local < look.edgesOf.size())
                for (const int k : look.edgesOf[local])
                    lines.push_back(&look.mesh.edges[std::size_t(k)]);
        }
        for (const std::vector<float> *drawn : lines) {
            const auto &line = *drawn;
            for (std::size_t i = 0; i + 1 < line.size() / 3; ++i) {
                const auto [t, gap] = raySegment(origin, d, at(line, i), at(line, i + 1));
                const float reach = std::max(t, 1.0f) * edgeReach;
                if (gap > reach || !visible(t, reach))
                    continue;
                const float score = gap / reach;
                if (score < bestGap - 0.05f || (score < bestGap + 0.05f && t < bestEdgeT)) {
                    best = int(e);
                    bestGap = std::min(bestGap, score);
                    bestEdgeT = t;
                }
            }
        }
    }
    if (best >= 0)
        return result("edge", best);

    if (std::isfinite(hitT) && hitFace >= 0)
        return result("face", hitFace);
    return result("", -1);
}

// A sketch's normal lines, arcs and curves as point chains for profiles::find, with a group
// per path (a text's letters share one, so they're never a gap to each other).
std::tuple<std::vector<profiles::Path>, std::vector<int>, std::vector<profiles::Exact>> Document::profilePaths(const SketchGeometry &g) const {
    std::vector<profiles::Path> paths;
    std::vector<int> groups;                       // a text's letters share one (never gaps to each other)
    std::vector<profiles::Exact> exact;            // each one's true curve (2026-12-01), when there is one here
    auto add = [&](const std::vector<std::vector<SketchGeometry::Point>> &chains, int group = 0,
                   const std::function<SketchGeometry::Point(double)> &at = {}) {
        for (const auto &chain : chains) {
            profiles::Path p;
            for (const auto &q : chain)
                p.push_back({q.u, q.v});
            paths.push_back(std::move(p));
            groups.push_back(group);
            if (at && chains.size() == 1)
                exact.push_back([at](double s) { const SketchGeometry::Point q = at(s); return profiles::P{q.u, q.v}; });
            else
                exact.push_back({});
        }
    };
    for (const auto &[id, l] : g.lines)
        if (!g.helperLines.count(id) && !g.constructionLines.count(id))
            add({{g.points.at(l.a), g.points.at(l.b)}});
    for (const auto &[id, a] : g.arcs)
        if (!g.helperArcs.count(id) && !g.constructionArcs.count(id))
            add(g.arcPath(id), 0, g.arcAt(id));
    for (const auto &[id, k] : g.curves)
        if (!g.constructionCurves.count(id))
            add(g.curvePath(id), k.type == QLatin1String("text") ? id + 1 : 0, g.curveAt(id));
    return {paths, groups, exact};
}

QVariantMap Document::sketchProfiles(int sketch, double gapMax) const {
    const auto it = m_sketches.find(sketch);
    if (it == m_sketches.end())
        return {};
    const auto [paths, groups, exact] = profilePaths(it->second.geometry);
    const profiles::Result found = profiles::find(paths, gapMax, 1e-4, groups, exact);

    auto point = [&](const profiles::P &p) {
        return QVariantMap{{QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v},
                           {QStringLiteral("at"), onSketch(it->second, p.u, p.v)}};
    };
    auto loop = [](const profiles::Path &path) {
        QVariantList out;
        for (const auto &p : path)
            out << QVariantMap{{QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}};
        return out;
    };
    QVariantList shapes, gaps;
    for (const auto &p : found.profiles) {
        QVariantList holes;
        for (const auto &h : p.holes)
            holes << QVariant(loop(h));
        shapes << QVariantMap{{QStringLiteral("outer"), loop(p.outer)}, {QStringLiteral("holes"), holes},
                              {QStringLiteral("area"), p.area}};
    }
    for (const auto &gp : found.gaps)
        gaps << QVariantMap{{QStringLiteral("a"), point(gp.a)}, {QStringLiteral("b"), point(gp.b)},
                            {QStringLiteral("size"), gp.size}};
    return {{QStringLiteral("profiles"), shapes}, {QStringLiteral("gaps"), gaps}, {QStringLiteral("onlyEnds"), found.onlyEnds}};
}

QVariantMap Document::findInWindow(const QString &key, QVector3D from, double halfAngle) const {
    // Points standing for each kind of row, in engine coordinates; `body` notes whether the
    // model's body is among them (it doesn't hide itself).
    std::vector<QVector3D> points;
    bool body = false;
    const float originSize = 150;   // the origin planes' half width (OriginShapes.qml)
    std::function<void(const QString &)> collect = [&](const QString &k) {
        const int slash = k.indexOf(QLatin1Char('/'));
        const QString part = slash < 0 ? QString() : k.mid(slash + 1);
        if (k.startsWith(QLatin1Char('b'))) {
            const int bodyId = k.mid(1).toInt();
            if (m_bodies.count(bodyId)) {
                body = true;
                for (std::size_t t = 0; t < m_mesh.indices.size(); ++t)
                    if (m_faceBody[m_mesh.triangleFace[t / 3]] == bodyId)
                        points.push_back(at(m_mesh.positions, m_mesh.indices[t]));
            }
        } else if (k.startsWith(QLatin1Char('s'))) {
            const auto it = m_sketches.find(k.mid(1).toInt());
            if (it == m_sketches.end())
                return;
            const SketchGeometry &g = it->second.geometry;
            for (const auto &[id, p] : g.points)
                points.push_back(onSketch(it->second, p.u, p.v));
            for (const auto &[id, a] : g.arcs) {   // a circle's whole rim, not just its points
                const auto &c = g.points.at(a.c);
                const double r = g.radius(id);
                for (int q = 0; q < 4; ++q)
                    points.push_back(onSketch(it->second, c.u + r * std::cos(q * M_PI / 2), c.v + r * std::sin(q * M_PI / 2)));
            }
        } else if (part.isEmpty()) {   // a component: what it holds; an empty one, its origin
            const int id = k.mid(1).toInt();
            for (const Component &c : m_components)
                if (c.id == id) {
                    const std::size_t before = points.size();
                    for (int b : c.bodies)
                        collect(QStringLiteral("b%1").arg(b));
                    for (int s : c.sketches)
                        collect(QStringLiteral("s%1").arg(s));
                    for (int sub : c.components)
                        collect(QStringLiteral("c%1").arg(sub));
                    if (points.size() == before)
                        collect(k + QStringLiteral("/origin"));
                }
        } else if (part == QLatin1String("bodies") || part == QLatin1String("sketches")) {
            for (const Component &c : m_components)
                if (c.id == k.mid(1, slash - 1).toInt())
                    for (int id : part == QLatin1String("bodies") ? c.bodies : c.sketches)
                        collect(QStringLiteral("%1%2").arg(part.at(0)).arg(id));
        } else if (part == QLatin1String("origin")) {
            for (int i = 0; i < 8; ++i)
                points.push_back(QVector3D(i & 1 ? originSize : -originSize, i & 2 ? originSize : -originSize,
                                           i & 4 ? originSize : -originSize));
        } else if (part == QLatin1String("O")) {
            points.push_back(QVector3D());
        } else if (part.size() == 1) {   // an axis, as long as it's drawn
            QVector3D along;
            along[part.at(0).unicode() - 'X'] = originSize * 1.3f;
            points.push_back(along);
            points.push_back(-along);
        } else if (part.size() == 2) {   // a plane: its square
            for (int i = 0; i < 4; ++i) {
                QVector3D p;
                p[part.at(0).unicode() - 'X'] = i & 1 ? originSize : -originSize;
                p[part.at(1).unicode() - 'X'] = i & 2 ? originSize : -originSize;
                points.push_back(p);
            }
        }
    };
    collect(key);
    if (points.empty())
        return {{QStringLiteral("found"), false}};

    QVector3D lo = points[0], hi = points[0];
    for (const QVector3D &p : points) {
        lo = QVector3D(std::min(lo.x(), p.x()), std::min(lo.y(), p.y()), std::min(lo.z(), p.z()));
        hi = QVector3D(std::max(hi.x(), p.x()), std::max(hi.y(), p.y()), std::max(hi.z(), p.z()));
    }
    const QVector3D center = (lo + hi) / 2;
    const float radius = std::max(10.0f, (hi - lo).length() / 2);   // a lone point: a little room round it
    const float distance = radius / float(std::sin(halfAngle * M_PI / 180)) * 1.15f;
    auto toScene = [](const QVector3D &e) { return QVector3D(e.x(), e.z(), -e.y()); };
    auto toEngine = [](const QVector3D &s) { return QVector3D(s.x(), -s.z(), s.y()); };

    // What could hide it: the body, while it's seen and isn't what's being found.
    bool bodySeen = false;
    std::function<void(const QVariantMap &)> seen = [&](const QVariantMap &n) {
        if (n.value(QStringLiteral("key")).toString().startsWith(QLatin1Char('b')) && n.value(QStringLiteral("visible")).toBool())
            bodySeen = true;
        for (const QVariant &c : n.value(QStringLiteral("children")).toList())
            seen(c.toMap());
    };
    seen(browser());
    const bool blockers = bodySeen && !body && !m_mesh.indices.empty();

    // How much of it a camera looking from `dir` (engine coordinates) would see: the share of
    // its points with no body anywhere on the way out towards the camera (not just up to it:
    // close up, the camera itself could stand inside the body). At most ~200 points are tried.
    const std::size_t step = std::max<std::size_t>(1, points.size() / 200);
    auto share = [&](const QVector3D &dir) {
        if (!blockers)
            return 1.0;
        const QVector3D camera = center + dir * distance;
        int clear = 0, tried = 0;
        for (std::size_t i = 0; i < points.size(); i += step, ++tried) {
            const QVector3D toCamera = camera - points[i];
            const QVector3D d = toCamera.normalized();
            const QVector3D o = points[i] + d * 0.01f;   // off its own surface (a sketch on a face)
            bool hidden = false;
            for (std::size_t t = 0; t + 2 < m_mesh.indices.size() && !hidden; t += 3)
                hidden = rayTriangle(o, d, at(m_mesh.positions, m_mesh.indices[t]), at(m_mesh.positions, m_mesh.indices[t + 1]),
                                     at(m_mesh.positions, m_mesh.indices[t + 2])) < INFINITY;
            clear += !hidden;
        }
        return double(clear) / tried;
    };

    // Look from where the camera is now if that sees (nearly) all of it; else the nearest way
    // round that does (or sees the most); wholly hidden from everywhere means it's inside a
    // body: stay looking this way and just zoom to where it is.
    const QVector3D now = toEngine(from.normalized());
    QVector3D best = now;
    const double here = share(now);
    bool inside = false;
    if (here < 0.9) {
        std::vector<std::pair<QVector3D, double>> ways;
        const int n = 300;
        double most = here;
        for (int i = 0; i < n; ++i) {   // evenly round a ball (a Fibonacci sphere)
            const double y = 1 - 2 * (i + 0.5) / n, r = std::sqrt(1 - y * y), a = i * M_PI * (3 - std::sqrt(5.0));
            const QVector3D dir(float(r * std::cos(a)), float(r * std::sin(a)), float(y));
            ways.push_back({dir, share(dir)});
            most = std::max(most, ways.back().second);
        }
        if (most <= 0) {
            inside = true;
        } else {
            // The nearest way that sees enough and stays clear of the edge of what's hidden
            // (every way within 25° of it sees enough too), so a sketch on top of a body isn't
            // shown skimming its surface; failing that, the nearest that sees enough.
            const double enough = std::min(0.9, most) - 1e-9;
            const float near25 = float(std::cos(25 * M_PI / 180));
            double nearest = -2, nearestSafe = -2;
            QVector3D safe;
            for (const auto &[dir, s] : ways) {
                if (s < enough)
                    continue;
                const double towards = QVector3D::dotProduct(dir, now);
                if (towards > nearest) {
                    nearest = towards;
                    best = dir;
                }
                bool clear = true;
                for (const auto &[other, t] : ways)
                    if (t < enough && QVector3D::dotProduct(dir, other) > near25) {
                        clear = false;
                        break;
                    }
                if (clear && towards > nearestSafe) {
                    nearestSafe = towards;
                    safe = dir;
                }
            }
            if (nearestSafe > -2)
                best = safe;
        }
    }
    return {{QStringLiteral("found"), true}, {QStringLiteral("center"), toScene(center)},
            {QStringLiteral("radius"), radius}, {QStringLiteral("distance"), distance},
            {QStringLiteral("direction"), toScene(best)}, {QStringLiteral("turned"), best != now},
            {QStringLiteral("inside"), inside}};
}

QVariantMap Document::facePlane(int face) const {
    QVariantMap plane{{QStringLiteral("flat"), false}};
    if (face < 0 || std::uint32_t(face) >= m_mesh.faceCount)
        return plane;

    // Every triangle of the face must point the same way; area-weighted, so slivers
    // from the triangulation can't tip the normal.
    QVector3D sum, first;
    QVector3D center;
    float area = 0;
    bool flat = true;
    const std::size_t triCount = m_mesh.indices.size() / 3;
    for (std::size_t t = 0; t < triCount; ++t) {
        if (m_mesh.triangleFace[t] != std::uint32_t(face))
            continue;
        const QVector3D a = at(m_mesh.positions, m_mesh.indices[t * 3]);
        const QVector3D b = at(m_mesh.positions, m_mesh.indices[t * 3 + 1]);
        const QVector3D c = at(m_mesh.positions, m_mesh.indices[t * 3 + 2]);
        const QVector3D cross = QVector3D::crossProduct(b - a, c - a);
        const float twice = cross.length();
        if (twice < 1e-9f)
            continue;
        const QVector3D n = cross / twice;
        if (first.isNull())
            first = n;
        else if (QVector3D::dotProduct(n, first) < 0.9999f)
            flat = false;
        sum += cross;
        center += (a + b + c) / 3 * twice;
        area += twice;
    }
    if (area <= 0)
        return plane;
    QVector3D normal = sum.normalized();
    center /= area;
    // The engine's own plane when it has one: the triangles of a converted body's face can sit a
    // hair off it (0.0001 mm on the speaker mount's base), and a sketch placed on them then left a
    // seam where its extrude met the face (owner, 2026-11-03). Tiny triangles along a merged face's
    // edge can also tip a little, and the face is still flat.
    {
        const int body = m_faceBody[std::size_t(face)];
        const int first = int(std::find(m_faceBody.begin(), m_faceBody.end(), body) - m_faceBody.begin());
        double o[3], n[3];
        if (m_engine->planeOfFace(omamake::BodyId(body), face - first, o, n)) {
            const QVector3D exact{float(n[0]), float(n[1]), float(n[2])};
            if (QVector3D::dotProduct(exact, normal) > 0.99f) {
                flat = true;
                normal = exact;
                const QVector3D on{float(o[0]), float(o[1]), float(o[2])};
                center -= normal * QVector3D::dotProduct(center - on, normal);
                // The same plane at full precision, for whatever is measured or built from it.
                const double away = o[0] * n[0] + o[1] * n[1] + o[2] * n[2];
                const double up[3] = {0, std::abs(n[2]) < 0.9 ? 0.0 : 1.0, std::abs(n[2]) < 0.9 ? 1.0 : 0.0};
                const double along = up[0] * n[0] + up[1] * n[1] + up[2] * n[2];
                double y[3] = {up[0] - n[0] * along, up[1] - n[1] * along, up[2] - n[2] * along};
                const double ly = std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
                for (double &c : y)
                    c /= ly;
                const double x[3] = {y[1] * n[2] - y[2] * n[1], y[2] * n[0] - y[0] * n[2], y[0] * n[1] - y[1] * n[0]};
                plane.insert(QStringLiteral("exact"), QVariantList{n[0] * away, n[1] * away, n[2] * away, x[0], x[1], x[2], y[0], y[1], y[2]});
            }
        }
    }
    if (!flat)
        return plane;

    // Up on the sketch: world Z, unless the face lies (nearly) flat; then world Y.
    const QVector3D up = std::abs(normal.z()) < 0.9f ? QVector3D(0, 0, 1) : QVector3D(0, 1, 0);
    const QVector3D yAxis = (up - normal * QVector3D::dotProduct(up, normal)).normalized();
    const QVector3D xAxis = QVector3D::crossProduct(yAxis, normal).normalized();

    plane.insert(QStringLiteral("flat"), true);
    plane.insert(QStringLiteral("origin"), normal * QVector3D::dotProduct(center, normal));
    plane.insert(QStringLiteral("normal"), normal);
    plane.insert(QStringLiteral("xAxis"), xAxis);
    plane.insert(QStringLiteral("yAxis"), yAxis);
    plane.insert(QStringLiteral("center"), center);
    // How far the face reaches from its centre: the sketch bar's look-at button frames it.
    float reach = 0;
    for (std::size_t t = 0; t < triCount; ++t)
        if (m_mesh.triangleFace[t] == std::uint32_t(face))
            for (int k = 0; k < 3; ++k)
                reach = std::max(reach, (at(m_mesh.positions, m_mesh.indices[t * 3 + k]) - center).length());
    plane.insert(QStringLiteral("radius"), reach);
    return plane;
}

namespace {

float diagonal(const omamake::Mesh &m) {
    return QVector3D(m.max[0] - m.min[0], m.max[1] - m.min[1], m.max[2] - m.min[2]).length();
}

// Whether a spot facing this way lies on a face of a mesh (one of its facets faces the same way and the spot
// drops onto it from within reach): how a face of Chamfer's preview is known as the face of the body it was.
// `face` -1: any face; the first that has it (else -1).
int faceHolding(const omamake::Mesh &m, int face, const QVector3D &p, const QVector3D &facing, float reach) {
    for (std::size_t t = 0; t < m.indices.size() / 3; ++t) {
        if (face >= 0 && m.triangleFace[t] != std::uint32_t(face))
            continue;
        const QVector3D a = at(m.positions, m.indices[t * 3]), b = at(m.positions, m.indices[t * 3 + 1]),
                        c = at(m.positions, m.indices[t * 3 + 2]);
        const QVector3D n = QVector3D::crossProduct(b - a, c - a).normalized();
        if (QVector3D::dotProduct(n, facing) < 0.9f)       // a bevel faces well away from the faces it cut
            continue;
        const float off = QVector3D::dotProduct(p - a, n);
        if (std::abs(off) > reach)
            continue;
        // Where the spot drops onto the facet, in its corners' shares (a little slack: a round face's
        // facets don't sit exactly where the preview's do).
        const QVector3D u = b - a, v = c - a, w = p - n * off - a;
        const float uu = QVector3D::dotProduct(u, u), uv = QVector3D::dotProduct(u, v), vv = QVector3D::dotProduct(v, v);
        const float wu = QVector3D::dotProduct(w, u), wv = QVector3D::dotProduct(w, v);
        const float den = uu * vv - uv * uv;
        if (den <= 0)
            continue;
        const float s = (vv * wu - uv * wv) / den, r = (uu * wv - uv * wu) / den;
        if (s >= -0.05f && r >= -0.05f && s + r <= 1.05f)
            return int(m.triangleFace[t]);
    }
    return -1;
}
bool onFace(const omamake::Mesh &m, std::uint32_t face, const QVector3D &p, const QVector3D &facing, float reach) {
    return faceHolding(m, int(face), p, facing, reach) >= 0;
}

// Whether a polyline runs along another: its two ends and its middle all within reach of it.
bool alongLine(const std::vector<float> &line, const std::vector<float> &on, float reach) {
    const auto near = [&](const QVector3D &p) {
        for (std::size_t k = 0; k + 1 < on.size() / 3; ++k) {
            const QVector3D a = at(on, k), ab = at(on, k + 1) - a;
            const float len2 = ab.lengthSquared();
            const float s = len2 > 0 ? std::clamp(QVector3D::dotProduct(p - a, ab) / len2, 0.f, 1.f) : 0.f;
            if ((a + ab * s - p).length() <= reach)
                return true;
        }
        return false;
    };
    const std::size_t n = line.size() / 3;
    return n >= 2 && near(at(line, 0)) && near(at(line, n - 1)) && near((at(line, (n - 1) / 2) + at(line, n / 2)) / 2);
}

} // namespace

Document::ChamferLook Document::lookOf(omamake::Mesh mesh) {
    // Each face's biggest facet gives its spot (the middle) and facing.
    ChamferLook look;
    look.spot.resize(mesh.faceCount);
    look.facing.resize(mesh.faceCount);
    std::vector<float> biggest(mesh.faceCount, -1);
    for (std::size_t t = 0; t < mesh.indices.size() / 3; ++t) {
        const std::uint32_t f = mesh.triangleFace[t];
        const QVector3D a = at(mesh.positions, mesh.indices[t * 3]), b = at(mesh.positions, mesh.indices[t * 3 + 1]),
                        c = at(mesh.positions, mesh.indices[t * 3 + 2]);
        const QVector3D cross = QVector3D::crossProduct(b - a, c - a);
        const float area = cross.length();
        if (f < mesh.faceCount && area > biggest[f]) {
            biggest[f] = area;
            look.spot[f] = (a + b + c) / 3;
            look.facing[f] = cross / area;
        }
    }
    look.mesh = std::move(mesh);
    return look;
}

void Document::mapLook(int body, const ChamferLook &look) const {
    if (look.mapped)
        return;
    look.mapped = true;
    const omamake::Mesh &before = bodyMesh(body);
    const float faceReach = 0.02f * diagonal(before), edgeReach = 0.003f * diagonal(before);
    look.faceOf.assign(look.mesh.faceCount, -1);
    for (std::uint32_t f = 0; f < look.mesh.faceCount; ++f)
        look.faceOf[f] = faceHolding(before, -1, look.spot[f], look.facing[f], faceReach);
    // Boxes round each line first, so only lines that could lie along each other are compared (hover asks
    // for this on the first move after each new preview; a big model has hundreds of edges either side).
    const auto boxOf = [](const std::vector<float> &line) {
        std::array<float, 6> b{INFINITY, INFINITY, INFINITY, -INFINITY, -INFINITY, -INFINITY};
        for (std::size_t i = 0; i + 2 < line.size(); i += 3)
            for (int k = 0; k < 3; ++k) {
                b[k] = std::min(b[k], line[i + k]);
                b[k + 3] = std::max(b[k + 3], line[i + k]);
            }
        return b;
    };
    std::vector<std::array<float, 6>> lookBoxes;
    for (const auto &e : look.mesh.edges)
        lookBoxes.push_back(boxOf(e));
    look.edgesOf.assign(before.edges.size(), {});
    for (std::size_t was = 0; was < before.edges.size(); ++was) {
        const auto w = boxOf(before.edges[was]);
        for (std::size_t e = 0; e < look.mesh.edges.size(); ++e) {
            const auto &b = lookBoxes[e];
            bool inside = true;      // the preview's line lies within the body's line's box (plus reach)
            for (int k = 0; k < 3 && inside; ++k)
                inside = b[k] >= w[k] - edgeReach && b[k + 3] <= w[k + 3] + edgeReach;
            if (inside && alongLine(look.mesh.edges[e], before.edges[was], edgeReach))
                look.edgesOf[was].push_back(int(e));
        }
    }
}

const Document::ChamferLook *Document::lookFor(const std::vector<int> &owner, int index, int &local) const {
    // Only while the preview is what's drawn: under Ctrl/Shift the model as it is shows, and its own parts light.
    if (!m_chamferPreviewShown || m_chamferLook.empty() || index < 0 || std::size_t(index) >= owner.size())
        return nullptr;
    const auto found = m_chamferLook.find(owner[std::size_t(index)]);
    if (found == m_chamferLook.end())
        return nullptr;
    int first = index;
    while (first > 0 && owner[std::size_t(first - 1)] == owner[std::size_t(index)])
        --first;
    local = index - first;
    return &found->second;
}

void Document::fillParts(MeshGeometry *target, const QVariantList &parts, float edgeRadius, QVector3D eye, float perMm, bool lean) const {
    auto radiusAt = [&](const QVector3D &p) { return perMm > 0 ? (p - eye).length() * perMm : edgeRadius; };
    if (!target)
        return;
    omamake::Mesh out;
    for (int i = 0; i < 3; ++i) {
        out.min[i] = std::numeric_limits<float>::max();
        out.max[i] = std::numeric_limits<float>::lowest();
    }
    // Faces to light, per mesh: the model's, or Chamfer's preview where it's drawn in a body's place
    // (there a face is lit as what's left of it, so the shape as it was never flashes up).
    std::map<const omamake::Mesh *, std::set<std::uint32_t>> faces;
    for (const QVariant &v : parts) {
        const QVariantMap part = v.toMap();
        const QString kind = part.value(QStringLiteral("kind")).toString();
        const int index = part.value(QStringLiteral("index")).toInt();
        if (kind == QLatin1String("face") && index >= 0 && std::uint32_t(index) < m_mesh.faceCount) {
            int local = 0;
            if (const ChamferLook *look = lookFor(m_faceBody, index, local)) {
                const omamake::Mesh &before = bodyMesh(m_faceBody[std::size_t(index)]);
                const float reach = 0.02f * diagonal(before);
                for (std::uint32_t f = 0; f < look->mesh.faceCount; ++f)
                    if (onFace(before, std::uint32_t(local), look->spot[f], look->facing[f], reach))
                        faces[&look->mesh].insert(f);
            } else {
                faces[&m_mesh].insert(std::uint32_t(index));
            }
        } else if (kind == QLatin1String("body")) {         // a whole body: all of its faces
            for (std::uint32_t f = 0; f < m_mesh.faceCount; ++f)
                if (m_faceBody[f] == index)
                    faces[&m_mesh].insert(f);
        } else if (kind == QLatin1String("edge") && index >= 0 && std::size_t(index) < m_mesh.edges.size()) {
            // Under Chamfer's preview, the preview's edges that run where this one ran (one the chamfer
            // trims is lit as long as it'll be); one the chamfer takes away isn't there, so isn't lit (owner,
            // 2026-11-09, GB-050: the cylinder's top rim, gone under the preview, flashed up as the pointer
            // went by). Under Ctrl/Shift the model as it is shows, and its edges light as they are.
            std::vector<const std::vector<float> *> lines;
            int local = 0;
            if (const ChamferLook *look = lookFor(m_edgeBody, index, local)) {
                mapLook(m_edgeBody[std::size_t(index)], *look);
                if (std::size_t(local) < look->edgesOf.size())
                    for (const int e : look->edgesOf[std::size_t(local)])
                        lines.push_back(&look->mesh.edges[std::size_t(e)]);
                if (lines.empty())
                    continue;
            }
            if (lines.empty())
                lines.push_back(&m_mesh.edges[std::size_t(index)]);
            for (const std::vector<float> *drawn : lines) {
                const auto &line = *drawn;
                // lean (the Project highlight, hundreds of edges): 5-sided tubes, a ball only at the two ends.
                const std::size_t last = line.size() / 3 - 1;
                for (std::size_t k = 0; k + 1 < line.size() / 3; ++k) {
                    const float r = radiusAt(at(line, k + 1));
                    if (lean) {
                        addTube(out, at(line, k), at(line, k + 1), r, 5);
                        if (k == 0)
                            addBall(out, at(line, k), r, 3, 6);
                        if (k + 1 == last)
                            addBall(out, at(line, k + 1), r, 3, 6);
                    } else {
                        addTube(out, at(line, k), at(line, k + 1), r);
                        addBall(out, at(line, k + 1), r);   // smooth joints
                    }
                }
            }
        } else if (kind == QLatin1String("point") && index >= 0 && std::size_t(index) < m_mesh.points.size() / 3) {
            addBall(out, at(m_mesh.points, std::size_t(index)), radiusAt(at(m_mesh.points, std::size_t(index))) * 2.4f,
                    lean ? 4 : 6, lean ? 8 : 10);
        } else if (kind.startsWith(QLatin1String("sketch_"))) {
            const auto found = m_sketches.find(part.value(QStringLiteral("sketch")).toInt());
            if (found == m_sketches.end())
                continue;
            const Named &s = found->second;
            const SketchGeometry &g = s.geometry;
            if (kind == QLatin1String("sketch_line") && g.lines.count(index)) {
                const auto &a = g.points.at(g.lines.at(index).a), &b = g.points.at(g.lines.at(index).b);
                addTube(out, onSketch(s, a.u, a.v), onSketch(s, b.u, b.v), edgeRadius);
            } else if ((kind == QLatin1String("sketch_arc") && g.arcs.count(index))
                       || (kind == QLatin1String("sketch_curve") && g.curves.count(index))) {
                auto paths = kind == QLatin1String("sketch_arc") ? g.arcPath(index) : g.curvePath(index);
                if (kind == QLatin1String("sketch_curve"))
                    if (auto frame = g.textFrame(index); !frame.empty())
                        paths.push_back(frame);
                for (const auto &path : paths)
                    for (std::size_t i = 0; i + 1 < path.size(); ++i)
                        addTube(out, onSketch(s, path[i].u, path[i].v), onSketch(s, path[i + 1].u, path[i + 1].v), edgeRadius);
            } else if (kind == QLatin1String("sketch_point") && g.points.count(index)) {
                const auto &p = g.points.at(index);
                addBall(out, onSketch(s, p.u, p.v), edgeRadius * 2.4f);
            }
        }
    }
    for (const auto &[mesh, which] : faces) {
        for (std::size_t t = 0; t < mesh->indices.size() / 3; ++t) {
            if (!which.count(mesh->triangleFace[t]))
                continue;
            // Lifted a hair off the surface: a copy in exactly the same place would lose the depth test.
            const std::uint32_t *idx = &mesh->indices[t * 3];
            QVector3D v[3], n[3];
            for (int k = 0; k < 3; ++k) {
                n[k] = at(mesh->normals, idx[k]);
                v[k] = at(mesh->positions, idx[k]);
                v[k] += n[k] * radiusAt(v[k]) * 0.3f;
            }
            addTriangle(out, v[0], v[1], v[2], n[0], n[1], n[2]);
        }
    }
    if (out.positions.empty())
        for (int i = 0; i < 3; ++i)
            out.min[i] = out.max[i] = 0;
    target->setMesh(out);
}

// --- Drawing in sketches -------------------------------------------------------------

QVector3D Document::onSketch(const Named &sketch, double u, double v) {
    const QVariantMap &p = sketch.plane;
    return p.value(QStringLiteral("origin")).value<QVector3D>()
         + p.value(QStringLiteral("xAxis")).value<QVector3D>() * float(u)
         + p.value(QStringLiteral("yAxis")).value<QVector3D>() * float(v);
}

QString Document::sketchPartName(const Named &sketch, QChar kind, int id) const {
    if (kind == QLatin1Char('A')) {
        const auto k = sketch.geometry.arcs.find(id);
        return QStringLiteral("%1%2").arg(k != sketch.geometry.arcs.end() && k->second.circle() ? QStringLiteral("Circle")
                                                                                               : QStringLiteral("Arc")).arg(id);
    }
    const bool point = kind == QLatin1Char('P');
    if (!SketchGeometry::isReference(id))
        return QStringLiteral("%1%2").arg(point ? QStringLiteral("Point") : QStringLiteral("Line")).arg(id);
    if (point)
        return QStringLiteral("the Origin");
    const QVector3D along = sketch.plane.value(id == SketchGeometry::XAxis ? QStringLiteral("xAxis") : QStringLiteral("yAxis"))
                                .value<QVector3D>();
    for (int i = 0; i < 3; ++i)
        if (std::abs(along[i]) > 0.9999f)
            return QStringLiteral("the %1 axis").arg(QLatin1Char("XYZ"[i]));
    return id == SketchGeometry::XAxis ? QStringLiteral("the sketch's horizontal axis") : QStringLiteral("the sketch's vertical axis");
}

// A point already there (its id, or {point: id}), or a new point at {u, v} (its id added to created).
// Only ever handed values that crossed from QML as QVariantMap / QVariantList parameters, which Qt
// converts the same way on every version (a bare QVariant parameter may hold a QJSValue instead).
int Document::sketchPoint(Named &sketch, const QVariant &at, QJsonArray &created) {
    SketchGeometry &g = sketch.geometry;
    const QVariantMap uv = at.toMap();
    if (uv.isEmpty() || uv.contains(QStringLiteral("point"))) {
        const int id = uv.isEmpty() ? at.toInt() : uv.value(QStringLiteral("point")).toInt();
        return g.points.count(id) ? id : 0;
    }
    const int id = g.nextPoint++;
    g.points[id] = {uv.value(QStringLiteral("u")).toDouble(), uv.value(QStringLiteral("v")).toDouble()};
    created.append(id);
    return id;
}

// Takes back a Line or 2-Point Rectangle: its constraints, its lines, the points it made.
void Document::forgetSketchLines(SketchGeometry &g, const QJsonObject &action) {
    for (const QJsonValue &v : action.value(QStringLiteral("constraints")).toArray())
        g.constraints.erase(v.toInt());
    for (const QJsonValue &v : action.value(QStringLiteral("lines")).toArray()) {
        g.lines.erase(v.toInt());
        g.constructionLines.erase(v.toInt());
    }
    for (const QJsonValue &v : action.value(QStringLiteral("arcs")).toArray()) {
        g.arcs.erase(v.toInt());
        g.constructionArcs.erase(v.toInt());
    }
    for (const QJsonValue &v : action.value(QStringLiteral("new_points")).toArray())
        g.points.erase(v.toInt());
    // The newest numbers go back, so the next line is named the same again.
    g.nextLine = g.lines.empty() ? 1 : g.lines.rbegin()->first + 1;
    g.nextArc = g.arcs.empty() ? 1 : g.arcs.rbegin()->first + 1;
    g.nextPoint = g.points.empty() ? 1 : g.points.rbegin()->first + 1;
    g.nextConstraint = g.constraints.empty() ? 1 : g.constraints.rbegin()->first + 1;
}

QVariantList Document::faceDistances(int body, int face, const QVariantList &points) const {
    std::vector<std::array<double, 3>> pts;
    pts.reserve(std::size_t(points.size()));
    for (const QVariant &v : points) {
        const QVariantList p = v.toList();
        if (p.size() >= 3)
            pts.push_back({p[0].toDouble(), p[1].toDouble(), p[2].toDouble()});
    }
    QVariantList out;
    if (face >= 0)
        for (const double d : m_engine->distancesToFace(omamake::BodyId(body), std::size_t(face), pts))
            out << d;
    return out;
}

double Document::surfaceAreaOf(int body) const {
    if (!m_bodies.count(body))
        return 0;
    const omamake::Mesh &m = bodyMesh(body);
    double area = 0;
    for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
        const float *a = &m.positions[3 * m.indices[t]], *b = &m.positions[3 * m.indices[t + 1]], *c = &m.positions[3 * m.indices[t + 2]];
        const double u[3] = {double(b[0]) - a[0], double(b[1]) - a[1], double(b[2]) - a[2]};
        const double v[3] = {double(c[0]) - a[0], double(c[1]) - a[1], double(c[2]) - a[2]};
        area += 0.5 * std::hypot(u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]);
    }
    return area;
}

QVariantMap Document::exactShapeOf(int body) const {
    omamake::ExactShape shape;
    if (!exactShapeNamed(body, shape))
        return {};
    return exactShapeMap(shape);
}

// How far a face's normals may lean off a thread's own screw motion and still be that thread's face (radians).
static constexpr double kScrewAngle = 1e-5;

bool Document::exactShapeNamed(int body, omamake::ExactShape &shape) const {
    if (!m_bodies.count(body) || !m_engine->exactShape(omamake::BodyId(body), shape))
        return false;
    // Each edge the engine has no name for, named from points on it (owner, 2026-12-03: every curved edge named the
    // same in both engines): an ellipse, a helix, or a spline with its points. Its ends from those points too.
    for (std::size_t i = 0; i < shape.edges.size(); ++i)
        if (shape.edges[i].kind == omamake::ExactCurve::Other) {
            const std::vector<std::array<double, 3>> pts = m_engine->exactEdgePoints(omamake::BodyId(body), i);
            if (pts.size() >= 3) {
                const double gap = std::hypot(pts.front()[0] - pts.back()[0], pts.front()[1] - pts.back()[1], pts.front()[2] - pts.back()[2]);
                // To 0.00001 mm (owner, 2026-12-03: "tighten as long as the actual performance a user will see in usage
                // doesn't get slower"; only this test call runs it). At 0.0001 a tapered spline's corner, bowing
                // 0.00015 mm, passed as a line in one engine and not the other, and near-circles fitted two ways.
                // OpenCascade cuts a two-start thread's edges to 0.00008 mm of the helix: spline there until Heavy
                // builds those edges itself (parity gap 4).
                const omamake::ExactCurve joins = shape.edges[i];   // how it joins the rest: the engine's, kept
                shape.edges[i] = omamake::recognizeCurve(pts, shape.edges[i].closed || gap < 1e-9, 1e-5);
                std::copy(joins.faces, joins.faces + 2, shape.edges[i].faces);
                std::copy(joins.corners, joins.corners + 2, shape.edges[i].corners);
            }
        }
    // Each face the engine has no name for, named from points on it with their normals (2026-12-03): a pushed, turned
    // or screwed curve's face with that curve, or a spline with its points. To 0.00001 mm and 0.00001 rad.
    // A thread's face (2026-12-04, item 3): tried first against each thread's own axis and lead, from the steps that
    // made them (exact, as the engine that keeps them exact has them); a small piece of one fitted freely can be
    // 0.002 mm out.
    std::vector<ThreadSpan> screws;
    for (const QJsonValue &av : m_actions) {
        const QJsonObject spec = av.toObject().value(QStringLiteral("spec")).toObject();
        if (!spec.value(QStringLiteral("thread")).toBool())
            continue;
        for (const QJsonValue &sv : spec.value(QStringLiteral("sets")).toArray()) {
            const QVariantMap set = sv.toObject().toVariantMap();
            QVariantList refs = set.value(QStringLiteral("faces")).toList();
            refs.append(set.value(QStringLiteral("edits")).toList());
            for (const QVariant &r : refs) {
                ThreadSpan t;
                if (threadSpanOf(set, r.toMap().value(QStringLiteral("site")).toMap(), t) && t.lead > 0)
                    screws.push_back(t);
            }
        }
    }
    for (std::size_t i = 0; i < shape.faces.size(); ++i)
        if (shape.faces[i].kind == omamake::ExactSurface::Other) {
            const std::vector<std::array<double, 6>> pts = m_engine->exactFacePoints(omamake::BodyId(body), i);
            if (pts.size() < 12)
                continue;
            bool known = false;
            for (const ThreadSpan &t : screws)
                if (omamake::screwAbout(pts, t.p, t.d, t.lead, kScrewAngle, shape.faces[i])) {
                    known = true;
                    break;
                }
            if (!known)
                shape.faces[i] = omamake::recognizeSurface(pts, 1e-5, 1e-5);
        }
    return true;
}

QVariantMap Document::exactShapeMap(const omamake::ExactShape &shape) {
    static const char *surfaceKinds[] = {"plane", "cylinder", "cone", "sphere", "torus", "other", "extrusion", "revolution", "helical", "spline"};
    static const char *curveKinds[] = {"line", "circle", "other", "ellipse", "helix", "spline"};
    const auto xyz = [](const double *v) { return QVariantList{v[0], v[1], v[2]}; };
    QVariantList faces, edges;
    for (const omamake::ExactSurface &s : shape.faces)
        faces << QVariantMap{{QStringLiteral("kind"), QString::fromLatin1(surfaceKinds[s.kind])}, {QStringLiteral("c"), xyz(s.c)},
                             {QStringLiteral("d"), xyz(s.d)}, {QStringLiteral("r"), s.r}, {QStringLiteral("R"), s.R},
                             {QStringLiteral("half"), s.half}, {QStringLiteral("lead"), s.lead}, {QStringLiteral("hand"), s.hand},
                             {QStringLiteral("prof"), [&] {
                                  QVariantList l;
                                  for (const auto &p : s.prof)
                                      l << QVariant(QVariantList{p[0], p[1]});
                                  return l;
                              }()},
                             {QStringLiteral("pts"), [&] {
                                  QVariantList l;
                                  for (const auto &p : s.pts)
                                      l << QVariant(QVariantList{p[0], p[1], p[2], p[3], p[4], p[5]});
                                  return l;
                              }()}};
    for (const omamake::ExactCurve &e : shape.edges)
        edges << QVariantMap{{QStringLiteral("kind"), QString::fromLatin1(curveKinds[e.kind])}, {QStringLiteral("c"), xyz(e.c)},
                             {QStringLiteral("d"), xyz(e.d)}, {QStringLiteral("r"), e.r}, {QStringLiteral("a"), xyz(e.a)},
                             {QStringLiteral("b"), xyz(e.b)}, {QStringLiteral("closed"), e.closed}, {QStringLiteral("R"), e.R},
                             {QStringLiteral("m"), xyz(e.m)}, {QStringLiteral("lead"), e.lead}, {QStringLiteral("hand"), e.hand},
                             {QStringLiteral("f"), QVariantList{e.faces[0], e.faces[1]}}, {QStringLiteral("v"), QVariantList{e.corners[0], e.corners[1]}},
                             {QStringLiteral("pts"), [&] {
                                  QVariantList l;
                                  for (const auto &p : e.pts)
                                      l << QVariant(xyz(p.data()));
                                  return l;
                              }()}};
    QVariantList corners;
    for (const auto &p : shape.corners)
        corners << QVariant(xyz(p.data()));
    return {{QStringLiteral("faces"), faces}, {QStringLiteral("edges"), edges}, {QStringLiteral("corners"), corners}};
}

// A thread's stretch about its axis (owner, 2026-12-04), from its settings and the round face's axis as it was
// ("site"): along the axis from its start (its mouth when a bore, countersink or end chamfer reaches there) to its end
// (to 0: the whole length, as the engines read it) and past it by its runout groove, head bevel or end chamfer; out
// from its root (less a runout groove's depth and an end chamfer) to its widest part (thread, bore, bevel, chamfer).
// threadTagsOf finds a thread's faces within it, and changing a thread later puts back what was there before in it.
bool Document::threadSpanOf(const QVariantMap &set, const QVariantMap &site, ThreadSpan &t) {
    const QVariantList p = site.value(QStringLiteral("p")).toList(), d = site.value(QStringLiteral("d")).toList();
    if (p.size() != 3 || d.size() != 3)
        return false;
    for (int i = 0; i < 3; ++i)
        t.p[i] = p[i].toDouble(), t.d[i] = d[i].toDouble();
    const double pitch = set.value(QStringLiteral("pitch")).toDouble();
    const int starts = std::max(1, set.value(QStringLiteral("starts"), 1).toInt());
    t.lead = pitch * starts;
    t.left = set.value(QStringLiteral("left")).toBool();
    t.internal = site.value(QStringLiteral("internal")).toBool();
    const double from = set.value(QStringLiteral("from")).toDouble(), to = set.value(QStringLiteral("to")).toDouble();
    const double boreR = set.value(QStringLiteral("boreRadius")).toDouble(), boreTopR = set.value(QStringLiteral("boreTopRadius")).toDouble();
    const double clearR = set.value(QStringLiteral("clearRadius")).toDouble();
    const bool chamfer = set.value(QStringLiteral("chamfer")).toBool() || set.value(QStringLiteral("ends")).toBool();
    const double past = std::max({set.value(QStringLiteral("runoutWidth")).toDouble(), set.value(QStringLiteral("joinSize")).toDouble(),
                                  set.value(QStringLiteral("chamferSize")).toDouble(), 0.0});
    double xLo = INFINITY, xHi = 0;
    for (const QVariant &v : set.value(QStringLiteral("profile")).toList()) {
        const QVariantList xy = v.toList();
        if (xy.size() == 2)
            xLo = std::min(xLo, xy[0].toDouble()), xHi = std::max(xHi, xy[0].toDouble());
    }
    const double r = site.value(QStringLiteral("r")).toDouble();
    t.r = r;
    t.length = site.value(QStringLiteral("length")).toDouble();
    const double end = to > 0 ? std::min(t.length, to) : t.length;
    t.zLo = boreR > 0 || chamfer ? 0.0 : from;
    // Past a closed end (a shoulder) the thread cuts nothing: the stretch stops there, not in the body beyond.
    t.openStart = site.value(QStringLiteral("openStart"), true).toBool();
    t.openEnd = site.value(QStringLiteral("openEnd"), true).toBool();
    t.zHi = t.openEnd ? end + past : std::min(end + past, t.length);
    const double radiusTo = set.value(QStringLiteral("radiusTo")).toDouble();
    t.rLo = std::min({xLo, r, radiusTo > 0 ? radiusTo : r}) - set.value(QStringLiteral("runoutDepth")).toDouble();
    // The join and end chamfer run from the thread's own outside where it stands proud of the face (a pipe thread on
    // a smaller shaft, 2026-12-04: its foot's join reached 5.883 mm on a 5 mm shaft, past a stretch read from 5).
    const double outer = std::max(r, radiusTo);
    t.rHi = std::max({xHi, outer, boreR, boreTopR, clearR, outer + set.value(QStringLiteral("joinSize")).toDouble()});
    if (chamfer) {   // a 45 degree end chamfer `chamferSize` along: that far in from a shaft, out from a hole
        const double cs = set.value(QStringLiteral("chamferSize")).toDouble();
        t.rLo = std::min(t.rLo, std::min(r, radiusTo > 0 ? radiusTo : r) - cs), t.rHi = std::max(t.rHi, outer + cs);
    }
    return true;
}

int Document::threadBefore(int step, int set, int face, QString &why) const {
    if (step < 0 || step >= int(m_actions.size())) {
        why = QStringLiteral("The step that made this thread isn't there any more.");
        return 0;
    }
    const QJsonObject act = m_actions[step].toObject();
    const QJsonArray sets = act.value(QStringLiteral("spec")).toObject().value(QStringLiteral("sets")).toArray();
    if (set < 0 || set >= sets.size()) {
        why = QStringLiteral("The step that made this thread has changed.");
        return 0;
    }
    const QJsonObject s = sets[set].toObject();
    const QJsonArray faces = s.value(QStringLiteral("faces")).toArray(), edits = s.value(QStringLiteral("edits")).toArray();
    if (face < 0 || face >= faces.size() + edits.size()) {
        why = QStringLiteral("The step that made this thread has changed.");
        return 0;
    }
    const bool changed = face >= faces.size();   // made by an earlier change of a thread: its plain body before it
    const int named = (changed ? edits[face - faces.size()] : faces[face]).toObject().value(QStringLiteral("body")).toInt();
    int id = named;
    if (changed) {
        id = 0;
        for (const QJsonValue &v : act.value(QStringLiteral("plains")).toArray())
            if (v.toArray()[0].toInt() == named)
                id = v.toArray()[1].toInt();
    }
    // Made (or made again) here: its solids kept with its step (m_extrudeKeep).
    const auto kept = m_extrudeKeep.find(act.value(QStringLiteral("token")).toInt(-1));
    if (id && act.contains(QStringLiteral("token")) && kept != m_extrudeKeep.end())
        for (const auto &[was, now] : kept->second)
            if (was == id)
                return id;
    // From the opened file: the design as it was before that step, from the background rebuild.
    if (!changed) {
        if (const Built *b = builtAt(step)) {
            const auto r = b->records.find(named);
            if (r != b->records.end())
                return r->second;
        }
        why = m_builtTo < step ? QStringLiteral("The design's history is still being got ready; try again in a moment.")
                               : QStringLiteral("The design as it was before this thread can't be had.");
        return 0;
    }
    why = QStringLiteral("This thread was changed before this file was opened; change it from its Timeline step instead.");
    return 0;
}

// Whether the body is still as the thread's step left it, the one thread that step made on it (no later step has made
// a new solid of it): its step's kept
// solids in this session, else the background rebuild of the design just after that step.
// A thread Fit built again, as the Thread tool's own set and site (2026-12-06, owner: clicking any part of it opens
// the Thread tool on it, its size, chamfer, run-out and countersink as found). The site runs in from its tip or mouth.
bool Document::fitThreadSet(const QVariantMap &rec, QVariantMap &set, QVariantMap &site) {
    if (!rec.value(QStringLiteral("rebuilt")).toBool())
        return false;
    const bool hole = rec.value(QStringLiteral("internal")).toBool();
    const int starts = std::max(1, rec.value(QStringLiteral("starts"), 1).toInt());
    const double wall = rec.value(QStringLiteral("wall")).toDouble(), teeth = rec.value(QStringLiteral("teeth")).toDouble();
    const double sinkR = rec.value(QStringLiteral("sinkRadius")).toDouble(), slope = rec.value(QStringLiteral("sinkSlope")).toDouble();
    set = QVariantMap{{QStringLiteral("key"), QString()}, {QStringLiteral("name"), QString()},
                      {QStringLiteral("pitch"), rec.value(QStringLiteral("lead")).toDouble() / starts}, {QStringLiteral("starts"), starts},
                      {QStringLiteral("left"), rec.value(QStringLiteral("left")).toBool()},
                      {QStringLiteral("from"), rec.value(QStringLiteral("from")).toDouble()}, {QStringLiteral("to"), rec.value(QStringLiteral("to")).toDouble()},
                      {QStringLiteral("anchor"), rec.value(QStringLiteral("anchor"))},
                      {QStringLiteral("profile"), QVariantList{QVariantList{std::min(wall, teeth), 0.0}, QVariantList{std::max(wall, teeth), 0.0}}},
                      {QStringLiteral("printing"), false},
                      // What Fit measured, for the Thread tool to find the closest standard (Threads.closestTo).
                      {QStringLiteral("measured"), QVariantMap{{QStringLiteral("major"), rec.value(QStringLiteral("major"))},
                                                               {QStringLiteral("minor"), rec.value(QStringLiteral("minor"))},
                                                               {QStringLiteral("lead"), rec.value(QStringLiteral("lead"))},
                                                               {QStringLiteral("starts"), starts}, {QStringLiteral("taper"), rec.value(QStringLiteral("taper"))},
                                                               {QStringLiteral("internal"), hole}}}};
    if (!hole) {
        set.insert(QStringLiteral("ends"), true);
        for (const char *k : {"chamfer", "chamferSize", "headJoin", "joinSize", "runoutDepth", "runoutWidth"})
            set.insert(QString::fromLatin1(k), rec.value(QString::fromLatin1(k)));
    } else {
        // Its countersink: the Thread tool's head at the mouth, its angle the cone's included angle, down to its
        // clearance bore (a relief wider than the hole, 2026-12-08) or the hole; that bore on down to the thread.
        const double clear = rec.value(QStringLiteral("clearRadius")).toDouble();
        const double bottom = clear > wall ? clear : wall;
        if (sinkR > bottom && slope > 0) {
            set.insert(QStringLiteral("head"), QStringLiteral("csink"));
            set.insert(QStringLiteral("headDia"), 2 * sinkR);
            set.insert(QStringLiteral("headAngle"), 2 * std::atan(1 / slope) * 180 / M_PI);
            set.insert(QStringLiteral("headTo"), (sinkR - bottom) * slope);
            set.insert(QStringLiteral("boreRadius"), bottom);
            set.insert(QStringLiteral("boreTopRadius"), sinkR);
            if (clear > wall)
                set.insert(QStringLiteral("clearRadius"), clear);
        } else if (clear > wall) {
            set.insert(QStringLiteral("boreRadius"), clear);   // the Thread tool's clearance bore, no head
        }
    }
    site = QVariantMap{{QStringLiteral("p"), rec.value(QStringLiteral("at"))}, {QStringLiteral("d"), rec.value(QStringLiteral("along"))},
                       {QStringLiteral("r"), wall}, {QStringLiteral("length"), rec.value(QStringLiteral("length"))},
                       {QStringLiteral("internal"), hole}, {QStringLiteral("openStart"), true},
                       {QStringLiteral("openEnd"), hole && !rec.value(QStringLiteral("blind")).toBool()}};
    return true;
}

// The Thread tool's own tooth for a thread Fit measured (owner, 2026-12-09: "Tool tooth, measured size"): the very
// Threads.js the tool runs, its measuredThread (the closest standard's form and pitch at the measured major and minor)
// and cutFor (the tool's profile at basic size). Run here, on the calling thread, by an engine of its own (Fit cuts on a
// worker thread; the window's engine is the main thread's). False, with why in full, if it couldn't be made.
static bool toolToothFor(const QVariantMap &measured, bool shaft, QVariantMap &cut, QString &why) {
    const QString dir = qEnvironmentVariable("OMAMAKE_QML_DIR");
    QFile file((dir.isEmpty() ? QStringLiteral(OMAMAKE_SOURCE_QML_DIR) : dir) + QStringLiteral("/Threads.js"));
    if (!file.open(QIODevice::ReadOnly)) {
        why = QStringLiteral("the thread catalogue %1 couldn't be read: %2").arg(file.fileName(), file.errorString());
        return false;
    }
    QString source = QString::fromUtf8(file.readAll());
    source.replace(QStringLiteral(".pragma library"), QString());   // QML's library mark, not JavaScript
    QJSEngine js;
    // The catalogue and the tool's functions, then one call; its last value comes back.
    const QJSValue run = js.evaluate(source + QStringLiteral("\n;(function (m, shaft) { const t = measuredThread(m, shaft);"
                                                              " if (!t) return null; const c = cutFor(t, shaft, 0, \"\");"
                                                              " c.key = t.key; c.closest = t.closest; c.major = t.major; c.minor = shaft ? t.shaftMinor : t.holeMinor;"
                                                              " c.angle = t.angle; const n = closestTo(m); c.custom = !!n.custom; c.why = n.why || \"\"; return c })"), file.fileName());
    if (run.isError() || !run.isCallable()) {
        why = QStringLiteral("the thread catalogue didn't load: %1 (line %2)").arg(run.toString(), run.property(QStringLiteral("lineNumber")).toString());
        return false;
    }
    const QJSValue got = run.call({js.toScriptValue(measured), QJSValue(shaft)});
    if (got.isError()) {
        why = QStringLiteral("the Thread tool's tooth couldn't be worked out: %1").arg(got.toString());
        return false;
    }
    if (got.isNull() || !got.isObject()) {
        why = QStringLiteral("nothing in the catalogue is near what was measured, or it is tapered");
        return false;
    }
    cut = got.toVariant().toMap();
    return true;
}

QVariantMap Document::fitThreadRecord(int step, int which) const {
    if (step < 0 || step >= int(m_actions.size()))
        return {};
    const QJsonObject act = m_actions[step].toObject();
    if (act.value(QStringLiteral("type")).toString() != QLatin1String("fit_surfaces"))
        return {};
    const QJsonArray list = act.value(QStringLiteral("threads")).toArray();
    return which >= 0 && which < list.size() ? list[which].toObject().toVariantMap() : QVariantMap{};
}

omamake::BodyId Document::fitPlain(omamake::BodyId now, const QVariantMap &rec, std::string &why) const {
    // The thread back to the plain wall Fit cut it into, as plainAgain takes a Thread step's off: a prism a hair
    // wider than the thread and its countersink or foot bevel, past its open ends, cut out, and put back plain (the
    // prism less the air a plain hole or the space round a plain shaft has). No face of either touches the thread's
    // own (2026-12-06: the grooves filled in place, the fill's faces on the thread's own, ran the speaker mount's
    // join out of memory); the two share only the prism's flat sides.
    const QVariantList at = rec.value(QStringLiteral("at")).toList(), along = rec.value(QStringLiteral("along")).toList();
    if (at.size() != 3 || along.size() != 3) {
        why = "the thread's axis isn't recorded";
        return 0;
    }
    double p[3], a[3];
    for (int i = 0; i < 3; ++i)
        p[i] = at[i].toDouble(), a[i] = along[i].toDouble();
    const double al = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (double &v : a)
        v /= al;
    // A measured axis a hair off one of the model's own (the speaker mount's 1.9e-6 rad): on it exactly, so the plain
    // wall's ends lie in the part's own planes (2026-12-07: 1.5e-5 mm off at the mouth's edge, two sliver bands round the
    // mouth that couldn't be folded in). The prism reaches 0.05 mm past the thread, far beyond the 3e-5 mm this moves.
    if (std::max({std::abs(a[0]), std::abs(a[1]), std::abs(a[2])}) > 1 - 1e-9) {
        for (double &v : a)
            v = std::abs(v) > 0.5 ? (v > 0 ? 1 : -1) : 0;
    }
    double x[3] = {1, 0, 0};
    if (std::abs(a[0]) > 0.9)
        x[0] = 0, x[1] = 1;
    const double k = x[0] * a[0] + x[1] * a[1] + x[2] * a[2];
    for (int i = 0; i < 3; ++i)
        x[i] -= k * a[i];
    const double xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    for (double &v : x)
        v /= xl;
    const bool hole = rec.value(QStringLiteral("internal")).toBool(), blind = rec.value(QStringLiteral("blind")).toBool();
    // A hole's far end on a shoulder (2026-12-08): the hole goes on narrower past it, as the part has it; nothing past
    // the shoulder's plane changed (reaching past it, the air cut a ring 0.05 mm into the shoulder).
    const bool shoulder = hole && !blind && rec.value(QStringLiteral("shoulder")).toBool() ;
    const double L = rec.value(QStringLiteral("length")).toDouble(), R = rec.value(QStringLiteral("wall")).toDouble();
    const double T = rec.value(QStringLiteral("teeth")).toDouble();
    const double sinkR = rec.value(QStringLiteral("sinkRadius")).toDouble(), slope = rec.value(QStringLiteral("sinkSlope")).toDouble();
    const double m = 0.05;
    double reach = std::max(R, T);
    if (hole && sinkR > 0 && slope > 0)
        reach = std::max(reach, sinkR);
    if (!hole)
        reach = std::max(reach, R + std::max({rec.value(QStringLiteral("joinSize")).toDouble(), 0.0}));
    // A true cylinder round the axis, turned like the air below (2026-12-07: a 64-sided prism's flat sides each met the
    // thread's spline faces in OpenCascade's Boolean, 1.9 GB on its cores for the speaker mount's hole and the memory
    // guard stopped it in the owner's window; a cylinder never meets them: 0.4 s, 44 MB).
    const double rOut = reach + m;
    // Past each open end by m (air there); a blind hole's floor and a shaft's foot too, the solid beyond put back.
    const double lo = -m, hi = shoulder ? L : L + m;
    omamake::Placement half;
    for (int i = 0; i < 3; ++i)
        half.origin[i] = p[i], half.x[i] = x[i], half.y[i] = -a[i];
    // Drawn with y against the axis (heights negated): Lite turns a profile lying on (plane normal x axis)'s side
    // of the axis, x out to it, the Heavy engine either side.
    const auto turned = [&](std::vector<omamake::Point2> outline) {
        for (auto &q : outline)
            q.y = -q.y;
        std::reverse(outline.begin(), outline.end());   // still anticlockwise
        omamake::Profile prof;
        prof.loops.push_back(outline);
        return m_engine->revolveOn(prof, half, p, a, 0, 360);
    };
    const omamake::BodyId prism = turned({{0, lo}, {rOut, lo}, {rOut, hi}, {0, hi}});
    // The air within it, turned about the axis (x out from it, y along it, from the tip or mouth): a hole's bore
    // and countersink and the open space past its mouths; a shaft's space round it and past its tip.
    const double W = rOut + 1, below = lo - 1, above = hi + 1;
    std::vector<omamake::Point2> air;
    if (hole) {
        // The countersink filled too (owner, 2026-12-06: a 5/8 hole changed to 3/8 wants a smaller countersink): it is
        // the tool's head now (fitThreadSet), cut again as set.
        air = {{0, below}, {W, below}, {W, 0}, {R, 0}, {R, L}};
        if (shoulder)   // on past the shoulder inside the bore, where the piece doesn't reach: no end on the piece's own
            air.back() = {R, above}, air.push_back({0, above});   // (2026-12-09: both on its plane, Lite kept a skin)
        else if (!blind)
            air.push_back({W, L}), air.push_back({W, above}), air.push_back({0, above});
        else
            air.push_back({0, L});
    } else {
        air = {{0, below}, {W, below}, {W, L}, {R, L}, {R, 0}, {0, 0}};
    }
    const omamake::BodyId space = prism ? turned(air) : 0;
    if (!prism || !space) {
        if (prism)
            m_engine->release(prism);
        why = "the plain wall couldn't be made";
        return 0;
    }
    // The piece put back a little bigger than the hole cut for it (m / 2 out and past each end), so the two overlap in
    // the part's own material and no wall of one lies on a wall of the other (hammer test 2026-12-07: joined wall on
    // wall at rOut, Lite kept the seam as a face round the whole thread, and the new thread cut it into 99 more).
    // Past a mouth or tip the extra is air, cut off with the rest of the air (W reaches far beyond it).
    // At a shoulder only round the hole's own size (2026-12-09: ended on the shoulder's plane all across, it lay face to
    // face with the rest there and Lite kept the two as a skin across the hole): out from the bore it reaches m / 2 into
    // the shoulder's metal as everywhere else; inside the bore it stops on the plane, the narrower hole past it left as is.
    std::vector<omamake::Point2> big = {{0, lo - m / 2}, {rOut + m / 2, lo - m / 2}, {rOut + m / 2, hi + m / 2}};
    if (shoulder)
        big.push_back({R, hi + m / 2}), big.push_back({R, hi});
    big.push_back({0, shoulder ? hi : hi + m / 2});
    const omamake::BodyId bigger = turned(big);
    // Probes only (2026-12-09): each piece of the plain wall, as the engine saves it.
    const auto dumpPlain = [&](const char *what, omamake::BodyId b) {
        if (const char *dir = std::getenv("OMAMAKE_THREAD_DUMP"); dir && b) {
            QFile f(QString::fromLocal8Bit(dir) + QStringLiteral("/plain-%1.bin").arg(QString::fromLatin1(what)));
            const std::string bytes = m_engine->saveBody(b);
            if (f.open(QIODevice::WriteOnly))
                f.write(bytes.data(), qint64(bytes.size()));
        }
    };
    dumpPlain("now", now);
    dumpPlain("prism", prism);
    dumpPlain("space", space);
    dumpPlain("bigger", bigger);
    const omamake::BodyId plainPiece = bigger ? m_engine->combine(bigger, {space}, omamake::Combine::Cut) : 0;
    dumpPlain("piece", plainPiece);
    if (bigger)
        m_engine->release(bigger);
    m_engine->release(space);
    const omamake::BodyId outside = m_engine->combine(now, {prism}, omamake::Combine::Cut);
    m_engine->release(prism);
    if (!outside || !plainPiece) {
        for (const omamake::BodyId b : {outside, plainPiece})
            if (b)
                m_engine->release(b);
        why = "the thread couldn't be taken off";
        return 0;
    }
    dumpPlain("outside", outside);
    const omamake::BodyId plain = m_engine->combine(outside, {plainPiece}, omamake::Combine::Join);
    dumpPlain("plain", plain);
    m_engine->release(outside);
    m_engine->release(plainPiece);
    if (!plain)
        why = "the plain wall couldn't be put back";
    return plain;
}

static bool readThread(const QVariantMap &spec, std::map<int, std::vector<omamake::ThreadCut>> &out, int &faces, int &lost,
                       const std::function<bool(int)> &have, QString &why);

// Fit's threads cut (owner, 2026-12-08: the engines work identically except in how Lite draws): the engine's Fit leaves
// each thread's wall plain and says how to cut it; here each is cut as a Timeline edit cuts one (fitPlain: the plain
// wall on its exact axis; then the Thread tool on it), one route in both engines. Its groove as measured, a groove's
// middle through the measured point; its ends the Thread tool's (owner, 2026-12-06: "may be the Thread tool's").
omamake::BodyId Document::fitThreadsCut(omamake::BodyId plain, omamake::FitResult &result, std::string &why) const {
    omamake::BodyId now = plain;
    const auto drop = [&](omamake::BodyId b) {
        if (b && b != plain)
            m_engine->release(b);
    };
    int which = 0;
    for (omamake::FitThread &t : result.threads) {
        if (!t.rebuilt)
            continue;
        ++which;
        const auto t0 = std::chrono::steady_clock::now();
        const auto failed = [&](const std::string &what) {
            why = "Fit's thread " + std::to_string(which) + " couldn't be cut: " + what;
            std::fprintf(stderr, "fit: %s\n", why.c_str());
            drop(now);
            return omamake::BodyId(0);
        };
        const QVariantMap rec = fitThreadFields(t, 0);
        QVariantMap set, site;
        ThreadSpan span;
        if (!fitThreadSet(rec, set, site) || !threadSpanOf(set, site, span))
            return failed("its settings couldn't be read");
        std::string whyPlain;
        const omamake::BodyId on = fitPlain(now, rec, whyPlain);
        if (!on)
            return failed("its plain wall: " + whyPlain);
        drop(now);
        now = on;
        const int round = roundFaceAgain(on, span);
        omamake::ThreadSite s;
        if (round < 0 || !m_engine->threadSite(on, round, false, s))
            return failed("its plain wall's round face wasn't found");
        // Said in full (2026-12-09): the plain wall's axis, the one the thread is cut round, against the record's.
        std::fprintf(stderr, "fit: thread %d's wall axis (%.9f %.9f %.9f) along (%.12f %.12f %.12f), record's (%.9f %.9f %.9f) along (%.12f %.12f %.12f)\n",
                     which, s.axisPoint[0], s.axisPoint[1], s.axisPoint[2], s.axisDir[0], s.axisDir[1], s.axisDir[2],
                     span.p[0], span.p[1], span.p[2], span.d[0], span.d[1], span.d[2]);
        // The site run from the tip or mouth (`at`), as the record's sizes and the groove are measured.
        const bool fromEnd = s.axisDir[0] * t.along[0] + s.axisDir[1] * t.along[1] + s.axisDir[2] * t.along[2] < 0;
        QVariantList groove;
        for (const omamake::Point2 &q : t.profile)
            groove << QVariant(QVariantList{q.x, q.y});
        // The Thread tool's own tooth at the measured sizes (owner, 2026-12-09), its middle on the measured groove's;
        // the measured groove only if the catalogue has nothing near (said in full).
        QVariantMap tooth;
        QString whyTooth;
        double measuredLead = t.lead;
        const bool toolTooth = toolToothFor(set.value(QStringLiteral("measured")).toMap(), !t.internal, tooth, whyTooth);
        // A thread nothing in the catalogue matches (owner, 2026-12-09, capflexium: its wide, near-square groove came
        // back a 55 degree BSF V, the nearest standard by size and pitch): its own measured cross-section, crest to
        // root as the mesh had it, at its own measured pitch; whoever made it non-standard may need it to match
        // something. The Thread tool still opens it as Custom (and warns before an edit loses it).
        if (toolTooth && tooth.value(QStringLiteral("custom")).toBool() && groove.size() >= 3) {
            QStringList pts;
            for (const omamake::Point2 &q : t.profile)
                pts << QStringLiteral("(%1 %2)").arg(q.x, 0, 'f', 4).arg(q.y, 0, 'f', 4);
            std::fprintf(stderr, "fit: thread %d: no standard matches (%s): its measured tooth, pitch %.5f, %zu points %s\n",
                         which, qPrintable(tooth.value(QStringLiteral("why")).toString()), t.lead / std::max(1, t.starts),
                         t.profile.size(), qPrintable(pts.join(QLatin1Char(' '))));
        } else if (toolTooth) {
            groove = tooth.value(QStringLiteral("profile")).toList();
            for (const char *k : {"pitch", "radiusTo"})
                set.insert(QString::fromLatin1(k), tooth.value(QString::fromLatin1(k)));
            // The record is the thread as cut (its faces are told apart by it: on the measured 1.49921 lead, the
            // tool's 1.5 cut was "modified by another operation"); the measured lead stays in the log line below.
            measuredLead = t.lead;
            t.lead = tooth.value(QStringLiteral("pitch")).toDouble() * std::max(1, t.starts);
            std::fprintf(stderr, "fit: thread %d: the Thread tool's tooth, %s at the measured %.4f / %.4f mm, pitch %.5f (measured %.5f), %g deg\n",
                         which, qPrintable(tooth.value(QStringLiteral("closest")).toString()), tooth.value(QStringLiteral("major")).toDouble(),
                         tooth.value(QStringLiteral("minor")).toDouble(), tooth.value(QStringLiteral("pitch")).toDouble(),
                         measuredLead / std::max(1, t.starts), tooth.value(QStringLiteral("angle")).toDouble());
        } else {
            std::fprintf(stderr, "fit: thread %d: the Thread tool's tooth wasn't used (%s): cut with the measured groove\n", which, qPrintable(whyTooth));
        }
        if (groove.size() >= 3)
            set.insert(QStringLiteral("profile"), groove);
        set.insert(QStringLiteral("faces"), QVariantList{QVariantMap{{QStringLiteral("body"), int(on)}, {QStringLiteral("face"), round},
                                                                      {QStringLiteral("fromEnd"), fromEnd}}});
        std::map<int, std::vector<omamake::ThreadCut>> cuts;
        int faces = 0, lost = 0;
        QString whyRead;
        if (!readThread(QVariantMap{{QStringLiteral("sets"), QVariantList{set}}}, cuts, faces, lost, [](int) { return true; }, whyRead) || cuts.empty())
            return failed(whyRead.toStdString());
        omamake::ThreadCut c = cuts.begin()->second.front();
        c.anchored = groove.size() >= 3;
        for (int k = 0; k < 3; ++k)
            c.anchor[k] = t.anchor[k];
        c.reachEnd[0] = t.reachEnd[0], c.reachEnd[1] = t.reachEnd[1];
        // Its tooth's stops (owner, 2026-12-09: the full profile starting and ending round the hole or shaft where the
        // mesh's did), placed on the site as the cut reads it (run from the end when it is): how far along to the tooth's
        // middle there, how far round from the site's seam. The one nearer the site's start is its start's.
        if (t.toothStops > 0) {
            omamake::ThreadSite cs;
            if (!m_engine->threadSite(on, round, fromEnd, cs))
                return failed("its plain wall's round face wasn't read for its tooth's stops");
            double h[2] = {0, 0}, turn[2] = {0, 0};
            for (int k = 0; k < t.toothStops; ++k) {
                double along = 0, seamOut = 0, crossOut = 0;
                const double cx[3] = {cs.axisDir[1] * cs.seamDir[2] - cs.axisDir[2] * cs.seamDir[1],
                                      cs.axisDir[2] * cs.seamDir[0] - cs.axisDir[0] * cs.seamDir[2],
                                      cs.axisDir[0] * cs.seamDir[1] - cs.axisDir[1] * cs.seamDir[0]};
                for (int j = 0; j < 3; ++j) {
                    along += (t.stopAxis[k][j] - cs.axisPoint[j]) * cs.axisDir[j];
                    seamOut += t.stopOut[k][j] * cs.seamDir[j], crossOut += t.stopOut[k][j] * cx[j];
                }
                h[k] = along, turn[k] = std::atan2(crossOut, seamOut);
            }
            for (int k = 0; k < t.toothStops; ++k) {
                const int e = t.toothStops == 2 ? (h[k] <= h[1 - k] ? 0 : 1) : (h[k] < 0.5 * cs.length ? 0 : 1);
                c.stops[e] = true, c.stopAt[e] = h[k], c.stopTurn[e] = turn[k], c.stopFade[e] = t.stopFade[k];
                // Past it the groove's floor runs all round, a plain bore (shaft) at the root, right up to that end as
                // the mesh's did (2026-12-09, a tripod knob: stopped a quarter pitch short there, as the Thread tool
                // stops grooves, a ring of 17 mm3 was left at each end).
                c.reachEnd[e] = true;
                std::fprintf(stderr, "fit: thread %d: its tooth stops at its %s, %.6f along, %.6f rad round from the seam, tapering over %.6f rad "
                             "before it; its floor to that end\n", which, e == 0 ? "start" : "end", h[k], turn[k], t.stopFade[k]);
            }
        }
        std::string whyCut;
        const omamake::BodyId made = m_engine->thread(on, {c}, whyCut);
        if (!made)
            return failed(whyCut);
        drop(now);
        now = made;
        std::fprintf(stderr, "fit: thread %d cut by the Thread tool (%s, radius %.4f, pitch %.5f, from %.4f to %.4f, groove %zu points) in %.2f s\n",
                     which, t.internal ? "hole" : "shaft", t.wall, c.pitch, c.from, c.to, c.profile.size(),
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    }
    if (result.meshVolume > 0) {
        const double v = m_engine->volume(now);
        std::fprintf(stderr, "fit: volume check: mesh %.4f mm3, fitted %.4f mm3\n", result.meshVolume, v);
        if (!omamake::fitVolumeHolds(result.meshVolume, v, why)) {
            std::fprintf(stderr, "fit: refused: %s\n", why.c_str());
            drop(now);
            return 0;
        }
    }
    return now;
}

bool Document::threadUntouched(int step, int set, int face, int now) const {
    if (step < 0 || step >= int(m_actions.size()) || !now)
        return false;
    const QJsonObject act = m_actions[step].toObject();
    // Only one thread its step made on that body: the body before the step has none of its other threads either.
    std::vector<int> bodies;
    int mine = -1;
    const QJsonArray sets = act.value(QStringLiteral("spec")).toObject().value(QStringLiteral("sets")).toArray();
    for (int i = 0; i < sets.size(); ++i) {
        const QJsonObject one = sets[i].toObject();
        QJsonArray all = one.value(QStringLiteral("faces")).toArray();
        for (const QJsonValue &e : one.value(QStringLiteral("edits")).toArray())
            all.append(e);
        for (int j = 0; j < all.size(); ++j) {
            bodies.push_back(all[j].toObject().value(QStringLiteral("body")).toInt());
            if (i == set && j == face)
                mine = bodies.back();
        }
    }
    if (mine < 0 || std::count(bodies.begin(), bodies.end(), mine) != 1)
        return false;
    const auto kept = m_extrudeKeep.find(act.value(QStringLiteral("token")).toInt(-1));
    if (act.contains(QStringLiteral("token")) && kept != m_extrudeKeep.end())
        for (const auto &[was, became] : kept->second)
            if (became == now)
                return true;
    if (const Built *b = builtAt(step + 1))
        for (const auto &[named, id] : b->records)
            if (id == now)
                return true;
    return false;
}

omamake::BodyId Document::plainAgain(omamake::BodyId now, omamake::BodyId before, const ThreadSpan &span, bool untouched,
                                     std::string &why) const {
    // Nothing done to the body since the thread, the one thread its step made on it: the body as it was before it,
    // face for face, in both engines, with no Booleans.
    if (untouched)
        return m_engine->translate(before, 0, 0, 0);   // a body of its own (the caller lets it go)
    // Changed since (the step's other threads on it, later steps elsewhere): the thread's stretch, 0.05 mm past it each
    // way (the margin threadTagsOf finds the thread's faces with), cut out of the body as it is now and filled from the
    // body before the thread.
    const double m = 0.05;
    double a[3] = {span.d[0], span.d[1], span.d[2]};
    const double l = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (double &v : a)
        v /= l;
    double x[3] = {1, 0, 0};
    if (std::abs(a[0]) > 0.9)
        x[0] = 0, x[1] = 1;
    const double k = x[0] * a[0] + x[1] * a[1] + x[2] * a[2];
    for (int i = 0; i < 3; ++i)
        x[i] -= k * a[i];
    const double xl = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    for (double &v : x)
        v /= xl;
    const double y[3] = {a[1] * x[2] - a[2] * x[1], a[2] * x[0] - a[0] * x[2], a[0] * x[1] - a[1] * x[0]};
    // One prism for both: cut out of the body as it is now, and the body before the thread put back in its place.
    // Flat sides (64, drawn round the circle, a hair outside it): the faces the two share are then the very same,
    // and neither engine moves them (Lite's true-curve cuts re-drew a round's facets on one side only, leaving a
    // 0.15 mm2 sliver round a shaft's foot; two rounds 0.05 mm apart left flaps on a shoulder's plane).
    constexpr int kSides = 64;
    const double rOut = (span.rHi + m) / std::cos(M_PI / kSides);
    omamake::Placement place;
    for (int i = 0; i < 3; ++i)
        place.origin[i] = span.p[i] + (span.zLo - m) * a[i], place.x[i] = x[i], place.y[i] = y[i];
    omamake::Profile prof;
    prof.loops.emplace_back();
    for (int j = 0; j < kSides; ++j)
        prof.loops.back().push_back({rOut * std::cos(2 * M_PI * j / kSides), rOut * std::sin(2 * M_PI * j / kSides)});
    const omamake::BodyId ring = m_engine->extrudeOn(prof, place, 0, span.zHi - span.zLo + 2 * m, 0);
    if (!ring) {
        why = "the thread's stretch couldn't be made";
        return 0;
    }
    const omamake::BodyId outside = m_engine->combine(now, ring, omamake::Combine::Cut);
    const omamake::BodyId inside = m_engine->combine(before, ring, omamake::Combine::Intersect);
    m_engine->release(ring);
    if (!outside) {
        if (inside)
            m_engine->release(inside);
        why = "the thread couldn't be taken off";
        return 0;
    }
    if (!inside)   // nothing there before (a hole's ring all air): the body with the thread cut away is it
        return outside;
    const omamake::BodyId plain = m_engine->combine(outside, inside, omamake::Combine::Join);
    m_engine->release(outside);
    m_engine->release(inside);
    if (!plain)
        why = "what was there before the thread couldn't be put back";
    return plain;
}

int Document::roundFaceAgain(omamake::BodyId body, const ThreadSpan &span) const {
    const omamake::Mesh mesh = m_engine->mesh(body);
    double a[3] = {span.d[0], span.d[1], span.d[2]};
    const double l = std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    for (double &v : a)
        v /= l;
    // Only the faces drawn wholly at the round's radius about its axis asked (2026-12-07: a Thingiverse tripod ring of
    // 4864 faces, each asked the engine in turn at 37 ms, took 6 minutes to open its thread for changing). Drawn
    // corners lie on the true surface (to the drawing's float precision, 1e-5 mm at this size): 0.01 mm is generous.
    std::vector<char> round(mesh.faceCount, 1);
    for (std::size_t t = 0; t < mesh.triangleFace.size() && 3 * t + 2 < mesh.indices.size(); ++t) {
        char &ok = round[mesh.triangleFace[t]];
        for (int c = 0; c < 3 && ok; ++c) {
            const std::uint32_t v = mesh.indices[3 * t + std::size_t(c)];
            const double w[3] = {mesh.positions[3 * v] - span.p[0], mesh.positions[3 * v + 1] - span.p[1], mesh.positions[3 * v + 2] - span.p[2]};
            const double h = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
            ok = std::abs(std::hypot(w[0] - h * a[0], w[1] - h * a[1], w[2] - h * a[2]) - span.r) < 0.01;
        }
    }
    int best = -1;
    for (int f = 0; f < int(mesh.faceCount); ++f) {
        omamake::ThreadSite s;
        if (!round[std::size_t(f)])
            continue;
        if (!m_engine->threadSite(body, f, false, s) || s.internal != span.internal || std::abs(s.radius - span.r) > 1e-6)
            continue;
        const double w[3] = {s.axisPoint[0] - span.p[0], s.axisPoint[1] - span.p[1], s.axisPoint[2] - span.p[2]};
        const double h = w[0] * a[0] + w[1] * a[1] + w[2] * a[2];
        const double off = std::hypot(w[0] - h * a[0], w[1] - h * a[1], w[2] - h * a[2]);
        const double along = std::abs(s.axisDir[0] * a[0] + s.axisDir[1] * a[1] + s.axisDir[2] * a[2]);
        if (off <= 1e-6 && along > 1 - 1e-9)
            best = f;
    }
    return best;
}

QVariantMap Document::threadEditBegin(int body, int face) {
    threadEditEnd();
    const auto no = [](const QString &why, bool modified = false) {
        return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}, {QStringLiteral("modified"), modified}};
    };
    if (m_working || m_importing)
        return no(QStringLiteral("Still working on the last one."));
    const QVariantMap tags = threadTagsOf(body, face);
    const QVariantList faces = tags.value(QStringLiteral("faces")).toList();
    const int k = face >= 0 && face < faces.size() ? faces[face].toInt() : -1;
    if (k < 0)
        return no(QStringLiteral("That face isn't a whole round hole or shaft."));
    const QVariantMap info = tags.value(QStringLiteral("threads")).toList()[k].toMap();
    // Changed by a later step (owner, 2026-12-04): said, and where to change it instead.
    if (info.value(QStringLiteral("modified")).toBool())
        return no(QStringLiteral("This thread has been modified by another operation. Move the Timeline's marker to before that operation, "
                                 "then use Thread there to change it."), true);
    ThreadSpan span;
    threadSpanOf(info.value(QStringLiteral("settings")).toMap(), info.value(QStringLiteral("site")).toMap(), span);
    const int step = info.value(QStringLiteral("step")).toInt(), set = info.value(QStringLiteral("set")).toInt(),
              which = info.value(QStringLiteral("face")).toInt();
    const bool fitted = info.value(QStringLiteral("fit")).toBool();   // built by Fit: filled back to its plain wall
    const QVariantMap rec = fitted ? fitThreadRecord(step, set) : QVariantMap{};
    QString why;
    const int before = fitted ? 0 : threadBefore(step, set, which, why);
    if (!fitted && !before)
        return no(why);
    std::string whyNot;
    omamake::BodyId plain = 0;
    int round = -1;
    bool fromEnd = info.value(QStringLiteral("fromEnd")).toBool();
    const bool untouched = !fitted && threadUntouched(step, set, which, body);
    offUiThread(QStringLiteral("Taking the thread off"), [&] {
        const omamake::HeavyScope heavy;
        plain = fitted ? fitPlain(omamake::BodyId(body), rec, whyNot)
                       : plainAgain(omamake::BodyId(body), omamake::BodyId(before), span, untouched, whyNot);
        if (plain)
            round = roundFaceAgain(plain, span);
        // Fit's: its Start at its tip or mouth, whichever end the face's own reading starts from.
        omamake::ThreadSite s;
        if (fitted && round >= 0 && m_engine->threadSite(plain, round, false, s)) {
            const double w[3] = {s.axisPoint[0] - span.p[0], s.axisPoint[1] - span.p[1], s.axisPoint[2] - span.p[2]};
            const double dl = std::sqrt(span.d[0] * span.d[0] + span.d[1] * span.d[1] + span.d[2] * span.d[2]);
            fromEnd = (w[0] * span.d[0] + w[1] * span.d[1] + w[2] * span.d[2]) / dl > 0.5 * span.length;
        }
    });
    if (!plain || round < 0) {
        if (plain)
            m_engine->release(plain);
        return no(plain ? QStringLiteral("With the thread taken off, its round face can't be found.")
                        : QStringLiteral("The thread can't be taken off: %1.").arg(QString::fromStdString(whyNot)));
    }
    m_meshCache[int(plain)] = m_engine->mesh(plain);
    swapBody(body, plain, true);
    // Shown, its slivers folded away (dropSlivers): faces numbered anew, the round one found again (2026-12-06: the
    // speaker mount lost 22 slivers, the preview and the tool's pick pointed at another face).
    {
        const int again = roundFaceAgain(plain, span);
        if (again >= 0)
            round = again;
    }
    m_threadEdit.body = body;
    m_threadEdit.plain = int(plain);
    m_threadEdit.round = round;
    m_threadEdit.key = QStringLiteral("%1:%2:%3:%4").arg(body).arg(step).arg(set).arg(which);
    refreshMesh();
    emit changed();
    emit structureChanged();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("body"), int(plain)}, {QStringLiteral("face"), round},
            {QStringLiteral("global"), globalPart(QStringLiteral("face"), QVariantMap{{QStringLiteral("body"), int(plain)}, {QStringLiteral("face"), round}})},
            {QStringLiteral("settings"), info.value(QStringLiteral("settings"))}, {QStringLiteral("site"), info.value(QStringLiteral("site"))},
            {QStringLiteral("fromEnd"), fromEnd}, {QStringLiteral("fit"), fitted},
            {QStringLiteral("edit"), QVariantMap{{QStringLiteral("body"), body}, {QStringLiteral("step"), step}, {QStringLiteral("set"), set},
                                                 {QStringLiteral("face"), which}}}};
}

// The thread already taken off for the tool: kept for a Done, or the one shown while it's being changed (2026-12-06:
// each preview took it off again, a new solid every time and none let go; the speaker mount's preview hit the memory
// guard in the owner's window).
int Document::plainFor(const QString &key) const {
    const auto made = m_plainMade.find(key);
    if (made != m_plainMade.end())
        return made->second;
    return m_threadEdit.plain && m_threadEdit.key == key ? m_threadEdit.plain : 0;
}

void Document::threadEditEnd(bool keep) {
    if (!m_threadEdit.plain)
        return;
    const int body = m_threadEdit.body, plain = m_threadEdit.plain;
    swapBody(plain, omamake::BodyId(body), true);
    if (keep)   // Done: made from it, not taken off again
        m_plainMade[m_threadEdit.key] = plain;
    else
        releaseBody(omamake::BodyId(plain));
    m_threadEdit = {};
    refreshMesh();
    emit changed();
    emit structureChanged();
}

// Which thread each face of a body is part of (owner, 2026-12-04: a thread known as a thread in both engines, so
// clicking its crest, root, flank, end chamfer or runout groove can pick it up to change). Worked out the same way in
// both engines, from each Thread step's record: a face is a thread's when it lies wholly within the thread's stretch
// of the axis and its span out from it (its drawn corners, within 0.05 mm) and its true surface turns about that axis
// (every true normal square to the turn: a cylinder, cone, torus or turned curve on the axis, a flat square to it) or
// screws along it with the thread's lead (a flank). The stretch: from its start
// (its mouth, when a bore, countersink or chamfer reaches there) to its end and past it by its runout groove, head
// bevel or end chamfer, out from its root to its widest part (thread, bore or bevel). A face running on past that
// (the plain shaft beyond, the body's top) is not the thread's. Only steps before the Timeline's marker count.
QVariantList Document::edgeFaces(int body, int edge) const {
    QVariantList out;
    if (!m_bodies.count(body) || edge < 0)
        return out;
    const auto cached = m_meshCache.find(body);
    const int faces = cached != m_meshCache.end() ? int(cached->second.get().faceCount) : 0;
    for (int f = 0; f < faces; ++f) {
        const std::vector<int> around = m_engine->faceEdges(omamake::BodyId(body), f);
        if (std::find(around.begin(), around.end(), edge) != around.end())
            out << f;
    }
    return out;
}

QVariantMap Document::threadTagsOf(int body, int only) const {
    if (!m_bodies.count(body))
        return {};
    const std::shared_ptr<const omamake::Mesh> held = sharedBodyMesh(body);
    const omamake::Mesh *mesh = held.get();
    if (!mesh || mesh->triangleFace.empty())
        return {};
    struct Thread : ThreadSpan {
        QVariantMap info;
        struct Stop {
            double at[3], out[3], fade;
            bool anyTurn;          // the Thread tool's (by height alone): its angle not kept
        };
        std::vector<Stop> stops;   // where its tooth stops: a Fit thread's record's "stops", the Thread tool's Taper
    };
    std::vector<Thread> threads;
    // A thread changed later with Thread (an edit set names it): the later one's faces, not its.
    std::set<std::array<int, 3>> replaced;
    for (int a = 0; a < int(m_actions.size()); ++a) {
        const QJsonObject act = m_actions[a].toObject();
        if (act.value(QStringLiteral("type")).toString() == QLatin1String("thread"))
            for (const QJsonValue &sv : act.value(QStringLiteral("spec")).toObject().value(QStringLiteral("sets")).toArray())
                for (const QJsonValue &ev : sv.toObject().value(QStringLiteral("edits")).toArray()) {
                    const QJsonObject e = ev.toObject();
                    replaced.insert({e.value(QStringLiteral("step")).toInt(), e.value(QStringLiteral("set")).toInt(), e.value(QStringLiteral("face")).toInt()});
                }
    }
    for (int a = 0; a < int(m_actions.size()); ++a) {
        const QJsonObject act = m_actions[a].toObject();
        if (act.value(QStringLiteral("type")).toString() != QLatin1String("thread"))
            continue;
        const QVariantList sets = act.value(QStringLiteral("spec")).toObject().value(QStringLiteral("sets")).toArray().toVariantList();
        for (int k = 0; k < sets.size(); ++k) {
            const QVariantMap set = sets[k].toMap();
            // Its threads: those made on round faces, then those that changed an earlier thread (numbered after them).
            const QVariantList faces = set.value(QStringLiteral("faces")).toList() + set.value(QStringLiteral("edits")).toList();
            for (int j = 0; j < faces.size(); ++j) {
                if (replaced.count({a, k, j}))
                    continue;
                Thread t;
                if (!threadSpanOf(set, faces[j].toMap().value(QStringLiteral("site")).toMap(), t))
                    continue;   // made before threads kept their axis
                t.info = QVariantMap{{QStringLiteral("step"), a}, {QStringLiteral("set"), k}, {QStringLiteral("face"), j},
                                     {QStringLiteral("name"), set.value(QStringLiteral("name"))}, {QStringLiteral("settings"), set},
                                     {QStringLiteral("site"), faces[j].toMap().value(QStringLiteral("site"))},
                                     {QStringLiteral("fromEnd"), faces[j].toMap().value(QStringLiteral("fromEnd"))}};
                // Its Taper (readThread's rule): the tooth's point at Start, its angle wherever the helix is.
                if (const double taper = set.value(QStringLiteral("toothTaper")).toDouble(), from = set.value(QStringLiteral("from")).toDouble();
                    taper > 0 && from > 1e-7 && t.internal) {
                    Thread::Stop st{};
                    double dl = std::sqrt(t.d[0] * t.d[0] + t.d[1] * t.d[1] + t.d[2] * t.d[2]);
                    for (int i = 0; i < 3; ++i)
                        st.at[i] = t.p[i] + from * t.d[i] / dl, st.out[i] = 0;
                    st.fade = taper * M_PI / 180, st.anyTurn = true;
                    t.stops.push_back(st);
                }
                threads.push_back(t);
            }
        }
    }
    // The threads Fit built again (2026-12-06): each its own "set" of its Fit step, as the Thread tool would make it.
    for (int a = 0; a < int(m_actions.size()); ++a) {
        const QJsonObject act = m_actions[a].toObject();
        if (act.value(QStringLiteral("type")).toString() != QLatin1String("fit_surfaces"))
            continue;
        const QJsonArray list = act.value(QStringLiteral("threads")).toArray();
        for (int k = 0; k < list.size(); ++k) {
            QVariantMap set, site;
            if (replaced.count({a, k, 0}) || !fitThreadSet(list[k].toObject().toVariantMap(), set, site))
                continue;
            Thread t;
            if (!threadSpanOf(set, site, t))
                continue;
            t.info = QVariantMap{{QStringLiteral("step"), a}, {QStringLiteral("set"), k}, {QStringLiteral("face"), 0},
                                 {QStringLiteral("name"), set.value(QStringLiteral("name"))}, {QStringLiteral("settings"), set},
                                 {QStringLiteral("site"), site}, {QStringLiteral("fromEnd"), false}, {QStringLiteral("fit"), true}};
            for (const QJsonValue &sv : list[k].toObject().value(QStringLiteral("stops")).toArray()) {
                const QJsonObject so = sv.toObject();
                const QJsonArray at = so.value(QStringLiteral("at")).toArray(), out = so.value(QStringLiteral("out")).toArray();
                if (at.size() != 3 || out.size() != 3)
                    continue;
                Thread::Stop st{};
                for (int j = 0; j < 3; ++j)
                    st.at[j] = at[j].toDouble(), st.out[j] = out[j].toDouble();
                st.fade = so.value(QStringLiteral("fade")).toDouble();
                st.anyTurn = false;
                t.stops.push_back(st);
            }
            // Changed with the Thread tool, it opens as Fit made it (owner, 2026-12-10: "I do like the way that the
            // thread comes out"): Start where its tooth starts, nearer the mouth, and its Taper that stop's.
            {
                double ad[3], best = INFINITY, fade = 0;
                const double dl = std::sqrt(t.d[0] * t.d[0] + t.d[1] * t.d[1] + t.d[2] * t.d[2]);
                for (int i = 0; i < 3; ++i)
                    ad[i] = t.d[i] / dl;
                for (const Thread::Stop &st : t.stops) {
                    const double along = (st.at[0] - t.p[0]) * ad[0] + (st.at[1] - t.p[1]) * ad[1] + (st.at[2] - t.p[2]) * ad[2];
                    if (along < best)
                        best = along, fade = st.fade;
                }
                if (std::isfinite(best) && best > 1e-7 && best < 0.5 * t.length && fade > 0) {
                    QVariantMap settings = t.info.value(QStringLiteral("settings")).toMap();
                    settings.insert(QStringLiteral("from"), best);
                    settings.insert(QStringLiteral("toothTaper"), fade * 180 / M_PI);
                    // Its countersink down to the grooves' floor (the bore above the start), as the Thread tool
                    // works it out, so its Start is the tooth's own (2026-12-10: down to the wall, 0.6 mm high).
                    if (settings.value(QStringLiteral("head")).toString() == QLatin1String("csink")) {
                        double floorR = 0;
                        for (const QVariant &v : settings.value(QStringLiteral("profile")).toList())
                            floorR = std::max(floorR, v.toList().value(0).toDouble());
                        const double half = settings.value(QStringLiteral("headAngle")).toDouble() * M_PI / 360,
                                     sinkR = settings.value(QStringLiteral("headDia")).toDouble() / 2;
                        if (half > 0 && sinkR > floorR)
                            settings.insert(QStringLiteral("headTo"), (sinkR - floorR) / std::tan(half));
                    }
                    t.info.insert(QStringLiteral("settings"), settings);
                }
            }
            threads.push_back(t);
        }
    }
    if (threads.empty())
        return {{QStringLiteral("faces"), QVariantList(int(mesh->faceCount), -1)}, {QStringLiteral("threads"), QVariantList{}}};
    // Each face's drawn corners (cheap: no exact model), to find the few that lie within a thread's span.
    const std::size_t nf = mesh->faceCount;
    std::vector<std::vector<std::uint32_t>> cornersOf(nf);
    for (std::size_t t = 0; t < mesh->triangleFace.size(); ++t) {
        const std::uint32_t f = mesh->triangleFace[t];
        if (f < nf)
            for (int c = 0; c < 3; ++c)
                cornersOf[f].push_back(mesh->indices[3 * t + std::size_t(c)]);
    }
    const auto unit = [](const double *v, double *u) {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        for (int i = 0; i < 3; ++i)
            u[i] = l > 0 ? v[i] / l : 0;
    };
    // mm, the same in both engines: the drawings of the two engines agree to 0.008 mm and sit within 0.015 mm of the
    // true surface (a drawing's sag grows with the radius); a face that truly runs on past a thread (the plain shaft,
    // the body's top, a shaft's end disc) does so by millimetres.
    const double slack = 0.05;
    // Which threads' spans hold each face, from its drawn corners (cheap). `only` (a click): just the threads whose
    // span holds that face, and just the faces within them (its own and those that say whether it was modified).
    std::vector<std::vector<std::size_t>> spans(nf);
    for (std::size_t f = 0; f < nf; ++f)
        for (std::size_t ti = 0; ti < threads.size() && !cornersOf[f].empty(); ++ti) {
            const Thread &t = threads[ti];
            double ad[3];
            unit(t.d, ad);
            double zLo = INFINITY, zHi = -INFINITY, rLo = INFINITY, rHi = 0;
            for (const std::uint32_t v : cornersOf[f]) {
                const float *q = &mesh->positions[3 * std::size_t(v)];
                const double w[3] = {q[0] - t.p[0], q[1] - t.p[1], q[2] - t.p[2]};
                const double h = w[0] * ad[0] + w[1] * ad[1] + w[2] * ad[2];
                zLo = std::min(zLo, h), zHi = std::max(zHi, h);
                const double rr = std::hypot(w[0] - h * ad[0], w[1] - h * ad[1], w[2] - h * ad[2]);
                rLo = std::min(rLo, rr), rHi = std::max(rHi, rr);
            }
            if (zLo >= t.zLo - slack && zHi <= t.zHi + slack && rLo >= t.rLo - slack && rHi <= t.rHi + slack)
                spans[f].push_back(ti);
        }
    std::vector<char> wanted(threads.size(), only < 0 ? 1 : 0);
    if (only >= 0 && std::size_t(only) < nf)
        for (const std::size_t ti : spans[std::size_t(only)])
            wanted[ti] = 1;
    QVariantList tags, list;
    std::vector<int> used(threads.size(), -1);
    // A face wholly within a thread's span that isn't its (owner, 2026-12-04: a thread changed by a later step, say a
    // slot or a cross hole cut through it, is said so, not edited): that thread is marked modified.
    std::vector<char> foreign(threads.size(), 0);
    for (std::size_t f = 0; f < nf; ++f) {
        int found = -1;
        std::vector<std::size_t> within;          // the threads whose span holds this face
        std::vector<std::array<double, 6>> pts;   // the face's true points, asked for once
        bool asked = false;
        double worstOff[3] = {0, 0, 0};           // the worst normal off turning / screwing either way, rad
        double rIn = 1e18, rOut = 0;              // its radius from the (last) thread's axis
        for (const std::size_t ti : spans[f]) {
            if (found >= 0)
                break;
            if (!wanted[ti])
                continue;
            const Thread &t = threads[ti];
            double ad[3];
            unit(t.d, ad);
            within.push_back(ti);
            if (!asked)
                pts = m_engine->exactFacePoints(omamake::BodyId(body), f, true), asked = true;
            if (pts.size() < 3)
                continue;
            // Turns (k 0) or screws with the thread's lead either way (k 1, 2): every normal square to the motion
            // there, to 0.00001 rad (recognizeSurface's angle), points on the axis itself skipped. The worst of each
            // kept for the log (2026-12-09: which way a face missed, and by how much).
            for (int k = 0; k < 3 && found < 0; ++k) {
                const double climb = k == 0 ? 0.0 : (k == 1 ? 1.0 : -1.0) * t.lead / (2 * M_PI);
                bool all = true;
                worstOff[k] = 0;
                for (const auto &q : pts) {
                    const double w[3] = {q[0] - t.p[0], q[1] - t.p[1], q[2] - t.p[2]};
                    const double m[3] = {ad[1] * w[2] - ad[2] * w[1] + climb * ad[0], ad[2] * w[0] - ad[0] * w[2] + climb * ad[1],
                                         ad[0] * w[1] - ad[1] * w[0] + climb * ad[2]};
                    const double ml = std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
                    if (ml < 1e-6)
                        continue;
                    const double off = std::abs(m[0] * q[3] + m[1] * q[4] + m[2] * q[5]) / ml;
                    worstOff[k] = std::max(worstOff[k], off);
                    if (off > 1e-5)
                        all = false;
                }
                if (all)
                    found = int(ti);
            }
            // Or the end where it stops at an angle (Fit's thread stops, hammer test 2026-12-07): flat, holding the axis
            // (every normal square to the axis and to the way out from it), no longer along the axis than a lead.
            if (found < 0) {
                bool flat = true;
                double hLo = 1e18, hHi = -1e18;
                for (const auto &q : pts) {
                    const double w[3] = {q[0] - t.p[0], q[1] - t.p[1], q[2] - t.p[2]};
                    const double h = w[0] * ad[0] + w[1] * ad[1] + w[2] * ad[2];
                    hLo = std::min(hLo, h), hHi = std::max(hHi, h);
                    const double out[3] = {w[0] - h * ad[0], w[1] - h * ad[1], w[2] - h * ad[2]};
                    const double ol = std::sqrt(out[0] * out[0] + out[1] * out[1] + out[2] * out[2]);
                    if (std::abs(q[3] * ad[0] + q[4] * ad[1] + q[5] * ad[2]) > 1e-5
                        || (ol > 1e-6 && std::abs(q[3] * out[0] + q[4] * out[1] + q[5] * out[2]) > 1e-5 * ol)) {
                        flat = false;
                        break;
                    }
                }
                if (flat && hHi - hLo <= 1.05 * t.lead)
                    found = int(ti);
            }
            // Or the tooth tapering into a stop (Fit's, 2026-12-09: the whole tooth shrinking to a point over the
            // stop's fade): every point within that turn's stretch round before the stop (and a pitch of it along).
            for (const Thread::Stop &st : t.stops) {
                if (found >= 0)
                    break;
                double out[3], side[3];
                unit(st.out, out);
                side[0] = ad[1] * out[2] - ad[2] * out[1], side[1] = ad[2] * out[0] - ad[0] * out[2], side[2] = ad[0] * out[1] - ad[1] * out[0];
                const double reach = t.lead * (1 + st.fade / (2 * M_PI));
                bool in = true;
                for (const auto &q : pts) {
                    const double w[3] = {q[0] - st.at[0], q[1] - st.at[1], q[2] - st.at[2]};
                    const double h = w[0] * ad[0] + w[1] * ad[1] + w[2] * ad[2];
                    const double turn = std::atan2(w[0] * side[0] + w[1] * side[1] + w[2] * side[2], w[0] * out[0] + w[1] * out[1] + w[2] * out[2]);
                    if (std::abs(h) > reach || (!st.anyTurn && std::abs(turn) > st.fade + 0.05)) {
                        in = false;
                        break;
                    }
                }
                if (in)
                    found = int(ti);
            }
        }
        // A face drawn with under three points (a sliver along the wall where a Fit's trim meets it, 2026-12-07, a
        // Thingiverse bicycle-pump cap) can't show it's off the thread: no evidence either way, the thread not marked.
        const bool tooFew = asked && pts.size() < 3;
        if (found < 0 && !within.empty() && !tooFew) {
            // Said in the log (2026-12-07): which face marks a thread modified, so a Fit that cuts its own thread can be found.
            double lo[3] = {1e18, 1e18, 1e18}, hi[3] = {-1e18, -1e18, -1e18};
            for (const auto &q : pts)
                for (int k = 0; k < 3; ++k)
                    lo[k] = std::min(lo[k], q[k]), hi[k] = std::max(hi[k], q[k]);
            const Thread &t = threads[within.back()];
            double ad[3];
            unit(t.d, ad);
            for (const auto &q : pts) {
                const double w[3] = {q[0] - t.p[0], q[1] - t.p[1], q[2] - t.p[2]};
                const double h = w[0] * ad[0] + w[1] * ad[1] + w[2] * ad[2];
                const double rr = std::sqrt(std::max(0.0, w[0] * w[0] + w[1] * w[1] + w[2] * w[2] - h * h));
                rIn = std::min(rIn, rr), rOut = std::max(rOut, rr);
            }
            std::fprintf(stderr, "threads: face %zu in a thread's span is neither turned nor screwed on it (%zu points, (%.4f %.4f %.4f) to (%.4f %.4f %.4f), "
                                 "radius %.6f to %.6f, normal off turned %.2e, screwed %.2e / %.2e rad): thread modified\n",
                         f, pts.size(), lo[0], lo[1], lo[2], hi[0], hi[1], hi[2], rIn, rOut, worstOff[0], worstOff[1], worstOff[2]);
        }
        if (found < 0 && !tooFew)
            for (const std::size_t ti : within)
                foreign[ti] = 1;
        if (found >= 0 && used[std::size_t(found)] < 0) {
            used[std::size_t(found)] = int(list.size());
            list << threads[std::size_t(found)].info;
        }
        tags << (found >= 0 ? used[std::size_t(found)] : -1);
    }
    for (std::size_t ti = 0; ti < threads.size(); ++ti)
        if (used[ti] >= 0 && foreign[ti]) {
            QVariantMap info = list[used[ti]].toMap();
            info.insert(QStringLiteral("modified"), true);
            list[used[ti]] = info;
        }
    return {{QStringLiteral("faces"), tags}, {QStringLiteral("threads"), list}};
}

QVariantMap Document::sketchGeometry(int sketch) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    const SketchGeometry &g = found->second.geometry;
    QVariantList points, lines, arcs, constraints;
    const std::set<int> full = g.fullyConstrained();
    for (const auto &[id, p] : g.points)
        points << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v},
                              {QStringLiteral("projected"), bool(g.projectedPoints.count(id))}, {QStringLiteral("fixed"), g.isFixed(id)}, {QStringLiteral("full"), bool(full.count(id))},
                              {QStringLiteral("rim"), g.isRim(id)}, {QStringLiteral("hidden"), g.isHidden(id)}};
    // Helper lines and arcs (a polygon's circle…) are left out: nothing picks or snaps to them.
    QVariantList curves;
    for (const auto &[id, k] : g.curves) {
        QVariantList ids, along;
        for (int code : k.path)
            along << code;
        for (int p : k.points)
            ids << p;
        curves << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("type"), k.type}, {QStringLiteral("points"), ids},
                              {QStringLiteral("value"), k.value}, {QStringLiteral("text"), k.text},
                              {QStringLiteral("font"), k.font}, {QStringLiteral("flags"), k.flags},
                              {QStringLiteral("path"), along}, {QStringLiteral("anchor"), k.anchor},
                              {QStringLiteral("construction"), bool(g.constructionCurves.count(id))}};
    }
    for (const auto &[id, k] : g.arcs)
        if (!g.helperArcs.count(id))
            arcs << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("c"), k.c}, {QStringLiteral("a"), k.a},
                            {QStringLiteral("b"), k.b}, {QStringLiteral("circle"), k.circle()},
                            {QStringLiteral("r"), g.radius(id)},
                            {QStringLiteral("construction"), bool(g.constructionArcs.count(id))},
                            {QStringLiteral("full"), full.count(k.c) && full.count(k.a) && full.count(k.b)}};
    for (const auto &[id, l] : g.lines)
        if (!g.helperLines.count(id))
            lines << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("a"), l.a}, {QStringLiteral("b"), l.b},
                                 {QStringLiteral("construction"), bool(g.constructionLines.count(id))},
                                 {QStringLiteral("full"), full.count(l.a) && full.count(l.b)}};
    for (const auto &[id, c] : g.constraints)
        constraints << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("type"), c.type},
                                   {QStringLiteral("first"), c.first}, {QStringLiteral("second"), c.second},
                                   {QStringLiteral("third"), c.third}, {QStringLiteral("u"), c.u}, {QStringLiteral("v"), c.v},
                                   {QStringLiteral("value"), g.valueOf(c)}, {QStringLiteral("unit"), c.unit},
                                   {QStringLiteral("follows"), c.follows()}, {QStringLiteral("driven"), c.driven},
                                   {QStringLiteral("joint"), c.type == QLatin1String("curvature") && g.curves.count(c.first)
                                        ? (c.u > 0.5 ? g.curves.at(c.first).points.back() : g.curves.at(c.first).points.front()) : 0}};
    const SketchGeometry::Point &o = found->second.geometry.origin;
    return {{QStringLiteral("points"), points}, {QStringLiteral("lines"), lines}, {QStringLiteral("arcs"), arcs},
            {QStringLiteral("curves"), curves}, {QStringLiteral("constraints"), constraints},
            {QStringLiteral("origin"), QVariantMap{{QStringLiteral("u"), o.u}, {QStringLiteral("v"), o.v}}}};
}

void Document::holdSnap(SketchGeometry &g, int point, const QVariant &at, const QJsonArray &created, QJsonArray &constraints) {
    if (!created.contains(point))      // only a point this action made is held where it snapped
        return;
    const QVariantMap m = at.toMap();
    const QString on = m.value(QStringLiteral("on")).toString();
    SketchGeometry::Constraint c;
    if (on == QLatin1String("origin"))
        c = {QStringLiteral("coincident"), SketchGeometry::Origin, point};
    else if (on == QLatin1String("midpoint") && g.lines.count(m.value(QStringLiteral("line")).toInt()))
        c = {QStringLiteral("midpoint"), point, m.value(QStringLiteral("line")).toInt()};
    else if (on == QLatin1String("line") && g.hasLine(m.value(QStringLiteral("line")).toInt()))
        c = {QStringLiteral("pointonline"), point, m.value(QStringLiteral("line")).toInt()};
    else if (on == QLatin1String("arc") && g.arcs.count(m.value(QStringLiteral("arc")).toInt()))
        c = {QStringLiteral("pointonarc"), point, m.value(QStringLiteral("arc")).toInt()};
    else
        return;
    const int id = g.nextConstraint++;
    g.constraints[id] = c;
    if (g.tiedToBoth()) {              // it stays there, just not tied
        g.constraints.erase(id);
        g.nextConstraint--;
        return;
    }
    constraints.append(id);
}

QVariantMap Document::addSketchLine(int sketch, const QVariantMap &from, const QVariantMap &to, const QString &hold,
                                    bool construction) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    Named &s = found->second;
    SketchGeometry &g = s.geometry;
    QJsonArray created;
    const int a = sketchPoint(s, from, created);
    const int b = sketchPoint(s, to, created);
    auto dropCreated = [&] {
        for (const QJsonValue &v : created)
            g.points.erase(v.toInt());
        g.nextPoint -= int(created.size());
    };
    if (!a || !b || a == b || std::hypot(g.points[a].u - g.points[b].u, g.points[a].v - g.points[b].v) < 1e-6) {
        dropCreated();
        return {};
    }
    const int line = g.nextLine++;
    g.lines[line] = {a, b};
    if (construction)
        g.constructionLines.insert(line);
    // What it was snapped to (owner, 2026-10-30): placed exactly there already, so nothing moves.
    QJsonArray constraints;
    holdSnap(g, a, from, created, constraints);
    holdSnap(g, b, to, created, constraints);
    if (hold == QLatin1String("horizontal") || hold == QLatin1String("vertical")) {
        const int id = g.nextConstraint++;
        g.constraints[id] = {hold, line, 0};
        constraints.append(id);
    }
    auto uv = [&](int id) { return QJsonArray{g.points[id].u, g.points[id].v}; };
    record({{QStringLiteral("type"), QStringLiteral("line")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("lines"), QJsonArray{line}}, {QStringLiteral("from"), a}, {QStringLiteral("to"), b},
            {QStringLiteral("from_uv"), uv(a)}, {QStringLiteral("to_uv"), uv(b)},
            {QStringLiteral("new_points"), created}, {QStringLiteral("constraints"), constraints}},
           QStringLiteral("Drew Line%1").arg(line));
    sketchesEdited();
    return {{QStringLiteral("line"), line}, {QStringLiteral("from"), a}, {QStringLiteral("to"), b}};
}

QVariantMap Document::addSketchRectangle(int sketch, const QVariantMap &corner, const QVariantMap &opposite, bool construction) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    Named &s = found->second;
    SketchGeometry &g = s.geometry;
    QJsonArray created;
    const int p0 = sketchPoint(s, corner, created);
    const int p2 = sketchPoint(s, opposite, created);
    if (!p0 || !p2 || p0 == p2 || std::abs(g.points[p0].u - g.points[p2].u) < 1e-6
        || std::abs(g.points[p0].v - g.points[p2].v) < 1e-6) {
        for (const QJsonValue &v : created)
            g.points.erase(v.toInt());
        g.nextPoint -= int(created.size());
        return {};
    }
    // The other two corners, square to the sketch's axes.
    const int p1 = sketchPoint(s, QVariantMap{{QStringLiteral("u"), g.points[p2].u}, {QStringLiteral("v"), g.points[p0].v}}, created);
    const int p3 = sketchPoint(s, QVariantMap{{QStringLiteral("u"), g.points[p0].u}, {QStringLiteral("v"), g.points[p2].v}}, created);
    const int corners[4] = {p0, p1, p2, p3};
    QJsonArray lines, constraints;
    int ids[4];
    for (int i = 0; i < 4; ++i) {
        ids[i] = g.nextLine++;
        g.lines[ids[i]] = {corners[i], corners[(i + 1) % 4]};
        if (construction)
            g.constructionLines.insert(ids[i]);
        lines.append(ids[i]);
    }
    // Held as a rectangle by its own sides only: square corners and opposite sides parallel,
    // never Horizontal or Vertical (owner, 2026-10-30: it's drawn level, but stays free to be
    // turned to any angle).
    auto hold = [&](const char *type, int line, int other) {
        const int id = g.nextConstraint++;
        g.constraints[id] = {QString::fromLatin1(type), line, other};
        constraints.append(id);
    };
    hold("perpendicular", ids[0], ids[1]);
    hold("parallel", ids[0], ids[2]);
    hold("parallel", ids[1], ids[3]);
    holdSnap(g, p0, corner, created, constraints);
    holdSnap(g, p2, opposite, created, constraints);
    record({{QStringLiteral("type"), QStringLiteral("rectangle")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("lines"), lines}, {QStringLiteral("constraints"), constraints},
            {QStringLiteral("corners"), QJsonArray{p0, p1, p2, p3}}, {QStringLiteral("new_points"), created}},
           QStringLiteral("Drew a 2-Point Rectangle (Line%1 to Line%2)").arg(ids[0]).arg(ids[3]));
    sketchesEdited();
    return {{QStringLiteral("lines"), QVariantList{ids[0], ids[1], ids[2], ids[3]}}};
}

// The traced outline put on the body's exact edges (owner, 2026-11-04: a projected face must be exactly
// that face, or an extrude from it is never the same surface as the wall beside it; FreeCAD projects
// the edges themselves, SketchObjectExternal.cpp processEdge). Each traced piece takes the exact line or
// circle it runs along, within `tol`. Where two pieces meet, the end goes to the body's corner there if
// it lies on both, else to where the two exact curves cross, or onto the one curve both run along. A
// piece whose ends can't both go on its curve keeps what was traced, and its neighbours meet it there.
static void snapToExact(std::vector<std::vector<projection::Piece>> &loops, const std::vector<omamake::FlatCurve> &exact,
                        const std::vector<omamake::Point2> &corners, double tol) {
    using projection::Flat;
    using projection::Piece;
    if (exact.empty())
        return;
    const auto off = [&](const omamake::FlatCurve &e, const Flat &p) {
        if (e.round)
            return std::abs(std::hypot(p.u - e.c.x, p.v - e.c.y) - e.r);
        const double dx = e.b.x - e.a.x, dy = e.b.y - e.a.y, l = std::hypot(dx, dy);
        return std::abs((p.u - e.a.x) * dy - (p.v - e.a.y) * dx) / l;
    };
    const auto onto = [&](const omamake::FlatCurve &e, const Flat &p) {
        if (e.round) {
            const double du = p.u - e.c.x, dv = p.v - e.c.y, l = std::hypot(du, dv);
            return Flat{e.c.x + du / l * e.r, e.c.y + dv / l * e.r};
        }
        const double dx = e.b.x - e.a.x, dy = e.b.y - e.a.y, s = ((p.u - e.a.x) * dx + (p.v - e.a.y) * dy) / (dx * dx + dy * dy);
        return Flat{e.a.x + dx * s, e.a.y + dy * s};
    };
    const auto same = [](const omamake::FlatCurve &e, const omamake::FlatCurve &f) {
        if (e.round != f.round)
            return false;
        if (e.round)
            return std::hypot(e.c.x - f.c.x, e.c.y - f.c.y) < 1e-9 && std::abs(e.r - f.r) < 1e-9;
        const double dx = e.b.x - e.a.x, dy = e.b.y - e.a.y, l = std::hypot(dx, dy);
        const double fx = f.b.x - f.a.x, fy = f.b.y - f.a.y, m = std::hypot(fx, fy);
        return std::abs(dx / l * fy / m - dy / l * fx / m) < 1e-12 && std::abs((f.a.x - e.a.x) * dy - (f.a.y - e.a.y) * dx) / l < 1e-9;
    };
    // Where two exact curves cross, nearest p.
    const auto cross = [&](const omamake::FlatCurve &e, const omamake::FlatCurve &f, const Flat &p, Flat &out) {
        std::vector<Flat> at;
        if (!e.round && !f.round) {
            const double ax = e.b.x - e.a.x, ay = e.b.y - e.a.y, bx = f.b.x - f.a.x, by = f.b.y - f.a.y;
            const double d = ax * by - ay * bx;
            if (std::abs(d) < 1e-15)
                return false;
            const double s = ((f.a.x - e.a.x) * by - (f.a.y - e.a.y) * bx) / d;
            at.push_back({e.a.x + ax * s, e.a.y + ay * s});
        } else if (e.round != f.round) {
            const omamake::FlatCurve &l = e.round ? f : e, &c = e.round ? e : f;
            const double dx = l.b.x - l.a.x, dy = l.b.y - l.a.y, len = std::hypot(dx, dy), ux = dx / len, uy = dy / len;
            const double s0 = (c.c.x - l.a.x) * ux + (c.c.y - l.a.y) * uy;
            const double hx = l.a.x + ux * s0 - c.c.x, hy = l.a.y + uy * s0 - c.c.y, h2 = hx * hx + hy * hy;
            const double left = c.r * c.r - h2;
            if (left < -tol * tol)
                return false;
            const double half = std::sqrt(std::max(0.0, left));
            at.push_back({l.a.x + ux * (s0 - half), l.a.y + uy * (s0 - half)});
            at.push_back({l.a.x + ux * (s0 + half), l.a.y + uy * (s0 + half)});
        } else {
            const double dx = f.c.x - e.c.x, dy = f.c.y - e.c.y, d = std::hypot(dx, dy);
            if (d < 1e-15)
                return false;
            const double a = (e.r * e.r - f.r * f.r + d * d) / (2 * d), h2 = e.r * e.r - a * a;
            if (h2 < -tol * tol)
                return false;
            const double h = std::sqrt(std::max(0.0, h2)), mx = e.c.x + dx * a / d, my = e.c.y + dy * a / d;
            at.push_back({mx - dy * h / d, my + dx * h / d});
            at.push_back({mx + dy * h / d, my - dx * h / d});
        }
        double best = INFINITY;
        for (const Flat &q : at)
            if (const double d = std::hypot(q.u - p.u, q.v - p.v); d < best) {
                best = d;
                out = q;
            }
        return best <= tol;
    };

    for (auto &loop : loops) {
        const std::size_t n = loop.size();
        std::vector<int> on(n, -1);
        for (std::size_t i = 0; i < n; ++i) {
            const Piece &p = loop[i];
            double best = tol;
            for (std::size_t k = 0; k < exact.size(); ++k) {
                const omamake::FlatCurve &e = exact[k];
                double miss;
                if (p.kind == Piece::Line) {
                    if (e.round)
                        continue;
                    miss = std::max(off(e, p.a), off(e, p.b));
                } else {
                    if (!e.round)
                        continue;
                    miss = std::max(std::hypot(p.c.u - e.c.x, p.c.v - e.c.y), std::abs(std::hypot(p.a.u - p.c.u, p.a.v - p.c.v) - e.r));
                }
                if (miss <= best) {
                    best = miss;
                    on[i] = int(k);
                }
            }
        }
        if (n == 1 && loop[0].kind == Piece::Circle) {
            if (on[0] >= 0) {
                const omamake::FlatCurve &e = exact[std::size_t(on[0])];
                loop[0].c = {e.c.x, e.c.y};
                loop[0].a = loop[0].b = onto(e, loop[0].a);
            }
            continue;
        }
        // Each end where piece i meets piece i+1, settled again until nothing more gives way. A piece
        // that is only traced may bend its end onto an exact curve only if it is a straight line.
        std::vector<Flat> meet(n);
        for (bool changed = true; changed;) {
            changed = false;
            for (std::size_t i = 0; i < n; ++i) {
                const std::size_t k = (i + 1) % n;
                const Flat p = loop[i].b;
                const int ei = on[i], ek = on[k];
                meet[i] = p;
                if (ei < 0 && ek < 0)
                    continue;
                const bool bends = (ei >= 0 || loop[i].kind == Piece::Line) && (ek >= 0 || loop[k].kind == Piece::Line);
                bool done = false;
                double nearest = tol;
                for (const omamake::Point2 &c : corners) {
                    const Flat q{c.x, c.y};
                    const double d = std::hypot(q.u - p.u, q.v - p.v);
                    if (d <= nearest && (ei < 0 || off(exact[std::size_t(ei)], q) < 1e-9) && (ek < 0 || off(exact[std::size_t(ek)], q) < 1e-9)) {
                        nearest = d;
                        meet[i] = q;
                        done = true;
                    }
                }
                if (!done && ei >= 0 && ek >= 0) {
                    const omamake::FlatCurve &e = exact[std::size_t(ei)], &f = exact[std::size_t(ek)];
                    if (same(e, f)) {
                        meet[i] = onto(e, p);
                        done = true;
                    } else {
                        done = cross(e, f, p, meet[i]);
                    }
                } else if (!done) {
                    meet[i] = onto(exact[std::size_t(ei >= 0 ? ei : ek)], p);
                    done = true;
                }
                if (done && bends)
                    continue;
                on[i] = on[k] = -1;
                meet[i] = p;
                changed = true;
            }
        }
        for (std::size_t i = 0; i < n; ++i) {
            loop[i].b = meet[i];
            loop[(i + 1) % n].a = meet[i];
            if (on[i] >= 0 && loop[i].kind != Piece::Line) {
                const omamake::FlatCurve &e = exact[std::size_t(on[i])];
                loop[i].c = {e.c.x, e.c.y};
            }
        }
    }
}

// The outline of triangles (already flat on a sketch) put onto the sketch: the lines, arcs and
// circles it adds are counted; returns why nothing went on, or empty. Shared by one face and a batch.
static QString putOutlineOnSketch(SketchGeometry &g, const std::vector<std::array<projection::Flat, 3>> &triangles, double size,
                                  int &lines, int &arcs, int &circles, const std::vector<omamake::FlatCurve> &exact = {},
                                  const std::vector<omamake::Point2> &corners = {}, bool outsideOnly = false) {
    const double tol = std::max(0.012, size / 25000);   // twice how far the drawn triangles may stray
    // outsideOnly: the whole model, its outside only (GB-095)
    std::vector<std::vector<projection::Piece>> loops = projection::outline(triangles, tol, outsideOnly);
    snapToExact(loops, exact, corners, 2 * tol);
    if (loops.empty()) {
        // A flat face seen edge on throws no shadow: it's the line between its furthest points.
        projection::Flat a = triangles[0][0], b = a;
        for (int round = 0; round < 2; ++round) {
            const projection::Flat from = round ? a : b;
            double far = -1;
            for (const auto &t : triangles)
                for (const projection::Flat &p : t) {
                    const double d = std::hypot(p.u - from.u, p.v - from.v);
                    if (d > far) {
                        far = d;
                        (round ? b : a) = p;
                    }
                }
        }
        if (std::hypot(a.u - b.u, a.v - b.v) < 1e-6)
            return QStringLiteral("That face throws no outline on this sketch.");
        loops.push_back({projection::Piece{projection::Piece::Line, a, b, {}}});
    }

    // A corner two pieces share, or an earlier projection's, is one point.
    std::map<std::pair<long long, long long>, int> known;
    const auto cell = [](const projection::Flat &p) { return std::pair{std::llround(p.u * 1e5), std::llround(p.v * 1e5)}; };
    for (const int id : g.projectedPoints)
        if (g.points.count(id))
            known[cell({g.points[id].u, g.points[id].v})] = id;
    const int firstPoint = g.nextPoint;
    std::vector<int> madePoints;
    const auto pointAt = [&](const projection::Flat &p) {
        const auto [it, fresh] = known.try_emplace(cell(p), 0);
        if (fresh) {
            it->second = g.nextPoint++;
            madePoints.push_back(it->second);
            g.points[it->second] = {p.u, p.v};
            g.projectedPoints.insert(it->second);
        }
        return it->second;
    };
    lines = arcs = circles = 0;
    for (const auto &loop : loops)
        for (const projection::Piece &piece : loop) {
            const int a = pointAt(piece.a);
            if (piece.kind == projection::Piece::Line) {
                const int b = pointAt(piece.b);
                if (a == b || std::any_of(g.lines.begin(), g.lines.end(), [&](const auto &l) {
                        return (l.second.a == a && l.second.b == b) || (l.second.a == b && l.second.b == a); }))
                    continue;
                g.lines[g.nextLine++] = {a, b};
                ++lines;
            } else {
                const bool newCentre = !known.count(cell(piece.c));
                const int c = pointAt(piece.c);
                if (piece.kind == projection::Piece::Arc && newCentre)   // only a circle's is worth showing:
                    g.helperPoints.insert(c);                            // a shallow arc's floats far outside
                const int b = piece.kind == projection::Piece::Circle ? a : pointAt(piece.b);
                if (a == b && piece.kind == projection::Piece::Arc)
                    continue;
                if (std::any_of(g.arcs.begin(), g.arcs.end(), [&](const auto &k) {
                        return k.second.c == c && k.second.a == a && k.second.b == b; }))
                    continue;
                g.arcs[g.nextArc++] = {c, a, b};
                ++(piece.kind == projection::Piece::Circle ? circles : arcs);
            }
        }
    if (!lines && !arcs && !circles) {              // nothing new: take back the points made for it
        for (const int id : madePoints) {
            g.points.erase(id);
            g.projectedPoints.erase(id);
            g.helperPoints.erase(id);
        }
        g.nextPoint = firstPoint;
        return QStringLiteral("That's already projected.");
    }
    return {};
}

// Every circle the sketch's arcs and circles lie on (centre, radius from the centre to its first end), once each:
// Project draws an arc that runs along one of them on it exactly (2026-12-01: the root circle of a thread's end came
// out 0.000002 mm apart from face to face, and their drawn steps crossed in false corners an extrude couldn't build).
static std::vector<omamake::FlatCurve> sketchCircles(const SketchGeometry &g) {
    std::vector<omamake::FlatCurve> out;
    std::set<std::tuple<double, double, double>> seen;
    for (const auto &[id, k] : g.arcs) {
        if (!g.points.count(k.c) || !g.points.count(k.a))
            continue;
        const auto &c = g.points.at(k.c), &a = g.points.at(k.a);
        const double r = std::hypot(a.u - c.u, a.v - c.v);
        if (r > 0 && seen.insert({c.u, c.v, r}).second) {
            omamake::FlatCurve f;
            f.round = true;
            f.c = {c.u, c.v};
            f.r = r;
            out.push_back(f);
        }
    }
    return out;
}

// Exact pieces put on the sketch (owner, 2026-11-06: Project must give precisely what the model has).
// A corner two pieces share, or an earlier projection's, is one point. Counts what went on; returns why
// nothing did, or empty.
struct PutCounts {
    int points = 0, lines = 0, arcs = 0, circles = 0, curves = 0;
    bool any() const { return points || lines || arcs || circles || curves; }
};
static QString putPiecesOnSketch(SketchGeometry &g, const std::vector<std::vector<omamake::FlatPiece>> &loops, PutCounts &n) {
    using omamake::FlatPiece;
    std::map<std::pair<long long, long long>, int> known;
    const auto cell = [](const omamake::Point2 &p) { return std::pair{std::llround(p.x * 1e7), std::llround(p.y * 1e7)}; };
    for (const int id : g.projectedPoints)
        if (g.points.count(id))
            known[cell({g.points[id].u, g.points[id].v})] = id;
    const int firstPoint = g.nextPoint;
    std::vector<int> madePoints;
    const auto pointAt = [&](const omamake::Point2 &p, bool helper = false) {
        const auto [it, fresh] = known.try_emplace(cell(p), 0);
        if (fresh) {
            it->second = g.nextPoint++;
            madePoints.push_back(it->second);
            g.points[it->second] = {p.x, p.y};
            g.projectedPoints.insert(it->second);
            if (helper)
                g.helperPoints.insert(it->second);
        } else if (!helper) {
            g.helperPoints.erase(it->second);       // a corner too now: shown
        }
        return it->second;
    };
    n = {};
    for (const auto &loop : loops)
        for (const FlatPiece &piece : loop) {
            switch (piece.kind) {
            case FlatPiece::Point: {
                const std::size_t had = g.points.size();
                pointAt(piece.a);
                n.points += int(g.points.size() - had);
                break;
            }
            case FlatPiece::Line: {
                const int a = pointAt(piece.a), b = pointAt(piece.b);
                if (a == b || std::any_of(g.lines.begin(), g.lines.end(), [&](const auto &l) {
                        return (l.second.a == a && l.second.b == b) || (l.second.a == b && l.second.b == a); }))
                    break;
                g.lines[g.nextLine++] = {a, b};
                ++n.lines;
                break;
            }
            case FlatPiece::Arc:
            case FlatPiece::Circle: {
                const bool circle = piece.kind == FlatPiece::Circle;
                const int c = pointAt(piece.c, !circle);    // only a circle's centre is worth showing
                const int a = pointAt(piece.a, circle);     // a circle's rim point is never shown
                const int b = circle ? a : pointAt(piece.b);
                if ((!circle && a == b) || std::any_of(g.arcs.begin(), g.arcs.end(), [&](const auto &k) {
                        return k.second.c == c && k.second.a == a && k.second.b == b; }))
                    break;
                g.arcs[g.nextArc++] = {c, a, b};
                ++(circle ? n.circles : n.arcs);
                break;
            }
            case FlatPiece::Ellipse:
            case FlatPiece::Spline: {
                SketchGeometry::Curve k;
                if (piece.kind == FlatPiece::Ellipse) {
                    k.type = QStringLiteral("ellipse");
                    k.points = {pointAt(piece.c), pointAt(piece.major, true), pointAt(piece.minor, true)};
                } else {
                    k.type = QStringLiteral("controlspline");
                    for (std::size_t i = 0; i < piece.poles.size(); ++i)
                        k.points.push_back(pointAt(piece.poles[i], i != 0 && i + 1 != piece.poles.size()));
                }
                const auto same = [&](const auto &o) {
                    const auto &q = o.second.points;
                    return o.second.type == k.type && (q == k.points || std::equal(q.begin(), q.end(), k.points.rbegin(), k.points.rend()));
                };
                if (std::any_of(g.curves.begin(), g.curves.end(), same))
                    break;
                g.curves[g.nextCurve++] = k;
                ++n.curves;
                break;
            }
            }
        }
    if (!n.any()) {             // nothing new: take back the points made for it
        for (const int id : madePoints) {
            g.points.erase(id);
            g.projectedPoints.erase(id);
            g.helperPoints.erase(id);
        }
        g.nextPoint = firstPoint;
        return QStringLiteral("That's already projected.");
    }
    return {};
}

int Document::exactShadow(const QVariantMap &plane, int face, std::vector<std::vector<omamake::FlatPiece>> &loops, QString &why,
                          const std::vector<omamake::FlatCurve> &known) const {
    omamake::Placement place;
    planeAxes(plane, place.origin, place.x, place.y);
    std::vector<omamake::BodyId> bodies;
    int own = face;
    if (face >= 0) {
        if (std::size_t(face) >= m_faceBody.size()) {
            why = QStringLiteral("Click a face of the model.");
            return -1;
        }
        const int body = m_faceBody[std::size_t(face)];
        own = face - int(std::find(m_faceBody.begin(), m_faceBody.end(), body) - m_faceBody.begin());
        bodies.push_back(omamake::BodyId(body));
    } else {
        for (const int body : std::set<int>(m_faceBody.begin(), m_faceBody.end()))
            bodies.push_back(omamake::BodyId(body));
    }
    std::string whyNot;
    if (m_engine->shadow(bodies, own, place, loops, whyNot, known))
        return 1;
    if (whyNot == "this engine has no exact edges")
        return 0;
    why = QStringLiteral("Project couldn't work out the exact outline: %1.").arg(QString::fromStdString(whyNot));
    return -1;
}

void Document::exactEdges(const QVariantMap &plane, int face, std::vector<omamake::FlatCurve> &curves,
                          std::vector<omamake::Point2> &corners) const {
    omamake::Placement place;
    planeAxes(plane, place.origin, place.x, place.y);
    if (face >= 0) {
        if (std::size_t(face) >= m_faceBody.size())
            return;
        const int body = m_faceBody[std::size_t(face)];
        const int first = int(std::find(m_faceBody.begin(), m_faceBody.end(), body) - m_faceBody.begin());
        m_engine->flatCurves(omamake::BodyId(body), face - first, place, curves, corners);
        return;
    }
    std::set<int> bodies(m_faceBody.begin(), m_faceBody.end());
    for (const int body : bodies)
        m_engine->flatCurves(omamake::BodyId(body), -1, place, curves, corners);
}

QVariantMap Document::projectIntoSketch(int sketch, int face) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    auto refuse = [](const QString &why) { return QVariantMap{{QStringLiteral("why"), why}}; };
    if (m_mesh.indices.empty())
        return refuse(QStringLiteral("There's no model to project."));
    if (bodyIsFuture())
        return refuse(QStringLiteral("The model is made after this sketch, so it can't be projected into it."));
    Named &s = found->second;
    SketchGeometry &g = s.geometry;
    // Exactly what the model has (owner, 2026-11-06), from the engine's own edges and surfaces. The outline,
    // the lines it puts on the sketch and the areas they make are worked out off the window's thread.
    {
        std::vector<std::vector<omamake::FlatPiece>> loops;
        QString why, nothing;
        int exact = 0, link = 0;
        const SketchGeometry before = g;
        SketchGeometry made = g;
        PutCounts n;
        KeptProfiles areas;
        std::shared_ptr<const CurveIndex> curves;
        const QVariantMap plane = s.plane;
        offUiThread(QStringLiteral("Projecting"), [&] {
            exact = exactShadow(plane, face, loops, why, sketchCircles(made));
            if (exact <= 0)
                return;
            nothing = putPiecesOnSketch(made, loops, n);
            if (!nothing.isEmpty())
                return;
            link = addBodyLink(made, before, face < 0);
            areas = workOutAreas(made);
            curves = curveIndexOf(made, areas.stamp);
        });
        if (exact < 0)
            return refuse(why);
        if (exact > 0) {
            if (!nothing.isEmpty())
                return refuse(nothing);
            g = std::move(made);
            keepWorkedOut(sketch, g, std::move(areas), std::move(curves));
            const int snapshot = m_nextSnapshot++;
            m_snapshots[snapshot] = before;
            QString summary = QStringLiteral("Projected %1 onto the sketch (%2 lines, %3 arcs, %4 circles")
                                  .arg(face < 0 ? QStringLiteral("the whole model") : QStringLiteral("a face"))
                                  .arg(n.lines).arg(n.arcs).arg(n.circles);
            summary += n.curves ? QStringLiteral(", %1 curves)").arg(n.curves) : QStringLiteral(")");
            record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
                    {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}}, summary);
            sketchesEdited();
            return {{QStringLiteral("summary"), summary}, {QStringLiteral("lines"), n.lines}, {QStringLiteral("arcs"), n.arcs},
                    {QStringLiteral("circles"), n.circles}, {QStringLiteral("curves"), n.curves}};
        }
    }
    // The Lite engine has only the mesh: traced off its triangles.
    const QVector3D origin = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
    const QVector3D xAxis = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
    const QVector3D yAxis = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
    const auto flat = [&](std::uint32_t i) {
        const QVector3D p = at(m_mesh.positions, i) - origin;
        return projection::Flat{QVector3D::dotProduct(p, xAxis), QVector3D::dotProduct(p, yAxis)};
    };
    std::vector<std::array<projection::Flat, 3>> triangles;
    for (std::size_t t = 0; t < m_mesh.indices.size() / 3; ++t)
        if (face < 0 || int(m_mesh.triangleFace[t]) == face) {
            const projection::Flat a = flat(m_mesh.indices[t * 3]), b = flat(m_mesh.indices[t * 3 + 1]), c = flat(m_mesh.indices[t * 3 + 2]);
            // A closed model's shadow is all in the triangles facing one way; a face may fold.
            if (face >= 0 || (b.u - a.u) * (c.v - a.v) - (b.v - a.v) * (c.u - a.u) > 0)
                triangles.push_back({a, b, c});
        }
    if (triangles.empty())
        return refuse(QStringLiteral("Click a face of the model."));

    int lines = 0, arcs = 0, circles = 0;
    const double size = std::hypot(std::hypot(m_mesh.max[0] - m_mesh.min[0], m_mesh.max[1] - m_mesh.min[1]), m_mesh.max[2] - m_mesh.min[2]);
    const SketchGeometry before = g;
    std::vector<omamake::FlatCurve> exact;
    std::vector<omamake::Point2> corners;
    exactEdges(s.plane, face, exact, corners);
    if (const QString why = putOutlineOnSketch(g, triangles, size, lines, arcs, circles, exact, corners, face < 0); !why.isEmpty()) {
        g = before;
        return refuse(why);
    }
    const int snapshot = m_nextSnapshot++;
    m_snapshots[snapshot] = before;
    const QString summary = QStringLiteral("Projected %1 onto the sketch (%2 lines, %3 arcs, %4 circles)")
                                .arg(face < 0 ? QStringLiteral("the whole model") : QStringLiteral("a face"))
                                .arg(lines).arg(arcs).arg(circles);
    const int link = addBodyLink(g, before, face < 0);
    record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}}, summary);
    sketchesEdited();
    return {{QStringLiteral("summary"), summary}, {QStringLiteral("lines"), lines}, {QStringLiteral("arcs"), arcs},
            {QStringLiteral("circles"), circles}};
}

// A box of faces: all of them one step in the history, the sketch redrawn and solved once at
// the end (one by one took about 20 ms a face). Each result says whether that face went on.
QVariantList Document::projectFacesIntoSketch(int sketch, const QVariantList &faces) {
    QVariantList results;
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return results;
    const auto refuse = [](const QString &why) { return QVariant(QVariantMap{{QStringLiteral("why"), why}}); };
    if (m_mesh.indices.empty() || bodyIsFuture()) {
        const QString why = m_mesh.indices.empty() ? QStringLiteral("There's no model to project.")
                                                   : QStringLiteral("The model is made after this sketch, so it can't be projected into it.");
        for (int i = 0; i < faces.size(); ++i)
            results << refuse(why);
        return results;
    }
    Named &s = found->second;
    SketchGeometry &live = s.geometry;
    SketchGeometry g = live;   // worked on off the window's thread, put in when done
    const QVector3D origin = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
    const QVector3D xAxis = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
    const QVector3D yAxis = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
    const auto flat = [&](std::uint32_t i) {
        const QVector3D p = at(m_mesh.positions, i) - origin;
        return projection::Flat{QVector3D::dotProduct(p, xAxis), QVector3D::dotProduct(p, yAxis)};
    };
    std::map<int, std::vector<std::array<projection::Flat, 3>>> byFace;   // one pass over the mesh for all faces
    for (const QVariant &f : faces)
        byFace[f.toInt()];
    for (std::size_t t = 0; t < m_mesh.indices.size() / 3; ++t) {
        const auto it = byFace.find(int(m_mesh.triangleFace[t]));
        if (it != byFace.end())
            it->second.push_back({flat(m_mesh.indices[t * 3]), flat(m_mesh.indices[t * 3 + 1]), flat(m_mesh.indices[t * 3 + 2])});
    }
    const double size = std::hypot(std::hypot(m_mesh.max[0] - m_mesh.min[0], m_mesh.max[1] - m_mesh.min[1]), m_mesh.max[2] - m_mesh.min[2]);
    const SketchGeometry before = g;
    int made = 0, link = 0;
    KeptProfiles areas;
    std::shared_ptr<const CurveIndex> curves;
    offUiThread(QStringLiteral("Projecting"), [&] {
    for (const QVariant &f : faces) {
        // Exactly what the face has (owner, 2026-11-06).
        std::vector<std::vector<omamake::FlatPiece>> loops;
        QString exactWhy;
        const int exactKind = exactShadow(s.plane, f.toInt(), loops, exactWhy, sketchCircles(g));
        if (exactKind < 0) {
            results << refuse(exactWhy);
            continue;
        }
        if (exactKind > 0) {
            PutCounts n;
            if (const QString nothing = putPiecesOnSketch(g, loops, n); !nothing.isEmpty()) {
                results << refuse(nothing);
                continue;
            }
            ++made;
            results << QVariant(QVariantMap{{QStringLiteral("lines"), n.lines}, {QStringLiteral("arcs"), n.arcs},
                                            {QStringLiteral("circles"), n.circles}, {QStringLiteral("curves"), n.curves}});
            continue;
        }
        const auto &triangles = byFace[f.toInt()];
        if (triangles.empty()) {
            results << refuse(QStringLiteral("Click a face of the model."));
            continue;
        }
        int lines = 0, arcs = 0, circles = 0;
        std::vector<omamake::FlatCurve> exact;
        std::vector<omamake::Point2> corners;
        exactEdges(s.plane, f.toInt(), exact, corners);
        const QString why = putOutlineOnSketch(g, triangles, size, lines, arcs, circles, exact, corners);
        if (!why.isEmpty()) {
            results << refuse(why);
            continue;
        }
        ++made;
        results << QVariant(QVariantMap{{QStringLiteral("lines"), lines}, {QStringLiteral("arcs"), arcs}, {QStringLiteral("circles"), circles}});
    }
    if (made) {
        link = addBodyLink(g, before, false);
        areas = workOutAreas(g);
        curves = curveIndexOf(g, areas.stamp);
    }
    });
    if (made) {
        live = std::move(g);
        keepWorkedOut(sketch, live, std::move(areas), std::move(curves));
        const int snapshot = m_nextSnapshot++;
        m_snapshots[snapshot] = before;
        record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
                {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}},
               QStringLiteral("Projected %1 faces onto the sketch").arg(made));
        sketchesEdited();
    }
    return results;
}

QVariantMap Document::projectPartIntoSketch(int sketch, const QString &kind, int index) {
    return projectPart(sketch, kind, index, true);
}

// A box of edges and corners: all of them one step in the history (one Ctrl+Z takes the box
// back), the sketch redrawn and solved once at the end. Each result says whether that part went on.
QVariantList Document::projectPartsIntoSketch(int sketch, const QVariantList &parts) {
    QVariantList results;
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return results;
    const SketchGeometry before = found->second.geometry;
    int made = 0;
    for (const QVariant &v : parts) {
        const QVariantMap part = v.toMap();
        const QVariantMap r = projectPart(sketch, part.value(QStringLiteral("kind")).toString(),
                                          part.value(QStringLiteral("index")).toInt(), false);
        if (!r.contains(QStringLiteral("why")))
            ++made;
        results << QVariant(r);
    }
    if (made) {
        const int snapshot = m_nextSnapshot++;
        m_snapshots[snapshot] = before;
        const int link = addBodyLink(found->second.geometry, before, false);
        record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
                {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}},
               QStringLiteral("Projected %1 edges and points onto the sketch").arg(made));
        sketchesEdited();
    }
    return results;
}

QVariantMap Document::projectPart(int sketch, const QString &kind, int index, bool notify) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    auto refuse = [](const QString &why) { return QVariantMap{{QStringLiteral("why"), why}}; };
    if (bodyIsFuture())
        return refuse(QStringLiteral("The model is made after this sketch, so it can't be projected into it."));
    const bool wantPoint = kind == QLatin1String("point");
    if (!wantPoint && kind != QLatin1String("edge"))
        return refuse(QStringLiteral("Click an edge or a corner of the model."));
    if (wantPoint ? index < 0 || std::size_t(index) >= m_mesh.points.size() / 3
                  : index < 0 || std::size_t(index) >= m_mesh.edges.size())
        return refuse(QStringLiteral("Click an edge or a corner of the model."));
    Named &s = found->second;
    SketchGeometry &g = s.geometry;
    const QVector3D origin = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
    const QVector3D xAxis = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
    const QVector3D yAxis = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
    const auto flatten = [&](const QVector3D &w) {
        const QVector3D p = w - origin;
        return projection::Flat{QVector3D::dotProduct(p, xAxis), QVector3D::dotProduct(p, yAxis)};
    };
    // Exactly what the edge or corner is (owner, 2026-11-06), from the engine's own shape.
    {
        const std::vector<int> &owner = wantPoint ? m_pointBody : m_edgeBody;
        const int body = std::size_t(index) < owner.size() ? owner[std::size_t(index)] : 0;
        const int own = index - int(std::find(owner.begin(), owner.end(), body) - owner.begin());
        omamake::Placement place;
        planeAxes(s.plane, place.origin, place.x, place.y);
        std::vector<omamake::FlatPiece> pieces;
        std::string whyNot;
        const bool ok = body && m_engine->flatPart(omamake::BodyId(body), wantPoint ? 'p' : 'e', own, place, pieces, whyNot);
        if (!ok && whyNot != "this engine has no exact edges")
            return refuse(QStringLiteral("Project couldn't lay that %1 flat exactly: %2.")
                              .arg(wantPoint ? QStringLiteral("corner") : QStringLiteral("edge"), QString::fromStdString(whyNot)));
        if (ok) {
            const SketchGeometry before = g;
            PutCounts n;
            if (const QString nothing = putPiecesOnSketch(g, {pieces}, n); !nothing.isEmpty()) {
                g = before;
                return refuse(nothing);
            }
            const QString what = wantPoint ? QStringLiteral("a corner point") : n.lines ? QStringLiteral("an edge (a line)")
                               : n.circles ? QStringLiteral("an edge (a circle)") : n.arcs ? QStringLiteral("an edge (an arc)")
                               : n.curves ? QStringLiteral("an edge (a curve)") : QStringLiteral("an edge (a point)");
            const QString summary = QStringLiteral("Projected %1 onto the sketch").arg(what);
            if (notify) {
                const int snapshot = m_nextSnapshot++;
                m_snapshots[snapshot] = before;
                const int link = addBodyLink(g, before, false);
                record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
                        {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}}, summary);
                sketchesEdited();
            }
            return {{QStringLiteral("summary"), summary}, {QStringLiteral("points"), n.points}, {QStringLiteral("lines"), n.lines},
                    {QStringLiteral("arcs"), n.arcs}, {QStringLiteral("circles"), n.circles}, {QStringLiteral("curves"), n.curves}};
        }
    }
    // The Lite engine has only the mesh: read off the drawn edge's points.
    const double size = std::hypot(std::hypot(m_mesh.max[0] - m_mesh.min[0], m_mesh.max[1] - m_mesh.min[1]), m_mesh.max[2] - m_mesh.min[2]);
    const double tol = std::max(0.012, size / 25000);

    // The edge's points laid flat, without the ones that land on top of each other.
    std::vector<projection::Flat> p;
    if (wantPoint) {
        p.push_back(flatten(at(m_mesh.points, std::size_t(index))));
    } else {
        const auto &line = m_mesh.edges[std::size_t(index)];
        for (std::size_t i = 0; i < line.size() / 3; ++i) {
            const projection::Flat f = flatten(at(line, i));
            if (p.empty() || std::hypot(f.u - p.back().u, f.v - p.back().v) > 1e-6)
                p.push_back(f);
        }
    }
    if (p.empty())
        return refuse(QStringLiteral("That edge has no points."));
    const bool closed = p.size() > 2 && std::hypot(p.front().u - p.back().u, p.front().v - p.back().v) <= 1e-6;
    if (closed)
        p.pop_back();

    const SketchGeometry before = g;
    std::map<std::pair<long long, long long>, int> known;
    const auto cell = [](const projection::Flat &q) { return std::pair{std::llround(q.u * 1e5), std::llround(q.v * 1e5)}; };
    for (const int id : g.projectedPoints)
        if (g.points.count(id))
            known[cell({g.points[id].u, g.points[id].v})] = id;
    const auto pointAt = [&](const projection::Flat &q) {
        const auto [it, fresh] = known.try_emplace(cell(q), 0);
        if (fresh) {
            it->second = g.nextPoint++;
            g.points[it->second] = {q.u, q.v};
            g.projectedPoints.insert(it->second);
        }
        return it->second;
    };
    // The circle through three points; false when they're in a line.
    const auto circle = [](const projection::Flat &a, const projection::Flat &b, const projection::Flat &c, projection::Flat &centre) {
        const double d = 2 * (a.u * (b.v - c.v) + b.u * (c.v - a.v) + c.u * (a.v - b.v));
        if (std::abs(d) < 1e-9)
            return false;
        const double a2 = a.u * a.u + a.v * a.v, b2 = b.u * b.u + b.v * b.v, c2 = c.u * c.u + c.v * c.v;
        centre.u = (a2 * (b.v - c.v) + b2 * (c.v - a.v) + c2 * (a.v - b.v)) / d;
        centre.v = (a2 * (c.u - b.u) + b2 * (a.u - c.u) + c2 * (b.u - a.u)) / d;
        return true;
    };

    int points = 0, lines = 0, arcs = 0, circles = 0, curves = 0;
    const std::size_t n = p.size();
    if (n == 1) {                       // a corner, or an edge seen end-on
        const std::size_t had = g.points.size();
        pointAt(p[0]);
        points = int(g.points.size() - had);
    } else {
        // Straight when every point is within tol of the line between the ends.  A closed loop that
        // lands flat (a circle seen edge-on goes out and back along one line) is straight too, between
        // its two farthest-apart points.
        projection::Flat e0 = p.front(), e1 = p.back();
        if (closed) {
            const auto farthest = [&](const projection::Flat &from) {
                std::size_t best = 0;
                double most = -1;
                for (std::size_t i = 0; i < n; ++i) {
                    const double d = std::hypot(p[i].u - from.u, p[i].v - from.v);
                    if (d > most) { most = d; best = i; }
                }
                return p[best];
            };
            e0 = farthest(p.front());
            e1 = farthest(e0);
        }
        const double len = std::hypot(e1.u - e0.u, e1.v - e0.v);
        bool straight = len > 1e-9;
        for (std::size_t i = 0; straight && i < n; ++i)
            straight = std::abs((e1.u - e0.u) * (p[i].v - e0.v) - (e1.v - e0.v) * (p[i].u - e0.u)) / len <= tol * 2;
        projection::Flat c;
        const projection::Flat &mid = p[n / 2];
        const projection::Flat &last = closed ? p[n / 4] : p.back();
        bool round = !straight && n >= 4 && circle(p.front(), mid, last, c);
        bool arcCounter = false;     // the open arc runs counter-clockwise from the first point to the last
        double r = 0;
        if (round) {
            r = std::hypot(p.front().u - c.u, p.front().v - c.v);
            for (const projection::Flat &q : p)
                round = round && std::abs(std::hypot(q.u - c.u, q.v - c.v) - r) <= tol * 2;
            // A circle far bigger than the model is a near-straight run, not a circle.
            round = round && r <= size * 4;
            // An open arc runs one way round the centre: points that fold back on themselves are no arc.
            if (round && !closed) {
                double total = 0;
                bool up = false, down = false;
                for (std::size_t i = 1; i < n; ++i) {
                    double step = std::atan2(p[i].v - c.v, p[i].u - c.u) - std::atan2(p[i - 1].v - c.v, p[i - 1].u - c.u);
                    step = std::remainder(step, 2 * M_PI);
                    (step > 1e-9 ? up : down) = (step > 1e-9 ? up : down) || std::abs(step) > 1e-9;
                    total += step;
                }
                arcCounter = total > 0;
                round = !(up && down) && std::abs(total) <= 2 * M_PI;
            }
            if (round && closed) {      // a real closed circle spans about its own diameter
                double lo[2] = {p[0].u, p[0].v}, hi[2] = {p[0].u, p[0].v};
                for (const projection::Flat &q : p) {
                    lo[0] = std::min(lo[0], q.u); hi[0] = std::max(hi[0], q.u);
                    lo[1] = std::min(lo[1], q.v); hi[1] = std::max(hi[1], q.v);
                }
                round = std::max(hi[0] - lo[0], hi[1] - lo[1]) >= r * 1.6;
            }
        }
        if (straight) {
            const int a = pointAt(e0), b = pointAt(e1);
            if (a != b && !std::any_of(g.lines.begin(), g.lines.end(), [&](const auto &l) {
                    return (l.second.a == a && l.second.b == b) || (l.second.a == b && l.second.b == a); })) {
                g.lines[g.nextLine++] = {a, b};
                lines = 1;
            }
        } else if (round) {
            const bool newCentre = !known.count(cell(c));
            const int cid = pointAt(c);
            if (closed) {
                const int a = pointAt({c.u + r, c.v});
                if (!std::any_of(g.arcs.begin(), g.arcs.end(), [&](const auto &k) { return k.second.c == cid && k.second.circle(); })) {
                    g.arcs[g.nextArc++] = {cid, a, a};
                    circles = 1;
                }
            } else {
                // The arc runs counter-clockwise from a to b: whichever end comes first on that way round.
                const int a = pointAt(arcCounter ? p.front() : p.back()), b = pointAt(arcCounter ? p.back() : p.front());
                if (newCentre)
                    g.helperPoints.insert(cid);
                if (a != b && !std::any_of(g.arcs.begin(), g.arcs.end(), [&](const auto &k) {
                        return k.second.c == cid && k.second.a == a && k.second.b == b; })) {
                    g.arcs[g.nextArc++] = {cid, a, b};
                    arcs = 1;
                }
            }
        } else {
            // Any other curve: a smooth curve through up to 24 of its points, both ends included.
            SketchGeometry::Curve k;
            k.type = QStringLiteral("fitspline");
            const std::size_t count = std::min<std::size_t>(n, 24);
            for (std::size_t i = 0; i < count; ++i)
                k.points.push_back(pointAt(p[i * (n - 1) / (count - 1)]));
            if (closed)
                k.points.push_back(k.points.front());
            k.points.erase(std::unique(k.points.begin(), k.points.end()), k.points.end());
            // The same curve (its points the same way or the other way round) is never put on twice.
            const auto same = [&](const auto &o) {
                const auto &q = o.second.points;
                return q == k.points || std::equal(q.begin(), q.end(), k.points.rbegin(), k.points.rend());
            };
            if (k.points.size() >= 2 && !std::any_of(g.curves.begin(), g.curves.end(), same)) {
                g.curves[g.nextCurve++] = k;
                curves = 1;
            }
        }
    }
    if (!points && !lines && !arcs && !circles && !curves) {
        g = before;
        return refuse(QStringLiteral("That's already projected."));
    }
    QString what = wantPoint ? QStringLiteral("a corner point") : lines ? QStringLiteral("an edge (a line)")
                 : circles ? QStringLiteral("an edge (a circle)") : arcs ? QStringLiteral("an edge (an arc)")
                 : curves ? QStringLiteral("an edge (a curve)") : QStringLiteral("an edge (a point)");
    const QString summary = QStringLiteral("Projected %1 onto the sketch").arg(what);
    if (notify) {
        const int snapshot = m_nextSnapshot++;
        m_snapshots[snapshot] = before;
        const int link = addBodyLink(g, before, false);
        record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
                {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), link}}, summary);
        sketchesEdited();
    }
    return {{QStringLiteral("summary"), summary}, {QStringLiteral("points"), points}, {QStringLiteral("lines"), lines},
            {QStringLiteral("arcs"), arcs}, {QStringLiteral("circles"), circles}, {QStringLiteral("curves"), curves}};
}

QVariantMap Document::addSketchShape(int sketch, const QVariantMap &spec) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    Named &s = found->second;
    SketchGeometry &g = s.geometry;
    const SketchGeometry before = g;
    auto refuse = [&](const QString &why) {
        g = before;
        return QVariantMap{{QStringLiteral("why"), why}};
    };
    QJsonArray created, lineIds, arcIds, curveIds, constraintIds;
    QVariantList pointIds, lineList, arcList, curveList, constraintList;
    const QVariantList specPoints = spec.value(QStringLiteral("points")).toList();
    for (const QVariant &at : specPoints) {
        const int id = sketchPoint(s, at, created);
        if (!id)
            return refuse(QStringLiteral("That point is gone."));
        if (at.toMap().value(QStringLiteral("helper")).toBool())
            g.helperPoints.insert(id);
        pointIds << id;
    }
    // "p2" → this shape's third point, "l0" its first line, "a1" its second arc, "k0" its first
    // curve, "c0" its first constraint; plain numbers are ids already in the sketch.
    auto ref = [&](const QVariant &v) {
        const QString text = v.toString();
        if (v.typeId() == QMetaType::QString && !text.isEmpty() && text[0].isLetter()) {
            const int i = text.mid(1).toInt();
            const QChar k = text[0];
            const QVariantList &list = k == QLatin1Char('p') ? pointIds : k == QLatin1Char('l') ? lineList
                                     : k == QLatin1Char('a') ? arcList : k == QLatin1Char('k') ? curveList : constraintList;
            return list.value(i).toInt();
        }
        return v.toInt();
    };
    // Lines', arcs' and curves' ends are indexes into `points` (list an existing point there by its id).
    auto end = [&](const QVariant &v) { return v.typeId() == QMetaType::QString ? ref(v) : pointIds.value(v.toInt()).toInt(); };
    for (const QVariant &v : spec.value(QStringLiteral("lines")).toList()) {
        const QVariantList ends = v.toList();
        const int id = g.nextLine++;
        g.lines[id] = {end(ends.value(0)), end(ends.value(1))};
        if (ends.value(2).toBool())
            g.helperLines.insert(id);
        lineIds.append(id);
        lineList << id;
    }
    for (const QVariant &v : spec.value(QStringLiteral("arcs")).toList()) {
        const QVariantList k = v.toList();
        const int id = g.nextArc++;
        g.arcs[id] = {end(k.value(0)), end(k.value(1)), end(k.value(2))};
        if (k.value(3).toBool())
            g.helperArcs.insert(id);
        arcIds.append(id);
        arcList << id;
    }
    for (const QVariant &v : spec.value(QStringLiteral("curves")).toList()) {
        const QVariantMap m = v.toMap();
        SketchGeometry::Curve k;
        k.type = m.value(QStringLiteral("type")).toString();
        for (const QVariant &p : m.value(QStringLiteral("points")).toList())
            k.points.push_back(end(p));
        k.value = m.value(QStringLiteral("value")).toDouble();
        k.text = m.value(QStringLiteral("text")).toString();
        k.font = m.value(QStringLiteral("font")).toString();
        k.flags = m.value(QStringLiteral("flags")).toInt();
        for (const QVariant &code : m.value(QStringLiteral("path")).toList())
            k.path.push_back(code.toInt());
        k.anchor = m.value(QStringLiteral("anchor")).toDouble();
        const int id = g.nextCurve++;
        g.curves[id] = k;
        curveIds.append(id);
        curveList << id;
    }
    // Construction: everything new when the switch is on, except copies, which follow their originals.
    {
        const bool on = spec.value(QStringLiteral("construction")).toBool();
        for (const QVariant &v : lineList)
            if (on && !g.helperLines.count(v.toInt()))
                g.constructionLines.insert(v.toInt());
        for (const QVariant &v : arcList)
            if (on && !g.helperArcs.count(v.toInt()))
                g.constructionArcs.insert(v.toInt());
        for (const QVariant &v : curveList)
            if (on)
                g.constructionCurves.insert(v.toInt());
        for (const QVariant &v : spec.value(QStringLiteral("like")).toList()) {
            const QVariantMap m = v.toMap();
            const QString made = m.value(QStringLiteral("made")).toString();
            const int id = ref(made), from = m.value(QStringLiteral("from")).toInt();
            std::set<int> &marks = made.startsWith(QLatin1Char('l')) ? g.constructionLines
                                 : made.startsWith(QLatin1Char('a')) ? g.constructionArcs : g.constructionCurves;
            if (marks.count(from))
                marks.insert(id);
            else
                marks.erase(id);
        }
    }
    // Ends moved onto other points (Fillet, Trim…): {line | arc: id, end: "a" | "b" | "c", to: point}.
    std::set<int> seeds;
    for (const QJsonValue &v : created)
        seeds.insert(v.toInt());
    for (const QVariant &v : spec.value(QStringLiteral("rewire")).toList()) {
        const QVariantMap m = v.toMap();
        const QString which = m.value(QStringLiteral("end")).toString();
        const int to = ref(m.value(QStringLiteral("to")));
        if (m.contains(QStringLiteral("line"))) {
            const auto l = g.lines.find(ref(m.value(QStringLiteral("line"))));
            if (l != g.lines.end())
                (which == QLatin1String("a") ? l->second.a : l->second.b) = to;
        } else {
            const auto k = g.arcs.find(ref(m.value(QStringLiteral("arc"))));
            if (k != g.arcs.end())
                (which == QLatin1String("c") ? k->second.c : which == QLatin1String("a") ? k->second.a : k->second.b) = to;
        }
        seeds.insert(to);
    }
    for (const QVariant &v : spec.value(QStringLiteral("move")).toList()) {
        const QVariantMap m = v.toMap();
        const int id = ref(m.value(QStringLiteral("point")));
        if (g.points.count(id)) {
            g.points[id] = {m.value(QStringLiteral("u")).toDouble(), m.value(QStringLiteral("v")).toDouble()};
            seeds.insert(id);
        }
    }
    const QVariantMap remove = spec.value(QStringLiteral("remove")).toMap();
    for (const QVariant &v : remove.value(QStringLiteral("constraints")).toList())
        g.constraints.erase(ref(v));
    for (const QVariant &v : remove.value(QStringLiteral("lines")).toList()) {
        g.lines.erase(ref(v));
        g.helperLines.erase(ref(v));
        g.constructionLines.erase(ref(v));
    }
    for (const QVariant &v : remove.value(QStringLiteral("arcs")).toList()) {
        g.arcs.erase(ref(v));
        g.helperArcs.erase(ref(v));
        g.constructionArcs.erase(ref(v));
    }
    for (const QVariant &v : remove.value(QStringLiteral("curves")).toList()) {
        g.curves.erase(ref(v));
        g.constructionCurves.erase(ref(v));
    }
    // A point goes only when nothing drawn uses it any more.
    auto used = [&](int p) {
        for (const auto &[id, l] : g.lines)
            if (l.a == p || l.b == p)
                return true;
        for (const auto &[id, k] : g.arcs)
            if (k.c == p || k.a == p || k.b == p)
                return true;
        for (const auto &[id, k] : g.curves)
            if (std::find(k.points.begin(), k.points.end(), p) != k.points.end())
                return true;
        return false;
    };
    for (const QVariant &v : remove.value(QStringLiteral("points")).toList()) {
        const int p = ref(v);
        if (!used(p)) {
            g.points.erase(p);
            g.helperPoints.erase(p);
            g.projectedPoints.erase(p);
        }
    }
    for (const QVariant &v : spec.value(QStringLiteral("helpers")).toList())
        if (g.points.count(ref(v)))
            g.helperPoints.insert(ref(v));
    for (const QVariant &v : spec.value(QStringLiteral("constraints")).toList()) {
        const QVariantMap m = v.toMap();
        SketchGeometry::Constraint c(m.value(QStringLiteral("type")).toString(), ref(m.value(QStringLiteral("first"))),
                                     ref(m.value(QStringLiteral("second"))), m.value(QStringLiteral("u")).toDouble(),
                                     m.value(QStringLiteral("v")).toDouble());
        c.third = ref(m.value(QStringLiteral("third")));
        c.value = m.value(QStringLiteral("value")).toDouble();
        c.unit = m.value(QStringLiteral("unit")).toString();
        if (c.type == QLatin1String("tangentarcs") && !m.contains(QStringLiteral("u")) && g.arcs.count(c.first) && g.arcs.count(c.second)) {
            const auto a = g.point(g.arcs.at(c.first).c), b = g.point(g.arcs.at(c.second).c);
            const double d = std::hypot(b.u - a.u, b.v - a.v), r1 = g.radius(c.first), r2 = g.radius(c.second);
            c.u = std::abs(d - (r1 + r2)) <= std::abs(d - std::abs(r1 - r2)) ? 1 : 0;
        }
        const int id = g.nextConstraint++;
        g.constraints[id] = c;
        constraintIds.append(id);
        constraintList << id;
    }
    // Sketch Scale: dimensions take new values ({constraint, value}).
    for (const QVariant &v : spec.value(QStringLiteral("values")).toList()) {
        const QVariantMap m = v.toMap();
        const auto c = g.constraints.find(m.value(QStringLiteral("constraint")).toInt());
        if (c != g.constraints.end())
            c->second.value = m.value(QStringLiteral("value")).toDouble();
    }
    // Constraints on anything that's gone go too; a follower whose leader went keeps its value.
    const auto dropDangling = [&] {
        for (auto it = g.constraints.begin(); it != g.constraints.end();) {
            const QString made = SketchGeometry::kinds(it->second.type);
            const int ids[3] = {it->second.first, it->second.second, it->second.third};
            bool gone = false;
            for (int i = 0; i < made.size(); ++i)
                gone = gone || (made[i] == QLatin1Char('P') ? !g.hasPoint(ids[i])
                                : made[i] == QLatin1Char('A') ? !g.arcs.count(ids[i]) : !g.hasLine(ids[i]));
            if (it->second.type == QLatin1String("fix") && !g.points.count(it->second.first))
                gone = true;
            if (it->second.type == QLatin1String("curvature")) {
                const auto &k = it->second;
                gone = !g.curves.count(k.first) || (k.third == 1 ? !g.hasLine(k.second) : k.third == 2 ? !g.arcs.count(k.second)
                                                                                                        : !g.curves.count(k.second));
            }
            if (gone) {
                it = g.constraints.erase(it);
                continue;
            }
            if (it->second.follows() && !g.constraints.count(it->second.third)) {
                it->second.value = before.constraints.count(it->second.third) ? before.valueOf(it->second) : it->second.value;
                it->second.third = 0;
            }
            ++it;
        }
    };
    dropDangling();
    // Helpers (a polygon's circle, a chamfer's lost corner) live only for what they hold: once a
    // delete leaves one tied to nothing that's seen, it goes too; so does one whose point was deleted.
    if (!remove.isEmpty()) {
        std::set<int> deletedPoints;
        for (const QVariant &v : remove.value(QStringLiteral("points")).toList())
            deletedPoints.insert(ref(v));
        const auto seenUses = [](const SketchGeometry &in, int p) {
            for (const auto &[id, l] : in.lines)
                if (!in.helperLines.count(id) && (l.a == p || l.b == p))
                    return true;
            for (const auto &[id, k] : in.arcs)
                if (!in.helperArcs.count(id) && (k.c == p || k.a == p || k.b == p))
                    return true;
            for (const auto &[id, k] : in.curves)
                if (std::find(k.points.begin(), k.points.end(), p) != k.points.end())
                    return true;
            return false;
        };
        // Tied: something seen uses one of its points, or a constraint joins it to something seen.
        const auto tied = [&](const SketchGeometry &in, std::set<int> own, char kind, int id) {
            if (std::any_of(own.begin(), own.end(), [&](int p) { return seenUses(in, p); }))
                return true;
            for (const auto &[cid, c] : in.constraints) {
                const QString made = SketchGeometry::kinds(c.type);
                const int ids[3] = {c.first, c.second, c.third};
                bool mine = false, seen = false;
                for (int i = 0; i < made.size(); ++i) {
                    const char slot = char(made[i].toLatin1());
                    if ((slot == 'P' && own.count(ids[i])) || (slot == kind && ids[i] == id))
                        mine = true;
                    else if (slot == 'P' ? (in.points.count(ids[i]) && seenUses(in, ids[i]))
                             : slot == 'A' ? (in.arcs.count(ids[i]) && !in.helperArcs.count(ids[i]))
                                           : (in.lines.count(ids[i]) && !in.helperLines.count(ids[i])))
                        seen = true;
                }
                if (mine && seen)
                    return true;
            }
            return false;
        };
        bool swept = false;
        for (const int id : std::set<int>(g.helperArcs)) {
            if (!g.arcs.count(id))
                continue;
            const auto k = g.arcs.at(id);
            const std::set<int> own{k.c, k.a, k.b};
            const bool pointDeleted = deletedPoints.count(k.c) || deletedPoints.count(k.a);
            if (pointDeleted || (tied(before, own, 'A', id) && !tied(g, own, 'A', id))) {
                g.arcs.erase(id);
                g.helperArcs.erase(id);
                for (const int p : own)
                    if (!used(p)) {
                        g.points.erase(p);
                        g.helperPoints.erase(p);
                    }
                swept = true;
            }
        }
        for (const int id : std::set<int>(g.helperLines)) {
            if (!g.lines.count(id))
                continue;
            const auto l = g.lines.at(id);
            const std::set<int> own{l.a, l.b};
            if (tied(before, own, 'L', id) && !tied(g, own, 'L', id)) {
                g.lines.erase(id);
                g.helperLines.erase(id);
                for (const int p : own)
                    if (!used(p)) {
                        g.points.erase(p);
                        g.helperPoints.erase(p);
                    }
                swept = true;
            }
        }
        for (const int p : std::set<int>(g.helperPoints))
            if (!used(p) && tied(before, {p}, 'P', 0) && !tied(g, {p}, 'P', 0)) {
                g.points.erase(p);
                g.helperPoints.erase(p);
                swept = true;
            }
        for (const int p : deletedPoints)
            if (g.points.count(p) && !used(p)) {
                g.points.erase(p);
                g.helperPoints.erase(p);
            }
        if (swept)
            dropDangling();
    }
    for (int i = 0; i < specPoints.size(); ++i)
        holdSnap(g, pointIds[i].toInt(), specPoints[i], created, constraintIds);
    if (g.error() > 1e-6) {
        std::set<int> steady;
        for (const QVariant &v : spec.value(QStringLiteral("steady")).toList())
            steady.insert(ref(v));
        if (!g.solveNear(seeds, steady))
            return refuse(QStringLiteral("That can't hold with the constraints already there."));
    }
    const int snapshot = m_nextSnapshot++;
    m_snapshots[snapshot] = before;
    record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("snapshot"), snapshot},
            {QStringLiteral("lines"), lineIds}, {QStringLiteral("arcs"), arcIds}, {QStringLiteral("curves"), curveIds},
            {QStringLiteral("constraints"), constraintIds}, {QStringLiteral("new_points"), created},
            {QStringLiteral("tool"), spec.value(QStringLiteral("tool")).toString()}},   // which tool, for its icon
           spec.value(QStringLiteral("summary")).toString());
    sketchesEdited();
    return {{QStringLiteral("points"), pointIds}, {QStringLiteral("lines"), lineList}, {QStringLiteral("arcs"), arcList},
            {QStringLiteral("curves"), curveList}, {QStringLiteral("constraints"), constraintList}};
}

QStringList Document::fontFamilies() const {
    return QFontDatabase::families();
}

QVariantList Document::sketchTextInBox(const QString &text, const QString &font, int flags, double height, double w, double h) const {
    QVariantList out;
    for (const auto &shape : SketchGeometry::textInBox(text, font, flags, height, w, h)) {
        QVariantList path;
        for (const auto &p : shape)
            path << QVariantMap{{QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}};
        out << QVariant(path);
    }
    return out;
}

QVariantMap Document::sketchTextOnPath(int sketch, const QString &text, const QString &font, int flags, double height,
                                       const QVariantList &codes) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    SketchGeometry::Curve k;
    k.type = QStringLiteral("text");
    k.flags = flags;
    for (const QVariant &c : codes)
        k.path.push_back(c.toInt());
    bool closed = false;
    const auto chain = found->second.geometry.pathChain(k, closed);
    if (chain.size() < 2)
        return {};
    const auto laid = SketchGeometry::textAlong(text, font, flags, height, chain, closed);
    const auto list = [](const std::vector<SketchGeometry::Point> &path) {
        QVariantList out;
        for (const auto &p : path)
            out << QVariantMap{{QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}};
        return out;
    };
    QVariantList shapes;
    for (const auto &shape : laid.shapes)
        shapes << QVariant(list(shape));
    return {{QStringLiteral("shapes"), shapes}, {QStringLiteral("frame"), list(laid.frame)}};
}

QVariantList Document::sketchTextOutline(const QString &text, double height) const {
    QVariantList out;
    for (const auto &shape : SketchGeometry::textOutline(text, height)) {
        QVariantList path;
        for (const auto &p : shape)
            path << QVariantMap{{QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}};
        out << QVariant(path);
    }
    return out;
}

namespace {
const QString kTiedToBoth = QStringLiteral("That would tie projected geometry to the origin: they'd fight when the model moves.");
bool wouldTieBoth(SketchGeometry g, const QString &type, int first, int second, int third = 0) {
    if (g.projectedPoints.empty())
        return false;
    SketchGeometry::Constraint c(type, first, second);
    c.third = third;
    g.constraints[g.nextConstraint] = c;
    return g.tiedToBoth();
}
}

QString Document::addSketchConstraint(int sketch, const QString &type, int first, int second, int third, int keep) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return QStringLiteral("No sketch is open.");
    SketchGeometry &g = found->second.geometry;
    if (wouldTieBoth(g, type, first, second, third))
        return kTiedToBoth;
    if (type == QLatin1String("curvature"))
        return addCurvatureConstraint(found->second, sketch, first, second, third);
    if (type != QLatin1String("parallel") && type != QLatin1String("perpendicular") && type != QLatin1String("equal"))
        return addOtherConstraint(found->second, sketch, type, first, second, third, keep);
    if (!g.hasLine(first) || !g.hasLine(second) || first == second)
        return QStringLiteral("Select two lines first.");
    if (type == QLatin1String("equal") && (SketchGeometry::isReference(first) || SketchGeometry::isReference(second)))
        return QStringLiteral("An axis has no length to match.");
    const QString name = type == QLatin1String("parallel") ? QStringLiteral("Parallel")
                       : type == QLatin1String("equal")  ? QStringLiteral("Equal")
                                                         : QStringLiteral("Perpendicular");
    for (const auto &[id, c] : g.constraints)
        if (c.type == type && ((c.first == first && c.second == second) || (c.first == second && c.second == first)))
            return QStringLiteral("Those two lines are already %1.").arg(name.toLower());

    const std::map<int, SketchGeometry::Point> before = g.points;
    const int id = g.nextConstraint++;
    g.constraints[id] = {type, first, second};
    // The second line turns to meet the first, as in Fusion; when the second is held (a
    // rectangle's side), the first turns instead.
    if (!g.solve({g.line(first).a, g.line(first).b}) && (g.points = before, !g.solve())) {
        g.constraints.erase(id);
        g.nextConstraint--;
        g.points = before;
        return QStringLiteral("Those lines can't be made %1 with the constraints they already have.").arg(name.toLower());
    }
    QJsonArray moved;
    for (const auto &[pid, p] : before) {
        const auto &now = g.points[pid];
        if (std::abs(now.u - p.u) > 1e-12 || std::abs(now.v - p.v) > 1e-12)
            moved.append(QJsonObject{{QStringLiteral("id"), pid}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}});
    }
    record({{QStringLiteral("type"), QStringLiteral("constraint")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("id"), id}, {QStringLiteral("constraint"), type},
            {QStringLiteral("first"), first}, {QStringLiteral("second"), second},
            {QStringLiteral("moved"), moved}},   // where those points were, for Ctrl+Z
           QStringLiteral("Made %1 and %2 %3").arg(sketchPartName(found->second, QLatin1Char('L'), first),
                                                   sketchPartName(found->second, QLatin1Char('L'), second), name.toLower()));
    sketchesEdited();
    return {};
}

namespace {
QJsonArray movedSince(const SketchGeometry &g, const std::map<int, SketchGeometry::Point> &before);
}

// Everything but Parallel, Perpendicular and Equal (owner, 2026-10-29: the rest of Fusion's
// constraints, two at a time).
QString Document::addOtherConstraint(Named &named, int sketch, const QString &type, int first, int second, int third, int keep) {
    SketchGeometry &g = named.geometry;
    const QString made = SketchGeometry::kinds(type);
    if (made.isEmpty() || type == QLatin1String("fix") || SketchGeometry::Constraint(type, 0).isDimension())
        return QStringLiteral("There's no such constraint.");
    const int ids[3] = {first, second, third};
    auto label = [&](int i) { return sketchPartName(named, made[i], ids[i]); };
    for (int i = 0; i < made.size(); ++i)
        if (made[i] == QLatin1Char('P') ? !g.hasPoint(ids[i])
            : made[i] == QLatin1Char('A') ? !g.arcs.count(ids[i]) : !g.hasLine(ids[i]))
            return QStringLiteral("Those can't take that constraint.");
    // The origin and the axes never move, so some things can't be asked of them.
    const bool ref0 = SketchGeometry::isReference(first), ref1 = made.size() > 1 && SketchGeometry::isReference(second);
    if (ref0 && (made.size() == 1 || ref1))
        return made.size() == 1 ? QStringLiteral("The axes are already level and upright.")
                                : QStringLiteral("Those are both part of the origin: they're already where they are.");
    if (type == QLatin1String("midpoint") && ref1)
        return QStringLiteral("An axis has no middle: pick a line.");
    if (type == QLatin1String("symmetrylines") && (ref0 || ref1))
        return QStringLiteral("An axis can be the mirror line, but not one of the pair.");
    if (made.size() >= 2 && made[0] == made[1] && first == second)
        return QStringLiteral("Pick two different ones.");
    for (const auto &[id, c] : g.constraints)
        if (c.type == type && c.third == third
            && ((c.first == first && c.second == second) || (made[0] == made[1] && c.first == second && c.second == first)))
            return QStringLiteral("That's already there.");

    const auto endsOf = [&](int line) { const auto l = g.line(line); return std::set<int>{l.a, l.b}; };
    const auto arcPoints = [&](int arc) { const auto &k = g.arcs.at(arc); return std::set<int>{k.c, k.a, k.b}; };
    SketchGeometry::Constraint c(type, first, second);
    c.third = third;
    QString summary;
    if (type == QLatin1String("horizontal") || type == QLatin1String("vertical")) {
        summary = QStringLiteral("Made %1 %2").arg(label(0), type);
    } else if (type == QLatin1String("horizontalpoints") || type == QLatin1String("verticalpoints")) {
        summary = QStringLiteral("Lined up %1 and %2 %3").arg(label(0), label(1),
                      type == QLatin1String("horizontalpoints") ? QStringLiteral("level") : QStringLiteral("one above the other"));
    } else if (type == QLatin1String("coincident")) {
        for (const auto &[lid, l] : g.lines)
            if ((l.a == first && l.b == second) || (l.a == second && l.b == first))
                return QStringLiteral("Those are the two ends of Line%1: they can't meet.").arg(lid);
        summary = QStringLiteral("Made %1 coincident with %2").arg(label(0), label(1));
    } else if (type == QLatin1String("pointonline")) {
        if (endsOf(second).count(first))
            return QStringLiteral("That point is already on that line (it's one of its ends).");
        summary = QStringLiteral("Put %1 on %2").arg(label(0), label(1));
    } else if (type == QLatin1String("midpoint")) {
        if (endsOf(second).count(first))
            return QStringLiteral("An end of a line can't be its own midpoint.");
        summary = QStringLiteral("Put %1 at the midpoint of %2").arg(label(0), label(1));
    } else if (type == QLatin1String("collinear")) {
        summary = QStringLiteral("Made %1 and %2 collinear").arg(label(0), label(1));
    } else if (type == QLatin1String("symmetry") || type == QLatin1String("symmetrylines")) {
        if (third == first || third == second)
            return QStringLiteral("Pick a different line to mirror across.");
        const std::set<int> axis = endsOf(third);
        if (type == QLatin1String("symmetry") && (axis.count(first) || axis.count(second)))
            return QStringLiteral("A point on the mirror line can't mirror another point.");
        if (type == QLatin1String("symmetrylines")) {
            // Pair the ends the way they nearly mirror already.
            const auto l = g.line(first), m = g.line(second), x = g.line(third);
            const auto o = g.point(x.a), e = g.point(x.b);
            const double dx = e.u - o.u, dy = e.v - o.v, len2 = dx * dx + dy * dy;
            if (len2 < 1e-18)
                return QStringLiteral("The mirror line has no length.");
            auto mirror = [&](const SketchGeometry::Point &p) {
                const double s = ((p.u - o.u) * dx + (p.v - o.v) * dy) / len2;
                const double fu = o.u + dx * s, fv = o.v + dy * s;
                return SketchGeometry::Point{2 * fu - p.u, 2 * fv - p.v};
            };
            auto gap = [&](int p, int q) {
                const auto mp = mirror(g.point(p));
                const auto pq = g.point(q);
                return std::hypot(mp.u - pq.u, mp.v - pq.v);
            };
            c.u = gap(l.a, m.a) + gap(l.b, m.b) <= gap(l.a, m.b) + gap(l.b, m.a) ? 0 : 1;
        }
        summary = QStringLiteral("Made %1 and %2 symmetric about %3").arg(label(0), label(1), label(2));
    } else if (type == QLatin1String("tangent")) {
        summary = QStringLiteral("Made %1 tangent to %2").arg(label(0), label(1));
    } else if (type == QLatin1String("tangentarcs")) {
        // Touching from outside, or one inside the other: whichever they're nearer now.
        const auto a = g.point(g.arcs.at(first).c), b = g.point(g.arcs.at(second).c);
        const double d = std::hypot(b.u - a.u, b.v - a.v), r1 = g.radius(first), r2 = g.radius(second);
        c.u = std::abs(d - (r1 + r2)) <= std::abs(d - std::abs(r1 - r2)) ? 1 : 0;
        summary = QStringLiteral("Made %1 tangent to %2").arg(label(0), label(1));
    } else if (type == QLatin1String("concentric")) {
        summary = QStringLiteral("Made %1 and %2 concentric").arg(label(0), label(1));
    } else if (type == QLatin1String("equalradius")) {
        summary = QStringLiteral("Made %1 and %2 equal").arg(label(0), label(1));
    } else if (type == QLatin1String("pointonarc")) {
        if (arcPoints(second).count(first) && g.arcs.at(second).c != first)
            return QStringLiteral("That point is already on it (it's one of its ends).");
        if (g.arcs.at(second).c == first)
            return QStringLiteral("A centre can't be on its own curve.");
        summary = QStringLiteral("Put %1 on %2").arg(label(0), label(1));
    } else {
        return QStringLiteral("There's no such constraint.");
    }

    const std::map<int, SketchGeometry::Point> before = g.points;
    const int id = g.nextConstraint++;
    g.constraints[id] = c;
    const std::vector<int> touched = g.pointsOf(c);
    // The first thing picked stays put where it can (Fusion moves the second to the first).
    std::set<int> steady;
    const int kept = keep == 1 && made.size() > 1 ? 1 : 0;
    if (made.size() > 1)
        steady = made[kept] == QLatin1Char('P') ? std::set<int>{ids[kept]}
               : made[kept] == QLatin1Char('A') ? arcPoints(ids[kept]) : endsOf(ids[kept]);
    if (made.size() == 3)
        for (int p : endsOf(third))
            steady.insert(p);              // and the mirror line stays where it is
    // Tangent: the circle or arc that isn't kept slides over whole until it touches, keeping its
    // size, so it can then be dragged round the other (owner, 2026-10-30: the solve alone grew
    // it and swung it level with the first). Not when one of its points is fixed in place.
    const bool slides = type == QLatin1String("tangentarcs") || (type == QLatin1String("tangent") && kept == 0);
    const int moving = type == QLatin1String("tangent") ? second : ids[1 - kept];
    bool pinned = false;
    for (const auto &[cid, k] : g.constraints)
        if (slides && k.type == QLatin1String("fix") && arcPoints(moving).count(k.first))
            pinned = true;
    if (slides && !pinned)
        g.touch(c, moving);
    const bool joining = type == QLatin1String("coincident");
    g.directOnly = joining;
    bool holds = g.solveNear({touched.begin(), touched.end()}, steady);
    g.directOnly = false;
    if (!holds && joining) {
        g.constraints.erase(id);
        const bool slid = g.slideTogether(ids[1 - kept], ids[kept]) || g.slideTogether(ids[kept], ids[1 - kept]);
        g.constraints[id] = c;
        holds = slid && g.solveNear({touched.begin(), touched.end()}, steady);
        if (!holds) {
            g.points = before;
            holds = g.solveNear({touched.begin(), touched.end()}, steady);
        }
    }
    if (!holds) {
        g.constraints.erase(id);
        g.nextConstraint--;
        g.points = before;
        return QStringLiteral("That can't hold with the constraints already there.");
    }
    record({{QStringLiteral("type"), QStringLiteral("constraint")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("id"), id}, {QStringLiteral("constraint"), type},
            {QStringLiteral("first"), first}, {QStringLiteral("second"), second}, {QStringLiteral("third"), third},
            {QStringLiteral("moved"), movedSince(g, before)}},
           summary);
    sketchesEdited();
    return {};
}

namespace {

// Where the points that moved since `before` were then (for Ctrl+Z).
QJsonArray movedSince(const SketchGeometry &g, const std::map<int, SketchGeometry::Point> &before) {
    QJsonArray moved;
    for (const auto &[pid, p] : before) {
        const auto now = g.points.find(pid);
        if (now != g.points.end() && (std::abs(now->second.u - p.u) > 1e-12 || std::abs(now->second.v - p.v) > 1e-12))
            moved.append(QJsonObject{{QStringLiteral("id"), pid}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}});
    }
    return moved;
}

// An angle dimension's corner, in sketch mm, for drawing its arc (owner, 2026-10-30): where
// the two lines cross (or would), each line's direction (start to end) and both ends of each.
// "parallel" when they don't cross; then "cross" is between their middles. "axis1"/"axis2": that
// one is an axis (endless, so it never needs a line drawn out to the arc).
QVariantMap angleFrame(const SketchGeometry &g, int first, int second) {
    const SketchGeometry::Point a = g.point(g.line(first).a), b = g.point(g.line(first).b);
    const SketchGeometry::Point c = g.point(g.line(second).a), d = g.point(g.line(second).b);
    const double l1 = std::hypot(b.u - a.u, b.v - a.v), l2 = std::hypot(d.u - c.u, d.v - c.v);
    if (l1 < 1e-9 || l2 < 1e-9)
        return {};
    const double x1 = (b.u - a.u) / l1, y1 = (b.v - a.v) / l1, x2 = (d.u - c.u) / l2, y2 = (d.v - c.v) / l2;
    const double den = x1 * y2 - y1 * x2;
    double xu = (a.u + b.u + c.u + d.u) / 4, xv = (a.v + b.v + c.v + d.v) / 4;
    const bool parallel = std::abs(den) < 1e-6;
    if (!parallel) {
        const double t = ((c.u - a.u) * y2 - (c.v - a.v) * x2) / den;
        xu = a.u + x1 * t;
        xv = a.v + y1 * t;
    }
    return {{QStringLiteral("parallel"), parallel}, {QStringLiteral("cross"), QVariantList{xu, xv}},
            {QStringLiteral("e1"), QVariantList{x1, y1}}, {QStringLiteral("e2"), QVariantList{x2, y2}},
            {QStringLiteral("ends1"), QVariantList{a.u, a.v, b.u, b.v}},
            {QStringLiteral("ends2"), QVariantList{c.u, c.v, d.u, d.v}},
            {QStringLiteral("axis1"), first < 0}, {QStringLiteral("axis2"), second < 0}};
}

} // namespace

// Curvature (G2, owner 2026-11-02): a spline's end runs on from a line, an arc or another spline's
// end, where they meet, in the same direction and with the same bend. first: the spline that
// adjusts; second: what it joins (third: 1 line, 2 arc, 3 spline); the second stays put.
QString Document::addCurvatureConstraint(Named &named, int sketch, int first, int second, int third) {
    SketchGeometry &g = named.geometry;
    const auto isSpline = [&](int id) {
        return g.curves.count(id) && (g.curves.at(id).type == QLatin1String("fitspline") || g.curves.at(id).type == QLatin1String("controlspline"));
    };
    if (!isSpline(first))
        return QStringLiteral("Curvature needs a spline: pick one by its curve.");
    if (third == 1 ? !g.lines.count(second) : third == 2 ? !g.arcs.count(second) : !isSpline(second))
        return third == 1 && SketchGeometry::isReference(second)
                   ? QStringLiteral("An axis can't be bent to meet a spline: pick a line you drew.")
                   : QStringLiteral("Curvature joins a spline to a line, an arc or another spline.");
    if (third == 3 && first == second)
        return QStringLiteral("Pick two different ones.");
    if (third == 2 && g.arcs.at(second).circle())
        return QStringLiteral("A circle has no ends to join: pick an arc.");
    // The two ends that meet: the same point, tied by Coincident, or on top of each other.
    const auto endsOf = [&](int kind, int id) -> std::pair<int, int> {
        if (kind == 1)
            return {g.lines.at(id).a, g.lines.at(id).b};
        if (kind == 2)
            return {g.arcs.at(id).a, g.arcs.at(id).b};
        return {g.curves.at(id).points.front(), g.curves.at(id).points.back()};
    };
    const auto tied = [&](int p, int q) {
        if (p == q)
            return true;
        for (const auto &[cid, c] : g.constraints)
            if (c.type == QLatin1String("coincident") && !c.driven && ((c.first == p && c.second == q) || (c.first == q && c.second == p)))
                return true;
        return false;
    };
    const auto mine = endsOf(3, first), theirs = endsOf(third, second);
    int bestU = -1, bestV = -1;
    double bestGap = 1e300;
    for (int u = 0; u < 2; ++u)
        for (int v = 0; v < 2; ++v) {
            const int p = u ? mine.second : mine.first, q = v ? theirs.second : theirs.first;
            const auto a = g.point(p), b = g.point(q);
            const double gap = std::hypot(a.u - b.u, a.v - b.v);
            if ((tied(p, q) || gap < 1e-4) && gap < bestGap) {
                bestGap = gap;
                bestU = u;
                bestV = v;
            }
        }
    if (bestU < 0)
        return QStringLiteral("Curvature joins two curves where their ends meet. Put the ends together first (Coincident), then Curvature.");
    SketchGeometry::Constraint c(QStringLiteral("curvature"), first, second, bestU, bestV);
    c.third = third;
    for (const auto &[cid, k] : g.constraints)
        if (k.type == c.type && k.third == third && ((k.first == first && k.second == second && k.u == c.u && k.v == c.v)))
            return QStringLiteral("That's already there.");
    if (g.leaveDot(c) > 0.3)
        return QStringLiteral("They fold back over each other at that join, so they can't run on smoothly. Curvature needs them to leave the join in opposite directions.");

    const std::map<int, SketchGeometry::Point> before = g.points;
    const int id = g.nextConstraint++;
    g.constraints[id] = c;
    const std::vector<int> touched = g.pointsOf(c);
    std::set<int> steady;                              // what it joins stays where it is, the spline gives way
    if (third == 1) {
        steady = {g.lines.at(second).a, g.lines.at(second).b};
    } else if (third == 2) {
        const auto &k = g.arcs.at(second);
        steady = {k.c, k.a, k.b};
    } else {
        for (int p : g.curves.at(second).points)
            steady.insert(p);
    }
    bool holds = g.solveNear({touched.begin(), touched.end()}, steady);
    if (holds && g.leaveDot(c) > 0)
        holds = false;
    if (!holds) {
        g.constraints.erase(id);
        g.nextConstraint--;
        g.points = before;
        return QStringLiteral("That can't hold with the constraints already there.");
    }
    const QString what = third == 1 ? QStringLiteral("Line%1").arg(second) : third == 2 ? QStringLiteral("Arc%1").arg(second)
                                                                                         : QStringLiteral("Spline%1").arg(second);
    record({{QStringLiteral("type"), QStringLiteral("constraint")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("id"), id}, {QStringLiteral("constraint"), QStringLiteral("curvature")},
            {QStringLiteral("first"), first}, {QStringLiteral("second"), second}, {QStringLiteral("third"), third},
            {QStringLiteral("moved"), movedSince(g, before)}},
           QStringLiteral("Made Spline%1 curvature-continuous with %2 (same direction and bend at their join)").arg(first).arg(what));
    sketchesEdited();
    return {};
}


QVariantMap Document::sketchMeasure(int sketch, const QString &type, int first, int second, bool otherSide) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    double value = 0;
    SketchGeometry::Point a, b;
    if (!found->second.geometry.measure(type, first, second, value, a, b))
        return {};
    if (type == QLatin1String("lineline") && !found->second.geometry.parallel(first, second))
        return {{QStringLiteral("why"), notParallel()}};
    if (type == QLatin1String("angle") && otherSide)
        value = M_PI - value;
    const Named &s = found->second;
    QVariantMap out{{QStringLiteral("value"), value},
                    {QStringLiteral("a"), onSketch(s, a.u, a.v)}, {QStringLiteral("b"), onSketch(s, b.u, b.v)}};
    if (type == QLatin1String("angle"))
        out.insert(QStringLiteral("frame"), angleFrame(s.geometry, first, second));
    return out;
}

QVariantList Document::sketchDimensions(int sketch) const {
    QVariantList out;
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return out;
    const Named &s = found->second;
    const SketchGeometry &g = shownGeometry(sketch, s.geometry);      // part way through a glide: where it is now
    for (const auto &[id, c] : g.constraints) {
        double now = 0;
        SketchGeometry::Point a, b;
        if (!c.isDimension() || c.follows() || !g.measure(c.type, c.first, c.second, now, a, b))
            continue;
        // A gap between lines is shown a quarter of the way along them, not at the middle, so
        // the two gaps of a rectangle don't sit on top of each other in its centre.
        if (c.type == QLatin1String("lineline")) {
            const auto l = g.line(c.second);
            const SketchGeometry::Point p = g.point(l.a), q = g.point(l.b);
            const double du = (p.u - q.u) / 4, dv = (p.v - q.v) / 4;
            a = {a.u + du, a.v + dv};
            b = {b.u + du, b.v + dv};
        }
        QVariantMap d{{QStringLiteral("id"), id}, {QStringLiteral("type"), c.type},
                           {QStringLiteral("value"), c.driven ? g.valueOf(c) : c.value}, {QStringLiteral("unit"), c.unit},
                           {QStringLiteral("driven"), c.driven},
                           {QStringLiteral("expr"), c.expr}, {QStringLiteral("expr_flip"), c.exprFlip},
                           {QStringLiteral("a"), onSketch(s, a.u, a.v)}, {QStringLiteral("b"), onSketch(s, b.u, b.v)},
                           {QStringLiteral("mid_u"), (a.u + b.u) / 2}, {QStringLiteral("mid_v"), (a.v + b.v) / 2},
                           {QStringLiteral("placed"), c.labelPlaced},
                           {QStringLiteral("label_u"), c.labelU}, {QStringLiteral("label_v"), c.labelV}};
        // An angle: its corner, and which side of it the value means (u -1: the first line
        // against the second taken end to start). Its label_u/v are along the two lines from
        // the corner, so it keeps to its side of the corner as the lines turn.
        if (c.type == QLatin1String("angle")) {
            d.insert(QStringLiteral("frame"), angleFrame(g, c.first, c.second));
            d.insert(QStringLiteral("side"), c.u < 0 ? -1 : 1);
        }
        out << d;
    }
    return out;
}

// placed false: an angle's side of its corner only (where it was made), not a place.
void Document::placeDimensionLabel(int sketch, int constraint, double u, double v, bool placed) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return;
    const auto c = found->second.geometry.constraints.find(constraint);
    if (c == found->second.geometry.constraints.end() || !c->second.isDimension())
        return;
    c->second.labelPlaced = placed;
    c->second.labelU = u;
    c->second.labelV = v;
    sketchesEdited();
}

// Would this dimension be driven (the others already decide it)? Asked before the value box opens.
bool Document::dimensionIsDriven(int sketch, const QString &type, int first, int second, bool otherSide) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return false;
    SketchGeometry::Constraint c{type, first, second};
    if (type == QLatin1String("angle") && otherSide)
        c.u = -1;
    return found->second.geometry.redundant(c);
}

QString Document::addSketchDimension(int sketch, const QString &type, int first, int second, double value,
                                     const QString &unit, const QString &label, bool otherSide, const QString &expr) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return QStringLiteral("No sketch is open.");
    SketchGeometry &g = found->second.geometry;
    if (wouldTieBoth(g, type, first, second))
        return kTiedToBoth;
    double now = 0;
    SketchGeometry::Point a, b;
    if (!g.measure(type, first, second, now, a, b))
        return QStringLiteral("Pick a line, or two points, or a point and a line, or two parallel lines.");
    if (type == QLatin1String("lineline") && !g.parallel(first, second))
        return notParallel();
    if (!(value > 1e-6))
        return QStringLiteral("A dimension has to be more than zero.");
    for (const auto &[id, c] : g.constraints)
        if (c.type == type && ((c.first == first && c.second == second) || (c.first == second && c.second == first)))
            return QStringLiteral("That's already dimensioned: double-click its value to change it.");

    const std::map<int, SketchGeometry::Point> before = g.points;
    const int id = g.nextConstraint++;
    SketchGeometry::Constraint c{type, first, second};
    c.value = value;
    c.unit = unit;
    c.expr = expr;
    if (type == QLatin1String("angle") && otherSide)
        c.u = -1;
    // The others already decide it (owner, t88u): a driven dimension, it shows what it is and holds nothing.
    if (g.redundant(c)) {
        c.driven = true;
        c.value = now;
        c.expr.clear();
        g.constraints[id] = c;
        const QString made = SketchGeometry::kinds(type);
        const QString what = made.size() == 1 ? sketchPartName(found->second, made[0], first)
                                              : QStringLiteral("%1 to %2").arg(sketchPartName(found->second, made[0], first),
                                                                              sketchPartName(found->second, made[1], second));
        record({{QStringLiteral("type"), QStringLiteral("constraint")}, {QStringLiteral("sketch"), sketch},
                {QStringLiteral("id"), id}, {QStringLiteral("constraint"), type},
                {QStringLiteral("first"), first}, {QStringLiteral("second"), second},
                {QStringLiteral("moved"), QJsonArray()}},
               QStringLiteral("Dimensioned %1: (%2) driven by the other dimensions").arg(what, label));
        sketchesEdited();
        return {};
    }
    g.constraints[id] = c;
    const std::vector<int> touched = g.pointsOf(c);
    if (!g.solveNear({touched.begin(), touched.end()})) {
        g.constraints.erase(id);
        g.nextConstraint--;
        g.points = before;
        return QStringLiteral("It can't be %1 with the constraints already there.").arg(label);
    }
    const QString made = SketchGeometry::kinds(type);
    const QString what = made.size() == 1 ? sketchPartName(found->second, made[0], first)
                                          : QStringLiteral("%1 to %2").arg(sketchPartName(found->second, made[0], first),
                                                                          sketchPartName(found->second, made[1], second));
    record({{QStringLiteral("type"), QStringLiteral("constraint")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("id"), id}, {QStringLiteral("constraint"), type},
            {QStringLiteral("first"), first}, {QStringLiteral("second"), second},
            {QStringLiteral("moved"), movedSince(g, before)}},
           QStringLiteral("Dimensioned %1: %2").arg(what, label));
    sketchesEdited();
    return {};
}

QString Document::setSketchDimension(int sketch, int constraint, double value, const QString &unit, const QString &label,
                                     const QString &expr, bool exprFlip) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return QStringLiteral("No sketch is open.");
    SketchGeometry &g = found->second.geometry;
    const auto c = g.constraints.find(constraint);
    if (c == g.constraints.end() || !c->second.isDimension())
        return QStringLiteral("That dimension is gone.");
    if (c->second.driven)
        return QStringLiteral("That one is driven by the other dimensions, so it can't be typed. Change those instead.");
    if (!(value > 1e-6))
        return QStringLiteral("A dimension has to be more than zero.");
    const std::map<int, SketchGeometry::Point> before = g.points;
    const double oldValue = c->second.value;
    const QString oldUnit = c->second.unit, oldExpr = c->second.expr;
    const bool oldFlip = c->second.exprFlip;
    c->second.value = value;
    c->second.unit = unit;
    c->second.expr = expr;
    c->second.exprFlip = !expr.isEmpty() && exprFlip;
    const std::vector<int> touched = g.pointsOf(c->second);
    if (!g.solveNear({touched.begin(), touched.end()})) {
        c->second.value = oldValue;
        c->second.unit = oldUnit;
        c->second.expr = oldExpr;
        c->second.exprFlip = oldFlip;
        g.points = before;
        return QStringLiteral("It can't be %1 with the constraints already there.").arg(label);
    }
    record({{QStringLiteral("type"), QStringLiteral("dimension_value")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("id"), constraint}, {QStringLiteral("value"), oldValue}, {QStringLiteral("unit"), oldUnit},
            {QStringLiteral("expr"), oldExpr}, {QStringLiteral("expr_flip"), oldFlip},
            {QStringLiteral("moved"), movedSince(g, before)}},
           expr.isEmpty() ? QStringLiteral("Changed a dimension to %1").arg(label)
                          : QStringLiteral("Changed a dimension to %1 = %2").arg(expr, label));
    sketchesEdited();
    return {};
}

void Document::testMouse(QObject *window, const QString &kind, double x, double y, int modifiers) {
    if (!qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
        return;
    auto *w = qobject_cast<QQuickWindow *>(window);
    if (!w)
        return;
    const QPointF at(x, y);
    // "double": the double-click a second press makes (sent between that press and its release).
    const bool dbl = kind == QLatin1String("double");
    // "drag": a move with the left button held (between a press and its release).
    const bool press = kind == QLatin1String("press") || dbl, release = kind == QLatin1String("release"), drag = kind == QLatin1String("drag");
    QMouseEvent ev(dbl ? QEvent::MouseButtonDblClick : press ? QEvent::MouseButtonPress : release ? QEvent::MouseButtonRelease : QEvent::MouseMove,
                   at, w->mapToGlobal(at), press || release ? Qt::LeftButton : Qt::NoButton, press || drag ? Qt::LeftButton : Qt::NoButton,
                   Qt::KeyboardModifiers(modifiers));
    const bool ok = QCoreApplication::sendEvent(w, &ev);
    Q_UNUSED(ok)
}

// Test-only (env OMAMAKE_TEST_INPUT): one key press and release sent to the window, so Enter in a
// field can be tried the way a keyboard does it.
namespace {
std::atomic<int> g_testSaves{0};
}
void Document::testSaveImage(const QVariant &image, const QString &path) const {
    if (!qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
        return;
    const QImage picture = image.value<QImage>();
    if (picture.isNull())
        return;
    ++g_testSaves;
    QThreadPool::globalInstance()->start(guarded("test picture saved", [picture, path] { picture.save(path); --g_testSaves; }));
}
int Document::testSavesPending() const {
    return g_testSaves.load();
}
QVariantList Document::testExtrudeLog(bool clear) {
    QVariantList out = m_testExtrudeLog;
    if (clear)
        m_testExtrudeLog.clear();
    return out;
}
void Document::testKey(QObject *window, int key, const QString &text, int modifiers) {
    if (!qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
        return;
    auto *w = qobject_cast<QQuickWindow *>(window);
    if (!w)
        return;
    // The keys held as the window system would say (ModifierKeys asks it): a key typed with Ctrl/Shift holds
    // them; Ctrl or Shift's own press and release ("down" / "up" for only that half) set and clear theirs; and
    // testHeld sets them alone, as a release that never came.
    QObject *app = QCoreApplication::instance();
    const int held = app->property("omamakeTestModifiers").toInt();
    const int bit = key == Qt::Key_Control ? int(Qt::ControlModifier) : key == Qt::Key_Shift ? int(Qt::ShiftModifier) : 0;
    if (bit && (text == QLatin1String("down") || text == QLatin1String("up"))) {
        const bool press = text == QLatin1String("down");
        app->setProperty("omamakeTestModifiers", press ? held | bit : held & ~bit);
        QWindowSystemInterface::handleKeyEvent<QWindowSystemInterface::SynchronousDelivery>(w, press ? QEvent::KeyPress : QEvent::KeyRelease, key,
                                                                                           Qt::KeyboardModifiers(modifiers), QString());
        return;
    }
    // Through the window system path, as a real keyboard does, so shortcuts (Enter) fire too. A real keyboard
    // reaches only the focused window, and a window's Shortcuts (E, Shift+F...) fire only there; the test
    // window is shown unfocused, so it's given the focus first (GB-055).
    if (QGuiApplication::focusWindow() != w)
        QWindowSystemInterface::handleFocusWindowChanged<QWindowSystemInterface::SynchronousDelivery>(w, Qt::ActiveWindowFocusReason);
    QWindowSystemInterface::handleKeyEvent<QWindowSystemInterface::SynchronousDelivery>(w, QEvent::KeyPress, key, Qt::KeyboardModifiers(modifiers), text);
    QWindowSystemInterface::handleKeyEvent<QWindowSystemInterface::SynchronousDelivery>(w, QEvent::KeyRelease, key, Qt::KeyboardModifiers(modifiers), text);
    app->setProperty("omamakeTestModifiers", bit ? held & ~bit : modifiers & int(Qt::ControlModifier | Qt::ShiftModifier));
}

// Test-only: the keys the window system says are held, alone, with no key event (a release that never came).
void Document::testHeld(int modifiers) {
    if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
        QCoreApplication::instance()->setProperty("omamakeTestModifiers", modifiers);
}

// Changes a text's words, font, size or look (owner, 2026-11-02): `props` holds any of text, font,
// flags, height. One undoable history step, holding what it was.
QString Document::editSketchText(int sketch, int curve, const QVariantMap &props) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return QStringLiteral("No sketch is open.");
    SketchGeometry &g = found->second.geometry;
    const auto k = g.curves.find(curve);
    if (k == g.curves.end() || k->second.type != QLatin1String("text"))
        return QStringLiteral("That isn't a text.");
    SketchGeometry::Curve &c = k->second;
    const QJsonObject was{{QStringLiteral("id"), curve}, {QStringLiteral("text"), c.text}, {QStringLiteral("font"), c.font},
                          {QStringLiteral("flags"), c.flags}, {QStringLiteral("height_mm"), c.value},
                          {QStringLiteral("anchor"), c.anchor}};
    const QString text = props.contains(QStringLiteral("text")) ? props.value(QStringLiteral("text")).toString() : c.text;
    if (text.trimmed().isEmpty())
        return QStringLiteral("A text needs some words.");
    const QString font = props.contains(QStringLiteral("font")) ? props.value(QStringLiteral("font")).toString() : c.font;
    int flags = props.contains(QStringLiteral("flags")) ? props.value(QStringLiteral("flags")).toInt() : c.flags;
    double anchor = c.anchor;
    if (!c.path.empty()) {                   // a dragged anchor stays; Flip turns the path round, so it turns with it
        flags = (flags & ~SketchGeometry::TextAnchored) | (c.flags & SketchGeometry::TextAnchored);
        if ((flags & SketchGeometry::TextFlip) != (c.flags & SketchGeometry::TextFlip) && (c.flags & SketchGeometry::TextAnchored)) {
            double total = 0;
            bool closed = false;
            g.textPathPosition(c, {0, 0}, total, closed);
            anchor = total - c.anchor;
        }
    }
    const double height = props.contains(QStringLiteral("height")) ? props.value(QStringLiteral("height")).toDouble() : c.value;
    if (text == c.text && font == c.font && flags == c.flags && std::abs(height - c.value) < 1e-9)
        return {};
    c.anchor = anchor;
    c.text = text;
    c.font = font;
    c.flags = flags;
    c.value = std::max(height, 1e-3);
    recordTextEdit(sketch, curve, was, QStringLiteral("Edited the text \"%1\"").arg(text), QStringLiteral("Edited the text \"%1\"").arg(text));
    sketchesEdited();
    return {};
}

// One edit session of one text is ONE history item, however many letters, changes or drags it takes
// (owner, 2026-11-02, t78u/t79u): while the newest item is this text's edit item, later edits only
// update it; it keeps the first "was", so one undo takes the whole session back.
void Document::recordTextEdit(int sketch, int curve, const QJsonObject &was, const QString &first, const QString &merged) {
    if (m_textEditItem >= 0 && m_textEditItem == int(m_actions.size()) - 1 && m_textEditSketch == sketch && m_textEditCurve == curve) {
        QJsonObject item = m_actions[m_textEditItem].toObject();
        if (item.value(QStringLiteral("type")).toString() == QLatin1String("text_edit")) {
            item.insert(QStringLiteral("summary"), merged);
            m_dirtyFrom = std::min(m_dirtyFrom, m_textEditItem);
            m_actions[m_textEditItem] = item;
            emit historyChanged();
            return;
        }
    }
    record({{QStringLiteral("type"), QStringLiteral("text_edit")}, {QStringLiteral("sketch"), sketch}, {QStringLiteral("was"), was}}, first);
    m_textEditItem = int(m_actions.size()) - 1;
    m_textEditSketch = sketch;
    m_textEditCurve = curve;
}

void Document::closeTextEdit() {
    m_textEditItem = -1;
}

bool Document::beginSketchTextSlide(int sketch, int curve, double u, double v) {
    m_slide = {};
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return false;
    const SketchGeometry &g = found->second.geometry;
    const auto k = g.curves.find(curve);
    if (k == g.curves.end() || k->second.type != QLatin1String("text") || k->second.path.empty())
        return false;
    const SketchGeometry::Curve &c = k->second;
    double total = 0;
    bool closed = false;
    m_slide.from = g.textPathPosition(c, {u, v}, total, closed);
    if (total <= 0)
        return false;
    m_slide.anchor = (c.flags & SketchGeometry::TextAnchored) ? c.anchor : ((c.flags >> 4) & 3) * total / 2;
    m_slide.was = QJsonObject{{QStringLiteral("id"), curve}, {QStringLiteral("text"), c.text}, {QStringLiteral("font"), c.font},
                              {QStringLiteral("flags"), c.flags}, {QStringLiteral("height_mm"), c.value},
                              {QStringLiteral("anchor"), c.anchor}};
    m_slide.on = true;
    return true;
}

bool Document::slideSketchText(int sketch, int curve, double u, double v) {
    const auto found = m_sketches.find(sketch);
    if (!m_slide.on || found == m_sketches.end())
        return false;
    SketchGeometry &g = found->second.geometry;
    const auto k = g.curves.find(curve);
    if (k == g.curves.end())
        return false;
    SketchGeometry::Curve &c = k->second;
    double total = 0;
    bool closed = false;
    const double now = g.textPathPosition(c, {u, v}, total, closed);
    if (total <= 0)
        return false;
    double delta = now - m_slide.from;
    double a = m_slide.anchor;
    if (closed) {
        delta -= std::round(delta / total) * total;
        a = std::fmod(std::fmod(a + delta, total) + total, total);
    } else {
        a = std::clamp(a + delta, 0.0, total);
    }
    c.anchor = a;
    c.flags |= SketchGeometry::TextAnchored;
    sketchesEdited();
    return true;
}

bool Document::endSketchTextSlide(int sketch) {
    if (!m_slide.on)
        return false;
    m_slide.on = false;
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return false;
    const auto k = found->second.geometry.curves.find(m_slide.was.value(QStringLiteral("id")).toInt());
    if (k == found->second.geometry.curves.end())
        return false;
    const SketchGeometry::Curve &c = k->second;
    if ((c.flags == m_slide.was.value(QStringLiteral("flags")).toInt()) && std::abs(c.anchor - m_slide.was.value(QStringLiteral("anchor")).toDouble()) < 1e-9)
        return false;
    recordTextEdit(sketch, m_slide.was.value(QStringLiteral("id")).toInt(), m_slide.was,
                   QStringLiteral("Moved the text \"%1\" along its path").arg(c.text), QStringLiteral("Edited the text \"%1\"").arg(c.text));
    sketchesEdited();
    return true;
}

void Document::beginSketchDrag(int sketch) {
    const auto found = m_sketches.find(sketch);
    m_dragBefore = found == m_sketches.end() ? std::map<int, SketchGeometry::Point>{} : found->second.geometry.points;
}

bool Document::dragSketch(int sketch, const QVariantList &moves) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return false;
    std::map<int, SketchGeometry::Point> targets;
    for (const QVariant &v : moves) {
        const QVariantMap m = v.toMap();
        targets[m.value(QStringLiteral("id")).toInt()] = {m.value(QStringLiteral("u")).toDouble(),
                                                          m.value(QStringLiteral("v")).toDouble()};
    }
    if (!found->second.geometry.drag(targets))
        return false;
    sketchesEdited();
    return true;
}

bool Document::dragSketchSize(int sketch, int arc, double radius) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end() || !found->second.geometry.resize(arc, radius))
        return false;
    sketchesEdited();
    return true;
}

QString Document::endSketchDrag(int sketch, const QString &summary, const QVariantMap &hold) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    SketchGeometry &g = found->second.geometry;
    QJsonArray added;
    QString made;
    const int point = hold.value(QStringLiteral("point")).toInt();
    const QString on = hold.value(QStringLiteral("on")).toString();
    const int target = hold.value(QStringLiteral("target")).toInt();
    SketchGeometry::Constraint c;
    if (!g.points.count(point))
        ;
    else if (on == QLatin1String("point") && g.hasPoint(target) && target != point)
        c = {QStringLiteral("coincident"), target, point};
    else if (on == QLatin1String("origin"))
        c = {QStringLiteral("coincident"), SketchGeometry::Origin, point};
    else if (on == QLatin1String("midpoint") && g.lines.count(target))
        c = {QStringLiteral("midpoint"), point, target};
    else if (on == QLatin1String("line") && g.hasLine(target))
        c = {QStringLiteral("pointonline"), point, target};
    else if (on == QLatin1String("arc") && g.arcs.count(target))
        c = {QStringLiteral("pointonarc"), point, target};
    const bool twin = !c.type.isEmpty() && std::any_of(g.constraints.begin(), g.constraints.end(), [&](const auto &k) {
        const auto &o = k.second;
        return o.type == c.type && ((o.first == c.first && o.second == c.second)
                                    || (c.type == QLatin1String("coincident") && o.first == c.second && o.second == c.first));
    });
    if (!c.type.isEmpty() && !twin) {
        const int id = g.nextConstraint++;
        g.constraints[id] = c;
        // The drop put it there already; if the constraints held it a hair off, settle it,
        // moving as little as possible (the snapped-to thing stays put).
        const std::vector<int> mine = g.pointsOf(c);
        std::set<int> others;
        for (int id : mine)
            if (id >= 0 && id != point)
                others.insert(id);
        if (g.error() > 1e-6 && !g.solveNear({point}, others)) {
            g.constraints.erase(id);
            --g.nextConstraint;
        } else {
            added.append(id);
            made = on == QLatin1String("midpoint") ? QStringLiteral("Midpoint") : QStringLiteral("Coincident");
        }
    }
    QJsonArray moved;
    for (const auto &[pid, p] : m_dragBefore) {
        const auto now = found->second.geometry.points.find(pid);
        if (now != found->second.geometry.points.end()
            && (std::abs(now->second.u - p.u) > 1e-9 || std::abs(now->second.v - p.v) > 1e-9))
            moved.append(QJsonObject{{QStringLiteral("id"), pid}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v}});
    }
    m_dragBefore.clear();
    if (moved.isEmpty() && added.isEmpty())
        return {};
    record({{QStringLiteral("type"), QStringLiteral("drag")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("moved"), moved},    // where those points were, for Ctrl+Z
            {QStringLiteral("added"), added}},   // the constraint the drop made, if any
           made.isEmpty() ? summary : summary + QStringLiteral(" (") + made + QStringLiteral(")"));
    if (!added.isEmpty())
        sketchesEdited();
    return made;
}

QString Document::fixSketchPoints(int sketch, const QVariantList &pointIds) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    SketchGeometry &g = found->second.geometry;
    std::set<int> ids;
    for (const QVariant &v : pointIds)
        if (g.points.count(v.toInt()))
            ids.insert(v.toInt());
    for (const int id : ids)
        if (g.projectedPoints.count(id))
            return QStringLiteral("Projected geometry is already held by the model.");
    if (ids.empty())
        return {};
    const bool letGo = std::all_of(ids.begin(), ids.end(), [&](int id) { return g.isFixed(id); });
    QJsonArray added, removed;
    if (letGo) {
        for (auto it = g.constraints.begin(); it != g.constraints.end();) {
            const auto &c = it->second;
            if (c.type == QLatin1String("fix") && ids.count(c.first)) {
                removed.append(QJsonObject{{QStringLiteral("id"), it->first}, {QStringLiteral("point"), c.first},
                                           {QStringLiteral("u"), c.u}, {QStringLiteral("v"), c.v}});
                it = g.constraints.erase(it);
            } else {
                ++it;
            }
        }
    } else {
        for (int id : ids) {
            if (g.isFixed(id))
                continue;
            const int cid = g.nextConstraint++;
            g.constraints[cid] = {QStringLiteral("fix"), id, 0, g.points[id].u, g.points[id].v};
            added.append(cid);
        }
    }
    const QString what = ids.size() == 1 ? QStringLiteral("Point%1").arg(*ids.begin())
                                         : QStringLiteral("%1 points").arg(ids.size());
    const QString summary = (letGo ? QStringLiteral("Unfixed ") : QStringLiteral("Fixed ")) + what;
    record({{QStringLiteral("type"), QStringLiteral("fix")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("added"), added}, {QStringLiteral("removed"), removed}},
           summary);
    sketchesEdited();
    return summary;
}

QString Document::toggleSketchConstruction(int sketch, const QVariantList &parts) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return {};
    SketchGeometry &g = found->second.geometry;
    struct Part { std::set<int> *marks; int id; QString name; };
    std::vector<Part> picked;
    for (const QVariant &v : parts) {
        const QVariantMap m = v.toMap();
        const QString kind = m.value(QStringLiteral("kind")).toString();
        const int id = m.value(QStringLiteral("index")).toInt();
        if (kind == QLatin1String("sketch_line") && g.lines.count(id) && !g.helperLines.count(id))
            picked.push_back({&g.constructionLines, id, QStringLiteral("Line%1").arg(id)});
        else if (kind == QLatin1String("sketch_arc") && g.arcs.count(id) && !g.helperArcs.count(id))
            picked.push_back({&g.constructionArcs, id, (g.arcs.at(id).circle() ? QStringLiteral("Circle%1") : QStringLiteral("Arc%1")).arg(id)});
        else if (kind == QLatin1String("sketch_curve") && g.curves.count(id))
            picked.push_back({&g.constructionCurves, id, QStringLiteral("Curve%1").arg(id)});
    }
    if (picked.empty())
        return {};
    const bool on = std::any_of(picked.begin(), picked.end(), [](const Part &p) { return !p.marks->count(p.id); });
    const int snapshot = m_nextSnapshot++;
    m_snapshots[snapshot] = g;
    for (const Part &p : picked) {
        if (on)
            p.marks->insert(p.id);
        else
            p.marks->erase(p.id);
    }
    const QString what = picked.size() == 1 ? picked[0].name : QStringLiteral("%1 pieces").arg(picked.size());
    const QString summary = on ? QStringLiteral("Made %1 construction").arg(what) : QStringLiteral("Made %1 normal").arg(what);
    record({{QStringLiteral("type"), QStringLiteral("construction")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("snapshot"), snapshot}},
           summary);
    sketchesEdited();
    return summary;
}

int Document::deleteSketchConstraints(int sketch, const QVariantList &ids, const QString &summary) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return 0;
    SketchGeometry &g = found->second.geometry;
    QJsonArray removed;   // each one whole, so Ctrl+Z puts back exactly what was there
    for (const QVariant &v : ids) {
        const auto c = g.constraints.find(v.toInt());
        if (c == g.constraints.end())
            continue;
        const SketchGeometry::Constraint &k = c->second;
        removed.append(QJsonObject{{QStringLiteral("id"), c->first}, {QStringLiteral("type"), k.type},
                                   {QStringLiteral("first"), k.first}, {QStringLiteral("second"), k.second},
                                   {QStringLiteral("third"), k.third}, {QStringLiteral("u"), k.u},
                                   {QStringLiteral("v"), k.v}, {QStringLiteral("value"), k.value},
                                   {QStringLiteral("unit"), k.unit}});
        g.constraints.erase(c);
    }
    if (removed.isEmpty())
        return 0;
    record({{QStringLiteral("type"), QStringLiteral("delete_constraints")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("removed"), removed}},
           summary);
    sketchesEdited();
    return int(removed.size());
}

// Show Points and Show Projected Geometries: what's switched off is neither drawn nor picked.
void Document::setSketchShows(bool points, bool projected) {
    m_showPoints = points;
    m_showProjected = projected;
}

bool Document::lineHidden(const SketchGeometry &g, int a, int b) const {
    return !m_showProjected && g.projectedPoints.count(a) && g.projectedPoints.count(b);
}

bool Document::pointHidden(const SketchGeometry &g, int id) const {
    return g.isHidden(id) || !m_showPoints || (!m_showProjected && g.projectedPoints.count(id));
}

namespace {

// The Selectable menu's kinds (see Document::sketchPartClass).
constexpr int kLineClass = 1, kPointClass = 2, kConstructionClass = 4, kProjectedClass = 8;

int pointClass(const SketchGeometry &g, int id) {
    return g.projectedPoints.count(id) ? kProjectedClass : kPointClass;
}
int lineClass(const SketchGeometry &g, int id, const SketchGeometry::Line &l) {
    if (g.projectedPoints.count(l.a) && g.projectedPoints.count(l.b))
        return kProjectedClass;
    return g.constructionLines.count(id) ? kConstructionClass : kLineClass;
}
int arcClass(const SketchGeometry &g, int id, const SketchGeometry::Arc &k) {
    if (g.projectedPoints.count(k.c))
        return kProjectedClass;
    return g.constructionArcs.count(id) ? kConstructionClass : kLineClass;
}
// A curve's outline plus, for a text in a box, the box (so it can be picked by its frame).
std::vector<std::vector<SketchGeometry::Point>> withFrame(const SketchGeometry &g, int id) {
    auto paths = g.curvePath(id);
    if (auto frame = g.textFrame(id); !frame.empty())
        paths.push_back(frame);
    return paths;
}

int curveClass(const SketchGeometry &g, int id, const SketchGeometry::Curve &k) {
    if (!k.points.empty() && g.projectedPoints.count(k.points.front()))
        return kProjectedClass;
    return g.constructionCurves.count(id) ? kConstructionClass : kLineClass;
}

} // namespace

int Document::sketchPartClass(int sketch, const QString &kind, int index) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return 0;
    const SketchGeometry &g = found->second.geometry;
    if (kind == QLatin1String("sketch_point"))
        return g.points.count(index) ? pointClass(g, index) : 0;
    if (kind == QLatin1String("sketch_line")) {
        const auto l = g.lines.find(index);
        return l == g.lines.end() ? 0 : lineClass(g, index, l->second);
    }
    if (kind == QLatin1String("sketch_arc")) {
        const auto k = g.arcs.find(index);
        return k == g.arcs.end() ? 0 : arcClass(g, index, k->second);
    }
    if (kind == QLatin1String("sketch_curve")) {
        const auto k = g.curves.find(index);
        return k == g.curves.end() ? 0 : curveClass(g, index, k->second);
    }
    return 0;
}

// Which points the model hides from the camera (see the header). A tree of the triangles makes
// each test fast enough for thousands of points.
// The triangles' tree for ray tests (hiddenFrom, facesOnRays), made once per mesh.
void Document::ensureBvh() const {
    const std::size_t tris = m_mesh.indices.size() / 3;
    if (m_bvh.empty()) {
        m_bvhTriangles.resize(tris);
        for (std::size_t t = 0; t < tris; ++t)
            m_bvhTriangles[t] = int(t);
        std::vector<QVector3D> mid(tris);
        for (std::size_t t = 0; t < tris; ++t)
            mid[t] = (at(m_mesh.positions, m_mesh.indices[t * 3]) + at(m_mesh.positions, m_mesh.indices[t * 3 + 1])
                      + at(m_mesh.positions, m_mesh.indices[t * 3 + 2])) / 3.0f;
        std::function<int(int, int)> build = [&](int from, int to) {
            BvhNode n{};
            for (int k = 0; k < 3; ++k) { n.lo[k] = INFINITY; n.hi[k] = -INFINITY; }
            for (int i = from; i < to; ++i)
                for (int c = 0; c < 3; ++c) {
                    const QVector3D v = at(m_mesh.positions, m_mesh.indices[std::size_t(m_bvhTriangles[i]) * 3 + c]);
                    for (int k = 0; k < 3; ++k) { n.lo[k] = std::min(n.lo[k], v[k]); n.hi[k] = std::max(n.hi[k], v[k]); }
                }
            n.left = n.right = -1;
            n.first = from;
            n.count = to - from;
            const int me = int(m_bvh.size());
            m_bvh.push_back(n);
            if (to - from > 4) {
                int axis = 0;
                for (int k = 1; k < 3; ++k)
                    if (n.hi[k] - n.lo[k] > n.hi[axis] - n.lo[axis])
                        axis = k;
                const int m = (from + to) / 2;
                std::nth_element(m_bvhTriangles.begin() + from, m_bvhTriangles.begin() + m, m_bvhTriangles.begin() + to,
                                 [&](int a, int b) { return mid[std::size_t(a)][axis] < mid[std::size_t(b)][axis]; });
                const int l = build(from, m), r = build(m, to);
                m_bvh[std::size_t(me)].left = l;
                m_bvh[std::size_t(me)].right = r;
                m_bvh[std::size_t(me)].count = 0;
            }
            return me;
        };
        build(0, int(tris));
    }
}

// Faces the rays hit (origins[i] along directions[i]): the first one each, or with `through` every one along it
// (owner, 2026-11-20: a box with Select Through on takes what's behind too). For box select's grid.
QVariantList Document::facesOnRays(const QVariantList &origins, const QVariantList &directions, bool through) const {
    QVariantList out;
    const std::size_t tris = m_mesh.indices.size() / 3;
    if (tris == 0 || m_mesh.positions.empty())
        return out;
    ensureBvh();
    std::set<int> faces;
    for (int r = 0; r < origins.size() && r < directions.size(); ++r) {
        const QVector3D o = origins[r].value<QVector3D>(), d = directions[r].value<QVector3D>().normalized();
        const float inv[3] = {d.x() != 0 ? 1.0f / d.x() : INFINITY, d.y() != 0 ? 1.0f / d.y() : INFINITY,
                              d.z() != 0 ? 1.0f / d.z() : INFINITY};
        float nearest = INFINITY;
        int first = -1;
        int stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const BvhNode &n = m_bvh[std::size_t(stack[--top])];
            float t0 = 0, t1 = through ? INFINITY : nearest;
            bool miss = false;
            for (int k = 0; k < 3 && !miss; ++k) {
                if (std::isinf(inv[k])) {
                    miss = o[k] < n.lo[k] || o[k] > n.hi[k];
                    continue;
                }
                float a = (n.lo[k] - o[k]) * inv[k], b = (n.hi[k] - o[k]) * inv[k];
                if (a > b)
                    std::swap(a, b);
                t0 = std::max(t0, a);
                t1 = std::min(t1, b);
                miss = t0 > t1;
            }
            if (miss)
                continue;
            if (n.left < 0) {
                for (int i = n.first; i < n.first + n.count; ++i) {
                    const std::size_t t = std::size_t(m_bvhTriangles[std::size_t(i)]);
                    const float h = rayTriangle(o, d, at(m_mesh.positions, m_mesh.indices[t * 3]), at(m_mesh.positions, m_mesh.indices[t * 3 + 1]),
                                                at(m_mesh.positions, m_mesh.indices[t * 3 + 2]));
                    if (!(h < INFINITY) || t >= m_mesh.triangleFace.size())
                        continue;
                    if (through)
                        faces.insert(int(m_mesh.triangleFace[t]));
                    else if (h < nearest) {
                        nearest = h;
                        first = int(m_mesh.triangleFace[t]);
                    }
                }
            } else if (top + 2 <= 64) {
                stack[top++] = n.left;
                stack[top++] = n.right;
            }
        }
        if (first >= 0)
            faces.insert(first);
    }
    for (const int f : faces)
        out << f;
    return out;
}

QVariantList Document::hiddenFrom(const QVariantList &points, QVector3D eye, bool ortho) const {
    QVariantList out;
    const std::size_t tris = m_mesh.indices.size() / 3;
    if (tris == 0 || m_mesh.positions.empty()) {
        for (int i = 0; i < points.size(); ++i)
            out << false;
        return out;
    }
    ensureBvh();
    const float away = 0.03f;                      // off the point's own surface, in mm
    for (const QVariant &v : points) {
        const QVector3D p = v.value<QVector3D>();
        QVector3D d;
        float reach;
        if (ortho) {
            d = -eye.normalized();
            reach = 1e7f;
        } else {
            d = eye - p;
            reach = d.length();
            if (reach < 1e-6f) {
                out << false;
                continue;
            }
            d /= reach;
        }
        const QVector3D o = p + d * away;
        reach -= away;
        const float inv[3] = {d.x() != 0 ? 1.0f / d.x() : INFINITY, d.y() != 0 ? 1.0f / d.y() : INFINITY,
                              d.z() != 0 ? 1.0f / d.z() : INFINITY};
        bool hidden = false;
        int stack[64], top = 0;
        stack[top++] = 0;
        while (top > 0 && !hidden) {
            const BvhNode &n = m_bvh[std::size_t(stack[--top])];
            float t0 = 0, t1 = reach;
            bool miss = false;
            for (int k = 0; k < 3 && !miss; ++k) {
                if (std::isinf(inv[k])) {
                    miss = o[k] < n.lo[k] || o[k] > n.hi[k];
                    continue;
                }
                float a = (n.lo[k] - o[k]) * inv[k], b = (n.hi[k] - o[k]) * inv[k];
                if (a > b)
                    std::swap(a, b);
                t0 = std::max(t0, a);
                t1 = std::min(t1, b);
                miss = t0 > t1;
            }
            if (miss)
                continue;
            if (n.left < 0) {
                for (int i = n.first; i < n.first + n.count && !hidden; ++i) {
                    const std::size_t t = std::size_t(m_bvhTriangles[std::size_t(i)]);
                    // Like rayTriangle but a hair generous at the triangles' borders, so a ray that runs
                    // exactly along the seam of two of them (axis-aligned views) cannot slip through.
                    const QVector3D ta = at(m_mesh.positions, m_mesh.indices[t * 3]);
                    const QVector3D e1 = at(m_mesh.positions, m_mesh.indices[t * 3 + 1]) - ta;
                    const QVector3D e2 = at(m_mesh.positions, m_mesh.indices[t * 3 + 2]) - ta;
                    const QVector3D pv = QVector3D::crossProduct(d, e2);
                    const float det = QVector3D::dotProduct(e1, pv);
                    if (std::abs(det) < 1e-12f)
                        continue;
                    const QVector3D sv = o - ta;
                    const float u = QVector3D::dotProduct(sv, pv) / det;
                    if (u < -1e-4f || u > 1.0001f)
                        continue;
                    const QVector3D qv = QVector3D::crossProduct(sv, e1);
                    const float vv = QVector3D::dotProduct(d, qv) / det;
                    if (vv < -1e-4f || u + vv > 1.0001f)
                        continue;
                    const float h = QVector3D::dotProduct(e2, qv) / det;
                    hidden = h > 0 && h < reach;
                }
            } else if (top < 62) {
                stack[top++] = n.left;
                stack[top++] = n.right;
            }
        }
        out << hidden;
    }
    return out;
}

QVariantList Document::faceSamples(int face, int most) const {
    QVariantList out;
    const auto &tri = m_mesh.triangleFace;
    std::vector<std::size_t> mine;
    const std::size_t count = std::min(tri.size(), m_mesh.indices.size() / 3);
    for (std::size_t t = 0; t < count; ++t)
        if (int(tri[t]) == face)
            mine.push_back(t);
    if (mine.empty() || most < 1)
        return out;
    const std::size_t step = std::max<std::size_t>(1, mine.size() / std::size_t(most));
    for (std::size_t i = 0; i < mine.size(); i += step) {
        const std::size_t t = mine[i];
        out << (at(m_mesh.positions, m_mesh.indices[t * 3]) + at(m_mesh.positions, m_mesh.indices[t * 3 + 1])
                + at(m_mesh.positions, m_mesh.indices[t * 3 + 2])) / 3.0f;
    }
    return out;
}

// Everything pickable in a sketch as paths in space, for a box drag to test on screen.
QVariantList Document::bodyOutlines(bool edges, bool points) const {
    QVariantList out;
    if (points)
        for (std::size_t i = 0; i < m_mesh.points.size() / 3; ++i)
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("point")}, {QStringLiteral("index"), int(i)},
                               {QStringLiteral("paths"), QVariantList{QVariant(QVariantList{QVariant(at(m_mesh.points, i))})}}};
    if (edges)
        for (std::size_t e = 0; e < m_mesh.edges.size(); ++e) {
            const auto &line = m_mesh.edges[e];
            QVariantList run;
            for (std::size_t i = 0; i < line.size() / 3; ++i)
                run << at(line, i);
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("edge")}, {QStringLiteral("index"), int(e)},
                               {QStringLiteral("paths"), QVariantList{QVariant(run)}}};
        }
    return out;
}

// {kind: "face", index, paths}: the lines round each face, as runs of points in space. A line of a
// triangle that only one triangle of the face has is on its rim; points are joined by position.
QVariantList Document::faceOutlines() const {
    QVariantList out;
    const auto &tri = m_mesh.triangleFace;
    const std::size_t count = std::min(tri.size(), m_mesh.indices.size() / 3);
    using Key = std::array<long long, 3>;
    std::map<Key, int> welded;
    std::vector<QVector3D> where;
    std::vector<int> weld(m_mesh.positions.size() / 3);
    for (std::size_t i = 0; i < weld.size(); ++i) {
        const Key k{std::llround(m_mesh.positions[i * 3] * 1e3), std::llround(m_mesh.positions[i * 3 + 1] * 1e3),
                    std::llround(m_mesh.positions[i * 3 + 2] * 1e3)};
        const auto it = welded.try_emplace(k, int(where.size()));
        if (it.second)
            where.push_back(at(m_mesh.positions, i));
        weld[i] = it.first->second;
    }
    std::vector<std::map<std::pair<int, int>, int>> rims(m_mesh.faceCount);
    for (std::size_t t = 0; t < count; ++t) {
        if (tri[t] >= m_mesh.faceCount)
            continue;
        for (int e = 0; e < 3; ++e) {
            const int a = weld[m_mesh.indices[t * 3 + e]], b = weld[m_mesh.indices[t * 3 + (e + 1) % 3]];
            if (a != b)
                ++rims[tri[t]][{std::min(a, b), std::max(a, b)}];
        }
    }
    for (std::uint32_t f = 0; f < m_mesh.faceCount; ++f) {
        std::map<int, std::vector<int>> next;       // point -> where its unused rim lines lead
        for (const auto &r : rims[f])
            if (r.second == 1) {
                next[r.first.first].push_back(r.first.second);
                next[r.first.second].push_back(r.first.first);
            }
        QVariantList paths;
        for (auto &start : next)
            while (!start.second.empty()) {
                int from = start.first, to = start.second.back();
                start.second.pop_back();
                auto drop = [&](int a, int b) {
                    auto &v = next[a];
                    v.erase(std::find(v.begin(), v.end(), b));
                };
                drop(to, from);
                QVariantList run{QVariant(where[from]), QVariant(where[to])};
                while (!next[to].empty()) {
                    const int n = next[to].back();
                    next[to].pop_back();
                    drop(n, to);
                    run << where[n];
                    to = n;
                }
                paths << QVariant(run);
            }
        if (!paths.isEmpty())
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("face")}, {QStringLiteral("index"), int(f)},
                               {QStringLiteral("paths"), paths}};
    }
    return out;
}

QVariantList Document::sketchOutlines(int sketch, int allow) const {
    QVariantList out;
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return out;
    const Named &s = found->second;
    const SketchGeometry &g = s.geometry;
    const auto add = [&](const char *kind, int id, const std::vector<std::vector<SketchGeometry::Point>> &paths) {
        QVariantList runs;
        for (const auto &path : paths) {
            QVariantList run;
            for (const auto &p : path)
                run << onSketch(s, p.u, p.v);
            runs << QVariant(run);
        }
        out << QVariantMap{{QStringLiteral("kind"), QString::fromLatin1(kind)}, {QStringLiteral("index"), id}, {QStringLiteral("paths"), runs}};
    };
    for (const auto &[id, p] : g.points)
        if (!pointHidden(g, id) && (allow & pointClass(g, id)))
            add("sketch_point", id, {{p}});
    for (const auto &[id, l] : g.lines)
        if (!g.helperLines.count(id) && !lineHidden(g, l.a, l.b) && (allow & lineClass(g, id, l)))
            add("sketch_line", id, {{g.points.at(l.a), g.points.at(l.b)}});
    for (const auto &[id, k] : g.arcs)
        if (!g.helperArcs.count(id) && !lineHidden(g, k.c, k.c) && (allow & arcClass(g, id, k)))
            add("sketch_arc", id, g.arcPath(id));
    for (const auto &[id, k] : g.curves)
        if (allow & curveClass(g, id, k))
            add("sketch_curve", id, withFrame(g, id));
    return out;
}

// Export DXF (owner, 2026-11-13; Grok Bot while Claude's usage was out): the sketches picked, in one .dxf, each on
// its own layer, where they sit in the model (so sketches on different planes overlay as they are). mm, ASCII R12.
// Lines, arcs and circles stay true LINE / ARC / CIRCLE; other curves (splines, ellipses, text) go as 3D polylines
// along their drawn path. Construction and helper lines are left out, as in a profile. Returns "" or why not.
QString Document::exportSketchesDxf(const QString &path, const QVariantList &sketches) const {
    QString target = path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".dxf"), Qt::CaseInsensitive))
        target += QStringLiteral(".dxf");
    QString layers, ents;
    std::set<QString> used;
    const auto num = [](double v) { return QString::number(std::abs(v) < 1e-12 ? 0.0 : v, 'g', 15); };
    for (const QVariant &which : sketches) {
        const auto found = m_sketches.find(which.toInt());
        if (found == m_sketches.end())
            continue;
        const Named &s = found->second;
        const SketchGeometry &g = s.geometry;
        const QString base = QString(s.name).replace(QRegularExpression(QStringLiteral("[^A-Za-z0-9_$-]")), QStringLiteral("_"));
        QString layer = base;                           // R12 layer names: letters, digits, _ - $ only; one each
        for (int k = 2; used.count(layer.toUpper()); ++k)
            layer = base + QStringLiteral("-%1").arg(k);
        used.insert(layer.toUpper());
        layers += QStringLiteral("0\nLAYER\n2\n%1\n70\n0\n62\n%2\n6\nCONTINUOUS\n").arg(layer).arg(int(used.size() - 1) % 7 + 1);
        double o[3], x[3], y[3];
        planeAxes(s.plane, o, x, y);
        const auto at = [&](const SketchGeometry::Point &p) {
            return std::array<double, 3>{o[0] + x[0] * p.u + y[0] * p.v, o[1] + x[1] * p.u + y[1] * p.v, o[2] + x[2] * p.u + y[2] * p.v};
        };
        const auto xyz = [&](int code, const std::array<double, 3> &p) {
            return QStringLiteral("%1\n%2\n%3\n%4\n%5\n%6\n").arg(code).arg(num(p[0])).arg(code + 10).arg(num(p[1])).arg(code + 20).arg(num(p[2]));
        };
        const auto dot = [](const std::array<double, 3> &a, const std::array<double, 3> &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
        const auto cross = [](const std::array<double, 3> &a, const std::array<double, 3> &b) {
            return std::array<double, 3>{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
        };
        const auto unit = [&](std::array<double, 3> a) { const double l = std::sqrt(dot(a, a)); return std::array<double, 3>{a[0] / l, a[1] / l, a[2] / l}; };
        // Arcs' plane (DXF's OCS): the sketch's normal turned to face +Z (or +Y, +X) so flat sketches read as plain 2D;
        // turned, counter-clockwise on the sketch runs the other way. The arbitrary-axis rule gives the OCS's X and Y.
        std::array<double, 3> n = unit(cross({x[0], x[1], x[2]}, {y[0], y[1], y[2]}));
        const double lead = std::abs(n[2]) > 1e-9 ? n[2] : std::abs(n[1]) > 1e-9 ? n[1] : n[0];
        const bool turned = lead < 0;
        if (turned)
            n = {-n[0], -n[1], -n[2]};
        const std::array<double, 3> ax = unit(std::abs(n[0]) < 1.0 / 64 && std::abs(n[1]) < 1.0 / 64 ? cross({0, 1, 0}, n) : cross({0, 0, 1}, n));
        const std::array<double, 3> ay = cross(n, ax);
        const QString head = QStringLiteral("8\n%1\n").arg(layer);
        const QString normal = QStringLiteral("210\n%1\n220\n%2\n230\n%3\n").arg(num(n[0]), num(n[1]), num(n[2]));
        for (const auto &[id, l] : g.lines)
            if (!g.helperLines.count(id) && !lineHidden(g, l.a, l.b) && (lineClass(g, id, l) & (kLineClass | kProjectedClass)))
                ents += QStringLiteral("0\nLINE\n") + head + xyz(10, at(g.points.at(l.a))) + xyz(11, at(g.points.at(l.b)));
        for (const auto &[id, k] : g.arcs) {
            if (g.helperArcs.count(id) || lineHidden(g, k.c, k.c) || !(arcClass(g, id, k) & (kLineClass | kProjectedClass)))
                continue;
            const auto c = at(g.points.at(k.c));
            const std::array<double, 3> oc{dot(c, ax), dot(c, ay), dot(c, n)};
            const auto angle = [&](int p) {
                const auto q = at(g.points.at(p));
                const std::array<double, 3> d{q[0] - c[0], q[1] - c[1], q[2] - c[2]};
                const double deg = std::atan2(dot(d, ay), dot(d, ax)) * 180 / M_PI;
                return deg < 0 ? deg + 360 : deg;
            };
            ents += (k.circle() ? QStringLiteral("0\nCIRCLE\n") : QStringLiteral("0\nARC\n")) + head + xyz(10, oc) + QStringLiteral("40\n%1\n").arg(num(g.radius(id)));
            if (!k.circle())
                ents += QStringLiteral("50\n%1\n51\n%2\n").arg(num(angle(turned ? k.b : k.a)), num(angle(turned ? k.a : k.b)));
            ents += normal;
        }
        for (const auto &[id, k] : g.curves) {
            if (!(curveClass(g, id, k) & (kLineClass | kProjectedClass)))
                continue;
            for (const auto &run : g.curvePath(id)) {
                if (run.size() < 2)
                    continue;
                ents += QStringLiteral("0\nPOLYLINE\n") + head + QStringLiteral("66\n1\n10\n0\n20\n0\n30\n0\n70\n8\n");
                for (const auto &p : run)
                    ents += QStringLiteral("0\nVERTEX\n") + head + xyz(10, at(p)) + QStringLiteral("70\n32\n");
                ents += QStringLiteral("0\nSEQEND\n") + head;
            }
        }
    }
    if (used.empty())
        return QStringLiteral("Pick a sketch to export first.");
    QSaveFile file(target);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
        return QStringLiteral("Couldn't write %1.").arg(QFileInfo(target).fileName());
    file.write((QStringLiteral("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n"
                               "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n1\n0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n0\nENDTAB\n"
                               "0\nTABLE\n2\nLAYER\n70\n%1\n").arg(used.size())
                + layers + QStringLiteral("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n") + ents
                + QStringLiteral("0\nENDSEC\n0\nEOF\n")).toUtf8());
    return file.commit() ? QString() : QStringLiteral("Couldn't write %1.").arg(QFileInfo(target).fileName());
}

QVariantList Document::dxfBottomLine(int sketch, const QVariantMap &way) const {
    const QVariantList drawn = way.value(QStringLiteral("bottom")).toList();
    const auto found = m_sketches.find(sketch);
    if (drawn.size() != 4 || found == m_sketches.end())
        return {};
    const double u0 = drawn[0].toDouble(), v0 = drawn[1].toDouble();
    const QString relation = way.value(QStringLiteral("relation")).toString();
    const QVariantMap ref = way.value(QStringLiteral("ref")).toMap();
    if (relation.isEmpty() || ref.isEmpty())
        return drawn;
    // The reference's direction now: one of the sketch's axes, or a line of it (any kind).
    const SketchGeometry &g = found->second.geometry;
    double ru = 1, rv = 0;
    if (ref.value(QStringLiteral("kind")).toString() == QLatin1String("axis")) {
        // The origin's X, Y or Z axis: only one lying in the sketch's plane counts (else the line as drawn).
        const QString name = ref.value(QStringLiteral("axis")).toString();
        const QVector3D dir(name == QLatin1String("X"), name == QLatin1String("Y"), name == QLatin1String("Z"));
        const QVariantMap &pl = found->second.plane;
        const QVector3D x = pl.value(QStringLiteral("xAxis")).value<QVector3D>(), y = pl.value(QStringLiteral("yAxis")).value<QVector3D>();
        const QVector3D n = QVector3D::crossProduct(x, y).normalized();
        if (std::abs(QVector3D::dotProduct(dir, n)) > 1e-6 || std::abs(QVector3D::dotProduct(pl.value(QStringLiteral("origin")).value<QVector3D>(), n)) > 1e-4)
            return drawn;
        ru = QVector3D::dotProduct(dir, x) / x.lengthSquared(), rv = QVector3D::dotProduct(dir, y) / y.lengthSquared();
    } else {
        const auto l = g.lines.find(ref.value(QStringLiteral("id")).toInt());
        if (l == g.lines.end())
            return drawn;                          // that line is gone: the line as it was drawn
        const auto &a = g.points.at(l->second.a), &b = g.points.at(l->second.b);
        ru = b.u - a.u, rv = b.v - a.v;
    }
    const double rl = std::hypot(ru, rv);
    if (rl < 1e-12)
        return drawn;
    // The line's direction is the reference's turned back by the relation (the reference then sits that far
    // counter-clockwise from the line, as seen; from the sketch's back that's the other way): Parallel 0,
    // Perpendicular either way, Angle as typed. A line has no head, so half a turn more is the same; of these, the
    // one nearest the line as drawn is kept, so the sketch turns the least.
    const double typed = relation == QLatin1String("angle") ? -way.value(QStringLiteral("angle")).toDouble() : 0;
    const std::vector<double> turns = relation == QLatin1String("perpendicular") ? std::vector<double>{90, -90}
                                    : std::vector<double>{typed, typed + 180};
    const bool flip = way.value(QStringLiteral("flip")).toBool();
    const double wu = drawn[2].toDouble() - u0, wv = drawn[3].toDouble() - v0, len = std::hypot(wu, wv);
    double du = 0, dv = 0, best = -2;
    for (double turn : turns) {
        const double t = (flip ? -turn : turn) * M_PI / 180, c = std::cos(t), s = std::sin(t);
        const double eu = (c * ru - s * rv) / rl, ev = (s * ru + c * rv) / rl;
        const double near = len > 1e-9 ? (eu * wu + ev * wv) / len : eu;
        if (near > best + 1e-12)
            best = near, du = eu, dv = ev;
    }
    const double keep = len > 1e-9 ? len : 10;
    return {u0, v0, u0 + du * keep, v0 + dv * keep};
}

// When each sketch last changed (owner, 2026-11-13): a sketch whose drawing differs from when it was last looked
// at is stamped with the time now. Not while the Timeline's marker is back (that only shows the past). A sketch
// first seen here is new in this session (now), except right after a file opened: those take the saved times.
void Document::stampSketches() const {
    if (rolledBack())
        return;
    const QDateTime now = QDateTime::currentDateTimeUtc();
    for (const auto &[id, s] : m_sketches) {
        const QByteArray sig = QCryptographicHash::hash(QJsonDocument(geometryJson(s.geometry, &s)).toJson(QJsonDocument::Compact),
                                                        QCryptographicHash::Sha1);
        auto found = m_sketchChanged.find(id);
        if (found == m_sketchChanged.end())
            m_sketchChanged[id] = {sig, m_stampsFromFile ? m_savedChanged.value(id) : now};
        else if (found->second.first != sig)
            found->second = {sig, now};
    }
    m_stampsFromFile = false;
}

QVariantList Document::dxfOutdated() const {
    stampSketches();
    QVariantList out;
    for (int i = 0; i < m_dxfExports.size(); ++i) {
        const QJsonObject e = m_dxfExports[i].toObject();
        const auto changed = m_sketchChanged.find(e.value(QStringLiteral("sketch")).toInt());
        const QDateTime made = QDateTime::fromString(e.value(QStringLiteral("exported_at")).toString(), Qt::ISODateWithMs);
        if (changed != m_sketchChanged.end() && changed->second.second.isValid() && made.isValid() && changed->second.second > made)
            out << i;
    }
    return out;
}

QVariantMap Document::dxfExport(int row) const {
    if (row < 0 || row >= m_dxfExports.size())
        return {};
    QVariantMap out = m_dxfExports[row].toObject().toVariantMap();
    const auto found = m_sketches.find(out.value(QStringLiteral("sketch")).toInt());
    if (found == m_sketches.end())
        return {};
    out.insert(QStringLiteral("name"), found->second.name);
    return out;
}

// ---- Dimensions in Export DXF (owner, 2026-11-13): drawn exactly as the sketch shows them ----
// The sketch draws a dimension's value in a tag at its place (pinned on the sketch in mm when it first shows,
// moved only by dragging), a dashed line from the tag back to what it measures when that's more than 14 px off,
// a thin line between the two points measured (all but a line's own length), and for an angle a dashed arc
// with an arrow at each end and dashed lines out from the lines' ends (Main.qml: placeLabels, the dimension
// delegate, angleLook, AngleMarks). The file draws the same, at the same places. What the sketch sizes in screen
// pixels (text, arrows, dashes, the 14 px) takes the size it has with the sketch filling the window.
namespace {

// Millimetres a screen pixel covers with the sketch filling the window: Navigation.fitTo of the sketch's points'
// box (radius half its diagonal, 40 degree view, 1.6 back) in a view about 990 px tall, as DxfTool.face() shows it.
double dxfPixelMm(const std::map<int, SketchGeometry::Point> &points, const std::function<bool(int)> &hidden) {
    double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
    for (const auto &[id, p] : points) {
        if (hidden(id))
            continue;
        lo[0] = std::min(lo[0], p.u), lo[1] = std::min(lo[1], p.v), hi[0] = std::max(hi[0], p.u), hi[1] = std::max(hi[1], p.v);
    }
    const double radius = lo[0] <= hi[0] ? std::max(1.0, std::hypot(hi[0] - lo[0], hi[1] - lo[1]) / 2) : 1;
    const double half = 20 * M_PI / 180, distance = radius / std::sin(half) * 1.6;
    return 2 * distance * std::tan(half) / 990;
}

// Units.js inUnit / show: the value as the sketch's tag shows it.
QString dimInUnit(double mm, const QString &unit) {
    const auto trimmed = [](QString t) {
        if (t.contains(QLatin1Char('.'))) {
            while (t.endsWith(QLatin1Char('0')))
                t.chop(1);
            if (t.endsWith(QLatin1Char('.')))
                t.chop(1);
        }
        return t == QLatin1String("-0") ? QStringLiteral("0") : t;
    };
    if (unit == QLatin1String("deg"))
        return trimmed(QString::number(mm * 180 / M_PI, 'f', 2)) + QChar(0xB0);
    struct U { const char *name; double mm; int decimals; bool imperial; };
    static const U units[] = {{"in", 25.4, 3, true}, {"ft", 304.8, 3, true}, {"mm", 1, 2, false}, {"cm", 10, 3, false}, {"m", 1000, 4, false}};
    const U *u = &units[0];
    for (const U &k : units)
        if (unit == QLatin1String(k.name))
            u = &k;
    const QString fixed = QString::number(mm / u->mm, 'f', u->decimals);
    return (u->imperial ? fixed : trimmed(fixed)) + QLatin1Char(' ') + QLatin1String(u->name);
}
QString dimShown(double mm, const QString &unit) {
    if (unit == QLatin1String("deg"))
        return dimInUnit(mm, unit);
    const bool known = unit == QLatin1String("in") || unit == QLatin1String("ft") || unit == QLatin1String("mm")
                       || unit == QLatin1String("cm") || unit == QLatin1String("m");
    const QString main = known ? unit : QStringLiteral("in");
    const bool imperial = main == QLatin1String("in") || main == QLatin1String("ft");
    return dimInUnit(mm, main) + QStringLiteral(" (") + dimInUnit(mm, imperial ? QStringLiteral("mm") : QStringLiteral("in")) + QLatin1Char(')');
}

// A dimension's two measured points as the sketch shows them (Document::sketchDimensions: a gap between lines
// a quarter of the way along them).
bool dimEnds(const SketchGeometry &g, const SketchGeometry::Constraint &c, SketchGeometry::Point &a, SketchGeometry::Point &b) {
    double now = 0;
    if (!c.isDimension() || c.follows() || !g.measure(c.type, c.first, c.second, now, a, b))
        return false;
    if (c.type == QLatin1String("lineline")) {
        const auto l = g.line(c.second);
        const SketchGeometry::Point p = g.point(l.a), q = g.point(l.b);
        const double du = (p.u - q.u) / 4, dv = (p.v - q.v) / 4;
        a = {a.u + du, a.v + dv};
        b = {b.u + du, b.v + dv};
    }
    return true;
}

// Main.qml angleLook in sketch millimetres (px: mm per screen pixel): the arc's corner, radius, start and sweep
// (radians), the two arms, its value's place, and whether it shows the other side's angle. False: no corner.
struct AngleLook { double xu, xv, r, from, sweep, a1u, a1v, a2u, a2v, spotU, spotV, along1, along2; bool flipped; QVariantMap f; };
bool dimAngleLook(const SketchGeometry &g, const SketchGeometry::Constraint &c, double px, AngleLook &out) {
    const QVariantMap f = angleFrame(g, c.first, c.second);
    if (f.isEmpty() || f.value(QStringLiteral("parallel")).toBool())
        return false;
    const auto v2 = [&](const char *k, int i) { return f.value(QLatin1String(k)).toList()[i].toDouble(); };
    const double Xu = v2("cross", 0), Xv = v2("cross", 1), e1u = v2("e1", 0), e1v = v2("e1", 1), e2u = v2("e2", 0), e2v = v2("e2", 1);
    const double den = e1u * e2v - e1v * e2u;
    const double m1u = (v2("ends1", 0) + v2("ends1", 2)) / 2, m1v = (v2("ends1", 1) + v2("ends1", 3)) / 2;
    const double m2u = (v2("ends2", 0) + v2("ends2", 2)) / 2, m2v = (v2("ends2", 1) + v2("ends2", 3)) / 2;
    const double t1 = (m1u - Xu) * e1u + (m1v - Xv) * e1v, t2 = (m2u - Xu) * e2u + (m2v - Xv) * e2v;
    const int side = c.u < 0 ? -1 : 1;
    double s1, s2, r = std::min(150.0, std::max(90.0, std::min(std::abs(t1), std::abs(t2)) / px * 0.6)) * px;
    double wu = 0, wv = 0;
    if (c.labelU || c.labelV)
        wu = e1u * c.labelU + e2u * c.labelV, wv = e1v * c.labelU + e2v * c.labelV;
    if (std::hypot(wu, wv) > 1e-9) {
        const double a = (wu * e2v - wv * e2u) / den, b = (e1u * wv - e1v * wu) / den;
        s1 = a < 0 ? -1 : 1;
        s2 = b < 0 ? -1 : 1;
        if (c.labelPlaced)
            r = std::hypot(wu, wv);
    } else if (std::abs(t1) >= std::abs(t2)) {
        s1 = t1 < 0 ? -1 : 1;
        s2 = s1 * side;
    } else {
        s2 = t2 < 0 ? -1 : 1;
        s1 = s2 * side;
    }
    if (!c.labelPlaced)                       // a pinned one is exactly where it was left (no 50 px floor)
        r = std::max(50 * px, r);
    out.f = f;
    out.xu = Xu, out.xv = Xv, out.r = r;
    out.a1u = e1u * s1, out.a1v = e1v * s1, out.a2u = e2u * s2, out.a2v = e2v * s2;
    out.from = std::atan2(out.a1v, out.a1u);
    out.sweep = std::atan2(out.a1u * out.a2v - out.a1v * out.a2u, out.a1u * out.a2u + out.a1v * out.a2v);
    out.flipped = int(s1 * s2) != side;
    const double half = out.from + out.sweep / 2, au = r * std::cos(half), av = r * std::sin(half);
    out.spotU = Xu + au, out.spotV = Xv + av;
    out.along1 = (au * e2v - av * e2u) / den, out.along2 = (e1u * av - e1v * au) / den;
    return true;
}

// Where a dimension never shown in this version's sketch is pinned (Main.qml dimensionSpot): a line's own length
// 20 px out to the side that's up as seen (left for an upright line), the others at their middle; an angle in the
// middle of its arc. Offsets from the middle (angles: along the two lines), as placeDimensionLabel keeps them.
bool dimDefaultPin(const SketchGeometry &g, const SketchGeometry::Constraint &c, double px, bool flip, double &u, double &v) {
    if (c.type == QLatin1String("angle")) {
        AngleLook look;
        if (!dimAngleLook(g, c, px, look))
            return false;
        u = look.along1, v = look.along2;
        return true;
    }
    SketchGeometry::Point a, b;
    if (!dimEnds(g, c, a, b))
        return false;
    u = v = 0;
    if (c.type != QLatin1String("length"))
        return true;
    double nu = -(b.v - a.v), nv = b.u - a.u;
    const double l = std::hypot(nu, nv);
    if (l < 1e-12)
        return true;
    nu /= l, nv /= l;
    if (nv < 0 || (nv == 0 && (flip ? -nu : nu) > 0))
        nu = -nu, nv = -nv;
    u = nu * 20 * px, v = nv * 20 * px;
    return true;
}

} // namespace

// Pins dimension values where the sketch shows them (Main.qml, when they first show): [{id, u, v}], as
// placeDimensionLabel keeps them. One change for all. Not a history step, like a drag.
void Document::pinDimensionLabels(int sketch, const QVariantList &pins) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return;
    bool any = false;
    for (const QVariant &p : pins) {
        const QVariantMap m = p.toMap();
        const auto c = found->second.geometry.constraints.find(m.value(QStringLiteral("id")).toInt());
        if (c == found->second.geometry.constraints.end() || !c->second.isDimension() || c->second.labelPlaced)
            continue;
        c->second.labelPlaced = true;
        c->second.labelU = m.value(QStringLiteral("u")).toDouble();
        c->second.labelV = m.value(QStringLiteral("v")).toDouble();
        any = true;
    }
    if (any)
        sketchesEdited();
}

// A sketch from before values were pinned, exported before it's opened: its values are pinned now, where the
// sketch would first show them (dimDefaultPin), so the sketch shows them where the file has them.
void Document::pinUnplacedLabels(int sketch, bool flip) {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return;
    const SketchGeometry &g = found->second.geometry;
    const double px = dxfPixelMm(g.points, [&](int id) { return pointHidden(g, id); });
    QVariantList pins;
    for (const auto &[id, c] : g.constraints) {
        double u = 0, v = 0;
        if (c.isDimension() && !c.follows() && !c.labelPlaced && dimDefaultPin(g, c, px, flip, u, v))
            pins << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("u"), u}, {QStringLiteral("v"), v}};
    }
    if (!pins.isEmpty())
        pinDimensionLabels(sketch, pins);
}

QString Document::sketchDxf(int sketch, const QVariantMap &way) const {
    const bool flip = way.value(QStringLiteral("flip")).toBool(), dims = way.value(QStringLiteral("dims")).toBool();
    const QVariantList bottom = dxfBottomLine(sketch, way);
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return QString();
    const SketchGeometry &g = found->second.geometry;
    const auto num = [](double v) { return QString::number(std::abs(v) < 1e-12 ? 0.0 : v, 'g', 15); };
    using P2 = std::array<double, 2>;
    // The sheet: seen from the front side (from the back, u runs the other way), then turned about the
    // sketch's origin so the bottom line runs level, start to end along +x. Only its direction counts (owner,
    // 2026-11-13): the line is never drawn, and the whole sketch is on the sheet wherever the line was.
    const auto seen = [&](double u, double v) { return P2{flip ? -u : u, v}; };
    double c = 1, s = 0;
    if (bottom.size() == 4) {
        const P2 a = seen(bottom[0].toDouble(), bottom[1].toDouble()), b = seen(bottom[2].toDouble(), bottom[3].toDouble());
        const double l = std::hypot(b[0] - a[0], b[1] - a[1]);
        if (l > 1e-9) {
            c = (b[0] - a[0]) / l;
            s = -(b[1] - a[1]) / l;
        }
    }
    const auto at = [&](double u, double v) { const P2 q = seen(u, v); return P2{c * q[0] - s * q[1], s * q[0] + c * q[1]}; };
    const auto pt = [&](const SketchGeometry::Point &p) { return at(p.u, p.v); };
    const auto xy = [&](int code, const P2 &p) { return QStringLiteral("%1\n%2\n%3\n%4\n%5\n0\n").arg(code).arg(num(p[0])).arg(code + 10).arg(num(p[1])).arg(code + 20); };
    const auto deg = [](const P2 &centre, const P2 &p) { double d = std::atan2(p[1] - centre[1], p[0] - centre[0]) * 180 / M_PI; return d < 0 ? d + 360 : d; };
    QString ents;
    const QString sk = QStringLiteral("8\nSKETCH\n"), dm = QStringLiteral("8\nDIMENSIONS\n");
    double box[4] = {1e300, 1e300, -1e300, -1e300};    // what's drawn: the file's extents and starting view
    const auto grow = [&](const P2 &p) {
        box[0] = std::min(box[0], p[0]), box[1] = std::min(box[1], p[1]), box[2] = std::max(box[2], p[0]), box[3] = std::max(box[3], p[1]);
    };
    const auto line = [&](const QString &layer, const P2 &a, const P2 &b) {
        ents += QStringLiteral("0\nLINE\n") + layer + xy(10, a) + xy(11, b);
        grow(a), grow(b);
    };
    const auto arc = [&](const QString &layer, const P2 &centre, double r, double from, double to) {
        ents += QStringLiteral("0\nARC\n") + layer + xy(10, centre) + QStringLiteral("40\n%1\n50\n%2\n51\n%3\n").arg(num(r), num(from), num(to));
        const double span = std::fmod(to - from + 360, 360);
        for (double d : {from, to, 0.0, 90.0, 180.0, 270.0})
            if (std::fmod(d - from + 360, 360) <= span + 1e-9)
                grow({centre[0] + r * std::cos(d * M_PI / 180), centre[1] + r * std::sin(d * M_PI / 180)});
    };
    for (const auto &[id, l] : g.lines)
        if (!g.helperLines.count(id) && !lineHidden(g, l.a, l.b) && (lineClass(g, id, l) & (kLineClass | kProjectedClass)))
            line(sk, pt(g.points.at(l.a)), pt(g.points.at(l.b)));
    for (const auto &[id, k] : g.arcs) {
        if (g.helperArcs.count(id) || lineHidden(g, k.c, k.c) || !(arcClass(g, id, k) & (kLineClass | kProjectedClass)))
            continue;
        const P2 centre = pt(g.points.at(k.c));
        if (k.circle()) {
            ents += QStringLiteral("0\nCIRCLE\n") + sk + xy(10, centre) + QStringLiteral("40\n%1\n").arg(num(g.radius(id)));
            grow({centre[0] - g.radius(id), centre[1] - g.radius(id)}), grow({centre[0] + g.radius(id), centre[1] + g.radius(id)});
            continue;
        }
        // Counter-clockwise from a to b on the sketch; seen from the back it runs the other way.
        const P2 a = pt(g.points.at(k.a)), b = pt(g.points.at(k.b));
        arc(sk, centre, g.radius(id), deg(centre, flip ? b : a), deg(centre, flip ? a : b));
    }
    for (const auto &[id, k] : g.curves) {
        if (!(curveClass(g, id, k) & (kLineClass | kProjectedClass)))
            continue;
        for (const auto &run : g.curvePath(id)) {
            if (run.size() < 2)
                continue;
            ents += QStringLiteral("0\nPOLYLINE\n") + sk + QStringLiteral("66\n1\n10\n0\n20\n0\n30\n0\n70\n0\n");
            for (const auto &p : run) {
                ents += QStringLiteral("0\nVERTEX\n") + sk + xy(10, pt(p));
                grow(pt(p));
            }
            ents += QStringLiteral("0\nSEQEND\n") + sk;
        }
    }
    // Dimensions as plain graphics (laser sites choke on DIMENSION blocks): line, ticks, extension lines, text.
    if (dims) {
        // Drawn as the sketch shows them (see dxfPixelMm and the notes above it): text, arrows and dashes at their
        // screen size with the sketch filling the window; every place exactly where the sketch has it.
        const double px = dxfPixelMm(g.points, [&](int id) { return pointHidden(g, id); });
        const QString dash = dm + QStringLiteral("6\nDASHED\n");
        const double capH = 0.7 * 12 * px;                     // 12 px type: its capitals
        const auto textWide = [&](const QString &t) { return 0.55 * 12 * px * double(t.size()); };
        // Centred on its place (72/73, for CAD apps); 10/20 is its left end on the baseline, where viewers that
        // ignore the centring (Inkscape) start it.
        const auto text = [&](const P2 &c, const QString &t) {
            const double w = textWide(t);
            const P2 left{c[0] - w / 2, c[1] - capH / 2};
            ents += QStringLiteral("0\nTEXT\n") + dm + xy(10, left) + QStringLiteral("40\n%1\n1\n%2\n72\n1\n").arg(num(capH), t) + xy(11, c)
                    + QStringLiteral("73\n2\n");
            grow(left), grow({c[0] + w / 2, c[1] + capH / 2});
        };
        const auto nearestOn = [](const P2 &p, const P2 &a, const P2 &b) {
            const double dx = b[0] - a[0], dy = b[1] - a[1], l = dx * dx + dy * dy;
            const double t = l > 0 ? std::clamp(((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l, 0.0, 1.0) : 0;
            return P2{a[0] + dx * t, a[1] + dy * t};
        };
        const auto arrow = [&](const P2 &tip, const P2 &back) {        // filled, 8 px long, 7 px across
            const double l = std::max(1e-12, std::hypot(tip[0] - back[0], tip[1] - back[1]));
            const double dx = (tip[0] - back[0]) / l, dy = (tip[1] - back[1]) / l;
            const P2 w1{tip[0] - dx * 8 * px - dy * 3.5 * px, tip[1] - dy * 8 * px + dx * 3.5 * px};
            const P2 w2{tip[0] - dx * 8 * px + dy * 3.5 * px, tip[1] - dy * 8 * px - dx * 3.5 * px};
            ents += QStringLiteral("0\nSOLID\n") + dm + xy(10, tip) + xy(11, w1) + xy(12, w2) + xy(13, w2);
            grow(tip), grow(w1), grow(w2);
        };
        for (const auto &[id, con] : g.constraints) {
            SketchGeometry::Point fa, fb;
            if (!dimEnds(g, con, fa, fb))
                continue;
            const double value = con.driven ? g.valueOf(con) : con.value;
            const auto label = [&](double shownValue) {
                return (con.driven ? QStringLiteral("(") : QString()) + (con.expr.isEmpty() ? QString() : QStringLiteral("Fx "))
                       + dimShown(shownValue, con.unit) + (con.driven ? QStringLiteral(")") : QString());
            };
            if (con.type == QLatin1String("angle")) {
                AngleLook k;
                if (!dimAngleLook(g, con, px, k))
                    continue;
                const P2 centre = at(k.xu, k.xv);
                const auto onArc = [&](double t) { return at(k.xu + k.r * std::cos(t), k.xv + k.r * std::sin(t)); };
                const P2 p0 = onArc(k.from), p1 = onArc(k.from + k.sweep);
                // A mirror (seen from the back) turns the sweep the other way; DXF arcs run counter-clockwise.
                if ((flip ? -k.sweep : k.sweep) > 0)
                    arc(dash, centre, k.r, deg(centre, p0), deg(centre, p1));
                else
                    arc(dash, centre, k.r, deg(centre, p1), deg(centre, p0));
                arrow(p0, onArc(k.from + k.sweep / 40));
                arrow(p1, onArc(k.from + k.sweep * 39 / 40));
                // From a line's nearer end to just past the arc, when the arc isn't on the line itself.
                const auto ends = [&](const char *key) { const QVariantList e = k.f.value(QLatin1String(key)).toList(); return std::array<double, 4>{e[0].toDouble(), e[1].toDouble(), e[2].toDouble(), e[3].toDouble()}; };
                for (int i = 0; i < 2; ++i) {
                    if (k.f.value(QLatin1String(i ? "axis2" : "axis1")).toBool())
                        continue;
                    const auto e = ends(i ? "ends2" : "ends1");
                    const double au = i ? k.a2u : k.a1u, av = i ? k.a2v : k.a1v;
                    const double ta = (e[0] - k.xu) * au + (e[1] - k.xv) * av, tb = (e[2] - k.xu) * au + (e[3] - k.xv) * av;
                    const double lo = std::min(ta, tb), hi = std::max(ta, tb), over = 3 * px;
                    double r0 = 0, r1 = 0;
                    if (k.r > hi) r0 = hi, r1 = k.r + over;
                    else if (k.r < lo) r0 = k.r - over, r1 = lo;
                    if (r1 - r0 > over * 1.5)
                        line(dash, at(k.xu + au * r0, k.xv + av * r0), at(k.xu + au * r1, k.xv + av * r1));
                }
                text(at(k.spotU, k.spotV), label(k.flipped ? M_PI - value : value));
                continue;
            }
            const P2 a = pt(fa), b = pt(fb);
            double lu = con.labelU, lv = con.labelV;
            if (!con.labelPlaced)
                dimDefaultPin(g, con, px, flip, lu, lv);
            const P2 spot = at((fa.u + fb.u) / 2 + lu, (fa.v + fb.v) / 2 + lv);
            if (con.type != QLatin1String("length"))
                line(dm, a, b);
            // The dashed line from the value's tag (12 px type, 7 px each side, 22 px tall) back to what it measures.
            const QString t = label(value);
            const double hw = (textWide(t) + 14 * px) / 2, hh = 11 * px;
            const P2 near = nearestOn(spot, a, b);
            const P2 from{std::clamp(near[0], spot[0] - hw, spot[0] + hw), std::clamp(near[1], spot[1] - hh, spot[1] + hh)};
            const P2 to = nearestOn(from, a, b);
            if (std::hypot(from[0] - to[0], from[1] - to[1]) > 14 * px)
                line(dash, from, to);
            text(spot, t);
        }
    }
    // Extents and the starting view (the *ACTIVE viewport): the whole drawing with a 5% margin, so a viewer opens
    // on all of it. Only the view: the sizes stay 1:1 in mm.
    if (box[0] > box[2])
        box[0] = box[1] = 0, box[2] = box[3] = 1;
    const P2 lo{box[0], box[1]}, hi{box[2], box[3]};
    const double wide = std::max(hi[0] - lo[0], 1e-6), tall = std::max(hi[1] - lo[1], 1e-6);
    const QString header = QStringLiteral("9\n$EXTMIN\n") + xy(10, lo) + QStringLiteral("9\n$EXTMAX\n") + xy(10, hi)
        + QStringLiteral("9\n$LIMMIN\n10\n%1\n20\n%2\n9\n$LIMMAX\n10\n%3\n20\n%4\n").arg(num(lo[0]), num(lo[1]), num(hi[0]), num(hi[1]));
    const QString view = QStringLiteral("0\nTABLE\n2\nVPORT\n70\n1\n0\nVPORT\n2\n*ACTIVE\n70\n0\n10\n0\n20\n0\n11\n1\n21\n1\n"
                                        "12\n%1\n22\n%2\n13\n0\n23\n0\n14\n1\n24\n1\n15\n1\n25\n1\n16\n0\n26\n0\n36\n1\n"
                                        "17\n0\n27\n0\n37\n0\n40\n%3\n41\n%4\n42\n50\n43\n0\n44\n0\n50\n0\n51\n0\n"
                                        "71\n0\n72\n100\n73\n1\n74\n3\n75\n0\n76\n0\n77\n0\n78\n0\n0\nENDTAB\n")
                             .arg(num((lo[0] + hi[0]) / 2), num((lo[1] + hi[1]) / 2), num(tall * 1.05), num(wide / tall));
    // DASHED: the sketch's 3 px dash, 3 px gap (dimension leaders, angle arcs).
    const double dashMm = 3 * dxfPixelMm(g.points, [&](int id) { return pointHidden(g, id); });
    const QString dashed = QStringLiteral("0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed\n72\n65\n73\n2\n40\n%1\n49\n%2\n49\n%3\n")
                               .arg(num(2 * dashMm), num(dashMm), num(-dashMm));
    // Latin-1 (ANSI_1252): the degree sign of an angle's value is one byte, read the same by CAD apps and Inkscape.
    return QStringLiteral("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$DWGCODEPAGE\n3\nANSI_1252\n9\n$INSUNITS\n70\n4\n") + header + QStringLiteral("0\nENDSEC\n"
                               "0\nSECTION\n2\nTABLES\n") + view + QStringLiteral("0\nTABLE\n2\nLTYPE\n70\n2\n0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n")
                + dashed + QStringLiteral("0\nENDTAB\n"
                               "0\nTABLE\n2\nLAYER\n70\n%1\n0\nLAYER\n2\nSKETCH\n70\n0\n62\n7\n6\nCONTINUOUS\n").arg(dims ? 2 : 1)
                + (dims ? QStringLiteral("0\nLAYER\n2\nDIMENSIONS\n70\n0\n62\n3\n6\nCONTINUOUS\n") : QString())
                + QStringLiteral("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n") + ents
                + QStringLiteral("0\nENDSEC\n0\nEOF\n");
}

QString Document::exportSketchDxf(const QString &path, int sketch, const QVariantMap &way) {
    QString target = path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    if (!target.endsWith(QLatin1String(".dxf"), Qt::CaseInsensitive))
        target += QStringLiteral(".dxf");
    QVariantMap kept = way;
    const int from = kept.contains(QStringLiteral("row")) ? kept.take(QStringLiteral("row")).toInt() : -1;
    if (kept.value(QStringLiteral("dims")).toBool())
        pinUnplacedLabels(sketch, kept.value(QStringLiteral("flip")).toBool());   // before the file and its time stamp
    const QByteArray text = sketchDxf(sketch, kept).toLatin1();
    if (text.isEmpty())
        return QStringLiteral("Pick a sketch to export first.");
    QSaveFile file(target);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text) || file.write(text) != text.size() || !file.commit())
        return QStringLiteral("Couldn't write %1.").arg(QFileInfo(target).fileName());
    // Listed under its sketch: the row it was reopened from, else the one already writing this file, else a new one.
    // `exported_at`: when (UTC), kept in the design file; the sketch changed after that = out of date.
    stampSketches();
    const QJsonObject record{{QStringLiteral("sketch"), sketch}, {QStringLiteral("path"), target},
                             {QStringLiteral("way"), QJsonObject::fromVariantMap(kept)},
                             {QStringLiteral("exported_at"), QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs)}};
    int row = from >= 0 && from < m_dxfExports.size() ? from : -1;
    for (int i = 0; row < 0 && i < m_dxfExports.size(); ++i)
        if (m_dxfExports[i].toObject().value(QStringLiteral("path")).toString() == target)
            row = i;
    if (row >= 0)
        m_dxfExports[row] = record;
    else
        m_dxfExports.append(record);
    emit structureChanged();
    return QString();
}

QVariantMap Document::pickSketch(int sketch, QVector3D origin, QVector3D direction, float pointReach, float edgeReach,
                                 int allow) const {
    QVariantMap none{{QStringLiteral("kind"), QString()}};
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return none;
    const Named &s = found->second;
    const SketchGeometry &g = s.geometry;
    const QVector3D d = direction.normalized();
    auto hit = [&](const char *kind, int index, float t) {
        return QVariantMap{{QStringLiteral("kind"), QString::fromLatin1(kind)}, {QStringLiteral("sketch"), sketch},
                           {QStringLiteral("index"), index}, {QStringLiteral("depth"), t}};
    };
    int best = 0;
    float bestScore = INFINITY, bestT = 0;
    for (const auto &[id, p] : g.points) {
        if (pointHidden(g, id) || !(allow & pointClass(g, id)))
            continue;                     // a circle's rim point or a helper isn't a point you can see
        const QVector3D at = onSketch(s, p.u, p.v);
        const float t = QVector3D::dotProduct(at - origin, d);
        const float reach = std::max(t, 1.0f) * pointReach;
        const float gap = (origin + d * t - at).length();
        if (t > 0 && gap <= reach && gap / reach < bestScore) {
            best = id;
            bestScore = gap / reach;
            bestT = t;
        }
    }
    if (best)
        return hit("sketch_point", best, bestT);
    for (const auto &[id, l] : g.lines) {
        if (g.helperLines.count(id) || lineHidden(g, l.a, l.b) || !(allow & lineClass(g, id, l)))
            continue;
        const auto [t, gap] = raySegment(origin, d, onSketch(s, g.points.at(l.a).u, g.points.at(l.a).v),
                                         onSketch(s, g.points.at(l.b).u, g.points.at(l.b).v));
        const float reach = std::max(t, 1.0f) * edgeReach;
        if (gap <= reach && gap / reach < bestScore) {
            best = id;
            bestScore = gap / reach;
            bestT = t;
        }
    }
    // Arcs and the other curves, piece by piece along them.
    const char *bestKind = "sketch_line";
    auto along = [&](const std::vector<std::vector<SketchGeometry::Point>> &paths, const char *kind, int id) {
        for (const auto &path : paths)
            for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                const auto [t, gap] = raySegment(origin, d, onSketch(s, path[i].u, path[i].v),
                                                 onSketch(s, path[i + 1].u, path[i + 1].v));
                const float reach = std::max(t, 1.0f) * edgeReach;
                if (gap <= reach && gap / reach < bestScore) {
                    best = id;
                    bestKind = kind;
                    bestScore = gap / reach;
                    bestT = t;
                }
            }
    };
    for (const auto &[id, k] : g.arcs)
        if (!g.helperArcs.count(id) && !lineHidden(g, k.c, k.c) && (allow & arcClass(g, id, k)))
            along(g.arcPath(id), "sketch_arc", id);
    for (const auto &[id, k] : g.curves)
        if (allow & curveClass(g, id, k))
            along(withFrame(g, id), "sketch_curve", id);
    // A text is grabbed anywhere on its letters, not only on their outlines (owner, t62u): a press
    // inside a letter's body counts as right on it.
    {
        const QVector3D o = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
        const QVector3D x = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
        const QVector3D y = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
        const QVector3D n = QVector3D::crossProduct(x, y).normalized();
        const float facing = QVector3D::dotProduct(d, n);
        if (std::abs(facing) > 1e-6f) {
            const float t = QVector3D::dotProduct(o - origin, n) / facing;
            if (t > 0) {
                const QVector3D at = origin + d * t - o;
                const double pu = QVector3D::dotProduct(at, x) / x.lengthSquared(), pv = QVector3D::dotProduct(at, y) / y.lengthSquared();
                for (const auto &[id, k] : g.curves) {
                    if (k.type != QLatin1String("text") || !(allow & curveClass(g, id, k)))
                        continue;
                    // Inside a letter, or within a third of the letter height of one: the thin strokes
                    // and the gaps between letters count too, so a press that only misses a stroke
                    // by a hair still grabs the text instead of the line under it (owner, t66u).
                    int crossings = 0;
                    const double band = std::max(0.3 * k.value, 1e-3), band2 = band * band;
                    bool near = false;
                    for (const auto &path : g.curvePath(id))
                        for (std::size_t i = 0; i < path.size(); ++i) {
                            const auto &a = path[i], &b = path[(i + 1) % path.size()];
                            if ((a.v > pv) != (b.v > pv) && pu < a.u + (pv - a.v) / (b.v - a.v) * (b.u - a.u))
                                ++crossings;
                            if (!near) {
                                const double ex = b.u - a.u, ey = b.v - a.v, len2 = ex * ex + ey * ey;
                                const double f = len2 > 1e-12 ? std::clamp(((pu - a.u) * ex + (pv - a.v) * ey) / len2, 0.0, 1.0) : 0.0;
                                const double dx = pu - (a.u + f * ex), dy = pv - (a.v + f * ey);
                                near = dx * dx + dy * dy <= band2;
                            }
                        }
                    if (near)
                        crossings = 1;
                    if (crossings % 2 == 1 && bestScore > 0.0f) {
                        best = id;
                        bestKind = "sketch_curve";
                        bestScore = 0.0f;
                        bestT = t;
                        break;
                    }
                }
            }
        }
    }
    return best ? hit(bestKind, best, bestT) : none;
}

namespace {

omamake::Mesh emptyMesh() {
    omamake::Mesh out;
    for (int i = 0; i < 3; ++i) {
        out.min[i] = std::numeric_limits<float>::max();
        out.max[i] = std::numeric_limits<float>::lowest();
    }
    return out;
}

void finish(omamake::Mesh &out) {
    if (out.positions.empty())
        for (int i = 0; i < 3; ++i)
            out.min[i] = out.max[i] = 0;
}

} // namespace

void Document::fillSketches(MeshGeometry *target, MeshGeometry *fullTarget, MeshGeometry *construction,
                            MeshGeometry *constructionFull, MeshGeometry *projected, MeshGeometry *projectedDashed,
                            const QVariantList &sketches, float radius) const {
    if (!target || !fullTarget || !construction || !constructionFull || !projected || !projectedDashed)
        return;
    // Everything the lines below depend on: each sketch's shape (sketchStamp), what holds it (its constraints, for
    // the fully-constrained colour), what's projected, its plane, then the line width and the two show options.
    // Part way through a glide (m_tween) they're always made again.
    std::size_t stamp = 0;
    const auto mix = [&](std::size_t h) { stamp ^= h + 0x9e3779b97f4a7c15ULL + (stamp << 6) + (stamp >> 2); };
    const auto real = [&](double d) { mix(std::hash<double>{}(d)); };
    for (const QVariant &v : sketches) {
        const auto found = m_sketches.find(v.toInt());
        mix(std::size_t(v.toInt()));
        if (found == m_sketches.end())
            continue;
        const SketchGeometry &g = found->second.geometry;
        mix(sketchStamp(g));
        for (const auto &[id, c] : g.constraints) {
            mix(std::size_t(id)); mix(qHash(c.type)); mix(std::size_t(c.first)); mix(std::size_t(c.second));
            mix(std::size_t(c.third)); mix(std::size_t(c.driven));
        }
        mix(g.projectedPoints.size());
        for (const int id : g.projectedPoints)
            mix(std::size_t(id));
        for (const char *axis : {"origin", "xAxis", "yAxis"}) {
            const QVector3D p = found->second.plane.value(QLatin1String(axis)).value<QVector3D>();
            real(p.x()); real(p.y()); real(p.z());
        }
    }
    real(radius);
    mix(std::size_t(m_showPoints) * 2 + std::size_t(m_showProjected));
    MeshGeometry *const now[6] = {target, fullTarget, construction, constructionFull, projected, projectedDashed};
    DrawnSketches &drawn = m_drawnSketches[target];
    const bool same = !m_tween && drawn.stamp == stamp
                   && std::equal(std::begin(now), std::end(now), std::begin(drawn.targets),
                                 [](MeshGeometry *a, const QPointer<MeshGeometry> &b) { return b && a == b.data(); });
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
    if (same) {
        if (say)
            std::fprintf(stderr, "sketch lines: as drawn, kept\n");
        return;
    }
    // Not editing a sketch (owner, 2026-11-25: opening a file drew one sketch of 22 circles in 51-114 ms on the
    // window's thread): made in the background from a copy of the sketches, the lines as they were stay drawn until
    // the new ones land. While a sketch is open, or part way through a glide, they're made here, at once, so a drag
    // is drawn the same frame.
    const std::uint64_t turn = ++drawn.turn;
    const bool later = !m_tween && m_openSketch == 0;
    if (later && drawn.coming == stamp
        && std::equal(std::begin(now), std::end(now), std::begin(drawn.targets),
                      [](MeshGeometry *a, const QPointer<MeshGeometry> &b) { return b && a == b.data(); })) {
        --drawn.turn;                    // the one on its way is this very one
        if (say)
            std::fprintf(stderr, "sketch lines: on their way, kept\n");
        return;
    }
    for (int i = 0; i < 6; ++i)
        drawn.targets[i] = now[i];
    if (later) {
        auto copies = std::make_shared<std::vector<Named>>();
        for (const QVariant &v : sketches)
            if (const auto found = m_sketches.find(v.toInt()); found != m_sketches.end())
                copies->push_back(found->second);
        drawn.coming = stamp;
        bool lines[6];
        for (int i = 0; i < 6; ++i)
            lines[i] = now[i]->lines();
        const QPointer<Document> self(const_cast<Document *>(this));
        const MeshGeometry *key = target;
        const bool showPoints = m_showPoints, showProjected = m_showProjected;
        const auto askedAt = std::chrono::steady_clock::now();
        m_drawPool.start(guarded("sketch drawing", [self, copies, key, turn, stamp, radius, showPoints, showProjected, askedAt,
                          l0 = lines[0], l1 = lines[1], l2 = lines[2], l3 = lines[3], l4 = lines[4], l5 = lines[5]] {
            std::vector<LinesFrom> from;
            for (const Named &n : *copies)
                from.push_back({&n, &n.geometry, nullptr});
            omamake::Mesh out[6];
            makeSketchLines(from, showPoints, showProjected, radius, out);
            const bool flags[6] = {l0, l1, l2, l3, l4, l5};
            auto packed = std::make_shared<std::vector<MeshGeometry::Packed>>();
            for (int i = 0; i < 6; ++i)
                packed->push_back(MeshGeometry::pack(out[i], flags[i]));
            const double workMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - askedAt).count();
            if (self.isNull())
                return;
            QMetaObject::invokeMethod(self.data(), [self, key, turn, stamp, packed, workMs, askedAt] {
                if (self.isNull())
                    return;
                const auto found = self->m_drawnSketches.find(key);
                if (found == self->m_drawnSketches.end() || found->second.turn != turn)
                    return;                  // drawn again since: that one counts
                DrawnSketches &d = found->second;
                const auto l = std::chrono::steady_clock::now();
                for (int i = 0; i < 6; ++i)
                    if (d.targets[i])
                        d.targets[i]->setPacked((*packed)[std::size_t(i)]);
                d.stamp = stamp;
                d.coming = 0;
                static const bool sayLanded = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
                if (sayLanded)
                    std::fprintf(stderr, "sketch lines: made off the window's thread in %.1f ms, landed %.1f ms after, handed over %.1f ms\n",
                                 workMs, std::chrono::duration<double, std::milli>(l - askedAt).count() - workMs,
                                 std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - l).count());
            }, Qt::QueuedConnection);
        }));
        return;
    }
    drawn.coming = 0;
    const auto madeFrom = std::chrono::steady_clock::now();
    std::vector<LinesFrom> from;
    std::vector<std::set<int>> held;
    held.reserve(std::size_t(sketches.size()));
    for (const QVariant &v : sketches) {
        const auto found = m_sketches.find(v.toInt());
        if (found == m_sketches.end())
            continue;
        const bool between = m_tween && m_tween->sketch == found->first;
        held.push_back(between ? (m_tween->t < 0.5 ? m_tween->heldFrom : m_tween->heldTo) : found->second.geometry.fullyConstrained());
        from.push_back({&found->second, &shownGeometry(found->first, found->second.geometry), &held.back()});
    }
    omamake::Mesh out[6];
    makeSketchLines(from, m_showPoints, m_showProjected, radius, out);
    for (int i = 0; i < 6; ++i)
        now[i]->setMesh(out[i]);
    drawn.stamp = m_tween ? 0 : stamp;     // a glide's in-between is never kept as drawn
    if (say)
        std::fprintf(stderr, "sketch lines: made in %.1f ms\n",
                     std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - madeFrom).count());
}

void Document::makeSketchLines(const std::vector<LinesFrom> &from, bool showPoints, bool showProjected, float radius,
                               omamake::Mesh (&outs)[6]) {
    for (omamake::Mesh &m : outs)
        m = emptyMesh();
    omamake::Mesh &free = outs[0], &full = outs[1], &dashed = outs[2], &dashedFull = outs[3], &fromModel = outs[4],
                  &fromModelDashed = outs[5];
    const auto lineHidden = [showProjected](const SketchGeometry &g, int a, int b) {
        return !showProjected && g.projectedPoints.count(a) && g.projectedPoints.count(b);
    };
    const auto pointHidden = [showPoints, showProjected](const SketchGeometry &g, int id) {
        return g.isHidden(id) || !showPoints || (!showProjected && g.projectedPoints.count(id));
    };
    for (const LinesFrom &one : from) {
        const Named &s = *one.sketch;
        const std::set<int> held = one.held ? *one.held : s.geometry.fullyConstrained();
        const SketchGeometry &g = *one.shown;
        const auto solidIn = [&](bool isProjected, bool fully) -> omamake::Mesh & {
            return isProjected ? fromModel : fully ? full : free;
        };
        const auto dashedIn = [&](bool isProjected, bool fully) -> omamake::Mesh & {
            return isProjected ? fromModelDashed : fully ? dashedFull : dashed;
        };
        for (const auto &[id, l] : g.lines) {
            if (g.helperLines.count(id) || lineHidden(g, l.a, l.b))
                continue;
            const auto &a = g.points.at(l.a), &b = g.points.at(l.b);
            const bool fully = held.count(l.a) && held.count(l.b);
            const bool isProjected = g.projectedPoints.count(l.a) && g.projectedPoints.count(l.b);
            if (g.constructionLines.count(id))
                addDashed(dashedIn(isProjected, fully), {onSketch(s, a.u, a.v), onSketch(s, b.u, b.v)}, radius);
            else
                addTube(solidIn(isProjected, fully),
                        onSketch(s, a.u, a.v), onSketch(s, b.u, b.v), radius);
        }
        auto tubes = [&](const std::vector<std::vector<SketchGeometry::Point>> &paths, bool fully, bool isConstruction,
                         bool isProjected = false) {
            for (const auto &path : paths) {
                std::vector<QVector3D> at;
                for (const auto &p : path)
                    at.push_back(onSketch(s, p.u, p.v));
                // Lite in low-power mode only: no more points than the screen shows (within a third of the line's
                // half width, about a third of a pixel at the view's centre). Viewing and editing only.
                at = screenSized(at, radius * 0.35f);
                if (isConstruction) {
                    addDashed(dashedIn(isProjected, fully), at, radius);
                } else {
                    // Points closer than half the line's own width (under a pixel: radius follows the zoom,
                    // and zooming in draws again) go into one tube, so a sketch of a thousand small curves
                    // isn't a hundred thousand tubes nobody can see apart.
                    std::vector<QVector3D> kept{at.front()};
                    for (std::size_t i = 1; i < at.size(); ++i)
                        if (i + 1 == at.size() || (at[i] - kept.back()).length() >= 0.5f * radius)
                            kept.push_back(at[i]);
                    addTubePath(solidIn(isProjected, fully), kept, radius);
                }
            }
        };
        for (const auto &[id, k] : g.arcs)
            if (!g.helperArcs.count(id) && !lineHidden(g, k.c, k.c))
                tubes(g.arcPath(id), held.count(k.c) && held.count(k.a) && held.count(k.b), g.constructionArcs.count(id),
                      g.projectedPoints.count(k.c));
        for (const auto &[id, k] : g.curves) {
            const bool whole = std::all_of(k.points.begin(), k.points.end(), [&](int p) { return held.count(p); });
            tubes(g.curvePath(id), whole, g.constructionCurves.count(id));
            if (const auto frame = g.textFrame(id); !frame.empty())
                tubes({frame}, whole, true);          // a text's box, drawn light like a construction line
        }
        for (const auto &[id, p] : g.points)
            if (!pointHidden(g, id))
                addBall(solidIn(g.projectedPoints.count(id), held.count(id)), onSketch(s, p.u, p.v), radius * 2.2f);
    }
    for (omamake::Mesh &m : outs)
        finish(m);
}

void Document::fillProfiles(MeshGeometry *target, const QVariantList &sketches) const {
    if (!target)
        return;
    omamake::Mesh out = emptyMesh();
    for (const QVariant &v : sketches) {
        const auto found = m_sketches.find(v.toInt());
        if (found == m_sketches.end())
            continue;
        const Named &s = found->second;
        if (m_tween && m_tween->sketch == found->first && (m_tween->sameShape || m_tween->actions < 0)) {
            // Part way through a step that only moves things: the shading follows the lines. Drawn as it
            // was before this opening: that state's shading (part way across a step that adds or takes
            // away, the state it starts from: an area fills once its shape is whole).
            const auto [paths, groups, exact] = profilePaths(m_tween->sameShape ? m_tween->shown : m_tween->from);
            for (const profiles::Profile &p : profiles::find(paths, 0, 1e-4, groups, exact).profiles)
                addProfile(out, s, p);
            continue;
        }
        if (const auto coming = m_areasComing.find(found->first);
            coming != m_areasComing.end() && coming->second == sketchStamp(s.geometry)) {
            const auto known = m_profiles.find(found->first);
            if (known == m_profiles.end() || known->second.stamp != coming->second)
                continue;                // worked out in the background: drawn when they land (areasReady)
        }
        const auto &all = profilesOf(v.toInt(), s);
        auto &triangles = m_profiles.at(v.toInt()).triangles;
        if (triangles.size() != all.size()) {
            triangles.clear();
            for (const profiles::Profile &p : all) {
                triangles.push_back(profiles::triangles(p));
            }
        }
        for (std::size_t i = 0; i < all.size(); ++i)
            addProfile(out, s, all[i], &triangles[i]);
    }
    finish(out);
    target->setMesh(out);
}

// QML's handlers run before any C++ connection to a signal, so the old profiles go first: a
// connection clearing them would leave the shading drawn from the old ones.
void Document::sketchesEdited() {
    if (syncLinks())
        emit historyChanged();       // a link's issue appeared or went: the marks in the timeline
    noteLiveMove();   // the kept areas are checked against the sketch itself (profilesOf)
    emit sketchesChanged();
}

const std::vector<profiles::Profile> &Document::profilesOf(int id, const Named &sketch) const {
    const std::size_t stamp = sketchStamp(sketch.geometry);
    const auto known = m_profiles.find(id);
    if (known != m_profiles.end() && known->second.stamp == stamp)
        return known->second.profiles;
    const auto [paths, groups, exact] = profilePaths(sketch.geometry);
    KeptProfiles &kept = m_profiles[id];
    kept = {stamp, profiles::find(paths, 0, 1e-4, groups, exact).profiles, {}};
    return kept.profiles;
}

Document::KeptProfiles Document::workOutAreas(const SketchGeometry &g) const {
    const auto [paths, groups, exact] = profilePaths(g);
    KeptProfiles out{sketchStamp(g), profiles::find(paths, 0, 1e-4, groups, exact).profiles, {}};
    for (const profiles::Profile &p : out.profiles)
        out.triangles.push_back(profiles::triangles(p));
    return out;
}

// The work on a worker thread, this one waiting for it in its own event loop: the window keeps drawing,
// animating the busy card and answering the compositor (so it is never "not responding"). Clicks and keys
// wait until it is done (they would change what the worker is reading); timers and drawing go on.
void Document::offUiThread(const QString &what, const std::function<void()> &work) {
    const bool was = m_working;
    const QString wasWhat = m_workingWhat;
    m_working = true;
    m_workingWhat = what;
    emit workingChanged();
    QEventLoop wait;
    const bool madeBefore = omamake::noTimeLimit();   // a step made again (stop.h): no time limit there either
    QThread *worker = QThread::create([this, &work, madeBefore] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        const omamake::NoTimeLimitScope noLimit(madeBefore);
        std::lock_guard<std::mutex> turn(m_engineLock);
        work();
    });
    connect(worker, &QThread::finished, &wait, &QEventLoop::quit, Qt::QueuedConnection);
    worker->start();
    wait.exec(QEventLoop::ExcludeUserInputEvents);
    worker->wait();
    delete worker;
    m_working = was;
    m_workingWhat = wasWhat;
    emit workingChanged();
}

void Document::addProfile(omamake::Mesh &out, const Named &s, const profiles::Profile &p, const std::vector<int> *kept) const {
    const QVector3D normal = QVector3D::crossProduct(s.plane.value(QStringLiteral("xAxis")).value<QVector3D>(),
                                                     s.plane.value(QStringLiteral("yAxis")).value<QVector3D>()).normalized();
    std::vector<QVector3D> at;
    for (const auto &q : p.outer)
        at.push_back(onSketch(s, q.u, q.v));
    for (const auto &h : p.holes)
        for (const auto &q : h)
            at.push_back(onSketch(s, q.u, q.v));
    const std::vector<int> made = kept ? std::vector<int>{} : profiles::triangles(p);
    const std::vector<int> &t = kept ? *kept : made;
    for (std::size_t i = 0; i + 2 < t.size(); i += 3)
        addTriangle(out, at[t[i]], at[t[i + 1]], at[t[i + 2]], normal, normal, normal);
}

QVariantList Document::profileSpots(int sketch) const {
    const auto it = m_sketches.find(sketch);
    if (it == m_sketches.end())
        return {};
    QVariantList out;
    for (const profiles::Profile &p : profilesOf(sketch, it->second)) {
        if (p.outer.size() < 3)
            continue;
        double u = 0, v = 0;
        for (const auto &q : p.outer) {
            u += q.u / double(p.outer.size());
            v += q.v / double(p.outer.size());
        }
        out << QVariantMap{{QStringLiteral("u"), u}, {QStringLiteral("v"), v}};
    }
    return out;
}

// Every profile of these sketches, for a box drag (owner, 2026-11-20: Box select should take profiles, "whether all
// inclusive, or only whats fully in the box"): {kind "profile", sketch, index, u, v (a point inside it, as a click
// would give), paths (its outline and its holes, in the model)}.
QVariantList Document::profileOutlines(const QVariantList &sketches) const {
    QVariantList out;
    for (const QVariant &v : sketches) {
        const int id = v.toInt();
        const auto found = m_sketches.find(id);
        if (found == m_sketches.end())
            continue;
        const Named &s = found->second;
        const QVector3D o = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
        const QVector3D x = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
        const QVector3D y = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
        const auto &all = profilesOf(id, s);
        for (std::size_t i = 0; i < all.size(); ++i) {
            const profiles::Profile &p = all[i];
            if (p.outer.size() < 3)
                continue;
            QVariantList paths;
            const auto add = [&](const profiles::Path &path) {
                QVariantList run;
                for (const auto &q : path)
                    run << QVariant(o + x * float(q.u) + y * float(q.v));
                if (!path.empty())
                    run << QVariant(o + x * float(path.front().u) + y * float(path.front().v));   // closed
                paths << QVariant(run);
            };
            add(p.outer);
            for (const auto &h : p.holes)
                add(h);
            // A point inside: the middle when it is (most are), else the first of a fine grid over its box that is.
            double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300, mu = 0, mv = 0;
            for (const auto &q : p.outer) {
                u0 = std::min(u0, q.u), u1 = std::max(u1, q.u), v0 = std::min(v0, q.v), v1 = std::max(v1, q.v);
                mu += q.u / double(p.outer.size()), mv += q.v / double(p.outer.size());
            }
            profiles::P in{mu, mv};
            bool found = profiles::contains(p, in);
            for (int a = 1; a < 40 && !found; ++a)
                for (int b = 1; b < 40 && !found; ++b) {
                    in = {u0 + (u1 - u0) * a / 40.0, v0 + (v1 - v0) * b / 40.0};
                    found = profiles::contains(p, in) && profileAt(id, in.u, in.v) == int(i);
                }
            if (!found)
                continue;
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("profile")}, {QStringLiteral("sketch"), id},
                               {QStringLiteral("index"), int(i)}, {QStringLiteral("u"), in.u}, {QStringLiteral("v"), in.v},
                               {QStringLiteral("paths"), paths}};
        }
    }
    return out;
}

QVariantMap Document::pickProfile(const QVariantList &sketches, QVector3D origin, QVector3D direction) const {
    QVariantMap best{{QStringLiteral("kind"), QString()}};
    const QVector3D d = direction.normalized();
    float bestT = INFINITY;
    for (const QVariant &v : sketches) {
        const int id = v.toInt();
        const auto found = m_sketches.find(id);
        if (found == m_sketches.end())
            continue;
        const Named &s = found->second;
        const QVector3D o = s.plane.value(QStringLiteral("origin")).value<QVector3D>();
        const QVector3D x = s.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
        const QVector3D y = s.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
        const QVector3D n = QVector3D::crossProduct(x, y).normalized();
        const float facing = QVector3D::dotProduct(d, n);
        if (std::abs(facing) < 1e-6f)
            continue;                                   // looking along the plane
        const float t = QVector3D::dotProduct(o - origin, n) / facing;
        if (t <= 0 || t >= bestT)
            continue;
        const QVector3D at = origin + d * t - o;
        const profiles::P p{QVector3D::dotProduct(at, x) / x.lengthSquared(), QVector3D::dotProduct(at, y) / y.lengthSquared()};
        const auto &all = profilesOf(id, s);
        for (std::size_t i = 0; i < all.size(); ++i)
            if (profiles::contains(all[i], p)) {
                bestT = t;
                best = {{QStringLiteral("kind"), QStringLiteral("profile")}, {QStringLiteral("sketch"), id},
                        {QStringLiteral("index"), int(i)}, {QStringLiteral("u"), p.u}, {QStringLiteral("v"), p.v},
                        {QStringLiteral("depth"), t}};
                break;
            }
    }
    return best;
}

int Document::profileAt(int sketch, double u, double v) const {
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return -1;
    const auto &all = profilesOf(sketch, found->second);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (profiles::contains(all[i], {u, v}))
            return int(i);
    return -1;
}

void Document::fillProfileParts(MeshGeometry *target, const QVariantList &parts) const {
    if (!target)
        return;
    omamake::Mesh out = emptyMesh();
    for (const QVariant &v : parts) {
        const QVariantMap part = v.toMap();
        const int id = part.value(QStringLiteral("sketch")).toInt(), index = part.value(QStringLiteral("index")).toInt();
        const auto found = m_sketches.find(id);
        if (found == m_sketches.end())
            continue;
        const auto &all = profilesOf(id, found->second);
        if (index >= 0 && std::size_t(index) < all.size())
            addProfile(out, found->second, all[index]);
    }
    finish(out);
    target->setMesh(out);
}

void Document::fillSegments(MeshGeometry *target, const QVariantList &ends, float radius, bool dashed) const {
    if (!target)
        return;
    omamake::Mesh out = emptyMesh();
    // Dashed: segments that carry on from the one before are one path, so a curve's preview
    // keeps its pattern instead of starting it again at every short piece.
    std::vector<QVector3D> path;
    for (qsizetype i = 0; i + 1 < ends.size(); i += 2) {
        const QVector3D a = ends[i].value<QVector3D>(), b = ends[i + 1].value<QVector3D>();
        if (!dashed) {
            addTube(out, a, b, radius);
            continue;
        }
        if (!path.empty() && (path.back() - a).length() > radius * 0.01f) {
            addDashed(out, path, radius);
            path.clear();
        }
        if (path.empty())
            path.push_back(a);
        path.push_back(b);
    }
    addDashed(out, path, radius);
    finish(out);
    target->setMesh(out);
}

// --- Links (owner, 2026-11-01) ---------------------------------------------------------

// The projection from the model: recorded so the history can show a chain and Break Link has
// something to break. The model can't change yet, so nothing is kept in step.
int Document::addBodyLink(SketchGeometry &g, const SketchGeometry &before, bool whole) const {
    SketchGeometry::Link link;
    for (const int p : g.projectedPoints)
        if (!before.projectedPoints.count(p))
            link.owned.insert(p);
    if (link.owned.empty())
        return 0;
    link.id = g.nextLink++;
    link.whole = whole;
    g.links.push_back(link);
    return link.id;
}

int Document::sketchOrder(int id) const {
    for (int i = 0; i < m_actions.size(); ++i) {
        const QJsonObject a = m_actions[i].toObject();
        if (a.value(QStringLiteral("type")).toString() == QLatin1String("sketch") && a.value(QStringLiteral("id")).toInt() == id)
            return i;
    }
    return -1;
}

QVariantList Document::earlierSketches(int sketch) const {
    QVariantList out;
    const int mine = sketchOrder(sketch);
    for (const auto &[id, s] : m_sketches) {
        const int at = sketchOrder(id);
        if (id != sketch && at >= 0 && at < mine)
            out << id;
    }
    return out;
}

namespace {
bool parallelPlanes(const QVariantMap &a, const QVariantMap &b) {
    const auto normal = [](const QVariantMap &p) {
        return QVector3D::crossProduct(p.value(QStringLiteral("xAxis")).value<QVector3D>(),
                                       p.value(QStringLiteral("yAxis")).value<QVector3D>()).normalized();
    };
    return std::abs(QVector3D::dotProduct(normal(a), normal(b))) > 1 - 1e-5f;
}
}

// Brings one link up to date with its source: moves what it follows, adds what the source gained
// (all of it for a whole link, only the ends and corners of the picked lines and arcs for the
// rest, which is how a Fillet or Chamfer on a picked line comes in), takes away the points
// nothing needs now. Nothing of the user's is ever taken away: what the source lost stays,
// and the link says so (red).
void Document::syncLink(const Named &target, SketchGeometry &g, SketchGeometry::Link &L, const Named &source,
                        QString &issue, QString &level) const {
    const SketchGeometry &sg = source.geometry;
    const bool flat = parallelPlanes(source.plane, target.plane);
    const QVector3D tx = target.plane.value(QStringLiteral("xAxis")).value<QVector3D>();
    const QVector3D ty = target.plane.value(QStringLiteral("yAxis")).value<QVector3D>();
    const QVector3D to = target.plane.value(QStringLiteral("origin")).value<QVector3D>();
    const auto flatten = [&](const SketchGeometry::Point &p) {
        const QVector3D d = onSketch(source, p.u, p.v) - to;
        return SketchGeometry::Point{double(QVector3D::dotProduct(d, tx)), double(QVector3D::dotProduct(d, ty))};
    };
    bool moved = false, lost = false;

    if (L.whole) {
        std::set<int> used;
        for (const auto &[id, l] : sg.lines)
            if (!sg.helperLines.count(id)) {
                L.lines.try_emplace(id, 0);
                used.insert(l.a);
                used.insert(l.b);
            }
        if (flat)
            for (const auto &[id, k] : sg.arcs)
                if (!sg.helperArcs.count(id)) {
                    L.arcs.try_emplace(id, 0);
                    used.insert(k.c);
                    used.insert(k.a);
                    used.insert(k.b);
                }
        for (const auto &[id, p] : sg.points)
            if (!sg.isHidden(id) && !used.count(id))
                L.wantPoints.insert(id);
    }

    // Ours for a source point, made if it isn't there; 0 when the user took it off.
    const auto ensure = [&](int sp, bool picked) -> int {
        const auto src = sg.points.find(sp);
        if (src == sg.points.end())
            return 0;
        const SketchGeometry::Point at = flatten(src->second);
        int &mine = L.points[sp];
        if (mine < 0)
            return 0;
        auto it = g.points.find(mine);
        if (mine > 0 && it == g.points.end() && picked) {
            mine = -1;                                   // a point picked by itself, deleted by the user
            return 0;
        }
        if (mine == 0 || it == g.points.end()) {
            mine = g.nextPoint++;
            g.points[mine] = at;
        } else if (std::hypot(it->second.u - at.u, it->second.v - at.v) > 1e-9) {
            it->second = at;
            moved = true;
        }
        g.projectedPoints.insert(mine);
        L.owned.insert(mine);
        if (sg.helperPoints.count(sp))
            g.helperPoints.insert(mine);
        return mine;
    };

    for (auto &[sl, ol] : L.lines) {
        if (ol < 0)
            continue;
        const auto s = sg.lines.find(sl);
        if (s == sg.lines.end()) {
            lost = true;
            continue;
        }
        if (ol > 0 && !g.lines.count(ol)) {
            ol = -1;                                     // the user deleted it: it stays deleted
            continue;
        }
        const int a = ensure(s->second.a, false), b = ensure(s->second.b, false);
        if (!a || !b)
            continue;
        if (ol == 0)
            ol = g.nextLine++;
        g.lines[ol] = {a, b};
        if (sg.constructionLines.count(sl))
            g.constructionLines.insert(ol);
    }
    for (auto &[sa, oa] : L.arcs) {
        if (oa < 0 || !flat)
            continue;
        const auto s = sg.arcs.find(sa);
        if (s == sg.arcs.end()) {
            lost = true;
            continue;
        }
        if (oa > 0 && !g.arcs.count(oa)) {
            oa = -1;
            continue;
        }
        const int c = ensure(s->second.c, false), a = ensure(s->second.a, false);
        const int b = s->second.circle() ? a : ensure(s->second.b, false);
        if (!c || !a || !b)
            continue;
        if (oa == 0)
            oa = g.nextArc++;
        g.arcs[oa] = {c, a, b};
        if (sg.constructionArcs.count(sa))
            g.constructionArcs.insert(oa);
    }
    for (const int sp : L.wantPoints) {
        if (!sg.points.count(sp))
            lost = true;
        else
            ensure(sp, true);
    }

    // The points nothing needs now (a corner a Fillet cut away), unless the user built on them.
    std::set<int> needed;
    for (const auto &[id, l] : g.lines) {
        needed.insert(l.a);
        needed.insert(l.b);
    }
    for (const auto &[id, k] : g.arcs) {
        needed.insert(k.c);
        needed.insert(k.a);
        needed.insert(k.b);
    }
    for (const auto &[id, k] : g.curves)
        needed.insert(k.points.begin(), k.points.end());
    for (const auto &[id, k] : g.constraints) {
        needed.insert(k.first);
        needed.insert(k.second);
        needed.insert(k.third);
    }
    for (auto it = L.points.begin(); it != L.points.end();) {
        const int mine = it->second;
        if (sg.points.count(it->first)) {
            ++it;
            continue;
        }
        if (mine > 0 && needed.count(mine)) {
            lost = true;
            ++it;
            continue;
        }
        if (mine > 0) {
            g.points.erase(mine);
            g.projectedPoints.erase(mine);
            g.helperPoints.erase(mine);
            L.owned.erase(mine);
        }
        L.wantPoints.erase(it->first);
        it = L.points.erase(it);
    }

    issue.clear();
    level.clear();
    if (moved && !g.solve()) {
        level = QStringLiteral("yellow");
        issue = QStringLiteral("What was projected moved, and the constraints on it can't all hold now");
    }
    if (lost) {                                          // wins over yellow: a reference is gone
        level = QStringLiteral("red");
        issue = QStringLiteral("Something this was projected from is gone; what was projected stays as it was");
    }
}

// True when any link's issue changed.
bool Document::syncLinks() {
    bool changed = false;
    for (auto &[tid, T] : m_sketches) {
        SketchGeometry &g = T.geometry;
        for (SketchGeometry::Link &L : g.links) {
            if (L.broken || L.source == 0)
                continue;
            QString issue, level;
            const auto sf = m_sketches.find(L.source);
            if (sf == m_sketches.end()) {
                level = QStringLiteral("red");
                issue = QStringLiteral("The sketch this was projected from is gone; what was projected stays as it was");
            } else {
                syncLink(T, g, L, sf->second, issue, level);
            }
            if (L.issue != issue || L.level != level) {
                L.issue = issue;
                L.level = level;
                changed = true;
            }
        }
    }
    return changed;
}

QVariantMap Document::projectSketchIntoSketch(int sketch, int source, const QVariantList &parts) {
    auto refuse = [](const QString &why) { return QVariantMap{{QStringLiteral("why"), why}}; };
    const auto tf = m_sketches.find(sketch), sf = m_sketches.find(source);
    if (tf == m_sketches.end() || sf == m_sketches.end())
        return refuse(QStringLiteral("That sketch isn't there."));
    if (sketch == source)
        return refuse(QStringLiteral("A sketch can't be projected onto itself."));
    const int from = sketchOrder(source), to = sketchOrder(sketch);
    if (from < 0 || to < 0 || from > to)
        return refuse(QStringLiteral("That sketch was made after this one, so it isn't there to project yet."));
    SketchGeometry &g = tf->second.geometry;
    const SketchGeometry before = g;
    SketchGeometry::Link L;
    L.id = g.nextLink++;
    L.source = source;
    L.whole = parts.isEmpty();
    const SketchGeometry &sg = sf->second.geometry;
    for (const SketchGeometry::Link &other : before.links)
        if (!other.broken && other.source == source && other.whole && L.whole)
            return refuse(QStringLiteral("That whole sketch is already projected here."));
    // A whole sketch after some parts of it: what is there already is shared, not drawn twice.
    if (L.whole)
        for (const SketchGeometry::Link &other : before.links) {
            if (other.broken || other.source != source)
                continue;
            for (const auto &e : other.lines) if (e.second > 0) L.lines.try_emplace(e.first, e.second);
            for (const auto &e : other.arcs) if (e.second > 0) L.arcs.try_emplace(e.first, e.second);
            for (const auto &e : other.points) if (e.second > 0) L.points.try_emplace(e.first, e.second);
        }
    int asked = 0;
    for (const QVariant &v : parts) {
        const QVariantMap p = v.toMap();
        const QString kind = p.value(QStringLiteral("kind")).toString();
        const int index = p.value(QStringLiteral("index")).toInt();
        bool already = false;
        for (const SketchGeometry::Link &other : before.links) {
            if (other.broken || other.source != source)
                continue;
            const auto &m = kind.endsWith(QLatin1String("line")) ? other.lines : kind.endsWith(QLatin1String("arc")) ? other.arcs : other.points;
            const auto at = m.find(index);
            already = already || other.whole || (at != m.end() && at->second > 0)
                      || (kind.endsWith(QLatin1String("point")) && other.wantPoints.count(index));
        }
        if (already)
            continue;
        if (kind.endsWith(QLatin1String("line")) && sg.lines.count(index))
            L.lines.try_emplace(index, 0), ++asked;
        else if (kind.endsWith(QLatin1String("arc")) && sg.arcs.count(index))
            L.arcs.try_emplace(index, 0), ++asked;
        else if (kind.endsWith(QLatin1String("point")) && sg.points.count(index))
            L.wantPoints.insert(index), ++asked;
    }
    if (!L.whole && !asked)
        return refuse(QStringLiteral("That's already projected."));
    g.links.push_back(L);
    QString issue, level;
    syncLink(tf->second, g, g.links.back(), sf->second, issue, level);
    const SketchGeometry::Link &made = g.links.back();
    const auto count = [](const std::map<int, int> &m) { return int(std::count_if(m.begin(), m.end(), [](const auto &e) { return e.second > 0; })); };
    const int lines = count(made.lines), arcs = count(made.arcs), points = int(made.owned.size());
    if (!lines && !arcs && !(made.wantPoints.size() && points)) {
        g = before;
        return refuse(QStringLiteral("There's nothing in that sketch to project."));
    }
    const int id = made.id;
    const QString summary = L.whole
        ? QStringLiteral("Projected the whole of %1 onto the sketch, linked (%2 lines, %3 arcs)").arg(sf->second.name).arg(lines).arg(arcs)
        : QStringLiteral("Projected %1 parts of %2 onto the sketch, linked").arg(asked).arg(sf->second.name);
    const int snapshot = m_nextSnapshot++;
    m_snapshots[snapshot] = before;
    record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("link"), id}}, summary);
    sketchesEdited();
    return {{QStringLiteral("summary"), summary}, {QStringLiteral("link"), id}, {QStringLiteral("lines"), lines},
            {QStringLiteral("arcs"), arcs}};
}

// Break Link: what was projected stays, now plain geometry (it can be dragged, constrained and
// dimensioned), and nothing keeps it in step with its source. A step of its own, so Ctrl+Z puts
// the link back.
QVariantMap Document::breakLink(int sketch, int link) {
    auto refuse = [](const QString &why) { return QVariantMap{{QStringLiteral("why"), why}}; };
    const auto found = m_sketches.find(sketch);
    if (found == m_sketches.end())
        return refuse(QStringLiteral("That sketch isn't there."));
    SketchGeometry &g = found->second.geometry;
    // A step that holds several links (one Project run) breaks them all together.
    std::vector<int> ids{link};
    for (const QJsonValue &v : m_actions) {
        const QJsonObject a = v.toObject();
        if (a.value(QStringLiteral("sketch")).toInt() != sketch)
            continue;
        std::vector<int> group;
        for (const QJsonValue &l : a.value(QStringLiteral("links")).toArray())
            group.push_back(l.toInt());
        if (std::find(group.begin(), group.end(), link) != group.end())
            ids = group;
    }
    const SketchGeometry before = g;
    int broke = 0;
    QString from;
    for (const int id : ids) {
        const auto it = std::find_if(g.links.begin(), g.links.end(), [&](const auto &l) { return l.id == id; });
        if (it == g.links.end() || it->broken)
            continue;
        for (const int p : it->owned)
            g.projectedPoints.erase(p);
        if (!broke)
            from = it->source ? m_sketches.count(it->source) ? m_sketches.at(it->source).name : QStringLiteral("a sketch")
                              : QStringLiteral("the model");
        it->broken = true;
        it->issue.clear();
        it->level.clear();
        ++broke;
    }
    if (!broke)
        return refuse(QStringLiteral("That link is already broken."));
    const int snapshot = m_nextSnapshot++;
    m_snapshots[snapshot] = before;
    const QString summary = broke == 1 ? QStringLiteral("Broke the link to %1").arg(from)
                                       : QStringLiteral("Broke %1 links").arg(broke);
    record({{QStringLiteral("type"), QStringLiteral("shape")}, {QStringLiteral("sketch"), sketch},
            {QStringLiteral("snapshot"), snapshot}, {QStringLiteral("break_link"), link}}, summary);
    sketchesEdited();
    return {{QStringLiteral("summary"), summary}};
}

void Document::beginProjectRun(int sketch) {
    m_runStart = int(m_actions.size());
    m_runSketch = sketch;
}

// The Project run's item (made by record(): the run's projections are all added to one history
// item, never merged afterwards). `items` is what the tool's badge counts: it words the item.
QVariantMap Document::foldProjectRun(int sketch, int items) {
    const int start = m_runStart;
    if (start < 0 || m_runSketch != sketch || start >= int(m_actions.size()))
        return {};
    QJsonObject run = m_actions[start].toObject();
    if (!run.contains(QStringLiteral("parts")))
        return {};                                   // one projection: it keeps its own words
    const int count = items > 0 ? items : int(run.value(QStringLiteral("parts")).toArray().size());
    const QString summary = count == 1 ? QStringLiteral("Projected 1 item onto the sketch")
                                       : QStringLiteral("Projected %1 items onto the sketch").arg(count);
    run.insert(QStringLiteral("summary"), summary);
    m_dirtyFrom = std::min(m_dirtyFrom, start);
    m_actions[start] = run;
    emit historyChanged();
    return {{QStringLiteral("summary"), summary}};
}

QVariantMap Document::endProjectRun(int sketch, int items) {
    const QVariantMap r = foldProjectRun(sketch, items);
    if (m_runStart >= 0 && m_runStart < int(m_actions.size())) {      // Done: the item appears now
        QJsonObject done = m_actions[m_runStart].toObject();
        if (done.contains(QStringLiteral("pending"))) {
            done.remove(QStringLiteral("pending"));
            m_dirtyFrom = std::min(m_dirtyFrom, m_runStart);
            m_actions[m_runStart] = done;
            qInfo().noquote() << "history:" << done.value(QStringLiteral("summary")).toString();
        }
    }
    m_runStart = -1;
    m_runSketch = 0;
    return r;
}

// Takes the whole run back (its one item), for retaking a pick.
void Document::undoProjectRun() {
    if (m_runStart < 0)
        return;
    const int start = m_runStart;
    while (int(m_actions.size()) > start)
        undo();
    m_runStart = start;
    clearRedo();           // a run cancelled, not undone step by step
}

// The history as the Timeline gets it: a projection's step carries its link (so it can show a
// chain and offer Break Link), and any step or sketch with a link in trouble carries the colour.
QVariantList Document::future() const {
    QVariantList out;
    for (auto it = m_future.rbegin(); it != m_future.rend(); ++it) {
        QVariantMap a = it->action.toObject().toVariantMap();
        a.insert(QStringLiteral("step"), int(m_actions.size()) + int(out.size()));
        a.insert(QStringLiteral("future"), true);
        out << a;
    }
    return out;
}

QVariantList Document::history() const {
    QVariantList out;
    int step = -1;
    for (const QJsonValue &v : m_actions) {
        ++step;
        QVariantMap a = v.toObject().toVariantMap();
        a.insert(QStringLiteral("step"), step);     // its place in the whole history (pending ones are left out here)
        if (a.value(QStringLiteral("pending")).toBool())
            continue;       // a Project run still going: its one item appears when the user clicks Done
        const QString type = a.value(QStringLiteral("type")).toString();
        if (a.contains(QStringLiteral("link"))) {
            const auto s = m_sketches.find(a.value(QStringLiteral("sketch")).toInt());
            if (s != m_sketches.end()) {
                // One link, or the several of a Project run: broken when all are, the worst colour shows.
                std::vector<int> ids{a.value(QStringLiteral("link")).toInt()};
                if (a.contains(QStringLiteral("links"))) {
                    ids.clear();
                    for (const QVariant &l : a.value(QStringLiteral("links")).toList())
                        ids.push_back(l.toInt());
                }
                bool seen = false, allBroken = true;
                int source = 0;
                QString level, text;
                for (const auto &l : s->second.geometry.links) {
                    if (std::find(ids.begin(), ids.end(), l.id) == ids.end())
                        continue;
                    if (!seen)
                        source = l.source;
                    seen = true;
                    allBroken = allBroken && l.broken;
                    if (!l.level.isEmpty() && level != QLatin1String("red")) {
                        level = l.level;
                        text = l.issue;
                    }
                }
                if (seen) {
                    a.insert(QStringLiteral("link_broken"), allBroken);
                    a.insert(QStringLiteral("link_source"), source);
                    if (!level.isEmpty()) {
                        a.insert(QStringLiteral("issue"), level);
                        a.insert(QStringLiteral("issue_text"), text);
                    }
                }
            }
        }
        if (type == QLatin1String("sketch")) {
            const auto s = m_sketches.find(a.value(QStringLiteral("id")).toInt());
            if (s != m_sketches.end())
                for (const auto &l : s->second.geometry.links) {
                    if (l.level.isEmpty() || (a.value(QStringLiteral("issue")).toString() == QLatin1String("red") && l.level == QLatin1String("yellow")))
                        continue;
                    a.insert(QStringLiteral("issue"), l.level);
                    a.insert(QStringLiteral("issue_text"), l.issue);
                }
        }
        out << a;
    }
    return out;
}

QJsonArray Document::linksJson(const SketchGeometry &g) {
    const auto map = [](const std::map<int, int> &m) {
        QJsonArray out;
        for (const auto &[from, to] : m)
            out.append(QJsonArray{from, to});
        return out;
    };
    const auto set = [](const std::set<int> &s) {
        QJsonArray out;
        for (const int i : s)
            out.append(i);
        return out;
    };
    QJsonArray out;
    for (const SketchGeometry::Link &l : g.links)
        out.append(QJsonObject{{QStringLiteral("id"), l.id}, {QStringLiteral("source"), l.source}, {QStringLiteral("whole"), l.whole},
                               {QStringLiteral("broken"), l.broken}, {QStringLiteral("points"), map(l.points)},
                               {QStringLiteral("lines"), map(l.lines)}, {QStringLiteral("arcs"), map(l.arcs)},
                               {QStringLiteral("want_points"), set(l.wantPoints)}, {QStringLiteral("owned"), set(l.owned)}});
    return out;
}

void Document::readLinks(SketchGeometry &g, const QJsonArray &list) {
    const auto map = [](const QJsonValue &v, std::map<int, int> &m) {
        for (const QJsonValue &e : v.toArray())
            m[e.toArray().at(0).toInt()] = e.toArray().at(1).toInt();
    };
    const auto set = [](const QJsonValue &v, std::set<int> &s) {
        for (const QJsonValue &e : v.toArray())
            s.insert(e.toInt());
    };
    for (const QJsonValue &x : list) {
        const QJsonObject o = x.toObject();
        SketchGeometry::Link l;
        l.id = o.value(QStringLiteral("id")).toInt();
        l.source = o.value(QStringLiteral("source")).toInt();
        l.whole = o.value(QStringLiteral("whole")).toBool();
        l.broken = o.value(QStringLiteral("broken")).toBool();
        map(o.value(QStringLiteral("points")), l.points);
        map(o.value(QStringLiteral("lines")), l.lines);
        map(o.value(QStringLiteral("arcs")), l.arcs);
        set(o.value(QStringLiteral("want_points")), l.wantPoints);
        set(o.value(QStringLiteral("owned")), l.owned);
        g.links.push_back(l);
        g.nextLink = std::max(g.nextLink, l.id + 1);
    }
}

// The model's body that picks of faces, edges and corners belong to (one body at a time so far).
int Document::currentBody() const {
    return m_body && m_bodies.count(int(m_body)) ? int(m_body) : 0;
}

// Where a Browser row sits: its own key, then each component above it, nearest first, and not
// the design itself at the top (the tree's dotted underline, owner 2026-11-02).
QStringList Document::lineageOf(const QString &key) const {
    QStringList out;
    int component = -2;
    const int id = key.mid(1).toInt();
    if (key.startsWith(QLatin1Char('b')) && m_bodies.count(id))
        component = m_bodies.at(id).component;
    else if (key.startsWith(QLatin1Char('s')) && m_sketches.count(id))
        component = m_sketches.at(id).component;
    else if (key.startsWith(QLatin1Char('c')))
        component = id;
    else
        return out;
    if (!key.startsWith(QLatin1Char('c')))
        out << key;
    for (int guard = 0; guard < 1000; ++guard) {
        const Component *c = nullptr;
        for (const Component &k : m_components)
            if (k.id == component)
                c = &k;
        if (!c || c->parent < 0)
            break;                                           // the design itself is left out
        out << QStringLiteral("c%1").arg(c->id);
        component = c->parent;
    }
    return out;
}

// The bodies in a component and in the components inside it.
QVariantList Document::bodiesUnder(int componentId) const {
    QVariantList out;
    for (const Component &c : m_components)
        if (c.id == componentId) {
            for (const int b : c.bodies)
                out << b;
            for (const int sub : c.components)
                out << bodiesUnder(sub);
        }
    return out;
}

// ---------------------------------------------------------------------------------------------
// Parameters (owner, 2026-11-02, t91u): named values with formulas that can use each other, used by
// dimensions now and by extrudes and other actions later.
// ---------------------------------------------------------------------------------------------
namespace {

namespace ex = omamake::expr;

const QStringList kParameterUnits = {QStringLiteral("in"), QStringLiteral("ft"), QStringLiteral("mm"), QStringLiteral("cm"),
                                     QStringLiteral("m"), QStringLiteral("deg"), QStringLiteral("rad"), QStringLiteral("none")};

struct ParamEval {
    QString nameError, exprError;
    int exprAt = -1;
    bool ok = false;
    ex::Quantity q;           // base units
    QStringList deps;
    QString shown;
};

ex::Context contextFor(const QString &unit) {
    ex::Context c;
    if (ex::isAngleUnit(unit))
        c.angScale = ex::unitScale(unit);
    else if (kParameterUnits.contains(unit) && unit != QLatin1String("none"))
        c.lenScale = ex::unitScale(unit);
    return c;
}

QString trimmed(double v, int decimals) {
    return QString::number(v, 'f', decimals).replace(QRegularExpression(QStringLiteral("(\\.\\d*?)0+$")), QStringLiteral("\\1"))
        .replace(QRegularExpression(QStringLiteral("\\.$")), QString());
}

QString shownValue(const ex::Quantity &q, const QString &unit) {
    if (unit == QLatin1String("none"))
        return trimmed(q.v, 6);
    const double v = q.v / ex::unitScale(unit);
    if (unit == QLatin1String("in") || unit == QLatin1String("ft"))
        return QString::number(v, 'f', 3);
    if (unit == QLatin1String("deg"))
        return trimmed(v, 2);
    if (unit == QLatin1String("rad"))
        return trimmed(v, 4);
    return trimmed(v, unit == QLatin1String("m") ? 4 : unit == QLatin1String("cm") ? 3 : 2);
}

struct Row {
    int id = 0;
    QString name, unit, expr, comment;
};

// Checks and works out every row: names, formulas, the order they depend on each other.
std::vector<ParamEval> evaluateRows(const std::vector<Row> &rows) {
    const size_t n = rows.size();
    std::vector<ParamEval> out(n);
    std::map<QString, size_t> byName;
    for (size_t i = 0; i < n; ++i) {
        out[i].nameError = ex::nameProblem(rows[i].name);
        if (out[i].nameError.isEmpty()) {
            if (byName.count(rows[i].name))
                out[i].nameError = QStringLiteral("Another parameter is already called \"%1\".").arg(rows[i].name);
            else
                byName[rows[i].name] = i;
        }
        if (!kParameterUnits.contains(rows[i].unit) && out[i].nameError.isEmpty())
            out[i].nameError = QStringLiteral("Pick a unit from the list.");
    }
    std::vector<int> state(n, 0);                 // 0 not yet, 1 working on it, 2 done
    std::function<void(size_t)> work = [&](size_t i) {
        if (state[i] == 2)
            return;
        state[i] = 1;
        ParamEval &e = out[i];
        const Row &row = rows[i];
        const ex::Resolver resolve = [&](const QString &name, ex::Quantity &q, QString &unit, QString &why) {
            const auto it = byName.find(name);
            if (it == byName.end()) {
                why = QStringLiteral("There's no parameter called \"%1\".").arg(name);
                return false;
            }
            if (it->second == i) {
                why = QStringLiteral("\"%1\" can't use itself.").arg(name);
                return false;
            }
            if (state[it->second] == 1) {
                why = QStringLiteral("\"%1\" and \"%2\" use each other, going round in a circle.").arg(row.name, name);
                return false;
            }
            work(it->second);
            const ParamEval &d = out[it->second];
            if (!d.ok) {
                why = QStringLiteral("\"%1\" has a problem, so it can't be used yet.").arg(name);
                return false;
            }
            q = d.q;
            unit = rows[it->second].unit;
            return true;
        };
        const ex::Result r = ex::evaluate(row.expr, contextFor(row.unit), resolve);
        e.deps = r.names;
        state[i] = 2;
        if (!r.ok) {
            e.exprError = r.error;
            e.exprAt = r.errorAt;
            return;
        }
        ex::Quantity q = r.q;
        const bool angle = ex::isAngleUnit(row.unit);
        if (row.unit == QLatin1String("none")) {
            if (q.len || q.ang) {
                e.exprError = QStringLiteral("That works out as %1, but this parameter has No Units. Pick a unit or change the formula.").arg(ex::describe(q));
                return;
            }
        } else if (q.len == 0 && q.ang == 0) {                  // a bare number: in this parameter's unit
            q.v *= ex::unitScale(row.unit);
            (angle ? q.ang : q.len) = 1;
        } else if (angle ? !(q.ang == 1 && q.len == 0) : !(q.len == 1 && q.ang == 0)) {
            e.exprError = QStringLiteral("That works out as %1, but this parameter's unit needs %2.")
                              .arg(ex::describe(q), angle ? QStringLiteral("an angle") : QStringLiteral("a length"));
            return;
        }
        e.q = q;
        e.ok = true;
        e.shown = shownValue(q, row.unit);
    };
    for (size_t i = 0; i < n; ++i) {
        if (!out[i].nameError.isEmpty()) {
            state[i] = 2;
            // its formula is still checked, so a typo shows even before the name is right
            const ex::Result r = ex::evaluate(rows[i].expr, contextFor(rows[i].unit),
                [&](const QString &name, ex::Quantity &, QString &, QString &why) {
                    if (!byName.count(name)) {
                        why = QStringLiteral("There's no parameter called \"%1\".").arg(name);
                        return false;
                    }
                    return true;
                });
            if (!r.ok) {
                out[i].exprError = r.error;
                out[i].exprAt = r.errorAt;
            }
            out[i].deps = r.names;
        }
    }
    for (size_t i = 0; i < n; ++i)
        if (out[i].nameError.isEmpty())
            work(i);
    return out;
}

QVariantMap rowMap(const Row &r) {
    return {{QStringLiteral("id"), r.id}, {QStringLiteral("name"), r.name}, {QStringLiteral("unit"), r.unit},
            {QStringLiteral("expr"), r.expr}, {QStringLiteral("comment"), r.comment}};
}

std::vector<Row> rowsFrom(const QVariantList &list) {
    std::vector<Row> rows;
    for (const QVariant &v : list) {
        const QVariantMap m = v.toMap();
        Row r;
        r.id = m.value(QStringLiteral("id")).toInt();
        r.name = m.value(QStringLiteral("name")).toString().trimmed();
        r.unit = m.value(QStringLiteral("unit")).toString();
        r.expr = m.value(QStringLiteral("expr")).toString().trimmed();
        r.comment = m.value(QStringLiteral("comment")).toString();
        rows.push_back(r);
    }
    return rows;
}

QString renamed(const QString &text, const QString &from, const QString &to) {
    if (from.isEmpty() || from == to)
        return text;
    const QRegularExpression re(QStringLiteral("(?<![\\p{L}\\p{N}_])%1(?![\\p{L}\\p{N}_])").arg(QRegularExpression::escape(from)));
    return QString(text).replace(re, to);
}

// A dimension's formula under the given parameters: its value (mm or radians as the dimension stores
// it, before an angle's flip), the unit it shows in, or why not.
bool dimensionFormula(const QString &text, bool angle, const std::vector<Row> &rows, const std::vector<ParamEval> &eval,
                      double &value, QString &unit, QString &why, QStringList *names = nullptr) {
    std::map<QString, size_t> byName;
    for (size_t i = 0; i < rows.size(); ++i)
        if (eval[i].ok && eval[i].nameError.isEmpty())
            byName[rows[i].name] = i;
    ex::Context ctx;                                    // bare numbers: inches and degrees
    const ex::Result r = ex::evaluate(text, ctx, [&](const QString &name, ex::Quantity &q, QString &u, QString &w) {
        const auto it = byName.find(name);
        if (it == byName.end()) {
            w = QStringLiteral("There's no parameter called \"%1\". Open Parameters to add it.").arg(name);
            return false;
        }
        q = eval[it->second].q;
        u = rows[it->second].unit;
        return true;
    });
    if (names)
        *names = r.names;
    if (!r.ok) {
        why = r.error;
        return false;
    }
    ex::Quantity q = r.q;
    if (q.len == 0 && q.ang == 0) {
        q.v *= angle ? ex::unitScale(QStringLiteral("deg")) : ex::unitScale(QStringLiteral("in"));
        (angle ? q.ang : q.len) = 1;
    }
    if (angle ? !(q.ang == 1 && q.len == 0) : !(q.len == 1 && q.ang == 0)) {
        why = QStringLiteral("That works out as %1, but this dimension is %2.")
                  .arg(ex::describe(q), angle ? QStringLiteral("an angle") : QStringLiteral("a length"));
        return false;
    }
    value = q.v;
    QString first = r.firstUnit;
    if (angle)
        first = QStringLiteral("deg");
    else if (first.isEmpty() || ex::isAngleUnit(first) || first == QLatin1String("none"))
        first = QStringLiteral("in");
    unit = first;
    return true;
}

} // namespace

QVariantList Document::parameters() const {
    std::vector<Row> rows;
    for (const Parameter &p : m_params)
        rows.push_back({p.id, p.name, p.unit, p.expr, p.comment});
    const std::vector<ParamEval> eval = evaluateRows(rows);
    QVariantList out;
    for (size_t i = 0; i < rows.size(); ++i) {
        QVariantMap m = rowMap(rows[i]);
        m.insert(QStringLiteral("shown"), eval[i].ok ? eval[i].shown : QString());
        m.insert(QStringLiteral("ok"), eval[i].ok);
        m.insert(QStringLiteral("error"), !eval[i].nameError.isEmpty() ? eval[i].nameError : eval[i].exprError);
        out << m;
    }
    return out;
}

QVariantList Document::checkParameters(const QVariantList &list) const {
    const std::vector<Row> rows = rowsFrom(list);
    const std::vector<ParamEval> eval = evaluateRows(rows);
    QVariantList out;
    for (size_t i = 0; i < rows.size(); ++i)
        out << QVariantMap{{QStringLiteral("id"), rows[i].id}, {QStringLiteral("nameError"), eval[i].nameError},
                           {QStringLiteral("exprError"), eval[i].exprError}, {QStringLiteral("exprAt"), eval[i].exprAt},
                           {QStringLiteral("shown"), eval[i].ok ? eval[i].shown : QString()}, {QStringLiteral("ok"), eval[i].ok}};
    return out;
}

QString Document::parameterNameProblem(const QString &name) const {
    return ex::nameProblem(name.trimmed());
}

QString Document::renameInExpression(const QString &text, const QString &from, const QString &to) const {
    return renamed(text, from, to);
}

QVariantMap Document::evaluateExpression(const QString &text, const QString &kind) const {
    std::vector<Row> rows;
    for (const Parameter &p : m_params)
        rows.push_back({p.id, p.name, p.unit, p.expr, p.comment});
    const std::vector<ParamEval> eval = evaluateRows(rows);
    double value = 0;
    QString unit, why;
    QStringList names;
    const bool ok = dimensionFormula(text, kind == QLatin1String("angle"), rows, eval, value, unit, why, &names);
    return {{QStringLiteral("ok"), ok}, {QStringLiteral("error"), why}, {QStringLiteral("value"), value},
            {QStringLiteral("unit"), unit}, {QStringLiteral("names"), names}};
}

// Every formula-following dimension takes the value its formula gives under `params` (renamed first
// by `renames`). Sketches are solved; any failure puts everything back and says why.
QString Document::followParameters(const std::vector<Parameter> &params, QJsonArray &dimsWas, QJsonArray &movedWas,
                                   const std::map<QString, QString> &renames) {
    std::vector<Row> rows;
    for (const Parameter &p : params)
        rows.push_back({p.id, p.name, p.unit, p.expr, p.comment});
    const std::vector<ParamEval> eval = evaluateRows(rows);
    std::map<int, SketchGeometry> keep;                  // each touched sketch as it was
    QString problem;
    for (auto &[id, named] : m_sketches) {
        SketchGeometry &g = named.geometry;
        std::set<int> touched;
        bool any = false;
        for (auto &[cid, c] : g.constraints) {
            if (c.expr.isEmpty() || !c.isDimension() || c.driven)
                continue;
            if (!keep.count(id))
                keep[id] = g;
            const QJsonObject was{{QStringLiteral("sketch"), id}, {QStringLiteral("id"), cid}, {QStringLiteral("value"), c.value},
                                  {QStringLiteral("unit"), c.unit}, {QStringLiteral("expr"), c.expr}, {QStringLiteral("expr_flip"), c.exprFlip}};
            QString text = c.expr;
            for (const auto &[from, to] : renames)
                text = renamed(text, from, to);
            double value = 0;
            QString unit, why;
            if (!dimensionFormula(text, c.type == QLatin1String("angle"), rows, eval, value, unit, why)) {
                problem = QStringLiteral("%1 has a dimension whose formula \"%2\" would stop working: %3").arg(named.name, text, why);
                break;
            }
            if (c.type == QLatin1String("angle")) {
                if (!(value > 1e-9 && value < M_PI - 1e-9)) {
                    problem = QStringLiteral("%1 has an angle dimension (\"%2\") that would leave 0 to 180 degrees.").arg(named.name, text);
                    break;
                }
                if (c.exprFlip)
                    value = M_PI - value;
            } else if (!(value > 1e-6)) {
                problem = QStringLiteral("%1 has a dimension (\"%2\") that would come to zero or less.").arg(named.name, text);
                break;
            }
            dimsWas.append(was);
            c.expr = text;
            c.unit = unit;
            if (std::fabs(c.value - value) > 1e-9) {
                c.value = value;
                any = true;
                for (int p : g.pointsOf(c))
                    touched.insert(p);
            }
        }
        if (!problem.isEmpty())
            break;
        if (any && !g.solveNear(touched)) {
            problem = QStringLiteral("%1 can't hold those values with its constraints.").arg(named.name);
            break;
        }
    }
    if (!problem.isEmpty()) {
        for (auto &[id, g] : keep)
            m_sketches[id].geometry = g;
        dimsWas = QJsonArray();
        return problem;
    }
    for (auto &[id, before] : keep)
        for (const auto &[pid, pt] : before.points) {
            const auto now = m_sketches[id].geometry.points.find(pid);
            if (now != m_sketches[id].geometry.points.end() && (std::fabs(now->second.u - pt.u) > 1e-9 || std::fabs(now->second.v - pt.v) > 1e-9))
                movedWas.append(QJsonObject{{QStringLiteral("sketch"), id}, {QStringLiteral("id"), pid},
                                            {QStringLiteral("u"), pt.u}, {QStringLiteral("v"), pt.v}});
        }
    return {};
}

void Document::beginParameterSession() {
    m_paramSession = true;
    m_paramItem = -1;
}

void Document::endParameterSession() {
    m_paramSession = false;
    m_paramItem = -1;
}

QString Document::applyParameters(const QVariantList &list) {
    std::vector<Row> rows = rowsFrom(list);
    const std::vector<ParamEval> eval = evaluateRows(rows);
    for (size_t i = 0; i < rows.size(); ++i) {
        const QString what = rows[i].name.isEmpty() ? QStringLiteral("A parameter") : QStringLiteral("\"%1\"").arg(rows[i].name);
        if (!eval[i].nameError.isEmpty())
            return QStringLiteral("%1: %2").arg(what, eval[i].nameError);
        if (!eval[i].exprError.isEmpty())
            return QStringLiteral("%1: %2").arg(what, eval[i].exprError);
    }
    std::map<int, const Parameter *> old;
    for (const Parameter &p : m_params)
        old[p.id] = &p;
    std::map<QString, QString> renames;
    for (const Row &r : rows) {
        const auto it = old.find(r.id);
        if (r.id && it != old.end() && it->second->name != r.name)
            renames[it->second->name] = r.name;
    }
    std::vector<Parameter> next;
    int nextId = m_nextParameter;
    for (Row &r : rows) {
        if (!r.id)
            r.id = nextId++;
        next.push_back({r.id, r.name, r.unit, r.expr, r.comment});
    }
    // What changed compared with `base` (the parameters before this window session began, or
    // just now), as the history line says it; empty when nothing differs.
    const auto summarize = [&](const std::vector<Parameter> &base, const std::vector<Row> &nextRows, const std::vector<ParamEval> &nowEval) {
        std::map<int, const Parameter *> was;
        for (const Parameter &p : base)
            was[p.id] = &p;
        QStringList added, changed, removed;
        for (const Parameter &p : next) {
            const auto it = was.find(p.id);
            if (it == was.end())
                added << p.name;
            else if (it->second->name != p.name || it->second->unit != p.unit || it->second->expr != p.expr || it->second->comment != p.comment)
                changed << p.name;
        }
        for (const Parameter &p : base)
            if (std::none_of(next.begin(), next.end(), [&](const Parameter &q) { return q.id == p.id; }))
                removed << p.name;
        const auto valueOf = [&](const QString &name) {
            for (size_t i = 0; i < nextRows.size(); ++i)
                if (nextRows[i].name == name)
                    return QStringLiteral("%1 %2").arg(nowEval[i].shown, nextRows[i].unit == QLatin1String("none") ? QString() : nextRows[i].unit).trimmed();
            return QString();
        };
        const int total = added.size() + changed.size() + removed.size();
        if (total == 0)
            return QString();
        if (total > 1)
            return QStringLiteral("Changed %1 parameters").arg(total);
        if (!added.isEmpty())
            return QStringLiteral("Added parameter %1 = %2").arg(added[0], valueOf(added[0]));
        if (!removed.isEmpty())
            return QStringLiteral("Removed parameter %1").arg(removed[0]);
        return QStringLiteral("Changed parameter %1 to %2").arg(changed[0], valueOf(changed[0]));
    };
    std::vector<Row> nextRows;
    for (const Parameter &p : next)
        nextRows.push_back({p.id, p.name, p.unit, p.expr, p.comment});
    const std::vector<ParamEval> nowEval = evaluateRows(nextRows);
    if (summarize(m_params, nextRows, nowEval).isEmpty())
        return {};

    QJsonArray dimsWas, movedWas;
    const QString why = followParameters(next, dimsWas, movedWas, renames);
    if (!why.isEmpty()) {
        // a removed or broken parameter that a dimension uses: say which one
        return why;
    }
    QJsonArray was;
    for (const Parameter &p : m_params)
        was.append(QJsonObject{{QStringLiteral("id"), p.id}, {QStringLiteral("name"), p.name}, {QStringLiteral("unit"), p.unit},
                               {QStringLiteral("expr"), p.expr}, {QStringLiteral("comment"), p.comment}});
    m_params = next;
    m_nextParameter = nextId;

    // One window session = ONE history item (owner, t104u): the edits made while the Parameters
    // window stays open join the item the first of them made, which keeps the state from before
    // the session. If they end up back where the session began, the item goes away entirely.
    const bool merge = m_paramSession && m_paramItem >= 0 && m_paramItem == int(m_actions.size()) - 1
        && m_actions.last().toObject().value(QStringLiteral("type")).toString() == QLatin1String("parameters");
    if (merge) {
        QJsonObject item = m_actions[m_paramItem].toObject();
        const auto addNew = [](QJsonArray &into, const QJsonArray &more) {
            for (const QJsonValue &v : more) {
                const QJsonObject o = v.toObject();
                bool known = false;
                for (const QJsonValue &w : into)
                    if (w.toObject().value(QStringLiteral("sketch")) == o.value(QStringLiteral("sketch"))
                        && w.toObject().value(QStringLiteral("id")) == o.value(QStringLiteral("id")))
                        known = true;
                if (!known)
                    into.append(o);
            }
        };
        QJsonArray dims = item.value(QStringLiteral("dims")).toArray(), moved = item.value(QStringLiteral("moved")).toArray();
        addNew(dims, dimsWas);
        addNew(moved, movedWas);
        item.insert(QStringLiteral("dims"), dims);
        item.insert(QStringLiteral("moved"), moved);
        std::vector<Parameter> base;
        for (const QJsonValue &v : item.value(QStringLiteral("was")).toArray()) {
            const QJsonObject o = v.toObject();
            base.push_back({o.value(QStringLiteral("id")).toInt(), o.value(QStringLiteral("name")).toString(),
                            o.value(QStringLiteral("unit")).toString(), o.value(QStringLiteral("expr")).toString(),
                            o.value(QStringLiteral("comment")).toString()});
        }
        const QString summary = summarize(base, nextRows, nowEval);
        if (summary.isEmpty()) {
            m_dirtyFrom = std::min(m_dirtyFrom, m_paramItem);
            m_actions[m_paramItem] = item;
            m_paramItem = -1;
            undo();     // back where the session began: take the item (and what it moved) away
            qInfo().noquote() << "history: parameters back as they were, item removed";
            emit parametersChanged();
            return {};
        }
        item.insert(QStringLiteral("summary"), summary);
        item.insert(QStringLiteral("at"), QDateTime::currentDateTimeUtc().toString(Qt::ISODateWithMs));
        m_dirtyFrom = std::min(m_dirtyFrom, m_paramItem);
        m_actions[m_paramItem] = item;
        qInfo().noquote() << "history: parameters item now:" << summary;
        emit historyChanged();
    } else {
        record({{QStringLiteral("type"), QStringLiteral("parameters")}, {QStringLiteral("was"), was},
                {QStringLiteral("dims"), dimsWas}, {QStringLiteral("moved"), movedWas}},
               summarize(std::vector<Parameter>(), nextRows, nowEval).isEmpty() ? QString() : [&] {
                   std::vector<Parameter> base;
                   for (const QJsonValue &v : was) {
                       const QJsonObject o = v.toObject();
                       base.push_back({o.value(QStringLiteral("id")).toInt(), o.value(QStringLiteral("name")).toString(),
                                       o.value(QStringLiteral("unit")).toString(), o.value(QStringLiteral("expr")).toString(),
                                       o.value(QStringLiteral("comment")).toString()});
                   }
                   return summarize(base, nextRows, nowEval);
               }());
        m_paramItem = m_paramSession ? int(m_actions.size()) - 1 : -1;
    }
    sketchesEdited();
    emit parametersChanged();
    return {};
}

// ---- Parameters as a spreadsheet file (ODS or CSV) -------------------------------------------

namespace {

QString localPath(const QString &path) {
    return path.startsWith(QLatin1String("file://")) ? QUrl(path).toLocalFile() : path;
}

// What a file calls a unit, as one of ours ("" when it is not one).
QString unitFromFile(const QString &text) {
    const QString u = text.trimmed().toLower();
    static const QMap<QString, QString> names{
        {"", "none"}, {"no units", "none"}, {"nounits", "none"}, {"none", "none"}, {"unitless", "none"}, {"ul", "none"},
        {"in", "in"}, {"inch", "in"}, {"inches", "in"}, {"\"", "in"},
        {"ft", "ft"}, {"foot", "ft"}, {"feet", "ft"}, {"'", "ft"},
        {"mm", "mm"}, {"millimeter", "mm"}, {"millimeters", "mm"}, {"millimetre", "mm"}, {"millimetres", "mm"},
        {"cm", "cm"}, {"centimeter", "cm"}, {"centimeters", "cm"}, {"centimetre", "cm"}, {"centimetres", "cm"},
        {"m", "m"}, {"meter", "m"}, {"meters", "m"}, {"metre", "m"}, {"metres", "m"},
        {"deg", "deg"}, {"degree", "deg"}, {"degrees", "deg"}, {"\u00b0", "deg"},
        {"rad", "rad"}, {"radian", "rad"}, {"radians", "rad"}};
    return names.value(u);
}

}   // namespace

QString Document::exportParameters(const QString &path, const QVariantList &list) const {
    const QString target = localPath(path);
    if (target.isEmpty())
        return QStringLiteral("No file name.");
    const std::vector<Row> rows = rowsFrom(list);
    const std::vector<ParamEval> eval = evaluateRows(rows);
    std::vector<omamake::parameterfile::Cells> cells;
    for (size_t i = 0; i < rows.size(); ++i) {
        omamake::parameterfile::Cells c;
        c.name = rows[i].name;
        c.unit = rows[i].unit == QLatin1String("none") ? QStringLiteral("No Units") : rows[i].unit;
        c.expr = rows[i].expr;
        c.comment = rows[i].comment;
        bool number = false;
        const double v = eval[i].ok ? eval[i].shown.toDouble(&number) : 0;
        if (number)
            c.value = QString::number(v, 'g', 12);
        cells.push_back(c);
    }
    return omamake::parameterfile::write(target, cells);
}

QVariantMap Document::importParameters(const QString &path) const {
    std::vector<omamake::parameterfile::Cells> cells;
    const QString why = omamake::parameterfile::read(localPath(path), cells);
    QVariantList rows;
    QStringList skipped;
    for (const auto &c : cells) {
        const QString unit = unitFromFile(c.unit);
        if (unit.isEmpty()) {
            skipped << QStringLiteral("%1: the unit \"%2\" isn't one OmaMake has").arg(c.name, c.unit);
            continue;
        }
        rows << QVariantMap{{QStringLiteral("name"), c.name}, {QStringLiteral("unit"), unit},
                            {QStringLiteral("expr"), c.expr}, {QStringLiteral("comment"), c.comment}};
    }
    return {{QStringLiteral("error"), why}, {QStringLiteral("rows"), rows}, {QStringLiteral("skipped"), skipped}};
}

// ---------------------------------------------------------------------------------------------
// EXTRUDE (owner, 2026-11-02; GB-042). Several areas on ONE plane, pushed out by a distance each
// side; every side is New Body, New Component, Join or Cut (auto picks from what the pushed shape
// meets). Bodies are only looked at by box first, so many bodies stay fast.

std::shared_ptr<const omamake::Mesh> Document::sharedBodyMesh(int id) const {
    bodyMesh(id);                        // made or read back if it isn't kept
    return m_meshCache.at(id).p;
}

const omamake::Mesh &Document::bodyMesh(int id) const {
    auto found = m_meshCache.find(id);
    if (found == m_meshCache.end()) {
        omamake::Mesh back;
        if (!meshFromDisk(id, back)) {
            // While an opened file's bodies are being meshed, its turn on the engine (meshOpenedLater) first.
            std::unique_lock<std::mutex> turn(m_engineLock, std::defer_lock);
            if (m_openMeshComing)
                turn.lock();
            back = m_engine->mesh(omamake::BodyId(id));
        }
        found = m_meshCache.emplace(id, std::move(back)).first;
    }
    return found->second;
}

// Which steps of a profile's loops lie on one of the sketch's arcs: arcs reach a profile as points at most
// 3.75 degrees apart (arcPath), so two neighbours on one circle, that close round it, are on it.
// To Object: where the part lies along the normal, measured from the areas' middle. A face counts where
// the line through the middle along the normal meets it (or, missing it, its own middle); an edge or a
// sketch line at its point farthest from the profile's plane, so a slanted one is reached all along
// (owner, 2026-11-03; the offset brings it back); a point exactly. The extrude ends flat there.
bool Document::extrudeReach(const QVariantMap &part, const double exactStart[3], const double exactNormal[3], double &mm, QString &why) const {
    const QString kind = part.value(QStringLiteral("kind")).toString();
    const int index = part.value(QStringLiteral("index")).toInt();
    // Measured in doubles (a float misses by 0.000003 mm at 127 mm: owner, 2026-11-03). Points from
    // the drawn mesh are floats themselves; planes, sketches and the origin are exact.
    auto alongExact = [&](const double p[3]) {
        return (p[0] - exactStart[0]) * exactNormal[0] + (p[1] - exactStart[1]) * exactNormal[1] + (p[2] - exactStart[2]) * exactNormal[2];
    };
    auto along = [&](const QVector3D &p) { const double q[3] = {p.x(), p.y(), p.z()}; return alongExact(q); };
    const QVector3D start{float(exactStart[0]), float(exactStart[1]), float(exactStart[2])};
    const QVector3D normal{float(exactNormal[0]), float(exactNormal[1]), float(exactNormal[2])};
    // A point of a sketch at full precision.
    auto onSketchExact = [&](const Named &sk, double u, double v) {
        double o[3], x[3], y[3];
        planeAxes(sk.plane, o, x, y);
        return std::array<double, 3>{o[0] + x[0] * u + y[0] * v, o[1] + x[1] * u + y[1] * v, o[2] + x[2] * u + y[2] * v};
    };
    // Of some points, the one farthest from the profile's plane, either way.
    auto farthestOf = [&](const std::vector<QVector3D> &points) {
        double best = -1;
        for (const QVector3D &p : points)
            if (std::abs(along(p)) > best) {
                best = std::abs(along(p));
                mm = along(p);
            }
        return best >= 0;
    };
    auto at = [](const std::vector<float> &list, std::size_t k) { return QVector3D(list[k * 3], list[k * 3 + 1], list[k * 3 + 2]); };
    // On the exact shape when the engine can (a curved face, an edge, a corner); the mesh, which is
    // single precision and up to 0.01 mm off a curve, only when it can't (owner, 2026-11-04).
    auto exactReach = [&](const std::vector<int> &owners, char what) {
        if (index < 0 || std::size_t(index) >= owners.size())
            return false;
        const int body = owners[std::size_t(index)];
        const int first = int(std::find(owners.begin(), owners.end(), body) - owners.begin());
        return m_engine->reach(omamake::BodyId(body), what, index - first, exactStart, exactNormal, mm);
    };
    if (kind == QLatin1String("face") && index >= 0 && std::uint32_t(index) < m_mesh.faceCount) {
        // A flat face facing the profile's way: its exact plane.
        {
            const int body = m_faceBody[std::size_t(index)];
            const int first = int(std::find(m_faceBody.begin(), m_faceBody.end(), body) - m_faceBody.begin());
            double o[3], n[3];
            if (m_engine->planeOfFace(omamake::BodyId(body), index - first, o, n)
                && std::abs(n[0] * exactNormal[0] + n[1] * exactNormal[1] + n[2] * exactNormal[2]) > 1 - 1e-9) {
                mm = alongExact(o);
                return true;
            }
        }
        if (exactReach(m_faceBody, 'f'))
            return true;
        bool hit = false;
        double sum = 0;
        int count = 0;
        for (std::size_t t = 0; t < m_mesh.triangleFace.size(); ++t) {
            if (m_mesh.triangleFace[t] != std::uint32_t(index))
                continue;
            const QVector3D a = at(m_mesh.positions, m_mesh.indices[t * 3]), b = at(m_mesh.positions, m_mesh.indices[t * 3 + 1]),
                            c = at(m_mesh.positions, m_mesh.indices[t * 3 + 2]);
            sum += along(a) + along(b) + along(c);
            count += 3;
            const QVector3D e1 = b - a, e2 = c - a, h = QVector3D::crossProduct(normal, e2);
            const float det = QVector3D::dotProduct(e1, h);
            if (std::abs(det) < 1e-12f)
                continue;
            const QVector3D sv = start - a;
            const float u = QVector3D::dotProduct(sv, h) / det;
            const QVector3D q = QVector3D::crossProduct(sv, e1);
            const float v = QVector3D::dotProduct(normal, q) / det;
            if (u < -1e-6f || v < -1e-6f || u + v > 1 + 1e-6f)
                continue;
            const double t2 = QVector3D::dotProduct(e2, q) / det;
            if (!hit || std::abs(t2) < std::abs(mm))
                mm = t2;
            hit = true;
        }
        if (!hit && count)
            mm = sum / count;
        return hit || count;
    }
    if (kind == QLatin1String("edge") && index >= 0 && std::size_t(index) < m_mesh.edges.size()) {
        if (exactReach(m_edgeBody, 'e'))
            return true;
        std::vector<QVector3D> points;
        for (std::size_t k = 0; k < m_mesh.edges[std::size_t(index)].size() / 3; ++k)
            points.push_back(at(m_mesh.edges[std::size_t(index)], k));
        return farthestOf(points);
    }
    if (kind == QLatin1String("point") && index >= 0 && std::size_t(index) < m_mesh.points.size() / 3) {
        if (exactReach(m_pointBody, 'p'))
            return true;
        mm = along(at(m_mesh.points, std::size_t(index)));
        return true;
    }
    if (kind.startsWith(QLatin1String("sketch_"))) {
        const auto found = m_sketches.find(part.value(QStringLiteral("sketch")).toInt());
        if (found != m_sketches.end()) {
            const Named &sk = found->second;
            const SketchGeometry &g = sk.geometry;
            std::vector<std::array<double, 3>> points;
            if (kind == QLatin1String("sketch_point") && g.points.count(index)) {
                points.push_back(onSketchExact(sk, g.points.at(index).u, g.points.at(index).v));
            } else if (kind == QLatin1String("sketch_line") && g.lines.count(index)) {
                const auto &a = g.points.at(g.lines.at(index).a), &b = g.points.at(g.lines.at(index).b);
                for (int k = 0; k <= 64; ++k)
                    points.push_back(onSketchExact(sk, a.u + (b.u - a.u) * k / 64, a.v + (b.v - a.v) * k / 64));
            } else if (kind == QLatin1String("sketch_arc") && g.arcs.count(index)) {
                for (const auto &path : g.arcPath(index))
                    for (const auto &p : path)
                        points.push_back(onSketchExact(sk, p.u, p.v));
            }
            double best = -1;
            for (const auto &p : points)
                if (std::abs(alongExact(p.data())) > best) {
                    best = std::abs(alongExact(p.data()));
                    mm = alongExact(p.data());
                }
            if (best >= 0)
                return true;
        }
    }
    if (kind == QLatin1String("profile")) {           // an area of another sketch: that sketch's plane, where clicked
        const auto found = m_sketches.find(part.value(QStringLiteral("sketch")).toInt());
        if (found != m_sketches.end()) {
            mm = alongExact(onSketchExact(found->second, part.value(QStringLiteral("u")).toDouble(), part.value(QStringLiteral("v")).toDouble()).data());
            return true;
        }
    }
    if (kind == QLatin1String("origin")) {
        const QString name = part.value(QStringLiteral("name")).toString();
        // Everything of the origin passes through its point; a plane must face the way the profile
        // does, an axis lie across it, or "how far" means nothing.
        const QVector3D way = name.contains(QLatin1Char('X')) && name.contains(QLatin1Char('Y')) ? QVector3D(0, 0, 1)
                            : name.contains(QLatin1Char('X')) && name.contains(QLatin1Char('Z')) ? QVector3D(0, 1, 0)
                            : name.contains(QLatin1Char('Y')) && name.contains(QLatin1Char('Z')) ? QVector3D(1, 0, 0)
                            : QVector3D();
        const QVector3D axis = name == QLatin1String("X") ? QVector3D(1, 0, 0) : name == QLatin1String("Y") ? QVector3D(0, 1, 0)
                             : name == QLatin1String("Z") ? QVector3D(0, 0, 1) : QVector3D();
        if (name.size() == 2 && std::abs(QVector3D::dotProduct(way, normal)) < 0.9999f) {
            why = QStringLiteral("That plane isn't parallel to the profile; pick one that is, or a point.");
            return false;
        }
        if (name.size() == 1 && name != QLatin1String("O") && std::abs(QVector3D::dotProduct(axis, normal)) > 1e-4f) {
            why = QStringLiteral("That axis doesn't lie across the profile's way; pick one that does, or a point.");
            return false;
        }
        const double zero[3] = {0, 0, 0};
        mm = alongExact(zero);
        return true;
    }
    why = QStringLiteral("Pick a face, an edge or a point to extrude up to.");
    return false;
}

void Document::arcCentres(const SketchGeometry &g, omamake::Profile &profile) const {
    struct Circle { double u, v, r; std::vector<SketchGeometry::Point> drawn; };
    std::vector<Circle> circles;
    for (const auto &[id, a] : g.arcs)
        if (!g.helperArcs.count(id) && !g.constructionArcs.count(id)) {
            const SketchGeometry::Point c = g.point(a.c);
            const auto path = g.arcPath(id);
            circles.push_back({c.u, c.v, g.radius(id), path.empty() ? std::vector<SketchGeometry::Point>{} : path.front()});
        }
    // Where along an arc's drawn steps a point lies (step k = k, part way a fraction), or -1. A place
    // the outline crossed something on the arc lies on one of these straight steps, a hair inside the
    // circle, so it doesn't pass the radius test; it is still the arc.
    auto onDrawn = [](const Circle &c, const omamake::Point2 &p) {
        const double near = 1e-9 * std::max(1.0, c.r);
        for (std::size_t k = 0; k + 1 < c.drawn.size(); ++k) {
            const double dx = c.drawn[k + 1].u - c.drawn[k].u, dy = c.drawn[k + 1].v - c.drawn[k].v, len2 = dx * dx + dy * dy;
            if (len2 <= 0)
                continue;
            const double f = std::clamp(((p.x - c.drawn[k].u) * dx + (p.y - c.drawn[k].v) * dy) / len2, 0.0, 1.0);
            if (std::hypot(c.drawn[k].u + f * dx - p.x, c.drawn[k].v + f * dy - p.y) <= near)
                return double(k) + f;
        }
        return -1.0;
    };
    const double none = std::numeric_limits<double>::quiet_NaN();
    profile.centres.clear();
    profile.radii.clear();
    for (const auto &loop : profile.loops) {
        std::vector<omamake::Point2> centres(loop.size(), {none, none});
        std::vector<double> radii(loop.size(), none);
        for (std::size_t i = 0; i < loop.size(); ++i) {
            const omamake::Point2 &p = loop[i], &q = loop[(i + 1) % loop.size()];
            for (const Circle &c : circles) {
                const double tol = 1e-6 * std::max(1.0, c.r);
                const double offP = std::abs(std::hypot(p.x - c.u, p.y - c.v) - c.r), offQ = std::abs(std::hypot(q.x - c.u, q.y - c.v) - c.r);
                // Where the finder split a step on the true arc (profiles.cpp refined()), two such split steps
                // cross a little inside it: up to the half join distance their bow is kept under. Taken as the
                // arc for a step no longer than one drawn step.
                if ((offP > tol || offQ > tol) && offP <= 5e-5 + tol && offQ <= 5e-5 + tol) {
                    double turn = std::abs(std::atan2(q.y - c.v, q.x - c.u) - std::atan2(p.y - c.v, p.x - c.u));
                    turn = std::min(turn, 2 * M_PI - turn);
                    if (turn > 1e-12 && turn <= 2 * M_PI / 96 + 1e-9) {
                        centres[i] = {c.u, c.v};
                        radii[i] = c.r;
                        break;
                    }
                }
                if (offP > tol || offQ > tol) {
                    // a piece of one drawn step (an end where the outline crossed the arc)
                    const double at = onDrawn(c, p), to = onDrawn(c, q);
                    if (at >= 0 && to >= 0 && std::abs(to - at) <= 1 + 1e-9 && std::abs(to - at) > 1e-12) {
                        centres[i] = {c.u, c.v};
                        radii[i] = c.r;
                        break;
                    }
                    continue;
                }
                double turn = std::abs(std::atan2(q.y - c.v, q.x - c.u) - std::atan2(p.y - c.v, p.x - c.u));
                turn = std::min(turn, 2 * M_PI - turn);
                if (turn <= 3.8 * M_PI / 180) {
                    centres[i] = {c.u, c.v};
                    radii[i] = c.r;
                    break;
                }
            }
        }
        profile.centres.push_back(std::move(centres));
        profile.radii.push_back(std::move(radii));
    }
}

// A sketch curve exactly, with its parameter lined up with the samples curvePath draws it with
// (sketchgeometry.cpp): false for what has no exact form here (text).
static bool exactCurve(const SketchGeometry &g, const SketchGeometry::Curve &k, omamake::Profile::Curve &out) {
    std::vector<omamake::Point2> at;
    for (const int id : k.points) {
        const SketchGeometry::Point p = g.point(id);
        at.push_back({p.u, p.v});
    }
    if (k.type == QLatin1String("ellipse") && at.size() == 3) {
        // Sample i at angle 2πi/96: centre + la cos t (long axis) + lb sin t (long axis turned a quarter).
        const double ax = at[1].x - at[0].x, ay = at[1].y - at[0].y;
        const double la = std::hypot(ax, ay), lb = std::hypot(at[2].x - at[0].x, at[2].y - at[0].y);
        if (la < 1e-9 || lb < 1e-9)
            return false;
        out.ellipse = true;
        out.centre = at[0];
        out.scale = 2 * M_PI / 96;
        if (la >= lb) {
            out.major = at[1];
            out.minor = lb;
        } else {
            // The short way is the long one: the same points, from the turned axis, a quarter turn behind.
            out.major = {at[0].x - ay / la * lb, at[0].y + ax / la * lb};
            out.minor = la;
            out.shift = -M_PI / 2;
        }
        return true;
    }
    if (k.type == QLatin1String("conic") && at.size() == 3) {
        // A rational quadratic Bézier (start, corner, end), sample i at t = i/48.
        const double rho = std::clamp(k.value, 0.01, 0.99);
        out.degree = 2;
        out.poles = {at[0], at[2], at[1]};
        out.weights = {1, rho / (1 - rho), 1};
        out.knots = {0, 48};
        out.mults = {3, 3};
        return true;
    }
    if (k.type == QLatin1String("controlspline") && at.size() >= 2) {
        // Clamped, uniform knots on [0, 1], sampled 24 to a point.
        const int n = int(at.size()), p = std::min(3, n - 1), samples = 24 * n;
        out.degree = p;
        out.poles = at;
        out.knots.push_back(0);
        out.mults.push_back(p + 1);
        for (int i = 1; i < n - p; ++i) {
            out.knots.push_back(double(i) / (n - p));
            out.mults.push_back(1);
        }
        out.knots.push_back(1);
        out.mults.push_back(p + 1);
        out.scale = 1.0 / samples;
        return true;
    }
    if (k.type == QLatin1String("fitspline") && at.size() >= 2) {
        // Centripetal Catmull-Rom, ends doubled: each span a cubic, written as its Bézier (the
        // Barry-Goldman tangents at its two ends), 24 samples to a span.
        std::vector<omamake::Point2> q;
        q.push_back({2 * at[0].x - at[1].x, 2 * at[0].y - at[1].y});
        q.insert(q.end(), at.begin(), at.end());
        q.push_back({2 * at.back().x - at[at.size() - 2].x, 2 * at.back().y - at[at.size() - 2].y});
        auto gap = [](const omamake::Point2 &a, const omamake::Point2 &b) { return std::max(1e-6, std::sqrt(std::hypot(b.x - a.x, b.y - a.y))); };
        out.degree = 3;
        const std::size_t spans = q.size() - 3;
        for (std::size_t i = 1; i + 2 < q.size(); ++i) {
            const omamake::Point2 &p0 = q[i - 1], &p1 = q[i], &p2 = q[i + 1], &p3 = q[i + 2];
            const double d01 = gap(p0, p1), d12 = gap(p1, p2), d23 = gap(p2, p3);
            auto tangent = [](const omamake::Point2 &a, const omamake::Point2 &b, const omamake::Point2 &c, double dab, double dbc) {
                // at b, for a-b-c with knot gaps dab, dbc: (b-a)/dab - (c-a)/(dab+dbc) + (c-b)/dbc
                return omamake::Point2{(b.x - a.x) / dab - (c.x - a.x) / (dab + dbc) + (c.x - b.x) / dbc,
                                       (b.y - a.y) / dab - (c.y - a.y) / (dab + dbc) + (c.y - b.y) / dbc};
            };
            const omamake::Point2 m1 = tangent(p0, p1, p2, d01, d12), m2 = tangent(p1, p2, p3, d12, d23);
            if (i == 1)
                out.poles.push_back(p1);
            out.poles.push_back({p1.x + d12 / 3 * m1.x, p1.y + d12 / 3 * m1.y});
            out.poles.push_back({p2.x - d12 / 3 * m2.x, p2.y - d12 / 3 * m2.y});
            out.poles.push_back(p2);
        }
        for (std::size_t i = 0; i <= spans; ++i) {
            out.knots.push_back(24.0 * double(i));
            out.mults.push_back(i == 0 || i == spans ? 4 : 3);
        }
        return true;
    }
    return false;
}

// Which steps of each loop lie on one of the sketch's curves, and where along it: a step's two ends
// must both be on the same drawn piece of it (two samples next to each other, or a point where the
// outline crossed something, part way between them).
struct Document::CurveIndex {
    std::size_t stamp = 0;                                    // what the sketch was when this was built
    std::vector<omamake::Profile::Curve> curves;
    std::vector<std::vector<SketchGeometry::Point>> drawn;    // each curve's samples, as drawn
    std::vector<std::function<SketchGeometry::Point(double)>> exact;   // each one's true curve by place (curveAt)
    std::map<std::pair<long long, long long>, std::vector<std::pair<int, double>>> bySpot;
};

// Everything a sketch's drawn lines and areas depend on (a text on a path follows lines, arcs and curves):
// what is kept from it (its areas, its curves' index) is used again only while this is the same.
static std::size_t sketchStamp(const SketchGeometry &g) {
    std::size_t stamp = 0;
    const auto mix = [&](std::size_t h) { stamp ^= h + 0x9e3779b97f4a7c15ULL + (stamp << 6) + (stamp >> 2); };
    const auto ids = [&](const std::set<int> &set) { mix(set.size()); for (const int id : set) mix(std::size_t(id)); };
    for (const auto &[id, p] : g.points) { mix(std::size_t(id)); mix(std::hash<double>{}(p.u)); mix(std::hash<double>{}(p.v)); }
    for (const auto &[id, l] : g.lines) { mix(std::size_t(id)); mix(std::size_t(l.a)); mix(std::size_t(l.b)); }
    for (const auto &[id, k] : g.arcs) { mix(std::size_t(id)); mix(std::size_t(k.c)); mix(std::size_t(k.a)); mix(std::size_t(k.b)); }
    for (const auto &[id, k] : g.curves) {
        mix(std::size_t(id)); mix(qHash(k.type)); mix(std::hash<double>{}(k.value)); mix(qHash(k.text)); mix(qHash(k.font));
        mix(std::size_t(k.flags)); mix(std::hash<double>{}(k.anchor));
        mix(k.points.size()); for (const int q : k.points) mix(std::size_t(q));
        mix(k.path.size()); for (const int q : k.path) mix(std::size_t(q));
    }
    ids(g.constructionLines); ids(g.constructionArcs); ids(g.constructionCurves);
    ids(g.helperPoints); ids(g.helperLines); ids(g.helperArcs);
    return stamp;
}

std::shared_ptr<const Document::CurveIndex> Document::curveIndexOf(const SketchGeometry &g, std::size_t stamp) const {
    const double cell = 1e-6;
    auto made = std::make_shared<CurveIndex>();
    made->stamp = stamp;
    for (const auto &[id, k] : g.curves) {
        if (g.constructionCurves.count(id))
            continue;
        omamake::Profile::Curve c;
        if (!exactCurve(g, k, c))
            continue;
        const auto paths = g.curvePath(id);
        if (paths.size() != 1 || paths[0].size() < 2)
            continue;
        made->curves.push_back(std::move(c));
        made->drawn.push_back(paths[0]);
        made->exact.push_back(g.curveAt(id));
    }
    // Samples by where they are (a 1e-6 mm grid), for the points that are samples themselves.
    for (std::size_t c = 0; c < made->drawn.size(); ++c)
        for (std::size_t s = 0; s < made->drawn[c].size(); ++s)
            made->bySpot[{std::llround(made->drawn[c][s].u / cell), std::llround(made->drawn[c][s].v / cell)}].push_back({int(c), double(s)});
    return made;
}

void Document::meshOpenedLater() {
    std::vector<int> need;
    for (const auto &entry : m_bodies)
        if (!m_meshCache.count(entry.first))
            need.push_back(entry.first);
    const int turn = ++m_openMeshTurn;
    m_openMeshComing = !need.empty();
    if (need.empty())
        return;
    const QPointer<Document> self(this);
    const auto asked = std::chrono::steady_clock::now();
    m_drawPool.start(guarded("an opened file's bodies meshed", [self, this, need, turn, asked] {
        auto made = std::make_shared<std::vector<std::pair<int, omamake::Mesh>>>();
        double ms = 0;
        {
            std::lock_guard<std::mutex> hold(m_engineLock);
            if (self.isNull() || m_openMeshTurn != turn)
                return;
            const auto from = std::chrono::steady_clock::now();
            for (const int id : need) {   // one that fails is drawn empty and said; the rest still drawn
                try {
                    made->emplace_back(id, m_engine->mesh(omamake::BodyId(id)));
                } catch (const std::exception &e) {
                    std::fprintf(stderr, "open: body %d couldn't be meshed (%s: %s); drawn empty\n", id, typeid(e).name(), e.what());
                    made->emplace_back(id, omamake::Mesh());
                }
            }
            ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count();
        }
        QMetaObject::invokeMethod(self.data(), [self, made, turn, ms, asked] {
            if (self.isNull() || self->m_openMeshTurn != turn)
                return;
            self->m_openMeshComing = false;
            for (auto &[id, mesh] : *made)
                if (self->m_bodies.count(id) && !self->m_meshCache.count(id))   // one made meanwhile is the same
                    self->m_meshCache.emplace(id, std::move(mesh));
            self->refreshMesh();
            emit self->changed();
            emit self->openMeshLanded();
            std::fprintf(stderr, "open: bodies meshed off the window's thread in %.1f ms, drawn %.1f ms after opening\n", ms,
                         std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - asked).count());
        }, Qt::QueuedConnection);
    }));
}

void Document::workOutAreasLater() {
    m_areasComing.clear();
    const std::uint64_t turn = ++m_areasTurn;
    const QPointer<Document> self(this);
    for (const auto &[id, named] : m_sketches) {
        if (named.geometry.points.empty())
            continue;
        const std::size_t stamp = sketchStamp(named.geometry);
        m_areasComing[id] = stamp;
        const Document *reader = this;   // workOutAreas and curveIndexOf read only the geometry given
        m_drawPool.start(guarded("a sketch's areas worked out", [self, reader, id = id, g = named.geometry, turn] {
            const auto from = std::chrono::steady_clock::now();
            auto areas = std::make_shared<KeptProfiles>(reader->workOutAreas(g));   // shading too
            std::shared_ptr<const CurveIndex> curves = reader->curveIndexOf(g, areas->stamp);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - from).count();
            if (self.isNull())
                return;
            QMetaObject::invokeMethod(self.data(), [self, id, g, areas, curves, turn, ms] {
                if (self.isNull() || self->m_areasTurn != turn)
                    return;
                const auto coming = self->m_areasComing.find(id);
                if (coming == self->m_areasComing.end())
                    return;
                self->m_areasComing.erase(coming);
                const auto now = self->m_sketches.find(id);
                if (now == self->m_sketches.end())
                    return;
                // Kept only if the sketch is still as it was (keepWorkedOut checks the stamp); one worked out at
                // once meanwhile is the same.
                const auto known = self->m_profiles.find(id);
                if (known == self->m_profiles.end() || known->second.stamp != areas->stamp)
                    self->keepWorkedOut(id, now->second.geometry, std::move(*areas), curves);
                static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
                if (say)
                    std::fprintf(stderr, "areas: sketch %d worked out off the window's thread in %.1f ms\n", id, ms);
                emit self->areasReady();
            }, Qt::QueuedConnection);
        }));
    }
}

void Document::keepWorkedOut(int sketch, const SketchGeometry &g, KeptProfiles &&areas, std::shared_ptr<const CurveIndex> curves) {
    const std::size_t stamp = sketchStamp(g);   // only if it is still that sketch
    if (areas.stamp == stamp)
        m_profiles[sketch] = std::move(areas);
    if (curves && curves->stamp == stamp)
        m_curveIndex[sketch] = std::move(curves);
}

void Document::exactCurves(int sketch, const SketchGeometry &g, omamake::Profile &profile) const {
    profile.curves.clear();
    profile.onCurve.clear();
    profile.along.clear();
    const std::size_t stamp = sketchStamp(g);   // a kept index is never one of an older sketch
    const double cell = 1e-6, near = 1e-4;
    std::shared_ptr<const CurveIndex> &kept = m_curveIndex[sketch];
    if (!kept || kept->stamp != stamp)
        kept = curveIndexOf(g, stamp);
    const CurveIndex &index = *kept;
    if (index.drawn.empty())
        return;
    profile.curves = index.curves;
    struct Drawn { const std::vector<SketchGeometry::Point> &samples; };
    std::vector<Drawn> drawn;
    for (const auto &d : index.drawn)
        drawn.push_back({d});
    const auto &bySpot = index.bySpot;
    // Every place a point is on a curve: (curve, along).
    auto places = [&](const omamake::Point2 &p) {
        std::vector<std::pair<int, double>> out;
        const auto found = bySpot.find({std::llround(p.x / cell), std::llround(p.y / cell)});
        if (found != bySpot.end())
            return found->second;
        for (std::size_t c = 0; c < drawn.size(); ++c) {
            const auto &s = drawn[c].samples;
            for (std::size_t i = 0; i + 1 < s.size(); ++i) {
                const double dx = s[i + 1].u - s[i].u, dy = s[i + 1].v - s[i].v, len2 = dx * dx + dy * dy;
                if (len2 <= 0)
                    continue;
                const double f = std::clamp(((p.x - s[i].u) * dx + (p.y - s[i].v) * dy) / len2, 0.0, 1.0);
                if (std::hypot(s[i].u + f * dx - p.x, s[i].v + f * dy - p.y) < near)
                    out.push_back({int(c), double(i) + f});
            }
        }
        if (!out.empty())
            return out;
        // A point the finder put on the true curve between two samples (where drawn steps crossed falsely,
        // profiles.cpp refined()): nearest place on the curve between them, by golden section.
        for (std::size_t c = 0; c < drawn.size(); ++c) {
            const auto &at = index.exact[c];
            if (!at)
                continue;
            const auto &s = drawn[c].samples;
            for (std::size_t i = 0; i + 1 < s.size(); ++i) {
                const double lu = std::min(s[i].u, s[i + 1].u), hu = std::max(s[i].u, s[i + 1].u);
                const double lv = std::min(s[i].v, s[i + 1].v), hv = std::max(s[i].v, s[i + 1].v);
                const double pad = std::hypot(hu - lu, hv - lv) / 2 + near;   // more than the step's bow
                if (p.x < lu - pad || p.x > hu + pad || p.y < lv - pad || p.y > hv + pad)
                    continue;
                const auto off = [&](double t) { const auto q = at(t); return std::hypot(q.u - p.x, q.v - p.y); };
                double a = double(i), b = double(i + 1);
                const double g = (std::sqrt(5.0) - 1) / 2;
                double x1 = b - g * (b - a), x2 = a + g * (b - a), f1 = off(x1), f2 = off(x2);
                for (int k = 0; k < 80 && b - a > 1e-14; ++k) {
                    if (f1 < f2) { b = x2; x2 = x1; f2 = f1; x1 = b - g * (b - a); f1 = off(x1); }
                    else { a = x1; x1 = x2; f1 = f2; x2 = a + g * (b - a); f2 = off(x2); }
                }
                const double t = (a + b) / 2;
                if (off(t) < near && t > double(i) + 1e-12 && t < double(i + 1) - 1e-12)
                    out.push_back({int(c), t});
            }
        }
        return out;
    };
    // A step over more than one sample of a curve: the finder folds samples closer than its join distance
    // into the next piece (profiles.cpp), so the step is still that curve if the curve between its ends is
    // no longer than the step itself plus that distance. Not a chord cut across the curve.
    auto folded = [&](int c, double a, double b, const omamake::Point2 &p, const omamake::Point2 &q) {
        const auto &s = drawn[std::size_t(c)].samples;
        const auto at = [&](double t) {
            const std::size_t i = std::min(std::size_t(t), s.size() - 2);
            const double f = t - double(i);
            return std::pair{s[i].u + f * (s[i + 1].u - s[i].u), s[i].v + f * (s[i + 1].v - s[i].v)};
        };
        double length = 0;
        auto last = at(std::min(a, b));
        for (double t = std::floor(std::min(a, b)) + 1; t < std::max(a, b); t += 1) {
            const auto next = at(t);
            length += std::hypot(next.first - last.first, next.second - last.second);
            last = next;
        }
        const auto end = at(std::max(a, b));
        length += std::hypot(end.first - last.first, end.second - last.second);
        return length <= std::hypot(q.x - p.x, q.y - p.y) + near;
    };
    for (std::size_t l = 0; l < profile.loops.size(); ++l) {
        const auto &loop = profile.loops[l];
        const std::size_t n = loop.size();
        std::vector<std::vector<std::pair<int, double>>> at(n);
        for (std::size_t i = 0; i < n; ++i)
            at[i] = places(loop[i]);
        std::vector<int> on(n, -1);
        std::vector<std::pair<double, double>> along(n, {0, 0});
        const bool arcs = l < profile.centres.size() && profile.centres[l].size() == n;
        for (std::size_t i = 0; i < n; ++i) {
            if (arcs && !std::isnan(profile.centres[l][i].x))
                continue;                                   // a true arc already
            double best = std::numeric_limits<double>::infinity();
            for (const auto &[c, a] : at[i])
                for (const auto &[d, b] : at[(i + 1) % n])
                    if (c == d && std::abs(b - a) > 1e-12 && std::abs(b - a) < best && (std::abs(b - a) <= 1 + 1e-9 || folded(c, a, b, loop[i], loop[(i + 1) % n]))) {
                        best = std::abs(b - a);
                        on[i] = c;
                        along[i] = {a, b};
                    }
        }
        profile.onCurve.push_back(std::move(on));
        profile.along.push_back(std::move(along));
    }
}

bool Document::readExtrude(const QVariantMap &spec, ExtrudeJob &job, QString &why) const {
    job.joinAll = spec.value(QStringLiteral("joinAll")).toBool();
    const QVariantList areas = spec.value(QStringLiteral("areas")).toList();
    if (areas.isEmpty()) {
        why = QStringLiteral("Pick a profile or a flat face first.");
        return false;
    }
    for (const QVariant &v : areas) {
        const QVariantMap a = v.toMap();
        omamake::Placement place;
        omamake::Profile profile;
        std::pair<int, int> source{0, -1};
        if (a.value(QStringLiteral("kind")).toString() == QLatin1String("face")) {
            const int face = a.value(QStringLiteral("face")).toInt();
            const int body = bodyOfPart(QStringLiteral("face"), face);
            if (!body) {
                why = QStringLiteral("That face isn't there any more.");
                return false;
            }
            const int first = int(std::find(m_faceBody.begin(), m_faceBody.end(), body) - m_faceBody.begin());
            if (!m_engine->faceProfile(omamake::BodyId(body), face - first, place, profile)) {
                // The engine says why in the log (a curved face, or an outline it couldn't read).
                why = QStringLiteral("Only flat faces can be extruded.");
                return false;
            }
            source = {body, face - first};
        } else {
            const auto found = m_sketches.find(a.value(QStringLiteral("sketch")).toInt());
            if (found == m_sketches.end()) {
                why = QStringLiteral("That sketch isn't there any more.");
                return false;
            }
            const auto &all = profilesOf(found->first, found->second);
            const int index = a.value(QStringLiteral("profile")).toInt();
            if (index < 0 || std::size_t(index) >= all.size()) {
                why = QStringLiteral("That profile isn't there any more.");
                return false;
            }
            planeAxes(found->second.plane, place.origin, place.x, place.y);
            // Worked out once per area while the sketch stays as it is: every option change asks again, and a
            // projected area's outline can be 400,000 points (half a second each time, on the window's thread).
            AreaCache &kept = m_areaCache[found->first];
            const std::size_t stamp = sketchStamp(found->second.geometry);
            if (kept.stamp != stamp)
                kept = {stamp, {}};
            if (const auto known = kept.made.find(index); known != kept.made.end()) {
                profile = known->second;
            } else {
                auto loop = [](const profiles::Path &path) {
                    std::vector<omamake::Point2> out;
                    for (const auto &p : path)
                        out.push_back({p.u, p.v});
                    return out;
                };
                profile.loops.push_back(loop(all[std::size_t(index)].outer));
                for (const auto &h : all[std::size_t(index)].holes)
                    profile.loops.push_back(loop(h));
                arcCentres(found->second.geometry, profile);
                exactCurves(found->first, found->second.geometry, profile);
                kept.made[index] = profile;
            }
        }
        if (!job.places.empty()) {              // every area on the first one's plane, facing the same way
            const omamake::Placement &f = job.places.front();
            auto vec = [](const double *a) { return QVector3D(float(a[0]), float(a[1]), float(a[2])); };
            const QVector3D n1 = QVector3D::crossProduct(vec(f.x), vec(f.y)).normalized();
            const QVector3D n2 = QVector3D::crossProduct(vec(place.x), vec(place.y)).normalized();
            const float apart = std::abs(QVector3D::dotProduct(vec(place.origin) - vec(f.origin), n1));
            if (QVector3D::dotProduct(n1, n2) < 0.9999f || apart > 1e-3f) {
                why = QStringLiteral("All areas must lie on the same plane, facing the same way.");
                return false;
            }
        }
        job.places.push_back(place);
        job.profiles.push_back(profile);
        job.faces.push_back(source);
    }
    // GB-098: a Revolve takes its areas exactly as read above; only its sides (an axis and an angle) differ.
    if (spec.value(QStringLiteral("kind")).toString() == QLatin1String("revolve"))
        return readRevolve(spec, job, why);

    const QString mode = spec.value(QStringLiteral("mode"), QStringLiteral("one")).toString();
    const double d1 = spec.value(QStringLiteral("d1")).toDouble();
    const double d2 = spec.value(QStringLiteral("d2")).toDouble();
    const QVariantList per = spec.value(QStringLiteral("perArea")).toList();
    const std::size_t n = job.places.size();
    auto skipOf = [&](const char *key) {
        std::set<int> out;
        for (const QVariant &v : spec.value(QLatin1String(key)).toList())
            out.insert(v.toInt());
        return out;
    };
    auto opOf = [&](const char *key) {
        const QString op = spec.value(QLatin1String(key), QStringLiteral("auto")).toString();
        return op.isEmpty() ? QStringLiteral("auto") : op;
    };
    // Extent (Fusion's): Distance (the typed length), To Object (up to a picked face, edge or point, plus
    // an offset) or All (out past every shown body, the way the typed length points). Either of the
    // last two sets the length for every area and leaves "distance per area" out.
    // In doubles: how far up to an object is measured from here, and floats miss by 0.000003 mm at
    // 127 mm, enough to leave a line where a join meets a face (owner, 2026-11-03).
    const omamake::Placement &f = job.places.front();
    double exactNormal[3] = {f.x[1] * f.y[2] - f.x[2] * f.y[1], f.x[2] * f.y[0] - f.x[0] * f.y[2], f.x[0] * f.y[1] - f.x[1] * f.y[0]};
    {
        const double l = std::sqrt(exactNormal[0] * exactNormal[0] + exactNormal[1] * exactNormal[1] + exactNormal[2] * exactNormal[2]);
        for (double &c : exactNormal)
            c /= l;
    }
    double exactMiddle[3] = {0, 0, 0};
    for (std::size_t i = 0; i < n; ++i) {
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (const auto &q : job.profiles[i].loops.front()) {
            lo[0] = std::min(lo[0], q.x); hi[0] = std::max(hi[0], q.x);
            lo[1] = std::min(lo[1], q.y); hi[1] = std::max(hi[1], q.y);
        }
        const omamake::Placement &p = job.places[i];
        for (int k = 0; k < 3; ++k)
            exactMiddle[k] += (p.origin[k] + p.x[k] * (lo[0] + hi[0]) / 2 + p.y[k] * (lo[1] + hi[1]) / 2) / double(n);
    }
    const QVector3D normal{float(exactNormal[0]), float(exactNormal[1]), float(exactNormal[2])};
    const QVector3D middle{float(exactMiddle[0]), float(exactMiddle[1]), float(exactMiddle[2])};
    auto farthest = [&](double way) {          // the furthest any shown body reaches that way
        double most = 0;
        for (const auto &[id, named] : m_bodies) {
            Q_UNUSED(named)
            if (m_hidden.count(QStringLiteral("b%1").arg(id)))
                continue;
            const omamake::Mesh &bm = bodyMesh(id);
            for (int c = 0; c < 8; ++c) {
                const QVector3D corner(c & 1 ? bm.max[0] : bm.min[0], c & 2 ? bm.max[1] : bm.min[1], c & 4 ? bm.max[2] : bm.min[2]);
                most = std::max(most, double(QVector3D::dotProduct(corner - middle, normal)) * way);
            }
        }
        return most;
    };
    // The length side `k` goes along the normal (side 2's way is reversed by the caller), or NaN.
    auto reach = [&](int k, double typed, double &out) {
        const QString extent = spec.value(k == 0 ? QStringLiteral("extent1") : QStringLiteral("extent2")).toString();
        if (extent == QLatin1String("all")) {
            const double way = (typed < 0 ? -1 : 1) * (k == 0 ? 1 : -1);
            const double most = farthest(way);
            if (most < 1e-3) {
                why = QStringLiteral("No body lies that way to go through; click All again to go the other way.");
                return false;
            }
            out = (most + 0.01) * (typed < 0 ? -1 : 1);       // a hair past, so a cut leaves no skin
            return true;
        }
        if (extent == QLatin1String("object")) {
            const QVariantMap target = spec.value(k == 0 ? QStringLiteral("target1") : QStringLiteral("target2")).toMap();
            if (target.isEmpty()) {
                why = QStringLiteral("Click a face, edge or point to extrude up to.");
                return false;
            }
            double r = 0;
            if (!extrudeReach(target, exactMiddle, exactNormal, r, why))
                return false;
            if (k == 1)
                r = -r;
            const double offset = spec.value(k == 0 ? QStringLiteral("offset1") : QStringLiteral("offset2")).toDouble();
            out = r + (r < 0 ? -offset : offset);
            if (std::abs(out) < 1e-6) {
                why = QStringLiteral("That lies on the profile's own plane; pick something in front of it or behind it.");
                return false;
            }
            return true;
        }
        out = typed;
        return true;
    };
    for (const char *key : {"taper1", "taper2"}) {
        const double t = spec.value(QLatin1String(key)).toDouble();
        if (std::abs(t) < 1e-9)
            continue;
        if (std::abs(t) >= 89) {
            why = QStringLiteral("A taper must be less than 89°.");
            return false;
        }
    }
    double reach1 = d1, reach2 = d2;
    const bool fixed1 = spec.value(QStringLiteral("extent1")).toString() == QLatin1String("all")
                     || spec.value(QStringLiteral("extent1")).toString() == QLatin1String("object");
    if (!reach(0, d1, reach1))
        return false;
    if (mode == QLatin1String("symmetric") && spec.value(QStringLiteral("extent1")).toString() == QLatin1String("all"))
        reach1 = std::max(farthest(1), farthest(-1)) + 0.01;
    if (mode == QLatin1String("two") && !reach(1, d2, reach2))
        return false;

    ExtrudeSide first;
    first.op = opOf("op1");
    first.skip = skipOf("skip1");
    first.taper = spec.value(QStringLiteral("taper1")).toDouble();
    for (std::size_t i = 0; i < n; ++i) {
        const double d = fixed1 ? reach1
                       : (mode == QLatin1String("one") && std::size_t(per.size()) > i) ? per[int(i)].toDouble() : d1;
        if (mode == QLatin1String("symmetric")) {
            const double half = fixed1 ? std::abs(d) : spec.value(QStringLiteral("wholeLength")).toBool() ? d / 2 : d;
            first.from.push_back(-half);
            first.to.push_back(half);
        } else {
            first.from.push_back(0);
            first.to.push_back(d);
        }
    }
    job.sides.push_back(first);
    if (mode == QLatin1String("two")) {
        ExtrudeSide second;
        second.op = opOf("op2");
        second.skip = skipOf("skip2");
        second.taper = spec.value(QStringLiteral("taper2")).toDouble();
        for (std::size_t i = 0; i < n; ++i) {
            second.from.push_back(0);
            second.to.push_back(-reach2);
        }
        job.sides.push_back(second);
    }
    return true;
}

// GB-098 Revolve (owner, 2026-11-18): the areas as Extrude reads them, turned about an axis: a sketch line (a
// construction line is one too) or one of the origin's X, Y and Z axes. Spec: axis (the picked part), mode "one" or
// "symmetric", amount "angle" (angle, degrees; negative = flipped) or "distance" (arc, mm, along the outer curve:
// the arc at the profile's farthest point from the axis, so angle = arc / that radius), op1, skip1. Symmetric takes
// the typed angle as the whole turn, half each way, so it never passes 360. The sides' from/to are degrees.
bool Document::readRevolve(const QVariantMap &spec, ExtrudeJob &job, QString &why) const {
    const QVariantMap axis = spec.value(QStringLiteral("axis")).toMap();
    double a[3] = {0, 0, 0}, b[3] = {0, 0, 0};
    const QString kind = axis.value(QStringLiteral("kind")).toString();
    if (kind == QLatin1String("origin") && axis.value(QStringLiteral("part")).toString() == QLatin1String("axis")) {
        const QString name = axis.value(QStringLiteral("name")).toString();
        b[0] = name == QLatin1String("X");
        b[1] = name == QLatin1String("Y");
        b[2] = name == QLatin1String("Z");
        if (b[0] + b[1] + b[2] < 1) {
            why = QStringLiteral("Pick an axis: a sketch line or the origin's X, Y or Z axis.");
            return false;
        }
    } else if (kind == QLatin1String("sketch_line")) {
        const auto found = m_sketches.find(axis.value(QStringLiteral("sketch")).toInt());
        const int index = axis.value(QStringLiteral("index")).toInt();
        if (found == m_sketches.end() || !found->second.geometry.lines.count(index)) {
            why = QStringLiteral("That axis line isn't there any more.");
            return false;
        }
        const SketchGeometry &g = found->second.geometry;
        const auto &pa = g.points.at(g.lines.at(index).a), &pb = g.points.at(g.lines.at(index).b);
        double o[3], x[3], y[3];
        planeAxes(found->second.plane, o, x, y);
        for (int k = 0; k < 3; ++k) {
            a[k] = o[k] + x[k] * pa.u + y[k] * pa.v;
            b[k] = o[k] + x[k] * pb.u + y[k] * pb.v;
        }
    } else {
        why = QStringLiteral("Pick an axis: a sketch line or the origin's X, Y or Z axis.");
        return false;
    }
    double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};   // an origin axis: from the origin (a) along it
    const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (dl < 1e-9) {
        why = QStringLiteral("That axis line has no length.");
        return false;
    }
    for (double &c : d)
        c /= dl;
    // The axis must lie in the profile's plane, and the profile all on one side of it (it may touch it).
    const omamake::Placement &f = job.places.front();
    double n[3] = {f.x[1] * f.y[2] - f.x[2] * f.y[1], f.x[2] * f.y[0] - f.x[0] * f.y[2], f.x[0] * f.y[1] - f.x[1] * f.y[0]};
    {
        const double l = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        for (double &c : n)
            c /= l;
    }
    const double tilt = d[0] * n[0] + d[1] * n[1] + d[2] * n[2];
    const double off = (a[0] - f.origin[0]) * n[0] + (a[1] - f.origin[1]) * n[1] + (a[2] - f.origin[2]) * n[2];
    if (std::abs(tilt) > 1e-6 || std::abs(off) > 1e-4) {
        why = QStringLiteral("The axis must lie in the profile's plane.");
        return false;
    }
    // Across the axis, in the plane: n x d. Positive turns head the way the plane faces (+n).
    const double across[3] = {n[1] * d[2] - n[2] * d[1], n[2] * d[0] - n[0] * d[2], n[0] * d[1] - n[1] * d[0]};
    double low = INFINITY, high = -INFINITY;
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        for (const auto &loop : job.profiles[i].loops)
            for (const auto &q : loop) {
                double r = 0;
                for (int k = 0; k < 3; ++k)
                    r += (p.origin[k] + p.x[k] * q.x + p.y[k] * q.y - a[k]) * across[k];
                low = std::min(low, r);
                high = std::max(high, r);
            }
    }
    if (low < -1e-6 && high > 1e-6) {
        why = QStringLiteral("The profile crosses the axis. Pick an axis on its edge or beside it.");
        return false;
    }
    if (high <= 1e-6)                       // the profile on the other side: turn the axis round, so it sits at r > 0
        for (double &c : d)
            c = -c;
    job.outer = std::max(std::abs(low), std::abs(high));
    job.inner = std::min(std::abs(low), std::abs(high));
    if (job.outer < 1e-6) {
        why = QStringLiteral("The profile lies along the axis.");
        return false;
    }
    for (int k = 0; k < 3; ++k) {
        job.axisPoint[k] = a[k];
        job.axisDir[k] = d[k];
    }
    job.revolve = true;

    double angle = spec.value(QStringLiteral("angle"), 360.0).toDouble();
    if (spec.value(QStringLiteral("amount")).toString() == QLatin1String("distance"))
        angle = spec.value(QStringLiteral("arc")).toDouble() / job.outer * 180 / M_PI;
    if (std::abs(angle) < 1e-6) {
        why = QStringLiteral("The angle can't be 0.");
        return false;
    }
    if (std::abs(angle) > 360 + 1e-6) {
        why = QStringLiteral("A revolve goes at most once round (360°).");
        return false;
    }
    angle = std::clamp(angle, -360.0, 360.0);
    // The start offset (owner, 2026-11-18): the whole turn moved round the axis, for a sketch that isn't on quite the
    // right face. Degrees, or the arc along the outer curve; the amount, flip and symmetric are as they were.
    double start = spec.value(QStringLiteral("start"), 0.0).toDouble();
    if (spec.value(QStringLiteral("startAmount")).toString() == QLatin1String("distance"))
        start = spec.value(QStringLiteral("startArc")).toDouble() / job.outer * 180 / M_PI;
    if (!std::isfinite(start) || std::abs(start) > 360 + 1e-6) {
        why = QStringLiteral("The start offset goes at most once round (360°).");
        return false;
    }
    job.start = start;
    ExtrudeSide side;
    const QString op = spec.value(QStringLiteral("op1"), QStringLiteral("auto")).toString();
    side.op = op.isEmpty() ? QStringLiteral("auto") : op;
    for (const QVariant &v : spec.value(QStringLiteral("skip1")).toList())
        side.skip.insert(v.toInt());
    const bool symmetric = spec.value(QStringLiteral("mode")).toString() == QLatin1String("symmetric");
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        side.from.push_back(start + (symmetric ? -std::abs(angle) / 2 : 0));
        side.to.push_back(start + (symmetric ? std::abs(angle) / 2 : angle));
    }
    job.sides.push_back(side);
    return true;
}

// GB-098: a point turned about the job's axis by `degrees` (right-handed about axisDir).
static QVector3D turnedAbout(const double point[3], const double dir[3], const QVector3D &p, double degrees) {
    const double t = degrees * M_PI / 180, c = std::cos(t), s = std::sin(t);
    const double v[3] = {p.x() - point[0], p.y() - point[1], p.z() - point[2]};
    const double dv = dir[0] * v[0] + dir[1] * v[1] + dir[2] * v[2];
    const double cr[3] = {dir[1] * v[2] - dir[2] * v[1], dir[2] * v[0] - dir[0] * v[2], dir[0] * v[1] - dir[1] * v[0]};
    double out[3];
    for (int k = 0; k < 3; ++k)
        out[k] = point[k] + v[k] * c + cr[k] * s + dir[k] * dv * (1 - c);
    return QVector3D(float(out[0]), float(out[1]), float(out[2]));
}

omamake::BodyId Document::extrudeArea(const ExtrudeJob &job, std::size_t area, double from, double to, double taper) const {
    if (job.revolve)       // GB-098: turned about the axis instead of pushed straight; all else is Extrude's
        return m_engine->revolveOn(job.profiles[area], job.places[area], job.axisPoint, job.axisDir, from, to);
    const auto &[body, face] = job.faces[area];
    if (body && face >= 0)
        if (const omamake::BodyId t = m_engine->extrudeFace(omamake::BodyId(body), face, job.places[area], from, to, taper))
            return t;
    return m_engine->extrudeOn(job.profiles[area], job.places[area], from, to, taper);
}

std::vector<omamake::BodyId> Document::extrudeTools(const ExtrudeJob &job, int side, std::vector<std::size_t> *areas,
                                                    QStringList *problems) const {
    std::vector<omamake::BodyId> tools;
    auto missed = [&] {
        const QString why = QString::fromStdString(m_engine->whyNot());
        if (problems && !why.isEmpty() && !problems->contains(why))
            problems->append(why);
    };
    const ExtrudeSide &s = job.sides[std::size_t(side)];
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        if (std::abs(s.to[i] - s.from[i]) < 1e-9)
            continue;
        // A tapered symmetric one is two, each widening (or narrowing) away from the profile.
        if (std::abs(s.taper) > 1e-9 && s.from[i] < 0 && s.to[i] > 0) {
            for (const double end : {s.to[i], s.from[i]})
                if (const omamake::BodyId t = extrudeArea(job, i, 0, end, s.taper)) {
                    tools.push_back(t);
                    if (areas)
                        areas->push_back(i);
                } else {
                    missed();
                }
            continue;
        }
        const omamake::BodyId t = extrudeArea(job, i, s.from[i], s.to[i], s.taper);
        if (t) {
            tools.push_back(t);
            if (areas)
                areas->push_back(i);
        } else {
            missed();
        }
    }
    return tools;
}

namespace {

// Points well inside a profile (inside its outer loop, outside its holes), on a grid over it.
std::vector<omamake::Point2> insidePoints(const omamake::Profile &profile) {
    std::vector<omamake::Point2> out;
    if (profile.loops.empty() || profile.loops.front().size() < 3)
        return out;
    double low[2] = {INFINITY, INFINITY}, high[2] = {-INFINITY, -INFINITY};
    for (const auto &p : profile.loops.front()) {
        low[0] = std::min(low[0], p.x);
        low[1] = std::min(low[1], p.y);
        high[0] = std::max(high[0], p.x);
        high[1] = std::max(high[1], p.y);
    }
    const auto inside = [&](double u, double v) {
        bool in = false;
        for (const auto &loop : profile.loops)
            for (std::size_t i = 0, k = loop.size() - 1; i < loop.size(); k = i++)
                if ((loop[i].y > v) != (loop[k].y > v)
                    && u < (loop[k].x - loop[i].x) * (v - loop[i].y) / (loop[k].y - loop[i].y) + loop[i].x)
                    in = !in;
        return in;
    };
    for (const int steps : {9, 31}) {          // a thin profile can slip between the first grid's points
        for (int a = 0; a < steps; ++a)
            for (int b = 0; b < steps; ++b) {
                const double u = low[0] + (high[0] - low[0]) * (a + 0.5) / steps;
                const double v = low[1] + (high[1] - low[1]) * (b + 0.5) / steps;
                if (inside(u, v))
                    out.push_back({u, v});
            }
        if (!out.empty())
            break;
    }
    return out;
}

// Inside a closed mesh: a ray crosses its skin an odd number of times.
// Whether a point is inside a body's mesh: a ray from it, askew so it doesn't run along an edge, crossing
// the mesh an odd number of times. The triangles are kept in a grid as the ray sees them (looking along
// it), so each point asks only the few its ray can meet, not every triangle of the body: a projected face
// of a thousand curves has a thousand points to ask about, against each body (2026-11-13).
// A mesh's content as one number (positions and triangles), for the caches that outlive a call (GB-088).
std::uint64_t meshContentKey(const omamake::Mesh &m) {
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](const void *data, std::size_t bytes) {
        const unsigned char *p = static_cast<const unsigned char *>(data);
        std::size_t i = 0;
        for (; i + 8 <= bytes; i += 8) {
            std::uint64_t w;
            std::memcpy(&w, p + i, 8);
            h = (h ^ w) * 1099511628211ull;
            h ^= h >> 29;
        }
        for (; i < bytes; ++i)
            h = (h ^ p[i]) * 1099511628211ull;
    };
    mix(m.positions.data(), m.positions.size() * sizeof(float));
    mix(m.indices.data(), m.indices.size() * sizeof(std::uint32_t));
    return h ? h : 1;
}

// Points just outside a profile's sides (`gap` mm off, square to the side), at most `most` per loop: a body
// there lies against the extrude's walls (a shaft drawn in its hole, a block beside a block) though nothing of it
// is in front of or behind the profile. Taken at the loops' own points, which lie on the true curve (a chord's
// middle sits inside an arc).
std::vector<omamake::Point2> sideSpots(const omamake::Profile &profile, double gap, std::size_t most) {
    std::vector<omamake::Point2> out;
    const auto inside = [&](double u, double v) {
        bool in = false;
        for (const auto &loop : profile.loops)
            for (std::size_t i = 0, k = loop.size() - 1; i < loop.size(); k = i++)
                if ((loop[i].y > v) != (loop[k].y > v)
                    && u < (loop[k].x - loop[i].x) * (v - loop[i].y) / (loop[k].y - loop[i].y) + loop[i].x)
                    in = !in;
        return in;
    };
    for (const auto &loop : profile.loops) {
        const std::size_t n = loop.size();
        if (n < 3)
            continue;
        const std::size_t step = std::max<std::size_t>(1, n / most);
        for (std::size_t i = 0; i < n; i += step) {
            const omamake::Point2 &p = loop[i], &a = loop[(i + n - 1) % n], &b = loop[(i + 1) % n];
            // square to the side there (both neighbours' sides averaged), then which way is out of the profile
            double nx = -(b.y - a.y), ny = b.x - a.x;
            const double len = std::hypot(nx, ny);
            if (len < 1e-12)
                continue;
            nx /= len, ny /= len;
            if (inside(p.x + nx * gap, p.y + ny * gap))
                nx = -nx, ny = -ny;
            if (inside(p.x + nx * gap, p.y + ny * gap))
                continue;   // a sliver: in both ways
            out.push_back({p.x + nx * gap, p.y + ny * gap});
        }
    }
    return out;
}

class MeshRays {
public:
    explicit MeshRays(const omamake::Mesh &m) : m_mesh(m) {
        m_e1 = QVector3D::crossProduct(kDir, QVector3D(0, 0, 1)).normalized();
        m_e2 = QVector3D::crossProduct(kDir, m_e1).normalized();
        const std::size_t tris = m.indices.size() / 3;
        float lo[2] = {INFINITY, INFINITY}, hi[2] = {-INFINITY, -INFINITY};
        for (std::size_t i = 0; i + 2 < m.positions.size(); i += 3) {
            const QVector3D q(m.positions[i], m.positions[i + 1], m.positions[i + 2]);
            const float a = QVector3D::dotProduct(q, m_e1), b = QVector3D::dotProduct(q, m_e2);
            lo[0] = std::min(lo[0], a); hi[0] = std::max(hi[0], a);
            lo[1] = std::min(lo[1], b); hi[1] = std::max(hi[1], b);
        }
        m_n = std::clamp(int(std::sqrt(double(tris))), 1, 1024);
        m_lo[0] = lo[0]; m_lo[1] = lo[1];
        m_size[0] = std::max(hi[0] - lo[0], 1e-6f) / float(m_n);
        m_size[1] = std::max(hi[1] - lo[1], 1e-6f) / float(m_n);
        m_cells.assign(std::size_t(m_n) * std::size_t(m_n), {});
        for (std::size_t t = 0; t + 2 < m.indices.size(); t += 3) {
            float tl[2] = {INFINITY, INFINITY}, th[2] = {-INFINITY, -INFINITY};
            for (int k = 0; k < 3; ++k) {
                const QVector3D q = at(m.indices[t + std::size_t(k)]);
                const float a = QVector3D::dotProduct(q, m_e1), b = QVector3D::dotProduct(q, m_e2);
                tl[0] = std::min(tl[0], a); th[0] = std::max(th[0], a);
                tl[1] = std::min(tl[1], b); th[1] = std::max(th[1], b);
            }
            const int x0 = cellOf(tl[0], 0), x1 = cellOf(th[0], 0), y0 = cellOf(tl[1], 1), y1 = cellOf(th[1], 1);
            for (int x = x0; x <= x1; ++x)
                for (int y = y0; y <= y1; ++y)
                    m_cells[std::size_t(x) * std::size_t(m_n) + std::size_t(y)].push_back(std::uint32_t(t));
        }
    }
    bool inside(const QVector3D &p) const {
        for (int k = 0; k < 3; ++k)
            if (p[k] < m_mesh.min[k] || p[k] > m_mesh.max[k])
                return false;
        const float a = QVector3D::dotProduct(p, m_e1), b = QVector3D::dotProduct(p, m_e2);
        if (a < m_lo[0] - m_size[0] || b < m_lo[1] - m_size[1])
            return false;
        int crossings = 0;
        for (const std::uint32_t t : m_cells[std::size_t(cellOf(a, 0)) * std::size_t(m_n) + std::size_t(cellOf(b, 1))]) {
            const QVector3D A = at(m_mesh.indices[t]), B = at(m_mesh.indices[t + 1]), C = at(m_mesh.indices[t + 2]);
            const QVector3D e1 = B - A, e2 = C - A, h = QVector3D::crossProduct(kDir, e2);
            const float det = QVector3D::dotProduct(e1, h);
            if (std::abs(det) < 1e-12f)
                continue;
            const QVector3D s = p - A;
            const float u = QVector3D::dotProduct(s, h) / det;
            if (u < 0 || u > 1)
                continue;
            const QVector3D q = QVector3D::crossProduct(s, e1);
            const float v = QVector3D::dotProduct(kDir, q) / det;
            if (v < 0 || u + v > 1)
                continue;
            if (QVector3D::dotProduct(e2, q) / det > 0)
                ++crossings;
        }
        return crossings % 2 == 1;
    }
private:
    inline static const QVector3D kDir{0.5773f, 0.5774f, 0.5775f};
    QVector3D at(std::uint32_t i) const { return QVector3D(m_mesh.positions[i * 3], m_mesh.positions[i * 3 + 1], m_mesh.positions[i * 3 + 2]); }
    int cellOf(float v, int axis) const { return std::clamp(int(std::floor((v - m_lo[axis]) / m_size[axis])), 0, m_n - 1); }
    const omamake::Mesh &m_mesh;
    QVector3D m_e1, m_e2;
    int m_n = 1;
    float m_lo[2] = {0, 0}, m_size[2] = {1, 1};
    std::vector<std::vector<std::uint32_t>> m_cells;
};

// Each body's MeshRays kept while its mesh stays the same (GB-088: planExtrude made them again on every call,
// 30-60 ms on the speaker mount, on the window thread for each join/cut look-up). The ray grid points into its
// own copy of the mesh. Shared by the window thread and the workers, so behind its own lock.
struct RaysKept {
    std::uint64_t key = 0;
    std::shared_ptr<const omamake::Mesh> mesh;
    std::shared_ptr<const MeshRays> rays;
};
std::mutex g_raysLock;
std::map<std::pair<const void *, int>, RaysKept> g_rays;
std::shared_ptr<const MeshRays> raysFor(const void *doc, int id, const omamake::Mesh &now) {
    const std::uint64_t key = meshContentKey(now);
    std::lock_guard<std::mutex> hold(g_raysLock);
    RaysKept &kept = g_rays[{doc, id}];
    if (kept.key != key || !kept.rays) {
        auto mesh = std::make_shared<const omamake::Mesh>(now);
        kept.rays = std::make_shared<const MeshRays>(*mesh);
        kept.mesh = mesh;
        kept.key = key;
    }
    return kept.rays;
}

} // namespace

// What Auto comes to, from points of each extrude tested against the bodies' meshes: a point of the
// extrude inside a body means Cut, a point just behind its start inside one means it sits against
// that body (Join). Solid booleans gave the exact answer but took seconds, or minutes on a threaded
// body, and this runs again every time the distance changes.
void Document::planExtrude(ExtrudeJob &job) {
    auto vec = [](const double *a) { return QVector3D(float(a[0]), float(a[1]), float(a[2])); };
    std::vector<std::vector<omamake::Point2>> sides(job.profiles.size());
    if (job.joinAll && !job.revolve)
        for (std::size_t i = 0; i < job.profiles.size(); ++i)
            sides[i] = sideSpots(job.profiles[i], 0.02, 24);
    std::map<int, std::shared_ptr<const MeshRays>> rays;   // each body's triangles as the ray sees them (kept: raysFor)
    for (ExtrudeSide &s : job.sides) {
        std::set<int> hit, touch;
        QVector3D lo(INFINITY, INFINITY, INFINITY), hi(-INFINITY, -INFINITY, -INFINITY);   // the side's box (joinAll)
        for (std::size_t i = 0; i < job.places.size(); ++i) {
            const double from = s.from[i], to = s.to[i];
            if (std::abs(to - from) < 1e-9)
                continue;
            const omamake::Placement &pl = job.places[i];
            const QVector3D o = vec(pl.origin), x = vec(pl.x), y = vec(pl.y), n = QVector3D::crossProduct(x, y).normalized();
            const std::vector<omamake::Point2> spots = insidePoints(job.profiles[i]);
            const double way = to > from ? 1 : -1, length = std::abs(to - from);
            // GB-098: a revolve's from/to are degrees; "just behind its start" is still about 0.02 mm, at its outer curve.
            const double behind = from - way * std::min(job.revolve ? 0.02 / job.outer * 180 / M_PI : 0.02, length * 0.1);
            const auto along = [&](const QVector3D &flat, double t) {
                return job.revolve ? turnedAbout(job.axisPoint, job.axisDir, flat, t) : flat + n * float(t);
            };
            // Where along the extrude its sides are looked beside (joinAll): spread along it, just inside both ends, and
            // either side of the sketch's plane when the extrude crosses it (a symmetric one through a thin plate).
            std::vector<double> levels;
            if (job.joinAll && !job.revolve) {
                for (const omamake::Point2 &p : job.profiles[i].loops.empty() ? std::vector<omamake::Point2>{} : job.profiles[i].loops.front())
                    for (const double t : {from, to}) {
                        const QVector3D q = along(o + x * float(p.x) + y * float(p.y), t);
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = std::min(lo[k], q[k]);
                            hi[k] = std::max(hi[k], q[k]);
                        }
                    }
                const double e = std::min(0.05, length * 0.1);
                for (const double f : {0.1, 0.25, 0.5, 0.75, 0.9})
                    levels.push_back(from + (to - from) * f);
                levels.push_back(from + way * e);
                levels.push_back(to - way * e);
                if (std::min(from, to) < -e && std::max(from, to) > e) {
                    levels.push_back(e);
                    levels.push_back(-e);
                }
            }
            for (const auto &[id, named] : m_bodies) {
                Q_UNUSED(named)
                // Hidden, or outside the active component (owner, 2026-11-19): never cut or joined.
                if (m_hidden.count(QStringLiteral("b%1").arg(id)) || !bodyInActive(id))
                    continue;
                std::shared_ptr<const MeshRays> &body = rays[id];
                if (!body)
                    body = raysFor(this, id, bodyMesh(id));
                bool in = false, against = false;
                for (const omamake::Point2 &p : spots) {
                    const QVector3D flat = o + x * float(p.x) + y * float(p.y);
                    for (const double f : {0.02, 0.25, 0.5, 0.75, 0.98})
                        in = in || body->inside(along(flat, from + (to - from) * f));
                    if (in)
                        break;
                    against = against || body->inside(along(flat, behind));
                }
                // A body beside the extrude, against its walls (joinAll steps): the shaft in its hole, the block beside
                // a block. 0.02 mm out from the profile's sides, as far as the check behind its start looks.
                if (!in && !against && job.joinAll && !job.revolve)
                    for (const omamake::Point2 &p : sides[i]) {
                        const QVector3D flat = o + x * float(p.x) + y * float(p.y);
                        for (const double t : levels)
                            against = against || body->inside(along(flat, t));
                        if (against)
                            break;
                    }
                if (in)
                    hit.insert(id);
                else if (against)
                    touch.insert(id);
            }
        }
        s.hits.assign(hit.begin(), hit.end());
        s.touches.assign(touch.begin(), touch.end());
        // joinAll: the other bodies whose box meets the side's (0.01 mm slack): Join asks the engine whether each
        // really touches or crosses the new solid (a shaft the spots slipped past).
        s.nearby.clear();
        if (job.joinAll && !job.revolve && lo[0] <= hi[0])
            for (const auto &[id, named] : m_bodies) {
                Q_UNUSED(named)
                if (hit.count(id) || touch.count(id) || m_hidden.count(QStringLiteral("b%1").arg(id)) || !bodyInActive(id))
                    continue;
                const omamake::Mesh &m = bodyMesh(id);
                bool apart = m.positions.size() < 3;
                for (int k = 0; k < 3 && !apart; ++k) {
                    float a = INFINITY, b = -INFINITY;
                    for (std::size_t j = std::size_t(k); j < m.positions.size(); j += 3) {
                        a = std::min(a, m.positions[j]);
                        b = std::max(b, m.positions[j]);
                    }
                    apart = a > hi[k] + 0.01f || b < lo[k] - 0.01f;
                }
                if (!apart)
                    s.nearby.push_back(id);
            }
        s.resolved = s.op != QLatin1String("auto") ? s.op
                   : !hit.empty() ? QStringLiteral("cut")
                   : !touch.empty() ? QStringLiteral("join") : QStringLiteral("new");
    }
}

QVariantMap Document::extrudePlan(const QVariantMap &spec) {
    ExtrudeJob job;
    QString why;
    if (!readExtrude(spec, job, why))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    planExtrude(job);
    auto list = [&](const std::vector<int> &ids) {
        QVariantList out;
        for (const int id : ids)
            out << QVariantMap{{QStringLiteral("body"), id}, {QStringLiteral("name"), m_bodies.at(id).name}};
        return out;
    };
    QVariantList sides;
    for (const ExtrudeSide &s : job.sides)
        sides << QVariantMap{{QStringLiteral("op"), s.resolved}, {QStringLiteral("auto"), s.op == QLatin1String("auto")},
                             {QStringLiteral("hits"), list(s.hits)}, {QStringLiteral("touches"), list(s.touches)}};
    return {{QStringLiteral("ok"), true}, {QStringLiteral("sides"), sides}};
}

// The slow half of an extrude: the solid work only (the engine and the bodies' names, nothing else of
// the document), so it can run off the main thread. Results are applied by applyExtrude.
// Fuzzy profile (owner, 2026-11-06; automatic since 2026-11-07, no longer a tick box). A model whose own faces
// don't quite meet (one converted from a mesh: neighbours up to 0.05 mm apart) can't always be cut exactly:
// where the tool crosses two faces that should share an edge, the two crossings miss each other and nothing
// closes. Every extrude is first worked out exactly; only if a cut, join or intersect couldn't be built is the
// whole extrude worked out again (computeExtrudeTrying), each Boolean then still tried exactly first and only
// on failing taken again with points this close (mm) taken as one (0.00004 in). The result must still pass
// every check (sound solid, no looser than what went in). Exact models never get here.
static constexpr double kFuzzyProfile = 0.001;
// GB-093 (owner, 2026-11-17): how far a cut's profile step lying on a wall of a body it cuts is moved off that
// wall into the empty side (heavy engine's clearWalls), so the tool's wall and the body's never coincide.
static constexpr double kWallClearance = 0.01;   // mm
// GB-089: the most Extrude's automatic second try with Fuzzy profile may take (owner, 2026-11-16: about 60 s), then it
// is stopped and everything put back. OMAMAKE_FUZZY_SECONDS changes it (tests).
static constexpr double kFuzzySeconds = 60;
static double fuzzySeconds() {
    bool ok = false;
    const double env = qEnvironmentVariable("OMAMAKE_FUZZY_SECONDS").toDouble(&ok);
    return ok && env > 0 ? env : kFuzzySeconds;
}

Document::ExtrudeResult Document::computeExtrude(const ExtrudeJob &job) const {
    ExtrudeResult out;
    std::map<int, QString> was;                  // each body's name as it was
    for (const auto &[id, named] : m_bodies)
        was[id] = named.name;
    std::map<int, omamake::BodyId> current;      // body as it was -> the solid it is now
    std::map<int, int> into;                     // a body joined into another (joinAll) -> that body
    auto home = [&](int id) { while (into.count(id)) id = into[id]; return id; };
    auto currentOf = [&](int id) { id = home(id); return current.count(id) ? current[id] : omamake::BodyId(id); };
    auto replace = [&](int original, omamake::BodyId result) {
        original = home(original);
        if (current.count(original))
            m_engine->release(current[original]);   // an in-between result
        current[original] = result;
    };
    // This extrude, top to bottom, for a failure's log file (owner, 2026-11-06): each step, after what the
    // engine itself did for it.
    QElapsedTimer clock;
    clock.start();
    m_engine->takeTrace();   // anything from before this extrude isn't part of it
    auto step = [&](const QString &what) {
        const QString engine = QString::fromStdString(m_engine->takeTrace()).trimmed();
        if (!engine.isEmpty())
            for (const QString &line : engine.split(QLatin1Char('\n')))
                out.trace << QStringLiteral("      ") + line;
        out.trace << QStringLiteral("[%1 s] %2").arg(clock.elapsed() / 1000.0, 0, 'f', 2).arg(what);
        qInfo().noquote() << QStringLiteral("extrude: [%1 s] %2").arg(clock.elapsed() / 1000.0, 0, 'f', 2).arg(what.left(160));
    };
    auto described = [&](omamake::BodyId body) {
        std::string report;
        const bool sound = m_engine->inspect(body, report);
        for (const QString &line : QString::fromStdString(report).trimmed().split(QLatin1Char('\n')))
            out.trace << QStringLiteral("      ") + line;
        return sound;
    };
    auto xyz = [](const double *p) { return QStringLiteral("(%1, %2, %3)").arg(p[0], 0, 'f', 6).arg(p[1], 0, 'f', 6).arg(p[2], 0, 'f', 6); };
    auto ids = [&](const std::vector<int> &list) {
        QStringList named;
        for (const int id : list)
            named << QStringLiteral("%1 (body %2)").arg(was.count(id) ? was[id] : QStringLiteral("?")).arg(id);
        return named.isEmpty() ? QStringLiteral("none") : named.join(QStringLiteral(", "));
    };
    step(QStringLiteral("extrude: %1 area(s), %2 side(s)").arg(job.places.size()).arg(job.sides.size()));
    if (job.revolve)
        step(QStringLiteral("revolve: about the axis through %1 along %2; outer radius %3 mm; spans below are degrees")
                 .arg(xyz(job.axisPoint), xyz(job.axisDir)).arg(job.outer, 0, 'f', 6));
    step(job.fuzzy ? QStringLiteral("Fuzzy profile: on (if a body's cut, join or intersect can't be built exactly, tried again with points %1 mm apart taken as one)").arg(kFuzzyProfile)
                   : QStringLiteral("Fuzzy profile: off"));
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &pl = job.places[i];
        const omamake::Profile &pr = job.profiles[i];
        QStringList loops;
        for (const auto &loop : pr.loops)
            loops << QString::number(loop.size());
        int arcs = 0;
        for (const auto &loop : pr.centres)
            for (const omamake::Point2 &c : loop)
                arcs += !std::isnan(c.x);
        out.trace << QStringLiteral("  area %1: origin %2, x %3, y %4; %5 loop(s) of %6 point(s), %7 arc step(s), %8 exact curve(s)%9")
                         .arg(i).arg(xyz(pl.origin), xyz(pl.x), xyz(pl.y)).arg(pr.loops.size()).arg(loops.join(QLatin1Char('/'))).arg(arcs).arg(pr.curves.size())
                         .arg(job.faces[i].second >= 0 ? QStringLiteral("; a face of body %1 (face %2)").arg(job.faces[i].first).arg(job.faces[i].second) : QString());
    }
    for (std::size_t si = 0; si < job.sides.size(); ++si) {
        const ExtrudeSide &s = job.sides[si];
        QStringList spans;
        for (std::size_t i = 0; i < s.from.size(); ++i)
            spans << QStringLiteral("%1 to %2 mm").arg(s.from[i], 0, 'f', 6).arg(s.to[i], 0, 'f', 6);
        out.trace << QStringLiteral("  side %1: %2 (asked %3), taper %4 deg; per area %5; reaches %6; touches %7; cutting off for %8")
                         .arg(si).arg(s.resolved, s.op).arg(s.taper).arg(spans.join(QStringLiteral(", ")), ids(s.hits), ids(s.touches),
                                                                       ids(std::vector<int>(s.skip.begin(), s.skip.end())));
    }
    std::vector<std::pair<QString, omamake::BodyId>> spent;   // tools: kept to the end, so a failure's log can describe them
    std::set<int> reached;                                     // bodies an operation was tried on
    // One body's cut or join by every area of a side at once. An area that is a face of this very body
    // is moved itself (its neighbours carried on along their own surfaces, as a local face move does:
    // no second shape, so no line where they'd meet; owner, 2026-11-05: "taking what is already there
    // and pulling it out"). Every other area goes into one boolean, as OpenCascade takes a list of
    // tools: one pass and one check, however many areas a profile makes. The result is checked
    // by the engine (what the boolean itself says it changed, and a valid solid). 0 when it couldn't be
    // done; the body then stays as it was.
    auto applyAll = [&](const ExtrudeSide &s, int id, const std::vector<omamake::BodyId> &tools,
                        const std::vector<std::size_t> &areas, omamake::Combine how) -> omamake::BodyId {
        omamake::BodyId now = currentOf(id);
        const omamake::BodyId start = now;
        std::vector<omamake::BodyId> rest;
        std::vector<std::size_t> restAreas;
        for (std::size_t k = 0; k < tools.size(); ++k) {
            const std::size_t area = areas[k];
            // Face numbers are the body's as it was: only while nothing else has changed it.
            if (!job.revolve && now == omamake::BodyId(id) && job.faces[area].first == id && job.faces[area].second >= 0
                && std::abs(s.taper) < 1e-9 && std::abs(s.from[area]) < 1e-9) {
                std::string why;
                if (const omamake::BodyId moved = m_engine->pushFace(now, job.faces[area].second, job.places[area], s.to[area], why)) {
                    qInfo().noquote() << QStringLiteral("extrude: %1's face %2 moved %3 mm, no second shape")
                                             .arg(was[id]).arg(job.faces[area].second).arg(s.to[area], 0, 'f', 4);
                    now = moved;
                    continue;
                }
                qInfo().noquote() << QStringLiteral("extrude: %1's face couldn't be moved (%2); %3 as a separate shape instead")
                                         .arg(was[id], QString::fromStdString(why), QLatin1String(how == omamake::Combine::Cut ? "cut" : "joined"));
                out.notes << QStringLiteral("The face couldn't be moved itself (%1), so it was %2 as a separate shape.")
                                 .arg(QString::fromStdString(why), QLatin1String(how == omamake::Combine::Cut ? "cut" : "joined"));
            }
            rest.push_back(tools[k]);
            restAreas.push_back(area);
        }
        if (rest.empty())
            return now;
        const omamake::BodyId r = m_engine->combine(now, rest, how, job.fuzzy ? kFuzzyProfile : 0);
        if (now != start)
            m_engine->release(now);                 // the face moved first, an in-between result
        return r;
    };

    // joinAll, Join picked with nothing found by the spots: any nearby body the new solid really touches.
    auto touchesNearby = [&](const ExtrudeSide &s, const std::vector<omamake::BodyId> &tools) {
        if (!job.joinAll)
            return false;
        for (const int id : s.nearby)
            if (!s.skip.count(id))
                for (const omamake::BodyId t : tools)
                    if (m_engine->gap(currentOf(id), t, 1e-3) < 1e-6)
                        return true;
        return false;
    };
    for (std::size_t si = 0; si < job.sides.size(); ++si) {
        const ExtrudeSide &s = job.sides[si];
        std::vector<std::size_t> areas;
        QStringList problems;
        // GB-093: a cut's profile steps lying on a wall of any body it cuts are moved 0.01 mm off it, into the empty
        // side, against every body it reaches (not only the one the profile came from). Cuts only: the strip moved
        // across is empty, so what is cut away is the same; a join or a new body would gain it, so they stay exact.
        // A taper's walls lean, and a body's own face pushed as it is (extrudeFace) has no profile: both stay exact.
        ExtrudeJob cleared;
        const ExtrudeJob *use = &job;
        // GB-098: a revolve's walls turn about its axis, not straight pushes, so (as a taper's) they stay exact.
        if (s.resolved == QLatin1String("cut") && job.revolve)
            step(QStringLiteral("side %1: wall clearance: not used for a revolve (its walls turn about the axis)").arg(si));
        if (s.resolved == QLatin1String("cut") && std::abs(s.taper) < 1e-9 && !job.revolve) {
            std::vector<omamake::BodyId> targets;
            for (const int id : s.hits)
                if (!s.skip.count(id))
                    targets.push_back(currentOf(id));
            if (!targets.empty()) {
                cleared = job;
                QStringList said;
                // A face is pushed as it is by the Heavy engine (extrudeFace: no profile to move); the Lite engine has
                // no such push and builds it from the face's outline (faceProfile), so there it is cleared as well.
                const bool facesPushed = m_engine->name().rfind("Lite", 0) != 0;
                for (std::size_t i = 0; i < cleared.places.size(); ++i) {
                    if ((facesPushed && job.faces[i].first && job.faces[i].second >= 0) || std::abs(s.to[i] - s.from[i]) < 1e-9)
                        continue;
                    const std::string r = m_engine->clearWalls(cleared.profiles[i], cleared.places[i], s.from[i], s.to[i], targets, kWallClearance);
                    if (!r.empty())
                        said << QStringLiteral("area %1: %2").arg(i).arg(QString::fromStdString(r));
                }
                if (!said.isEmpty()) {
                    use = &cleared;
                    step(QStringLiteral("side %1: wall clearance: %2").arg(si).arg(said.join(QStringLiteral("; "))));
                }
            }
        }
        std::vector<omamake::BodyId> tools = extrudeTools(*use, int(si), &areas, &problems);
        if (use != &job && !problems.isEmpty()) {
            // A moved profile that couldn't be built: the exact one, as before.
            for (const omamake::BodyId t : tools)
                m_engine->release(t);
            tools.clear();
            areas.clear();
            problems.clear();
            step(QStringLiteral("side %1: the cleared profile couldn't be built; the exact one used").arg(si));
            tools = extrudeTools(job, int(si), &areas, &problems);
        }
        {
            QStringList made;
            for (std::size_t k = 0; k < tools.size(); ++k)
                made << QStringLiteral("solid %1 from area %2").arg(tools[k]).arg(k < areas.size() ? int(areas[k]) : -1);
            step(QStringLiteral("side %1: %2 tool(s) made: %3%4").arg(si).arg(tools.size()).arg(made.join(QStringLiteral(", ")))
                     .arg(problems.isEmpty() ? QString() : QStringLiteral("; problems: ") + problems.join(QStringLiteral("; "))));
        }
        if (tools.empty() && !problems.isEmpty())
            out.failed = true;
        if (!problems.isEmpty())
            out.notes << (tools.empty() ? QStringLiteral("The extrude couldn't be made: %1.") : QStringLiteral("Part of the profile couldn't be extruded: %1."))
                             .arg(problems.join(QStringLiteral("; ")));
        if (tools.empty())
            continue;
        const QString op = s.resolved;
        // A body whose boolean couldn't be built stays as it was, and the note says so.
        // The engine's reason goes with it, said plainly as Fusion does.
        QStringList failed, reasons;
        auto failedOn = [&](int id) {
            out.failed = true;
            out.booleanFailed = true;
            reached.insert(id);
            step(QStringLiteral("side %1: %2 on %3 (body %4) couldn't be built: %5").arg(si).arg(s.resolved, was[id]).arg(id)
                     .arg(QString::fromStdString(m_engine->whyNot())));
            failed << was[id];
            const QString why = QString::fromStdString(m_engine->whyNot());
            if (!why.isEmpty() && !reasons.contains(why))
                reasons << why;
        };
        auto sayFailed = [&](const char *what) {
            if (failed.isEmpty())
                return;
            const QString because = reasons.isEmpty() ? QString() : QStringLiteral(": %1").arg(reasons.join(QStringLiteral("; ")));
            out.notes << QStringLiteral("The %1 couldn't be built on %2%3. It was left as it was.")
                             .arg(QLatin1String(what), failed.join(QStringLiteral(", ")), because);
        };
        if (op == QLatin1String("cut")) {
            QStringList names;
            bool any = false;
            // Cuts that only graze a body (owner, 2026-12-01: "the facets technically wouldn't intersect at all but the
            // true curve would"): the quick look-up (planExtrude: points of the profile inside the drawn mesh) misses a
            // cut that meets a body only along its edge, or only where the true curve lies outside the facets. Every
            // other body the tools' box meets is asked of the engine itself: cut, and reached when anything came away.
            std::vector<int> hits = s.hits;
            {
                float lo[3] = {INFINITY, INFINITY, INFINITY}, hi[3] = {-INFINITY, -INFINITY, -INFINITY};
                for (const omamake::BodyId t : tools) {
                    const omamake::Mesh m = m_engine->mesh(t);
                    for (int k = 0; k < 3; ++k)
                        lo[k] = std::min(lo[k], m.min[k]), hi[k] = std::max(hi[k], m.max[k]);
                }
                for (const auto &[id, named] : m_bodies) {
                    Q_UNUSED(named)
                    if (std::find(hits.begin(), hits.end(), id) != hits.end() || s.skip.count(id)
                        || m_hidden.count(QStringLiteral("b%1").arg(id)) || !bodyInActive(id) || home(id) != id)
                        continue;
                    const omamake::Mesh &b = bodyMesh(id);
                    bool meets = !b.positions.empty();
                    for (int k = 0; k < 3 && meets; ++k)
                        meets = b.min[k] <= hi[k] + 0.01f && b.max[k] >= lo[k] - 0.01f;
                    if (!meets)
                        continue;
                    // What the tools and the body share, by the engine (a mesh engine works it out on the true curves).
                    const omamake::BodyId both = m_engine->combine(currentOf(id), tools, omamake::Combine::Intersect, job.fuzzy ? kFuzzyProfile : 0);
                    if (!both)
                        continue;
                    const double shared = m_engine->volume(both);
                    m_engine->release(both);
                    if (shared > 1e-9) {
                        step(QStringLiteral("side %1: %2 (body %3) only grazed: %4 mm3 of it inside the cut, by the engine")
                                 .arg(si).arg(was[id]).arg(id).arg(shared, 0, 'g', 6));
                        hits.push_back(id);
                    }
                }
            }
            for (const int id : hits) {
                if (s.skip.count(id))
                    continue;
                const omamake::BodyId cut = applyAll(s, id, tools, areas, omamake::Combine::Cut);
                if (cut) {
                    reached.insert(id);
                    step(QStringLiteral("side %1: cut %2 (body %3): done, now solid %4").arg(si).arg(was[id]).arg(id).arg(cut));
                    replace(id, cut);
                    any = true;
                } else {
                    failedOn(id);
                }
                names << was[id];
            }
            sayFailed("cut");
            if (!any && !hits.empty() && failed.isEmpty())
                out.notes << QStringLiteral("Every body it reaches has cutting switched off.");
            else if (hits.empty())
                out.notes << QStringLiteral("Nothing to cut there.");
            out.summary << QStringLiteral("cut %1").arg(names.join(QStringLiteral(", ")));
            for (std::size_t k = 0; k < tools.size(); ++k)
                spent.push_back({QStringLiteral("side %1, tool %2 (area %3)").arg(si).arg(k).arg(k < areas.size() ? int(areas[k]) : -1), tools[k]});
            continue;
        }
        // Intersect (Fusion's): of each body it reaches, only what lies inside the extrude stays.
        if (op == QLatin1String("intersect")) {
            omamake::BodyId whole = tools.front();
            for (std::size_t k = 1; k < tools.size(); ++k) {
                const omamake::BodyId fused = m_engine->combine(whole, tools[k], omamake::Combine::Join);
                if (!fused)
                    continue;
                if (whole != tools.front())
                    m_engine->release(whole);
                whole = fused;
            }
            QStringList names;
            for (const int id : s.hits) {
                if (s.skip.count(id))
                    continue;
                const omamake::BodyId kept = m_engine->combine(currentOf(id), whole, omamake::Combine::Intersect, job.fuzzy ? kFuzzyProfile : 0);
                if (kept) {
                    reached.insert(id);
                    step(QStringLiteral("side %1: intersect %2 (body %3): done, now solid %4").arg(si).arg(was[id]).arg(id).arg(kept));
                    replace(id, kept);
                    names << was[id];
                } else {
                    failedOn(id);
                }
            }
            sayFailed("intersect");
            if (names.isEmpty() && failed.isEmpty())
                out.notes << QStringLiteral("Nothing to intersect there.");
            out.summary << QStringLiteral("intersect %1").arg(names.join(QStringLiteral(", ")));
            if (whole != tools.front())
                m_engine->release(whole);
            for (std::size_t k = 0; k < tools.size(); ++k)
                spent.push_back({QStringLiteral("side %1, tool %2 (area %3)").arg(si).arg(k).arg(k < areas.size() ? int(areas[k]) : -1), tools[k]});
            continue;
        }
        if (op == QLatin1String("join") && (!s.touches.empty() || !s.hits.empty() || touchesNearby(s, tools))) {
            // joinAll: every body it touches or reaches, each once (one already joined into another counts as that one)
            std::vector<int> targets;
            for (const std::vector<int> *list : {&s.touches, &s.hits})
                for (const int id : *list)
                    if (std::find(targets.begin(), targets.end(), home(id)) == targets.end())
                        targets.push_back(home(id));
            if (!job.joinAll)
                targets.resize(1);
            else
                for (const int id : s.nearby) {
                    if (s.skip.count(id) || std::find(targets.begin(), targets.end(), home(id)) != targets.end())
                        continue;
                    for (const omamake::BodyId t : tools)
                        if (m_engine->gap(currentOf(id), t, 1e-3) < 1e-6) {
                            step(QStringLiteral("side %1: %2 (body %3) touches it too (its box met the extrude's)").arg(si).arg(was[id]).arg(id));
                            targets.push_back(home(id));
                            break;
                        }
                }
            const int target = targets.front();
            if (const omamake::BodyId fused = applyAll(s, target, tools, areas, omamake::Combine::Join)) {
                reached.insert(target);
                step(QStringLiteral("side %1: join to %2 (body %3): done, now solid %4").arg(si).arg(was[target]).arg(target).arg(fused));
                replace(target, fused);
                if (targets.size() > 1) {
                    // The others joined in too, in one Boolean, and gone as bodies of their own (owner, 2026-11-21:
                    // "if it's a selection of 21 bodies it should join the new body with all of those").
                    std::vector<omamake::BodyId> others;
                    for (std::size_t k = 1; k < targets.size(); ++k)
                        others.push_back(currentOf(targets[k]));
                    if (const omamake::BodyId all = m_engine->combine(fused, others, omamake::Combine::Join, job.fuzzy ? kFuzzyProfile : 0)) {
                        step(QStringLiteral("side %1: and %2 more bodies joined in: done, now solid %3").arg(si).arg(others.size()).arg(all));
                        replace(target, all);
                        for (std::size_t k = 1; k < targets.size(); ++k) {
                            const int t = targets[k];
                            reached.insert(t);
                            if (current.count(t)) {      // an in-between result of this extrude's: let go
                                spent.push_back({QStringLiteral("side %1, %2 before it was joined in").arg(si).arg(was[t]), current[t]});
                                current.erase(t);
                            }
                            into[t] = target;
                            out.absorbed.push_back({t, target});
                        }
                    } else {
                        failedOn(targets[1]);
                        out.notes << QStringLiteral("It was joined to %1, but the other bodies it touches couldn't be joined in.").arg(was[target]);
                    }
                }
            } else
                failedOn(target);
            sayFailed("join");
            for (std::size_t k = 0; k < tools.size(); ++k)
                spent.push_back({QStringLiteral("side %1, tool %2 (area %3)").arg(si).arg(k).arg(k < areas.size() ? int(areas[k]) : -1), tools[k]});
            if (!job.joinAll && s.touches.size() + s.hits.size() > 1)
                out.notes << QStringLiteral("It touches more than one body; it was joined to %1 only.").arg(was[target]);
            out.summary << (targets.size() > 1 && !out.absorbed.empty() ? QStringLiteral("join %1 and %2 more").arg(was[target]).arg(targets.size() - 1)
                                                                       : QStringLiteral("join %1").arg(was[target]));
            continue;
        }
        if (op == QLatin1String("join"))
            out.notes << QStringLiteral("Nothing to join to, so it became a new body.");

        // New body / new component: areas that touch each other make one body.
        std::vector<omamake::BodyId> groups;
        std::unordered_set<omamake::BodyId> fusedOnes;   // made by a join: its faces already merged
        // All the tools in one Boolean: the areas that touch come out as one solid, the rest apart. Asking
        // every pair how far apart they are first measured each face against every other: minutes for
        // tools of a few hundred curved faces (2026-11-12), for what the Boolean finds anyway.
        // Only tools whose areas' boxes on the sketch touch can touch (a taper widens a box by how far its
        // sides lean out): each such cluster is one Boolean, and an area touching no other is a body as it
        // is, with no Boolean at all (16 areas of a projected face, none touching: 3 s of fusing for nothing).
        std::vector<omamake::BodyId> leftover;
        if (tools.size() > 1 && areas.size() == tools.size()) {
            std::vector<std::array<double, 4>> box;
            for (std::size_t k = 0; k < tools.size(); ++k) {
                const std::size_t a = areas[k];
                const double lean = std::max(std::abs(s.from[a]), std::abs(s.to[a]))
                                    * std::tan(std::min(std::abs(s.taper), 89.0) * M_PI / 180) + 1e-3;
                std::array<double, 4> b{INFINITY, INFINITY, -INFINITY, -INFINITY};
                for (const auto &p : job.profiles[a].loops.front()) {
                    b[0] = std::min(b[0], p.x); b[1] = std::min(b[1], p.y);
                    b[2] = std::max(b[2], p.x); b[3] = std::max(b[3], p.y);
                }
                box.push_back({b[0] - lean, b[1] - lean, b[2] + lean, b[3] + lean});
            }
            std::vector<int> root(tools.size());
            for (std::size_t k = 0; k < root.size(); ++k)
                root[k] = int(k);
            const auto top = [&](int k) { while (root[std::size_t(k)] != k) k = root[std::size_t(k)] = root[std::size_t(root[std::size_t(k)])]; return k; };
            for (std::size_t i = 0; i < box.size(); ++i)
                for (std::size_t j = i + 1; j < box.size(); ++j)
                    if (box[i][0] <= box[j][2] && box[j][0] <= box[i][2] && box[i][1] <= box[j][3] && box[j][1] <= box[i][3])
                        root[std::size_t(top(int(j)))] = top(int(i));
            std::map<int, std::vector<omamake::BodyId>> clusters;
            for (std::size_t k = 0; k < tools.size(); ++k)
                clusters[top(int(k))].push_back(tools[k]);
            for (const auto &[first, cluster] : clusters) {
                Q_UNUSED(first)
                if (cluster.size() == 1) {
                    groups.push_back(cluster.front());
                    continue;
                }
                const omamake::BodyId all = m_engine->combine(cluster.front(), std::vector<omamake::BodyId>(cluster.begin() + 1, cluster.end()),
                                                              omamake::Combine::Join);
                if (!all) {
                    leftover.insert(leftover.end(), cluster.begin(), cluster.end());
                    continue;
                }
                std::vector<omamake::BodyId> parts = m_engine->pieces(all);
                if (parts.empty())
                    parts.push_back(all);
                else
                    m_engine->release(all);
                for (const omamake::BodyId t : cluster)
                    m_engine->release(t);
                fusedOnes.insert(parts.begin(), parts.end());
                groups.insert(groups.end(), parts.begin(), parts.end());
            }
        } else {
            leftover = tools;
        }
        for (const omamake::BodyId t : leftover) {
            bool merged = false;
            for (omamake::BodyId &g : groups) {
                if (m_engine->gap(g, t, 1e-3) < 1e-6) {
                    const omamake::BodyId fused = m_engine->combine(g, t, omamake::Combine::Join);
                    if (fused) {
                        m_engine->release(g);
                        m_engine->release(t);
                        g = fused;
                        fusedOnes.insert(fused);
                        merged = true;
                        break;
                    }
                }
            }
            if (!merged)
                groups.push_back(t);
        }
        // Faces in one surface made one, as a join's or cut's result already is (owner, 2026-11-06): a sketch
        // circle's side otherwise comes out in two halves with a line down it.
        for (omamake::BodyId &g : groups) {
            if (fusedOnes.count(g))
                continue;
            if (const omamake::BodyId tidy = m_engine->merged(g)) {
                m_engine->release(g);
                g = tidy;
            }
        }
        step(QStringLiteral("side %1: %2 new solid(s) from %3 tool(s)").arg(si).arg(groups.size()).arg(tools.size()));
        out.made.push_back({op == QLatin1String("component"), groups});
        out.summary << (op == QLatin1String("component") ? QStringLiteral("new component") : QStringLiteral("new body"));
    }
    // The whole extrude checked once it's done (owner, 2026-11-06): every body it changed or made must be a
    // sound solid (one closed shell per solid, no face left inside the material, OpenCascade's own check, no
    // edge with a face on one side only). If any isn't, or any body's operation couldn't be built, all of it
    // is put back as it was, and the log says why, top to bottom.
    for (const auto &[original, now] : current) {
        step(QStringLiteral("check: %1 (body %2) as it came out, solid %3").arg(was[original]).arg(original).arg(now));
        if (!described(now)) {
            out.failed = true;
            out.notes << QStringLiteral("%1 wouldn't be a sound solid after it.").arg(was[original]);
        }
    }
    for (const auto &[component, groups] : out.made)
        for (const omamake::BodyId g : groups) {
            step(QStringLiteral("check: new solid %1").arg(g));
            if (!described(g)) {
                out.failed = true;
                out.notes << QStringLiteral("The new body wouldn't be a sound solid.");
            }
        }
    if (out.failed) {
        for (const int id : reached) {
            step(QStringLiteral("as it went in: %1 (body %2)").arg(was[id]).arg(id));
            described(omamake::BodyId(id));
        }
        for (const auto &[label, tool] : spent) {
            step(QStringLiteral("as it went in: %1, solid %2").arg(label).arg(tool));
            described(tool);
        }
        for (const auto &[original, now] : current)
            m_engine->release(now);
        current.clear();
        for (const auto &[component, groups] : out.made)
            for (const omamake::BodyId g : groups)
                m_engine->release(g);
        out.made.clear();
        step(QStringLiteral("not sound or not built: everything put back as it was"));
    } else {
        step(QStringLiteral("done, every body sound"));
        if (job.fuzzy)
            for (const int id : reached)
                out.modelLoose = std::max(out.modelLoose, m_engine->looseness(omamake::BodyId(id)));
        // Pieces left apart (owner, 2026-11-06, as Fusion): where a body came out as separate solids, the
        // biggest stays that body and each other one becomes a body of its own in the active component.
        std::vector<omamake::BodyId> apart;
        for (auto &[original, now] : current) {
            const std::vector<omamake::BodyId> split = m_engine->pieces(now);
            if (split.empty())
                continue;
            step(QStringLiteral("%1 (body %2) is %3 separate pieces: the biggest stays it, the rest are new bodies")
                     .arg(was[original]).arg(original).arg(split.size()));
            m_engine->release(now);
            now = split.front();
            apart.insert(apart.end(), split.begin() + 1, split.end());
        }
        for (auto &[component, groups] : out.made) {
            std::vector<omamake::BodyId> each;
            for (const omamake::BodyId g : groups) {
                const std::vector<omamake::BodyId> split = m_engine->pieces(g);
                if (split.empty()) {
                    each.push_back(g);
                    continue;
                }
                step(QStringLiteral("new solid %1 is %2 separate pieces: each a body of its own").arg(g).arg(split.size()));
                m_engine->release(g);
                each.insert(each.end(), split.begin(), split.end());
            }
            groups = std::move(each);
        }
        if (!apart.empty())
            out.made.push_back({false, apart});
    }
    for (const auto &[label, tool] : spent)
        m_engine->release(tool);
    const qint64 checked = clock.elapsed();
    // The triangles to draw, made here too: a cut thread takes a second or two to mesh.
    for (const auto &[original, now] : current) {
        out.swaps.push_back({original, int(now)});
        out.meshes[int(now)] = m_engine->mesh(now);
    }
    for (const auto &[component, groups] : out.made)
        for (const omamake::BodyId g : groups)
            out.meshes[int(g)] = m_engine->mesh(g);
    qInfo().noquote() << QStringLiteral("extrude: %1 s worked out and checked, %2 s meshed")
                             .arg(checked / 1000.0, 0, 'f', 2).arg((clock.elapsed() - checked) / 1000.0, 0, 'f', 2);
    return out;
}

Document::ExtrudeResult Document::computeExtrudeTrying(ExtrudeJob job) const {
    job.fuzzy = false;
    ExtrudeResult exact = computeExtrude(job);
    if (omamake::memoryStopRequested()) {   // GB-089
        exact.stopped = QStringLiteral("memory");
        exact.failed = true;
    }
    // Fuzzy profile only changes how a cut, join or intersect is built: any other failure would come out the same.
    if (!exact.failed || !exact.booleanFailed)
        return exact;
    if (exact.stopped == QLatin1String("memory") || omamake::memoryStopRequested())
        return exact;                 // GB-089: the memory guard stopped it; no second try
    qInfo().noquote() << QStringLiteral("extrude: couldn't be built exactly; trying again with Fuzzy profile (%1 mm, at most %2 s)").arg(kFuzzyProfile).arg(fuzzySeconds());
    job.fuzzy = true;
    // GB-089: the second try has a time limit (owner, 2026-11-16: it once ran 5 minutes, took 6.2 GB and the system
    // killed the session). Past it, OpenCascade's Boolean is told to stop (heavyengine.cpp BreakCheck), the extrude
    // puts everything back, and applyExtrude says so plainly.
    QElapsedTimer fuzzyClock;
    fuzzyClock.start();
    ExtrudeResult fuzzy;
    {
        const omamake::StopScope limit(fuzzySeconds());
        fuzzy = computeExtrude(job);
        if (omamake::memoryStopRequested())
            fuzzy.stopped = QStringLiteral("memory");
        else if (limit.timedOut())
            fuzzy.stopped = QStringLiteral("time");
    }
    fuzzy.stoppedAfter = fuzzyClock.elapsed() / 1000.0;
    if (!fuzzy.stopped.isEmpty()) {
        fuzzy.failed = true;
        qInfo().noquote() << QStringLiteral("extrude: the Fuzzy profile try was stopped (%1) after %2 s; everything put back")
                                 .arg(fuzzy.stopped).arg(fuzzy.stoppedAfter, 0, 'f', 1);
    }
    fuzzy.fuzzyTried = true;
    QStringList trace;
    trace << QStringLiteral("first try, exact:") << exact.trace << QString()
          << QStringLiteral("second try, automatic, with Fuzzy profile (a cut, join or intersect that can't be built exactly is "
                            "tried again with points %1 mm apart taken as one):").arg(kFuzzyProfile)
          << fuzzy.trace;
    fuzzy.trace = trace;
    return fuzzy;
}

// A failed extrude's log (owner, 2026-11-06): one file per failure in the source folder's logs/ (dev
// builds only; gitignored), with what was asked, every step it took with what the engine did for each,
// and each body and tool described as it went in and as it came out. Its path, or "" if not written.
QString Document::writeExtrudeLog(const ExtrudeResult &r, const QVariantMap &spec, const QString &said) const {
#ifdef OMAMAKE_SOURCE_DIR
    const QString folder = QStringLiteral(OMAMAKE_SOURCE_DIR "/logs");
    if (!QDir().mkpath(folder))
        return {};
    const QDateTime now = QDateTime::currentDateTime();
    QString path = QStringLiteral("%1/extrude-failed-%2.log").arg(folder, now.toString(QStringLiteral("yyyy-MM-dd_HH-mm-ss")));
    for (int n = 2; QFileInfo::exists(path); ++n)
        path = QStringLiteral("%1/extrude-failed-%2-%3.log").arg(folder, now.toString(QStringLiteral("yyyy-MM-dd_HH-mm-ss"))).arg(n);
    QFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text))
        return {};
    QStringList text;
    text << QStringLiteral("OmaMake extrude that failed, %1").arg(now.toString(Qt::ISODateWithMs))
         << QStringLiteral("file: %1").arg(m_filePath.isEmpty() ? QStringLiteral("(not saved yet)") : m_filePath)
         << QStringLiteral("engine: %1").arg(QString::fromStdString(m_engine->name()))
         << QStringLiteral("told the person: %1").arg(said)
         << QString()
         << QStringLiteral("asked for (the extrude's settings):")
         << QString::fromUtf8(QJsonDocument(QJsonObject::fromVariantMap(spec)).toJson(QJsonDocument::Indented)).trimmed()
         << QString()
         << QStringLiteral("what was done, top to bottom (times from the start; engine lines indented above the step they belong to):")
         << r.trace;
    file.write(text.join(QLatin1Char('\n')).toUtf8() + "\n");
    qInfo().noquote() << QStringLiteral("extrude: failed; log written to %1").arg(path);
    return path;
#else
    (void)r; (void)spec; (void)said;
    return {};
#endif
}

QVariantMap Document::applyExtrude(ExtrudeResult &&r, const QVariantMap &spec) {
    QJsonArray created, components;
    // The meshes first: swapping tells the window, which draws the new body at once, and meshing it
    // again here took seconds on the main thread for a tapered cut.
    for (auto &[id, mesh] : r.meshes)
        m_meshCache[id] = std::move(mesh);
    for (const auto &[original, now] : r.swaps)
        swapBody(original, omamake::BodyId(now));
    // Bodies joined into another (joinAll): out of the Browser, their solids kept for Ctrl+Z (as a swap's old solid
    // is, the pair (body, 0) in m_extrudeKeep); what they were called and where, in the step's record.
    QJsonArray absorbed;
    for (const auto &[id, target] : r.absorbed) {
        const auto named = m_bodies.find(id);
        if (named == m_bodies.end())
            continue;
        const QString key = QStringLiteral("b%1").arg(id);
        int at = 0;
        for (const Component &c : m_components)
            if (c.id == named->second.component)
                at = int(std::find(c.bodies.begin(), c.bodies.end(), id) - c.bodies.begin());
        absorbed.append(QJsonObject{{QStringLiteral("id"), id}, {QStringLiteral("into"), target}, {QStringLiteral("name"), named->second.name},
                                    {QStringLiteral("component"), named->second.component}, {QStringLiteral("at"), at},
                                    {QStringLiteral("hidden"), bool(m_hidden.count(key))}, {QStringLiteral("imported"), named->second.imported}});
        for (Component &c : m_components)
            c.bodies.erase(std::remove(c.bodies.begin(), c.bodies.end(), id), c.bodies.end());
        m_bodies.erase(named);
        m_hidden.erase(key);
        if (int(m_body) == id)
            m_body = m_bodies.empty() ? 0 : omamake::BodyId(m_bodies.rbegin()->first);
    }
    if (!absorbed.isEmpty())
        emit structureChanged();
    for (const auto &[component, groups] : r.made) {
        int into = m_active;
        if (component) {
            const int id = m_nextComponent++;
            Component c;
            c.id = id;
            c.parent = m_active;
            c.name = QStringLiteral("Component%1:1").arg(id);
            this->component(m_active)->components.push_back(id);
            m_components.push_back(c);
            m_hidden.insert(QStringLiteral("c%1/origin").arg(id));
            components.append(id);
            into = id;
        }
        for (const omamake::BodyId g : groups)
            created.append(addBody(g, into));
    }
    if (r.swaps.empty() && created.isEmpty() && !r.stopped.isEmpty()) {
        // GB-089: stopped part way, in plain words (the log still says every step).
        QString why = r.stopped == QLatin1String("memory")
            ? QStringLiteral("The extrude was stopped because the system was running low on memory. Nothing was changed.")
            : QStringLiteral("The extrude couldn't be built exactly, and the second try with Fuzzy profile was stopped after %1 s so it "
                             "wouldn't run on and use up the system's memory. Nothing was changed. The model's faces may not meet "
                             "cleanly there (a rough conversion); a shorter or simpler profile may work.")
                  .arg(qRound(r.stoppedAfter));
        const QString log = writeExtrudeLog(r, spec, why);
        if (!log.isEmpty())
            why += QStringLiteral(" Why, step by step: %1").arg(log);
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}, {QStringLiteral("stopped"), r.stopped}};
    }
    if (r.swaps.empty() && created.isEmpty()) {
        QString why = r.notes.isEmpty() ? QStringLiteral("Nothing was made.") : r.notes.join(QLatin1Char(' '));
        if (r.failed) {
            if (!why.contains(QLatin1String("left as it was")))
                why += QStringLiteral(" Nothing was changed.");
            if (r.fuzzyTried)
                why += QStringLiteral(" It was tried again with Fuzzy profile (points up to %1 mm apart taken as one), and that failed too.")
                           .arg(kFuzzyProfile);
            const QString log = writeExtrudeLog(r, spec, why);
            if (!log.isEmpty())
                why += r.fuzzyTried ? QStringLiteral(" Why, step by step (both tries): %1").arg(log)
                                    : QStringLiteral(" Why, step by step: %1").arg(log);
        }
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    }
    const int token = m_extrudeToken++;
    m_extrudeKeep[token] = r.swaps;
    for (const QJsonValue &v : absorbed)
        m_extrudeKeep[token].push_back({v.toObject().value(QStringLiteral("id")).toInt(), 0});

    QJsonObject action{{QStringLiteral("type"), QStringLiteral("extrude")}, {QStringLiteral("token"), token},
                       {QStringLiteral("created"), created}, {QStringLiteral("components"), components},
                       {QStringLiteral("spec"), QJsonObject::fromVariantMap(spec)}};
    if (!created.isEmpty())
        action.insert(QStringLiteral("body"), created.first());
    // Which body became which solid: an opened file's background rebuild follows bodies by them.
    QJsonArray swaps;
    for (const auto &[was, now] : r.swaps)
        swaps.append(QJsonArray{was, now});
    action.insert(QStringLiteral("swaps"), swaps);
    if (!absorbed.isEmpty())
        action.insert(QStringLiteral("absorbed"), absorbed);
    record(action, (spec.value(QStringLiteral("kind")).toString() == QLatin1String("revolve") ? QStringLiteral("Revolve: %1") : QStringLiteral("Extrude: %1"))
                       .arg(r.summary.join(QStringLiteral("; "))));
    refreshMesh();
    emit changed();
    emit structureChanged();
    QVariantList createdList;
    for (const QJsonValue &v : created)
        createdList << v.toInt();
    if (r.fuzzyTried) {
        // How far off it may be (owner, 2026-11-07): where the profile meets the model, points up to the fuzzy
        // value apart were taken as one, so the cut or join there can sit that far from where it was drawn; the
        // model itself is only exact to its loosest edge anyway.
        const auto inches = [](double mm) { return QString::number(mm / 25.4, 'f', mm / 25.4 < 0.001 ? 5 : 4); };
        QString note = QStringLiteral("This extrude needed Fuzzy profile: the model's faces don't quite meet, so it couldn't be built exactly. "
                                      "Where the profile meets the model it may be off by up to %1 mm (%2 in).")
                           .arg(kFuzzyProfile).arg(inches(kFuzzyProfile));
        if (r.modelLoose > kFuzzyProfile)
            note += QStringLiteral(" The model itself is only exact to %1 mm (%2 in) there.")
                        .arg(QString::number(r.modelLoose, 'g', 2), inches(r.modelLoose));
        r.notes.prepend(note);
    }
    return {{QStringLiteral("ok"), true}, {QStringLiteral("created"), createdList}, {QStringLiteral("note"), r.notes.join(QLatin1Char(' '))}};
}

QVariantMap Document::extrude(const QVariantMap &given) {
    if (m_working)
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("Still working on the last one.")}};
    const QVariantMap spec = facesPlaced(given);   // its faces by where they are too: the other engine numbers them otherwise
    ExtrudeJob job;
    QString why;
    if (!readExtrude(spec, job, why))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    planExtrude(job);
    return applyExtrude(computeExtrudeTrying(job), spec);
}

// The same, with the solid work off the main thread: the window keeps drawing and turning while a cut
// through a thread takes its seconds. Undo, save, open and another extrude wait (`working`); the
// answer comes back as extrudeFinished.
QVariantMap Document::extrudeInBackground(const QVariantMap &given) {
    if (m_working || m_importing)
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("Still working on the last one.")}};
    const QVariantMap spec = facesPlaced(given);   // its faces by where they are too: the other engine numbers them otherwise
    ExtrudeJob job;
    QString why;
    if (!readExtrude(spec, job, why)) {
        // Never only on the status line: the reason and everything asked, in the log too (owner, 2026-11-26).
        qInfo().noquote() << QStringLiteral("extrude: refused before it started: %1 | asked: %2")
                                 .arg(why, QString::fromUtf8(QJsonDocument(QJsonObject::fromVariantMap(spec)).toJson(QJsonDocument::Compact)));
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    }
    for (const auto &body : m_bodies)   // the bodies' meshes are kept here, so the worker only reads them
        if (!m_hidden.count(QStringLiteral("b%1").arg(body.first)))
            bodyMesh(body.first);
    m_working = true;
    m_workingWhat = job.revolve ? QStringLiteral("Revolving") : QStringLiteral("Extruding");
    emit workingChanged();
    QThread *worker = QThread::create([this, job = std::move(job), spec]() mutable {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        QElapsedTimer clock;
        clock.start();
        std::unique_lock<std::mutex> turn(m_engineLock);   // a preview still being made goes first
        planExtrude(job);   // which bodies it reaches: read only, nothing changes them while working
        ExtrudeResult r = computeExtrudeTrying(job);
        turn.unlock();
        const double seconds = clock.elapsed() / 1000.0;
        QMetaObject::invokeMethod(this, [this, r = std::move(r), spec, seconds]() mutable {
            m_working = false;
            emit workingChanged();
            QVariantMap result = applyExtrude(std::move(r), spec);
            result.insert(QStringLiteral("seconds"), seconds);
            if (spec.value(QStringLiteral("kind")).toString() == QLatin1String("revolve"))
                result.insert(QStringLiteral("revolve"), true);   // GB-098: RevolveTool's, not ExtrudeTool's
            emit extrudeFinished(result);
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
    return {{QStringLiteral("ok"), true}};
}

// The strongly drawn red of a cut: the extrude's own shape, when it reaches a body it may cut.
void Document::fillExtrudeCutaway(MeshGeometry *target, const QVariantMap &spec, int side) {
    if (!target)
        return;
    auto job = std::make_shared<ExtrudeJob>();
    QString why;
    bool cuts = false;
    if (readExtrude(spec, *job, why) && side >= 0 && std::size_t(side) < job->sides.size()) {
        planExtrude(*job);
        const ExtrudeSide &s = job->sides[std::size_t(side)];
        if (s.resolved == QLatin1String("cut"))
            for (const int id : s.hits)
                cuts = cuts || (!s.skip.count(id) && m_bodies.count(id));
    }
    // The extrude itself, drawn strongly: intersecting it with each body showed exactly what goes, but took
    // seconds (minutes on a thread) every time a drag paused.
    previewOffUiThread(target, nullptr, cuts ? job : nullptr, side);
}

namespace {

// Felzenszwalb and Huttenlocher's exact squared distance transform along one line (f: 0 at the feature, a
// huge number elsewhere).
void distanceLine(const std::vector<float> &f, std::vector<float> &d, std::vector<int> &v, std::vector<float> &z, int n)
{
    int k = 0;
    v[0] = 0;
    z[0] = -1e30f;
    z[1] = 1e30f;
    for (int q = 1; q < n; ++q) {
        float s = ((f[q] + float(q) * q) - (f[v[k]] + float(v[k]) * v[k])) / (2.0f * q - 2.0f * v[k]);
        while (s <= z[k]) {
            --k;
            s = ((f[q] + float(q) * q) - (f[v[k]] + float(v[k]) * v[k])) / (2.0f * q - 2.0f * v[k]);
        }
        ++k;
        v[k] = q;
        z[k] = s;
        z[k + 1] = 1e30f;
    }
    k = 0;
    for (int q = 0; q < n; ++q) {
        while (z[k + 1] < q)
            ++k;
        d[q] = float(q - v[k]) * (q - v[k]) + f[v[k]];
    }
}

// Distance (in texels) from each texel to the nearest one where `on` is set.
std::vector<float> distanceTo(const std::vector<char> &on, int w, int h)
{
    const float far = 1e20f;
    std::vector<float> g(std::size_t(w) * h);
    const int n = std::max(w, h);
    std::vector<float> f(n), d(n), z(n + 1);
    std::vector<int> v(n);
    for (int x = 0; x < w; ++x) {
        for (int y = 0; y < h; ++y)
            f[y] = on[std::size_t(y) * w + x] ? 0 : far;
        distanceLine(f, d, v, z, h);
        for (int y = 0; y < h; ++y)
            g[std::size_t(y) * w + x] = d[y];
    }
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x)
            f[x] = g[std::size_t(y) * w + x];
        distanceLine(f, d, v, z, w);
        for (int x = 0; x < w; ++x)
            g[std::size_t(y) * w + x] = std::sqrt(d[x]);
    }
    return g;
}

}

QVariantMap Document::extrudeRegion(const QVariantMap &spec, RegionMask *mask, const QVariantList &cutting) {
    const QVariantMap off{{QStringLiteral("on"), false}};
    ExtrudeJob job;
    QString why;
    const bool cut0 = cutting.size() > 0 && cutting[0].toBool(), cut1 = cutting.size() > 1 && cutting[1].toBool();
    if (!mask || (!cut0 && !cut1) || !readExtrude(spec, job, why) || job.places.empty())
        return off;
    const omamake::Placement &f = job.places.front();
    const QVector3D O(float(f.origin[0]), float(f.origin[1]), float(f.origin[2]));
    const QVector3D X = QVector3D(float(f.x[0]), float(f.x[1]), float(f.x[2])).normalized();
    const QVector3D Y = QVector3D(float(f.y[0]), float(f.y[1]), float(f.y[2])).normalized();
    const QVector3D N = QVector3D::crossProduct(X, Y).normalized();

    // Every area's loops on the first one's plane (u, v along X, Y from O).
    std::vector<std::vector<std::vector<QPointF>>> areas;
    double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
    std::size_t key = 1469598103934665603ull;
    auto mix = [&key](double x) { std::uint64_t b; std::memcpy(&b, &x, 8); key = (key ^ b) * 1099511628211ull; };
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        const QVector3D o(float(p.origin[0]), float(p.origin[1]), float(p.origin[2]));
        const QVector3D px(float(p.x[0]), float(p.x[1]), float(p.x[2])), py(float(p.y[0]), float(p.y[1]), float(p.y[2]));
        std::vector<std::vector<QPointF>> loops;
        for (const auto &loop : job.profiles[i].loops) {
            std::vector<QPointF> out;
            for (const auto &q : loop) {
                const QVector3D at = o + px * float(q.x) + py * float(q.y) - O;
                const double u = QVector3D::dotProduct(at, X), v = QVector3D::dotProduct(at, Y);
                out.push_back({u, v});
                lo[0] = std::min(lo[0], u); hi[0] = std::max(hi[0], u);
                lo[1] = std::min(lo[1], v); hi[1] = std::max(hi[1], v);
                mix(u); mix(v);
            }
            loops.push_back(std::move(out));
        }
        areas.push_back(std::move(loops));
        mix(-1e9 - double(i));
    }
    if (hi[0] < lo[0])
        return off;

    // Each cutting side's start, end and taper. A tapered symmetric one widens away from the profile both
    // ways (extrudeTools makes it two), so it's drawn as two sides from 0.
    struct Side { bool on = false; double from = 0, to = 0, tan = 0; };
    Side sides[2];
    bool perArea = false;
    std::vector<std::pair<double, double>> lengths0;
    for (int s = 0; s < 2 && std::size_t(s) < job.sides.size(); ++s) {
        if (!(s == 0 ? cut0 : cut1))
            continue;
        const ExtrudeSide &e = job.sides[std::size_t(s)];
        Side &out = sides[s];
        out.on = true;
        out.from = e.from.front();
        out.to = e.to.front();
        out.tan = std::abs(e.taper) > 1e-9 ? std::tan(e.taper * M_PI / 180) : 0;
        if (s == 0) {
            for (std::size_t i = 0; i < e.from.size(); ++i) {
                lengths0.push_back({e.from[i], e.to[i]});
                perArea = perArea || std::abs(e.from[i] - out.from) > 1e-6 || std::abs(e.to[i] - out.to) > 1e-6;
            }
            if (perArea)          // outside every area (a taper's widening): all of them together
                for (const auto &[a, b] : lengths0) {
                    out.from = std::min(out.from, std::min(a, b));
                    out.to = std::max(out.to, std::max(a, b));
                }
        }
    }
    if (sides[0].on && !sides[1].on && !perArea && sides[0].tan != 0 && sides[0].from < 0 && sides[0].to > 0) {
        sides[1] = {true, 0, sides[0].from, sides[0].tan};
        sides[0].from = 0;
    }

    // The field reaches past the profile as far as a widening taper can go (in steps, so a drag doesn't
    // remake it every time), plus a little.
    const double span = std::max(hi[0] - lo[0], hi[1] - lo[1]);
    double grow = 0;
    for (const Side &s : sides)
        if (s.on && s.tan > 0)
            grow = std::max(grow, s.tan * std::abs(s.to - s.from));
    const double stepGrow = std::max(1.0, span * 0.25);
    grow = std::ceil(grow / stepGrow) * stepGrow;
    const double margin = grow + std::max(0.5, span * 0.02);
    mix(margin);
    if (mask->key != key) {
        const int most = 256;
        const double cell = std::max(1e-3, (span + 2 * margin) / (most - 1));
        const int w = std::min(most, int(std::ceil((hi[0] - lo[0] + 2 * margin) / cell)) + 1);
        const int h = std::min(most, int(std::ceil((hi[1] - lo[1] + 2 * margin) / cell)) + 1);
        mask->u0 = lo[0] - margin;
        mask->v0 = lo[1] - margin;
        mask->cell = cell;
        mask->w = w;
        mask->h = h;
        // Inside: even-odd along each row of texel centres, area by area.
        std::vector<char> in(std::size_t(w) * h, 0), out(std::size_t(w) * h, 1);
        mask->area.assign(std::size_t(w) * h, -1);
        std::vector<double> xs;
        for (int y = 0; y < h; ++y) {
            const double v = mask->v0 + (y + 0.5) * cell;
            for (std::size_t a = 0; a < areas.size(); ++a) {
                xs.clear();
                for (const auto &loop : areas[a])
                    for (std::size_t k = 0; k < loop.size(); ++k) {
                        const QPointF &p = loop[k], &q = loop[(k + 1) % loop.size()];
                        if ((p.y() <= v) != (q.y() <= v))
                            xs.push_back(p.x() + (v - p.y()) / (q.y() - p.y()) * (q.x() - p.x()));
                    }
                std::sort(xs.begin(), xs.end());
                for (std::size_t k = 0; k + 1 < xs.size(); k += 2) {
                    const int x0 = std::max(0, int(std::ceil((xs[k] - mask->u0) / cell - 0.5)));
                    const int x1 = std::min(w - 1, int(std::floor((xs[k + 1] - mask->u0) / cell - 0.5)));
                    for (int x = x0; x <= x1; ++x) {
                        in[std::size_t(y) * w + x] = 1;
                        out[std::size_t(y) * w + x] = 0;
                        mask->area[std::size_t(y) * w + x] = int(a);
                    }
                }
            }
        }
        const std::vector<float> toIn = distanceTo(in, w, h), toOut = distanceTo(out, w, h);
        mask->sd.assign(std::size_t(w) * h, 0);
        for (std::size_t k = 0; k < mask->sd.size(); ++k)
            mask->sd[k] = float(in[k] ? (toOut[k] - 0.5) * cell : -(toIn[k] - 0.5) * cell);
        mask->key = key;
        mask->rgba.clear();
    }
    if (mask->rgba.empty()) {               // a new field: to the texture (a drag changes only the shader's numbers)
        const std::size_t n = std::size_t(mask->w) * mask->h;
        mask->rgba.assign(n * 4, 0);
        for (std::size_t k = 0; k < n; ++k)
            mask->rgba[k * 4] = mask->sd[k];
        mask->fill(mask->w, mask->h, mask->rgba);
    }
    const auto scene = [](const QVector3D &v) { return v; };   // the body's own coordinates (engine, Z up: body.vert)
    const auto side = [](const Side &s) { return QVector4D(s.on ? 1 : 0, float(s.from), float(s.to), float(s.tan)); };
    const double spanU = mask->w * mask->cell, spanV = mask->h * mask->cell;
    return {{QStringLiteral("on"), true},
            {QStringLiteral("origin"), scene(O)}, {QStringLiteral("x"), scene(X)}, {QStringLiteral("y"), scene(Y)},
            {QStringLiteral("normal"), scene(N)},
            {QStringLiteral("grid"), QVector4D(float(mask->u0), float(mask->v0), float(1 / spanU), float(1 / spanV))},
            {QStringLiteral("perArea"), perArea}, {QStringLiteral("range"), mask->range},
            {QStringLiteral("side0"), side(sides[0])}, {QStringLiteral("side1"), side(sides[1])}};
}

// A preview's solid made and meshed on a worker; the window draws the last one meanwhile. Only the newest
// asked for each drawing is put in (a drag asks many times).
void Document::previewOffUiThread(MeshGeometry *target, MeshGeometry *wire, std::shared_ptr<const ExtrudeJob> job, int side) {
    std::shared_ptr<std::atomic<int>> &turns = m_previewTurns[target];
    if (!turns)
        turns = std::make_shared<std::atomic<int>>(0);
    const int turn = ++*turns;
    const QPointer<MeshGeometry> t(target), w(wire);
    const double askedAt = double(QDateTime::currentMSecsSinceEpoch());
    const bool logged = qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT");
    auto put = [this, t, w, turns, turn, askedAt, logged](const omamake::Mesh &out, QVariantMap times = {}) {
        if (turns->load() != turn)
            return;
        QElapsedTimer clock;
        clock.start();
        if (t)
            t->setMesh(out);
        if (w)
            w->setMesh(out);
        if (logged && !times.isEmpty()) {
            times[QStringLiteral("kind")] = QStringLiteral("preview");
            times[QStringLiteral("setMesh")] = clock.nsecsElapsed() / 1e6;
            times[QStringLiteral("latency")] = double(QDateTime::currentMSecsSinceEpoch()) - askedAt;
            times[QStringLiteral("at")] = double(QDateTime::currentMSecsSinceEpoch());
            times[QStringLiteral("tris")] = int(out.indices.size() / 3);
            m_testExtrudeLog << times;
        }
    };
    if (!job) {
        omamake::Mesh out = emptyMesh();
        finish(out);
        put(out);
        return;
    }
    QThread *worker = QThread::create([this, job, side, turns, turn, put] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        omamake::Mesh out = emptyMesh();
        QElapsedTimer clock;
        clock.start();
        double waitMs = 0, toolMs = 0, meshMs = 0;
        {
            std::lock_guard<std::mutex> hold(m_engineLock);
            waitMs = clock.nsecsElapsed() / 1e6;
            if (turns->load() != turn)
                return;   // a newer one was asked for while this waited
            const std::vector<omamake::BodyId> tools = extrudeTools(*job, side);
            toolMs = clock.nsecsElapsed() / 1e6 - waitMs;
            for (const omamake::BodyId t : tools) {
                const omamake::Mesh m = m_engine->mesh(t);
                m_engine->release(t);
                const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
                out.positions.insert(out.positions.end(), m.positions.begin(), m.positions.end());
                out.normals.insert(out.normals.end(), m.normals.begin(), m.normals.end());
                for (const std::uint32_t i : m.indices)
                    out.indices.push_back(base + i);
                out.edgeLines.insert(out.edgeLines.end(), m.edgeLines.begin(), m.edgeLines.end());
            }
        }
        meshMs = clock.nsecsElapsed() / 1e6 - waitMs - toolMs;
        finish(out);
        // A straight prism is kept: the next lengths are this mesh stretched, at once (GB-088).
        QVector3D o, n;
        double from = 0, to = 0;
        if (const std::uint64_t key = prismKey(*job, side, o, n, from, to); key && !out.positions.empty()) {
            auto kept = std::make_shared<ExtrudePrism>();
            kept->o = o;
            kept->n = n;
            kept->from = from;
            kept->to = to;
            kept->mesh = out;
            std::lock_guard<std::mutex> hold(m_prismLock);
            if (m_prisms.size() > 16)
                m_prisms.clear();
            m_prisms[key] = kept;
        }
        const QVariantMap times{{QStringLiteral("wait"), waitMs}, {QStringLiteral("tools"), toolMs}, {QStringLiteral("mesh"), meshMs},
                                {QStringLiteral("finish"), clock.nsecsElapsed() / 1e6 - waitMs - toolMs - meshMs}};
        QMetaObject::invokeMethod(this, [put, out = std::move(out), times] { put(out, times); }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

namespace {
// A kept prism at another length: every point moved along the plane's normal, the start end to `from`, the
// far end to `to` (GB-088). Exact for a straight, untapered extrude: its points all lie on one end or the other.
omamake::Mesh stretchedPrism(const ExtrudePrism &p, double from, double to) {
    omamake::Mesh out = p.mesh;
    const double span = p.to - p.from;
    const auto move = [&](std::vector<float> &v) {
        for (std::size_t k = 0; k + 2 < v.size(); k += 3) {
            const QVector3D q(v[k], v[k + 1], v[k + 2]);
            const double w = QVector3D::dotProduct(q - p.o, p.n);
            const double w2 = from + (w - p.from) / span * (to - from);
            const QVector3D at = q + p.n * float(w2 - w);
            v[k] = at.x(); v[k + 1] = at.y(); v[k + 2] = at.z();
        }
    };
    move(out.positions);
    move(out.edgeLines);
    move(out.points);
    for (std::vector<float> &e : out.edges)
        move(e);
    for (int i = 0; i < 3; ++i) {
        out.min[i] = std::numeric_limits<float>::max();
        out.max[i] = std::numeric_limits<float>::lowest();
    }
    for (std::size_t k = 0; k + 2 < out.positions.size(); k += 3)
        for (int i = 0; i < 3; ++i) {
            out.min[i] = std::min(out.min[i], out.positions[k + std::size_t(i)]);
            out.max[i] = std::max(out.max[i], out.positions[k + std::size_t(i)]);
        }
    return out;
}

// A drawn mesh as a Manifold solid (GB-088): positions and normals per vertex, each triangle's face number
// (+ `faceBase`) kept through the boolean; the face-by-face copies of a point joined so it's closed.
bool toManifold(const omamake::Mesh &m, std::uint32_t faceBase, manifold::Manifold &out) {
    if (m.indices.empty() || m.normals.size() != m.positions.size())
        return false;
    const std::size_t verts = m.positions.size() / 3, tris = m.indices.size() / 3;
    // The face-by-face copies of a point are one (within 1 micron): the first copy stands for the rest.
    std::vector<std::uint32_t> same(verts);
    {
        std::unordered_map<std::uint64_t, std::uint32_t> at;
        at.reserve(verts * 2);
        for (std::size_t v = 0; v < verts; ++v) {
            std::uint64_t key = 0;
            for (int k = 0; k < 3; ++k)
                key = key * 2097143ull + std::uint64_t(std::llround(double(m.positions[v * 3 + std::size_t(k)]) * 1000.0) + (1ll << 40));
            same[v] = at.emplace(key, std::uint32_t(v)).first->second;
        }
    }
    manifold::MeshGL g;
    g.numProp = 6;
    g.vertProperties.resize(verts * 6);
    for (std::size_t v = 0; v < verts; ++v)
        for (int k = 0; k < 3; ++k) {
            g.vertProperties[v * 6 + std::size_t(k)] = m.positions[same[v] * 3 + std::size_t(k)];
            g.vertProperties[v * 6 + 3 + std::size_t(k)] = m.normals[v * 3 + std::size_t(k)];
        }
    for (std::size_t v = 0; v < verts; ++v)
        if (same[v] != v) {
            g.mergeFromVert.push_back(std::uint32_t(v));
            g.mergeToVert.push_back(same[v]);
        }
    // Triangles with two corners at one point are left out; the few holes a drawn mesh has (a sliver face
    // never meshed: 18 open edges on the speaker mount) are closed with a fan.
    std::map<std::pair<std::uint32_t, std::uint32_t>, int> edges;   // directed, between stand-in points: +1 a->b
    for (std::size_t t = 0; t < tris; ++t) {
        const std::uint32_t c[3] = {m.indices[t * 3], m.indices[t * 3 + 1], m.indices[t * 3 + 2]};
        const std::uint32_t a = same[c[0]], b = same[c[1]], d = same[c[2]];
        if (a == b || b == d || a == d)
            continue;
        g.triVerts.insert(g.triVerts.end(), {c[0], c[1], c[2]});
        g.faceID.push_back(faceBase + (t < m.triangleFace.size() ? m.triangleFace[t] : 0));
        for (const auto &[x, y] : {std::pair{a, b}, std::pair{b, d}, std::pair{d, a}}) {
            if (x < y)
                ++edges[{x, y}];
            else
                --edges[{y, x}];
        }
    }
    std::map<std::uint32_t, std::vector<std::uint32_t>> next;   // the fill's own edges: a hole's rim the other way
    for (const auto &[e, n] : edges) {
        if (n == 1)
            next[e.second].push_back(e.first);       // a->b used once: the fill runs b->a
        else if (n == -1)
            next[e.first].push_back(e.second);
        else if (n != 0)
            return false;
    }
    while (!next.empty()) {
        std::vector<std::uint32_t> loop{next.begin()->first};
        for (;;) {
            auto at = next.find(loop.back());
            if (at == next.end() || at->second.empty())
                return false;
            const std::uint32_t to = at->second.back();
            at->second.pop_back();
            if (at->second.empty())
                next.erase(at);
            if (to == loop.front())
                break;
            loop.push_back(to);
            if (loop.size() > 4096)
                return false;
        }
        for (std::size_t k = 1; k + 1 < loop.size(); ++k) {
            g.triVerts.insert(g.triVerts.end(), {loop[0], loop[k], loop[k + 1]});
            g.faceID.push_back(faceBase);
        }
    }
    out = manifold::Manifold(g);
    if (out.Status() != manifold::Manifold::Error::NoError && qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
        qDebug() << "quick cut: no closed solid from" << tris << "triangles, status" << int(out.Status());
    return out.Status() == manifold::Manifold::Error::NoError && !out.IsEmpty();
}

// A Manifold result appended to a drawn mesh, only the triangles meeting the box lo..hi (the view draws a
// Cut's result only inside the cut's region, GB-084): faces from the tool (face number >= toolBase) turned
// to face out of what's left, and lines where two faces meet (face numbers differ, or a crease over 40 deg).
void appendManifold(omamake::Mesh &out, const manifold::Manifold &solid, std::uint32_t toolBase, const float lo[3], const float hi[3]) {
    const manifold::MeshGL g = solid.GetMeshGL();
    const std::size_t np = g.numProp, verts = g.NumVert(), tris = g.NumTri();
    if (np < 6)
        return;
    std::vector<std::uint32_t> canon(verts);
    std::iota(canon.begin(), canon.end(), 0u);
    for (std::size_t i = 0; i < g.mergeFromVert.size() && i < g.mergeToVert.size(); ++i)
        canon[g.mergeFromVert[i]] = g.mergeToVert[i];
    std::vector<std::int64_t> placed(verts, -1);
    const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
    std::uint32_t next = base;
    struct Side { std::uint32_t face; QVector3D normal; };
    std::unordered_map<std::uint64_t, Side> open;
    open.reserve(4096);
    for (std::size_t t = 0; t < tris; ++t) {
        const std::uint32_t v[3] = {g.triVerts[t * 3], g.triVerts[t * 3 + 1], g.triVerts[t * 3 + 2]};
        float tl[3] = {1e30f, 1e30f, 1e30f}, th[3] = {-1e30f, -1e30f, -1e30f};
        for (const std::uint32_t q : v)
            for (int k = 0; k < 3; ++k) {
                tl[k] = std::min(tl[k], g.vertProperties[q * np + std::size_t(k)]);
                th[k] = std::max(th[k], g.vertProperties[q * np + std::size_t(k)]);
            }
        bool meets = true;
        for (int k = 0; k < 3 && meets; ++k)
            meets = th[k] >= lo[k] && tl[k] <= hi[k];
        if (!meets)
            continue;
        const std::uint32_t face = t < g.faceID.size() ? g.faceID[t] : 0;
        const bool tool = face >= toolBase;
        QVector3D p[3];
        for (int c = 0; c < 3; ++c) {
            const std::uint32_t q = v[c];
            p[c] = QVector3D(g.vertProperties[q * np], g.vertProperties[q * np + 1], g.vertProperties[q * np + 2]);
            if (placed[q] < 0) {
                placed[q] = next++;
                for (int k = 0; k < 3; ++k) {
                    out.positions.push_back(g.vertProperties[q * np + std::size_t(k)]);
                    out.normals.push_back((tool ? -1.0f : 1.0f) * g.vertProperties[q * np + 3 + std::size_t(k)]);
                    out.min[k] = std::min(out.min[k], g.vertProperties[q * np + std::size_t(k)]);
                    out.max[k] = std::max(out.max[k], g.vertProperties[q * np + std::size_t(k)]);
                }
            }
            out.indices.push_back(std::uint32_t(placed[q]));
        }
        const QVector3D normal = QVector3D::crossProduct(p[1] - p[0], p[2] - p[0]).normalized();
        for (int c = 0; c < 3; ++c) {
            const std::uint32_t a = canon[v[c]], b = canon[v[(c + 1) % 3]];
            const std::uint64_t key = (std::uint64_t(std::min(a, b)) << 32) | std::max(a, b);
            const auto found = open.find(key);
            if (found == open.end()) {
                open.emplace(key, Side{face, normal});
                continue;
            }
            if (found->second.face != face || QVector3D::dotProduct(found->second.normal, normal) < 0.766f)
                for (const QVector3D &e : {p[c], p[(c + 1) % 3]})
                    out.edgeLines.insert(out.edgeLines.end(), {e.x(), e.y(), e.z()});
            open.erase(found);
        }
    }
}

// The bodies as Manifold solids, kept while their mesh stays the same (the Cut worker's own: one at a time).
struct SolidKept {
    std::uint64_t key = 0;
    bool ok = false;
    manifold::Manifold solid;
};
std::mutex g_solidsLock;
std::map<std::pair<const void *, int>, SolidKept> g_solids;

// One mesh appended to another (positions, normals, triangles, edge lines; the box grown).
void appendMesh(omamake::Mesh &out, const omamake::Mesh &m) {
    const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
    out.positions.insert(out.positions.end(), m.positions.begin(), m.positions.end());
    out.normals.insert(out.normals.end(), m.normals.begin(), m.normals.end());
    for (const std::uint32_t i : m.indices)
        out.indices.push_back(base + i);
    out.edgeLines.insert(out.edgeLines.end(), m.edgeLines.begin(), m.edgeLines.end());
    for (std::size_t k = 0; k + 2 < m.positions.size(); k += 3)
        for (int i = 0; i < 3; ++i) {
            out.min[i] = std::min(out.min[i], m.positions[k + std::size_t(i)]);
            out.max[i] = std::max(out.max[i], m.positions[k + std::size_t(i)]);
        }
}
}

// Which straight prism a side's solid is (GB-088): 0 when it isn't one (a taper, areas on different planes or
// with different lengths, no length), else a number naming its shape and its way (not its length).
std::uint64_t Document::prismKey(const ExtrudeJob &job, int side, QVector3D &o, QVector3D &n, double &from, double &to) {
    if (side < 0 || std::size_t(side) >= job.sides.size() || job.places.empty() || job.revolve)   // GB-098: no prism
        return 0;
    const ExtrudeSide &s = job.sides[std::size_t(side)];
    if (std::abs(s.taper) > 1e-9 || s.from.size() < job.places.size() || s.to.size() < job.places.size())
        return 0;
    const auto vec = [](const double *a) { return QVector3D(float(a[0]), float(a[1]), float(a[2])); };
    o = vec(job.places[0].origin);
    n = QVector3D::crossProduct(vec(job.places[0].x), vec(job.places[0].y)).normalized();
    from = s.from[0];
    to = s.to[0];
    if (std::abs(to - from) < 1e-6)
        return 0;
    std::uint64_t h = 1469598103934665603ull;
    const auto mix = [&h](const void *data, std::size_t bytes) {
        const unsigned char *p = static_cast<const unsigned char *>(data);
        for (std::size_t i = 0; i < bytes; ++i)
            h = (h ^ p[i]) * 1099511628211ull;
    };
    const int way = to > from ? 1 : -1;
    mix(&way, sizeof way);
    mix(&job.fuzzy, sizeof job.fuzzy);
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &pl = job.places[i];
        const QVector3D ni = QVector3D::crossProduct(vec(pl.x), vec(pl.y)).normalized();
        if (QVector3D::dotProduct(ni, n) < 0.999999f || std::abs(QVector3D::dotProduct(vec(pl.origin) - o, n)) > 1e-4f
            || std::abs(s.from[i] - from) > 1e-9 || std::abs(s.to[i] - to) > 1e-9)
            return 0;
        mix(pl.origin, sizeof pl.origin);
        mix(pl.x, sizeof pl.x);
        mix(pl.y, sizeof pl.y);
        if (i < job.faces.size())
            mix(&job.faces[i], sizeof job.faces[i]);
        for (const auto &loop : job.profiles[i].loops)
            mix(loop.data(), loop.size() * sizeof(omamake::Point2));
        for (const auto &loop : job.profiles[i].centres)
            mix(loop.data(), loop.size() * sizeof(omamake::Point2));
        const std::size_t curves = job.profiles[i].loops.size() * 31 + job.profiles[i].centres.size();
        mix(&curves, sizeof curves);
    }
    return h ? h : 1;
}

bool Document::prismFor(const ExtrudeJob &job, int side, double startBack, omamake::Mesh &out) {
    QVector3D o, n;
    double from = 0, to = 0;
    const std::uint64_t key = prismKey(job, side, o, n, from, to);
    if (!key)
        return false;
    std::shared_ptr<const ExtrudePrism> kept;
    {
        std::lock_guard<std::mutex> hold(m_prismLock);
        const auto found = m_prisms.find(key);
        if (found == m_prisms.end())
            return false;
        kept = found->second;
    }
    const double way = to > from ? 1 : -1;
    out = stretchedPrism(*kept, from - way * startBack, to);
    return true;
}

// Extrude's Cut result for the preview (GB-084 second correction). Nothing heavy runs on the window's thread:
// here only the spec is read (as fillExtrudePreview does every step), the extrude's box worked out and the
// meshes of the shown bodies it meets copied from the cache. The plan (which bodies it cuts), the booleans
// and the meshing run on one worker, which takes the newest ask each time it's free: asks made meanwhile
// replace each other (only the newest is ever made; GB-086, owner: the window must never stop answering).
void Document::fillExtrudeCutResult(MeshGeometry *faces, MeshGeometry *edges, const QVariantMap &spec) {
    if (!faces)
        return;
    QElapsedTimer callClock;
    callClock.start();
    auto ask = std::make_shared<CutAsk>();
    ask->turn = ++m_cutTurn;
    ask->askedAt = double(QDateTime::currentMSecsSinceEpoch());
    ask->faces = faces;
    ask->edges = edges;
    ask->spec = spec;
    ask->job = std::make_shared<ExtrudeJob>();
    QString why;
    if (spec.isEmpty() || !readExtrude(spec, *ask->job, why) || ask->job->sides.empty()) {
        omamake::Mesh none = emptyMesh();
        finish(none);
        faces->setMesh(none);
        if (edges)
            edges->setMesh(none);
        {
            std::lock_guard<std::mutex> hold(m_cutAskLock);
            m_cutAsk.reset();                     // anything waiting is stale now
        }
        m_cutClearedTurn = ask->turn;             // and anything still being made is never shown
        emit extrudeCutResultReady(false, spec, {false, false}, 0);
        return;
    }
    const ExtrudeJob &job = *ask->job;
    for (const auto &entry : m_bodies)
        if (!m_shownSet || m_shown.count(entry.first))
            ask->shown.insert(entry.first);
    // The extrude's box (every area's outline at each side's start and end, widened by a taper), and the
    // shown bodies it meets, copied now (the cache is this thread's): inside the cut's region the view draws
    // the worker's drawing in place of the bodies, so a body there the cut leaves alone must be in it too.
    float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        const QVector3D o(float(p.origin[0]), float(p.origin[1]), float(p.origin[2]));
        const QVector3D px(float(p.x[0]), float(p.x[1]), float(p.x[2])), py(float(p.y[0]), float(p.y[1]), float(p.y[2]));
        const QVector3D n = QVector3D::crossProduct(px, py).normalized();
        for (const ExtrudeSide &side : job.sides) {
            const double ends[2] = {side.from[std::min(i, side.from.size() - 1)], side.to[std::min(i, side.to.size() - 1)]};
            const float grow = float(std::abs(std::tan(side.taper * M_PI / 180)) * std::abs(ends[1] - ends[0])) + 1.0f;
            for (const auto &loop : job.profiles[i].loops)
                for (const auto &q : loop)
                    for (const double w : ends) {
                        const QVector3D at = o + px * float(q.x) + py * float(q.y) + n * float(w);
                        for (int k = 0; k < 3; ++k) {
                            lo[k] = std::min(lo[k], at[k] - grow);
                            hi[k] = std::max(hi[k], at[k] + grow);
                        }
                    }
        }
    }
    for (const int id : ask->shown) {
        auto cached = m_meshCache.find(id);
        if (cached == m_meshCache.end())
            continue;                             // not drawn yet: nothing to stand in for
        const omamake::Mesh &m = cached->second;
        bool meets = !m.positions.empty();
        for (int k = 0; k < 3 && meets; ++k)
            meets = m.max[k] >= lo[k] && m.min[k] <= hi[k];
        if (meets)
            ask->meshes[id] = m;
    }
    // GB-088: each side's solid from its kept prism (the red preview's), its start moved back 0.05 mm so it
    // never lies in the face it starts on (the result there is the same: that face is cut away).
    ask->quick = qEnvironmentVariable("OMAMAKE_QUICK_CUT") != QLatin1String("0");   // 0: always the exact way (compare)
    for (std::size_t side = 0; side < job.sides.size(); ++side) {
        bool length = false;
        for (std::size_t i = 0; i < job.sides[side].from.size() && i < job.sides[side].to.size(); ++i)
            length = length || std::abs(job.sides[side].to[i] - job.sides[side].from[i]) > 1e-9;
        if (!length)
            continue;
        omamake::Mesh tool;
        if (ask->quick && prismFor(job, int(side), 0.05, tool))
            ask->tools[int(side)] = std::move(tool);
        else
            ask->quick = false;
    if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT") && !ask->quick)
        qDebug() << "quick cut: no kept prism for a side";
    }
    ask->copyMs = callClock.nsecsElapsed() / 1e6;
    {
        std::lock_guard<std::mutex> hold(m_cutAskLock);
        m_cutAsk = ask;                           // replaces one still waiting
        if (m_cutWorking)
            return;                               // the worker takes it when it's free
        m_cutWorking = true;
    }
    QThread *worker = QThread::create([this] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        for (;;) {
            std::shared_ptr<CutAsk> ask;
            {
                std::lock_guard<std::mutex> hold(m_cutAskLock);
                ask.swap(m_cutAsk);
                if (!ask) {
                    m_cutWorking = false;
                    return;
                }
            }
            QElapsedTimer clock;
            clock.start();
            omamake::Mesh out = emptyMesh();
            bool ok = true;
            QVariantList cutting{false, false};
            const auto newer = [this, &ask] { return m_cutTurn.load() != ask->turn; };
            double waitMs = 0, planMs = 0, toolMs = 0, boolMs = 0, meshMs = 0, appendMs = 0;
            QElapsedTimer part;
            // GB-088: the quick way, when every side's solid is a kept prism: a mesh boolean (Manifold) of each
            // body's drawn mesh (kept as a solid while it stays the same) minus the prism, only what lies in the
            // cut's box kept. No engine, so nothing else waits on it; 10-20x quicker than the exact boolean on
            // the speaker mount. Anything it can't do (a mesh that won't close, a missing body) goes the exact way.
            bool quickDone = false;
            constexpr std::uint32_t kToolFaces = 1u << 24;
            if (ask->quick) {
                ExtrudeJob &job = *ask->job;
                {
                    std::lock_guard<std::mutex> hold(m_engineLock);   // bodyMesh may ask the engine (not yet drawn)
                    waitMs = clock.nsecsElapsed() / 1e6;
                    part.start();
                    planExtrude(job);
                    planMs = part.nsecsElapsed() / 1e6;
                }
                bool fine = true;
                std::map<int, manifold::Manifold> current;
                float lo[3] = {1e30f, 1e30f, 1e30f}, hi[3] = {-1e30f, -1e30f, -1e30f};
                // Not stopped for a newer ask: it's quick, and during a drag the solid then keeps up, a step or
                // two behind the red (an ask stopped for a newer one never showed anything until the drag paused).
                for (std::size_t s = 0; s < job.sides.size() && fine; ++s) {
                    const ExtrudeSide &side = job.sides[s];
                    if (side.resolved != QLatin1String("cut"))
                        continue;
                    std::vector<int> ids;
                    for (const int id : side.hits)
                        if (!side.skip.count(id) && ask->shown.count(id))
                            ids.push_back(id);
                    if (ids.empty())
                        continue;
                    const auto tool = ask->tools.find(int(s));
                    if (tool == ask->tools.end()) {
                        fine = false;
                        break;
                    }
                    if (s < 2)
                        cutting[int(s)] = true;
                    part.restart();
                    manifold::Manifold toolSolid;
                    fine = toManifold(tool->second, kToolFaces, toolSolid);
                    for (int k = 0; k < 3; ++k) {
                        lo[k] = std::min(lo[k], tool->second.min[k] - 1.0f);
                        hi[k] = std::max(hi[k], tool->second.max[k] + 1.0f);
                    }
                    toolMs += part.nsecsElapsed() / 1e6;
                    part.restart();
                    for (const int id : ids) {
                        if (!fine)
                            break;
                        if (!current.count(id)) {
                            const auto drawn = ask->meshes.find(id);
                            if (drawn == ask->meshes.end()) {
                                fine = false;
                                break;
                            }
                            const std::uint64_t key = meshContentKey(drawn->second);
                            std::lock_guard<std::mutex> hold(g_solidsLock);
                            SolidKept &kept = g_solids[{this, id}];
                            if (kept.key != key) {
                                kept.key = key;
                                kept.ok = toManifold(drawn->second, 0, kept.solid);
                            }
                            if (!kept.ok) {
                                if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
                                    qDebug() << "quick cut: the body's mesh is no closed solid, status" << int(kept.solid.Status());
                                fine = false;
                                break;
                            }
                            current[id] = kept.solid;
                        }
                        current[id] = current[id] - toolSolid;
                        fine = current[id].Status() == manifold::Manifold::Error::NoError;
                    }
                    boolMs += part.nsecsElapsed() / 1e6;
                }
                fine = fine && !current.empty();
                if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
                    qDebug().noquote() << "quick cut:" << (fine ? "made" : "not made") << "tools" << ask->tools.size() << "solids" << current.size()
                                       << "meshes" << ask->meshes.size();
                if (fine) {
                    part.restart();
                    for (const auto &[id, solid] : current)
                        appendManifold(out, solid, kToolFaces, lo, hi);
                    meshMs = part.nsecsElapsed() / 1e6;
                    part.restart();
                    for (const auto &[id, m] : ask->meshes)
                        if (!current.count(id))
                            appendMesh(out, m);
                    appendMs = part.nsecsElapsed() / 1e6;
                    quickDone = true;
                } else {
                    out = emptyMesh();
                    cutting = QVariantList{false, false};
                    toolMs = boolMs = meshMs = 0;
                }
            }
            if (!quickDone) {
                std::lock_guard<std::mutex> hold(m_engineLock);
                waitMs = clock.nsecsElapsed() / 1e6;
                part.start();
                ExtrudeJob &job = *ask->job;
                planExtrude(job);
                planMs = part.nsecsElapsed() / 1e6;
                std::set<int> cut;
                std::map<int, omamake::BodyId> current;
                for (std::size_t s = 0; s < job.sides.size() && ok && !newer(); ++s) {
                    const ExtrudeSide &side = job.sides[s];
                    if (side.resolved != QLatin1String("cut"))
                        continue;
                    std::vector<int> ids;
                    for (const int id : side.hits)
                        if (!side.skip.count(id) && ask->shown.count(id))
                            ids.push_back(id);
                    if (ids.empty())
                        continue;
                    if (s < 2)
                        cutting[int(s)] = true;
                    part.restart();
                    const std::vector<omamake::BodyId> tools = extrudeTools(job, int(s));
                    toolMs += part.nsecsElapsed() / 1e6;
                    part.restart();
                    for (const int id : ids) {
                        if (tools.empty() || newer()) {
                            ok = false;
                            break;
                        }
                        const omamake::BodyId was = current.count(id) ? current[id] : omamake::BodyId(id);
                        const omamake::BodyId now = m_engine->combine(was, tools, omamake::Combine::Cut, job.fuzzy ? kFuzzyProfile : 0);
                        if (!now) {
                            ok = false;
                            break;
                        }
                        if (current.count(id))
                            m_engine->release(current[id]);
                        current[id] = now;
                        cut.insert(id);
                    }
                    for (const omamake::BodyId t : tools)
                        m_engine->release(t);
                    boolMs += part.nsecsElapsed() / 1e6;
                }
                ok = ok && !cut.empty() && !newer();
                if (ok) {
                    part.restart();
                    std::vector<omamake::Mesh> made;
                    for (const auto &[id, now] : current)
                        made.push_back(m_engine->mesh(now));
                    meshMs = part.nsecsElapsed() / 1e6;
                    part.restart();
                    for (const omamake::Mesh &m : made)
                        appendMesh(out, m);
                    for (const auto &[id, m] : ask->meshes)
                        if (!cut.count(id))
                            appendMesh(out, m);
                    appendMs = part.nsecsElapsed() / 1e6;
                }
                for (const auto &[id, now] : current)
                    m_engine->release(now);
            }
            if (newer() && !quickDone)
                continue;                         // a newer ask came: this (slow, exact) one is never shown
            if (!ok)
                out = emptyMesh();
            part.restart();
            finish(out);
            const double finishMs = part.nsecsElapsed() / 1e6;
            const double ms = clock.nsecsElapsed() / 1e6;
            const QVariantMap times{{QStringLiteral("kind"), QStringLiteral("cut")}, {QStringLiteral("copy"), ask->copyMs},
                                    {QStringLiteral("wait"), waitMs}, {QStringLiteral("plan"), planMs}, {QStringLiteral("tools"), toolMs},
                                    {QStringLiteral("boolean"), boolMs}, {QStringLiteral("mesh"), meshMs}, {QStringLiteral("append"), appendMs},
                                    {QStringLiteral("finish"), finishMs}, {QStringLiteral("worker"), ms}, {QStringLiteral("tris"), int(out.indices.size() / 3)},
                                    {QStringLiteral("quick"), quickDone}};
            QMetaObject::invokeMethod(this, [this, ask, out = std::move(out), ok, cutting, ms, times, quickDone] {
                // A quick result is shown though newer asks came (unless a newer one is already shown, or the
                // preview was cleared since: Done, Cancel, no cut any more); a slow one only if still the newest.
                if (ask->turn <= m_cutShownTurn || ask->turn <= m_cutClearedTurn || (!quickDone && m_cutTurn != ask->turn))
                    return;
                m_cutShownTurn = ask->turn;
                QElapsedTimer put;
                put.start();
                if (ask->faces)
                    ask->faces->setMesh(out);
                if (ask->edges)
                    ask->edges->setMesh(out);
                if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT")) {
                    QVariantMap t = times;
                    t[QStringLiteral("setMesh")] = put.nsecsElapsed() / 1e6;
                    t[QStringLiteral("latency")] = double(QDateTime::currentMSecsSinceEpoch()) - ask->askedAt;
                    t[QStringLiteral("at")] = double(QDateTime::currentMSecsSinceEpoch());
                    t[QStringLiteral("ok")] = ok;
                    m_testExtrudeLog << t;
                }
                emit extrudeCutResultReady(ok, ask->spec, cutting, ms);
            }, Qt::QueuedConnection);
        }
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

void Document::fillExtrudePreview(MeshGeometry *target, MeshGeometry *wire, const QVariantMap &spec, int side) {
    if (!target)
        return;
    auto job = std::make_shared<ExtrudeJob>();
    QString why;
    const bool ok = readExtrude(spec, *job, why) && side >= 0 && std::size_t(side) < job->sides.size();
    // GB-088 (owner: the red took 2-3 s to follow a drag on the speaker mount): a straight prism already built
    // for this shape is stretched to the new length here, at once, drawn this frame: no worker, no engine, so
    // never waiting behind the Cut result's boolean for the engine's lock.
    omamake::Mesh quick;
    QElapsedTimer clock;
    clock.start();
    if (ok && prismFor(*job, side, 0, quick)) {
        std::shared_ptr<std::atomic<int>> &turns = m_previewTurns[target];
        if (!turns)
            turns = std::make_shared<std::atomic<int>>(0);
        ++*turns;                                  // a slower one still on its way is never shown
        const double made = clock.nsecsElapsed() / 1e6;
        target->setMesh(quick);
        if (wire)
            wire->setMesh(quick);
        if (qEnvironmentVariableIsSet("OMAMAKE_TEST_INPUT"))
            m_testExtrudeLog << QVariantMap{{QStringLiteral("kind"), QStringLiteral("preview")}, {QStringLiteral("quick"), true},
                                            {QStringLiteral("tools"), made}, {QStringLiteral("setMesh"), clock.nsecsElapsed() / 1e6 - made},
                                            {QStringLiteral("latency"), clock.nsecsElapsed() / 1e6},
                                            {QStringLiteral("at"), double(QDateTime::currentMSecsSinceEpoch())},
                                            {QStringLiteral("tris"), int(quick.indices.size() / 3)}};
        return;
    }
    previewOffUiThread(target, wire, ok ? job : nullptr, side);
}

QVariantMap Document::extrudeFrame(const QVariantMap &spec) {
    ExtrudeJob job;
    QString why;
    if (!readExtrude(spec, job, why))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    QVariantList anchors;
    QVector3D normal;
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        const QVector3D o(float(p.origin[0]), float(p.origin[1]), float(p.origin[2]));
        const QVector3D x(float(p.x[0]), float(p.x[1]), float(p.x[2])), y(float(p.y[0]), float(p.y[1]), float(p.y[2]));
        normal = QVector3D::crossProduct(x, y).normalized();
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        for (const auto &q : job.profiles[i].loops.front()) {
            lo[0] = std::min(lo[0], q.x); hi[0] = std::max(hi[0], q.x);
            lo[1] = std::min(lo[1], q.y); hi[1] = std::max(hi[1], q.y);
        }
        anchors << QVariant::fromValue(o + x * float((lo[0] + hi[0]) / 2) + y * float((lo[1] + hi[1]) / 2));
    }
    // How far each side goes, for the arrows when the length comes from To Object or All.
    const double reach1 = job.sides[0].to.front(), reach2 = job.sides.size() > 1 ? -job.sides[1].to.front() : 0;
    return {{QStringLiteral("ok"), true}, {QStringLiteral("normal"), normal}, {QStringLiteral("anchors"), anchors},
            {QStringLiteral("reach1"), reach1}, {QStringLiteral("reach2"), reach2}};
}

QVariantMap Document::revolveFrame(const QVariantMap &spec) {
    ExtrudeJob job;
    QString why;
    if (!readExtrude(spec, job, why) || !job.revolve)
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why.isEmpty() ? QStringLiteral("Not a revolve.") : why}};
    // The axis drawn over the profile's reach along it (a little past each end), the profile's middle, and the
    // turn as worked out: its angle and the arc it makes on the outer curve.
    double lo = INFINITY, hi = -INFINITY, mid[3] = {0, 0, 0};
    std::size_t count = 0;
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        for (const auto &q : job.profiles[i].loops.front()) {
            double t = 0;
            for (int k = 0; k < 3; ++k) {
                const double w = p.origin[k] + p.x[k] * q.x + p.y[k] * q.y;
                t += (w - job.axisPoint[k]) * job.axisDir[k];
                mid[k] += w;
            }
            lo = std::min(lo, t);
            hi = std::max(hi, t);
            ++count;
        }
    }
    const double pad = 0.15 * std::max(hi - lo, job.outer);
    QVector3D ends[2], middle;
    for (int e = 0; e < 2; ++e) {
        const double t = e ? hi + pad : lo - pad;
        ends[e] = QVector3D(float(job.axisPoint[0] + job.axisDir[0] * t), float(job.axisPoint[1] + job.axisDir[1] * t),
                            float(job.axisPoint[2] + job.axisDir[2] * t));
    }
    middle = QVector3D(float(mid[0] / double(count)), float(mid[1] / double(count)), float(mid[2] / double(count)));
    const ExtrudeSide &s = job.sides.front();
    const double angle = s.to.front() - s.from.front();
    const omamake::Placement &f = job.places.front();
    const QVector3D normal = QVector3D::crossProduct(QVector3D(float(f.x[0]), float(f.x[1]), float(f.x[2])),
                                                     QVector3D(float(f.y[0]), float(f.y[1]), float(f.y[2]))).normalized();
    // The start handle (owner, 2026-11-18): on the outer curve, at the profile's farthest point from the axis turned
    // by the start offset, pointing the way a positive offset turns; and the axis itself, for the tool's drag.
    const QVector3D ap(float(job.axisPoint[0]), float(job.axisPoint[1]), float(job.axisPoint[2])),
        ad(float(job.axisDir[0]), float(job.axisDir[1]), float(job.axisDir[2]));
    QVector3D far = middle;
    double farR = -1;
    for (std::size_t i = 0; i < job.places.size(); ++i) {
        const omamake::Placement &p = job.places[i];
        for (const auto &loop : job.profiles[i].loops)
            for (const auto &q : loop) {
                const QVector3D w(float(p.origin[0] + p.x[0] * q.x + p.y[0] * q.y), float(p.origin[1] + p.x[1] * q.x + p.y[1] * q.y),
                                  float(p.origin[2] + p.x[2] * q.x + p.y[2] * q.y));
                const QVector3D v = w - ap;
                const double r = (v - ad * QVector3D::dotProduct(v, ad)).length();
                if (r > farR + 1e-9) {
                    farR = r;
                    far = w;
                }
            }
    }
    const QVector3D handle = turnedAbout(job.axisPoint, job.axisDir, far, job.start);
    const QVector3D foot = ap + ad * QVector3D::dotProduct(handle - ap, ad);
    const QVector3D tangent = QVector3D::crossProduct(ad, handle - foot).normalized();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("outer"), job.outer}, {QStringLiteral("angle"), angle},
            {QStringLiteral("arc"), angle * M_PI / 180 * job.outer}, {QStringLiteral("axisFrom"), ends[0]},
            {QStringLiteral("axisTo"), ends[1]}, {QStringLiteral("middle"), middle}, {QStringLiteral("normal"), normal},
            {QStringLiteral("start"), job.start}, {QStringLiteral("startArc"), job.start * M_PI / 180 * job.outer},
            {QStringLiteral("handle"), handle}, {QStringLiteral("handleFoot"), foot}, {QStringLiteral("tangent"), tangent},
            {QStringLiteral("axisPoint"), ap}, {QStringLiteral("axisDir"), ad}};
}

// Revolve's own axis pick (owner, 2026-11-19). First, a line by itself in a profile's sketch: a normal,
// construction or projected line touching and crossing nothing else drawn there (no shared end, no other line, arc
// or curve within a hair of it) is there to be turned about. Else the origin axis the profile is drawn against (in
// its plane, the profile touching it). Only when exactly one of the kind fits, and it makes a revolve; else none, and
// the user picks. The 360° and the ✕ to take it back are the tool's.
namespace {
using Flat2 = SketchGeometry::Point;
double toSegment(const Flat2 &p, const Flat2 &a, const Flat2 &b) {
    const double dx = b.u - a.u, dy = b.v - a.v, l2 = dx * dx + dy * dy;
    const double t = l2 > 0 ? std::clamp(((p.u - a.u) * dx + (p.v - a.v) * dy) / l2, 0.0, 1.0) : 0;
    return std::hypot(p.u - a.u - dx * t, p.v - a.v - dy * t);
}
double segmentGap(const Flat2 &a, const Flat2 &b, const Flat2 &c, const Flat2 &d) {
    const auto side = [](const Flat2 &p, const Flat2 &q, const Flat2 &r) { return (q.u - p.u) * (r.v - p.v) - (q.v - p.v) * (r.u - p.u); };
    const double d1 = side(a, b, c), d2 = side(a, b, d), d3 = side(c, d, a), d4 = side(c, d, b);
    if (((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0)))
        return 0;                                           // they cross
    return std::min({toSegment(a, c, d), toSegment(b, c, d), toSegment(c, a, b), toSegment(d, a, b)});
}
// The sketch's lines that stand alone (helpers left out).
std::vector<int> loneLines(const SketchGeometry &g) {
    std::vector<std::pair<int, std::vector<Flat2>>> parts;     // line id (0: not a line) and its chain
    for (const auto &[id, l] : g.lines)
        if (!g.helperLines.count(id) && g.points.count(l.a) && g.points.count(l.b))
            parts.push_back({id, {g.points.at(l.a), g.points.at(l.b)}});
    for (const auto &[id, a] : g.arcs)
        if (!g.helperArcs.count(id))
            for (const auto &chain : g.arcPath(id))
                parts.push_back({0, chain});
    for (const auto &[id, k] : g.curves) {
        Q_UNUSED(k)
        for (const auto &chain : g.curvePath(id))
            parts.push_back({0, chain});
    }
    std::vector<int> out;
    for (std::size_t i = 0; i < parts.size(); ++i) {
        if (!parts[i].first)
            continue;
        const Flat2 &a = parts[i].second[0], &b = parts[i].second[1];
        const double tol = 1e-4 + 1e-7 * std::hypot(b.u - a.u, b.v - a.v);
        bool alone = true;
        for (std::size_t j = 0; j < parts.size() && alone; ++j) {
            if (j == i)
                continue;
            const auto &c = parts[j].second;
            for (std::size_t k = 0; k + 1 < c.size() && alone; ++k)
                alone = segmentGap(a, b, c[k], c[k + 1]) > tol;
            if (c.size() == 1)
                alone = alone && toSegment(c[0], a, b) > tol;
        }
        if (alone)
            out.push_back(parts[i].first);
    }
    return out;
}
}

QVariantMap Document::revolveAutoAxis(const QVariantMap &spec) {
    const auto works = [&](const QVariantMap &axis, double *inner) {
        QVariantMap s = spec;
        s.insert(QStringLiteral("kind"), QStringLiteral("revolve"));
        s.insert(QStringLiteral("axis"), axis);
        s.insert(QStringLiteral("amount"), QStringLiteral("angle"));
        s.insert(QStringLiteral("angle"), 360.0);
        s.insert(QStringLiteral("start"), 0.0);
        s.remove(QStringLiteral("startAmount"));
        ExtrudeJob job;
        QString why;
        if (!readExtrude(s, job, why) || !job.revolve)
            return false;
        if (inner)
            *inner = job.inner;
        return true;
    };
    std::set<int> sketches;
    for (const QVariant &v : spec.value(QStringLiteral("areas")).toList()) {
        const QVariantMap a = v.toMap();
        if (a.value(QStringLiteral("kind")).toString() == QLatin1String("sketch"))
            sketches.insert(a.value(QStringLiteral("sketch")).toInt());
    }
    QVariantList lines;
    for (const int id : sketches) {
        const auto found = m_sketches.find(id);
        if (found == m_sketches.end())
            continue;
        for (const int line : loneLines(found->second.geometry)) {
            const QVariantMap axis{{QStringLiteral("kind"), QStringLiteral("sketch_line")}, {QStringLiteral("sketch"), id},
                                   {QStringLiteral("index"), line}};
            if (works(axis, nullptr))
                lines.push_back(axis);
        }
    }
    if (lines.size() == 1)
        return {{QStringLiteral("axis"), lines.front()}, {QStringLiteral("why"), QStringLiteral("line")}};
    if (lines.size() > 1)
        return {{QStringLiteral("why"), QStringLiteral("several lines")}};
    QVariantList against;
    for (const char *name : {"X", "Y", "Z"}) {
        const QVariantMap axis{{QStringLiteral("kind"), QStringLiteral("origin")}, {QStringLiteral("name"), QString::fromLatin1(name)},
                               {QStringLiteral("part"), QStringLiteral("axis")}, {QStringLiteral("index"), -1}};
        double inner = 1;
        if (works(axis, &inner) && inner < 1e-4)
            against.push_back(axis);
    }
    if (against.size() == 1)
        return {{QStringLiteral("axis"), against.front()}, {QStringLiteral("why"), QStringLiteral("origin")}};
    return {{QStringLiteral("why"), against.isEmpty() ? QStringLiteral("none") : QStringLiteral("several origin axes")}};
}

// ---------------------------------------------------------------------------------------------------------------
// Model Chamfer (owner, 2026-11-08): Fusion's whole Chamfer (selection sets, Equal Distance, Two Distances,
// Distance and Angle, edges, faces or features, Flip, Tangent Chain, Corner Type Chamfer/Miter/Blend), and where
// Fusion gives up it does its best: a chamfer too big for the faces beside it runs on through (the engine's
// chamfer.cpp); only an edge even that can't build is left sharp, and the step gets a yellow flag naming it.

namespace {

// The polyline's point halfway along its length.
std::array<double, 3> lineMiddle(const std::vector<float> &l) {
    std::array<double, 3> out{0, 0, 0};
    if (l.size() < 3)
        return out;
    double total = 0;
    for (std::size_t k = 0; k + 5 < l.size(); k += 3)
        total += std::hypot(l[k + 3] - l[k], l[k + 4] - l[k + 1], l[k + 5] - l[k + 2]);
    double left = total / 2;
    for (std::size_t k = 0; k + 5 < l.size(); k += 3) {
        const double piece = std::hypot(l[k + 3] - l[k], l[k + 4] - l[k + 1], l[k + 5] - l[k + 2]);
        if (piece >= left && piece > 0) {
            const double f = left / piece;
            for (int i = 0; i < 3; ++i)
                out[std::size_t(i)] = l[k + std::size_t(i)] + f * (l[k + 3 + std::size_t(i)] - l[k + std::size_t(i)]);
            return out;
        }
        left -= piece;
    }
    return {l[0], l[1], l[2]};
}

// How far p is from the polyline.
double lineGap(const std::vector<float> &l, const double p[3]) {
    double best = std::numeric_limits<double>::max();
    if (l.size() == 3)
        return std::hypot(l[0] - p[0], l[1] - p[1], l[2] - p[2]);
    for (std::size_t k = 0; k + 5 < l.size(); k += 3) {
        const double a[3] = {l[k], l[k + 1], l[k + 2]}, b[3] = {l[k + 3], l[k + 4], l[k + 5]};
        double ab[3], ap[3], uu = 0, up = 0;
        for (int i = 0; i < 3; ++i) {
            ab[i] = b[i] - a[i];
            ap[i] = p[i] - a[i];
            uu += ab[i] * ab[i];
            up += ab[i] * ap[i];
        }
        const double t = uu > 0 ? std::clamp(up / uu, 0.0, 1.0) : 0;
        best = std::min(best, std::hypot(ap[0] - t * ab[0], ap[1] - t * ab[1], ap[2] - t * ab[2]));
    }
    return best;
}

QString inchesAt(const std::array<double, 3> &p) {
    const auto in = [](double mm) { return QString::number(std::round(mm / 25.4 * 1000) / 1000, 'f', 3); };
    return QStringLiteral("(%1, %2, %3 in)").arg(in(p[0]), in(p[1]), in(p[2]));
}

QVariantList xyz(const double *p) { return {p[0], p[1], p[2]}; }

} // namespace

QVariantMap Document::edgeRef(int edge) const {
    const int body = bodyOfPart(QStringLiteral("edge"), edge);
    if (!body || std::size_t(edge) >= m_mesh.edges.size())
        return {};
    int first = edge;
    while (first > 0 && m_edgeBody[std::size_t(first - 1)] == body)
        --first;
    const std::array<double, 3> mid = lineMiddle(m_mesh.edges[std::size_t(edge)]);
    return {{QStringLiteral("body"), body}, {QStringLiteral("edge"), edge - first}, {QStringLiteral("at"), xyz(mid.data())}};
}

QVariantMap Document::faceRef(int face) const {
    const int body = bodyOfPart(QStringLiteral("face"), face);
    if (!body)
        return {};
    int first = face;
    while (first > 0 && m_faceBody[std::size_t(first - 1)] == body)
        --first;
    return {{QStringLiteral("body"), body}, {QStringLiteral("face"), face - first}};
}

QVariantMap Document::pointRef(int point) const {
    const int body = bodyOfPart(QStringLiteral("point"), point);
    if (!body || point < 0 || std::size_t(point) * 3 + 2 >= m_mesh.points.size())
        return {};
    int first = point;
    while (first > 0 && m_pointBody[std::size_t(first - 1)] == body)
        --first;
    const double at[3] = {m_mesh.points[std::size_t(point) * 3], m_mesh.points[std::size_t(point) * 3 + 1], m_mesh.points[std::size_t(point) * 3 + 2]};
    return {{QStringLiteral("body"), body}, {QStringLiteral("point"), point - first}, {QStringLiteral("at"), xyz(at)}};
}

// The point a ref names: its number when the corner there is still where it was, else the corner that is.
int Document::findPoint(int body, int point, const QVariantList &at) const {
    if (!m_bodies.count(body))
        return -1;
    const omamake::Mesh &m = bodyMesh(body);
    const int count = int(m.points.size() / 3);
    if (at.size() != 3)
        return point >= 0 && point < count ? point : -1;
    double size = 0;
    for (int k = 0; k < 3; ++k)
        size = std::max(size, double(m.max[k] - m.min[k]));
    const double near = 1e-4 * size + 1e-3;
    const auto gap = [&](int i) {
        return std::hypot(m.points[std::size_t(i) * 3] - at[0].toDouble(), m.points[std::size_t(i) * 3 + 1] - at[1].toDouble(),
                          m.points[std::size_t(i) * 3 + 2] - at[2].toDouble());
    };
    if (point >= 0 && point < count && gap(point) <= near)
        return point;
    int best = -1;
    double bestGap = near;
    for (int i = 0; i < count; ++i)
        if (gap(i) <= bestGap) {
            bestGap = gap(i);
            best = i;
        }
    return best;
}

// The edge a ref names: its number when the edge there still passes where it was, else the edge that does.
int Document::findEdge(int body, int edge, const QVariantList &at) const {
    if (!m_bodies.count(body))
        return -1;
    const omamake::Mesh &m = bodyMesh(body);
    if (at.size() != 3)
        return edge >= 0 && std::size_t(edge) < m.edges.size() ? edge : -1;
    const double p[3] = {at[0].toDouble(), at[1].toDouble(), at[2].toDouble()};
    double size = 0;
    for (int k = 0; k < 3; ++k)
        size = std::max(size, double(m.max[k] - m.min[k]));
    const double near = 1e-4 * size + 1e-3;
    if (edge >= 0 && std::size_t(edge) < m.edges.size() && lineGap(m.edges[std::size_t(edge)], p) <= near)
        return edge;
    int best = -1;
    double bestGap = near;
    for (std::size_t i = 0; i < m.edges.size(); ++i) {
        const double g = lineGap(m.edges[i], p);
        if (g <= bestGap) {
            bestGap = g;
            best = int(i);
        }
    }
    return best;
}

// Thread (Hole/Thread phase 2, owner 2026-11-20): a step of the same make as Chamfer (its sets' faces followed
// the same way through edits, undo and reopening), each set one thread on the round faces it names: the
// thread's outline (one pitch of what to cut, x from the axis, y along it, mm), pitch, starts, hand, span from
// the open end, the size the face is made first, and a clearance bore.
static bool readThread(const QVariantMap &spec, std::map<int, std::vector<omamake::ThreadCut>> &out, int &faces, int &lost,
                       const std::function<bool(int)> &have, QString &why) {
    for (const QVariant &sv : spec.value(QStringLiteral("sets")).toList()) {
        const QVariantMap set = sv.toMap();
        omamake::ThreadCut c;
        c.pitch = set.value(QStringLiteral("pitch")).toDouble();
        c.starts = std::max(1, set.value(QStringLiteral("starts"), 1).toInt());
        c.leftHand = set.value(QStringLiteral("left")).toBool();
        c.from = set.value(QStringLiteral("from")).toDouble();
        c.to = set.value(QStringLiteral("to")).toDouble();
        c.radiusTo = set.value(QStringLiteral("radiusTo")).toDouble();
        c.boreRadius = set.value(QStringLiteral("boreRadius")).toDouble();
        c.boreTopRadius = set.value(QStringLiteral("boreTopRadius")).toDouble();
        c.headTo = set.value(QStringLiteral("headTo")).toDouble();
        c.clearRadius = set.value(QStringLiteral("clearRadius")).toDouble();
        c.modeled = set.value(QStringLiteral("modeled"), true).toBool();   // CNC: false (owner, 2026-12-10)
        c.chamfer = set.value(QStringLiteral("chamfer")).toBool();
        c.ends = set.value(QStringLiteral("ends")).toBool();
        c.chamferSize = set.value(QStringLiteral("chamferSize")).toDouble();
        c.headJoin = set.value(QStringLiteral("headJoin")).toInt();
        c.joinSize = set.value(QStringLiteral("joinSize")).toDouble();
        c.runoutDepth = set.value(QStringLiteral("runoutDepth")).toDouble();
        c.runoutWidth = set.value(QStringLiteral("runoutWidth")).toDouble();
        for (const QVariant &p : set.value(QStringLiteral("profile")).toList()) {
            const QVariantList xy = p.toList();
            if (xy.size() == 2)
                c.profile.push_back({xy[0].toDouble(), xy[1].toDouble()});
        }
        if (!(c.pitch > 0) || c.profile.size() < 3) {
            why = QStringLiteral("A thread needs its size picked.");
            return false;
        }
        // A thread Fit made, changed with Thread: its grooves kept where Fit put them (its record's "anchor").
        if (const QVariantList an = set.value(QStringLiteral("anchor")).toList(); an.size() == 3) {
            c.anchored = true;
            for (int i = 0; i < 3; ++i)
                c.anchor[i] = an[i].toDouble();
        }
        // The Thread tool's Taper (owner, 2026-12-10): a hole's thread whose Start is lowered, with a bore above it
        // at least as wide as the grooves' floor (air there), has its tooth start at Start as the measured cap's did:
        // a point on the floor, the whole tooth growing to full over `toothTaper` degrees round. Above it the grooves'
        // floor runs all round up to the mouth, so a clearance of 0 is the floor itself: no bore of its own on it.
        // Single start only; where the tooth runs into a floor or out an open end it stays as it was, cut off there.
        const double toothTaper = set.value(QStringLiteral("toothTaper")).toDouble();
        // Extending (owner, 2026-12-10): the tooth tapers to a point at both its ends, wherever they are (Start or the
        // mouth, End or the far end), set from the site by the engines (threadTaperEnds); the floor all round past
        // each, so a bore at the floor's own size above a lowered Start is that floor: none of its own.
        const bool extending = set.value(QStringLiteral("holeStyle")).toString() == QStringLiteral("extending");
        if (toothTaper > 0 && extending && c.starts != 1) {
            std::fprintf(stderr, "thread: its Taper left off: a thread of %d starts stops square (single start only)\n", c.starts);
        } else if (toothTaper > 0 && extending) {
            double floorR = 0;
            for (const omamake::Point2 &q : c.profile)
                floorR = std::max(floorR, q.x);
            c.taperEnds = true;
            c.stopFade[0] = c.stopFade[1] = toothTaper * M_PI / 180;
            if (c.clearRadius > 0 && c.clearRadius <= floorR + 1e-6)
                c.clearRadius = 0;
            else if (c.headTo <= 0 && c.boreRadius > 0 && c.boreRadius <= floorR + 1e-6)
                c.boreRadius = 0;
        } else if (toothTaper > 0 && c.from > 1e-7 && set.value(QStringLiteral("boreRadius")).toDouble() > 0) {
            double floorR = 0;
            for (const omamake::Point2 &q : c.profile)
                floorR = std::max(floorR, q.x);
            const bool aired = c.clearRadius > 0 ? c.clearRadius >= floorR - 1e-6 : c.boreRadius >= floorR - 1e-6;
            if (c.starts != 1)
                std::fprintf(stderr, "thread: its Taper left off: a thread of %d starts stops square (single start only)\n", c.starts);
            else if (!aired)
                std::fprintf(stderr, "thread: its Taper left off: the bore above its Start (%.6f) is inside the grooves' floor (%.6f)\n",
                             c.clearRadius > 0 ? c.clearRadius : c.boreRadius, floorR);
            else {
                c.stops[0] = true, c.stopAtHeight[0] = true, c.stopAt[0] = c.from, c.stopFade[0] = toothTaper * M_PI / 180;
                c.reachEnd[0] = true;
                if (c.clearRadius > 0 && c.clearRadius <= floorR + 1e-6)
                    c.clearRadius = 0;                      // under a head: the floor is the bore
                else if (c.headTo <= 0 && c.boreRadius <= floorR + 1e-6)
                    c.boreRadius = 0;                       // no head: the floor is the bore
            }
        }
        for (const QVariant &v : set.value(QStringLiteral("faces")).toList()) {
            const QVariantMap ref = v.toMap();
            const int body = ref.value(QStringLiteral("body")).toInt();
            if (!have(body)) {
                ++lost;
                continue;
            }
            omamake::ThreadCut one = c;
            one.face = ref.value(QStringLiteral("face"), -1).toInt();
            one.fromEnd = ref.value(QStringLiteral("fromEnd")).toBool();
            out[body].push_back(one);
            ++faces;
        }
        // A thread made before, changed (2026-12-04): cut on its round face once that thread is taken off (face -1
        // until then; computeChamfer finds it).
        for (const QVariant &v : set.value(QStringLiteral("edits")).toList()) {
            const QVariantMap ref = v.toMap();
            const int body = ref.value(QStringLiteral("body")).toInt();
            if (!have(body)) {
                ++lost;
                continue;
            }
            omamake::ThreadCut one = c;
            one.face = -1;
            one.fromEnd = ref.value(QStringLiteral("fromEnd")).toBool();
            out[body].push_back(one);
            ++faces;
        }
    }
    if (out.empty()) {
        why = lost ? QStringLiteral("The picked holes and shafts aren't on the model any more.") : QStringLiteral("Pick the holes or shafts to thread.");
        return false;
    }
    return true;
}

bool Document::readChamfer(const QVariantMap &spec, ChamferJob &job, QString &why) const {
    if (spec.value(QStringLiteral("thread")).toBool()) {
        job.thread = true;
        // The body a thread is being changed on is shown as its plain one while the tool is open (threadEditBegin): its
        // own number still counts as on the model (2026-12-06: the preview said "aren't on the model any more" and
        // showed the smooth bore; Done, after the swap back, worked).
        const int editing = m_threadEdit.plain ? m_threadEdit.body : 0;
        if (!readThread(spec, job.threads, job.faces, job.lost, [this, editing](int b) { return m_bodies.count(b) > 0 || (editing && b == editing); }, why))
            return false;
        for (const auto &[body, list] : job.threads) {
            job.perBody[body];                       // the bodies it works on (the rewind and the counts read these)
            const int shown = body == editing ? m_threadEdit.plain : body;
            job.names[body] = m_bodies.count(shown) ? m_bodies.at(shown).name : QStringLiteral("a body");
        }
        for (const QVariant &sv : spec.value(QStringLiteral("sets")).toList())
            for (const QVariant &v : sv.toMap().value(QStringLiteral("edits")).toList()) {
                const QVariantMap ref = v.toMap();
                const int body = ref.value(QStringLiteral("body")).toInt();
                if (!job.threads.count(body))
                    continue;
                if (job.edits.count(body)) {
                    why = QStringLiteral("One thread a body is changed at a time.");
                    return false;
                }
                const int step = ref.value(QStringLiteral("step")).toInt(), set = ref.value(QStringLiteral("set")).toInt(),
                          face = ref.value(QStringLiteral("face")).toInt();
                ThreadEdit e;
                // A thread Fit built (2026-12-06): filled back to its plain wall, then cut as asked.
                e.fit = fitThreadRecord(step, set);
                if (!e.fit.isEmpty()) {
                    QVariantMap fset, fsite;
                    if (face != 0 || !fitThreadSet(e.fit, fset, fsite) || !threadSpanOf(fset, fsite, e.span)) {
                        why = QStringLiteral("The thread it changes isn't there any more.");
                        return false;
                    }
                    e.plain = plainFor(QStringLiteral("%1:%2:%3:%4").arg(body).arg(step).arg(set).arg(face));
                    job.edits[body] = e;
                    continue;
                }
                const QJsonObject old = (step >= 0 && step < int(m_actions.size()) ? m_actions[step].toObject() : QJsonObject())
                                            .value(QStringLiteral("spec")).toObject()
                                            .value(QStringLiteral("sets")).toArray().at(set).toObject();
                const QJsonArray all = [&] {
                    QJsonArray l = old.value(QStringLiteral("faces")).toArray();
                    for (const QJsonValue &e : old.value(QStringLiteral("edits")).toArray())
                        l.append(e);
                    return l;
                }();
                if (face < 0 || face >= all.size() || !threadSpanOf(old.toVariantMap(), all[face].toObject().value(QStringLiteral("site")).toObject().toVariantMap(), e.span)) {
                    why = QStringLiteral("The thread it changes isn't there any more.");
                    return false;
                }
                e.before = threadBefore(step, set, face, why);
                if (!e.before)
                    return false;
                e.plain = plainFor(QStringLiteral("%1:%2:%3:%4").arg(body).arg(step).arg(set).arg(face));
                e.untouched = threadUntouched(step, set, face, body);
                job.edits[body] = e;
            }
        // A preview while the tool shows the plain body: worked on, and shown in place of, that plain body.
        if (editing && job.threads.count(editing) && m_bodies.count(m_threadEdit.plain)) {
            const int plain = m_threadEdit.plain;
            const auto move = [&](auto &map) {
                const auto it = map.find(editing);
                if (it == map.end())
                    return;
                auto value = std::move(it->second);
                map.erase(it);
                map[plain] = std::move(value);
            };
            move(job.threads), move(job.perBody), move(job.names), move(job.edits);
            // The preview cuts straight on the face (only Done's computeChamfer finds it): the one found when shown.
            for (omamake::ThreadCut &c : job.threads[plain])
                if (c.face < 0)
                    c.face = m_threadEdit.round;
        }
        return true;
    }
    const QString corner = spec.value(QStringLiteral("corner")).toString();
    // Blend makes Fusion's result: on the owner's check (2026-12-10) Fusion's Blend corner is the same flat corner face
    // as its Chamfer corner, so both engines are asked for the Chamfer corner (the curved Blend surface is not used).
    job.corner = corner == QLatin1String("miter") ? omamake::ChamferCorner::Miter : omamake::ChamferCorner::Chamfer;
    const QVariantList sets = spec.value(QStringLiteral("sets")).toList();
    std::map<int, std::set<int>> taken;          // an edge in two sets: the first set's
    for (int k = 0; k < sets.size(); ++k) {
        const QVariantMap set = sets[k].toMap();
        const QString type = set.value(QStringLiteral("type")).toString();
        const int kind = type == QLatin1String("two") ? 1 : type == QLatin1String("angle") ? 2 : type == QLatin1String("radius") ? 3
                       : type == QLatin1String("chord") ? 4 : 0;
        if (k == 0)
            job.round = kind >= 3;
        else if (job.round != (kind >= 3)) {
            why = QStringLiteral("A step's sets are all chamfers or all fillets.");
            return false;
        }
        const double d1 = set.value(QStringLiteral("d1")).toDouble();
        const double d2 = kind == 1 ? set.value(QStringLiteral("d2")).toDouble() : d1;
        const double angle = set.value(QStringLiteral("angle"), 45.0).toDouble();
        if (!(d1 > 0) || (kind == 1 && !(d2 > 0))) {
            why = kind == 3 ? QStringLiteral("A fillet's radius must be more than 0.") : kind == 4 ? QStringLiteral("A fillet's chord length must be more than 0.")
                            : QStringLiteral("A chamfer's distance must be more than 0.");
            return false;
        }
        if (kind == 2 && !(angle > 0 && angle < 90)) {
            why = QStringLiteral("A chamfer's angle must be between 0 and 90 degrees.");
            return false;
        }
        std::map<int, std::vector<int>> picked;
        const auto addRef = [&](const QVariant &v) {
            const QVariantMap ref = v.toMap();
            const int body = ref.value(QStringLiteral("body")).toInt();
            const int e = findEdge(body, ref.value(QStringLiteral("edge"), -1).toInt(), ref.value(QStringLiteral("at")).toList());
            if (e < 0) {
                ++job.lost;
                return;
            }
            picked[body].push_back(e);
        };
        for (const QVariant &v : set.value(QStringLiteral("edges")).toList())
            addRef(v);
        for (const QVariant &v : set.value(QStringLiteral("faces")).toList()) {
            const QVariantMap ref = v.toMap();
            const int body = ref.value(QStringLiteral("body")).toInt();
            const std::vector<int> around = m_bodies.count(body) ? m_engine->faceEdges(omamake::BodyId(body), ref.value(QStringLiteral("face")).toInt())
                                                                 : std::vector<int>{};
            if (around.empty())
                ++job.lost;
            for (const int e : around)
                picked[body].push_back(e);
        }
        for (const QVariant &f : set.value(QStringLiteral("features")).toList())
            for (const QVariant &v : f.toMap().value(QStringLiteral("edges")).toList())
                addRef(v);
        // Points (GB-053): each by itself (no chains), after the edges.
        std::map<int, std::vector<int>> points;
        for (const QVariant &v : set.value(QStringLiteral("points")).toList()) {
            const QVariantMap ref = v.toMap();
            const int body = ref.value(QStringLiteral("body")).toInt();
            const int p = findPoint(body, ref.value(QStringLiteral("point"), -1).toInt(), ref.value(QStringLiteral("at")).toList());
            if (p < 0) {
                ++job.lost;
                continue;
            }
            points[body].push_back(p);
        }
        for (auto &[body, list] : points) {
            const omamake::Mesh &m = bodyMesh(body);
            for (const int p : list) {
                if (!taken[body].insert(-2 - p).second)
                    continue;
                omamake::ChamferEdge c;
                c.point = p;
                c.set = k;
                c.kind = kind;
                c.d1 = d1;
                c.d2 = d1;
                c.angle = angle;
                job.perBody[body].push_back(c);
                if (std::size_t(p) * 3 + 2 < m.points.size()) {
                    const std::array<double, 3> at{m.points[std::size_t(p) * 3], m.points[std::size_t(p) * 3 + 1], m.points[std::size_t(p) * 3 + 2]};
                    job.where[body][-1 - p] = inchesAt(at);
                }
            }
            job.names[body] = m_bodies.count(body) ? m_bodies.at(body).name : QStringLiteral("a body");
        }
        const bool chain = set.value(QStringLiteral("chain"), true).toBool();
        for (auto &[body, list] : picked) {
            if (chain)
                list = m_engine->tangentChain(omamake::BodyId(body), list);
            const omamake::Mesh &m = bodyMesh(body);
            for (const int e : list) {
                if (!taken[body].insert(e).second)
                    continue;
                omamake::ChamferEdge c;
                c.edge = e;
                c.set = k;
                c.kind = kind;
                c.d1 = d1;
                c.d2 = d2;
                c.angle = angle;
                c.flip = set.value(QStringLiteral("flip")).toBool();
                job.perBody[body].push_back(c);
                if (std::size_t(e) < m.edges.size())
                    job.where[body][e] = inchesAt(lineMiddle(m.edges[std::size_t(e)]));
            }
            job.names[body] = m_bodies.count(body) ? m_bodies.at(body).name : QStringLiteral("a body");
        }
    }
    if (job.perBody.empty()) {
        why = job.lost ? QStringLiteral("The picked edges aren't on the model any more.") : (job.round ? QStringLiteral("Pick the edges (or points) to fillet.") : QStringLiteral("Pick the edges (or points) to chamfer."));
        return false;
    }
    return true;
}

Document::ChamferResult Document::computeChamfer(const ChamferJob &job) const {
    ChamferResult r;
    if (job.thread) {
        for (const auto &[body, cuts] : job.threads) {
            r.edges += int(cuts.size());
            std::string why;
            const auto t0 = std::chrono::steady_clock::now();
            // Changing a thread made before (2026-12-04): that thread taken off (as the tool showed it, or now), then
            // the new one cut on its round face as on any.
            omamake::BodyId on = omamake::BodyId(body);
            std::vector<omamake::ThreadCut> here = cuts;
            const auto edit = job.edits.find(body);
            if (edit != job.edits.end()) {
                const ThreadEdit &e = edit->second;
                on = e.plain ? omamake::BodyId(e.plain)
                   : !e.fit.isEmpty() ? fitPlain(omamake::BodyId(body), e.fit, why)
                                      : plainAgain(omamake::BodyId(body), omamake::BodyId(e.before), e.span, e.untouched, why);
                const int round = on ? roundFaceAgain(on, e.span) : -1;
                if (!on || round < 0) {
                    const QString name = job.names.count(body) ? job.names.at(body) : QStringLiteral("a body");
                    r.skipped << name;
                    r.notes << QStringLiteral("%1's thread couldn't be taken off to change it: %2.")
                                   .arg(name, on ? QStringLiteral("its round face isn't there") : QString::fromStdString(why));
                    continue;
                }
                for (omamake::ThreadCut &c : here)
                    if (c.face < 0)
                        c.face = round;
                r.plains[body] = int(on);
            }
            const omamake::BodyId made = m_engine->thread(on, here, why);
            const auto t1 = std::chrono::steady_clock::now();
            const QString name = job.names.count(body) ? job.names.at(body) : QStringLiteral("a body");
            if (!made) {
                r.skipped << name;
                r.notes << QStringLiteral("%1 couldn't be threaded: %2.").arg(name, QString::fromStdString(why));
                continue;
            }
            r.swaps.push_back({body, int(made)});
            r.meshes[int(made)] = m_engine->mesh(made);
            std::fprintf(stderr, "done: threaded %.2f s, meshed %.2f s (%zu triangles)\n", std::chrono::duration<double>(t1 - t0).count(),
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - t1).count(), r.meshes[int(made)].indices.size() / 3);
        }
        return r;
    }
    for (const auto &[body, edges] : job.perBody) {
        for (const auto &e : edges)
            ++(e.point >= 0 ? r.points : r.edges);
        omamake::ChamferReport rep;
        const omamake::BodyId made = m_engine->chamfer(omamake::BodyId(body), edges, job.corner, rep);
        const QString name = job.names.count(body) ? job.names.at(body) : QStringLiteral("a body");
        const auto where = [&](int e) {
            QString at = QStringLiteral("?");
            const auto b = job.where.find(body);
            if (b != job.where.end()) {
                const auto w = b->second.find(e);
                if (w != b->second.end())
                    at = w->second;
            }
            return name + (e < 0 ? QStringLiteral("'s point at ") : QStringLiteral("'s edge at ")) + at;
        };
        if (!made) {
            for (const auto &e : edges)
                r.skipped << where(e.point >= 0 ? -1 - e.point : e.edge);
            r.notes << (job.round ? QStringLiteral("%1 couldn't be filleted: %2.") : QStringLiteral("%1 couldn't be chamfered: %2.")).arg(name, QString::fromStdString(rep.note.empty() ? m_engine->whyNot() : rep.note));
            continue;
        }
        r.swaps.push_back({body, int(made)});
        r.meshes[int(made)] = m_engine->mesh(made);
        for (const int e : rep.ranThrough)
            r.ranThrough << where(e);
        for (const int e : rep.skipped)
            r.skipped << where(e);
        if (!rep.note.empty())
            r.notes << QString::fromStdString(rep.note);
    }
    return r;
}

// The same reason for many bodies said once, with the bodies named up to three ("Body1, Body2, Body3 and 19 more
// couldn't be threaded: ..."), and two reasons at most: one line a toast can be read in (owner, 2026-11-20: "a
// hugely long toast message about it I couldn't read fast enough"). The whole list stays in the log.
static QString shortNotes(const QStringList &notes) {
    for (const QString &n : notes)
        qInfo().noquote() << "note:" << n;
    QStringList order;
    std::map<QString, std::pair<QString, QStringList>> byWhy;   // the reason: (how it's put, the names)
    for (const QString &n : notes) {
        static const QRegularExpression named(QStringLiteral("^(.+?) (couldn't be (?:threaded|filleted|chamfered)): (.*)$"));
        const QRegularExpressionMatch m = named.match(n);
        const QString key = m.hasMatch() ? m.captured(2) + QStringLiteral(": ") + m.captured(3) : n;
        if (!byWhy.count(key))
            order << key;
        auto &[put, names] = byWhy[key];
        put = m.hasMatch() ? key : n;
        if (m.hasMatch())
            names << m.captured(1);
    }
    QStringList out;
    for (int i = 0; i < order.size() && i < 2; ++i) {
        const auto &[put, names] = byWhy.at(order[i]);
        QString said = put;
        if (said.size() > 160)
            said = said.left(157).trimmed() + QStringLiteral("...");
        if (!names.isEmpty()) {
            QString who = names.mid(0, 3).join(QStringLiteral(", "));
            if (names.size() > 3)
                who += QStringLiteral(" and %1 more").arg(names.size() - 3);
            said = who + QLatin1Char(' ') + said;
        }
        out << said;
    }
    if (order.size() > 2)
        out << QStringLiteral("(%1 more reasons in the log.)").arg(order.size() - 2);
    return out.join(QLatin1Char(' '));
}

QVariantMap Document::applyChamfer(ChamferResult &&r, const QVariantMap &given, int lost) {
    // Each face it works on kept by where it is too (faceWhere), from the body before it changes: so either engine
    // finds them again when the design is rebuilt (replayChamfer), whichever numbered them.
    QVariantMap spec = given;
    {
        QVariantList sets;
        for (const QVariant &sv : spec.value(QStringLiteral("sets")).toList()) {
            QVariantMap set = sv.toMap();
            QVariantList faces;
            for (const QVariant &fv : set.value(QStringLiteral("faces")).toList()) {
                QVariantMap ref = fv.toMap();
                const QJsonObject where = faceWhere(ref.value(QStringLiteral("body")).toInt(), ref.value(QStringLiteral("face"), -1).toInt());
                if (!where.isEmpty())
                    ref.insert(QStringLiteral("where"), where.toVariantMap());
                // A thread's own axis, as the round face was before it (owner, 2026-12-04: every face a thread makes
                // known as that thread's, in both engines; threadTagsOf finds them from this).
                omamake::ThreadSite site;
                if (spec.value(QStringLiteral("thread")).toBool() && m_bodies.count(ref.value(QStringLiteral("body")).toInt())
                    && m_engine->threadSite(omamake::BodyId(ref.value(QStringLiteral("body")).toInt()), ref.value(QStringLiteral("face"), -1).toInt(),
                                            ref.value(QStringLiteral("fromEnd")).toBool(), site))
                    ref.insert(QStringLiteral("site"), QVariantMap{{QStringLiteral("p"), QVariantList{site.axisPoint[0], site.axisPoint[1], site.axisPoint[2]}},
                                                                   {QStringLiteral("d"), QVariantList{site.axisDir[0], site.axisDir[1], site.axisDir[2]}},
                                                                   {QStringLiteral("r"), site.radius}, {QStringLiteral("length"), site.length},
                                                                   {QStringLiteral("internal"), site.internal},
                                                                   {QStringLiteral("openStart"), site.openStart}, {QStringLiteral("openEnd"), site.openEnd},
                                                                   {QStringLiteral("seam"), QVariantList{site.seamDir[0], site.seamDir[1], site.seamDir[2]}}});
                faces << ref;
            }
            set.insert(QStringLiteral("faces"), faces);
            sets << set;
        }
        spec.insert(QStringLiteral("sets"), sets);
    }
    const bool round = filletSpec(spec);
    const bool threads = spec.value(QStringLiteral("thread")).toBool();
    QString issue;
    if (threads && !r.skipped.isEmpty())
        issue = QStringLiteral("Not threaded: %1.").arg(r.skipped.join(QStringLiteral("; ")));
    else if (!r.skipped.isEmpty())
        issue = QStringLiteral("Left sharp (couldn't be built even running through): %1.").arg(r.skipped.join(QStringLiteral("; ")));
    if (lost)
        issue += (issue.isEmpty() ? QString() : QStringLiteral(" ")) + QStringLiteral("%1 picked part(s) weren't on the model any more.").arg(lost);
    if (r.swaps.empty()) {
        QString why = r.notes.isEmpty() ? (threads ? QStringLiteral("Nothing could be threaded.") : round ? QStringLiteral("Nothing could be filleted.") : QStringLiteral("Nothing could be chamfered.")) : shortNotes(r.notes);
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why + QStringLiteral(" Nothing was changed.")}};
    }
    // OMAMAKE_THREAD_STAGES (test only): each part of putting it in the design, on the window's thread, timed.
    static const bool sayStages = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
    auto lap = std::chrono::steady_clock::now();
    const auto stage = [&](const char *what) {
        if (!sayStages)
            return;
        const auto now = std::chrono::steady_clock::now();
        std::fprintf(stderr, "done stage %s %.1f ms\n", what, std::chrono::duration<double, std::milli>(now - lap).count());
        lap = now;
    };
    for (auto &[id, mesh] : r.meshes)
        m_meshCache[id] = std::move(mesh);
    for (const auto &[was, now] : r.swaps)
        swapBody(was, omamake::BodyId(now), true);   // said once, below
    for (const auto &[body, plain] : r.plains)       // used now: no longer the tool's
        for (auto it = m_plainMade.begin(); it != m_plainMade.end();)
            it = it->second == plain ? m_plainMade.erase(it) : std::next(it);
    stage("bodies swapped");
    const int token = m_extrudeToken++;
    m_extrudeKeep[token] = r.swaps;
    QJsonArray swaps, plains;
    for (const auto &[was, now] : r.swaps)
        swaps.append(QJsonArray{was, now});
    for (const auto &[body, plain] : r.plains) {    // kept with the step: a later change of this thread starts from it
        m_extrudeKeep[token].push_back({plain, 0});
        plains.append(QJsonArray{body, plain});
    }
    QJsonObject action{{QStringLiteral("type"), threads ? QStringLiteral("thread") : round ? QStringLiteral("fillet") : QStringLiteral("chamfer")}, {QStringLiteral("token"), token},
                       {QStringLiteral("created"), QJsonArray{}}, {QStringLiteral("components"), QJsonArray{}},
                       {QStringLiteral("swaps"), swaps}, {QStringLiteral("body"), r.swaps.front().second},
                       {QStringLiteral("spec"), QJsonObject::fromVariantMap(spec)}};
    if (!plains.isEmpty())
        action.insert(QStringLiteral("plains"), plains);
    if (!issue.isEmpty()) {
        action.insert(QStringLiteral("issue"), QStringLiteral("yellow"));
        action.insert(QStringLiteral("issue_text"), issue);
    }
    // The summary: each set's edges and size, as a person set them (inches, as the app shows them).
    QStringList parts;
    const auto in = [](double mm) { return QString::number(mm / 25.4, 'g', 4) + QStringLiteral(" in"); };
    const QVariantList sets = spec.value(QStringLiteral("sets")).toList();
    for (const QVariant &v : sets) {
        const QVariantMap s = v.toMap();
        const QString type = s.value(QStringLiteral("type")).toString();
        const double d1 = s.value(QStringLiteral("d1")).toDouble();
        parts << (type == QLatin1String("chord") ? QStringLiteral("chord ") + in(d1)
                  : type == QLatin1String("two") ? in(d1) + QStringLiteral(" × ") + in(s.value(QStringLiteral("d2")).toDouble())
                  : type == QLatin1String("angle") ? in(d1) + QStringLiteral(" at %1°").arg(s.value(QStringLiteral("angle")).toDouble())
                                                   : in(d1));
    }
    const QString corner = spec.value(QStringLiteral("corner")).toString();
    QString what = QStringLiteral("%1 edge%2").arg(r.edges).arg(r.edges == 1 ? "" : "s");
    if (r.points)
        what = (r.edges ? what + QStringLiteral(" and ") : QString()) + QStringLiteral("%1 point%2").arg(r.points).arg(r.points == 1 ? "" : "s");
    QString summary = (round ? QStringLiteral("Fillet: %1, %2") : QStringLiteral("Chamfer: %1, %2")).arg(what, parts.join(QStringLiteral("; ")));
    if (threads) {          // "Thread: 2 holes, M6x1" (each set's name, as the list shows it)
        QStringList names;
        int holes = 0, shafts = 0;
        for (const QVariant &v : sets) {
            const QVariantMap s = v.toMap();
            names << s.value(QStringLiteral("name")).toString() + (s.value(QStringLiteral("modeled"), true).toBool() ? QString() : QStringLiteral(" (CNC)"));
            for (const QVariant &f : s.value(QStringLiteral("faces")).toList())
                ++(f.toMap().value(QStringLiteral("shaft")).toBool() ? shafts : holes);
        }
        QStringList count;
        if (holes)
            count << QStringLiteral("%1 hole%2").arg(holes).arg(holes == 1 ? "" : "s");
        if (shafts)
            count << QStringLiteral("%1 shaft%2").arg(shafts).arg(shafts == 1 ? "" : "s");
        summary = QStringLiteral("Thread: %1, %2").arg(count.join(QStringLiteral(" and ")), names.join(QStringLiteral("; ")));
        if (count.isEmpty())   // a thread made before, changed (2026-12-04)
            summary = QStringLiteral("Thread changed: %1").arg(names.join(QStringLiteral("; ")));
    } else if (corner == QLatin1String("miter") || corner == QLatin1String("blend"))
        summary += corner == QLatin1String("miter") ? QStringLiteral(", Miter corners") : QStringLiteral(", Blend corners");
    record(action, summary);
    stage("history recorded");
    refreshMesh();
    stage("model mesh made again");
    emit changed();
    stage("changed (interface)");
    emit structureChanged();
    stage("structure changed (interface)");
    QStringList note;
    if (!r.ranThrough.isEmpty())
        note << (round ? QStringLiteral("Too big for the faces beside them, so the round runs on through: %1.")
                       : QStringLiteral("Too big for the faces beside them, so the slope runs on through: %1.")).arg(r.ranThrough.join(QStringLiteral("; ")));
    if (threads && !r.notes.isEmpty()) {   // the reasons, said short (shortNotes); the full list stays on the step
        if (lost)
            note << QStringLiteral("%1 picked part(s) weren't on the model any more.").arg(lost);
        note << shortNotes(r.notes);
    } else {
        if (!issue.isEmpty())
            note << issue;
        note << r.notes;
    }
    return {{QStringLiteral("ok"), true}, {QStringLiteral("note"), note.join(QLatin1Char(' '))},
            {QStringLiteral("warn"), !issue.isEmpty()}};
}

QVariantMap Document::chamfer(const QVariantMap &spec) {
    if (m_working)
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("Still working on the last one.")}};
    threadEditEnd(true);   // a thread being changed: made from the design's body (the one taken off kept for it)
    ChamferJob job;
    QString why;
    if (!readChamfer(spec, job, why))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    ChamferResult r;
    {
        // GB-089 here too: a test's straight call (the window's thread) went round the guard, a runaway thread cut
        // took the system's memory and the desktop session with it (2026-11-20).
        const omamake::HeavyScope heavy;
        r = computeChamfer(job);
    }
    return applyChamfer(std::move(r), spec, job.lost);
}

// Delete Edge (owner, 2026-12-11; engine.h deleteEdges, heavy/deleteedge.cpp). Each picked edge's body gets a new body
// with those edges deleted and the faces either side joined into one surface; ONE history item, its old bodies kept
// for Ctrl+Z (as a fillet's). Every failure is said in full and logged; nothing is changed then.
QVariantMap Document::deleteEdges(const QVariantList &edges) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (m_working || m_importing)
        return no(QStringLiteral("Still working on the last one."));
    std::map<int, std::vector<std::array<double, 3>>> byBody;
    QJsonArray refs;
    for (const QVariant &v : edges) {
        const QVariantMap ref = v.toMap();
        const int body = ref.value(QStringLiteral("body")).toInt();
        const QVariantList at = ref.value(QStringLiteral("at")).toList();
        if (!m_bodies.count(body) || at.size() != 3)
            return no(QStringLiteral("A picked edge isn't on a body."));
        byBody[body].push_back({at[0].toDouble(), at[1].toDouble(), at[2].toDouble()});
        refs.append(QJsonObject::fromVariantMap(ref));
    }
    if (byBody.empty())
        return no(QStringLiteral("Pick the edges to delete first."));
    std::vector<std::pair<int, int>> swaps;   // old body, new body
    QStringList log;
    const auto t0 = std::chrono::steady_clock::now();
    for (const auto &[body, at] : byBody) {
        std::string why, said;
        omamake::BodyId made = 0;
        {
            const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
            made = m_engine->deleteEdges(omamake::BodyId(body), at, why, said);
        }
        std::fprintf(stderr, "engine: delete edge, body %d, %zu edge(s): %s\n%s\n", body, at.size(), made ? "made" : ("FAILED: " + why).c_str(), said.c_str());
        if (!made) {
            for (const auto &[old, now] : swaps)           // bodies already made for this call: let go, nothing changes
                m_engine->release(omamake::BodyId(now));
            return no(QStringLiteral("Couldn't delete %1: %2. Nothing was changed.")
                          .arg(at.size() == 1 ? QStringLiteral("that edge") : QStringLiteral("those edges"), QString::fromStdString(why)));
        }
        swaps.push_back({body, int(made)});
        log << QString::fromStdString(said);
    }
    for (const auto &[old, now] : swaps)
        swapBody(old, omamake::BodyId(now), true);
    const int token = m_extrudeToken++;
    m_extrudeKeep[token] = swaps;
    QJsonArray swapList;
    for (const auto &[old, now] : swaps)
        swapList.append(QJsonArray{old, now});
    const int n = int(edges.size());
    record({{QStringLiteral("type"), QStringLiteral("delete_edge")}, {QStringLiteral("token"), token},
            {QStringLiteral("created"), QJsonArray{}}, {QStringLiteral("components"), QJsonArray{}},
            {QStringLiteral("swaps"), swapList}, {QStringLiteral("body"), swaps.front().second},
            {QStringLiteral("spec"), QJsonObject{{QStringLiteral("edges"), refs}}}},
           QStringLiteral("Delete Edge: %1 edge%2").arg(n).arg(n == 1 ? "" : "s"));
    refreshMesh();
    emit changed();
    emit structureChanged();
    std::fprintf(stderr, "engine: delete edge done in %.0f ms\n", std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    return {{QStringLiteral("ok"), true}, {QStringLiteral("note"), QString()}};
}

QVariantMap Document::chamferInBackground(const QVariantMap &spec) {
    if (m_working || m_importing)
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("Still working on the last one.")}};
    threadEditEnd(true);   // a thread being changed: made from the design's body (the one taken off kept for it)
    ChamferJob job;
    QString why;
    if (!readChamfer(spec, job, why))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}};
    // Made ahead, from this very preview and spec, its bodies still as they were: taken (or waited for).
    if (job.thread && m_doneAhead.gen == m_previewGen && m_doneAhead.key == QJsonDocument(QJsonObject::fromVariantMap(spec)).toJson(QJsonDocument::Compact) &&
        !m_doneAhead.failed && std::all_of(job.threads.begin(), job.threads.end(), [this](const auto &t) { return m_bodies.count(t.first) > 0; }) &&
        // Not one made on a thread's plain body while it was being changed (2026-12-06: its bodies are the plain one's,
        // shown till Done swapped the design's back; taken, the thread came out unchanged): made again from it here.
        !m_doneAhead.onPlain) {
        m_working = true;
        m_workingWhat = QStringLiteral("Working");
        emit workingChanged();
        if (m_doneAhead.ready) {
            std::fprintf(stderr, "done: made ahead, taken\n");
            finishAhead(spec);
        } else {
            std::fprintf(stderr, "done: being made ahead, waited for\n");
            m_doneWaiting = true;
            m_doneWaitingSpec = spec;
        }
        return {{QStringLiteral("ok"), true}};
    }
    ++m_previewGen;                     // a preview still running is no use now: stopped, its cores free for this
    if (m_previewCancel)
        *m_previewCancel = true;
    m_previewCancel.reset();
    m_doneAhead = {};
    m_working = true;
    m_workingWhat = QStringLiteral("Working");
    emit workingChanged();
    runChamfer(std::move(job), spec);
    return {{QStringLiteral("ok"), true}};
}

void Document::finishAhead(const QVariantMap &spec) {
    ++m_previewGen;
    m_previewCancel.reset();
    DoneAhead ahead = std::move(m_doneAhead);
    m_doneAhead = {};
    m_doneWaiting = false;
    const auto clicked = std::chrono::steady_clock::now();
    QThread *worker = QThread::create([this, ahead = std::move(ahead), spec, clicked]() mutable {
        const omamake::HeavyScope heavy;   // GB-089
        ChamferResult r = std::move(ahead.result);
        std::vector<int> bodies;
        for (const auto &[body, bytes] : ahead.solids)
            bodies.push_back(body);
        for (const auto &[body, same] : ahead.shared)
            bodies.push_back(body);
        for (const int body : bodies) {
            const omamake::BodyId made = ahead.shared.count(body) ? m_engine->takeShared(ahead.shared.at(body)) : m_engine->loadBody(ahead.solids.at(body));
            if (!made) {
                r.skipped << QStringLiteral("a body");
                r.notes << QStringLiteral("The threaded body couldn't be taken over.");
                r.meshes.erase(body);
                continue;
            }
            r.swaps.push_back({body, int(made)});
            r.meshes[int(made)] = std::move(r.meshes[body]);
            r.meshes.erase(body);
        }
        std::fprintf(stderr, "done: made ahead in %.2f s, taken over in %.2f s\n", ahead.seconds,
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - clicked).count());
        QMetaObject::invokeMethod(this, [this, r = std::move(r), spec, seconds = ahead.seconds, clicked, lost = ahead.lost]() mutable {
            m_working = false;
            emit workingChanged();
            QVariantMap result = applyChamfer(std::move(r), spec, lost);
            std::fprintf(stderr, "done: put in the design %.2f s from taking it\n",
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - clicked).count());
            result.insert(QStringLiteral("seconds"), seconds);
            const auto f0 = std::chrono::steady_clock::now();
            emit chamferFinished(result);
            if (std::getenv("OMAMAKE_THREAD_STAGES"))
                std::fprintf(stderr, "done stage finished (the tool's handlers) %.1f ms\n",
                             std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - f0).count());
            giveBackOffUiThread("Done");
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

// Freed memory handed back once Done is in (the preview, the made-ahead copy and the step's scratch all let go by
// then; owner, 2026-11-24: every step of Thread, holes too), on a worker of its own: a trim of a few GB can take
// 50 ms, never on the window's thread (no hitch as the Timeline slides).
static void giveBackOffUiThread(const char *after) {
    QThreadPool::globalInstance()->start(guarded("memory given back", [after] { omamake::giveMemoryBack(after); }));
}

void Document::runChamfer(ChamferJob job, const QVariantMap &spec) {
    const auto clicked = std::chrono::steady_clock::now();
    QThread *worker = QThread::create([this, job = std::move(job), spec, clicked] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        QElapsedTimer clock;
        clock.start();
        const double started = std::chrono::duration<double>(std::chrono::steady_clock::now() - clicked).count();
        ChamferResult r = computeChamfer(job);
        const double seconds = clock.elapsed() / 1000.0;
        std::fprintf(stderr, "done: the engine's work %.2f s (started %.2f s after the click)\n", seconds, started);
        QMetaObject::invokeMethod(this, [this, r = std::move(r), spec, seconds, lost = job.lost, clicked]() mutable {
            const auto back = std::chrono::steady_clock::now();
            m_working = false;
            emit workingChanged();
            QVariantMap result = applyChamfer(std::move(r), spec, lost);
            std::fprintf(stderr, "done: put in the design (meshed, history) %.2f s; %.2f s from the click\n",
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - back).count(),
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - clicked).count());
            result.insert(QStringLiteral("seconds"), seconds);
            emit chamferFinished(result);
            giveBackOffUiThread("Done");
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->start();
}

QVariantList Document::chamferPicked(const QVariantMap &spec) const {
    QVariantList out;
    for (const QVariant &v : spec.value(QStringLiteral("sets")).toList()) {
        QVariantMap one;
        one.insert(QStringLiteral("sets"), QVariantList{v});
        ChamferJob job;
        QString why;
        QVariantList edges;
        if (readChamfer(one, job, why))
            for (const auto &[body, list] : job.perBody) {
                int first = -1;
                for (std::size_t i = 0; i < m_edgeBody.size(); ++i)
                    if (m_edgeBody[i] == body) {
                        first = int(i);
                        break;
                    }
                if (first >= 0)
                    for (const auto &c : list)
                        if (c.point < 0)
                            edges << first + c.edge;
            }
        out << QVariant(edges);
    }
    return out;
}

QVariantList Document::chamferFrame(const QVariantMap &spec) const {
    QVariantList out;
    for (const QVariant &v : spec.value(QStringLiteral("sets")).toList()) {
        QVariantMap one;
        one.insert(QStringLiteral("sets"), QVariantList{v});
        ChamferJob job;
        QString why;
        QVariantMap frame{{QStringLiteral("ok"), false}};
        if (readChamfer(one, job, why)) {
            const auto &[body, list] = *job.perBody.begin();
            // The set's first picked edge (the one its boxes sit on), worked out with the set's own sizes, `at`
            // along it (halfway unless the set says); with "candidates": n, the same at n spots along it too,
            // for ChamferTool to put the boxes on the one in front (owner, 2026-11-09, GB-050).
            // Candidates on each of the set's edges (a picked face's rims: the one nearer the eye may be either).
            const QVariantMap set = v.toMap();
            omamake::ChamferEdge first = list.front();
            // atEdge: an edge's number, or -2 - a point's (GB-053); -1 none.
            const auto atOf = [](const omamake::ChamferEdge &c) { return c.point >= 0 ? -2 - c.point : c.edge; };
            const int onEdge = set.value(QStringLiteral("atEdge"), -1).toInt();
            for (const omamake::ChamferEdge &c : list)
                if (onEdge != -1 && atOf(c) == onEdge)
                    first = c;
            first.at = set.value(QStringLiteral("at"), 0.5).toDouble();
            const int n = std::clamp(set.value(QStringLiteral("candidates"), 0).toInt(), 0, 64);
            std::vector<omamake::ChamferEdge> ask{first};
            const std::size_t edges = std::min<std::size_t>(list.size(), 12);
            const int each = n > 0 ? std::max(4, n * 3 / int(edges + 2)) : 0;
            for (std::size_t i = 0; i < edges; ++i)
                for (int k = 0; k < (list[i].point >= 0 ? std::min(each, 1) : each); ++k) {     // a point: one spot
                    omamake::ChamferEdge c = list[i];
                    c.at = (k + 0.5) / each;
                    ask.push_back(c);
                }
            const std::vector<std::vector<double>> s = m_engine->chamferSections(omamake::BodyId(body), ask);
            if (!s.empty() && s[0].size() == 9)
                frame = {{QStringLiteral("ok"), true}, {QStringLiteral("at"), first.at}, {QStringLiteral("atEdge"), atOf(first)}, {QStringLiteral("edge"), xyz(&s[0][0])},
                         {QStringLiteral("end1"), xyz(&s[0][3])}, {QStringLiteral("end2"), xyz(&s[0][6])}, {QStringLiteral("point"), first.point >= 0}};
            if (n > 0) {
                QVariantList spots;
                for (std::size_t k = 1; k < s.size(); ++k)
                    if (s[k].size() == 9)
                        spots << QVariantMap{{QStringLiteral("ok"), true}, {QStringLiteral("at"), ask[k].at}, {QStringLiteral("atEdge"), atOf(ask[k])}, {QStringLiteral("edge"), xyz(&s[k][0])},
                                             {QStringLiteral("end1"), xyz(&s[k][3])}, {QStringLiteral("end2"), xyz(&s[k][6])}, {QStringLiteral("point"), ask[k].point >= 0}};
                frame.insert(QStringLiteral("candidates"), spots);
            }
        }
        out << frame;
    }
    return out;
}

QVariantList Document::featureEdgeRefs(int step) const {
    QVariantList out;
    if (step < 0 || step >= m_actions.size())
        return out;
    const QJsonObject a = m_actions[step].toObject();
    // What the step made from what (solid pairs): kept for undo while it is this session's, else the
    // opened file's rebuilt states either side of it, paired by body name (a changed body keeps its name).
    std::vector<std::pair<int, int>> pairs;
    const auto kept = m_extrudeKeep.find(a.value(QStringLiteral("token")).toInt(-1));
    if (kept != m_extrudeKeep.end() && a.contains(QStringLiteral("token"))) {
        pairs = kept->second;
        for (const QJsonValue &c : a.value(QStringLiteral("created")).toArray())
            pairs.push_back({0, c.toInt()});
    } else if (const Built *before = builtAt(step), *after = builtAt(step + 1); before && after) {
        for (const auto &[id, named] : after->bodies) {
            if (before->bodies.count(id))
                continue;
            int was = 0;
            for (const auto &[bid, bn] : before->bodies)
                if (bn.name == named.name && !after->bodies.count(bid))
                    was = bid;
            pairs.push_back({was, id});
        }
    }
    std::set<std::pair<int, int>> seen;
    for (const auto &[body, named] : m_bodies) {
        const omamake::Mesh &m = bodyMesh(body);
        for (const auto &[was, now] : pairs)
            if (now)                         // (body, 0): joined into another (joinAll), no solid of its own after
            for (const int e : m_engine->featureEdges(omamake::BodyId(body), omamake::BodyId(was), omamake::BodyId(now)))
                if (std::size_t(e) < m.edges.size() && seen.insert({body, e}).second)
                    out << QVariantMap{{QStringLiteral("body"), body}, {QStringLiteral("edge"), e},
                                       {QStringLiteral("at"), xyz(lineMiddle(m.edges[std::size_t(e)]).data())}};
    }
    return out;
}

void Document::setPreviewPieces(const QVariantList &geometries) {
    m_previewPieces.clear();
    for (const QVariant &v : geometries)
        m_previewPieces.emplace_back(qobject_cast<MeshGeometry *>(v.value<QObject *>()));
}

void Document::previewPiecesShown(int set) {
    m_previewShownSet = set;
    PreviewWaiting w = std::move(m_previewWaiting);
    m_previewWaiting = {};
    if (w.set != set || w.gen != m_previewGen || w.hand != m_previewHandGen)
        return;                          // a newer one came meanwhile: it's announced when shown
    if (w.putEdges)
        w.putEdges();
    // The other set let go of (its memory; never shown again before it's filled anew).
    const int other = set == 0 ? 1 : 0;
    for (int i = 0; i < kPreviewPieces; ++i)
        if (const QPointer<MeshGeometry> &g = m_previewPieces[std::size_t(other * kPreviewPieces + i)])
            g->setPacked(MeshGeometry::Packed{});
    m_chamferLook = std::move(*w.looks);
    m_previewExact = w.exact;
    emit chamferPreviewReady(w.any, w.notes);
}

void Document::chamferPreview(const QVariantMap &spec, MeshGeometry *faces, MeshGeometry *edges) {
    if (m_doneWaiting) {          // Done is waiting for the one made ahead: left to finish
        emit chamferPreviewReady(false, QString());
        return;
    }
    const int gen = ++m_previewGen;
    // The one still working is out of date now: stopped, so this one goes first (and its memory is freed).
    if (m_previewCancel)
        *m_previewCancel = true;
    m_previewCancel = std::make_shared<std::atomic_bool>(false);
    const omamake::CancelFlag cancel = m_previewCancel;
    m_doneAhead = {};
    m_doneAhead.gen = gen;
    m_doneAhead.key = QJsonDocument(QJsonObject::fromVariantMap(spec)).toJson(QJsonDocument::Compact);
    m_doneAhead.onPlain = m_threadEdit.plain != 0;
    ChamferJob job;
    QString why;
    if (m_working || m_importing || !readChamfer(spec, job, why)) {
        m_doneAhead.failed = true;
        emit chamferPreviewReady(false, why);           // the last preview (and its look) stay up
        return;
    }
    // Holes threaded show at once (owner, 2026-11-20: a hole added or taken away on screen in under 0.25 s): the
    // bodies as drawn, each picked wall swapped for a low poly threaded insert (the engine's, made once a size);
    // the exact preview follows from the worker below.
    bool instant = false;
    const auto lap0 = std::chrono::steady_clock::now();
    const auto ms = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    if (job.thread && !job.threads.empty()) {
        std::map<int, ChamferLook> made;
        instant = true;
        for (const auto &[body, cuts] : job.threads) {
            omamake::Mesh shown;
            if (!m_bodies.count(body) || !m_engine->threadInstant(omamake::BodyId(body), cuts, bodyMesh(body), shown)) {
                instant = false;
                break;
            }
            made[body] = lookOf(std::move(shown));
        }
        if (instant) {
            const auto lap1 = std::chrono::steady_clock::now();
            std::map<int, omamake::Mesh> instead;
            for (const auto &[body, look] : made)
                instead[body] = look.mesh;
            const omamake::Mesh out = modelWith(instead);
            const auto lap2 = std::chrono::steady_clock::now();
            if (faces)
                faces->setMesh(out);
            if (edges)
                edges->setMesh(out);
            m_previewWaiting = {};
            m_previewShownSet = -1;
            emit previewSingle();
            const auto lap3 = std::chrono::steady_clock::now();
            m_chamferLook = std::move(made);
            m_previewExact = false;
            emit chamferPreviewReady(true, QString());
            std::fprintf(stderr, "thread: instant shown: engine + look %.1f ms, model %.1f ms, handed to the view %.1f ms, signal %.1f ms\n",
                         ms(lap0, lap1), ms(lap1, lap2), ms(lap2, lap3), ms(lap3, std::chrono::steady_clock::now()));
        }
    }
    // Its own engine, so the window's stays free: the bodies go across as their exact solids (the same
    // numbering of edges and faces), and only what the chamfer leaves comes back, as meshes.
    // Lite: the bodies themselves, shared (shareBody): the geometry shown, nothing saved or copied.
    std::map<int, std::string> solids;
    std::map<int, std::shared_ptr<const void>> shared;
    const auto lap4 = std::chrono::steady_clock::now();
    for (const auto &[body, list] : job.perBody)
        if (auto same = m_engine->shareBody(omamake::BodyId(body)))
            shared[body] = std::move(same);
        else
            solids[body] = m_engine->saveBody(omamake::BodyId(body));
    if (instant)
        std::fprintf(stderr, "thread: instant: the exact one's bodies saved in %.1f ms\n", ms(lap4, std::chrono::steady_clock::now()));
    const bool lite = m_engine->name().rfind("Lite", 0) == 0;
    QPointer<Document> self(this);
    QPointer<MeshGeometry> f(faces), e(edges);
    QThread *worker = QThread::create([self, gen, lite, instant, job = std::move(job), solids = std::move(solids), shared = std::move(shared), f, e, cancel] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        const omamake::CancelScope dropped(cancel);
        auto engine = lite ? omamake::makeLiteEngine() : omamake::makeHeavyEngine();
        const auto post = [self, gen, f, e](std::map<int, ChamferLook> made, QStringList notes, bool any, bool exact) {
            if (self.isNull())
                return;
            QMetaObject::invokeMethod(self.data(), [self, gen, made = std::move(made), notes, any, f, e, exact]() mutable {
                if (self.isNull() || self->m_previewGen != gen)
                    return;
                if (!any) {
                    // Nothing could be built (the bevels would take the whole body, say): the last preview stays up,
                    // with why (owner, 2026-11-09).
                    emit self->chamferPreviewReady(false, notes.join(QStringLiteral("; ")));
                    return;
                }
                // The whole model as it would be: the chamfered bodies' meshes in place of their own. Joined and packed
                // for the screen on a pool thread (owner, 2026-11-24: on 22 shafts this held the window about 200 ms
                // as the preview came in): the worker holds every part jointly (SharedMesh, the looks moved into its
                // own copy), so nothing it reads can go away; the window keeps drawing the last preview meanwhile.
                auto looks = std::make_shared<std::map<int, ChamferLook>>(std::move(made));
                std::vector<std::shared_ptr<const omamake::Mesh>> held;
                std::vector<const omamake::Mesh *> parts;
                for (const auto &[body, named] : self->m_bodies) {
                    if (self->m_shownSet && !self->m_shown.count(body))
                        continue;
                    if (const auto mine = looks->find(body); mine != looks->end()) {
                        parts.push_back(&mine->second.mesh);
                    } else {
                        held.push_back(self->sharedBodyMesh(body));
                        parts.push_back(held.back().get());
                    }
                }
                const std::uint64_t hand = ++self->m_previewHandGen;
                const bool facesLines = f && f->lines(), edgesLines = e && e->lines();
                const bool canPieces = self->m_previewPieces.size() == std::size_t(2 * kPreviewPieces) && !facesLines;
                const auto h0 = std::chrono::steady_clock::now();
                QThreadPool::globalInstance()->start(guarded("parts drawn", [self, gen, hand, looks, held = std::move(held), parts = std::move(parts),
                                                      facesLines, edgesLines, canPieces, f, e, notes, any, exact, h0] {
                    const omamake::Mesh out = Document::joinParts(parts);
                    // Over about 4 MB: in pieces of about 3 MB, at most kPreviewPieces (bigger pieces past that).
                    constexpr std::size_t kPiece = 3u << 20;
                    const std::size_t bytes = out.positions.size() * 8 + out.indices.size() * 4;
                    auto pieces = std::make_shared<std::vector<MeshGeometry::Packed>>();
                    std::shared_ptr<MeshGeometry::Packed> packedFaces;
                    if (canPieces && bytes > 4u << 20)
                        *pieces = MeshGeometry::packPieces(out, std::max(kPiece, bytes / kPreviewPieces + 1));
                    else
                        packedFaces = std::make_shared<MeshGeometry::Packed>(MeshGeometry::pack(out, facesLines));
                    auto packedEdges = std::make_shared<MeshGeometry::Packed>(MeshGeometry::pack(out, edgesLines));
                    const double workMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - h0).count();
                    const std::size_t triangles = out.indices.size() / 3;
                    if (std::getenv("OMAMAKE_THREAD_STAGES"))   // test only
                        std::fprintf(stderr, "preview hand-over: %zu corners for %zu triangles, %.1f MB to the graphics card, %zu piece(s)\n",
                                     out.positions.size() / 3, triangles, double(bytes + packedEdges->vertices.size()) / 1048576.0,
                                     packedFaces ? std::size_t(1) : pieces->size());
                    if (self.isNull())
                        return;
                    QMetaObject::invokeMethod(self.data(), [self, gen, hand, looks, pieces, packedFaces, packedEdges, f, e, notes, any, exact,
                                                            workMs, triangles, h0] {
                        if (self.isNull() || self->m_previewGen != gen || self->m_previewHandGen != hand)
                            return;          // asked again, cleared, or a newer one is on its way
                        const auto l0 = std::chrono::steady_clock::now();
                        static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;   // test only
                        if (say)
                            std::fprintf(stderr, "preview hand-over: joined and packed off the window's thread in %.1f ms, landed %.1f ms "
                                                 "after (%zu triangles)\n", workMs,
                                         std::chrono::duration<double, std::milli>(l0 - h0).count() - workMs, triangles);
                        if (!packedFaces) {
                            // Into the set not shown; announced when Main.qml has shown it (previewPiecesShown).
                            const int set = self->m_previewShownSet == 0 ? 1 : 0;
                            for (int i = 0; i < kPreviewPieces; ++i)
                                if (const QPointer<MeshGeometry> &g = self->m_previewPieces[std::size_t(set * kPreviewPieces + i)])
                                    g->setPacked(std::size_t(i) < pieces->size() ? (*pieces)[std::size_t(i)] : MeshGeometry::Packed{});
                            self->m_previewWaiting = {gen, hand, set, looks,
                                                      [packedEdges, e] { if (e) e->setPacked(*packedEdges); },
                                                      notes.join(QStringLiteral("; ")), any, exact};
                            emit self->previewPiecesReady(set, int(pieces->size()));
                            return;
                        }
                        self->m_previewWaiting = {};
                        if (f)
                            f->setPacked(*packedFaces);
                        if (e)
                            e->setPacked(*packedEdges);
                        self->m_previewShownSet = -1;
                        emit self->previewSingle();
                        self->m_chamferLook = std::move(*looks);
                        self->m_previewExact = exact;
                        emit self->chamferPreviewReady(any, notes.join(QStringLiteral("; ")));
                    }, Qt::QueuedConnection);
                }));
            }, Qt::QueuedConnection);
        };
        // A thread previewed twice (owner, 2026-11-20: a first hole in under a second, "Manifold to be very fast
        // previews"): quick first, what has no exact piece yet cut from triangles, shown at once; then the exact
        // pieces made and shown in its place (and kept, so Done and the next preview start from them).
        std::map<int, omamake::BodyId> loaded;
        // Every body's look; true when some of it was quick.
        const auto build = [&](bool quick, std::map<int, ChamferLook> &made, QStringList &notes, bool &any) {
            bool wasQuick = false;
            for (const auto &[body, list] : job.perBody) {
                if (!loaded.count(body)) {
                    loaded[body] = shared.count(body) ? engine->takeShared(shared.at(body)) : engine->loadBody(solids.at(body));
                    if (loaded[body])
                        engine->mesh(loaded[body]);
                }
                const omamake::BodyId here = loaded[body];
                if (!here)
                    continue;
                omamake::ChamferReport rep;
                std::string whyThread;
                if (job.thread) {
                    // Drawn from the engine's threaded pieces where it can (owner, 2026-11-20: adding a hole should
                    // preview "basically instantly"); Done puts the body together.
                    omamake::Mesh shown;
                    bool exact = true;
                    if (engine->threadPreview(here, job.threads.at(body), shown, whyThread, quick, &exact)) {
                        made[body] = lookOf(std::move(shown));
                        any = true;
                        if (!exact)
                            wasQuick = true;
                    } else if (!whyThread.empty()) {
                        notes << QString::fromStdString(whyThread);
                    } else if (!engine->whyNot().empty()) {
                        notes << QString::fromStdString(engine->whyNot());
                    }
                    continue;
                }
                const omamake::BodyId c = engine->chamfer(here, list, job.corner, rep);
                if (c) {
                    made[body] = lookOf(engine->mesh(c));
                    any = true;
                } else if (!engine->whyNot().empty()) {
                    notes << QString::fromStdString(engine->whyNot());
                }
                if (!rep.skipped.empty())
                    notes << QStringLiteral("%1 edge(s) on %2 would be left sharp").arg(rep.skipped.size()).arg(job.names.count(body) ? job.names.at(body) : QString());
                if (!rep.ranThrough.empty())
                    notes << QStringLiteral("%1 edge(s) on %2 run on through").arg(rep.ranThrough.size()).arg(job.names.count(body) ? job.names.at(body) : QString());
            }
            return wasQuick;
        };
        std::map<int, ChamferLook> made;
        QStringList notes;
        bool any = false;
        if (job.thread) {
            // Threads (owner, 2026-11-20: "previewing doesn't really need the preview to be all resolution ... only
            // have this background processing to be essentially prepping in the background and not displaying"): the
            // low poly preview stays up (the instant one, or the quick one made here), no exact one is drawn; the
            // worker goes on to make Done (below). The exact preview's 2 M triangles and its pass are gone.
            if (instant) {
                any = true;
            } else {
                const bool quick = build(true, made, notes, any);
                post(made, notes, any, !quick);
            }
        } else {
            build(false, made, notes, any);
            post(made, notes, any, true);
        }
        // Done made ahead, while the preview shows (threads only: the exact preview's pieces are Done's, kept).
        // Not made (stopped, nothing to thread): said, so a Done waiting for it makes its own.
        const auto giveUp = [self, gen]() {
            if (self.isNull())
                return;
            QMetaObject::invokeMethod(self.data(), [self, gen]() {
                if (self.isNull() || self->m_doneAhead.gen != gen)
                    return;
                self->m_doneAhead.failed = true;
                if (!self->m_doneWaiting)
                    return;
                std::fprintf(stderr, "done: not made ahead after all; made now\n");
                self->m_doneWaiting = false;
                ChamferJob again;
                QString why;
                if (self->readChamfer(self->m_doneWaitingSpec, again, why)) {
                    ++self->m_previewGen;
                    self->runChamfer(std::move(again), self->m_doneWaitingSpec);
                } else {
                    self->m_working = false;
                    emit self->workingChanged();
                    emit self->chamferFinished({{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}});
                }
            }, Qt::QueuedConnection);
        };
        if (!job.thread || !any || omamake::stopAsked())
            return giveUp();
        const auto a0 = std::chrono::steady_clock::now();
        auto ahead = std::make_shared<DoneAhead>();
        ahead->lost = job.lost;
        for (const auto &[body, cuts] : job.threads) {
            if (omamake::stopAsked())
                return giveUp();
            if (!loaded.count(body))   // the instant preview made nothing here: the body brought over now
                loaded[body] = shared.count(body) ? engine->takeShared(shared.at(body)) : engine->loadBody(solids.at(body));
            const omamake::BodyId here = loaded[body];
            std::string whyThread;
            const omamake::BodyId threaded = here ? engine->thread(here, cuts, whyThread) : omamake::BodyId(0);
            ahead->result.edges += int(cuts.size());
            if (omamake::stopAsked())
                return giveUp();
            if (!threaded) {   // as Done's own: the body left as it is, why noted
                const QString name = job.names.count(body) ? job.names.at(body) : QStringLiteral("a body");
                ahead->result.skipped << name;
                ahead->result.notes << QStringLiteral("%1 couldn't be threaded: %2.").arg(name, QString::fromStdString(whyThread));
                continue;
            }
            if (auto same = engine->shareBody(threaded))
                ahead->shared[body] = std::move(same);
            else
                ahead->solids[body] = engine->saveBody(threaded);
            ahead->result.meshes[body] = engine->mesh(threaded);
        }
        ahead->seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - a0).count();
        std::fprintf(stderr, "done ahead: made in %.2f s\n", ahead->seconds);
        omamake::giveMemoryBack("Done made ahead");
        if (self.isNull())
            return;
        QMetaObject::invokeMethod(self.data(), [self, gen, ahead]() {
            if (self.isNull() || self->m_doneAhead.gen != gen)
                return;
            const QByteArray key = self->m_doneAhead.key;
            const bool onPlain = self->m_doneAhead.onPlain;
            self->m_doneAhead = std::move(*ahead);
            self->m_doneAhead.gen = gen;
            self->m_doneAhead.key = key;
            self->m_doneAhead.onPlain = onPlain;
            self->m_doneAhead.ready = true;
            if (self->m_doneWaiting)
                self->finishAhead(self->m_doneWaitingSpec);
        }, Qt::QueuedConnection);
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->setPriority(QThread::LowPriority);
    worker->start();
}

QVariantMap Document::threadSite(int body, int face, bool fromEnd) const {
    omamake::ThreadSite s;
    if (!m_bodies.count(body) || !m_engine->threadSite(omamake::BodyId(body), face, fromEnd, s))
        return {{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("Not a whole round hole or shaft.")}};
    return {{QStringLiteral("ok"), true}, {QStringLiteral("internal"), s.internal}, {QStringLiteral("diameter"), 2 * s.radius},
            {QStringLiteral("length"), s.length}, {QStringLiteral("openStart"), s.openStart}, {QStringLiteral("openEnd"), s.openEnd},
            {QStringLiteral("axisDir"), QVariantList{s.axisDir[0], s.axisDir[1], s.axisDir[2]}}};   // start to end (engine)
}

void Document::stopChamferPreview() {
    if (m_doneWaiting)            // Done is waiting for the one made ahead: left to finish
        return;
    ++m_previewGen;
    if (m_previewCancel)
        *m_previewCancel = true;
    m_previewCancel.reset();
}

void Document::dropChamferPreview() {
    if (m_doneWaiting) {          // Done is waiting for the one made ahead: left to finish
        m_chamferLook.clear();
        return;
    }
    ++m_previewGen;
    if (m_previewCancel)
        *m_previewCancel = true;
    m_previewCancel.reset();
    m_chamferLook.clear();
    m_doneAhead = {};             // its memory freed: the tool closed without it
    giveBackOffUiThread("the tool closed");
}

omamake::Mesh Document::modelWith(const std::map<int, omamake::Mesh> &instead, const omamake::Mesh *extra) const {
    std::vector<const omamake::Mesh *> parts;
    for (const auto &[body, named] : m_bodies) {
        if (m_shownSet && !m_shown.count(body))
            continue;
        const auto mine = instead.find(body);
        parts.push_back(mine != instead.end() ? &mine->second : &bodyMesh(body));
    }
    if (extra)
        parts.push_back(extra);
    return joinParts(parts);
}

omamake::Mesh Document::joinParts(const std::vector<const omamake::Mesh *> &parts) {
    omamake::Mesh out = emptyMesh();
    {   // room made first (2026-12-11, low memory: grown part by part it took up to twice its size)
        std::size_t pos = 0, idx = 0, lines = 0;
        for (const omamake::Mesh *p : parts)
            pos += p->positions.size(), idx += p->indices.size(), lines += p->edgeLines.size();
        out.positions.reserve(pos);
        out.normals.reserve(pos);
        out.indices.reserve(idx);
        out.edgeLines.reserve(lines);
    }
    for (const omamake::Mesh *p : parts) {
        const omamake::Mesh &one = *p;
        const auto base = std::uint32_t(out.positions.size() / 3);
        out.positions.insert(out.positions.end(), one.positions.begin(), one.positions.end());
        out.normals.insert(out.normals.end(), one.normals.begin(), one.normals.end());
        for (const std::uint32_t i : one.indices)
            out.indices.push_back(base + i);
        out.edgeLines.insert(out.edgeLines.end(), one.edgeLines.begin(), one.edgeLines.end());
        if (one.positions.empty())
            continue;
        for (int k = 0; k < 3; ++k) {
            out.min[k] = std::min(out.min[k], one.min[k]);
            out.max[k] = std::max(out.max[k], one.max[k]);
        }
    }
    finish(out);
    return out;
}

// The Timeline's rewind part way across a step (GB-057 Chamfer / Fillet, GB-058 Extrude): the step worked out
// again on the design as it was before it (which the design is while the marker is there), at a fraction f of
// itself, as real solids, frame by frame off the main thread:
// - Chamfer / Fillet: every size times f (angles kept).
// - Extrude: the design after it within the slab it fills along its direction, grown to f of its span, and the
//   design before it outside that slab, joined: a solid of partial length (join, cut, new body, both sides), its
//   end capped where it has got to.
namespace {
constexpr int kRewindFrames = 48;
}

bool Document::rewindFramesBegin(int actions) {
    if (actions < 1 || std::size_t(actions) > m_future.size())
        return false;
    const Redo &after = m_future[m_future.size() - std::size_t(actions)];
    const QJsonObject last = after.action.toObject();
    const QString type = last.value(QStringLiteral("type")).toString();
    const bool extrude = type == QLatin1String("extrude");
    if (!extrude && (!edgeStep(type) || type == QLatin1String("thread")))     // a thread has no grow-in frames yet
        return false;
    const QString key = QString::number(m_actions.size()) + QLatin1Char('/') + QString::number(actions) + QLatin1Char('/')
                        + QString::fromUtf8(QJsonDocument(last).toJson(QJsonDocument::Compact));
    if (key == m_rewindKey && m_rewindWork)
        return true;
    if (m_rewindWork)
        m_rewindWork->stop = true;
    m_rewindWork.reset();
    m_rewindFrames.clear();
    m_rewindShown = 0;
    m_rewindKey = key;
    m_rewindTotal = 0;
    if (m_working || m_importing)
        return false;
    // What the worker needs: the bodies as solids (the same numbering of edges and faces), and the step.
    std::map<int, std::string> solids;
    ChamferJob job;
    std::vector<int> was, now;                    // Extrude: the bodies it changed, before and after
    omamake::Placement place;
    double u0 = -1e5, u1 = 1e5, v0 = -1e5, v1 = 1e5, low = 0, high = 0;
    bool turn = false;                            // GB-098: a revolve, its frames a wedge about this axis
    double turnPoint[3] = {0, 0, 0}, turnDir[3] = {0, 0, 1}, turnStart = 0;
    if (extrude) {
        for (const auto &entry : m_bodies)
            if (!after.bodies.count(entry.first))
                was.push_back(entry.first);
        for (const auto &entry : after.bodies)
            if (!m_bodies.count(entry.first))
                now.push_back(entry.first);
        const QVariantMap spec = last.value(QStringLiteral("spec")).toObject().toVariantMap();
        turn = spec.value(QStringLiteral("kind")).toString() == QLatin1String("revolve");
        const QVariantMap st = turn ? QVariantMap() : rewindStep(actions);
        if (now.empty() && was.empty())
            return false;
        if (turn) {
            // GB-098: what it has filled is a wedge about its axis: a half plane beside the axis (on the profile's
            // side, along the axis both ways, far past any body) turned from its start to f of its angle.
            ExtrudeJob rj;
            QString why;
            if (!readExtrude(spec, rj, why)) {
                qInfo().noquote() << "rewind: the revolve can't be worked out again:" << why;
                return false;
            }
            const omamake::Placement &p0 = rj.places.front();
            const double n[3] = {p0.x[1] * p0.y[2] - p0.x[2] * p0.y[1], p0.x[2] * p0.y[0] - p0.x[0] * p0.y[2], p0.x[0] * p0.y[1] - p0.x[1] * p0.y[0]};
            const double *d = rj.axisDir;
            double across[3] = {n[1] * d[2] - n[2] * d[1], n[2] * d[0] - n[0] * d[2], n[0] * d[1] - n[1] * d[0]};
            const double al = std::sqrt(across[0] * across[0] + across[1] * across[1] + across[2] * across[2]);
            for (int k = 0; k < 3; ++k) {
                turnPoint[k] = rj.axisPoint[k];
                turnDir[k] = d[k];
                place.origin[k] = rj.axisPoint[k];
                place.x[k] = d[k];
                place.y[k] = across[k] / al;
            }
            u0 = -1e4; u1 = 1e4; v0 = 0; v1 = 1e4;
            turnStart = rj.start;                 // the frames grow from the start offset, as the turn does
            for (const ExtrudeSide &side : rj.sides)
                for (std::size_t i = 0; i < side.from.size() && i < side.to.size(); ++i) {
                    low = std::min({low, side.from[i] - turnStart, side.to[i] - turnStart});
                    high = std::max({high, side.from[i] - turnStart, side.to[i] - turnStart});
                }
        } else if (!st.contains(QStringLiteral("axis")) || !(st.value(QStringLiteral("high")).toDouble() > st.value(QStringLiteral("low")).toDouble())) {
            qInfo().noquote() << "rewind: the extrude's direction and length can't be told";
            return false;
        }
        if (!turn) {
            const QVector3D o = st.value(QStringLiteral("origin")).value<QVector3D>(), n = st.value(QStringLiteral("axis")).value<QVector3D>();
            QVector3D x, y;
            if (st.contains(QStringLiteral("box"))) {
                x = st.value(QStringLiteral("xAxis")).value<QVector3D>();
                y = st.value(QStringLiteral("yAxis")).value<QVector3D>();
                const QVariantList b = st.value(QStringLiteral("box")).toList();
                u0 = b[0].toDouble(); u1 = b[1].toDouble(); v0 = b[2].toDouble(); v1 = b[3].toDouble();
            } else {
                x = QVector3D::crossProduct(n, std::abs(n.z()) < 0.9f ? QVector3D(0, 0, 1) : QVector3D(1, 0, 0)).normalized();
                y = QVector3D::crossProduct(n, x).normalized();
            }
            for (int k = 0; k < 3; ++k) {
                place.origin[k] = o[k];
                place.x[k] = x[k];
                place.y[k] = y[k];
            }
            low = st.value(QStringLiteral("low")).toDouble();
            high = st.value(QStringLiteral("high")).toDouble();
        }
        for (const int id : was)
            solids[id] = m_engine->saveBody(omamake::BodyId(id));
        for (const int id : now)
            solids[id] = m_engine->saveBody(omamake::BodyId(id));    // kept (parked) while its step can be shown
    } else {
        // A reopened file's earlier designs are built again with their bodies numbered anew (load), while the
        // step keeps the numbers it was saved with: its bodies are then the ones it replaced (here now, gone
        // after it), taken in the order they were made.
        QJsonObject spec = last.value(QStringLiteral("spec")).toObject();
        std::set<int> named;
        chamferBodies(spec, [&named](int b) { named.insert(b); return b; });
        std::vector<int> missing, replaced;
        for (const int b : named)
            if (!m_bodies.count(b))
                missing.push_back(b);
        if (!missing.empty()) {
            for (const auto &entry : m_bodies)
                if (!after.bodies.count(entry.first) && !named.count(entry.first))
                    replaced.push_back(entry.first);
            std::sort(missing.begin(), missing.end(), [](int a, int b) { return std::abs(a) < std::abs(b); });
            if (replaced.size() == missing.size()) {
                std::map<int, int> to;
                for (std::size_t i = 0; i < missing.size(); ++i)
                    to[missing[i]] = replaced[i];
                spec = chamferBodies(spec, [&to](int b) { return to.count(b) ? to.at(b) : b; });
            }
        }
        QString why;
        if (!readChamfer(spec.toVariantMap(), job, why) || job.perBody.empty()) {
            qInfo().noquote() << "rewind: the step's" << type << "can't be worked out again:" << why;
            return false;
        }
        for (const auto &[body, list] : job.perBody)
            solids[body] = m_engine->saveBody(omamake::BodyId(body));
    }
    for (const auto &[id, bytes] : solids)
        if (bytes.empty())
            return false;
    const bool lite = m_engine->name().rfind("Lite", 0) == 0;
    auto work = std::make_shared<RewindWork>();
    work->want = kRewindFrames / 2;
    m_rewindWork = work;
    m_rewindTotal = kRewindFrames;
    QPointer<Document> self(this);
    QThread *worker = QThread::create([=, job = std::move(job), solids = std::move(solids)] {
        const omamake::HeavyScope heavy;   // GB-089: the memory guard watches while this runs
        auto engine = lite ? omamake::makeLiteEngine() : omamake::makeHeavyEngine();
        std::map<int, omamake::BodyId> here;
        for (const auto &[body, solid] : solids)
            if (const omamake::BodyId b = engine->loadBody(solid)) {
                engine->mesh(b);
                here[body] = b;
            }
        if (here.size() != solids.size())
            return;
        // One frame: the bodies whose meshes it replaces (an empty mesh: that body isn't drawn), and what it adds.
        const auto frame = [&](double f, std::map<int, omamake::Mesh> &instead, omamake::Mesh &extra, double &volume) {
            if (!extrude) {
                for (const auto &[body, list] : job.perBody) {
                    std::vector<omamake::ChamferEdge> grown = list;
                    for (omamake::ChamferEdge &e : grown) {     // every size alike; angles stay
                        e.d1 *= f;
                        e.d2 *= f;
                    }
                    omamake::ChamferReport rep;
                    const omamake::BodyId c = engine->chamfer(here.at(body), grown, job.corner, rep);
                    if (!c)
                        return false;
                    instead[body] = engine->mesh(c);
                    volume += engine->volume(c);
                    engine->release(c);
                }
                return true;
            }
            // The slab it has filled: over its areas' box, from its plane out to f of its span (each way). On the
            // side that starts at the plane it reaches a little back past it, where before and after are alike,
            // so no face of the slab lies in a face of the body.
            // A revolve's (GB-098): the same in degrees, a wedge about its axis, never more than once round.
            const double m = turn ? 1.0 : 0.05 * std::max(1.0, high - low);
            double from = low < 0 ? f * low : -m, to = high > 0 ? f * high : m;
            if (turn && to - from > 360)
                from = to - 360;
            omamake::Profile rect;
            rect.loops.push_back({{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}});
            const omamake::BodyId slab = turn ? engine->revolveOn(rect, place, turnPoint, turnDir, from + turnStart, to + turnStart)
                                              : engine->extrudeOn(rect, place, from, to, 0);
            if (!slab)
                return false;
            std::vector<omamake::BodyId> pieces;
            for (const int id : now)
                if (const omamake::BodyId p = engine->combine(here.at(id), {slab}, omamake::Combine::Intersect))
                    pieces.push_back(p);
            // A revolve's wedge a whole turn round leaves nothing of what was there before (GB-098).
            const bool fullTurn = turn && to - from >= 360 - 1e-9;
            for (const int id : was)
                if (fullTurn)
                    continue;
                else if (const omamake::BodyId p = engine->combine(here.at(id), {slab}, omamake::Combine::Cut))
                    pieces.push_back(p);
            engine->release(slab);
            for (const int id : was)
                instead[id] = omamake::Mesh();                 // drawn as part of the frame
            if (pieces.empty())
                return true;
            omamake::BodyId whole = pieces.size() == 1 ? pieces.front()
                                  : engine->combine(pieces.front(), std::vector<omamake::BodyId>(pieces.begin() + 1, pieces.end()), omamake::Combine::Join);
            if (!whole)
                return false;
            extra = engine->mesh(whole);
            volume = engine->volume(whole);
            for (const omamake::BodyId p : pieces)
                if (p != whole)
                    engine->release(p);
            engine->release(whole);
            return true;
        };
        std::vector<bool> done(kRewindFrames + 1, false);
        for (int count = 0; count < kRewindFrames && !work->stop; ++count) {
            // The frame nearest the marker that isn't worked out yet.
            const int want = std::clamp(int(work->want), 1, kRewindFrames);
            int i = -1;
            for (int d = 0; i < 0 && d <= kRewindFrames; ++d)
                for (const int c : {want - d, want + d})
                    if (i < 0 && c >= 1 && c <= kRewindFrames && !done[c])
                        i = c;
            if (i < 0)
                break;
            done[i] = true;
            std::map<int, omamake::Mesh> instead;
            omamake::Mesh extra;
            double volume = 0;
            const bool ok = frame(double(i) / kRewindFrames, instead, extra, volume);
            if (self.isNull() || work->stop)
                return;
            if (!ok)
                continue;                                  // that size can't be built: the frames beside it stand in
            QMetaObject::invokeMethod(self.data(), [self, work, i, volume, instead = std::move(instead), extra = std::move(extra)]() {
                if (self.isNull() || self->m_rewindWork != work)
                    return;
                self->m_rewindFrames[i] = RewindFrame{self->modelWith(instead, &extra), volume};
                emit self->rewindFrameReady(i);
            }, Qt::QueuedConnection);
        }
    });
    connect(worker, &QThread::finished, worker, &QObject::deleteLater);
    keepWorker(worker);
    worker->setPriority(QThread::LowPriority);
    worker->start();
    return true;
}

int Document::rewindFramesShow(double fraction, MeshGeometry *faces, MeshGeometry *edges) {
    if (!m_rewindWork || m_rewindTotal <= 0)
        return 0;
    const int want = std::clamp(int(std::lround(fraction * m_rewindTotal)), 0, m_rewindTotal);
    m_rewindWork->want = std::max(1, want);
    // Only ever toward the marker (GB-058, "slowly scrubbing back and forth can sometimes make it act a little
    // bit jittery"): of the ready frames from the one drawn up to the marker's, the one nearest the marker;
    // never one past it, so the cut doesn't run ahead and come back while frames are still coming in. The
    // design as it is counts as frame 0.
    const int from = m_rewindShown;
    int best = from;
    const int lo = std::min(from, want), hi = std::max(from, want);
    if (want == 0)
        best = 0;
    for (auto it = m_rewindFrames.lower_bound(lo); it != m_rewindFrames.end() && it->first <= hi; ++it)
        if (std::abs(it->first - want) < std::abs(best - want))
            best = it->first;
    if (best > 0 && !m_rewindFrames.count(best))
        best = 0;
    if (best > 0 && best != m_rewindShown) {
        const omamake::Mesh &m = m_rewindFrames.at(best).model;
        if (faces)
            faces->setMesh(m);
        if (edges)
            edges->setMesh(m);
    }
    m_rewindShown = best;
    return best;
}

QVariantMap Document::rewindFramesState() const {
    QVariantList volumes;
    for (int i = 0; i <= m_rewindTotal; ++i) {
        const auto f = m_rewindFrames.find(i);
        volumes << (f != m_rewindFrames.end() ? f->second.volume : 0.0);
    }
    return {{QStringLiteral("key"), !m_rewindKey.isEmpty()}, {QStringLiteral("total"), m_rewindTotal},
            {QStringLiteral("ready"), int(m_rewindFrames.size())}, {QStringLiteral("shown"), m_rewindShown},
            {QStringLiteral("volumes"), volumes}};
}

QVariantMap Document::featureAt(const QString &kind, int index) const {
    const QVariantMap no{{QStringLiteral("ok"), false}, {QStringLiteral("why"), QStringLiteral("No extrude, chamfer or fillet made that; click a face one of them made.")}};
    int body = 0;
    std::vector<int> want;
    if (kind == QLatin1String("face")) {
        const QVariantMap ref = faceRef(index);
        body = ref.value(QStringLiteral("body")).toInt();
        if (body)
            want = m_engine->faceEdges(omamake::BodyId(body), ref.value(QStringLiteral("face")).toInt());
    } else if (kind == QLatin1String("edge")) {
        const QVariantMap ref = edgeRef(index);
        body = ref.value(QStringLiteral("body")).toInt();
        if (body)
            want = {ref.value(QStringLiteral("edge")).toInt()};
    }
    if (!body || want.empty())
        return no;
    for (int step = int(m_actions.size()) - 1; step >= 0; --step) {
        const QJsonObject a = m_actions[step].toObject();
        const QString type = a.value(QStringLiteral("type")).toString();
        if (type != QLatin1String("extrude") && !edgeStep(type))
            continue;
        const QVariantList refs = featureEdgeRefs(step);
        std::set<int> mine;
        for (const QVariant &v : refs) {
            const QVariantMap r = v.toMap();
            if (r.value(QStringLiteral("body")).toInt() == body)
                mine.insert(r.value(QStringLiteral("edge")).toInt());
        }
        if (std::all_of(want.begin(), want.end(), [&mine](int e) { return mine.count(e) > 0; }))
            return {{QStringLiteral("ok"), true}, {QStringLiteral("step"), step},
                    {QStringLiteral("summary"), a.value(QStringLiteral("summary")).toString()}, {QStringLiteral("edges"), refs}};
    }
    return no;
}

QVariantMap Document::systemPlace() const
{
    const QTimeZone zone = QTimeZone::systemTimeZone();
    QLocale::Territory t = zone.territory();
    if (t == QLocale::AnyTerritory) {
        // An old alias (US/Eastern, GB, ...) has no country of its own in Qt: follow tzdata's link to the zone it
        // stands for ("L America/New_York US/Eastern").
        QFile zi(QStringLiteral("/usr/share/zoneinfo/tzdata.zi"));
        const QByteArray suffix = ' ' + zone.id();
        if (zi.open(QIODevice::ReadOnly | QIODevice::Text))
            while (!zi.atEnd()) {
                const QByteArray line = zi.readLine().trimmed();
                if (line.startsWith("L ") && line.endsWith(suffix)) {
                    t = QTimeZone(line.mid(2, line.size() - 2 - suffix.size())).territory();
                    break;
                }
            }
    }
    if (t == QLocale::AnyTerritory)
        t = QLocale::system().territory();
    QString code = QLocale::territoryToCode(t);
    const QString forced = qEnvironmentVariable("OMAMAKE_COUNTRY").trimmed().toUpper();
    if (!forced.isEmpty()) {
        code = forced;
        t = QLocale::codeToTerritory(forced);
    }
    return {{QStringLiteral("zone"), QString::fromUtf8(zone.id())}, {QStringLiteral("country"), code},
            {QStringLiteral("name"), QLocale::territoryToString(t)}};
}
