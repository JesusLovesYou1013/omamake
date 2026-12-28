// Timeline edit (owner, 2026-11-19, GB-102; history/2026-11-19_timeline-edit.md): a double-clicked Timeline item
// is reopened as it was made, back in time, and every step after it is made again on top of what the edit made.
//
// For a new kind of step, two things make it editable (the rest is shared):
//   - here, a branch in Document::replayOne that makes the step again from its record (its model parts found
//     again with refindPart / refindProfile, its bodies followed through `toNew`), and editableWhy saying yes;
//   - in its QML tool, editFrom(spec): the tool opened with the record's settings (Main.qml editStep).
// A kind of step without a branch is carried over as it was (its record kept, what it did to the sketches and
// to what's shown done again).
#include "engine/stop.h"
#include "document/document.h"
#include "document/pack.h"

#include <QDebug>
#include <exception>
#include <functional>
#include <QElapsedTimer>
#include <QJsonArray>
#include <QJsonObject>
#include <QSignalBlocker>
#include <QTimer>
#include <QVector3D>
#include <algorithm>
#include <cmath>
#include <iterator>
#include <optional>

namespace {

bool edgeKind(const QString &type) { return type == QLatin1String("chamfer") || type == QLatin1String("fillet") || type == QLatin1String("thread"); }

// Each face of a mesh: its middle (area weighted), which way it faces (unit; for a curved face the average,
// shorter than 1) and its area.
struct FaceSig {
    double c[3] = {0, 0, 0}, n[3] = {0, 0, 0};
    double area = 0;
    bool flat = false;
};

std::vector<FaceSig> faceSigs(const omamake::Mesh &m) {
    std::vector<FaceSig> out(m.faceCount);
    const auto at = [&m](std::uint32_t v, int k) { return double(m.positions[std::size_t(v) * 3 + std::size_t(k)]); };
    for (std::size_t t = 0; t < m.triangleFace.size() && t * 3 + 2 < m.indices.size(); ++t) {
        const std::uint32_t f = m.triangleFace[t];
        if (f >= out.size())
            continue;
        const std::uint32_t i0 = m.indices[t * 3], i1 = m.indices[t * 3 + 1], i2 = m.indices[t * 3 + 2];
        double e1[3], e2[3];
        for (int k = 0; k < 3; ++k) {
            e1[k] = at(i1, k) - at(i0, k);
            e2[k] = at(i2, k) - at(i0, k);
        }
        const double cr[3] = {e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]};
        const double a = 0.5 * std::sqrt(cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]);
        FaceSig &s = out[f];
        s.area += a;
        for (int k = 0; k < 3; ++k) {
            s.c[k] += a * (at(i0, k) + at(i1, k) + at(i2, k)) / 3;
            s.n[k] += 0.5 * cr[k];
        }
    }
    for (FaceSig &s : out) {
        if (s.area <= 0)
            continue;
        const double len = std::sqrt(s.n[0] * s.n[0] + s.n[1] * s.n[1] + s.n[2] * s.n[2]);
        s.flat = len > s.area * (1 - 1e-6);
        for (int k = 0; k < 3; ++k) {
            s.c[k] /= s.area;
            s.n[k] = len > 0 ? s.n[k] / s.area : 0;     // flat: unit; curved: shorter
        }
    }
    return out;
}

double dot3(const double *a, const double *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

double meshSize(const omamake::Mesh &m) {
    double size = 0;
    for (int k = 0; k < 3; ++k)
        size = std::max(size, double(m.max[k] - m.min[k]));
    return size;
}

std::array<double, 3> middleOf(const std::vector<float> &l) {
    std::array<double, 3> out{0, 0, 0};
    if (l.size() < 3)
        return out;
    double total = 0;
    std::vector<double> run{0};
    for (std::size_t i = 3; i + 2 < l.size(); i += 3) {
        const double dx = l[i] - l[i - 3], dy = l[i + 1] - l[i - 2], dz = l[i + 2] - l[i - 1];
        total += std::sqrt(dx * dx + dy * dy + dz * dz);
        run.push_back(total);
    }
    const double half = total / 2;
    for (std::size_t j = 1; j < run.size(); ++j)
        if (run[j] >= half) {
            const double t = run[j] - run[j - 1] > 0 ? (half - run[j - 1]) / (run[j] - run[j - 1]) : 0;
            for (int k = 0; k < 3; ++k)
                out[std::size_t(k)] = l[(j - 1) * 3 + std::size_t(k)] + t * (l[j * 3 + std::size_t(k)] - l[(j - 1) * 3 + std::size_t(k)]);
            return out;
        }
    for (int k = 0; k < 3; ++k)
        out[std::size_t(k)] = l[std::size_t(k)];
    return out;
}

QVariantList listOf(const double *p) { return {p[0], p[1], p[2]}; }

// The same part by its number: the solid came out made the same way (as many faces, edges or corners), so the
// part with that number is the one it was, moved or resized; a face still facing the same way, an edge still
// running the same way.
bool sameByNumber(const QString &kind, const omamake::Mesh &was, const omamake::Mesh &now, int local,
                  const std::vector<FaceSig> *wasFaces, const std::vector<FaceSig> *nowFaces) {
    if (kind == QLatin1String("face")) {
        if (was.faceCount != now.faceCount || std::size_t(local) >= wasFaces->size() || std::size_t(local) >= nowFaces->size())
            return false;
        const FaceSig &a = (*wasFaces)[std::size_t(local)], &b = (*nowFaces)[std::size_t(local)];
        return a.flat == b.flat && (!a.flat || dot3(a.n, b.n) > 0.999);
    }
    if (kind == QLatin1String("edge")) {
        if (was.edges.size() != now.edges.size() || std::size_t(local) >= now.edges.size())
            return false;
        const auto chord = [](const std::vector<float> &l, double *d) {
            if (l.size() < 6) return 0.0;
            const std::size_t e = l.size() - 3;
            for (int k = 0; k < 3; ++k) d[k] = l[e + std::size_t(k)] - l[std::size_t(k)];
            return std::sqrt(dot3(d, d));
        };
        double a[3] = {0, 0, 0}, b[3] = {0, 0, 0};
        const double la = chord(was.edges[std::size_t(local)], a), lb = chord(now.edges[std::size_t(local)], b);
        if (la < 1e-9 || lb < 1e-9)
            return la < 1e-9 && lb < 1e-9;          // closed (a circle) both
        return std::abs(dot3(a, b)) / (la * lb) > 0.999;
    }
    return was.points.size() == now.points.size() && std::size_t(local) * 3 + 2 < now.points.size();
}

bool insidePath(const profiles::Path &path, double u, double v) {
    bool in = false;
    for (std::size_t i = 0, j = path.size() - 1; i < path.size(); j = i++) {
        const auto &a = path[i], &b = path[j];
        if ((a.v > v) != (b.v > v) && u < (b.u - a.u) * (v - a.v) / (b.v - a.v) + a.u)
            in = !in;
    }
    return in;
}

bool insideProfile(const profiles::Profile &p, double u, double v) {
    if (p.outer.size() < 3 || !insidePath(p.outer, u, v))
        return false;
    for (const auto &h : p.holes)
        if (h.size() >= 3 && insidePath(h, u, v))
            return false;
    return true;
}

void middleOfProfile(const profiles::Profile &p, double &u, double &v) {
    u = v = 0;
    for (const auto &q : p.outer) {
        u += q.u / double(p.outer.size());
        v += q.v / double(p.outer.size());
    }
}

bool diffEmpty(const QJsonObject &d) {
    return !d.contains(QStringLiteral("put")) && !d.contains(QStringLiteral("drop")) && !d.contains(QStringLiteral("links"))
        && !d.contains(QStringLiteral("origin_uv"));
}

}   // namespace

// One later step being made again: the design just before it and just after it as it was (the old Timeline),
// its record, and how bodies of then are the bodies of now.
struct Document::Replay {
    const Redo &before, &after;
    QJsonObject a;
    std::map<int, int> &toNew;
    std::set<int> &adopted;
    int editedSketch = 0;
    QString level, why;
    // The worse of what's known about it wins (red over yellow); the first reason of that colour stays.
    void mark(const QString &l, const QString &w) {
        if (l.isEmpty() || level == QLatin1String("red") || (level == l))
            return;
        level = l;
        why = w;
    }
    int id(int was) const {
        const auto found = toNew.find(was);
        return found == toNew.end() ? was : found->second;
    }
};

QString Document::editableWhy(const QString &type) {
    if (type == QLatin1String("sketch") || type == QLatin1String("extrude") || edgeKind(type) || type == QLatin1String("construction_plane"))
        return {};
    if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh"))
        return QStringLiteral("Nothing to edit: an import has no settings to change");
    if (type == QLatin1String("fit_surfaces"))
        return QStringLiteral("Nothing to edit: Fit Curved Surfaces has no settings to change");
    if (type == QLatin1String("visibility"))
        return QStringLiteral("Nothing to edit: showing or hiding has no settings");
    if (type == QLatin1String("component") || type == QLatin1String("activate"))
        return QStringLiteral("Nothing to edit: a component step has no settings");
    if (type == QLatin1String("move"))
        return QStringLiteral("Nothing to edit: moving into a component has no settings");
    if (type == QLatin1String("remove"))
        return QStringLiteral("Nothing to edit: a Remove has no settings");
    if (type == QLatin1String("rename"))
        return QStringLiteral("Nothing to edit: a rename has no settings");
    if (type == QLatin1String("cube"))
        return QStringLiteral("Nothing to edit: the starting cube has no settings");
    if (type == QLatin1String("delete_edge"))
        return QStringLiteral("Nothing to edit: Delete Edge has no settings (Ctrl+Z takes back the last one)");
    return QStringLiteral("Nothing to edit in this step");
}

QVariantMap Document::beginEdit(int step) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (m_edit.on)
        return no(QStringLiteral("Finish the step being changed first."));
    if (m_importing || m_working)
        return no(QStringLiteral("Wait for the work going on to finish."));
    if (m_openSketch)
        return no(QStringLiteral("Finish the sketch first."));
    if (!m_future.empty()) {             // the marker back: everything comes forward first
        if (futureStale())
            return no(QStringLiteral("A step was made with the Timeline's marker back; Ctrl+Z it first."));
        rewindTo(int(m_actions.size() + m_future.size()));
        if (!m_future.empty())
            return no(QStringLiteral("The steps after the marker can't be put back yet."));
    }
    if (step < 0 || step >= int(m_actions.size()))
        return no(QStringLiteral("That step isn't there."));
    QJsonObject a = m_actions[step].toObject();
    const QString type = a.value(QStringLiteral("type")).toString();
    if (const QString why = editableWhy(type); !why.isEmpty())
        return no(why);
    const int end = int(m_actions.size());
    int to = step, sketch = 0;
    if (type == QLatin1String("sketch")) {
        // A sketch opens as it was when it was first finished (Fusion's Edit Sketch, back in time).
        sketch = a.value(QStringLiteral("id")).toInt();
        to = -1;
        for (int i = step + 1; i < end && to < 0; ++i) {
            const QJsonObject b = m_actions[i].toObject();
            if (b.value(QStringLiteral("type")).toString() == QLatin1String("finish_sketch") && b.value(QStringLiteral("sketch")).toInt() == sketch)
                to = i;
        }
        if (to < 0)
            return no(QStringLiteral("That sketch was never finished."));
    }
    if (rewindTo(to) != to) {
        rewindTo(end);
        return no(m_buildDone ? QStringLiteral("This step can't be gone back to yet.")
                              : QStringLiteral("The opened file's steps are still being built again; try again in a moment."));
    }
    // The step as the rewind left it (owner, 2026-11-22: a reopened file's Thread opened for a change "as if I'm
    // doing it for the first time", the shafts to pick again): going back over a reopened file's steps puts back the
    // background rebuild's bodies, numbered afresh, and renumbers the records to them; the copy read above still
    // named the file's bodies, so none of its faces were found. The next one behind the marker is this step.
    if (type != QLatin1String("sketch") && !m_future.empty()) {
        const QJsonObject now = m_future.back().action.toObject();
        if (now.value(QStringLiteral("type")) == a.value(QStringLiteral("type")) && now.value(QStringLiteral("at")) == a.value(QStringLiteral("at")))
            a = now;
    }
    m_edit = EditState{};
    m_edit.on = true;
    m_edit.step = step;
    m_edit.base = to;
    m_edit.end = end;
    m_edit.sketch = sketch;
    m_edit.type = type;
    m_edit.bodiesAtStart = m_bodies;
    m_edit.redoKept = std::move(m_redo);     // the rewind forward on Cancel mustn't take them; back on Cancel
    m_redo.clear();
    if (sketch) {
        // Its counters past anything it gets later, so what the edit adds never takes a later step's numbers.
        SketchGeometry &g = m_sketches.at(sketch).geometry;
        for (const Redo &r : m_future) {
            const auto f = r.sketches.find(sketch);
            if (f == r.sketches.end())
                continue;
            const SketchGeometry &h = f->second.geometry;
            g.nextPoint = std::max(g.nextPoint, h.nextPoint);
            g.nextLine = std::max(g.nextLine, h.nextLine);
            g.nextConstraint = std::max(g.nextConstraint, h.nextConstraint);
            g.nextArc = std::max(g.nextArc, h.nextArc);
            g.nextCurve = std::max(g.nextCurve, h.nextCurve);
            g.nextLink = std::max(g.nextLink, h.nextLink);
        }
        m_edit.sketchStart = g;
        m_openSketch = sketch;
        emit structureChanged();
    }
    qInfo().noquote() << "timeline: editing" << a.value(QStringLiteral("summary")).toString() << "(step" << step + 1 << "of" << end << ")";
    // Each face the step works on, by where it is (faceWhere): the tool opens on the faces of the body as this engine
    // numbers them (owner, 2026-12-02: a Thread made in Heavy, edited in Lite, came up on Heavy's numbers; Lite's face 0
    // there is the plate, so the preview never came and Done said "that face isn't round"). Replay does the same.
    QJsonObject spec = a.value(QStringLiteral("spec")).toObject();
    int moved = 0, unplaced = 0;
    std::function<QJsonValue(const QJsonValue &)> place = [&](const QJsonValue &v) -> QJsonValue {
        if (v.isArray()) {
            QJsonArray out;
            for (const QJsonValue &e : v.toArray())
                out.append(place(e));
            return out;
        }
        if (!v.isObject())
            return v;
        QJsonObject o = v.toObject();
        for (auto it = o.begin(); it != o.end(); ++it)
            if (it.value().isArray() || it.value().isObject())
                it.value() = place(it.value());
        const QJsonObject where = o.value(QStringLiteral("where")).toObject();
        if (!where.isEmpty() && o.contains(QStringLiteral("face")) && o.contains(QStringLiteral("body"))) {
            const int was = o.value(QStringLiteral("face")).toInt(-1);
            const int g = faceByWhere(o.value(QStringLiteral("body")).toInt(), was, where.toVariantMap());
            if (g < 0)
                ++unplaced;
            else if (g != was) {
                o.insert(QStringLiteral("face"), g);
                ++moved;
            }
        }
        return o;
    };
    spec = place(spec).toObject();
    if (moved || unplaced)
        std::fprintf(stderr, "timeline: edit: %d face(s) found again by where they are, %d not found\n", moved, unplaced);
    emit editChanged();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("type"), type},
            {QStringLiteral("spec"), spec.toVariantMap()},
            {QStringLiteral("sketch"), sketch}, {QStringLiteral("record"), a.toVariantMap()}};
}

// The tool was closed (Main.qml): nothing new made, back exactly as it was; else every later step again.
void Document::endEdit() {
    if (!m_edit.on)
        return;
    if (m_working || m_importing) {      // the tool's Done is still being built: once it is in
        QTimer::singleShot(80, this, &Document::endEdit);
        return;
    }
    bool changed = int(m_actions.size()) > m_edit.base;
    if (changed && m_edit.sketch) {
        const auto s = m_sketches.find(m_edit.sketch);
        bool onlyFinish = true;
        for (int i = m_edit.base; i < int(m_actions.size()); ++i)
            onlyFinish = onlyFinish && m_actions[i].toObject().value(QStringLiteral("type")).toString() == QLatin1String("finish_sketch");
        changed = !(onlyFinish && s != m_sketches.end() && diffEmpty(sketchDiff(m_edit.sketchStart, s->second.geometry)));
    }
    if (changed)
        finishEdit();
    else
        cancelEdit();
}

void Document::cancelEdit() {
    std::vector<Redo> dropped;
    QJsonObject step;
    {
        const QSignalBlocker quiet(this);
        while (int(m_actions.size()) > m_edit.base && undoInto(dropped, step)) {}
    }
    for (const Redo &r : dropped)
        for (const omamake::BodyId b : r.parked) {
            m_engine->release(b);
            m_meshCache.erase(int(b));
        }
    m_staleAt = 0;
    const int end = m_edit.end;
    std::vector<Redo> redoKept = std::move(m_edit.redoKept);
    m_edit = EditState{};
    m_openSketch = 0;
    clearRedo();                         // what Ctrl+Z took back inside the edit goes: it must not come forward
    rewindTo(end);
    m_redo = std::move(redoKept);
    qInfo().noquote() << "timeline: edit left unchanged; back to the end";
    emit editChanged();
    emit editFinished({{QStringLiteral("cancelled"), true}});
    announceAll();
}

void Document::finishEdit() {
    QElapsedTimer clock;
    clock.start();
    m_edit.gone.clear();
    // The old Timeline after the marker, oldest first: [0] the edited step (or the sketch's old Finish), then
    // every step to make again. Each is the design as it was just after that step.
    std::vector<Redo> old;
    while (!m_future.empty()) {
        old.push_back(std::move(m_future.back()));
        m_future.pop_back();
    }
    m_staleAt = 0;
    std::map<int, int> toNew;
    std::set<int> adopted;
    // GB-106: a Remove put in at the marker (the Browser's X back in time), made now, before the rest again.
    if (m_edit.atBase)
        m_edit.atBase();
    const bool rewrite = m_edit.synthetic || !m_edit.drop.empty();
    // GB-106: the first step taken out: its bodies go on as they were before it (or are gone).
    if (rewrite && !old.empty() && m_edit.drop.count(m_edit.first))
        dropMapping(old[0].action.toObject(), m_edit.bodiesAtStart, old[0].bodies, toNew);
    // The edited step's bodies, old to new (its new record is the first of its kind the edit made).
    if (!rewrite && !old.empty() && m_edit.type != QLatin1String("sketch")) {
        QJsonObject was = old[0].action.toObject();
        aliasRecord(was, m_edit.bodiesAtStart, old[0].bodies);
        for (int i = m_edit.base; i < int(m_actions.size()); ++i) {
            const QJsonObject now = m_actions[i].toObject();
            if (now.value(QStringLiteral("type")) != was.value(QStringLiteral("type")))
                continue;
            const QJsonArray wc = was.value(QStringLiteral("created")).toArray(), nc = now.value(QStringLiteral("created")).toArray();
            for (int k = 0; k < std::min(wc.size(), nc.size()); ++k) {
                toNew[wc[k].toInt()] = nc[k].toInt();
                keepName(nc[k].toInt(), old[0], wc[k].toInt());
            }
            for (const QJsonValue &wv : was.value(QStringLiteral("swaps")).toArray())
                for (const QJsonValue &nv : now.value(QStringLiteral("swaps")).toArray())
                    if (nv.toArray()[0].toInt() == wv.toArray()[0].toInt())
                        toNew[wv.toArray()[1].toInt()] = nv.toArray()[1].toInt();
            break;
        }
    }
    const std::set<int> shownBefore = m_shown;
    const bool shownSetBefore = m_shownSet;
    m_replaying = true;
    m_shownAsked = false;
    m_shownSet = false;                  // every body's parts numbered, as refindPart counts them
    refreshMesh();
    int rebuilt = 0, yellow = 0, red = 0;
    for (std::size_t k = 1; k < old.size(); ++k) {
        if (m_edit.drop.count(m_edit.first + int(k))) {    // GB-106: taken out, not made again
            dropMapping(old[k].action.toObject(), old[k - 1].bodies, old[k].bodies, toNew);
            continue;
        }
        Replay r{old[k - 1], old[k], old[k].action.toObject(), toNew, adopted, m_edit.sketch, {}, {}};
        const int had = int(m_actions.size());
        const omamake::NoTimeLimitScope madeBefore;   // a later step, made once already: no time limit (stop.h)
        replayOne(r);
        ++rebuilt;
        if (int(m_actions.size()) <= had)
            continue;
        QJsonObject last = m_actions.last().toObject();
        const QString was = last.value(QStringLiteral("issue")).toString();
        if (!r.level.isEmpty() && (was.isEmpty() || (r.level == QLatin1String("red") && was != QLatin1String("red")))) {
            last.insert(QStringLiteral("issue"), r.level);
            last.insert(QStringLiteral("issue_text"), r.why);
            m_actions[m_actions.size() - 1] = last;
        }
        const QString now = last.value(QStringLiteral("issue")).toString();
        yellow += now == QLatin1String("yellow");
        red += now == QLatin1String("red");
        if (!m_quietSteps && !now.isEmpty())
            qInfo().noquote() << "timeline: made again" << now << ":" << last.value(QStringLiteral("summary")).toString()
                              << "-" << last.value(QStringLiteral("issue_text")).toString();
    }
    // Bodies made again took back their names, so the numbers they used on the way are free again: the next
    // new body follows the old Timeline's count, or the highest name now, whichever is higher.
    if (!old.empty()) {
        int highest = 0;
        for (const auto &[id, named] : m_bodies)
            if (named.name.startsWith(QLatin1String("Body")))
                highest = std::max(highest, named.name.mid(4).toInt());
        m_nextBody = std::max(old.back().nextBody, highest + 1);
    }
    // The old Timeline is kept whole: Ctrl+Z puts it back as it was (owner, 2026-11-19), Ctrl+Y this one again.
    {
        m_redo = std::move(m_edit.redoKept);  // Ctrl+Y's steps from before the edit can't come back now
        clearRedo();
        dropEditStates(m_editRedo, 0);
        EditUndo e;
        e.base = m_edit.base;
        e.at = int(m_actions.size());
        e.summary = old.empty() ? QString() : old[0].action.toObject().value(QStringLiteral("summary")).toString();
        if (m_edit.sketch && m_edit.step >= 0 && m_edit.step < int(m_actions.size()))
            e.summary = m_actions[m_edit.step].toObject().value(QStringLiteral("name")).toString();
        if (!m_edit.summary.isEmpty()) {
            e.summary = m_edit.summary;
            e.plain = true;
        }
        if (m_edit.synthetic && !old.empty())
            old.erase(old.begin());          // only the design at the marker, not a step of the old Timeline
        std::reverse(old.begin(), old.end());
        e.future = std::move(old);
        m_editUndo.push_back(std::move(e));
        if (m_editUndo.size() > 20) {        // the oldest ones go (their solids with them)
            std::vector<EditUndo> oldest;
            oldest.push_back(std::move(m_editUndo.front()));
            m_editUndo.erase(m_editUndo.begin());
            dropEditStates(oldest, 0);
        }
    }
    // An opened file's steps from here on are this session's now.
    // (Ctrl+Z of the edit hands them back: kept with it, their solids still held in m_builtOwned.)
    m_editUndo.back().loaded = m_loaded;
    m_loaded = std::min(m_loaded, m_edit.base);
    for (auto it = m_built.upper_bound(m_edit.base); it != m_built.end();) {
        m_editUndo.back().built.insert(*it);
        it = m_built.erase(it);
    }
    m_replaying = false;
    m_shownSet = shownSetBefore || m_shownAsked;
    if (m_shownAsked) {
        m_shown = m_shownWaiting;
    } else {
        m_shown = shownBefore;
        for (const auto &[id, named] : m_bodies)
            if (!m_hidden.count(QStringLiteral("b%1").arg(id)))
                m_shown.insert(id);
    }
    refreshMesh();
    m_openSketch = 0;
    m_edit = EditState{};
    const double seconds = clock.elapsed() / 1000.0;
    qInfo().noquote() << "timeline: edit done;" << rebuilt << "later steps made again in" << seconds << "s;" << yellow << "yellow," << red << "red";
    emit editChanged();
    announceAll();
    emit editFinished({{QStringLiteral("rebuilt"), rebuilt}, {QStringLiteral("yellow"), yellow}, {QStringLiteral("red"), red},
                       {QStringLiteral("seconds"), seconds}});
}

// The edge of `now` most like edge `local` of `was`: between faces facing the same ways (a flat face by its
// normal, a curved one by its average), running the same way, the nearest of those; -1 if none.
int Document::edgeLike(int was, const omamake::Mesh &wm, int local, int now, const omamake::Mesh &nm, int *choices) const {
    const auto sides = [this](int body, const omamake::Mesh &m) {
        const std::vector<FaceSig> sig = faceSigs(m);
        std::vector<std::vector<std::array<double, 3>>> out(m.edges.size());
        for (std::uint32_t f = 0; f < m.faceCount && f < sig.size(); ++f)
            for (const int e : m_engine->faceEdges(omamake::BodyId(body), int(f)))
                if (e >= 0 && std::size_t(e) < out.size())
                    out[std::size_t(e)].push_back({sig[f].n[0], sig[f].n[1], sig[f].n[2]});
        return out;
    };
    const auto chord = [](const std::vector<float> &l, double *d) {
        if (l.size() < 6) return 0.0;
        const std::size_t e = l.size() - 3;
        for (int k = 0; k < 3; ++k) d[k] = l[e + std::size_t(k)] - l[std::size_t(k)];
        return std::sqrt(dot3(d, d));
    };
    if (std::size_t(local) >= wm.edges.size())
        return -1;
    const auto ws = sides(was, wm), ns = sides(now, nm);
    const auto &mine = ws[std::size_t(local)];
    double wd[3] = {0, 0, 0};
    const double wl = chord(wm.edges[std::size_t(local)], wd);
    const auto wmid = middleOf(wm.edges[std::size_t(local)]);
    int best = -1;
    double bestGap = 0;
    for (std::size_t e = 0; e < nm.edges.size(); ++e) {
        if (ns[e].size() != mine.size() || mine.empty())
            continue;
        bool same = true;
        for (const auto &a : mine) {
            bool any = false;
            for (const auto &b : ns[e])
                any = any || dot3(a.data(), b.data()) > 0.99 * std::sqrt(dot3(a.data(), a.data()) * dot3(b.data(), b.data()));
            same = same && any;
        }
        if (!same)
            continue;
        double nd[3] = {0, 0, 0};
        const double nl = chord(nm.edges[e], nd);
        if ((wl < 1e-9) != (nl < 1e-9) || (wl > 1e-9 && std::abs(dot3(wd, nd)) / (wl * nl) < 0.999))
            continue;
        if (choices)
            ++*choices;
        const auto mid = middleOf(nm.edges[e]);
        const double g[3] = {mid[0] - wmid[0], mid[1] - wmid[1], mid[2] - wmid[2]};
        const double gap = std::sqrt(dot3(g, g));
        if (best < 0 || gap < bestGap) {
            best = int(e);
            bestGap = gap;
        }
    }
    return best;
}

// A reopened file's step names its bodies as they were numbered when it was saved (gone ones negated, load),
// while the old Timeline's designs were built again with their own numbers: the step's numbers that aren't in
// its designs become the ones there, the bodies it made and the bodies it replaced, in the order made.
void Document::aliasRecord(QJsonObject &a, const std::map<int, Named> &beforeBodies, const std::map<int, Named> &afterBodies) {
    struct { const std::map<int, Named> &bodies; } before{beforeBodies}, after{afterBodies};
    std::vector<int> made, gone;
    for (const auto &[id, named] : after.bodies)
        if (!before.bodies.count(id))
            made.push_back(id);
    for (const auto &[id, named] : before.bodies)
        if (!after.bodies.count(id))
            gone.push_back(id);
    std::vector<int> recMade, recGone;
    const auto add = [](std::vector<int> &list, int id) { if (std::find(list.begin(), list.end(), id) == list.end()) list.push_back(id); };
    for (const QJsonValue &v : a.value(QStringLiteral("created")).toArray())
        if (!after.bodies.count(v.toInt()))
            add(recMade, v.toInt());
    for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray()) {
        if (!after.bodies.count(v.toArray()[1].toInt()))
            add(recMade, v.toArray()[1].toInt());
        if (!before.bodies.count(v.toArray()[0].toInt()))
            add(recGone, v.toArray()[0].toInt());
    }
    const auto byMade = [](int x, int y) { return std::abs(x) < std::abs(y); };
    std::sort(recMade.begin(), recMade.end(), byMade);
    std::sort(recGone.begin(), recGone.end(), byMade);
    std::map<int, int> to;
    if (recMade.size() == made.size())
        for (std::size_t i = 0; i < made.size(); ++i)
            to[recMade[i]] = made[i];
    if (recGone.size() == gone.size())
        for (std::size_t i = 0; i < gone.size(); ++i)
            to[recGone[i]] = gone[i];
    // A part named on a body neither design has (a step's input it didn't replace was renumbered too): the
    // one input left over, when there is just one.
    std::vector<int> unnamed;
    if (a.value(QStringLiteral("spec")).isObject())
        chamferBodies(a.value(QStringLiteral("spec")).toObject(), [&](int b) {
            if (!before.bodies.count(b) && !after.bodies.count(b) && !to.count(b))
                add(unnamed, b);
            return b;
        });
    if (to.empty() && unnamed.empty())
        return;
    if (unnamed.size() == 1 && before.bodies.size() == 1)
        to[unnamed[0]] = before.bodies.begin()->first;
    const auto id = [&to](int b) { const auto f = to.find(b); return f == to.end() ? b : f->second; };
    const auto ids = [&id](const QJsonArray &list) { QJsonArray out; for (const QJsonValue &v : list) out.append(id(v.toInt())); return out; };
    a.insert(QStringLiteral("created"), ids(a.value(QStringLiteral("created")).toArray()));
    QJsonArray swaps;
    for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray())
        swaps.append(ids(v.toArray()));
    a.insert(QStringLiteral("swaps"), swaps);
    if (a.value(QStringLiteral("spec")).isObject()) {
        QJsonObject spec = heldBodies(a.value(QStringLiteral("spec")).toObject(), id);
        if (edgeKind(a.value(QStringLiteral("type")).toString()))
            spec = chamferBodies(spec, id);
        if (spec.contains(QStringLiteral("skip1")))
            spec.insert(QStringLiteral("skip1"), ids(spec.value(QStringLiteral("skip1")).toArray()));
        if (spec.contains(QStringLiteral("skip2")))
            spec.insert(QStringLiteral("skip2"), ids(spec.value(QStringLiteral("skip2")).toArray()));
        a.insert(QStringLiteral("spec"), spec);
    }
    if (a.value(QStringLiteral("follow")).isObject())
        a.insert(QStringLiteral("follow"), heldBodies(a.value(QStringLiteral("follow")).toObject(), id));
}

// A body made again takes the name it had (Body1 stays Body1, as in Fusion).
void Document::keepName(int now, const Redo &state, int was) {
    const auto old = state.bodies.find(was);
    const auto here = m_bodies.find(now);
    if (old != state.bodies.end() && here != m_bodies.end() && here->second.name != old->second.name)
        here->second.name = old->second.name;
}

void Document::replayOne(Replay &r) {
    const Redo &B = r.before, &A = r.after;
    QJsonObject &a = r.a;
    for (const char *k : {"undoable", "issue", "issue_text", "frozen"})
        a.remove(QLatin1String(k));
    aliasRecord(a, B.bodies, A.bodies);
    const QString type = a.value(QStringLiteral("type")).toString();
    const QString summary = a.value(QStringLiteral("summary")).toString();
    m_openSketch = B.openSketch;
    int changed = 0;
    SketchGeometry changedBefore;
    if (type != QLatin1String("sketch")) {
        // What it did to the sketches, done again element by element on them as they are now.
        for (const auto &[id, named] : A.sketches) {
            const auto was = B.sketches.find(id);
            const auto live = m_sketches.find(id);
            if (was == B.sketches.end() || live == m_sketches.end())
                continue;
            const QJsonObject d = sketchDiff(named.geometry, was->second.geometry);   // undone, it gives the after
            if (diffEmpty(d))
                continue;
            SketchGeometry &g = live->second.geometry;
            const SketchGeometry before = g;
            unDiff(g, d);
            g.nextPoint = std::max(g.nextPoint, before.nextPoint);
            g.nextLine = std::max(g.nextLine, before.nextLine);
            g.nextConstraint = std::max(g.nextConstraint, before.nextConstraint);
            g.nextArc = std::max(g.nextArc, before.nextArc);
            g.nextCurve = std::max(g.nextCurve, before.nextCurve);
            g.nextLink = std::max(g.nextLink, before.nextLink);
            if (id == r.editedSketch && !g.solve())
                r.mark(QStringLiteral("yellow"), QStringLiteral("Its constraints can't all hold on the sketch as it was changed."));
            changed = changed ? -1 : id;
            changedBefore = before;
        }
        if (changed)
            sketchesEdited();
        // What it showed or hid, the bodies followed.
        std::set<QString> flipped;
        std::set_symmetric_difference(B.hidden.begin(), B.hidden.end(), A.hidden.begin(), A.hidden.end(), std::inserter(flipped, flipped.end()));
        for (const QString &key : flipped) {
            QString k = key;
            if (k.startsWith(QLatin1Char('b')))
                k = QStringLiteral("b%1").arg(r.id(k.mid(1).toInt()));
            if (A.hidden.count(key))
                m_hidden.insert(k);
            else
                m_hidden.erase(k);
        }
        if (type == QLatin1String("visibility") && a.value(QStringLiteral("key")).toString().startsWith(QLatin1Char('b')))
            a.insert(QStringLiteral("key"), QStringLiteral("b%1").arg(r.id(a.value(QStringLiteral("key")).toString().mid(1).toInt())));
        if (type == QLatin1String("parameters")) {
            m_params = A.params;
            emit parametersChanged();
        }
    }
    if (type == QLatin1String("sketch")) {
        replaySketch(r);
    } else if (type == QLatin1String("extrude")) {
        replayExtrude(r);
    } else if (edgeKind(type)) {
        replayChamfer(r);
    } else if (type == QLatin1String("construction_plane")) {
        replayPlane(r);
    } else if (type == QLatin1String("move")) {
        // Into the same component again; a body as it is now (followed through the edit).
        QString key = a.value(QStringLiteral("key")).toString();
        if (key.startsWith(QLatin1Char('b'))) {
            int was = key.mid(1).toInt();
            // A file opened again numbers a body cut away later as gone (negative): the old Timeline's own body
            // is the one that changed component across this step.
            if (!B.bodies.count(was))
                for (const auto &[id, named] : B.bodies) {
                    const auto after = A.bodies.find(id);
                    if (after != A.bodies.end() && named.component == a.value(QStringLiteral("from")).toInt()
                            && after->second.component == a.value(QStringLiteral("to")).toInt())
                        was = id;
                }
            key = QStringLiteral("b%1").arg(r.id(was));
        }
        int from = 0, fromIndex = -1;
        if (moveWhy(key, a.value(QStringLiteral("to")).toInt()).isEmpty()
                && placeInto(key, a.value(QStringLiteral("to")).toInt(), -1, &from, &fromIndex)) {
            a.insert(QStringLiteral("key"), key);
            a.insert(QStringLiteral("from"), from);
            a.insert(QStringLiteral("from_index"), fromIndex);
        } else {
            r.mark(QStringLiteral("red"), QStringLiteral("What it moved is gone, or already there."));
        }
        record(a, summary);
        refreshMesh();
    } else if (type == QLatin1String("rename") || type == QLatin1String("remove")) {
        // GB-106: the same thing (a body as it is now, followed through the edit) renamed or taken out again.
        QString key = a.value(QStringLiteral("key")).toString();
        if (key.startsWith(QLatin1Char('b')))
            key = QStringLiteral("b%1").arg(r.id(key.mid(1).toInt()));
        if (nameOf(key).isEmpty() && !(key.startsWith(QLatin1Char('c')) && component(key.mid(1).toInt())->id == key.mid(1).toInt() && key != QLatin1String("c0"))) {
            if (type == QLatin1String("remove"))     // a rename of what is gone is simply left (it isn't a Timeline item)
                r.mark(QStringLiteral("red"), QStringLiteral("What it removed is gone already."));
            record(a, summary);
        } else if (type == QLatin1String("rename")) {
            const QString to = a.value(QStringLiteral("to")).toString();
            a.insert(QStringLiteral("key"), key);
            a.insert(QStringLiteral("from"), nameOf(key));
            const int id = key.mid(1).toInt();
            if (key.startsWith(QLatin1Char('b')))
                m_bodies.at(id).name = to;
            else if (key.startsWith(QLatin1Char('s')))
                m_sketches.at(id).name = to;
            else if (key.startsWith(QLatin1Char('p')))
                m_planes.at(id).name = to;
            else
                component(id)->name = to;
            record(a, summary);
        } else {
            record(takeOut(key), summary);
            refreshMesh();
        }
    } else if (type == QLatin1String("component")) {
        m_nextComponent = a.value(QStringLiteral("id")).toInt();
        m_active = a.value(QStringLiteral("previous_active")).toInt();
        newComponent(a.value(QStringLiteral("parent")).toInt(), a.value(QStringLiteral("made_active")).toBool(true));
    } else if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh")) {
        // An import has nothing to make again: its solid, as it was imported, goes back in.
        const int body = a.value(QStringLiteral("body")).toInt();
        const auto named = A.bodies.find(body);
        if (named != A.bodies.end() && !m_bodies.count(body)) {
            addBody(omamake::BodyId(body), named->second.component, named->second.name);
            m_bodies.at(body).imported = named->second.imported;
            r.adopted.insert(body);
            r.toNew[body] = body;
        }
        const QString at = a.value(QStringLiteral("at")).toString();
        record(a, summary);
        QJsonObject last = m_actions.last().toObject();
        last.insert(QStringLiteral("at"), at);              // its solid is kept by this time stamp
        m_actions[m_actions.size() - 1] = last;
        refreshMesh();
    } else if (type == QLatin1String("fit_surfaces")) {
        // Each body it fitted (several since 2026-12-07), as it was fitted, on that body followed through the edit; a
        // record from before (no "fits"): the newest body then.
        const std::vector<FitPair> pairs = fitPairs(a);
        const std::size_t have = A.beforeFit.size();
        bool gone = false, moved = false;
        for (std::size_t k = 0; k < pairs.size(); ++k) {
            const int was = pairs[k].from < 0 ? int(B.body) : pairs[k].from;
            const int from = r.id(was), fitted = pairs[k].from < 0 ? int(A.body) : pairs[k].body;
            const std::size_t at = have >= pairs.size() ? have - pairs.size() + k : have;   // its entry in A's list
            if (!m_bodies.count(from) || !fitted || at >= have) {
                gone = true;
                continue;
            }
            m_beforeFit.push_back({omamake::BodyId(from), A.beforeFit[at].file, omamake::BodyId(fitted)});
            swapBody(from, omamake::BodyId(fitted));
            r.adopted.insert(fitted);
            r.toNew[fitted] = fitted;
            moved = moved || from != was;
        }
        if (gone)
            r.mark(QStringLiteral("red"), pairs.size() > 1 ? QStringLiteral("A body it fitted is gone.") : QStringLiteral("The body it fitted is gone."));
        else if (moved)
            r.mark(QStringLiteral("yellow"), QStringLiteral("Fitted as the body was before the edit (Fit Curved Surfaces isn't run again by itself)."));
        record(a, summary);
        refreshMesh();
    } else {
        // A sketch step (or anything else): its record kept; one sketch changed, it takes back exactly
        // what was there before (a snapshot), as the edit may have changed what it worked on.
        if (changed > 0 && type != QLatin1String("parameters")) {
            const int snapshot = m_nextSnapshot++;
            m_snapshots[snapshot] = changedBefore;
            a.insert(QStringLiteral("snapshot"), snapshot);
            a.insert(QStringLiteral("sketch"), changed);
            a.remove(QStringLiteral("before"));
        }
        if (type == QLatin1String("activate"))
            m_active = A.active;
        record(a, summary);
    }
    m_openSketch = A.openSketch;
}

void Document::replaySketch(Replay &r) {
    const QJsonObject &a = r.a;
    const int id = a.value(QStringLiteral("id")).toInt();
    const auto old = r.after.sketches.find(id);
    if (old == r.after.sketches.end()) {
        record(a, a.value(QStringLiteral("summary")).toString());
        return;
    }
    QVariantMap plane = old->second.plane;
    plane.remove(QStringLiteral("cplane"));
    plane.remove(QStringLiteral("face"));
    const QVector3D on = plane.value(QStringLiteral("normal")).value<QVector3D>();
    const QVector3D oo = plane.value(QStringLiteral("origin")).value<QVector3D>();
    const QVector3D ox = plane.value(QStringLiteral("xAxis")).value<QVector3D>();
    const auto same = [&](const QVector3D &n, const QVector3D &o) {
        return QVector3D::dotProduct(n, on) > 1 - 1e-9 && std::abs(QVector3D::dotProduct(oo - o, n)) < 1e-6;
    };
    const QJsonObject follow = a.value(QStringLiteral("follow")).toObject();
    QJsonObject followNow = follow;
    const QString kind = follow.value(QStringLiteral("kind")).toString();
    if (kind == QLatin1String("cplane")) {
        const auto p = m_planes.find(follow.value(QStringLiteral("id")).toInt());
        if (p == m_planes.end()) {
            r.mark(QStringLiteral("red"), QStringLiteral("The construction plane it was drawn on is gone; it stays where it was."));
        } else {
            const QVariantMap &now = p->second.plane;
            QVector3D n = now.value(QStringLiteral("normal")).value<QVector3D>(), x = now.value(QStringLiteral("xAxis")).value<QVector3D>();
            const QVector3D y = now.value(QStringLiteral("yAxis")).value<QVector3D>(), o = now.value(QStringLiteral("origin")).value<QVector3D>();
            QVariantList exact = now.value(QStringLiteral("exact")).toList();
            if (QVector3D::dotProduct(n, on) < 0) {      // it faced the other way (Sketch.qml cplaneFacing)
                n = -n;
                x = -x;
                if (exact.size() == 9)
                    for (int k = 3; k < 6; ++k)
                        exact[k] = -exact[k].toDouble();
            }
            if (!same(n, o)) {                         // the plane moved: the sketch goes with it
                plane.insert(QStringLiteral("origin"), o);
                plane.insert(QStringLiteral("normal"), n);
                plane.insert(QStringLiteral("xAxis"), x);
                plane.insert(QStringLiteral("yAxis"), y);
                if (exact.size() == 9)
                    plane.insert(QStringLiteral("exact"), exact);
                else
                    plane.remove(QStringLiteral("exact"));
            }
        }
    } else if (kind == QLatin1String("face")) {
        QString level;
        const int g = refindPart(QStringLiteral("face"), follow.toVariantMap(), r.before, r.toNew, level);
        const QVariantMap f = g >= 0 ? facePlane(g) : QVariantMap{};
        if (g < 0 || !f.value(QStringLiteral("flat")).toBool()) {
            r.mark(QStringLiteral("red"), QStringLiteral("The face it was drawn on is gone; it stays where it was."));
        } else {
            r.mark(level, QStringLiteral("The face it was drawn on moved; it was found again."));
            QVector3D n = f.value(QStringLiteral("normal")).value<QVector3D>().normalized();
            if (QVector3D::dotProduct(n, on) < 0)
                n = -n;
            const QVector3D o = f.value(QStringLiteral("origin")).value<QVector3D>();
            if (!same(n, o)) {                         // the face moved: the sketch goes with it
                const QVector3D origin = oo - QVector3D::dotProduct(oo - o, n) * n;
                const QVector3D x = (ox - QVector3D::dotProduct(ox, n) * n).normalized();
                plane.insert(QStringLiteral("origin"), origin);
                plane.insert(QStringLiteral("normal"), n);
                plane.insert(QStringLiteral("xAxis"), x);
                plane.insert(QStringLiteral("yAxis"), QVector3D::crossProduct(n, x));
                plane.remove(QStringLiteral("exact"));
            }
            followNow = heldRefs(QJsonObject{{QStringLiteral("kind"), QStringLiteral("face")}, {QStringLiteral("face"), g}});
        }
    }
    const int was = m_active, nextBefore = m_nextSketch;
    m_active = a.value(QStringLiteral("component")).toInt();
    Component *owner = component(m_active);
    if (!owner) {
        m_active = was;
        owner = component(m_active);
    }
    const int numberBefore = owner->nextSketch;
    bool okNumber = false;
    const int number = a.value(QStringLiteral("name")).toString().mid(6).toInt(&okNumber);
    owner->nextSketch = okNumber ? number : numberBefore;
    m_nextSketch = id;
    addSketch(plane);
    owner = component(m_active);
    owner->nextSketch = std::max(numberBefore, owner->nextSketch);
    m_nextSketch = std::max(nextBefore, id + 1);
    m_active = was;
    if (!follow.isEmpty()) {
        QJsonObject last = m_actions.last().toObject();
        last.insert(QStringLiteral("follow"), followNow);
        m_actions[m_actions.size() - 1] = last;
    }
}

void Document::replayExtrude(Replay &r) {
    QVariantMap spec = r.a.value(QStringLiteral("spec")).toObject().toVariantMap();
    const bool revolve = spec.value(QStringLiteral("kind")).toString() == QLatin1String("revolve");
    QString level, failed;
    // Its areas: a face found again on the body it is now, a sketch's area by where it lies.
    QVariantList areas;
    for (const QVariant &v : spec.value(QStringLiteral("areas")).toList()) {
        QVariantMap area = v.toMap();
        if (area.value(QStringLiteral("kind")).toString() == QLatin1String("face")) {
            const int g = refindPart(QStringLiteral("face"), area, r.before, r.toNew, level);
            if (g < 0) {
                failed = QStringLiteral("The face it was made from is gone.");
            } else {
                area.remove(QStringLiteral("held"));
                area.insert(QStringLiteral("face"), g);
            }
        } else {
            const int s = area.value(QStringLiteral("sketch")).toInt();
            const auto was = r.before.sketches.find(s);
            const int p = was == r.before.sketches.end() ? -1 : refindProfile(s, area.value(QStringLiteral("profile")).toInt(), was->second.geometry, level);
            if (p < 0)
                failed = QStringLiteral("The sketch area it was made from isn't there any more.");
            else
                area.insert(QStringLiteral("profile"), p);
        }
        areas << area;
    }
    spec.insert(QStringLiteral("areas"), areas);
    for (const char *key : {"target1", "target2"}) {
        QVariantMap t = spec.value(QLatin1String(key)).toMap();
        const QString kind = t.value(QStringLiteral("kind")).toString();
        if (kind != QLatin1String("face") && kind != QLatin1String("edge") && kind != QLatin1String("point"))
            continue;
        const int g = refindPart(kind, t, r.before, r.toNew, level);
        if (g < 0) {
            failed = QStringLiteral("What it was extruded up to is gone.");
            continue;
        }
        t.remove(QStringLiteral("held"));
        t.insert(t.contains(kind) ? kind : QStringLiteral("index"), g);
        spec.insert(QLatin1String(key), t);
    }
    for (const char *key : {"skip1", "skip2"}) {
        QVariantList ids;
        for (const QVariant &v : spec.value(QLatin1String(key)).toList())
            if (m_bodies.count(r.id(v.toInt())))
                ids << r.id(v.toInt());
        spec.insert(QLatin1String(key), ids);
    }
    if (revolve) {
        const QVariantMap axis = spec.value(QStringLiteral("axis")).toMap();
        if (axis.value(QStringLiteral("kind")).toString() == QLatin1String("sketch_line")) {
            const auto s = m_sketches.find(axis.value(QStringLiteral("sketch")).toInt());
            if (s == m_sketches.end() || !s->second.geometry.hasLine(axis.value(QStringLiteral("index")).toInt()))
                failed = QStringLiteral("The line it was revolved about is gone.");
        }
    }
    r.mark(level, QStringLiteral("Something it was made from moved or changed; it was found again."));
    r.a.insert(QStringLiteral("spec"), QJsonObject::fromVariantMap(spec));    // kept (red too): its parts as found now
    if (failed.isEmpty()) {
        ExtrudeJob job;
        QString why;
        if (!readExtrude(spec, job, why)) {
            failed = why;
        } else {
            std::optional<ExtrudeResult> made;
            offUiThread(QStringLiteral("Rebuilding"), [&] {
                planExtrude(job);
                made.emplace(computeExtrudeTrying(job));
            });
            const QVariantMap done = applyExtrude(std::move(*made), spec);
            if (!done.value(QStringLiteral("ok")).toBool()) {
                failed = done.value(QStringLiteral("why")).toString();
            } else {
                const QVariantList now = done.value(QStringLiteral("created")).toList();
                const QJsonArray was = r.a.value(QStringLiteral("created")).toArray();
                if (now.size() != was.size())
                    r.mark(QStringLiteral("yellow"), QStringLiteral("It makes a different number of bodies now."));
                for (int k = 0; k < std::min(int(now.size()), int(was.size())); ++k) {
                    r.toNew[was[k].toInt()] = now[k].toInt();
                    keepName(now[k].toInt(), r.after, was[k].toInt());
                }
                const auto &swaps = m_extrudeKeep.at(m_extrudeToken - 1);
                for (const QJsonValue &v : r.a.value(QStringLiteral("swaps")).toArray()) {
                    const int from = r.id(v.toArray()[0].toInt());
                    for (const auto &[o, n] : swaps)
                        if (o == from)
                            r.toNew[v.toArray()[1].toInt()] = n;
                }
                return;
            }
        }
    }
    freezeBodies(r, failed.isEmpty() ? QStringLiteral("It can't be made now.") : failed);
}

void Document::replayChamfer(Replay &r) {
    bool lost = false, unplaced = false, otherEngine = false;
    QString level;
    // A face it works on, by where it is when the step kept that (faceWhere, 2026-11-26): the other engine numbers
    // faces otherwise. One kept before then is by number only, right only in the engine that numbered it.
    const bool hereLite = m_engine->name().rfind("Lite", 0) == 0;
    const auto placed = [&](const QString &kind, QJsonObject ref) {
        if (kind != QLatin1String("face"))
            return ref;
        const QJsonObject where = ref.value(QStringLiteral("where")).toObject();
        if (where.isEmpty()) {
            if (!m_numberedBy.isEmpty() && (m_numberedBy == QLatin1String("Lite")) != hereLite)
                unplaced = otherEngine = true;
            return ref;
        }
        const int g = faceByWhere(ref.value(QStringLiteral("body")).toInt(), ref.value(QStringLiteral("face")).toInt(-1), where.toVariantMap());
        if (g < 0)
            unplaced = true;
        else
            ref.insert(QStringLiteral("face"), g);
        return ref;
    };
    // Each edge, face and corner it works on, on the body that body became: found again (refindPart).
    const auto again = [&](const QString &kind, QJsonObject ref) {
        const int was = ref.value(QStringLiteral("body")).toInt(), now = r.id(was);
        if (now == was && m_bodies.count(now))
            return placed(kind, ref);
        const QVariantMap held{{QStringLiteral("held"), QVariantMap{{QStringLiteral("body"), was}, {kind, ref.value(kind).toInt()}}}};
        const int g = m_bodies.count(now) ? refindPart(kind, held, r.before, r.toNew, level) : -1;
        const int base = g < 0 ? -1 : partBase(kind, now);
        if (g < 0 || base < 0) {
            lost = true;
            ref.insert(QStringLiteral("body"), now);
            return ref;
        }
        ref.insert(QStringLiteral("body"), now);
        ref.insert(kind, g - base);
        if (kind == QLatin1String("edge") && std::size_t(g) < m_mesh.edges.size()) {
            const auto mid = middleOf(m_mesh.edges[std::size_t(g)]);
            ref.insert(QStringLiteral("at"), QJsonArray{mid[0], mid[1], mid[2]});
        } else if (kind == QLatin1String("point") && std::size_t(g) * 3 + 2 < m_mesh.points.size()) {
            ref.insert(QStringLiteral("at"), QJsonArray{m_mesh.points[std::size_t(g) * 3], m_mesh.points[std::size_t(g) * 3 + 1], m_mesh.points[std::size_t(g) * 3 + 2]});
        }
        return placed(kind, ref);
    };
    const auto list = [&](const QString &kind, const QJsonArray &in) {
        QJsonArray out;
        for (const QJsonValue &v : in)
            out.append(again(kind, v.toObject()));
        return out;
    };
    QJsonObject spec = r.a.value(QStringLiteral("spec")).toObject();
    {   // A reopened file's step names bodies gone before it was saved: they are the ones it replaced then (as
        // Document::rewindStep matches them), in the order they were made.
        std::set<int> named;
        chamferBodies(spec, [&named](int b) { named.insert(b); return b; });
        std::vector<int> missing, replaced;
        for (const int b : named)
            if (!r.before.bodies.count(b) && !m_bodies.count(b) && !r.toNew.count(b))
                missing.push_back(b);
        for (const auto &[id, named2] : r.before.bodies)
            if (!r.after.bodies.count(id) && !named.count(id))
                replaced.push_back(id);
        std::sort(missing.begin(), missing.end(), [](int a, int b) { return std::abs(a) < std::abs(b); });
        if (!missing.empty() && missing.size() == replaced.size()) {
            std::map<int, int> to;
            for (std::size_t i = 0; i < missing.size(); ++i)
                to[missing[i]] = replaced[i];
            spec = chamferBodies(spec, [&to](int b) { return to.count(b) ? to.at(b) : b; });
        }
    }
    QJsonArray sets;
    for (const QJsonValue &sv : spec.value(QStringLiteral("sets")).toArray()) {
        QJsonObject set = sv.toObject();
        set.insert(QStringLiteral("edges"), list(QStringLiteral("edge"), set.value(QStringLiteral("edges")).toArray()));
        set.insert(QStringLiteral("faces"), list(QStringLiteral("face"), set.value(QStringLiteral("faces")).toArray()));
        if (set.contains(QStringLiteral("edits"))) {   // a thread's change: its body as it is now (no face to find)
            QJsonArray edits;
            for (const QJsonValue &v : set.value(QStringLiteral("edits")).toArray()) {
                QJsonObject e = v.toObject();
                e.insert(QStringLiteral("body"), r.id(e.value(QStringLiteral("body")).toInt()));
                edits.append(e);
            }
            set.insert(QStringLiteral("edits"), edits);
        }
        set.insert(QStringLiteral("points"), list(QStringLiteral("point"), set.value(QStringLiteral("points")).toArray()));
        QJsonArray features;
        for (const QJsonValue &fv : set.value(QStringLiteral("features")).toArray()) {
            QJsonObject f = fv.toObject();
            f.insert(QStringLiteral("edges"), list(QStringLiteral("edge"), f.value(QStringLiteral("edges")).toArray()));
            features.append(f);
        }
        set.insert(QStringLiteral("features"), features);
        sets.append(set);
    }
    spec.insert(QStringLiteral("sets"), sets);
    r.a.insert(QStringLiteral("spec"), spec);         // kept (red too): on the bodies of now, so a later edit can try it again
    r.mark(level, QStringLiteral("An edge it works on moved or changed; it was found again."));
    if (lost)
        r.mark(QStringLiteral("yellow"), QStringLiteral("Some of what it worked on isn't there any more; the rest is made."));
    lost = false;
    for (const QJsonValue &sv : sets)
        for (const char *key : {"edges", "faces", "points", "edits"})
            for (const QJsonValue &v : sv.toObject().value(QLatin1String(key)).toArray())
                lost = lost || !m_bodies.count(v.toObject().value(QStringLiteral("body")).toInt());
    QString failed;
    if (lost) {
        failed = QStringLiteral("A body it works on is gone.");
    } else if (otherEngine) {
        failed = QStringLiteral("It was made with the %1 engine before steps kept where their faces are, so this engine can't tell which faces "
                                "it works on. Open and save the file once with the %1 engine, then this one can make it.").arg(m_numberedBy);
    } else if (unplaced) {
        failed = QStringLiteral("A face it works on can't be found on the model now.");
    } else {
        ChamferJob job;
        QString why;
        if (!readChamfer(spec.toVariantMap(), job, why)) {
            failed = why;
        } else {
            std::optional<ChamferResult> made;
            offUiThread(QStringLiteral("Rebuilding"), [&] { made.emplace(computeChamfer(job)); });
            if (made->swaps.empty()) {
                failed = made->skipped.isEmpty() ? QStringLiteral("Nothing it works on could be made.")
                                                 : QStringLiteral("It can't be made now: ") + made->skipped.join(QStringLiteral("; "));
            } else {
                const QVariantMap done = applyChamfer(std::move(*made), spec.toVariantMap(), job.lost);
                if (!done.value(QStringLiteral("ok")).toBool()) {
                    failed = done.value(QStringLiteral("why")).toString();
                } else {
                    const auto &swaps = m_extrudeKeep.at(m_extrudeToken - 1);
                    for (const QJsonValue &v : r.a.value(QStringLiteral("swaps")).toArray()) {
                        const int from = r.id(v.toArray()[0].toInt());
                        for (const auto &[o, n] : swaps)
                            if (o == from)
                                r.toNew[v.toArray()[1].toInt()] = n;
                    }
                    return;
                }
            }
        }
    }
    freezeBodies(r, failed);
}

void Document::replayPlane(Replay &r) {
    QVariantMap spec = r.a.value(QStringLiteral("spec")).toObject().toVariantMap();
    QString level, failed;
    QVariantList refs;
    for (const QVariant &v : spec.value(QStringLiteral("refs")).toList()) {
        QVariantMap ref = v.toMap();
        const QString kind = ref.value(QStringLiteral("kind")).toString();
        if (kind == QLatin1String("face") || kind == QLatin1String("edge") || kind == QLatin1String("point")) {
            const int g = refindPart(kind, ref, r.before, r.toNew, level);
            if (g < 0) {
                failed = QStringLiteral("The %1 it was made from is gone.").arg(kind == QLatin1String("point") ? QStringLiteral("corner") : kind);
            } else {
                ref.remove(QStringLiteral("held"));
                ref.insert(kind, g);
            }
        } else if (kind == QLatin1String("cplane") && !m_planes.count(ref.value(QStringLiteral("id")).toInt())) {
            failed = QStringLiteral("The plane it was made from is gone.");
        } else if (kind.startsWith(QLatin1String("sketch_")) && !m_sketches.count(ref.value(QStringLiteral("sketch")).toInt())) {
            failed = QStringLiteral("The sketch it was made from is gone.");
        }
        refs << ref;
    }
    spec.insert(QStringLiteral("refs"), refs);
    r.a.insert(QStringLiteral("spec"), QJsonObject::fromVariantMap(spec));
    r.mark(level, QStringLiteral("Something it was made from moved or changed; it was found again."));
    const int id = r.a.value(QStringLiteral("id")).toInt();
    const auto old = r.after.planes.find(id);
    const int nextBefore = m_nextPlane;
    if (failed.isEmpty() && !m_planes.count(id)) {
        m_nextPlane = id;
        const QVariantMap done = addConstructionPlane(spec);
        m_nextPlane = std::max(nextBefore, id + 1);
        if (done.value(QStringLiteral("ok")).toBool()) {
            if (old != r.after.planes.end() && m_planes.count(id)) {      // its own name, as it was
                m_planes[id].name = old->second.name;
                QJsonObject last = m_actions.last().toObject();
                last.insert(QStringLiteral("name"), old->second.name);
                last.insert(QStringLiteral("summary"), r.a.value(QStringLiteral("summary")));
                m_actions[m_actions.size() - 1] = last;
            }
            return;
        }
        failed = done.value(QStringLiteral("why")).toString();
    }
    // It can't be made: it stays where it was (red).
    if (old != r.after.planes.end())
        m_planes[id] = old->second;
    m_nextPlane = std::max(m_nextPlane, id + 1);
    r.mark(QStringLiteral("red"), (failed.isEmpty() ? QStringLiteral("It can't be made now.") : failed) + QStringLiteral(" It stays where it was."));
    record(r.a, r.a.value(QStringLiteral("summary")).toString());
    emit structureChanged();
}

// A body step that can't be made again keeps the shape it had (owner, 2026-11-19): its old result goes in
// place of the bodies it worked on, so the steps after it build on that; red. Its solids travel in the record.
void Document::freezeBodies(Replay &r, const QString &why) {
    const Redo &A = r.after;
    QJsonObject rec = r.a;
    const int token = m_extrudeToken++;
    std::vector<std::pair<int, int>> pairs;
    QJsonArray created, swaps, frozen;
    const auto keepSolid = [&](int now, int was) {
        const auto named = A.bodies.find(now);
        frozen.append(QJsonObject{{QStringLiteral("id"), now}, {QStringLiteral("was"), was},
                                  {QStringLiteral("name"), named == A.bodies.end() ? QString() : named->second.name},
                                  {QStringLiteral("component"), named == A.bodies.end() ? 0 : named->second.component},
                                  {QStringLiteral("solid"), QString::fromLatin1(omamake::packBytes(QByteArray::fromStdString(m_engine->saveBody(omamake::BodyId(now)))).toBase64())}});
        r.adopted.insert(now);
        r.toNew[now] = now;
    };
    std::vector<int> replaced;           // what it replaced in the old Timeline (a reopened file's gone ids)
    for (const auto &[id, named] : r.before.bodies)
        if (!A.bodies.count(id))
            replaced.push_back(id);
    std::size_t nextReplaced = 0;
    for (const QJsonValue &v : r.a.value(QStringLiteral("swaps")).toArray()) {
        const int was = v.toArray()[0].toInt(), now = v.toArray()[1].toInt();
        if (m_edit.gone.count(was)) {        // GB-106: what it changed was deleted: it stays gone
            m_edit.gone.insert(now);
            continue;
        }
        if (!A.bodies.count(now) || m_bodies.count(now))
            continue;
        int live = r.id(was);
        if (!m_bodies.count(live) && nextReplaced < replaced.size())
            live = r.id(replaced[nextReplaced++]);
        if (m_bodies.count(live)) {
            swapBody(live, omamake::BodyId(now));
            pairs.push_back({live, now});
            swaps.append(QJsonArray{live, now});
            keepSolid(now, live);
        } else {
            const auto named = A.bodies.find(now);
            addBody(omamake::BodyId(now), named->second.component, named->second.name);
            created.append(now);
            keepSolid(now, 0);
        }
    }
    for (const QJsonValue &v : r.a.value(QStringLiteral("created")).toArray()) {
        const int now = v.toInt();
        const auto named = A.bodies.find(now);
        if (named == A.bodies.end() || m_bodies.count(now))
            continue;
        addBody(omamake::BodyId(now), named->second.component, named->second.name);
        created.append(now);
        keepSolid(now, 0);
    }
    m_extrudeKeep[token] = pairs;
    rec.insert(QStringLiteral("token"), token);
    rec.insert(QStringLiteral("created"), created);
    rec.insert(QStringLiteral("swaps"), swaps);
    rec.insert(QStringLiteral("components"), QJsonArray{});
    rec.insert(QStringLiteral("frozen"), frozen);
    r.mark(QStringLiteral("red"), why + QStringLiteral(" It keeps the shape it had before the edit."));
    record(rec, rec.value(QStringLiteral("summary")).toString());
    refreshMesh();
    emit changed();
    emit structureChanged();
}

// --- a Timeline edit as one Ctrl+Z / Ctrl+Y -------------------------------------------------------------------------

// Ready when the design is as the change left it: at the end, or (a Remove put in back in time, GB-106) with the
// marker where the change left it and the same steps after it.
bool Document::editUndoReady() const {
    if (m_edit.on || m_editUndo.empty() || m_importing || m_working)
        return false;
    const EditUndo &e = m_editUndo.back();
    if (m_future.empty())
        return e.at == int(m_actions.size());
    return e.markerNew >= 0 && int(m_actions.size()) == e.markerNew && int(m_actions.size() + m_future.size()) == e.at && !futureStale();
}

bool Document::editRedoReady() const {
    if (m_edit.on || m_editRedo.empty() || m_importing || m_working)
        return false;
    const EditUndo &e = m_editRedo.back();
    if (e.depth != int(m_redo.size()))
        return false;
    if (m_future.empty())
        return e.at == int(m_actions.size());
    return e.markerOld >= 0 && int(m_actions.size()) == e.markerOld && int(m_actions.size() + m_future.size()) == e.at && !futureStale();
}

// The steps after the edited one swapped for the other Timeline's (Ctrl+Z: as they were before the edit; Ctrl+Y:
// as the edit made them), each exactly as it was kept; Ctrl+Y's own steps stay aside meanwhile.
QVariantMap Document::swapEdit(std::vector<EditUndo> &from, std::vector<EditUndo> &to, const QString &verb) {
    EditUndo e = std::move(from.back());
    from.pop_back();
    std::vector<Redo> redoKept = std::move(m_redo);
    m_redo.clear();
    rewindTo(e.base);
    if (int(m_actions.size()) != e.base) {   // can't be gone back to: left as it is
        rewindTo(int(m_actions.size() + m_future.size()));
        m_redo = std::move(redoKept);
        from.push_back(std::move(e));
        return {};
    }
    std::swap(m_future, e.future);
    std::swap(m_loaded, e.loaded);           // whether those steps came from the file, and their rebuilt designs
    {
        std::map<int, Built> tail;
        for (auto it = m_built.upper_bound(e.base); it != m_built.end();) {
            tail.insert(*it);
            it = m_built.erase(it);
        }
        for (auto &[c, b] : e.built)
            m_built[c] = b;
        e.built = std::move(tail);
    }
    m_staleAt = 0;
    rewindTo(e.base + int(m_future.size()));
    e.at = int(m_actions.size());
    // GB-106: a Remove put in back in time: the marker goes back to where it was (undo) or after it (redo).
    const int markerTo = verb == QLatin1String("undid") ? e.markerOld : e.markerNew;
    if (markerTo >= 0)
        rewindTo(markerTo);
    m_redo = std::move(redoKept);
    e.depth = int(m_redo.size());
    const QString summary = e.plain ? e.summary : QStringLiteral("Change to ") + e.summary;
    to.push_back(std::move(e));
    qInfo().noquote() << "history:" << verb + QStringLiteral(":") << summary;
    emit historyChanged();
    announceAll();
    return {{QStringLiteral("type"), QStringLiteral("timeline_edit")}, {QStringLiteral("summary"), summary}};
}

// Kept Timelines from `keep` on are let go, with every solid only they hold.
void Document::dropEditStates(std::vector<EditUndo> &list, std::size_t keep) {
    if (keep >= list.size())
        return;
    std::vector<EditUndo> going;
    for (std::size_t i = keep; i < list.size(); ++i)
        going.push_back(std::move(list[i]));
    list.resize(keep);
    std::set<int> used;
    const auto note = [&used](const Redo &r) {
        for (const auto &[id, named] : r.bodies)
            used.insert(id);
        for (const omamake::BodyId b : r.parked)
            used.insert(int(b));
    };
    for (const auto &[id, named] : m_bodies)
        used.insert(id);
    for (const auto &[token, pairs] : m_extrudeKeep)
        for (const auto &[a, b] : pairs) {
            used.insert(a);
            used.insert(b);
        }
    for (const Fitted &f : m_beforeFit)
        used.insert(int(f.body));
    used.insert(m_builtOwned.begin(), m_builtOwned.end());
    for (const Redo &r : m_future)
        note(r);
    for (const Redo &r : m_redo)
        note(r);
    for (const Redo &r : m_edit.redoKept)
        note(r);
    for (const auto *other : {&m_editUndo, &m_editRedo})
        for (const EditUndo &e : *other)
            for (const Redo &r : e.future)
                note(r);
    std::set<int> gone;
    for (const EditUndo &e : going)
        for (const Redo &r : e.future) {
            std::vector<int> ids;
            for (const auto &[id, named] : r.bodies)
                ids.push_back(id);
            for (const omamake::BodyId b : r.parked)
                ids.push_back(int(b));
            for (const int id : ids)
                if (id > 0 && !used.count(id) && gone.insert(id).second) {
                    m_engine->release(omamake::BodyId(id));
                    m_meshCache.erase(id);
                }
        }
}

// --- finding the model's parts again -----------------------------------------------------------------------------

// Where a model part numbered in a design of then was: which body, and its number in that body. The model was
// numbered body by body, in id order, the shown ones only (refreshMesh).
// A body's mesh when its solid is still about (one that went before a reopened file was saved isn't): else null.
const omamake::Mesh *Document::meshIfAlive(int id) const {
    if (m_meshCache.count(id))
        return &m_meshCache.at(id).get();
    if (id <= 0)
        return nullptr;
    try {
        return &bodyMesh(id);
    } catch (const std::exception &) {
        return nullptr;
    }
}

// A record's held parts on this window's bodies (load): `id` maps the file's body numbers.
QJsonObject Document::heldBodies(const QJsonObject &spec, const std::function<int(int)> &id) {
    QJsonObject out = spec;
    for (auto it = out.begin(); it != out.end(); ++it) {
        if (it.key() == QLatin1String("held") && it.value().isObject()) {
            QJsonObject held = it.value().toObject();
            held.insert(QStringLiteral("body"), id(held.value(QStringLiteral("body")).toInt()));
            it.value() = held;
        } else if (it.value().isObject()) {
            it.value() = heldBodies(it.value().toObject(), id);
        } else if (it.value().isArray()) {
            QJsonArray list = it.value().toArray();
            for (int i = 0; i < list.size(); ++i)
                if (list[i].isObject())
                    list[i] = heldBodies(list[i].toObject(), id);
            it.value() = list;
        }
    }
    return out;
}

bool Document::oldPart(const Redo &state, const QString &kind, int global, int &body, int &local) const {
    if (global < 0)
        return false;
    const auto hiddenComponent = [&state](int c) {
        for (int guard = 0; c > 0 && guard < 64; ++guard) {
            if (state.hidden.count(QStringLiteral("c%1").arg(c)))
                return true;
            int parent = 0;
            for (const Component &k : state.components)
                if (k.id == c)
                    parent = k.parent;
            c = parent;
        }
        return false;
    };
    int base = 0;
    for (const auto &[id, named] : state.bodies) {
        if (state.hidden.count(QStringLiteral("b%1").arg(id)) || hiddenComponent(named.component))
            continue;
        const omamake::Mesh *alive = meshIfAlive(id);
        if (!alive)
            return false;
        const omamake::Mesh &m = *alive;
        const int count = kind == QLatin1String("face") ? int(m.faceCount) : kind == QLatin1String("edge") ? int(m.edges.size()) : int(m.points.size() / 3);
        if (global < base + count) {
            body = id;
            local = global - base;
            return true;
        }
        base += count;
    }
    return false;
}

int Document::partBase(const QString &kind, int body) const {
    const std::vector<int> &map = kind == QLatin1String("face") ? m_faceBody : kind == QLatin1String("edge") ? m_edgeBody : m_pointBody;
    const auto found = std::find(map.begin(), map.end(), body);
    return found == map.end() ? -1 : int(found - map.begin());
}

int Document::globalPart(const QString &kind, const QVariantMap &ref) const {
    const int body = ref.value(QStringLiteral("body")).toInt();
    if (!m_bodies.count(body))
        return -1;
    int local = -1;
    if (kind == QLatin1String("edge"))
        local = findEdge(body, ref.value(QStringLiteral("edge")).toInt(), ref.value(QStringLiteral("at")).toList());
    else if (kind == QLatin1String("point"))
        local = findPoint(body, ref.value(QStringLiteral("point")).toInt(), ref.value(QStringLiteral("at")).toList());
    else
        local = ref.value(QStringLiteral("face")).toInt();
    const int base = partBase(kind, body);
    return base < 0 || local < 0 ? -1 : base + local;
}

// A face, edge or corner a step named (by the whole model's number then, and by its body when recorded since
// GB-102), on the model as it is now: the same one when it is still there (on the body that body became),
// else the one most like it (`level` yellow), else -1.
int Document::refindPart(const QString &kind, const QVariantMap &ref, const Redo &before, const std::map<int, int> &toNew, QString &level) const {
    int body = 0, local = -1;
    const QVariantMap held = ref.value(QStringLiteral("held")).toMap();
    if (!held.isEmpty() && meshIfAlive(held.value(QStringLiteral("body")).toInt())) {
        body = held.value(QStringLiteral("body")).toInt();
        local = held.value(kind, -1).toInt();
    } else if (!oldPart(before, kind, ref.value(kind, ref.value(QStringLiteral("index"), -1)).toInt(), body, local)) {
        return -1;                       // (a reopened file's held body is gone: by its number in the design then)
    }
    if (!body || local < 0)
        return -1;
    const auto mapped = toNew.find(body);
    const int now = mapped == toNew.end() ? body : mapped->second;
    if (!m_bodies.count(now))
        return -1;
    const int base = partBase(kind, now);
    if (base < 0)
        return -1;
    if (now == body)                     // the same solid: the same part
        return base + local;
    const omamake::Mesh *omp = meshIfAlive(body), *nmp = meshIfAlive(now);
    if (!omp || !nmp)
        return -1;
    const omamake::Mesh &om = *omp, &nm = *nmp;
    if (kind == QLatin1String("edge") || kind == QLatin1String("point")) {
        if (kind == QLatin1String("edge") && std::size_t(local) >= om.edges.size())
            return -1;
        if (kind == QLatin1String("point") && std::size_t(local) * 3 + 2 >= om.points.size())
            return -1;
        double p[3];
        if (kind == QLatin1String("edge")) {
            const auto mid = middleOf(om.edges[std::size_t(local)]);
            std::copy(mid.begin(), mid.end(), p);
        } else {
            for (int k = 0; k < 3; ++k)
                p[k] = om.points[std::size_t(local) * 3 + std::size_t(k)];
        }
        const int at = kind == QLatin1String("edge") ? findEdge(now, local, listOf(p)) : findPoint(now, local, listOf(p));
        if (at == local)
            return base + local;                 // still there
        if (at >= 0 && kind == QLatin1String("point"))
            return base + at;                    // the same corner, numbered otherwise
        if (at >= 0 && std::size_t(at) < nm.edges.size()) {   // the same edge (same ends), numbered otherwise
            const std::vector<float> &a = om.edges[std::size_t(local)], &b = nm.edges[std::size_t(at)];
            const auto gap = [](const float *x, const float *y) { return std::hypot(x[0] - y[0], x[1] - y[1], x[2] - y[2]); };
            const double tol = 1e-5 * std::max(meshSize(nm), 1.0) + 1e-5;
            if (a.size() >= 6 && b.size() >= 6) {
                const float *a0 = a.data(), *a1 = a.data() + a.size() - 3, *b0 = b.data(), *b1 = b.data() + b.size() - 3;
                if ((gap(a0, b0) < tol && gap(a1, b1) < tol) || (gap(a0, b1) < tol && gap(a1, b0) < tol))
                    return base + at;
            }
        }
        // Moved with the rest (owner, 2026-11-19: an edge that only rode along with a change, a taller extrude
        // under a top-edge fillet, is no news): no mark. Yellow only when it had to be guessed.
        if (sameByNumber(kind, om, nm, local, nullptr, nullptr))
            return base + local;
        if (kind == QLatin1String("edge")) {     // the edge between faces facing the same ways, the nearest
            int choices = 0;
            const int found = edgeLike(body, om, local, now, nm, &choices);
            if (found >= 0) {
                if (choices > 1)
                    level = QStringLiteral("yellow");
                return base + found;
            }
        }
        if (at >= 0)
            level = QStringLiteral("yellow");    // another one there now
        return at < 0 ? -1 : base + at;
    }
    // A face: the same plane (a curved one: the same place and size), by its number first, else the nearest.
    const std::vector<FaceSig> was = faceSigs(om), is = faceSigs(nm);
    if (std::size_t(local) >= was.size())
        return -1;
    const FaceSig &w = was[std::size_t(local)];
    const double size = std::max(meshSize(nm), 1.0);
    const double tol = 1e-5 * size + 1e-5;
    const auto like = [&](const FaceSig &s) {
        if (w.flat != s.flat)
            return false;
        if (w.flat) {
            const double d[3] = {w.c[0] - s.c[0], w.c[1] - s.c[1], w.c[2] - s.c[2]};
            return dot3(w.n, s.n) > 1 - 1e-6 && std::abs(dot3(d, s.n)) < tol;
        }
        const double d[3] = {w.c[0] - s.c[0], w.c[1] - s.c[1], w.c[2] - s.c[2]};
        return std::sqrt(dot3(d, d)) < tol && std::abs(w.area - s.area) < 1e-3 * w.area;
    };
    if (std::size_t(local) < is.size() && like(is[std::size_t(local)]))
        return base + local;
    for (std::size_t i = 0; i < is.size(); ++i)          // the same face, numbered otherwise
        if (like(is[i]) && std::abs(is[i].area - w.area) < 1e-4 * std::max(w.area, 1e-9)) {
            const double d[3] = {w.c[0] - is[i].c[0], w.c[1] - is[i].c[1], w.c[2] - is[i].c[2]};
            if (std::sqrt(dot3(d, d)) < tol)
                return base + int(i);
        }
    if (sameByNumber(kind, om, nm, local, &was, &is))
        return base + local;                     // moved with the rest: no mark
    int best = -1, choices = 0;
    double bestGap = 0;
    for (std::size_t i = 0; i < is.size(); ++i) {
        const FaceSig &s = is[i];
        const double d[3] = {w.c[0] - s.c[0], w.c[1] - s.c[1], w.c[2] - s.c[2]};
        const double gap = std::sqrt(dot3(d, d));
        bool ok = like(s);
        if (!ok && w.flat && s.flat)             // moved (however far) or tilted a little: the nearest facing the same way
            ok = dot3(w.n, s.n) > 0.999;
        if (!ok && !w.flat && !s.flat)
            ok = gap < 0.25 * size && s.area > 0.5 * w.area && s.area < 2 * w.area;
        choices += ok;
        if (ok && (best < 0 || gap < bestGap)) {
            best = int(i);
            bestGap = gap;
        }
    }
    if (best < 0)
        return -1;
    if (choices > 1)                             // one of several: a guess, worth a look
        level = QStringLiteral("yellow");
    return base + best;
}

// A sketch's area a step used, numbered among the sketch's areas as it `was` then, on the sketch now: the same
// number when that area still holds the old one's middle, else the area that does (no mark: it is the only one), else -1.
// A face as either engine can find it again (owner, 2026-11-26: a file made in one engine is rebuilt by the other,
// and the two number a body's faces differently: Heavy by OpenCascade's own order, Lite by position). From the drawn
// triangles, which both make of the same shape: the middle (area weighted), which way it faces (curved: the average,
// shorter than 1), the area, flat or not.
QJsonObject Document::faceWhere(int body, int face) const {
    const omamake::Mesh *m = meshIfAlive(body);
    if (!m || face < 0 || std::size_t(face) >= m->faceCount)
        return {};
    const FaceSig s = faceSigs(*m)[std::size_t(face)];
    if (!(s.area > 0))
        return {};
    return {{QStringLiteral("c"), QJsonArray{s.c[0], s.c[1], s.c[2]}}, {QStringLiteral("n"), QJsonArray{s.n[0], s.n[1], s.n[2]}},
            {QStringLiteral("area"), s.area}, {QStringLiteral("flat"), s.flat}};
}

// The face on `body` that is the one `where` describes: `face` when it is (the usual case), else the nearest one
// alike (flat or not the same, facing the same way when flat, area within a fifth: the two engines cut curves into
// different triangles), its middle within 1% of the body's size; -1 when none is.
QVariantMap Document::facesPlaced(const QVariantMap &spec) const {
    QVariantList areas = spec.value(QStringLiteral("areas")).toList();
    bool any = false;
    for (QVariant &v : areas) {
        QVariantMap area = v.toMap();
        if (area.value(QStringLiteral("kind")).toString() != QLatin1String("face") || area.contains(QStringLiteral("where")))
            continue;
        const int face = area.value(QStringLiteral("face"), -1).toInt();
        const int body = bodyOfPart(QStringLiteral("face"), face), base = body ? partBase(QStringLiteral("face"), body) : -1;
        if (base < 0)
            continue;
        const QJsonObject where = faceWhere(body, face - base);
        if (where.isEmpty())
            continue;
        area.insert(QStringLiteral("where"), where.toVariantMap());
        if (!area.contains(QStringLiteral("held")))   // the body it is on, as the rebuild follows bodies
            area.insert(QStringLiteral("held"), QVariantMap{{QStringLiteral("body"), body}, {QStringLiteral("face"), face - base}});
        v = area;
        any = true;
    }
    if (!any)
        return spec;
    QVariantMap out = spec;
    out.insert(QStringLiteral("areas"), areas);
    return out;
}

int Document::faceByWhere(int body, int face, const QVariantMap &where) const {
    const omamake::Mesh *m = meshIfAlive(body);
    const QVariantList c = where.value(QStringLiteral("c")).toList(), n = where.value(QStringLiteral("n")).toList();
    if (!m || c.size() != 3 || n.size() != 3)
        return -1;
    FaceSig w;
    for (int k = 0; k < 3; ++k) {
        w.c[k] = c[k].toDouble();
        w.n[k] = n[k].toDouble();
    }
    w.area = where.value(QStringLiteral("area")).toDouble();
    w.flat = where.value(QStringLiteral("flat")).toBool();
    const std::vector<FaceSig> is = faceSigs(*m);
    const double tol = 0.01 * std::max(meshSize(*m), 1.0);
    const auto gap = [&](const FaceSig &s) {
        if (s.flat != w.flat || !(s.area > 0.8 * w.area && s.area < 1.25 * w.area))
            return -1.0;
        if (w.flat && dot3(w.n, s.n) < 0.999)
            return -1.0;
        const double d[3] = {w.c[0] - s.c[0], w.c[1] - s.c[1], w.c[2] - s.c[2]};
        const double g = std::sqrt(dot3(d, d));
        return g < tol ? g : -1.0;
    };
    int best = -1;
    double bestGap = 0;
    for (std::size_t i = 0; i < is.size(); ++i)
        if (const double g = gap(is[i]); g >= 0 && (best < 0 || g < bestGap)) {
            best = int(i);
            bestGap = g;
        }
    if (face >= 0 && std::size_t(face) < is.size() && best >= 0) {
        const double g = gap(is[std::size_t(face)]);
        if (g >= 0 && g <= bestGap + 1e-9 * std::max(meshSize(*m), 1.0))
            return face;                     // its own number still names it
    }
    return best;
}

int Document::refindProfile(int sketch, int profile, const SketchGeometry &was, QString &level) const {
    const auto live = m_sketches.find(sketch);
    if (live == m_sketches.end() || profile < 0)
        return -1;
    const auto [paths, groups, exact] = profilePaths(was);
    const std::vector<profiles::Profile> then = profiles::find(paths, 0, 1e-4, groups, exact).profiles;
    const std::vector<profiles::Profile> &now = profilesOf(sketch, live->second);
    if (std::size_t(profile) >= then.size())
        return std::size_t(profile) < now.size() ? profile : -1;      // not known as it was: as numbered
    double u = 0, v = 0;
    middleOfProfile(then[std::size_t(profile)], u, v);
    if (!insideProfile(then[std::size_t(profile)], u, v)) {            // a ring: a point inside it
        const auto &o = then[std::size_t(profile)].outer;
        if (o.size() >= 2) {
            u = (o[0].u + o[1].u) / 2;
            v = (o[0].v + o[1].v) / 2;
        }
    }
    if (std::size_t(profile) < now.size() && insideProfile(now[std::size_t(profile)], u, v))
        return profile;
    int best = -1;
    double bestRatio = 0;
    const double area = then[std::size_t(profile)].area;
    for (std::size_t i = 0; i < now.size(); ++i) {
        if (!insideProfile(now[i], u, v))
            continue;
        const double ratio = area > 0 && now[i].area > 0 ? std::max(area / now[i].area, now[i].area / area) : 1;
        if (best < 0 || ratio < bestRatio) {
            best = int(i);
            bestRatio = ratio;
        }
    }
    (void)level;                                 // the area holding its middle is unique: no mark
    return best;
}

QJsonObject Document::heldRefs(const QJsonObject &spec) const {
    QJsonObject out = spec;
    const QString kind = spec.value(QStringLiteral("kind")).toString();
    if ((kind == QLatin1String("face") || kind == QLatin1String("edge") || kind == QLatin1String("point")) && !spec.contains(QStringLiteral("body"))
        && !spec.contains(QStringLiteral("held"))) {     // one not found again keeps what it was
        const int global = spec.value(spec.contains(kind) ? kind : QStringLiteral("index")).toInt(-1);
        const QVariantMap ref = global < 0 ? QVariantMap{}
                              : kind == QLatin1String("face") ? faceRef(global) : kind == QLatin1String("edge") ? edgeRef(global) : pointRef(global);
        if (!ref.isEmpty())
            out.insert(QStringLiteral("held"), QJsonObject::fromVariantMap(ref));
        else
            out.remove(QStringLiteral("held"));
    }
    for (auto it = out.begin(); it != out.end(); ++it) {
        if (it.key() == QLatin1String("held"))
            continue;
        if (it.value().isObject()) {
            it.value() = heldRefs(it.value().toObject());
        } else if (it.value().isArray()) {
            QJsonArray list = it.value().toArray();
            for (int i = 0; i < list.size(); ++i)
                if (list[i].isObject())
                    list[i] = heldRefs(list[i].toObject());
            it.value() = list;
        }
    }
    return out;
}

// --- marks in the view -------------------------------------------------------------------------------------------

QVariantList Document::issueSteps() const {
    QVariantList out;
    for (int i = 0; i < int(m_actions.size()); ++i) {
        const QJsonObject a = m_actions[i].toObject();
        const QString level = a.value(QStringLiteral("issue")).toString();
        const QString type = a.value(QStringLiteral("type")).toString();
        if (level.isEmpty() || (type != QLatin1String("extrude") && !edgeKind(type) && type != QLatin1String("construction_plane")))
            continue;
        out << QVariantMap{{QStringLiteral("step"), i}, {QStringLiteral("level"), level}};
    }
    return out;
}

QVariantList Document::issueParts(int step) const {
    QVariantList out;
    if (step < 0 || step >= int(m_actions.size()))
        return out;
    const QJsonObject a = m_actions[step].toObject();
    if (a.value(QStringLiteral("type")).toString() == QLatin1String("construction_plane")) {
        if (m_planes.count(a.value(QStringLiteral("id")).toInt()))
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("cplane")}, {QStringLiteral("index"), a.value(QStringLiteral("id")).toInt()}};
        return out;
    }
    // Its edges (as Features finds a step's), and the faces all of whose edges are its.
    std::map<int, std::set<int>> mine;
    for (const QVariant &v : featureEdgeRefs(step)) {
        const QVariantMap r = v.toMap();
        mine[r.value(QStringLiteral("body")).toInt()].insert(r.value(QStringLiteral("edge")).toInt());
    }
    for (const auto &[body, edges] : mine) {
        const int eb = partBase(QStringLiteral("edge"), body), fb = partBase(QStringLiteral("face"), body);
        if (eb < 0)
            continue;
        for (const int e : edges)
            out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("edge")}, {QStringLiteral("index"), eb + e}};
        if (fb < 0)
            continue;
        const omamake::Mesh &m = bodyMesh(body);
        for (std::uint32_t f = 0; f < m.faceCount; ++f) {
            const std::vector<int> fe = m_engine->faceEdges(omamake::BodyId(body), int(f));
            if (!fe.empty() && std::all_of(fe.begin(), fe.end(), [&edges](int e) { return edges.count(e) > 0; }))
                out << QVariantMap{{QStringLiteral("kind"), QStringLiteral("face")}, {QStringLiteral("index"), fb + int(f)}};
        }
    }
    return out;
}
