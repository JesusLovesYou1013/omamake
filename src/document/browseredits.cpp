// Browser edits (owner, 2026-11-19, GB-106): rename, remove and delete, from the Browser and the Timeline.
//
//   Rename (the pencil right of a name): as Fusion, not a Timeline item; one step of the history all the same
//   ("rename", hidden from the Timeline) so Ctrl+Z takes it back and an opened file builds the same names again.
//   Remove (the Browser's X, "Delete from here on"): a Timeline step ("remove", an X item) at the marker: what it
//   takes out is gone from there on; nothing before it changes. Back in time, it is put in there and everything
//   after it is made again (a Timeline edit's rebuild, timelineedit.cpp). Taking that X item out of the Timeline
//   later brings the thing back.
//   Delete (the Browser's flame, asked first; the Timeline's X): steps taken out of the history (the flame: the
//   ones that made the thing; the Timeline's X: that one item), and everything after made again as well as it can
//   be: a step whose references are gone turns red and keeps its last shape (GB-102), except that nothing a
//   deleted body became comes back.
// Each of these is one Ctrl+Z.
#include "document/document.h"

#include <QDebug>
#include <QJsonArray>
#include <QJsonObject>
#include <QVector3D>
#include <algorithm>

namespace {

QJsonObject planeToJson(const QVariantMap &plane) {
    QJsonObject out;
    for (auto it = plane.begin(); it != plane.end(); ++it) {
        if (it.value().typeId() == QMetaType::QVector3D) {
            const QVector3D v = it.value().value<QVector3D>();
            out.insert(it.key(), QJsonArray{v.x(), v.y(), v.z()});
        } else {
            out.insert(it.key(), QJsonValue::fromVariant(it.value()));
        }
    }
    return out;
}

QVariantMap planeFromJson(const QJsonObject &plane) {
    QVariantMap out;
    for (auto it = plane.begin(); it != plane.end(); ++it) {
        const QJsonArray a = it.value().toArray();
        if (it.value().isArray() && a.size() == 3 && a[0].isDouble())
            out.insert(it.key(), QVector3D(float(a[0].toDouble()), float(a[1].toDouble()), float(a[2].toDouble())));
        else
            out.insert(it.key(), it.value().toVariant());
    }
    return out;
}

QChar kindOf(const QString &key) { return key.isEmpty() ? QChar() : key.at(0); }
int idOf(const QString &key) { return key.mid(1).toInt(); }

}   // namespace

// ---- names -------------------------------------------------------------------------------------------------------

QString Document::nameOf(const QString &key) const {
    const int id = idOf(key);
    switch (kindOf(key).toLatin1()) {
    case 'b': { const auto f = m_bodies.find(id); return f == m_bodies.end() ? QString() : f->second.name; }
    case 's': { const auto f = m_sketches.find(id); return f == m_sketches.end() ? QString() : f->second.name; }
    case 'p': { const auto f = m_planes.find(id); return f == m_planes.end() ? QString() : f->second.name; }
    case 'c':
        for (const Component &c : m_components)
            if (c.id == id)
                return c.name;
        return {};
    default:
        return {};
    }
}

QString Document::kindWord(const QString &key) const {
    switch (kindOf(key).toLatin1()) {
    case 'b': return QStringLiteral("body");
    case 's': return QStringLiteral("sketch");
    case 'p': return QStringLiteral("construction plane");
    case 'c': return QStringLiteral("component");
    default: return {};
    }
}

QString Document::renameWhy(const QString &key, const QString &name) const {
    if (key == QLatin1String("c0") || kindWord(key).isEmpty() || (nameOf(key).isEmpty() && !(kindOf(key) == QLatin1Char('c'))))
        return QStringLiteral("That can't be renamed.");
    if (kindOf(key) == QLatin1Char('c') && component(idOf(key))->id != idOf(key))
        return QStringLiteral("That can't be renamed.");
    if (name.trimmed().isEmpty())
        return QStringLiteral("A name can't be empty.");
    if (m_edit.on || m_openSketch || m_importing || m_working)
        return QStringLiteral("Finish what's going on first.");
    return {};
}

QString Document::renameItem(const QString &key, const QString &typed) {
    const QString name = typed.trimmed();
    if (const QString why = renameWhy(key, name); !why.isEmpty())
        return why;
    const QString was = nameOf(key);
    if (was == name)
        return {};
    const int id = idOf(key);
    switch (kindOf(key).toLatin1()) {
    case 'b': m_bodies.at(id).name = name; break;
    case 's': m_sketches.at(id).name = name; break;
    case 'p': m_planes.at(id).name = name; break;
    default: component(id)->name = name; break;
    }
    record({{QStringLiteral("type"), QStringLiteral("rename")}, {QStringLiteral("key"), key},
            {QStringLiteral("from"), was}, {QStringLiteral("to"), name}},
           QStringLiteral("Renamed %1 to %2").arg(was, name));
    emit structureChanged();
    return {};
}

// ---- Remove (the Browser's X) ---------------------------------------------------------------------------------------

QString Document::removeWhy(const QString &key) const {
    if (key == QLatin1String("c0") || kindWord(key).isEmpty())
        return QStringLiteral("That can't be deleted.");
    if (nameOf(key).isEmpty() && kindOf(key) != QLatin1Char('c'))
        return QStringLiteral("That isn't there.");
    if (kindOf(key) == QLatin1Char('c') && component(idOf(key))->id != idOf(key))
        return QStringLiteral("That isn't there.");
    if (m_edit.on)
        return QStringLiteral("Finish the step being changed first.");
    if (m_openSketch)
        return QStringLiteral("Finish the sketch first.");
    if (m_importing || m_working)
        return QStringLiteral("Wait for the work going on to finish.");
    return {};
}

// Takes `key` out of the design (a component with all it holds, deepest first) and says how to put it all back.
// Bodies' solids are kept (not released) for the undo.
QJsonObject Document::takeOut(const QString &key) {
    QJsonArray items;
    const auto hidden = [this](const QString &k) { return m_hidden.erase(k) > 0; };
    std::function<void(const QString &)> out = [&](const QString &k) {
        const int id = idOf(k);
        const QChar kind = kindOf(k);
        if (kind == QLatin1Char('b')) {
            const auto f = m_bodies.find(id);
            if (f == m_bodies.end())
                return;
            int index = -1;
            for (Component &c : m_components) {
                const auto at = std::find(c.bodies.begin(), c.bodies.end(), id);
                if (at != c.bodies.end()) {
                    index = int(at - c.bodies.begin());
                    c.bodies.erase(at);
                }
            }
            items.append(QJsonObject{{QStringLiteral("k"), QStringLiteral("b")}, {QStringLiteral("id"), id},
                                     {QStringLiteral("component"), f->second.component}, {QStringLiteral("name"), f->second.name},
                                     {QStringLiteral("imported"), f->second.imported},
                                     {QStringLiteral("index"), index}, {QStringLiteral("hidden"), hidden(k)}});
            m_bodies.erase(f);
            if (int(m_body) == id)
                m_body = m_bodies.empty() ? 0 : omamake::BodyId(m_bodies.rbegin()->first);
        } else if (kind == QLatin1Char('s')) {
            const auto f = m_sketches.find(id);
            if (f == m_sketches.end())
                return;
            auto &list = component(f->second.component)->sketches;
            const auto at = std::find(list.begin(), list.end(), id);
            const int index = at == list.end() ? -1 : int(at - list.begin());
            if (at != list.end())
                list.erase(at);
            QJsonObject drawing = geometryJson(f->second.geometry, &f->second);
            items.append(QJsonObject{{QStringLiteral("k"), QStringLiteral("s")}, {QStringLiteral("id"), id},
                                     {QStringLiteral("component"), f->second.component}, {QStringLiteral("name"), f->second.name},
                                     {QStringLiteral("index"), index}, {QStringLiteral("hidden"), hidden(k)},
                                     {QStringLiteral("plane"), planeToJson(f->second.plane)}, {QStringLiteral("drawing"), drawing}});
            m_sketches.erase(f);
        } else if (kind == QLatin1Char('p')) {
            const auto f = m_planes.find(id);
            if (f == m_planes.end())
                return;
            items.append(QJsonObject{{QStringLiteral("k"), QStringLiteral("p")}, {QStringLiteral("id"), id},
                                     {QStringLiteral("component"), f->second.component}, {QStringLiteral("name"), f->second.name},
                                     {QStringLiteral("hidden"), hidden(k)}, {QStringLiteral("plane"), planeToJson(f->second.plane)}});
            m_planes.erase(f);
        } else if (kind == QLatin1Char('c')) {
            const Component *c = component(id);
            if (c->id != id || id == 0)
                return;
            const Component copy = *c;
            for (const int sub : copy.components)
                out(QStringLiteral("c%1").arg(sub));
            std::vector<int> planes;
            for (const auto &[pid, p] : m_planes)
                if (p.component == id)
                    planes.push_back(pid);
            for (const int pid : planes)
                out(QStringLiteral("p%1").arg(pid));
            for (auto it = copy.sketches.rbegin(); it != copy.sketches.rend(); ++it)
                out(QStringLiteral("s%1").arg(*it));
            for (auto it = copy.bodies.rbegin(); it != copy.bodies.rend(); ++it)
                out(QStringLiteral("b%1").arg(*it));
            auto &siblings = component(copy.parent)->components;
            const auto at = std::find(siblings.begin(), siblings.end(), id);
            const int index = at == siblings.end() ? -1 : int(at - siblings.begin());
            if (at != siblings.end())
                siblings.erase(at);
            items.append(QJsonObject{{QStringLiteral("k"), QStringLiteral("c")}, {QStringLiteral("id"), id},
                                     {QStringLiteral("parent"), copy.parent}, {QStringLiteral("name"), copy.name},
                                     {QStringLiteral("next_sketch"), copy.nextSketch},
                                     {QStringLiteral("index"), index}, {QStringLiteral("hidden"), hidden(k)}});
            m_components.erase(std::remove_if(m_components.begin(), m_components.end(), [id](const Component &x) { return x.id == id; }),
                               m_components.end());
        }
    };
    const int activeWas = m_active;
    out(key);
    // The active component taken out (or what holds it): the one it was in is active instead.
    if (component(m_active)->id != m_active) {
        int up = m_active;
        for (const QJsonValue &v : items)
            if (v.toObject().value(QStringLiteral("k")).toString() == QLatin1String("c") && v.toObject().value(QStringLiteral("id")).toInt() == up)
                up = v.toObject().value(QStringLiteral("parent")).toInt();
        m_active = component(up)->id == up ? up : 0;
    }
    return {{QStringLiteral("type"), QStringLiteral("remove")}, {QStringLiteral("key"), key}, {QStringLiteral("items"), items},
            {QStringLiteral("active_was"), activeWas}};
}

// Puts back what a Remove took out, last taken out first (a component before what it held). `notBodies`: an opened
// file's step whose bodies and components the rebuilt design already put back (applyBuilt).
void Document::putBack(const QJsonObject &rec, bool notBodies) {
    const QJsonArray items = rec.value(QStringLiteral("items")).toArray();
    for (int i = items.size() - 1; i >= 0; --i) {
        const QJsonObject o = items[i].toObject();
        const QString k = o.value(QStringLiteral("k")).toString();
        const int id = o.value(QStringLiteral("id")).toInt();
        const int index = o.value(QStringLiteral("index")).toInt(-1);
        const auto into = [index](std::vector<int> &list, int id) {
            if (std::find(list.begin(), list.end(), id) != list.end())
                return;
            list.insert(index >= 0 && index <= int(list.size()) ? list.begin() + index : list.end(), id);
        };
        const QString key = k + QString::number(id);
        if (k == QLatin1String("c")) {
            if (!notBodies && component(id)->id != id) {
                Component c;
                c.id = id;
                c.parent = o.value(QStringLiteral("parent")).toInt();
                c.name = o.value(QStringLiteral("name")).toString();
                c.nextSketch = o.value(QStringLiteral("next_sketch")).toInt(1);
                m_components.push_back(c);
                into(component(c.parent)->components, id);
            }
        } else if (k == QLatin1String("b")) {
            if (notBodies)
                continue;
            Named n;
            n.component = o.value(QStringLiteral("component")).toInt();
            n.name = o.value(QStringLiteral("name")).toString();
            n.imported = o.value(QStringLiteral("imported")).toBool();
            m_bodies[id] = n;
            into(component(n.component)->bodies, id);
            m_body = omamake::BodyId(id);
        } else if (k == QLatin1String("s")) {
            Named n;
            n.component = o.value(QStringLiteral("component")).toInt();
            n.name = o.value(QStringLiteral("name")).toString();
            n.plane = planeFromJson(o.value(QStringLiteral("plane")).toObject());
            const QJsonObject drawing = o.value(QStringLiteral("drawing")).toObject();
            const QJsonArray origin = drawing.value(QStringLiteral("origin_uv")).toArray();
            if (origin.size() == 2)
                n.geometry.origin = {origin[0].toDouble(), origin[1].toDouble()};
            readGeometry(n.geometry, drawing);
            m_sketches[id] = n;
            into(component(n.component)->sketches, id);
        } else if (k == QLatin1String("p")) {
            Named n;
            n.component = o.value(QStringLiteral("component")).toInt();
            n.name = o.value(QStringLiteral("name")).toString();
            n.plane = planeFromJson(o.value(QStringLiteral("plane")).toObject());
            m_planes[id] = n;
        }
        if (o.value(QStringLiteral("hidden")).toBool())
            m_hidden.insert(key);
    }
    m_active = rec.value(QStringLiteral("active_was")).toInt(m_active);
    if (component(m_active)->id != m_active)
        m_active = 0;
}

QVariantMap Document::removeItem(const QString &key) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (const QString why = removeWhy(key); !why.isEmpty())
        return no(why);
    const QString summary = QStringLiteral("Removed %1 %2").arg(kindWord(key), nameOf(key));
    if (!m_future.empty()) {
        // Back in time: put in where the marker is, everything after it made again (GB-106).
        if (int(m_actions.size()) == 0)
            return no(QStringLiteral("Nothing is there yet."));
        return rewriteSteps({}, key, summary);
    }
    record(takeOut(key), summary);
    refreshMesh();
    sketchesEdited();
    emit changed();
    emit structureChanged();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("summary"), summary}};
}

// ---- Delete (the flame; the Timeline's X) ---------------------------------------------------------------------------

// The steps that made `key`: a body's (followed back through what changed it), a sketch's every step, a plane's,
// a component's and those of everything in it.
std::set<int> Document::stepsMaking(const QString &key) const {
    std::set<int> out;
    const int id = idOf(key);
    const QChar kind = kindOf(key);
    if (kind == QLatin1Char('b')) {
        int cur = id;
        for (int i = int(m_actions.size()) - 1; i >= 0; --i) {
            const QJsonObject a = m_actions[i].toObject();
            const QString type = a.value(QStringLiteral("type")).toString();
            bool made = false;
            for (const QJsonValue &v : a.value(QStringLiteral("created")).toArray())
                made = made || v.toInt() == cur;
            if ((type == QLatin1String("import_step") || type == QLatin1String("import_mesh")) && a.value(QStringLiteral("body")).toInt() == cur)
                made = true;
            if (made) {
                out.insert(i);
                return out;
            }
            for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray())
                if (v.toArray()[1].toInt() == cur)
                    cur = v.toArray()[0].toInt();
        }
    } else if (kind == QLatin1Char('s')) {
        for (int i = 0; i < int(m_actions.size()); ++i) {
            const QJsonObject a = m_actions[i].toObject();
            const QString type = a.value(QStringLiteral("type")).toString();
            if ((type == QLatin1String("sketch") && a.value(QStringLiteral("id")).toInt() == id)
                    || a.value(QStringLiteral("in_sketch")).toInt() == id
                    || ((type == QLatin1String("finish_sketch") || type == QLatin1String("edit_sketch")) && a.value(QStringLiteral("sketch")).toInt() == id))
                out.insert(i);
        }
    } else if (kind == QLatin1Char('p')) {
        for (int i = 0; i < int(m_actions.size()); ++i) {
            const QJsonObject a = m_actions[i].toObject();
            if (a.value(QStringLiteral("type")).toString() == QLatin1String("construction_plane") && a.value(QStringLiteral("id")).toInt() == id)
                out.insert(i);
        }
    } else if (kind == QLatin1Char('c')) {
        for (int i = 0; i < int(m_actions.size()); ++i) {
            const QJsonObject a = m_actions[i].toObject();
            if (a.value(QStringLiteral("type")).toString() == QLatin1String("component") && a.value(QStringLiteral("id")).toInt() == id)
                out.insert(i);
        }
        const Component *c = component(id);
        if (c->id != id)
            return out;
        const auto add = [&out](const std::set<int> &more) { out.insert(more.begin(), more.end()); };
        for (const int b : c->bodies)
            add(stepsMaking(QStringLiteral("b%1").arg(b)));
        for (const int s : c->sketches)
            add(stepsMaking(QStringLiteral("s%1").arg(s)));
        for (const auto &[pid, p] : m_planes)
            if (p.component == id)
                add(stepsMaking(QStringLiteral("p%1").arg(pid)));
        for (const int sub : c->components)
            add(stepsMaking(QStringLiteral("c%1").arg(sub)));
    }
    return out;
}

QVariantList Document::makingSteps(const QString &key) const {
    QVariantList out;
    for (const int i : stepsMaking(key))
        out << i;
    return out;
}

QVariantMap Document::obliterate(const QString &key) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (const QString why = removeWhy(key); !why.isEmpty())
        return no(why);
    // Everything is brought forward first, so the steps are counted on the whole history.
    if (!m_future.empty()) {
        if (futureStale())
            return no(QStringLiteral("A step was made with the Timeline's marker back; Ctrl+Z it first."));
        rewindTo(int(m_actions.size() + m_future.size()));
    }
    const std::set<int> steps = stepsMaking(key);
    if (steps.empty())
        return no(QStringLiteral("No step made it that can be taken out (it came with the file as it is)."));
    for (const int i : steps)
        if (m_actions[i].toObject().value(QStringLiteral("type")).toString() == QLatin1String("cube"))
            return no(QStringLiteral("The starting cube can't be taken out of the history."));
    return rewriteSteps(steps, {}, QStringLiteral("Deleted %1 %2 from the project").arg(kindWord(key), nameOf(key)));
}

QVariantMap Document::deleteStep(int step) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (m_edit.on)
        return no(QStringLiteral("Finish the step being changed first."));
    if (m_openSketch)
        return no(QStringLiteral("Finish the sketch first."));
    if (m_importing || m_working)
        return no(QStringLiteral("Wait for the work going on to finish."));
    const int total = int(m_actions.size() + m_future.size());
    if (step < 0 || step >= total)
        return no(QStringLiteral("That step isn't there."));
    if (!m_future.empty()) {
        if (futureStale())
            return no(QStringLiteral("A step was made with the Timeline's marker back; Ctrl+Z it first."));
        rewindTo(total);
        if (!m_future.empty())
            return no(QStringLiteral("The steps after the marker can't be put back yet."));
    }
    const QJsonObject a = m_actions[step].toObject();
    const QString type = a.value(QStringLiteral("type")).toString();
    if (type == QLatin1String("cube"))
        return no(QStringLiteral("The starting cube can't be taken out of the history."));
    // A sketch's item is the whole sketch: every step of it goes.
    std::set<int> steps{step};
    QString what = a.value(QStringLiteral("summary")).toString();
    if (type == QLatin1String("sketch")) {
        steps = stepsMaking(QStringLiteral("s%1").arg(a.value(QStringLiteral("id")).toInt()));
        what = a.value(QStringLiteral("name")).toString();
    }
    // Back-to-back Delete Edge steps are one Timeline item (HistoryTimeline.qml): the whole run goes.
    if (type == QLatin1String("delete_edge")) {
        const auto deleting = [this](int i) {
            return i >= 0 && i < int(m_actions.size()) && m_actions[i].toObject().value(QStringLiteral("type")).toString() == QLatin1String("delete_edge");
        };
        int edges = 0;
        for (int i = step; deleting(i); --i)
            steps.insert(i);
        for (int i = step + 1; deleting(i); ++i)
            steps.insert(i);
        for (const int i : steps)
            edges += m_actions[i].toObject().value(QStringLiteral("spec")).toObject().value(QStringLiteral("edges")).toArray().size();
        what = QStringLiteral("Delete Edge: %1 edge%2").arg(edges).arg(edges == 1 ? "" : "s");
    }
    return rewriteSteps(steps, {}, QStringLiteral("Deleted %1").arg(what));
}

// The bodies a step taken out made are gone; those it changed go on as they were before it.
void Document::dropMapping(const QJsonObject &record, const std::map<int, Named> &beforeBodies, const std::map<int, Named> &afterBodies,
                           std::map<int, int> &toNew) {
    QJsonObject a = record;
    aliasRecord(a, beforeBodies, afterBodies);
    const auto id = [&toNew](int was) { const auto f = toNew.find(was); return f == toNew.end() ? was : f->second; };
    for (const QJsonValue &v : a.value(QStringLiteral("swaps")).toArray()) {
        const int was = v.toArray()[0].toInt(), now = v.toArray()[1].toInt();
        if (m_edit.gone.count(was))
            m_edit.gone.insert(now);
        else
            toNew[now] = id(was);
    }
    for (const QJsonValue &v : a.value(QStringLiteral("created")).toArray())
        m_edit.gone.insert(v.toInt());
    const QString type = a.value(QStringLiteral("type")).toString();
    if (type == QLatin1String("import_step") || type == QLatin1String("import_mesh"))
        m_edit.gone.insert(a.value(QStringLiteral("body")).toInt());
    // What a Remove took out comes back (it is in the design before it); nothing to map.
}

// Steps `drop` (history indexes) taken out, or (`insertKey`) a Remove put in at the marker; every later step made
// again (finishEdit). One Ctrl+Z puts the old Timeline back.
QVariantMap Document::rewriteSteps(const std::set<int> &drop, const QString &insertKey, const QString &summary) {
    const auto no = [](const QString &why) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), why}}; };
    if (m_edit.on)
        return no(QStringLiteral("Finish the step being changed first."));
    const int marker = int(m_actions.size());
    if (!m_future.empty()) {
        if (futureStale())
            return no(QStringLiteral("A step was made with the Timeline's marker back; Ctrl+Z it first."));
        rewindTo(int(m_actions.size() + m_future.size()));
        if (!m_future.empty())
            return no(QStringLiteral("The steps after the marker can't be put back yet."));
    }
    const int end = int(m_actions.size());
    const bool insert = !insertKey.isEmpty();
    const int base = insert ? marker : *drop.begin();
    const int first = insert ? marker - 1 : base;
    const auto back = [this, end](const QString &why) {
        rewindTo(end);
        return QVariantMap{{QStringLiteral("ok"), false},
                           {QStringLiteral("why"), m_buildDone ? why : QStringLiteral("The opened file's steps are still being built again; try again in a moment.")}};
    };
    Redo atMarker;
    if (insert) {
        if (rewindTo(first) != first || m_future.empty())
            return back(QStringLiteral("The marker's place can't be gone back to yet."));
        // The design at the marker (only what the steps after it are made again against; no solids of its own).
        const Redo &n = m_future.back();
        atMarker.action = n.action;
        atMarker.components = n.components;
        atMarker.bodies = n.bodies;
        atMarker.sketches = n.sketches;
        atMarker.hidden = n.hidden;
        atMarker.active = n.active;
        atMarker.openSketch = n.openSketch;
        atMarker.nextComponent = n.nextComponent;
        atMarker.nextBody = n.nextBody;
        atMarker.params = n.params;
        atMarker.body = n.body;
        atMarker.planes = n.planes;
    }
    if (rewindTo(base) != base)
        return back(QStringLiteral("That step can't be gone back to yet."));
    m_edit = EditState{};
    m_edit.on = true;
    m_edit.step = base;
    m_edit.base = base;
    m_edit.end = end;
    m_edit.type = insert ? QStringLiteral("remove") : QStringLiteral("delete");
    m_edit.bodiesAtStart = m_bodies;
    m_edit.redoKept = std::move(m_redo);
    m_redo.clear();
    m_edit.drop = drop;
    m_edit.first = first;
    m_edit.synthetic = insert;
    m_edit.summary = summary;
    if (insert) {
        m_future.push_back(std::move(atMarker));     // old[0]
        m_edit.atBase = [this, insertKey, summary] {
            record(takeOut(insertKey), summary);
            refreshMesh();
        };
    }
    qInfo().noquote() << "timeline:" << summary << (insert ? "(put in back in time)" : "") << "; steps taken out:" << int(drop.size());
    finishEdit();
    if (insert && !m_editUndo.empty()) {
        // The marker stays where it was, just after the new X (as Fusion leaves it after a step made back in time).
        m_editUndo.back().markerOld = base;
        m_editUndo.back().markerNew = base + 1;
        rewindTo(base + 1);
    }
    sketchesEdited();
    emit historyChanged();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("summary"), summary}};
}
