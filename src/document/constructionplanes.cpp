// Construction planes (owner, 2026-11-19): every plane tool in Fusion's Construct menu (Offset Plane, Plane At
// Angle, Tangent Plane, Midplane, Perpendicular Plane, Plane Through Two Edges, Plane Through Three Points, Plane
// Along Path) plus the older Plane Tangent to Face at Point. Each plane is worked out once from what was picked and
// kept as it came out, as a sketch keeps its plane: a Document entity (m_planes), ONE history step
// ("construction_plane"), shown in the Browser's Construction folder, a plane Create Sketch and the plane tools
// themselves can pick. The tool's dialog is qml/PlaneTool.qml.
#include "document/document.h"

#include <QJsonArray>
#include <QJsonObject>
#include <QVector3D>

#include <algorithm>
#include <array>
#include <cmath>

// A sketch plane's origin and axes at full precision (document.cpp).
void planeAxes(const QVariantMap &plane, double o[3], double x[3], double y[3]);

namespace {

using V = std::array<double, 3>;

V v3(const double *p) { return {p[0], p[1], p[2]}; }
V add(const V &a, const V &b) { return {a[0] + b[0], a[1] + b[1], a[2] + b[2]}; }
V sub(const V &a, const V &b) { return {a[0] - b[0], a[1] - b[1], a[2] - b[2]}; }
V mul(const V &a, double k) { return {a[0] * k, a[1] * k, a[2] * k}; }
double dot(const V &a, const V &b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
V cross(const V &a, const V &b) { return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; }
double len(const V &a) { return std::sqrt(dot(a, a)); }
V unit(const V &a) { const double l = len(a); return l > 1e-300 ? mul(a, 1 / l) : a; }
void put(double *to, const V &a) { to[0] = a[0], to[1] = a[1], to[2] = a[2]; }
// `a` turned `rad` about the unit direction `k` (Rodrigues).
V turn(const V &a, const V &k, double rad) {
    const double c = std::cos(rad), s = std::sin(rad);
    return add(add(mul(a, c), mul(cross(k, a), s)), mul(k, dot(k, a) * (1 - c)));
}
QVector3D qv(const V &a) { return QVector3D(float(a[0]), float(a[1]), float(a[2])); }
QVariantList ql(const V &a) { return {a[0], a[1], a[2]}; }
V fromList(const QVariant &v) {
    const QVariantList l = v.toList();
    if (l.size() == 3)
        return {l[0].toDouble(), l[1].toDouble(), l[2].toDouble()};
    const QVector3D q = v.value<QVector3D>();
    return {q.x(), q.y(), q.z()};
}

// A sketch's "up": world Z, or world Y on a plane lying (nearly) flat, as facePlane does; x = y × n.
void axesFor(const V &n, V &x, V &y) {
    const V up = std::abs(n[2]) < 0.9 ? V{0, 0, 1} : V{0, 1, 0};
    y = unit(sub(up, mul(n, dot(up, n))));
    x = unit(cross(y, n));
}

const double kSame = 1e-9;      // directions: |cross| below this (as a sine) are the same way
const double kOn = 1e-4;        // mm: a point this close lies on a plane or line (0.0001 mm)

} // namespace

// ---- what a pick is, in space ---------------------------------------------------------------------------------

// A flat thing: an origin plane, a construction plane, or a flat face. `spots`: points of it, to size the result.
bool Document::cpPlane(const QVariantMap &ref, Frame3 &f, std::vector<V> &spots, QString &why) const {
    const QString kind = ref.value(QStringLiteral("kind")).toString();
    if (kind == QLatin1String("origin_plane")) {
        const QString name = ref.value(QStringLiteral("name")).toString();
        const V n = name == QLatin1String("XY") ? V{0, 0, 1} : name == QLatin1String("XZ") ? V{0, -1, 0} : V{1, 0, 0};
        const V x = name == QLatin1String("YZ") ? V{0, 1, 0} : V{1, 0, 0};
        const V y = name == QLatin1String("XY") ? V{0, 1, 0} : V{0, 0, 1};
        put(f.o, {0, 0, 0}), put(f.n, n), put(f.x, x), put(f.y, y);
        for (const double u : {-75.0, 75.0})
            for (const double w : {-75.0, 75.0})
                spots.push_back(add(mul(x, u), mul(y, w)));
        return true;
    }
    if (kind == QLatin1String("cplane")) {
        const auto found = m_planes.find(ref.value(QStringLiteral("id")).toInt());
        if (found == m_planes.end()) {
            why = QStringLiteral("That plane isn't there any more.");
            return false;
        }
        const QVariantList e = found->second.plane.value(QStringLiteral("exact")).toList();
        const V o{e[0].toDouble(), e[1].toDouble(), e[2].toDouble()}, x{e[3].toDouble(), e[4].toDouble(), e[5].toDouble()},
            y{e[6].toDouble(), e[7].toDouble(), e[8].toDouble()};
        put(f.o, o), put(f.x, x), put(f.y, y), put(f.n, unit(cross(x, y)));
        const double h = found->second.plane.value(QStringLiteral("half")).toDouble();
        for (const double u : {-h, h})
            for (const double w : {-h, h})
                spots.push_back(add(o, add(mul(x, u), mul(y, w))));
        return true;
    }
    if (kind == QLatin1String("face")) {
        const int face = ref.value(QStringLiteral("face")).toInt();
        const QVariantMap p = facePlane(face);
        if (!p.value(QStringLiteral("flat")).toBool()) {
            why = QStringLiteral("That face is curved. Pick a flat face or a plane.");
            return false;
        }
        const QVariantList e = p.value(QStringLiteral("exact")).toList();
        if (e.size() == 9) {
            const V x{e[3].toDouble(), e[4].toDouble(), e[5].toDouble()}, y{e[6].toDouble(), e[7].toDouble(), e[8].toDouble()};
            const V n = unit(cross(x, y));
            const V c = fromList(p.value(QStringLiteral("center")));
            const V on{e[0].toDouble(), e[1].toDouble(), e[2].toDouble()};
            put(f.o, sub(c, mul(n, dot(sub(c, on), n)))), put(f.n, n), put(f.x, x), put(f.y, y);
        } else {
            put(f.o, fromList(p.value(QStringLiteral("center")))), put(f.n, fromList(p.value(QStringLiteral("normal"))));
            put(f.x, fromList(p.value(QStringLiteral("xAxis")))), put(f.y, fromList(p.value(QStringLiteral("yAxis"))));
        }
        for (std::size_t t = 0; t < m_mesh.indices.size() / 3; ++t)
            if (m_mesh.triangleFace[t] == std::uint32_t(face))
                for (int k = 0; k < 3; ++k) {
                    const std::size_t i = m_mesh.indices[t * 3 + k] * 3;
                    spots.push_back({m_mesh.positions[i], m_mesh.positions[i + 1], m_mesh.positions[i + 2]});
                }
        return true;
    }
    why = QStringLiteral("Pick a flat face or a plane.");
    return false;
}

// A straight thing: an origin axis, a straight model edge, or a sketch line. a: a point on it, d: its unit direction.
bool Document::cpLine(const QVariantMap &ref, double a[3], double d[3], std::vector<V> &spots, QString &why) const {
    const QString kind = ref.value(QStringLiteral("kind")).toString();
    V p, q;
    if (kind == QLatin1String("axis")) {
        const QString name = ref.value(QStringLiteral("name")).toString();
        const V dir = name == QLatin1String("X") ? V{1, 0, 0} : name == QLatin1String("Y") ? V{0, 1, 0} : V{0, 0, 1};
        p = mul(dir, -75), q = mul(dir, 75);
    } else if (kind == QLatin1String("sketch_line")) {
        const auto found = m_sketches.find(ref.value(QStringLiteral("sketch")).toInt());
        const int index = ref.value(QStringLiteral("index")).toInt();
        if (found == m_sketches.end() || !found->second.geometry.lines.count(index)) {
            why = QStringLiteral("That line isn't there any more.");
            return false;
        }
        const SketchGeometry &g = found->second.geometry;
        double o[3], x[3], y[3];
        planeAxes(found->second.plane, o, x, y);
        const auto &pa = g.points.at(g.lines.at(index).a), &pb = g.points.at(g.lines.at(index).b);
        p = add(v3(o), add(mul(v3(x), pa.u), mul(v3(y), pa.v)));
        q = add(v3(o), add(mul(v3(x), pb.u), mul(v3(y), pb.v)));
    } else if (kind == QLatin1String("edge")) {
        const QVariantMap r = edgeRef(ref.value(QStringLiteral("edge")).toInt());
        if (r.isEmpty()) {
            why = QStringLiteral("That edge isn't there any more.");
            return false;
        }
        const omamake::BodyId body = omamake::BodyId(r.value(QStringLiteral("body")).toInt());
        const int edge = r.value(QStringLiteral("edge")).toInt();
        double length = 0, t0[3], t1[3], tm[3], m[3], pp[3], qq[3];
        if (!m_engine->edgeAt(body, edge, 0, pp, t0, length) || !m_engine->edgeAt(body, edge, length, qq, t1, length)
            || !m_engine->edgeAt(body, edge, length / 2, m, tm, length)) {
            // No exact edge (the Lite engine): its drawn ends; straight when its middle lies on them.
            const std::vector<float> &l = m_mesh.edges[std::size_t(ref.value(QStringLiteral("edge")).toInt())];
            if (l.size() < 6) {
                why = QStringLiteral("That edge isn't there any more.");
                return false;
            }
            p = {l[0], l[1], l[2]};
            q = {l[l.size() - 3], l[l.size() - 2], l[l.size() - 1]};
            for (std::size_t i = 3; i + 3 < l.size(); i += 3) {
                const V on{l[i], l[i + 1], l[i + 2]};
                if (len(cross(sub(on, p), unit(sub(q, p)))) > 1e-3) {
                    why = QStringLiteral("That edge isn't straight. Pick a straight edge, a sketch line or an axis.");
                    return false;
                }
            }
        } else {
            // Straight: the same direction all along (a closed round edge turns back on itself, so not crossed only).
            if (dot(v3(t0), v3(t1)) < 1 - 1e-12 || dot(v3(t0), v3(tm)) < 1 - 1e-12) {
                why = QStringLiteral("That edge isn't straight. Pick a straight edge, a sketch line or an axis.");
                return false;
            }
            p = v3(pp), q = v3(qq);
        }
    } else {
        why = QStringLiteral("Pick a straight edge, a sketch line or an axis.");
        return false;
    }
    const V dir = sub(q, p);
    if (len(dir) < 1e-9) {
        why = QStringLiteral("That line has no length.");
        return false;
    }
    put(a, p), put(d, unit(dir));
    spots.push_back(p), spots.push_back(q);
    return true;
}

// A point: the origin, a model corner, a sketch point.
bool Document::cpPoint(const QVariantMap &ref, double p[3], QString &why) const {
    const QString kind = ref.value(QStringLiteral("kind")).toString();
    if (kind == QLatin1String("origin_point")) {
        put(p, {0, 0, 0});
        return true;
    }
    if (kind == QLatin1String("point")) {
        const int i = ref.value(QStringLiteral("point")).toInt();
        if (i < 0 || std::size_t(i) * 3 + 2 >= m_mesh.points.size()) {
            why = QStringLiteral("That point isn't there any more.");
            return false;
        }
        put(p, {m_mesh.points[std::size_t(i) * 3], m_mesh.points[std::size_t(i) * 3 + 1], m_mesh.points[std::size_t(i) * 3 + 2]});
        return true;
    }
    if (kind == QLatin1String("sketch_point")) {
        const auto found = m_sketches.find(ref.value(QStringLiteral("sketch")).toInt());
        const int index = ref.value(QStringLiteral("index")).toInt();
        if (found == m_sketches.end() || !found->second.geometry.points.count(index)) {
            why = QStringLiteral("That point isn't there any more.");
            return false;
        }
        double o[3], x[3], y[3];
        planeAxes(found->second.plane, o, x, y);
        const auto &q = found->second.geometry.points.at(index);
        put(p, add(v3(o), add(mul(v3(x), q.u), mul(v3(y), q.v))));
        return true;
    }
    if (kind == QLatin1String("face") && ref.contains(QStringLiteral("at"))) {   // a spot clicked on a face
        put(p, fromList(ref.value(QStringLiteral("at"))));
        return true;
    }
    why = QStringLiteral("Pick a point: a corner, a sketch point or the origin.");
    return false;
}

// A face's own surface near a point (the exact engine's).
bool Document::cpSurface(const QVariantMap &ref, const double near[3], omamake::GeometryEngine::SurfaceAt &s, QString &why) const {
    if (ref.value(QStringLiteral("kind")).toString() != QLatin1String("face")) {
        why = QStringLiteral("Pick a face of the model.");
        return false;
    }
    const QVariantMap r = faceRef(ref.value(QStringLiteral("face")).toInt());
    if (r.isEmpty()) {
        why = QStringLiteral("That face isn't there any more.");
        return false;
    }
    if (!m_engine->surfaceAt(omamake::BodyId(r.value(QStringLiteral("body")).toInt()), r.value(QStringLiteral("face")).toInt(), near, s)) {
        why = QStringLiteral("That face's surface can't be read.");
        return false;
    }
    // The surface's two directions by one rule, the same in both engines (owner, 2026-12-04; each engine's own were
    // its surface's inner layout, which the other can't know). A cylinder or cone: its axis pointed one fixed way (up,
    // else +Y, else +X), u round it anticlockwise seen from that end, v along. Any other face: u is world X laid on
    // its tangent plane (world Y where X stands square to it). v = normal x u.
    const V n = unit(v3(s.normal)), P = v3(s.point);
    V u;
    if (s.kind == 1 || s.kind == 2) {
        V D = unit(v3(s.axisDir));
        if (std::abs(D[2]) > 1e-9 ? D[2] < 0 : std::abs(D[1]) > 1e-9 ? D[1] < 0 : D[0] < 0)
            D = mul(D, -1);
        put(s.axisDir, D);
        const V A = v3(s.axisPoint);
        const V out = sub(P, add(A, mul(D, dot(sub(P, A), D))));
        u = unit(cross(D, out));
    } else {
        u = sub(V{1, 0, 0}, mul(n, n[0]));
        if (len(u) < 1e-6)
            u = sub(V{0, 1, 0}, mul(n, n[1]));
        u = unit(u);
    }
    put(s.u, u);
    put(s.v, unit(cross(n, u)));
    return true;
}

bool Document::cpEdgeWay(const QVariantMap &ref, EdgeWay &w) const {
    const QVariantMap r = edgeRef(ref.value(QStringLiteral("edge")).toInt());
    if (r.isEmpty())
        return false;
    w = EdgeWay{};
    w.body = omamake::BodyId(r.value(QStringLiteral("body")).toInt());
    w.edge = r.value(QStringLiteral("edge")).toInt();
    double a[3], b[3], t[3];
    if (!m_engine->edgeAt(w.body, w.edge, 0, a, t, w.length) || !m_engine->edgeAt(w.body, w.edge, w.length, b, t, w.length) || !(w.length > 0))
        return false;
    const bool clicked = ref.contains(QStringLiteral("at"));
    const V at = clicked ? fromList(ref.value(QStringLiteral("at"))) : V{0, 0, 0};
    w.closed = len(sub(v3(a), v3(b))) < 1e-6;
    if (!w.closed) {
        const auto lower = [](const V &p, const V &q) {   // p before q: lower in z, then y, then x (to 1e-6 mm)
            for (const int k : {2, 1, 0})
                if (std::abs(p[std::size_t(k)] - q[std::size_t(k)]) > 1e-6)
                    return p[std::size_t(k)] < q[std::size_t(k)];
            return false;
        };
        w.flip = clicked ? len(sub(v3(b), at)) < len(sub(v3(a), at)) : lower(v3(b), v3(a));
        return true;
    }
    // Closed: points round it the engine's way; the way round it turns (its area's direction, pointed up as an axis
    // is) and where the click is nearest (none: the point furthest along world X, then Y).
    constexpr int kSteps = 720;
    std::vector<V> pts;
    for (int i = 0; i < kSteps; ++i) {
        double p[3];
        if (!m_engine->edgeAt(w.body, w.edge, w.length * i / kSteps, p, t, w.length))
            return false;
        pts.push_back(v3(p));
    }
    V area{0, 0, 0};
    for (int i = 0; i < kSteps; ++i)
        area = add(area, cross(pts[std::size_t(i)], pts[std::size_t((i + 1) % kSteps)]));
    V up = unit(area);
    if (std::abs(up[2]) > 1e-9 ? up[2] < 0 : std::abs(up[1]) > 1e-9 ? up[1] < 0 : up[0] < 0)
        up = mul(up, -1);
    w.sense = dot(area, up) >= 0 ? 1 : -1;
    const auto score = [&](const V &p) { return clicked ? -len(sub(p, at)) : p[0] + 1e-3 * p[1]; };
    int best = 0;
    for (int i = 1; i < kSteps; ++i)
        if (score(pts[std::size_t(i)]) > score(pts[std::size_t(best)]))
            best = i;
    // Narrowed between its neighbours (golden section) to 1e-9 of the length.
    double lo = w.length * (best - 1) / kSteps, hi = w.length * (best + 1) / kSteps;
    const auto scoreAt = [&](double s) {
        double p[3], tt[3], l = 0;
        m_engine->edgeAt(w.body, w.edge, std::fmod(s + w.length, w.length), p, tt, l);
        return score(v3(p));
    };
    const double g = (std::sqrt(5.0) - 1) / 2;
    double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = scoreAt(x1), f2 = scoreAt(x2);
    while (hi - lo > 1e-9 * w.length) {
        if (f1 > f2)
            hi = x2, x2 = x1, f2 = f1, x1 = hi - g * (hi - lo), f1 = scoreAt(x1);
        else
            lo = x1, x1 = x2, f1 = f2, x2 = lo + g * (hi - lo), f2 = scoreAt(x2);
    }
    w.from = std::fmod((lo + hi) / 2 + w.length, w.length);
    return true;
}

bool Document::cpEdgeAt(const EdgeWay &w, double along, double p[3], double t[3]) const {
    double l = 0;
    if (!w.closed) {
        if (!m_engine->edgeAt(w.body, w.edge, w.flip ? w.length - along : along, p, t, l))
            return false;
        if (w.flip)
            for (int k = 0; k < 3; ++k)
                t[k] = -t[k];
        return true;
    }
    const double s = std::fmod(std::fmod(w.from + w.sense * along, w.length) + w.length, w.length);
    if (!m_engine->edgeAt(w.body, w.edge, s, p, t, l))
        return false;
    if (w.sense < 0)
        for (int k = 0; k < 3; ++k)
            t[k] = -t[k];
    return true;
}

// Plane At Angle with only its hinge line picked: the plane the line lies on is 0°: its sketch's plane, the origin
// plane an origin axis lies on (X: XY, Y: YZ, Z: XZ), a flat face beside a model edge; else the plane through the
// line and world Z (world X for an upright line).
bool Document::cpHome(const QVariantMap &line, Frame3 &f) const {
    const QString kind = line.value(QStringLiteral("kind")).toString();
    std::vector<V> spots;
    QString why;
    if (kind == QLatin1String("sketch_line")) {
        const auto found = m_sketches.find(line.value(QStringLiteral("sketch")).toInt());
        if (found != m_sketches.end()) {
            double o[3], x[3], y[3];
            planeAxes(found->second.plane, o, x, y);
            put(f.o, v3(o)), put(f.x, v3(x)), put(f.y, v3(y)), put(f.n, unit(cross(v3(x), v3(y))));
            return true;
        }
    }
    if (kind == QLatin1String("axis")) {
        const QString name = line.value(QStringLiteral("name")).toString();
        return cpPlane({{QStringLiteral("kind"), QStringLiteral("origin_plane")},
                        {QStringLiteral("name"), name == QLatin1String("X") ? QStringLiteral("XY") : name == QLatin1String("Y") ? QStringLiteral("YZ") : QStringLiteral("XZ")}},
                       f, spots, why);
    }
    double a[3], d[3];
    if (!cpLine(line, a, d, spots, why))
        return false;
    if (kind == QLatin1String("edge")) {
        const QVariantMap r = edgeRef(line.value(QStringLiteral("edge")).toInt());
        const int body = r.value(QStringLiteral("body")).toInt();
        const int edge = r.value(QStringLiteral("edge")).toInt();
        int first = 0;
        while (std::size_t(first) < m_faceBody.size() && m_faceBody[std::size_t(first)] != body)
            ++first;
        for (int face = first; std::size_t(face) < m_faceBody.size() && m_faceBody[std::size_t(face)] == body; ++face) {
            const std::vector<int> edges = m_engine->faceEdges(omamake::BodyId(body), face - first);
            if (std::find(edges.begin(), edges.end(), edge) == edges.end())
                continue;
            Frame3 g;
            std::vector<V> s2;
            if (cpPlane({{QStringLiteral("kind"), QStringLiteral("face")}, {QStringLiteral("face"), face}}, g, s2, why)
                && std::abs(dot(v3(g.n), v3(d))) < 1e-7) {
                f = g;
                return true;
            }
        }
    }
    const V dir = v3(d);
    const V other = std::abs(dir[2]) < 0.99 ? V{0, 0, 1} : V{1, 0, 0};
    const V n = unit(cross(dir, other));
    put(f.o, v3(a)), put(f.n, n), put(f.x, dir), put(f.y, unit(cross(n, dir)));
    return true;
}

void Document::removePlane(int id) {
    m_planes.erase(id);
    m_hidden.erase(QStringLiteral("p%1").arg(id));
}

// ---- the plane each method makes ------------------------------------------------------------------------------

QVariantMap Document::planeFrame(const QVariantMap &spec) const {
    const QString method = spec.value(QStringLiteral("method")).toString();
    const QVariantList refs = spec.value(QStringLiteral("refs")).toList();
    const double offset = spec.value(QStringLiteral("offset")).toDouble();
    const double angle = spec.value(QStringLiteral("angle")).toDouble() * M_PI / 180;
    const QString extent = spec.value(QStringLiteral("extent")).toString();
    QString why;
    std::vector<V> spots;          // what was picked, to size the plane to
    V o{0, 0, 0}, n{0, 0, 1}, x{1, 0, 0}, y{0, 1, 0};
    bool keepAxes = false;         // x and y set by the method (else from n, as a face's sketch has them)
    // The drag handle: what it changes ("distance" | "angle" | "offset" | "proportion" | "": none), where it sits
    // (unset: the plane's middle), the way it moves, and how far it moves (mm) for one unit of the value.
    QString drives = QStringLiteral("offset");
    V handle{0, 0, 0}, hdir{0, 0, 0};
    bool hasHandle = false;
    double perUnit = 1;
    V hingeAt{0, 0, 0};            // Plane At Angle: a point on its hinge (the handle goes out from it)
    double alongAt = -1;           // Plane Along Path: how far along the path it is (mm; the Timeline slides it there)
    bool angleHandle = false;
    const auto ref = [&](int i) { return i < refs.size() ? refs[i].toMap() : QVariantMap{}; };
    const auto need = [&](const QString &what) {
        return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("needs"), what}, {QStringLiteral("why"), QString()}};
    };
    const auto fail = [&](const QString &w) { return QVariantMap{{QStringLiteral("ok"), false}, {QStringLiteral("why"), w}}; };
    const auto isPoint = [](const QVariantMap &r) {
        const QString k = r.value(QStringLiteral("kind")).toString();
        return k == QLatin1String("point") || k == QLatin1String("sketch_point") || k == QLatin1String("origin_point");
    };

    if (method == QLatin1String("offset")) {
        // refs: [plane], and for extent "object" [plane, point]. distance (extent "distance") or the point, then offset.
        if (refs.isEmpty())
            return need(QStringLiteral("plane"));
        Frame3 f;
        if (!cpPlane(ref(0), f, spots, why))
            return fail(why);
        o = v3(f.o), n = v3(f.n), x = v3(f.x), y = v3(f.y);
        keepAxes = true;
        double by = spec.value(QStringLiteral("distance")).toDouble();
        drives = extent == QLatin1String("object") ? QStringLiteral("offset") : QStringLiteral("distance");
        if (extent == QLatin1String("object")) {
            if (refs.size() < 2)
                return need(QStringLiteral("point"));
            double p[3];
            if (!cpPoint(ref(1), p, why))
                return fail(why);
            spots.push_back(v3(p));
            by = dot(sub(v3(p), o), n) + offset;
        }
        o = add(o, mul(n, by));
    } else if (method == QLatin1String("angle")) {
        // refs: [plane (0°), hinge line] (owner's order), or [hinge line] alone (its own plane is 0°). angle, offset.
        if (refs.isEmpty())
            return need(QStringLiteral("plane"));
        Frame3 home;
        QVariantMap hinge;
        const QString k0 = ref(0).value(QStringLiteral("kind")).toString();
        const bool lineFirst = k0 == QLatin1String("axis") || k0 == QLatin1String("edge") || k0 == QLatin1String("sketch_line");
        if (lineFirst) {
            hinge = ref(0);
            if (!cpHome(hinge, home))
                return fail(QStringLiteral("That line can't be a hinge."));
        } else {
            if (!cpPlane(ref(0), home, spots, why))
                return fail(why);
            if (refs.size() < 2)
                return need(QStringLiteral("line"));
            hinge = ref(1);
        }
        double a[3], d[3];
        if (!cpLine(hinge, a, d, spots, why))
            return fail(why);
        const V dir = v3(d);
        if (std::abs(dot(dir, v3(home.n))) > 1e-7)
            return fail(QStringLiteral("The hinge line must run along the plane (lie in it or beside it), so the angle can be measured from the plane."));
        n = unit(turn(v3(home.n), dir, angle));
        o = add(v3(a), mul(n, offset));
        x = dir, y = unit(cross(n, dir));
        keepAxes = true;
        drives = QStringLiteral("angle");
        hingeAt = o;
        angleHandle = true;
    } else if (method == QLatin1String("tangent")) {
        // refs: [cylindrical or conical face (at: the spot clicked)], optional [.., plane]: 0° is tangent parallel to it.
        if (refs.isEmpty())
            return need(QStringLiteral("curved face"));
        const V at = fromList(ref(0).value(QStringLiteral("at")));
        omamake::GeometryEngine::SurfaceAt s;
        if (!cpSurface(ref(0), at.data(), s, why))
            return fail(why);
        if (s.kind != 1 && s.kind != 2)
            return fail(QStringLiteral("Pick a cylindrical or conical face."));
        // The axis pointed one fixed way (up, else along +Y, else +X), so a positive angle always turns the same way
        // (anticlockwise looking down the axis), whichever way the engine's surface happens to run.
        V D = unit(v3(s.axisDir));
        if (std::abs(D[2]) > 1e-9 ? D[2] < 0 : std::abs(D[1]) > 1e-9 ? D[1] < 0 : D[0] < 0)
            D = mul(D, -1);
        const V A = v3(s.axisPoint);
        const V foot = add(A, mul(D, dot(sub(v3(s.point), A), D)));
        V r0 = unit(sub(v3(s.point), foot));
        if (refs.size() >= 2) {
            Frame3 f;
            std::vector<V> s2;
            if (!cpPlane(ref(1), f, s2, why))
                return fail(why);
            const V rn = sub(v3(f.n), mul(D, dot(v3(f.n), D)));
            if (len(rn) < 1e-7)
                return fail(QStringLiteral("That plane is square to the face's axis: no tangent plane lies parallel to it."));
            r0 = unit(rn);
        }
        const V r = unit(turn(r0, D, angle));
        omamake::GeometryEngine::SurfaceAt t;
        const V guess = add(foot, mul(r, std::max(s.radius, 1e-3)));
        if (!cpSurface(ref(0), guess.data(), t, why))
            return fail(why);
        n = unit(v3(t.normal));
        if (dot(n, r) < 0)
            n = mul(n, -1);
        o = add(v3(t.point), mul(n, offset));
        y = D, x = unit(cross(D, n));
        keepAxes = true;
        drives = QStringLiteral("angle");
        handle = o, hdir = x, hasHandle = true;     // the touching line runs round the axis as the angle grows
        perUnit = std::max(s.radius, 1e-3) * M_PI / 180;
        spots.push_back(v3(t.point));
        spots.push_back(add(v3(t.point), mul(D, s.radius)));
        spots.push_back(sub(v3(t.point), mul(D, s.radius)));
    } else if (method == QLatin1String("midplane")) {
        drives.clear();
        // refs: [plane, plane]. Parallel: halfway between; else the plane halving the angle between them, through
        // where they meet (the half that lies between the two picks).
        if (refs.size() < 2)
            return need(refs.isEmpty() ? QStringLiteral("plane") : QStringLiteral("second plane"));
        Frame3 a, b;
        std::vector<V> sa, sb;
        if (!cpPlane(ref(0), a, sa, why) || !cpPlane(ref(1), b, sb, why))
            return fail(why);
        spots.insert(spots.end(), sa.begin(), sa.end());
        spots.insert(spots.end(), sb.begin(), sb.end());
        const V n1 = v3(a.n), n2 = v3(b.n);
        if (len(cross(n1, n2)) < kSame) {
            const double gap = dot(sub(v3(b.o), v3(a.o)), n1);
            if (std::abs(gap) < kOn)
                return fail(QStringLiteral("Those are the same plane. Pick two different ones."));
            n = n1, x = v3(a.x), y = v3(a.y);
            o = add(v3(a.o), mul(n1, gap / 2 + offset));
            keepAxes = true;
        } else {
            const V along = unit(cross(n1, n2));
            // A point on both planes: the one nearest the picks' middle.
            V mid{0, 0, 0};
            for (const V &p : spots)
                mid = add(mid, mul(p, 1.0 / double(spots.size())));
            const double d1 = dot(n1, v3(a.o)), d2 = dot(n2, v3(b.o));
            const double c = dot(n1, n2), det = 1 - c * c;
            const V base = add(mul(n1, (d1 - d2 * c) / det), mul(n2, (d2 - d1 * c) / det));
            const V on = add(base, mul(along, dot(sub(mid, base), along)));
            const V m1 = unit(add(n1, n2)), m2 = unit(sub(n1, n2));
            V ca{0, 0, 0}, cb{0, 0, 0};
            for (const V &p : sa)
                ca = add(ca, mul(p, 1.0 / double(sa.size())));
            for (const V &p : sb)
                cb = add(cb, mul(p, 1.0 / double(sb.size())));
            const auto splits = [&](const V &m) { return dot(sub(ca, on), m) * dot(sub(cb, on), m) < 0; };
            n = splits(m2) && !splits(m1) ? m2 : m1;
            o = add(on, mul(n, offset));
            x = along, y = unit(cross(n, along));
            keepAxes = true;
        }
    } else if (method == QLatin1String("perpendicular")) {
        // refs: [face or plane (at: the spot clicked)], optional [.., point or plane]: where it passes through.
        // direction "u" | "v": the plane holds the face's normal and its u (or v) direction. distance moves it on.
        if (refs.isEmpty())
            return need(QStringLiteral("face or plane"));
        const bool v = spec.value(QStringLiteral("direction")).toString() == QLatin1String("v");
        V P, N, U, W;
        Frame3 f;
        const bool face = ref(0).value(QStringLiteral("kind")).toString() == QLatin1String("face");
        const V at = ref(0).contains(QStringLiteral("at")) ? fromList(ref(0).value(QStringLiteral("at"))) : V{0, 0, 0};
        omamake::GeometryEngine::SurfaceAt s;
        if (face && !facePlane(ref(0).value(QStringLiteral("face")).toInt()).value(QStringLiteral("flat")).toBool()) {
            if (!cpSurface(ref(0), at.data(), s, why))
                return fail(why);
            P = v3(s.point), N = unit(v3(s.normal)), U = v3(s.u), W = v3(s.v);
            spots.push_back(P);
        } else {
            if (!cpPlane(ref(0), f, spots, why))
                return fail(why);
            N = v3(f.n), U = v3(f.x), W = v3(f.y);
            P = ref(0).contains(QStringLiteral("at")) ? sub(at, mul(N, dot(sub(at, v3(f.o)), N))) : v3(f.o);
        }
        if (refs.size() >= 2) {
            double p[3];
            if (isPoint(ref(1))) {
                if (!cpPoint(ref(1), p, why))
                    return fail(why);
                P = v3(p);
            } else {
                Frame3 g;
                std::vector<V> s2;
                if (!cpPlane(ref(1), g, s2, why))
                    return fail(why);
                P = v3(g.o);
            }
            spots.push_back(P);
        }
        const V keep = v ? W : U;               // the surface direction the plane holds, with the normal
        n = unit(cross(N, keep));
        o = add(P, mul(n, spec.value(QStringLiteral("distance")).toDouble()));
        drives = QStringLiteral("distance");
        x = keep, y = N;
        keepAxes = true;
    } else if (method == QLatin1String("two_edges")) {
        // refs: [line, line]: the plane both lie in.
        if (refs.size() < 2)
            return need(refs.isEmpty() ? QStringLiteral("line") : QStringLiteral("second line"));
        double a1[3], d1[3], a2[3], d2[3];
        if (!cpLine(ref(0), a1, d1, spots, why) || !cpLine(ref(1), a2, d2, spots, why))
            return fail(why);
        const V gap = sub(v3(a2), v3(a1));
        V m = cross(v3(d1), v3(d2));
        if (len(m) < kSame) {
            m = cross(v3(d1), gap);
            if (len(m) < kOn)
                return fail(QStringLiteral("Those two lie on one line: they don't make a plane. Pick another."));
        }
        n = unit(m);
        if (std::abs(dot(gap, n)) > kOn)
            return fail(QStringLiteral("Those two lines don't lie in one plane (they pass each other). Pick lines that meet or run side by side."));
        o = add(v3(a1), mul(n, offset));
        x = v3(d1), y = unit(cross(n, x));
        keepAxes = true;
    } else if (method == QLatin1String("three_points")) {
        if (refs.size() < 3)
            return need(refs.isEmpty() ? QStringLiteral("point") : refs.size() == 1 ? QStringLiteral("second point") : QStringLiteral("third point"));
        double p[3][3];
        for (int i = 0; i < 3; ++i) {
            if (!cpPoint(ref(i), p[i], why))
                return fail(why);
            spots.push_back(v3(p[i]));
        }
        const V m = cross(sub(v3(p[1]), v3(p[0])), sub(v3(p[2]), v3(p[0])));
        if (len(m) < kOn * std::max(1.0, len(sub(v3(p[1]), v3(p[0])))))
            return fail(QStringLiteral("Those three points lie on one line: they don't make a plane. Pick another."));
        n = unit(m);
        o = add(mul(add(add(v3(p[0]), v3(p[1])), v3(p[2])), 1.0 / 3), mul(n, offset));
        x = unit(sub(v3(p[1]), v3(p[0]))), y = unit(cross(n, x));
        keepAxes = true;
    } else if (method == QLatin1String("tangent_at_point")) {
        // refs: [face (at: the spot clicked)], optional [.., point]: the plane touching the face there.
        if (refs.isEmpty())
            return need(QStringLiteral("face"));
        V at = fromList(ref(0).value(QStringLiteral("at")));
        if (refs.size() >= 2) {
            double p[3];
            if (!cpPoint(ref(1), p, why))
                return fail(why);
            at = v3(p);
        }
        omamake::GeometryEngine::SurfaceAt s;
        if (!cpSurface(ref(0), at.data(), s, why))
            return fail(why);
        n = unit(v3(s.normal));
        o = add(v3(s.point), mul(n, offset));
        x = unit(v3(s.u)), y = unit(cross(n, x));
        keepAxes = true;
        spots.push_back(v3(s.point));
    } else if (method == QLatin1String("along_path")) {
        // refs: the path's pieces (edges, sketch lines / arcs / curves, joined end to end; or one origin axis), and for
        // extent "object" the point last. extent "proportional" (proportion of its length), "absolute" (distance mm
        // from its start) or "object" (where the point is nearest, then offset). The plane is square to the path there.
        if (refs.isEmpty())
            return need(QStringLiteral("path"));
        QVariantList pieces = refs;
        V object{0, 0, 0};
        bool hasObject = false;
        if (extent == QLatin1String("object")) {
            if (isPoint(pieces.last().toMap())) {
                double p[3];
                if (!cpPoint(pieces.last().toMap(), p, why))
                    return fail(why);
                object = v3(p);
                hasObject = true;
                pieces.removeLast();
            }
            if (pieces.isEmpty())
                return need(QStringLiteral("path"));
        }
        // Each piece as points, in order: exact lines and arcs, model edges finely (and exactly where the plane goes).
        struct Piece { std::vector<V> pts; QVariantMap ref; };
        std::vector<Piece> parts;
        bool axis = false;
        for (const QVariant &pv : pieces) {
            const QVariantMap r = pv.toMap();
            const QString k = r.value(QStringLiteral("kind")).toString();
            Piece piece{{}, r};
            if (k == QLatin1String("axis")) {
                if (pieces.size() > 1)
                    return fail(QStringLiteral("An axis is a whole path by itself."));
                axis = true;
                double a[3], d[3];
                if (!cpLine(r, a, d, spots, why))
                    return fail(why);
                piece.pts = {{0, 0, 0}, v3(d)};
            } else if (k == QLatin1String("sketch_line")) {
                double a[3], d[3];
                std::vector<V> two;
                if (!cpLine(r, a, d, two, why))
                    return fail(why);
                piece.pts = two;
            } else if (k == QLatin1String("sketch_arc") || k == QLatin1String("sketch_curve")) {
                const auto found = m_sketches.find(r.value(QStringLiteral("sketch")).toInt());
                const int index = r.value(QStringLiteral("index")).toInt();
                if (found == m_sketches.end())
                    return fail(QStringLiteral("That sketch isn't there any more."));
                const SketchGeometry &g = found->second.geometry;
                double so[3], sx[3], sy[3];
                planeAxes(found->second.plane, so, sx, sy);
                const auto world = [&](double u, double w) { return add(v3(so), add(mul(v3(sx), u), mul(v3(sy), w))); };
                if (k == QLatin1String("sketch_arc")) {
                    if (!g.arcs.count(index))
                        return fail(QStringLiteral("That arc isn't there any more."));
                    const auto &arc = g.arcs.at(index);
                    const auto &c = g.points.at(arc.c), &a = g.points.at(arc.a), &b = g.points.at(arc.b);
                    const double r0 = std::hypot(a.u - c.u, a.v - c.v);
                    const double t0 = std::atan2(a.v - c.v, a.u - c.u);
                    double sweep = arc.circle() ? 2 * M_PI : std::atan2(b.v - c.v, b.u - c.u) - t0;
                    while (sweep <= 0)
                        sweep += 2 * M_PI;
                    const int steps = std::max(8, int(sweep / (M_PI / 720)));    // a quarter degree each
                    for (int i = 0; i <= steps; ++i) {
                        const double t = t0 + sweep * i / steps;
                        piece.pts.push_back(world(c.u + r0 * std::cos(t), c.v + r0 * std::sin(t)));
                    }
                } else {
                    if (!g.curves.count(index))
                        return fail(QStringLiteral("That curve isn't there any more."));
                    for (const auto &run : g.curvePath(index))
                        for (const auto &q : run)
                            piece.pts.push_back(world(q.u, q.v));
                }
            } else if (k == QLatin1String("edge")) {
                const QVariantMap er = edgeRef(r.value(QStringLiteral("edge")).toInt());
                if (er.isEmpty())
                    return fail(QStringLiteral("That edge isn't there any more."));
                EdgeWay way;
                double p[3], t[3];
                if (cpEdgeWay(r, way)) {
                    const int steps = std::max(1, std::min(2000, int(way.length / 0.05)));
                    for (int i = 0; i <= steps; ++i) {
                        cpEdgeAt(way, way.length * i / steps, p, t);
                        piece.pts.push_back(v3(p));
                    }
                } else {
                    const std::vector<float> &l = m_mesh.edges[std::size_t(r.value(QStringLiteral("edge")).toInt())];
                    for (std::size_t i = 0; i + 2 < l.size(); i += 3)
                        piece.pts.push_back({l[i], l[i + 1], l[i + 2]});
                }
            } else {
                return fail(QStringLiteral("Pick a path: model edges, sketch lines, arcs or curves, or an axis."));
            }
            if (piece.pts.size() < 2)
                return fail(QStringLiteral("That path piece has no length."));
            parts.push_back(std::move(piece));
        }
        std::vector<V> path;
        if (axis) {
            path = parts.front().pts;           // from the origin along the axis (it goes on as far as asked)
        } else {
            // Chain the pieces end to end, from the first picked, growing at either end.
            std::vector<bool> used(parts.size(), false);
            path = parts.front().pts;
            used[0] = true;
            for (std::size_t round = 1; round < parts.size(); ++round) {
                bool joined = false;
                for (std::size_t i = 0; i < parts.size() && !joined; ++i) {
                    if (used[i])
                        continue;
                    std::vector<V> p = parts[i].pts;
                    const double tol = 1e-3;
                    if (len(sub(p.front(), path.back())) < tol) {
                        path.insert(path.end(), p.begin() + 1, p.end());
                    } else if (len(sub(p.back(), path.back())) < tol) {
                        path.insert(path.end(), p.rbegin() + 1, p.rend());
                    } else if (len(sub(p.back(), path.front())) < tol) {
                        path.insert(path.begin(), p.begin(), p.end() - 1);
                    } else if (len(sub(p.front(), path.front())) < tol) {
                        std::reverse(p.begin(), p.end());
                        path.insert(path.begin(), p.begin(), p.end() - 1);
                    } else {
                        continue;
                    }
                    used[i] = joined = true;
                }
                if (!joined)
                    return fail(QStringLiteral("The path's pieces must join end to end."));
            }
        }
        std::vector<double> at{0};
        for (std::size_t i = 1; i < path.size(); ++i)
            at.push_back(at.back() + len(sub(path[i], path[i - 1])));
        const double total = at.back();
        double s = spec.value(QStringLiteral("distance")).toDouble();
        if (extent == QLatin1String("proportional"))
            s = spec.value(QStringLiteral("proportion")).toDouble() * total;
        if (extent == QLatin1String("object")) {
            if (!hasObject)
                return need(QStringLiteral("point"));
            // Where along the path the point is nearest (on an axis: straight along it).
            double best = INFINITY;
            for (std::size_t i = 1; i < path.size(); ++i) {
                const V seg = sub(path[i], path[i - 1]);
                const double l = len(seg);
                double t = l > 0 ? dot(sub(object, path[i - 1]), seg) / (l * l) : 0;
                if (!axis)
                    t = std::max(0.0, std::min(1.0, t));
                const double gap = len(sub(object, add(path[i - 1], mul(seg, t))));
                if (gap < best)
                    best = gap, s = at[i - 1] + t * l;
            }
            s += offset;
            spots.push_back(object);
        }
        // The point at s (past an end: on along the end's direction), and the direction there.
        std::size_t i = 1;
        while (i + 1 < path.size() && at[i] < s)
            ++i;
        const V seg = sub(path[i], path[i - 1]);
        V dir = unit(seg);
        o = add(path[i - 1], mul(dir, s - at[i - 1]));
        // On a model edge, the exact direction where the plane goes.
        if (parts.size() == 1 && parts.front().ref.value(QStringLiteral("kind")).toString() == QLatin1String("edge")) {
            EdgeWay way;
            double p[3], t[3];
            if (cpEdgeWay(parts.front().ref, way) && cpEdgeAt(way, std::max(0.0, std::min(way.length, s)), p, t)) {
                const double past = s - std::max(0.0, std::min(way.length, s));   // past an end: on straight
                o = add(v3(p), mul(v3(t), past));
                dir = v3(t);
            }
        }
        n = unit(dir);
        alongAt = s;
        drives = extent == QLatin1String("object") ? QStringLiteral("offset")
                 : extent == QLatin1String("proportional") ? QStringLiteral("proportion") : QStringLiteral("distance");
        if (extent == QLatin1String("proportional"))
            perUnit = std::max(total, 1e-3);
        handle = o, hdir = n, hasHandle = true;
        if (axis)
            spots.push_back(o);
        else
            spots.insert(spots.end(), path.begin(), path.end());
    } else {
        return fail(QStringLiteral("Choose a kind of plane."));
    }

    if (!keepAxes)
        axesFor(n, x, y);
    // Square up the axes at full precision (x along the plane, y = n × x).
    x = unit(sub(x, mul(n, dot(x, n))));
    y = unit(cross(n, x));
    // Size (Fusion's Resize): Default fits what was picked; Extended fills the view of the whole model.
    double half = 20;
    V centre = o;
    if (!spots.empty()) {
        V mid{0, 0, 0};
        for (const V &p : spots)
            mid = add(mid, mul(p, 1.0 / double(spots.size())));
        centre = sub(mid, mul(n, dot(sub(mid, o), n)));     // the picks' middle, on the plane
        for (const V &p : spots) {
            const V d = sub(p, centre);
            half = std::max(half, std::max(std::abs(dot(d, x)), std::abs(dot(d, y))) * 1.1);
        }
    }
    if (spec.value(QStringLiteral("resize")).toString() == QLatin1String("extended")) {
        const double model = QVector3D(m_boundsMax - m_boundsMin).length();
        half = std::max(half, std::max(150.0, model * 0.75));
        centre = sub(V{0, 0, 0}, mul(n, dot(sub(V{0, 0, 0}, o), n)));   // round the origin, on the plane
        if (!m_bodies.empty()) {
            const V mid{(m_boundsMin.x() + m_boundsMax.x()) / 2.0, (m_boundsMin.y() + m_boundsMax.y()) / 2.0, (m_boundsMin.z() + m_boundsMax.z()) / 2.0};
            centre = sub(mid, mul(n, dot(sub(mid, o), n)));
        }
    }
    QVariantList corners;
    for (const auto &[u, w] : std::vector<std::pair<double, double>>{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}})
        corners << qv(add(centre, add(mul(x, u * half), mul(y, w * half))));
    if (angleHandle) {
        // Out from the hinge across the plane, on the side the plane reaches farther: it swings along the normal.
        const double side = dot(sub(centre, hingeAt), y) < 0 ? -1 : 1;
        const double r = std::max(half * 0.7, 5.0);
        handle = add(hingeAt, add(mul(x, dot(sub(centre, hingeAt), x)), mul(y, side * r)));
        hdir = mul(n, side), hasHandle = true;
        perUnit = r * M_PI / 180;
    }
    if (!hasHandle)
        handle = centre, hdir = n;
    QVariantMap out{{QStringLiteral("ok"), true},
            {QStringLiteral("drives"), drives},
            {QStringLiteral("handle"), qv(handle)},
            {QStringLiteral("handleDir"), qv(hdir)},
            {QStringLiteral("perUnit"), perUnit},
            {QStringLiteral("origin"), qv(centre)},
            {QStringLiteral("normal"), qv(n)},
            {QStringLiteral("xAxis"), qv(x)},
            {QStringLiteral("yAxis"), qv(y)},
            {QStringLiteral("exact"), QVariantList{centre[0], centre[1], centre[2], x[0], x[1], x[2], y[0], y[1], y[2]}},
            {QStringLiteral("half"), half},
            {QStringLiteral("corners"), corners}};
    if (alongAt >= 0)
        out.insert(QStringLiteral("along"), alongAt);
    return out;
}

QVariantMap Document::addConstructionPlane(const QVariantMap &spec) {
    const QVariantMap f = planeFrame(spec);
    if (!f.value(QStringLiteral("ok")).toBool())
        return {{QStringLiteral("ok"), false},
                {QStringLiteral("why"), f.value(QStringLiteral("why")).toString().isEmpty() ? QStringLiteral("Pick what the plane needs first.")
                                                                                             : f.value(QStringLiteral("why")).toString()}};
    const int id = m_nextPlane++;
    Component *owner = component(m_active);
    // Plane1, Plane2 … as Fusion names them, after the highest in the design.
    int number = 0;
    for (const auto &[pid, p] : m_planes)
        if (p.name.startsWith(QLatin1String("Plane")))
            number = std::max(number, p.name.mid(5).toInt());
    const QString name = QStringLiteral("Plane%1").arg(number + 1);
    Named plane;
    plane.component = owner->id;
    plane.name = name;
    plane.plane = {{QStringLiteral("origin"), f.value(QStringLiteral("origin"))},
                   {QStringLiteral("normal"), f.value(QStringLiteral("normal"))},
                   {QStringLiteral("xAxis"), f.value(QStringLiteral("xAxis"))},
                   {QStringLiteral("yAxis"), f.value(QStringLiteral("yAxis"))},
                   {QStringLiteral("exact"), f.value(QStringLiteral("exact"))},
                   {QStringLiteral("half"), f.value(QStringLiteral("half"))},
                   {QStringLiteral("spec"), spec}};
    m_planes[id] = plane;
    static const QMap<QString, QString> names{{QStringLiteral("offset"), QStringLiteral("Offset Plane")},
                                              {QStringLiteral("angle"), QStringLiteral("Plane At Angle")},
                                              {QStringLiteral("tangent"), QStringLiteral("Tangent Plane")},
                                              {QStringLiteral("midplane"), QStringLiteral("Midplane")},
                                              {QStringLiteral("perpendicular"), QStringLiteral("Perpendicular Plane")},
                                              {QStringLiteral("two_edges"), QStringLiteral("Plane Through Two Edges")},
                                              {QStringLiteral("three_points"), QStringLiteral("Plane Through Three Points")},
                                              {QStringLiteral("tangent_at_point"), QStringLiteral("Plane Tangent To Face At Point")},
                                              {QStringLiteral("along_path"), QStringLiteral("Plane Along Path")}};
    const QString how = names.value(spec.value(QStringLiteral("method")).toString(), QStringLiteral("Plane"));
    record({{QStringLiteral("type"), QStringLiteral("construction_plane")},
            {QStringLiteral("id"), id},
            {QStringLiteral("name"), name},
            {QStringLiteral("component"), owner->id},
            {QStringLiteral("method"), spec.value(QStringLiteral("method")).toString()},
            {QStringLiteral("spec"), QJsonObject::fromVariantMap(spec)}},
           QStringLiteral("%1: %2 in %3").arg(how, name, owner->name));
    emit structureChanged();
    return {{QStringLiteral("ok"), true}, {QStringLiteral("id"), id}, {QStringLiteral("name"), name}};
}

QVariantList Document::constructionPlanes() const {
    QVariantList out;
    const std::set<QString> later = futureKeys();
    for (const auto &[id, p] : m_planes) {
        const QString key = QStringLiteral("p%1").arg(id);
        if (m_hidden.count(key) || later.count(key))
            continue;
        // Not when its component is hidden.
        bool shown = true;
        for (int c = p.component; c >= 0 && shown;) {
            shown = !m_hidden.count(QStringLiteral("c%1").arg(c)) || c == 0;
            int parent = -1;
            for (const Component &k : m_components)
                if (k.id == c)
                    parent = k.parent;
            c = parent;
        }
        if (!shown)
            continue;
        const QVariantList e = p.plane.value(QStringLiteral("exact")).toList();
        const V o{e[0].toDouble(), e[1].toDouble(), e[2].toDouble()}, x{e[3].toDouble(), e[4].toDouble(), e[5].toDouble()},
            y{e[6].toDouble(), e[7].toDouble(), e[8].toDouble()};
        const double h = p.plane.value(QStringLiteral("half")).toDouble();
        QVariantList corners;
        for (const auto &[u, w] : std::vector<std::pair<double, double>>{{-1, -1}, {1, -1}, {1, 1}, {-1, 1}})
            corners << qv(add(o, add(mul(x, u * h), mul(y, w * h))));
        out << QVariantMap{{QStringLiteral("id"), id}, {QStringLiteral("key"), key}, {QStringLiteral("name"), p.name},
                           {QStringLiteral("origin"), qv(o)}, {QStringLiteral("normal"), qv(unit(cross(x, y)))},
                           {QStringLiteral("xAxis"), qv(x)}, {QStringLiteral("yAxis"), qv(y)}, {QStringLiteral("half"), h},
                           {QStringLiteral("corners"), corners},
                           {QStringLiteral("outside"), !inActive(p.component)}};   // faded (owner, 2026-11-19)
    }
    return out;
}

QVariantMap Document::constructionPlane(int id) const {
    const auto found = m_planes.find(id);
    if (found == m_planes.end())
        return {};
    QVariantMap p = found->second.plane;
    p.remove(QStringLiteral("spec"));
    p.insert(QStringLiteral("label"), found->second.name);
    p.insert(QStringLiteral("flat"), true);
    return p;
}
