#pragma once

// The open model: its bodies, built by the engine, and the full action log.

#include "document/sketchgeometry.h"
#include "document/profiles.h"
#include "engine/engine.h"
#include "engine/stop.h"

#include <cstdlib>

#include <QIODevice>
#include <QJsonArray>
#include <QJsonObject>
#include <QObject>
#include <QVariantList>
#include <QVariantMap>
#include <QVector3D>

#include <array>
#include <climits>
#include <QPointer>
#include <QThread>
#include <QThreadPool>
#include <atomic>
#include <memory>
#include <mutex>
#include <functional>
#include <future>
#include <map>
#include <optional>
#include <set>
#include <memory>
#include <thread>
#include <tuple>
#include <vector>

class MeshGeometry;
class RegionMask;
class QTimer;

// An extrude side's solid as last built (GB-088): a straight, untapered prism (every area on one plane, one
// length), so any other length of it is the same mesh stretched along the plane's normal, no engine needed.
struct ExtrudePrism {
    QVector3D o, n;           // the areas' plane: a point on it and its normal (engine mm)
    double from = 0, to = 0;  // the ends it was built with, along n
    omamake::Mesh mesh;
};

class Document : public QObject {
    Q_OBJECT
    // Whether the preview up now is the exact one (false: a thread's quick, low poly one, the exact one coming).
    Q_PROPERTY(bool previewExact READ previewExact NOTIFY chamferPreviewReady)
    Q_PROPERTY(QString engineName READ engineName CONSTANT)
    // TrueCurve debug tint (OMAMAKE_DEBUG_CURVES=1, a test switch): bodies drawn in the colours their curve marks give.
    Q_PROPERTY(bool debugCurves READ debugCurves CONSTANT)
    Q_PROPERTY(QVector3D boundsMin READ boundsMin NOTIFY changed)
    Q_PROPERTY(QVector3D boundsMax READ boundsMax NOTIFY changed)
    Q_PROPERTY(int historyLength READ historyLength NOTIFY historyChanged)
    Q_PROPERTY(QVariantList history READ history NOTIFY historyChanged)
    Q_PROPERTY(bool canRedo READ canRedo NOTIFY historyChanged)
    Q_PROPERTY(bool rolledBack READ rolledBack NOTIFY historyChanged)
    Q_PROPERTY(QVariantList future READ future NOTIFY historyChanged)
    Q_PROPERTY(int presentCount READ presentCount NOTIFY historyChanged)
    Q_PROPERTY(bool futureStale READ futureStale NOTIFY historyChanged)
    Q_PROPERTY(bool editing READ editing NOTIFY editChanged)
    Q_PROPERTY(int editingStep READ editingStep NOTIFY editChanged)
    Q_PROPERTY(int sketchReadyFrom READ sketchReadyFrom NOTIFY walkChanged)
    Q_PROPERTY(bool sketchWalkDone READ sketchWalkDone NOTIFY walkChanged)
    Q_PROPERTY(int modelBuiltTo READ modelBuiltTo NOTIFY buildChanged)
    Q_PROPERTY(int modelBuildingTo READ modelBuildingTo NOTIFY buildChanged)
    Q_PROPERTY(int modelReadyFrom READ modelReadyFrom NOTIFY buildChanged)
    Q_PROPERTY(bool modelBuildDone READ modelBuildDone NOTIFY buildChanged)
    Q_PROPERTY(QVariantMap browser READ browser NOTIFY structureChanged)
    // A big model's new triangles are being packed off the window's thread; the old ones still show until they land
    // (the window keeps a tool's preview up meanwhile, so the old model never flashes).
    Q_PROPERTY(bool modelHanding READ modelHanding NOTIFY modelHandingChanged)
    // Every Browser row's key and whether it's visible (shown, and every row above it too), flat: made here from
    // the same tree, so QML needn't walk it (owner, 2026-11-24: Main.qml's walk of `browser` took 296 ms of
    // Done on 22 shafts, each level turned into JavaScript as it was reached).
    Q_PROPERTY(QVariantMap visibleKeys READ visibleKeys NOTIFY structureChanged)
    Q_PROPERTY(int activeComponent READ activeComponent WRITE setActiveComponent NOTIFY structureChanged)
    Q_PROPERTY(QString filePath READ filePath NOTIFY fileChanged)
    Q_PROPERTY(bool importing READ importing NOTIFY importChanged)
    Q_PROPERTY(bool working READ working NOTIFY workingChanged)
    Q_PROPERTY(QString workingWhat READ workingWhat NOTIFY workingChanged)
    // The frozen Save / Export popup (owner, 2026-11-26; src/document/filejob.cpp): while a Save or an Export STEP runs
    // the window can't be used; the popup shows the file, the stage and the time. fileJobStopAfter: seconds before
    // Stop may be pressed (Export 30; Save 60, and only on the Lite engine), -1: no Stop.
    Q_PROPERTY(bool fileJob READ fileJob NOTIFY fileJobChanged)
    Q_PROPERTY(QString fileJobTitle READ fileJobTitle NOTIFY fileJobChanged)
    Q_PROPERTY(QString fileJobName READ fileJobName NOTIFY fileJobChanged)
    Q_PROPERTY(QString fileJobStage READ fileJobStage NOTIFY fileJobStageChanged)
    Q_PROPERTY(int fileJobStopAfter READ fileJobStopAfter NOTIFY fileJobChanged)
    // Chamfer's preview is what's drawn (not the model under Ctrl/Shift): hover and picks go by it (GB-050).
    Q_PROPERTY(bool chamferPreviewShown READ chamferPreviewShown WRITE setChamferPreviewShown NOTIFY chamferPreviewShownChanged)
    Q_PROPERTY(QString importStage READ importStage NOTIFY importChanged)
    Q_PROPERTY(QString importName READ importName NOTIFY importChanged)

public:
    bool previewExact() const { return m_previewExact; }
    // `background`: a Document of the background rebuild's own (no timers, nothing logged).
    explicit Document(std::unique_ptr<omamake::GeometryEngine> engine, QObject *parent = nullptr, bool background = false);

    QString engineName() const;
    static bool debugCurves() { static const bool on = [] { const char *v = std::getenv("OMAMAKE_DEBUG_CURVES"); return v && *v && v[0] != '0'; }(); return on; }
    // Engine coordinates (mm, Z up).
    QVector3D boundsMin() const { return m_boundsMin; }
    QVector3D boundsMax() const { return m_boundsMax; }
    // The history: every action, oldest first, each with its time, its type, a one-line
    // summary in plain words, and everything needed to take it back. Ctrl+Z steps back
    // through it one action at a time, in Model and Sketch mode alike. Saved with the file later.
    int historyLength() const { return int(m_actions.size()); }
    QVariantList history() const;

    // Ctrl+Z: take back the newest action and drop it from the history. Returns that
    // action, so the window can follow (e.g. back into a sketch whose finishing was undone),
    // or an empty map when there's nothing left to undo (the starting model stays).
    Q_INVOKABLE QVariantMap undo();
    // Ctrl+Y (owner, 2026-11-07): put back the newest action Ctrl+Z took back, exactly as it was
    // (the state just before that undo, kept whole, solids included: nothing is worked out again).
    // Anything new done after an undo ends what can be redone. Returns that action, or an empty map.
    Q_INVOKABLE QVariantMap redo();
    bool canRedo() const { return !m_redo.empty() || editRedoReady(); }
    // GB-102: the next Ctrl+Z / Ctrl+Y is a whole Timeline edit (Main says so, nothing else follows).
    Q_INVOKABLE bool undoIsEdit() const { return editUndoReady(); }
    // Why Ctrl+Z can't take a step back this moment (owner, 2026-12-10: it must ALWAYS work, never dropped): "busy"
    // work is running, "building" a reopened file's rebuild hasn't reached the step yet (for both the window waits,
    // then undoes); "failed" that rebuild couldn't be made (buildWhy says why); "none" nothing to take back; "" it can.
    Q_INVOKABLE QString undoWait() const;
    Q_INVOKABLE bool redoIsEdit() const { return editRedoReady(); }

    // The Timeline's marker (owner, 2026-11-07; history/2026-11-07_timeline-rewind.md). Moving it back takes
    // steps back the way Ctrl+Z does, but keeps them as the steps behind the marker (greyed in the
    // Timeline, `future` in `history`); moving it forward puts them back as Ctrl+Y does (nothing built
    // again). rewindTo(n): leave the first n history items in place; returns how many are now. Stops
    // early at a step that can't be taken back. No window side effects: a sketch's steps go together,
    // unless `inSketch` (the open sketch's own Timeline row, owner 2026-11-07): then the sketch stays open.
    Q_INVOKABLE int rewindTo(int count, bool inSketch = false);
    // Where the system clock says we are (Hole/Thread, 2026-11-20): {zone, country (ISO code), name}; the time
    // zone's country, else the system locale's. OMAMAKE_COUNTRY (an ISO code) stands in for tests.
    Q_INVOKABLE QVariantMap systemPlace() const;
    // Sketches drawn in between (owner, 2026-11-07: "any way that we can animate things, go ahead").
    // setSketchTween(sketch, actions, t): sketch `sketch` is drawn `t` (0 to 1) of the way to how the
    // next `actions` steps behind the marker leave it: what they draw grows from where it was started
    // (a line from its first end, a rectangle from its first corner, a circle from its centre), what a
    // constraint or dimension moves glides there, what they take away shrinks back. t 0 or 1, or
    // sketch 0: drawn as it is. Returns whether it is drawn in between.
    Q_INVOKABLE bool setSketchTween(int sketch, int actions, double t);
    // A sketch opened again: its steps from the times before (owner, 2026-11-07: the marker must move
    // over all of them). The document can't go back past this opening without leaving the sketch, so
    // those are only shown: prepareSketchPast(sketch, counts) works out how the sketch looked at each of
    // those history lengths (the design taken back and put forward again, nothing built, nothing
    // announced); showSketchPast(sketch, k, t) draws it `t` of the way from state k to state k + 1 (the
    // last one: as it is now). k -1: drawn as it is. Returns how many states it has / whether shown.
    // The background walk (owner, 2026-11-07: "generate those previews in the background"): every sketch as it
    // was before each step, worked out from the records alone (newest first, a few ms at a time, so the app stays
    // usable; nothing saved). sketchReadyFrom: the history length from which on every state is known (0: all of it;
    // it falls as the walk goes back). sketchWalkDone: it has gone as far back as it can.
    int sketchReadyFrom() const { return m_walkAt; }
    bool sketchWalkDone() const { return m_walkStuck || m_walkAt == 0; }
    // A sketch as it was when the history was `count` long (false: not worked out yet, or it didn't exist).
    bool sketchAt(int sketch, int count, SketchGeometry &out) const;
    Q_INVOKABLE int prepareSketchPast(int sketch, const QVariantList &counts);
    Q_INVOKABLE bool showSketchPast(int sketch, int k, double t);
    // While sketching, whatever moves the open sketch's lines other than the mouse (a constraint, a
    // dimension, Ctrl+Z...) glides there instead of jumping (at most 250 ms; owner 2026-11-07).
    // takeLiveTween(): a glide is waiting (the window then runs it with liveTween(t), t 0 to 1).
    // holdLive(true): none started (the marker is being moved inside the sketch).
    Q_INVOKABLE bool takeLiveTween();
    Q_INVOKABLE void liveTween(double t);
    Q_INVOKABLE void holdLive(bool hold) { m_liveHeld = hold; }
    // The design's steps from an opened file, built again in the background (owner, 2026-11-07: "whether it was a
    // sketch made this session or opening up an old file ... generate those previews in the background"). A file
    // keeps only each body as it is now and each step's record; a second Document with its own engine, on a thread
    // of its own, makes every step again from its record, oldest first, and the bodies as they were after each step
    // come back here (solids and meshes; nothing saved). From then on the marker and Ctrl+Z go back over those steps
    // as over this session's. modelBuiltTo: the history length up to which they're here (-1: nothing to build);
    // modelReadyFrom: from which history length on the marker can go back now (the file's steps: once all are
    // built); modelBuildDone: nothing more is coming (built, or it couldn't be: buildWhy says why).
    int modelBuiltTo() const { return m_builtTo; }
    // modelBuildingTo (GB-062): how far the background rebuild itself has got (the history length of the step it last
    // made again; -1: not building). Only for the Timeline's progress fill: the steps can't be gone back over until
    // they're all here (modelBuiltTo / modelReadyFrom).
    int modelBuildingTo() const { return m_buildingTo; }
    int modelReadyFrom() const { return m_buildDone && m_buildWhy.isEmpty() ? 0 : std::min(m_loaded, int(m_actions.size())); }
    bool modelBuildDone() const { return m_buildDone; }
    Q_INVOKABLE QString buildWhy() const { return m_buildWhy; }
signals:
    void walkChanged();
    void buildChanged();
public:
    // For the rewind animation of the next Timeline item behind the marker (its `actions` history
    // steps, put back in one): `before` (the bodies shown now) and `after` (the bodies once it is
    // put back), `type` (the item's last step), and for an extrude its plane (`origin`, `axis`, in
    // engine coordinates) and the span it fills along the axis (`low`..`high`, mm, from the plane), and
    // where on that plane: `box` [u0, u1, v0, v1] in the plane's `xAxis` / `yAxis`, taper allowed for.
    Q_INVOKABLE QVariantMap rewindStep(int actions);
    // Timeline edit (owner, 2026-11-19, GB-102; history/2026-11-19_timeline-edit.md): double-click an item and
    // the design goes back to just before it (a sketch: into it, as it was then) and its tool reopens with the
    // settings it was made with. When the tool closes, endEdit: nothing new, the design goes back to where it
    // was exactly; a new step, every step after the item is made again on top of it (timelineedit.cpp), a
    // face or edge found again elsewhere marking its step yellow, one that can't be made keeping the shape it
    // had (red). `step` is the item's record (`step` in `history`). Answers {ok, why | type, spec, sketch, record}.
    Q_INVOKABLE QVariantMap beginEdit(int step);
    Q_INVOKABLE void endEdit();
    // Whether a step's item can be reopened ("" yes, else why not: the Timeline's tooltip).
    Q_INVOKABLE static QString editableWhy(const QString &type);
    bool editing() const { return m_edit.on; }
    int editingStep() const { return m_edit.on ? m_edit.step : -1; }
    // A body's own part ({body, face | edge | point, at?}) as the model numbers it now, or -1.
    Q_INVOKABLE int globalPart(const QString &kind, const QVariantMap &ref) const;
    // The steps with a yellow or red mark that changed bodies ([{step, level}]), and the faces and edges
    // a step made as the model numbers them now ([{kind, index}]), to light them in the view.
    Q_INVOKABLE QVariantList issueSteps() const;
    Q_INVOKABLE QVariantList issueParts(int step) const;
    // These bodies' meshes, joined, into a view's shaded and outline geometry (the rewind's after shape).
    Q_INVOKABLE void fillBodies(MeshGeometry *faces, MeshGeometry *edges, const QVariantList &ids) const;
    bool rolledBack() const { return !m_future.empty(); }
    // The steps behind the marker, oldest first, as `history` gives them, each with `future` true
    // and `step` (its place in the whole history: the present ones' count and on).
    QVariantList future() const;
    int presentCount() const { return int(m_actions.size()); }
    // A step was made while the marker was back: the steps behind it can't be put back until
    // they are built again on top of it (not there yet: history/2026-11-07_timeline-rewind.md phase 5).
    bool futureStale() const { return !m_future.empty() && m_staleAt && int(m_actions.size()) >= m_staleAt; }
    // The action Ctrl+Y would put back (an empty map: none), so the window can get ready for it.
    Q_INVOKABLE QVariantMap redoNext() const { return m_redo.empty() ? QVariantMap{} : m_redo.back().action.toObject().toVariantMap(); }

    // Fill a view's shaded geometry and its outline geometry with the model.
    Q_INVOKABLE void fill(MeshGeometry *faces, MeshGeometry *edges) const;
    // The same, split (owner, 2026-11-19): the bodies in the active component (and the components in it) into
    // faces / edges, the shown ones outside it into outFaces / outEdges, which the view draws faded.
    Q_INVOKABLE void fillSplit(MeshGeometry *faces, MeshGeometry *edges, MeshGeometry *outFaces, MeshGeometry *outEdges) const;
    // CNC threads' graphic (owner, 2026-12-10, as Fusion's cosmetic thread): each not-modelled thread drawn on its
    // drilled or turned face as a see-through shaded skin, a band per pitch following the helix, from its Start to
    // its End; the same for both engines (made here from the step's record and threadTagsOf, not by an engine).
    Q_INVOKABLE void fillThreadMarks(MeshGeometry *target) const;
    // The same for the Thread tool's preview (owner, 2026-12-10: "show this as part of the preview"): its spec's CNC
    // sets, drawn at once from the settings (no engine), so switching 3D Printed / CNC shows straight away.
    Q_INVOKABLE void fillThreadSpecMarks(MeshGeometry *target, const QVariantMap &spec) const;

    // What's under a ray (engine coordinates): {kind: "point" | "edge" | "face" | "", index}.
    // Points win over edges, edges over faces, like Fusion. A point or edge counts when the
    // ray passes within (distance along the ray × pointReach / edgeReach) of it and nothing
    // solid is in front of it.
    // through: Select Through, edges and corners behind the model count too (owner, 2026-11-02).
    Q_INVOKABLE QVariantMap pick(QVector3D origin, QVector3D direction, float pointReach, float edgeReach, bool through = false) const;
    Q_INVOKABLE int faceTotal() const { return int(m_mesh.faceCount); }
    // A body's exact volume in mm³ (0 when it isn't one), for tests and checks.
    // The body Fit acts on, named when there are several to choose from (else empty: the question box names it).
    // Fit Curved Surfaces on what is picked (owner, 2026-12-07): the bodies of the Browser rows and view picks given
    // ("b<id>" a body, "c<id>" a component and every body in it), each once; its name for the questions.
    Q_INVOKABLE QVariantList fitBodiesOf(const QStringList &keys) const;
    Q_INVOKABLE QString fitName(const QVariantList &bodies) const;
    // A fit step's bodies (owner, 2026-12-07: one step for every body picked): each one's body before and as fitted,
    // the first also the step's own "body"; a record from before (one body, no "fits") its newest body then (-1).
    struct FitPair { int from = -1, body = 0; };
    static std::vector<FitPair> fitPairs(const QJsonObject &act);
    // Where a fit step's k-th body is kept (m_importSolids): the first by the step's time stamp, as an import's.
    static QString fitSolidKey(const QString &at, int k) { return k ? at + QStringLiteral("#%1").arg(k) : at; }
    // A body's exact faces and edges as the engine gives them (GeometryEngine::exactShape; tests and comparing the
    // engines): {faces: [{kind, c, d, r, R, half}], edges: [{kind, c, d, r, a, b, closed}]}, numbered as its mesh.
    Q_INVOKABLE QVariantMap exactShapeOf(int body) const;
    // Which thread each face is part of (2026-12-04): {faces: per face an index into threads or -1, threads: each
    // {step, set, face, name, settings, modified (a later step put a face of its own within the thread)}}; the same
    // in both engines (drawn corners for the span, true points and normals for the turn).
    // `only` >= 0 (a click on that face): only it and the faces within its thread are worked out, the rest -1.
    Q_INVOKABLE QVariantMap threadTagsOf(int body, int only = -1) const;
    // The faces either side of a body's edge (its own numbering, as edgeRef gives it): a thread's crest or root edge
    // clicked in Thread picks that thread up (owner, 2026-12-06).
    Q_INVOKABLE QVariantList edgeFaces(int body, int edge) const;
    // Thread (owner, 2026-12-04): a click on a thread already made picks it up to change, as if being made anew. The
    // body is shown with that thread taken off, its round face ready; {ok, body, face, global (the face's number on the
    // model), settings, site, fromEnd, edit: {step, set, face}} or {ok false, why, modified}. threadEditEnd shows the
    // body as it is again (Done and Cancel; Done's own change is made from the design's body).
    Q_INVOKABLE QVariantMap threadEditBegin(int body, int face);
    Q_INVOKABLE void threadEditEnd(bool keep = false);
    // The engine's exact faces and edges, those it has no name for named from points on them (exactShapeOf's).
    bool exactShapeNamed(int body, omamake::ExactShape &shape) const;
    static QVariantMap exactShapeMap(const omamake::ExactShape &shape);
    // Tests: each point's distance (mm) from one face's true surface; empty when the engine can't say.
    Q_INVOKABLE QVariantList faceDistances(int body, int face, const QVariantList &points) const;
    Q_INVOKABLE int faceRule() const { return m_faceRule; }
    // The body's surface area from its drawn triangles (mm2): the parity check's volume tolerance, area x 0.001 mm.
    Q_INVOKABLE double surfaceAreaOf(int body) const;
    Q_INVOKABLE double volumeOf(int body) const { return m_bodies.count(body) ? m_engine->volume(omamake::BodyId(body)) : 0; }

    // Shapes that show parts of the model (hover or selection): faces as copies of their
    // triangles, edges as thin tubes, points as small balls. parts: [{kind, index}, ...].
    // With perMm (perspective views, body parts) thickness is perMm × the part's own distance from
    // eye, so a highlight close to the camera stays thin however far away the pivot is.
    Q_INVOKABLE void fillParts(MeshGeometry *target, const QVariantList &parts, float edgeRadius,
                               QVector3D eye = {}, float perMm = 0, bool lean = false) const;

    // The plane a sketch on this face sits on (engine coordinates):
    // {flat, origin, normal, xAxis, yAxis, center}. flat is false for a curved face.
    // The normal points out of the body. The sketch's own Y axis is "up" (world Z, or
    // world Y on a face that lies flat), and the origin is the world origin dropped onto
    // the plane, as in Fusion, so sketches on parallel faces line up.
    Q_INVOKABLE QVariantMap facePlane(int face) const;

    // EXTRUDE (owner, 2026-11-02). `spec` is a map:
    //   areas: [{kind:"sketch", sketch, profile} or {kind:"face", face}]   (all on one plane)
    //   mode: "one" | "symmetric" | "two";  d1, d2: distances in mm (d2 only for "two");
    //   perArea: [mm per area for side 1] (optional; the per-area distance toggle);
    //   op1, op2: "auto" | "join" | "cut" | "new" | "component" (side 1, side 2);
    //   skip1, skip2: body numbers whose cutting is switched off; wholeLength: symmetric distance is the whole length.
    // extrudePlan says what each side would do and which bodies it touches or cuts; extrude does it as ONE history item.
    Q_INVOKABLE QVariantMap extrudePlan(const QVariantMap &spec);
    Q_INVOKABLE QVariantMap extrude(const QVariantMap &spec);
    // The same off the main thread; the answer comes as extrudeFinished. False and why if it can't start.
    Q_INVOKABLE QVariantMap extrudeInBackground(const QVariantMap &spec);
    // Where the arrows and per-area boxes sit: {ok, normal, anchors: [point per area]} (each area's middle on its plane).
    Q_INVOKABLE QVariantMap extrudeFrame(const QVariantMap &spec);
    // GB-098 Revolve: for the tool's arrows and readouts: the axis's ends, the outer radius, the angle and the arc
    // along the outer curve it comes to, or {ok: false, why}.
    Q_INVOKABLE QVariantMap revolveFrame(const QVariantMap &spec);
    // Revolve's own axis pick (owner, 2026-11-19): a line by itself in the profile's sketch, or else the origin axis
    // the profile is drawn against; {axis, why}, or no axis when there's none, or more than one, to choose.
    Q_INVOKABLE QVariantMap revolveAutoAxis(const QVariantMap &spec);

    // CONSTRUCTION PLANES (owner, 2026-11-19: every plane tool in Fusion's Construct menu, plus the older Plane
    // Tangent to Face at Point). A plane is placed once, from what was picked, and kept as it came out (as a
    // sketch keeps its plane). spec:
    //   method: "offset" | "angle" | "tangent" | "midplane" | "perpendicular" | "two_edges" | "three_points"
    //           | "tangent_at_point" | "along_path"
    //   refs: what was picked, in the method's order (constructionplanes.cpp says which), each one of
    //     {kind: "origin_plane", name: "XY"|"XZ"|"YZ"}, {kind: "cplane", id}, {kind: "face", face, at: [x,y,z]},
    //     {kind: "axis", name: "X"|"Y"|"Z"}, {kind: "edge", edge}, {kind: "sketch_line" | "sketch_arc" | "sketch_curve",
    //     sketch, index}, {kind: "origin_point"}, {kind: "point", point}, {kind: "sketch_point", sketch, index}
    //   distance, offset (mm), angle (degrees), extent ("distance" | "object"; Along Path: "proportional" |
    //   "absolute" | "object"), proportion (0-1), direction ("u" | "v"), resize ("default" | "extended").
    // planeFrame: where it would go, {ok, why, origin, normal, xAxis, yAxis, half (half its width, mm), corners,
    //   needs (what to pick next)}; addConstructionPlane makes it, ONE history step; {ok, id, name} or {ok: false, why}.
    Q_INVOKABLE QVariantMap planeFrame(const QVariantMap &spec) const;
    Q_INVOKABLE QVariantMap addConstructionPlane(const QVariantMap &spec);
    // The planes shown now: [{id, key, name, origin, normal, xAxis, yAxis, half, corners}] (for drawing and picking).
    Q_INVOKABLE QVariantList constructionPlanes() const;
    // A plane as a sketch's plane (Create Sketch on it), or {} if it's gone.
    Q_INVOKABLE QVariantMap constructionPlane(int id) const;
    Q_INVOKABLE void fillExtrudePreview(MeshGeometry *target, MeshGeometry *wire, const QVariantMap &spec, int side);
    Q_INVOKABLE void fillExtrudeCutaway(MeshGeometry *target, const QVariantMap &spec, int side);
    // Extrude's cut region for the body's shader (GB-084 correction): the volume the cutting sides
    // (`cutting`: [side 0 cuts, side 1 cuts]) take, as the profile's plane (the body's own coordinates, engine mm, Z up), each
    // side's start, end and taper, and the profile's signed distance over the plane put in `mask`.
    // {on: false} when nothing cuts or the spec can't be read.
    Q_INVOKABLE QVariantMap extrudeRegion(const QVariantMap &spec, RegionMask *mask, const QVariantList &cutting);
    // Extrude's Cut preview as the bodies will be (GB-084 second correction): on a worker, each body the cut
    // reaches minus the extrude, plus the other shown bodies the extrude's box meets, as they are, into faces /
    // edges (newest asked only). Then extrudeCutResultReady with the spec it was made for (an empty spec clears).
    Q_INVOKABLE void fillExtrudeCutResult(MeshGeometry *faces, MeshGeometry *edges, const QVariantMap &spec);
    // Model Chamfer (owner, 2026-11-08: everything Fusion's has, and where Fusion gives up it does its best).
    // spec: {corner: "chamfer" | "miter" | "blend",
    //        sets: [{type: "equal" | "two" | "angle", d1, d2 (mm), angle (degrees, from d1's face), flip, chain,
    //                edges: [edgeRef], faces: [faceRef], features: [{step, summary, edges: [edgeRef]}]}]}
    // A ref names a part by its body and its number in that body, with where it was (`at`, mm) so an
    // edge is found again even if the numbering moved. chamfer does it as ONE history item.
    Q_INVOKABLE QVariantMap chamfer(const QVariantMap &spec);
    // The same off the main thread; the answer comes as chamferFinished.
    Q_INVOKABLE QVariantMap chamferInBackground(const QVariantMap &spec);
    // Delete Edge (owner, 2026-12-11; an OmaMake extra): the picked edges ([edgeRef]) deleted, the faces either side of
    // each joined into one surface (engine.h deleteEdges). One history item per call; back-to-back ones show as ONE
    // Timeline marker (HistoryTimeline.qml), and Ctrl+Z takes back the last call only. {ok, note} or {ok: false, why}.
    Q_INVOKABLE QVariantMap deleteEdges(const QVariantList &edges);
    // A picked part (the model's mesh numbering) as a ref; {} when it isn't a body's.
    Q_INVOKABLE QVariantMap edgeRef(int edge) const;
    Q_INVOKABLE QVariantMap faceRef(int face) const;
    // A corner (point) as Chamfer / Fillet keep it (GB-053): {body, point (its number in the body), at}.
    Q_INVOKABLE QVariantMap pointRef(int point) const;
    // The edges a spec would chamfer, in the model's mesh numbering (for drawing them picked), per set: [[edge...]...].
    Q_INVOKABLE QVariantList chamferPicked(const QVariantMap &spec) const;
    // Where each set's bevel sits, for its boxes and arrow: per set {ok, edge:[x,y,z], end1:[...], end2:[...]} (mm).
    Q_INVOKABLE QVariantList chamferFrame(const QVariantMap &spec) const;
    // A Timeline step's edges, as Fusion's Features selection takes them (the edges its faces made): [edgeRef].
    Q_INVOKABLE QVariantList featureEdgeRefs(int step) const;
    // The newest Timeline step (an extrude or a chamfer) that made this face (or edge): {ok, step, summary, edges}.
    Q_INVOKABLE QVariantMap featureAt(const QString &kind, int index) const;
    // The model as the chamfer would leave it, worked out off the main thread on an engine of its own;
    // drawn into faces/edges when ready (chamferPreviewReady). Each call drops any older one still running.
    Q_INVOKABLE void chamferPreview(const QVariantMap &spec, MeshGeometry *faces, MeshGeometry *edges);
    // The preview's faces in pieces (owner, 2026-11-25: the graphics card took the whole 25 MB in one frame, 110-130 ms):
    // two sets of kPreviewPieces MeshGeometry, Main.qml's. A big preview is put into the set not shown
    // (previewPiecesReady), Main.qml lets the card take in one piece a frame, then shows that set and says so
    // (previewPiecesShown), and only then is the preview announced (chamferPreviewReady). previewSingle: the one
    // model (chamferFaces) holds the preview instead (the instant one, a small one).
    static constexpr int kPreviewPieces = 16;
    Q_INVOKABLE void setPreviewPieces(const QVariantList &geometries);
    Q_INVOKABLE void previewPiecesShown(int set);
    // The preview put away (Chamfer closed, or nothing to preview): one still running is dropped, and picks
    // are drawn on the model as it is again.
    Q_INVOKABLE void dropChamferPreview();
    Q_INVOKABLE void stopChamferPreview();   // the running one stopped, what's shown kept
    // Thread (owner, 2026-11-20): a body's round face (its own number) as a thread sees it: {ok, internal (a hole),
    // diameter, length (mm), openStart, openEnd, why}.
    Q_INVOKABLE QVariantMap threadSite(int body, int face, bool fromEnd = false) const;
    // The Timeline's marker part way across an Extrude, Chamfer or Fillet step (GB-057, owner pt159u: "dragging
    // back and forth will live show us the fillet or chamfer being applied in real time"; GB-058, pt160u: "it means
    // to basically represent the actual object in real time, in real space"): the design is as it was before the
    // step (the newest `actions` actions taken back), and the step is shown as real solids part way: a Chamfer /
    // Fillet with all its sizes times the fraction, an Extrude grown to that fraction of its length (capped).
    // rewindFramesBegin starts working out its frames (1/N .. N/N) off the main thread, on an engine of its own,
    // nearest the marker first; false when the step is none of those (the plane split stands in). rewindFramesShow
    // draws the ready frame nearest `fraction` (never past it from the one drawn) into faces/edges and returns its
    // number (0: none; the design as it is shows). A frame coming in says rewindFrameReady. rewindFramesState
    // (probes): {key, total, ready, shown, volumes: [mm^3 per frame, 0 not ready]}.
    Q_INVOKABLE bool rewindFramesBegin(int actions);
    Q_INVOKABLE int rewindFramesShow(double fraction, MeshGeometry *faces, MeshGeometry *edges);
    Q_INVOKABLE QVariantMap rewindFramesState() const;
    // Memory stop, carried on (memoryspill.cpp): the popup's numbers {ownMb, limitMb, keptMb, keptSolids} (prepare:
    // what's kept for later written to disk first, so keptMb is real); OK moves it to disk; Cancel drops the files.
    Q_INVOKABLE QVariantMap memoryReport(bool prepare);
    Q_INVOKABLE QVariantMap testMemory() const;   // test only: memory now (MB) and each body's drawn mesh
    Q_INVOKABLE QVariantMap moveKeptToDisk();
    Q_INVOKABLE void dropPrepared();
    void logMemory(const QString &why) const;   // what OmaMake holds, to the log
    static void clearDiskFolders();             // at start and close: this window's, and those of windows gone
    // Find in Window (Fusion's name; owner, 2026-10-30): how to bring a Browser row's things
    // (`key`: a body, sketch, component, folder or origin part) back into full view. `from` is
    // the way the camera looks from now (scene coordinates, pivot → camera), `halfAngle` the
    // view's narrower half-angle in degrees. Returns {center, radius, direction, distance} in
    // scene coordinates, `turned` when the view must turn because shown bodies hide it from
    // here, `inside` when it's wholly inside a body (then it only zooms), and `found` false
    // for a key with nothing to show.
    Q_INVOKABLE QVariantMap findInWindow(const QString &key, QVector3D from, double halfAngle) const;

    // The Browser's tree (Fusion's names): the root component, then nested components.
    // Every component can hold Origin, Bodies, Sketches and further components: Fusion's
    // "hybrid design", always on here. Each node: {key, kind, name, id?, children: [...]};
    // kind is "component", "folder", "origin", "plane", "axis", "point", "body" or "sketch".
    QVariantMap browser() const;
    QVariantMap visibleKeys() const;
    // Would opening this sketch (or, with 0, finishing the open one) take things out of sight?
    Q_INVOKABLE bool rewinds(int sketch) const;

    // Show/hide (the eye on each Browser row), by node key. Every node in browser() also
    // carries shown (its own eye) and visible (shown, and every row above it shown too:
    // hiding a component or folder hides all inside it). Each change is an action in the
    // history. The top row (the design itself) is always shown. Origins start hidden, as in Fusion.
    Q_INVOKABLE void setShown(const QString &key, bool shown);

    // New sketches and components go into the active component (Fusion's radio button).
    int activeComponent() const { return m_active; }
    void setActiveComponent(int id);

    // Fusion's New Component: an empty component inside the active one, which it then
    // activates, so the next one nests inside it. Returns its id.
    // An empty component inside `parent` (-1: the active one); `makeActive`: it becomes the active one (New Component
    // from the search asks for the parent and leaves the active one as it was; owner, 2026-11-19).
    Q_INVOKABLE int newComponent(int parent = -1, bool makeActive = true);
    // Drag in the Browser (owner, 2026-11-19): a body ("b<id>"), sketch ("s<id>"), construction plane ("p<id>") or a
    // whole component ("c<id>") into component `to` (0: the design). One Timeline step; "" when done, else why not.
    Q_INVOKABLE QString moveInto(const QString &key, int to);
    Q_INVOKABLE QString moveWhy(const QString &key, int to) const;
    // Is component `id` the active one or inside it? (What operations may change; the rest is faded.)
    Q_INVOKABLE bool inActive(int component) const;
    Q_INVOKABLE QString componentNameOf(int id) const { return componentName(id); }
    Q_INVOKABLE bool bodyInActive(int body) const;
    // Is component `id` the active one or one it sits inside (the Browser leaves those rows as they are)?
    Q_INVOKABLE bool holdsActive(int id) const;
    Q_INVOKABLE bool sketchInActive(int sketch) const;
    // Browser edits (owner, 2026-11-19, GB-106; browseredits.cpp). Keys as the Browser's: "c<id>" a component (not
    // the design), "b<id>" a body, "s<id>" a sketch, "p<id>" a construction plane.
    //   rename: Fusion's rename (not a Timeline item; Ctrl+Z takes it back);
    //   removeItem: the Browser's X, "Delete from here on": gone from the marker on, one Timeline step (an X);
    //   obliterate: the flame: the steps that made it taken out of the history, everything after made again;
    //   deleteStep: the Timeline's X: that one item taken out, everything after made again.
    // Each "" / {ok} when done, else why not.
    Q_INVOKABLE QString renameWhy(const QString &key, const QString &name) const;
    Q_INVOKABLE QString renameItem(const QString &key, const QString &name);
    Q_INVOKABLE QString nameOf(const QString &key) const;
    Q_INVOKABLE QString kindWord(const QString &key) const;     // "body", "sketch", "construction plane", "component"
    Q_INVOKABLE QString removeWhy(const QString &key) const;
    Q_INVOKABLE QVariantMap removeItem(const QString &key);
    Q_INVOKABLE QVariantMap obliterate(const QString &key);
    Q_INVOKABLE QVariantMap deleteStep(int step);
    Q_INVOKABLE QVariantList makingSteps(const QString &key) const;   // what the flame takes out (history indexes)

    // Sketches. Starting one is an action, and so is finishing it: undoing the finish
    // goes back into the sketch, undoing the start takes the sketch away. plane is
    // Sketch.qml's {origin, normal, xAxis, yAxis, label}. Returns the new sketch's id.
    Q_INVOKABLE int addSketch(const QVariantMap &plane);
    Q_INVOKABLE void finishSketch(int id);
    // Fusion's Edit Sketch: back into a finished sketch (double-click it in the Timeline or
    // the Browser). An action, so Ctrl+Z leaves the sketch again; what's done inside joins
    // that sketch's own history.
    Q_INVOKABLE void editSketch(int id);
    Q_INVOKABLE QVariantMap sketchPlane(int id) const;

    // What's drawn in a sketch, in its own flat coordinates (u, v in mm):
    // {points: [{id, u, v, fixed, full}], lines: [{id, a, b, full}],
    //  constraints: [{id, type, first, second, u, v}]}. fixed: held by Fix; full: fully
    // constrained (can't move any more).
    Q_INVOKABLE QVariantMap sketchGeometry(int sketch) const;
    // Tests: a sketch's points as the background walk knows them at history length `count` (empty: not known yet),
    // and as they are drawn now (a glide or a past state on show) — {id: [u, v]}.
    Q_INVOKABLE QVariantMap walkedSketchPoints(int sketch, int count) const;
    Q_INVOKABLE QVariantMap shownSketchPoints(int sketch) const;

    // Fusion's Line: one straight line, an action in the sketch's own history. from and to
    // are {point: id} (to join a line already there) or {u, v} for a new point. Returns
    // {line, from, to} (the point ids used), or {} if the two ends are the same point.
    // from / to: {point: id}, or {u, v} for a new point (typed as maps so QML's objects arrive
    // converted on every Qt version); a new point may carry what it was
    // snapped onto (owner, 2026-10-30), held there by a constraint made with the line:
    // on: "origin" (Coincident with the Origin), "midpoint" with line: id (Midpoint), or "line"
    // with line: id (on that line or axis, free to slide along it).
    // hold: "horizontal" / "vertical" when the line was snapped level / upright, else "".
    // construction: the line is a construction line (Toggle Construction).
    Q_INVOKABLE QVariantMap addSketchLine(int sketch, const QVariantMap &from, const QVariantMap &to,
                                          const QString &hold = QString(), bool construction = false);

    // Fusion's 2-Point Rectangle: four lines square to the sketch's axes between two
    // opposite corners ({point: id} or {u, v}), held as a rectangle by Perpendicular and
    // Parallel only, so it can be turned (owner, 2026-10-30). One action. Returns {lines: [4 ids]}, or {} if it's flat.
    Q_INVOKABLE QVariantMap addSketchRectangle(int sketch, const QVariantMap &corner, const QVariantMap &opposite,
                                               bool construction = false);

    // Any drawing or modifying tool's work in one go (owner, 2026-10-30: all of Fusion's sketch
    // tools; the tools work their shapes out in QML, this makes them). spec:
    //   points:  [point id | {u, v, on?, line?, arc?, helper?}]   (a new point holds what it snapped to)
    //   lines:   [[i, j, helper?]]   indexes into points
    //   arcs:    [[c, a, b, helper?]] centre, ends (counter-clockwise a → b); a circle is [c, rim, rim]
    //   curves:  [{type, points: [indexes], value?, text?}]   (SketchGeometry::Curve)
    //   constraints: [{type, first, second, third, value?, unit?, u?, v?}]  each id is a number (an
    //                existing point / line / arc / reference) or "p<i>" / "l<i>" / "a<i>" / "k<i>" /
    //                "c<i>" (this spec's own; "c0" lets a follower name its leader as `third`)
    //   rewire:  [{line | arc: id, end: "a" | "b" | "c", to: point}]   ends moved onto other points
    //   move:    [{point, u, v}]     points put somewhere else
    //   remove:  {points, lines, arcs, curves, constraints}   (a point only if nothing uses it now;
    //            constraints on anything gone go with it)
    //   helpers: [point]             points to hide (a chamfer's lost corner)
    //   values:  [{constraint, value}]   dimensions changed (Sketch Scale)
    //   steady:  [point]             what should stay put if anything has to move
    //   summary: the history's name ("Drew a Center Diameter Circle")
    //   construction: what it draws is construction (the Construction switch, X while drawing)
    //   like:    [{made: "l<i>" | "a<i>" | "k<i>", from: id}]   a copy (Trim, Offset, Mirror…):
    //            construction exactly when its original is, whatever the switch says
    // Solves once if anything is off. One action; Ctrl+Z puts the sketch back exactly as it was.
    // Returns {points, lines, arcs, curves, constraints} (ids), or {why} if it couldn't hold.
    Q_INVOKABLE QVariantMap addSketchShape(int sketch, const QVariantMap &spec);
    // Text's outlines `height` mm tall from (0, 0) (Text's preview): [[{u, v}…]…].
    Q_INVOKABLE QVariantList sketchTextOutline(const QString &text, double height) const;
    // Text laid out in a w by h mm box (SketchGeometry::textInBox); the families installed on this computer.
    Q_INVOKABLE QVariantList sketchTextInBox(const QString &text, const QString &font, int flags, double height, double w, double h) const;
    Q_INVOKABLE QStringList fontFamilies() const;
    // Sliding a text along its path by the mouse: begin at the grab, slide with the mouse, end (one history step).
    // Test runs only (OMAMAKE_TEST_INPUT set): a real mouse event sent through the window, so a
    // drag can be tried the way the pointer does it. kind: press, move, release.
    Q_INVOKABLE void testMouse(QObject *window, const QString &kind, double x, double y, int modifiers = 0);
    Q_INVOKABLE void testKey(QObject *window, int key, const QString &text = QString(), int modifiers = 0);
    // Test only (OMAMAKE_TEST_INPUT): a probe's screenshot (an ItemGrabResult's image) saved on a worker, so
    // the PNG's compression never takes the window thread's time; testSavesPending until they're all written.
    Q_INVOKABLE void testSaveImage(const QVariant &image, const QString &path) const;
    Q_INVOKABLE int testSavesPending() const;
    // Test only (GB-088): the Cut results and red previews put on screen since the last clear, each part's time.
    Q_INVOKABLE QVariantList testExtrudeLog(bool clear = false);
    Q_INVOKABLE void testHeld(int modifiers);
    Q_INVOKABLE bool beginSketchTextSlide(int sketch, int curve, double u, double v);
    Q_INVOKABLE bool slideSketchText(int sketch, int curve, double u, double v);
    Q_INVOKABLE bool endSketchTextSlide(int sketch);
    // Text laid along the parts in `codes` (kind * 1000000 + id): {shapes: [[{u, v}]], frame: [{u, v}]}.
    Q_INVOKABLE QVariantMap sketchTextOnPath(int sketch, const QString &text, const QString &font, int flags, double height,
                                             const QVariantList &codes) const;
    // Change a text's words, font, flags or height (props: text, font, flags, height); one undoable step.
    Q_INVOKABLE QString editSketchText(int sketch, int curve, const QVariantMap &props);
    Q_INVOKABLE void closeTextEdit();
    void recordTextEdit(int sketch, int curve, const QJsonObject &was, const QString &first, const QString &merged);   // the text panel left this text: its next edit is a new history item

    // A constraint between two lines ("parallel", "perpendicular" or "equal"): first stays where it
    // can and second turns to meet it (or the first turns, when the second is held), then the whole sketch is solved again. An action.
    // Returns "" when done, or why not, in plain words.
    // The others (SketchGeometry's types; what each takes is SketchGeometry::kinds): "horizontal"
    // / "vertical" (a line), "horizontalpoints" / "verticalpoints", "coincident" (two points),
    // "pointonline", "midpoint" (a point, a line), "collinear" (two lines), "symmetry" (two
    // points and the line between), "symmetrylines" (two lines and the line between). The first
    // picked stays put where it can (keep: which of first / second was picked first, 0 or 1);
    // as few points move as possible.
    Q_INVOKABLE QString addSketchConstraint(int sketch, const QString &type, int first, int second, int third = 0,
                                            int keep = 0);

    // Dragging points of a sketch: begin, then drag as the mouse moves (moves = [{id, u, v}],
    // where those points should go; the rest follows as little as it must), then end, which
    // makes the whole drag ONE action named `summary`. drag returns false when the
    // constraints can't let them go there (nothing moves).
    Q_INVOKABLE void beginSketchDrag(int sketch);
    Q_INVOKABLE bool dragSketch(int sketch, const QVariantList &moves);
    // During a drag: a circle or arc grabbed by its edge takes `radius` (mm); false when its
    // size is held (then the edge carries it instead, SketchTools.dragMove).
    Q_INVOKABLE bool dragSketchSize(int sketch, int arc, double radius);
    // `hold`: where the drag snapped, to hold it there (owner, 2026-10-30: drags snap like
    // drawing): {point: the dragged point, on: "point" | "origin" | "midpoint" | "line",
    // target: the point or line snapped to}. Its Coincident / Midpoint goes in the same step;
    // dropped (the move stays) when it already holds that way or can't hold.
    // Returns the constraint's name ("Coincident", "Midpoint"), or "" if none was made.
    Q_INVOKABLE QString endSketchDrag(int sketch, const QString &summary, const QVariantMap &hold = {});

    // Fusion's Fix/UnFix on these points: if every one is already fixed they're all let go,
    // otherwise the ones not fixed yet are held where they are. An action. Returns what
    // was done ("Fixed Point3"), or "" if nothing.
    Q_INVOKABLE QString fixSketchPoints(int sketch, const QVariantList &pointIds);

    // Takes these constraints (ids, dimensions too) off a sketch, leaving its points and lines
    // where they are (owner, 2026-10-30: change a design without redrawing it). One action
    // named `summary`; Ctrl+Z puts them all back. Returns how many went.
    Q_INVOKABLE int deleteSketchConstraints(int sketch, const QVariantList &ids, const QString &summary);

    // Fusion's Normal/Construction on these parts ({kind: "sketch_line" | "sketch_arc" |
    // "sketch_curve", index}): all become construction if any wasn't, else all normal again.
    // One action; Ctrl+Z puts them back. Returns what was done ("Made Line3 construction"), or
    // "" if none of them can be (points, the axes).
    Q_INVOKABLE QString toggleSketchConstruction(int sketch, const QVariantList &parts);

    // Fusion's Sketch Dimension. type "length" (line first), "distance" (points first and
    // second), "pointline" (point first, line second) or "lineline" (two parallel lines: the
    // gap between them), "angle" (two lines; otherSide: the angle with the second line taken
    // end to start, the corner's other side). value in mm (radians for an angle); unit is what it was
    // typed in ("in", "ft", "mm", "cm", "m"), kept as the dimension's main unit; label is
    // the value as shown ("2.000 in"), for the history and messages. Moves as few points as
    // it can. An action. Returns "" when done, or why not.
    Q_INVOKABLE QString addSketchDimension(int sketch, const QString &type, int first, int second,
                                           double value, const QString &unit, const QString &label,
                                           bool otherSide = false, const QString &expr = QString());
    // Where a dimension's value shows, dragged by hand: (u, v) mm from the middle of what it
    // measures. Kept with the dimension and saved; not a history step (owner, 2026-10-30).
    Q_INVOKABLE void placeDimensionLabel(int sketch, int constraint, double u, double v, bool placed = true);
    // Pins values where the sketch first shows them, all at once: [{id, u, v}] (owner, 2026-11-13: a value stays
    // where it first showed at any zoom until dragged, and Export DXF draws it exactly there).
    Q_INVOKABLE void pinDimensionLabels(int sketch, const QVariantList &pins);
    void pinUnplacedLabels(int sketch, bool flip);
    // A new value for a dimension already there (constraint id). An action.
    Q_INVOKABLE QString setSketchDimension(int sketch, int constraint, double value,
                                           const QString &unit, const QString &label,
                                           const QString &expr = QString(), bool exprFlip = false);
    // Parameters (owner, 2026-11-02, t91u). Rows are {id, name, unit, expr, comment}; unit is one of
    // in, ft, mm, cm, m, deg, rad, none. parameters(): what is saved, with each one's value shown.
    Q_INVOKABLE QVariantList parameters() const;
    // Checks a draft list as typed (nothing is changed): one map per row, in order:
    // {id, nameError, exprError, exprAt, shown, ok}.
    // Parameters to / from a spreadsheet file: .ods (default) or .csv (Fusion 360's columns); import also reads .xlsx.
    // exportParameters gives "" or why not; importParameters gives {error, rows:[{name,unit,expr,comment}], skipped:[text]}.
    Q_INVOKABLE QString exportParameters(const QString &path, const QVariantList &rows) const;
    Q_INVOKABLE QVariantMap importParameters(const QString &path) const;
    Q_INVOKABLE QVariantList checkParameters(const QVariantList &rows) const;
    // Makes the draft list the parameters (renames carry into dimensions; a dimension that follows a
    // formula follows the new values). One action. Returns "" or why not (nothing changed).
    Q_INVOKABLE QString applyParameters(const QVariantList &rows);
    Q_INVOKABLE void beginParameterSession();   // the Parameters window opened: its edits are one history item
    Q_INVOKABLE void endParameterSession();     // ... and it closed
    // A formula typed in a dimension's box: kind "length" or "angle". {ok, error, value (mm / rad),
    // unit, names}.
    Q_INVOKABLE QVariantMap evaluateExpression(const QString &text, const QString &kind) const;
    // `text` with the parameter name `from` written as `to` (whole names only).
    Q_INVOKABLE QString renameInExpression(const QString &text, const QString &from, const QString &to) const;
    // Why a name can't be used ("" if it can). Used for the live check beside the Name cell.
    Q_INVOKABLE QString parameterNameProblem(const QString &name) const;
    // What a dimension of that kind would read now: {value (mm), a, b} (engine coordinates of
    // the two places it spans), or {} if those parts can't be dimensioned.
    Q_INVOKABLE QVariantMap sketchMeasure(int sketch, const QString &type, int first, int second,
                                          bool otherSide = false) const;
    // Every dimension in a sketch: [{id, type, value, unit, a, b}].
    Q_INVOKABLE QVariantList sketchDimensions(int sketch) const;
    Q_INVOKABLE bool dimensionIsDriven(int sketch, const QString &type, int first, int second, bool otherSide = false) const;
    // The sketch's profiles and gaps (profiles.h), from its normal lines, arcs and curves:
    // {profiles: [{outer: [{u, v}], holes: [[{u, v}]], area}], gaps: [{a, b: {u, v, at},
    // size}]} (u, v on the sketch in mm; at: the point in the model, for the screen).
    Q_INVOKABLE QVariantMap sketchProfiles(int sketch, double gapMax = 1.0) const;

    // The open sketch's point or line under a ray (engine coordinates):
    // {kind: "sketch_point" | "sketch_line" | "", sketch, index, depth}. Points win over lines.
    Q_INVOKABLE void setSketchShows(bool points, bool projected);
    // `allow`: which kinds of sketch part count, as the bits of sketchPartClass (1 lines, 2 points,
    // 4 construction, 8 projected). All of them unless the Selectable menu switched some off.
    Q_INVOKABLE QVariantList sketchOutlines(int sketch, int allow = 15) const;
    // The model's edges and corner points as screen-testable paths, for a box drag while Project
    // runs: [{kind: "edge" | "point", index, paths: [[QVector3D...]]}], edges and/or points.
    Q_INVOKABLE QVariantList bodyOutlines(bool edges, bool points) const;
    // Each face of the model by the lines round its edge (where its triangles stop), for a box drag.
    Q_INVOKABLE QVariantList faceOutlines() const;
    // Which of these points (in space) the camera cannot see because the model stands in the way:
    // one true (hidden) or false per point. `eye` is the camera's place, or, when `ortho`, the
    // direction it looks (then every ray runs parallel). Points ON the surface count as seen. A box
    // drag takes only what is seen unless Select Through is on (owner, 2026-11-02).
    Q_INVOKABLE QVariantList hiddenFrom(const QVariantList &points, QVector3D eye, bool ortho) const;
    Q_INVOKABLE QVariantList facesOnRays(const QVariantList &origins, const QVariantList &directions, bool through) const;
    // Up to `most` points spread over a face (the middles of its triangles), to test it for being seen.
    Q_INVOKABLE QVariantList faceSamples(int face, int most) const;
    // The Selectable menu's kind of one sketch part: 1 a normal line, arc or curve, 2 a normal
    // point, 4 a construction line, arc or curve, 8 anything projected from the model; 0 if gone.
    Q_INVOKABLE int sketchPartClass(int sketch, const QString &kind, int index) const;
    Q_INVOKABLE QVariantMap pickSketch(int sketch, QVector3D origin, QVector3D direction,
                                       float pointReach, float edgeReach, int allow = 15) const;

    // Every line of these sketches as a thin tube, every point as a small ball: what can
    // still move into `target`, what's fully constrained into `fullTarget`.
    // Construction lines go dashed into `construction` / `constructionFull` the same way.
    // Fusion's Project: the shadow of the whole model (face -1) or one face, straight down onto
    // the sketch, as lines, arcs and circles held where the model put them.
    Q_INVOKABLE QVariantMap projectIntoSketch(int sketch, int face);
    // Project's third choice (owner, 2026-11-01): one edge ("edge", an index into the model's edges)
    // or one corner ("point") of the model, straight down onto the sketch. A straight edge is a
    // line, a round one an arc or circle, any other curve a spline through its points.
    // Another sketch, made earlier, projected with a live link: `parts` empty is the whole sketch,
    // else [{kind: "line" | "arc" | "point", index}] of it. Breaking the link is a step of its own.
    Q_INVOKABLE QVariantMap projectSketchIntoSketch(int sketch, int source, const QVariantList &parts);
    Q_INVOKABLE QVariantMap breakLink(int sketch, int link);
    // A Project run (the tool from its start to Done): the projections made in between become ONE
    // step in the history, so one Ctrl+Z (or Break Link) deals with all of them.
    Q_INVOKABLE void beginProjectRun(int sketch);
    Q_INVOKABLE QVariantMap endProjectRun(int sketch, int items);
    Q_INVOKABLE QVariantMap foldProjectRun(int sketch, int items);
    Q_INVOKABLE void undoProjectRun();
    // The sketches before this one, which can be projected into it (the rest are its future).
    Q_INVOKABLE QVariantList earlierSketches(int sketch) const;
    Q_INVOKABLE QVariantMap projectPartIntoSketch(int sketch, const QString &kind, int index);
    Q_INVOKABLE QVariantList projectPartsIntoSketch(int sketch, const QVariantList &parts);
    Q_INVOKABLE int currentBody() const;
    // The body a picked face, edge or corner belongs to (0: none).
    Q_INVOKABLE int bodyOfPart(const QString &kind, int index) const;
    // Which bodies are drawn and pickable (the Browser's eyes): their numbers. Not told yet: all.
    Q_INVOKABLE void showBodies(const QVariantList &ids);
    Q_INVOKABLE QStringList lineageOf(const QString &key) const;
    Q_INVOKABLE QVariantList bodiesUnder(int componentId) const;
    Q_INVOKABLE QVariantList projectFacesIntoSketch(int sketch, const QVariantList &faces);
    // The face a ray hits first, edges and points ignored; -1 for none.
    Q_INVOKABLE int faceAt(QVector3D origin, QVector3D direction) const;
    Q_INVOKABLE void fillSketches(MeshGeometry *target, MeshGeometry *fullTarget, MeshGeometry *construction,
                                  MeshGeometry *constructionFull, MeshGeometry *projected, MeshGeometry *projectedDashed, const QVariantList &sketches,
                                  float radius) const;
    // Loose segments as tubes (a tool's preview): points in engine coordinates, two per segment;
    // dashed when what's drawn will be construction.
    // Every closed profile of the given sketches, filled flat on its sketch plane (the light
    // shading that shows a shape is closed). Recomputed only when sketches change.
    Q_INVOKABLE void fillProfiles(MeshGeometry *target, const QVariantList &sketches) const;
    // The profile under a ray, nearest first, among the given sketches' profiles:
    // {kind: "profile", sketch, index, u, v (the spot hit, inside it), depth}, or {kind: ""}.
    Q_INVOKABLE QVariantMap pickProfile(const QVariantList &sketches, QVector3D origin, QVector3D direction) const;
    // Which of a sketch's profiles holds the spot (u, v): its index now, or -1 (a picked
    // profile is kept by a spot inside it, as profiles are renumbered when lines change).
    Q_INVOKABLE int profileAt(int sketch, double u, double v) const;
    Q_INVOKABLE QVariantList profileOutlines(const QVariantList &sketches) const;
    // One point inside each closed profile of a sketch (the cached ones, no gap search).
    Q_INVOKABLE QVariantList profileSpots(int sketch) const;
    // The given profiles ({sketch, index}), filled (their hover and selection colours).
    Q_INVOKABLE void fillProfileParts(MeshGeometry *target, const QVariantList &parts) const;
    Q_INVOKABLE void fillSegments(MeshGeometry *target, const QVariantList &ends, float radius, bool dashed = false) const;

    // Saving (Fusion's Save / Save As), as an .omamake file: plain, indented JSON holding
    // everything — components, bodies (how each was made, and its mesh in numbers), sketches
    // with their planes, points, lines and constraints, what's hidden, and the whole
    // history — so it can be read by a person as well as opened again. The design takes the
    // file's name (instead of "(Unsaved)"). Not an action in the history. Returns "" when
    // saved, or why not.
    QString filePath() const { return m_filePath; }
    Q_INVOKABLE QString saveTo(const QString &path);
    // Save as the window does it (filejob.cpp): the design read here, as saveTo reads it; the solids not yet kept as
    // text and the file itself written on a worker, the popup up meanwhile. "" when it started (fileJobFinished
    // follows), or why not at once. Stopped: the file on disk is left as it was.
    Q_INVOKABLE QString saveInBackground(const QString &path);
    // Export STEP the same way: the bodies handed to a worker's own engine, joined and written there, into a file
    // beside the target that takes its name only when whole. "" when it started, or why not at once.
    Q_INVOKABLE QString exportInBackground(const QString &path, const QVariantList &bodies = QVariantList());
    // The popup's Stop (after its "are you sure"): the window is free again at once; the worker's file is thrown away.
    Q_INVOKABLE void stopFileJob();
    bool fileJob() const { return m_fileJob.operator bool(); }
    QString fileJobTitle() const { return m_fileJob ? m_fileJob->title : QString(); }
    QString fileJobName() const { return m_fileJob ? m_fileJob->name : QString(); }
    QString fileJobStage() const { return m_fileJob ? m_fileJob->stage : QString(); }
    int fileJobStopAfter() const { return m_fileJob ? m_fileJob->stopAfter : -1; }
    // Import a STEP, STL or OBJ: read in the background (importing, importStage), then importFinished. Holds
    // one body for now, so it says no while there is one. The file itself is kept in the design.
    Q_INVOKABLE void importFile(const QString &path);
    // Export (owner, 2026-10-31): the body as a STEP file for now. Returns "" when written, or why not.
    // Export STEP: `bodies` (their numbers) joined into one solid, each where it is now; none given: every
    // body (the whole design, as before GB-082).
    Q_INVOKABLE QString exportTo(const QString &path, const QVariantList &bodies = QVariantList());
    Q_INVOKABLE QString exportName() const;
    // Export DXF (owner, 2026-11-13): these sketches in one .dxf, each on its own layer, where they sit in the model.
    // Returns "" when written, or why not.
    Q_INVOKABLE QString exportSketchesDxf(const QString &path, const QVariantList &sketches) const;
    // Export DXF, one sketch laid flat (owner, 2026-11-13): 2D in the sketch's own plane. `way`:
    //   flip      seen from the sketch's back (the side the user picked faces the viewer);
    //   bottom    [u0, v0, u1, v1], the reference line drawn on the sketch for this export only (optional);
    //   relation  "parallel", "perpendicular" or "angle" (`angle` degrees, counter-clockwise as seen) to
    //   ref       {kind: "line", id} (any sketch line: drawn, construction or projected) or {kind: "axis", axis: "X"|"Y"|"Z"}
    //             (the origin's; only one lying in the sketch's plane counts);
    //             the line's direction then follows that line, so exporting again later gives the same sheet;
    //   dims      every dimension (driving and driven, angles too) as lines, arcs and text on layer DIMENSIONS;
    //   row       the Browser's export row it was reopened from (-1: a new export).
    // The sheet is turned so the reference line runs level along the bottom, the sketch above it. The file's
    // extents and starting view are the drawing's, so it opens showing all of it; sizes are never scaled.
    // Exact lines, arcs and circles in mm. Written, the export is listed under its sketch in the Browser
    // (kept in the design file; a double-click there exports it again). Returns "" when written, or why not.
    Q_INVOKABLE QString exportSketchDxf(const QString &path, int sketch, const QVariantMap &way);
    // The reference line as `way` makes it now ([u0, v0, u1, v1] on the sketch, or [] without one).
    Q_INVOKABLE QVariantList dxfBottomLine(int sketch, const QVariantMap &way) const;
    // The export rows that are out of date: their sketch changed after they were exported (both times are kept
    // in the design file, so moving or deleting the .dxf changes nothing).
    Q_INVOKABLE QVariantList dxfOutdated() const;
    // The DXF text for `way` (see exportSketchDxf), or "" without that sketch.
    QString sketchDxf(int sketch, const QVariantMap &way) const;
    // An export row's record: {sketch, name (the sketch's), path, way}, or {} when there's none.
    Q_INVOKABLE QVariantMap dxfExport(int row) const;
    // Fit Curved Surfaces (owner, 2026-10-30): asked for, not automatic; background, undoable. `style` is
    // the answer to the two questions Fit asks (owner, 2026-11-12; they were asked on Import Mesh):
    // "low_poly", "low_res", or "" / "detailed". It goes in the fit's step.
    Q_INVOKABLE void fitSurfaces(const QString &style = QString(), const QVariantList &bodies = {});
    bool importing() const { return m_importing; }
    bool working() const { return m_working; }
    QString workingWhat() const { return m_workingWhat; }
    bool chamferPreviewShown() const { return m_chamferPreviewShown; }
    void setChamferPreviewShown(bool on) {
        if (on != m_chamferPreviewShown) {
            m_chamferPreviewShown = on;
            emit chamferPreviewShownChanged();
        }
    }
    QString importStage() const { return m_importStage; }
    QString importName() const { return m_importName; }
    // Load (Fusion's Open; owner, 2026-10-30): reads an .omamake file back into this window, in place
    // of what's here: components, bodies (rebuilt from the history), sketches exactly as saved,
    // what's hidden, and the history (shown in the Timeline; Ctrl+Z can't take back what was
    // done before it was saved, as in Fusion). Opens with no sketch being edited. Returns "" when
    // opened, or why not (and then nothing here has changed).
    Q_INVOKABLE QString openFrom(const QString &path);
    // Nothing done in this window yet and never saved: Load can use it instead of a new window.
    Q_INVOKABLE bool untouched() const;
    // GB-089 recovery (src/document/recovery.cpp). recoveryState: the design as it is now, as an .omamake file holds
    // it (toJson), taken only when that needs no waiting: empty while an import or an extrude runs, or another worker
    // has the engine (the caller tries again shortly). recoveryRewindTo: the history length 2 Timeline items back
    // (items as the design's row shows them: a sketch is one), never before the first item; what a memory stop's
    // recovery shows. openRecovered: a recovery file opened as openFrom does, then its own file ("" when it was
    // never saved) and name put back, so Save goes where it went before (or asks, never saved).
    int recoveryRewindTo() const;
    int recoveryRows(int steps) const;   // the design row's items in the first `steps` history steps
    Q_INVOKABLE QString openRecovered(const QString &path, const QString &filePath, const QString &name);
    // Opens `path` in a new OmaMake window (Load while this one holds work).
    Q_INVOKABLE void openInNewWindow(const QString &path) const;

    // Placeholder until sketch + extrude exist: a cube sitting centred on the floor.
    void addCube(double sizeMm);
    // The cube itself, joined to the body there is (no history step).
    void buildCube(double sizeMm);

signals:
    void modelHandingChanged();
    void areasReady();
    void openMeshLanded();           // an opened file's bodies drawn (meshOpenedLater): the view homes on them
    void previewPiecesReady(int set, int count);
    void previewSingle();          // a sketch's areas worked out in the background: draw the profiles again
    void changed();
    void historyChanged();
    void structureChanged();
    void sketchesChanged();        // something drawn in a sketch was added, moved or taken away
    void parametersChanged();
    void fileChanged();
    void importChanged();
    void workingChanged();
    void fileJobChanged();
    void fileJobStageChanged();
    // kind "save" / "export"; why "" when written; stopped: by the popup's Stop; file: the file's name; count: bodies.
    void fileJobFinished(const QString &kind, const QString &why, bool stopped, const QString &file, int count, double seconds);
    void extrudeFinished(const QVariantMap &result);
    void editChanged();
    void editFinished(const QVariantMap &result);   // {rebuilt, yellow, red, seconds} (or {cancelled: true})
    // fillExtrudeCutResult's drawing is in: ok false when there was nothing to cut or a cut couldn't be built
    // (the bodies are then shown as they are); cutting = [side 0 cuts, side 1 cuts]; ms the worker's time.
    void extrudeCutResultReady(bool ok, const QVariantMap &spec, const QVariantList &cutting, double ms);
    void chamferFinished(const QVariantMap &result);
    void chamferPreviewReady(bool ok, const QString &note);
    void rewindFrameReady(int frame);
    void chamferPreviewShownChanged();
    void importFinished(const QString &why, double seconds, int faces, int triangles);
    // `fitted`: the bodies it fitted; with `why` too, those it couldn't (each named with why).
    void fitFinished(const QString &why, double seconds, int cylinders, int cones, int spheres, int bowls, int trianglesLeft, double worstMm,
                     const QVariantList &threads = {}, int fitted = 0);

private:
    // Add an action to the history; summary is the one line a person reads.
    void record(const QJsonObject &action, const QString &summary);
    struct Named;
    QString addCurvatureConstraint(Named &named, int sketch, int first, int second, int third);
    QString addOtherConstraint(Named &named, int sketch, const QString &type, int first, int second, int third, int keep);
    void refreshMesh();
    void placeImport(omamake::BodyId body, const QString &name);
    // quiet: no structureChanged (a caller swapping many says it once after; owner, 2026-11-24: 22 shafts' Done told
    // the interface 22 times, 169 ms on the window's thread)
    void swapBody(int was, omamake::BodyId body, bool quiet = false);
    // Slivers out of a body going into the model (GeometryEngine::withoutSlivers, owner 2026-12-01: "no slivers, ever"),
    // its drawing made again if it changed. Run by addBody, swapBody and when a file's bodies are read.
    void dropSlivers(int id);

    std::unique_ptr<omamake::GeometryEngine> m_engine;
    bool m_importing = false;
    bool m_working = false;           // an extrude's solid work is running off the main thread
    QString m_workingWhat;            // what the busy card says it is doing ("Extruding", "Projecting")
    // Heavy work never runs on the window's thread (owner, 2026-11-13: "not responding" is a bug): it runs on a
    // worker while the window keeps drawing and answering, the busy card showing. Workers take turns on the engine.
    mutable std::mutex m_engineLock;
    void offUiThread(const QString &what, const std::function<void()> &work);
    std::map<MeshGeometry *, std::shared_ptr<std::atomic<int>>> m_previewTurns;
  // the newest preview asked for, per drawing
    QString m_importStage, m_importName;
    QByteArray m_stepFile;     // a design saved before body_file: the imported file, packed
    QByteArray m_bodyFile;     // the imported body's exact solid, packed, saved with the design
    struct Fitted { omamake::BodyId body; QByteArray file; omamake::BodyId fitted = 0; };   // fitted 0: the newest body
    std::vector<Fitted> m_beforeFit;   // what each Fit Curved Surfaces replaced, for undo
    omamake::BodyId m_body = 0;   // the newest body (what Fit and Import act on); every body is in m_bodies
    // Bodies being several (owner, 2026-11-02): the model is drawn and picked as ONE mesh of every
    // shown body joined end to end; these say which body each face, edge and corner came from.
    std::vector<int> m_faceBody, m_edgeBody, m_pointBody;
    // The bodies' exact edges and corners seen on a sketch plane (one face's, or all for face -1), for Project.
    // Project, exactly, from the engine (whole model: face -1; else a mesh face number): 1 done, 0 the
    // engine has no exact edges (the Lite engine: the mesh is all there is), -1 failed (why says why).
    int exactShadow(const QVariantMap &plane, int face, std::vector<std::vector<omamake::FlatPiece>> &loops, QString &why,
                    const std::vector<omamake::FlatCurve> &known = {}) const;
    void exactEdges(const QVariantMap &plane, int face, std::vector<omamake::FlatCurve> &curves,
                    std::vector<omamake::Point2> &corners) const;
    std::set<int> m_shown;
    // A body's mesh, owned jointly: whoever holds a copy (a worker joining the model for the screen) keeps it whole
    // even if the window replaces or drops the body's entry meanwhile. Reads as a plain const Mesh, never changed in
    // place (owner, 2026-11-24: the thread preview's join and packing moved off the window's thread).
    struct SharedMesh {
        std::shared_ptr<const omamake::Mesh> p;
        SharedMesh() = default;
        SharedMesh(omamake::Mesh &&m) : p(std::make_shared<const omamake::Mesh>(std::move(m))) {}
        SharedMesh(const omamake::Mesh &m) : p(std::make_shared<const omamake::Mesh>(m)) {}
        const omamake::Mesh &get() const { static const omamake::Mesh none; return p ? *p : none; }
        operator const omamake::Mesh &() const { return get(); }
    };
    mutable std::map<int, SharedMesh> m_meshCache;   // each body's own mesh, made once per change of that body
    std::shared_ptr<const omamake::Mesh> sharedBodyMesh(int id) const;   // bodyMesh, held jointly
    bool m_shownSet = false;
    int m_nextBody = 1;           // the number in the next new body's name (Body1, Body2, ...)
    // A body made by an operation: in `component`'s Bodies, named BodyN. Returns its number.
    int addBody(omamake::BodyId solid, int component, const QString &name = QString());
    // A body gone (its solid released).
    void dropBody(int id);
    struct ExtrudeSide {
        QString op = QStringLiteral("auto");
        std::vector<double> from, to;          // per area
        std::set<int> skip;
        double taper = 0;                      // degrees, positive widens (Fusion's way round)
        QString resolved;                      // what auto came to
        std::vector<int> hits, touches;        // bodies it cuts into / sits against
        std::vector<int> nearby;               // joinAll: other bodies its box meets; Join checks each against the solids
    };
    struct ExtrudeJob {
        std::vector<omamake::Placement> places;
        std::vector<omamake::Profile> profiles;
        std::vector<std::pair<int, int>> faces;   // per area: (body, face number in it) for a body's face, else (0, -1)
        std::vector<ExtrudeSide> sides;
        bool fuzzy = false;   // Fuzzy profile: set only for the automatic second try (computeExtrudeTrying); see kFuzzyProfile
        // Steps made since 2026-11-21 (spec "joinAll", owner: "reliably joining together objects that the sketch is
        // literally on the same plane ... functionally no distance between the two bodies"): Auto also sees a body
        // the extrude's sides lie against (a shaft in its hole), and Join makes the new solid and every body it
        // touches one body. Older steps keep their own way, so an opened file rebuilds as it was made.
        bool joinAll = false;
        // GB-098 Revolve: the same job, its areas turned about an axis instead of pushed straight (extrudeArea). The
        // sides' from/to are then degrees, not mm; everything else (areas, Auto, cut, join, new body, checks,
        // history) is Extrude's own path.
        bool revolve = false;
        double axisPoint[3] = {0, 0, 0}, axisDir[3] = {0, 0, 1};   // unit, in the profile's plane; profile at r > 0
        double outer = 0;                                          // mm: the profile's farthest point from the axis
        double start = 0;                                          // degrees: the whole turn moved round the axis by this (GB-098)
        double inner = 0;                                          // mm: the profile's nearest point to the axis (0: against it)
    };
    // Extrude's Cut result (fillExtrudeCutResult): the newest ask, waiting for the one worker.
    struct CutAsk {
        int turn = 0;
        QPointer<MeshGeometry> faces, edges;
        QVariantMap spec;
        std::shared_ptr<ExtrudeJob> job;
        std::set<int> shown;
        std::map<int, omamake::Mesh> meshes;   // the shown bodies the extrude's box meets, as drawn now
        double askedAt = 0, copyMs = 0;        // when asked (ms since the epoch) and the window thread's part (probes)
        // GB-088: per side, its solid from the kept prism (start moved back a hair, so it never lies in the face
        // it starts on); when every side that has a length has one, the result is a quick mesh boolean.
        std::map<int, omamake::Mesh> tools;
        bool quick = false;
    };
    // Test only (OMAMAKE_TEST_INPUT, GB-088): one map per Cut result / red preview put on screen, with the time of
    // each part (testExtrudeLog).
    QVariantList m_testExtrudeLog;
    // GB-088: the red (or blue) preview's prism per side's shape, kept across lengths (prismKey); the bodies as
    // Manifold solids for the quick Cut result (key: their mesh's content), each worker's own.
    mutable std::mutex m_prismLock;
    std::map<std::uint64_t, std::shared_ptr<const ExtrudePrism>> m_prisms;
    static std::uint64_t prismKey(const ExtrudeJob &job, int side, QVector3D &o, QVector3D &n, double &from, double &to);
    // The side's solid from a kept prism at this job's length (its start moved back by `startBack` mm), or false.
    bool prismFor(const ExtrudeJob &job, int side, double startBack, omamake::Mesh &out);
    std::mutex m_cutAskLock;
    std::shared_ptr<CutAsk> m_cutAsk;
    bool m_cutWorking = false;
    std::atomic<int> m_cutTurn{0};
    int m_cutShownTurn = 0, m_cutClearedTurn = 0;   // the window thread's: the newest result shown, the last clear
    bool readExtrude(const QVariantMap &spec, ExtrudeJob &job, QString &why) const;
    // GB-098: the sides of a Revolve (spec.kind "revolve"), after readExtrude has read its areas the same way.
    bool readRevolve(const QVariantMap &spec, ExtrudeJob &job, QString &why) const;
    void previewOffUiThread(MeshGeometry *target, MeshGeometry *wire, std::shared_ptr<const ExtrudeJob> job, int side);
    void arcCentres(const SketchGeometry &g, omamake::Profile &profile) const;
    void exactCurves(int sketch, const SketchGeometry &g, omamake::Profile &profile) const;
    // A sketch's curves and their drawn samples, looked up by spot (exactCurves): built once per change of
    // the sketch and kept, not once per area and per preview (a projected face can be 1300 curves).
    struct CurveIndex;
    mutable std::map<int, std::shared_ptr<const CurveIndex>> m_curveIndex;
    struct AreaCache {   // each sketch area as an extrude reads it (readExtrude), while the sketch is unchanged
        std::size_t stamp = 0;
        std::map<int, omamake::Profile> made;
    };
    mutable std::map<int, AreaCache> m_areaCache;
    std::shared_ptr<const CurveIndex> curveIndexOf(const SketchGeometry &g, std::size_t stamp) const;
    // How far along `normal` from `start` (the areas' middle, on their plane) a picked part lies, for
    // To Object. False and why if it can't be reached that way.
    bool extrudeReach(const QVariantMap &part, const double start[3], const double normal[3], double &mm, QString &why) const;
    // `areas`, if given, gets the area each tool was made from.
    // The side's tools, one per area (two for a tapered symmetric one). Areas that couldn't be made are
    // left out, the engine's reason for each added to `problems`.
    std::vector<omamake::BodyId> extrudeTools(const ExtrudeJob &job, int side, std::vector<std::size_t> *areas = nullptr,
                                              QStringList *problems = nullptr) const;
    // One area pushed: a body's face exactly as it is (extrudeFace), else its profile.
    omamake::BodyId extrudeArea(const ExtrudeJob &job, std::size_t area, double from, double to, double taper) const;
    void planExtrude(ExtrudeJob &job);
    struct ExtrudeResult {
        std::vector<std::pair<int, int>> swaps;                          // (body as it was, solid it is now)
        std::vector<std::pair<bool, std::vector<omamake::BodyId>>> made;  // (in a new component?, new solids)
        std::vector<std::pair<int, int>> absorbed;                       // (body, the body it was joined into): gone (joinAll)
        std::map<int, omamake::Mesh> meshes;
        QStringList notes, summary;
        QStringList trace;     // every step, for a failure's log
        bool failed = false;   // a body's operation couldn't be built, or a result wasn't sound: all put back
        bool booleanFailed = false;   // a cut, join or intersect couldn't be built (the only kind Fuzzy profile can help)
        bool fuzzyTried = false;      // made on the automatic second try, with Fuzzy profile
        double modelLoose = 0;        // with Fuzzy profile: the loosest edge (mm) of the bodies it worked on
        QString stopped;              // GB-089: "time" (the Fuzzy retry's limit) or "memory" (the memory guard); "" if not
        double stoppedAfter = 0;      // the Fuzzy retry's seconds when it was stopped
    };
    ExtrudeResult computeExtrude(const ExtrudeJob &job) const;
    // An extrude worked out exactly; if a cut, join or intersect couldn't be built that way, the whole of it
    // again with Fuzzy profile (kFuzzyProfile). Both tries go in the trace.
    ExtrudeResult computeExtrudeTrying(ExtrudeJob job) const;
    QString writeExtrudeLog(const ExtrudeResult &r, const QVariantMap &spec, const QString &said) const;
    QVariantMap applyExtrude(ExtrudeResult &&r, const QVariantMap &spec);
    // A thread's stretch about its axis (threadSpanOf; 2026-12-04): p a point on the axis at its start end, d the axis
    // (start to end), along it zLo to zHi from p, out from it rLo to rHi; r the round face's radius as it was.
    struct ThreadSpan {
        double p[3] = {0, 0, 0}, d[3] = {0, 0, 1};
        double zLo = 0, zHi = 0, rLo = 0, rHi = 0, lead = 0, r = 0, length = 0;
        bool left = false, internal = false;
        bool openStart = true, openEnd = true;   // the round face's ends at z = 0 and z = length (a shoulder: closed)
    };
    static bool threadSpanOf(const QVariantMap &set, const QVariantMap &site, ThreadSpan &t);
    // The body as it was before thread (step, set, face) was made where it is, its id now (0 and why: not to be had).
    int threadBefore(int step, int set, int face, QString &why) const;
    // The thread taken back off: (now - its stretch) + (before & its stretch); 0 and why when it can't be.
    omamake::BodyId plainAgain(omamake::BodyId now, omamake::BodyId before, const ThreadSpan &span, bool untouched,
                               std::string &why) const;
    bool threadUntouched(int step, int set, int face, int now) const;
    // A thread Fit built again (its step's "threads" record, 2026-12-06): as a Thread tool set and site, and its
    // grooves filled back to the plain wall it was cut into (0 and why when it can't be).
    static bool fitThreadSet(const QVariantMap &rec, QVariantMap &set, QVariantMap &site);
    omamake::BodyId fitPlain(omamake::BodyId now, const QVariantMap &rec, std::string &why) const;
    // Fit's threads (FitResult::threadsLater) cut into the plain body Fit made, each as a Timeline edit cuts one; the
    // fitted body, or 0 and why. `plain` is left to the caller.
    omamake::BodyId fitThreadsCut(omamake::BodyId plain, omamake::FitResult &result, std::string &why) const;
    QVariantMap fitThreadRecord(int step, int which) const;
    // On a body with a thread taken off (plainAgain), the round face it was made on (-1: none).
    int roundFaceAgain(omamake::BodyId body, const ThreadSpan &span) const;
    // Thread's change of a thread (threadEditBegin): the body shown with that thread off while the tool is open.
    struct {
        int body = 0, plain = 0;   // the design's body, and it with the thread taken off (shown in its place)
        int round = -1;            // the plain body's round face the thread is cut on again (the preview's)
        QString key;               // "body:step:set:face"
    } m_threadEdit;
    int plainFor(const QString &key) const;
    std::map<QString, int> m_plainMade;   // a thread taken off for the tool, kept for its Done (key as above)
    // Changing a thread made before (an edit set; owner, 2026-12-04): its stretch, and the body as it was before it
    // was made there (that step's body, or the plain body an earlier change of it made).
    struct ThreadEdit {
        ThreadSpan span;
        int before = 0;
        int plain = 0;   // already taken off (the tool's, m_plainMade); 0: computeChamfer takes it off
        bool untouched = false;   // the body as the thread's step left it (threadUntouched)
        QVariantMap fit;          // a thread Fit built: its record (fitPlain takes it off)
    };
    struct ChamferJob {
        std::map<int, std::vector<omamake::ChamferEdge>> perBody;   // body -> its edges, numbered in that body
        std::map<int, std::map<int, QString>> where;                // body -> edge -> how a person finds it
        std::map<int, QString> names;                               // body -> its name
        omamake::ChamferCorner corner = omamake::ChamferCorner::Chamfer;
        int lost = 0;                                               // picked parts that aren't there any more
        bool round = false;                                         // Fillet's sets (radius / chord), not Chamfer's
        bool thread = false;                                        // Thread's sets (owner, 2026-11-20): one face each
        std::map<int, std::vector<omamake::ThreadCut>> threads;     // body -> its threads, faces numbered in that body
        int faces = 0;                                              // Thread: how many holes and shafts
        std::map<int, ThreadEdit> edits;                            // Thread: body -> the thread it changes (one a step)
    };
    bool readChamfer(const QVariantMap &spec, ChamferJob &job, QString &why) const;
    int findEdge(int body, int edge, const QVariantList &at) const;
    int findPoint(int body, int point, const QVariantList &at) const;
    static QJsonObject chamferBodies(const QJsonObject &spec, const std::function<int(int)> &id);
    static void renumberRecord(QJsonObject &a, const std::function<int(int)> &id);
    struct ChamferResult {
        std::vector<std::pair<int, int>> swaps;
        std::map<int, omamake::Mesh> meshes;
        QStringList ranThrough, skipped, notes;
        int edges = 0, points = 0;
        std::map<int, int> plains;              // Thread changing a thread: body -> it with that thread taken back off
    };
    ChamferResult computeChamfer(const ChamferJob &job) const;
    QVariantMap applyChamfer(ChamferResult &&r, const QVariantMap &spec, int lost);
    int m_previewGen = 0;
    std::shared_ptr<std::atomic_bool> m_previewCancel;   // the running preview's: set when a newer one starts
    // Thread's Done made ahead (owner, 2026-11-20: "open cascade could work on building that in the background while
    // the preview is still showing"): once the exact preview is up, its worker goes on to thread the bodies for real.
    // Done with nothing changed since (the same preview, the same spec) takes that, or waits for it if it's still
    // being made; anything else makes it afresh. Cleared by every new preview.
    struct DoneAhead {
        int gen = 0;                              // the preview it was made with
        QByteArray key;                           // the spec, as JSON
        bool ready = false, failed = false;
        bool onPlain = false;                     // made on a thread's plain body shown while it's changed: not Done's
        std::map<int, std::string> solids;        // body -> its threaded solid (the engine's bytes)
        std::map<int, std::shared_ptr<const void>> shared;   // or the body itself (Lite: shareBody)
        ChamferResult result;                     // swaps / meshes keyed by body until loaded
        double seconds = 0;
        int lost = 0;                             // picked parts not there any more (as Done's own)
    };
    DoneAhead m_doneAhead;
    bool m_doneWaiting = false;                   // Done was clicked while it was being made
    QVariantMap m_doneWaitingSpec;
    void runChamfer(ChamferJob job, const QVariantMap &spec);   // Done's own work, on a worker
    void finishAhead(const QVariantMap &spec);                  // Done from what was made ahead
    // Chamfer's preview, so picks are drawn on the model as the chamfer would leave it (fillParts), not as it
    // is (owner, 2026-11-09): per chamfered body, its mesh after the chamfer, and per face of that mesh a spot
    // inside it and which way it faces (to know it as the body's face it was, trimmed back by the bevels).
    struct ChamferLook {
        omamake::Mesh mesh;
        std::vector<QVector3D> spot, facing;
        // Worked out when first needed (Document::mapLook): each of the preview's faces as the body's face it
        // is what's left of (-1: a bevel), and each of the body's edges as the preview's edges along it (none:
        // the chamfer takes it away). Body-local numbers.
        mutable bool mapped = false;
        mutable std::vector<int> faceOf;
        mutable std::vector<std::vector<int>> edgesOf;
    };
    bool m_chamferPreviewShown = false;
    void mapLook(int body, const ChamferLook &look) const;
    std::map<int, ChamferLook> m_chamferLook;
    bool m_previewExact = true;
    // The model with some bodies' meshes in place of their own (Chamfer's preview, the rewind's frames).
    // `extra`: one more mesh drawn with them (a rewind frame's own solid).
    omamake::Mesh modelWith(const std::map<int, omamake::Mesh> &instead, const omamake::Mesh *extra = nullptr) const;
    // The meshes end to end, numbered on through (any thread: reads only what it's given).
    static omamake::Mesh joinParts(const std::vector<const omamake::Mesh *> &parts);
    mutable std::uint64_t m_previewHandGen = 0;   // each thread/chamfer preview hand-over; only the newest lands
    // GB-057 / GB-058: the rewind's frames, for the step named by m_rewindKey.
    struct RewindWork {
        std::atomic<bool> stop{false};
        std::atomic<int> want{0};
    };
    struct RewindFrame {
        omamake::Mesh model;
        double volume = 0;
    };
    std::shared_ptr<RewindWork> m_rewindWork;
    QString m_rewindKey;
    int m_rewindTotal = 0;
    int m_rewindShown = 0;
    std::map<int, RewindFrame> m_rewindFrames;
    static ChamferLook lookOf(omamake::Mesh mesh);
    // The look drawn in place of the body that owns part `index` (owner: m_faceBody or m_edgeBody), and the
    // part's number in that body; null when its body isn't being previewed.
    const ChamferLook *lookFor(const std::vector<int> &owner, int index, int &local) const;
    const omamake::Mesh &bodyMesh(int id) const;
    std::map<int, std::vector<std::pair<int, int>>> m_extrudeKeep;   // per extrude: (old solid, solid it became), for undo
    int m_extrudeToken = 1;
    struct Component {
        int id = 0;
        int parent = -1;              // -1: the root component
        QString name;
        int nextSketch = 1;           // Sketch1, Sketch2… counted per component, as in Fusion
        std::vector<int> components, bodies, sketches;
    };
    struct Named {
        int component = 0;
        QString name;
        QVariantMap plane;            // sketches only
        SketchGeometry geometry;      // sketches only
        bool imported = false;        // bodies: came in from a file (the Browser's arrow; GB-106)
    };
    static QVector3D onSketch(const Named &sketch, double u, double v);
    // Each normal line, arc and curve as drawn, its group (a text's letters share one), and its exact curve (empty: as drawn).
    std::tuple<std::vector<profiles::Path>, std::vector<int>, std::vector<profiles::Exact>> profilePaths(const SketchGeometry &g) const;
    // Each sketch's profiles, worked out once per change (hovering asks on every mouse move).
    const std::vector<profiles::Profile> &profilesOf(int id, const Named &sketch) const;
    void sketchesEdited();
    bool lineHidden(const SketchGeometry &g, int a, int b) const;
    bool pointHidden(const SketchGeometry &g, int id) const;
    bool m_showPoints = true, m_showProjected = true;
    void addProfile(omamake::Mesh &out, const Named &sketch, const profiles::Profile &p, const std::vector<int> *kept = nullptr) const;
    // Kept with what the sketch was (sketchStamp), so a change of something else (a body added) keeps them,
    // and their shading's triangles once worked out.
    struct KeptProfiles {
        std::size_t stamp = 0;
        std::vector<profiles::Profile> profiles;
        std::vector<std::vector<int>> triangles;   // each profile's, empty until drawn
    };
    mutable std::map<int, KeptProfiles> m_profiles;
    // What fillSketches last put in each set of six targets (keyed by the first), so drawing the same lines again
    // does nothing (owner, 2026-11-24: 22 shafts' Done drew one unchanged sketch twice, 146k triangles, 115-185 ms
    // each on the window's thread). Only the stamp: the targets already hold the lines. Guarded, so a target made
    // again at the same address is never taken for the old one.
    struct DrawnSketches {
        std::size_t stamp = 0;
        QPointer<MeshGeometry> targets[6];
        std::size_t coming = 0;      // the stamp being made in the background (0: none)
        std::uint64_t turn = 0;      // each fill; a background one lands only if still the newest
    };
    mutable std::map<const MeshGeometry *, DrawnSketches> m_drawnSketches;
    // The sketch lines (sketch drawn, fully constrained, construction, construction fully constrained, projected,
    // projected construction) for these sketches: as drawn (shown), and what's held (null: worked out here from the
    // sketch). Reads only what it's given, so it runs on any thread.
    struct LinesFrom {
        const Named *sketch = nullptr;
        const SketchGeometry *shown = nullptr;
        const std::set<int> *held = nullptr;
    };
    static void makeSketchLines(const std::vector<LinesFrom> &from, bool showPoints, bool showProjected, float radius,
                                omamake::Mesh (&out)[6]);
    // Opening a file (owner, 2026-11-25: 36-50 ms of the opening freeze): each sketch's areas worked out in the
    // background; fillProfiles leaves a sketch out until they land (areasReady), anything else asking works them out
    // at once as before. The stamp each is coming for.
    mutable std::map<int, std::size_t> m_areasComing;
    std::uint64_t m_areasTurn = 0;
    void workOutAreasLater();
    // An opened file's bodies meshed by a worker, its turn on the engine like every other (2026-11-25, tuning for an
    // Intel N200: 80 to 160 ms on the window's thread at every open). Until they land the model draws without them;
    // anything on the window's thread that needs one meanwhile makes it itself, waiting its turn on the engine.
    void meshOpenedLater();
public:
    Q_INVOKABLE bool openMeshComing() const { return m_openMeshComing; }   // Load homes the view once they're drawn
private:
    std::atomic<int> m_openMeshTurn{0};   // read by the worker too
    bool m_openMeshComing = false;
    // The background drawing work above; waited for when the Document goes.
    mutable QThreadPool m_drawPool;
    std::vector<QPointer<MeshGeometry>> m_previewPieces;
    int m_previewShownSet = -1;          // -1: the one model
    struct PreviewWaiting {              // landed in pieces, announced once they're shown
        int gen = 0;
        std::uint64_t hand = 0;
        int set = -1;
        std::shared_ptr<std::map<int, ChamferLook>> looks;
        std::function<void()> putEdges;   // the preview's edges, put in when its faces are shown
        QString notes;
        bool any = false, exact = false;
    };
    PreviewWaiting m_previewWaiting;
    // A sketch's areas, shading and curve index worked out (on a worker) and kept, for a geometry just made.
    void keepWorkedOut(int sketch, const SketchGeometry &g, KeptProfiles &&areas, std::shared_ptr<const CurveIndex> curves);
    KeptProfiles workOutAreas(const SketchGeometry &g) const;
    // "Point3", "Line2", or the origin's own: "the Origin", "the X axis" (named after the model's
    // axis it lies along). kind: 'P' a point, 'L' a line.
    QString sketchPartName(const Named &sketch, QChar kind, int id) const;
    // A new point snapped onto the origin, a line's middle or a line (`at`'s "on"): the constraint that
    // keeps it there, its id added to `constraints`.
    void holdSnap(SketchGeometry &g, int point, const QVariant &at, const QJsonArray &created, QJsonArray &constraints);
    int sketchPoint(Named &sketch, const QVariant &at, QJsonArray &created);
    void forgetSketchLines(SketchGeometry &g, const QJsonObject &action);
    void removeSketch(int id);
    void removeComponent(int id);
    // moveInto without a record (undo, rebuilds, Timeline edits): `index` its place in the new list (-1: last);
    // `from` / `fromIndex` where it was.
    bool placeInto(const QString &key, int to, int index = -1, int *from = nullptr, int *fromIndex = nullptr);
    QString componentName(int id) const;
    QVariantMap markVisible(QVariantMap node, bool parentVisible, const std::set<QString> &future) const;
    // While a sketch from the past is open, the rows made after it (their keys): the document is
    // taken back to when that sketch was made, so they are out of sight and out of reach.
    std::set<QString> futureKeys(int sketch = -1) const;
    // Is the model made after the open sketch (so it can't be projected into it)?
    bool bodyIsFuture() const;
    // Links (see SketchGeometry::Link).
    int addBodyLink(SketchGeometry &g, const SketchGeometry &before, bool whole) const;
    bool syncLinks();
    void syncLink(const Named &target, SketchGeometry &g, SketchGeometry::Link &link, const Named &source,
                  QString &issue, QString &level) const;
    int sketchOrder(int id) const;
    static QJsonArray linksJson(const SketchGeometry &g);
    QJsonObject geometryJson(const SketchGeometry &g, const Named *s) const;
    static void readGeometry(SketchGeometry &g, const QJsonObject &o);
    QJsonObject sketchDiff(const SketchGeometry &before, const SketchGeometry &after) const;
    static void unDiff(SketchGeometry &g, const QJsonObject &d);
    void keepBefore(QJsonObject &entry) const;
    int unstepSketch(const QJsonObject &last, const std::function<SketchGeometry *(int)> &sketchOf, std::map<int, SketchGeometry> *snapshots);
    static void readLinks(SketchGeometry &g, const QJsonArray &list);
    static Component rootComponent() {
        Component root;
        root.name = QStringLiteral("(Unsaved)");   // the document's name, until it's saved
        return root;
    }
    Component *component(int id);
    const Component *component(int id) const { return const_cast<Document *>(this)->component(id); }
    QVariantMap componentNode(const Component &c) const;

    struct Parameter {
        int id = 0;
        QString name, unit = QStringLiteral("in"), expr, comment;
    };
    std::vector<Parameter> m_params;
    // When each sketch last changed, with what it held then ({drawing's fingerprint, UTC time}); see stampSketches.
    mutable std::map<int, std::pair<QByteArray, QDateTime>> m_sketchChanged;
    QHash<int, QDateTime> m_savedChanged;          // as the opened file had them
    mutable bool m_stampsFromFile = false;
    void stampSketches() const;
    QJsonArray m_dxfExports;      // Export DXF's records, [{sketch, path, way}]: the Browser's rows under each sketch
    int m_nextParameter = 1;
    bool m_paramSession = false;     // the Parameters window is open
    int m_paramItem = -1;            // its history item (index in m_actions), once it made one
    // Puts every formula-following dimension at the value its formula gives under `params`; on a
    // failure (a formula that doesn't work, or a sketch that can't hold) changes nothing and says why.
    QString followParameters(const std::vector<Parameter> &params, QJsonArray &dimsWas, QJsonArray &movedWas,
                             const std::map<QString, QString> &renames);
    std::vector<Component> m_components = {rootComponent()};
    std::map<int, Named> m_bodies, m_sketches;   // by id
    // Construction planes by id: `plane` holds origin, normal, xAxis, yAxis (QVector3D), exact (9 doubles: origin,
    // x, y at full precision), half (mm) and spec (how it was made).
    std::map<int, Named> m_planes;
    int m_nextPlane = 1;
    struct Frame3 { double o[3] = {0, 0, 0}, n[3] = {0, 0, 1}, x[3] = {1, 0, 0}, y[3] = {0, 1, 0}; };
    bool cpPlane(const QVariantMap &ref, Frame3 &f, std::vector<std::array<double, 3>> &spots, QString &why) const;
    bool cpLine(const QVariantMap &ref, double a[3], double d[3], std::vector<std::array<double, 3>> &spots, QString &why) const;
    bool cpPoint(const QVariantMap &ref, double p[3], QString &why) const;
    bool cpSurface(const QVariantMap &ref, const double near[3], omamake::GeometryEngine::SurfaceAt &s, QString &why) const;
    // A model edge as the plane tool reads it, the same in both engines (owner, 2026-12-04: one shared rule): from
    // the end nearest where it was clicked (its ref's `at`; none: the lowest end, by z, then y, then x); a closed one
    // from its point nearest the click, anticlockwise seen from its upper side.
    struct EdgeWay {
        omamake::BodyId body = 0;
        int edge = -1;
        double length = 0;
        bool flip = false;     // the engine's end is this one's start
        bool closed = false;
        double from = 0;       // closed: where along the engine's way it starts
        int sense = 1;         // closed: +1 the engine's way round, -1 against it
    };
    bool cpEdgeWay(const QVariantMap &ref, EdgeWay &w) const;
    bool cpEdgeAt(const EdgeWay &w, double along, double p[3], double t[3]) const;
    bool cpHome(const QVariantMap &line, Frame3 &f) const;
    void removePlane(int id);
    std::set<QString> m_hidden;   // keys of hidden rows (the design's own origin starts shown)
    int m_active = 0;
    std::map<int, SketchGeometry::Point> m_dragBefore;
    struct TextSlide {
        bool on = false;
        double from = 0, anchor = 0;       // where the mouse grabbed, and the anchor then
        QJsonObject was;
    } m_slide;
    QVariantMap projectPart(int sketch, const QString &kind, int index, bool notify);
    std::map<int, SketchGeometry> m_snapshots;   // sketches as they were before each "shape" action (Ctrl+Z)
    int m_nextSnapshot = 1;   // where the dragged sketch's points were
    int m_openSketch = 0;   // the sketch being edited (0: none); what's done meanwhile is its history
    int m_nextComponent = 1;
    int m_nextSketch = 1;
    QJsonArray m_actions;   // every change, in order (saved with the file)
    // Redo: what each undo took back, newest last. Each is the document as it was just before that
    // undo; the solids and meshes the undo let go of are kept here (parked) instead of released, so
    // putting it back is instant. Released when what can be redone ends (clearRedo).
    struct Redo {
        QJsonValue action;
        std::vector<Component> components;
        std::map<int, Named> bodies, sketches;
        std::set<QString> hidden;
        int active = 0, openSketch = 0, nextComponent = 1, nextBody = 1;
        std::map<int, SketchGeometry> snapshots;
        std::vector<Parameter> params;
        std::map<int, std::vector<std::pair<int, int>>> extrudeKeep;
        std::vector<Fitted> beforeFit;
        omamake::BodyId body = 0;
        QByteArray stepFile, bodyFile;
        std::vector<omamake::BodyId> parked;     // solids the undo let go of (their meshes stay cached)
        std::map<int, Named> planes;             // construction planes (set after the rest)
    };
    std::vector<Redo> m_redo;
    std::vector<Redo> m_future;     // the steps behind the Timeline's marker, the next one last
    int m_staleAt = 0;              // history length at which a step made while the marker was back sits (0: none)
    // A Timeline edit going on (beginEdit): the item's record, the history length the marker went back to
    // (`base`) and had (`end`), and for a sketch, the sketch as it was when it was opened again.
    struct EditState {
        bool on = false;
        int step = -1, base = 0, end = 0, sketch = 0;
        // GB-106: steps taken out (history indexes as they were) and/or a Remove put in at `base`: no tool is
        // reopened; `first` is the history index of the first state kept in the old Timeline (old[0]), `synthetic`
        // when that state is only the design at the marker (not a step of its own); `gone`: bodies (old ids) the
        // steps taken out made, which later steps don't bring back.
        std::set<int> drop;
        int first = -1;
        bool synthetic = false;
        QString summary;
        std::function<void()> atBase;
        std::set<int> gone;
        QString type;
        SketchGeometry sketchStart;
        std::map<int, Named> bodiesAtStart;     // the design's bodies just before the edited step
        std::vector<Redo> redoKept;             // Ctrl+Y's steps, put back if the edit changes nothing
    };
    EditState m_edit;
    bool m_replaying = false;       // finishEdit is making the later steps again (showBodies waits)
    std::set<int> m_shownWaiting;   // what the window asked to show meanwhile
    bool m_shownAsked = false;
    void finishEdit();
    void cancelEdit();
    struct Replay;                  // one later step being made again (timelineedit.cpp)
    void replayOne(Replay &r);
    void replayExtrude(Replay &r);
    void replayChamfer(Replay &r);
    void replayPlane(Replay &r);
    void replaySketch(Replay &r);
    void freezeBodies(Replay &r, const QString &why);
    QVariantMap rewriteSteps(const std::set<int> &drop, const QString &insertKey, const QString &summary);
    QJsonObject takeOut(const QString &key);        // the Remove step's record: what it took out, to put back
    void putBack(const QJsonObject &rec, bool notBodies);
    void dropMapping(const QJsonObject &record, const std::map<int, Named> &beforeBodies, const std::map<int, Named> &afterBodies,
                     std::map<int, int> &toNew);
    std::set<int> stepsMaking(const QString &key) const;
    void keepName(int now, const Redo &state, int was);
    static void aliasRecord(QJsonObject &a, const std::map<int, Named> &before, const std::map<int, Named> &after);
    int edgeLike(int was, const omamake::Mesh &wm, int local, int now, const omamake::Mesh &nm, int *choices = nullptr) const;
    const omamake::Mesh *meshIfAlive(int id) const;
    static QJsonObject heldBodies(const QJsonObject &spec, const std::function<int(int)> &id);
    int refindPart(const QString &kind, const QVariantMap &ref, const Redo &before, const std::map<int, int> &toNew, QString &level) const;
    int refindProfile(int sketch, int profile, const SketchGeometry &was, QString &level) const;
    // A face a step names, kept by where it is too (faceWhere: its middle, facing, area), so either engine finds it
    // again whatever number its own count gives it (faceByWhere; -1: none like it). 2026-11-26.
    QJsonObject faceWhere(int body, int face) const;
    int faceByWhere(int body, int face, const QVariantMap &where) const;
    // An extrude's spec with each face it starts from (areas of kind "face") kept by where it is too (faceWhere), so
    // either engine finds that face again when the design is rebuilt; the faces as they are before it runs.
    QVariantMap facesPlaced(const QVariantMap &spec) const;
    // How Lite groups faces for this design (setFaceRule, engine.h): 2 for a new one, a file's own "faces" (1 when it
    // has none: saved before face splitting, 2026-11-27). Only the design window's Document sets it for the program.
    int m_faceRule = 2;
    QString m_numberedBy;   // the engine ("Lite"/"Heavy") the opened file's steps were numbered by; empty: this one
    bool oldPart(const Redo &state, const QString &kind, int global, int &body, int &local) const;
    int partBase(const QString &kind, int body) const;
    QJsonObject heldRefs(const QJsonObject &spec) const;   // record(): each model part a spec names, by its body too
    // A sketch drawn in between two states of itself (setSketchTween, liveTween).
    struct SketchTween {
        int sketch = 0;
        int actions = 0;              // the marker's: that many steps ahead (0: a live glide)
        bool grow = false;            // what's new grows from where it was started (else it's simply there)
        double t = 1;
        SketchGeometry from, to, shown;
        std::set<int> heldFrom, heldTo;
        bool sameShape = false;       // nothing added or taken away: the shading can follow too
    };
    std::optional<SketchTween> m_tween;
    // The background walk (sketchReadyFrom). m_before[i]: the sketches step i changed, as they were just before it
    // (nullopt: it didn't exist yet), with the step's own record to know it's still the same step.
    struct Before {
        QString at;                        // the step's own time stamp: still the same step
        std::map<int, std::optional<SketchGeometry>> sketches;
    };
    std::vector<Before> m_before;          // [m_walkAt, m_beforeTop): worked out
    int m_walkAt = 0, m_beforeTop = 0;
    bool m_walkStuck = false;              // a step it can't take back (an older file's): nothing before it
    std::map<int, SketchGeometry> m_walkCur;   // the sketches when the history was m_walkAt long
    QTimer *m_walkTimer = nullptr;
    int m_lowSeen = INT_MAX, m_dirtyFrom = INT_MAX;   // the history went down to / was changed in place from
    void syncWalk();
    void walkSome();
    bool stepBack(int i, std::map<int, SketchGeometry> &cur);
    void restartWalk();
    int m_pastSketch = 0;
    std::vector<SketchGeometry> m_past;
    int m_pastFrom = 0;                // the first of m_past known
    bool m_quietSteps = false;        // undo / redo not logged (prepareSketchPast)
    // The background rebuild (modelBuiltTo). m_built[c]: the design (bodies, components) after the first c steps,
    // kept for c 0 and after each step that changes bodies; solids in this Document's engine.
    struct Built {
        QString at;                        // step c - 1's time stamp: still the same step
        std::vector<Component> components;
        std::map<int, Named> bodies;
        std::set<QString> hiddenBodies;    // "b<id>" keys
        int nextBody = 1, nextComponent = 1;
        omamake::BodyId body = 0;
        std::map<int, int> records;        // a body as the steps' records name it -> its id in this design
    };
    std::map<int, Built> m_built;
    std::map<QString, QByteArray> m_importSolids;   // each import's solid, packed, by its step's time stamp
    std::set<int> m_builtOwned;            // solids loaded for m_built: never let go of by undo
    int m_loaded = 0;                      // the steps that came from the file
    int m_builtTo = -1;
    // A Timeline edit is one Ctrl+Z (owner, 2026-11-19): what came after its step, the other way round, kept
    // whole. `at`: the history's length where it can be taken back / put back; `depth`: Ctrl+Y's count then.
    struct EditUndo {
        int base = 0, at = 0, depth = 0;
        QString summary;
        std::vector<Redo> future;               // in m_future's order (the next one at back())
        bool plain = false;                     // GB-106: `summary` is said as it is (not "Change to ...")
        int markerOld = -1, markerNew = -1;     // a Remove put in back in time: where the marker was / is after
        int loaded = 0;                         // an opened file's steps (m_loaded) and their rebuilt designs past
        std::map<int, Built> built;             // `base` (m_built), so those steps go back again as before
    };
    std::vector<EditUndo> m_editUndo, m_editRedo;
    bool editUndoReady() const;
    bool editRedoReady() const;
    QVariantMap swapEdit(std::vector<EditUndo> &from, std::vector<EditUndo> &to, const QString &verb);
    void dropEditStates(std::vector<EditUndo> &list, std::size_t keep);
    int m_buildingTo = -1;                 // modelBuildingTo (GB-062)
    bool m_buildDone = true, m_buildStarted = false;
    QString m_buildWhy;
    int m_buildGen = 0;                    // which opening a result from the thread belongs to
    std::shared_ptr<std::atomic_bool> m_buildCancel;
    // The rebuild threads started (2026-12-02): ~Document cancels them and waits for them, so none is still inside the
    // engine when the window closes and the program's own objects (OpenCascade's among them) are taken down; three
    // closes that day crashed in OpenCascade on a rebuild thread left running. A cancelled one may still be ending.
    std::vector<QPointer<QThread>> m_buildWorkers;
    // Every worker the document starts, kept so the window waits for it before closing (owner, 2026-12-02: a crash on
    // closing while Done worked); the finished ones dropped as new ones come.
    void keepWorker(QThread *worker);
    struct Arrived;                        // what the thread sends back (document.cpp)
    struct BuildStep;                      // one step as the rebuild takes it (document.cpp)
    std::shared_ptr<const void> planDesign(QString &why);   // Lite's STEP export (filejob.cpp)
    struct ExportBody { int id; QString name; int component; std::string exact; };   // a body Lite's STEP export takes
    static QString heavyExport(const std::shared_ptr<const void> &plan, const QString &numberedBy,
                               const std::vector<ExportBody> &bodies, const std::function<bool()> &stopped,
                               const std::function<void(const QString &)> &stage,
                               const std::function<QString(omamake::GeometryEngine &, omamake::BodyId)> &write);
    bool buildPlan(int upTo, std::vector<BuildStep> &plan, QString &why);
    static bool runPlan(Document &r, const std::vector<BuildStep> &plan, bool lite, const QString &numberedBy, Arrived &arrived,
                        std::map<int, int> &toR, const std::function<bool()> &gone, const std::function<void(int)> &tell,
                        const std::function<void(int, const QString &)> &snap);
    std::shared_ptr<Arrived> m_arrived;    // solids still to load here, a few at a time
    QTimer *m_buildTimer = nullptr;
    bool m_background = false;
    void startBuild();
    void cancelBuild();
    void loadSome();
    static bool changesBodies(const QJsonObject &a);
    const Built *builtAt(int count) const;
    void applyBuilt(const Built &b);
    int m_liveSketch = 0;             // the open sketch as last drawn, for a live glide's start
    SketchGeometry m_liveLast;
    bool m_liveHeld = false, m_liveWaiting = false;
    void blendTween();
    void noteLiveMove();
    const SketchGeometry &shownGeometry(int id, const SketchGeometry &real) const {
        return m_tween && m_tween->sketch == id ? m_tween->shown : real;
    }
    bool undoInto(std::vector<Redo> &into, QJsonObject &undone);
    bool redoFrom(std::vector<Redo> &from, QJsonObject &redone);
    void announceAll();
    Redo *m_parking = nullptr;    // set while an undo runs: what it lets go of goes here
    void releaseBody(omamake::BodyId body);   // released, or parked while an undo runs
    void clearRedo();
    int m_textEditItem = -1, m_textEditSketch = 0, m_textEditCurve = 0;   // newest text-edit history item (-1: none)
    int m_runStart = -1;    // where the open Project run began in m_actions (-1: none)
    int m_runSketch = 0;
    QString m_filePath;     // where it was last saved ("" until then)
    QJsonObject toJson() const;
    // toJson's text of each body's solid and each imported mesh, made once (GB-089: the recovery file after every step).
    // Kept as base64 bytes (half a QString's memory), each with its own key (blobs, below).
    struct SolidText { QByteArray file; QString source; mutable quint64 key = 0; };
    mutable std::map<int, SolidText> m_solidText;
    struct SourceText { QByteArray text; mutable quint64 key = 0; };
    mutable std::map<std::string, SourceText> m_sourceText;
    // A packed file's base64 and the mesh it came from, made once while the bytes stay the same (shared, same data).
    struct PackedText { QByteArray of, text; QString source; mutable quint64 key = 0; };
    mutable PackedText m_bodyFileText, m_stepFileText;
    mutable std::map<QString, PackedText> m_importText;
    const PackedText &packedText(PackedText &kept, const QByteArray &bytes, bool withSource) const;
    // Set by recoveryState: solids not made into text yet are left out of toJson and put here, for the writer.
    mutable std::vector<std::pair<int, std::function<std::string()>>> *m_laterSolids = nullptr;
    // Set by saveTo and recoveryState: each big text (a solid, an imported mesh or file) goes into toJson as a short
    // marker (blobMarker), its bytes into this map by key; writeSpliced puts them back (a Save), or the recovery keeps
    // each in a file of its own, written once (fast-save, 2026-11-26).
    mutable std::map<quint64, QByteArray> *m_blobsOut = nullptr;
    QJsonValue bigText(const QByteArray &base64, quint64 &key) const;
    QJsonObject toJson(std::map<quint64, QByteArray> *blobs) const;
public:
    // GB-089: the writer's text of a solid (or an imported mesh), kept (on the window's thread).
    void keepSolidText(int body, const QByteArray &file, quint64 key, const QString &source) {
        if (m_bodies.count(body))
            m_solidText[body] = {file, source, key};
    }
    void keepSourceText(const std::string &name, const QByteArray &text, quint64 key) {
        if (m_sourceText[name].text.isEmpty())
            m_sourceText[name] = {text, key};
    }
    // Big texts by reference (fast-save): a new key (any thread); the marker standing for it in the JSON; the JSON
    // written with each marker replaced by its text (false: a text missing, or the write failed); the keys a JSON uses.
    static quint64 newBlobKey();
    static QString blobMarker(quint64 key);
    static bool writeSpliced(const QByteArray &json, const std::function<QByteArray(quint64)> &blob, QIODevice &out);
    static std::vector<quint64> blobKeysIn(const QByteArray &json);
    // The recovery's solids still to write: the work for each (run on any thread), and the mesh source's name lookup.
    struct LaterSolid { int body; std::function<std::string()> write; };
    QJsonObject recoveryState(std::vector<LaterSolid> &later, std::map<quint64, QByteArray> &blobs);
    std::string engineSourceOf(const std::string &bytes) const { return m_engine->sourceOf(bytes); }
    std::string engineSourceBytes(const std::string &name) const { return m_engine->sourceBytes(name); }
private:
    struct BvhNode { float lo[3]; float hi[3]; int left; int right; int first; int count; };
    void ensureBvh() const;
    mutable std::vector<BvhNode> m_bvh;      // the model's triangles in a tree, built when first needed
    mutable std::vector<int> m_bvhTriangles;
    omamake::Mesh m_mesh;   // the model as last built, with its faces, edges and points
    // Counts each new m_mesh (refreshMesh is its only writer), and which one fillSplit last handed to which four
    // targets in the usual case (nothing outside the active component): handing the same over again does nothing
    // (owner, 2026-11-24: 22 shafts' Done handed the same 510k-triangle model over twice, about 100 ms each).
    std::uint64_t m_meshRevision = 0;
    mutable std::uint64_t m_meshHanded = 0;
    mutable QPointer<MeshGeometry> m_handedTo[4];
    // Off the window's thread (models of kOffThreadVertices or more): the worker reads m_mesh, so refreshMesh waits
    // for it before writing (packing takes 3 to 50 ms). m_handGen counts every hand-over; one that lands after a newer
    // one began is dropped. m_handingRev: the mesh on its way (0: none).
    mutable std::shared_future<void> m_packing;
    mutable std::uint64_t m_handGen = 0, m_handingRev = 0;
    mutable bool m_handing = false;
    void waitForPacking() const;
public:
    bool modelHanding() const { return m_handing; }
    ~Document() override;
private:
    // The Save / Export running (filejob.cpp). Shared with its worker: the worker sees `stop`, the window its stage.
    struct FileJob {
        QString kind, title, name, target;
        QString stage;
        int stopAfter = -1;
        int count = 0;
        QString oldName;                       // Save: the design's name before it took the file's
        std::chrono::steady_clock::time_point started;
        omamake::CancelFlag stop = std::make_shared<std::atomic_bool>(false);
    };
    std::shared_ptr<FileJob> m_fileJob;        // null: none running (a stopped one's worker may still be ending)
    // A file the Lite engine saved, opened by the Heavy engine (owner, 2026-11-26: the two engines "need to understand
    // eachother"): the bodies Lite made itself carry no exact solid, so the Heavy engine makes them again from the
    // design's steps (the background rebuild, started at once) while the window waits under the popup (fileJob
    // "open"). `was`: the file's id (the steps' records name it -was until it is here); where it stood in its component.
    struct Awaiting {
        int was = 0, component = 0, position = 0;
        QString name;
        bool imported = false, hidden = false;
    };
    std::vector<Awaiting> m_awaiting;
    QString m_awaitingWhy;                     // set: they couldn't be made (Save refuses: it would lose them)
    void startTranslation(const QString &file, const QString &fromEngine);
    bool placeAwaiting(Arrived &a, QString &why);
    void endTranslation(const QString &why);
    std::thread m_fileWorker;
    std::shared_ptr<std::atomic_bool> m_fileWorkerDone = std::make_shared<std::atomic_bool>(true);
    QString startFileWorker(std::shared_ptr<FileJob> job, std::function<QString(FileJob &)> work);
    void setFileJobStage(const std::shared_ptr<FileJob> &job, const QString &stage);
    // Kept for later, moved to disk at a memory stop (memoryspill.cpp): the files written for the popup, not yet let
    // go of; meshes on disk (read back by bodyMesh).
    std::map<int, QString> m_prepared;
    mutable std::map<int, QString> m_meshOnDisk;
    QString diskFolder() const;
    std::set<int> keptForLater() const;
    bool meshFromDisk(int id, omamake::Mesh &out) const;
    QVector3D m_boundsMin, m_boundsMax;
};
