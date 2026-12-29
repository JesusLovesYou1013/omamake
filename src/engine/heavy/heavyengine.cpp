// Heavy engine: OpenCascade (exact surfaces: planes, cylinders, splines). Slower booleans than
// Lite, but a circle stays a circle; triangles are only made for drawing and picking.

#include "engine/engine.h"
#include "engine/heavy/meshsolid.h"
#include "engine/lite/litethread.h"
#include "engine/splinepatch.h"
#include "engine/exactcurve.h"

#include <BinTools.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <gp_Lin.hxx>
#include <Precision.hxx>
#include <TopoDS_Vertex.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <array>
#include <BRepTools_WireExplorer.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax3.hxx>
#include <OSD_Parallel.hxx>
#include <gp_Pln.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <malloc.h>
#include <unistd.h>
#include <BRepCheck_Analyzer.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <ShapeFix_Face.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepLib_ToolTriangulatedShape.hxx>
#include <BRepBndLib.hxx>
#include <BRepMesh_Context.hxx>
#include <BRepMesh_DelaunayBaseMeshAlgo.hxx>
#include <BRepMesh_FaceDiscret.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepMesh_MeshAlgoFactory.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Tool.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <BRepGProp_VinertGK.hxx>
#include <BRepGProp_Vinert.hxx>
#include <BRepGProp_Domain.hxx>
#include <BRepGProp_Face.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <Bnd_Box.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeCustom.hxx>
#include <Interface_Static.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include "engine/heavy/refine.h"
#include "engine/heavy/projectexact.h"
#include "engine/heavy/pushface.h"
#include "engine/heavy/deleteedge.h"
#include "engine/heavy/chamfer.h"
#include "engine/heavy/thread.h"
#include <Standard_Failure.hxx>
#include "engine/heavy/taper.h"
#include <BOPAlgo_CheckerSI.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>
#include <ShapeAnalysis_Shell.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <GeomLProp_SLProps.hxx>
#include <TopTools_ListIteratorOfListOfShape.hxx>
#include <ElSLib.hxx>
#include <ElCLib.hxx>
#include <GeomAPI.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <Geom2d_Circle.hxx>
#include <Geom2d_Ellipse.hxx>
#include <Geom2d_Line.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom2dAPI_InterCurveCurve.hxx>
#include <Geom2dInt_GInter.hxx>
#include <IntRes2d_IntersectionPoint.hxx>
#include <Geom2dAPI_ProjectPointOnCurve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <TColgp_Array1OfPnt2d.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <map>
#include <gp_Trsf.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeFix_FixSmallFace.hxx>
#include <BRepLib.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Iterator.hxx>
#include <BRep_TEdge.hxx>
#include <BRep_TVertex.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_SurfaceOfLinearExtrusion.hxx>
#include <ShapeAnalysis_Edge.hxx>

#include <algorithm>
#include <atomic>
#include <TopoDS_Compound.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <thread>
#include <set>
#include <condition_variable>
#include <manifold/manifold.h>
#include <fstream>
#include <BRepBuilderAPI_Sewing.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <numeric>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <chrono>
#include <cstdio>
#include <chrono>
#include <cstdio>
#include <string>
#include <cmath>
#include <sstream>
#include <cstdarg>
#include <mutex>
#include <optional>
#include <BRepCheck.hxx>
#include <BRepCheck_Result.hxx>
#include <BRepCheck_ListOfStatus.hxx>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include <memory>
#include <mutex>
#include <cstring>
#include "engine/stop.h"
#include "engine/heavy/stepwrite.h"
#include "engine/heavy/steptriangles.h"
#include "engine/wallclear.h"
#include "engine/cores.h"
#include <Message_ProgressIndicator.hxx>
#include <Message_ProgressRange.hxx>
#include "engine/heavy/breakcheck.h"

namespace {
using omamake::BreakCheck;

// Jobs 0..n-1 shared out over the cores, one helper thread a core, each job on one thread start to end (owner,
// 2026-11-20: "make this very multi core efficient"; OpenCascade's own parallel Boolean ran 24 threaded holes'
// cut no faster on 7 cores than on one). Each helper carries this thread's stop (its time limit, its cancel flag);
// stops handing out jobs once a stop is asked. False if a job said so or threw.
// `most` > 0: no more than that many at once (memory: each job's own peak counts once per helper).
template <class Job>
bool spread(int n, Job &&job, int most = 0) {
    int workers = std::min(n, omamake::workCores());
    if (most > 0)
        workers = std::min(workers, most);
    std::atomic<int> next{0};
    std::atomic<bool> ok{true};
    const omamake::StopCarry carry;
    const auto work = [&] {
        const omamake::StopCarry::Scope stop(carry);
        for (int i; (i = next++) < n;) {
            if (omamake::stopAsked()) {
                ok = false;
                break;
            }
            try {
                if (!job(i))
                    ok = false;
            } catch (...) {
                ok = false;
            }
        }
    };
    std::vector<std::thread> helpers;
    for (int w = 1; w < workers; ++w)
        helpers.emplace_back(work);
    work();
    for (std::thread &t : helpers)
        t.join();
    return ok;
}

// Thread: each kind of thread's tool (its grooves, joined with its bore or turn where that checks out) kept between
// calls, as made round its own axis frame: a preview's tools are Done's, and clicking a 25th hole remakes none.
struct ThreadTool {
    gp_Ax3 frame;
    std::vector<TopoDS_Shape> parts;
    bool joined = false;
    double turn = 0;
    std::vector<thread::Probe> probes;
    unsigned long long used = 0;
};
std::mutex g_threadToolsLock;
std::map<std::string, ThreadTool> g_threadTools;
unsigned long long g_threadToolsClock = 0;
// Tools being made right now (their keys): another call needing one waits for it rather than making it again
// (the preview's exact pass and Done both made a left-hand 1-8 UNC side by side, 5.7 s each).
std::set<std::string> g_threadToolsMaking;
std::condition_variable g_threadToolsMade;
// ... and each piece of a body threaded (Thread in pieces), by what the piece is and what's cut in it: its shape, which of
// its faces are the walls it was split at (face numbers), the frame of the site it was threaded for.
struct ThreadPiece {
    TopoDS_Shape shape;
    std::vector<int> wallFaces;
    gp_Ax3 frame;
    unsigned long long used = 0;
    std::shared_ptr<const omamake::Mesh> shown;   // its triangles (walls left out), made for the preview once
    double shownAt = 0;                  // how close they keep to it (the body's own mesh's deflection)
};
std::map<std::string, ThreadPiece> g_threadPieces;
} // namespace

// The kept tools and pieces held within a share of the memory OmaMake may use (owner, 2026-11-21: each Done kept
// ~300 MB more, and four Dones on one hole stopped the next for memory). Over it, the least lately used let go one at a
// time, the memory handed back and read again; called with g_threadToolsLock held.
static long rssMbNow() {
    long rss = 0;
    if (FILE *f = std::fopen("/proc/self/status", "r")) {
        char line[256];
        while (std::fgets(line, sizeof line, f))
            if (!std::strncmp(line, "VmRSS:", 6))
                rss = std::atol(line + 6) / 1024;
        std::fclose(f);
    }
    return rss;
}
static long memoryLimitMb() {
    static const long limit = [] {
        long mb = long(sysconf(_SC_PHYS_PAGES) / 1024) * long(sysconf(_SC_PAGESIZE)) / 1024;
        if (FILE *f = std::fopen("/proc/self/cgroup", "r")) {   // the window's own limit (cgroup v2), when tighter
            char line[1024];
            while (std::fgets(line, sizeof line, f))
                if (!std::strncmp(line, "0::", 3)) {
                    line[std::strcspn(line, "\n")] = 0;
                    for (std::string at = std::string("/sys/fs/cgroup") + (line + 3); at.size() > 14; at = at.substr(0, at.rfind('/')))
                        if (FILE *m = std::fopen((at + "/memory.max").c_str(), "r")) {
                            char v[64] = {0};
                            if (std::fgets(v, sizeof v, m) && std::strncmp(v, "max", 3))
                                mb = std::min(mb, std::atol(v) / 1048576);
                            std::fclose(m);
                        }
                }
            std::fclose(f);
        }
        return mb;
    }();
    return limit;
}
// The room left before the memory guard steps in (MB): the guard stops at 15 % of the window's own limit left, or of
// the whole machine's memory, whichever is closer (another program, another OmaMake window, counts too).
static long roomBeforeGuardMb() {
    long room = memoryLimitMb() * 85 / 100 - rssMbNow();
    if (FILE *f = std::fopen("/proc/meminfo", "r")) {
        long total = -1, avail = -1;
        char line[256];
        while (std::fgets(line, sizeof line, f)) {
            if (!std::strncmp(line, "MemTotal:", 9))
                total = std::atol(line + 9) / 1024;
            else if (!std::strncmp(line, "MemAvailable:", 13))
                avail = std::atol(line + 13) / 1024;
        }
        std::fclose(f);
        if (total > 0 && avail >= 0)
            room = std::min(room, avail - total * 15 / 100);
    }
    return room;
}
static void keepCachesInBudget() {
    const long budget = memoryLimitMb() * 2 / 5;
    while (g_threadPieces.size() + g_threadTools.size() > 2) {   // the newest kept: the work going on may use them
        if (rssMbNow() <= budget)
            return;
        if (g_threadPieces.size() > 1 || g_threadTools.empty()) {
            auto old = g_threadPieces.begin();
            for (auto it = g_threadPieces.begin(); it != g_threadPieces.end(); ++it)
                if (it->second.used < old->second.used)
                    old = it;
            g_threadPieces.erase(old);
        } else {
            auto old = g_threadTools.begin();
            for (auto it = g_threadTools.begin(); it != g_threadTools.end(); ++it)
                if (it->second.used < old->second.used)
                    old = it;
            g_threadTools.erase(old);
        }
        ::malloc_trim(0);
    }
}

void omamake::dropEngineCaches() {
    const std::lock_guard<std::mutex> hold(g_threadToolsLock);
    g_threadTools.clear();
    g_threadPieces.clear();
}

namespace omamake {
namespace {

// Drawing triangles stray from the true surface by at most the model's size over kDeflectionShare
// (owner, 2026-10-30: a big table needn't be drawn as finely as a small part), kept between these
// (mm), and a curve turns at most this much (radians) between two of their points, so a small
// hole on a big model stays round. The solid itself stays exact whatever these are.
constexpr double kDeflectionShare = 50000;
constexpr double kDeflectionMin = 0.01;
constexpr double kDeflectionMax = 0.5;
constexpr double kAngle = 0.2;
constexpr double kInteriorShare = 5;
// Closer than this (mm), two faces are the same place in a join, cut or intersect.
constexpr double kTouching = 1e-5;
// A Boolean that said done but left the body as it was, though its tools reach it (combineAt, 2026-12-09).
// Cuts with up to this many tools checked against the volume the tools share with the body (combineAt, 2026-12-09).
constexpr std::size_t kCheckedTools = 8;
constexpr const char *kUnchangedWhy = "the shapes came back unchanged where they meet";
// Faces of one surface within these (mm, radians) merge into one after a join, cut or intersect. The
// angle holds 0.00001 in over a 20 ft face (0.00006 mm); 0.000001 rad leaned it 0.006 mm there.
constexpr double kMergeLinear = 1e-4;
constexpr double kMergeAngular = 1e-8;
// The model holds 0.00001 in (mm): a join, cut or intersect may leave edges no looser than this, or
// than the shapes that went in.
constexpr double kAccuracy = 0.000254;
// Thread steps (owner, 2026-11-20: "0.00004 is more than good enough! Even a little looser if needed to get them ALL
// to work"): a thread's swept flanks cross the hole's wall or the shaft's outside as worked-out curves, 0.0003 to
// 0.001 mm loose; 0.00004 in for those cuts only, every other step keeps kAccuracy.
constexpr double kThreadAccuracy = 0.001016;
constexpr double kThreadSeconds = 60;    // a Thread step gives up past this
// A thread ending at a face of the body (a shaft's shoulder, a blind hole's floor) stops this many pitches short
// of it. Run right onto it, the groove's end lay in the face's own plane: a ring of spiral edges on the face and,
// worse, the shaft's turn then cut nothing (the Boolean lost the body there; 2026-11-20, the owner's "strange
// ringed pattern at the base"). A real thread can't run onto a shoulder either.
constexpr double kThreadShort = 0.25;

// At most this many holes or shafts cut from the whole body in one Boolean (owner, 2026-11-20: "if the number of holes
// selected is say more than 10, then it would do the operations on these iteratively ... to eliminate the concern of
// running over the memory limits"). 88 one-inch holes cut at once ran a window past 2.4 GB and it was killed; a
// Boolean's memory grows with every crossing in it. More than this: cut 10 at a time, one Boolean after another.
constexpr std::size_t kThreadAtOnce = 10;

// The engine's own log: each line to the window's log (stderr), and kept until takeTrace() collects
// it, so a failed operation's log file holds every step the engine took (owner, 2026-11-06).
static std::mutex g_traceLock;
static std::string g_trace;
static void engineLog(const char *format, ...) {
    va_list args, again;
    va_start(args, format);
    va_copy(again, args);
    std::string line(std::size_t(std::max(0, std::vsnprintf(nullptr, 0, format, args))), '\0');
    va_end(args);
    std::vsnprintf(line.data(), line.size() + 1, format, again);
    va_end(again);
    std::fputs(line.c_str(), stderr);
    const std::lock_guard<std::mutex> hold(g_traceLock);
    g_trace += line;
}
// A cut that left metal its tools take (2026-12-09; combineAt and the thread's head cut). OpenCascade's cut at 0.00001 mm
// can drop a tool whole with no error or warning: the volume the tools share with the body asked with one exact Boolean,
// and the result has to be short of the body by it, within 0.5 % (volumes of long free-form faces can be out by a
// little; the faults seen are far past it). True when it isn't, said in the log with `what`.
bool cutLeftOut(const TopoDS_Shape &body, const TopTools_ListOfShape &tools, const TopoDS_Shape &result, const char *what) {
    GProp_GProps before, after;
    BRepGProp::VolumeProperties(body, before);
    BRepGProp::VolumeProperties(result, after);
    const double scale = std::max(1.0, std::abs(before.Mass()));
    TopTools_ListOfShape args;
    args.Append(body);
    BRepAlgoAPI_Common shared;
    shared.SetArguments(args);
    shared.SetTools(tools);
    shared.SetRunParallel(true);
    shared.Build();
    if (!shared.IsDone() || shared.HasErrors())
        return false;
    GProp_GProps g;
    BRepGProp::VolumeProperties(shared.Shape(), g);
    const double want = before.Mass() - g.Mass();
    if (!(after.Mass() > want + 5e-3 * scale))
        return false;
    engineLog("engine: %s with %d tool(s): %.4f mm3 left, but the tools share %.4f of the body's %.4f (%.4f should be left); not used\n",
              what, tools.Extent(), after.Mass(), g.Mass(), before.Mass(), want);
    return true;
}
// Freed memory handed back to the system (owner, 2026-11-24: "reduce the peak usage all together"). The allocator
// keeps what's freed for the next ask, so a finished step's scratch went on counting against the machine (and the memory
// guard) while the next one ran on top of it: the shown preview's 1 to 2 GB under the thread tool's build, a finished
// piece's under the next piece's cut. Handed back where a big step ends, before the next begins. OMAMAKE_KEEP_FREED
// (test only) turns it off, to compare; OMAMAKE_THREAD_STAGES logs each, before and after.
} // namespace
void giveMemoryBack(const char *after) {
    static const bool off = std::getenv("OMAMAKE_KEEP_FREED") != nullptr;
    static const bool say = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
    if (off)
        return;
    const auto t0 = std::chrono::steady_clock::now();
    const long before = say ? rssMbNow() : 0;
    ::malloc_trim(0);
    if (say)
        engineLog("memory: given back after %s: %ld -> %ld MB in %.0f ms\n", after, before, rssMbNow(),
                  std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
}
namespace {

// The window's memory now and its peak so far, MB (VmRSS, VmHWM): for the log, where a big job's memory goes.
static std::pair<long, long> memoryMb() {
    long rss = 0, peak = 0;
    if (FILE *f = std::fopen("/proc/self/status", "r")) {
        char line[256];
        while (std::fgets(line, sizeof line, f)) {
            if (!std::strncmp(line, "VmRSS:", 6))
                rss = std::atol(line + 6) / 1024;
            else if (!std::strncmp(line, "VmHWM:", 6))
                peak = std::atol(line + 6) / 1024;
        }
        std::fclose(f);
    }
    return {rss, peak};
}

// The edges a person sees, in the order the mesh numbers them: each real edge once, drawn along its
// points on the first face that holds it. A seam (where a cylinder's surface wraps round onto itself)
// is no edge to the user: left out, as in Fusion. Needs the shape meshed (edges without a drawn line
// are left out too). Shared by mesh() and reach(), so a picked edge is always the same edge.
// An edge OpenCascade cut in two only where a round face's seam ends on it (a cone's base circle, the line a
// thread runs into a bevel along) is one edge to the user, as in Lite and Fusion (owner, 2026-12-02: "the edges
// at the base of those chamfers not being all one"): `pieces` holds every part in order along it, `edge` the first.
struct ShownEdge {
    TopoDS_Edge edge;
    TopoDS_Face face;
    std::vector<TopoDS_Edge> pieces;    // the parts along it in order (just `edge` when it is one)
};

namespace {
// The point where two edges carry on as one: exactly two shown edges meet there (seams aside), on the same two faces,
// going on the same way (tangent). Such a point is no corner: where a seam ends, or where one was before two faces of
// a round surface were joined across it (a thread chamfer's, 2026-12-02: its edge along the flank left in two at the
// old seam's end; Lite and Fusion have one).
bool seamJoin(const TopoDS_Vertex &v, const TopTools_ListOfShape &edges, const TopTools_IndexedMapOfShape &seams,
              const TopTools_IndexedDataMapOfShapeListOfShape &edgeFaces, TopoDS_Edge &a, TopoDS_Edge &b) {
    TopTools_IndexedMapOfShape distinct;
    for (const TopoDS_Shape &e : edges) {
        if (BRep_Tool::Degenerated(TopoDS::Edge(e)))
            return false;
        if (!seams.Contains(e))
            distinct.Add(e);
    }
    if (distinct.Extent() != 2 || distinct(1).IsSame(distinct(2)))
        return false;
    a = TopoDS::Edge(distinct(1));
    b = TopoDS::Edge(distinct(2));
    if (!edgeFaces.Contains(a) || !edgeFaces.Contains(b))
        return false;
    TopTools_IndexedMapOfShape fa, fb;
    for (const TopoDS_Shape &f : edgeFaces.FindFromKey(a))
        fa.Add(f);
    for (const TopoDS_Shape &f : edgeFaces.FindFromKey(b))
        fb.Add(f);
    if (fa.Extent() != 2 || fb.Extent() != 2 || !fb.Contains(fa(1)) || !fb.Contains(fa(2)))
        return false;
    // Going on the same way: each edge's direction out of the point, opposite.
    const gp_Pnt at = BRep_Tool::Pnt(v);
    const auto outOf = [&](const TopoDS_Edge &e, gp_Vec &d) {
        BRepAdaptor_Curve c(e);
        gp_Pnt p0, p1;
        gp_Vec t0, t1;
        c.D1(c.FirstParameter(), p0, t0);
        c.D1(c.LastParameter(), p1, t1);
        const bool first = p0.Distance(at) <= p1.Distance(at);
        d = first ? t0 : t1.Reversed();
        return d.Magnitude() > 1e-12;
    };
    gp_Vec da, db;
    if (!outOf(a, da) || !outOf(b, db))
        return false;
    return da.Normalized().Dot(db.Normalized()) < -std::cos(1e-6);
}
} // namespace

std::vector<ShownEdge> shownEdges(const TopoDS_Shape &shape, TopTools_IndexedMapOfShape &seams) {
    std::vector<ShownEdge> each;
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    for (int e = 1; e <= edgeFaces.Extent(); ++e) {
        const TopoDS_Edge &edge = TopoDS::Edge(edgeFaces.FindKey(e));
        if (BRep_Tool::Degenerated(edge) || edgeFaces(e).IsEmpty())
            continue;
        const TopoDS_Face &face = TopoDS::Face(edgeFaces(e).First());
        // A seam: closed on its face with that face on both sides. A real edge between two faces can lie on a round
        // face's seam line and be closed on it too (2026-12-03: a torus cut by a box side through its seam: its circle
        // there was never drawn or pickable in Heavy; Lite and Fusion show it; parity item 5, suite model 6).
        bool oneFace = true;
        for (const TopoDS_Shape &f : edgeFaces(e))
            oneFace = oneFace && f.IsSame(face);
        if (oneFace && BRep_Tool::IsClosed(edge, face)) {
            seams.Add(edge);
            continue;
        }
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull() || BRep_Tool::PolygonOnTriangulation(edge, tri, loc).IsNull())
            continue;
        each.push_back({edge, face, {edge}});
    }
    // Parts joined where a seam ends (or ended): chained, each chain one shown edge, in the order its first part came.
    TopTools_IndexedMapOfShape index;
    for (const ShownEdge &s : each)
        index.Add(s.edge);
    std::vector<std::vector<int>> next(each.size());
    TopTools_IndexedDataMapOfShapeListOfShape vertexEdges;
    TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE, vertexEdges);
    bool any = false;
    for (int v = 1; v <= vertexEdges.Extent(); ++v) {
        TopoDS_Edge a, b;
        if (!seamJoin(TopoDS::Vertex(vertexEdges.FindKey(v)), vertexEdges(v), seams, edgeFaces, a, b))
            continue;
        const int ia = index.FindIndex(a) - 1, ib = index.FindIndex(b) - 1;
        if (ia < 0 || ib < 0)
            continue;
        next[std::size_t(ia)].push_back(ib);
        next[std::size_t(ib)].push_back(ia);
        any = true;
    }
    if (!any)
        return each;
    std::vector<ShownEdge> out;
    std::vector<bool> used(each.size(), false);
    for (std::size_t i = 0; i < each.size(); ++i) {
        if (used[i])
            continue;
        // Walk back to one end of the chain (or all the way round), then forward along it.
        std::size_t start = i, from = SIZE_MAX;
        for (std::size_t steps = 0; steps < each.size(); ++steps) {
            const auto &n = next[start];
            std::size_t go = SIZE_MAX;
            for (int k : n)
                if (std::size_t(k) != from) {
                    go = std::size_t(k);
                    break;
                }
            if (n.size() < 2 && steps > 0)
                break;
            if (n.empty() || go == SIZE_MAX || go == i)
                break;
            from = start;
            start = go;
        }
        if (next[start].size() >= 2)
            start = i;    // a ring: begin at the first part
        ShownEdge joined = each[start];
        joined.pieces.clear();
        std::size_t at = start, prev = SIZE_MAX;
        while (at != SIZE_MAX && !used[at]) {
            used[at] = true;
            joined.pieces.push_back(each[at].edge);
            std::size_t go = SIZE_MAX;
            for (int k : next[at])
                if (std::size_t(k) != prev && !used[std::size_t(k)]) {
                    go = std::size_t(k);
                    break;
                }
            prev = at;
            at = go;
        }
        out.push_back(std::move(joined));
    }
    return out;
}

// The shape's corners in the mesh's order: where two or more edges meet (a lone circle's start isn't one, nor
// where a seam ends on an edge that goes on as one).
std::vector<TopoDS_Vertex> shownCorners(const TopoDS_Shape &shape, const TopTools_IndexedMapOfShape &seams) {
    std::vector<TopoDS_Vertex> out;
    TopTools_IndexedDataMapOfShapeListOfShape vertexEdges, edgeFaces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE, vertexEdges);
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    for (int v = 1; v <= vertexEdges.Extent(); ++v) {
        TopTools_IndexedMapOfShape distinct;
        bool closes = false;
        for (const TopoDS_Shape &edge : vertexEdges(v)) {
            closes = closes || BRep_Tool::Degenerated(TopoDS::Edge(edge));
            if (!BRep_Tool::Degenerated(TopoDS::Edge(edge)) && !seams.Contains(edge))
                distinct.Add(edge);
        }
        TopoDS_Edge a, b;
        if (distinct.Extent() == 2 && seamJoin(TopoDS::Vertex(vertexEdges.FindKey(v)), vertexEdges(v), seams, edgeFaces, a, b))
            continue;
        // A cone's tip is a corner too (GB-053: to chamfer or round it), a sphere's pole isn't.
        if (distinct.Extent() >= 2 || (closes && chamfer::isTip(shape, vertexEdges.FindKey(v))))
            out.push_back(TopoDS::Vertex(vertexEdges.FindKey(v)));
    }
    return out;
}

// A shown edge as one wire, its parts in order (to walk along it as one curve). Null if they won't join.
TopoDS_Wire shownWire(const ShownEdge &s) {
    BRepBuilderAPI_MakeWire make;
    for (const TopoDS_Edge &e : s.pieces.empty() ? std::vector<TopoDS_Edge>{s.edge} : s.pieces)
        make.Add(e);
    return make.IsDone() ? make.Wire() : TopoDS_Wire();
}

// A shown edge as one shape: the edge, or its parts together (to measure, project or check against).
TopoDS_Shape shownShape(const ShownEdge &s) {
    if (s.pieces.size() <= 1)
        return s.edge;
    BRep_Builder build;
    TopoDS_Compound all;
    build.MakeCompound(all);
    for (const TopoDS_Edge &e : s.pieces)
        build.Add(all, e);
    return all;
}

// Every edge has its curve on each face it bounds. OpenCascade's face merge (ShapeUpgrade_UnifySameDomain)
// reads those curves without checking and crashes the whole program on a missing one (chamfer run-through:
// two half-turn sweeps meeting end to end, 2026-11-08); a shape without them is left unmerged.
// With `noPoints` (a chamfer's cut), also none with a point where a surface closes to nothing (a cone's tip): the
// merge crashed on two half cones meeting at their tip, every curve there, 2026-11-08.
static bool mergeable(const TopoDS_Shape &shape, bool noPoints = false) {
    if (noPoints)
        for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next())
            if (BRep_Tool::Degenerated(TopoDS::Edge(e.Current())))
                return false;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
        const TopoDS_Face &face = TopoDS::Face(f.Current());
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge &edge = TopoDS::Edge(e.Current());
            Standard_Real a, b;
            if (BRep_Tool::CurveOnSurface(edge, face, a, b).IsNull())
                return false;
        }
    }
    return true;
}

// OpenCascade's check failed only because an edge still carries the drawing mesh of a face it bordered before
// (BRepCheck_InvalidPolygonOnTriangulation): display data, not the shape. Hammer test 2026-12-07: a tilted collar
// joined next to an earlier tilted shaft was refused for this alone (A2 of hammer-a-manifold); the shape was sound.
// Any other complaint, on any part or in any face's context, still fails.
static bool onlyStaleDrawing(const TopoDS_Shape &shape) {
    const BRepCheck_Analyzer check(shape, true, refine::kParallelCheck);
    bool stale = false;
    const auto look = [&](const BRepCheck_ListOfStatus &list) {
        for (BRepCheck_ListIteratorOfListOfStatus it(list); it.More(); it.Next()) {
            if (it.Value() == BRepCheck_NoError)
                continue;
            if (it.Value() != BRepCheck_InvalidPolygonOnTriangulation)
                return false;
            stale = true;
        }
        return true;
    };
    for (TopAbs_ShapeEnum kind : {TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE, TopAbs_VERTEX}) {
        TopTools_IndexedMapOfShape parts;
        TopExp::MapShapes(shape, kind, parts);
        for (int i = 1; i <= parts.Extent(); ++i) {
            const Handle(BRepCheck_Result) &r = check.Result(parts(i));
            if (r.IsNull())
                continue;
            if (!look(r->Status()))
                return false;
            for (r->InitContextIterator(); r->MoreShapeInContext(); r->NextShapeInContext())
                if (!look(r->StatusOnShape()))
                    return false;
        }
    }
    return stale;
}

// Valid by OpenCascade's own check, and closed: no edge with a face on one side only (edges drawn
// inside a face, where a round wall just touches a flat one, aren't such edges).
// Also every shell closed (each edge shared by two of its faces), and no face marked internal or external
// (one OpenCascade leaves inside the material when it can't tell inside from outside). OpenCascade's own
// check passes both: a cut of a converted model came back "valid" as two solids, the part to be cut away
// kept as a second one, with 4 open shells and 17 internal faces, and nothing removed (owner, 2026-11-06).
static bool soundSolid(const TopoDS_Shape &shape) {
    if (shape.IsNull())
        return false;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
        if (f.Current().Orientation() == TopAbs_INTERNAL || f.Current().Orientation() == TopAbs_EXTERNAL)
            return false;
    for (TopExp_Explorer s(shape, TopAbs_SHELL); s.More(); s.Next())
        if (!BRep_Tool::IsClosed(s.Current()))
            return false;
    if (!BRepCheck_Analyzer(shape, true, refine::kParallelCheck).IsValid() && !onlyStaleDrawing(shape))   // every piece checked on all cores (its standard parallel mode)
        return false;
    ShapeAnalysis_Shell shells;
    shells.LoadShells(shape);
    shells.CheckOrientedShells(shape, true);
    return !shells.HasFreeEdges();
}

// A face of no area: OpenCascade's leftover where two parts of one smooth surface meet along a line
// (a figure eight's crossing), not real geometry. Parts that only touch at an edge or a corner, as the
// person drew them (a bow-tie, a star tip on a wall), leave no such face and are kept, as in Fusion.
// Every face measured on all cores: one at a time it took 3.2 s of a 20-hole thread array's cut (2026-11-20).
static bool hasEmptyFace(const TopoDS_Shape &shape) {
    std::vector<TopoDS_Shape> faces;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
        faces.push_back(f.Current());
    std::atomic<bool> empty{false};
    OSD_Parallel::For(0, int(faces.size()), [&](int i) {
        if (empty)
            return;
        GProp_GProps props;
        BRepGProp::SurfaceProperties(faces[std::size_t(i)], props);
        if (std::abs(props.Mass()) < 1e-8)
            empty = true;
    });
    return empty;
}

// GB-094 (owner, 2026-11-17): faces under 0.000001 mm2 a cut left (where a corner of the body lies a hair, under
// 0.001 mm, off the tool's wall, the cut can't help but leave a sliver triangle there, b205d's hole cut from below:
// 6e-9 to 7e-7 mm2) folded into the faces beside them by OpenCascade's Shape Healing (ShapeFix_FixSmallFace, as
// `mended` uses it), with the model's accuracy (0.00001 in) as the most any corner may move and `allowed` as the
// loosest any edge may get. Null if there were none, or if it did more than that: removed more faces than there
// were such slivers, or changed the volume by more than a millionth.
static TopoDS_Shape foldTinyFaces(const TopoDS_Shape &shape, double allowed) {
    constexpr double kTiny = 1e-6;   // mm2
    try {
        int tiny = 0, before = 0;
        for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next(), ++before) {
            GProp_GProps props;
            BRepGProp::SurfaceProperties(f.Current(), props);
            tiny += std::abs(props.Mass()) < kTiny;
        }
        if (!tiny)
            return {};
        ShapeFix_FixSmallFace small;
        small.Init(shape);
        small.SetPrecision(kAccuracy);
        small.SetMaxTolerance(allowed);
        small.Perform();
        const TopoDS_Shape out = small.FixShape();
        if (out.IsNull())
            return {};
        int after = 0;
        for (TopExp_Explorer f(out, TopAbs_FACE); f.More(); f.Next())
            ++after;
        GProp_GProps was, now;
        BRepGProp::VolumeProperties(shape, was);
        BRepGProp::VolumeProperties(out, now);
        const bool narrow = before - after <= tiny && std::abs(now.Mass() - was.Mass()) <= 1e-6 * std::max(1.0, std::abs(was.Mass()));
        engineLog("engine: sliver faces: %d under 0.000001 mm2; folded: %d face(s) fewer, volume %+.6f mm3, %s\n", tiny, before - after,
                  now.Mass() - was.Mass(), narrow ? "kept for the checks" : "more than the slivers changed, not used");
        return narrow ? out : TopoDS_Shape();
    } catch (const Standard_Failure &) {
        return {};
    }
}

// The loosest edge or corner (mm): how far apart the pieces it joins may lie.
static Mesh meshShape(const TopoDS_Shape &shape, double deflection);   // below, beside HeavyEngine::mesh
static manifold::Manifold manifoldOf(const TopoDS_Shape &shape, double deflection);
// How finely Manifold's quick previews are cut into triangles: each curve gets about this many times the points it
// had before 2026-11-24 (a chord's sag / density^2, a step's angle / density). 3 (owner, 2026-11-24: "standardize on
// 3x", after 1, 1.5, 2 and 3 side by side; on 22 one-inch shafts the preview holds about 830 MB more while shown, the
// run's peak about 110 MB more, every Done the same). OpenCascade's own display (deflectionFor, kAngle) is not
// changed. OMAMAKE_PREVIEW_DENSITY sets it for a test (0.5 to 4).
static double previewDensity() {
    static const double density = [] {
        const char *v = std::getenv("OMAMAKE_PREVIEW_DENSITY");
        return v ? std::clamp(std::atof(v), 0.5, 4.0) : 3.0;
    }();
    return density;
}
static manifold::Manifold manifoldOf(const thread::Triangles &t);
static Mesh meshOfManifold(const manifold::Manifold &solid, const std::function<bool(double, double, double)> &onWall, double sharpDegrees = 30);
static double deflectionFor(const TopoDS_Shape &shape);

static double loosest(const TopoDS_Shape &shape) {
    double worst = 0;
    for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next())
        worst = std::max(worst, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
    for (TopExp_Explorer v(shape, TopAbs_VERTEX); v.More(); v.Next())
        worst = std::max(worst, BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())));
    return worst;
}

// A body described for someone troubleshooting it, a line each (inspect, and a refused result in the
// log): faces, solids, each shell (faces, closed or not, where), faces marked internal or external (where),
// OpenCascade's check and every finding it has by kind of piece, edges with a face on one side only, the
// loosest edge and corner, volume, box. The finer lists stop at 8 entries. True if it is sound.
static bool describe(const TopoDS_Shape &shape, std::string &report) {
    report.clear();
    if (shape.IsNull()) {
        report = "no shape\n";
        return false;
    }
    char line[512];
    auto add = [&](const char *format, auto... values) {
        std::snprintf(line, sizeof line, format, values...);
        report += line;
        report += '\n';
    };
    auto where = [](const TopoDS_Shape &part) {
        Bnd_Box box;
        BRepBndLib::Add(part, box);
        if (box.IsVoid())
            return std::string("(nowhere)");
        double a[6];
        box.Get(a[0], a[1], a[2], a[3], a[4], a[5]);
        char at[200];
        std::snprintf(at, sizeof at, "box (%.4f %.4f %.4f) to (%.4f %.4f %.4f)", a[0], a[1], a[2], a[3], a[4], a[5]);
        std::string out(at);
        if (part.ShapeType() == TopAbs_FACE) {   // which face: its kind, and its edges' (hammer test 2026-12-07)
            static const char *const surfaces[] = {"flat", "cylinder", "cone", "sphere", "ring", "free-form", "free-form", "revolved",
                                                   "extruded", "offset", "other"};   // GeomAbs_SurfaceType's order
            const int t = int(BRepAdaptor_Surface(TopoDS::Face(part), false).GetType());
            out += std::string(", a ") + surfaces[std::clamp(t, 0, 10)] + ", edges";
            int wires = 0;
            for (TopExp_Explorer w(part, TopAbs_WIRE); w.More(); w.Next())
                ++wires;
            for (TopExp_Explorer e(part, TopAbs_EDGE); e.More(); e.Next()) {
                const GeomAbs_CurveType c = BRepAdaptor_Curve(TopoDS::Edge(e.Current())).GetType();
                out += c == GeomAbs_Line ? " line" : c == GeomAbs_Circle ? " circle" : " free-form";
                if (BRep_Tool::IsClosed(TopoDS::Edge(e.Current()), TopoDS::Face(part)))
                    out += "(seam)";
            }
            out += ", " + std::to_string(wires) + " wire(s)";
        }
        return out;
    };
    int faces = 0, solids = 0, shells = 0, open = 0, inner = 0;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
        ++faces;
    for (TopExp_Explorer so(shape, TopAbs_SOLID); so.More(); so.Next())
        ++solids;
    GProp_GProps props;
    BRepGProp::VolumeProperties(shape, props);
    add("faces %d, solids %d, volume %.6f mm3 (OpenCascade's integration), %s", faces, solids, props.Mass(), where(shape).c_str());
    int solid = 0;
    for (TopExp_Explorer so(shape, TopAbs_SOLID); so.More(); so.Next(), ++solid) {
        int shell = 0;
        for (TopExp_Explorer sh(so.Current(), TopAbs_SHELL); sh.More(); sh.Next(), ++shell) {
            ++shells;
            int n = 0;
            for (TopExp_Explorer f(sh.Current(), TopAbs_FACE); f.More(); f.Next())
                ++n;
            const bool closed = BRep_Tool::IsClosed(sh.Current());
            open += !closed;
            if (shells <= 8 || !closed)
                add("  solid %d shell %d: %d faces, %s, %s", solid, shell, n, closed ? "closed" : "OPEN", where(sh.Current()).c_str());
        }
    }
    for (TopExp_Explorer sh(shape, TopAbs_SHELL, TopAbs_SOLID); sh.More(); sh.Next())
        add("  a shell outside any solid: %s", where(sh.Current()).c_str());
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
        if (f.Current().Orientation() == TopAbs_INTERNAL || f.Current().Orientation() == TopAbs_EXTERNAL) {
            if (++inner <= 8) {
                GProp_GProps area;
                BRepGProp::SurfaceProperties(f.Current(), area);
                add("  face marked %s: area %.6f mm2, %s", f.Current().Orientation() == TopAbs_INTERNAL ? "internal" : "external", area.Mass(), where(f.Current()).c_str());
            }
        }
    add("shells %d, open shells %d, faces marked internal or external %d", shells, open, inner);
    BRepCheck_Analyzer check(shape, true, refine::kParallelCheck);
    add("OpenCascade's check: %s", check.IsValid() ? "valid" : "INVALID");
    if (!check.IsValid()) {
        std::map<std::string, int> tally;
        int shown = 0;
        static const char *const kinds[] = {"compound", "compsolid", "solid", "shell", "face", "wire", "edge", "vertex", "shape"};
        for (TopAbs_ShapeEnum kind : {TopAbs_SOLID, TopAbs_SHELL, TopAbs_FACE, TopAbs_WIRE, TopAbs_EDGE, TopAbs_VERTEX}) {
            TopTools_IndexedMapOfShape parts;
            TopExp::MapShapes(shape, kind, parts);
            for (int i = 1; i <= parts.Extent(); ++i) {
                const Handle(BRepCheck_Result) &r = check.Result(parts(i));
                if (r.IsNull())
                    continue;
                for (BRepCheck_ListIteratorOfListOfStatus it(r->Status()); it.More(); it.Next()) {
                    if (it.Value() == BRepCheck_NoError)
                        continue;
                    std::ostringstream name;
                    BRepCheck::Print(it.Value(), name);
                    std::string said = name.str();
                    while (!said.empty() && (said.back() == '\n' || said.back() == ' '))
                        said.pop_back();
                    ++tally[std::string(kinds[kind]) + ": " + said];
                    if (++shown <= 8)
                        add("  %s %d: %s, %s", kinds[kind], i, said.c_str(), where(parts(i)).c_str());
                }
            }
        }
        for (const auto &[what, count] : tally)
            add("  %d x %s", count, what.c_str());
    }
    ShapeAnalysis_Shell shellCheck;
    shellCheck.LoadShells(shape);
    shellCheck.CheckOrientedShells(shape, true);
    int freeEdges = 0;
    if (shellCheck.HasFreeEdges())
        for (TopExp_Explorer e(shellCheck.FreeEdges(), TopAbs_EDGE); e.More(); e.Next())
            if (++freeEdges <= 8)
                add("  edge with a face on one side only: %s", where(e.Current()).c_str());
    add("edges with a face on one side only: %d", freeEdges);
    double edgeWorst = 0, cornerWorst = 0;
    for (TopExp_Explorer e(shape, TopAbs_EDGE); e.More(); e.Next())
        edgeWorst = std::max(edgeWorst, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
    for (TopExp_Explorer v(shape, TopAbs_VERTEX); v.More(); v.Next())
        cornerWorst = std::max(cornerWorst, BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())));
    add("loosest edge %.6g mm, loosest corner %.6g mm", edgeWorst, cornerWorst);
    const bool empty = hasEmptyFace(shape);
    if (empty)
        add("a face of no area");
    const bool sound = soundSolid(shape) && !empty && solids > 0;
    add("sound: %s", sound ? "yes" : "NO");
    return sound;
}

// A body OpenCascade's own check finds fault with, or with a crack (an edge with a face on one side only),
// put right before a join, cut or intersect uses it, the standard way (OpenCascade's Shape Healing, what
// FreeCAD's and Open CASCADE's own "fix shape" run): ShapeFix_Shape first (wires, their order and way
// round, edges and their curves on the faces), then ShapeFix_FixSmallFace for faces narrower than the
// body's own tolerance, which it folds into the faces beside them. An older mesh-to-solid conversion left
// such slivers: a speaker mount came in with 47 flat strips 0.01 mm wide (its edges are 0.05 mm loose),
// one of whose three edges don't meet on the face, so OpenCascade calls the whole body invalid and every
// cut of it was refused as unsound (owner, 2026-11-06). Never past what was there: the body's own loosest
// edge or corner is the most either may move or widen anything, and the fix is kept only if the body comes
// out sound, no looser, and with every corner where one was (within that). On a copy: the body stays as it was, for
// undo. Null if it was sound already, or couldn't be put right this way.
static TopoDS_Shape mended(const TopoDS_Shape &shape, std::string &how) {
    if (shape.IsNull() || soundSolid(shape))
        return {};
    const double own = loosest(shape);
    std::vector<gp_Pnt> corners;
    for (TopExp_Explorer v(shape, TopAbs_VERTEX); v.More(); v.Next())
        corners.push_back(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
    // Sound, no looser, and every corner where one was, within the body's own tolerance (the faces keep
    // their own surfaces, so that is the shape kept). Not by the exact box: 4 s on that speaker mount.
    auto same = [&](const TopoDS_Shape &out) {
        if (out.IsNull() || loosest(out) > own || !soundSolid(out))
            return false;
        for (TopExp_Explorer v(out, TopAbs_VERTEX); v.More(); v.Next()) {
            const gp_Pnt at = BRep_Tool::Pnt(TopoDS::Vertex(v.Current()));
            if (std::none_of(corners.begin(), corners.end(), [&](const gp_Pnt &was) { return was.Distance(at) <= own; }))
                return false;
        }
        return true;
    };
    try {
        ShapeFix_Shape fix(BRepBuilderAPI_Copy(shape, true, false).Shape());
        fix.SetPrecision(own);
        fix.SetMaxTolerance(own);
        fix.Perform();
        TopoDS_Shape out = fix.Shape();
        if (same(out)) {
            how = "its faces' outlines put right";
            return out;
        }
        ShapeFix_FixSmallFace small;
        small.Init(out);
        small.SetPrecision(own);
        small.SetMaxTolerance(own);
        small.Perform();
        out = small.FixShape();
        if (same(out)) {
            int before = 0, after = 0;
            for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
                ++before;
            for (TopExp_Explorer f(out, TopAbs_FACE); f.More(); f.Next())
                ++after;
            char said[160];
            std::snprintf(said, sizeof said, "%d sliver face(s) narrower than its own %.3g mm folded into the faces beside them", before - after, own);
            how = said;
            return out;
        }
    } catch (const Standard_Failure &) {
    }
    return {};
}

// Where a flat face lying square to an extruded wall's direction crosses that wall, the edge is the wall's
// own curve moved onto the face, exactly. OpenCascade works it out like any free-form crossing, by walking
// along it and fitting a curve (IntPatch_Intersection::GeomParamPerfom, IntPatch_ImpPrmIntersection), so a
// cut ending inside a body, or going through one, left a spline wall's edge 0.0013 mm off on a 100 mm gear
// and 0.036 mm off at 10 ft. Each such new edge is given the exact curve, the exact line it is on the wall
// (the wall's own curve at that height) and its exact copy on the face, and only the tolerance it really
// needs; its new corners are put on it. On a copy: the boolean's result can share pieces with the bodies
// that went in, which stay as they were. Null if there was nothing to put right.
static TopoDS_Shape exactSections(const TopoDS_Shape &result, const TopoDS_Shape &first, const TopTools_ListOfShape &tools) {
    TopTools_IndexedMapOfShape old;
    TopExp::MapShapes(first, old);
    for (TopTools_ListIteratorOfListOfShape it(tools); it.More(); it.Next())
        TopExp::MapShapes(it.Value(), old);
    auto unwrap = [](const TopoDS_Face &face) {
        Handle(Geom_Surface) s = BRep_Tool::Surface(face);   // where the face really is
        while (auto t = Handle(Geom_RectangularTrimmedSurface)::DownCast(s))
            s = t->BasisSurface();
        return s;
    };
    // The new edges between such a wall and such a face.
    struct Section { TopoDS_Edge edge; TopoDS_Face wall, flat; };
    std::vector<Section> found;
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(result, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    for (int i = 1; i <= edgeFaces.Extent(); ++i) {
        const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(i));
        if (old.Contains(edge) || BRep_Tool::Degenerated(edge) || edgeFaces(i).Extent() != 2)
            continue;
        TopoDS_Face wall, flat;
        for (TopTools_ListIteratorOfListOfShape f(edgeFaces(i)); f.More(); f.Next()) {
            const TopoDS_Face face = TopoDS::Face(f.Value());
            const Handle(Geom_Surface) s = unwrap(face);
            if (!Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(s).IsNull())
                wall = face;
            else if (!Handle(Geom_Plane)::DownCast(s).IsNull())
                flat = face;
        }
        if (wall.IsNull() || flat.IsNull())
            continue;
        const auto ext = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(unwrap(wall));
        const gp_Pln pln = Handle(Geom_Plane)::DownCast(unwrap(flat))->Pln();
        if (!pln.Axis().Direction().IsParallel(ext->Direction(), 1e-12))
            continue;
        found.push_back({edge, wall, flat});
    }
    if (found.empty())
        return {};
    BRepBuilderAPI_Copy copy(result, false);   // the same curves and surfaces, new edges and corners to change
    const TopoDS_Shape out = copy.Shape();
    TopTools_IndexedMapOfShape oldInOut;        // what the copy holds of the bodies that went in: corners not moved
    {
        TopTools_IndexedMapOfShape inResult;
        TopExp::MapShapes(result, inResult);
        for (int i = 1; i <= inResult.Extent(); ++i)
            if (old.Contains(inResult(i)))
                oldInOut.Add(copy.ModifiedShape(inResult(i)));
    }
    TopTools_IndexedDataMapOfShapeListOfShape cornerEdges;
    TopExp::MapShapesAndUniqueAncestors(out, TopAbs_VERTEX, TopAbs_EDGE, cornerEdges);
    BRep_Builder builder;
    int fixed = 0;
    std::vector<TopoDS_Edge> done;
    for (const Section &found1 : found) {
        const TopoDS_Edge edge = TopoDS::Edge(copy.ModifiedShape(found1.edge));
        const TopoDS_Face wall = TopoDS::Face(copy.ModifiedShape(found1.wall)), flat = TopoDS::Face(copy.ModifiedShape(found1.flat));
        const auto ext = Handle(Geom_SurfaceOfLinearExtrusion)::DownCast(unwrap(wall));
        const gp_Pln pln = Handle(Geom_Plane)::DownCast(unwrap(flat))->Pln();
        const gp_Dir d = ext->Direction();
        const Handle(Geom_Curve) basis = ext->BasisCurve();
        // The wall's curve must lie square to its direction (a sketch's, pushed straight): then at the
        // face's height it is the curve moved there.
        const double f0 = basis->FirstParameter(), f1 = basis->LastParameter();
        auto height = [&](double u) { return basis->Value(u).XYZ().Dot(d.XYZ()); };
        if (Precision::IsInfinite(f0) || Precision::IsInfinite(f1) || std::abs(height(f0) - height(f1)) > 1e-9 || std::abs(height(f0) - height((f0 + f1) / 2)) > 1e-9)
            continue;
        const double t = (pln.Location().XYZ() - basis->Value(f0).XYZ()).Dot(d.XYZ());
        Handle(Geom_Curve) exact = Handle(Geom_Curve)::DownCast(basis->Translated(gp_Vec(d) * t));
        // Its ends: where the edge already is along the wall's curve, read off its place on the wall (the
        // wall's u is the curve's own parameter), not found by projecting its corners onto the curve: on a
        // curve that comes near itself (a figure eight's crossing) a projection lands on the other branch.
        TopoDS_Vertex v0, v1;
        TopExp::Vertices(edge, v0, v1);
        if (v0.IsNull() || v1.IsNull() || v0.IsSame(v1))
            continue;
        double e0, e1;
        const Handle(Geom2d_Curve) wasOnWall = BRep_Tool::CurveOnSurface(edge, wall, e0, e1);
        const Handle(Geom_Curve) was = BRep_Tool::Curve(edge, e0, e1);
        if (wasOnWall.IsNull() || was.IsNull())
            continue;
        double u0 = wasOnWall->Value(e0).X(), u1 = wasOnWall->Value(e1).X();
        // A corner on an upright edge (a straight edge along the wall's sweep, from the tool or the body as
        // drawn): the end is exactly where that edge stands, found from the fitted end by Newton along the
        // curve (a local step: it can't jump to another branch). Four fitted ends meeting at a figure
        // eight's crossing 100 ft out were 0.0024 mm apart; its upright edges were exact.
        auto standing = [&](const TopoDS_Vertex &v, double &u) {
            const int at = cornerEdges.FindIndex(v);
            if (!at)
                return;
            for (TopTools_ListIteratorOfListOfShape e(cornerEdges(at)); e.More(); e.Next()) {
                BRepAdaptor_Curve up(TopoDS::Edge(e.Value()));
                if (up.GetType() != GeomAbs_Line || !up.Line().Direction().IsParallel(d, 1e-12))
                    continue;
                const gp_Lin line = up.Line();
                // where it stands on the face's plane
                const double s = (pln.Location().XYZ() - line.Location().XYZ()).Dot(pln.Axis().Direction().XYZ())
                                 / line.Direction().Dot(pln.Axis().Direction());
                const gp_Pnt target = ElCLib::Value(s, line);
                double w = u;
                for (int k = 0; k < 30; ++k) {
                    gp_Pnt c;
                    gp_Vec d1, d2;
                    exact->D2(w, c, d1, d2);
                    const gp_Vec off(target, c);
                    const double f = off.Dot(d1), fp = d1.SquareMagnitude() + off.Dot(d2);
                    if (fp <= 0)
                        break;
                    const double step = f / fp;
                    w -= step;
                    if (std::abs(step) < 1e-15 * (1 + std::abs(w)))
                        break;
                }
                if (exact->Value(w).Distance(target) < exact->Value(u).Distance(target) + 1e-12)
                    u = w;
                return;
            }
        };
        standing(v0, u0);
        standing(v1, u1);
        const double um = wasOnWall->Value((e0 + e1) / 2).X();
        if (!((u0 < um && um < u1) || (u1 < um && um < u0)))
            continue;
        // And it must really lie along it: its ends and middle near the curve at those parameters, within
        // what the boolean itself says it may be off (its tolerance: 3.3 mm on a 300-point spline at 100 ft).
        const double near = 2 * std::max({BRep_Tool::Tolerance(edge), BRep_Tool::Tolerance(v0), BRep_Tool::Tolerance(v1)}) + 1e-6;
        if (exact->Value(u0).Distance(BRep_Tool::Pnt(v0)) > near || exact->Value(u1).Distance(BRep_Tool::Pnt(v1)) > near
            || exact->Value(um).Distance(was->Value((e0 + e1) / 2)) > near)
            continue;
        // The wall's line for it: (u, t) along the wall's curve, or the other way round if the edge runs back.
        Handle(Geom2d_Line) onWall;
        if (u1 < u0) {
            exact = exact->Reversed();
            u0 = exact->ReversedParameter(u0);
            u1 = exact->ReversedParameter(u1);
            const double a = exact->ReversedParameter(0.0), b = exact->ReversedParameter(1.0);
            onWall = new Geom2d_Line(gp_Pnt2d(a, t), gp_Dir2d(b - a, 0));
        } else {
            onWall = new Geom2d_Line(gp_Pnt2d(0, t), gp_Dir2d(1, 0));
        }
        const Handle(Geom2d_Curve) onFlat = GeomAPI::To2d(exact, pln);
        Handle(Geom_Curve) stored = exact;
        if (!edge.Location().IsIdentity())
            stored = Handle(Geom_Curve)::DownCast(exact->Transformed(edge.Location().Transformation().Inverted()));
        const double tiny = Precision::Confusion();
        Handle(BRep_TEdge)::DownCast(edge.TShape())->Tolerance(tiny);
        builder.UpdateEdge(edge, stored, tiny);
        builder.UpdateEdge(edge, onWall, wall, tiny);
        builder.UpdateEdge(edge, onFlat, flat, tiny);
        builder.Range(edge, u0, u1);
        builder.SameRange(edge, true);
        builder.SameParameter(edge, true);
        for (const auto &[v, u] : {std::pair{v0, u0}, std::pair{v1, u1}})
            if (!oldInOut.Contains(v)) {
                Handle(BRep_TVertex)::DownCast(v.TShape())->Tolerance(tiny);
                builder.UpdateVertex(v, exact->Value(u).Transformed(v.Location().Transformation().Inverted()), tiny);
            }
        done.push_back(edge);
        ++fixed;
    }
    if (!fixed)
        return {};
    // What each really needs now: the edge its pieces' spread, its corners the ends of everything at them.
    for (const TopoDS_Edge &edge : done) {
        double spread = 0;
        ShapeAnalysis_Edge().CheckSameParameter(edge, spread);
        Handle(BRep_TEdge)::DownCast(edge.TShape())->Tolerance(std::max(Precision::Confusion(), spread));
    }
    BRepLib::UpdateTolerances(out, false);
    // Only ever tighter than the boolean's own: anything else means one wasn't what it seemed.
    if (loosest(out) > loosest(result) || !BRepCheck_Analyzer(out).IsValid()) {
        engineLog("engine: %d crossing edge(s) made exact came out no tighter; the boolean's own kept\n", fixed);
        return {};
    }
    engineLog("engine: %d crossing edge(s) of flat faces through extruded walls made exact\n", fixed);
    return out;
}

// For the window's log when a result is refused as loose: its loosest edges (up to five), what kind of
// curve each is, the two kinds of face it lies between, and where it runs. So a refusal can be traced.
static void logLoose(const char *which, const TopoDS_Shape &shape, double allowed) {
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
    std::vector<std::pair<double, int>> loose;
    for (int i = 1; i <= edgeFaces.Extent(); ++i)
        if (const double t = BRep_Tool::Tolerance(TopoDS::Edge(edgeFaces.FindKey(i))); t > allowed)
            loose.push_back({t, i});
    std::sort(loose.rbegin(), loose.rend());
    static const char *const kinds[] = {"plane", "cylinder", "cone", "sphere", "torus", "bezier", "bspline", "revolution", "extrusion", "offset", "other"};
    for (std::size_t k = 0; k < loose.size() && k < 5; ++k) {
        const TopoDS_Edge edge = TopoDS::Edge(edgeFaces.FindKey(loose[k].second));
        std::string between;
        for (TopTools_ListIteratorOfListOfShape f(edgeFaces(loose[k].second)); f.More(); f.Next())
            between += std::string(between.empty() ? "" : "/") + kinds[std::min(10, int(BRepAdaptor_Surface(TopoDS::Face(f.Value()), false).GetType()))];
        TopoDS_Vertex a, b;
        TopExp::Vertices(edge, a, b);
        const gp_Pnt p = a.IsNull() ? gp_Pnt() : BRep_Tool::Pnt(a), q = b.IsNull() ? gp_Pnt() : BRep_Tool::Pnt(b);
        engineLog("engine:   %s: loose edge %.4g mm, %s, between %s, (%.3f %.3f %.3f) to (%.3f %.3f %.3f)\n", which, loose[k].first,
                     BRepAdaptor_Curve(edge).GetType() == GeomAbs_Line ? "line" : BRepAdaptor_Curve(edge).GetType() == GeomAbs_Circle ? "circle" : "free-form",
                     between.c_str(), p.X(), p.Y(), p.Z(), q.X(), q.Y(), q.Z());
    }
    if (loose.size() > 5)
        engineLog("engine:   and %zu more\n", loose.size() - 5);
    TopTools_IndexedDataMapOfShapeListOfShape cornerEdges;
    TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_EDGE, cornerEdges);
    int shown = 0;
    for (int i = 1; i <= cornerEdges.Extent() && shown < 5; ++i) {
        const TopoDS_Vertex v = TopoDS::Vertex(cornerEdges.FindKey(i));
        if (BRep_Tool::Tolerance(v) <= allowed)
            continue;
        std::string kinds2;
        for (TopTools_ListIteratorOfListOfShape e(cornerEdges(i)); e.More(); e.Next()) {
            const GeomAbs_CurveType t = BRepAdaptor_Curve(TopoDS::Edge(e.Value())).GetType();
            kinds2 += std::string(kinds2.empty() ? "" : "/") + (t == GeomAbs_Line ? "line" : t == GeomAbs_Circle ? "circle" : "free-form");
        }
        const gp_Pnt p = BRep_Tool::Pnt(v);
        engineLog("engine:   %s: loose corner %.4g mm, where %s meet, at (%.3f %.3f %.3f)\n", which, BRep_Tool::Tolerance(v), kinds2.c_str(), p.X(), p.Y(), p.Z());
        ++shown;
    }
}

// A point inside a solid, a hair in from one of its faces (where the face really is, not in a hole
// of it), checked against the solid itself. False if none was found.
static bool pointInside(const TopoDS_Shape &solid, gp_Pnt &out) {
    Bnd_Box box;
    BRepBndLib::Add(solid, box);
    if (box.IsVoid())
        return false;
    const double in = std::max(1e-4, 1e-6 * std::sqrt(box.SquareExtent()));
    for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next()) {
        const TopoDS_Face face = TopoDS::Face(f.Current());
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
        for (const double fu : {0.5, 0.25, 0.75})
            for (const double fv : {0.5, 0.25, 0.75}) {
                const double u = u0 + (u1 - u0) * fu, v = v0 + (v1 - v0) * fv;
                if (BRepClass_FaceClassifier(face, gp_Pnt2d(u, v), Precision::Confusion()).State() != TopAbs_IN)
                    continue;
                GeomLProp_SLProps props(surface, u, v, 1, Precision::Confusion());
                if (!props.IsNormalDefined())
                    continue;
                gp_Dir n = props.Normal();
                if (face.Orientation() == TopAbs_REVERSED)
                    n.Reverse();
                const gp_Pnt p = props.Value().Translated(-gp_Vec(n) * in);   // outward normal: step back in
                if (BRepClass3d_SolidClassifier(solid, p, Precision::Confusion()).State() == TopAbs_IN) {
                    out = p;
                    return true;
                }
            }
    }
    return false;
}

// A face's exact surface (plane, cylinder, cone, sphere or torus; else Other), its plane's normal out of the solid.

// Shared by exactShape and the triangles handed to Lite (shapeTriangles, 2026-12-01).
// Points spread over a face on its own surface, with the normal out of the body at each (recognizeSurface,
// 2026-12-03): a grid over its surface's parameters, only those inside the face kept (finer when few are).
std::vector<std::array<double, 6>> sampleFacePoints(const TopoDS_Face &f, bool coarse) {
    std::vector<std::array<double, 6>> out;
    const BRepAdaptor_Surface a(f);
    double u0, u1, v0, v1;
    BRepTools::UVBounds(f, u0, u1, v0, v1);
    BRepTopAdaptor_FClass2d inside(f, 1e-9);
    const bool turned = f.Orientation() == TopAbs_REVERSED;
    // Lines across the face both ways, each dense along itself (400 points) and 20 of them (more when few
    // land inside), so a face pushed or turned along one way still has its section closely covered.
    for (const int lines : coarse ? std::vector<int>{6, 24} : std::vector<int>{20, 80}) {
        out.clear();
        const int along = coarse ? 40 : 400;
        std::vector<std::pair<double, double>> uv;
        for (int i = 0; i <= lines; ++i)
            for (int j = 0; j <= along; ++j) {
                uv.push_back({u0 + (u1 - u0) * i / lines, v0 + (v1 - v0) * j / along});
                uv.push_back({u0 + (u1 - u0) * j / along, v0 + (v1 - v0) * i / lines});
            }
        for (const auto &[u, v] : uv) {
            if (inside.Perform(gp_Pnt2d(u, v)) != TopAbs_IN)
                continue;
            gp_Pnt p;
            gp_Vec du, dv;
            a.D1(u, v, p, du, dv);
            gp_Vec n = du.Crossed(dv);
            if (n.Magnitude() < 1e-12)
                continue;
            n.Normalize();
            if (turned)
                n.Reverse();
            out.push_back({p.X(), p.Y(), p.Z(), n.X(), n.Y(), n.Z()});
        }
        if (out.size() >= (coarse ? 30u : 200u))
            break;
    }
    return out;
}

ExactSurface exactSurfaceOf(const TopoDS_Face &face) {
    const auto put = [](double *to, const gp_XYZ &v) { to[0] = v.X(), to[1] = v.Y(), to[2] = v.Z(); };
    ExactSurface s;
    try {
        const BRepAdaptor_Surface a(face);
        switch (a.GetType()) {
        case GeomAbs_Plane: {
            const gp_Pln p = a.Plane();
            gp_Dir n = p.Axis().Direction();
            if (!p.Position().Direct())   // a mirrored frame: its surface normal is the other way
                n.Reverse();
            if (face.Orientation() == TopAbs_REVERSED)
                n.Reverse();
            s.kind = ExactSurface::Plane;
            put(s.c, p.Location().XYZ());
            put(s.d, n.XYZ());
            break;
        }
        case GeomAbs_Cylinder: {
            const gp_Cylinder c = a.Cylinder();
            s.kind = ExactSurface::Cylinder;
            put(s.c, c.Location().XYZ());
            put(s.d, c.Axis().Direction().XYZ());
            s.r = c.Radius();
            break;
        }
        case GeomAbs_Cone: {
            const gp_Cone c = a.Cone();
            gp_Dir d = c.Axis().Direction();
            if (c.SemiAngle() < 0)
                d.Reverse();
            s.kind = ExactSurface::Cone;
            put(s.c, c.Apex().XYZ());
            put(s.d, d.XYZ());
            s.half = std::abs(c.SemiAngle());
            break;
        }
        case GeomAbs_Sphere: {
            const gp_Sphere c = a.Sphere();
            s.kind = ExactSurface::Sphere;
            put(s.c, c.Location().XYZ());
            s.r = c.Radius();
            break;
        }
        case GeomAbs_Torus: {
            const gp_Torus c = a.Torus();
            s.kind = ExactSurface::Torus;
            put(s.c, c.Location().XYZ());
            put(s.d, c.Axis().Direction().XYZ());
            s.R = c.MajorRadius();
            s.r = c.MinorRadius();
            break;
        }
        case GeomAbs_SurfaceOfRevolution: {
            // A circle turned about an axis in its own plane is a torus (2026-12-05): Fit Curved Surfaces makes its
            // rounds that way (meshsolid's surfaceOf, so the seam falls on the tube's far side). Told as one, both
            // engines measure it as the true torus; anything else turned stays Other.
            const Handle(Adaptor3d_Curve) basis = a.BasisCurve();
            if (basis->GetType() != GeomAbs_Circle)
                break;
            const gp_Circ circle = basis->Circle();
            const gp_Ax1 axis = a.AxeOfRevolution();
            const gp_XYZ d = axis.Direction().XYZ(), n = circle.Axis().Direction().XYZ();
            const gp_XYZ toCentre = circle.Location().XYZ() - axis.Location().XYZ();
            const double along = toCentre.Dot(d);
            const gp_XYZ foot = axis.Location().XYZ() + d * along;
            const double R = (circle.Location().XYZ() - foot).Modulus(), r = circle.Radius();
            const double tol = 1e-9 * std::max(1.0, R + r);
            if (!(R > tol) || std::abs(n.Dot(d)) > 1e-9 || std::abs(toCentre.Dot(n)) > tol)
                break;
            s.kind = ExactSurface::Torus;
            put(s.c, foot);
            put(s.d, d);
            s.R = R;
            s.r = r;
            break;
        }
        default:
            break;
        }
    } catch (const Standard_Failure &) {
    }
    return s;
}

// One hole's threaded insert, low poly, on the Z axis from the hole's start end (X its seam), made once a size:
// a round block a little wider than the thread reaches, less the bore (and any clearance bore) and the grooves
// (thread::grooveTriangles, 12 steps a turn), by Manifold. Drawn without its outer wall or a closed end (the
// body's own faces are there); at an open end only out to the hole's own size (the body's face beyond), the
// block stepped in 0.01 mm below it.
static std::shared_ptr<const Mesh> threadInsertMesh(const ThreadSite &site, const ThreadCut &c, bool &fresh, ThreadInsertCache &cache) {
    std::string key;
    char b[64];
    for (const double v : {double(c.modeled), site.radius, site.length, double(site.openStart), double(site.openEnd), c.radiusTo, c.pitch, double(c.starts),
                           double(c.leftHand), c.from, c.to, c.boreRadius, c.boreTopRadius, c.headTo, c.clearRadius,
                           double(c.stops[0]), c.stopAt[0], c.stopFade[0], double(c.stops[1]), c.stopAt[1], c.stopFade[1]}) {
        std::snprintf(b, sizeof b, "%.9g,", v);
        key += b;
    }
    for (const auto &q : c.profile) {
        std::snprintf(b, sizeof b, "%.9g:%.9g,", q.x, q.y);
        key += b;
    }
    if (const auto it = cache.find(key); it != cache.end())
        return it->second;
    fresh = true;
    ThreadSite s = site;
    s.axisPoint[0] = s.axisPoint[1] = s.axisPoint[2] = 0;
    s.axisDir[0] = s.axisDir[1] = 0, s.axisDir[2] = 1;
    s.seamDir[0] = 1, s.seamDir[1] = s.seamDir[2] = 0;
    const double len = s.length, lead = c.pitch * std::max(1, c.starts);
    const double past0 = s.openStart ? -1 : 0, past1 = s.openEnd ? len + 1 : len;
    const double from = std::max(0.0, c.from), to = std::min(len, c.to > 0 ? c.to : len);
    const bool bored = c.boredToStart();
    // The quick preview's grooves know no tooth stop: they start where the tooth does (square there; the exact
    // tapered end drawn moments later). Cut from the open end, Start showed no change (owner, 2026-12-10).
    double trimFrom = from < 1e-7 && s.openStart ? -lead : bored ? from - lead : from < 1e-7 ? (c.reachEnd[0] ? 0.0 : kThreadShort * c.pitch) : from;
    if (c.stops[0] && c.reachEnd[0])
        trimFrom = std::max(trimFrom, c.stopAt[0]);
    const double trimTo = to > len - 1e-7 && s.openEnd ? len + lead : to > len - 1e-7 ? (c.reachEnd[1] ? to : to - kThreadShort * c.pitch) : to;
    if (!c.modeled) {   // CNC: no grooves to draw quickly; the exact build (no grooves either) is quick itself
        engineLog("thread: instant: CNC thread, nothing modelled: none\n");
        return nullptr;
    }
    double rOut = 0;
    for (const auto &p : c.profile)
        rOut = std::max(rOut, p.x);
    const double reach = std::max(rOut, s.radius) + 0.5;
    const int round = int(std::lround(32 * previewDensity()));
    const auto cylinder = [&](double r, double z0, double z1) {
        return manifold::Manifold::Cylinder(z1 - z0, r, -1, round).Translate({0, 0, z0});
    };
    manifold::Manifold cutter;
    if (c.stops[0] || c.stops[1]) {
        // A tooth that stops (the Thread tool's Taper and Extending, Fit's): Lite's shapes for it, its tapered ends
        // and the grooves' floor on past them as they'll be made (owner, 2026-12-10: cut off flat at Start, the
        // quick look showed a thin sliver of tooth running round to nothing, or the crest's size above Start).
        std::string whyQuick;
        cutter = lite::threadCutter(s, c, whyQuick);
        if (cutter.IsEmpty()) {
            engineLog("thread: instant: its tooth's stops couldn't be drawn (%s): none\n", whyQuick.c_str());
            return nullptr;
        }
    } else {
        cutter = cylinder(c.radiusTo > 0 ? c.radiusTo : s.radius, past0, past1);
        if (bored)
            cutter = cutter + cylinder(c.boreRadius, past0, from);
        const thread::GrooveMesh grooves = thread::grooveTriangles(s, c, trimFrom, trimTo, 0, rOut * (1 - std::cos(M_PI / (12 * previewDensity()))));
        for (const thread::Triangles &t : grooves.starts)
            cutter = cutter + manifoldOf(t).TrimByPlane({0, 0, 1}, trimFrom).TrimByPlane({0, 0, -1}, -trimTo);
    }
    const double step = 0.01;
    const manifold::Manifold clip = cylinder(s.radius * 1.002 + 0.02, -1, len + 1) +
                                    cylinder(reach + 1, s.openStart ? step : -1, s.openEnd ? len - step : len + 1);
    const manifold::Manifold insert = (cylinder(reach, 0, len) - cutter) ^ clip;
    if (insert.Status() != manifold::Manifold::Error::NoError || insert.NumTri() == 0)
        return nullptr;
    const double wallTol = reach * (1 - std::cos(M_PI / round)) + 1e-4;
    Mesh made = meshOfManifold(insert, [&](double x, double y, double z) {
        return std::hypot(x, y) > reach - wallTol || (!s.openStart && std::abs(z) < 1e-6) || (!s.openEnd && std::abs(z - len) < 1e-6);
    }, 40);   // 30 degrees a step round: not a sharp edge
    // No lines at or past the hole's own size: the insert's cap reaches a hair past the rim (to cover it), and its
    // rim drew a second ring beside the body's own (owner, 2026-11-20: "a ring as in an actual edge / line").
    {
        const double rim = s.radius * (1 - 1e-3);
        std::vector<std::vector<float>> kept;
        for (auto &line : made.edges) {
            bool outside = true;
            for (std::size_t i = 0; i + 2 < line.size() && outside; i += 3)
                outside = std::hypot(line[i], line[i + 1]) >= rim;
            if (!outside)
                kept.push_back(std::move(line));
        }
        made.edges = std::move(kept);
    }
    auto mesh = std::make_shared<const Mesh>(std::move(made));
    if (cache.size() > 32)
        cache.clear();
    cache[key] = mesh;
    return mesh;
}

} // namespace (the shared one below is declared in steptriangles.h)

// Thread's instant hole preview (owner, 2026-11-20: a hole on screen in under 0.25 s, 54 holes in under 1 s), one code
// for both engines (2026-12-11, owner: TrueCurve (Lite) gets it too, as fast as can be on low hardware): `shown` (the
// body as drawn) with each picked hole's wall taken out and a low poly threaded insert in its place, made once a size
// (`cache`) and moved to each hole. `sites[i]`: cut i's hole as the engine read it. False: not this way (a shaft, a
// bore past the hole's own size): the engine works the preview out in full instead.
bool threadInstantMesh(const std::vector<ThreadSite> &sites, const std::vector<ThreadCut> &cuts, const Mesh &shown, Mesh &out,
                       ThreadInsertCache &cache) {
    const auto t0 = std::chrono::steady_clock::now();
    if (sites.size() != cuts.size())
        return false;
    struct One {
        ThreadSite s;
        const ThreadCut *c;
        std::shared_ptr<const Mesh> insert;
    };
    std::vector<One> ones;
    std::size_t made = 0;
    std::vector<ThreadCut> own(cuts);   // Extending's tooth ends set from each site (engine.h)
    ones.reserve(own.size());
    for (std::size_t i = 0; i < own.size(); ++i) {
        ThreadCut &c = own[i];
        const ThreadSite &s = sites[i];
        if (c.profile.size() < 3 || c.pitch <= 0)
            return false;
        if (!s.internal || c.radiusTo > s.radius + 1e-7 || (c.boreRadius > s.radius + 1e-7 && c.from > 1e-7) ||
            (c.boreTopRadius > 0 && c.from > 1e-7) || c.clearRadius > 0 || (c.headTo > 0 && c.headTo < c.from - 1e-7))
            return false;
        threadTaperEnds(c, s);
        bool fresh = false;
        ones.push_back({s, &c, threadInsertMesh(s, c, fresh, cache)});
        if (!ones.back().insert)
            return false;
        made += fresh;
    }
    // The body as drawn, less the picked walls (their triangles, and the lines and corners on them).
    std::set<int> gone;
    for (const One &o : ones)
        gone.insert(o.c->face);
    const auto onAWall = [&](float x, float y, float z) {
        for (const One &o : ones) {
            const double v[3] = {x - o.s.axisPoint[0], y - o.s.axisPoint[1], z - o.s.axisPoint[2]};
            const double along = v[0] * o.s.axisDir[0] + v[1] * o.s.axisDir[1] + v[2] * o.s.axisDir[2];
            if (along < -1e-3 || along > o.s.length + 1e-3)
                continue;
            const double off2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2] - along * along;
            if (std::abs(std::sqrt(std::max(0.0, off2)) - o.s.radius) < 1e-3)
                return true;
        }
        return false;
    };
    out = Mesh();
    out.positions = shown.positions;
    out.normals = shown.normals;
    out.faceCount = shown.faceCount;
    for (std::size_t t = 0; t < shown.triangleFace.size() && t * 3 + 2 < shown.indices.size(); ++t)
        if (!gone.count(int(shown.triangleFace[t]))) {
            out.indices.insert(out.indices.end(), shown.indices.begin() + long(t * 3), shown.indices.begin() + long(t * 3 + 3));
            out.triangleFace.push_back(shown.triangleFace[t]);
        }
    for (const auto &line : shown.edges) {
        bool all = true;
        for (std::size_t i = 0; i + 2 < line.size() && all; i += 3)
            all = onAWall(line[i], line[i + 1], line[i + 2]);
        if (!all)
            out.edges.push_back(line);
    }
    if (shown.edges.empty()) {
        for (std::size_t i = 0; i + 5 < shown.edgeLines.size(); i += 6)
            if (!(onAWall(shown.edgeLines[i], shown.edgeLines[i + 1], shown.edgeLines[i + 2]) &&
                  onAWall(shown.edgeLines[i + 3], shown.edgeLines[i + 4], shown.edgeLines[i + 5])))
                out.edgeLines.insert(out.edgeLines.end(), shown.edgeLines.begin() + long(i), shown.edgeLines.begin() + long(i + 6));
    }
    for (std::size_t i = 0; i + 2 < shown.points.size(); i += 3)
        if (!onAWall(shown.points[i], shown.points[i + 1], shown.points[i + 2]))
            out.points.insert(out.points.end(), shown.points.begin() + long(i), shown.points.begin() + long(i + 3));
    // Each hole's insert moved into place, its triangles the hole's face (hover lands on what was picked).
    const gp_Ax3 home(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
    for (const One &o : ones) {
        gp_Trsf move;
        move.SetDisplacement(home, gp_Ax3(gp_Pnt(o.s.axisPoint[0], o.s.axisPoint[1], o.s.axisPoint[2]),
                                          gp_Dir(o.s.axisDir[0], o.s.axisDir[1], o.s.axisDir[2]), gp_Dir(o.s.seamDir[0], o.s.seamDir[1], o.s.seamDir[2])));
        const Mesh &m = *o.insert;
        const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
        for (std::size_t i = 0; i + 2 < m.positions.size(); i += 3) {
            const gp_Pnt q = gp_Pnt(m.positions[i], m.positions[i + 1], m.positions[i + 2]).Transformed(move);
            const gp_Vec n = gp_Vec(m.normals[i], m.normals[i + 1], m.normals[i + 2]).Transformed(move);
            out.positions.insert(out.positions.end(), {float(q.X()), float(q.Y()), float(q.Z())});
            out.normals.insert(out.normals.end(), {float(n.X()), float(n.Y()), float(n.Z())});
        }
        for (const std::uint32_t i : m.indices)
            out.indices.push_back(base + i);
        out.triangleFace.insert(out.triangleFace.end(), m.indices.size() / 3, std::uint32_t(o.c->face));
        for (const auto &line : m.edges) {
            std::vector<float> moved;
            for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
                const gp_Pnt q = gp_Pnt(line[i], line[i + 1], line[i + 2]).Transformed(move);
                moved.insert(moved.end(), {float(q.X()), float(q.Y()), float(q.Z())});
            }
            out.edges.push_back(std::move(moved));
        }
    }
    if (!out.edges.empty() || !shown.edges.empty()) {
        out.edgeLines.clear();
        for (const auto &line : out.edges)
            for (std::size_t i = 3; i + 2 < line.size(); i += 3)
                out.edgeLines.insert(out.edgeLines.end(), line.begin() + long(i) - 3, line.begin() + long(i) + 3);
    }
    for (int k = 0; k < 3; ++k) {
        out.min[k] = shown.min[k];
        out.max[k] = shown.max[k];
    }
    engineLog("thread: instant: %zu hole(s), %zu insert(s) made, %zu triangles, in %.3f s\n", ones.size(), made, out.indices.size() / 3,
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
    giveMemoryBack("the hole preview");
    return true;
}

namespace {

class HeavyEngine final : public GeometryEngine {
public:
    // The exact shape of a body (stepTriangles: Lite's Import STEP reads through this engine, then lets it go).
    const TopoDS_Shape &shapeOf(BodyId body) const { return m_bodies.at(body); }
    // The file format of an imported mesh's source triangles (Sources, below), for the Lite engine's own (meshSourceBytes).
    static std::string writeSource(const meshsolid::Mesh &mesh) { return Sources::write(mesh); }
    static std::shared_ptr<const meshsolid::Mesh> readSource(const std::string &bytes) { return Sources::read(bytes); }
    std::string name() const override { return "Heavy (OpenCascade)"; }

    BodyId box(double x, double y, double z) override {
        return keep(BRepPrimAPI_MakeBox(x, y, z).Shape());
    }

    BodyId extrude(const Profile &profile, double height) override {
        try {
            TopoDS_Face face;
            for (std::size_t i = 0; i < profile.loops.size(); ++i) {
                BRepBuilderAPI_MakePolygon polygon;
                for (const auto &p : profile.loops[i])
                    polygon.Add(gp_Pnt(p.x, p.y, 0));
                polygon.Close();
                TopoDS_Wire wire = polygon.Wire();
                if (i == 0) {
                    face = BRepBuilderAPI_MakeFace(wire, true).Face();
                } else {
                    wire.Reverse();
                    face = BRepBuilderAPI_MakeFace(face, wire).Face();
                }
            }
            return keep(BRepPrimAPI_MakePrism(face, gp_Vec(0, 0, height)).Shape());
        } catch (const Standard_Failure &) {
            return 0;
        }
    }

    BodyId extrudeOn(const Profile &profile, const Placement &place, double from, double to, double taper) override {
        m_whyNot.clear();
        if (std::abs(to - from) < 1e-9)
            return 0;
        std::string where;                              // the piece being made, for the failure log
        try {
            const gp_Vec x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]);
            const gp_Vec n = x.Crossed(y).Normalized();
            const TopoDS_Face face = profileFace(profile, place, from, where);
            if (face.IsNull())
                return 0;
            where = "pushing the face";
            return pushed(face, n, from, to, taper);
        } catch (const Standard_Failure &failure) {
            engineLog("engine: extrude not made: %s (at %s)\n", failure.GetMessageString(), where.c_str());
            m_whyNot = "the profile couldn't be made into a solid";
            return 0;
        }
    }

    // Revolve (GB-098): the profile's face, the very one extrudeOn pushes (profileFace, on its plane), turned
    // about an axis lying in that plane from `from` to `to` degrees (right-handed about `axisDir`). A whole
    // turn (360) is made closed, with no seam face. 0 and whyNot() if it can't be made.
    BodyId revolveOn(const Profile &profile, const Placement &place, const double axisPoint[3], const double axisDir[3],
                     double from, double to) override {
        m_whyNot.clear();
        if (std::abs(to - from) < 1e-9)
            return 0;
        std::string where;
        try {
            const TopoDS_Face face = wholeCircles(profileFace(profile, place, 0, where));
            if (face.IsNull())
                return 0;
            where = "turning the face";
            const gp_Ax1 axis(gp_Pnt(axisPoint[0], axisPoint[1], axisPoint[2]), gp_Dir(axisDir[0], axisDir[1], axisDir[2]));
            const double lo = std::min(from, to), span = std::abs(to - from);
            TopoDS_Shape start = face;
            if (std::abs(lo) > 1e-12) {
                gp_Trsf turn;
                turn.SetRotation(axis, lo * M_PI / 180);
                start = BRepBuilderAPI_Transform(face, turn, true).Shape();
            }
            BRepPrimAPI_MakeRevol make = span >= 360 - 1e-9 ? BRepPrimAPI_MakeRevol(start, axis)
                                                             : BRepPrimAPI_MakeRevol(start, axis, span * M_PI / 180);
            make.Build();
            if (!make.IsDone()) {
                m_whyNot = "the profile couldn't be turned into a solid";
                return 0;
            }
            return keep(make.Shape());
        } catch (const Standard_Failure &failure) {
            engineLog("engine: revolve not made: %s (at %s)\n", failure.GetMessageString(), where.c_str());
            m_whyNot = "the profile couldn't be turned into a solid";
            return 0;
        }
    }

    // The profile's face with each whole circle (two halves, as profileFace makes it) one closed edge (2026-12-04):
    // turned, the halves made two faces with circles between them (a torus of two halves); Fusion and Lite make one.
    // The face as it was when there's none, or the face can't be made again.
    static TopoDS_Face wholeCircles(const TopoDS_Face &face) {
        if (face.IsNull())
            return face;
        const Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
        std::vector<TopoDS_Wire> wires;
        bool changed = false;
        for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
            const TopoDS_Wire wire = TopoDS::Wire(w.Current());
            std::vector<TopoDS_Edge> edges;
            for (TopExp_Explorer e(wire, TopAbs_EDGE); e.More(); e.Next())
                edges.push_back(TopoDS::Edge(e.Current()));
            if (edges.size() == 2) {
                const BRepAdaptor_Curve a(edges[0]), b(edges[1]);
                if (a.GetType() == GeomAbs_Circle && b.GetType() == GeomAbs_Circle) {
                    const gp_Circ ca = a.Circle(), cb = b.Circle();
                    if (ca.Location().Distance(cb.Location()) < 1e-9 && std::abs(ca.Radius() - cb.Radius()) < 1e-9) {
                        // One circle the way the wire runs: its first half's direction at its start.
                        gp_Pnt p;
                        gp_Vec t;
                        a.D1(a.FirstParameter(), p, t);
                        if (edges[0].Orientation() == TopAbs_REVERSED)
                            a.D1(a.LastParameter(), p, t), t.Reverse();
                        const gp_Dir up = ca.Axis().Direction();
                        const gp_Vec out(ca.Location(), p);
                        const bool ccw = out.Crossed(t).Dot(gp_Vec(up)) > 0;
                        gp_Ax2 ax(ca.Location(), ccw ? up : up.Reversed(), gp_Dir(out));
                        const TopoDS_Edge one = BRepBuilderAPI_MakeEdge(gp_Circ(ax, ca.Radius())).Edge();
                        wires.push_back(BRepBuilderAPI_MakeWire(one).Wire());
                        changed = true;
                        continue;
                    }
                }
            }
            wires.push_back(wire);
        }
        if (!changed)
            return face;
        BRepBuilderAPI_MakeFace make(surf, wires[0], true);
        for (std::size_t i = 1; i < wires.size() && make.IsDone(); ++i)
            make.Add(wires[i]);
        if (!make.IsDone())
            return face;
        ShapeFix_Face fix(make.Face());
        fix.Perform();
        const TopoDS_Face made = fix.Face();
        GProp_GProps was, now;
        BRepGProp::SurfaceProperties(face, was);
        BRepGProp::SurfaceProperties(made, now);
        return std::abs(was.Mass() - now.Mass()) < 1e-6 * std::max(1.0, std::abs(was.Mass())) ? made : face;
    }

    // The profile as one flat face on its plane, moved `from` along the plane's normal (GB-098: taken out of
    // extrudeOn unchanged, so Extrude and Revolve start from the very same face: arcs, curves and corners made
    // one way). Null and whyNot() if it can't be made; `where` names the piece being made for the failure log.
    // A Standard_Failure is left to the caller, which logs it with `where`.
    TopoDS_Face profileFace(const Profile &profile, const Placement &place, double from, std::string &where) {
        const gp_Pnt o(place.origin[0], place.origin[1], place.origin[2]);
        const gp_Vec x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]);
        const gp_Vec n = x.Crossed(y).Normalized();
        auto area = [](const std::vector<Point2> &loop) {
            double a = 0;
            for (std::size_t i = 0; i < loop.size(); ++i) {
                const Point2 &p = loop[i], &q = loop[(i + 1) % loop.size()];
                a += p.x * q.y - q.x * p.y;
            }
            return a / 2;
        };
        TopoDS_Face face;
        for (std::size_t i = 0; i < profile.loops.size(); ++i) {
            const std::vector<Point2> &loop = profile.loops[i];
            if (loop.size() < 3)
                continue;
            const std::size_t count = loop.size();
            // What step k lies on: a circle (one true arc for a run of steps: a circle's quarter as a few
            // hundred flats made every cut through it slow), one of the sketch's other curves (one
            // smooth edge for a run), or nothing (a straight line).
            const bool curved = i < profile.centres.size() && profile.centres[i].size() == count;
            auto centreOf = [&](std::size_t k) -> const Point2 * {
                if (!curved)
                    return nullptr;
                const Point2 &c = profile.centres[i][k % count];
                return std::isnan(c.x) ? nullptr : &c;
            };
            const bool sized = curved && i < profile.radii.size() && profile.radii[i].size() == count;
            auto sizeOf = [&](std::size_t k) { return sized ? profile.radii[i][k % count] : std::nan(""); };
            const bool tagged = i < profile.onCurve.size() && profile.onCurve[i].size() == count && profile.along[i].size() == count;
            auto curveOf = [&](std::size_t k) { return tagged ? profile.onCurve[i][k % count] : -1; };
            auto alongOf = [&](std::size_t k) { return profile.along[i][k % count]; };
            auto same = [](const Point2 *a, const Point2 *b) {
                return a && b && std::abs(a->x - b->x) < 1e-9 && std::abs(a->y - b->y) < 1e-9;
            };
            // Step k carries on what step k - 1 was on.
            auto continues = [&](std::size_t k) {
                const std::size_t prev = k + count - 1;
                // on one curve, to a ten-thousandth of a drawn step: a point the finder joined with a near copy's
                // (two curves 0.0001 mm apart share their points) sits a hair off this curve's own sample, and
                // its place comes out k - 0.000004 from one step and k from the next
                if (curveOf(k) >= 0)
                    return curveOf(k) == curveOf(prev) && std::abs(alongOf(prev).second - alongOf(k).first) < 1e-4;
                // one circle: its centre, and its radius when known (circles round one centre, as a thread's)
                return curveOf(prev) < 0 && same(centreOf(k), centreOf(prev))
                    && !(std::abs(sizeOf(k) - sizeOf(prev)) > 1e-9);
            };
            // Start where one run ends, so no arc or curve is cut in two at the loop's seam.
            std::size_t start = 0;
            for (std::size_t k = 0; k < count; ++k)
                if (!continues(k)) {
                    start = k;
                    break;
                }
            struct Run { std::size_t first, steps; int curve; const Point2 *centre; double a, b; };
            std::vector<Run> runs;
            for (std::size_t k = 0; k < count;) {
                Run r{start + k, 1, curveOf(start + k), centreOf(start + k), 0, 0};
                while ((r.curve >= 0 || r.centre) && k + r.steps < count && continues(start + k + r.steps))
                    ++r.steps;
                if (r.curve >= 0) {
                    const Profile::Curve &c = profile.curves[std::size_t(r.curve)];
                    r.a = c.shift + c.scale * alongOf(r.first).first;
                    r.b = c.shift + c.scale * alongOf(r.first + r.steps - 1).second;
                }
                runs.push_back(r);
                k += r.steps;
            }
            // The sketch's curves, flat (built once per loop as they come up).
            std::map<int, Handle(Geom2d_Curve)> flatCurves;
            auto flatCurve = [&](int index) -> Handle(Geom2d_Curve) {
                auto &slot = flatCurves[index];
                if (!slot.IsNull())
                    return slot;
                const Profile::Curve &c = profile.curves[std::size_t(index)];
                if (c.ellipse) {
                    const gp_Dir2d along(c.major.x - c.centre.x, c.major.y - c.centre.y);
                    const gp_Ax22d axes(gp_Pnt2d(c.centre.x, c.centre.y), along, gp_Dir2d(-along.Y(), along.X()));
                    slot = new Geom2d_Ellipse(axes, std::hypot(c.major.x - c.centre.x, c.major.y - c.centre.y), c.minor);
                    return slot;
                }
                TColgp_Array1OfPnt2d poles(1, int(c.poles.size()));
                for (std::size_t p = 0; p < c.poles.size(); ++p)
                    poles(int(p) + 1) = gp_Pnt2d(c.poles[p].x, c.poles[p].y);
                TColStd_Array1OfReal knots(1, int(c.knots.size()));
                TColStd_Array1OfInteger mults(1, int(c.mults.size()));
                for (std::size_t q = 0; q < c.knots.size(); ++q) {
                    knots(int(q) + 1) = c.knots[q];
                    mults(int(q) + 1) = c.mults[q];
                }
                if (c.weights.empty()) {
                    slot = new Geom2d_BSplineCurve(poles, knots, mults, c.degree);
                } else {
                    TColStd_Array1OfReal weights(1, int(c.weights.size()));
                    for (std::size_t w = 0; w < c.weights.size(); ++w)
                        weights(int(w) + 1) = c.weights[w];
                    slot = new Geom2d_BSplineCurve(poles, weights, knots, mults, c.degree);
                }
                return slot;
            };
            // Where each run starts, flat: the drawn point, or for a curve its own point. Two pieces
            // meeting where the outline crossed itself meet at their true crossing, not the drawn one.
            const std::size_t runCount = runs.size();
            std::vector<gp_Pnt2d> corner(runCount);
            for (std::size_t r = 0; r < runCount; ++r) {
                const Point2 &p = loop[runs[r].first % count];
                corner[r] = gp_Pnt2d(p.x, p.y);
            }
            // An arc's radius, from its own samples: its ends can be where it crossed a line, which
            // lies on a sample step (a chord, inside the circle), not on the circle.
            auto radiusOf = [&](const Run &r) {
                if (const double known = sizeOf(r.first); known > 0)
                    return known;       // the sketch's own circle
                double rad = 0;
                for (std::size_t k = 0; k <= r.steps; ++k) {
                    const Point2 &p = loop[(r.first + k) % count];
                    rad = std::max(rad, std::hypot(p.x - r.centre->x, p.y - r.centre->y));
                }
                return rad;
            };
            // How far a point is off a run that is an arc or a line (a curve's runs: -1, unknown).
            auto offRun = [&](const Run &r, const gp_Pnt2d &p) {
                if (r.curve >= 0)
                    return -1.0;
                if (r.centre)
                    return std::abs(std::hypot(p.X() - r.centre->x, p.Y() - r.centre->y) - radiusOf(r));
                const Point2 &a = loop[r.first % count], &b = loop[(r.first + 1) % count];
                const double l = std::hypot(b.x - a.x, b.y - a.y);
                return l < 1e-12 ? 0.0 : std::abs((b.x - a.x) * (p.Y() - a.y) - (b.y - a.y) * (p.X() - a.x)) / l;
            };
            auto pieceNear = [&](const Run &r, bool atEnd) -> Handle(Geom2d_Curve) {
                if (r.curve >= 0) {
                    // the curve near that end: a sample either side, so a crossing of itself is one point
                    const Profile::Curve &c = profile.curves[std::size_t(r.curve)];
                    const double u = atEnd ? r.b : r.a, reach = 2 * std::abs(c.scale);
                    const Handle(Geom2d_Curve) whole = flatCurve(r.curve);
                    const double lo = std::max(whole->FirstParameter(), u - reach), hi = std::min(whole->LastParameter(), u + reach);
                    return hi > lo ? Handle(Geom2d_Curve)(new Geom2d_TrimmedCurve(whole, lo, hi)) : Handle(Geom2d_Curve)();
                }
                if (r.centre)
                    return new Geom2d_Circle(gp_Ax2d(gp_Pnt2d(r.centre->x, r.centre->y), gp_Dir2d(1, 0)), radiusOf(r));
                const Point2 &p = loop[r.first % count], &q = loop[(r.first + 1) % count];
                if (std::hypot(q.x - p.x, q.y - p.y) < 1e-12)
                    return {};
                return new Geom2d_Line(gp_Pnt2d(p.x, p.y), gp_Dir2d(q.x - p.x, q.y - p.y));
            };
            // How each corner was placed, for the log when an edge can't be made: as drawn (d), on a curve's own
            // end (e), at the crossing found (x, n: of how many found), or none found near (0).
            std::vector<std::string> placed(runCount, "d");
            for (std::size_t r = 0; r < runCount; ++r) {
                const Run &before = runs[(r + runCount - 1) % runCount], &after = runs[r];
                // Two lines meet where they were drawn; an arc meeting anything meets it on its circle
                // (its end can be a crossing found on a sample step, off the circle by that step's bow).
                if (before.curve < 0 && !before.centre && after.curve < 0 && !after.centre)
                    continue;
                if (before.curve < 0 && after.curve < 0 && offRun(before, corner[r]) < 1e-10 && offRun(after, corner[r]) < 1e-10)
                    continue;
                // two stretches of one curve (split where something else meets it): its own point there, never
                // the curve crossed with itself (209 "crossings" on a thread's runout, one taken at random)
                if (before.curve >= 0 && before.curve == after.curve
                    && flatCurve(after.curve)->Value(after.a).Distance(flatCurve(before.curve)->Value(before.b)) < 1e-7) {
                    corner[r] = flatCurve(after.curve)->Value(after.a);
                    placed[r] = "c";
                    continue;
                }
                gp_Pnt2d mine = corner[r];
                if (after.curve >= 0)
                    mine = flatCurve(after.curve)->Value(after.a);
                else if (before.curve >= 0)
                    mine = flatCurve(before.curve)->Value(before.b);
                if (mine.Distance(corner[r]) > 0)
                    placed[r] = "e";
                const Handle(Geom2d_Curve) g1 = pieceNear(before, true), g2 = pieceNear(after, false);
                if (!g1.IsNull() && !g2.IsNull() && (mine.Distance(corner[r]) > 1e-9 || (before.curve < 0 && after.curve < 0))) {
                    Geom2dAPI_InterCurveCurve meet(g1, g2, 1e-10);
                    // The drawn corner lies on a curve's straight sample steps, so it can be as far from
                    // the true crossing as a step bows off the curve: taken up to a step's length either
                    // side. A fixed 0.05 mm missed it on a 10 ft spline (steps 40 mm long there), and the
                    // corner stayed on the curve off the line, turning the line's face 0.0002 rad.
                    double closest = 0.05;
                    for (const Run *run : {&before, &after})
                        if (run->curve >= 0) {
                            const Profile::Curve &c = profile.curves[std::size_t(run->curve)];
                            const Handle(Geom2d_Curve) whole = flatCurve(run->curve);
                            const double u = run == &before ? run->b : run->a;
                            const double lo = std::max(whole->FirstParameter(), u - std::abs(c.scale));
                            const double hi = std::min(whole->LastParameter(), u + std::abs(c.scale));
                            closest = std::max(closest, whole->Value(lo).Distance(whole->Value(hi)));
                        } else if (run->centre) {   // an arc's step next to the corner
                            const std::size_t k = run == &before ? run->first + run->steps - 1 : run->first;
                            const Point2 &p = loop[k % count], &q = loop[(k + 1) % count];
                            closest = std::max(closest, std::hypot(q.x - p.x, q.y - p.y));
                        }
                    int chosen = 0;
                    placed[r] = "0/" + std::to_string(meet.NbPoints()) + "/" + std::to_string(meet.NbSegments());
                    for (int m = 1; m <= meet.NbPoints(); ++m)
                        if (meet.Point(m).Distance(corner[r]) < closest) {
                            closest = meet.Point(m).Distance(corner[r]);
                            mine = meet.Point(m);
                            chosen = m;
                            placed[r] = "x" + std::to_string(m) + "/" + std::to_string(meet.NbPoints()) + "/" + std::to_string(meet.NbSegments());
                        }
                    // Polished to the crossing itself (Newton on the two curves): the intersector's answer
                    // depends on the pieces it was handed, so two areas meeting at one crossing (a figure
                    // eight's lobes) put their corners 0.0012 mm apart 2.5 km out. Newton from either
                    // side lands on the same point, to the last digit.
                    if (chosen) {
                        const IntRes2d_IntersectionPoint &at = meet.Intersector().Point(chosen);
                        double u = at.ParamOnFirst(), v = at.ParamOnSecond();
                        for (int k = 0; k < 30; ++k) {
                            gp_Pnt2d p1, p2;
                            gp_Vec2d d1, d2;
                            g1->D1(u, p1, d1);
                            g2->D1(v, p2, d2);
                            const gp_Vec2d gap(p2, p1);   // p1 - p2 = 0 wanted: d1 du - d2 dv = -gap
                            const double det = -d1.X() * d2.Y() + d2.X() * d1.Y();
                            if (std::abs(det) < 1e-14 * (d1.SquareMagnitude() + d2.SquareMagnitude()))
                                break;                 // touching, not crossing: as found
                            const double du = (-gap.X() * -d2.Y() - -d2.X() * -gap.Y()) / det;
                            const double dv = (d1.X() * -gap.Y() - -gap.X() * d1.Y()) / det;
                            u += du;
                            v += dv;
                            if (std::abs(du) + std::abs(dv) < 1e-15 * (1 + std::abs(u) + std::abs(v)))
                                break;
                        }
                        const gp_Pnt2d q1 = g1->Value(u), q2 = g2->Value(v);
                        if (q1.Distance(q2) < mine.Distance(corner[r]) + 1e-9 && q1.Distance(mine) < 1e-3 * (1 + closest))
                            mine = gp_Pnt2d((q1.X() + q2.X()) / 2, (q1.Y() + q2.Y()) / 2);
                    } else {
                        // No crossing: two pieces that touch (a thread's runout blending into its crest circle,
                        // 2026-12-01) or run along each other (two copies of one circle, 0.00001 mm apart). The
                        // corner goes where they come closest near the drawn one, when they touch there to
                        // kProjectFit; left as drawn, it was a step's bow (0.006 mm) off the arc, and the edge
                        // couldn't be made. Pieces already that close at the drawn corner (running along each
                        // other) keep its place; else the least gap within a step either side of it (a coarse
                        // look, then golden section).
                        const auto onto = [](const Handle(Geom2d_Curve) &g, const gp_Pnt2d &p, gp_Pnt2d &out) {
                            Geom2dAPI_ProjectPointOnCurve to(p, g);
                            if (!to.NbPoints())
                                return false;
                            out = to.NearestPoint();
                            return true;
                        };
                        // the whole pieces: where they touch can be several drawn steps on from the drawn corner
                        const auto wholeOf = [&](const Run &n, const Handle(Geom2d_Curve) &nearIt) {
                            return n.curve >= 0 ? flatCurve(n.curve) : nearIt;
                        };
                        const Handle(Geom2d_Curve) w1 = wholeOf(before, g1), w2 = wholeOf(after, g2);
                        const auto gapAt = [&](const gp_Pnt2d &p1, gp_Pnt2d &p2) { return onto(w2, p1, p2) ? p1.Distance(p2) : 1e300; };
                        gp_Pnt2d start;
                        double lo = 0, hi = 0;
                        if (onto(w1, corner[r], start)) {
                            Geom2dAPI_ProjectPointOnCurve at(start, w1);
                            const double u0 = at.LowerDistanceParameter();
                            gp_Pnt2d p0;
                            gp_Vec2d d0;
                            w1->D1(u0, p0, d0);
                            // as far as the two pieces next to it reach (they end where they touch, at the latest)
                            double span = closest;
                            for (const Run *n : {&before, &after}) {
                                double along = 0;
                                for (std::size_t k = 0; k < n->steps; ++k) {
                                    const Point2 &u = loop[(n->first + k) % count], &v = loop[(n->first + k + 1) % count];
                                    along += std::hypot(v.x - u.x, v.y - u.y);
                                }
                                span = std::max(span, along + closest);
                            }
                            const double reach = d0.Magnitude() > 0 ? span / d0.Magnitude() : 0;
                            lo = u0 - reach;
                            hi = u0 + reach;
                            if (!w1->IsPeriodic()) {
                                lo = std::max(lo, w1->FirstParameter());
                                hi = std::min(hi, w1->LastParameter());
                            }
                            const auto gapOf = [&](double t) { gp_Pnt2d q; return gapAt(w1->Value(t), q); };
                            // within the profile finder's join distance there already: running along each other (two
                            // copies of one circle 0.00001 mm apart have their one true closest place anywhere round,
                            // 18 mm away in the owner's sketch), the drawn corner stands; its vertex covers the gap
                            if (gp_Pnt2d q; gapAt(start, q) <= 1e-4) {
                                lo = hi = u0;       // no search
                            }
                            // coarse look first (the gap can have more than one dip over a step), then golden section
                            // the dip nearest the drawn corner that comes within a step's bow, else the deepest
                            const int looks = 256;
                            double best = u0, bestGap = gapOf(u0), nearest = 1e300;
                            std::vector<double> gaps(looks + 1);
                            for (int k = 0; k <= looks && hi > lo; ++k)
                                gaps[std::size_t(k)] = gapOf(lo + (hi - lo) * k / looks);
                            for (int k = 0; k <= looks && hi > lo; ++k) {
                                const double t = lo + (hi - lo) * k / looks, gp = gaps[std::size_t(k)];
                                const bool dip = (k == 0 || gp <= gaps[std::size_t(k - 1)]) && (k == looks || gp <= gaps[std::size_t(k + 1)]);
                                if (dip && gp < 1e-3 && std::abs(t - u0) < nearest) { nearest = std::abs(t - u0); best = t; bestGap = gp; }
                                else if (nearest == 1e300 && gp < bestGap) { bestGap = gp; best = t; }
                            }
                            double a = std::max(lo, best - (hi - lo) / looks), b = std::min(hi, best + (hi - lo) / looks);
                            const double phi = (std::sqrt(5.0) - 1) / 2;
                            double x1 = b - phi * (b - a), x2 = a + phi * (b - a), f1 = gapOf(x1), f2 = gapOf(x2);
                            for (int k = 0; k < 80 && b - a > 1e-15 * (1 + std::abs(a)); ++k) {
                                if (f1 < f2) { b = x2; x2 = x1; f2 = f1; x1 = b - phi * (b - a); f1 = gapOf(x1); }
                                else { a = x1; x1 = x2; f1 = f2; x2 = a + phi * (b - a); f2 = gapOf(x2); }
                            }
                            const double t = f1 < f2 ? x1 : x2;
                            gp_Pnt2d q1 = w1->Value(t), q2;
                            if (gapAt(q1, q2) <= omamake::kProjectFit) {
                                mine = gp_Pnt2d((q1.X() + q2.X()) / 2, (q1.Y() + q2.Y()) / 2);
                                placed[r] = "t";
                            } else {
                                char gapSaid[64];
                                std::snprintf(gapSaid, sizeof gapSaid, ", closest %.2g mm %.2g from it", q1.Distance(q2), q1.Distance(corner[r]));
                                placed[r] += gapSaid;
                            }
                        }
                    }
                }
                corner[r] = mine;
            }
            // Each curve's ends where its corners are now.
            for (std::size_t r = 0; r < runCount; ++r) {
                Run &run = runs[r];
                if (run.curve < 0)
                    continue;
                const Handle(Geom2d_Curve) whole = flatCurve(run.curve);
                const double reach = 2 * std::abs(profile.curves[std::size_t(run.curve)].scale);
                auto onto = [&](const gp_Pnt2d &p, double u) {
                    Geom2dAPI_ProjectPointOnCurve to(p, whole, std::max(whole->FirstParameter(), u - reach), std::min(whole->LastParameter(), u + reach));
                    if (to.NbPoints() && to.LowerDistance() <= omamake::kProjectFit)
                        return to.LowerDistanceParameter();
                    // a corner moved further along than that (to where two pieces touch, several steps on):
                    // on the whole curve, the foot nearest where it was
                    Geom2dAPI_ProjectPointOnCurve all(p, whole);
                    double best = to.NbPoints() ? to.LowerDistanceParameter() : u, bestGap = to.NbPoints() ? to.LowerDistance() : 1e300;
                    for (int m = 1; m <= all.NbPoints(); ++m) {
                        const double d = all.Distance(m), t = all.Parameter(m);
                        if (d < bestGap - omamake::kProjectFit || (d <= omamake::kProjectFit && std::abs(t - u) < std::abs(best - u)))
                            best = t, bestGap = d;
                    }
                    return best;
                };
                run.a = onto(corner[r], run.a);
                run.b = onto(corner[(r + 1) % runCount], run.b);
            }
            const gp_Ax3 sheet(o.Translated(n * from), gp_Dir(n), gp_Dir(x));
            const gp_Pln pln(sheet);
            // Corners that came together (a sliver's false corner moved onto where its two pieces touch): one
            // vertex, and the piece between them, of no length now, left out below.
            std::vector<TopoDS_Vertex> vertex(runCount);
            for (std::size_t r = 0; r < runCount; ++r)
                vertex[r] = r > 0 && runCount > 2 && corner[r].Distance(corner[r - 1]) < 1e-9 ? vertex[r - 1]
                    : BRepBuilderAPI_MakeVertex(ElSLib::Value(corner[r].X(), corner[r].Y(), pln)).Vertex();
            if (runCount > 2 && corner[0].Distance(corner[runCount - 1]) < 1e-9 && !vertex[runCount - 1].IsSame(vertex[0]))
                for (std::size_t r = runCount; r-- > 0 && corner[r].Distance(corner[0]) < 1e-9;)
                    vertex[r] = vertex[0];
            auto at3 = [&](double u, double v) { return ElSLib::Value(u, v, pln); };
            // A corner where two pieces meet without an exact crossing sits on one of them, a hair
            // off the other: its vertex covers that miss, up to what the profile finder counts as
            // joined, so the edge it ends can still be made.
            auto cover = [](const TopoDS_Vertex &v, const gp_Pnt &on) {
                const double miss = BRep_Tool::Pnt(v).Distance(on);
                if (miss > BRep_Tool::Tolerance(v) && miss <= 1e-4)
                    BRep_Builder().UpdateVertex(v, 1.5 * miss);
            };
            BRepBuilderAPI_MakeWire wire;
            for (std::size_t r = 0; r < runCount; ++r) {
                const Run &run = runs[r];
                const TopoDS_Vertex &va = vertex[r], &vb = vertex[(r + 1) % runCount];
                if (runCount > 2 && va.IsSame(vb))
                    continue;           // of no length (above)
                const gp_Pnt a = BRep_Tool::Pnt(va), b = BRep_Tool::Pnt(vb);
                where = "loop " + std::to_string(i) + ", piece " + std::to_string(r) + " of " + std::to_string(runCount) + " ("
                    + (run.curve >= 0 ? "curve" : !run.centre ? "line" : run.steps == count ? "circle" : "arc") + ", "
                    + std::to_string(run.steps) + " step(s), corner to corner " + std::to_string(a.Distance(b)) + " mm)";
                if (run.curve >= 0) {
                    const Handle(Geom_Curve) c3 = GeomAPI::To3d(flatCurve(run.curve), pln);
                    const bool forward = run.b > run.a;
                    // A curve that comes back to where it started with a sharp corner there (a figure
                    // eight's lobe, from its crossing round to it): two halves, as a whole circle is.
                    // One edge closing on itself makes its side wall a face that wraps round to itself
                    // over a seam, which is how a smoothly closed surface is held, not a corner: a cut
                    // through it lost that whole wall (no area left).
                    if (runCount == 1) {
                        gp_Pnt p0, p1;
                        gp_Vec d0, d1;
                        c3->D1(run.a, p0, d0);
                        c3->D1(run.b, p1, d1);
                        if (d0.Magnitude() > 0 && d1.Magnitude() > 0 && d0.Angle(d1) > 1e-7) {
                            const double mid = (run.a + run.b) / 2;
                            const TopoDS_Vertex vm = BRepBuilderAPI_MakeVertex(c3->Value(mid)).Vertex();
                            for (const auto &[from, to, v0, v1] : {std::tuple{run.a, mid, va, vm}, std::tuple{mid, run.b, vm, vb}}) {
                                const bool ahead = to > from;
                                cover(v0, c3->Value(from));
                                cover(v1, c3->Value(to));
                                BRepBuilderAPI_MakeEdge half(c3, ahead ? v0 : v1, ahead ? v1 : v0, std::min(from, to), std::max(from, to));
                                if (!half.IsDone()) {
                                    m_whyNot = "a curve of the outline couldn't be made (" + where + ", error " + std::to_string(int(half.Error())) + ")";
                                    return {};
                                }
                                TopoDS_Edge e = half.Edge();
                                if (!ahead)
                                    e.Reverse();
                                wire.Add(e);
                            }
                            continue;
                        }
                    }
                    cover(va, c3->Value(run.a));
                    cover(vb, c3->Value(run.b));
                    BRepBuilderAPI_MakeEdge make(c3, forward ? va : vb, forward ? vb : va, std::min(run.a, run.b), std::max(run.a, run.b));
                    if (!make.IsDone()) {
                        m_whyNot = "a curve of the outline couldn't be made (" + where + ", error " + std::to_string(int(make.Error())) + ")";
                        return {};
                    }
                    TopoDS_Edge e = make.Edge();
                    if (!forward)
                        e.Reverse();
                    wire.Add(e);
                } else if (!run.centre) {
                    if (a.Distance(b) > 1e-9)
                        wire.Add(BRepBuilderAPI_MakeEdge(va, vb).Edge());
                } else if (run.steps == count) {           // a whole circle: two halves
                    const std::size_t half = count / 2;
                    auto drawn = [&](std::size_t k) { const Point2 &p = loop[(run.first + k) % count]; return at3(p.x, p.y); };
                    const TopoDS_Vertex vh = BRepBuilderAPI_MakeVertex(drawn(half)).Vertex();
                    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(a, drawn(half / 2), drawn(half)).Value(), va, vh).Edge());
                    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(drawn(half), drawn(half + (count - half) / 2), a).Value(), vh, va).Edge());
                } else {
                    // The drawn circle itself (its centre and radius), from corner to corner, round the way
                    // the samples go: three points would make a circle of their own, off it by their error.
                    const Point2 *c = run.centre;
                    const double rad = radiusOf(run);
                    const Point2 &p = loop[run.first % count], &q = loop[(run.first + 1) % count];
                    if (std::hypot(q.x - p.x, q.y - p.y) < 1e-12 || rad < 1e-12) {
                        wire.Add(BRepBuilderAPI_MakeEdge(va, vb).Edge());
                        continue;
                    }
                    // anticlockwise if the first step heads that way round the centre
                    const bool ccw = (p.x - c->x) * (q.y - c->y) - (p.y - c->y) * (q.x - c->x) > 0;
                    const gp_Circ circ(gp_Ax2(at3(c->x, c->y), sheet.Direction(), sheet.XDirection()), rad);
                    {
                        char said[160];
                        std::snprintf(said, sizeof said, ", radius %.6f, ends off it by %.2g and %.2g mm", rad,
                                      std::abs(a.Distance(circ.Location()) - rad), std::abs(b.Distance(circ.Location()) - rad));
                        where += said;
                        // what it meets each end, and how that corner was placed
                        const auto kindOf = [&](const Run &n) { return std::string(n.curve >= 0 ? "curve" : !n.centre ? "line" : "arc") + " of "
                                                                       + std::to_string(n.steps) + " step(s)"; };
                        where += "; meets " + kindOf(runs[(r + runCount - 1) % runCount]) + " (corner " + placed[r] + ") and "
                            + kindOf(runs[(r + 1) % runCount]) + " (corner " + placed[(r + 1) % runCount] + ")";
                    }
                    for (const TopoDS_Vertex &v : {va, vb})
                        cover(v, ElCLib::Value(ElCLib::Parameter(circ, BRep_Tool::Pnt(v)), circ));
                    wire.Add(BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(circ, a, b, ccw).Value(), va, vb).Edge());
                }
            }
            if (!wire.IsDone()) {
                m_whyNot = "the profile's outline doesn't close";
                return {};
            }
            where = "loop " + std::to_string(i) + ": its face";
            TopoDS_Wire w = wire.Wire();
            if ((i == 0) != (area(loop) > 0))       // outside anticlockwise, holes clockwise
                w.Reverse();
            if (i == 0) {
                face = BRepBuilderAPI_MakeFace(w, true).Face();
            } else {
                face = BRepBuilderAPI_MakeFace(face, w).Face();
            }
        }
        if (face.IsNull()) {
            m_whyNot = "the profile couldn't be made into a face";
            return {};
        }
        return face;
    }

    // A face already at `from`, pushed along `n` to `to`, straight or with a taper (taper.h: each side
    // drafted on its own, positive widening the shape as it goes, Fusion's way round).
    BodyId pushed(const TopoDS_Face &face, const gp_Vec &n, double from, double to, double taper) {
        if (std::abs(taper) < 1e-9)
            return keep(BRepPrimAPI_MakePrism(face, n * (to - from)).Shape());
        const double a = taper * M_PI / 180;
        if (std::abs(a) >= M_PI / 2 - 1e-3) {
            m_whyNot = "the taper angle must be less than 90 degrees";
            return 0;
        }
        std::string why;
        const TopoDS_Shape made = taper::prism(face, n * (to - from), std::tan(a), why);
        if (made.IsNull()) {
            engineLog("engine: taper of %.3f degrees not made: %s\n", taper, why.c_str());
            m_whyNot = why;
            return 0;
        }
        return keep(made);
    }

    // Delete Edge (deleteedge.h): the faces either side of each picked edge joined into one surface.
    BodyId deleteEdges(BodyId body, const std::vector<std::array<double, 3>> &at, std::string &why, std::string &log) override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end()) {
            why = "no such body";
            return 0;
        }
        const TopoDS_Shape joined = deleteedge::heal(found->second, at, why, log);
        return joined.IsNull() ? 0 : keep(joined);
    }

    BodyId pushFace(BodyId body, int faceNumber, const Placement &place, double distance, std::string &why) override {
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (faceNumber < 0 || faceNumber >= faces.Extent()) {
                why = "no such face";
                return 0;
            }
            const TopoDS_Face face = TopoDS::Face(faces(faceNumber + 1));
            const gp_Vec x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]);
            const gp_Vec n = x.Crossed(y).Normalized();
            const TopoDS_Shape before = m_bodies.at(body);
            const TopoDS_Shape moved = pushface::move(before, face, n * distance, why);
            if (moved.IsNull())
                return 0;
            // The moved face mustn't run into another part of the body: OpenCascade's self-intersection
            // check, up to edges through faces (level 4; level 5 also intersects every curved face with
            // itself over its whole parameter box, which a closed spline side always fails at its seam).
            const auto checking = std::chrono::steady_clock::now();
            BOPAlgo_CheckerSI clash;
            TopTools_ListOfShape argument;
            argument.Append(moved);
            clash.SetArguments(argument);
            clash.SetLevelOfCheck(4);
            clash.SetRunParallel(true);
            clash.Perform();
            const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - checking).count();
            if (clash.HasErrors()) {
                engineLog("engine: face move runs into the body (self-intersection check, %.2f s): not used\n", took);
                why = "the moved face would run into another part of the body";
                return 0;
            }
            engineLog("engine: face %d moved %.4f mm, its neighbours carried on along their own surfaces (checked in %.2f s)\n",
                         faceNumber, distance, took);
            return keep(moved);
        } catch (const Standard_Failure &failure) {
            why = failure.GetMessageString();
            return 0;
        }
    }

    BodyId extrudeFace(BodyId body, int faceNumber, const Placement &place, double from, double to, double taper) override {
        m_whyNot.clear();
        if (std::abs(to - from) < 1e-9)
            return 0;
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (faceNumber < 0 || faceNumber >= faces.Extent())
                return 0;
            TopoDS_Face face = TopoDS::Face(faces(faceNumber + 1));
            if (BRepAdaptor_Surface(face).GetType() != GeomAbs_Plane)
                return 0;
            // Facing the way it is pushed: as a body's outer face it may face the other way. A copy, so
            // the body keeps its own edges.
            const gp_Vec x(place.x[0], place.x[1], place.x[2]), y(place.y[0], place.y[1], place.y[2]);
            const gp_Vec n = x.Crossed(y).Normalized();
            face.Orientation(TopAbs_FORWARD);
            BRepAdaptor_Surface surface(face);
            if (gp_Vec(surface.Plane().Axis().Direction()).Dot(n) < 0)
                face.Reverse();
            gp_Trsf shift;
            shift.SetTranslation(n * from);
            const TopoDS_Face start = TopoDS::Face(BRepBuilderAPI_Transform(face, shift, true).Shape());
            return pushed(start, n, from, to, taper);
        } catch (const Standard_Failure &) {
            return 0;
        }
    }

    double looseness(BodyId body) const override {
        const auto it = m_bodies.find(body);
        return it == m_bodies.end() ? 0 : loosest(it->second);
    }

    // The body's volume as shown (2026-12-03), face by face from one point (the middle of its box). Gauss-Kronrod,
    // span by span, on each face (1e-9): every test shape's true volume. The quick form, a fixed number of Gauss points
    // a face, was 1 % high on a tapered ellipse (its sides are B-spline surfaces) and 0.13 mm3 off on a plane trimmed by
    // a spline; the adaptive form (eps) 0.0015 % off a revolved spline while it said its error was 2e-16. Gauss-Kronrod
    // over the whole shape at once (OpenCascade's own loop) took 82 s on a tapered spline and 34 s on the 22-shaft
    // plate. Here 3 ms and 0.4 s. A face on a B-spline surface of over 100 spans, or edged by B-splines of over 100
    // spans in all (a thread's long faces), takes the quick form: Gauss-Kronrod spends seconds on each and the quick
    // one is within 3e-7 of the whole there (history/tools/probes/parity/volcheck, volface.cpp).
    double volume(BodyId body) const override {
        if (!m_bodies.count(body))
            return 0;
        return refine::preciseVolume(m_bodies.at(body));
    }

    BodyId merged(BodyId body) override {
        try {
            const TopoDS_Shape &shape = m_bodies.at(body);
            const auto start = std::chrono::steady_clock::now();
            // The same merge as a Boolean's result gets (combine): FreeCAD's way, then OpenCascade's.
            TopoDS_Shape refined = refine::sameSurfaces(shape);
            if (refined.IsNull())
                refined = shape;
            if (!mergeable(refined))
                return 0;                // OpenCascade's merge would crash on it: left as it is
            // A hole's two halves are left apart if joined they couldn't be drawn (refine.h).
            const TopoDS_Shape out = refine::unifyDrawable(refined, kMergeLinear, kMergeAngular);
            if (out.IsNull())
                return 0;
            auto count = [](const TopoDS_Shape &s) { int n = 0; for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) ++n; return n; };
            const int before = count(shape), after = count(out);
            if (after >= before)
                return 0;   // nothing in one surface: left exactly as it was
            // Kept only if it's the same solid: sound, no face of no area, no looser than it was (or
            // 0.00001 in), and the same volume to a millionth of a percent (merging moves no surface).
            const auto vol = [](const TopoDS_Shape &s) { GProp_GProps p; BRepGProp::VolumeProperties(s, p); return std::abs(p.Mass()); };
            const double was = vol(shape), now = vol(out);
            const double allowed = std::max(kAccuracy, loosest(shape));
            const char *refused = loosest(out) > allowed ? "looser than it was"
                                  : hasEmptyFace(out) ? "a face of no area"
                                  : std::abs(now - was) > 1e-8 * was ? "a different volume"
                                  : !soundSolid(out) ? "not a sound solid" : nullptr;
            if (refused) {
                engineLog("engine: body %llu faces in one surface not merged: merged would be %s\n", (unsigned long long)body, refused);
                return 0;
            }
            engineLog("engine: body %llu faces in one surface merged, %d faces to %d, checked in %.2f s\n", (unsigned long long)body,
                      before, after, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
            return keepSound(out);
        } catch (const Standard_Failure &failure) {
            engineLog("engine: body %llu faces in one surface not merged: %s\n", (unsigned long long)body, failure.GetMessageString());
            return 0;
        }
    }

    std::vector<BodyId> pieces(BodyId body) override {
        std::vector<std::pair<double, TopoDS_Shape>> found;
        int slivers = 0;
        for (TopExp_Explorer e(m_bodies.at(body), TopAbs_SOLID); e.More(); e.Next()) {
            GProp_GProps props, skin;
            BRepGProp::VolumeProperties(e.Current(), props);
            BRepGProp::SurfaceProperties(e.Current(), skin, 1e-2);
            const double v = std::abs(props.Mass()), a = std::abs(skin.Mass());
            // a sliver piece never becomes a body (engine.h, withoutSlivers takes it out of this one)
            if (v < kSliverVolume || (a > 0 && 2 * v / a < kSliverWidth)) {
                ++slivers;
                continue;
            }
            found.push_back({v, e.Current()});
        }
        if (slivers)
            engineLog("engine: body %llu: %d sliver piece(s) not made bodies\n", (unsigned long long)body, slivers);
        if (found.size() < 2)
            return {};
        std::stable_sort(found.begin(), found.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        const bool sound = m_sound.count(body) > 0;   // each solid of a body checked sound in full is sound too
        std::vector<BodyId> out;
        for (const auto &[volume, solid] : found)
            out.push_back(sound ? keepSound(solid) : keep(solid));
        engineLog("engine: body %llu is %zu separate solids, each now a body of its own\n", (unsigned long long)body, out.size());
        return out;
    }

    double gap(BodyId a, BodyId b, double search) const override {
        try {
            // Boxes farther apart than `search`: so are the bodies (cheap; the exact distance can take a while).
            Bnd_Box boxA, boxB;
            BRepBndLib::Add(m_bodies.at(a), boxA, true);
            BRepBndLib::Add(m_bodies.at(b), boxB, true);
            if (!boxA.IsVoid() && !boxB.IsVoid() && boxA.Distance(boxB) > search)
                return search;
            BRepExtrema_DistShapeShape distance(m_bodies.at(a), m_bodies.at(b));
            if (!distance.IsDone())
                return search;
            const double d = distance.Value();
            if (d > 1e-7)
                return std::min(d, search);
            // Zero distance: they touch or overlap; either is "no gap".
            return 0;
        } catch (const Standard_Failure &) {
            return search;
        }
    }

    bool planeOfFace(BodyId body, int faceNumber, double origin[3], double normal[3]) const override {
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (faceNumber < 0 || faceNumber >= faces.Extent())
                return false;
            const TopoDS_Face face = TopoDS::Face(faces(faceNumber + 1));
            BRepAdaptor_Surface surface(face);
            if (surface.GetType() != GeomAbs_Plane)
                return false;
            const gp_Pln plane = surface.Plane();
            gp_Dir n = plane.Axis().Direction();
            if (face.Orientation() == TopAbs_REVERSED)
                n.Reverse();
            const gp_Pnt o = plane.Location();
            origin[0] = o.X(), origin[1] = o.Y(), origin[2] = o.Z();
            normal[0] = n.X(), normal[1] = n.Y(), normal[2] = n.Z();
            return true;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    // A body's edges and corners seen straight down on a plane (FreeCAD's processEdge does the same
    // for its sketches' external geometry: SketchObjectExternal.cpp). Lines from their vertices, and
    // circles lying parallel to the plane as a circle round their centre, so a projected wall's arc is
    // the wall's own circle and the extrude from it the same surface as the wall.
    bool flatCurves(BodyId body, int face, const Placement &plane, std::vector<FlatCurve> &curves,
                    std::vector<Point2> &corners) const override {
        try {
            const TopoDS_Shape &shape = m_bodies.at(body);
            TopoDS_Shape from = shape;
            if (face >= 0) {
                TopTools_IndexedMapOfShape faces;
                TopExp::MapShapes(shape, TopAbs_FACE, faces);
                if (face >= faces.Extent())
                    return false;
                from = faces(face + 1);
            }
            const gp_Pnt o(plane.origin[0], plane.origin[1], plane.origin[2]);
            const gp_Vec x(plane.x[0], plane.x[1], plane.x[2]), y(plane.y[0], plane.y[1], plane.y[2]);
            const gp_Dir n(x.Crossed(y));
            const auto flat = [&](const gp_Pnt &p) { const gp_Vec d(o, p); return Point2{d.Dot(x), d.Dot(y)}; };
            TopTools_IndexedMapOfShape edges, vertices;
            TopExp::MapShapes(from, TopAbs_EDGE, edges);
            TopExp::MapShapes(from, TopAbs_VERTEX, vertices);
            for (int i = 1; i <= vertices.Extent(); ++i)
                corners.push_back(flat(BRep_Tool::Pnt(TopoDS::Vertex(vertices(i)))));
            for (int i = 1; i <= edges.Extent(); ++i) {
                const TopoDS_Edge &edge = TopoDS::Edge(edges(i));
                if (BRep_Tool::Degenerated(edge))
                    continue;
                TopoDS_Vertex first, last;
                TopExp::Vertices(edge, first, last, true);
                if (first.IsNull() || last.IsNull())
                    continue;
                const BRepAdaptor_Curve curve(edge);
                FlatCurve c;
                c.a = flat(BRep_Tool::Pnt(first));
                c.b = flat(BRep_Tool::Pnt(last));
                if (curve.GetType() == GeomAbs_Line) {
                    if (std::hypot(c.a.x - c.b.x, c.a.y - c.b.y) < 1e-9)
                        continue;          // straight down at the sketch: a point
                } else if (curve.GetType() == GeomAbs_Circle && curve.Circle().Axis().Direction().IsParallel(n, 1e-12)) {
                    const gp_Circ circle = curve.Circle();
                    c.round = true;
                    c.c = flat(circle.Location());
                    c.r = circle.Radius();
                    c.whole = first.IsSame(last) && curve.LastParameter() - curve.FirstParameter() > M_PI;
                } else {
                    continue;
                }
                curves.push_back(c);
            }
            return true;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    bool shadow(const std::vector<BodyId> &bodies, int face, const Placement &plane,
                std::vector<std::vector<FlatPiece>> &loops, std::string &why, const std::vector<FlatCurve> &known) const override {
        std::vector<TopoDS_Shape> shapes;
        for (const BodyId b : bodies) {
            if (!m_bodies.count(b)) {
                why = "that body is gone";
                return false;
            }
            shapes.push_back(m_bodies.at(b));
        }
        if (face >= 0) {
            TopTools_IndexedMapOfShape faces;
            if (!shapes.empty())
                TopExp::MapShapes(shapes.front(), TopAbs_FACE, faces);
            if (face >= faces.Extent()) {
                why = "that face is gone";
                return false;
            }
            shapes = {faces(face + 1)};
        }
        const auto t0 = std::chrono::steady_clock::now();
        const bool ok = projectexact::shadow(shapes, plane, loops, why, known);
        std::size_t pieces = 0;
        for (const auto &l : loops)
            pieces += l.size();
        engineLog("engine: Project, exact: %s, %zu outlines, %zu pieces, %.3f s%s%s\n", face < 0 ? "the whole model" : "one face",
                  loops.size(), pieces, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(),
                  ok ? "" : ", failed: ", ok ? "" : why.c_str());
        return ok;
    }

    bool flatPart(BodyId body, char kind, int index, const Placement &plane, std::vector<FlatPiece> &pieces,
                  std::string &why) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end()) {
            why = "that body is gone";
            return false;
        }
        TopTools_IndexedMapOfShape seams;
        const std::vector<ShownEdge> edges = shownEdges(found->second, seams);
        if (kind == 'p') {
            const std::vector<TopoDS_Vertex> corners = shownCorners(found->second, seams);
            if (index < 0 || std::size_t(index) >= corners.size()) {
                why = "that corner is gone";
                return false;
            }
            pieces.push_back(projectexact::corner(corners[std::size_t(index)], plane));
            return true;
        }
        if (index < 0 || std::size_t(index) >= edges.size()) {
            why = "that edge is gone";
            return false;
        }
        for (const TopoDS_Edge &e : edges[std::size_t(index)].pieces)
            if (!projectexact::edge(e, plane, pieces, why))
                return false;
        return true;
    }

    // How far along `way` (a unit vector) from `start` a face, edge or corner of a body lies, measured on
    // the exact shape (owner, 2026-11-04: the mesh is single precision and up to 0.01 mm off a curve).
    // A face: where a line from start along the way first meets it, nearest either side. An edge: its
    // point farthest from start along the way, either side. A corner: its point.
    bool reach(BodyId body, char kind, int index, const double start[3], const double way[3], double &mm) const override {
        try {
            const TopoDS_Shape &shape = m_bodies.at(body);
            const gp_Pnt from(start[0], start[1], start[2]);
            const gp_Dir dir(way[0], way[1], way[2]);
            auto along = [&](const gp_Pnt &p) { return gp_Vec(from, p).Dot(gp_Vec(dir)); };
            if (kind == 'f') {
                TopTools_IndexedMapOfShape faces;
                TopExp::MapShapes(shape, TopAbs_FACE, faces);
                if (index < 0 || index >= faces.Extent())
                    return false;
                IntCurvesFace_ShapeIntersector cross;
                cross.Load(faces(index + 1), Precision::Confusion());
                cross.Perform(gp_Lin(from, dir), -Precision::Infinite(), Precision::Infinite());
                if (!cross.IsDone() || cross.NbPnt() == 0)
                    return false;
                double best = 0;
                bool any = false;
                for (int i = 1; i <= cross.NbPnt(); ++i)
                    if (!any || std::abs(cross.WParameter(i)) < std::abs(best)) {
                        best = cross.WParameter(i);
                        any = true;
                    }
                mm = best;
                return true;
            }
            TopTools_IndexedMapOfShape seams;
            const std::vector<ShownEdge> edges = shownEdges(shape, seams);
            if (kind == 'p') {
                const std::vector<TopoDS_Vertex> corners = shownCorners(shape, seams);
                if (index < 0 || std::size_t(index) >= corners.size())
                    return false;
                mm = along(BRep_Tool::Pnt(corners[std::size_t(index)]));
                return true;
            }
            if (kind != 'e' || index < 0 || std::size_t(index) >= edges.size())
                return false;
            // The edge's nearest point to a plane across the way, far out ahead and then far back:
            // its farthest point each way, exactly (BRepExtrema solves it on the curve itself).
            Bnd_Box box;
            BRepBndLib::Add(shape, box);
            const double far = std::sqrt(box.SquareExtent()) + from.Distance(box.IsVoid() ? from : gp_Pnt((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2)) + 1;
            double best = 0;
            bool any = false;
            for (int side : {1, -1}) {
                const gp_Pnt at = from.Translated(gp_Vec(dir) * (side * far));
                const TopoDS_Face sheet = BRepBuilderAPI_MakeFace(gp_Pln(at, dir), -2 * far, 2 * far, -2 * far, 2 * far).Face();
                BRepExtrema_DistShapeShape near(shownShape(edges[std::size_t(index)]), sheet);
                if (!near.IsDone() || near.NbSolution() == 0)
                    continue;
                const double a = along(near.PointOnShape1(1));
                if (!any || std::abs(a) > std::abs(best)) {
                    best = a;
                    any = true;
                }
            }
            if (any)
                mm = best;
            return any;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    bool faceProfile(BodyId body, int faceNumber, Placement &place, Profile &profile) const override {
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (faceNumber < 0 || faceNumber >= faces.Extent())
                return false;
            const TopoDS_Face face = TopoDS::Face(faces(faceNumber + 1));
            BRepAdaptor_Surface surface(face);
            if (surface.GetType() != GeomAbs_Plane)
                return false;
            const gp_Pln plane = surface.Plane();
            gp_Dir normal = plane.Axis().Direction();
            if (face.Orientation() == TopAbs_REVERSED)
                normal.Reverse();
            const gp_Pnt origin = plane.Location();
            const gp_Dir xDir = plane.XAxis().Direction();
            const gp_Dir yDir = normal.Crossed(xDir);
            const double o[3] = {origin.X(), origin.Y(), origin.Z()};
            const double xs[3] = {xDir.X(), xDir.Y(), xDir.Z()}, ys[3] = {yDir.X(), yDir.Y(), yDir.Z()};
            for (int k = 0; k < 3; ++k) {
                place.origin[k] = o[k];
                place.x[k] = xs[k];
                place.y[k] = ys[k];
            }
            profile.loops.clear();
            const TopoDS_Wire outer = BRepTools::OuterWire(face);
            auto loopOf = [&](const TopoDS_Wire &wire) {
                std::vector<Point2> loop;
                for (BRepTools_WireExplorer walk(wire, face); walk.More(); walk.Next()) {
                    const TopoDS_Edge edge = walk.Current();
                    BRepAdaptor_Curve curve(edge);
                    std::vector<gp_Pnt> points;
                    // 0.001 mm off the curve at most (0.00004 in): the outline is only for the meshes'
                    // estimates and the edges-moved try; the extrude itself pushes the face (extrudeFace).
                    GCPnts_TangentialDeflection sample(curve, 0.2, 0.001);
                    for (int i = 1; i <= sample.NbPoints(); ++i)
                        points.push_back(sample.Value(i));
                    if (edge.Orientation() == TopAbs_REVERSED)
                        std::reverse(points.begin(), points.end());
                    for (std::size_t i = loop.empty() ? 0 : 1; i < points.size(); ++i) {
                        const gp_Vec d(origin, points[i]);
                        loop.push_back({d.Dot(gp_Vec(xDir)), d.Dot(gp_Vec(yDir))});
                    }
                }
                if (loop.size() > 1 && std::abs(loop.front().x - loop.back().x) < 1e-9 && std::abs(loop.front().y - loop.back().y) < 1e-9)
                    loop.pop_back();
                return loop;
            };
            profile.loops.push_back(loopOf(outer));
            for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
                const TopoDS_Wire wire = TopoDS::Wire(w.Current());
                if (!wire.IsSame(outer))
                    profile.loops.push_back(loopOf(wire));
            }
            return profile.loops.front().size() >= 3;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    // Fuzzy profile (owner, 2026-11-06; automatic since 2026-11-07): only when asked for (Extrude's second try,
    // after the whole extrude failed exactly), and only after this exact Boolean has failed too.
    BodyId combine(BodyId a, const std::vector<BodyId> &with, Combine op, double fuzzy) override {
        BodyId exact = combineAt(a, with, op, kTouching);
        // Built but not sound with faces 0.00001 mm apart counted as touching: once more with nothing counted so
        // (2026-12-08, the Varta cap: taking its fitted thread off to change it, the cut left the take-off cylinder's
        // walls inside as loose faces at 0.00001 mm, and came out one sound solid with none).
        // The same for a body given back unchanged though the tools reach it (2026-12-09, combineAt).
        if (!exact && !omamake::stopAsked() && (m_whyNot == "the result wouldn't be a sound solid" || m_whyNot == kUnchangedWhy)) {
            const std::string touchingWhy = m_whyNot;
            exact = combineAt(a, with, op, 0.0);
            if (exact)
                engineLog("engine: built with nothing counted as touching: the 0.00001 mm one %s\n",
                          touchingWhy == kUnchangedWhy ? "left metal its tools take" : "wasn't a sound solid");
            else
                m_whyNot = touchingWhy;
        }
        if (exact || fuzzy <= kTouching || omamake::stopAsked())   // stopped (GB-089): no second Boolean
            return exact;
        const std::string exactWhy = m_whyNot;
        engineLog("engine: the exact one couldn't be built (%s); Fuzzy profile is on: trying again with points %.4g mm apart taken as one\n",
                  exactWhy.c_str(), fuzzy);
        const BodyId fuzzed = combineAt(a, with, op, fuzzy);
        if (fuzzed)
            engineLog("engine: built with Fuzzy profile (%.4g mm)\n", fuzzy);
        else
            m_whyNot = exactWhy + ", not even with Fuzzy profile";
        return fuzzed;
    }

    BodyId combineAt(BodyId a, const std::vector<BodyId> &with, Combine op, double fuzz) {
        m_whyNot.clear();
        if (with.empty())
            return 0;
        // Each body as a Boolean can use it: put right first if it needs it (mended, above).
        const TopoDS_Shape first = usable(a);
        // One job for every tool, as OpenCascade's Boolean takes them (a list of tools), so a profile
        // that makes several areas is one pass and one check, not one per area.
        TopTools_ListOfShape arguments, tools;
        arguments.Append(first);
        for (const BodyId b : with)
            tools.Append(usable(b));
        static const char *const names[] = {"join", "cut", "intersect"};
        const auto started = std::chrono::steady_clock::now();
        auto say = [&](const char *what) {
            // In the window's log, so a bad result can be traced afterwards (owner, 2026-11-03).
            engineLog("engine: %s with %zu tool(s): %s, %.2f s\n", names[int(op)], with.size(), what,
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
        };
        try {
            std::unique_ptr<BRepAlgoAPI_BooleanOperation> job;
            switch (op) {
            case Combine::Join: job = std::make_unique<BRepAlgoAPI_Fuse>(); break;
            case Combine::Cut: job = std::make_unique<BRepAlgoAPI_Cut>(); break;
            case Combine::Intersect: job = std::make_unique<BRepAlgoAPI_Common>(); break;
            }
            job->SetArguments(arguments);
            job->SetTools(tools);
            job->SetRunParallel(true);
            job->SetUseOBB(true);              // boxes that turn with each face: far fewer faces to compare
            job->SetNonDestructive(true);      // the body as it was stays untouched, for undo
            // Faces within 0.00001 mm count as touching (Parasolid's session precision): a join
            // ending 0.000003 mm short of a face left sliver walls and a line round where it met
            // (owner, 2026-11-03). Far under any tolerance that shows or exports.
            job->SetFuzzyValue(fuzz);
            // GB-089: built with a progress range whose break check stops it (time limit or the memory guard).
            Handle(BreakCheck) breakCheck = new BreakCheck;
            job->Build(breakCheck->Start());
            if (omamake::stopAsked()) {
                say("stopped (time limit or low memory)");
                m_whyNot = "it was stopped before it finished";
                return 0;
            }
            if (!job->IsDone() || job->HasErrors() || job->Shape().IsNull()) {
                say("failed");
                m_whyNot = "the shapes couldn't be worked out where they meet";
                return 0;
            }
            // Did it do anything? From the boolean's own history, not from volumes (OpenCascade's
            // volume of a long spline edge's face can be out by a percent: a fixed number of sample
            // points per edge). A tool face in the result, or a face of the body changed or gone,
            // means the tools reached the body.
            bool reached = false;
            for (TopTools_ListIteratorOfListOfShape it(tools); it.More() && !reached; it.Next())
                for (TopExp_Explorer f(it.Value(), TopAbs_FACE); f.More() && !reached; f.Next())
                    reached = !job->IsDeleted(f.Current());
            for (TopExp_Explorer f(first, TopAbs_FACE); f.More() && !reached; f.Next())
                reached = job->IsDeleted(f.Current()) || !job->Modified(f.Current()).IsEmpty();
            if (!reached) {
                // The body as it was: right only when the tools really miss it (cut), lie inside it
                // (join), or it lies inside them (intersect). Asked of a point inside each, exactly.
                bool right = true;
                for (TopTools_ListIteratorOfListOfShape it(tools); it.More() && right; it.Next()) {
                    gp_Pnt p;
                    const bool fromBody = op == Combine::Intersect;
                    if (!pointInside(fromBody ? first : it.Value(), p)) {
                        right = false;
                        break;
                    }
                    BRepClass3d_SolidClassifier where(fromBody ? it.Value() : first, p, Precision::Confusion());
                    right = op == Combine::Cut ? where.State() == TopAbs_OUT : where.State() == TopAbs_IN;
                }
                if (!right) {
                    say("the body came back as it was, though the tools reach into it; not used");
                    m_whyNot = "the shapes couldn't be worked out where they meet";
                    return 0;
                }
                say("nothing to change");
                return keep(first);
            }
            TopoDS_Shape result = job->Shape();
            // Changed by its history but not in volume (2026-12-09, the Varta cap's thread changed to M24 with a
            // 48.2 mm countersink): OpenCascade's cut with faces 0.00001 mm apart taken as touching said done, no
            // errors, no warnings, and gave the body back 9916.92 mm3 as it went in; the same cut with no such
            // fuzz, or 0.000001 or 0.0001 mm, took 7302 mm3 away. Unchanged to a millionth is asked of the
            // tools: a cut whose tools share volume with the body, or a join whose tools stick out of it, has
            // to change it. Asked only then (one more Boolean, exact), so a good result costs one volume.
            if (op != Combine::Intersect && !omamake::stopAsked()) {
                GProp_GProps before, after;
                BRepGProp::VolumeProperties(first, before);
                BRepGProp::VolumeProperties(result, after);
                const double scale = std::max(1.0, std::abs(before.Mass()));
                if (std::abs(after.Mass() - before.Mass()) <= 1e-6 * scale) {
                    std::unique_ptr<BRepAlgoAPI_BooleanOperation> ask;
                    if (op == Combine::Cut)
                        ask = std::make_unique<BRepAlgoAPI_Common>();   // what the tools share with the body
                    else
                        ask = std::make_unique<BRepAlgoAPI_Cut>();      // the tools less the body: what joins it
                    TopTools_ListOfShape askArgs, askTools;
                    if (op == Combine::Cut)
                        askArgs = arguments, askTools = tools;
                    else
                        askArgs = tools, askTools = arguments;
                    ask->SetArguments(askArgs);
                    ask->SetTools(askTools);
                    ask->SetRunParallel(true);
                    ask->Build();
                    if (ask->IsDone() && !ask->HasErrors()) {
                        GProp_GProps g;
                        BRepGProp::VolumeProperties(ask->Shape(), g);
                        if (g.Mass() > 1e-4 * scale) {
                            engineLog("engine: %s with %zu tool(s): came back %.4f mm3 as it went in (%.4f), though the tools %s %.4f mm3; not used\n",
                                      names[int(op)], with.size(), after.Mass(), before.Mass(),
                                      op == Combine::Cut ? "share" : "add", g.Mass());
                            m_whyNot = kUnchangedWhy;
                            return 0;
                        }
                    }
                }
            }
            // One tool of several left out (2026-12-09, the same cap with a 60 mm countersink: its bore cut, its cone
            // dropped whole at 0.00001 mm, 3220 mm3 left where an exact cut leaves 757; no error, no warning, and the
            // cone's faces still not marked deleted in the Boolean's history). A cut with several tools (up to
            // kCheckedTools, one more exact Boolean each time): the volume all the tools share with the body asked
            // exactly, and the result has to be short of the body by it, within 0.5 % (volumes of long free-form
            // faces can be out by a little; the faults seen are far past it).
            if (op == Combine::Cut && with.size() > 1 && with.size() <= kCheckedTools && !omamake::stopAsked() &&
                cutLeftOut(first, tools, result, names[int(op)])) {
                m_whyNot = kUnchangedWhy;
                return 0;
            }
            if (const TopoDS_Shape exact = exactSections(result, first, tools); !exact.IsNull())
                result = exact;
            if (omamake::stopAsked()) {     // GB-089: between the Boolean's own steps too
                say("stopped (time limit or low memory)");
                m_whyNot = "it was stopped before it finished";
                return 0;
            }
            // Faces left lying in one surface become one, as in Fusion: a filled hole otherwise leaves
            // its rim drawn as a circle on the face (owner, 2026-11-03). FreeCAD's way first
            // (refine.h): every group of faces on exactly one plane, cylinder or cone made one face;
            // OpenCascade's merge after it, for spheres, rings and free-form faces. Within 0.0001 mm
            // and 0.00000001 rad, under 0.00001 in even across 20 ft. The full check runs once, on the merged result.
            const auto merging = std::chrono::steady_clock::now();
            TopoDS_Shape merged = result;
            // A free-form face lying on a cylinder beside it (within 0.00001 mm) put on that very cylinder first, as the
            // thread pieces do (2026-12-09: a Varta cap's thread cut whole, its groove floor on its relief bore's
            // cylinder; the merge below then joined the floor's pieces into a spline 0.00015 mm off round, and the
            // thread read as modified; Lite's is that one cylinder face). Same surface, one surface.
            int onRounds = 0;
            if (const TopoDS_Shape moved = refine::onShaftSurfaces(merged, &onRounds); !moved.IsNull()) {
                merged = moved;
                engineLog("engine: %s: %d free-form face(s) put on the cylinder they lie on\n", names[int(op)], onRounds);
            }
            if (const TopoDS_Shape refined = refine::sameSurfaces(merged); !refined.IsNull())
                merged = refined;
            TopoDS_Shape unified = merged;
            if (mergeable(merged, m_chamfering)) {
                // A hole's two halves are left apart if joined they couldn't be drawn (refine.h).
                if (const TopoDS_Shape drawable = refine::unifyDrawable(merged, kMergeLinear, kMergeAngular); !drawable.IsNull())
                    unified = drawable;
            } else {
                engineLog("engine: %s: an edge lacks its curve on a face, so faces weren't merged (OpenCascade's merge would crash)\n", names[int(op)]);
            }
            // Kept only if sound, with no face of no area, and no looser than what went in or 0.00001 in:
            // a boolean that has to widen an edge past that glued together things that don't really
            // meet. A cut of a converted model whose walls lay a hair off the tool's came back valid and
            // closed that way, with edges loosened to 0.31 mm (the model's own were 0.06) and next to
            // nothing cut away (2026-11-05).
            double allowed = std::max(m_accuracy, loosest(first));
            for (TopTools_ListIteratorOfListOfShape it(tools); it.More(); it.Next())
                allowed = std::max(allowed, loosest(it.Value()));
            enum class Flaw { None, Unsound, Empty, Loose, Gone };
            double worst = 0;
            // Nothing at all left is right only for a cut whose tools cover the whole body: the
            // empty result otherwise passed every check here (no faces, so nothing unsound), and a
            // 2 mm cut of a converted hinge said "done" with the body gone (round 5). Asked once, of
            // the volume the body and the tools share against the body's own.
            int gone = -1;
            auto takenAway = [&]() {
                if (gone < 0) {
                    gone = 0;
                    if (op == Combine::Cut) {
                        BRepAlgoAPI_Common shared;
                        shared.SetArguments(arguments);
                        shared.SetTools(tools);
                        shared.SetRunParallel(true);
                        shared.SetFuzzyValue(fuzz);
                        shared.Build();
                        GProp_GProps body, common;
                        BRepGProp::VolumeProperties(first, body);
                        if (shared.IsDone() && !shared.HasErrors()) {
                            BRepGProp::VolumeProperties(shared.Shape(), common);
                            gone = std::abs(common.Mass() - body.Mass()) <= 1e-6 * std::max(1.0, std::abs(body.Mass()));
                        }
                    }
                }
                return gone == 1;
            };
            // Worst first, as the reason given: nothing left where something should be, loosened (the
            // cause: a sliver face or a crack can come of it), then a face of no area, then anything
            // else unsound.
            auto flaw = [&](const TopoDS_Shape &shape) {
                if (!TopExp_Explorer(shape, TopAbs_SOLID).More() && !takenAway())
                    return Flaw::Gone;
                worst = loosest(shape);
                if (worst > allowed)
                    return Flaw::Loose;
                if (hasEmptyFace(shape))
                    return Flaw::Empty;
                return soundSolid(shape) ? Flaw::None : Flaw::Unsound;
            };
            if (omamake::stopAsked()) {     // GB-089
                say("stopped (time limit or low memory)");
                m_whyNot = "it was stopped before it finished";
                return 0;
            }
            const Flaw mergedFlaw = flaw(unified);
            if (mergedFlaw == Flaw::None) {
                say("done, faces in one surface merged");
                engineLog("engine: %s, merged and checked in %.2f s, loosest edge %.2g mm (allowed %.2g)\n", names[int(op)],
                             std::chrono::duration<double>(std::chrono::steady_clock::now() - merging).count(), worst, allowed);
                return keepSound(unified);
            }
            const double mergedWorst = worst;
            // OpenCascade's merge spoiled it: the exact one alone (planes, cylinders, cones; refine.h) still joins
            // what lies in one plane. Without it a threaded shaft's base kept rings of edges on the face round it
            // (2026-11-20, owner: "a strange ringed pattern at the base").
            if (!merged.IsSame(result) && !merged.IsSame(unified) && flaw(merged) == Flaw::None) {
                say("done, faces in one plane or cylinder merged (OpenCascade's merge spoiled it)");
                return keepSound(merged);
            }
            Flaw unmerged = flaw(result);
            if (unmerged == Flaw::None) {
                say("done, faces not merged (the merge spoiled it)");
                return keepSound(result);
            }
            // GB-094: refused only for a face of no area: the cut's sliver faces folded in (foldTinyFaces), then
            // merged and checked in full again, as above.
            if ((mergedFlaw == Flaw::Empty || unmerged == Flaw::Empty) && !omamake::stopAsked()) {
                if (const TopoDS_Shape folded = foldTinyFaces(result, allowed); !folded.IsNull()) {
                    TopoDS_Shape foldedMerged = folded;
                    if (const TopoDS_Shape refined = refine::sameSurfaces(folded); !refined.IsNull())
                        foldedMerged = refined;
                    if (mergeable(foldedMerged, m_chamfering))
                        if (const TopoDS_Shape drawable = refine::unifyDrawable(foldedMerged, kMergeLinear, kMergeAngular); !drawable.IsNull())
                            foldedMerged = drawable;
                    if (flaw(foldedMerged) == Flaw::None) {
                        say("done, sliver faces folded in and faces in one surface merged");
                        return keepSound(foldedMerged);
                    }
                    if (flaw(folded) == Flaw::None) {
                        say("done, sliver faces folded in, faces not merged");
                        return keepSound(folded);
                    }
                }
            }
            // Refused as unsound: merged again with the pieces of one free-form edge joined into one (OpenCascade's
            // merge with its B-spline joining on; the usual merge leaves it off). Hammer test 2026-12-07: a 3/4-10
            // shaft's foot bevel joined on split the crest strip's helix edges, and the strip came out
            // BRepCheck_UnorientableShape, merged or not; joined back into whole helix edges it checked sound. Kept
            // only if it passes every check above (sound, drawable, no looser than what went in).
            if ((mergedFlaw == Flaw::Unsound || unmerged == Flaw::Unsound) && mergeable(merged, m_chamfering) && !omamake::stopAsked()) {
                try {
                    ShapeUpgrade_UnifySameDomain joinEdges(merged, true, true, true);
                    joinEdges.SetLinearTolerance(kMergeLinear);
                    joinEdges.SetAngularTolerance(kMergeAngular);
                    joinEdges.Build();
                    const TopoDS_Shape whole = joinEdges.Shape();
                    if (!whole.IsNull() && refine::roundsDraw(whole) && flaw(whole) == Flaw::None) {
                        say("done, faces in one surface merged and free-form edges in pieces joined (merged as usual it wasn't sound)");
                        return keepSound(whole);
                    }
                    engineLog("engine: %s: merged with free-form edges joined, still not sound\n", names[int(op)]);
                } catch (const Standard_Failure &) {
                    engineLog("engine: %s: merging with free-form edges joined failed in OpenCascade\n", names[int(op)]);
                }
            }
            if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: a refused Boolean's inputs and result as files
                static int n = 0;
                const std::string at = std::string(dump) + "/refused-" + std::to_string(++n);
                BRepTools::Write(first, (at + "-body.brep").c_str());
                BRep_Builder b;
                TopoDS_Compound all;
                b.MakeCompound(all);
                for (TopTools_ListIteratorOfListOfShape it(tools); it.More(); it.Next())
                    b.Add(all, it.Value());
                BRepTools::Write(all, (at + "-tools.brep").c_str());
                BRepTools::Write(result, (at + "-result.brep").c_str());
                engineLog("engine: refused %s dumped as %s-*.brep\n", names[int(op)], at.c_str());
            }
            {   // The refused result, described for the log (both forms).
                std::string merged, unmergedReport;
                describe(unified, merged);
                describe(result, unmergedReport);
                engineLog("engine: the refused result, faces merged:\n%s", merged.c_str());
                engineLog("engine: the refused result, faces not merged:\n%s", unmergedReport.c_str());
            }
            // The reason given is the telling one of the two.
            auto rank = [](Flaw f) { return f == Flaw::Gone ? 4 : f == Flaw::Loose ? 3 : f == Flaw::Empty ? 2 : 1; };
            if (rank(mergedFlaw) > rank(unmerged)) {
                unmerged = mergedFlaw;
                worst = mergedWorst;
            }
            // Said plainly, as Fusion does.
            if (unmerged == Flaw::Gone) {
                say("nothing came back, though the tools don't cover the whole body; not used");
                m_whyNot = "the result came back empty, though the cut doesn't take the whole body away";
            } else if (unmerged == Flaw::Empty) {
                say("result has a face of no area (parts of one surface meeting along a line), not used");
                m_whyNot = "the result would touch itself along a line, leaving a face with no area there";
            } else if (unmerged == Flaw::Loose) {
                engineLog("engine: loosest edge %.4f mm, allowed %.4f\n", worst, allowed);
                logLoose("merged", unified, allowed);
                logLoose("unmerged", result, allowed);
                say("result had to be loosened past what went in to fit together, not used");
                m_whyNot = std::string("the shapes don't quite meet where they should: the result would be looser than ") + (m_accuracy > kAccuracy ? "0.00004" : "0.00001") + " in there";
            } else {
                say("result isn't a sound solid (invalid, or a crack with a face on one side only), not used");
                m_whyNot = "the result wouldn't be a sound solid";
            }
        } catch (const Standard_Failure &failure) {
            say(failure.GetMessageString());
            m_whyNot = "the shapes couldn't be worked out where they meet";
        }
        return 0;
    }

    std::string whyNot() const override { return m_whyNot; }

    // GB-093 (owner, 2026-11-17): see engine.h and wallclear.h. A cut whose profile was projected from the bodies
    // it cuts has walls lying on the bodies' own walls; OpenCascade's Boolean then has to settle faces a hair apart
    // and can leave a sliver solid and a loosened corner (b205d, 2026-11-17: 0.377 mm). The work itself is shared
    // with the Lite engine (wallclear.cpp); here only the bodies' triangles are handed over.
    std::string clearWalls(Profile &profile, const Placement &place, double from, double to,
                           const std::vector<BodyId> &bodies, double gap) override {
        const auto started = std::chrono::steady_clock::now();
        if (gap <= 0 || bodies.empty() || std::abs(to - from) < 1e-9)
            return {};
        try {
            std::vector<WallTriangle> tris;
            std::vector<WallBox> boxes;
            std::size_t counted = 0;
            for (const BodyId id : bodies) {
                const auto found = m_bodies.find(id);
                if (found == m_bodies.end())
                    continue;
                ++counted;
                TopTools_IndexedMapOfShape all;
                TopExp::MapShapes(found->second, TopAbs_FACE, all);
                for (int f = 1; f <= all.Extent(); ++f) {
                    const TopoDS_Face face = TopoDS::Face(all(f));
                    TopLoc_Location loc;
                    const Handle(Poly_Triangulation) mesh = BRep_Tool::Triangulation(face, loc);
                    if (mesh.IsNull() || mesh->NbTriangles() == 0) {
                        Bnd_Box box;
                        BRepBndLib::Add(face, box, false);
                        if (box.IsVoid())
                            continue;
                        WallBox b;
                        box.Get(b.lo[0], b.lo[1], b.lo[2], b.hi[0], b.hi[1], b.hi[2]);
                        boxes.push_back(b);
                        continue;
                    }
                    const bool planar = BRepAdaptor_Surface(face, false).GetType() == GeomAbs_Plane;
                    const gp_Trsf where = loc.Transformation();
                    const bool reversed = face.Orientation() == TopAbs_REVERSED;
                    for (int k = 1; k <= mesh->NbTriangles(); ++k) {
                        int n[3];
                        mesh->Triangle(k).Get(n[0], n[1], n[2]);
                        if (reversed)
                            std::swap(n[1], n[2]);
                        WallTriangle t;
                        t.flat = planar;
                        t.pad = planar ? 0 : mesh->Deflection();
                        for (int c = 0; c < 3; ++c) {
                            const gp_Pnt q = mesh->Node(n[c]).Transformed(where);
                            t.p[c][0] = q.X();
                            t.p[c][1] = q.Y();
                            t.p[c][2] = q.Z();
                        }
                        tris.push_back(t);
                    }
                }
            }
            const std::string line = clearWallsOn(profile, place, from, to, bodies.size(), tris, boxes, gap, started);
            if (!line.empty())
                engineLog("engine: wall clearance: %s\n", line.c_str());
            return line;
        } catch (const Standard_Failure &) {
            return {};
        }
    }

    bool inspect(BodyId body, std::string &report) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end()) {
            report = "no such body\n";
            return false;
        }
        try {
            // Checked in full already, by the same test, when the Boolean made it: said so, not done twice
            // (doing it again doubled the time of every extrude in the test suites).
            if (m_sound.count(body)) {
                report = "sound: yes (checked in full when it was made)\n";
                return true;
            }
            // Otherwise the test itself, and the full description (slow on a big model) only if it fails.
            if (soundSolid(found->second) && !hasEmptyFace(found->second)) {
                report = "sound: yes\n";
                return true;
            }
            return describe(found->second, report);
        } catch (const Standard_Failure &failure) {
            report += std::string("the check itself failed: ") + failure.GetMessageString() + "\n";
            return false;
        }
    }

    std::string takeTrace() override {
        const std::lock_guard<std::mutex> hold(g_traceLock);
        std::string out;
        out.swap(g_trace);
        return out;
    }

    // ---- Model Chamfer (chamfer.cpp does the work) ----

    // The body's edges as its mesh numbers them (meshed first if it hasn't been, as the numbers need).
    std::vector<ShownEdge> edgesOf(BodyId body) const {
        const TopoDS_Shape &shape = m_bodies.at(body);
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
            TopLoc_Location loc;
            if (BRep_Tool::Triangulation(TopoDS::Face(e.Current()), loc).IsNull()) {
                (void)mesh(body);
                break;
            }
        }
        TopTools_IndexedMapOfShape seams;
        return shownEdges(shape, seams);
    }

    // The items for chamfer.cpp: each edge with the face d1 is measured on (per set, the face most of the set's
    // edges share; the other one when flipped). Edges that aren't there are left out (and named in `missing`).
    std::vector<chamfer::Item> chamferItems(BodyId body, const std::vector<ChamferEdge> &edges, std::vector<int> *missing) const {
        const TopoDS_Shape &shape = m_bodies.at(body);
        const std::vector<ShownEdge> shown = edgesOf(body);
        TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
        TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
        std::map<int, std::vector<std::pair<TopoDS_Face, int>>> counts;    // per set: faces and how many edges touch each
        const auto facesOf = [&](const TopoDS_Edge &e) {
            std::vector<TopoDS_Face> out;
            if (!edgeFaces.Contains(e))
                return out;
            for (const TopoDS_Shape &f : edgeFaces.FindFromKey(e))
                if (std::none_of(out.begin(), out.end(), [&](const TopoDS_Face &g) { return g.IsSame(f); }))
                    out.push_back(TopoDS::Face(f));
            return out;
        };
        for (const ChamferEdge &c : edges) {
            if (c.edge < 0 || std::size_t(c.edge) >= shown.size())
                continue;
            for (const TopoDS_Face &f : facesOf(shown[std::size_t(c.edge)].edge)) {
                auto &list = counts[c.set];
                auto found = std::find_if(list.begin(), list.end(), [&](const auto &p) { return p.first.IsSame(f); });
                if (found == list.end())
                    list.emplace_back(f, 1);
                else
                    ++found->second;
            }
        }
        std::vector<chamfer::Item> out;
        for (const ChamferEdge &c : edges) {
            if (c.edge < 0 || std::size_t(c.edge) >= shown.size()) {
                if (missing)
                    missing->push_back(c.edge);
                continue;
            }
            const TopoDS_Edge &e = shown[std::size_t(c.edge)].edge;
            const std::vector<TopoDS_Face> faces = facesOf(e);
            if (faces.size() != 2) {
                if (missing)
                    missing->push_back(c.edge);
                continue;
            }
            int best = -1, ref = 0;
            for (int k = 0; k < 2; ++k)
                for (const auto &[f, n] : counts[c.set])
                    if (f.IsSame(faces[std::size_t(k)]) && n > best) {
                        best = n;
                        ref = k;
                    }
            if (c.flip)
                ref = 1 - ref;
            chamfer::Item it;
            it.edge = e;
            it.ref = faces[std::size_t(ref)];
            it.kind = c.kind == 1 ? chamfer::Kind::Two : c.kind == 2 ? chamfer::Kind::Angle : c.kind == 3 ? chamfer::Kind::Fillet
                    : c.kind == 4 ? chamfer::Kind::Chord : chamfer::Kind::Equal;
            it.d1 = c.d1;
            it.d2 = c.kind == 1 ? c.d2 : c.d1;
            it.angle = c.angle * M_PI / 180;
            it.id = c.edge;
            it.sweep = m_sweepEdges;
            // Every part of an edge cut only where a seam ends on it, each on its own same two faces.
            for (const TopoDS_Edge &piece : shown[std::size_t(c.edge)].pieces) {
                it.edge = piece;
                out.push_back(it);
            }
        }
        return out;
    }

    // A body's corners as the mesh numbers them (Mesh::points), for points picked to chamfer or round.
    std::vector<TopoDS_Vertex> cornersOf(BodyId body) const {
        const TopoDS_Shape &shape = m_bodies.at(body);
        TopTools_IndexedMapOfShape seams;
        shownEdges(shape, seams);
        return shownCorners(shape, seams);
    }
    std::vector<chamfer::Point> chamferPoints(BodyId body, const std::vector<ChamferEdge> &edges, std::vector<int> *missing) const {
        std::vector<chamfer::Point> out;
        const std::vector<TopoDS_Vertex> corners = cornersOf(body);
        for (const ChamferEdge &c : edges) {
            if (c.point < 0)
                continue;
            if (std::size_t(c.point) >= corners.size()) {
                if (missing)
                    missing->push_back(-1 - c.point);
                continue;
            }
            const gp_Pnt p = BRep_Tool::Pnt(corners[std::size_t(c.point)]);
            chamfer::Point pt;
            pt.at[0] = p.X();
            pt.at[1] = p.Y();
            pt.at[2] = p.Z();
            pt.kind = c.kind == 3 ? chamfer::Kind::Fillet : c.kind == 4 ? chamfer::Kind::Chord : chamfer::Kind::Equal;
            pt.size = c.d1;
            pt.id = -1 - c.point;
            out.push_back(pt);
        }
        return out;
    }

    // Edges and points together (GB-055): when a point's cut won't go cleanly on what OpenCascade's own
    // chamfer of the edges left (loose B-spline faces), the edges are all run through instead (exact turned and
    // swept faces) and the points cut from that; the one with fewer left sharp is kept.
    BodyId chamfer(BodyId body, const std::vector<ChamferEdge> &all, ChamferCorner corner, ChamferReport &report) override {
        const BodyId first = chamferOnce(body, all, corner, report);
        const bool mixed = std::any_of(all.begin(), all.end(), [](const ChamferEdge &c) { return c.point >= 0; })
                        && std::any_of(all.begin(), all.end(), [](const ChamferEdge &c) { return c.point < 0; });
        const bool pointsLeft = std::any_of(report.skipped.begin(), report.skipped.end(), [&](int id) {
            return std::any_of(all.begin(), all.end(), [&](const ChamferEdge &c) { return c.point >= 0 && -1 - c.point == id; });
        });
        if (!mixed || m_sweepEdges || (first && !pointsLeft) || corner == ChamferCorner::Miter)
            return first;
        const std::string whyFirst = m_whyNot;
        ChamferReport again;
        m_sweepEdges = true;
        const BodyId second = chamferOnce(body, all, corner, again);
        m_sweepEdges = false;
        engineLog("engine: edges and points again with every edge run through: %s (%zu left sharp, before %zu)\n",
                  second ? "made" : "nothing made", again.skipped.size(), report.skipped.size());
        if (second && (!first || again.skipped.size() < report.skipped.size())) {
            if (first)
                release(first);
            report = again;
            return second;
        }
        if (second)
            release(second);
        m_whyNot = whyFirst;
        return first;
    }
    BodyId chamferOnce(BodyId body, const std::vector<ChamferEdge> &all, ChamferCorner corner, ChamferReport &report) {
        m_whyNot.clear();
        report = {};
        // Points (GB-053): their cuts worked out on the body as it is, then cut from what the set's edges leave
        // (GB-055: found again on the edges' result, a point the rounds had moved or taken was left sharp and
        // the rest went on quietly; past where an edge's round and a point's meet, they now overlap and take
        // the body down together, as two edges' rounds do).
        std::vector<ChamferEdge> edges, points;
        for (const ChamferEdge &c : all)
            (c.point >= 0 ? points : edges).push_back(c);
        if (!points.empty()) {
            try {
                const bool round = points.front().kind == 3 || points.front().kind == 4;
                std::vector<int> missing;
                const std::vector<chamfer::Point> pts = chamferPoints(body, points, &missing);
                for (const chamfer::Point &p : pts)
                    if (!(p.size > 0)) {
                        m_whyNot = "the size must be above 0";
                        return 0;
                    }
                BodyId from = body;
                ChamferReport edgeReport;
                if (!edges.empty()) {
                    from = chamfer(body, edges, corner, edgeReport);
                    if (!from)
                        return 0;
                }
                chamfer::Report r;
                const auto started = std::chrono::steady_clock::now();
                const TopoDS_Shape made = chamfer::points(usable(from), pts,
                    [](const TopoDS_Shape &s) { return !s.IsNull() && soundSolid(s) && !hasEmptyFace(s); },
                    [this](const TopoDS_Shape &shape, const std::vector<TopoDS_Shape> &tools, bool cut) {
                        const BodyId a = keep(shape);
                        std::vector<BodyId> with;
                        for (const TopoDS_Shape &t : tools)
                            with.push_back(keep(t));
                        m_chamfering = true;
                        const BodyId got = combineAt(a, with, cut ? Combine::Cut : Combine::Join, kTouching);
                        m_chamfering = false;
                        const TopoDS_Shape out = got ? m_bodies.at(got) : TopoDS_Shape();
                        release(a);
                        for (const BodyId b : with)
                            release(b);
                        if (got)
                            release(got);
                        return out;
                    },
                    [](const std::string &line) { engineLog("engine: %s\n", line.c_str()); }, r, usable(body));
                engineLog("engine: %s of %zu point(s): %s, %.2f s\n", round ? "fillet" : "chamfer", pts.size(), made.IsNull() ? "nothing made" : "made",
                          std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
                if (from != body)
                    release(from);
                report = edgeReport;
                report.skipped.insert(report.skipped.end(), missing.begin(), missing.end());
                report.skipped.insert(report.skipped.end(), r.skipped.begin(), r.skipped.end());
                report.ranThrough.insert(report.ranThrough.end(), r.ranThrough.begin(), r.ranThrough.end());
                for (const std::string &n : r.notes)
                    report.note += (report.note.empty() ? "" : " ") + n;
                if (made.IsNull()) {
                    m_whyNot = r.consumed ? "that would take the whole body away" : "nothing could be done to the points";
                    return 0;
                }
                if (edges.empty() && r.skipped.size() + missing.size() >= points.size()) {     // nothing done
                    m_whyNot = report.note.empty() ? std::string("no point could be done") : report.note;
                    return 0;
                }
                return keepSound(made);
            } catch (Standard_Failure &e) {
                m_whyNot = e.GetMessageString() ? e.GetMessageString() : "OpenCascade failed";
                return 0;
            }
        }
        try {
            std::vector<int> missing;
            const std::vector<chamfer::Item> items = chamferItems(body, edges, &missing);
            report.skipped = missing;
            const bool round = !edges.empty() && (edges.front().kind == 3 || edges.front().kind == 4);
            if (items.empty()) {
                m_whyNot = round ? "none of those edges is there to fillet" : "none of those edges is there to chamfer";
                return 0;
            }
            for (const chamfer::Item &it : items)
                if (it.d1 <= 0 || it.d2 <= 0 || (it.kind == chamfer::Kind::Angle && (it.angle <= 0 || it.angle >= M_PI / 2))) {
                    m_whyNot = it.kind == chamfer::Kind::Angle ? "the distance must be above 0 and the angle between 0 and 90 degrees"
                                                               : "the distances must be above 0";
                    return 0;
                }
            chamfer::Report r;
            const auto started = std::chrono::steady_clock::now();
            const TopoDS_Shape made = chamfer::make(
                usable(body), items,
                corner == ChamferCorner::Miter ? chamfer::Corner::Miter : corner == ChamferCorner::Blend ? chamfer::Corner::Blend : chamfer::Corner::Chamfer,
                [](const TopoDS_Shape &s) { return !s.IsNull() && soundSolid(s) && !hasEmptyFace(s); },
                [this](const TopoDS_Shape &shape, const std::vector<TopoDS_Shape> &tools, bool cut) {
                    // Through the engine's own checked join or cut (mended, merged, checked), on bodies kept for it.
                    const BodyId a = keep(shape);
                    std::vector<BodyId> with;
                    for (const TopoDS_Shape &t : tools)
                        with.push_back(keep(t));
                    m_chamfering = true;
                    const BodyId made = combineAt(a, with, cut ? Combine::Cut : Combine::Join, kTouching);
                    m_chamfering = false;
                    const TopoDS_Shape out = made ? m_bodies.at(made) : TopoDS_Shape();
                    release(a);
                    for (const BodyId b : with)
                        release(b);
                    if (made)
                        release(made);
                    return out;
                },
                [](const std::string &line) { engineLog("engine: %s\n", line.c_str()); }, r);
            engineLog("engine: chamfer of %zu edge(s): %s, %.2f s\n", items.size(), made.IsNull() ? "nothing made" : "made",
                      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
            report.ranThrough = r.ranThrough;
            report.skipped.insert(report.skipped.end(), r.skipped.begin(), r.skipped.end());
            for (const std::string &n : r.notes)
                report.note += (report.note.empty() ? "" : " ") + n;
            if (made.IsNull()) {
                m_whyNot = r.consumed ? (round ? "the fillets meet and would take the whole body away" : "the chamfers meet and would take the whole body away")
                                      : round ? "no edge could be filleted, not even by running the round through"
                                              : "no edge could be chamfered, not even by running the bevel through";
                return 0;
            }
            return keepSound(made);
        } catch (Standard_Failure &e) {
            m_whyNot = e.GetMessageString() ? e.GetMessageString() : "OpenCascade failed";
            return 0;
        }
    }

    // Construction planes (owner, 2026-11-19): the face's exact surface near a point.
    bool surfaceAt(BodyId body, int faceNumber, const double near[3], SurfaceAt &out) const override {
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (faceNumber < 0 || faceNumber >= faces.Extent())
                return false;
            const TopoDS_Face face = TopoDS::Face(faces(faceNumber + 1));
            const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
            if (surface.IsNull())
                return false;
            GeomAPI_ProjectPointOnSurf onto(gp_Pnt(near[0], near[1], near[2]), surface);
            if (!onto.NbPoints())
                return false;
            double u = 0, v = 0;
            onto.LowerDistanceParameters(u, v);
            GeomLProp_SLProps props(surface, u, v, 1, 1e-9);
            if (!props.IsNormalDefined())
                return false;
            gp_Dir n = props.Normal();
            if (face.Orientation() == TopAbs_REVERSED)
                n.Reverse();
            const gp_Pnt p = props.Value();
            gp_Vec du = props.D1U(), dv = props.D1V();
            if (du.Magnitude() < 1e-12)
                du = gp_Vec(n).Crossed(dv);
            du.Normalize();
            gp_Vec sv = gp_Vec(n).Crossed(du);       // square to u, in the tangent plane
            if (sv.Dot(dv) < 0)
                sv.Reverse();
            for (int k = 0; k < 3; ++k) {
                out.point[k] = p.Coord(k + 1);
                out.normal[k] = n.Coord(k + 1);
                out.u[k] = du.Coord(k + 1);
                out.v[k] = sv.Coord(k + 1);
            }
            BRepAdaptor_Surface s(face);
            out.kind = 3;
            gp_Ax1 axis;
            if (s.GetType() == GeomAbs_Plane) {
                out.kind = 0;
            } else if (s.GetType() == GeomAbs_Cylinder) {
                out.kind = 1;
                axis = s.Cylinder().Axis();
            } else if (s.GetType() == GeomAbs_Cone) {
                out.kind = 2;
                axis = s.Cone().Axis();
            }
            if (out.kind == 1 || out.kind == 2) {
                const gp_Pnt a = axis.Location();
                const gp_Dir d = axis.Direction();
                for (int k = 0; k < 3; ++k) {
                    out.axisPoint[k] = a.Coord(k + 1);
                    out.axisDir[k] = d.Coord(k + 1);
                }
                const gp_Vec ap(a, p);
                out.radius = ap.Crossed(gp_Vec(d)).Magnitude();
            }
            return true;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    bool edgeAt(BodyId body, int edgeNumber, double along, double point[3], double tangent[3], double &length) const override {
        try {
            const std::vector<ShownEdge> shown = edgesOf(body);
            if (edgeNumber < 0 || std::size_t(edgeNumber) >= shown.size())
                return false;
            const ShownEdge &picked = shown[std::size_t(edgeNumber)];
            const TopoDS_Wire wire = picked.pieces.size() > 1 ? shownWire(picked) : TopoDS_Wire();
            if (picked.pieces.size() > 1 && wire.IsNull())
                return false;
            const std::unique_ptr<Adaptor3d_Curve> curve = picked.pieces.size() > 1
                ? std::unique_ptr<Adaptor3d_Curve>(new BRepAdaptor_CompCurve(wire))
                : std::unique_ptr<Adaptor3d_Curve>(new BRepAdaptor_Curve(picked.edge));
            const Adaptor3d_Curve &c = *curve;
            const double first = c.FirstParameter(), last = c.LastParameter();
            length = GCPnts_AbscissaPoint::Length(c, first, last);
            const double inside = std::max(0.0, std::min(length, along));
            const double at = inside <= 0 ? first : inside >= length ? last : GCPnts_AbscissaPoint(c, inside, first).Parameter();
            gp_Pnt p;
            gp_Vec d;
            c.D1(at, p, d);
            if (d.Magnitude() < 1e-12)
                return false;
            d.Normalize();
            const double past = along - inside;      // beyond an end: on along the end's direction
            for (int k = 0; k < 3; ++k) {
                point[k] = p.Coord(k + 1) + d.Coord(k + 1) * past;
                tangent[k] = d.Coord(k + 1);
            }
            return true;
        } catch (const Standard_Failure &) {
            return false;
        }
    }

    // Exact faces and edges (ExactShape, 2026-11-27): straight off the solid's own surfaces and curves.
    bool exactShape(BodyId body, ExactShape &out) const override {
        if (!m_bodies.count(body))
            return false;
        out = ExactShape{};
        const auto put = [](double *to, const gp_XYZ &v) { to[0] = v.X(), to[1] = v.Y(), to[2] = v.Z(); };
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            for (int i = 1; i <= faces.Extent(); ++i) {
                const TopoDS_Face face = TopoDS::Face(faces(i));
                const ExactSurface s = exactSurfaceOf(face);
                out.faces.push_back(s);
            }
            // How each edge joins the rest: its faces (the solid's own record of them) and its end vertices.
            TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
            TopExp::MapShapesAndUniqueAncestors(m_bodies.at(body), TopAbs_EDGE, TopAbs_FACE, edgeFaces);
            TopTools_IndexedMapOfShape vertices;   // the corners found so far, by the solid's own vertex
            const auto link = [&](const ShownEdge &shown, ExactCurve &e) {
                std::vector<int> on;
                for (const TopoDS_Edge &piece : shown.pieces.empty() ? std::vector<TopoDS_Edge>{shown.edge} : shown.pieces)
                    if (const TopTools_ListOfShape *fs = edgeFaces.Seek(piece))
                        for (const TopoDS_Shape &f : *fs)
                            if (const int i = faces.FindIndex(f) - 1; i >= 0 && std::find(on.begin(), on.end(), i) == on.end())
                                on.push_back(i);
                std::sort(on.begin(), on.end());
                for (std::size_t k = 0; k < 2 && k < on.size(); ++k)
                    e.faces[k] = on[k];
                if (e.closed)
                    return;
                // Its two end vertices: of the whole edge (parts joined where a seam ends: the first part's and the
                // last's ends that no other part shares), each to the end a or b it sits at.
                std::vector<TopoDS_Vertex> ends;
                const std::vector<TopoDS_Edge> parts = shown.pieces.empty() ? std::vector<TopoDS_Edge>{shown.edge} : shown.pieces;
                std::vector<TopoDS_Vertex> all;
                for (const TopoDS_Edge &piece : parts) {
                    TopoDS_Vertex v1, v2;
                    TopExp::Vertices(piece, v1, v2);
                    all.push_back(v1), all.push_back(v2);
                }
                for (const TopoDS_Vertex &v : all) {
                    if (v.IsNull())
                        continue;
                    int seen = 0;
                    for (const TopoDS_Vertex &w : all)
                        seen += w.IsSame(v) ? 1 : 0;
                    if (seen == 1)
                        ends.push_back(v);
                }
                if (ends.size() != 2)
                    return;
                const gp_Pnt a(e.a[0], e.a[1], e.a[2]);
                if (BRep_Tool::Pnt(ends[1]).Distance(a) < BRep_Tool::Pnt(ends[0]).Distance(a))
                    std::swap(ends[0], ends[1]);
                for (int k = 0; k < 2; ++k) {
                    int i = vertices.FindIndex(ends[std::size_t(k)]);
                    if (i == 0) {
                        i = vertices.Add(ends[std::size_t(k)]);
                        const gp_Pnt p = BRep_Tool::Pnt(ends[std::size_t(k)]);
                        out.corners.push_back({p.X(), p.Y(), p.Z()});
                    }
                    e.corners[k] = i - 1;
                }
            };
            for (const ShownEdge &shown : edgesOf(body)) {
                ExactCurve e;
                try {
                    const BRepAdaptor_Curve a(shown.edge);
                    put(e.a, a.Value(a.FirstParameter()).XYZ());
                    put(e.b, a.Value(a.LastParameter()).XYZ());
                    e.closed = BRep_Tool::IsClosed(shown.edge) || a.Value(a.FirstParameter()).Distance(a.Value(a.LastParameter())) < 1e-9;
                    // Parts joined where a seam ends: the whole edge's two ends.
                    if (shown.pieces.size() > 1)
                        if (const TopoDS_Wire w = shownWire(shown); !w.IsNull()) {
                            const BRepAdaptor_CompCurve all(w);
                            put(e.a, all.Value(all.FirstParameter()).XYZ());
                            put(e.b, all.Value(all.LastParameter()).XYZ());
                            e.closed = all.Value(all.FirstParameter()).Distance(all.Value(all.LastParameter())) < 1e-9;
                        }
                    if (a.GetType() == GeomAbs_Line) {
                        e.kind = ExactCurve::Line;
                        put(e.c, a.Line().Location().XYZ());
                        put(e.d, a.Line().Direction().XYZ());
                    } else if (a.GetType() == GeomAbs_Circle) {
                        e.kind = ExactCurve::Circle;
                        put(e.c, a.Circle().Location().XYZ());
                        put(e.d, a.Circle().Axis().Direction().XYZ());
                        e.r = a.Circle().Radius();
                    } else if (a.GetType() == GeomAbs_BSplineCurve && a.Degree() == 1 && a.NbPoles() == 2 && shown.pieces.size() == 1) {
                        // A straight spline of two points (taper.cpp's line3d: a tapered box's slanted corner) is a line
                        // (2026-12-03: it was "other"; Lite names it a line).
                        const gp_Pnt p0 = a.Value(a.FirstParameter()), p1 = a.Value(a.LastParameter());
                        if (p0.Distance(p1) > 1e-12) {
                            e.kind = ExactCurve::Line;
                            put(e.c, p0.XYZ());
                            put(e.d, gp_Vec(p0, p1).Normalized().XYZ());
                        }
                    }
                } catch (const Standard_Failure &) {
                }
                link(shown, e);
                out.edges.push_back(e);
            }
        } catch (const Standard_Failure &) {
            return false;
        }
        return true;
    }

    // Points on a shown edge's own curve (recognizeCurve, 2026-12-03): 513 evenly by its parameter, whole edge (parts
    // joined where a seam ends as one), a to b as exactShape gives them.
    std::vector<std::array<double, 3>> exactEdgePoints(BodyId body, std::size_t edge) const override {
        std::vector<std::array<double, 3>> out;
        if (!m_bodies.count(body))
            return out;
        try {
            const std::vector<ShownEdge> shown = edgesOf(body);
            if (edge >= shown.size())
                return out;
            const auto sample = [&](const Adaptor3d_Curve &a) {
                const double t0 = a.FirstParameter(), t1 = a.LastParameter();
                const int n = 512;
                out.reserve(n + 1);
                for (int i = 0; i <= n; ++i) {
                    const gp_Pnt p = a.Value(t0 + (t1 - t0) * i / n);
                    out.push_back({p.X(), p.Y(), p.Z()});
                }
            };
            if (shown[edge].pieces.size() > 1) {
                if (const TopoDS_Wire w = shownWire(shown[edge]); !w.IsNull())
                    sample(BRepAdaptor_CompCurve(w));
            } else {
                sample(BRepAdaptor_Curve(shown[edge].edge));
            }
        } catch (const Standard_Failure &) {
            out.clear();
        }
        return out;
    }

    // Points spread over a face on its own surface, with the normal out of the body at each (recognizeSurface,
    // 2026-12-03): a grid over its surface's parameters, only those inside the face kept (finer when few are).
    std::vector<std::array<double, 6>> exactFacePoints(BodyId body, std::size_t face, bool coarse) const override {
        std::vector<std::array<double, 6>> out;
        if (!m_bodies.count(body))
            return out;
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (face >= std::size_t(faces.Extent()))
                return out;
            out = sampleFacePoints(TopoDS::Face(faces(int(face) + 1)), coarse);
        } catch (const Standard_Failure &) {
            out.clear();
        }
        return out;
    }

    // Exactly how far each point is from the face (on its surface's nearest point when that lies inside the face, else
    // from the bounded face itself).
    std::vector<double> distancesToFace(BodyId body, std::size_t face, const std::vector<std::array<double, 3>> &pts) const override {
        std::vector<double> out;
        if (!m_bodies.count(body))
            return out;
        try {
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
            if (face >= std::size_t(faces.Extent()))
                return out;
            const TopoDS_Face f = TopoDS::Face(faces(int(face) + 1));
            ShapeAnalysis_Surface on(BRep_Tool::Surface(f));
            BRepTopAdaptor_FClass2d inside(f, 1e-9);
            for (const auto &q : pts) {
                const gp_Pnt p(q[0], q[1], q[2]);
                const gp_Pnt2d uv = on.ValueOfUV(p, 1e-10);
                if (inside.Perform(uv) != TopAbs_OUT) {
                    out.push_back(on.Gap());
                    continue;
                }
                BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(), f);
                out.push_back(d.IsDone() ? d.Value() : -1);
            }
        } catch (const Standard_Failure &) {
            out.clear();
        }
        return out;
    }

    std::vector<int> faceEdges(BodyId body, int faceNumber) const override {
        std::vector<int> out;
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
        if (faceNumber < 0 || faceNumber >= faces.Extent())
            return out;
        TopTools_IndexedMapOfShape own;
        TopExp::MapShapes(faces(faceNumber + 1), TopAbs_EDGE, own);
        const std::vector<ShownEdge> shown = edgesOf(body);
        for (std::size_t i = 0; i < shown.size(); ++i)
            if (own.Contains(shown[i].edge))
                out.push_back(int(i));
        return out;
    }

    std::vector<int> tangentChain(BodyId body, const std::vector<int> &edges) const override {
        const std::vector<ShownEdge> shown = edgesOf(body);
        // Each edge's way out of each of its ends.
        struct End { TopoDS_Vertex v; gp_Vec out; };
        std::vector<std::array<End, 2>> ends(shown.size());
        for (std::size_t i = 0; i < shown.size(); ++i) {
            // Each part's two ends; of an edge in parts, only the ends no other part of it shares.
            std::vector<End> all;
            for (const TopoDS_Edge &piece : shown[i].pieces) {
                BRepAdaptor_Curve c(piece);
                gp_Pnt p;
                gp_Vec t0, t1;
                c.D1(c.FirstParameter(), p, t0);
                c.D1(c.LastParameter(), p, t1);
                TopoDS_Vertex a, b;
                TopExp::Vertices(piece, a, b);
                const bool forward = !a.IsNull() && BRep_Tool::Pnt(a).Distance(c.Value(c.FirstParameter())) < 1e-6;
                const TopoDS_Vertex first = forward ? a : b, last = forward ? b : a;
                all.push_back(End{first, t0.Magnitude() > 1e-12 ? -t0.Normalized() : t0});
                all.push_back(End{last, t1.Magnitude() > 1e-12 ? t1.Normalized() : t1});
            }
            std::vector<End> outer;
            for (const End &x : all)
                if (x.v.IsNull() || std::count_if(all.begin(), all.end(), [&](const End &y) { return !y.v.IsNull() && y.v.IsSame(x.v); }) == 1)
                    outer.push_back(x);
            ends[i] = {outer.size() > 0 ? outer[0] : End{}, outer.size() > 1 ? outer[1] : End{}};
        }
        std::vector<char> in(shown.size(), 0);
        std::vector<int> todo;
        for (const int e : edges)
            if (e >= 0 && std::size_t(e) < shown.size() && !in[std::size_t(e)]) {
                in[std::size_t(e)] = 1;
                todo.push_back(e);
            }
        std::vector<int> out = todo;
        while (!todo.empty()) {
            const int e = todo.back();
            todo.pop_back();
            for (const End &mine : ends[std::size_t(e)]) {
                if (mine.v.IsNull())
                    continue;
                for (std::size_t g = 0; g < shown.size(); ++g) {
                    if (in[g])
                        continue;
                    for (const End &theirs : ends[g])
                        // Smoothly on: leaving the shared corner, the next edge goes on the way this one came in.
                        if (!theirs.v.IsNull() && theirs.v.IsSame(mine.v) && mine.out.Magnitude() > 0 && theirs.out.Magnitude() > 0
                            && mine.out.Dot(theirs.out) < -std::cos(M_PI / 180)) {
                            in[g] = 1;
                            out.push_back(int(g));
                            todo.push_back(int(g));
                            break;
                        }
                }
            }
        }
        std::sort(out.begin(), out.end());
        return out;
    }

    // A point inside a face and its outward normal there.
    static bool faceSample(const TopoDS_Face &face, gp_Pnt &at, gp_Vec &normal) {
        double u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        BRepTopAdaptor_FClass2d inside(face, 1e-7);
        BRepAdaptor_Surface surface(face);
        for (const int n : {1, 3, 7, 15})
            for (int i = 1; i <= n; ++i)
                for (int j = 1; j <= n; ++j) {
                    const double u = u0 + (u1 - u0) * i / (n + 1), v = v0 + (v1 - v0) * j / (n + 1);
                    if (inside.Perform(gp_Pnt2d(u, v)) != TopAbs_IN)
                        continue;
                    gp_Vec du, dv;
                    surface.D1(u, v, at, du, dv);
                    normal = du.Crossed(dv);
                    if (normal.Magnitude() < 1e-12)
                        continue;
                    normal.Normalize();
                    if (face.Orientation() == TopAbs_REVERSED)
                        normal.Reverse();
                    return true;
                }
        return false;
    }

    // Whether a point (with its normal) lies on one of these faces, facing the same way.
    static bool liesOn(const gp_Pnt &p, const gp_Vec &n, const std::vector<TopoDS_Face> &faces) {
        const TopoDS_Vertex v = BRepBuilderAPI_MakeVertex(p);
        for (const TopoDS_Face &f : faces) {
            BRepExtrema_DistShapeShape d(v, f);
            if (!d.IsDone() || d.Value() > 1e-4)
                continue;
            gp_Pnt q;
            gp_Vec m;
            const Handle(Geom_Surface) s = BRep_Tool::Surface(f);
            GeomAPI_ProjectPointOnSurf onto(p, s);
            if (!onto.IsDone() || onto.NbPoints() == 0)
                continue;
            double u, w;
            onto.LowerDistanceParameters(u, w);
            gp_Vec du, dv;
            s->D1(u, w, q, du, dv);
            m = du.Crossed(dv);
            if (m.Magnitude() < 1e-12)
                continue;
            m.Normalize();
            if (f.Orientation() == TopAbs_REVERSED)
                m.Reverse();
            if (m.Dot(n) > 0.9999)
                return true;
        }
        return false;
    }

    std::vector<int> featureEdges(BodyId now, BodyId before, BodyId after) const override {
        std::vector<int> out;
        if (!m_bodies.count(now) || !m_bodies.count(after))
            return out;
        const auto facesOf = [](const TopoDS_Shape &s) {
            std::vector<TopoDS_Face> list;
            for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next())
                list.push_back(TopoDS::Face(e.Current()));
            return list;
        };
        const std::vector<TopoDS_Face> old = before && m_bodies.count(before) ? facesOf(m_bodies.at(before)) : std::vector<TopoDS_Face>{};
        std::vector<TopoDS_Face> made;
        for (const TopoDS_Face &f : facesOf(m_bodies.at(after))) {
            gp_Pnt p;
            gp_Vec n;
            if (faceSample(f, p, n) && !liesOn(p, n, old))
                made.push_back(f);
        }
        TopTools_IndexedMapOfShape theirs;
        for (const TopoDS_Face &f : facesOf(m_bodies.at(now))) {
            gp_Pnt p;
            gp_Vec n;
            if (faceSample(f, p, n) && liesOn(p, n, made))
                TopExp::MapShapes(f, TopAbs_EDGE, theirs);
        }
        const std::vector<ShownEdge> shown = edgesOf(now);
        for (std::size_t i = 0; i < shown.size(); ++i)
            if (theirs.Contains(shown[i].edge))
                out.push_back(int(i));
        return out;
    }

    std::vector<std::vector<double>> chamferSections(BodyId body, const std::vector<ChamferEdge> &edges) const override {
        std::vector<std::vector<double>> out(edges.size());
        try {
            const TopoDS_Shape &shape = m_bodies.at(body);
            const std::vector<chamfer::Item> items = chamferItems(body, edges, nullptr);
            const std::vector<chamfer::Point> pts = chamferPoints(body, edges, nullptr);
            for (std::size_t i = 0; i < edges.size(); ++i) {
                if (edges[i].point >= 0) {
                    for (const chamfer::Point &p : pts)
                        if (p.id == -1 - edges[i].point) {
                            double s[9];
                            if (chamfer::pointSection(shape, p, s))
                                out[i].assign(s, s + 9);
                            break;
                        }
                    continue;
                }
                for (const chamfer::Item &it : items)
                    if (it.id == edges[i].edge) {
                        double s[9];
                        if (chamfer::section(shape, it, s, edges[i].at))
                            out[i].assign(s, s + 9);
                        break;
                    }
            }
        } catch (Standard_Failure &) {
        }
        return out;
    }

    bool threadSite(BodyId body, int faceNumber, bool fromEnd, ThreadSite &site) const override {
        if (!m_bodies.count(body))
            return false;
        const std::optional<std::pair<bool, ThreadSite>> got = readSite(m_bodies.at(body), faceNumber, fromEnd);
        if (!got || !got->first)
            return false;
        site = got->second;
        return true;
    }
    // A face read as a thread site, kept while the body stays the same (each pick asks, and the instant preview
    // asks again for all of them: 54 holes read one by one, the body's whole edge map built each time, took 1.9 s).
    // Shared by the picks and instant preview (window thread) and the previews and Done (workers): locked, a copy out.
    std::optional<std::pair<bool, ThreadSite>> readSite(const TopoDS_Shape &solid, int faceNumber, bool fromEnd) const {
        const std::lock_guard<std::mutex> hold(m_instantSitesLock);
        if (!m_instantSites.body.IsSame(solid)) {
            m_instantSites.faces.Clear();
            m_instantSites.sites.clear();
            m_instantSites.reader.reset();
            m_instantSites.body = solid;
            TopExp::MapShapes(solid, TopAbs_FACE, m_instantSites.faces);
        }
        if (faceNumber < 0 || faceNumber >= m_instantSites.faces.Extent())
            return std::nullopt;
        auto it = m_instantSites.sites.find({faceNumber, fromEnd});
        if (it == m_instantSites.sites.end()) {
            ThreadSite s;
            std::string why;
            if (!m_instantSites.reader)
                m_instantSites.reader = std::make_unique<thread::SiteReader>(solid);
            const bool ok = m_instantSites.reader->read(TopoDS::Face(m_instantSites.faces(faceNumber + 1)), fromEnd, s, why);
            it = m_instantSites.sites.emplace(std::make_pair(faceNumber, fromEnd), std::make_pair(ok, s)).first;
        }
        return it->second;
    }

    bool threadInstant(BodyId body, const std::vector<ThreadCut> &cuts, const Mesh &shown, Mesh &out) override {
        if (!m_bodies.count(body))
            return false;
        const TopoDS_Shape &solid = m_bodies.at(body);
        std::vector<ThreadSite> sites;
        sites.reserve(cuts.size());
        for (const ThreadCut &c : cuts) {
            const std::optional<std::pair<bool, ThreadSite>> got = readSite(solid, c.face, c.fromEnd);
            if (!got || !got->first)
                return false;
            sites.push_back(got->second);
        }
        return threadInstantMesh(sites, cuts, shown, out, m_threadInserts);
    }

    struct InstantSites {
        TopoDS_Shape body;
        TopTools_IndexedMapOfShape faces;
        std::map<std::pair<int, bool>, std::pair<bool, ThreadSite>> sites;
        std::unique_ptr<thread::SiteReader> reader;
    };
    mutable InstantSites m_instantSites;
    mutable std::mutex m_instantSitesLock;
    ThreadInsertCache m_threadInserts;

    // Thread (owner, 2026-11-20): every face read first (the numbers are the body's as it is), then one cut and
    // one join for all of them: the holes filled and cut again at their new size, the shafts turned to theirs,
    // the clearance bores and every thread's grooves taken away.
    BodyId thread(BodyId body, const std::vector<ThreadCut> &cuts, std::string &why) override {
        m_whyNot.clear();
        const auto entered = std::chrono::steady_clock::now();
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(m_bodies.at(body), TopAbs_FACE, faces);
        // A time limit of its own (2026-11-20: a 4-12 UN with the 3D printing fit ran its cut up to 5 GB): the
        // Boolean asks it through its break check, gives up and nothing is changed.
        // Longer on a slower machine, or on this one running slower now (battery saving; cores.h timeLimitScale).
        double scoreNow = 0;
        const double scale = omamake::timeLimitScale(&scoreNow);
        const StopScope limit(kThreadSeconds * scale);
        engineLog("thread: time limit %.0f s (processor now %.0f, at first start %.0f)\n", kThreadSeconds * scale, scoreNow,
                  omamake::machineCpuScore());
        std::vector<TopoDS_Shape> fills, cutsAway;
        struct Site { ThreadSite s; const ThreadCut *c; double trimFrom, trimTo; std::vector<TopoDS_Shape> away; };
        std::vector<Site> sites;
        std::vector<std::vector<TopoDS_Shape>> siteFills;   // each site's own fill (filled hole, sleeved shaft)
        std::vector<std::vector<TopoDS_Shape>> siteJoins;   // each site's metal joined back once cut (a shaft's head bevel, fade)
        // Each cut as asked, a shaft's outline cut back (below); the sites point into this copy.
        std::vector<ThreadCut> own(cuts);
        for (ThreadCut &c : own) {
            if (c.face < 0 || c.face >= faces.Extent()) {
                why = "a picked face is no longer there";
                return 0;
            }
            ThreadSite s;
            std::vector<TopoDS_Shape> siteJoin;
            const std::size_t awayFrom = cutsAway.size(), fillFrom = fills.size();
            // Read as the picks read it (kept: 88 holes read afresh at Done, each building the body's edge map
            // again, were 4.9 s of 12); a face that isn't a site read again for its reason.
            if (c.siteGiven)
                s = c.site;
            else if (const auto got = readSite(m_bodies.at(body), c.face, c.fromEnd); got && got->first)
                s = got->second;
            else if (!thread::site(m_bodies.at(body), TopoDS::Face(faces(c.face + 1)), c.fromEnd, s, why))
                return 0;
            threadTaperEnds(c, s);   // Extending's tooth ends, from the site (engine.h)
            // A shaft's thread outline past its outside (the standard's outline runs 1.6 mm past a 1-8 UNC's) cuts
            // only air there: cut back to a tenth of a pitch past the outside, the same thread. Everything sized
            // from it (the sleeve, the face-by-face tool's wall, the cell) then stays near its own shaft; at the full
            // outline neighbouring shafts' tools crossed (owner, 2026-11-21: 22 one-inch shafts on 1.15 in centres,
            // one cut of 30-60 s and 3 GB, stopped by the memory guard).
            if (!s.internal && c.profile.size() >= 3) {
                const double X = std::max(s.radius, c.radiusTo) + 0.1 * c.pitch;
                std::vector<decltype(c.profile)::value_type> in;
                const std::size_t n = c.profile.size();
                for (std::size_t i = 0; i < n; ++i) {
                    const auto &a = c.profile[i], &b = c.profile[(i + 1) % n];
                    const bool aIn = a.x <= X, bIn = b.x <= X;
                    if (aIn)
                        in.push_back(a);
                    if (aIn != bIn) {
                        auto q = a;
                        q.x = X;
                        q.y = a.y + (X - a.x) * (b.y - a.y) / (b.x - a.x);
                        in.push_back(q);
                    }
                }
                if (in.size() >= 3)
                    c.profile = std::move(in);
            }
            const double len = s.length, lead = c.pitch * std::max(1, c.starts);
            const double past0 = s.openStart ? -1 : 0, past1 = s.openEnd ? len + 1 : len;
            if (c.radiusTo > 0 && std::abs(c.radiusTo - s.radius) > 1e-7) {
                if (s.internal) {
                    fills.push_back(thread::cylinder(s, s.radius, 0, len));
                    // CNC: the tap drill only down to the thread's end, the hole its own size past it (owner, 2026-12-10)
                    const double drillTo = !c.modeled && c.to > 1e-7 && c.to < len - 1e-7 ? c.to : -1;
                    cutsAway.push_back(thread::cylinder(s, c.radiusTo, past0, drillTo > 0 ? drillTo : past1));
                    if (drillTo > 0)
                        cutsAway.push_back(thread::cylinder(s, s.radius, drillTo, past1));
                }
            }
            if (!s.internal) {
                // A shaft is sleeved first, out past where its grooves end, so the grooves cut into solid metal
                // and cross only flat ends (as a hole's fill does); then turned to its size, which takes the
                // sleeve away again. Grooved after the turn, the cut often missed the turned wall and took
                // nothing, a retry each time (owner, 2026-11-20: "need it to run FAST").
                double rOut = 0;
                for (const auto &p : c.profile)
                    rOut = std::max(rOut, p.x);
                const double sleeve = std::max(rOut, s.radius) + 0.25 * c.pitch;
                fills.push_back(thread::cylinder(s, sleeve, 0, len));   // solid: a tube's inner edge stayed as a ring on the end
                cutsAway.push_back(thread::tube(s, c.radiusTo, sleeve + 1, past0, past1));
                // Its ends (thread::shaftEnds): runout grooves cut with the turn; chamfer rings last (the face-by-face
                // tool joins them whole); a head's bevel and a fade-out joined back once it's cut (`joins`).
                const thread::ShaftEnds e = thread::shaftEnds(s, c);
                for (int k = 0; k < 2; ++k)
                    if (e.runout[k])
                        cutsAway.push_back(thread::tube(thread::endSite(s, k), std::max(e.root - c.runoutDepth, 0.05), sleeve + 1, 0, c.runoutWidth));
                for (int k = 0; k < 2; ++k)
                    if (e.chamfer[k]) {
                        const TopoDS_Shape ring = thread::chamferRing(thread::endSite(s, k), e.chamferEnd, sleeve + 1, -1);
                        if (!ring.IsNull())
                            cutsAway.push_back(ring);
                    }
                // The head bevel and fade-out (thread::endCones): joined back on the quick and all-at-once ways;
                // face by face they come out of the tool instead, and only the bevel's outside is joined.
                for (TopoDS_Shape &j : thread::endCones(s, c))
                    siteJoin.push_back(std::move(j));
            }
            if (s.internal && c.boreRadius > 0 && c.from > 1e-7) {
                // A countersink's cone carried on down to the drilled size (owner, 2026-11-21: one face from the
                // countersink into the thread, as a hole countersunk, then tapped, is): the thread runs up into it.
                const double hd = c.headEnd();
                TopoDS_Shape head = c.boreTopRadius > c.boreRadius ? thread::cone(s, c.boreTopRadius, 0, c.boreRadius, hd, past0,
                                                                                  hd + (c.boreRadius - c.radiusTo) * hd / (c.boreTopRadius - c.boreRadius))
                                                                   : thread::cylinder(s, c.boreRadius, past0, hd);
                // Start of thread below the head's floor (owner, 2026-11-21): the clearance bore on down to it, one
                // shape with the head (the engine's heads are each one shape, `away`'s last).
                if (c.clearRadius > 0 && c.from > hd + 1e-7 && !head.IsNull()) {
                    BRepAlgoAPI_Fuse both(head, thread::cylinder(s, c.clearRadius, hd - 0.0371, c.from));
                    if (both.IsDone() && !both.HasErrors()) {
                        ShapeUpgrade_UnifySameDomain unify(both.Shape(), true, true, true);
                        unify.Build();
                        head = unify.Shape();
                    }
                }
                cutsAway.push_back(head);
            }
            const double from = std::max(0.0, c.from), to = std::min(len, c.to > 0 ? c.to : len);
            // Started in the open, or inside the clearance bore (wider than the thread: only air there), so the
            // thread's end never lies on a face of the body (on the bore's floor it left the cut too loose to use).
            const bool bored = s.internal && c.boredToStart();
            // Down a countersink the thread is trimmed where the cone just clears its grooves (thread::threadedHole);
            // its turn is counted from there too (owner, 2026-11-21, the head's own boxes), so the clearance size the
            // cone narrows to doesn't turn the thread against the cone's wrap-around line: off it, the countersink's
            // pieces across the cell walls stayed three faces. Files from before (no headTo) as they were made.
            double phaseFrom = from;
            if (bored && c.headTo > 0 && c.boreTopRadius > c.boreRadius && c.headEnd() >= c.from - 1e-7) {
                double rTop = 0;
                for (const auto &p : c.profile)
                    rTop = std::max(rTop, p.x);
                const double hd = c.headEnd();
                phaseFrom = hd - (rTop + 0.05 - c.boreRadius) * hd / (c.boreTopRadius - c.boreRadius);
            }
            // A clearance bore exactly on the grooves' floor (a relief at the root, 2026-12-08, Fit's threads): the
            // grooves stop where it ends, the two meeting at an edge (run on into it, each floor lay on the bore's own
            // surface and the bore's cut kept 106 mm3 of it as metal).
            const bool onFloor = bored && c.clearRadius > 0 && std::abs(c.clearRadius - omamake::threadProfileTop(c)) < 1e-9;
            // A tooth stopping at its start with the floor on to that end (Fit's, the Thread tool's Taper): cut from the open
            // end, the stop inside the cut (2026-12-10: trimmed at Start, the tapering tooth was split off).
            double trimFrom = (from < 1e-7 || (c.stops[0] && c.reachEnd[0])) && s.openStart ? -lead : onFloor ? from : bored ? phaseFrom - lead
                            : from < 1e-7 ? (c.reachEnd[0] ? 0.0 : kThreadShort * c.pitch) : from;
            double trimTo = to > len - 1e-7 && s.openEnd ? len + lead : to > len - 1e-7 ? (c.reachEnd[1] ? to : to - kThreadShort * c.pitch) : to;
            if (!s.internal) {   // run up to a runout groove: the thread ends at its wall (they only touch)
                const thread::ShaftEnds e = thread::shaftEnds(s, c);
                if (e.runout[0])
                    trimFrom = c.runoutWidth;
                if (e.runout[1])
                    trimTo = len - c.runoutWidth;
            }
            if (!c.modeled) {   // CNC (owner, 2026-12-10): nothing to thread; bores, heads and ends cut as they are
                trimTo = trimFrom - 1;
                engineLog("thread: CNC thread, nothing modelled: drilled to %.4f mm%s\n", c.radiusTo,
                          s.internal && c.to > 1e-7 && c.to < len - 1e-7 ? " down to the thread's end" : "");
            }
            engineLog("thread: %s, radius %.4f mm, %.4f long, pitch %.4f x%d, to %.4f mm; start (%.4f, %.4f, %.4f) along (%.4f, %.4f, %.4f), seam (%.6f, %.6f, %.6f)\n",
                      s.internal ? "hole" : "shaft", s.radius, len, c.pitch, c.starts, c.radiusTo, s.axisPoint[0], s.axisPoint[1], s.axisPoint[2],
                      s.axisDir[0], s.axisDir[1], s.axisDir[2], s.seamDir[0], s.seamDir[1], s.seamDir[2]);
            sites.push_back({s, &c, trimFrom, trimTo, std::vector<TopoDS_Shape>(cutsAway.begin() + long(awayFrom), cutsAway.end())});
            siteFills.emplace_back(fills.begin() + long(fillFrom), fills.end());
            siteJoins.push_back(std::move(siteJoin));
        }
        BodyId now = body;
        const auto apply = [&](const std::vector<TopoDS_Shape> &tools, Combine op) {
            if (tools.empty())
                return true;
            std::vector<BodyId> ids;
            for (const TopoDS_Shape &t : tools)
                ids.push_back(keep(t));
            const BodyId next = combine(now, ids, op, 0);
            for (const BodyId id : ids)
                release(id);
            if (now != body)
                release(now);
            now = next;
            return next != 0;
        };
        m_accuracy = kThreadAccuracy;
        // Three smaller Booleans, not one: the resizing first, then the grooves into the face it left (all at once,
        // the tube round a shaft and its grooves overlapping, a 4 in thread's cut ran away).
        // Grooved first, bored and turned after: holes filled and shafts sleeved, every groove cut into that solid
        // metal, then holes bored to the minor diameter and shafts turned to the major. A groove cut after the bore
        // or the turn often missed the new wall (nothing taken away), a retry each time (owner: "need it to run FAST").
        bool made = false;
        // Each face's grooves cut on their own, each checked to have taken material away: a Boolean that misses every
        // crossing says "done" and leaves the body as it was (2026-11-20: holes "threaded", nothing there). Loose
        // or missed: tried again started elsewhere round (a thread fits the same from any start).
        const auto volumeOf = [&](BodyId id) {
            GProp_GProps g;
            BRepGProp::VolumeProperties(m_bodies.at(id), g);
            return g.Mass();
        };
        double tryStart = 0;   // the whole cut's try (below): the grooves started there first
        const auto groove = [&](bool holes) {
        for (std::size_t k = 0; made && k < sites.size(); ++k) {
            [[maybe_unused]] const auto &[s, c, trimFrom, trimTo, siteAway] = sites[k];
            if (s.internal != holes)
                continue;
            // A countersink (or a Start, an End) that leaves no thread at all (owner, 2026-12-09: "work like the real
            // chamfer tool ... even until it disappears"): no grooves, the fill, bore and cone cut as they are. Lite's
            // grooves() gives nothing there too (litethread.cpp); Heavy's called it "the thread has no shape".
            if (!(trimTo > omamake::threadCutFrom(*c, s.internal, trimFrom))) {
                engineLog("thread: %s %zu: nothing left to thread (from %.4f to %.4f mm): no grooves, the rest cut\n",
                          s.internal ? "hole" : "shaft", k + 1, omamake::threadCutFrom(*c, s.internal, trimFrom), trimTo);
                continue;
            }
            const double before = volumeOf(now);
            bool cut = false;
            // Tried again (hammer test 2026-12-07): from where that try starts, not from 0 every time: the cut that
            // follows went the same way on each try, three times over.
            std::vector<double> turns{tryStart};
            for (const double t : {0.0, 0.37, 0.71, 0.13, 0.53})
                if (t != tryStart)
                    turns.push_back(t);
            for (const double turn : turns) {
                if (stopAsked())
                    break;
                std::string whyGroove;
                const std::vector<TopoDS_Shape> g = thread::grooves(s, *c, trimFrom, trimTo, whyGroove, turn);
                if (g.empty()) {
                    m_whyNot = whyGroove;
                    break;
                }
                double holds = 0;
                std::vector<BodyId> ids;
                for (const TopoDS_Shape &t : g) {
                    GProp_GProps gv;
                    BRepGProp::VolumeProperties(t, gv);
                    holds += gv.Mass();
                    ids.push_back(keep(t));
                }
                if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: the body and its grooves
                    BRepTools::Write(shapeOf(now), (std::string(dump) + "/whole-body.brep").c_str());
                    TopoDS_Compound all;
                    BRep_Builder put;
                    put.MakeCompound(all);
                    for (const TopoDS_Shape &t : g)
                        put.Add(all, t);
                    BRepTools::Write(all, (std::string(dump) + "/whole-grooves.brep").c_str());
                }
                m_whyNot.clear();
                const BodyId next = combine(now, ids, Combine::Cut, 0);
                for (const BodyId id : ids)
                    release(id);
                if (next) {
                    const double taken = before - volumeOf(next);
                    engineLog("thread: %s %zu, started %.2f of a turn round: the grooves took %.3f mm3 away (they hold %.3f)\n",
                              s.internal ? "hole" : "shaft", k + 1, turn, taken, holds);
                    if (taken > 0.1 * holds) {
                        if (now != body)
                            release(now);
                        now = next;
                        cut = true;
                        break;
                    }
                    release(next);
                    m_whyNot = "the thread's grooves didn't cut into the body (nothing was taken away)";
                } else {
                    engineLog("thread: %s %zu, started %.2f of a turn round: %s\n", s.internal ? "hole" : "shaft", k + 1, turn, m_whyNot.c_str());
                }
            }
            if (!cut)
                made = false;
        }
        };
        // Every face's grooves in one cut (owner, 2026-11-20: "need it to run FAST"), checked once all is cut (below).
        // A thread under two turns long can't be checked by points: then each face is cut on its own and measured.
        bool together = false;
        std::vector<std::vector<thread::Probe>> checks(sites.size());
        // Points of every face's thread against a body: groove middles air, teeth metal.
        const auto threadsIn = [&](BodyId id, std::size_t &wrong, bool cutToSize) {
            BRepClass3d_SolidClassifier where(m_bodies.at(id));
            for (std::size_t k = 0; k < sites.size(); ++k)
                for (const thread::Probe &p : checks[k]) {
                    if (p.cutToSize && !cutToSize)
                        continue;
                    where.Perform(gp_Pnt(p.at[0], p.at[1], p.at[2]), 1e-7);
                    if ((where.State() == TopAbs_OUT) != p.air) {
                        wrong = k;
                        return false;
                    }
                }
            return true;
        };
        // The whole thread tried again started elsewhere round when it fails (a thread fits the same from any start):
        // on coarse threads (4-8 NPSH, 6-8 NPT, 3/4-8 NH) the bore or turn crossing the spiral once came out 0.002 to
        // 0.008 mm loose, refused; where the spiral starts changes that crossing (2026-11-20).
        // Each different thread's grooves made once, joined with its bore or turn where that comes out right; copied
        // (exactly: moved) to every face cut the same, and everything cut from the filled body in one Boolean. An array of 20 M6x1 holes took 61 s
        // grooved, then bored, in the body (owner, 2026-11-20: "what about if a part has an array of 20 holes?").
        // Checked: points round the first of each kind, and each copy for its spiral faces. Any trouble: the old way below.
        {
            std::vector<int> kindOf(sites.size(), -1);
            std::vector<std::size_t> firsts;
            const auto same = [&](const Site &a, const Site &b) {
                const ThreadCut &x = *a.c, &y = *b.c;
                const auto near = [](double u, double v) { return std::abs(u - v) < 1e-9; };
                if (a.s.internal != b.s.internal || !near(a.s.radius, b.s.radius) || !near(a.s.length, b.s.length) ||
                    a.s.openStart != b.s.openStart || a.s.openEnd != b.s.openEnd || !near(a.trimFrom, b.trimFrom) ||
                    !near(a.trimTo, b.trimTo) || !near(x.radiusTo, y.radiusTo) || !near(x.pitch, y.pitch) || x.starts != y.starts ||
                    x.leftHand != y.leftHand || x.modeled != y.modeled || !near(x.from, y.from) || !near(x.to, y.to) || !near(x.boreRadius, y.boreRadius) || !near(x.boreTopRadius, y.boreTopRadius) || x.chamfer != y.chamfer ||
                    !near(x.headTo, y.headTo) || !near(x.clearRadius, y.clearRadius) || x.ends != y.ends || !near(x.chamferSize, y.chamferSize) ||
                    x.headJoin != y.headJoin || !near(x.joinSize, y.joinSize) || !near(x.runoutDepth, y.runoutDepth) || !near(x.runoutWidth, y.runoutWidth) || x.reachEnd[0] != y.reachEnd[0] || x.reachEnd[1] != y.reachEnd[1] ||
                    x.stops[0] != y.stops[0] || x.stops[1] != y.stops[1] || !near(x.stopAt[0], y.stopAt[0]) || !near(x.stopAt[1], y.stopAt[1]) ||
                    !near(x.stopTurn[0], y.stopTurn[0]) || !near(x.stopTurn[1], y.stopTurn[1]) || !near(x.stopFade[0], y.stopFade[0]) ||
                    !near(x.stopFade[1], y.stopFade[1]) || x.stopAtHeight[0] != y.stopAtHeight[0] || x.stopAtHeight[1] != y.stopAtHeight[1] ||
                    x.profile.size() != y.profile.size())
                    return false;
                for (std::size_t i = 0; i < x.profile.size(); ++i)
                    if (!near(x.profile[i].x, y.profile[i].x) || !near(x.profile[i].y, y.profile[i].y))
                        return false;
                return true;
            };
            for (std::size_t k = 0; k < sites.size(); ++k) {
                for (std::size_t f = 0; f < firsts.size() && kindOf[k] < 0; ++f)
                    if (same(sites[firsts[f]], sites[k]))
                        kindOf[k] = int(f);
                if (kindOf[k] < 0) {
                    kindOf[k] = int(firsts.size());
                    firsts.push_back(k);
                }
            }
            const auto frame = [](const ThreadSite &t) {
                return gp_Ax3(gp_Pnt(t.axisPoint[0], t.axisPoint[1], t.axisPoint[2]), gp_Dir(t.axisDir[0], t.axisDir[1], t.axisDir[2]),
                              gp_Dir(t.seamDir[0], t.seamDir[1], t.seamDir[2]));
            };
            std::vector<std::vector<TopoDS_Shape>> taken(firsts.size());
            checks.assign(sites.size(), {});
            // Each kind's tool made once: its grooves joined into one shape with its bore or turn where that checks
            // out by volume (no less than its biggest part, no more than all of them added up): 20 M6x1 holes then
            // cut in 7.6 s, 21 s with the parts apart. OpenCascade's join of the bore / turn and the grooves sometimes
            // comes back valid holding the grooves alone, the bore lost; whether it does hangs on where round the
            // thread starts (a 1-8 UNC: right hand fine started at 0 and 0.25 of a turn, lost at 0.37, 0.5, 0.71; left
            // hand the other way about), so it's made started further round too, every start on a core of its own,
            // side by side (owner, 2026-11-20: "make this very multi core efficient"), the first start that checks
            // out taken. None: the parts kept apart. Kept for the next call (g_threadTools): the preview's are Done's.
            engineLog("thread: %zu face(s) read and laid out in %.2f s\n", sites.size(),
                      std::chrono::duration<double>(std::chrono::steady_clock::now() - entered).count());
            bool toolsMade = true;
            std::vector<std::string> keys(firsts.size());   // each kind's tool, as kept (g_threadTools)
            std::vector<char> quickKinds;                    // the quick preview's kinds with no tool made yet
            {
                const auto t0 = std::chrono::steady_clock::now();
                const auto keyOf = [](const Site &one) {
                    const ThreadCut &x = *one.c;
                    std::string key;
                    char b[64];
                    for (const double v : {double(x.modeled), double(one.s.internal), one.s.radius, one.s.length, double(one.s.openStart), double(one.s.openEnd),
                                           one.trimFrom, one.trimTo, x.radiusTo, x.pitch, double(x.starts), double(x.leftHand), x.from, x.to,
                                           x.boreRadius, x.boreTopRadius, double(x.chamfer), x.headTo, x.clearRadius, double(x.ends), x.chamferSize,
                                           double(x.headJoin), x.joinSize, x.runoutDepth, x.runoutWidth, double(x.reachEnd[0]), double(x.reachEnd[1]),
                                           double(one.away.size()), double(x.stops[0]), x.stopAt[0], x.stopTurn[0], double(x.stops[1]), x.stopAt[1],
                                           x.stopTurn[1], x.stopFade[0], x.stopFade[1], double(x.stopAtHeight[0]), double(x.stopAtHeight[1])}) {
                        std::snprintf(b, sizeof b, "%.12g,", v);
                        key += b;
                    }
                    for (const auto &q : x.profile) {
                        std::snprintf(b, sizeof b, "%.12g:%.12g,", q.x, q.y);
                        key += b;
                    }
                    // Fit's anchored threads: the helix's start hangs on where the anchor sits (owner, 2026-12-06: the
                    // M10 plate's second hole took the first's kept tool, its grooves 0.33 mm off).
                    if (x.anchored)
                        for (const double v : {x.anchor[0], x.anchor[1], x.anchor[2], one.s.axisPoint[0], one.s.axisPoint[1], one.s.axisPoint[2]}) {
                            std::snprintf(b, sizeof b, "a%.12g,", v);
                            key += b;
                        }
                    return key;
                };
                std::vector<std::size_t> need;
                std::vector<char> joinedKind(firsts.size(), 0);
                for (std::size_t f = 0; f < firsts.size(); ++f)
                    keys[f] = keyOf(sites[firsts[f]]);
                // Those another call is making waited for (holding none of our own as being made meanwhile, so
                // no two calls wait on each other); the rest marked as ours until made (Making's end lets go).
                struct Making {
                    std::vector<std::string> keys;
                    ~Making() {
                        if (keys.empty())
                            return;
                        {
                            const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                            for (const std::string &k : keys)
                                g_threadToolsMaking.erase(k);
                        }
                        g_threadToolsMade.notify_all();
                    }
                } making;
                {
                    std::unique_lock<std::mutex> hold(g_threadToolsLock);
                    const auto busy = [&] {
                        for (const std::string &k : keys)
                            if (!g_threadTools.count(k) && g_threadToolsMaking.count(k))
                                return true;
                        return false;
                    };
                    while (busy() && !stopAsked())
                        g_threadToolsMade.wait_for(hold, std::chrono::milliseconds(100));
                    for (std::size_t f = 0; f < firsts.size(); ++f) {
                        const auto it = g_threadTools.find(keys[f]);
                        if (it == g_threadTools.end()) {
                            need.push_back(f);
                            if (g_threadToolsMaking.insert(keys[f]).second)
                                making.keys.push_back(keys[f]);
                            continue;
                        }
                        it->second.used = ++g_threadToolsClock;
                        gp_Trsf move;
                        move.SetDisplacement(it->second.frame, frame(sites[firsts[f]].s));
                        for (const TopoDS_Shape &q : it->second.parts)
                            taken[f].push_back(q.Moved(TopLoc_Location(move)));
                        for (thread::Probe pr : it->second.probes) {
                            const gp_Pnt q = gp_Pnt(pr.at[0], pr.at[1], pr.at[2]).Transformed(move);
                            pr.at[0] = q.X(), pr.at[1] = q.Y(), pr.at[2] = q.Z();
                            checks[firsts[f]].push_back(pr);
                        }
                        joinedKind[f] = it->second.joined;
                    }
                }
                // The quick preview makes no tool: its holes are cut from triangles (Manifold), the tools made after.
                if (m_previewOut && m_previewQuick) {
                    quickKinds.assign(firsts.size(), 0);
                    for (const std::size_t f : need)
                        quickKinds[f] = 1;
                    need.clear();
                }
                // Holes and shafts (blind, partly threaded, bored too; one start): built face by face, nothing joined
                // (thread::threadedHole; owner, 2026-11-20: Done "reliable and also as fast as possible"): 0.06 s,
                // valid every time, where the join was tried from five starts round and still came out loose or lost.
                if (!need.empty()) {
                    const auto d0 = std::chrono::steady_clock::now();
                    // On every core only with room to spare (owner, 2026-11-21: "low enough memory so that they
                    // were always going to" work): a tool's Booleans take about 0.5 GB more so; under 2 GB left
                    // below the memory guard's line (15 % of the limit), one core, 0.6 s slower.
                    const long room = roomBeforeGuardMb();
                    // The chamfer rings' join on every core only with 4 GB to spare (owner, 2026-11-24: every step of
                    // Thread to save memory, with no slow down to see): on a 4 in 1-8 UNC shaft it took 3.9 GB in 5.8 s
                    // so (into the memory guard under a 4.5 GB limit, Done failing), 1.3 GB in 8.5 s on one core, while
                    // the preview stays up. Fewer cores made no difference (2: 4.0 GB): OpenCascade's way of working
                    // side by side holds it all, however many.
                    // ... and that grows with the thread's length (2026-12-07: a 52 mm M12 x 1.5 shaft's, 35 turns, took
                    // 3.3 GB on every core with 4.2 GB to spare, and the memory guard stopped it): 4 GB, or 125 MB a
                    // turn and half again, whichever is more.
                    // ... and with the groove's points (2026-12-08, a test hole's 11-point groove, 16.7 turns: 4.2 GB on
                    // every core, 220 MB a turn; past the memory guard under a 3.6 GB limit with the chamfer on one core
                    // too): 20 MB a turn for each of its points, 6 at least (the 35-turn M12's 125 MB a turn held).
                    double turns = 0, perTurn = 0;
                    for (const std::size_t f : need) {
                        const Site &one = sites[firsts[f]];
                        const double lead = one.c->pitch * std::max(1, one.c->starts);
                        if (lead > 0) {
                            const double t = (one.trimTo - one.trimFrom) / lead;
                            turns = std::max(turns, t);
                            perTurn = std::max(perTurn, 20.0 * std::max<double>(6, one.c->profile.size()));
                        }
                    }
                    perTurn = std::max(perTurn, 125.0);
                    const bool everyCore = room > std::max(2000.0, perTurn * turns) && need.size() == 1,
                               chamferToo = room > std::max(4000.0, 1.5 * perTurn * turns);
                    thread::setParallel(everyCore, chamferToo);
                    engineLog("thread: tool built on %s (%ld MB to spare, %.1f turns)\n",
                              everyCore ? (chamferToo ? "every core" : "every core, any chamfer on one") : "one core", room, turns);
                    std::vector<TopoDS_Shape> direct(need.size());
                    spread(int(need.size()), [&](int i) {
                        const Site &one = sites[firsts[need[std::size_t(i)]]];
                        std::string whyDirect;
                        direct[std::size_t(i)] = thread::threadedHole(one.s, *one.c, one.trimFrom, one.trimTo, one.away, 0, whyDirect);
                        if (direct[std::size_t(i)].IsNull() && !stopAsked())
                            engineLog("thread: not built face by face (%s); joined instead\n", whyDirect.c_str());
                        return true;
                    });
                    // OpenCascade's scratch for the tool (a 30 mm 1/4-20 peg's: ~1.9 GB at its peak) handed back now:
                    // kept, the next Done started 1.3 GB up and the memory guard stopped it (2026-11-21).
                    ::malloc_trim(0);
                    const bool stopped = stopAsked();   // part way (a newer preview, the memory guard): no other way tried
                    std::vector<std::size_t> rest;
                    for (std::size_t i = 0; i < need.size(); ++i) {
                        const std::size_t f = need[i];
                        if (direct[i].IsNull()) {
                            if (!stopped)
                                rest.push_back(f);
                            continue;
                        }
                        const Site &one = sites[firsts[f]];
                        taken[f] = {direct[i]};
                        joinedKind[f] = 1;
                        checks[firsts[f]] = thread::probesFor(one.s, *one.c, one.trimFrom, one.trimTo, 0);
                        const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                        g_threadTools[keys[f]] = {frame(one.s), taken[f], true, 0.0, checks[firsts[f]], ++g_threadToolsClock};
                        while (g_threadTools.size() > 24) {
                            auto old = g_threadTools.begin();
                            for (auto it = g_threadTools.begin(); it != g_threadTools.end(); ++it)
                                if (it->second.used < old->second.used)
                                    old = it;
                            g_threadTools.erase(old);
                        }
                        keepCachesInBudget();
                    }
                    if (rest.size() < need.size())
                        engineLog("thread: %zu kind(s) built face by face in %.3f s\n", need.size() - rest.size(),
                                  std::chrono::duration<double>(std::chrono::steady_clock::now() - d0).count());
                    need = rest;
                }
                static const double turns[] = {0.0, 0.25, 0.37, 0.5, 0.71};
                struct Try {
                    std::size_t f;
                    int t;
                    std::vector<TopoDS_Shape> parts;      // the grooves
                    TopoDS_Shape joined;                  // with the bore / turn, when that checked out
                    std::vector<thread::Probe> probes;
                };
                std::vector<Try> tries;
                const auto run = [&](std::size_t from) {
                    spread(int(tries.size() - from), [&](int i) {
                        Try &t = tries[from + std::size_t(i)];
                        const Site &one = sites[firsts[t.f]];
                        std::string whyGroove;
                        t.parts = thread::grooves(one.s, *one.c, one.trimFrom, one.trimTo, whyGroove, turns[t.t], &t.probes);
                        if (t.parts.empty() || one.away.empty())
                            return true;
                        std::vector<TopoDS_Shape> parts = one.away;
                        parts.insert(parts.end(), t.parts.begin(), t.parts.end());
                        // Test aid: the parts as they're joined, written for a bench to replay, only where the window
                        // runs with a file "omamake-dump-threads" in its folder (a test sandbox's home).
                        if (std::ifstream("omamake-dump-threads").good()) {
                            BRep_Builder b;
                            TopoDS_Compound all;
                            b.MakeCompound(all);
                            for (const TopoDS_Shape &q : parts)
                                b.Add(all, q);
                            char name[64];
                            std::snprintf(name, sizeof name, "thread-join-%s-%.2f.brep", one.c->leftHand ? "L" : "R", turns[t.t]);
                            BRepTools::Write(all, name);
                        }
                        TopTools_ListOfShape first, rest;
                        first.Append(parts[0]);
                        for (std::size_t i2 = 1; i2 < parts.size(); ++i2)
                            rest.Append(parts[i2]);
                        BRepAlgoAPI_Fuse fuse;
                        fuse.SetArguments(first);
                        fuse.SetTools(rest);
                        // Touching within 0.00001 mm, as every other cut here: without it the bore and a long one-sweep
                        // thread's crossing was missed at three of seven starts (the bore lost, the two left apart,
                        // or edges 0.4 mm loose; the app's own parts replayed, 2026-11-20).
                        fuse.SetFuzzyValue(kTouching);
                        Handle(BreakCheck) breakCheck = new BreakCheck;
                        fuse.Build(breakCheck->Start());
                        if (stopAsked() || !fuse.IsDone() || fuse.HasErrors())
                            return true;
                        double biggest = 0, sum = 0;
                        for (const TopoDS_Shape &q : parts) {
                            GProp_GProps g;
                            BRepGProp::VolumeProperties(q, g);
                            biggest = std::max(biggest, g.Mass());
                            sum += g.Mass();
                        }
                        GProp_GProps g;
                        BRepGProp::VolumeProperties(fuse.Shape(), g);
                        if (g.Mass() >= biggest * (1 - 1e-6) && g.Mass() <= sum * (1 + 1e-6) && loosest(fuse.Shape()) <= kThreadAccuracy &&
                            BRepCheck_Analyzer(fuse.Shape(), true, false).IsValid()) {
                            // Joined: and does it cut? A plain round piece (a hole: filled, out past all that's cut
                            // there; a shaft: the shaft) cut with it, checked at the thread's points. A one-sweep
                            // 1-8 UNC joined started at 0 and still cut a hole wrong (2026-11-20): the start
                            // after it is tried instead, side by side, before any hole is cut.
                            const ThreadCut &c = *one.c;
                            double r = one.s.radius;
                            if (one.s.internal) {
                                r = std::max({one.s.radius, c.radiusTo, c.boreRadius, c.clearRadius, c.boreTopRadius + (c.boreTopRadius > c.boreRadius && c.headEnd() > 0 ? (c.boreTopRadius - c.boreRadius) / c.headEnd() : 0)});
                                for (const auto &q : c.profile)
                                    r = std::max(r, q.x);
                                r += std::max(0.5, 0.25 * c.pitch);
                            }
                            const TopoDS_Shape sample = thread::cylinder(one.s, r, 0, one.s.length);
                            BRepAlgoAPI_Cut cut;
                            TopTools_ListOfShape a, b;
                            a.Append(sample);
                            b.Append(fuse.Shape());
                            cut.SetArguments(a);
                            cut.SetTools(b);
                            cut.SetNonDestructive(true);
                            cut.SetFuzzyValue(kTouching);
                            Handle(BreakCheck) cutCheck = new BreakCheck;
                            cut.Build(cutCheck->Start());
                            bool cuts = !stopAsked() && cut.IsDone() && !cut.HasErrors() && !cut.Shape().IsNull();
                            if (cuts) {
                                BRepClass3d_SolidClassifier where(cut.Shape());
                                for (const thread::Probe &pr : t.probes) {
                                    where.Perform(gp_Pnt(pr.at[0], pr.at[1], pr.at[2]), 1e-7);
                                    if ((where.State() == TopAbs_OUT) != pr.air) {
                                        cuts = false;
                                        break;
                                    }
                                }
                            }
                            if (cuts)
                                t.joined = fuse.Shape();
                            else if (!stopAsked())
                                engineLog("thread: made once, started %.2f of a turn round: joined, but a piece cut with it didn't check out\n", turns[t.t]);
                        } else
                            engineLog("thread: made once, started %.2f of a turn round: its parts' join came out %.3f mm3 (parts %.3f to %.3f)\n",
                                      turns[t.t], g.Mass(), biggest, sum);
                        return true;
                    });
                };
                // Every start of every kind side by side when the cores go round (a join of the one-sweep 1 in thread
                // takes 0.85 s, and which starts join can't be told beforehand); else the first two of each, the other
                // three only for those neither joined. The lowest start that joins and cuts its sample is kept either
                // way, so the thread comes out the same whatever the machine.
                const bool allAtOnce = need.size() * 5 <= std::size_t(omamake::workCores());
                const auto joinedYet = [&](std::size_t f) {
                    return std::any_of(tries.begin(), tries.end(), [&](const Try &t) { return t.f == f && !t.joined.IsNull(); });
                };
                for (const std::size_t f : need)
                    for (int t = 0; t < (allAtOnce ? 5 : 2); ++t) {
                        if (sites[firsts[f]].away.empty() && t > 0)
                            break;                       // nothing to join: the grooves alone, as first made
                        tries.push_back({f, t, {}, {}, {}});
                    }
                run(0);
                {
                    const std::size_t from = tries.size();
                    for (const std::size_t f : need)
                        if (!joinedYet(f) && !sites[firsts[f]].away.empty())
                            for (int t = 2; t < 5; ++t)
                                tries.push_back({f, t, {}, {}, {}});
                    if (tries.size() > from && !stopAsked())
                        run(from);
                }
                for (const std::size_t f : need) {
                    const Site &one = sites[firsts[f]];
                    const Try *got = nullptr;
                    for (const Try &t : tries)           // the first start round that joined
                        if (t.f == f && !t.joined.IsNull() && (!got || t.t < got->t))
                            got = &t;
                    if (got) {
                        taken[f] = {got->joined};
                        joinedKind[f] = 1;
                        if (got->t > 0)
                            engineLog("thread: made once: joined started %.2f of a turn round\n", turns[got->t]);
                    } else {
                        for (const Try &t : tries)       // apart: the first start's grooves, after the bore / turn
                            if (t.f == f && t.t == 0)
                                got = &t;
                        if (!got || got->parts.empty()) {
                            toolsMade = false;
                            continue;
                        }
                        taken[f] = one.away;
                        taken[f].insert(taken[f].end(), got->parts.begin(), got->parts.end());
                        if (!one.away.empty())
                            engineLog("thread: made once: no start joined, cut apart\n");
                    }
                    checks[firsts[f]] = got->probes;
                    const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                    ThreadTool &keep = g_threadTools[keys[f]];
                    keep = {frame(one.s), taken[f], bool(joinedKind[f]), turns[got->t], got->probes, ++g_threadToolsClock};
                    while (g_threadTools.size() > 24) {   // the least lately used let go
                        auto old = g_threadTools.begin();
                        for (auto it = g_threadTools.begin(); it != g_threadTools.end(); ++it)
                            if (it->second.used < old->second.used)
                                old = it;
                        g_threadTools.erase(old);
                    }
                    keepCachesInBudget();
                }
                if (stopAsked()) {
                    toolsMade = false;
                    engineLog("thread: stopped (%s) as its tools were made\n", stopWhy());
                }
                engineLog("thread: %zu kind(s) of tool, %zu made (%zu starts tried side by side), %zu kept from before, in %.2f s\n", firsts.size(),
                          need.size(), tries.size(), firsts.size() - need.size(),
                          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            }
            // Each hole or shaft threaded in a piece of the body of its own, the pieces put back (owner, 2026-11-20:
            // "make this very multi core efficient"; 24 one-inch holes: the one cut of them all took 3 to 4 s, its
            // merge 2.6 s more, 7 cores no quicker than one). The holes filled first, in one join over the whole body;
            // the body split at a round wall (a cell) round each site, just wider than all that's cut there; the
            // pieces alike (the same faces, the same sizes, seen from their own site's axis) threaded once, each kind
            // on a core of its own, and copied (moved) to the rest; every face but the cells' walls sewn back together;
            // only the faces across the walls merged. A piece threaded is kept for the next call (g_threadPieces): the
            // preview's are Done's, and a 25th hole clicked threads nothing new. Cells that would overlap are one cell,
            // threaded on its own. Anything that doesn't check out: the ways below.
            if (toolsMade && !stopAsked()) {
                const auto t0 = std::chrono::steady_clock::now();
                const auto whyNot = [&](const char *what) {
                    if (!stopAsked())   // stopped (a newer preview, the time limit): nothing more is tried
                        engineLog("thread: in pieces: %s; the whole body at once instead (memory %ld MB, peak %ld)\n", what, memoryMb().first, memoryMb().second);
                    else
                        engineLog("thread: in pieces: stopped (%s) at: %s\n", stopWhy(), what);
                    return TopoDS_Shape();
                };
                const auto boolean = [](Combine op, const TopoDS_Shape &a, const std::vector<TopoDS_Shape> &with) {
                    std::unique_ptr<BRepAlgoAPI_BooleanOperation> job;
                    if (op == Combine::Join)
                        job = std::make_unique<BRepAlgoAPI_Fuse>();
                    else
                        job = std::make_unique<BRepAlgoAPI_Cut>();
                    TopTools_ListOfShape args, tools;
                    args.Append(a);
                    for (const TopoDS_Shape &t : with)
                        tools.Append(t);
                    job->SetArguments(args);
                    job->SetTools(tools);
                    job->SetUseOBB(true);
                    job->SetNonDestructive(true);
                    job->SetFuzzyValue(kTouching);
                    // One core: OpenCascade's own parallel cut of the 22-shaft plate's one piece took 14 s on 3 cores
                    // against 29 s on one, but went from 2.0 GB at its peak to past 4.7 GB, and the memory guard
                    // stopped it at 3.6 and 5.5 GB limits alike (2026-12-02).
                    job->SetRunParallel(false);
                    Handle(BreakCheck) breakCheck = new BreakCheck;
                    job->Build(breakCheck->Start());
                    if (stopAsked() || !job->IsDone() || job->HasErrors() || job->Shape().IsNull())
                        return TopoDS_Shape();
                    TopoDS_Shape out = job->Shape();
                    if (const TopoDS_Shape exact = exactSections(out, a, tools); !exact.IsNull())
                        out = exact;
                    return out;
                };
                // Probes only (OMAMAKE_THREAD_STAGES set): each stage's time and memory, to find what's slow or big.
                static const bool stages = std::getenv("OMAMAKE_THREAD_STAGES") != nullptr;
                const auto mark = [&](const char *what) {
                    if (stages)
                        engineLog("thread: stage %s at %.2f s; memory %ld MB (peak %ld)\n", what,
                                  std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), memoryMb().first, memoryMb().second);
                };
                const auto byPieces = [&]() -> TopoDS_Shape {
                    // A thread too short to check by points (under 3.5 turns) is checked by volume instead (2026-12-09:
                    // sent to the whole body at once, a tripod ring's 1.5-turn M22 hole's grooves crossed its bore and
                    // OpenCascade's cut took nothing away at every fuzz, start and seam; here the hole is filled first
                    // and its threaded hole cut, no groove crossing a wall, as every longer thread).
                    for (std::size_t f = 0; f < firsts.size(); ++f)
                        if (checks[firsts[f]].empty() && !(f < quickKinds.size() && quickKinds[f]))
                            engineLog("thread: in pieces: kind %zu too short to check by points: checked by volume\n", f + 1);
                    // The holes filled, all in one join over the whole body, its faces merged (the filled hole's rim
                    // gone): every piece's ends then one flat face each, and pieces alike.
                    if (!apply(fills, Combine::Join))
                        return whyNot("the holes couldn't be filled");
                    const auto filled = std::chrono::steady_clock::now();
                    mark("filled");
                    TopoDS_Shape whole = usable(now);
                    // Clearance bores, counterbores and countersinks (plain round shapes) cut from the whole body first,
                    // in one Boolean (owner, 2026-11-21: 12 one-inch holes with 1-5/8 in counterbores crossing ran the
                    // app out of memory): each cell then only holds its own thread, so heads that cross never join cells.
                    {
                        std::vector<TopoDS_Shape> heads;
                        for (const Site &one : sites)
                            if (one.s.internal && one.c->boreRadius > 0 && one.c->from > 1e-7 && !one.away.empty())
                                heads.push_back(one.away.back());
                        if (!heads.empty()) {
                            const TopoDS_Shape before = whole;
                            whole = boolean(Combine::Cut, whole, heads);
                            // Checked as combineAt's cuts are (cutLeftOut), done exactly when not right (2026-12-09: a
                            // cap's 30 mm countersink dropped here at 0.00001 mm, 2565 mm3 where 2484 is right).
                            if (!whole.IsNull() && heads.size() <= kCheckedTools && !stopAsked()) {
                                TopTools_ListOfShape list;
                                for (const TopoDS_Shape &h : heads)
                                    list.Append(h);
                                if (cutLeftOut(before, list, whole, "the heads' cut")) {
                                    BRepAlgoAPI_Cut exact;
                                    TopTools_ListOfShape args;
                                    args.Append(before);
                                    exact.SetArguments(args);
                                    exact.SetTools(list);
                                    exact.SetNonDestructive(true);
                                    exact.Build();
                                    whole = exact.IsDone() && !exact.HasErrors() && !cutLeftOut(before, list, exact.Shape(), "the heads' exact cut")
                                                ? exact.Shape() : TopoDS_Shape();
                                    if (!whole.IsNull())
                                        engineLog("engine: the heads' cut built with nothing counted as touching\n");
                                }
                            }
                            if (whole.IsNull())
                                return whyNot(stopAsked() ? "stopped" : "the counterbores couldn't be cut");
                        }
                    }
                    double allowed = std::max(kThreadAccuracy, loosest(whole));
                    for (const auto &parts : taken)
                        for (const TopoDS_Shape &q : parts)
                            allowed = std::max(allowed, loosest(q));
                    // The cells: round each site's axis, out past everything cut there by a margin (an odd size, so
                    // it never lies on a face the body already has), along it past both ends.
                    // Each round as well: its axis, radius and span along it, so side-by-side cells are told apart
                    // exactly (owner, 2026-11-21: 22 one-inch shafts on 1.3 in centres; the boxes, looser than the
                    // rounds, made them all one cell, one cut of all 22 at once: 30-60 s and 3 GB, stopped).
                    struct Round { gp_Ax1 axis; double r, lo, hi; Bnd_Box box; };
                    struct Cell { std::vector<std::size_t> sites; std::vector<TopoDS_Shape> rounds; std::vector<Round> spans; TopoDS_Shape solid; Bnd_Box box; };
                    const auto roundsMeet = [](const Round &a, const Round &b) {
                        const gp_Dir da = a.axis.Direction(), db = b.axis.Direction();
                        if (!da.IsParallel(db, 1e-9))
                            return !a.box.IsOut(b.box);         // leaning to each other: their boxes, as before
                        const gp_Vec ab(a.axis.Location(), b.axis.Location());
                        const double along = ab.Dot(gp_Vec(da));
                        const double apart = (ab - gp_Vec(da) * along).Magnitude();
                        if (apart >= a.r + b.r + 0.01)
                            return false;                       // side by side, a gap between the walls
                        const double s = da.IsOpposite(db, 1e-9) ? -1 : 1;
                        const double bLo = along + std::min(s * b.lo, s * b.hi), bHi = along + std::max(s * b.lo, s * b.hi);
                        return bLo < a.hi + 0.01 && bHi > a.lo - 0.01;
                    };
                    std::vector<Cell> cells;
                    std::vector<std::pair<gp_Ax1, double>> wallRounds;   // each cell's round wall: its axis and radius
                    for (std::size_t k = 0; k < sites.size(); ++k) {
                        const Site &one = sites[k];
                        const ThreadCut &c = *one.c;
                        double r = std::max(one.s.radius, c.radiusTo);   // the thread's own size: a bore / head is cut already
                        for (const auto &q : c.profile)
                            r = std::max(r, q.x);
                        if (!one.s.internal) {
                            r = std::max(r, one.s.radius) + 0.25 * c.pitch + 1;   // the turn's tube
                            const thread::ShaftEnds e = thread::shaftEnds(one.s, c);
                            if (e.join[0] || e.join[1])
                                r = std::max(r, e.rMajor + c.joinSize + 0.5);     // a head's bevel
                        }
                        const double margin = std::max(0.5, 0.25 * c.pitch) + 0.0371;
                        const double lead = c.pitch * std::max(1, c.starts);
                        const double lo = std::min(-1.0, one.trimFrom) - lead - margin, hi = std::max(one.s.length + 1, one.trimTo) + lead + margin;
                        Cell cell;
                        cell.sites = {k};
                        cell.rounds = {thread::cylinder(one.s, r + margin, lo, hi)};
                        wallRounds.push_back({frame(one.s).Axis(), r + margin});
                        BRepBndLib::Add(cell.rounds[0], cell.box);
                        cell.box.Enlarge(0.01);
                        cell.spans = {{gp_Ax1(gp_Pnt(one.s.axisPoint[0], one.s.axisPoint[1], one.s.axisPoint[2]), gp_Dir(one.s.axisDir[0], one.s.axisDir[1], one.s.axisDir[2])), r + margin, lo, hi, cell.box}};
                        cells.push_back(cell);
                    }
                    for (bool merged = true; merged;) {      // overlapping cells made one
                        merged = false;
                        for (std::size_t i = 0; i < cells.size() && !merged; ++i)
                            for (std::size_t j = i + 1; j < cells.size() && !merged; ++j)
                                if (!cells[i].box.IsOut(cells[j].box)
                                    && std::any_of(cells[i].spans.begin(), cells[i].spans.end(), [&](const Round &a) {
                                           return std::any_of(cells[j].spans.begin(), cells[j].spans.end(), [&](const Round &b) { return roundsMeet(a, b); }); })) {
                                    cells[i].sites.insert(cells[i].sites.end(), cells[j].sites.begin(), cells[j].sites.end());
                                    cells[i].rounds.insert(cells[i].rounds.end(), cells[j].rounds.begin(), cells[j].rounds.end());
                                    cells[i].spans.insert(cells[i].spans.end(), cells[j].spans.begin(), cells[j].spans.end());
                                    cells[i].box.Add(cells[j].box);
                                    cells.erase(cells.begin() + long(j));
                                    merged = true;
                                }
                    }
                    for (Cell &cell : cells) {
                        cell.solid = cell.rounds[0];
                        if (cell.rounds.size() > 1) {
                            cell.solid = boolean(Combine::Join, cell.rounds[0], std::vector<TopoDS_Shape>(cell.rounds.begin() + 1, cell.rounds.end()));
                            if (cell.solid.IsNull())
                                return whyNot("overlapping cells couldn't be joined");
                        }
                    }
                    mark("cells");
                    // The body split at the cells' walls: pieces sharing those walls, face for face.
                    BRepAlgoAPI_Splitter split;
                    {
                        TopTools_ListOfShape args, tools;
                        args.Append(whole);
                        for (const Cell &cell : cells)
                            tools.Append(cell.solid);
                        split.SetArguments(args);
                        split.SetTools(tools);
                        split.SetRunParallel(true);
                        split.SetNonDestructive(true);
                        Handle(BreakCheck) breakCheck = new BreakCheck;
                        split.Build(breakCheck->Start());
                        if (stopAsked() || !split.IsDone() || split.HasErrors())
                            return whyNot("the body couldn't be split round them");
                    }
                    const std::size_t outside = cells.size();          // where the rest of the body is
                    std::vector<std::vector<TopoDS_Shape>> in(cells.size() + 1);
                    for (TopExp_Explorer e(split.Shape(), TopAbs_SOLID); e.More(); e.Next()) {
                        gp_Pnt p;
                        if (!pointInside(e.Current(), p))
                            return whyNot("a piece had no inside to find");
                        std::size_t at = outside;
                        for (std::size_t g = 0; g < cells.size() && at == outside; ++g)
                            if (BRepClass3d_SolidClassifier(cells[g].solid, p, 1e-7).State() == TopAbs_IN)
                                at = g;
                        in[at].push_back(e.Current());
                    }
                    for (std::size_t g = 0; g < cells.size(); ++g)
                        if (in[g].empty())
                            return whyNot("a cell held none of the body");
                    // The walls: faces two places share.
                    TopTools_IndexedMapOfShape seen, walls;
                    std::vector<std::size_t> placeOf;
                    for (std::size_t g = 0; g <= outside; ++g)
                        for (const TopoDS_Shape &solid : in[g])
                            for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next()) {
                                const int i = seen.FindIndex(f.Current());
                                if (i == 0) {
                                    seen.Add(f.Current());
                                    placeOf.push_back(g);
                                } else if (placeOf[std::size_t(i - 1)] != g) {
                                    walls.Add(f.Current());
                                }
                            }
                    std::vector<TopoDS_Shape> pieceOf(cells.size());
                    for (std::size_t g = 0; g < cells.size(); ++g) {
                        pieceOf[g] = in[g][0];
                        if (in[g].size() > 1) {
                            TopoDS_Compound all;
                            BRep_Builder b;
                            b.MakeCompound(all);
                            for (const TopoDS_Shape &q : in[g])
                                b.Add(all, q);
                            pieceOf[g] = all;
                        }
                    }
                    // Each piece described as seen from one of its sites (that site's axis frame): every face's kind,
                    // area, middle and how it lies, and every site's kind of thread, place, axis and start, to
                    // 0.00001 mm. Alike: threaded once and moved to the rest. A piece of 2 to 4 sites (shafts close
                    // together share one; owner, 2026-11-24: the 22-shaft model's 11 pairs were all cut one by one,
                    // "0 copied") is described from each of its sites and the first description in order kept, that
                    // site put first in the cell: two pairs alike read the same whichever of their shafts came first,
                    // and every copy is moved by that first site's frame.
                    std::vector<std::string> looks(cells.size());
                    std::vector<std::size_t> anchor(cells.size(), 0);
                    spread(int(cells.size()), [&](int gi) {
                        const std::size_t g = std::size_t(gi);
                        if (cells[g].sites.empty() || cells[g].sites.size() > 4)
                            return true;
                        char b[256];
                        const auto r5 = [](double v) { return std::round(v * 1e5) / 1e5 + 0.0; };
                        // The faces' own numbers, worked out once (area, middle, normal, radius), then seen from each site.
                        struct Seen { int type; double area; gp_Pnt middle; bool flat; gp_Dir normal; double radius; int orientation; };
                        std::vector<Seen> faces;
                        for (TopExp_Explorer f(pieceOf[g], TopAbs_FACE); f.More(); f.Next()) {
                            const TopoDS_Face face = TopoDS::Face(f.Current());
                            GProp_GProps props;
                            BRepGProp::SurfaceProperties(face, props);
                            BRepAdaptor_Surface a(face, false);
                            Seen one{int(a.GetType()), props.Mass(), props.CentreOfMass(), false, gp_Dir(0, 0, 1), 0, int(face.Orientation())};
                            if (a.GetType() == GeomAbs_Plane) {
                                one.flat = true;
                                one.normal = a.Plane().Axis().Direction();
                                if (face.Orientation() == TopAbs_REVERSED)
                                    one.normal.Reverse();
                            } else if (a.GetType() == GeomAbs_Cylinder) {
                                one.radius = a.Cylinder().Radius();
                            }
                            faces.push_back(one);
                        }
                        for (std::size_t c = 0; c < cells[g].sites.size(); ++c) {
                            gp_Trsf toLocal;
                            toLocal.SetTransformation(frame(sites[cells[g].sites[c]].s));    // world to this site's frame
                            std::vector<std::string> rows;
                            for (const Seen &one : faces) {
                                const gp_Pnt m = one.middle.Transformed(toLocal);
                                double extra[4] = {0, 0, 0, one.radius};
                                if (one.flat) {
                                    const gp_Dir n = one.normal.Transformed(toLocal);
                                    extra[0] = n.X(), extra[1] = n.Y(), extra[2] = n.Z();
                                }
                                std::snprintf(b, sizeof b, "%d %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %d;", one.type, r5(one.area), r5(m.X()),
                                              r5(m.Y()), r5(m.Z()), r5(extra[0]), r5(extra[1]), r5(extra[2]), r5(extra[3]), one.orientation);
                                rows.push_back(b);
                            }
                            for (const std::size_t k : cells[g].sites) {   // each site's thread: kind, place, axis, start
                                const gp_Ax3 f = frame(sites[k].s);
                                const gp_Pnt o = f.Location().Transformed(toLocal);
                                const gp_Dir z = f.Direction().Transformed(toLocal), x = f.XDirection().Transformed(toLocal);
                                std::snprintf(b, sizeof b, "S%d %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f %.5f;", kindOf[k], r5(o.X()), r5(o.Y()),
                                              r5(o.Z()), r5(z.X()), r5(z.Y()), r5(z.Z()), r5(x.X()), r5(x.Y()), r5(x.Z()));
                                rows.push_back(std::string(b) + keys[std::size_t(kindOf[k])]);
                            }
                            std::sort(rows.begin(), rows.end());
                            std::string look = std::to_string(cells[g].sites.size()) + "|";
                            for (const std::string &r : rows)
                                look += r;
                            if (c == 0 || look < looks[g]) {
                                looks[g] = std::move(look);
                                anchor[g] = c;
                            }
                        }
                        return true;
                    });
                    for (std::size_t g = 0; g < cells.size(); ++g)   // the site it was described from first (copies move by it)
                        if (anchor[g] != 0)
                            std::swap(cells[g].sites[0], cells[g].sites[anchor[g]]);
                    if (stopAsked())
                        return whyNot("stopped");
                    // Which piece each is threaded from: itself, or the first one alike.
                    std::vector<std::size_t> from(cells.size());
                    std::map<std::string, std::size_t> firstAlike;
                    for (std::size_t g = 0; g < cells.size(); ++g) {
                        from[g] = g;
                        if (looks[g].empty())
                            continue;
                        const auto [it, fresh] = firstAlike.emplace(looks[g], g);
                        if (!fresh)
                            from[g] = it->second;
                    }
                    const auto split1 = std::chrono::steady_clock::now();
                    mark("split");
                    // Each piece to thread on a core of its own; kept from before when it was.
                    struct Threaded {   // walls: face numbers
                        TopoDS_Shape shape;
                        std::vector<int> wallFaces;
                        gp_Ax3 frame;
                        std::shared_ptr<const Mesh> shown;
                        double shownAt = 0;
                    };
                    std::vector<Threaded> done(cells.size());
                    std::vector<std::string> trouble(cells.size());
                    std::vector<std::size_t> toThread;
                    std::size_t kept = 0;
                    for (std::size_t g = 0; g < cells.size(); ++g) {
                        if (from[g] != g)
                            continue;
                        if (!looks[g].empty()) {
                            const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                            if (const auto it = g_threadPieces.find(looks[g]); it != g_threadPieces.end()) {
                                it->second.used = ++g_threadToolsClock;
                                done[g] = {it->second.shape, it->second.wallFaces, it->second.frame, it->second.shown, it->second.shownAt};
                                ++kept;
                                continue;
                            }
                        }
                        toThread.push_back(g);
                    }
                    std::atomic<long long> stageMs[3] = {0, 0, 0};    // cut, check, merge: summed over the cores
                    const bool quick = m_previewOut && m_previewQuick && !toThread.empty();
                    const double shownAt = m_previewOut ? deflectionFor(m_bodies.at(body)) : 0;
                    // Low poly (owner, 2026-11-20: "having be a low poly version to save time and make it crazy fast
                    // is fine"): within 0.05 mm, or 1/400 of the thread across, of the true surface; the exact
                    // pieces drawn in its place moments later.
                    const auto lowPoly = [](const Site &one) {
                        const double q = previewDensity();
                        return std::max(0.05 / (q * q), one.s.radius * (1 - std::cos(M_PI / (16 * q))));
                    };
                    // Quick (owner, 2026-11-20: a first hole previewed at once; "Manifold to be very fast previews"):
                    // each piece to thread cut as triangles by Manifold, its grooves made straight from the profile
                    // (thread::grooveTriangles, the same helix), the bore / turn meshed; drawn, the walls left out.
                    // The exact piece is made on the call after (the preview asks again at once), and kept.
                    if (quick) {
                        const auto onWall = [&](double x, double y, double z) {
                            const gp_Pnt p(x, y, z);
                            for (const auto &[axis, radius] : wallRounds)
                                if (std::abs(gp_Lin(axis).Distance(p) - radius) < 1e-3)
                                    return true;
                            return false;
                        };
                        std::vector<char> good(cells.size(), 0);
                        std::atomic<long long> quickMs[5] = {0, 0, 0, 0, 0};   // bore, grooves, piece, cut, drawn
                        spread(int(toThread.size()), [&](int i) {
                            const std::size_t g = toThread[std::size_t(i)];
                            auto lap = std::chrono::steady_clock::now();
                            const auto stage = [&](int k) {
                                const auto t = std::chrono::steady_clock::now();
                                quickMs[k] += std::chrono::duration_cast<std::chrono::milliseconds>(t - lap).count();
                                lap = t;
                            };
                            manifold::Manifold cutter;
                            for (const std::size_t k : cells[g].sites) {
                                const Site &one = sites[k];
                                // A tooth that stops (Taper, Extending, Fit's): Lite's shapes for it, tapered ends and the
                                // grooves' floor past them as they'll be made (owner, 2026-12-10: cut off flat, a thin
                                // sliver of tooth ran round to nothing). Nothing: the usual quick cut below.
                                if (one.s.internal && (one.c->stops[0] || one.c->stops[1])) {
                                    std::string whyQuick;
                                    const manifold::Manifold lite = lite::threadCutter(one.s, *one.c, whyQuick);
                                    if (!lite.IsEmpty()) {
                                        cutter = cutter + lite;
                                        continue;
                                    }
                                    engineLog("thread: quick: its tooth's stops couldn't be drawn (%s): cut square\n", whyQuick.c_str());
                                }
                                for (const TopoDS_Shape &q : one.away)
                                    cutter = cutter + manifoldOf(q, lowPoly(one));
                                cutter.NumTri();
                                stage(0);
                                double turn = 0;
                                {
                                    const std::size_t f = std::size_t(kindOf[k]);
                                    const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                                    if (const auto it = g_threadTools.find(keys[f]); it != g_threadTools.end())
                                        turn = it->second.turn;
                                }
                                // No tooth stop in the quick grooves: they start where the tooth does (owner, 2026-12-10:
                                // cut from the open end, the preview's Start never moved).
                                const double quickFrom = one.c->stops[0] && one.c->reachEnd[0] ? std::max(one.trimFrom, one.c->stopAt[0]) : one.trimFrom;
                                const thread::GrooveMesh grooves = thread::grooveTriangles(one.s, *one.c, quickFrom, one.trimTo, turn, lowPoly(one));
                                const manifold::vec3 d(grooves.dir[0], grooves.dir[1], grooves.dir[2]);
                                const double at = d.x * grooves.origin[0] + d.y * grooves.origin[1] + d.z * grooves.origin[2];
                                for (const thread::Triangles &t : grooves.starts)
                                    cutter = cutter + manifoldOf(t).TrimByPlane(d, at + quickFrom).TrimByPlane(-d, -(at + one.trimTo));
                            }
                            cutter.NumTri();
                            stage(1);
                            const manifold::Manifold piece = manifoldOf(pieceOf[g], lowPoly(sites[cells[g].sites[0]]));
                            piece.NumTri();
                            stage(2);
                            manifold::Manifold cut = piece - cutter;
                            for (const std::size_t k : cells[g].sites)
                                for (const TopoDS_Shape &j : siteJoins[k])
                                    cut = cut + manifoldOf(j, lowPoly(sites[k]));
                            if (stopAsked() || cut.Status() != manifold::Manifold::Error::NoError || cut.NumTri() == 0)
                                return false;
                            stage(3);
                            done[g].shown = std::make_shared<const Mesh>(meshOfManifold(cut, onWall));
                            stage(4);
                            done[g].shownAt = shownAt;
                            done[g].frame = frame(sites[cells[g].sites[0]].s);
                            good[g] = 1;
                            return true;
                        });
                        for (const std::size_t g : toThread)
                            if (!good[g])
                                return whyNot(stopAsked() ? "stopped" : "a quick preview piece couldn't be cut");
                        m_previewWasQuick = true;
                        engineLog("thread: quick: %zu piece(s) cut as triangles in %.2f s (summed: bore %.2f, grooves %.2f, piece %.2f, cut %.2f, "
                                  "drawn %.2f s)\n", toThread.size(), std::chrono::duration<double>(std::chrono::steady_clock::now() - split1).count(),
                                  quickMs[0] / 1000.0, quickMs[1] / 1000.0, quickMs[2] / 1000.0, quickMs[3] / 1000.0, quickMs[4] / 1000.0);
                    } else {
                    // A kind with a bore / head cut already (above): its tool cut back to inside its cell, so the
                    // head (wider than the cell, only air there now) doesn't cross the cell's walls.
                    std::vector<std::vector<TopoDS_Shape>> pieceTools(firsts.size());
                    for (std::size_t f = 0; f < firsts.size(); ++f) {
                        const Site &one = sites[firsts[f]];
                        const ThreadCut &c = *one.c;
                        pieceTools[f] = taken[f];
                        // A shaft's head bevel / fade-out: kept out of the tool, so the thread never cuts there (joined
                        // back after the cut, OpenCascade went past 3 GB on a 1/4-20 peg).
                        if (const std::vector<TopoDS_Shape> keeps = thread::endCones(one.s, c); !keeps.empty())
                            for (TopoDS_Shape &q : pieceTools[f]) {
                                BRepAlgoAPI_Cut less;
                                TopTools_ListOfShape a, t;
                                a.Append(q);
                                for (const TopoDS_Shape &k : keeps)
                                    t.Append(k);
                                less.SetArguments(a);
                                less.SetTools(t);
                                less.SetRunParallel(true);
                                less.SetUseOBB(true);
                                Handle(BreakCheck) lessCheck = new BreakCheck;
                                less.Build(lessCheck->Start());
                                if (stopAsked() || !less.IsDone() || less.HasErrors() || less.Shape().IsNull())
                                    return whyNot(stopAsked() ? "stopped" : "the thread's tool couldn't be kept off the head bevel");
                                q = less.Shape();
                            }
                        if (!(one.s.internal && c.boreRadius > 0 && c.from > 1e-7))
                            continue;
                        double r = std::max(one.s.radius, c.radiusTo);
                        for (const auto &q : c.profile)
                            r = std::max(r, q.x);
                        r += 0.5 * (std::max(0.5, 0.25 * c.pitch) + 0.0371);   // halfway out to the cell's wall
                        const double lead = c.pitch * std::max(1, c.starts);
                        const TopoDS_Shape round = thread::cylinder(one.s, r, std::min(-1.0, one.trimFrom) - 2 * lead, std::max(one.s.length + 1, one.trimTo) + 2 * lead);
                        for (TopoDS_Shape &q : pieceTools[f]) {
                            BRepAlgoAPI_Common inside(q, round);
                            inside.SetFuzzyValue(kTouching);
                            if (stopAsked() || !inside.IsDone() || inside.Shape().IsNull())
                                return whyNot(stopAsked() ? "stopped" : "a tool couldn't be cut back to its cell");
                            q = inside.Shape();
                        }
                    }
                    // As many pieces at once as the room left allows (owner, 2026-11-21: "low enough memory so that
                    // they were always going to" work): a one-inch shaft's piece took about 360 MB at its peak, seven
                    // at once 3.6 GB; 450 MB counted for each, below the memory guard's line.
                    const long pieceRoom = roomBeforeGuardMb();
                    const int atOnce = int(std::clamp<long>(pieceRoom / 450, 1, 64));
                    mark(atOnce == 1 ? "pieces one at a time" : "pieces side by side");
                    spread(int(toThread.size()), [&](int i) {
                        const std::size_t g = toThread[std::size_t(i)];
                        auto lap = std::chrono::steady_clock::now();
                        const auto stage = [&](int s) {
                            const auto t = std::chrono::steady_clock::now();
                            stageMs[s] += std::chrono::duration_cast<std::chrono::milliseconds>(t - lap).count();
                            lap = t;
                        };
                        std::vector<TopoDS_Shape> toolsHere;
                        std::vector<thread::Probe> probes;
                        for (const std::size_t k : cells[g].sites) {
                            const std::size_t f = std::size_t(kindOf[k]);
                            gp_Trsf move;
                            move.SetDisplacement(frame(sites[firsts[f]].s), frame(sites[k].s));
                            for (const TopoDS_Shape &q : pieceTools[f])   // a copy of its own: no core shares a piece with another
                                toolsHere.push_back(BRepBuilderAPI_Copy(q.Moved(TopLoc_Location(move))).Shape());
                            for (thread::Probe pr : checks[firsts[f]]) {
                                const gp_Pnt q = gp_Pnt(pr.at[0], pr.at[1], pr.at[2]).Transformed(move);
                                pr.at[0] = q.X(), pr.at[1] = q.Y(), pr.at[2] = q.Z();
                                probes.push_back(pr);
                            }
                        }
                        mark("piece cut starts");
                        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: the cut's two sides as files
                            BRepTools::Write(pieceOf[g], (std::string(dump) + "/piece-" + std::to_string(g) + ".brep").c_str());
                            BRep_Builder b;
                            TopoDS_Compound all;
                            b.MakeCompound(all);
                            for (const TopoDS_Shape &q : toolsHere)
                                b.Add(all, q);
                            BRepTools::Write(all, (std::string(dump) + "/tools-" + std::to_string(g) + ".brep").c_str());
                        }
                        giveMemoryBack("a piece");   // the pieces finished on the other cores so far
                        TopoDS_Shape cut = boolean(Combine::Cut, pieceOf[g], toolsHere);
                        mark("piece cut");
                        {   // a shaft's head bevel / fade joined back (each site's own, where it is)
                            std::vector<TopoDS_Shape> joinsHere;
                            std::vector<gp_Pnt> insideHere;   // a point in each, metal once it's joined
                            for (const std::size_t k : cells[g].sites) {
                                for (const TopoDS_Shape &j : thread::bevelOutside(sites[k].s, *sites[k].c))
                                    joinsHere.push_back(j);
                                for (const gp_Pnt &q : thread::bevelOutsidePoints(sites[k].s, *sites[k].c))
                                    insideHere.push_back(q);
                            }
                            if (!cut.IsNull() && !joinsHere.empty())
                                cut = boolean(Combine::Join, cut, joinsHere);
                            // Each bevel checked: joined all at once, OpenCascade left 4 of 22 out with no error
                            // (owner, 2026-12-02: the left-hand shafts' base chamfer missing on the 22-shaft plate).
                            // The ones missing joined again; still missing, the thread isn't made (never silent).
                            const auto missing = [&] {
                                std::vector<TopoDS_Shape> out;
                                if (cut.IsNull() || insideHere.size() != joinsHere.size())
                                    return out;
                                BRepClass3d_SolidClassifier where(cut);
                                for (std::size_t j = 0; j < joinsHere.size(); ++j) {
                                    where.Perform(insideHere[j], 1e-7);
                                    if (where.State() != TopAbs_IN)
                                        out.push_back(joinsHere[j]);
                                }
                                return out;
                            };
                            if (const std::vector<TopoDS_Shape> again = missing(); !again.empty()) {
                                engineLog("thread: piece %zu: %zu of %zu head bevel(s) left out of the join; joined again\n", g, again.size(), joinsHere.size());
                                cut = boolean(Combine::Join, cut, again);
                                if (const std::size_t still = missing().size(); still > 0) {
                                    engineLog("thread: piece %zu: %zu head bevel(s) still left out after joining again\n", g, still);
                                    trouble[g] = "a shaft's head bevel couldn't be joined on";
                                    return false;
                                }
                            }
                        }
                        stage(0);
                        if (cut.IsNull()) {
                            trouble[g] = stopAsked() ? "stopped" : "a cut couldn't be made";
                            return false;
                        }
                        std::vector<TopoDS_Shape> wallsHere;
                        for (TopExp_Explorer f(pieceOf[g], TopAbs_FACE); f.More(); f.Next())
                            if (walls.Contains(f.Current()))
                                wallsHere.push_back(f.Current());
                        const auto wallsKept = [&](const TopoDS_Shape &s) {
                            TopTools_IndexedMapOfShape has;
                            TopExp::MapShapes(s, TopAbs_FACE, has);
                            return std::all_of(wallsHere.begin(), wallsHere.end(), [&](const TopoDS_Shape &w) { return has.Contains(w); });
                        };
                        if (!wallsKept(cut)) {
                            trouble[g] = "a cut changed the walls";
                            return false;
                        }
                        // Too short to check by points: by volume, the cut short of the piece by all its tools share
                        // with it, asked exactly (cutLeftOut).
                        if (probes.empty()) {
                            TopTools_ListOfShape list;
                            for (const TopoDS_Shape &q : toolsHere)
                                list.Append(q);
                            if (cutLeftOut(pieceOf[g], list, cut, "a short thread's piece cut")) {
                                trouble[g] = "a thread didn't come out (checked by volume)";
                                return false;
                            }
                        }
                        // Checked at points: a groove's middle air, a tooth metal, the bore / turned size air. Shared out
                        // over the cores, a finder of its own each (owner, 2026-12-02: 22 shafts' points one at a time
                        // took 11 of the 30 s).
                        {
                            const int parts = std::max(1, std::min<int>(omamake::workCores(), int(probes.size() / 8)));
                            std::atomic<bool> wrong{false};
                            std::atomic<long> wrongAt{-1};   // which point, for the log (2026-12-09: never silent)
                            spread(parts, [&](int part) {
                                BRepClass3d_SolidClassifier where(cut);
                                for (std::size_t i = std::size_t(part); i < probes.size() && !wrong; i += std::size_t(parts)) {
                                    const thread::Probe &pr = probes[i];
                                    where.Perform(gp_Pnt(pr.at[0], pr.at[1], pr.at[2]), 1e-7);
                                    if ((where.State() == TopAbs_OUT) != pr.air)
                                        wrongAt = long(i), wrong = true;
                                }
                                return true;
                            });
                            if (wrong) {
                                if (wrongAt >= 0) {
                                    const thread::Probe &pr = probes[std::size_t(wrongAt.load())];
                                    engineLog("thread: piece %zu: point %ld of %zu at (%.5f %.5f %.5f) should be %s\n", g, wrongAt.load(), probes.size(),
                                              pr.at[0], pr.at[1], pr.at[2], pr.air ? "air" : "metal");
                                }
                                trouble[g] = "a thread didn't come out (checked at points round it)";
                                return false;
                            }
                        }
                        const auto sound = [&](const TopoDS_Shape &s) {
                            return wallsKept(s) && loosest(s) <= allowed && !hasEmptyFace(s) && soundSolid(s);
                        };
                        stage(1);
                        // Its own faces in one surface merged here, on its core, the walls left as they are (owner,
                        // 2026-12-02: a shaft's head bevel came out three faces of one cone; merging the walls with the
                        // rest failed the check below, and the whole merge was dropped).
                        TopTools_IndexedMapOfShape wallMap;
                        for (const TopoDS_Shape &w : wallsHere)
                            wallMap.Add(w);
                        TopoDS_Shape merged = cut;
                        // A crest the sweep made on the shaft's own cylinder (a part-length thread's) put on that very
                        // cylinder first, so it joins the shaft as in Lite (owner, 2026-12-02: the thread tests).
                        TopoDS_Shape onShaft = cut;
                        int rebuiltCrests = 0;
                        if (const TopoDS_Shape moved = refine::onShaftSurfaces(cut, &rebuiltCrests); !moved.IsNull()) {
                            onShaft = moved;
                            engineLog("thread: piece %zu: %d face(s) made by the sweep put on the shaft's own cylinder\n", g, rebuiltCrests);
                        } else if (!refine::onShaftWhy().empty()) {   // never silent (2026-12-09)
                            engineLog("thread: piece %zu: a face lying on a cylinder beside it left as it was: %s\n", g, refine::onShaftWhy().c_str());
                        }
                        if (const TopoDS_Shape refined = refine::sameSurfaces(onShaft, nullptr, nullptr, &wallMap); !refined.IsNull())
                            merged = refined;
                        if (!refine::lastWhy().empty())   // never silent (a head bevel left in two, 2026-12-02)
                            engineLog("thread: piece %zu: merging faces of one surface: %s\n", g, refine::lastWhy().c_str());
                        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: after sameSurfaces
                            BRepTools::Write(merged, (std::string(dump) + "/same-" + std::to_string(g) + ".brep").c_str());
                            engineLog("thread: dump: piece %zu sameSurfaces %s; mergeable %d\n", g, merged.IsSame(cut) ? "failed" : "done", int(mergeable(merged)));
                        }
                        if (mergeable(merged))
                            if (const TopoDS_Shape drawable = refine::unifyDrawable(merged, kMergeLinear, kMergeAngular, &wallMap); !drawable.IsNull() && sound(drawable))
                                merged = drawable;
                        TopoDS_Shape use = cut;
                        if (!merged.IsSame(cut) && sound(merged))
                            use = merged;
                        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: the piece cut, merged, kept
                            BRepTools::Write(cut, (std::string(dump) + "/cut-" + std::to_string(g) + ".brep").c_str());
                            BRepTools::Write(merged, (std::string(dump) + "/merged-" + std::to_string(g) + ".brep").c_str());
                            BRep_Builder wb;
                            TopoDS_Compound wallsOut;
                            wb.MakeCompound(wallsOut);
                            wb.Add(wallsOut, cut);
                            for (const TopoDS_Shape &w : wallsHere)
                                wb.Add(wallsOut, w);
                            BRepTools::Write(wallsOut, (std::string(dump) + "/cutwalls-" + std::to_string(g) + ".brep").c_str());
                            engineLog("thread: dump: piece %zu kept %s; %zu wall face(s)\n", g, use.IsSame(cut) ? "the cut as it was" : "the merged",
                                      wallsHere.size());
                        }
                        else if (!sound(cut)) {
                            trouble[g] = "a piece didn't check out sound";
                            return false;
                        }
                        stage(2);
                        mark("piece merged");
                        Threaded t;
                        t.shape = use;
                        t.frame = frame(sites[cells[g].sites[0]].s);
                        TopTools_IndexedMapOfShape faceNo;
                        TopExp::MapShapes(use, TopAbs_FACE, faceNo);
                        for (const TopoDS_Shape &w : wallsHere)
                            t.wallFaces.push_back(faceNo.FindIndex(w));
                        done[g] = t;
                        return true;
                    }, atOnce);
                    }
                    if (!quick)
                        for (const std::size_t g : toThread)
                            if (done[g].shape.IsNull())
                                return whyNot(trouble[g].empty() ? "stopped" : trouble[g].c_str());
                    for (const std::size_t g : toThread)
                        if (!quick && !looks[g].empty()) {
                            const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                            g_threadPieces[looks[g]] = {done[g].shape, done[g].wallFaces, done[g].frame, ++g_threadToolsClock, {}, 0};
                            while (g_threadPieces.size() > 24) {
                                auto old = g_threadPieces.begin();
                                for (auto it = g_threadPieces.begin(); it != g_threadPieces.end(); ++it)
                                    if (it->second.used < old->second.used)
                                        old = it;
                                g_threadPieces.erase(old);
                            }
                            keepCachesInBudget();
                        }
                    giveMemoryBack("the pieces");
                    const auto pieces1 = std::chrono::steady_clock::now();
                    mark("pieces threaded");
                    // The preview (owner, 2026-11-20: "selecting more holes to add ... should preview basically
                    // instantly"): not put back into one solid, but drawn as the pieces are, every thread still the
                    // real one. The rest of the body meshed; each threaded piece meshed once, at the body's own
                    // closeness, and its triangles moved to every hole like it. The walls the body was split at
                    // aren't on the body: their faces left out and their lines (all on a wall's round) dropped.
                    // Done puts it together, merges and checks it (the same pieces, kept).
                    if (m_previewOut) {
                        const double deflection = deflectionFor(m_bodies.at(body));
                        const auto onWall = [&](float x, float y, float z) {
                            const gp_Pnt p(x, y, z);
                            for (const auto &[axis, radius] : wallRounds)
                                if (std::abs(gp_Lin(axis).Distance(p) - radius) < 1e-3)
                                    return true;
                            return false;
                        };
                        const auto withoutWalls = [&](const TopoDS_Shape &shape, const std::function<bool(const TopoDS_Shape &, int)> &wall) {
                            BRep_Builder b;
                            TopoDS_Compound faces;
                            b.MakeCompound(faces);
                            TopTools_IndexedMapOfShape faceNo;
                            TopExp::MapShapes(shape, TopAbs_FACE, faceNo);
                            for (int i = 1; i <= faceNo.Extent(); ++i)
                                if (!wall(faceNo(i), i))
                                    b.Add(faces, faceNo(i));
                            Mesh m = meshShape(BRepBuilderAPI_Copy(faces).Shape(), deflection);   // a copy: the kept piece isn't touched
                            std::vector<std::vector<float>> lines;
                            for (auto &line : m.edges) {
                                bool all = true;
                                for (std::size_t i = 0; i + 2 < line.size() && all; i += 3)
                                    all = onWall(line[i], line[i + 1], line[i + 2]);
                                if (!all)
                                    lines.push_back(std::move(line));
                            }
                            m.edges = std::move(lines);
                            std::vector<float> points;
                            for (std::size_t i = 0; i + 2 < m.points.size(); i += 3)
                                if (!onWall(m.points[i], m.points[i + 1], m.points[i + 2]))
                                    points.insert(points.end(), {m.points[i], m.points[i + 1], m.points[i + 2]});
                            m.points = std::move(points);
                            return m;
                        };
                        // Each piece threaded (or kept) meshed, those not meshed yet at this closeness, side by side.
                        std::vector<std::size_t> toMesh;
                        for (std::size_t g = 0; g < cells.size(); ++g)
                            if (from[g] == g && (!done[g].shown || done[g].shownAt != deflection))
                                toMesh.push_back(g);
                        spread(int(toMesh.size()), [&](int i) {
                            const std::size_t g = toMesh[std::size_t(i)];
                            const std::vector<int> &w = done[g].wallFaces;
                            done[g].shown = std::make_shared<const Mesh>(withoutWalls(done[g].shape, [&](const TopoDS_Shape &, int n) {
                                return std::find(w.begin(), w.end(), n) != w.end();
                            }));
                            done[g].shownAt = deflection;
                            return true;
                        });
                        for (const std::size_t g : toMesh)
                            if (!looks[g].empty()) {
                                const std::lock_guard<std::mutex> hold(g_threadToolsLock);
                                if (const auto it = g_threadPieces.find(looks[g]); it != g_threadPieces.end()) {
                                    it->second.shown = done[g].shown;
                                    it->second.shownAt = deflection;
                                }
                            }
                        // The rest of the body (outside every cell), its walls left out.
                        BRep_Builder b;
                        TopoDS_Compound rest;
                        b.MakeCompound(rest);
                        for (const TopoDS_Shape &solid : in[outside])
                            b.Add(rest, solid);
                        Mesh out = withoutWalls(rest, [&](const TopoDS_Shape &f, int) { return walls.Contains(f); });
                        if (stopAsked())
                            return TopoDS_Shape();
                        const auto add = [&out](const Mesh &m, const gp_Trsf &move) {
                            const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
                            for (std::size_t i = 0; i + 2 < m.positions.size(); i += 3) {
                                const gp_Pnt p = gp_Pnt(m.positions[i], m.positions[i + 1], m.positions[i + 2]).Transformed(move);
                                const gp_Vec n = gp_Vec(m.normals[i], m.normals[i + 1], m.normals[i + 2]).Transformed(move);
                                out.positions.insert(out.positions.end(), {float(p.X()), float(p.Y()), float(p.Z())});
                                out.normals.insert(out.normals.end(), {float(n.X()), float(n.Y()), float(n.Z())});
                            }
                            for (const std::uint32_t i : m.indices)
                                out.indices.push_back(base + i);
                            for (const std::uint32_t f : m.triangleFace)
                                out.triangleFace.push_back(out.faceCount + f);
                            out.faceCount += m.faceCount;
                            for (const auto &line : m.edges) {
                                std::vector<float> moved;
                                for (std::size_t i = 0; i + 2 < line.size(); i += 3) {
                                    const gp_Pnt p = gp_Pnt(line[i], line[i + 1], line[i + 2]).Transformed(move);
                                    moved.insert(moved.end(), {float(p.X()), float(p.Y()), float(p.Z())});
                                }
                                out.edges.push_back(std::move(moved));
                            }
                            for (std::size_t i = 0; i + 2 < m.points.size(); i += 3) {
                                const gp_Pnt p = gp_Pnt(m.points[i], m.points[i + 1], m.points[i + 2]).Transformed(move);
                                out.points.insert(out.points.end(), {float(p.X()), float(p.Y()), float(p.Z())});
                            }
                        };
                        for (std::size_t g = 0; g < cells.size(); ++g) {
                            const Threaded &t = done[from[g]];
                            gp_Trsf move;
                            move.SetDisplacement(t.frame, frame(sites[cells[g].sites[0]].s));
                            add(*t.shown, move);
                        }
                        // The outlines as segments, and the box, from what's kept.
                        out.edgeLines.clear();
                        for (const auto &line : out.edges)
                            for (std::size_t i = 3; i + 2 < line.size(); i += 3)
                                out.edgeLines.insert(out.edgeLines.end(), line.begin() + long(i) - 3, line.begin() + long(i) + 3);
                        for (int k = 0; k < 3; ++k) {
                            out.min[k] = INFINITY;
                            out.max[k] = -INFINITY;
                        }
                        for (std::size_t i = 0; i < out.positions.size(); ++i) {
                            out.min[i % 3] = std::min(out.min[i % 3], out.positions[i]);
                            out.max[i % 3] = std::max(out.max[i % 3], out.positions[i]);
                        }
                        engineLog("thread: preview from pieces: filled %.2f s, split %.2f s, %zu piece(s) threaded %.2f s, %zu meshed, "
                                  "drawn in %.2f s; %zu triangles; memory %ld MB (peak %ld)\n",
                                  std::chrono::duration<double>(filled - t0).count(), std::chrono::duration<double>(split1 - filled).count(),
                                  toThread.size(), std::chrono::duration<double>(pieces1 - split1).count(), toMesh.size(),
                                  std::chrono::duration<double>(std::chrono::steady_clock::now() - pieces1).count(), out.indices.size() / 3,
                                  memoryMb().first, memoryMb().second);
                        *m_previewOut = std::move(out);
                        giveMemoryBack("the preview");
                        return TopoDS_Shape();   // nothing made: the preview is drawn
                    }
                    // Put back: every face but the walls (each threaded piece moved to its place, a copy of its own),
                    // sewn where they meet (the same edges both sides, to 0.00001 mm).
                    BRepBuilderAPI_Sewing sew(kTouching);
                    std::vector<TopoDS_Shape> outsideFaces;
                    for (const TopoDS_Shape &solid : in[outside])
                        for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next())
                            if (!walls.Contains(f.Current())) {
                                sew.Add(f.Current());
                                outsideFaces.push_back(f.Current());
                            }
                    // Each threaded piece meshed once, as the body will be, and copied mesh and all: the body's mesh
                    // after only fills in what's new (88 holes' threads meshed afresh were 4.8 s of an 11 s Done).
                    {
                        const double deflection = deflectionFor(m_bodies.at(body));
                        std::vector<std::size_t> own;
                        for (std::size_t g = 0; g < cells.size(); ++g)
                            if (from[g] == g)
                                own.push_back(g);
                        spread(int(own.size()), [&](int i) {
                            meshShape(done[own[std::size_t(i)]].shape, deflection);
                            return true;
                        });
                    }
                    for (std::size_t g = 0; g < cells.size(); ++g) {
                        const Threaded &t = done[from[g]];
                        gp_Trsf move;
                        move.SetDisplacement(t.frame, frame(sites[cells[g].sites[0]].s));
                        BRepBuilderAPI_Copy copy(t.shape.Moved(TopLoc_Location(move)), true, true);
                        TopTools_IndexedMapOfShape faceNo;
                        TopExp::MapShapes(copy.Shape(), TopAbs_FACE, faceNo);
                        for (int i = 1; i <= faceNo.Extent(); ++i)
                            if (std::find(t.wallFaces.begin(), t.wallFaces.end(), i) == t.wallFaces.end())
                                sew.Add(faceNo(i));
                    }
                    const auto sewing = std::chrono::steady_clock::now();
                    mark("sewn");
                    sew.Perform();
                    const auto sewn = std::chrono::steady_clock::now();
                    if (stopAsked())
                        return whyNot("stopped");
                    if (sew.NbFreeEdges() > 0 || sew.NbMultipleEdges() > 0)
                        return whyNot("put back, the pieces didn't meet edge for edge");
                    BRep_Builder b;
                    TopoDS_Compound together;
                    b.MakeCompound(together);
                    int solids = 0;
                    TopoDS_Shape one;
                    std::vector<TopoDS_Solid> made;
                    for (TopExp_Explorer e(sew.SewedShape(), TopAbs_SHELL); e.More(); e.Next()) {
                        TopoDS_Shell shell = TopoDS::Shell(e.Current());
                        if (!BRep_Tool::IsClosed(shell))
                            return whyNot("put back, a shell wasn't closed");
                        shell.Closed(true);
                        TopoDS_Solid solid;
                        b.MakeSolid(solid);
                        b.Add(solid, shell);
                        made.push_back(solid);
                    }
                    // Every face sewn came facing out of a sound solid, so one shell faces out; with more, each is
                    // measured (one inside out would be a hollow, which this doesn't put back). One measured took
                    // 0.18 s of 24 holes' (every spiral face integrated, one after another).
                    for (const TopoDS_Solid &solid : made) {
                        if (made.size() > 1) {
                            std::vector<TopoDS_Shape> faces;
                            for (TopExp_Explorer f(solid, TopAbs_FACE); f.More(); f.Next())
                                faces.push_back(f.Current());
                            std::vector<double> share(faces.size(), 0);
                            OSD_Parallel::For(0, int(faces.size()), [&](int i) {
                                GProp_GProps g;
                                BRepGProp::VolumeProperties(faces[std::size_t(i)], g);
                                share[std::size_t(i)] = g.Mass();
                            });
                            if (!(std::accumulate(share.begin(), share.end(), 0.0) > 0))
                                return whyNot("put back, a shell came out inside out (a hollow?)");
                        }
                        b.Add(together, solid);
                        one = solid;
                        ++solids;
                    }
                    if (solids == 0)
                        return whyNot("put back, nothing came of it");
                    const TopoDS_Shape put = solids == 1 ? one : TopoDS_Shape(together);
                    // Only the faces across the walls merged (the pieces' own were, on their cores), found by the
                    // body's faces outside the cells as sewn: OpenCascade's merge too where a wall crossed a face
                    // that isn't flat, round or a cone.
                    TopTools_IndexedMapOfShape only;
                    for (const TopoDS_Shape &f : outsideFaces)
                        only.Add(sew.IsModified(f) ? sew.Modified(f) : f);
                    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
                    TopExp::MapShapesAndAncestors(put, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
                    TopTools_IndexedMapOfShape seams;    // where a piece meets the rest
                    bool freeForm = false;
                    for (int i = 1; i <= edgeFaces.Extent(); ++i) {
                        if (edgeFaces(i).Extent() != 2)
                            continue;
                        const TopoDS_Shape &fa = edgeFaces(i).First(), &fb = edgeFaces(i).Last();
                        if (only.Contains(fa) == only.Contains(fb))
                            continue;
                        seams.Add(edgeFaces.FindKey(i));
                        for (const TopoDS_Shape &f : {fa, fb}) {
                            const GeomAbs_SurfaceType type = BRepAdaptor_Surface(TopoDS::Face(f), false).GetType();
                            freeForm = freeForm || !(type == GeomAbs_Plane || type == GeomAbs_Cylinder || type == GeomAbs_Cone);
                        }
                    }
                    int united = 0;
                    const auto merging = std::chrono::steady_clock::now();
                    TopoDS_Shape merged = refine::sameSurfaces(put, &united, &only);
                    const auto merged1 = std::chrono::steady_clock::now();
                    if (merged.IsNull())   // never silent (2026-12-09): its reason with it
                        return whyNot((std::string("the faces across the walls couldn't be merged: ") + refine::lastWhy()).c_str());
                    if (freeForm && mergeable(merged))
                        if (const TopoDS_Shape drawable = refine::unifyDrawable(merged, kMergeLinear, kMergeAngular); !drawable.IsNull())
                            merged = drawable;
                    // A wall that cut a neighbouring hole's wall in two (owner, 2026-12-02: a patch of the hole's wall left
                    // as a face of its own next to every threaded shaft): our merge can't rebuild such a piece of a round
                    // from its outline, OpenCascade's can. Those faces alone: every other face left exactly as it is (the
                    // whole body's merge split a shaft's head bevel again); kept only if it checks out.
                    if (!freeForm) {
                        TopTools_IndexedMapOfShape split;
                        TopTools_IndexedDataMapOfShapeListOfShape now;
                        TopExp::MapShapesAndAncestors(merged, TopAbs_EDGE, TopAbs_FACE, now);
                        for (int i = 1; i <= now.Extent(); ++i)
                            if (seams.Contains(now.FindKey(i)) && now(i).Extent() == 2 && !now(i).First().IsSame(now(i).Last())
                                && refine::oneSurface(TopoDS::Face(now(i).First()), TopoDS::Face(now(i).Last()))) {
                                split.Add(now(i).First());
                                split.Add(now(i).Last());
                            }
                        if (!split.IsEmpty() && mergeable(merged)) {
                            // Their neighbours too (the plate's top round a hole: its rim left in two at the wall
                            // otherwise, 2026-12-02); every other face left exactly as it is.
                            TopTools_IndexedMapOfShape near;
                            for (int i = 1; i <= split.Extent(); ++i)
                                for (TopExp_Explorer e(split(i), TopAbs_EDGE); e.More(); e.Next())
                                    if (now.Contains(e.Current()))
                                        for (const TopoDS_Shape &f : now.FindFromKey(e.Current()))
                                            near.Add(f);
                            TopTools_IndexedMapOfShape rest;
                            for (TopExp_Explorer f(merged, TopAbs_FACE); f.More(); f.Next())
                                if (!split.Contains(f.Current()) && !near.Contains(f.Current()))
                                    rest.Add(f.Current());
                            if (const TopoDS_Shape drawable = refine::unifyDrawable(merged, kMergeLinear, kMergeAngular, &rest); !drawable.IsNull()
                                && loosest(drawable) <= allowed && !hasEmptyFace(drawable) && soundSolid(drawable))
                                merged = drawable;
                        }
                    }
                    // No line left where a wall was: no seam still between two faces of one plane.
                    {
                        TopTools_IndexedDataMapOfShapeListOfShape after;
                        TopExp::MapShapesAndAncestors(merged, TopAbs_EDGE, TopAbs_FACE, after);
                        for (int i = 1; i <= after.Extent(); ++i) {
                            if (!seams.Contains(after.FindKey(i)) || after(i).Extent() != 2)
                                continue;
                            const auto pa = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(TopoDS::Face(after(i).First())));
                            const auto pb = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(TopoDS::Face(after(i).Last())));
                            if (pa && pb && pa->Pln().Axis().Direction().IsParallel(pb->Pln().Axis().Direction(), Precision::Angular()) &&
                                pa->Pln().Distance(pb->Pln().Location()) < Precision::Confusion()) {
                                const gp_Pnt la = pa->Pln().Location(), lb = pb->Pln().Location();
                                const gp_Dir na = pa->Pln().Axis().Direction(), nb = pb->Pln().Axis().Direction();
                                Bnd_Box eb;
                                BRepBndLib::Add(after.FindKey(i), eb);
                                engineLog("thread: in pieces: the line: planes at (%.9g %.9g %.9g) n (%.6g %.6g %.6g) and (%.9g %.9g %.9g) n (%.6g %.6g %.6g); "
                                          "the edge from (%.4f %.4f %.4f) to (%.4f %.4f %.4f), %d seam(s) in all\n", la.X(), la.Y(), la.Z(), na.X(), na.Y(), na.Z(),
                                          lb.X(), lb.Y(), lb.Z(), nb.X(), nb.Y(), nb.Z(), eb.CornerMin().X(), eb.CornerMin().Y(), eb.CornerMin().Z(),
                                          eb.CornerMax().X(), eb.CornerMax().Y(), eb.CornerMax().Z(), seams.Extent());
                                return whyNot("a line was left where the body was split");
                            }
                        }
                    }
                    const auto checking = std::chrono::steady_clock::now();
                    if (const double loose = loosest(merged); loose > allowed || hasEmptyFace(merged) || !soundSolid(merged)) {
                        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP"))
                            BRepTools::Write(merged, (std::string(dump) + "/putback.brep").c_str());
                        return whyNot(loose > allowed ? ("put back, it didn't check out sound: an edge or corner " + std::to_string(loose) + " mm loose").c_str()
                                      : hasEmptyFace(merged) ? "put back, it didn't check out sound: a face of no area"
                                                             : "put back, it didn't check out sound: not a sound closed solid");
                    }
                    const auto ms = [](auto a, auto b) { return std::chrono::duration<double>(b - a).count(); };
                    engineLog("thread: in pieces: copies %.2f s, sew %.2f, solids %.2f, merge %.2f, after merge %.2f, check %.2f; memory %ld MB (peak %ld)\n", ms(pieces1, sewing),
                              ms(sewing, sewn), ms(sewn, merging), ms(merging, merged1), ms(merged1, checking), ms(checking, std::chrono::steady_clock::now()),
                              memoryMb().first, memoryMb().second);
                    engineLog("thread: in pieces: filled %.2f s; %zu cell(s) for %zu face(s), split %.2f s; %zu piece(s) threaded on %d cores "
                              "%.2f s (cut %.2f, check %.2f, merge %.2f on the cores), %zu kept from before, %zu copied; sewn, merged "
                              "(%d across the walls) and checked %.2f s\n",
                              std::chrono::duration<double>(filled - t0).count(), cells.size(), sites.size(),
                              std::chrono::duration<double>(split1 - filled).count(), toThread.size(),
                              std::min(int(toThread.size()), omamake::workCores()),
                              std::chrono::duration<double>(pieces1 - split1).count(), stageMs[0] / 1000.0, stageMs[1] / 1000.0,
                              stageMs[2] / 1000.0, kept, cells.size() - toThread.size() - kept, united,
                              std::chrono::duration<double>(std::chrono::steady_clock::now() - pieces1).count());
                    giveMemoryBack("sewing the pieces back");
                    return merged;
                };
                if (const TopoDS_Shape result = byPieces(); !result.IsNull()) {
                    if (now != body)
                        release(now);
                    const auto k0 = std::chrono::steady_clock::now();
                    now = keepSound(result);
                    engineLog("thread: kept (checked sound) in %.2f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - k0).count());
                    // Probes only (OMAMAKE_THREAD_DUMP): the threaded body as kept, with its volume (2026-12-10).
                    if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP"); dump && now) {
                        static std::atomic<int> n{0};
                        const std::string path = std::string(dump) + "/threaded-" + std::to_string(++n) + ".brep";
                        BRepTools::Write(shapeOf(now), path.c_str());
                        engineLog("thread: threaded body written to %s, volume %.4f (probe)\n", path.c_str(), refine::preciseVolume(shapeOf(now)));
                    }
                    made = true;
                    engineLog("thread: %zu face(s) threaded in pieces in %.2f s\n", sites.size(),
                              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
                    giveMemoryBack("the thread");
                } else if (now != body) {
                    release(now);
                    now = body;
                }
            }
            if (m_previewOut && !m_previewOut->positions.empty()) {   // drawn from the pieces: nothing more to make
                m_accuracy = kAccuracy;
                return 0;
            }
            if (!made && stopAsked()) {     // a newer preview, the time limit, low memory: no other way tried
                m_accuracy = kAccuracy;
                why = "it was stopped before it finished";
                return 0;
            }
            bool ready = !made && toolsMade && firsts.size() < sites.size();
            for (const std::size_t f : firsts)
                if (sites[f].away.empty())
                    ready = false;
            const auto started = std::chrono::steady_clock::now();
            if (ready && !stopAsked()) {
                // A kind whose parts stayed apart: its grooves cut with everything else, its bore / turn in a second cut
                // after. All in one, each bore crossing its own grooves inside the one Boolean: 24 one-inch 8 TPI holes
                // ran it past 2.4 GB (owner's window killed, 2026-11-20).
                // More than kThreadAtOnce: one site a Boolean (the owner's 88-hole plate: 10 at a time took one
                // Boolean from 1.3 to 2.4 GB; one at a time stays near 340 MB, slower, under the time limit).
                const std::size_t perCut = sites.size() > kThreadAtOnce ? 1 : kThreadAtOnce;
                std::vector<std::vector<TopoDS_Shape>> copies(1), after(1);   // perCut sites to each
                for (std::size_t k = 0; k < sites.size(); ++k) {
                    if (k > 0 && k % perCut == 0) {
                        copies.emplace_back();
                        after.emplace_back();
                    }
                    const std::size_t f = firsts[std::size_t(kindOf[k])];
                    gp_Trsf move;
                    move.SetDisplacement(frame(sites[f].s), frame(sites[k].s));
                    const std::vector<TopoDS_Shape> &parts = taken[std::size_t(kindOf[k])];
                    const std::size_t aways = parts.size() > 1 ? sites[f].away.size() : 0;
                    for (std::size_t i = 0; i < parts.size(); ++i)
                        (i < aways ? after : copies).back().push_back(k == f ? parts[i] : parts[i].Moved(TopLoc_Location(move)));
                }
                now = body;
                made = apply(fills, Combine::Join);
                for (std::size_t i = 0; made && i < copies.size(); ++i)
                    made = !stopAsked() && apply(copies[i], Combine::Cut);
                for (std::size_t i = 0; made && i < after.size(); ++i)
                    made = !stopAsked() && apply(after[i], Combine::Cut);
                if (copies.size() > 1)
                    engineLog("thread: %zu faces cut %zu at a time, %zu Booleans one after another (memory %ld MB, peak %ld)\n", sites.size(),
                              perCut, copies.size(), memoryMb().first, memoryMb().second);
                // The first of each kind checked at points (groove air, tooth metal, bore / turned size air); each copy,
                // the same shape moved, only for its spiral faces in the result (a point in a body this size took about
                // 0.3 s: 20 holes' points were 17 s of 35).
                std::size_t wrong = 0;
                for (const std::size_t f : firsts)
                    if (checks[f].empty())
                        made = false;   // too short to check by points: the old way, each face measured
                for (std::size_t k = 0; made && k < sites.size(); ++k)
                    if (std::find(firsts.begin(), firsts.end(), k) == firsts.end())
                        checks[k].clear();
                if (made && !threadsIn(now, wrong, true)) {
                    made = false;
                    engineLog("thread: made once and copied: the %s's thread didn't come out\n", sites[wrong].s.internal ? "hole" : "shaft");
                }
                if (made) {
                    std::vector<char> spiral(sites.size(), 0);
                    for (TopExp_Explorer e(m_bodies.at(now), TopAbs_FACE); e.More(); e.Next()) {
                        const GeomAbs_SurfaceType type = BRepAdaptor_Surface(TopoDS::Face(e.Current()), false).GetType();
                        if (type == GeomAbs_Plane || type == GeomAbs_Cylinder || type == GeomAbs_Cone)
                            continue;
                        Bnd_Box box;
                        BRepBndLib::Add(e.Current(), box);
                        const gp_Pnt mid((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
                        for (std::size_t k = 0; k < sites.size(); ++k) {
                            const ThreadSite &t = sites[k].s;
                            const gp_Vec v(gp_Pnt(t.axisPoint[0], t.axisPoint[1], t.axisPoint[2]), mid);
                            const gp_Vec d(t.axisDir[0], t.axisDir[1], t.axisDir[2]);
                            const double along = v.Dot(d);
                            if (along > -2 * sites[k].c->pitch && along < t.length + 2 * sites[k].c->pitch &&
                                (v - d * along).Magnitude() < t.radius + 2 * sites[k].c->pitch)
                                spiral[k] = 1;
                        }
                    }
                    for (std::size_t k = 0; made && k < sites.size(); ++k)
                        if (!spiral[k]) {
                            made = false;
                            engineLog("thread: made once and copied: copy %zu left no thread in the body\n", k + 1);
                        }
                }
                if (made) {
                    engineLog("thread: %zu kind(s) made once, copied to %zu face(s), cut and checked in %.2f s\n", firsts.size(), sites.size(),
                              std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
                    giveMemoryBack("the thread");
                } else if (now != body) {
                    release(now);
                    now = body;
                }
            }
        }
        for (const double start : {0.0, 0.37, 0.71}) {
        if (made)
            break;
        tryStart = start;
        if (start > 0) {
            if (stopAsked())
                break;
            engineLog("thread: %s; tried again, started %.2f of a turn round\n", m_whyNot.c_str(), start);
        }
        made = apply(fills, Combine::Join);
        together = false;
        checks.assign(sites.size(), {});
        if (made && sites.size() > 1 && sites.size() <= kThreadAtOnce) {   // more: each face's cut on its own (below)
            std::vector<BodyId> ids;
            for (std::size_t k = 0; k < sites.size() && together == false; ++k) {
                [[maybe_unused]] const auto &[s, c, trimFrom, trimTo, siteAway] = sites[k];
                std::string whyGroove;
                if (!(trimTo > omamake::threadCutFrom(*c, s.internal, trimFrom)))   // nothing left to thread (groove(), below): no grooves, no points to check
                    continue;
                for (const TopoDS_Shape &t : thread::grooves(s, *c, trimFrom, trimTo, whyGroove, start, &checks[k]))
                    ids.push_back(keep(t));
            }
            m_whyNot.clear();
            const BodyId next = stopAsked() || ids.empty() ? 0 : combine(now, ids, Combine::Cut, 0);
            for (const BodyId id : ids)
                release(id);
            if (next) {
                // Checked once it's all cut (below); too short to check by points: cut and measured alone.
                const bool right = std::none_of(checks.begin(), checks.end(), [](const auto &c) { return c.empty(); });
                if (!right)
                    engineLog("thread: a thread too short to check by points: each face cut alone\n");
                if (right) {
                    now = next;
                    together = true;
                } else {
                    release(next);
                }
            }
        }
        if (!together) {
            groove(true);
            groove(false);
        }
        if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP"); dump && made) {   // probes only: the body and what's cut away
            BRepTools::Write(m_bodies.at(now), (std::string(dump) + "/away-body.brep").c_str());
            for (std::size_t i = 0; i < cutsAway.size(); ++i)
                BRepTools::Write(cutsAway[i], (std::string(dump) + "/away-" + std::to_string(i) + ".brep").c_str());
        }
        made = made && apply(cutsAway, Combine::Cut);
        {
            std::vector<TopoDS_Shape> joins;
            for (const auto &j : siteJoins)
                joins.insert(joins.end(), j.begin(), j.end());
            made = made && apply(joins, Combine::Join);
        }
        // The finished threads checked at a few points (thread::Probe): a groove's middle air, a tooth's metal, and
        // inside the bore / outside the turned shaft air. A Boolean can say "done" and have cut nothing: holes once
        // came out unthreaded, and a turn once cut nothing, leaving the grooves hidden in a smooth sleeve (2026-11-20).
        if (made && together) {
            std::size_t wrong = 0;
            if (!threadsIn(now, wrong, true)) {
                made = false;
                m_whyNot = std::string("the ") + (sites[wrong].s.internal ? "hole" : "shaft") +
                           "'s thread didn't come out (checked at points round it)";
                engineLog("thread: checked: %s\n", m_whyNot.c_str());
            }
        }
        if (made)
            break;
        if (now != body) {
            release(now);
            now = body;
        }
        }
        if (!made && now != body) {
            release(now);
            now = body;
        }
        m_accuracy = kAccuracy;
        if (!made) {
            why = m_whyNot.empty() ? "the thread couldn't be cut into the body" : m_whyNot;
            return 0;
        }
        if (now == body)
            now = keep(m_bodies.at(body));
        return now;
    }

    BodyId translate(BodyId body, double x, double y, double z) override {
        gp_Trsf move;
        move.SetTranslation(gp_Vec(x, y, z));
        return keep(BRepBuilderAPI_Transform(m_bodies.at(body), move, true).Shape());
    }

    BodyId importStep(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) override {
        try {
            stage("Reading the file");
            STEPControl_Reader reader;
            if (reader.ReadFile(path.c_str()) != IFSelect_RetDone) {
                why = "That isn't a STEP file OmaMake can read.";
                return 0;
            }
            stage("Building the solid");
            reader.TransferRoots();
            const TopoDS_Shape shape = reader.OneShape();
            if (shape.IsNull()) {
                why = "That STEP file holds no shapes.";
                return 0;
            }
            // Many programs write a hole as two half cylinders: one face and one rim is what a
            // person means by it. The surfaces themselves don't change.
            const TopoDS_Shape refined = refine::sameSurfaces(shape);
            if (!mergeable(refined.IsNull() ? shape : refined))
                return keep(refined.IsNull() ? shape : refined);     // OpenCascade's merge would crash on it
            const TopoDS_Shape unified = refine::unifyDrawable(refined.IsNull() ? shape : refined, Precision::Confusion(), Precision::Angular());
            return keep(unified.IsNull() ? (refined.IsNull() ? shape : refined) : unified);
        } catch (const Standard_Failure &failure) {
            why = failure.GetMessageString();
            return 0;
        }
    }

    static meshsolid::Style styleOf(MeshStyle style) {
        return style == MeshStyle::LowPoly ? meshsolid::Style::LowPoly
               : style == MeshStyle::LowRes ? meshsolid::Style::LowRes
                                            : meshsolid::Style::Detailed;
    }

    BodyId importMesh(const std::string &path, std::string &why, const std::function<void(const char *)> &stage) override {
        try {
            stage("Reading the file");
            const meshsolid::Mesh triangles = meshsolid::read(path, why);
            if (triangles.triangles.empty())
                return 0;
            const TopoDS_Shape shape = meshsolid::solid(triangles, stage);
            if (shape.IsNull()) {
                why = "That mesh couldn't be turned into a solid.";
                return 0;
            }
            const BodyId id = keep(shape);
            m_imported.emplace(id, std::make_shared<const meshsolid::Mesh>(triangles));
            return id;
        } catch (const Standard_Failure &failure) {
            why = failure.GetMessageString();
            return 0;
        }
    }

    BodyId fitSurfaces(BodyId body, double share, MeshStyle style, FitResult &result, std::string &why, const std::function<void(const char *)> &stage) override {
        try {
            stage("Reading the facets");
            // The file's own triangles if this body is as it came in: the solid's flats have been
            // joined, and meshing them again loses the corners that show where curves are.
            const auto imported = m_imported.find(body);
            const meshsolid::Mesh triangles = imported != m_imported.end() ? *imported->second : meshsolid::fromShape(m_bodies.at(body));
            return fitMesh(triangles, share, style, result, why, stage);
        } catch (const Standard_Failure &failure) {
            why = failure.GetMessageString();
            return 0;
        }
    }

    // A Fit thread record's own ends exactly on the plain solid's flats, in the record's own frame (2026-12-09: squared in
    // the grooves' frame, then written from the site's, and against Fit's own fill of the hole, a Varta cap's shoulder end
    // was 5.9e-8 mm off the part's shoulder; the Heavy engine's Booleans let that touch, Lite kept a skin across the hole).
    // Its axis first on the model's own when that near, as fitPlain puts it (4e-5 rad moves a 17.5 mm end 1.7e-8 mm).
    static void recordEndsOnFlats(const TopoDS_Shape &plain, FitThread &o) {
        double ax[3] = {o.along[0], o.along[1], o.along[2]};
        if (std::max({std::abs(ax[0]), std::abs(ax[1]), std::abs(ax[2])}) > 1 - 1e-9)
            for (double &v : ax)
                v = std::abs(v) > 0.5 ? (v > 0 ? 1 : -1) : 0;
        const gp_Dir d(ax[0], ax[1], ax[2]);
        o.along[0] = d.X(), o.along[1] = d.Y(), o.along[2] = d.Z();
        const double reach = std::max({o.wall, o.teeth, o.sinkRadius, o.clearRadius}) + 2 * std::abs(o.wall - o.teeth);
        for (int end = 0; end < 2; ++end) {
            const gp_Pnt a0(o.at[0], o.at[1], o.at[2]);
            const gp_Pnt here = end == 0 ? a0 : a0.Translated(gp_Vec(d) * o.length);
            double move = 0, best = 1e-3;
            bool found = false;
            for (TopExp_Explorer f(plain, TopAbs_FACE); f.More(); f.Next()) {
                BRepAdaptor_Surface plane(TopoDS::Face(f.Current()), false);
                if (plane.GetType() != GeomAbs_Plane)
                    continue;
                const gp_Pln pl = plane.Plane();
                const gp_Dir n = pl.Axis().Direction();
                if (std::abs(n.Dot(d)) < std::cos(2e-4) || pl.Distance(here) >= best)
                    continue;
                BRepExtrema_DistShapeShape near(f.Current(), BRepBuilderAPI_MakeVertex(here).Vertex());
                if (!near.IsDone() || near.Value() > reach)
                    continue;
                best = pl.Distance(here);
                move = -gp_Vec(pl.Location(), here).Dot(gp_Vec(n)) / gp_Vec(d).Dot(gp_Vec(n));
                found = true;
            }
            if (!found || move == 0)
                continue;
            if (end == 0) {
                const gp_Pnt moved = a0.Translated(gp_Vec(d) * move);
                o.at[0] = moved.X(), o.at[1] = moved.Y(), o.at[2] = moved.Z();
                o.length -= move;
            } else {
                o.length += move;
            }
            engineLog("engine: Fit's thread record's %s end put on the part's flat: moved %.2g mm\n", end == 0 ? "first" : "far", move);
        }
    }

    // Fit's threads cut again (owner, 2026-12-06): each plain wall Fit left where a thread was (meshsolid::FitRebuild)
    // found among the solid's faces and threaded by the Thread tool's own cut, its measured groove shape, pitch and
    // hand, a groove's middle through the measured anchor, its ends as the mesh had them (a chamfer, a head's bevel,
    // a fade where it stops short). Null and why: a wall not found, or the cut failed.
    // `later` (2026-12-08): only worked out, each thread's record filled (its measured groove too) and the plain shape
    // given back, for OmaMake to cut them with the Thread tool as a Timeline edit does, the same in both engines.
    TopoDS_Shape cutFitThreads(const TopoDS_Shape &shape, const meshsolid::FitReport &report, std::string &why,
                               std::vector<FitThread> *made = nullptr, bool later = false) {
        // Fit took each threaded shaft out (its foot closed flat) and filled each threaded hole; here each is built
        // again exact on the measured axis, threaded by the Thread tool on its own (a clean body: the cut into Fit's
        // own 0.03 mm loose faces ran out of memory), and joined on, or its air cut out, in one join each.
        const auto t0 = std::chrono::steady_clock::now();
        BodyId now = keep(shape);
        const auto solidCylinder = [](const gp_Pnt &from, const gp_Dir &way, double r, double length) {
            return BRepPrimAPI_MakeCylinder(gp_Ax2(from, way), r, length).Shape();
        };
        const auto fused = [](const TopoDS_Shape &x, const TopoDS_Shape &y, double fuzzy = 0) {
            BRepAlgoAPI_Fuse f;
            f.SetArguments([&] { TopTools_ListOfShape l; l.Append(x); return l; }());
            f.SetTools([&] { TopTools_ListOfShape l; l.Append(y); return l; }());
            if (fuzzy > 0)
                f.SetFuzzyValue(fuzzy);
            // On every core, boxes round each shape (as combine; 2026-12-08: the stop band took 9.6 s on one), with 3 GB
            // to spare: a test hole's 16.7-turn, 11-point thread's steps took 2.4 GB so.
            const bool wide = roomBeforeGuardMb() > 3000;
            f.SetRunParallel(wide);
            f.SetUseOBB(wide);
            // left destructive: a stop's band joined non-destructively left the Varta cap's piece in 2 solids, 854 mm3 of
            // 7708 (hammer test 2026-12-07); the cut below is not, so a failed cut can't loosen the piece's corners
            f.Build();
            if (!f.IsDone() || f.HasErrors())
                return TopoDS_Shape();
            ShapeUpgrade_UnifySameDomain u(f.Shape(), true, true, true);
            u.Build();
            return u.Shape();
        };
        const auto cutOut = [](const TopoDS_Shape &x, const TopoDS_Shape &y, double fuzzy = 0) {
            BRepAlgoAPI_Cut c;
            c.SetArguments([&] { TopTools_ListOfShape l; l.Append(x); return l; }());
            c.SetTools([&] { TopTools_ListOfShape l; l.Append(y); return l; }());
            if (fuzzy > 0)
                c.SetFuzzyValue(fuzzy);
            const bool wide = roomBeforeGuardMb() > 3000;   // as fused
            c.SetRunParallel(wide);
            c.SetUseOBB(wide);
            c.SetNonDestructive(true);   // its inputs' tolerances left as they are (a cut loosened the piece's corner to 4.87 mm)
            c.Build();
            if (!c.IsDone() || c.HasErrors())
                return TopoDS_Shape();
            ShapeUpgrade_UnifySameDomain u(c.Shape(), true, true, true);
            u.Build();
            return u.Shape();
        };
        const auto fail = [&](const std::string &what) {
            why = what;
            release(now);
            return TopoDS_Shape();
        };
        // The same thread measured twice (the M10 plate's shafts: pitch 1.4995 and 1.5003 mm, the mesh's own rounding)
        // is one thread: its sizes averaged, each still where its own grooves were.
        std::vector<meshsolid::FitRebuild> list = report.rebuild;
        const auto alike = [](const meshsolid::FitRebuild &x, const meshsolid::FitRebuild &y) {
            const double depth = std::abs(x.radius - x.root);
            if (x.internal != y.internal || x.left != y.left || x.starts != y.starts || x.profile.size() != y.profile.size()
                || std::abs(x.pitch - y.pitch) > 1e-3 * x.pitch || std::abs(x.radius - y.radius) > 0.01 * depth
                || std::abs(x.root - y.root) > 0.02 * depth)
                return false;
            for (std::size_t k = 0; k < x.profile.size(); ++k)
                if (std::hypot(x.profile[k][0] - y.profile[k][0], x.profile[k][1] - y.profile[k][1]) > 0.03 * depth)
                    return false;
            return true;
        };
        std::vector<int> group(list.size(), -1);
        for (std::size_t i = 0; i < list.size(); ++i) {
            if (group[i] >= 0)
                continue;
            group[i] = int(i);
            std::vector<std::size_t> same{i};
            for (std::size_t j = i + 1; j < list.size(); ++j)
                if (group[j] < 0 && alike(report.rebuild[i], report.rebuild[j]))
                    group[j] = int(i), same.push_back(j);
            if (same.size() < 2)
                continue;
            meshsolid::FitRebuild mean = report.rebuild[i];
            const double n = double(same.size());
            mean.pitch = mean.radius = mean.root = 0;
            for (auto &q : mean.profile)
                q = {0, 0};
            for (const std::size_t j : same) {
                const auto &o = report.rebuild[j];
                mean.pitch += o.pitch / n, mean.radius += o.radius / n, mean.root += o.root / n;
                for (std::size_t k = 0; k < o.profile.size(); ++k)
                    mean.profile[k][0] += o.profile[k][0] / n, mean.profile[k][1] += o.profile[k][1] / n;
            }
            for (const std::size_t j : same) {
                list[j].pitch = mean.pitch, list[j].radius = mean.radius, list[j].root = mean.root, list[j].profile = mean.profile;
            }
            engineLog("engine: Fit's threads: %zu alike, made one: pitch %.5f, radius %.4f, root %.4f\n", same.size(), mean.pitch,
                      mean.radius, mean.root);
        }
        // One built, the rest copies of it: moved onto their own axis and turned so their grooves run where theirs were.
        struct Built { std::size_t index; TopoDS_Shape piece; gp_Pnt foot; gp_Dir up; double length; ThreadCut cut; };
        std::vector<Built> built;
        for (std::size_t ri = 0; ri < list.size(); ++ri) {
            meshsolid::FitRebuild &r = list[ri];   // its ends set on their flats below
            gp_Pnt at(r.at[0], r.at[1], r.at[2]);
            bool squaredLow = false;
            gp_Dir along(r.along[0], r.along[1], r.along[2]);
            // Square to the flat it stands on or opens through (hammer test 2026-12-07; the owner's rule: a face meant to
            // meet another exactly must be that surface): the axis comes from the grooves, the flat from its own
            // triangles, and the two came out 3e-5 rad apart on the hub's radial M8. The Thread tool's turn then ended on
            // a plane a hair off the flat's, and changing that thread was refused for corners 0.009-0.055 mm loose. A flat
            // within 0.0002 rad of square, the thread's end on it (within 0.001 mm): the axis made its normal (0.0024 mm
            // at most over 12 mm).
            for (int end = 0; end < 2; ++end) {
                const gp_Pnt tip = at.Translated(gp_Vec(along) * (end == 0 ? r.low : r.high));
                double best = 2e-4;
                gp_Dir square = along;
                gp_Pln flat;
                for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
                    BRepAdaptor_Surface plane(TopoDS::Face(f.Current()), false);
                    if (plane.GetType() != GeomAbs_Plane)
                        continue;
                    const gp_Pln pl = plane.Plane();
                    gp_Dir n = pl.Axis().Direction();
                    if (n.Dot(along) < 0)
                        n.Reverse();
                    const double off = n.Angle(along);
                    if (off < best && pl.Distance(tip) < 1e-3) {
                        BRepExtrema_DistShapeShape near(f.Current(), BRepBuilderAPI_MakeVertex(tip).Vertex());
                        // the flat itself reaches the thread's end (past a mouth's countersink or relief: 2026-12-08, a Varta
                        // cap's mouth was left 6e-8 mm under its flat, which Lite then split from it)
                        double reach = std::max(r.radius, r.endRadius[end]);
                        for (const auto &q : r.trim[end])
                            reach = std::max(reach, q[1]);
                        if (near.IsDone() && near.Value() < reach + 2 * std::abs(r.radius - r.root))
                            best = off, square = n, flat = pl;
                    }
                }
                if (best < 2e-4) {
                    // ... and its end ON the flat, not beside it (2026-12-08, the tilted M10 plate: the second shaft's foot
                    // stood 1.9e-8 mm off the plate's top, and Lite, built from it, read the ring round it as a flat of
                    // its own).
                    if (end == 1 && squaredLow) {
                        // The low end on its own flat already (2026-12-08): this end moved along the axis onto its flat
                        // alone, the length changed, the axis as the low end's flat set it.
                        const gp_Pnt tipHere = at.Translated(gp_Vec(along) * r.high);
                        const double move = -gp_Vec(flat.Location(), tipHere).Dot(gp_Vec(square)) / gp_Vec(along).Dot(gp_Vec(square));
                        if (std::abs(move) > 1e-12)
                            engineLog("engine: Fit's thread squared to the flat at its high end too: end moved %.2g mm onto it\n", move);
                        r.high += move;
                        break;
                    }
                    const gp_Pnt tipNow = at.Translated(gp_Vec(square) * (end == 0 ? r.low : r.high));   // turned about `at`
                    const double off = gp_Vec(flat.Location(), tipNow).Dot(gp_Vec(square));
                    if (!square.IsEqual(along, 1e-12) || std::abs(off) > 1e-12)
                        engineLog("engine: Fit's thread squared to the flat at its %s end: axis turned %.2g rad, end moved %.2g mm onto it\n",
                                  end == 0 ? "low" : "high", along.Angle(square), off);
                    along = square;
                    at.Translate(gp_Vec(square) * -off);
                    if (end == 0) {
                        squaredLow = true;
                        continue;   // and the high end onto its own
                    }
                    break;
                }
            }
            const double R = r.radius, depth = std::abs(r.radius - r.root), lead = r.pitch * r.starts;
            const auto pointAt = [&](double h) { return at.Translated(gp_Vec(along) * h); };
            // A hole's teeth as a shaft's grooves (its air's): between one groove's falling flank and the next's rising
            // flank, down to the bore (R), the flanks carried on straight past the rod (no corner on its face), y
            // measured from the middle between the two grooves (half a pitch on from the anchor's groove).
            double airRadius = 0;
            std::vector<std::array<double, 2>> teeth;
            if (r.internal && r.profile.size() >= 4) {
                const std::vector<std::array<double, 2>> floor(r.profile.begin() + 1, r.profile.end() - 1);
                for (const auto &q : floor)
                    airRadius = std::max(airRadius, q[0]);
                std::size_t first = floor.size(), last = 0;
                for (std::size_t k = 0; k < floor.size(); ++k)
                    if (floor[k][0] >= airRadius - 0.02 * depth)
                        first = std::min(first, k), last = std::max(last, k);
                const double past = airRadius + 0.05 * r.pitch, far = airRadius + 0.5 * r.pitch;
                const auto along2 = [](const std::array<double, 2> &a, const std::array<double, 2> &b, double x) {
                    return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
                };
                if (first > 0 && last + 1 < floor.size()) {
                    std::vector<std::array<double, 2>> fall{{far, 0}, {past, along2(floor[last], floor[last + 1], past)}};
                    fall[0][1] = fall[1][1];
                    for (std::size_t k = last + 1; k < floor.size(); ++k) {
                        if (floor[k][0] <= R) {
                            fall.push_back({R, along2(floor[k - 1], floor[k], R)});
                            break;
                        }
                        fall.push_back(floor[k]);
                    }
                    std::vector<std::array<double, 2>> rise{{far, 0}, {past, along2(floor[first], floor[first - 1], past) + r.pitch}};
                    rise[0][1] = rise[1][1];
                    for (std::size_t k = first; k-- > 0;) {
                        if (floor[k][0] <= R) {
                            rise.push_back({R, along2(floor[k + 1], floor[k], R) + r.pitch});
                            break;
                        }
                        rise.push_back({floor[k][0], floor[k][1] + r.pitch});
                    }
                    if (fall.back()[0] == R && rise.back()[0] == R && fall.back()[1] < rise.back()[1]) {
                        teeth = fall;
                        teeth.insert(teeth.end(), rise.rbegin(), rise.rend());
                        const double mid = 0.5 * r.pitch;
                        for (auto &q : teeth)
                            q[1] -= mid;
                    }
                }
                if (teeth.empty())
                    return fail("a hole's thread couldn't be turned into its air's");
                std::string shape;
                for (const auto &q : teeth)
                    shape += "(" + std::to_string(q[0]).substr(0, 7) + ", " + std::to_string(q[1]).substr(0, 7) + ") ";
                engineLog("engine: Fit's hole thread as its air's grooves: rod %.9f, %s\n", airRadius, shape.c_str());
            }
            TopoDS_Shape body, head;
            gp_Dir up = along;
            gp_Pnt foot;
            double rHead = 0;
            // The piece and its finishing as plain solids (FitThreadBuild, engine.h): built here from them, or handed to
            // the Lite engine to build the same.
            // Two holes trimmed alike at their ends (measured from each end; a copy carries the one copied's).
            const auto sameTrim = [](const meshsolid::FitRebuild &x, const meshsolid::FitRebuild &y) {
                for (int k = 0; k < 2; ++k) {
                    if (x.trim[k].size() != y.trim[k].size())
                        return false;
                    const double ex = k == 0 ? x.low : x.high, ey = k == 0 ? y.low : y.high;
                    for (std::size_t i = 0; i < x.trim[k].size(); ++i)
                        if (std::abs((x.trim[k][i][0] - ex) - (y.trim[k][i][0] - ey)) > 1e-3 || std::abs(x.trim[k][i][1] - y.trim[k][i][1]) > 1e-3)
                            return false;
                }
                return true;
            };
            const auto solid = [](const gp_Pnt &p, const gp_Dir &d, double r0, double height, double r1 = -1) {
                FitSolid f;
                f.at[0] = p.X(), f.at[1] = p.Y(), f.at[2] = p.Z();
                f.dir[0] = d.X(), f.dir[1] = d.Y(), f.dir[2] = d.Z();
                f.cone = r1 >= 0, f.r0 = r0, f.r1 = r1 >= 0 ? r1 : r0, f.height = height;
                return f;
            };
            const auto shapeOf = [](const FitSolid &f) -> TopoDS_Shape {
                if (f.lead > 0) {
                    std::string whyBand;
                    const TopoDS_Shape band = thread::helixBand(f, whyBand);
                    if (band.IsNull())
                        engineLog("engine: Fit's thread end couldn't be built: %s\n", whyBand.c_str());
                    return band;
                }
                const gp_Ax2 ax(gp_Pnt(f.at[0], f.at[1], f.at[2]), gp_Dir(f.dir[0], f.dir[1], f.dir[2]));
                return f.cone ? BRepPrimAPI_MakeCone(ax, f.r0, f.r1, f.height).Shape() : BRepPrimAPI_MakeCylinder(ax, f.r0, f.height).Shape();
            };
            std::vector<FitSolid> base;
            std::vector<FitStep> steps;
            const auto step = [&](bool add, const FitSolid &a) { FitStep t; t.add = add, t.solid = a; steps.push_back(t); };
            const auto ring = [&](const FitSolid &a, const FitSolid &less) {
                FitStep t;
                t.solid = a, t.less = true, t.minus = less;
                steps.push_back(t);
            };
            if (!r.internal) {
                // The shaft, standing on a disc (a head, so its foot end reads closed and the bevel goes on); the disc off again after.
                foot = pointAt(r.footLow ? r.low : r.high);
                up = r.footLow ? along : along.Reversed();
                rHead = R + std::max(r.joinSize[0], r.joinSize[1]) + 2 * depth + 1;
                base = {solid(foot, up, R, r.high - r.low), solid(foot.Translated(gp_Vec(up) * -1.0), up, rHead, 1.0)};
                body = fused(shapeOf(base[0]), shapeOf(base[1]));
            } else {
                // The hole's air, threaded as a shaft (the Thread tool's own cut of a hole: 16.5 s for the M10 plate's,
                // past its 61 s limit for the speaker mount's 5/8-27): a rod out to the hole's root, a millimetre past
                // each mouth, its grooves the hole's teeth.
                rHead = airRadius;
                foot = pointAt(r.low - 1);
                base = {solid(foot, along, airRadius, r.high - r.low + 2)};
                body = shapeOf(base[0]);
            }
            if (body.IsNull())
                return fail("a thread's shaft or hole couldn't be built");
            const double length = r.internal ? r.high - r.low + 2 : r.high - r.low;
            TopoDS_Shape copied;
            ThreadCut copiedCut;
            for (const Built &b : built) {
                const meshsolid::FitRebuild &o = list[b.index];
                if (group[b.index] != group[ri] || !b.up.IsParallel(up, 1e-6) || std::abs(b.length - length) > 1e-3
                    || o.blind != r.blind || o.floorLow != r.floorLow
                    || std::abs(o.neckRadius[0] - r.neckRadius[0]) > 1e-3 || std::abs(o.neckRadius[1] - r.neckRadius[1]) > 1e-3
                    || std::abs(o.neckWidth[0] - r.neckWidth[0]) > 1e-3 || std::abs(o.neckWidth[1] - r.neckWidth[1]) > 1e-3
                    || std::abs(o.endRadius[0] - r.endRadius[0]) > 1e-3 || std::abs(o.endRadius[1] - r.endRadius[1]) > 1e-3
                    || std::abs(o.joinSize[0] - r.joinSize[0]) > 1e-3 || std::abs(o.joinSize[1] - r.joinSize[1]) > 1e-3
                    || std::abs((o.deepHigh - o.deepLow) - (r.deepHigh - r.deepLow)) > 0.25 * lead
                    || !sameTrim(o, r) || o.shoulder[0] != r.shoulder[0] || o.shoulder[1] != r.shoulder[1]
                    || std::abs((o.teethLow - o.low) - (r.teethLow - r.low)) > 0.25 * lead
                    || std::abs((o.teethHigh - o.high) - (r.teethHigh - r.high)) > 0.25 * lead
                    || o.stopKind[0] || o.stopKind[1] || r.stopKind[0] || r.stopKind[1]) {   // stops: each its own angle
                    engineLog("engine: Fit's thread not a copy of the one at (%.4f, %.4f, %.4f): group %d/%d, axis %.2e rad apart, length %.4f/%.4f, "
                              "ends %.4f/%.4f %.4f/%.4f, bevels %.4f/%.4f %.4f/%.4f, full depth %.4f/%.4f long\n", b.foot.X(), b.foot.Y(), b.foot.Z(),
                              group[b.index], group[ri], b.up.Angle(up), b.length, length, o.endRadius[0], r.endRadius[0], o.endRadius[1],
                              r.endRadius[1], o.joinSize[0], r.joinSize[0], o.joinSize[1], r.joinSize[1], o.deepHigh - o.deepLow, r.deepHigh - r.deepLow);
                    continue;
                }
                // Moved foot to foot; then turned about its own axis: a turn of the helix is the helix moved along, so
                // the turn that carries the copied groove's middle through this one's anchor.
                const gp_Vec move(b.foot, foot);
                const gp_Pnt mine(r.anchor[0], r.anchor[1], r.anchor[2]);
                const gp_Pnt theirs = gp_Pnt(o.anchor[0], o.anchor[1], o.anchor[2]).Translated(move);
                const gp_Dir x = gp_Ax3(foot, up).XDirection(), y = gp_Ax3(foot, up).YDirection();
                const auto angleOf = [&](const gp_Pnt &p) { const gp_Vec v(foot, p); return std::atan2(v.Dot(gp_Vec(y)), v.Dot(gp_Vec(x))); };
                const auto heightOf = [&](const gp_Pnt &p) { return gp_Vec(foot, p).Dot(gp_Vec(up)); };
                // The hand as seen looking along `up`: a right-hand helix climbs `up` turning anticlockwise about it.
                const double hand = r.left ? -1 : 1;
                const double at0 = heightOf(theirs) + hand * lead * std::remainder(angleOf(mine) - angleOf(theirs), 2 * M_PI) / (2 * M_PI);
                double rise = std::remainder(heightOf(mine) - at0, r.pitch);
                // Turned by `turn`, the copy's groove meets this angle `hand lead turn / 2 pi` lower: down by -rise.
                const double turn = -2 * M_PI * rise / (hand * lead);
                gp_Trsf shift, spin;
                shift.SetTranslation(move);
                spin.SetRotation(gp_Ax1(foot, up), turn);
                copied = BRepBuilderAPI_Transform(b.piece, spin * shift, true).Shape();
                copiedCut = b.cut;
                engineLog("engine: Fit's thread copied from the one at (%.4f, %.4f, %.4f), turned %.6f rad\n", b.foot.X(), b.foot.Y(),
                          b.foot.Z(), turn);
                break;
            }
            gp_Dir siteWay = along;   // the site's axis as read below (a cut's y runs along it)
            // What it's built with, for the Thread tool to open it with (a copy: the one copied's cut).
            const auto record = [&](const ThreadCut &c, double siteLength) {
                if (!made)
                    return;
                if (made->size() < list.size())
                    made->resize(list.size());
                FitThread &o = (*made)[ri];
                o.rebuilt = true;
                o.lead = c.pitch * c.starts, o.left = c.leftHand;   // as cut (alike threads: their mean)
                o.wall = R, o.teeth = r.internal ? airRadius : r.root;
                o.length = r.high - r.low;
                double tipH = r.low;
                gp_Dir in = along;
                if (!r.internal) {
                    // From the free end in to the foot, as the Thread tool reads a shaft.
                    tipH = r.footLow ? r.high : r.low;
                    in = r.footLow ? along.Reversed() : along;
                    o.from = c.from, o.to = c.to >= siteLength - 1e-6 ? 0 : c.to;
                    o.chamfer = c.chamfer, o.chamferSize = c.chamfer ? c.chamferSize : 0;
                    o.headJoin = c.headJoin, o.joinSize = c.joinSize, o.runoutDepth = c.runoutDepth, o.runoutWidth = c.runoutWidth;
                } else {
                    // From its mouth: never a floor's or a shoulder's end (2026-12-08, a Varta cap: read from its shoulder,
                    // its mouth's chamfer and relief bore were lost, 2 % too full); of two open ends, the one with a
                    // countersink or its teeth cut back, else the low one.
                    const auto closed = [&](int e) { return (r.blind && (r.floorLow ? 0 : 1) == e) || r.shoulder[e]; };
                    const auto shaped = [&](int e) { return r.sinkSlope[e] > 0 || !r.trim[e].empty(); };
                    int k = closed(0) && !closed(1) ? 1 : 0;
                    if (!closed(0) && !closed(1) && !shaped(0) && shaped(1))
                        k = 1;
                    tipH = k == 0 ? r.low : r.high;
                    in = k == 0 ? along : along.Reversed();
                    o.blind = r.blind;
                    o.shoulder = r.shoulder[1 - k];
                    if (r.sinkSlope[k] > 0 && r.endRadius[k] > R)
                        o.sinkRadius = r.endRadius[k], o.sinkSlope = r.sinkSlope[k];
                    // The mouth's outline where its teeth are cut away (trim, from the mouth in), as the Thread tool's
                    // own: a cone narrowing in (its countersink), a plain bore wider than the hole (its clearance bore),
                    // the thread from where the outline comes down to the hole.
                    const double mouthH = k == 0 ? r.low : r.high, tol = 0.02 * depth;
                    std::vector<std::array<double, 2>> trim;   // (depth from the mouth, radius)
                    for (const auto &q : r.trim[k])
                        trim.push_back({std::abs(q[0] - mouthH), q[1]});
                    std::sort(trim.begin(), trim.end());
                    double mouthFrom = 0;
                    if (trim.size() >= 2) {
                        std::size_t j = 0;
                        while (j + 1 < trim.size() && trim[j + 1][1] < trim[j][1] - tol && trim[j + 1][1] > R + tol)
                            ++j;
                        std::size_t m = j;
                        while (m + 1 < trim.size() && std::abs(trim[m + 1][1] - trim[j][1]) <= tol)
                            ++m;
                        const bool cone = j > 0, bore = m > j && trim[m][0] - trim[j][0] > tol;
                        if (cone && o.sinkRadius <= 0)
                            o.sinkRadius = trim[0][1], o.sinkSlope = (trim[j][0] - trim[0][0]) / (trim[0][1] - trim[j][1]);
                        // Its tooth stopping part way round at the mouth (owner, 2026-12-09, capflexium): the bore past the
                        // countersink is that tooth's groove, not a clearance bore; the thread from the countersink's
                        // end, its tooth ended where the mesh's was (its stop), never cut off by a flat ledge.
                        const bool toothStops = r.starts == 1 && r.stopKind[k] == 2;
                        if (bore && !toothStops)
                            o.clearRadius = trim[j][1];
                        mouthFrom = toothStops ? (cone ? trim[j][0] : 0.0) : m + 1 < trim.size() ? trim[m + 1][0] : trim[m][0];
                        if (toothStops)
                            engineLog("engine: Fit's hole tooth stops at its mouth: no clearance bore, thread from the countersink's end\n");
                        engineLog("engine: Fit's hole mouth as the Thread tool's: countersink %.4f (rise %.4f), clearance bore %.4f, thread from %.4f\n",
                                  o.sinkRadius, o.sinkSlope, o.clearRadius, mouthFrom);
                    }
                    // Its teeth from and to (from the mouth): where they start or stop inside the wall, else its ends. At a
                    // closed far end (a floor, a shoulder) the Thread tool's own end, a quarter pitch short (2026-12-08:
                    // cut right up to a Varta cap's shoulder, its plane and the plain wall's met there and Lite couldn't
                    // take the thread off again to change it).
                    const double full = r.high - r.low;
                    double tA = std::abs(r.teethLow - mouthH), tB = std::abs(r.teethHigh - mouthH);
                    if (!(std::isfinite(r.teethLow) && r.teethHigh > r.teethLow))
                        tA = 0, tB = full;
                    if (tA > tB)
                        std::swap(tA, tB);
                    o.from = r.starts == 1 && r.stopKind[k] == 2 ? mouthFrom : std::max(mouthFrom, tA > 0.25 * lead ? tA : 0.0);
                    o.to = full - tB > 0.25 * lead ? tB : 0;
                }
                const gp_Pnt tip = pointAt(tipH);
                o.at[0] = tip.X(), o.at[1] = tip.Y(), o.at[2] = tip.Z();
                o.along[0] = in.X(), o.along[1] = in.Y(), o.along[2] = in.Z();
                // The groove as measured, y along `in`: a shaft's as cut (its floor levelled; the cut's y runs along
                // the site's axis), a hole's its own (not its air's teeth: cut into the bore, as the Thread tool cuts one).
                std::vector<Point2> groove;
                double way = 1;
                if (r.internal) {
                    // Its floor level at the deepest, as a shaft's (points within 1 % of the depth of it: on it), and a
                    // relief bore that wide made exactly it (same surface, 2026-12-08: 1e-7 mm apart on a Varta cap, the
                    // Heavy engine's cut came out loose and was tried three times round).
                    double top = 0;
                    for (const auto &q : r.profile)
                        top = std::max(top, q[0]);
                    for (const auto &q : r.profile)
                        groove.push_back({top - q[0] < 0.01 * depth ? top : q[0], q[1]});
                    if (o.clearRadius > 0 && std::abs(o.clearRadius - top) < 0.02 * depth)
                        o.clearRadius = top;
                    way = along.Dot(in);
                } else {
                    groove = c.profile;
                    way = siteWay.Dot(in);
                }
                // A corner of the groove's outline just past the wall it's cut into (within 5 % of the depth: the tooth's
                // crest read off the mesh's facets as rounded, 2026-12-09: a Varta cap's 0.013 mm, Heavy kept two strips
                // that thin, Lite's drawing couldn't hold them): its flank carried straight on through the wall, as the
                // Thread tool's own grooves are, the corner moved along it to 5 % of the depth inside the air.
                {
                    const double side = r.internal ? 1 : -1;   // the groove's side of the wall: out of a hole, into a shaft
                    const std::size_t n = groove.size();
                    std::vector<Point2> was = groove;
                    for (std::size_t i = 0; i < n && n >= 3; ++i) {
                        const Point2 v = was[i], a = was[(i + n - 1) % n], b = was[(i + 1) % n];
                        const double into = side * (v.x - R);                   // how far into the groove side it lies
                        if (std::abs(into) >= 0.05 * depth)
                            continue;
                        // Its flank: the neighbour well into the groove; the other on the air side.
                        const Point2 g = side * (a.x - R) > 0.05 * depth ? a : b, air = side * (a.x - R) > 0.05 * depth ? b : a;
                        if (!(side * (g.x - R) > 0.05 * depth) || !(side * (air.x - R) < 0) || std::abs(g.x - v.x) < 1e-9)
                            continue;
                        const double rTo = R - side * 0.05 * depth;
                        const double t = (rTo - g.x) / (v.x - g.x);
                        groove[i] = {rTo, g.y + t * (v.y - g.y)};
                        engineLog("engine: Fit's thread groove's corner at %.4f carried along its flank through the wall %.4f\n", v.x, R);
                    }
                }
                for (auto &q : groove)
                    q.y *= way;
                if (way < 0)
                    std::reverse(groove.begin(), groove.end());
                o.profile = groove;
                o.anchor[0] = r.anchor[0], o.anchor[1] = r.anchor[1], o.anchor[2] = r.anchor[2];
                if (!r.internal)   // the site runs from the free end (at) to the foot
                    o.reachEnd[0] = c.reachEnd[0], o.reachEnd[1] = c.reachEnd[1];
                else   // from the mouth (at) in: a closed end only ever the far one (its floor, 2026-12-09)
                    o.reachEnd[0] = false, o.reachEnd[1] = c.reachEnd[0] || c.reachEnd[1];
            };
            if (!copied.IsNull()) {
                record(copiedCut, length);
                const BodyId id = keep(copied);
                const BodyId next = combine(now, {id}, r.internal ? Combine::Cut : Combine::Join, 0);
                release(id);
                if (!next)
                    return fail(std::string("the thread couldn't be ") + (r.internal ? "cut into the part" : "joined to the part"));
                release(now);
                now = next;
                continue;
            }
            int face = -1;
            TopTools_IndexedMapOfShape faces;
            TopExp::MapShapes(body, TopAbs_FACE, faces);
            for (int i = 1; i <= faces.Extent() && face < 0; ++i) {
                BRepAdaptor_Surface surface(TopoDS::Face(faces(i)), false);
                if (surface.GetType() == GeomAbs_Cylinder && std::abs(surface.Cylinder().Radius() - (r.internal ? airRadius : R)) < 1e-9)
                    face = i - 1;
            }
            ThreadSite s;
            if (face < 0 || !thread::site(body, TopoDS::Face(faces(face + 1)), false, s, why))
                return fail("a thread's wall couldn't be read: " + why);
            const gp_Pnt start(s.axisPoint[0], s.axisPoint[1], s.axisPoint[2]);
            const gp_Vec dir(s.axisDir[0], s.axisDir[1], s.axisDir[2]);
            siteWay = gp_Dir(dir);
            const double sign = dir.Dot(gp_Vec(along)) > 0 ? 1 : -1;
            const auto siteH = [&](double h) { return gp_Vec(start, pointAt(h)).Dot(dir); };
            ThreadCut c;
            c.face = face;
            c.radiusTo = r.internal ? airRadius : R;
            for (const auto &q : r.internal ? teeth : r.profile)
                c.profile.push_back({q[0], q[1] * sign});
            if (sign < 0)
                std::reverse(c.profile.begin(), c.profile.end());
            if (!r.internal && !c.profile.empty()) {
                // A shaft's groove floor flat, as the Thread tool's own (hammer test 2026-12-07): measured, the 3/4-10's
                // read 7.9092 at one side and 7.9137 at the other; a chamfer ending on the root (thread::shaftEnds snaps it
                // there) then grazed the sloped floor and left its corner 0.017 mm loose, and every thread was refused.
                // Points within 1 % of the depth of the deepest: on it.
                double lo = 1e18, hi = 0;
                for (const auto &q : c.profile)
                    lo = std::min(lo, q.x), hi = std::max(hi, q.x);
                const double hair = 0.01 * (std::min(hi, R) - lo);
                for (auto &q : c.profile)
                    if (q.x - lo < hair && q.x != lo) {
                        engineLog("engine: Fit's thread groove floor levelled: %.4f to %.4f\n", q.x, lo);
                        q.x = lo;
                    }
            }
            c.pitch = r.pitch, c.starts = r.starts, c.leftHand = r.left;
            c.anchored = true;
            for (int k = 0; k < 3; ++k)
                c.anchor[k] = r.anchor[std::size_t(k)] + (r.internal ? 0.5 * r.pitch * r.along[std::size_t(k)] : 0);
            c.ends = !r.internal;
            double from = 0, to = s.length;
            if (!r.internal) {
                // The site starts at the shaft's free end (open) and runs to its foot.
                const int tip = r.footLow ? 1 : 0, base = 1 - tip;
                if (r.endRadius[tip] > 0 && r.endRadius[tip] < R - 0.1 * depth) {
                    c.chamfer = true;
                    c.chamferSize = R - r.endRadius[tip];
                }
                double deepA = siteH(r.deepLow), deepB = siteH(r.deepHigh);
                if (deepA > deepB)
                    std::swap(deepA, deepB);
                double grooveRoot = R;
                for (const auto &q : r.profile)
                    grooveRoot = std::min(grooveRoot, q[0]);
                // Stopping inside the wall, square (the groove runs full depth to its very end, no fade): the Thread
                // tool's From and To there, so they're there to change when the thread is clicked.
                double gA = siteH(r.grooveLow), gB = siteH(r.grooveHigh);
                if (gA > gB)
                    std::swap(gA, gB);
                const bool squareA = r.neckWidth[tip] <= 0 && gA > 0.5 * lead && std::abs(deepA - gA) < 0.25 * lead;
                const bool squareB = r.neckWidth[base] <= 0 && s.length - gB > 0.5 * lead && std::abs(gB - deepB) < 0.25 * lead;
                if (squareA)
                    from = gA, c.chamfer = false;
                if (squareB)
                    to = gB;
                if (squareA || squareB)
                    engineLog("engine: Fit's thread stops inside its wall: from %.4f to %.4f of %.4f\n", from, to, s.length);
                if (squareB) {
                } else if (r.neckWidth[base] > 0) {
                    // A run-out neck at the foot (owner, 2026-12-06): the Thread tool's own run-out, so it's there to
                    // change when the thread is clicked.
                    c.headJoin = 2;
                    c.runoutDepth = grooveRoot - r.neckRadius[base];
                    c.runoutWidth = r.neckWidth[base];
                } else if (r.joinSize[base] > 0.05 * depth) {
                    c.headJoin = 1;
                    c.joinSize = r.joinSize[base];
                } else if (s.length - deepB > lead)
                    to = s.length - (s.length - deepB - lead);   // stops short: faded over its last turn, full depth a turn on
                else if (!s.openEnd && s.length - gB < 0.1 * lead && s.length - deepB < 0.25 * lead) {
                    // Grooves full depth right into the foot (2026-12-07, a Thingiverse spool screw's shank, 0.05 mm
                    // wider than its thread): cut to it, not stopped a quarter pitch short (0.4 mm of plain rod, 8.7 mm3).
                    c.reachEnd[1] = true;
                    engineLog("engine: Fit's thread grooves run into its foot: %.4f short of %.4f\n", s.length - gB, s.length);
                }
            }
            if (r.internal && std::isfinite(r.teethLow) && r.teethHigh > r.teethLow) {
                // A hole's teeth starting or stopping inside the wall (2026-12-07, a Thingiverse tripod knob: its 2.4 turns
                // fade in and out a millimetre short of each end, a plain bore at the root past them; built to the ends,
                // it came out 0.74 % too full): the air's grooves (the teeth) from and to there, the rod past them
                // whole (the bore at the root). Only when clear of the end by a quarter lead: else to the end as before.
                // An end trimmed back as measured (its teeth cut away by the mouth's taper, a Thingiverse Flexium cap)
                // stops there already: left to the trim (stopped here too, the thread came out "modified" and wouldn't
                // open in the Thread tool).
                double tA = siteH(r.teethLow), tB = siteH(r.teethHigh);
                bool keepA = r.trim[0].empty(), keepB = r.trim[1].empty();
                if (tA > tB)
                    std::swap(tA, tB), std::swap(keepA, keepB);
                const double endA = std::min(siteH(r.low), siteH(r.high)), endB = std::max(siteH(r.low), siteH(r.high));
                if (keepA && tA > endA + 0.25 * lead)
                    from = tA;
                if (keepB && tB < endB - 0.25 * lead)
                    to = tB;
                if (from > 0 || to < s.length)
                    engineLog("engine: Fit's hole teeth stop inside its wall: from %.4f to %.4f of %.4f (wall %.4f to %.4f)\n", from, to, s.length,
                              endA, endB);
            }
            c.from = from, c.to = to;
            // A blind hole's grooves running full depth into its floor, cut off by it as the mesh's are (meshsolid's
            // grooveTrimmed; owner, 2026-12-09: the thread ending round the hole where the mesh's did): cut right up to
            // the floor, not the Thread tool's quarter pitch short.
            if (r.internal && r.blind) {
                const int k = r.floorLow ? 0 : 1, e = (k == 1) == (sign > 0) ? 1 : 0;
                if (r.grooveTrimmed[k] && (e == 0 ? from < 1e-7 : to > s.length - 1e-7)) {
                    c.reachEnd[e] = true;
                    engineLog("engine: Fit's hole grooves run into its floor (its %s)\n", e == 0 ? "start" : "end");
                }
            }
            // Where its tooth or groove stops (meshsolid's stopAt): the point on the site's axis level with that tooth's or
            // groove's middle there, the way out to it, and how far round from the anchor's groove (radians).
            const auto stopPlace = [&](int k) {
                const bool tooth = r.stopKind[k] == 2;
                // round from the anchor's groove (its middle at height wMid, angle 0) to the stop's middle
                const gp_Pnt anchor(r.anchor[0], r.anchor[1], r.anchor[2]);
                const double wMid = gp_Vec(at, anchor).Dot(gp_Vec(along));
                const gp_Vec rad = gp_Vec(at, anchor) - gp_Vec(along) * wMid;
                const gp_Dir xd(rad), yd(gp_Vec(along).Crossed(gp_Vec(xd)));
                const double hand = r.left ? -1 : 1;
                const double th = hand * 2 * M_PI * (r.stopAt[k] - wMid - (tooth ? 0.5 * r.pitch : 0)) / r.pitch;
                // On the site's own axis, exactly (Lite takes a band's round side and the rod's as one face only when
                // their axes agree to a billionth of the part's size): its point and way, the way turned to `along`.
                const gp_Vec way = dir * sign;
                const gp_Pnt base = start.Translated(dir * siteH(r.stopAt[k]));
                gp_Vec outV = gp_Vec(xd) * std::cos(th) + gp_Vec(yd) * std::sin(th);
                outV = (outV - way * outV.Dot(way)).Normalized();
                return std::make_tuple(base, outV, th);
            };
            record(c, s.length);
            // Its tooth's stops for the Thread tool's own cut (owner, 2026-12-09: the full profile starting and ending
            // round the hole where the mesh's did), single start as meshsolid reads them.
            if (made && ri < made->size() && r.starts == 1) {
                FitThread &o = (*made)[ri];
                o.toothStops = 0;
                for (int k = 0; k < 2; ++k)
                    if (r.stopKind[k] == 2 && o.toothStops < 2) {
                        const auto [base, outV, th] = stopPlace(k);
                        (void)th;
                        for (int j = 0; j < 3; ++j)
                            o.stopAxis[o.toothStops][j] = base.Coord(j + 1), o.stopOut[o.toothStops][j] = outV.Coord(j + 1);
                        o.stopFade[o.toothStops] = 2 * M_PI * r.stopFade[k] / r.pitch;   // single start: a lead a turn
                        engineLog("engine: Fit's thread tooth stops at (%.6f %.6f %.6f), out (%.6f %.6f %.6f)\n", base.X(), base.Y(), base.Z(),
                                  outV.X(), outV.Y(), outV.Z());
                        ++o.toothStops;
                    }
            }
            if (later) {
                engineLog("engine: Fit's thread worked out for the Thread tool: %s, radius %.4f, pitch %.5f, %.4f long, from %.4f to %.4f, "
                          "groove %zu points\n", r.internal ? "hole" : "shaft", R, c.pitch, s.length, c.from, c.to, r.profile.size());
                continue;
            }
            engineLog("engine: Fit's thread built again: %s, radius %.4f, pitch %.5f %s, %.4f long, to %.4f, chamfer %s %.4f, bevel %d %.4f, "
                      "open %d/%d, groove %zu points, run-out %.4f deep %.4f long\n", r.internal ? "hole" : "shaft", R, c.pitch, c.leftHand ? "left" : "right",
                      s.length, c.to, c.chamfer ? "yes" : "no", c.chamferSize, c.headJoin, c.joinSize, int(s.openStart), int(s.openEnd),
                      c.profile.size(), c.runoutDepth, c.runoutWidth);
            const auto lap = [&](const char *what) {
                engineLog("engine: Fit's thread: %s at %.2f s\n", what, std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
            };
            {   // the groove as measured, for the log (x from the axis, y along)
                std::string pts;
                char b[48];
                for (const auto &q : c.profile) {
                    std::snprintf(b, sizeof b, " (%.4f %.4f)", q.x, q.y);
                    pts += b;
                }
                engineLog("engine: Fit's thread groove:%s\n", pts.c_str());
            }
            // Its finishing, in order (as plain solids: built below, or by Lite).
            // First where it stops short of its trim (meshsolid's stopAt, hammer test 2026-12-07): a band a pitch high
            // round the groove's or tooth's middle, swept along the helix from the stop out past the wall's end, so
            // what's past the stop is solid (a groove stopping) or air (a tooth stopping). Its side toward the change is
            // the thread's own crest or root, exactly; its other side reaches half the depth into what is that already.
            if (r.starts == 1)
                for (int k = 0; k < 2; ++k) {
                    if (r.stopKind[k] == 0)
                        continue;
                    const bool tooth = r.stopKind[k] == 2;
                    // inner and outer radius of the thread as built: a hole's air rod out to airRadius, its teeth from
                    // the bore R; a shaft's grooves down to their (levelled) floor, its crest R
                    double floorR = R;
                    for (const auto &q : c.profile)
                        floorR = std::min(floorR, q.x);
                    const double rIn = r.internal ? R : floorR, rOut = r.internal ? airRadius : R;
                    // The piece is a shaft's solid or a hole's air: solid past a groove's stop is added to a shaft and
                    // taken off a hole's air; air past a tooth's stop the other way round.
                    const bool addToPiece = r.internal ? tooth : !tooth;
                    FitSolid b;
                    b.lead = r.pitch, b.left = r.left, b.half = 0.4995 * r.pitch;   // a hair under a pitch wide: a pitch exactly
                    // touches itself a turn on, which the Heavy engine can't hold as one solid (its sides sit mid-groove or mid-tooth, so this
                    // changes no shape)
                    b.r0 = addToPiece ? rIn - 0.5 * depth : rIn;
                    b.r1 = addToPiece ? rOut : rOut + 0.5 * depth;
                    const auto [base, outV, th] = stopPlace(k);
                    const gp_Vec way = dir * sign;
                    const double wallEnd = k == 0 ? r.low : r.high;
                    b.turns = (k == 1 ? 1 : -1) * (std::abs(wallEnd - r.stopAt[k]) + r.pitch) / r.pitch;
                    for (int j = 0; j < 3; ++j)
                        b.at[j] = base.Coord(j + 1), b.dir[j] = way.Coord(j + 1), b.out[j] = outV.Coord(j + 1);
                    FitStep t;
                    t.add = addToPiece, t.solid = b;
                    // The piece's own tooth stopping (air past it on the piece): the Heavy engine ends it in the Thread
                    // tool's sweep (ThreadCut::stops), its floor the grooves' own; a band's round on that floor met the
                    // grooves' as a second copy of one surface and broke the cut (hammer test 2026-12-07, a spool screw).
                    // Lite cuts the band (its rounds are one surface, exactly).
                    if (!addToPiece) {
                        const int e = (k == 1) == (sign > 0) ? 1 : 0;   // the site's start or end
                        const gp_Vec seamV(s.seamDir[0], s.seamDir[1], s.seamDir[2]);
                        c.stops[e] = true;
                        c.stopAt[e] = siteH(r.stopAt[k]);
                        c.stopTurn[e] = std::atan2(outV.Dot(dir.Crossed(seamV)), outV.Dot(seamV));
                        t.liteOnly = true;
                    }
                    steps.push_back(t);
                    engineLog("engine: Fit's thread %s stops at its %s end, %.4f along (%.4f of a turn round): %s %.9f to %.9f out, %.3f turns\n",
                              tooth ? "tooth" : "groove", k == 0 ? "low" : "high", r.stopAt[k], th / (2 * M_PI), addToPiece ? "adding" : "taking off",
                              b.r0, b.r1, b.turns);
                }
            if (!r.internal) {
                step(false, solid(foot.Translated(gp_Vec(up) * -2.0), up, rHead + 1, 2.0));   // off its disc again
            } else {
                // Its countersinks: a cone from the mouth's radius in to just inside the bore.
                for (int k = 0; k < 2; ++k) {
                    if (r.sinkSlope[k] <= 0 || (r.blind && r.floorLow == (k == 0)))
                        continue;
                    const double r0 = r.endRadius[k], r1 = R - 0.1 * depth;
                    const gp_Dir in = k == 0 ? along : along.Reversed();
                    const gp_Pnt mouth = pointAt(k == 0 ? r.low : r.high);
                    engineLog("engine: Fit's hole countersink at the %s end: radius %.4f, rise %.4f per mm\n", k == 0 ? "low" : "high", r0, r.sinkSlope[k]);
                    step(true, solid(mouth.Translated(gp_Vec(in) * -1.0), in, r0 + 1.0 / r.sinkSlope[k], 1.0 + (r0 - r1) * r.sinkSlope[k], r1));
                }
                if (r.blind) {
                    // A blind hole stops flat at its floor: the air past it taken off (grooves run to the floor, as the part had).
                    const gp_Dir past = r.floorLow ? along.Reversed() : along;
                    const gp_Pnt floorAt = pointAt(r.floorLow ? r.low : r.high);
                    step(false, solid(floorAt, past, rHead + 1, 2.0));
                    // Its corner cut at a cone: the air outside the cone, from the floor's flat out past the rod, taken off.
                    const int k = r.floorLow ? 0 : 1;
                    if (r.sinkSlope[k] > 0 && r.endRadius[k] > 0) {
                        const double r0 = r.endRadius[k], r1 = rHead + 1, height = (r1 - r0) * r.sinkSlope[k];
                        const gp_Dir up = past.Reversed();
                        // The cone from a little below the floor (in what's taken off already), the round round it a little
                        // shorter than the cone so the two never meet in a knife edge.
                        const double below = std::min(0.5, 0.9 * r0 * r.sinkSlope[k]);
                        const gp_Pnt base = floorAt.Translated(gp_Vec(up) * -below);
                        engineLog("engine: Fit's hole floor corner: flat out to %.4f, rise %.4f per mm\n", r0, r.sinkSlope[k]);
                        ring(solid(base, up, r1, below + 0.5 * height),
                             solid(base, up, r0 - below / r.sinkSlope[k], below + height + 0.5, r1 + 0.5 / r.sinkSlope[k]));
                    }
                }
                // An end narrower than the bore (a blind hole's floor chamfered round its corner): the air kept inside
                // the cone from that end's radius out, up to where it passes the rod.
                for (int k = 0; k < 2; ++k) {
                    if (r.sinkSlope[k] <= 0 || r.endRadius[k] <= 0 || r.endRadius[k] >= R - 0.1 * depth)
                        continue;
                    const double r0 = r.endRadius[k], rise = (airRadius + 1 - r0) * r.sinkSlope[k];
                    const gp_Dir in = k == 0 ? along : along.Reversed();
                    const gp_Pnt end = pointAt(k == 0 ? r.low : r.high).Translated(gp_Vec(in) * -1e-3);
                    engineLog("engine: Fit's hole end chamfer at the %s end: radius %.4f, rise %.4f per mm\n", k == 0 ? "low" : "high", r0, r.sinkSlope[k]);
                    ring(solid(end, in, airRadius + 2, rise), solid(end, in, r0 - 1e-3 * (1 / r.sinkSlope[k]), rise, airRadius + 1));
                }
                // An end on a shoulder: no air past it (the narrower bore past it is the part's own).
                for (int k = 0; k < 2; ++k) {
                    if (!r.shoulder[k] || (r.blind && r.floorLow == (k == 0)))
                        continue;
                    const gp_Dir past = k == 0 ? along.Reversed() : along;
                    engineLog("engine: Fit's hole stops on a shoulder at its %s end\n", k == 0 ? "low" : "high");
                    step(false, solid(pointAt(k == 0 ? r.low : r.high), past, rHead + 1, 2.0));
                }
                // Its ends as measured where the teeth are cut away (meshsolid's trim: a chamfer, a bore at the root, the
                // cone the thread fades into): each span between two measured points one cone (a round when level), added
                // to the air, the end one carried 0.2 mm on past the mouth.
                for (int k = 0; k < 2; ++k) {
                    const auto &tr = r.trim[k];
                    if (tr.size() < 2)
                        continue;
                    std::string pts;
                    const double out = k == 0 ? -1 : 1;
                    std::vector<std::array<double, 2>> line = tr;
                    line.insert(line.begin(), {tr.front()[0] + 0.2 * out, tr.front()[1]});
                    // A point measured on the rod's round or the bore's is on that very surface (hammer test 2026-12-07:
                    // a root stretch read 0.0000007 mm off the rod made the hole's root two surfaces). Within a ten
                    // thousandth (2026-12-08, the Varta cap: its root read 0.00001-0.00003 mm out, so the trim below took
                    // the whole dive to the minor radius as "past the root" and the thread piece came out inside out).
                    for (auto &q : line)
                        for (const double on : {airRadius, R})
                            if (on > 0 && std::abs(q[1] - on) < 1e-4)
                                q[1] = on;
                    // An end where the thread stops part way round (stopKind): the trim was read as the nearest wall all
                    // round, so past the stop it reads "no tooth" at every angle and a ring to the root would take the
                    // tooth's tail off where it still runs (hammer test 2026-12-07, an Oral-B cap: 2.3 mm³ too little).
                    // The stop's band ends the tooth along the helix; the trim keeps only what lies out past the root
                    // (a chamfer, a counterbore), down to its first point on the root.
                    if (r.stopKind[k] != 0) {
                        std::size_t keep = 0;
                        while (keep < line.size() && line[keep][1] > airRadius + 1e-6)
                            ++keep;
                        if (keep < line.size())
                            ++keep;   // the point where it reaches the root
                        if (keep < line.size()) {
                            engineLog("engine: Fit's hole trim at the %s end kept out past the root only (%zu of %zu points): the "
                                      "thread stops there\n", k == 0 ? "low" : "high", keep, line.size());
                            line.resize(keep);
                        }
                    }
                    for (std::size_t i = 0; i + 1 < line.size(); ++i) {
                        auto a = line[i], b = line[i + 1];
                        if (a[0] > b[0])
                            std::swap(a, b);
                        const double height = b[0] - a[0];
                        if (height < 1e-6)
                            continue;
                        step(true, std::abs(a[1] - b[1]) < 1e-9 ? solid(pointAt(a[0]), along, a[1], height) : solid(pointAt(a[0]), along, a[1], height, b[1]));
                        char t[64];
                        std::snprintf(t, sizeof t, " (%.4f, %.4f)", tr.size() > i ? line[i + 1][0] : 0.0, line[i + 1][1]);
                        pts += t;
                    }
                    engineLog("engine: Fit's hole trimmed back at the %s end as measured:%s\n", k == 0 ? "low" : "high", pts.c_str());
                }
            }
            if (m_liteBuilds) {
                // For Lite: the recipe, not the cut (the plain wall stays as it is; Lite builds and joins it).
                FitThreadBuild fb;
                fb.join = !r.internal;
                fb.base = base;
                fb.cut = c;
                fb.cut.siteGiven = true;
                fb.cut.site = s;
                fb.steps = steps;
                m_liteBuilds->push_back(std::move(fb));
                lap("worked out for Lite");
                continue;
            }
            lap("built plain");
            const BodyId plain = keep(body);
            const BodyId threaded = thread(plain, {c}, why);
            lap("threaded");
            release(plain);
            if (!threaded)
                return fail("the Thread tool couldn't cut it: " + why);
            TopoDS_Shape piece = m_bodies.at(threaded);
            release(threaded);
            if (std::getenv("OMAMAKE_THREAD_STAGES")) {
                GProp_GProps g0, g1;
                BRepGProp::VolumeProperties(body, g0);
                BRepGProp::VolumeProperties(piece, g1);
                engineLog("engine: Fit's thread piece %.4f mm3 plain, %.4f mm3 threaded\n", g0.Mass(), g1.Mass());   // hammer test 2026-12-07
            }
            for (const FitStep &t : steps) {
                if (piece.IsNull())
                    break;
                if (t.liteOnly)
                    continue;
                // a stop's band adding to the piece shares a round with it (its crest or rod): a hair's fuzz lets the Boolean
                // see them as the one surface (without it the Varta cap's piece fell to 854 mm3 in 2 solids, 2026-12-07)
                const double fuzzy = t.solid.lead > 0 ? 1e-6 : 0;
                TopoDS_Shape x = shapeOf(t.solid);
                if (t.less)
                    x = cutOut(x, shapeOf(t.minus));
                const TopoDS_Shape before = piece;
                if (t.solid.lead > 0 && std::getenv("OMAMAKE_THREAD_DUMP")) {   // probes only: the band and the piece it meets, before
                    const std::string dir = std::getenv("OMAMAKE_THREAD_DUMP");
                    BRepTools::Write(x, (dir + "/band.brep").c_str());
                    BRepTools::Write(piece, (dir + "/band-piece.brep").c_str());
                }
                const auto stepFrom = std::chrono::steady_clock::now();
                piece = x.IsNull() ? TopoDS_Shape() : t.add ? fused(piece, x, fuzzy) : cutOut(piece, x, fuzzy);
                const char *const kind = t.solid.lead > 0 ? "stop band" : t.less ? "ring" : t.solid.cone ? "cone" : "round";
                engineLog("engine: Fit's thread step: %s (%s) in %.2f s%s\n", t.add ? "added" : "taken off", kind,
                          std::chrono::duration<double>(std::chrono::steady_clock::now() - stepFrom).count(), piece.IsNull() ? ": it failed" : "");
                // Each step's volumes and the piece's soundness in full: probes only (OMAMAKE_THREAD_STAGES). Measuring a threaded
                // piece's volume and checking it take seconds each; the Flexium cap's four steps took 21 s with them (2026-12-08).
                // The joined result is checked anyway.
                if (std::getenv("OMAMAKE_THREAD_STAGES")) {   // hammer test 2026-12-07
                    GProp_GProps gb, gp;
                    if (!x.IsNull())
                        BRepGProp::VolumeProperties(x, gb);
                    if (!piece.IsNull())
                        BRepGProp::VolumeProperties(piece, gp);
                    int solids = 0;
                    std::string each;
                    for (TopExp_Explorer e(piece, TopAbs_SOLID); e.More(); e.Next()) {
                        GProp_GProps gs;
                        BRepGProp::VolumeProperties(e.Current(), gs);
                        char b[32];
                        std::snprintf(b, sizeof b, " %.4f", gs.Mass());
                        ++solids, each += b;
                    }
                    if (t.solid.lead > 0)
                        engineLog("engine: Fit's thread stop band %s, piece after it %s\n", x.IsNull() ? "none" : BRepCheck_Analyzer(x).IsValid() ? "valid" : "INVALID",
                                  piece.IsNull() ? "none" : BRepCheck_Analyzer(piece).IsValid() ? "valid" : "INVALID");
                    engineLog("engine: Fit's thread step: %s %.4f mm3 (%s), piece now %.4f mm3 in %d solid(s):%s\n", t.add ? "added" : "taken off", gb.Mass(),
                              kind, gp.Mass(), solids, each.c_str());
                }
            }
            if (piece.IsNull())
                return fail(r.internal ? "the thread's hole couldn't be made" : "the thread's shaft couldn't be taken off its disc");
            lap("ready to join");
            built.push_back({ri, piece, foot, up, length, c});
            const BodyId id = keep(piece);
            const BodyId next = combine(now, {id}, r.internal ? Combine::Cut : Combine::Join, 0);
            release(id);
            if (!next)
                return fail(std::string("the thread couldn't be ") + (r.internal ? "cut into the part" : "joined to the part"));
            release(now);
            now = next;
            lap("joined");
        }
        TopoDS_Shape out = m_bodies.at(now);
        release(now);
        engineLog("engine: Fit's threads built again in %.2f s\n", std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
        return out;
    }

    // Fit Curved Surfaces from given triangles: the Heavy engine's own (above), and the Lite engine's (fitTriangles,
    // its body's triangles as they are).
    BodyId fitMesh(const meshsolid::Mesh &triangles, double share, MeshStyle style, FitResult &result, std::string &why,
                   const std::function<void(const char *)> &stage) {
        // A fingerprint of the triangles (2026-12-04, owner: logs to troubleshoot from): the two engines fit from the
        // same triangles only when it is the same, points and order alike.
        std::uint64_t print = 1469598103934665603ull;
        const auto mix = [&](const void *data, std::size_t n) {
            for (std::size_t i = 0; i < n; ++i)
                print = (print ^ static_cast<const unsigned char *>(data)[i]) * 1099511628211ull;
        };
        for (const auto &p : triangles.points)
            mix(p.data(), sizeof(double) * 3);
        for (const auto &t : triangles.triangles)
            mix(t.data(), sizeof(int) * 3);
        engineLog("engine: Fit Curved Surfaces from %zu points, %zu triangles (fingerprint %016llx), style %s, share %g\n",
                  triangles.points.size(), triangles.triangles.size(), static_cast<unsigned long long>(print),
                  style == MeshStyle::LowPoly ? "Low Poly" : style == MeshStyle::LowRes ? "Low Res" : "Detailed", share);
        try {
            if (style == MeshStyle::LowPoly) {
                const TopoDS_Shape joined = meshsolid::solid(triangles, stage, meshsolid::Style::LowPoly);
                if (joined.IsNull())
                    why = "Its facets couldn't be joined into a valid solid; nothing was changed.";
                return joined.IsNull() ? 0 : keep(joined);
            }
            meshsolid::FitReport report;
            std::map<int, FitThread> builtAs;   // each thread built again: what it was built with
            const bool later = result.threadsLater;   // read before `result` is filled in below
            bool leftPlain = false;                   // threads left to OmaMake's Thread tool cut
            // Each stage logged with its time and the memory in use (2026-12-05: a thread's fit hit the memory guard
            // with nothing in the log to say where).
            const auto fitStart = std::chrono::steady_clock::now();
            const auto logged = [&](const char *what) {
                long rss = 0;
                if (FILE *f = std::fopen("/proc/self/statm", "r")) {
                    long pages = 0;
                    if (std::fscanf(f, "%*ld %ld", &pages) == 1)
                        rss = pages * (sysconf(_SC_PAGESIZE) / 1024) / 1024;
                    std::fclose(f);
                }
                engineLog("engine: Fit stage \"%s\" at %.2f s, %ld MB in memory\n", what,
                          std::chrono::duration<double>(std::chrono::steady_clock::now() - fitStart).count(), rss);
                if (stage)
                    stage(what);
            };
            TopoDS_Shape shape = meshsolid::fit(triangles, share, logged, report, styleOf(style), true);
            // Threads found cut again with the Thread tool's own grooves into the plain wall Fit made (owner,
            // 2026-12-06); if that can't be done, fitted again with each thread as its mesh has it.
            if (!shape.IsNull() && !report.rebuild.empty()) {
                logged("Cutting the threads");
                std::string whyNot;
                std::vector<FitThread> made;
                const TopoDS_Shape cut = cutFitThreads(shape, report, whyNot, &made, later);
                leftPlain = later && !cut.IsNull();
                if (cut.IsNull()) {
                    engineLog("engine: Fit's threads couldn't be cut again (%s); fitted as the mesh has them\n", whyNot.c_str());
                    if (m_liteBuilds)
                        m_liteBuilds->clear();   // none half worked out: the mesh's own threads are fitted instead
                    report = {};
                    shape = meshsolid::fit(triangles, share, logged, report, styleOf(style), false);
                } else {
                    const TopoDS_Shape fitted = shape;   // the part's own flats (the plain cut's fill ends a hair off them)
                    shape = cut;
                    // The tags carry the thread as built: its axis made exact, its sizes as measured.
                    for (const meshsolid::FitRebuild &r : report.rebuild) {
                        if (r.thread < 0 || std::size_t(r.thread) >= report.threads.size())
                            continue;
                        meshsolid::FitThread &t = report.threads[std::size_t(r.thread)];
                        const gp_Pnt at(r.at[0], r.at[1], r.at[2]);
                        const gp_Vec along(r.along[0], r.along[1], r.along[2]);
                        const gp_Pnt from = at.Translated(along * r.low);
                        t.at = {from.X(), from.Y(), from.Z()};
                        t.along = r.along;
                        t.length = r.high - r.low;
                        t.major = 2 * std::max(r.radius, r.root), t.minor = 2 * std::min(r.radius, r.root);
                        t.internal = r.internal;
                        t.starts = r.starts, t.lead = r.pitch * r.starts;   // the helix read as one lead: its starts counted by the rebuild
                    }
                    for (std::size_t i = 0; i < made.size() && i < report.rebuild.size(); ++i)
                        if (made[i].rebuilt && report.rebuild[i].thread >= 0) {
                            if (leftPlain)   // the plain solid as it is now: the part's own flats, not Fit's fill
                                recordEndsOnFlats(fitted, made[i]);
                            builtAs[report.rebuild[i].thread] = made[i];
                        }
                }
            }
            if (shape.IsNull()) {
                why = "The curved surfaces couldn't be joined into a valid solid; nothing was changed.";
                return 0;
            }
            double held = 0;
            {
                std::vector<double> flat;
                std::vector<std::uint64_t> corners;
                flat.reserve(triangles.points.size() * 3);
                for (const auto &p : triangles.points)
                    flat.insert(flat.end(), p.begin(), p.end());
                corners.reserve(triangles.triangles.size() * 3);
                for (const auto &t : triangles.triangles)
                    for (const int c : t)
                        corners.push_back(std::uint64_t(c));
                held = meshVolume(flat.data(), corners.data(), triangles.triangles.size());
            }
            // Lite's threads still to come (Lite checks once it has them on), or OmaMake's (it checks against `held`).
            if ((!m_liteBuilds || m_liteBuilds->empty()) && !leftPlain) {
                const double made = refine::preciseVolume(shape);
                engineLog("engine: Fit's volume check: mesh %.4f mm3, fitted %.4f mm3\n", held, made);
                if (!fitVolumeHolds(held, made, why)) {
                    engineLog("engine: Fit refused: %s\n", why.c_str());
                    if (m_liteBuilds)
                        m_liteBuilds->clear();
                    return 0;
                }
            }
            if (!report.cylinders && !report.cones && !report.spheres && !report.bowls && report.threads.empty()) {
                why = "No facets here follow a cylinder, cone, sphere or smooth cap closely enough.";
                return 0;
            }
            result = {{}, report.cylinders, report.cones, report.spheres, report.bowls, report.facetsLeft, report.worstMm};
            result.threadsLater = leftPlain, result.meshVolume = held;
            for (std::size_t ti = 0; ti < report.threads.size(); ++ti) {
                const meshsolid::FitThread &t = report.threads[ti];
                FitThread o;
                if (const auto b = builtAs.find(int(ti)); b != builtAs.end())
                    o = b->second;
                for (int i = 0; i < 3 && !o.rebuilt; ++i)   // built again: from its tip or mouth, as the Thread tool reads it
                    o.at[i] = t.at[std::size_t(i)], o.along[i] = t.along[std::size_t(i)];
                if (!o.rebuilt)
                    o.lead = t.lead, o.left = t.left;
                o.length = t.length, o.major = t.major, o.minor = t.minor;
                o.internal = t.internal, o.starts = t.starts, o.taper = t.taper;
                result.threads.push_back(o);
            }
            {
                TopTools_IndexedMapOfShape faces, edges;
                TopExp::MapShapes(shape, TopAbs_FACE, faces);
                TopExp::MapShapes(shape, TopAbs_EDGE, edges);
                engineLog("engine: Fit Curved Surfaces made %d faces, %d edges, volume %.6f mm3: %d cylinders, %d cones, %d spheres, "
                          "%d smooth caps, %d facets left, worst %.4f mm\n", faces.Extent(), edges.Extent(), refine::preciseVolume(shape), report.cylinders,
                          report.cones, report.spheres, report.bowls, report.facetsLeft, report.worstMm);
                if (const char *dump = std::getenv("OMAMAKE_THREAD_DUMP"))   // probes only: Fit's solid, to set against Lite's
                    BRepTools::Write(shape, (std::string(dump) + "/fit-heavy.brep").c_str());
            }
            return keep(shape);
        } catch (const Standard_Failure &failure) {
            why = failure.GetMessageString();
            return 0;
        }
    }

    // The one STEP writer both engines write through (stepwrite.h, 2026-12-10).
    bool exportStep(BodyId body, const std::string &path, std::string &why) const override {
        return heavy::writeStepShape(m_bodies.at(body), path, why);
    }

    std::string saveBody(BodyId body) const override {
        std::ostringstream out(std::ios::binary);
        BinTools::Write(m_bodies.at(body), out, false, false, BinTools_FormatVersion_CURRENT);
        std::string bytes = out.str();
        if (const auto imported = m_imported.find(body); imported != m_imported.end())
            Sources::tie(bytes, imported->second);
        return bytes;
    }

    std::function<std::string()> saveBodyLater(BodyId body) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end())
            return {};
        const TopoDS_Shape shape = found->second;
        std::shared_ptr<const meshsolid::Mesh> imported;
        if (const auto it = m_imported.find(body); it != m_imported.end())
            imported = it->second;
        return [shape, imported] {
            std::ostringstream out(std::ios::binary);
            BinTools::Write(shape, out, false, false, BinTools_FormatVersion_CURRENT);
            std::string bytes = out.str();
            if (imported)
                Sources::tie(bytes, imported);
            return bytes;
        };
    }

    BodyId loadBody(const std::string &bytes) override {
        // A Lite body carrying its exact solid (exactInside, engine.h; owner, 2026-11-26: the two engines "need to
        // understand eachother"): that solid, as the Heavy engine saved it.
        if (const std::string_view carried = exactInside(bytes); !carried.empty())
            return loadBody(std::string(carried));
        // A mesh imported in Lite (no exact solid: Lite's triangles are the body): made into a solid as this engine's
        // own Import Mesh makes one, the triangles kept for Fit Curved Surfaces as Import Mesh keeps the file's.
        if (std::vector<double> points; bytes.size() >= 8 && bytes.compare(0, 6, "OMLITE") == 0) {
            // The file's own triangles when the file carries them (2026-12-08): Lite's body is its triangles after its
            // flat layout (points moved onto their planes, pinched flats split), and Fit run again on those came out
            // other than the Heavy engine's own Fit (the Tr10 knob 164 faces against 28, a cap refused 3.1 % small).
            if (const auto source = Sources::of(bytes)) {
                try {
                    const TopoDS_Shape shape = meshsolid::solid(*source, [](const char *) {});
                    if (!shape.IsNull()) {
                        const BodyId id = keep(shape);
                        m_imported.emplace(id, source);
                        engineLog("engine: a mesh imported in Lite made into a solid from the file's own %zu triangles\n", source->triangles.size());
                        return id;
                    }
                    engineLog("engine: a mesh imported in Lite: its file's triangles made no solid; Lite's own taken\n");
                } catch (const Standard_Failure &failure) {
                    engineLog("engine: a mesh imported in Lite: its file's triangles made no solid (%s); Lite's own taken\n", failure.GetMessageString());
                }
            }
            std::vector<std::uint64_t> corners;
            if (!liteImportedTriangles(bytes, points, corners))
                return 0;   // no imported mesh (a Lite body with curves, a fitted one): nothing this engine reads
            engineLog("engine: a mesh imported in Lite, no file triangles with it: Lite's own taken (%zu)\n", corners.size() / 3);
            try {
                meshsolid::Mesh triangles;
                triangles.points.reserve(points.size() / 3);
                for (std::size_t i = 0; i + 2 < points.size(); i += 3)
                    triangles.points.push_back({points[i], points[i + 1], points[i + 2]});
                triangles.triangles.reserve(corners.size() / 3);
                for (std::size_t i = 0; i + 2 < corners.size(); i += 3)
                    triangles.triangles.push_back({int(corners[i]), int(corners[i + 1]), int(corners[i + 2])});
                const TopoDS_Shape shape = meshsolid::solid(triangles, [](const char *) {});
                if (shape.IsNull()) {
                    engineLog("engine: a mesh imported in Lite couldn't be made into a solid (%zu triangles)\n", triangles.triangles.size());
                    return 0;
                }
                const BodyId id = keep(shape);
                m_imported.emplace(id, std::make_shared<const meshsolid::Mesh>(std::move(triangles)));
                return id;
            } catch (const Standard_Failure &failure) {
                engineLog("engine: a mesh imported in Lite couldn't be made into a solid: %s\n", failure.GetMessageString());
                return 0;
            }
        }
        try {
            std::istringstream in(bytes, std::ios::binary);
            TopoDS_Shape shape;
            BinTools::Read(shape, in);
            if (shape.IsNull())
                return 0;
            const BodyId id = keep(shape);
            if (auto source = Sources::of(bytes))
                m_imported.emplace(id, std::move(source));
            return id;
        } catch (const Standard_Failure &) {
            return 0;
        }
    }

    std::string sourceOf(const std::string &bodyBytes) const override {
        const auto source = Sources::of(bodyBytes);
        return source ? Sources::name(*source) : std::string();
    }

    std::string sourceBytes(const std::string &source) const override {
        const auto mesh = Sources::named(source);
        return mesh ? Sources::write(*mesh) : std::string();
    }

    void addSource(const std::string &bodyBytes, const std::string &source, const std::string &meshBytes) override {
        auto mesh = Sources::named(source);
        if (!mesh)
            mesh = Sources::read(meshBytes);
        if (mesh)
            Sources::tie(bodyBytes, mesh);
    }

    Mesh mesh(BodyId body) const override;
    // Thread's preview: drawn from its pieces where it can be (nothing put together), else made and meshed.
    bool threadPreview(BodyId body, const std::vector<ThreadCut> &cuts, Mesh &out, std::string &why, bool quick, bool *exact) override {
        Mesh shown;
        m_previewOut = &shown;
        m_previewQuick = quick;
        m_previewWasQuick = false;
        const BodyId made = thread(body, cuts, why);
        m_previewOut = nullptr;
        m_previewQuick = false;
        if (exact)
            *exact = !m_previewWasQuick;
        if (!shown.positions.empty()) {
            out = std::move(shown);
            return true;
        }
        if (!made)
            return false;
        out = mesh(made);
        release(made);
        return true;
    }
    Mesh *m_previewOut = nullptr;   // set while threadPreview runs
    bool m_previewQuick = false;    // ... asked for quick (triangles for what isn't made yet)
    bool m_previewWasQuick = false; // ... and some of it was

    std::size_t writeBody(BodyId body, const std::string &path) const override {
        const auto found = m_bodies.find(body);
        if (found == m_bodies.end() || m_imported.count(body))   // an import's source mesh stays as it is
            return 0;
        std::ofstream out(path, std::ios::binary | std::ios::trunc);
        try {
            BinTools::Write(found->second, out, false, false, BinTools_FormatVersion_CURRENT);
        } catch (const Standard_Failure &) {
            return 0;
        }
        out.close();
        if (!out)
            return 0;
        std::ifstream size(path, std::ios::binary | std::ios::ate);
        return std::size_t(std::max<std::streamoff>(0, size.tellg()));
    }

    bool parkOnDisk(BodyId body, const std::string &path) override {
        if (!m_bodies.park(body, path))
            return false;
        m_usable.erase(body);
        return true;
    }
    std::size_t bodiesHeld() const override { return m_bodies.live(); }
    std::size_t bodiesOnDisk() const override { return m_bodies.onDisk(); }
    bool bodyOnDisk(BodyId body) const override { return m_bodies.onDisk(body); }

    void release(BodyId body) override {
        m_bodies.erase(body);
        m_usable.erase(body);
        m_sound.erase(body);
        m_imported.erase(body);
    }

    // Slivers out of a body going into the model (engine.h). Pieces: each solid's volume and surface area. Faces:
    // each face's area (to 1 %, enough to tell a sliver) and outline length; any found are folded into the faces beside
    // them by OpenCascade's Shape Healing (ShapeFix_FixSmallFace, as foldTinyFaces), kept only if the body comes out
    // sound, with fewer faces, the same volume to a millionth and no sliver face left; else the body stays as it was
    // and why is said in full.
    bool withoutSlivers(BodyId body, std::string &said) override {
        said.clear();
        if (!m_bodies.count(body))
            return false;
        const auto started = std::chrono::steady_clock::now();
        TopoDS_Shape shape = m_bodies.at(body);
        bool changed = false;
        const auto volumeOf = [](const TopoDS_Shape &s) { GProp_GProps p; BRepGProp::VolumeProperties(s, p); return p.Mass(); };
        const auto areaOf = [](const TopoDS_Shape &s) { GProp_GProps p; BRepGProp::SurfaceProperties(s, p, 1e-2); return std::abs(p.Mass()); };
        try {
            // 1. pieces
            std::vector<TopoDS_Shape> solids;
            for (TopExp_Explorer e(shape, TopAbs_SOLID); e.More(); e.Next())
                solids.push_back(e.Current());
            if (solids.size() > 1) {
                std::vector<TopoDS_Shape> kept;
                int gone = 0;
                double goneVolume = 0;
                for (const TopoDS_Shape &s : solids) {
                    const double v = std::abs(volumeOf(s)), a = areaOf(s);
                    if (v < kSliverVolume || (a > 0 && 2 * v / a < kSliverWidth)) {
                        ++gone;
                        goneVolume += v;
                    } else {
                        kept.push_back(s);
                    }
                }
                char line[200];
                if (gone && !kept.empty()) {
                    if (kept.size() == 1) {
                        shape = kept.front();
                    } else {
                        TopoDS_Compound c;
                        BRep_Builder b;
                        b.MakeCompound(c);
                        for (const TopoDS_Shape &s : kept)
                            b.Add(c, s);
                        shape = c;
                    }
                    changed = true;
                    std::snprintf(line, sizeof line, "%d sliver piece(s) taken out (%.3g mm3 in all); ", gone, goneVolume);
                    said += line;
                } else if (gone) {
                    std::snprintf(line, sizeof line, "every piece of it is a sliver (%d): left as it is; ", gone);
                    said += line;
                }
            }
            // 2. faces
            const auto thinFaces = [&](const TopoDS_Shape &s, double &smallest) {
                int thin = 0;
                smallest = 1e300;
                for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
                    const double a = areaOf(f.Current());
                    GProp_GProps l;
                    BRepGProp::LinearProperties(f.Current(), l);
                    const double around = l.Mass(), width = around > 0 ? 2 * a / around : 0;
                    if (a < kSliverArea || width < kSliverWidth) {
                        ++thin;
                        smallest = std::min(smallest, width);
                    }
                }
                return thin;
            };
            double narrowest = 0;
            if (const int thin = thinFaces(shape, narrowest)) {
                int before = 0, after = 0;
                for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next())
                    ++before;
                ShapeFix_FixSmallFace small;
                small.Init(shape);
                small.SetPrecision(kSliverWidth);
                small.SetMaxTolerance(std::max(kSliverWidth, loosest(shape)));
                small.Perform();
                const TopoDS_Shape out = small.FixShape();
                double left = 0;
                const int still = out.IsNull() ? thin : thinFaces(out, left);
                if (!out.IsNull())
                    for (TopExp_Explorer f(out, TopAbs_FACE); f.More(); f.Next())
                        ++after;
                const double was = volumeOf(shape), now = out.IsNull() ? was : volumeOf(out);
                const bool good = !out.IsNull() && after < before && still == 0 && soundSolid(out)
                                  && std::abs(now - was) <= 1e-6 * std::max(1.0, std::abs(was));
                char line[300];
                if (good) {
                    shape = out;
                    changed = true;
                    std::snprintf(line, sizeof line, "%d sliver face(s) (narrowest %.3g mm) folded into the faces beside them, %d face(s) fewer, volume %+.3g mm3; ",
                                  thin, narrowest, before - after, now - was);
                } else {
                    std::snprintf(line, sizeof line, "%d sliver face(s) (narrowest %.3g mm) COULDN'T be folded in: %s (%d face(s) to %d, %d sliver(s) still, volume %+.3g mm3); ",
                                  thin, narrowest, out.IsNull() ? "Shape Healing gave nothing back" : !soundSolid(out) ? "the result isn't sound" : "it changed more than the slivers",
                                  before, after, still, now - was);
                }
                said += line;
            }
        } catch (const Standard_Failure &failure) {
            said += std::string("the sliver check failed: ") + failure.GetMessageString();
        }
        const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        if (changed) {
            m_bodies.erase(body);
            m_bodies.emplace(body, shape);
            m_usable.erase(body);
            m_sound.erase(body);
        }
        if (!said.empty()) {
            said = "body " + std::to_string(body) + ": " + said;
            engineLog("engine: slivers: %s%.2f s\n", said.c_str(), took);
        } else if (took > 0.05) {
            engineLog("engine: slivers: body %llu has none, checked in %.2f s\n", (unsigned long long)body, took);
        }
        return changed;
    }

private:
    // The body, or its mended copy: checked once, as a body never changes once made.
    const TopoDS_Shape &usable(BodyId body) {
        if (const auto known = m_usable.find(body); known != m_usable.end())
            return known->second;
        const TopoDS_Shape &shape = m_bodies.at(body);
        const auto started = std::chrono::steady_clock::now();
        if (soundSolid(shape)) {
            m_sound.insert(body);
            const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
            if (took > 0.05)
                engineLog("engine: body %llu checked sound before use, %.2f s\n", (unsigned long long)body, took);
            return m_usable.emplace(body, shape).first->second;
        }
        std::string how;
        const TopoDS_Shape fixed = mended(shape, how);
        const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        if (!fixed.IsNull())
            engineLog("engine: body %llu put right before use: %s, %.2f s\n", (unsigned long long)body, how.c_str(), took);
        else if (took > 0.05)
            engineLog("engine: body %llu checked before use, %.2f s\n", (unsigned long long)body, took);
        return m_usable.emplace(body, fixed.IsNull() ? shape : fixed).first->second;
    }

    // A result already checked sound in full (combine): no need to check it again when it's next used.
    BodyId keepSound(const TopoDS_Shape &shape) {
        const BodyId id = keep(shape);
        m_usable.emplace(id, shape);
        m_sound.insert(id);
        return id;
    }

    BodyId keep(const TopoDS_Shape &shape) {
        const BodyId id = ++m_lastId;
        m_bodies.emplace(id, shape);
        return id;
    }

    // The bodies by id; one parked on disk (parkOnDisk) is read back the first time anything asks for it.
    class BodyStore {
    public:
        using Map = std::unordered_map<BodyId, TopoDS_Shape>;
        Map::iterator find(BodyId id) const { back(id); return m_live.find(id); }
        Map::iterator end() const { return m_live.end(); }
        std::size_t count(BodyId id) const { return m_live.count(id) || m_onDisk.count(id); }
        // A body it doesn't hold: said in the log, and an empty shape back, so the caller finds nothing there and says
        // so its own way (owner, 2026-12-03: "tidy up"; it threw, and a throw on the window's thread or a worker closed
        // the program, as an opened file's old body number did on 2026-12-02).
        const TopoDS_Shape &at(BodyId id) const {
            back(id);
            if (const auto f = m_live.find(id); f != m_live.end())
                return f->second;
            engineLog("engine: body %lu asked for but not held; taken as empty\n", static_cast<unsigned long>(id));
            static const TopoDS_Shape none;
            return none;
        }
        std::pair<Map::iterator, bool> emplace(BodyId id, const TopoDS_Shape &shape) { return m_live.emplace(id, shape); }
        void erase(BodyId id) {
            m_live.erase(id);
            if (const auto f = m_onDisk.find(id); f != m_onDisk.end()) {
                std::remove(f->second.c_str());
                m_onDisk.erase(f);
            }
        }
        bool park(BodyId id, const std::string &path) {
            if (!m_live.count(id))
                return false;
            m_live.erase(id);
            m_onDisk[id] = path;
            return true;
        }
        std::size_t live() const { return m_live.size(); }
        std::size_t onDisk() const { return m_onDisk.size(); }
        bool onDisk(BodyId id) const { return m_onDisk.count(id) > 0; }
    private:
        void back(BodyId id) const {
            if (m_live.count(id))
                return;
            const std::lock_guard<std::mutex> lock(m_reading);
            const auto f = m_onDisk.find(id);
            if (f == m_onDisk.end() || m_live.count(id))
                return;
            std::ifstream in(f->second, std::ios::binary);
            TopoDS_Shape shape;
            try {
                BinTools::Read(shape, in);
            } catch (const Standard_Failure &) {
                shape.Nullify();
            }
            if (shape.IsNull()) {
                engineLog("memory: a body parked on disk couldn't be read back (%s)\n", f->second.c_str());
                return;
            }
            m_live.emplace(id, shape);
            std::remove(f->second.c_str());
            m_onDisk.erase(f);
        }
        mutable Map m_live;
        mutable std::unordered_map<BodyId, std::string> m_onDisk;
        mutable std::mutex m_reading;
    };
    BodyStore m_bodies;
    std::unordered_map<BodyId, TopoDS_Shape> m_usable;    // each body as Booleans use it (usable)
    std::unordered_set<BodyId> m_sound;                    // bodies already checked sound in full (soundSolid, no face of no area)
    double m_accuracy = kAccuracy;   // how loose a Boolean's result may be (Thread's cuts: kThreadAccuracy)
    bool m_chamfering = false;   // combineAt is cutting for a chamfer (see mergeable)
    bool m_sweepEdges = false;   // GB-055: the set's edges all run through (see chamfer)
    std::string m_whyNot; // why the last extrude or combine that gave 0 couldn't be done, for the person
public:
    // Fit for Lite (owner, 2026-12-07): set, Fit's threads aren't cut here; each is worked out as it would be built and
    // its recipe put here (FitThreadBuild), the plain wall left as it is, for the Lite engine to build them itself.
    std::vector<FitThreadBuild> *m_liteBuilds = nullptr;
private:
    std::unordered_map<BodyId, std::shared_ptr<const meshsolid::Mesh>> m_imported;    // the triangles an imported mesh came in as

    // Saved bytes -> the mesh their body came in as, for every engine in the program (the history's
    // background rebuild has one of its own). One copy of each mesh, however many saved bytes
    // stand for its body; a key is the bytes' length and hash, a name the mesh's own.
    struct Sources {
        static std::mutex &lock() { static std::mutex m; return m; }
        static std::unordered_map<std::string, std::shared_ptr<const meshsolid::Mesh>> &byBytes() {
            static std::unordered_map<std::string, std::shared_ptr<const meshsolid::Mesh>> m;
            return m;
        }
        static std::unordered_map<std::string, std::weak_ptr<const meshsolid::Mesh>> &byName() {
            static std::unordered_map<std::string, std::weak_ptr<const meshsolid::Mesh>> m;
            return m;
        }
        static std::string key(const std::string &bytes) {
            return std::to_string(bytes.size()) + ":" + std::to_string(std::hash<std::string>()(bytes));
        }
        static std::string name(const meshsolid::Mesh &mesh) {
            const std::string_view points(reinterpret_cast<const char *>(mesh.points.data()), mesh.points.size() * sizeof mesh.points[0]);
            const std::string_view triangles(reinterpret_cast<const char *>(mesh.triangles.data()), mesh.triangles.size() * sizeof mesh.triangles[0]);
            return std::to_string(mesh.points.size()) + "-" + std::to_string(mesh.triangles.size()) + "-"
                   + std::to_string(std::hash<std::string_view>()(points) ^ (std::hash<std::string_view>()(triangles) * 31));
        }
        static void tie(const std::string &bytes, const std::shared_ptr<const meshsolid::Mesh> &mesh) {
            const std::lock_guard<std::mutex> hold(lock());
            byBytes()[key(bytes)] = mesh;
            byName()[name(*mesh)] = mesh;
        }
        static std::shared_ptr<const meshsolid::Mesh> of(const std::string &bytes) {
            const std::lock_guard<std::mutex> hold(lock());
            const auto found = byBytes().find(key(bytes));
            return found == byBytes().end() ? nullptr : found->second;
        }
        static std::shared_ptr<const meshsolid::Mesh> named(const std::string &source) {
            const std::lock_guard<std::mutex> hold(lock());
            const auto found = byName().find(source);
            return found == byName().end() ? nullptr : found->second.lock();
        }
        // "OMAMESH1", the counts, then points (float if every one is exactly a float, as an STL's
        // are, else double) and triangles.
        static std::string write(const meshsolid::Mesh &mesh) {
            bool floats = true;
            for (const auto &p : mesh.points)
                for (const double c : p)
                    floats = floats && double(float(c)) == c;
            std::string out = "OMAMESH1";
            const auto put = [&](const void *data, std::size_t size) { out.append(static_cast<const char *>(data), size); };
            const std::uint64_t counts[3] = {mesh.points.size(), mesh.triangles.size(), floats ? 4u : 8u};
            put(counts, sizeof counts);
            for (const auto &p : mesh.points)
                for (const double c : p) {
                    if (floats) {
                        const float f = float(c);
                        put(&f, sizeof f);
                    } else {
                        put(&c, sizeof c);
                    }
                }
            for (const auto &t : mesh.triangles)
                for (const int i : t) {
                    const std::int32_t v = i;
                    put(&v, sizeof v);
                }
            return out;
        }
        static std::shared_ptr<const meshsolid::Mesh> read(const std::string &bytes) {
            std::uint64_t counts[3];
            if (bytes.size() < 8 + sizeof counts || bytes.compare(0, 8, "OMAMESH1") != 0)
                return nullptr;
            std::memcpy(counts, bytes.data() + 8, sizeof counts);
            const std::uint64_t width = counts[2];
            if ((width != 4 && width != 8) || counts[0] > bytes.size() || counts[1] > bytes.size()
                || bytes.size() != 8 + sizeof counts + counts[0] * 3 * width + counts[1] * 3 * 4)
                return nullptr;
            auto mesh = std::make_shared<meshsolid::Mesh>();
            mesh->points.resize(counts[0]);
            mesh->triangles.resize(counts[1]);
            const char *at = bytes.data() + 8 + sizeof counts;
            for (auto &p : mesh->points)
                for (double &c : p) {
                    if (width == 4) {
                        float f;
                        std::memcpy(&f, at, 4);
                        c = f;
                    } else {
                        std::memcpy(&c, at, 8);
                    }
                    at += width;
                }
            for (auto &t : mesh->triangles)
                for (int &i : t) {
                    std::int32_t v;
                    std::memcpy(&v, at, 4);
                    at += 4;
                    if (v < 0 || std::uint64_t(v) >= counts[0])
                        return nullptr;
                    i = v;
                }
            return mesh;
        }
    };
    BodyId m_lastId = 0;
};

// Each true face is cut into triangles (smooth normals from its own surface, so a cylinder
// reads round); edges and corner points are the shape's real ones, drawn along the same
// triangle points so outlines sit exactly on the faces.
// How close a body's triangles keep to it: a share of its size, within bounds.
static double deflectionFor(const TopoDS_Shape &shape) {
    Bnd_Box box;
    BRepBndLib::Add(shape, box);
    return std::clamp(std::sqrt(box.SquareExtent()) / kDeflectionShare, kDeflectionMin, kDeflectionMax);
}

Mesh HeavyEngine::mesh(BodyId body) const {
    // A body this engine doesn't hold: nothing to draw, said, never a closed app (as Lite). Opening a file saved without
    // its solids listed its bodies by their old numbers until the rebuild made them; the background job drawing the
    // opened bodies asked for one and the app closed (owner, 2026-12-02: "fix the crashes").
    const auto held = m_bodies.find(body);   // one parked on disk read back (and said if it can't be)
    if (held == m_bodies.end()) {
        engineLog("mesh: body %lu isn't held by this engine; nothing drawn for it\n", static_cast<unsigned long>(body));
        return {};
    }
    const TopoDS_Shape &shape = held->second;
    // Test-only (owner, 2026-11-24: fillets, chamfers and a sphere "compared" at the Manifold preview's density, to see
    // where it starts to look smooth): with OMAMAKE_PREVIEW_LOOK set, each body is drawn as a Manifold preview of it
    // would be: cut into triangles at the preview's density (as Thread's quick preview, its round half the body's
    // smallest width), made one Manifold solid and drawn back with its normals (meshOfManifold). Only the look: its
    // edges are where faces fold, its faces aren't the body's, so picking isn't the body's own. Off unless set.
    static const bool previewLook = std::getenv("OMAMAKE_PREVIEW_LOOK") != nullptr;
    if (previewLook) {
        Bnd_Box box;
        BRepBndLib::Add(shape, box);
        double x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        const double r = std::min({x1 - x0, y1 - y0, z1 - z0}) / 2, q = previewDensity();
        const manifold::Manifold solid = manifoldOf(shape, std::max(0.05 / (q * q), r * (1 - std::cos(M_PI / (16 * q)))));
        if (solid.Status() == manifold::Manifold::Error::NoError && solid.NumTri() > 0)
            return meshOfManifold(solid, [](double, double, double) { return false; });
    }
    return meshShape(shape, deflectionFor(shape));
}

// OCC 7.9's cone seam splitter (BRepMesh_ModelPreProcessor.cxx, SeamEdgeAmplifier::splitEdge) tells a seam's two
// sides apart by reading each one's curve at its FirstParameter, against the other's end within 1e-7. An unbounded
// 2D line's FirstParameter is -1e100, so a seam line leaning by even 1e-16 reads about 1e85 there; a bounded one
// leaning more than 1e-7 across its length fails the same test. Either way the sides are swapped, the points it
// adds along the seam land on the far side, the cone's outline crosses itself and the cone is left bare
// (2026-12-08, the tripod knob's fitted hub and rim chamfers; Lite then refused the body). So each cone's seam
// lines are bounded to their edge's own range, and a seam leaning less than 1e-5 mm along the cone is stood
// straight up at its middle, the edge's tolerance raised to cover the shift (said in the log).
static void boundConeSeams(const TopoDS_Shape &shape) {
    BRep_Builder builder;
    for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) {
        // Read and written on the face as stored: on a reversed face OpenCascade hands back the seam's two sides
        // the other way round, and writing them back so swapped them on the body itself (2026-12-08: Heavy's
        // capsks came out 17 mm3 big and vartacap's Fit was refused, 179 % big).
        const TopoDS_Face face = TopoDS::Face(f.Current().Oriented(TopAbs_FORWARD));
        BRepAdaptor_Surface surface(face, false);
        if (surface.GetType() != GeomAbs_Cone)
            continue;
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
            const TopoDS_Edge edge = TopoDS::Edge(e.Current());
            if (edge.Orientation() != TopAbs_FORWARD || !BRep_Tool::IsClosed(edge, face))
                continue;
            try {
                double a0, a1, b0, b1;
                const Handle(Geom2d_Curve) forward = BRep_Tool::CurveOnSurface(edge, face, a0, a1);
                const Handle(Geom2d_Curve) back = BRep_Tool::CurveOnSurface(TopoDS::Edge(edge.Reversed()), face, b0, b1);
                if (forward.IsNull() || back.IsNull() || !forward->IsKind(STANDARD_TYPE(Geom2d_Line)) ||
                    !back->IsKind(STANDARD_TYPE(Geom2d_Line)) || !(a0 < a1) || !(b0 < b1))
                    continue;
                const gp_Pnt2d fs = forward->Value(a0), fe = forward->Value(a1), bs = back->Value(b0), be = back->Value(b1);
                const double lean = std::max(std::abs(fe.X() - fs.X()), std::abs(be.X() - bs.X()));
                // How far round the cone that lean is, at its widest.
                double widest = 0;
                for (const gp_Pnt2d &q : {fs, fe})
                    widest = std::max(widest, std::abs(surface.Cone().RefRadius() + q.Y() * std::sin(surface.Cone().SemiAngle())));
                Handle(Geom2d_Curve) f2, b2;
                double tolerance = BRep_Tool::Tolerance(edge);
                if (lean > 0 && lean * widest < 1e-5) {
                    // Straight up the cone at each side's middle, over the same stretch of the edge.
                    const auto upright = [&](const gp_Pnt2d &s0, const gp_Pnt2d &s1, double t0, double t1) -> Handle(Geom2d_Curve) {
                        const double u = (s0.X() + s1.X()) / 2, dv = (s1.Y() - s0.Y()) / (t1 - t0);
                        // dv is +1 or -1 (checked below), so the line's own parameter is the edge's.
                        return new Geom2d_TrimmedCurve(new Geom2d_Line(gp_Pnt2d(u, s0.Y() - dv * t0), gp_Dir2d(0, dv > 0 ? 1 : -1)), t0, t1);
                    };
                    // Only where the line runs at one rate along v (a cone's seam does): then t maps straight across.
                    if (std::abs(std::abs((fe.Y() - fs.Y()) / (a1 - a0)) - 1) > 1e-9 || std::abs(std::abs((be.Y() - bs.Y()) / (b1 - b0)) - 1) > 1e-9)
                        continue;
                    f2 = upright(fs, fe, a0, a1);
                    b2 = upright(bs, be, b0, b1);
                    tolerance = std::max(tolerance, lean * widest * 1.5);
                    if (lean * widest > 1e-9)
                        engineLog("mesh: a cone's seam leaned %.2e mm round it: stood straight up for the mesher, edge tolerance %.2e mm\n",
                                  lean * widest, tolerance);
                } else {
                    f2 = new Geom2d_TrimmedCurve(forward, a0, a1);
                    b2 = new Geom2d_TrimmedCurve(back, b0, b1);
                }
                builder.UpdateEdge(edge, f2, b2, face, tolerance);
                for (TopExp_Explorer v(edge, TopAbs_VERTEX); v.More(); v.Next())
                    if (BRep_Tool::Tolerance(TopoDS::Vertex(v.Current())) < tolerance)
                        builder.UpdateVertex(TopoDS::Vertex(v.Current()), tolerance);
            } catch (const Standard_Failure &) {
            }
        }
    }
}

// A shape as a Manifold solid: meshed `deflection` close (a copy: the shape itself isn't touched), its faces'
// shared edges' points made one.
static manifold::Manifold manifoldOf(const TopoDS_Shape &shape, double deflection) {
    const TopoDS_Shape own = BRepBuilderAPI_Copy(shape).Shape();
    IMeshTools_Parameters mesher;
    mesher.Deflection = deflection;
    mesher.Angle = kAngle / previewDensity();
    mesher.DeflectionInterior = deflection * kInteriorShare;
    mesher.MinSize = deflection * kInteriorShare;
    mesher.MeshAlgo = IMeshTools_MeshAlgoType_Delabella;
    boundConeSeams(own);
    BRepMesh_IncrementalMesh(own, mesher);
    manifold::MeshGL64 m;
    m.numProp = 3;
    for (TopExp_Explorer e(own, TopAbs_FACE); e.More(); e.Next()) {
        const TopoDS_Face &face = TopoDS::Face(e.Current());
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull())
            return {};
        const gp_Trsf place = loc.Transformation();
        const std::uint64_t base = m.vertProperties.size() / 3;
        for (int i = 1; i <= tri->NbNodes(); ++i) {
            const gp_Pnt p = tri->Node(i).Transformed(place);
            m.vertProperties.insert(m.vertProperties.end(), {p.X(), p.Y(), p.Z()});
        }
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        for (int t = 1; t <= tri->NbTriangles(); ++t) {
            int a, b, c;
            tri->Triangle(t).Get(a, b, c);
            if (reversed)
                std::swap(b, c);
            m.triVerts.insert(m.triVerts.end(), {base + std::uint64_t(a - 1), base + std::uint64_t(b - 1), base + std::uint64_t(c - 1)});
        }
    }
    m.tolerance = deflection * 0.1;
    m.Merge();
    return manifold::Manifold(m);
}

// The thread's triangles as a Manifold solid, turned round if they came out facing in.
static manifold::Manifold manifoldOf(const thread::Triangles &t) {
    manifold::MeshGL64 m;
    m.numProp = 3;
    m.vertProperties = t.points;
    m.triVerts = t.corners;
    manifold::Manifold out(m);
    if (out.Status() != manifold::Manifold::Error::NoError || out.Volume() < 0) {
        for (std::size_t i = 0; i + 2 < m.triVerts.size(); i += 3)
            std::swap(m.triVerts[i + 1], m.triVerts[i + 2]);
        out = manifold::Manifold(m);
    }
    return out;
}

// A Manifold solid drawn: smooth normals (each corner the triangles round its point within 30 degrees of its own,
// by area; Manifold's own CalculateNormals took 1.4 s for 21 000 triangles), triangles on a wall left out, lines
// along its sharp edges (one face for all of it: the quick preview's hover lands on the body's face nearby).
static Mesh meshOfManifold(const manifold::Manifold &solid, const std::function<bool(double, double, double)> &onWall, double sharpDegrees) {
    Mesh out;
    const manifold::MeshGL64 m = solid.GetMeshGL64();
    const std::size_t verts = m.vertProperties.size() / 3, tris = m.triVerts.size() / 3;
    const auto p = [&](std::uint64_t v) { return gp_Pnt(m.vertProperties[v * 3], m.vertProperties[v * 3 + 1], m.vertProperties[v * 3 + 2]); };
    std::vector<gp_Vec> area(tris);         // each triangle's normal, as long as twice its area
    std::vector<gp_Dir> facing(tris);
    std::vector<char> flat(tris, 0);        // no area: no say in a normal
    std::vector<std::uint32_t> start(verts + 1, 0), round;   // the triangles round each point
    for (std::size_t t = 0; t < tris; ++t) {
        const std::uint64_t a = m.triVerts[t * 3], b = m.triVerts[t * 3 + 1], c = m.triVerts[t * 3 + 2];
        area[t] = gp_Vec(p(a), p(b)).Crossed(gp_Vec(p(a), p(c)));
        if (area[t].Magnitude() < 1e-18)
            flat[t] = 1;
        else
            facing[t] = gp_Dir(area[t]);
        for (int k = 0; k < 3; ++k)
            ++start[m.triVerts[t * 3 + std::size_t(k)] + 1];
    }
    for (std::size_t v = 0; v < verts; ++v)
        start[v + 1] += start[v];
    round.resize(start[verts]);
    {
        std::vector<std::uint32_t> fill(start.begin(), start.end() - 1);
        for (std::size_t t = 0; t < tris; ++t)
            for (int k = 0; k < 3; ++k)
                round[fill[m.triVerts[t * 3 + std::size_t(k)]]++] = std::uint32_t(t);
    }
    const double sharp = std::cos(sharpDegrees * M_PI / 180);
    std::vector<std::vector<std::pair<gp_Dir, std::uint32_t>>> made(verts);   // each point's corners so far
    const auto corner = [&](std::uint64_t v, std::size_t t) {
        gp_Vec sum(0, 0, 0);
        for (std::uint32_t i = start[v]; i < start[v + 1]; ++i) {
            const std::uint32_t o = round[i];
            if (!flat[o] && (flat[t] || facing[o].Dot(facing[t]) > sharp))
                sum += area[o];
        }
        const gp_Dir n = sum.Magnitude() > 1e-18 ? gp_Dir(sum) : (flat[t] ? gp_Dir(0, 0, 1) : facing[t]);
        for (const auto &[had, index] : made[v])
            if (had.Dot(n) > 0.99999)
                return index;
        const std::uint32_t index = std::uint32_t(out.positions.size() / 3);
        const gp_Pnt q = p(v);
        out.positions.insert(out.positions.end(), {float(q.X()), float(q.Y()), float(q.Z())});
        out.normals.insert(out.normals.end(), {float(n.X()), float(n.Y()), float(n.Z())});
        made[v].push_back({n, index});
        return index;
    };
    std::vector<char> wall(verts, 2);       // 2: not asked yet
    const auto onWallAt = [&](std::uint64_t v) {
        if (wall[v] == 2) {
            const gp_Pnt q = p(v);
            wall[v] = onWall(q.X(), q.Y(), q.Z()) ? 1 : 0;
        }
        return wall[v] == 1;
    };
    for (std::size_t t = 0; t < tris; ++t) {
        const std::uint64_t a = m.triVerts[t * 3], b = m.triVerts[t * 3 + 1], c = m.triVerts[t * 3 + 2];
        // On the wall: its corners there, and the middle of one of its sides too (a wall's triangles have a side
        // running along it). A flat face's triangle with all three corners on the wall's rim (the ear of a round
        // top) has every side cutting across inside it: it stays (owner, 2026-11-20: Start 1 in, "a huge hole" beside
        // each hole in the preview's top face).
        if (onWallAt(a) && onWallAt(b) && onWallAt(c)) {
            const gp_Pnt pa = p(a), pb = p(b), pc = p(c);
            const auto mid = [&](const gp_Pnt &u, const gp_Pnt &v) { return onWall((u.X() + v.X()) / 2, (u.Y() + v.Y()) / 2, (u.Z() + v.Z()) / 2); };
            if (mid(pa, pb) || mid(pb, pc) || mid(pc, pa))
                continue;
        }
        out.indices.insert(out.indices.end(), {corner(a, t), corner(b, t), corner(c, t)});
        out.triangleFace.push_back(0);
    }
    out.faceCount = 1;
    // Sharp edges: where the two triangles on an edge meet at more than 30 degrees.
    for (std::size_t t = 0; t < tris; ++t)
        for (int e = 0; e < 3; ++e) {
            const std::uint64_t a = m.triVerts[t * 3 + std::size_t(e)], b = m.triVerts[t * 3 + std::size_t(e + 1) % 3];
            if (a > b)
                continue;           // each edge once: from the side that runs it low to high
            for (std::uint32_t i = start[a]; i < start[a + 1]; ++i) {
                const std::uint32_t o = round[i];
                if (o == t)
                    continue;
                bool other = false;
                for (int k = 0; k < 3; ++k)
                    other = other || (m.triVerts[std::size_t(o) * 3 + std::size_t(k)] == b && m.triVerts[std::size_t(o) * 3 + std::size_t(k + 1) % 3] == a);
                if (!other)
                    continue;
                if (!flat[t] && !flat[o] && facing[t].Dot(facing[o]) < sharp && !(onWallAt(a) && onWallAt(b))) {
                    const gp_Pnt x = p(a), y = p(b);
                    out.edges.push_back({float(x.X()), float(x.Y()), float(x.Z()), float(y.X()), float(y.Y()), float(y.Z())});
                }
                break;
            }
        }
    return out;
}

static const char *surfaceName(GeomAbs_SurfaceType type) {
    static const char *names[] = {"plane", "cylinder", "cone", "sphere", "torus", "Bezier surface", "B-spline surface",
                                  "surface of revolution", "surface of extrusion", "offset surface", "other surface"};
    return names[std::clamp(int(type), 0, 10)];
}

// A face neither mesher could cut (2026-11-26: b205d's 0.0066 mm2 flat sliver between a spline wall and its
// neighbours) filled from its outline's points as its neighbours cut them, so the drawing has no hole there (both
// engines draw through meshShape) and Lite's solid closes. One outline only; never quietly: `why` says why not.
static bool fillBareFace(const TopoDS_Face &face, const TopTools_IndexedDataMapOfShapeListOfShape &facesOfEdge,
                         const TopTools_IndexedDataMapOfShapeListOfShape &facesOfVertex, int &made, int &forced, int &found, std::string &why) {
    int wires = 0;
    for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next())
        ++wires;
    if (wires != 1) {
        why = wires ? "it has holes in it" : "it has no outline";
        return false;
    }
    const double close = std::max(Precision::Confusion(), BRep_Tool::Tolerance(face));
    // Each edge's points once (an edge met twice, as on a seam, once), then chained end to end by where their ends
    // meet: the wire's own order and turn aren't trusted (b205d's face 95 came round twice that way).
    std::vector<std::vector<gp_Pnt>> pieces;
    TopTools_IndexedMapOfShape seen;
    for (TopExp_Explorer w(BRepTools::OuterWire(face), TopAbs_EDGE); w.More(); w.Next()) {
        const TopoDS_Edge &edge = TopoDS::Edge(w.Current());
        if (BRep_Tool::Degenerated(edge) || seen.Contains(edge))
            continue;
        seen.Add(edge);
        std::vector<gp_Pnt> points;
        if (const int at = facesOfEdge.FindIndex(edge))
            for (const TopoDS_Shape &other : facesOfEdge(at)) {
                if (other.IsSame(face))
                    continue;
                TopLoc_Location loc;
                const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(other), loc);
                if (tri.IsNull())
                    continue;
                const Handle(Poly_PolygonOnTriangulation) poly = BRep_Tool::PolygonOnTriangulation(edge, tri, loc);
                if (poly.IsNull())
                    continue;
                for (int i = 1; i <= poly->NbNodes(); ++i)
                    points.push_back(tri->Node(poly->Node(i)).Transformed(loc.Transformation()));
                break;
            }
        if (points.empty()) {
            // No neighbour's cut of this edge by its topology (Shape Healing can give a sliver its own copy of an
            // edge it shares in place only): the points that lie on it of the faces holding both its corners, in
            // order along it, between its ends.
            TopoDS_Vertex a, b;
            TopExp::Vertices(edge, a, b, true);
            Standard_Real first, last;
            const Handle(Geom_Curve) curve = BRep_Tool::Curve(edge, first, last);
            std::vector<std::pair<double, gp_Pnt>> on;
            if (!curve.IsNull()) {
                const double near = std::max(1e-4, BRep_Tool::Tolerance(edge));
                Bnd_Box box;
                BRepBndLib::Add(edge, box);
                box.Enlarge(near);
                // Only a face holding both its corners: one beside the sliver, a hair away, isn't its neighbour (b205d:
                // the spline wall's points lie 0.009 mm from the sliver's other edge, inside that edge's tolerance).
                TopTools_IndexedMapOfShape round;
                const int atA = facesOfVertex.FindIndex(a), atB = facesOfVertex.FindIndex(b);
                if (atA && atB)
                    for (const TopoDS_Shape &f : facesOfVertex(atA))
                        if (!f.IsSame(face) && std::any_of(facesOfVertex(atB).cbegin(), facesOfVertex(atB).cend(), [&](const TopoDS_Shape &g) { return g.IsSame(f); }))
                            round.Add(f);
                for (int i = 1; i <= round.Extent(); ++i) {
                    TopLoc_Location loc;
                    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(round(i)), loc);
                    if (tri.IsNull())
                        continue;
                    for (int k = 1; k <= tri->NbNodes(); ++k) {
                        const gp_Pnt q = tri->Node(k).Transformed(loc.Transformation());
                        if (box.IsOut(q))
                            continue;
                        GeomAPI_ProjectPointOnCurve onto(q, curve, first, last);
                        if (onto.NbPoints() && onto.LowerDistance() <= near)
                            on.push_back({onto.LowerDistanceParameter(), q});
                    }
                }
            }
            std::sort(on.begin(), on.end(), [](const auto &x, const auto &y) { return x.first < y.first; });
            const bool forward = edge.Orientation() != TopAbs_REVERSED;
            points.push_back(BRep_Tool::Pnt(forward ? a : b));
            for (const auto &[t, q] : on) {
                (void)t;
                points.push_back(q);
            }
            if (!forward)
                std::reverse(points.begin() + 1, points.end());
            points.push_back(BRep_Tool::Pnt(forward ? b : a));
            found += int(on.size());
        }
        pieces.push_back(std::move(points));
    }
    std::vector<gp_Pnt> loop;
    if (!pieces.empty()) {
        loop = pieces.front();
        std::vector<char> used(pieces.size(), 0);
        used[0] = 1;
        for (std::size_t n = 1; n < pieces.size(); ++n) {
            std::size_t best = 0;
            bool flip = false;
            double nearest = INFINITY;
            for (std::size_t k = 0; k < pieces.size(); ++k) {
                if (used[k])
                    continue;
                const double front = pieces[k].front().Distance(loop.back()), back = pieces[k].back().Distance(loop.back());
                if (std::min(front, back) < nearest)
                    nearest = std::min(front, back), best = k, flip = back < front;
            }
            used[best] = 1;
            std::vector<gp_Pnt> next = pieces[best];
            if (flip)
                std::reverse(next.begin(), next.end());
            for (const gp_Pnt &q : next)
                if (q.Distance(loop.back()) > close)
                    loop.push_back(q);
        }
    }
    while (loop.size() > 1 && loop.back().Distance(loop.front()) <= close)
        loop.pop_back();
    if (loop.size() < 3) {
        why = "its outline has fewer than 3 points";
        return false;
    }
    // Flattened onto the outline's own plane (Newell), then cut by ear clipping.
    gp_XYZ normal(0, 0, 0);
    for (std::size_t i = 0; i < loop.size(); ++i) {
        const gp_XYZ &a = loop[i].XYZ(), &b = loop[(i + 1) % loop.size()].XYZ();
        normal += gp_XYZ((a.Y() - b.Y()) * (a.Z() + b.Z()), (a.Z() - b.Z()) * (a.X() + b.X()), (a.X() - b.X()) * (a.Y() + b.Y()));
    }
    if (normal.Modulus() < 1e-30) {
        why = "its outline encloses no area";
        return false;
    }
    const gp_Dir n(normal);
    const gp_Dir x = std::abs(n.X()) < 0.9 ? n.Crossed(gp::DX()) : n.Crossed(gp::DY());
    const gp_Dir y = n.Crossed(x);
    std::vector<gp_XY> flat;
    for (const gp_Pnt &q : loop)
        flat.emplace_back(q.XYZ().Dot(x.XYZ()), q.XYZ().Dot(y.XYZ()));
    std::vector<int> left(loop.size());
    std::iota(left.begin(), left.end(), 0);
    std::vector<std::array<int, 3>> tris;
    const auto turn = [&](int a, int b, int c) { return (flat[b] - flat[a]).Crossed(flat[c] - flat[a]); };   // > 0: counter-clockwise
    for (int guard = 0; left.size() > 3 && guard < int(loop.size() * loop.size()); ++guard) {
        bool cut = false;
        for (std::size_t i = 0; i < left.size() && !cut; ++i) {
            const int a = left[(i + left.size() - 1) % left.size()], b = left[i], c = left[(i + 1) % left.size()];
            if (turn(a, b, c) <= 0)
                continue;
            bool inside = false;
            for (const int o : left)
                if (o != a && o != b && o != c && turn(a, b, o) >= 0 && turn(b, c, o) >= 0 && turn(c, a, o) >= 0)
                    inside = true;
            if (inside)
                continue;
            tris.push_back({a, b, c});
            left.erase(left.begin() + std::ptrdiff_t(i));
            cut = true;
        }
        if (!cut) {
            // No clean ear: the outline crosses itself as flattened (a sliver narrower than its neighbours' points
            // stray from its straight edges, b205d's face 92: 0.009 mm wide). The least bad ear is taken, so the
            // hole still closes; those triangles fold by about the sliver's width. Counted for the log.
            std::size_t best = 0;
            double most = -INFINITY;
            for (std::size_t i = 0; i < left.size(); ++i) {
                const double t = turn(left[(i + left.size() - 1) % left.size()], left[i], left[(i + 1) % left.size()]);
                if (t > most)
                    most = t, best = i;
            }
            tris.push_back({left[(best + left.size() - 1) % left.size()], left[best], left[(best + 1) % left.size()]});
            left.erase(left.begin() + std::ptrdiff_t(best));
            ++forced;
        }
    }
    if (left.size() != 3) {
        why = "its outline couldn't be cut (" + std::to_string(loop.size()) + " points)";
        return false;
    }
    tris.push_back({left[0], left[1], left[2]});
    // The triangles turned as the surface itself faces (a triangulation is held on the face's own surface, its
    // way out given by the face's orientation when drawn).
    gp_Dir surface = n;
    try {
        Standard_Real u0, u1, v0, v1;
        BRepTools::UVBounds(face, u0, u1, v0, v1);
        BRepAdaptor_Surface s(face, false);
        gp_Pnt p;
        gp_Vec du, dv;
        s.D1((u0 + u1) / 2, (v0 + v1) / 2, p, du, dv);
        if (du.Crossed(dv).Magnitude() > 1e-30)
            surface = gp_Dir(du.Crossed(dv));
        else if (face.Orientation() == TopAbs_REVERSED)
            surface.Reverse();
    } catch (const Standard_Failure &) {
        if (face.Orientation() == TopAbs_REVERSED)
            surface.Reverse();
    }
    const bool flip = surface.Dot(n) < 0;
    const gp_Trsf back = face.Location().Transformation().Inverted();
    Handle(Poly_Triangulation) made_(new Poly_Triangulation(int(loop.size()), int(tris.size()), false));
    for (std::size_t i = 0; i < loop.size(); ++i)
        made_->SetNode(int(i) + 1, loop[i].Transformed(back));
    for (std::size_t t = 0; t < tris.size(); ++t)
        made_->SetTriangle(int(t) + 1, flip ? Poly_Triangle(tris[t][0] + 1, tris[t][2] + 1, tris[t][1] + 1)
                                            : Poly_Triangle(tris[t][0] + 1, tris[t][1] + 1, tris[t][2] + 1));
    BRep_Builder().UpdateFace(face, made_);
    made = int(tris.size());
    return true;
}

// A shape cut into triangles `deflection` close (a piece of a body meshed as the whole body would be: Thread's
// preview, each threaded hole meshed once and moved to the holes like it).
static Mesh meshShape(const TopoDS_Shape &shape, double deflection) {
    Mesh out;
    IMeshTools_Parameters mesher;
    mesher.Deflection = deflection;
    mesher.Angle = kAngle;
    // Inside a face and between points: left alone, a long thread face gets millions of slivers.
    mesher.DeflectionInterior = mesher.Deflection * kInteriorShare;
    mesher.MinSize = mesher.Deflection * kInteriorShare;
    mesher.InParallel = true;
    mesher.MeshAlgo = IMeshTools_MeshAlgoType_Delabella;   // ten times quicker on a face full of holes
    boundConeSeams(shape);
    BRepMesh_IncrementalMesh(shape, mesher);
    // Delabella quietly leaves some faces bare (walls swept from an ellipse arc, as a pushed face of
    // a converted body has): those get the standard mesher, or they'd be missing from the screen.
    // A wall pushed straight from a curve (every spline or ellipse side of an extrude) is one of them:
    // it is straight from end to end, so triangles between its edges' points are already as close to it
    // as those points are to the curve. Checking inside it as well filled a 40 ft spline gear's 44
    // walls with half a million triangles and took 7 s (0.05 s and 2,480 triangles without). So such a
    // wall is meshed from its edges' points alone, as OpenCascade meshes a plane: even unchecked, its
    // own mesher first estimated the surface at every knot of the curve, 9.5 s for one wall of a
    // 4,096-pole projected curve (2026-11-12; 0.00 s this way, every triangle within 0.002 mm of it).
    struct Walls : IMeshTools_MeshAlgoFactory {
        Handle(IMeshTools_MeshAlgoFactory) usual = new BRepMesh_MeshAlgoFactory;
        Handle(IMeshTools_MeshAlgo) GetAlgo(const GeomAbs_SurfaceType type, const IMeshTools_Parameters &p) const override {
            return type == GeomAbs_SurfaceOfExtrusion ? Handle(IMeshTools_MeshAlgo)(new BRepMesh_DelaunayBaseMeshAlgo) : usual->GetAlgo(type, p);
        }
    };
    mesher.MeshAlgo = IMeshTools_MeshAlgoType_Watson;
    for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next()) {
        const TopoDS_Face &face = TopoDS::Face(e.Current());
        TopLoc_Location loc;
        if (!BRep_Tool::Triangulation(face, loc).IsNull())
            continue;
        IMeshTools_Parameters own = mesher;
        own.ControlSurfaceDeflection = BRepAdaptor_Surface(face).GetType() != GeomAbs_SurfaceOfExtrusion;
        Handle(BRepMesh_Context) context = new BRepMesh_Context(own.MeshAlgo);
        context->SetFaceDiscret(new BRepMesh_FaceDiscret(new Walls));
        BRepMesh_IncrementalMesh one;
        one.SetShape(face);
        one.ChangeParameters() = own;
        one.Perform(context);
    }
    // Still bare after both meshers: filled from its outline (fillBareFace), and said, never left a quiet hole.
    // So is a flat face whose triangles leave out points of its own outline (b205d, 2026-11-26: a 0.3 mm
    // wide flat whose curved edge strays across its straight one; 3 triangles skipped 3 of the curve's points
    // and left a sliver hole beside the cone next to it). A curved face that does so is said, not refilled
    // (its outline alone isn't its shape).
    {
        TopTools_IndexedDataMapOfShapeListOfShape facesOfEdge, facesOfVertex;
        bool mapped = false;
        int number = 0;
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next(), ++number) {
            const TopoDS_Face &face = TopoDS::Face(e.Current());
            TopLoc_Location loc;
            const Handle(Poly_Triangulation) has = BRep_Tool::Triangulation(face, loc);
            int skipped = 0;
            if (!has.IsNull()) {
                std::vector<char> used(std::size_t(has->NbNodes()) + 1, 0);
                for (int t = 1; t <= has->NbTriangles(); ++t) {
                    int a, b, c;
                    has->Triangle(t).Get(a, b, c);
                    used[std::size_t(a)] = used[std::size_t(b)] = used[std::size_t(c)] = 1;
                }
                for (TopExp_Explorer x(face, TopAbs_EDGE); x.More(); x.Next()) {
                    const Handle(Poly_PolygonOnTriangulation) poly = BRep_Tool::PolygonOnTriangulation(TopoDS::Edge(x.Current()), has, loc);
                    if (!poly.IsNull())
                        for (int i = 1; i <= poly->NbNodes(); ++i)
                            if (poly->Node(i) >= 1 && poly->Node(i) <= has->NbNodes() && !used[std::size_t(poly->Node(i))])
                                ++skipped, used[std::size_t(poly->Node(i))] = 1;
                }
                if (!skipped)
                    continue;
                if (BRepAdaptor_Surface(face, false).GetType() != GeomAbs_Plane) {
                    GProp_GProps props;
                    BRepGProp::SurfaceProperties(face, props);
                    engineLog("mesh: face %d (%s, %.3g mm2): its %d triangle(s) leave out %d point(s) of its own outline: LEFT AS CUT (a sliver hole in the drawing beside it)\n",
                              number, surfaceName(BRepAdaptor_Surface(face, false).GetType()), std::abs(props.Mass()), has->NbTriangles(), skipped);
                    continue;
                }
            }
            if (!mapped) {
                TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, facesOfEdge);
                TopExp::MapShapesAndAncestors(shape, TopAbs_VERTEX, TopAbs_FACE, facesOfVertex);
                mapped = true;
            }
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props);
            int made = 0, forced = 0, found = 0;
            std::string why;
            const bool filled = fillBareFace(face, facesOfEdge, facesOfVertex, made, forced, found, why);
            const std::string was = has.IsNull() ? std::string("cut by neither mesher") : std::to_string(has->NbTriangles()) + " triangle(s) left out " + std::to_string(skipped) + " point(s) of its own outline";
            engineLog("mesh: face %d (%s, %.3g mm2) %s: %s\n", number,
                      surfaceName(BRepAdaptor_Surface(face).GetType()), std::abs(props.Mass()), was.c_str(),
                      filled ? ("filled from its outline, " + std::to_string(made) + " triangle(s)" +
                                (forced ? ", " + std::to_string(forced) + " of them across a self-crossing outline (they fold by about the face's width)" : std::string()) +
                                (found ? ", " + std::to_string(found) + " outline point(s) found on its edges by place (no shared edge)" : std::string())).c_str() : ("LEFT BARE (a hole in the drawing): " + why).c_str());
        }
    }

    for (int k = 0; k < 3; ++k) {
        out.min[k] = INFINITY;
        out.max[k] = -INFINITY;
    }

    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    out.faceCount = std::uint32_t(faces.Extent());
    for (int f = 1; f <= faces.Extent(); ++f) {
        const TopoDS_Face &face = TopoDS::Face(faces(f));
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull())
            continue;
        if (!tri->HasNormals())
            BRepLib_ToolTriangulatedShape::ComputeNormals(face, tri);
        const gp_Trsf place = loc.Transformation();
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        const std::uint32_t base = std::uint32_t(out.positions.size() / 3);
        for (int i = 1; i <= tri->NbNodes(); ++i) {
            const gp_Pnt p = tri->Node(i).Transformed(place);
            gp_Dir n = tri->Normal(i).Transformed(place);
            if (reversed)
                n.Reverse();
            const double xyz[3] = {p.X(), p.Y(), p.Z()};
            for (int c = 0; c < 3; ++c) {
                out.positions.push_back(float(xyz[c]));
                out.min[c] = std::min(out.min[c], float(xyz[c]));
                out.max[c] = std::max(out.max[c], float(xyz[c]));
            }
            out.normals.insert(out.normals.end(), {float(n.X()), float(n.Y()), float(n.Z())});
        }
        for (int t = 1; t <= tri->NbTriangles(); ++t) {
            int a, b, c;
            tri->Triangle(t).Get(a, b, c);
            if (reversed)
                std::swap(b, c);
            out.indices.insert(out.indices.end(), {base + a - 1, base + b - 1, base + c - 1});
            out.triangleFace.push_back(std::uint32_t(f - 1));
        }
    }
    if (out.positions.empty())
        for (int k = 0; k < 3; ++k)
            out.min[k] = out.max[k] = 0;

    TopTools_IndexedMapOfShape seams;
    for (const ShownEdge &shown : shownEdges(shape, seams)) {
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(shown.face, loc);
        const gp_Trsf place = loc.Transformation();
        // Its parts' points one after another (an edge cut only where a seam ends on it is drawn as one line).
        std::vector<float> line;
        for (const TopoDS_Edge &piece : shown.pieces) {
            const Handle(Poly_PolygonOnTriangulation) poly = BRep_Tool::PolygonOnTriangulation(piece, tri, loc);
            if (poly.IsNull())
                continue;
            std::vector<gp_Pnt> run;
            for (int i = 1; i <= poly->NbNodes(); ++i)
                run.push_back(tri->Node(poly->Node(i)).Transformed(place));
            if (!line.empty() && run.size() > 1) {
                // The part goes on at whichever end of the line it meets: at the head, the line so far is turned round
                // first (a chain turned round is still one chain). Only the first part's way round was checked before,
                // and only when the line held its points alone: a two-start thread's crest rim, cut where the seam
                // meets it, was drawn from the seam down, then 7.4 mm back up, its 0.3 mm past the seam never drawn
                // (owner, 2026-12-02: the thread tests, 0.109 mm off Lite).
                const auto at = [&](std::size_t k) { return gp_Pnt(line[k], line[k + 1], line[k + 2]); };
                const gp_Pnt head = at(0), tail = at(line.size() - 3);
                if (std::min(head.Distance(run.front()), head.Distance(run.back())) < std::min(tail.Distance(run.front()), tail.Distance(run.back()))) {
                    std::vector<float> turned;
                    for (std::size_t k = line.size(); k >= 3; k -= 3)
                        turned.insert(turned.end(), line.begin() + long(k) - 3, line.begin() + long(k));
                    line.swap(turned);
                }
                const gp_Pnt last = at(line.size() - 3);
                if (last.Distance(run.back()) < last.Distance(run.front()))
                    std::reverse(run.begin(), run.end());
                run.erase(run.begin());    // the point they share, once
            }
            for (const gp_Pnt &p : run)
                line.insert(line.end(), {float(p.X()), float(p.Y()), float(p.Z())});
        }
        for (std::size_t i = 3; i < line.size(); i += 3)
            out.edgeLines.insert(out.edgeLines.end(), line.begin() + long(i) - 3, line.begin() + long(i) + 3);
        out.edges.push_back(std::move(line));
    }
    for (const TopoDS_Vertex &corner : shownCorners(shape, seams)) {
        const gp_Pnt p = BRep_Tool::Pnt(corner);
        out.points.insert(out.points.end(), {float(p.X()), float(p.Y()), float(p.Z())});
    }
    return out;
}

} // namespace


namespace {
// A shape the Heavy engine holds, mended if it must be and cut into triangles for Lite (Import STEP for Lite, and a
// Heavy-saved solid opened in Lite: one way for both).
bool shapeTriangles(TopoDS_Shape shape, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage,
                    const char *what, const std::vector<FitThread> *threads = nullptr, double deflection = 0);
} // namespace

bool stepTriangles(const std::string &path, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage,
                   std::string *exact) {
    out = {};
    TopoDS_Shape shape;
    try {
        HeavyEngine reader;
        const BodyId body = reader.importStep(path, why, stage);
        if (!body)
            return false;
        shape = reader.shapeOf(body);
        if (exact)
            *exact = reader.saveBody(body);
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
    if (!shapeTriangles(std::move(shape), out, why, stage, "STEP for Lite"))
        return false;
    giveMemoryBack("STEP read for Lite");   // OpenCascade's shape is gone: its memory back to the system
    return true;
}

std::string meshSourceBytes(const std::vector<double> &points, const std::vector<std::uint64_t> &corners) {
    meshsolid::Mesh mesh;
    mesh.points.reserve(points.size() / 3);
    for (std::size_t i = 0; i + 2 < points.size(); i += 3)
        mesh.points.push_back({points[i], points[i + 1], points[i + 2]});
    mesh.triangles.reserve(corners.size() / 3);
    for (std::size_t i = 0; i + 2 < corners.size(); i += 3)
        mesh.triangles.push_back({int(corners[i]), int(corners[i + 1]), int(corners[i + 2])});
    return HeavyEngine::writeSource(mesh);
}

bool meshSourceRead(const std::string &bytes, std::vector<double> &points, std::vector<std::uint64_t> &corners) {
    const auto mesh = HeavyEngine::readSource(bytes);
    if (!mesh)
        return false;
    points.clear();
    corners.clear();
    points.reserve(mesh->points.size() * 3);
    for (const auto &p : mesh->points)
        points.insert(points.end(), p.begin(), p.end());
    corners.reserve(mesh->triangles.size() * 3);
    for (const auto &tri : mesh->triangles)
        for (const int i : tri)
            corners.push_back(std::uint64_t(i));
    return true;
}

bool fitTriangles(const std::vector<double> &points, const std::vector<std::uint64_t> &corners, double share, MeshStyle style,
                  FacedTriangles &out, FitResult &result, std::string &why, const std::function<void(const char *)> &stage,
                  std::string *exact, std::vector<FitThreadBuild> *liteBuilds) {
    out = {};
    if (liteBuilds)
        liteBuilds->clear();
    TopoDS_Shape shape;
    try {
        // Points joined by position (as meshsolid::read and fromShape hand them): Fit finds its curves from the
        // triangles round each point.
        meshsolid::Mesh mesh;
        std::map<std::array<double, 3>, int> seen;
        std::vector<int> number(points.size() / 3);
        for (std::size_t v = 0; v < number.size(); ++v) {
            const std::array<double, 3> p{points[v * 3], points[v * 3 + 1], points[v * 3 + 2]};
            const auto [it, added] = seen.emplace(p, int(mesh.points.size()));
            if (added)
                mesh.points.push_back(p);
            number[v] = it->second;
        }
        seen.clear();
        for (std::size_t k = 0; k + 2 < corners.size(); k += 3)
            mesh.triangles.push_back({number[corners[k]], number[corners[k + 1]], number[corners[k + 2]]});
        HeavyEngine fitter;
        fitter.m_liteBuilds = liteBuilds;
        const BodyId body = fitter.fitMesh(mesh, share, style, result, why, stage);
        if (!body)
            return false;
        shape = fitter.shapeOf(body);
        // The plain wall alone isn't the finished part when Lite builds the threads: no exact solid kept for it.
        if (exact)
            *exact = liteBuilds && !liteBuilds->empty() ? std::string() : fitter.saveBody(body);
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
    if (!shapeTriangles(std::move(shape), out, why, stage, "fitted solid for Lite", &result.threads))
        return false;
    giveMemoryBack("Fit Curved Surfaces for Lite");
    return true;
}

// Delete Edge for Lite (2026-12-11): the Heavy engine's own Delete Edge (deleteedge.h) on the body's exact solid, the
// result cut into triangles as Import STEP's, each knowing its face, and saved as the Heavy engine saves it (`exact`).
bool deleteEdgesTriangles(const std::string &bytes, const std::vector<std::array<double, 3>> &at, FacedTriangles &out, std::string &exact,
                          std::string &why, std::string &log, const std::function<void(const char *)> &stage) {
    out = {};
    TopoDS_Shape shape;
    try {
        stage("Reading the exact solid");
        HeavyEngine engine;
        const BodyId body = engine.loadBody(bytes);
        if (!body) {
            why = "The body's exact solid couldn't be read.";
            return false;
        }
        stage("Joining the faces");
        const BodyId made = engine.deleteEdges(body, at, why, log);
        if (!made)
            return false;
        exact = engine.saveBody(made);
        shape = engine.shapeOf(made);
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
    if (!shapeTriangles(std::move(shape), out, why, stage, "deleted edges for Lite"))
        return false;
    giveMemoryBack("deleted edges for Lite");
    return true;
}

bool filletCornerTriangles(const std::vector<double> &points, const std::vector<std::uint64_t> &corners, const std::vector<CornerRound> &rounds,
                           const std::array<double, 6> &keep, double deflection, FacedTriangles &out, std::string &why, std::string &log) {
    out = {};
    TopoDS_Shape shape;
    char line[256];
    const auto t0 = std::chrono::steady_clock::now();
    double tSew = 0, tFillet = 0, tCut = 0;
    const auto ms = [&] { return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(); };
    try {
        // The piece as a solid: each triangle a flat face, sewn, the faces on one plane joined into one.
        BRepBuilderAPI_Sewing sew(1e-6);
        const auto at = [&](std::uint64_t i) { return gp_Pnt(points[3 * i], points[3 * i + 1], points[3 * i + 2]); };
        for (std::size_t t = 0; t + 2 < corners.size(); t += 3) {
            const gp_Pnt a = at(corners[t]), b = at(corners[t + 1]), c = at(corners[t + 2]);
            if (a.Distance(b) < 1e-9 || b.Distance(c) < 1e-9 || c.Distance(a) < 1e-9)
                continue;
            BRepBuilderAPI_MakePolygon poly(a, b, c, true);
            if (!poly.IsDone())
                continue;
            BRepBuilderAPI_MakeFace face(poly.Wire(), true);
            if (face.IsDone())
                sew.Add(face.Face());
        }
        sew.Perform();
        TopoDS_Shell shell;
        for (TopExp_Explorer e(sew.SewedShape(), TopAbs_SHELL); e.More(); e.Next()) {
            shell = TopoDS::Shell(e.Current());
            break;
        }
        if (shell.IsNull()) {
            why = "the piece round the corner didn't sew into one closed skin";
            return false;
        }
        BRepBuilderAPI_MakeSolid solid(shell);
        if (!solid.IsDone()) {
            why = "the piece round the corner isn't a closed solid";
            return false;
        }
        ShapeUpgrade_UnifySameDomain unify(solid.Solid(), true, true, false);
        unify.Build();
        TopoDS_Shape piece = unify.Shape();
        GProp_GProps g;
        BRepGProp::VolumeProperties(piece, g);
        if (g.Mass() < 0)
            piece.Reverse();
        if (!BRepCheck_Analyzer(piece).IsValid()) {
            why = "the piece round the corner fails OpenCascade's check";
            return false;
        }
        tSew = ms();
        // Each round's edge: the piece's straight edge lying along its line.
        BRepFilletAPI_MakeFillet fillet(piece);
        int added = 0;
        for (const CornerRound &r : rounds) {
            const gp_Pnt a(r.a[0], r.a[1], r.a[2]), b(r.b[0], r.b[1], r.b[2]);
            const gp_Vec along(a, b);
            if (along.Magnitude() < 1e-9)
                continue;
            const gp_Dir d(along);
            const auto off = [&](const gp_Pnt &p) { return gp_Vec(a, p).Crossed(gp_Vec(d)).Magnitude(); };
            TopoDS_Edge best;
            double bestLength = 0;
            for (TopExp_Explorer e(piece, TopAbs_EDGE); e.More(); e.Next()) {
                const TopoDS_Edge &edge = TopoDS::Edge(e.Current());
                TopoDS_Vertex v0, v1;
                TopExp::Vertices(edge, v0, v1);
                if (v0.IsNull() || v1.IsNull())
                    continue;
                const gp_Pnt p0 = BRep_Tool::Pnt(v0), p1 = BRep_Tool::Pnt(v1);
                if (off(p0) > 1e-5 || off(p1) > 1e-5 || BRepAdaptor_Curve(edge).GetType() != GeomAbs_Line)
                    continue;
                if (p0.Distance(p1) > bestLength)
                    best = edge, bestLength = p0.Distance(p1);
            }
            if (best.IsNull()) {
                why = "an edge to round isn't in the piece round the corner";
                return false;
            }
            fillet.Add(r.r, best);
            ++added;
        }
        if (!added) {
            why = "no edge to round in the piece round the corner";
            return false;
        }
        fillet.Build();
        if (!fillet.IsDone()) {
            why = "OpenCascade's Fillet failed on the piece round the corner";
            return false;
        }
        const TopoDS_Shape rounded = fillet.Shape();
        tFillet = ms();
        const TopoDS_Shape box = BRepPrimAPI_MakeBox(gp_Pnt(keep[0], keep[1], keep[2]), gp_Pnt(keep[3], keep[4], keep[5])).Shape();
        BRepAlgoAPI_Common common(rounded, box);
        if (!common.IsDone() || common.Shape().IsNull()) {
            why = "the rounded piece couldn't be cut to the corner's box";
            return false;
        }
        shape = common.Shape();
        tCut = ms();
        int patches = 0, faces = 0;
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next(), ++faces)
            if (BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType() >= GeomAbs_BezierSurface)
                ++patches;
        std::snprintf(line, sizeof line, "fillet corner: %d edge(s) rounded by OpenCascade; %d faces kept, %d corner patch(es)\n", added, faces, patches);
        log += line;
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
    if (!shapeTriangles(std::move(shape), out, why, [](const char *) {}, "fillet corner for Lite", nullptr, deflection))
        return false;
    std::snprintf(line, sizeof line, "fillet corner: %zu triangles in; sewn %.1f ms, rounded %.1f, cut %.1f, triangles %.1f\n", corners.size() / 3, tSew,
                  tFillet - tSew, tCut - tFillet, ms() - tCut);
    log += line;
    return true;
}

bool exactTriangles(const std::string &bytes, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage) {
    out = {};
    TopoDS_Shape shape;
    try {
        stage("Reading the exact solid");
        HeavyEngine reader;
        const BodyId body = reader.loadBody(bytes);
        if (!body) {
            why = "The saved body isn't an exact solid the Heavy engine can read.";
            return false;
        }
        shape = reader.shapeOf(body);
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        return false;
    }
    if (!shapeTriangles(std::move(shape), out, why, stage, "exact solid for Lite"))
        return false;
    giveMemoryBack("exact solid read for Lite");
    return true;
}

namespace {
// A face's B-spline surface as spline::Patch bytes (its poles placed where the face is), or empty when it isn't one.
std::string splineBytesOf(const TopoDS_Face &face) {
    // The adaptor's B-spline: under any trimming, already placed where the face is.
    const BRepAdaptor_Surface adaptor(face);
    if (adaptor.GetType() != GeomAbs_BSplineSurface)
        return {};
    Handle(Geom_BSplineSurface) b = adaptor.BSpline();
    if (b.IsNull())
        return {};
    b = Handle(Geom_BSplineSurface)::DownCast(b->Copy());
    if (b->IsUPeriodic())
        b->SetUNotPeriodic();
    if (b->IsVPeriodic())
        b->SetVNotPeriodic();
    spline::Patch p;
    p.degU = b->UDegree(), p.degV = b->VDegree(), p.nU = b->NbUPoles(), p.nV = b->NbVPoles();
    if (p.degU > 25 || p.degV > 25)   // OpenCascade's own most
        return {};
    const TColStd_Array1OfReal &ku = b->UKnotSequence(), &kv = b->VKnotSequence();
    for (int i = ku.Lower(); i <= ku.Upper(); ++i)
        p.knotsU.push_back(ku(i));
    for (int i = kv.Lower(); i <= kv.Upper(); ++i)
        p.knotsV.push_back(kv(i));
    double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
    for (int i = 1; i <= p.nU; ++i)
        for (int j = 1; j <= p.nV; ++j) {
            const gp_Pnt q = b->Pole(i, j);
            p.poles.push_back({q.X(), q.Y(), q.Z(), b->Weight(i, j)});
            for (int k = 0; k < 3; ++k)
                lo[k] = std::min(lo[k], q.Coord(k + 1)), hi[k] = std::max(hi[k], q.Coord(k + 1));
        }
    p.size = std::sqrt((hi[0] - lo[0]) * (hi[0] - lo[0]) + (hi[1] - lo[1]) * (hi[1] - lo[1]) + (hi[2] - lo[2]) * (hi[2] - lo[2]));
    BRepTools::UVBounds(face, p.u0, p.u1, p.v0, p.v1);
    p.flip = face.Orientation() == TopAbs_REVERSED;
    p.gap = BRep_Tool::Tolerance(face);
    for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next())
        p.gap = std::max(p.gap, BRep_Tool::Tolerance(TopoDS::Edge(e.Current())));
    return p.valid() ? p.bytes() : std::string();
}

bool shapeTriangles(TopoDS_Shape shape, FacedTriangles &out, std::string &why, const std::function<void(const char *)> &stage,
                    const char *what, const std::vector<FitThread> *threads, double deflection) {
    // A saved solid opened by Lite (not a STEP file: its spline faces are left as they are, no slower to open).
    const bool exactSolid = std::strcmp(what, "exact solid for Lite") == 0;
    const bool cornerPiece = std::strcmp(what, "fillet corner for Lite") == 0;
    out = {};
    try {
        // A body OpenCascade's own check finds fault with is put right as the Heavy engine puts it right before its
        // first join or cut (`mended`: Shape Healing, never past the body's own tolerance). Heavy draws a damaged
        // face as it is and mends at the first operation; Lite needs a closed solid at once, so it mends here
        // (2026-11-26: b205d, a Fusion export with damaged spline walls, left 25 open edges in Lite's triangles).
        if (!std::getenv("OMAMAKE_TRY_NO_MEND") && !soundSolid(shape)) {
            std::string how;
            const TopoDS_Shape fixed = mended(shape, how);
            engineLog("engine: %s: the solid fails OpenCascade's check; %s\n", what,
                      fixed.IsNull() ? "Shape Healing couldn't put it right within its own tolerance (used as it is)" : how.c_str());
            if (!fixed.IsNull())
                shape = fixed;
        }
        stage("Making the triangles");
        // Cut as the Heavy engine draws it (its steps, and its fallbacks for faces the quick mesher leaves bare),
        // then each face's triangles read back in full precision.
        if (deflection > 0) {
            // As finely as the caller's own facets (Fillet's corners for Lite: Lite's rounds' steps), quickly.
            IMeshTools_Parameters mesher;
            mesher.Deflection = deflection;
            mesher.Angle = 0.2;
            mesher.DeflectionInterior = deflection * kInteriorShare;
            mesher.MinSize = deflection * kInteriorShare;
            BRepMesh_IncrementalMesh(shape, mesher);
        } else
            meshShape(shape, deflectionFor(shape));
        std::uint32_t faceNumber = 0;
        for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next(), ++faceNumber) {
            const TopoDS_Face &face = TopoDS::Face(e.Current());
            TopLoc_Location loc;
            const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
            if (tri.IsNull()) {   // never quietly: the solid then has a hole there
                engineLog("engine: %s: face %u (%s) has no triangles: neither mesher could cut it\n", what, faceNumber,
                          surfaceName(BRepAdaptor_Surface(face).GetType()));
                continue;
            }
            const gp_Trsf place = loc.Transformation();
            const std::uint64_t base = out.points.size() / 3;
            for (int i = 1; i <= tri->NbNodes(); ++i) {
                const gp_Pnt p = tri->Node(i).Transformed(place);
                out.points.insert(out.points.end(), {p.X(), p.Y(), p.Z()});
            }
            const bool reversed = face.Orientation() == TopAbs_REVERSED;
            for (int t = 1; t <= tri->NbTriangles(); ++t) {
                int a, b, c;
                tri->Triangle(t).Get(a, b, c);
                if (reversed)
                    std::swap(b, c);
                out.corners.insert(out.corners.end(), {base + std::uint64_t(a - 1), base + std::uint64_t(b - 1), base + std::uint64_t(c - 1)});
                out.face.push_back(faceNumber);
            }
            out.surfaces.resize(faceNumber + 1);
            out.surfaces[faceNumber] = exactSurfaceOf(face);
            // A face's own NURBS surface for Lite: Fillet's corner patches (2026-12-11), and since 2026-12-28 every
            // B-spline face (a STEP file's, a saved exact solid's), so Lite keeps it exactly and writes it again as
            // it is (the speaker's 39 B-spline faces had come into Lite unmarked: its export fell back to Heavy).
            if (out.surfaces[faceNumber].kind == ExactSurface::Other) {
                out.splines.resize(faceNumber + 1);
                out.splines[faceNumber] = splineBytesOf(face);
                if (out.splines[faceNumber].empty() && cornerPiece) {
                    const BRepAdaptor_Surface a(face);
                    const bool bs = a.GetType() == GeomAbs_BSplineSurface;
                    engineLog("engine: %s: face %u (%s, degrees %d x %d, %d x %d poles) is no B-spline Lite can mark; drawn from its triangles\n",
                              what, faceNumber, surfaceName(a.GetType()), bs ? a.UDegree() : 0, bs ? a.VDegree() : 0, bs ? a.NbUPoles() : 0,
                              bs ? a.NbVPoles() : 0);
                }
            }
            // Fit's threads (2026-12-06): a flank told as the screw it is about its thread's own axis and lead, so
            // Lite marks it a Helix as its own Thread tool's (and knows it a thread's when clicked).
            if (threads && out.surfaces[faceNumber].kind == ExactSurface::Other) {
                const std::vector<std::array<double, 6>> pts = sampleFacePoints(face, true);
                bool screwed = false;
                for (const FitThread &t : *threads) {
                    ExactSurface screw;
                    if (t.lead > 0 && screwAbout(pts, t.at, t.along, t.lead, 1e-5, screw)) {
                        out.surfaces[faceNumber] = screw, screwed = true;
                        break;
                    }
                }
                // A crest or root strip the Thread tool left a spline on its cylinder: the cylinder it lies on.
                if (!screwed) {
                    const ExactSurface plain = recognizeSurface(pts, 1e-5, 1e-5);
                    if (plain.kind <= ExactSurface::Torus)
                        out.surfaces[faceNumber] = plain;
                    else {   // never silent: which face stays unknown to Lite, and how near each thread's screw it came
                        Bnd_Box box;
                        BRepBndLib::Add(face, box);
                        std::string near;
                        for (const FitThread &t : *threads) {
                            ExactSurface screw;
                            double worst = -1;
                            screwAbout(pts, t.at, t.along, t.lead, 1e-5, screw, &worst);
                            const gp_Pnt o(t.at[0], t.at[1], t.at[2]);
                            const gp_Vec d = gp_Vec(t.along[0], t.along[1], t.along[2]).Normalized();
                            double rLo = 1e9, rHi = 0;
                            for (const auto &q : pts) {
                                const gp_Vec v(o, gp_Pnt(q[0], q[1], q[2]));
                                const double r = (v - d * v.Dot(d)).Magnitude();
                                rLo = std::min(rLo, r), rHi = std::max(rHi, r);
                            }
                            char b[128];
                            std::snprintf(b, sizeof b, " %.2g [r %.3f-%.3f; thread %.3f-%.3f]", worst, rLo, rHi, std::min(t.wall, t.teeth), std::max(t.wall, t.teeth));
                            near += b;
                        }
                        const gp_Pnt mid((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
                        engineLog("engine: Fit's face %d (%d points, around (%.3f %.3f %.3f)) is no screw of a thread and no plain surface: "
                                  "Lite won't know it; off each thread's screw by (rad, -1 a plain turn):%s\n",
                                  faceNumber, int(pts.size()), mid.X(), mid.Y(), mid.Z(), near.c_str());
                    }
                }
            } else if (!threads && exactSolid && out.surfaces[faceNumber].kind == ExactSurface::Other) {
                // A saved solid opened by Lite (2026-12-08): no thread list with it, and its thread's flanks (OpenCascade's
                // splines) stayed unknown to Lite, every one "other" where the Heavy engine names them helical (the Tr10
                // knob opened with no thread tags at all). Named from points on it as the Heavy engine names its own faces
                // (Document::exactShapeNamed, recognizeSurface), to 0.00001 mm and rad.
                const std::vector<std::array<double, 6>> pts = sampleFacePoints(face, true);
                const ExactSurface named = pts.size() >= 12 ? recognizeSurface(pts, 1e-5, 1e-5) : ExactSurface();
                if (named.kind != ExactSurface::Other && named.kind != ExactSurface::Spline)
                    out.surfaces[faceNumber] = named;
                else {   // never silent
                    Bnd_Box box;
                    BRepBndLib::Add(face, box);
                    const gp_Pnt mid((box.CornerMin().XYZ() + box.CornerMax().XYZ()) / 2);
                    engineLog("engine: %s: face %d (%d points, around (%.3f %.3f %.3f)) is no surface Lite marks; Lite draws it from its triangles\n",
                              what, faceNumber, int(pts.size()), mid.X(), mid.Y(), mid.Z());
                }
            }
        }
    } catch (const Standard_Failure &failure) {
        why = failure.GetMessageString();
        out = {};
        return false;
    }
    shape.Nullify();
    if (out.face.empty()) {
        why = std::string(what).rfind("STEP", 0) == 0 ? "That STEP file holds no faces." : "The saved solid holds no faces.";
        return false;
    }
    return true;
}

} // namespace

std::unique_ptr<GeometryEngine> makeHeavyEngine() {
    return std::make_unique<HeavyEngine>();
}

} // namespace omamake
