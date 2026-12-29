// compare <heavy.step> <lite.step> : how far two engines' exports of the same design are apart (test only).
// One line: each file's volume, area, faces by surface type, box and validity, then how far apart the two surfaces
// lie: points spread over each one's faces (from its mesh), each point's distance to the other shape; the largest and
// the mean, both ways. That says how much the shape differs and where, not only whether totals match. (A boolean
// Common or Cut can't do it: two copies of one shape lying exactly on each other is what it fails on.)
// Build: see tests/parity/README.md.
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <TopoDS_Face.hxx>
#include <vector>
#include <thread>
#include <algorithm>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <STEPControl_Reader.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Shape.hxx>

#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <map>
#include <string>

static TopoDS_Shape load(const char *path) {
    STEPControl_Reader r;
    if (r.ReadFile(path) != IFSelect_RetDone)
        return {};
    r.TransferRoots();
    return r.OneShape();
}

static double volumeOf(const TopoDS_Shape &s) { GProp_GProps p; BRepGProp::VolumeProperties(s, p); return p.Mass(); }
static double areaOf(const TopoDS_Shape &s) { GProp_GProps p; BRepGProp::SurfaceProperties(s, p); return p.Mass(); }

static std::string facesOf(const TopoDS_Shape &s) {
    static const char *names[] = {"plane", "cyl", "cone", "sphere", "torus", "bezier", "bspline", "revol", "extru", "offset", "other"};
    std::map<int, int> n;
    int total = 0;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next(), ++total)
        ++n[int(BRepAdaptor_Surface(TopoDS::Face(e.Current()), false).GetType())];
    std::string out = std::to_string(total) + " (";
    for (auto [k, v] : n)
        out += std::string(names[std::min(k, 10)]) + " " + std::to_string(v) + ", ";
    if (!n.empty())
        out.resize(out.size() - 2);
    return out + ")";
}

// Points on `s`'s faces: its mesh's corners, at most `most`, spread evenly over the list.
static std::vector<gp_Pnt> pointsOn(const TopoDS_Shape &s, size_t most) {
    BRepMesh_IncrementalMesh(s, 0.05, false, 0.3, true);
    std::vector<gp_Pnt> all;
    for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) {
        TopLoc_Location loc;
        const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(e.Current()), loc);
        if (tri.IsNull())
            continue;
        for (int i = 1; i <= tri->NbNodes(); ++i)
            all.push_back(tri->Node(i).Transformed(loc.Transformation()));
    }
    if (all.size() <= most)
        return all;
    std::vector<gp_Pnt> out;
    for (size_t i = 0; i < most; ++i)
        out.push_back(all[i * all.size() / most]);
    return out;
}

// Each point's distance to `to`'s surface (its shells, not the solid: a point inside it is not 0 away): the largest
// (and where), the mean. Spread over the processor's cores, each with its own distance finder.
struct Apart { double most = 0, mean = 0; gp_Pnt at; size_t n = 0; bool ok = true; std::vector<std::pair<double, gp_Pnt>> far; };
static constexpr double kFar = 0.01;   // mm: summary.py's TOL; points farther apart than it are looked at again (below)
static Apart apart(const std::vector<gp_Pnt> &pts, const TopoDS_Shape &to) {
    TopoDS_Compound skin;
    BRep_Builder bb;
    bb.MakeCompound(skin);
    for (TopExp_Explorer e(to, TopAbs_SHELL); e.More(); e.Next())
        bb.Add(skin, e.Current());
    const unsigned k = std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
    std::vector<Apart> part(k);
    std::vector<std::thread> run;
    for (unsigned w = 0; w < k; ++w)
        run.emplace_back([&, w] {
            Apart &r = part[w];
            BRepExtrema_DistShapeShape d;
            d.LoadS2(skin);
            for (size_t i = w; i < pts.size(); i += k) {
                try {
                    d.LoadS1(BRepBuilderAPI_MakeVertex(pts[i]).Vertex());
                    if (!d.Perform() || !d.IsDone()) { r.ok = false; continue; }
                } catch (const Standard_Failure &) { r.ok = false; continue; }
                const double v = d.Value();
                r.mean += v; ++r.n;
                if (v > r.most) { r.most = v; r.at = pts[i]; }
                if (v > kFar) r.far.push_back({v, pts[i]});
            }
        });
    for (std::thread &t : run)
        t.join();
    Apart r;
    for (const Apart &p : part) {
        r.mean += p.mean; r.n += p.n; r.ok = r.ok && p.ok;
        if (p.most > r.most) { r.most = p.most; r.at = p.at; }
        r.far.insert(r.far.end(), p.far.begin(), p.far.end());
    }
    if (r.n) r.mean /= double(r.n);
    return r;
}

// How far past its file's own accuracy the farthest-apart points lie (2026-12-28): a CAD file's faces meet only to its
// edges' tolerance (the speaker's B-spline faces: edges up to 0.025 mm off them), and an engine that puts such an edge
// where the faces come nearest, not on the file's own curve, may differ from it by that much there. Each point farther
// apart than kFar is allowed 1.5 x the tolerance of the loosest of A's (the Heavy file's) edges whose zone reaches it
// (within that allowance plus kFar); the most any point lies past what it is allowed (0: all within the file's accuracy).
static double pastTolerance(const std::vector<std::pair<double, gp_Pnt>> &far, const TopoDS_Shape &a, double *tolThere, gp_Pnt *worstAt = nullptr) {
    std::vector<std::pair<double, gp_Pnt>> pts = far;
    std::sort(pts.begin(), pts.end(), [](const auto &x, const auto &y) { return x.first > y.first; });
    if (pts.size() > 200) pts.resize(200);
    std::vector<TopoDS_Edge> edges;
    for (TopExp_Explorer e(a, TopAbs_EDGE); e.More(); e.Next()) edges.push_back(TopoDS::Edge(e.Current()));
    double worst = 0;
    if (tolThere) *tolThere = 0;
    for (const auto &[v, p] : pts) {
        if (v - kFar <= worst) break;   // sorted: none further can be worse
        const TopoDS_Vertex pv = BRepBuilderAPI_MakeVertex(p);
        // Every edge of A whose tolerance zone (1.5 x its tolerance, plus kFar) reaches the point: the largest
        // allowance among them (near a corner several edges meet, each as loose as its file made it).
        double tol = 0;
        for (const TopoDS_Edge &e : edges) {
            const double te = BRep_Tool::Tolerance(e);
            if (1.5 * te <= std::max(kFar, 1.5 * tol)) continue;   // couldn't allow more than already
            BRepExtrema_DistShapeShape d(pv, e);
            if (d.IsDone() && d.Value() <= 1.5 * te + kFar) tol = te;
        }
        const double allow = std::max(kFar, 1.5 * tol);
        if (v - allow > worst) { worst = v - allow; if (tolThere) *tolThere = tol; if (worstAt) *worstAt = p; }
    }
    return worst;
}

int main(int argc, char **argv) {
    if (argc < 3) { fprintf(stderr, "compare <a.step> <b.step>\n"); return 2; }
    const TopoDS_Shape a = load(argv[1]), b = load(argv[2]);
    for (int i = 0; i < 2; ++i) {
        const TopoDS_Shape &s = i ? b : a;
        if (s.IsNull()) { printf("%s unreadable | ", i ? "B" : "A"); continue; }
        Bnd_Box box; BRepBndLib::AddOptimal(s, box, false, false);
        double x0, y0, z0, x1, y1, z1; box.Get(x0, y0, z0, x1, y1, z1);
        printf("%s volume %.6f area %.6f faces %s box %.4f %.4f %.4f %s | ", i ? "B" : "A", volumeOf(s), areaOf(s), facesOf(s).c_str(),
               x1 - x0, y1 - y0, z1 - z0, BRepCheck_Analyzer(s).IsValid() ? "valid" : "INVALID");
    }
    if (a.IsNull() || b.IsNull()) { printf("\n"); return 1; }
    const size_t most = argc > 3 ? size_t(atoi(argv[3])) : 1000;
    const Apart ab = apart(pointsOn(a, most), b), ba = apart(pointsOn(b, most), a);
    const double va = volumeOf(a), vb = volumeOf(b);
    printf("volume off %.4f %% | A to B: most %.6f mm at (%.3f %.3f %.3f), mean %.6f | B to A: most %.6f mm at (%.3f %.3f %.3f), mean %.6f | points %zu %zu%s\n",
           va ? 100 * (vb - va) / va : 0, ab.most, ab.at.X(), ab.at.Y(), ab.at.Z(), ab.mean, ba.most, ba.at.X(), ba.at.Y(), ba.at.Z(), ba.mean,
           ab.n, ba.n, ab.ok && ba.ok ? "" : " (some distances failed)");
    std::vector<std::pair<double, gp_Pnt>> far = ab.far;
    far.insert(far.end(), ba.far.begin(), ba.far.end());
    if (!far.empty()) {
        double tolThere = 0;
        gp_Pnt at;
        const double past = pastTolerance(far, a, &tolThere, &at);
        printf("past the file's own edge tolerance: most %.6f mm at (%.3f %.3f %.3f) (%zu points over %.3f mm; A's edge tolerance %.6f mm there)\n", past,
               at.X(), at.Y(), at.Z(), far.size(), kFar, tolThere);
    }
    return 0;
}
