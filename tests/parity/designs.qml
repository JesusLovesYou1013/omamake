    // Parity test designs (tests/parity/make.sh appends this to a copy of Main.qml; test only). Builds design
    // MAKE_DESIGN through the same calls the tools make, then saves it to MAKE_OUT. Each design covers one family of
    // operations the saved designs on hand don't (Thread, Revolve, Delete Edge, tapers, face pushes, ...), so the
    // sweep (sweep.sh) can make it again in both engines and compare. Lines start "MAKE ".
    property var mkPlan: []
    property double mkT: 0
    property bool mkWaiting: false
    function mkSay(what) { console.log("MAKE " + what) }
    Timer {
        interval: 50; running: root.mkPlan.length > 0; repeat: true
        onTriggered: if (!doc.working && !root.mkWaiting && Date.now() - root.mkT > 250) { root.mkT = Date.now(); const next = root.mkPlan.shift(); if (next) next() }
    }
    Connections { target: doc; function onChamferFinished(r) { if (root.mkWaiting) { root.mkWaiting = false; root.mkSay("background step " + (r.ok ? "ok" : "FAILED " + (r.why || ""))) } } }
    function mkV(x, y, z) { return Qt.vector3d(x, y, z) }
    function mkP(u, v) { return {u: u, v: v} }
    // Sketch planes: XY at height z (looking down +Z), XZ (normal -Y: u = x, v = z).
    function mkXY(z) { return {origin: mkV(0, 0, z), normal: mkV(0, 0, 1), xAxis: mkV(1, 0, 0), yAxis: mkV(0, 1, 0), label: "top"} }
    function mkXZ() { return {origin: mkV(0, 0, 0), normal: mkV(0, -1, 0), xAxis: mkV(1, 0, 0), yAxis: mkV(0, 0, 1), label: "front"} }
    function mkRect(plane, u0, v0, u1, v1) { const s = doc.addSketch(plane); doc.addSketchRectangle(s, mkP(u0, v0), mkP(u1, v1)); doc.finishSketch(s); return s }
    function mkCircles(plane, list) {   // [[u, v, r], ...]
        const s = doc.addSketch(plane)
        for (const c of list)
            doc.addSketchShape(s, {points: [mkP(c[0], c[1]), mkP(c[0] + c[2], c[1])], arcs: [[0, 1, 1]], summary: "Drew a Center Diameter Circle", construction: false, tool: "circlec"})
        doc.finishSketch(s); return s
    }
    function mkArea(s, u, v) { return {kind: "sketch", sketch: s, profile: doc.profileAt(s, u, v)} }
    function mkExtrude(spec) {
        const base = {d2: 0, extent1: "distance", extent2: "distance", mode: "one", offset1: 0, offset2: 0, op2: "auto", perArea: [], skip1: [], skip2: [],
                      taper1: 0, taper2: 0, target1: {}, target2: {}, wholeLength: false}
        const r = doc.extrude(Object.assign(base, spec))
        root.mkSay("extrude " + spec.op1 + " " + (r.ok ? "ok" : "FAILED " + JSON.stringify(r).slice(0, 200)))
        return r.ok
    }
    function mkRevolve(spec) {
        const base = {kind: "revolve", amount: "angle", arc: 0, mode: "one", skip1: [], start: 0, startAmount: "angle", startArc: 0}
        const r = doc.extrude(Object.assign(base, spec))
        root.mkSay("revolve " + spec.op1 + " " + spec.angle + " " + (r.ok ? "ok" : "FAILED " + JSON.stringify(r).slice(0, 200)))
        return r.ok
    }
    // Faces: every flat one whose normal is `n` (within 0.1 degree), at the farthest along it (or all of them).
    function mkFlatFaces(nx, ny, nz, farthestOnly) {
        let best = -1e18, out = []
        for (let i = 0; i < doc.faceTotal(); ++i) { const p = doc.facePlane(i); if (!p.flat) continue
            const d = p.normal.x * nx + p.normal.y * ny + p.normal.z * nz
            if (d > 0.99999) { const h = p.origin.x * nx + p.origin.y * ny + p.origin.z * nz; out.push([i, h]); best = Math.max(best, h) } }
        return out.filter(f => !farthestOnly || Math.abs(f[1] - best) < 1e-4).map(f => doc.faceRef(f[0]))
    }
    function mkEdgesAll() { const out = []; for (let e = 0; doc.edgeRef(e).body; ++e) out.push(doc.edgeRef(e)); return out }
    property double mkAsked: 0
    function mkWaitBodies() { if (!root.mkAsked) root.mkAsked = Date.now()
        if (!doc.bodiesUnder(0).length && Date.now() - root.mkAsked < 300000) root.mkPlan.unshift(root.mkWaitBodies) }
    function mkEdgeSet(test) { return mkEdgesAll().filter(r => test(r.at)) }
    function mkRound(feature, type, d1, d2, edges, faces) {
        const corner = feature === "fillet" ? "blend" : "chamfer"
        const r = doc.chamfer({feature: feature, corner: corner, sets: [{type: type, d1: d1, d2: d2, angle: 45, flip: false, chain: false,
                                                                       edges: edges, faces: faces, points: [], features: []}]})
        root.mkSay(feature + " " + type + " " + d1 + " on " + edges.length + " edges, " + faces.length + " faces: " + (r.ok ? "ok" : "FAILED " + JSON.stringify(r).slice(0, 200)))
        return r.ok
    }
    function mkThread(name, shaft, fit) {
        const all = threadTool.catalogue()
        const t = all.find(x => x.name === name) || all.find(x => String(x.name).replace(/\s/g, "").startsWith(name))
        if (!t) { root.mkSay("thread " + name + " not in the catalogue; some names: " + all.slice(0, 40).map(x => x.name).join(", ")); return }
        root.mkSay("thread picked " + t.name + " (" + t.family + ")")
        const faces = []
        for (let k = 0; k < doc.faceTotal(); ++k) { const r = doc.faceRef(k); const st = doc.threadSite(r.body, r.face); if (st.ok && st.internal === !shaft) faces.push({body: r.body, face: r.face}) }
        const started = doc.chamferInBackground({thread: true, sets: [Object.assign(threadTool.cutOf(t.key, shaft, 0, fit), {faces: faces, key: t.key, left: false})]})
        root.mkSay("thread " + name + " on " + faces.length + " face(s): " + (started.ok ? "started" : "FAILED " + started.why))
        if (started.ok) root.mkWaiting = true
    }
    function mkDesign(name) {
        const XY = root.mkXY, XZ = root.mkXZ, A = root.mkArea, E = root.mkExtrude
        const designs = {
            // Revolve: a ring section turned all the way, and a part turn joined onto a plate.
            "revolve-full": [() => { const s = root.mkRect(XZ(), 5, 0, 15, 20); root.mkRevolve({areas: [A(s, 10, 10)], axis: {kind: "origin", name: "Z", part: "axis"}, angle: 360, op1: "new"}) }],
            "revolve-part-join": [() => { const s = root.mkRect(XY(0), -20, -20, 20, 20); E({areas: [A(s, 0, 0)], d1: 5, op1: "new"}) },
                                  () => { const s = root.mkRect(XZ(), 2, 5, 12, 15); root.mkRevolve({areas: [A(s, 7, 10)], axis: {kind: "origin", name: "Z", part: "axis"}, angle: 120, op1: "join"}) }],
            "revolve-groove-cut": [() => { const s = root.mkCircles(XY(0), [[0, 0, 15]]); E({areas: [A(s, 0, 0)], d1: 30, op1: "new"}) },
                                   () => { const s = root.mkRect(XZ(), 12, 10, 16, 14); root.mkRevolve({areas: [A(s, 14, 12)], axis: {kind: "origin", name: "Z", part: "axis"}, angle: 360, op1: "cut"}) }],
            // Fillets and chamfers: a box's top face, its upright edges, hole rims, mixed sizes.
            "fillet-box-top": [() => { const s = root.mkRect(XY(0), 0, 0, 40, 30); E({areas: [A(s, 20, 15)], d1: 20, op1: "new"}) },
                               () => root.mkRound("fillet", "radius", 3, 3, [], root.mkFlatFaces(0, 0, 1, true))],
            "fillet-box-corners": [() => { const s = root.mkRect(XY(0), 0, 0, 40, 30); E({areas: [A(s, 20, 15)], d1: 20, op1: "new"}) },
                                   () => root.mkRound("fillet", "radius", 5, 5, root.mkEdgeSet(a => Math.abs(a[2] - 10) < 1e-6), []),
                                   () => root.mkRound("fillet", "radius", 2, 2, [], root.mkFlatFaces(0, 0, 1, true))],
            "fillet-hole-rims": [() => { const s = root.mkRect(XY(0), 0, 0, 40, 30); E({areas: [A(s, 1, 1)], d1: 10, op1: "new"}) },
                                 () => { const s = root.mkCircles(XY(10), [[12, 15, 5], [28, 15, 4]]); E({areas: [A(s, 12, 15), A(s, 28, 15)], d1: -1, extent1: "all", op1: "cut"}) },
                                 () => root.mkRound("fillet", "radius", 1.5, 1.5, [], root.mkFlatFaces(0, 0, 1, true))],
            "chamfer-equal-two": [() => { const s = root.mkRect(XY(0), 0, 0, 40, 30); E({areas: [A(s, 20, 15)], d1: 20, op1: "new"}) },
                                  () => root.mkRound("chamfer", "equal", 2, 2, [], root.mkFlatFaces(0, 0, 1, true)),
                                  () => root.mkRound("chamfer", "two", 3, 1.5, [], root.mkFlatFaces(0, 0, -1, true))],
            "fillet-cylinder-ends": [() => { const s = root.mkCircles(XY(0), [[0, 0, 10]]); E({areas: [A(s, 0, 0)], d1: 25, op1: "new"}) },
                                     () => root.mkRound("fillet", "radius", 2, 2, [], root.mkFlatFaces(0, 0, 1, true).concat(root.mkFlatFaces(0, 0, -1, true)))],
            // Extrude variants: tapers, intersect, cut through all, a body's face pushed out and in.
            "extrude-tapers": [() => { const s = root.mkRect(XY(0), -20, -20, 20, 20); E({areas: [A(s, 0, 0)], d1: 8, op1: "new"}) },
                               () => { const s = root.mkCircles(XY(8), [[0, 0, 8]]); E({areas: [A(s, 0, 0)], d1: 15, taper1: 8, op1: "join"}) },
                               () => { const s = root.mkRect(XY(8), 10, 10, 17, 17); E({areas: [A(s, 13, 13)], d1: -5, taper1: 10, op1: "cut"}) }],
            "extrude-intersect": [() => { const s = root.mkRect(XY(0), -15, -15, 15, 15); E({areas: [A(s, 0, 0)], d1: 30, op1: "new"}) },
                                  () => { const s = root.mkCircles(XZ(), [[0, 15, 14]]); E({areas: [A(s, 0, 15)], d1: 20, d2: 20, mode: "two", op1: "intersect"}) }],
            "face-push": [() => { const s = root.mkRect(XY(0), 0, 0, 30, 20); E({areas: [A(s, 15, 10)], d1: 10, op1: "new"}) },
                          () => { const f = root.mkFlatFaces(1, 0, 0, true)[0]; E({areas: [{kind: "face", face: f.face, held: {body: f.body, face: f.face}}], d1: 6, op1: "join"}) },
                          () => { const f = root.mkFlatFaces(0, 0, 1, true)[0]; E({areas: [{kind: "face", face: f.face, held: {body: f.body, face: f.face}}], d1: -3, op1: "cut"}) }],
            // Threads: tapped through holes, and a threaded peg.
            "thread-holes": [() => { const s = root.mkRect(XY(0), 0, 0, 30, 20); E({areas: [A(s, 1, 1)], d1: 10, op1: "new"}) },
                             () => { const s = root.mkCircles(XY(10), [[8, 10, 2.5], [22, 10, 2.5]]); E({areas: [A(s, 8, 10), A(s, 22, 10)], d1: -1, extent1: "all", op1: "cut"}) },
                             () => root.mkThread("M6", false, "6H/6g")],
            "thread-peg": [() => { const s = root.mkCircles(XY(0), [[0, 0, 4]]); E({areas: [A(s, 0, 0)], d1: 20, op1: "new"}) },
                           () => root.mkThread("M8", true, "6H/6g")],
        }
        // Delete Edge then fillet, on an imported part (MAKE_STEP, MAKE_DELPTS: one point on each edge to delete).
        designs["delete-edge-fillet"] = [() => doc.importFile("MAKE_STEP"),
            root.mkWaitBodies,
            () => { let n = 0
                    for (const p of MAKE_DELPTS) { let best = -1, bd = 1e9
                        for (let e = 0; doc.edgeRef(e).body; ++e) { const a = doc.edgeRef(e).at; const d = Math.hypot(a[0] - p[0], a[1] - p[1], a[2] - p[2]); if (d < bd) { bd = d; best = e } }
                        if (best >= 0 && bd < 0.05 && doc.deleteEdges([doc.edgeRef(best)]).ok) ++n }
                    root.mkSay("deleted " + n + " of " + MAKE_DELPTS.length + " edges") },
            () => root.mkRound("fillet", "radius", 2.54, 2.54, [], root.mkFlatFaces(0, 0, 1, true))]
        // The same without the fillet: an imported part's B-spline faces kept through an edit, for Lite's own writer.
        designs["delete-edge"] = designs["delete-edge-fillet"].slice(0, 3)
        // A rounded slot (two lines into two tangent half circles) pushed up 10, and a rounded-corner pocket cut 3 into
        // its top: lines running smoothly into arcs, the commonest sketch there is (2026-12-28: Lite had joined such a
        // side wall into one face, flats and rounds together, and its export fell back to Heavy).
        designs["slot-and-pocket"] = [() => {
                const s = doc.addSketch(root.mkXY(0))
                doc.addSketchShape(s, {points: [{u: -10, v: -5}, {u: 10, v: -5}, {u: 10, v: 5}, {u: -10, v: 5}, {u: 10, v: 0}, {u: -10, v: 0}],
                                      lines: [[0, 1], [2, 3]], arcs: [[4, 1, 2], [5, 3, 0]]})
                doc.finishSketch(s)
                root.mkExtrude({areas: [root.mkArea(s, 0, 0)], d1: 10, op1: "new"})
            }, () => {
                const s = doc.addSketch(root.mkXY(10))
                // a 12 x 6 rectangle with corners rounded r 2: four lines, four quarter circles
                doc.addSketchShape(s, {points: [{u: -4, v: -3}, {u: 4, v: -3}, {u: 6, v: -1}, {u: 6, v: 1}, {u: 4, v: 3}, {u: -4, v: 3},
                                               {u: -6, v: 1}, {u: -6, v: -1}, {u: 4, v: -1}, {u: 4, v: 1}, {u: -4, v: 1}, {u: -4, v: -1}],
                                      lines: [[0, 1], [2, 3], [4, 5], [6, 7]], arcs: [[8, 1, 2], [9, 3, 4], [10, 5, 6], [11, 7, 0]]})
                doc.finishSketch(s)
                root.mkExtrude({areas: [root.mkArea(s, 0, 0)], d1: -3, op1: "cut"})
            }]
        // Fillet the top of an imported part (MAKE_STEP) at MAKE_R mm: every flat face looking up at the top height.
        designs["import-fillet-top"] = [() => doc.importFile("MAKE_STEP"), root.mkWaitBodies,
            () => root.mkRound("fillet", "radius", MAKE_R, MAKE_R, [], root.mkFlatFaces(0, 0, 1, true))]
        return designs[name]
    }
    Timer {
        interval: 1500; running: true
        onTriggered: {
            const steps = root.mkDesign("MAKE_DESIGN")
            if (!steps) { root.mkSay("no design MAKE_DESIGN"); root.mkSay("done"); return }
            root.mkPlan = steps.concat([() => { root.mkSay("bodies " + doc.bodiesUnder(0).length + " | volume " + doc.bodiesUnder(0).map(b => doc.volumeOf(b).toFixed(4)).join(" "))
                                               const w = doc.saveTo("MAKE_OUT"); root.mkSay("saved " + (w ? "FAILED " + w : "ok")) },
                                         () => root.mkSay("done")])
        }
    }
