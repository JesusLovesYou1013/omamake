import QtQuick
import "Threads.js" as Threads
import "Units.js" as Units

// THREAD (Hole/Thread phase 2, owner 2026-11-20): threads cut into round holes and onto shafts already on the
// model, as Chamfer and Fillet are laid out (EdgeTool.qml): rows of chips at the top, the model drawn as the
// thread would leave it, worked out in the background, Done / Esc.
//  - the picks: a click on a round face (hole or shaft) adds it, a click on one already picked takes it away; holes
//    or shafts, never both in one step (the first pick decides); the counter says how many, its ✕ clears them;
//  - the thread: one button showing the chosen thread, opening the thread list with its search (the list of the
//    Thread command's window, Threads.js); beside it the nearest sizes as chips, three in the person's unit and
//    two in the other (owner: "in case they are mixing standards as often happens in 3D Printing");
//  - where it runs: Start (from the open end, the mouth) and End (blank: to the far end), a clearance bore from the
//    mouth to Start in a hole (the thread's size plus 0.2 mm / 0.008 in), and which end is the mouth when both are open;
//  - Left hand: the thread wound the other way (Fusion's Direction), named -LH;
//  - the spec line under the rows says what will be made: the thread, the drill (minor) size the hole is made, pitch.
// A hole is made the thread's minor diameter first, a shaft its major; one thread for all the picks (a step per size).
Item {
    id: tool
    required property var theme
    required property var selection
    required property var previewFaces
    // CNC's graphic in the preview (owner, 2026-12-10): filled at once from the settings, so 3D Printed / CNC shows
    // its look straight away (Document::fillThreadSpecMarks); none unless CNC.
    property var previewSkin: null
    function skinNow() {
        if (previewSkin)
            doc.fillThreadSpecMarks(previewSkin, open && ready && cnc && !showPicks ? spec() : ({ sets: [] }))
    }
    required property var previewEdges
    property int fadeMs: 250
    property var place: ({ country: "" })
    property real belowCube: 190                  // where the view cube ends (Main sets it)

    property bool open: false
    onOpenChanged: {
        skinNow()   // CNC's preview graphic gone with the tool
        selection.clickHook = open ? viewClicked : null
        selection.boxHook = open ? boxPicked : null
        if (!open)
            listOpen = false
    }
    signal say(string text, int ms)
    // Asks before going on (Main's askFirst popup: Cancel / OK); `then(ok)` runs with the answer. Unset: goes on.
    property var askFirst: null
    signal finished()
    function readingMs(text) { return Math.min(60000, 2000 + 70 * text.length) }

    visible: open || fadeOut.running
    opacity: open ? 1 : 0
    Behavior on opacity { NumberAnimation { id: fadeOut; duration: tool.fadeMs } }

    // Each pick: { index (the face's number on the model), body, face, internal, diameter (mm), length, openStart, openEnd }
    property var picks: []
    // A thread made before, being changed (owner, 2026-12-04: click its crest, root or flank): {body, step, set, face,
    // site, fromEnd} from doc.threadEditBegin; null otherwise. Its one pick is the round face it was made on, shown
    // with the thread taken off; Done makes the change as a new step.
    property var editing: null
    property string key: ""                       // the chosen thread (Threads.byKey)
    property string kind: "standard"
    property string startText: "0 in"            // from the head's floor when there is one
    property string endText: ""                   // blank: to the far end
    property bool bore: true
    // A hole's thread Extending or Inset (owner, 2026-12-10, "PERHAPS we could have a settings to tell it whether we
    // want the threads to be Inset, or extending"): Extending (the default, as the measured cap's) takes the hole picked
    // as the thread's root, its teeth standing in from that wall; above a lowered Start the wall stays at the root, so
    // a screw reaches the thread. Inset takes it as the tap drill: the grooves cut out into it, the drilled size left
    // above Start unless the Bore Clearance is on. Either way the hole is made to the size's own spec (crest and root).
    // Inset is gone (owner, 2026-12-10): a hole's thread is always Extending (the wall at the root, the teeth standing
    // out of it), the style a printed hole and a real bolt both take best.
    readonly property string holeStyle: "extending"
    readonly property bool inset: false
    property bool flipEnds: false
    property var viewForward: null        // () -> the camera's forward (scene)
    // Counterbore / countersink (owner, 2026-11-21): a socket head cap screw's counterbore or a flat head's
    // countersink at the Start end, set by its own boxes, glided out from under its pill (Fusion's Hole tool asks the
    // same): a counterbore's Diameter and Depth, a countersink's Diameter (the head's, at the top) and Angle (the
    // head's cone, as a screw's spec gives it; its depth follows, down to the clearance size). The standard head's
    // values to start with (Threads.headsFor), kept once typed. Start of thread is then the thread's own start,
    // measured from the head's floor ("the literal start of the thread from either the top surface or from the bottom
    // of the counterbore"); below the head, down to it, the clearance bore when that's on, else the drilled hole.
    property string headMode: ""                  // "", "cbore", "csink"
    property string headDiaText: ""
    property string headDepthText: ""
    property string headAngleText: ""
    property bool headDiaEdited: false            // typed by the person: kept when the size changes
    property bool headDepthEdited: false
    property bool headAngleEdited: false
    // The clearance bore's extra over the thread (owner, 2026-12-10: 0 by default, a smooth bore at the grooves'
    // floor above a lowered Start, as the measured cap's; "not forcing the user to put some amount of clearance in").
    // The standard screw clearance (ASME B18.2.8 normal / ISO 273 medium, Threads.clearExtra) is typed in if wanted.
    property string clearText: ""
    property bool clearEdited: false
    // The tooth's Taper (owner, 2026-12-10): a hole's lowered Start has the tooth start as a point there, the whole
    // tooth growing to full over this many degrees round (45, as the measured cap's). Under the Bore Clearance: it
    // needs that bore's air above the Start. 0: the tooth starts square, as before.
    property string taperText: "45°"
    // A thread Fit made, being changed (or a change of one, opened again): where its grooves sit, kept (the set's
    // "anchor", a point a groove's middle runs through), so it stays where Fit put it (2026-12-10).
    property var keepAnchor: null
    readonly property var taper: {
        const v = Number(String(taperText).replace(/[°\s]|deg/g, ""))
        return { ok: String(taperText).trim() !== "" && isFinite(v) && v >= 0 && v < 360, deg: v }
    }
    readonly property var heads: Threads.headsFor(thread)
    readonly property var headDia: parseLen(headDiaText, false)
    readonly property var headDepthIn: parseLen(headDepthText, false)
    readonly property var headAngle: {
        const v = Number(String(headAngleText).replace(/[°\s]|deg/g, ""))
        return { ok: String(headAngleText).trim() !== "" && isFinite(v) && v > 0 && v < 180, deg: v }
    }
    readonly property var clearParsed: parseLen(clearText, true)
    readonly property real clearExtraMm: clearParsed.ok && !clearParsed.blank ? clearParsed.mm : 0
    // Measured over the hole's cut crest (its grooves' floor: the fit's allowance and any 3D printing one on the
    // major), not the nominal size (2026-12-09, owner: the thread "coming out of the wall" where it should be a smooth
    // bore up to its start; an M24 x 1.5's grooves reach 12.049 mm, a 12 mm bore left them 0.049 proud of it). 0 puts
    // the bore on the crest itself, the engines' "relief at the root" rule (grooves stop at its floor, one clean edge).
    readonly property real holeCrest: {
        if (!thread)
            return 0
        const c = Threads.cutFor(thread, false, looseMm, fit)
        return c.profile.reduce((m, q) => Math.max(m, q[0]), 0)
    }
    readonly property real clearRadius: thread ? holeCrest + clearExtraMm / 2 : 0
    // How deep the head goes: the counterbore's Depth; the countersink's from its diameter and angle.
    readonly property real headDepthMm: headMode === "cbore" ? (headDepthIn.ok ? headDepthIn.mm : 0)
                                      : headMode === "csink" && headDia.ok && headAngle.ok
                                        ? Math.max(0, (headDia.mm / 2 - clearRadius) / Math.tan(headAngle.deg / 2 * Math.PI / 180)) : 0
    // Any size taken (owner, 2026-12-09: durable "like the real chamfer tool"): a head wider than the body cuts on down
    // into it; one no wider than the Bore Clearance under it lies wholly in the hole, so there's nothing for it to cut
    // and the hole is threaded with no head (`headCuts`), said in the summary.
    readonly property bool headOk: !headMode || (headDia.ok && headDia.mm > 0 && (headMode === "cbore" ? headDepthIn.ok : headAngle.ok))
    readonly property bool headCuts: !!headMode && headOk && headDia.mm / 2 > clearRadius + 1e-6 && headDepthMm > 0
    // Where the thread starts, from the hole's mouth: under the head when there is one.
    readonly property real holeFrom: (headMode ? headDepthMm : 0) + (start.ok ? start.mm : 0)
    function unitOf() { return thread && thread.system === "metric" ? "mm" : "in" }
    // The standard values in the boxes not typed in, for the thread as it is now.
    function applyHead() {
        const h = heads
        if (!h)
            return
        const u = unitOf()
        if (!headDiaEdited)
            headDiaText = headMode === "cbore" ? Units.plain(h.cbore.dia, u) : headMode === "csink" ? Units.plain(h.csink.dia, u) : ""
        if (!headDepthEdited)
            headDepthText = Units.plain(h.cbore.depth, u)
        if (!headAngleEdited)
            headAngleText = h.csink.angle + "°"
        if (!clearEdited)
            clearText = Units.plain(0, u)
    }
    function setHead(mode) {
        headMode = headMode === mode ? "" : mode
        headDiaEdited = false
        applyHead()
    }
    // Left hand (Fusion's Direction: Right hand / Left hand; owner, 2026-11-20): the helix wound the other way. The
    // engine took it all along (ThreadCut::leftHand); named with -LH, as the standards write it (M6x1-LH, 1/4-20 UNC-LH).
    property bool leftHand: false
    // Shafts (owner, 2026-11-21): a counterbore or countersink means nothing on a shaft. Instead (second round, on
    // by default) each free end the thread runs out to is chamfered at 45 degrees, `chamferText` along the shaft
    // (the thread's depth to start with, so it runs out onto it). An end the thread runs up to a head (the body
    // wider there): "Chamfered Head Join", a 45 degree bevel of metal added in the corner the thread blends into
    // (the stronger, the default), or "Runout Cut", a groove in the shaft beside the head (machinists' thread
    // relief; an O-ring's seat), its depth below the thread's root and width along the shaft. A thread stopping short
    // of a head fades out over its last turn (ThreadCut::ends and on).
    property bool chamfer: true
    property string chamferText: ""
    property bool chamferEdited: false
    property string headStyle: "join"             // "join" or "runout"
    property string joinText: ""
    property string runoutDepthText: ""
    property string runoutWidthText: ""
    property bool joinEdited: false
    property bool runoutDepthEdited: false
    property bool runoutWidthEdited: false
    readonly property var chamferIn: parseLen(chamferText, false)
    readonly property var joinIn: parseLen(joinText, false)
    readonly property var runoutDepthIn: parseLen(runoutDepthText, false)
    readonly property var runoutWidthIn: parseLen(runoutWidthText, false)
    readonly property bool hasHead: picks.some(p => !p.internal && (!p.openStart || !p.openEnd))
    // The standard values in the shaft's boxes not typed in: chamfer and bevel the thread's depth (its outside to
    // its root); the runout groove DIN 76's rule of thumb, about d - 1.5 x pitch across (so a little below the root)
    // and 3 pitches wide.
    function applyShaft() {
        const t = thread
        if (!t)
            return
        const c = Threads.cutFor(t, true, looseMm, fit)
        const root = c.profile.reduce((m, q) => Math.min(m, q[0]), 1e9)
        const depth = Math.max(0.01, c.radiusTo - root)
        const u = unitOf()
        if (!chamferEdited)
            chamferText = Units.plain(depth, u)
        if (!joinEdited)
            joinText = Units.plain(depth, u)
        if (!runoutDepthEdited)
            runoutDepthText = Units.plain(Math.max(0.05 * t.pitch, root - (t.major - 1.5 * t.pitch) / 2), u)
        if (!runoutWidthEdited)
            runoutWidthText = Units.plain(3 * t.pitch, u)
    }
    // 3D Printed or CNC (owner, 2026-12-10). 3D Printed (the default): the thread modelled, Extending, made `looseText`
    // percent bigger in a hole and smaller on a shaft, on the diameter only (the pitch never changes). CNC: nothing
    // modelled, as Fusion's cosmetic thread: a hole drilled to `tapDrillText` down to the thread's end (below it as it
    // was), a shaft turned to the thread's major; the thread drawn on it and kept in full in the step for drawings and CAM.
    property bool cnc: false
    readonly property bool printing: !cnc
    property string looseText: ""                 // blank: 1 %
    property string tapDrillText: ""              // blank: the thread's standard tap drill (Threads.tapDrill)
    // The class of fit (owner, 2026-11-20): the standard's, at the middle of its band; the last one picked for each
    // kind (Unified, ISO metric) remembered between launches (Main.qml's Settings, "thread").
    property string fit: ""
    property string fitMemory: "{}"
    readonly property var fits: Threads.fitsFor(thread)
    function rememberedFit(t) {
        const k = Threads.fitKind(t)
        if (!k)
            return ""
        try {
            const m = JSON.parse(fitMemory)
            if (m[k] && Threads.fitsFor(t).some(f => f.id === m[k]))
                return m[k]
        } catch (e) {}
        return Threads.defaultFit(t)
    }
    function chooseFit(id) {
        fit = id
        let m = {}
        try { m = JSON.parse(fitMemory) } catch (e) {}
        m[Threads.fitKind(thread)] = id
        fitMemory = JSON.stringify(m)
    }
    property bool listOpen: false
    property string query: ""
    property int highlight: 0
    readonly property bool metric: false          // the app's lengths are inches (the other unit's chips sit beside)
    readonly property var thread: key ? Threads.byKey(key) : null
    readonly property var first: picks.length ? picks[0] : null
    readonly property int holes: picks.filter(p => p.internal).length
    readonly property int shafts: picks.length - holes
    readonly property bool tapDrillOk: !cnc || !holes || (tapDrillIn.ok && tapDrillMm > 0)
    readonly property bool ready: picks.length > 0 && !!thread && startOk && endOk && (cnc || looseParsed.ok) && tapDrillOk && headOk && (cnc || !holes || taper.ok)
    readonly property real rowsBottom: open ? options.y + options.height : 0
    // The drop-down: SAE, Metric, Hydraulic, smallest to biggest (owner, 2026-12-05); the picked size is highlighted in it.
    readonly property var rows: Threads.listed(query, kind)
    readonly property bool bothOpen: picks.some(p => p.openStart && p.openEnd)

    function parseLen(text, blankOk) {
        const s = String(text).trim()
        if (!s)
            return { ok: !!blankOk, mm: 0, blank: true }
        const v = Units.parse(s)
        if (v)
            return { ok: v.mm >= 0, mm: v.mm }
        if (/[A-Za-z_À-￿]/.test(s) || /[-+*\/^()]/.test(s)) {
            const r = doc.evaluateExpression(s, "length")
            if (r.ok)
                return { ok: r.value >= 0, mm: r.value }
        }
        return { ok: false }
    }
    readonly property var start: parseLen(startText, true)
    readonly property var end: parseLen(endText, true)
    // The allowance in percent of the thread's major diameter ("1", "1 %", "1.5%"; blank 1 %), so no unit to change.
    readonly property var looseParsed: {
        const t = String(looseText).trim()
        if (t === "")
            return { ok: true, blank: true, pct: 1 }
        const m = /^(\d+(?:\.\d*)?|\.\d+)\s*%?$/.exec(t)
        return m ? { ok: true, blank: false, pct: parseFloat(m[1]) } : { ok: false, blank: false, pct: 0 }
    }
    readonly property real loosePct: looseParsed.ok ? looseParsed.pct : 0
    readonly property real looseMm: !printing || !thread ? 0 : thread.major * loosePct / 100
    readonly property var tapDrillStd: Threads.tapDrill(thread)
    readonly property var tapDrillIn: parseLen(tapDrillText, true)
    readonly property real tapDrillMm: !tapDrillIn.ok ? 0 : tapDrillIn.blank ? tapDrillStd.mm : tapDrillIn.mm
    readonly property bool startOk: start.ok
    readonly property bool endOk: end.ok && (end.blank || end.mm > (holes ? holeFrom : start.mm))

    // The nearest sizes to the first pick: three in the person's unit (and their country's pipe threads), then two
    // in the other unit (owner, 2026-11-20).
    readonly property var nearChips: {
        if (!first)
            return []
        const own = Threads.listFor(first.diameter, metric, place.country, "", kind, first.internal && holeStyle === "inset").filter(r => !r.sep && r.group === 0).slice(0, 3)
        const other = Threads.listFor(first.diameter, !metric, place.country, "", kind, first.internal && holeStyle === "inset")
                          .filter(r => !r.sep && r.group === 0 && !r.pipe && !own.some(o => o.key === r.key)).slice(0, 2)
        return own.concat(other)
    }

    // --- the spec Document's Thread step takes (Document::readChamfer with "thread") ---------------------------
    function spec() {
        const t = thread
        if (!t)
            return { thread: true, sets: [] }
        const sets = []
        for (const shaft of [false, true]) {
            const faces = editing ? [] : picks.filter(p => p.internal === !shaft).map(p => ({ body: p.body, face: p.face, fromEnd: flipEnds && p.openStart && p.openEnd, shaft: shaft, diameter: p.diameter, length: p.length }))
            const edits = editing && editing.site.internal === !shaft
                ? [Object.assign({}, editing.edit, { site: editing.site, fromEnd: flipEnds && picks[0].openStart && picks[0].openEnd, shaft: shaft })] : []
            if (!faces.length && !edits.length)
                continue
            const c = Threads.cutFor(t, shaft, looseMm, fit)
            const head = shaft || !headCuts ? "" : headMode
            const below = start.mm > 0
            // Extending with Start lowered: the wall above it at the grooves' floor (the root), Bore Clearance or not.
            const rootWall = !shaft && !inset && below
            sets.push(Object.assign(c, { left: leftHand, name: leftHand ? c.name + "-LH" : c.name, faces: faces, edits: edits, key: t.key, fitId: fit, printing: printing, loose: looseMm,
                                         from: shaft ? start.mm : (head ? headDepthMm : 0) + start.mm, to: end.blank ? 0 : end.mm,
                                         boreRadius: shaft ? 0 : head === "cbore" ? headDia.mm / 2 : head === "csink" || (bore && below) ? clearRadius : rootWall ? holeCrest : 0,
                                         boreTopRadius: head === "csink" ? headDia.mm / 2 : 0,
                                         headTo: head ? headDepthMm : 0, clearRadius: head && bore && below ? clearRadius : head && rootWall ? holeCrest : 0,
                                         holeStyle: shaft ? "" : holeStyle, bore: !shaft && bore,
                                         head: head, headDia: head ? headDia.mm : 0, headDepth: head === "cbore" ? headDepthMm : 0,
                                         headAngle: head === "csink" ? headAngle.deg : 0, clearExtra: shaft ? 0 : clearExtraMm, chamfer: shaft && chamfer,
                                         // Extending: the tooth tapers at both its ends, wherever they are; Inset: at a lowered Start under the bore
                                         toothTaper: shaft || !taper.ok ? 0 : !inset || (bore && below) ? taper.deg : 0,
                                         anchor: editing && keepAnchor ? keepAnchor : undefined,
                                         ends: shaft, chamferSize: shaft && chamfer && chamferIn.ok ? chamferIn.mm : 0,
                                         headJoin: !shaft ? 0 : headStyle === "runout" ? 2 : 1,
                                         joinSize: shaft && joinIn.ok ? joinIn.mm : 0,
                                         runoutDepth: shaft && runoutDepthIn.ok ? runoutDepthIn.mm : 0,
                                         runoutWidth: shaft && runoutWidthIn.ok ? runoutWidthIn.mm : 0 },
                                       // CNC (owner, 2026-12-10): nothing modelled; a hole drilled to the tap drill down to the
                                       // thread's end, a shaft turned to its major. Both modes keep every detail below (drawings, CAM).
                                       cnc ? { modeled: false, radiusTo: shaft ? Threads.cutFor(t, true, 0, fit).radiusTo : tapDrillMm / 2, toothTaper: 0 }
                                           : { modeled: true },
                                       { loosePct: loosePct, tapDrill: tapDrillMm, tapDrillStd: tapDrillStd.mm, tapDrillLabel: tapDrillIn.blank ? tapDrillStd.label : "",
                                         tapDrillTyped: !tapDrillIn.blank,
                                         info: { family: t.family, designation: t.name + (leftHand ? "-LH" : ""), size: t.nominal || "", system: t.system,
                                                 fitClass: c.fitLabel || "", hand: leftHand ? "left" : "right", angle: t.angle, pitch: t.pitch, tpi: t.tpi || 0,
                                                 starts: t.starts || 1, major: t.major, minor: shaft ? t.shaftMinor : t.holeMinor, pitchDiameter: t.pd,
                                                 taper: t.taper || 0, internal: !shaft, threadFrom: shaft ? start.mm : (head ? headDepthMm : 0) + start.mm,
                                                 threadTo: end.blank ? 0 : end.mm, fullLength: start.mm <= 0 && end.blank } }))
        }
        return { thread: true, sets: sets }
    }

    // A click on the model: a round face in or out of the picks.
    function viewClicked(part, adding) {
        if (!part)
            return
        // An edge of a thread made before (owner, 2026-12-06: its crest or root edge): that thread picked up to change,
        // as a click on a face of it is.
        if (part.kind === "edge") {
            const er = doc.edgeRef(part.index)
            if (er && er.body) {
                const tags = doc.threadTagsOf(er.body)
                const f = doc.edgeFaces(er.body, er.edge).find(k => tags.faces && tags.faces[k] >= 0)
                if (f !== undefined)
                    return editThread({ body: er.body, face: f })
            }
        }
        if (part.kind !== "face") {
            say("Click the round face of a hole or a shaft to thread it.", 0)
            return
        }
        const i = picks.findIndex(p => p.index === part.index)
        if (i >= 0 && editing) {   // the thread being changed, clicked again: put back as it was, nothing changed
            endEdit()
            say("Left as it was. Click a thread to change it, or round faces to thread.", 0)
            return
        }
        if (i >= 0) {
            picks = picks.filter((p, k) => k !== i)
            return
        }
        const ref = doc.faceRef(part.index)
        // A thread made before (owner, 2026-12-04): its crest, root, flank, end chamfer or runout groove picks it up to
        // change, as if being made anew, as a step of its own. Asked first (2026-12-06): a fitted hole's crest is its
        // whole bore, a round face of its own, and was taken as a fresh pick.
        const tags = doc.threadTagsOf(ref.body, ref.face)
        if (!editing && tags.faces && tags.faces[ref.face] >= 0)
            return editThread(ref)
        const s = doc.threadSite(ref.body, ref.face)
        if (!s.ok) {
            say("That face isn't a whole round hole or shaft.", 0)
            return
        }
        if (editing) {
            say("A thread being changed is a step of its own: Done or Cancel it first.", 0)
            return
        }
        // Holes or shafts in one step, never both (owner, 2026-11-20: Start from the hole's floor, the clearance bore
        // and the rest mean nothing on a shaft). Fusion takes both in one Thread.
        if (picks.length && picks[0].internal !== s.internal) {
            say(picks[0].internal ? "This step threads holes: thread shafts in a step of their own (✕ clears the holes)."
                                  : "This step threads shafts: thread holes in a step of their own (✕ clears the shafts).", 0)
            return
        }
        // The first hole: its Start (and the counterbore or countersink with it) on the end the view looks at (owner,
        // 2026-11-21: "whatever side the user is viewing at the time ... the first hole"). Start to end going away
        // from the viewer: that end is Start; coming toward the viewer: the other end. Engine to scene: (x, z, -y).
        if (!picks.length)
            startFacingView(s)
        picks = picks.concat([{ index: part.index, body: ref.body, face: ref.face, internal: s.internal, diameter: s.diameter,
                                length: s.length, openStart: s.openStart, openEnd: s.openEnd }])
    }
    // A box dragged while Thread is open (owner, 2026-11-20: box select "ANY TIME"): the round faces it took are
    // added (Ctrl: taken away); other faces skipped, said once.
    // The first pick's Start on the end the view looks at (a click or a box: owner, 2026-11-21).
    function startFacingView(s) {
        if (!s.openStart || !s.openEnd || !viewForward || !s.axisDir)
            return
        const f = viewForward(), d = s.axisDir
        flipEnds = d[0] * f.x + d[1] * -f.z + d[2] * f.y < 0
    }
    function boxPicked(parts, mode) {
        if (editing)
            return say("A thread being changed is a step of its own: Done or Cancel it first.", 0)
        const faces = parts.filter(p => p.kind === "face")
        if (mode === "remove") {
            const before = picks.length
            picks = picks.filter(p => !faces.some(f => f.index === p.index))
            return say(before > picks.length ? "Took " + (before - picks.length) + " off" : "The box took nothing that was picked", 0)
        }
        let added = 0, skipped = 0, other = 0
        let list = picks
        for (const part of faces) {
            if (list.some(p => p.index === part.index))
                continue
            const ref = doc.faceRef(part.index)
            const s = doc.threadSite(ref.body, ref.face)
            if (!s.ok) { ++skipped; continue }
            if (list.length && list[0].internal !== s.internal) { ++other; continue }
            if (!list.length)
                startFacingView(s)
            list = list.concat([{ index: part.index, body: ref.body, face: ref.face, internal: s.internal, diameter: s.diameter,
                                  length: s.length, openStart: s.openStart, openEnd: s.openEnd }])
            ++added
        }
        picks = list
        const kind = list.length && list[0].internal ? "hole" : "shaft"
        say(added ? "Added " + added + " " + kind + (added === 1 ? "" : "s")
                    + (other ? "; " + other + (kind === "hole" ? " shaft(s) left for a step of their own" : " hole(s) left for a step of their own") : "")
                  : "The box took no round hole or shaft", 0)
    }
    function clearPicks() { if (editing) endEdit(); picks = [] }
    function fitsOf(t) { return Threads.fitsFor(t) }
    function catalogue() { return Threads.everything() }          // every thread (the tests walk it)
    function cutOf(key, shaft, loose, fit) { const t = Threads.byKey(key); return t ? Threads.cutFor(t, shaft, loose, fit) : null }
    function pickTop() {
        // Worked out here, not from `rows`: that binding may not have caught up with the new pick yet.
        const top = first ? Threads.listFor(first.diameter, metric, place.country, "", kind, first.internal && holeStyle === "inset").find(r => !r.sep) : null
        key = top ? top.key : ""
    }
    // The first pick sets the thread (the top match for its size); later picks keep it.
    onFirstChanged: if (first) pickTop()
    onKindChanged: if (first) pickTop()
    // The hole taken as the root or as the tap drill: the top match for that again (not while changing a thread made before)
    onHoleStyleChanged: if (first && first.internal && !editing) pickTop()

    function begin() {
        place = doc.systemPlace()
        const pre = selection.selected.filter(p => p.kind === "face")
        endEdit()
        picks = []
        key = ""
        kind = "standard"
        startText = "0 in"
        endText = ""
        bore = true
        headMode = ""
        headDiaText = ""
        headDepthText = ""
        headAngleText = ""
        clearText = ""
        taperText = "45°"
        keepAnchor = null
        headDiaEdited = headDepthEdited = headAngleEdited = clearEdited = false
        flipEnds = false
        leftHand = false
        chamfer = true
        headStyle = "join"
        chamferText = joinText = runoutDepthText = runoutWidthText = ""
        chamferEdited = joinEdited = runoutDepthEdited = runoutWidthEdited = false
        cnc = false
        looseText = ""
        tapDrillText = ""
        query = ""
        listOpen = false
        stopPreview()
        open = true
        for (const p of pre)
            viewClicked(p, true)
        if (!picks.length)
            say("Click the round faces of holes or shafts to thread; click one again to take it away.", 0)
    }
    // A thread made before, picked up to change (owner, 2026-12-04): shown with it taken off, its round face picked
    // and every setting as it was made (size, pitch, Start and End, chamfer, runout, head), as if being made anew.
    // Changed by a later step: said, nothing picked up (the owner's words: move the marker back and change it there).
    function editThread(ref) {
        if (picks.length && !editing) {
            say("A thread being changed is a step of its own: ✕ clears the picks first.", 0)
            return
        }
        if (editing)
            endEdit()
        const e = doc.threadEditBegin(ref.body, ref.face)
        if (!e.ok) {
            say(e.why, e.modified ? readingMs(e.why) : 0)
            return
        }
        const site = doc.threadSite(e.body, e.face, !!e.fromEnd)
        // A thread Fit built that nothing in the catalogue screws onto (owner, 2026-12-09): asked first, as changing
        // it here cuts it again from the tool's settings and its measured custom shape is gone. Cancel: left as it is.
        const nearest = !e.settings.key && e.settings.measured ? Threads.closestTo(e.settings.measured) : null
        if (nearest && nearest.custom && askFirst) {
            const site0 = site
            askFirst("This is a custom thread",
                     "Fit measured this thread and nothing in the thread list matches it (" + nearest.why + "), so it was built as a custom thread."
                     + "\n\nChanging it with the Thread tool cuts it again from the tool's settings, and its custom shape is lost."
                     + "\n\nOK: change it. Cancel: leave it as it is.",
                     ok => {
                         if (!ok) {   // nothing was picked up yet: the edit given back unchanged
                             doc.threadEditEnd(false)
                             say("Click the round faces of holes or shafts to thread; click one again to take it away.", 0)
                             return
                         }
                         editOpened(e, site0)
                     })
            return
        }
        editOpened(e, site)
    }
    // The edit's settings shown, once it may go ahead (editThread).
    function editOpened(e, site) {
        editing = { edit: e.edit, site: e.site }
        // Picked first, then its settings (as editFrom): the first pick's own size pick would undo them.
        picks = [{ index: e.global, body: e.body, face: e.face, internal: !!e.site.internal, diameter: site.ok ? site.diameter : 2 * e.site.r,
                   length: site.ok ? site.length : e.site.length, openStart: site.ok ? !!site.openStart : !!e.site.openStart,
                   openEnd: site.ok ? !!site.openEnd : !!e.site.openEnd }]
        flipEnds = !!e.fromEnd
        // A thread Fit built (2026-12-06): the closest standard to what it measured, the rest as Fit found it.
        const settings = Object.assign({}, e.settings)
        let note = ""
        // Since 2026-12-09 (owner: "Tool tooth, measured size"): the tool's own tooth at the measured sizes, as Fit cut
        // it (Threads.measuredThread), tagged custom until another size is picked; the closest standard if none.
        if (!settings.key && settings.measured) {
            settings.fromFit = true                    // loadSets: bored to its floor above its start, no clearance
            const m = Threads.measuredThread(settings.measured, !e.site.internal)
            const c = m ? null : Threads.closestTo(settings.measured)
            if (m) {
                settings.key = m.key
                settings.name = m.name
            } else if (c) {
                settings.key = c.key
                settings.name = c.name
                if (c.custom)
                    note = " (measured " + c.why + ")"
            }
        }
        loadSets([Object.assign(settings, { faces: [{ body: e.body, face: e.face, fromEnd: !!e.fromEnd, shaft: !e.site.internal }] })])
        refresh()
        say("Changing " + (settings.name || "this thread") + note + ": set it as if making it anew, then Done.", 0)
    }
    function endEdit() {
        if (!editing)
            return
        stopPreview()
        editing = null
        picks = []
        doc.threadEditEnd(false)
    }
    // Opened again from the Timeline (Main.editStep), with what it was made with; its faces picked again on the
    // design as it was then.
    function editFrom(s) {
        selection.selected = []
        begin()
        const sets = s.sets || []
        const list = []
        for (const one of sets)
            for (const r of one.faces || []) {
                const i = doc.globalPart("face", r)
                if (i < 0)
                    continue
                const site = doc.threadSite(r.body, r.face)
                list.push({ index: i, body: r.body, face: r.face, internal: !one.faces[0].shaft, diameter: site.ok ? site.diameter : 0,
                            length: site.length || 0, openStart: !!site.openStart, openEnd: !!site.openEnd })
                if (r.fromEnd)
                    flipEnds = true
            }
        // A step that changed a thread Fit built (2026-12-08): it keeps the thread it changes (edits), no faces, and
        // opened from the Timeline the tool had nothing picked (no preview, Done did nothing, in either engine). That
        // thread picked up as a click on it does (editThread), the step's own settings loaded on it.
        if (!list.length) {
            for (const one of sets)
                for (const ed of one.edits || []) {
                    if (editing)
                        break
                    const tags = doc.threadTagsOf(ed.body)
                    const k = (tags.threads || []).findIndex(t => t.step === ed.step && t.set === ed.set)
                    const f = k >= 0 && tags.faces ? tags.faces.indexOf(k) : -1
                    if (f < 0) {
                        say("The thread this step changes isn't on the model before it.", 0)
                        continue
                    }
                    const e = doc.threadEditBegin(ed.body, f)
                    if (!e.ok) {
                        say(e.why, e.modified ? readingMs(e.why) : 0)
                        continue
                    }
                    const site = doc.threadSite(e.body, e.face, !!e.fromEnd)
                    editing = { edit: e.edit, site: e.site }
                    list.push({ index: e.global, body: e.body, face: e.face, internal: !!e.site.internal, diameter: site.ok ? site.diameter : 2 * e.site.r,
                                length: site.ok ? site.length : e.site.length, openStart: site.ok ? !!site.openStart : !!e.site.openStart,
                                openEnd: site.ok ? !!site.openEnd : !!e.site.openEnd })
                    flipEnds = !!ed.fromEnd
                    one.faces = [{ body: e.body, face: e.face, fromEnd: !!ed.fromEnd, shaft: !e.site.internal }]
                }
        }
        picks = list
        loadSets(sets.filter(x => (x.faces || []).length))
        refresh()
    }
    // A step's sets' settings into the tool (editFrom, editThread).
    function loadSets(sets) {
        if (sets.length) {
            key = sets[0].key || key
            fit = sets[0].fitId || ""                 // made before classes: the basic size, as it was
            // In the thread's own unit, so a metric Start comes back as typed (5 mm, not 0.197 in).
            const u = thread && thread.system === "metric" ? "mm" : "in"
            // Start of thread from the head's floor (files from before 2026-11-21: the head ran down to the thread).
            const hole = sets.find(x => !x.faces[0].shaft)
            const hs = sets.find(x => !x.faces[0].shaft && x.head)
            const headTo = hs ? (hs.headTo > 0 ? hs.headTo : hs.from || 0) : 0
            startText = Units.plain(Math.max(0, ((hole || sets[0]).from || 0) - headTo), u)
            endText = sets[0].to > 0 ? Units.plain(sets[0].to, u) : ""
            cnc = sets[0].modeled === false
            leftHand = !!sets[0].left
            chamfer = sets.some(x => x.faces[0].shaft && x.chamfer)
            const sh = sets.find(x => x.faces[0].shaft)
            headStyle = sh && sh.headJoin === 2 ? "runout" : "join"
            chamferEdited = !!sh && sh.chamferSize > 0
            chamferText = chamferEdited ? Units.plain(sh.chamferSize, u) : ""
            joinEdited = !!sh && sh.joinSize > 0
            joinText = joinEdited ? Units.plain(sh.joinSize, u) : ""
            runoutDepthEdited = !!sh && sh.runoutDepth > 0
            runoutDepthText = runoutDepthEdited ? Units.plain(sh.runoutDepth, u) : ""
            runoutWidthEdited = !!sh && sh.runoutWidth > 0
            runoutWidthText = runoutWidthEdited ? Units.plain(sh.runoutWidth, u) : ""
            applyShaft()
            looseText = sets[0].loosePct !== undefined && sets[0].loosePct !== 1 ? +(+sets[0].loosePct).toFixed(3) + " %" : ""
            tapDrillText = sets[0].tapDrillTyped && sets[0].tapDrill > 0 ? Units.plain(sets[0].tapDrill, u) : ""
            // A thread Fit made (its measured size kept) is bored to its grooves' floor above its start: on, at 0.
            bore = sets.every(x => x.faces[0].shaft || x.fromFit || (x.bore !== undefined ? !!x.bore
                                   : x.head ? !(x.from > headTo + 1e-6) || x.clearRadius > 0 : !(x.from > 0) || x.boreRadius > 0))
            headMode = hs ? hs.head : ""
            headDiaText = hs ? Units.plain(hs.headDia, u) : ""
            headDiaEdited = !!hs
            headDepthEdited = !!hs && hs.head === "cbore"
            headDepthText = headDepthEdited ? Units.plain(hs.headDepth > 0 ? hs.headDepth : headTo, u) : ""
            headAngleEdited = !!hs && hs.head === "csink"
            headAngleText = headAngleEdited ? +(hs.headAngle > 0 ? hs.headAngle : 2 * Math.atan((hs.headDia / 2 - hs.boreRadius) / headTo) * 180 / Math.PI).toFixed(2) + "°" : ""
            // The clearance as it was made: its extra as saved, else read off the bore (an older file's). A thread Fit
            // measured (owner, 2026-12-09: the Bore Clearance is how much it's over the thread, kept when the size
            // changes): over the measured thread, 0 when it's the thread's own size.
            const measured = hole && hole.measured && hole.measured.major > 0 && hole.clearRadius > 0 ? hole.measured.major : 0
            // A thread Fit made with no clearance bore (2026-12-10: the 2 mm standard came up instead): 0.
            const fitPlain = !!(hole && hole.fromFit && !(hole.clearRadius > 0))
            const made = hole && thread && !fitPlain ? (measured ? Math.max(0, 2 * hole.clearRadius - measured)
                                           : hole.clearExtra > 0 ? hole.clearExtra
                                           : hole.clearRadius > 0 ? 2 * hole.clearRadius - thread.major
                                           : hole.head !== "cbore" && hole.boreRadius > 0 ? 2 * hole.boreRadius - thread.major : 0) : 0
            clearEdited = made > 0 || measured > 0 || fitPlain
            clearText = clearEdited ? Units.plain(made, u) : ""
            keepAnchor = sets[0].anchor && sets[0].anchor.length === 3 ? sets[0].anchor : null
            // Its Taper as made; one made before the Taper (none saved) square, as it was.
            taperText = hole ? +(hole.toothTaper > 0 ? hole.toothTaper : 0).toFixed(2) + "°" : "45°"
            applyHead()
        }
    }
    function cancel() {
        if (!open)
            return
        open = false
        stopPreview()
        endEdit()
        selection.clear()
        finished()
    }
    // Esc: the list first, then the tool.
    function escStep() {
        if (listOpen) {
            listOpen = false
            return true
        }
        return false
    }
    function done() {
        if (!ready) {
            if (!picks.length) { cancel(); return }
            // Each reason said as it is (2026-12-09: a head narrower than the Bore Clearance under it said "End must be past Start").
            say(!thread ? "Pick a thread size first." : !startOk ? "Start isn't a length."
                : !headOk ? (headMode === "cbore" ? "The counterbore needs a diameter and depth." : "The countersink needs a diameter and angle.")
                : !cnc && !looseParsed.ok ? "The Allowance must be a percent (1 for 1 %)."
                : !tapDrillOk ? "The Tap Drill must be a length over 0."
                : !cnc && holes && !taper.ok ? "The Taper must be degrees round, 0 to under 360." : "End must be past Start (or blank for the whole length).", 0)
            return
        }
        if (stale && !computing && !redo) {
            say((previewNote || "This thread can't be cut here.") + " Change the thread or the picks, then Done.", readingMs(previewNote))
            return
        }
        const changing = !!editing
        const r = doc.chamferInBackground(spec())
        editing = null              // the document shows the design's own body again either way
        if (!r.ok) {
            if (changing) {
                picks = []
                doc.threadEditEnd(false)   // still shown with it off (Still working…): shown as it is again
            }
            say(r.why, 0)
            return
        }
        submitted = true
        open = false
        finished()
    }

    // --- the preview, worked out one at a time (as EdgeTool) -----------------------------------------------------
    property bool previewOn: false
    property bool computing: false
    property bool redo: false
    property bool stale: false
    property bool submitted: false
    property string previewNote: ""
    property string pendingKey: ""
    property string shownKey: ""
    // Lite only (owner, 2026-11-25): a preview or Done that takes over a second says so at the top of the view, its
    // seconds counting up, so the thread is known to be on its way ("Building thread preview… 3.2 s"). Seconds under
    // 10 padded with a figure space, so the note keeps its width as it counts.
    readonly property bool buildTimed: doc.engineName.startsWith("Lite") && open && (computing || submitted)
    property double buildFrom: 0
    onBuildTimedChanged: buildFrom = buildTimed ? Date.now() : 0
    Timer {
        interval: 100
        repeat: true
        running: tool.buildTimed
        onTriggered: {
            const s = (Date.now() - tool.buildFrom) / 1000
            if (s < 1)
                return
            tool.say((tool.submitted ? "Building thread… " : "Building thread preview… ") + (s < 10 ? " " : "") + s.toFixed(1) + " s", 400)
        }
    }
    readonly property bool showPicks: open && modifierKeys.ctrlOrShift
    readonly property bool previewShown: previewOn && !showPicks
    onShowPicksChanged: refresh()
    onPicksChanged: Qt.callLater(refresh)
    // From the key itself: the `thread` binding may not have caught up yet when this runs.
    onKeyChanged: {
        fit = rememberedFit(key ? Threads.byKey(key) : null)
        // The standard head and clearance for the new screw, once `thread` (bound to key) has caught up.
        Qt.callLater(() => { applyHead(); applyShaft() })
        Qt.callLater(refresh)
    }
    onFitChanged: { Qt.callLater(applyShaft); Qt.callLater(refresh) }
    onStartTextChanged: Qt.callLater(refresh)
    onEndTextChanged: Qt.callLater(refresh)
    onBoreChanged: Qt.callLater(refresh)
    onFlipEndsChanged: Qt.callLater(refresh)
    onLeftHandChanged: Qt.callLater(refresh)
    onChamferChanged: Qt.callLater(refresh)
    onChamferTextChanged: Qt.callLater(refresh)
    onHeadStyleChanged: Qt.callLater(refresh)
    onJoinTextChanged: Qt.callLater(refresh)
    onRunoutDepthTextChanged: Qt.callLater(refresh)
    onRunoutWidthTextChanged: Qt.callLater(refresh)
    onPrintingChanged: Qt.callLater(refresh)
    onLooseTextChanged: Qt.callLater(refresh)
    onTapDrillTextChanged: Qt.callLater(refresh)
    onHeadModeChanged: Qt.callLater(refresh)     // a counterbore / countersink, or its size: a new preview
    onHeadDiaTextChanged: Qt.callLater(refresh)
    onHeadDepthTextChanged: Qt.callLater(refresh)
    onHeadAngleTextChanged: Qt.callLater(refresh)
    onClearTextChanged: Qt.callLater(refresh)
    onTaperTextChanged: Qt.callLater(refresh)
    function refresh() {
        skinNow()
        if (!open)
            return
        // The picks lit while Ctrl/Shift shows the model as it is, or while there's nothing to preview yet.
        selection.selected = showPicks || !ready ? picks.map(p => ({ kind: "face", index: p.index })) : []
        selection.redraw()
        if (!ready) {
            stopPreview()
            selection.selected = picks.map(p => ({ kind: "face", index: p.index }))
            selection.redraw()
            return
        }
        if (showPicks) {
            redo = false
            return
        }
        rework()
    }
    function rework(now) {
        // One still working is out of date: started again a moment after the last change (clicks in a row make one
        // preview, not one each), the old one stopped by Document as the new one starts. It used to run to its end
        // first: picking 24 one-inch holes one by one, over 10 s a click (owner, 2026-11-20).
        if (computing && !now) {
            redo = true
            again.restart()
            return
        }
        const s = spec(), k = JSON.stringify(s)
        if (previewOn && k === shownKey) {
            if (computing)
                doc.stopChamferPreview()             // back to what's shown: the running one isn't wanted
            computing = false
            redo = false
            return
        }
        computing = true
        redo = false
        pendingKey = k
        doc.chamferPreview(s, previewFaces, previewEdges)
    }
    Timer { id: again; interval: 250; onTriggered: if (tool.open && tool.redo) tool.rework(true) }
    function stopPreview() {
        again.stop()
        computing = false
        redo = false
        shownKey = ""
        previewOn = false
        stale = false
        previewNote = ""
        doc.dropChamferPreview()
        selection.redraw(true)
    }
    Connections {
        target: doc
        function onChamferFinished(r) {
            if (!tool.submitted)
                return
            tool.submitted = false
            tool.stopPreview()
            tool.selection.clear()
            if (!r.ok)
                tool.say(r.why, tool.readingMs(r.why))
            else {
                const text = (r.note ? r.note + " " : "") + "Threaded in " + r.seconds.toFixed(1) + " s"
                tool.say(text, r.note ? tool.readingMs(text) : 0)
            }
        }
        function onChamferPreviewReady(ok, note) {
            if (!tool.open || !tool.computing)
                return
            tool.computing = false
            tool.stale = !ok && tool.previewOn
            tool.previewOn = ok || tool.previewOn
            if (ok)
                tool.shownKey = tool.pendingKey
            tool.previewNote = ok || !tool.previewOn ? note : (note || "This thread can't be cut here") + " (the preview shows the last one that could be)"
            tool.selection.redraw(true)
            if (tool.redo)
                tool.rework()
        }
    }

    // --- what the picks and the thread say ---------------------------------------------------------------------
    function inches(mm) { return Units.show(mm, "in") }
    function mmText(mm) { return Units.show(mm, "mm") }
    function size(mm, t) { return t && t.system === "metric" ? mmText(mm) : inches(mm) }
    readonly property string pickLabel: !picks.length ? "Holes and shafts: none"
        : [holes ? holes + (holes === 1 ? " hole" : " holes") : "", shafts ? shafts + (shafts === 1 ? " shaft" : " shafts") : ""].filter(x => x).join(", ")
    readonly property string specLine: {
        const t = thread
        if (!t)
            return picks.length ? "Pick a thread size" : "Click a hole or shaft"
        const parts = [t.name + (leftHand ? "-LH" : ""), "pitch " + (t.tpi ? t.tpi + " TPI" : size(t.pitch, t))]
        const fitName = (fits.find(f => f.id === fit) || {}).label
        parts.push(fitName ? "fit " + fitName : "basic size")
        if (cnc) {
            parts.push("CNC: not modelled, the thread drawn and kept for drawings and CAM")
            if (holes)
                parts.push("holes drilled " + size(tapDrillMm, t) + (tapDrillIn.blank && tapDrillStd.label ? " (" + tapDrillStd.label + ")" : "") + " tap drill" + (end.blank ? "" : " down to the thread's end"))
            if (shafts)
                parts.push("shafts turned to " + size(2 * Threads.cutFor(t, true, 0, fit).radiusTo, t))
        } else if (holes) {
            const hc = Threads.cutFor(t, false, looseMm, fit), rootR = hc.profile.reduce((m, q) => Math.max(m, q[0]), 0)
            parts.push(inset ? "holes made " + size(2 * hc.radiusTo, t) + " (tap drill), grooves out to " + size(2 * rootR, t)
                             : "hole wall " + size(2 * rootR, t) + " (root), teeth in to " + size(2 * hc.radiusTo, t)
                               + (start.mm > 0 && !bore ? ", the root on up to the mouth" : ""))
        }
        if (shafts && !cnc)
            parts.push("shafts made " + size(2 * Threads.cutFor(t, true, looseMm, fit).radiusTo, t))
        if (printing && looseMm > 0)
            parts.push("3D printed: " + (holes ? "holes " : "") + (holes && shafts ? "and " : "") + (shafts ? "shafts " : "") + +loosePct.toFixed(3) + " % "
                       + (holes && shafts ? "looser" : holes ? "bigger" : "smaller") + " on the diameter (" + size(looseMm, t) + ")")
        if (holes && headMode && headOk && !headCuts)
            parts.push((headMode === "cbore" ? "counterbore " : "countersink ") + size(headDia.mm, t) + " across lies inside the hole: nothing to cut")
        if (holes && headCuts)
            parts.push((headMode === "cbore" ? "counterbore " : "countersink ") + size(headDia.mm, t) + " across" +
                       (headMode === "csink" ? " at " + +headAngle.deg.toFixed(2) + "°" : "") + ", " + size(headDepthMm, t) + " deep")
        if (holes && bore && start.mm > 0)
            parts.push("bore clearance " + size(2 * clearRadius, t) + " (" + size(clearExtraMm, t) + " over)" + (headMode ? " under it" : "") + " down to the thread")
        if (!cnc && holes && taper.ok && taper.deg > 0 && (!inset || (bore && start.mm > 0)))
            parts.push(inset ? "tooth tapering in over " + +taper.deg.toFixed(2) + "°" : "tooth tapering to a point at both ends over " + +taper.deg.toFixed(2) + "°")
        if (shafts && chamfer && chamferIn.ok)
            parts.push("free ends chamfered 45° × " + size(chamferIn.mm, t))
        if (shafts && hasHead)
            parts.push(headStyle === "runout" ? (runoutDepthIn.ok && runoutWidthIn.ok ? "runout groove at the head " + size(runoutDepthIn.mm, t) + " below the root, " + size(runoutWidthIn.mm, t) + " wide" : "runout groove at the head")
                                              : (joinIn.ok ? "45° bevel joining the head, " + size(joinIn.mm, t) + " out" : "bevel joining the head"))
        if (t.taper)
            parts.push("cut straight for now (tapers come next)")
        return parts.join("  ·  ")
    }

    // --- the rows ----------------------------------------------------------------------------------------------
    component Chip: Rectangle {
        id: chip
        property string label
        property bool on: false
        property bool dim: false
        property bool clearable: false
        property bool clearSlot: false
        // A switch (owner, 2026-11-21: toggles that look like "actual light switch iOS style toggles", not "on/off"
        // words): a track and knob on the left, the label beside it.
        property bool toggle: false
        property bool flipIcon: false       // two arrows passing each other, in the switch's place (Other Side)
        // Two ways (a label each side of the switch; on = the right one): the side that's chosen in full colour.
        property string rightLabel: ""
        readonly property bool twoWay: rightLabel !== ""
        property int minWidth: 110
        signal clicked()
        signal cleared()
        height: 34
        width: twoWay ? Math.max(minWidth, chipText.implicitWidth + rightText.implicitWidth + 30 + 44)
                      : Math.max(minWidth, chipText.implicitWidth + 28 + (clearSlot ? 22 : 0) + (toggle || flipIcon ? 38 : 0))
        Rectangle {
            id: track
            visible: chip.toggle
            x: chip.twoWay ? chipText.x + chipText.implicitWidth + 11 : 10
            anchors.verticalCenter: parent.verticalCenter
            width: 30
            height: 18
            radius: 9
            color: chip.on || chip.twoWay ? tool.theme.accent : Qt.rgba(tool.theme.textMuted.r, tool.theme.textMuted.g, tool.theme.textMuted.b, 0.45)
            Behavior on color { ColorAnimation { duration: 120 } }
            Rectangle {
                width: 14
                height: 14
                radius: 7
                y: 2
                x: chip.on ? parent.width - width - 2 : 2
                color: "white"
                Behavior on x { NumberAnimation { duration: 120; easing.type: Easing.OutCubic } }
            }
        }
        // Drawn here (no picture file): one arrow up and right, one beside it down and left, both at 45 degrees,
        // as tall as the switch it replaced and wider. Turned half round when on: the ends traded.
        Canvas {
            id: flipArrows
            visible: chip.flipIcon
            x: 8
            anchors.verticalCenter: parent.verticalCenter
            width: 30
            height: 28
            rotation: chip.on ? 180 : 0
            Behavior on rotation { NumberAnimation { duration: 200; easing.type: Easing.OutCubic } }
            property color first: tool.theme.textPrimary
            property color second: tool.theme.accent
            onFirstChanged: requestPaint()
            onSecondChanged: requestPaint()
            onPaint: {
                const g = getContext("2d")
                g.reset()
                g.lineWidth = 2.6
                g.lineCap = "round"
                g.lineJoin = "round"
                const arrow = (c, x0, y0, x1, y1, hx, hy) => {
                    g.strokeStyle = c
                    g.beginPath()
                    g.moveTo(x0, y0); g.lineTo(x1, y1)
                    g.moveTo(x1 + hx * 8, y1); g.lineTo(x1, y1); g.lineTo(x1, y1 + hy * 8)
                    g.stroke()
                }
                arrow(first, 3, 19, 18, 4, -1, 1)       // up and right, its head at the top right
                arrow(second, 27, 9, 12, 24, 1, -1)     // down and left, beside it
            }
        }
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
        border.color: on || twoWay ? tool.theme.accent : chipArea.containsMouse && !dim ? tool.theme.textSecondary : tool.theme.border
        border.width: 1.5
        opacity: dim ? 0.45 : 1
        Text {
            id: chipText
            x: chip.twoWay ? 11 : (chip.width - implicitWidth) / 2 + (chip.clearSlot ? -11 : 0) + (chip.toggle || chip.flipIcon ? 19 : 0)
            anchors.verticalCenter: parent.verticalCenter
            text: chip.label
            color: chip.twoWay ? (chip.on ? tool.theme.textMuted : tool.theme.textPrimary) : chip.on ? tool.theme.textPrimary : tool.theme.textSecondary
            font.pixelSize: 12
            horizontalAlignment: Text.AlignHCenter   // a two-line label ("Chamfered\nEnd") centred line by line
            lineHeight: 0.95
        }
        Text {
            id: rightText
            visible: chip.twoWay
            anchors.right: parent.right
            anchors.rightMargin: 11
            anchors.verticalCenter: parent.verticalCenter
            text: chip.rightLabel
            color: chip.on ? tool.theme.textPrimary : tool.theme.textMuted
            font.pixelSize: 12
        }
        MouseArea {
            id: chipArea
            anchors.fill: parent
            hoverEnabled: true
            enabled: !chip.dim
            cursorShape: Qt.PointingHandCursor
            onClicked: chip.clicked()
        }
        Text {
            visible: chip.clearable
            anchors.right: parent.right
            anchors.rightMargin: 10
            anchors.verticalCenter: parent.verticalCenter
            text: "✕"
            color: clearArea.containsMouse ? tool.theme.textPrimary : tool.theme.textSecondary
            font.pixelSize: 13
            MouseArea {
                id: clearArea
                anchors.fill: parent
                anchors.margins: -6
                enabled: chip.clearable
                hoverEnabled: true
                cursorShape: Qt.PointingHandCursor
                onClicked: chip.cleared()
            }
        }
    }
    component Box: Rectangle {
        id: box
        property alias text: input.text
        property alias input: input
        property string tag: ""
        property bool good: true
        property string placeholder: ""
        signal edited(string text)
        height: 34
        width: 150
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.96)
        border.color: !box.good ? tool.theme.warning : input.activeFocus ? tool.theme.accent : tool.theme.border
        border.width: 1.5
        Text {
            id: tagText
            anchors.left: parent.left
            anchors.leftMargin: 10
            anchors.verticalCenter: parent.verticalCenter
            text: box.tag
            color: tool.theme.textSecondary
            font.pixelSize: box.tag.indexOf("\n") >= 0 ? 11 : 12
            lineHeight: 0.9
        }
        TextInput {
            id: input
            anchors.fill: parent
            anchors.leftMargin: tagText.implicitWidth + 16
            anchors.rightMargin: 10
            verticalAlignment: TextInput.AlignVCenter
            color: tool.theme.textPrimary
            selectionColor: tool.theme.selection
            selectedTextColor: tool.theme.windowBg
            font.pixelSize: 14
            clip: true
            onTextEdited: box.edited(text)
            onAccepted: tool.done()
            Text {
                visible: !input.text && !input.activeFocus
                anchors.verticalCenter: parent.verticalCenter
                text: box.placeholder
                color: tool.theme.textMuted
                font.pixelSize: 12
            }
        }
    }

    // A pill with its boxes under it, glided out while `open` (as the Browser's tree folds): the Clearance bore's
    // Extra; a Counterbore's Diameter and Depth; a Countersink's Diameter and Angle; a shaft's Chamfer size; the head
    // join's bevel size, or the runout groove's Depth and Width. The boxes are the pill's own children.
    component DrawerPill: Column {
        id: hp
        property string label
        property string rightLabel: ""
        property string pillName
        property bool on: false
        property bool dim: false
        property bool open: false
        property int rows: 1
        property int minWidth: 150
        default property alias boxes: inner.data
        signal clicked()
        spacing: 0
        Chip {
            id: pill
            objectName: hp.pillName
            label: hp.label
            rightLabel: hp.rightLabel
            toggle: true
            minWidth: hp.minWidth
            on: hp.on
            dim: hp.dim
            onClicked: hp.clicked()
        }
        Item {
            id: drawer
            width: pill.width
            height: hp.open ? 38 * hp.rows : 0
            clip: true
            Behavior on height {
                NumberAnimation { duration: 400; easing.type: Easing.BezierSpline; easing.bezierCurve: [0.55, 0.0, 0.75, 0.95, 1, 1] }
            }
            Column {
                id: inner
                width: drawer.width
                y: drawer.height - height       // slides down out from under the pill
                topPadding: 4
                spacing: 4
            }
        }
    }

    Column {
        id: options
        objectName: "threadOptions"
        visible: tool.open
        anchors.top: parent.top
        anchors.topMargin: 14
        anchors.horizontalCenter: parent.horizontalCenter
        spacing: 8
        // What's picked (✕ clears it), the thread (opens the list), and the nearest sizes.
        Row {
            x: (options.width - width) / 2
            spacing: 8
            Chip {
                objectName: "threadPicks"
                label: tool.pickLabel
                minWidth: 170
                on: tool.picks.length > 0
                clearSlot: true
                clearable: tool.picks.length > 0
                onCleared: tool.clearPicks()
            }
            Chip {
                id: threadButton
                objectName: "threadButton"
                label: (tool.thread ? "Thread: " + tool.thread.name : "Thread: pick a size") + "   ▾"
                minWidth: 200
                on: tool.listOpen
                dim: !tool.picks.length
                onClicked: {
                    tool.listOpen = !tool.listOpen
                    if (tool.listOpen) {
                        tool.query = ""
                        tool.highlight = Math.max(0, tool.rows.findIndex(r => !r.sep && r.key === tool.key))
                        Qt.callLater(() => { searchBox.input.forceActiveFocus(); listView.positionViewAtIndex(tool.highlight, ListView.Center) })
                    }
                }
            }
        }
        // 3D Printed or CNC (owner, 2026-12-10), its boxes just under it: 3D Printed's Allowance (and a hole's tooth
        // Taper), CNC's Tap Drill. The room for two rows is kept, so nothing below moves when it's switched.
        Item {
            width: options.width
            height: 34 + 76
            DrawerPill {
                x: (parent.width - width) / 2
                label: "3D Printed"; rightLabel: "CNC"; pillName: "threadMode"
                minWidth: 300
                rows: tool.cnc ? 1 : (tool.holes || !tool.picks.length ? 2 : 1)
                on: tool.cnc
                open: !tool.cnc || tool.holes || !tool.picks.length
                onClicked: tool.cnc = !tool.cnc
                Box {
                    objectName: tool.cnc ? "threadTapDrill" : "threadLoose"; width: parent.width
                    tag: tool.cnc ? "Tap Drill" : "Allowance"
                    text: tool.cnc ? tool.tapDrillText : tool.looseText
                    good: tool.cnc ? tool.tapDrillIn.ok && tool.tapDrillMm > 0 : tool.looseParsed.ok
                    placeholder: tool.cnc ? (tool.thread ? tool.size(tool.tapDrillStd.mm, tool.thread) + (tool.tapDrillStd.label ? " (" + tool.tapDrillStd.label + ")" : "") : "")
                                          : "1 %"
                    onEdited: t => { if (tool.cnc) tool.tapDrillText = t; else tool.looseText = t }
                }
                // Its Taper (owner, 2026-12-10): the tooth tapers to a point at both its ends, wherever they are.
                Box {
                    objectName: "threadTaper"; width: parent.width; tag: "Taper"
                    visible: !tool.cnc && (tool.holes || !tool.picks.length)
                    text: tool.taperText
                    good: tool.taper.ok
                    onEdited: t => { tool.taperText = t }
                }
            }
        }
        // The nearest sizes and Left hand, the thread's own choices (owner, 2026-11-21). Always there (Left hand
        // with it), so nothing below moves as sizes come and go.
        Row {
            objectName: "threadNear"
            x: (options.width - width) / 2
            spacing: 8
            Text { height: 34; verticalAlignment: Text.AlignVCenter; text: "Nearest"; color: tool.theme.textSecondary; font.pixelSize: 12; visible: tool.nearChips.length > 0 }
            Repeater {
                model: tool.nearChips
                Chip {
                    required property var modelData
                    required property int index
                    objectName: "threadNear " + modelData.key
                    label: modelData.name
                    minWidth: 90
                    on: tool.key === modelData.key
                    onClicked: tool.key = modelData.key
                }
            }
            Chip {
                objectName: "threadLeft"
                label: "Left hand"
                toggle: true
                minWidth: 120
                on: tool.leftHand
                onClicked: tool.leftHand = !tool.leftHand
            }
        }
        Row {
            x: (options.width - width) / 2
            spacing: 8
            Box {
                objectName: "threadStart"
                tag: "Start of\nthread"
                text: tool.startText
                good: tool.startOk && tool.headOk
                onEdited: t => tool.startText = t
            }
            Box {
                objectName: "threadEnd"
                tag: "End of\nthread"
                text: tool.endText
                good: tool.endOk
                placeholder: "full length"
                onEdited: t => tool.endText = t
            }
            // Other Side (owner, 2026-11-21: two arrows passing each other, "relative to show you are flipping it"):
            // Start, and the counterbore, countersink or chamfer with it, on the hole's or shaft's other end.
            Chip {
                objectName: "threadFlip"
                label: "Other Side"
                flipIcon: true
                minWidth: 140
                on: tool.flipEnds
                dim: !tool.bothOpen
                onClicked: tool.flipEnds = !tool.flipEnds
            }
            Rectangle {
                objectName: "threadDone"
                width: 80
                height: 34
                radius: 8
                color: tool.theme.success
                opacity: tool.ready ? 1 : 0.5
                Text { anchors.centerIn: parent; text: "Done"; color: tool.theme.windowBg; font.pixelSize: 12; font.bold: true }
                MouseArea { anchors.fill: parent; cursorShape: Qt.PointingHandCursor; onClicked: tool.done() }
            }
        }
        // The hole's mouth: a counterbore or countersink for the screw's head (one at a time), and the clearance bore
        // from under it down to Start of thread; each switched-on one's boxes under its own pill, glided open and shut
        // as the Browser's tree folds. The room under the row is kept, so nothing below moves.
        Item {
            width: options.width
            height: 34 + 76
            Row {
                x: (parent.width - width) / 2
                spacing: 8
                DrawerPill {
                    label: "Chamfered\nEnd"; pillName: "threadChamfer"   // owner, 2026-11-24: "Chamfered End" on 2 lines
                    visible: tool.picks.length > 0 && !tool.holes
                    on: tool.chamfer
                    dim: !tool.thread || !tool.picks.some(p => p.openStart || p.openEnd)   // no free end, nothing to chamfer
                    open: tool.chamfer && visible && !dim
                    onClicked: tool.chamfer = !tool.chamfer
                    Box {
                        objectName: "threadChamferSize"; width: parent.width; tag: "Size"
                        text: tool.chamferText
                        good: tool.chamferIn.ok && tool.chamferIn.mm > 0
                        onEdited: t => { tool.chamferText = t; tool.chamferEdited = true }
                    }
                }
                // Where the thread runs up to a head (owner, 2026-11-21): left the bevel joining it, right the runout
                // groove; shown only when a picked shaft ends at something wider than itself.
                DrawerPill {
                    label: "Chamfered Head Join"; rightLabel: "Runout Cut"; pillName: "threadHeadJoin"
                    rows: tool.headStyle === "runout" ? 2 : 1
                    visible: tool.picks.length > 0 && !tool.holes && tool.hasHead
                    on: tool.headStyle === "runout"
                    dim: !tool.thread
                    open: visible && !dim
                    onClicked: tool.headStyle = tool.headStyle === "runout" ? "join" : "runout"
                    Box {
                        objectName: tool.headStyle === "runout" ? "threadRunoutDepth" : "threadJoinSize"; width: parent.width
                        tag: tool.headStyle === "runout" ? "Depth" : "Size"
                        text: tool.headStyle === "runout" ? tool.runoutDepthText : tool.joinText
                        good: tool.headStyle === "runout" ? tool.runoutDepthIn.ok && tool.runoutDepthIn.mm > 0 : tool.joinIn.ok && tool.joinIn.mm > 0
                        onEdited: t => {
                            if (tool.headStyle === "runout") { tool.runoutDepthText = t; tool.runoutDepthEdited = true }
                            else { tool.joinText = t; tool.joinEdited = true }
                        }
                    }
                    Box {
                        objectName: "threadRunoutWidth"; width: parent.width; tag: "Width"
                        visible: tool.headStyle === "runout"
                        text: tool.runoutWidthText
                        good: tool.runoutWidthIn.ok && tool.runoutWidthIn.mm > 0
                        onEdited: t => { tool.runoutWidthText = t; tool.runoutWidthEdited = true }
                    }
                }
                DrawerPill {
                    label: "Bore Clearance"; pillName: "threadBore"
                    visible: tool.holes || !tool.picks.length
                    on: tool.bore
                    dim: !tool.holes || !(tool.start.mm > 0)
                    open: tool.bore && tool.holes && tool.start.mm > 0
                    onClicked: tool.bore = !tool.bore
                    Box {
                        objectName: "threadBoreExtra"; width: parent.width; tag: "Extra"
                        text: tool.clearText
                        good: tool.clearParsed.ok && tool.clearExtraMm >= 0
                        onEdited: t => { tool.clearText = t; tool.clearEdited = true }
                    }
                }
                DrawerPill {
                    label: "Counterbore"; pillName: "threadCbore"; rows: 2
                    visible: tool.holes || !tool.picks.length
                    on: tool.headMode === "cbore"
                    dim: !tool.holes || !tool.thread
                    open: on
                    onClicked: tool.setHead("cbore")
                    Box {
                        objectName: "threadCboreDia"; width: parent.width; tag: "Diameter"
                        text: tool.headDiaText
                        good: tool.headDia.ok && tool.headDia.mm / 2 > tool.clearRadius
                        onEdited: t => { tool.headDiaText = t; tool.headDiaEdited = true }
                    }
                    Box {
                        objectName: "threadCboreDepth"; width: parent.width; tag: "Depth"
                        text: tool.headDepthText
                        good: tool.headDepthIn.ok && tool.headDepthIn.mm > 0
                        onEdited: t => { tool.headDepthText = t; tool.headDepthEdited = true }
                    }
                }
                DrawerPill {
                    label: "Countersink"; pillName: "threadCsink"; rows: 2
                    visible: tool.holes || !tool.picks.length
                    on: tool.headMode === "csink"
                    dim: !tool.holes || !tool.thread
                    open: on
                    onClicked: tool.setHead("csink")
                    Box {
                        objectName: "threadCsinkDia"; width: parent.width; tag: "Diameter"
                        text: tool.headDiaText
                        good: tool.headDia.ok && tool.headDia.mm / 2 > tool.clearRadius
                        onEdited: t => { tool.headDiaText = t; tool.headDiaEdited = true }
                    }
                    Box {
                        objectName: "threadCsinkAngle"; width: parent.width; tag: "Angle"
                        text: tool.headAngleText
                        good: tool.headAngle.ok && tool.headDepthMm > 0
                        onEdited: t => { tool.headAngleText = t; tool.headAngleEdited = true }
                    }
                }
            }
        }
        // What will be made, then what the preview found. Always there, so nothing moves when they fill.
        Item {
            width: options.width
            height: 18
            Text { objectName: "threadSpec"; anchors.centerIn: parent; text: tool.specLine; color: tool.theme.textSecondary; font.pixelSize: 12 }
        }
        Item {
            width: options.width
            height: 18
            Text { anchors.centerIn: parent; text: tool.previewNote; color: tool.theme.warning; font.pixelSize: 12 }
        }
    }

    // --- the thread list, under its button --------------------------------------------------------------------
    Rectangle {
        id: list
        objectName: "threadListPanel"
        visible: tool.open && tool.listOpen
        // On the right, under the view cube (owner, 2026-11-20), clear of the rows and the model's middle.
        x: tool.width - width - 16
        y: tool.belowCube + 12
        width: 360
        height: 360
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.98)
        border.color: tool.theme.border
        border.width: 1.5
        z: 5
        MouseArea { anchors.fill: parent; onWheel: w => w.accepted = false }       // clicks stay on the list
        Column {
            anchors.fill: parent
            anchors.margins: 8
            spacing: 6
            Row {
                spacing: 6
                Box {
                    id: searchBox
                    objectName: "threadSearch"
                    width: 344 - 6 - kindRow.width
                    tag: "⌕"
                    placeholder: "M6, 1/4-20, npt 1/2, acme …"
                    text: tool.query
                    onEdited: t => { tool.query = t; tool.highlight = Math.max(0, tool.rows.findIndex(r => !r.sep)) }
                    input.Keys.onPressed: e => {
                        const step = d => { let i = tool.highlight
                                            do { i += d } while (i >= 0 && i < tool.rows.length && tool.rows[i].sep)
                                            if (i >= 0 && i < tool.rows.length) { tool.highlight = i; listView.positionViewAtIndex(i, ListView.Contain) } }
                        if (e.key === Qt.Key_Down) { step(1); e.accepted = true }
                        else if (e.key === Qt.Key_Up) { step(-1); e.accepted = true }
                        else if (e.key === Qt.Key_Return || e.key === Qt.Key_Enter) {
                            const r = tool.rows[tool.highlight]
                            if (r && !r.sep) { tool.key = r.key; tool.listOpen = false }
                            e.accepted = true
                        }
                    }
                }
                Row {
                    id: kindRow
                    spacing: 4
                    Repeater {
                        model: Threads.kinds
                        Chip {
                            required property var modelData
                            objectName: "threadKind " + modelData.id
                            label: modelData.label
                            minWidth: 80
                            on: tool.kind === modelData.id
                            onClicked: tool.kind = modelData.id
                        }
                    }
                }
            }
            // The class of fit, for the chosen thread (always this tall: the list never moves).
            Row {
                height: 30
                spacing: 4
                Text {
                    anchors.verticalCenter: parent.verticalCenter
                    width: 32
                    text: "Fit"
                    color: tool.theme.textSecondary
                    font.pixelSize: 12
                }
                Repeater {
                    model: tool.fits
                    Chip {
                        required property var modelData
                        objectName: "threadFit " + modelData.id
                        label: modelData.label
                        minWidth: tool.fits.length > 3 ? 74 : 98
                        on: tool.fit === modelData.id
                        onClicked: tool.chooseFit(modelData.id)
                    }
                }
                Text {
                    visible: !!tool.thread && !tool.fits.length
                    anchors.verticalCenter: parent.verticalCenter
                    text: "Basic size (classes for this kind come later)"
                    color: tool.theme.textSecondary
                    font.pixelSize: 12
                }
            }
            ListView {
                id: listView
                objectName: "threadList"
                width: 344
                height: 360 - 16 - 34 - 6 - 30 - 6
                clip: true
                model: tool.rows
                boundsBehavior: Flickable.StopAtBounds
                delegate: Item {
                    required property var modelData
                    required property int index
                    width: listView.width
                    height: modelData.sep ? 11 : 26
                    objectName: modelData.sep ? "threadSep" : "threadRow " + modelData.key
                    Rectangle { visible: !!modelData.sep; anchors.centerIn: parent; width: parent.width - 12; height: 1; color: tool.theme.border }
                    Rectangle {
                        visible: !modelData.sep
                        anchors.fill: parent
                        radius: 5
                        color: index === tool.highlight || rowArea.containsMouse ? Qt.rgba(tool.theme.accent.r, tool.theme.accent.g, tool.theme.accent.b, 0.18) : "transparent"
                        border.color: !modelData.sep && modelData.key === tool.key ? tool.theme.accent : "transparent"
                    }
                    Text {
                        visible: !modelData.sep
                        anchors.left: parent.left
                        anchors.leftMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        text: modelData.name || ""
                        color: tool.theme.textPrimary
                        font.pixelSize: 12
                    }
                    Text {
                        visible: !modelData.sep
                        anchors.right: parent.right
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        text: modelData.family || ""
                        color: tool.theme.textMuted
                        font.pixelSize: 11
                    }
                    MouseArea {
                        id: rowArea
                        anchors.fill: parent
                        enabled: !modelData.sep
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onClicked: { tool.key = modelData.key; tool.listOpen = false }
                    }
                }
            }
        }
    }
}
