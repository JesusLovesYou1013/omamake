import QtQuick
import "Units.js" as Units

// REVOLVE (owner, 2026-11-18, GB-098): pick one or more sketch profiles or flat faces on one plane, as Extrude does,
// then the axis to turn them about: a sketch line (a construction line too) or the origin's X, Y or Z axis (clicked
// in the view, or the X / Y / Z chips when the origin isn't shown). The amount is an angle (360° to start) or a
// distance: the arc along the outer curve, where the profile is farthest from the axis, like a tape measure wrapped
// round it (angle = distance / that radius); the other one is shown beside it. One Side or Symmetric (the angle is
// the whole turn, half each way), Flip, and Extrude's operations but Intersect: Auto, Join, Cut, New Body, New
// Component. Done hands the spec ({kind: "revolve", ...}) to Extrude's own path (Document::extrudeInBackground):
// the same areas, the same join, cut and body logic, the same history step. Looks like ExtrudeTool on purpose.
// Start offset (owner, 2026-11-18): the whole turn moved round the axis without changing the amount, for a sketch
// that isn't on quite the right face. Dragged by the arrow handle on the outer curve, or typed in the Start box
// (degrees, or a length along the outer curve); the arc it makes is shown beside it. Only a preview until Done.
// Auto axis (owner, 2026-11-19): with the profile picked and no axis yet, a line by itself in its sketch (normal,
// construction or projected), or else the origin axis it's drawn against, is taken as the axis and the turn set to
// 360° (Document::revolveAutoAxis; only when exactly one fits). The Axis chip says "(auto)"; its ✕ takes it back,
// and no other is picked for the user again until Revolve is opened anew.
Item {
    id: tool
    required property var theme
    required property var selection              // Selection.qml
    required property var previewA                // MeshGeometry for the turned shape
    required property var wireA                   // and its outline
    property var project: p => Qt.point(0, 0)     // a 3D point on the screen (Main.toScreen)
    property var lineAt: (x, y) => null           // a shown sketch's line under the pointer (Main), or null
    property int fadeMs: 250

    property bool open: false
    onOpenChanged: {
        selection.clickHook = open ? viewClicked : null
        if (open)
            return
        const box = tool.Window.activeFocusItem
        for (let f = box; f; f = f.parent)
            if (f === tool) {
                box.focus = false
                return
            }
    }
    property var areas: []
    property var axis: null                       // {kind: "sketch_line", sketch, index} or {kind: "origin", name, part: "axis"}
    property bool axisAuto: false                 // the axis was picked for the user (not clicked)
    property bool autoOff: false                  // the user took an axis back: none is picked for them again
    property string mode: "one"                   // "one" | "symmetric"
    property string amount: "angle"               // "angle" | "distance"
    property string angleText: "360°"
    property string arcText: "1.000 in"
    property bool flipped: false
    property string startText: "0°"               // the start offset: degrees, or a length along the outer curve
    property string op1: "auto"
    property var skip1: []
    property string picking: "profile"            // what a plain click picks: "profile" or "axis"
    property var plan: null
    property var frame: null
    property int tick: 0                          // bumped while open so the axis line follows the view
    readonly property bool ready: areas.length > 0 && !!axis
    readonly property real rowsBottom: open ? options.y + options.height : 0

    signal say(string text, int ms)
    function readingMs(text) { return Math.min(60000, 2000 + 70 * text.length) }
    signal finished()

    visible: open || fadeOut.running
    opacity: open ? 1 : 0
    Behavior on opacity { NumberAnimation { id: fadeOut; duration: tool.fadeMs } }

    function isArea(p) { return !!p && (p.kind === "profile" || (p.kind === "face" && doc.facePlane(p.index).flat)) }
    function isAxis(p) { return !!p && (p.kind === "sketch_line" || (p.kind === "origin" && p.part === "axis")) }
    // A click in the view while Revolve is open. A sketch line under the pointer (or an origin axis) is the axis
    // while the Axis row is the one picking, or whenever the click isn't on an area; a profile or flat face is
    // added or taken away (Ctrl or Shift isn't needed: there is no To Object here).
    function viewClicked(part, adding, x, y) {
        const line = x === undefined ? null : lineAt(x, y)
        const axisPart = line || (isAxis(part) ? part : null)
        if (axisPart && (picking === "axis" || !isArea(part)) && !(adding && isArea(part))) {
            setAxis(axisPart)
            return
        }
        if (isArea(part)) {
            const picked = selection.selected.some(p => selection.same(p, part))
            selection.selected = picked ? selection.selected.filter(p => !selection.same(p, part))
                                        : selection.selected.concat([part])
            return
        }
        if (part)
            say("Click a profile or a flat face to revolve, and a sketch line or an origin axis to revolve it about.", 0)
    }
    function axisName(a) {
        if (!a) return picking === "axis" ? "Click the axis…" : "Axis: none"
        return (a.kind === "origin" ? "Axis: " + a.name : "Axis: sketch line") + (axisAuto ? " (auto)" : "")
    }
    // The axis picked for the user, if one plainly fits; the turn goes to a whole 360°.
    function autoAxis() {
        if (autoOff || (axis && !axisAuto) || !areas.length)
            return
        const r = doc.revolveAutoAxis({ kind: "revolve", areas: areas })
        if (!r.axis) {
            if (axisAuto)                 // the profile changed and the one picked no longer fits
                clearAxis(true)
            return
        }
        if (axis && axisAuto && selection.same(axis, r.axis))
            return
        setAxis(r.axis)
        axisAuto = true
        amount = "angle"
        angleText = "360°"
        say(r.why === "line" ? "The line by itself is the axis, 360°. ✕ on Axis to pick another."
                             : "Drawn against the origin's " + r.axis.name + " axis: that's the axis, 360°. ✕ on Axis to pick another.", 0)
    }
    function setAxis(p) {
        if (areas.length) {
            const f = doc.revolveFrame(Object.assign(spec(), { axis: p }))
            if (!f.ok) {
                say(f.why, 0)
                return
            }
        }
        // The axis is lit with the areas (gather leaves it out of them).
        const keep = selection.selected.filter(q => !isAxis(q))
        axisAuto = false
        axis = p
        picking = "profile"
        selection.selected = keep.concat([p])
    }
    function clearAxis(quiet) {
        if (!quiet)
            autoOff = true                // the user's ✕: their pick from now on
        axisAuto = false
        axis = null
        picking = "axis"
        selection.selected = selection.selected.filter(q => !isAxis(q))
    }

    function opOf() { return plan && plan.sides && plan.sides[0] ? plan.sides[0].op : "new" }
    function fillOf() {
        return opOf() === "cut" ? Qt.rgba(0.9, 0.12, 0.12, 0.22) : Qt.rgba(0.2, 0.5, 1.0, 0.14)
    }
    function lineOf() {
        return opOf() === "cut" ? Qt.rgba(1.0, 0.2, 0.2, 1) : Qt.rgba(0.3, 0.62, 1.0, 1)
    }

    function parseLen(text) {
        let s = String(text).trim()
        if (!s)
            return { ok: false }
        let sign = 1
        if (s[0] === "-") { sign = -1; s = s.slice(1).trim() }
        const v = Units.parse(s)
        if (v)
            return { ok: true, mm: sign * v.mm, formula: "" }
        if (/[A-Za-z_À-￿]/.test(s) || /[-+*\/^()]/.test(s)) {
            const r = doc.evaluateExpression(sign < 0 ? "-(" + s + ")" : s, "length")
            if (r.ok)
                return { ok: true, mm: r.value, formula: r.names.length ? String(text).trim() : "" }
            return { ok: false, why: r.error }
        }
        return { ok: false }
    }
    function parseDeg(text) {
        const r = Units.parseAngle(text)
        return r ? { ok: true, deg: r.mm * 180 / Math.PI } : { ok: false }
    }
    function lenText(mm) { return Units.plain(mm, "in") }
    function degText(deg) { return String(parseFloat(deg.toFixed(3))) + "°" }
    function spec() {
        const a = parseDeg(angleText), d = parseLen(arcText)
        const sign = flipped ? -1 : 1
        const st = startOf(startText)
        return { kind: "revolve", areas: areas, axis: axis || {}, mode: mode, amount: amount,
                 angle: sign * (a.ok ? a.deg : 360), arc: sign * (d.ok ? d.mm : 0), op1: op1, skip1: skip1,
                 startAmount: st.amount, start: st.deg, startArc: st.mm }
    }
    // The Start box: a plain number or ° is degrees; a length (or a formula) is the arc along the outer curve.
    function startOf(text) {
        if (!String(text).trim())
            return { ok: true, amount: "angle", deg: 0, mm: 0 }
        const a = parseDeg(text)
        if (a.ok)
            return { ok: true, amount: "angle", deg: a.deg, mm: 0 }
        const d = parseLen(text)
        return d.ok ? { ok: true, amount: "distance", deg: 0, mm: d.mm } : { ok: false, amount: "angle", deg: 0, mm: 0 }
    }
    // The start offset's other value: the arc along the outer curve for degrees typed, the degrees for a length.
    readonly property string startConverted: {
        if (!frame || !frame.ok)
            return ""
        return startOf(startText).amount === "angle" ? "= " + lenText(frame.startArc) + " along the outer curve"
                                                     : "= " + degText(frame.start)
    }
    // The other mode's value: degrees in Distance, the outer arc in Angle.
    readonly property string converted: {
        if (!frame || !frame.ok)
            return ""
        return amount === "angle" ? "= " + lenText(Math.abs(frame.arc)) + " along the outer curve"
                                  : "= " + degText(Math.abs(frame.angle))
    }
    function setAmount(a) {
        if (a === amount)
            return
        // The value carries over: switching modes keeps the same turn.
        if (frame && frame.ok) {
            if (a === "distance")
                arcText = lenText(Math.abs(frame.arc))
            else
                angleText = degText(Math.abs(frame.angle))
        }
        amount = a
        Qt.callLater(() => { amountBox.input.forceActiveFocus(); amountBox.input.selectAll() })
    }

    property var lastSelected: []
    function areasPicked() {
        if (!open)
            return
        const next = gather()
        if (next.length > 1 && !doc.extrudeFrame({ areas: next, mode: "one", d1: 1 }).ok) {
            say("That isn't on the same plane as the rest, so it wasn't added.", 0)
            selection.selected = lastSelected
            return
        }
        if (next.length && axis && !doc.revolveFrame(Object.assign(spec(), { areas: next })).ok) {
            say(doc.revolveFrame(Object.assign(spec(), { areas: next })).why, 0)
            selection.selected = lastSelected
            return
        }
        lastSelected = selection.selected.slice()
        if (next.length && !axis)
            picking = "axis"
        refresh()
        autoAxis()
    }
    function clearAreas() {
        selection.selected = selection.selected.filter(q => isAxis(q))
        picking = "profile"
    }
    readonly property string areasLabel: {
        const faces = areas.filter(a => a.kind === "face").length, profiles = areas.length - faces
        if (!areas.length) return "Profiles: none"
        return (faces === 0 ? "Profiles: " : profiles === 0 ? "Faces: " : "Areas: ") + areas.length + " selected"
    }
    function gather() {
        const out = []
        for (const p of selection.selected) {
            if (p.kind === "profile") {
                const i = doc.profileAt(p.sketch, p.u, p.v)
                if (i >= 0 && !out.some(a => a.kind === "sketch" && a.sketch === p.sketch && a.profile === i))
                    out.push({ kind: "sketch", sketch: p.sketch, profile: i })
            } else if (p.kind === "face" && doc.facePlane(p.index).flat) {
                out.push({ kind: "face", face: p.index })
            }
        }
        return out
    }
    function pickOnlyProfile() {
        let found = null, count = 0
        for (const id of selection.profileSketches)
            for (const at of doc.profileSpots(id)) {
                count++
                found = { kind: "profile", sketch: id, index: doc.profileAt(id, at.u, at.v), u: at.u, v: at.v }
            }
        if (count === 1)
            selection.selected = [found]
    }
    function clearPreview() {
        doc.fillExtrudePreview(previewA, wireA, {}, 0)
    }
    // Every Revolve starts blank, as Extrude does.
    function blank() {
        axis = null
        axisAuto = false; autoOff = false
        mode = "one"; amount = "angle"
        angleText = "360°"; arcText = "1.000 in"
        flipped = false
        startText = "0°"
        op1 = "auto"; skip1 = []
        picking = "profile"
        plan = null; frame = null
    }
    // GB-102: opened again from the Timeline, with the settings it was made with (Main.editStep).
    function editFrom(s) {
        const parts = []
        for (const a of s.areas || []) {
            if (a.kind === "face") {
                const i = a.held ? doc.globalPart("face", a.held) : a.face
                if (i >= 0)
                    parts.push({ kind: "face", index: i })
            } else {
                for (const at of doc.profileSpots(a.sketch))
                    if (doc.profileAt(a.sketch, at.u, at.v) === a.profile) {
                        parts.push({ kind: "profile", sketch: a.sketch, index: a.profile, u: at.u, v: at.v })
                        break
                    }
            }
        }
        selection.selected = parts
        begin()
        if (s.axis && s.axis.kind)
            axis = s.axis
        axisAuto = false
        mode = s.mode || "one"
        amount = s.amount || "angle"
        flipped = (s.amount === "distance" ? s.arc : s.angle) < 0
        angleText = degText(Math.abs(s.angle === undefined ? 360 : s.angle))
        arcText = lenText(Math.abs(s.arc || 0))
        startText = s.startAmount === "distance" ? lenText(s.startArc || 0) : degText(s.start || 0)
        op1 = s.op1 || "auto"
        skip1 = s.skip1 || []
        picking = "profile"
        refresh()
    }
    function begin() {
        blank()
        // A sketch line or an origin axis already picked with the profile: that's the axis.
        const picked = selection.selected.find(q => isAxis(q))
        if (picked)
            axis = picked
        lastSelected = selection.selected.slice()
        open = true
        refresh()
        if (!areas.length)
            pickOnlyProfile()
        if (areas.length && !axis)
            picking = "axis"
        autoAxis()                        // says what it picked, if it did
        if (!areas.length)
            say("Click a profile or a flat face to revolve, then a sketch line or an origin axis to revolve it about.", 0)
        else if (!axis)
            say("Click a sketch line or an origin axis to revolve about (or the X, Y, Z chips).", 0)
        Qt.callLater(() => { amountBox.input.forceActiveFocus(); amountBox.input.selectAll() })
    }
    // One Esc: an axis pick in progress goes back to the profiles first.
    function stopPick() {
        if (picking !== "axis" || !axis)
            return false
        picking = "profile"
        return true
    }
    function cancel() {
        if (!open)
            return
        open = false
        tool.clearPreview()
        selection.selected = selection.selected.filter(q => !isAxis(q))
        finished()
    }
    property double pressedAt: 0
    function done() {
        if (!ready) {
            if (!areas.length) { cancel(); return }
            say("Pick the axis to revolve about first.", 0)
            return
        }
        pressedAt = Date.now()
        const r = doc.extrudeInBackground(spec())
        if (!r.ok) {
            say(r.why, 0)
            return
        }
        open = false
        finished()
    }
    Connections {
        target: doc
        function onExtrudeFinished(r) {
            if (!r.revolve)                       // an Extrude's: ExtrudeTool answers it
                return
            tool.clearPreview()
            tool.selection.clear()
            if (!r.ok) {
                tool.say(r.why, tool.readingMs(r.why))
                return
            }
            const show = () => {
                const s = tool.pressedAt > 0 ? (Date.now() - tool.pressedAt) / 1000 : r.seconds
                tool.pressedAt = 0
                const text = (r.note ? r.note + " " : "") + "Revolved in " + s.toFixed(1) + " s"
                tool.say(text, r.note ? tool.readingMs(text) : 0)
            }
            const w = tool.Window.window
            if (w && tool.pressedAt > 0) {
                const once = () => { w.frameSwapped.disconnect(once); show() }
                w.frameSwapped.connect(once)
                w.update()
            } else {
                show()
            }
        }
    }
    function refresh() {
        if (!open)
            return
        areas = gather()
        if (!ready) {
            frame = null; plan = null
            tool.clearPreview()
            return
        }
        redraw()
    }
    property string refusal: ""   // the frame's last refusal on show, taken away when the frame is good again
    function redraw() {
        if (!open || !ready)
            return
        frame = doc.revolveFrame(spec())
        if (!frame.ok) {
            say(frame.why, 0)
            refusal = frame.why
            tool.clearPreview()
            return
        }
        if (refusal) {
            // A refusal from half-typed text ("6" on the way to "62.832 mm") goes once the value is good again.
            refusal = ""
            say("", 1)
        }
        replan.restart()
        drawPreviewSoon()
    }
    property bool previewPending: false
    function drawPreviewSoon() {
        if (previewGate.running) {
            previewPending = true
            return
        }
        drawPreview()
        previewGate.start()
    }
    Timer {
        id: previewGate
        interval: 16
        onTriggered: if (tool.previewPending) { tool.previewPending = false; tool.drawPreview(); start() }
    }
    function drawPreview() {
        if (!ready || !open) return
        doc.fillExtrudePreview(previewA, wireA, spec(), 0)
    }
    function replanNow() {
        if (!ready || !open) return
        plan = doc.extrudePlan(spec())
    }
    Timer { id: replan; interval: 16; onTriggered: tool.replanNow() }
    Timer { running: tool.open; repeat: true; interval: 33; onTriggered: tool.tick++ }
    Connections {
        target: tool.selection
        function onSelectedChanged() { tool.areasPicked() }
    }
    onAngleTextChanged: redraw()
    onArcTextChanged: redraw()
    onModeChanged: redraw()
    onAmountChanged: redraw()
    onFlippedChanged: redraw()
    onStartTextChanged: redraw()
    onOp1Changed: redraw()
    onAxisChanged: refresh()

    function resolved() { return plan && plan.ok && plan.sides[0] ? plan.sides[0].op : "new" }
    function nameOf(op) {
        return op === "cut" ? "Cut" : op === "join" ? "Join" : op === "component" ? "New Component" : "New Body"
    }

    // --- the axis, drawn over the view while open ------------------------------------------------------
    readonly property var axisEnds: {
        tick
        if (!open || !frame || !frame.ok)
            return null
        return { a: project(frame.axisFrom), b: project(frame.axisTo) }
    }
    Rectangle {
        objectName: "revolveAxis"
        visible: !!tool.axisEnds
        x: tool.axisEnds ? tool.axisEnds.a.x : 0
        y: tool.axisEnds ? tool.axisEnds.a.y - 1.5 : 0
        width: tool.axisEnds ? Math.hypot(tool.axisEnds.b.x - tool.axisEnds.a.x, tool.axisEnds.b.y - tool.axisEnds.a.y) : 0
        height: 3
        color: tool.theme.accent
        opacity: 0.85
        transformOrigin: Item.Left
        rotation: tool.axisEnds ? Math.atan2(tool.axisEnds.b.y - tool.axisEnds.a.y, tool.axisEnds.b.x - tool.axisEnds.a.x) * 180 / Math.PI : 0
    }

    // --- the start handle: on the outer curve where the turn starts, dragged round the axis ----------------
    // Dragged along the curve's direction on the screen; a degree is however far 1° of the outer curve looks
    // there, worked out afresh at every move (the handle moves round with the drag). Whole degrees while dragging;
    // finer ones can be typed in the Start box. Nothing is made until Done.
    property int arrowHeld: 0
    readonly property var startHandle: {
        tick
        if (!open || !frame || !frame.ok || !frame.handle)
            return null
        const h = frame.handle, t = frame.tangent, step = frame.outer * Math.PI / 180
        const edge = project(h), one = project(Qt.vector3d(h.x + t.x * step, h.y + t.y * step, h.z + t.z * step))
        const dx = one.x - edge.x, dy = one.y - edge.y, len = Math.hypot(dx, dy)
        // Drawn a little out past the outer edge (away from the axis on the screen), clear of the profile and of
        // the amount box beside it; a short line joins it to the edge it turns.
        const foot = project(frame.handleFoot), ox = edge.x - foot.x, oy = edge.y - foot.y, ol = Math.hypot(ox, oy)
        const out = ol > 1 ? 44 / ol : 0
        return { edge: edge, at: Qt.point(edge.x + ox * out, edge.y + oy * out), ux: len > 1e-6 ? dx / len : 1, uy: len > 1e-6 ? dy / len : 0, perDeg: len }
    }
    function setStartDeg(deg) {
        deg = Math.max(-360, Math.min(360, deg))
        startText = degText(Math.round(deg))
    }
    Item {
        id: startArrow
        objectName: "revolveStartArrow"
        visible: !!tool.startHandle
        readonly property var h: tool.startHandle || ({ edge: Qt.point(-1000, -1000), at: Qt.point(-1000, -1000), ux: 1, uy: 0, perDeg: 0 })
        readonly property real ang: Math.atan2(h.uy, h.ux) * 180 / Math.PI
        x: h.at.x
        y: h.at.y
        z: 2                              // over the amount box when they meet
        // the thin line back to the outer edge it turns
        Rectangle {
            readonly property real lx: startArrow.h.edge.x - startArrow.h.at.x
            readonly property real ly: startArrow.h.edge.y - startArrow.h.at.y
            x: 0
            y: -0.75
            width: Math.hypot(lx, ly)
            height: 1.5
            color: tool.theme.accent
            opacity: 0.7
            transformOrigin: Item.Left
            rotation: Math.atan2(ly, lx) * 180 / Math.PI
        }
        // the stem along the curve, both ways (the offset turns either way), a head at each end
        Rectangle {
            x: -46
            y: -1.5
            width: 92
            height: 3
            color: tool.theme.accent
            transformOrigin: Item.Center
            rotation: startArrow.ang
        }
        Repeater {
            model: [1, -1]
            Text {
                required property int modelData
                x: startArrow.h.ux * 46 * modelData - width / 2
                y: startArrow.h.uy * 46 * modelData - height / 2
                text: "➤"
                rotation: startArrow.ang + (modelData < 0 ? 180 : 0)
                color: tool.theme.accent
                font.pixelSize: 15
            }
        }
        Rectangle {
            id: startGrip
            objectName: "revolveStartGrip"
            x: -15
            y: -15
            width: 30
            height: 30
            radius: 15
            color: startArea.pressed || startArea.containsMouse ? tool.theme.accent : tool.theme.panelRaised
            border.color: tool.theme.accent
            border.width: 2
            Text {
                anchors.centerIn: parent
                text: "↻"
                color: startArea.pressed || startArea.containsMouse ? tool.theme.windowBg : tool.theme.accent
                font.pixelSize: 16
            }
            MouseArea {
                id: startArea
                readonly property bool held: containsMouse || pressed
                property bool counted: false
                onHeldChanged: { if (held !== counted) { tool.arrowHeld += held ? 1 : -1; counted = held } }
                Component.onDestruction: if (counted) tool.arrowHeld -= 1
                anchors.fill: parent
                anchors.margins: -4
                hoverEnabled: true
                cursorShape: Qt.SizeAllCursor
                property point last
                property real raw: 0
                onPressed: mouse => {
                    last = mapToItem(tool, mouse.x, mouse.y)
                    raw = tool.frame && tool.frame.ok ? tool.frame.start : 0
                }
                onPositionChanged: mouse => {
                    const hd = tool.startHandle
                    if (!pressed || !hd || hd.perDeg < 1e-3)
                        return
                    const p = mapToItem(tool, mouse.x, mouse.y)
                    raw += ((p.x - last.x) * hd.ux + (p.y - last.y) * hd.uy) / hd.perDeg
                    last = p
                    tool.setStartDeg(raw)
                }
            }
        }
    }

    // --- the amount box, ON the profile as Extrude's distance box is, with the other mode's value under it ---
    component Amount: Rectangle {
        id: box
        property alias text: input.text
        property alias input: input
        property bool valid: true
        signal edited(string text)
        height: 34
        width: 132
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.96)
        border.color: !box.valid ? tool.theme.warning : input.activeFocus ? tool.theme.accent : tool.theme.border
        border.width: 1.5
        TextInput {
            id: input
            anchors.fill: parent
            anchors.leftMargin: 10
            anchors.rightMargin: 28
            verticalAlignment: TextInput.AlignVCenter
            color: tool.theme.textPrimary
            selectionColor: tool.theme.selection
            selectedTextColor: tool.theme.windowBg
            font.pixelSize: 14
            clip: true
            onTextEdited: box.edited(text)
            onAccepted: tool.done()
        }
        Text {
            anchors.right: parent.right
            anchors.rightMargin: 9
            anchors.verticalCenter: parent.verticalCenter
            text: tool.amount === "angle" ? "°" : "fx"
            font.pixelSize: 12
            font.italic: tool.amount !== "angle"
            color: tool.amount !== "angle" && tool.parseLen(input.text).formula ? tool.theme.accent : tool.theme.textMuted
            opacity: 0.6
        }
    }
    readonly property var startPoint: {
        tick
        if (!open || !frame || !frame.ok)
            return Qt.point(-1000, -1000)
        return project(frame.middle)
    }
    Column {
        objectName: "revolveAmount"
        // Kept while the axis is still to be picked, so the box can be typed in from the start.
        visible: tool.open
        x: tool.frame && tool.frame.ok ? tool.startPoint.x + 14 : (tool.width - width) / 2
        y: tool.frame && tool.frame.ok ? tool.startPoint.y + 14 : options.y + options.height + 54
        spacing: 4
        Amount {
            id: amountBox
            objectName: "revolveAmountBox"
            text: tool.amount === "angle" ? tool.angleText : tool.arcText
            valid: tool.amount === "angle" ? tool.parseDeg(text).ok : tool.parseLen(text).ok
            onEdited: t => { if (tool.amount === "angle") tool.angleText = t; else tool.arcText = t }
        }
        Rectangle {
            objectName: "revolveConverted"
            visible: tool.converted.length > 0
            width: convertedText.implicitWidth + 20
            height: 24
            radius: 6
            color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
            border.color: tool.theme.border
            border.width: 1
            Text {
                id: convertedText
                anchors.centerIn: parent
                text: tool.converted
                color: tool.theme.textSecondary
                font.pixelSize: 12
            }
        }
    }

    // --- the options: Extrude's rows of chips at the top, and Done in the same style ----------------------
    component Chip: Rectangle {
        id: chip
        property string label
        property bool on: false
        property bool clearSlot: false
        property bool clearable: false
        signal clicked()
        signal cleared()
        height: 34
        width: Math.max(110, chipText.implicitWidth + 28 + (clearSlot ? 22 : 0))
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
        border.color: on ? tool.theme.accent : chipArea.containsMouse ? tool.theme.textSecondary : tool.theme.border
        border.width: 1.5
        Text {
            id: chipText
            anchors.centerIn: parent
            anchors.horizontalCenterOffset: chip.clearSlot ? -11 : 0
            text: chip.label
            color: chip.on ? tool.theme.textPrimary : tool.theme.textSecondary
            font.pixelSize: 12
        }
        MouseArea {
            id: chipArea
            anchors.fill: parent
            hoverEnabled: true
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
    Column {
        id: options
        objectName: "revolveOptions"
        visible: tool.open
        anchors.top: parent.top
        anchors.topMargin: 14
        anchors.horizontalCenter: parent.horizontalCenter
        spacing: 8
        Rectangle {
            visible: !tool.ready
            x: (options.width - width) / 2
            width: hintText.implicitWidth + 36
            height: 34
            radius: 8
            color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
            border.color: tool.theme.accent
            border.width: 1.5
            Text {
                id: hintText
                anchors.centerIn: parent
                text: !tool.areas.length ? "Click a profile or a flat face to revolve (more areas: click them too)"
                                         : "Click a sketch line or an origin axis to revolve about (or X, Y, Z below)"
                color: tool.theme.textPrimary
                font.pixelSize: 12
            }
        }
        Row {
            spacing: 8
            Chip {
                objectName: "revolveAreas"
                width: 172
                label: tool.areasLabel
                on: tool.picking === "profile"
                clearSlot: true
                clearable: tool.areas.length > 0
                onClicked: tool.picking = "profile"
                onCleared: tool.clearAreas()
            }
            Chip {
                objectName: "revolveAxisChip"
                width: 172
                label: tool.picking === "axis" && !tool.axis ? "Click the axis…" : tool.axisName(tool.axis)
                on: tool.picking === "axis"
                clearSlot: true
                clearable: !!tool.axis
                onClicked: tool.picking = "axis"
                onCleared: tool.clearAxis()
            }
            Chip { objectName: "revolveOne"; label: "One Side"; on: tool.mode === "one"; onClicked: tool.mode = "one" }
            Chip { objectName: "revolveSymmetric"; label: "Symmetric"; on: tool.mode === "symmetric"; onClicked: tool.mode = "symmetric" }
            Chip { objectName: "revolveFlip"; label: tool.flipped ? "Flip: on" : "Flip: off"; on: tool.flipped; onClicked: tool.flipped = !tool.flipped }
            Rectangle {
                objectName: "revolveDone"
                width: 80
                height: 34
                radius: 8
                color: tool.theme.success
                opacity: tool.ready ? 1 : 0.5
                Text {
                    anchors.centerIn: parent
                    text: "Done"
                    color: tool.theme.windowBg
                    font.pixelSize: 12
                    font.bold: true
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: tool.done()
                }
            }
        }
        Row {
            x: (options.width - width) / 2
            spacing: 8
            Chip { objectName: "revolveAngle"; label: "Angle"; on: tool.amount === "angle"; onClicked: tool.setAmount("angle") }
            Chip { objectName: "revolveDistance"; label: "Distance"; on: tool.amount === "distance"; onClicked: tool.setAmount("distance") }
            Repeater {
                model: ["X", "Y", "Z"]
                Chip {
                    required property string modelData
                    objectName: "revolveOrigin" + modelData
                    label: modelData + " axis"
                    on: !!tool.axis && tool.axis.kind === "origin" && tool.axis.name === modelData
                    onClicked: tool.setAxis({ kind: "origin", name: modelData, part: "axis", index: -1 })
                }
            }
            // The start offset, typed: degrees, or a length along the outer curve; the other value beside it.
            Rectangle {
                objectName: "revolveStartBox"
                property alias input: startInput
                width: 150
                height: 34
                radius: 8
                color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
                border.color: !tool.startOf(startInput.text).ok ? tool.theme.warning : startInput.activeFocus ? tool.theme.accent : tool.theme.border
                border.width: 1.5
                Text {
                    id: startLabel
                    anchors.left: parent.left
                    anchors.leftMargin: 10
                    anchors.verticalCenter: parent.verticalCenter
                    text: "Start"
                    color: tool.theme.textSecondary
                    font.pixelSize: 12
                }
                TextInput {
                    id: startInput
                    anchors.left: startLabel.right
                    anchors.leftMargin: 8
                    anchors.right: parent.right
                    anchors.rightMargin: 10
                    anchors.verticalCenter: parent.verticalCenter
                    text: tool.startText
                    color: tool.theme.textPrimary
                    selectionColor: tool.theme.selection
                    selectedTextColor: tool.theme.windowBg
                    font.pixelSize: 14
                    clip: true
                    onTextEdited: tool.startText = text
                    onAccepted: tool.done()
                }
            }
            Rectangle {
                objectName: "revolveStartConverted"
                // Fixed to the longest it shows, so nothing in the row moves as the value changes.
                width: 230
                height: 34
                radius: 8
                color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
                border.color: tool.theme.border
                border.width: 1
                Text {
                    anchors.centerIn: parent
                    width: parent.width - 16
                    horizontalAlignment: Text.AlignHCenter
                    elide: Text.ElideRight
                    text: tool.startConverted || "Start: drag the ↻ handle"
                    color: tool.theme.textSecondary
                    font.pixelSize: 12
                }
            }
        }
        Row {
            x: (options.width - width) / 2
            spacing: 8
            Chip { objectName: "revolveOp auto"; label: tool.ready ? "Auto: " + tool.nameOf(tool.resolved()) : "Auto"; on: tool.op1 === "auto"; onClicked: tool.op1 = "auto" }
            Chip { objectName: "revolveOp join"; label: "Join"; on: tool.op1 === "join"; onClicked: tool.op1 = "join" }
            Chip { objectName: "revolveOp cut"; label: "Cut"; on: tool.op1 === "cut"; onClicked: tool.op1 = "cut" }
            Chip { objectName: "revolveOp new"; label: "New Body"; on: tool.op1 === "new"; onClicked: tool.op1 = "new" }
            Chip { objectName: "revolveOp component"; label: "New Component"; on: tool.op1 === "component"; onClicked: tool.op1 = "component" }
        }
    }
}
