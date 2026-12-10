import QtQuick
import "Units.js" as Units

// CONSTRUCTION PLANES (owner, 2026-11-19): one dialog for every plane tool in Fusion's Construct menu plus the older
// Plane Tangent to Face at Point; the kind (`method`) comes from the search's Construction Plane family. What to
// click, in order (Document::planeFrame works each out; the Document makes the plane, one history step):
//   Offset Plane            a flat face or plane; Distance, or To Object (a point) and an Offset
//   Plane At Angle          a flat face or plane (0°), then the hinge line (owner: plane first); a line alone: the
//                           plane it lies on is 0°, as in Fusion. Angle, Offset
//   Tangent Plane           a cylinder or cone face (where clicked), optionally a plane it starts parallel to; Angle
//   Midplane                two flat faces or planes: halfway between, or halving the angle between them
//   Perpendicular Plane     a face or plane (where clicked), optionally a point or plane it goes through; U / V,
//                           Distance
//   Plane Through Two Edges two lines (edges, sketch lines, axes) in one plane
//   Plane Through Three Points three points (corners, sketch points, the origin)
//   Plane Tangent To Face At Point  a face (where clicked), optionally a point that says where
//   Plane Along Path        edges or sketch lines, arcs, curves joined end to end (or an axis); Proportional,
//                           Absolute, or To Object (a point) and an Offset
// Every kind: Resize Default (fits what was picked) or Extended (the whole model). The value the drag handle changes
// is in the box beside it; Enter or Done makes the plane. A picked plane (an origin plane, a construction plane) can
// be clicked in the view or on its Browser row. Looks like Revolve and Extrude on purpose.
Item {
    id: tool
    required property var theme
    required property var selection              // Selection.qml
    property var project: p => Qt.point(0, 0)     // a 3D point on the screen (Main.toScreen)
    property var sketchAt: (x, y) => null         // a shown sketch's point, line, arc or curve under the pointer (Main)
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
    property string method: "offset"
    property var refs: []                         // what was picked, in order (Document::planeFrame's refs)
    property var parts: []                        // the same, as Selection parts (lit while open)
    property string distanceText: "0 in"
    property string offsetText: "0 in"
    property string angleText: "0°"
    property string proportionText: "0"
    property string extent: "distance"            // Offset Plane: "distance" | "object"
    property string pathExtent: "proportional"    // Plane Along Path: "proportional" | "absolute" | "object"
    property string direction: "u"                // Perpendicular Plane
    property string resize: "default"
    property var frame: null
    property int tick: 0
    readonly property bool ready: !!frame && frame.ok
    readonly property real rowsBottom: open ? options.y + options.height : 0

    signal say(string text, int ms)
    signal finished()

    visible: open || fadeOut.running
    opacity: open ? 1 : 0
    Behavior on opacity { NumberAnimation { id: fadeOut; duration: tool.fadeMs } }

    readonly property var titles: ({ offset: "Offset Plane", angle: "Plane At Angle", tangent: "Tangent Plane", midplane: "Midplane",
                                     perpendicular: "Perpendicular Plane", two_edges: "Plane Through Two Edges",
                                     three_points: "Plane Through Three Points", tangent_at_point: "Plane Tangent To Face At Point",
                                     along_path: "Plane Along Path" })

    // --- what each kind takes, slot by slot: {accepts: kinds of thing, label, optional} ------------------------
    function isLine(r) { return !!r && ["axis", "edge", "sketch_line"].includes(r.kind) }
    function isPoint(r) { return !!r && ["origin_point", "point", "sketch_point"].includes(r.kind) }
    function slots() {
        const plane = { accepts: ["plane"], label: "Plane" }
        switch (method) {
        case "offset":
            return extent === "object" ? [plane, { accepts: ["point"], label: "To point" }] : [plane]
        case "angle":
            return isLine(refs[0]) ? [{ accepts: ["plane", "line"], label: "Hinge line" }]
                                   : [{ accepts: ["plane", "line"], label: "Plane (0°)" }, { accepts: ["line"], label: "Hinge line" }]
        case "tangent":
            return [{ accepts: ["curved"], label: "Round face" }, { accepts: ["plane"], label: "Start plane", optional: true }]
        case "midplane":
            return [{ accepts: ["plane"], label: "Plane 1" }, { accepts: ["plane"], label: "Plane 2" }]
        case "perpendicular":
            return [{ accepts: ["face", "plane"], label: "Face or plane" }, { accepts: ["point", "plane"], label: "Through", optional: true }]
        case "two_edges":
            return [{ accepts: ["line"], label: "Line 1" }, { accepts: ["line"], label: "Line 2" }]
        case "three_points":
            return [{ accepts: ["point"], label: "Point 1" }, { accepts: ["point"], label: "Point 2" }, { accepts: ["point"], label: "Point 3" }]
        case "tangent_at_point":
            return [{ accepts: ["face"], label: "Face" }, { accepts: ["point"], label: "Point", optional: true }]
        }
        return []
    }
    readonly property var hints: ({
        offset: "Click a flat face or a plane to offset from",
        angle: "Click a flat face or a plane (0°), then the line it turns about",
        tangent: "Click a cylinder or cone face where the plane should touch (then a plane to start parallel to, if you like)",
        midplane: "Click two flat faces or planes",
        perpendicular: "Click a face or a plane (where you click is where it goes; a point or plane to pass through, if you like)",
        two_edges: "Click two straight edges, sketch lines or axes that lie in one plane",
        three_points: "Click three points: corners, sketch points or the origin",
        tangent_at_point: "Click a face where the plane should touch it (or then a point)",
        along_path: "Click the path: edges, sketch lines, arcs or curves end to end, or an axis"
    })

    // --- a click in the view: what's under it, as refs that might fill the next slot --------------------------
    function same(a, b) { return JSON.stringify(Object.assign({}, a, { at: 0, label: 0 })) === JSON.stringify(Object.assign({}, b, { at: 0, label: 0 })) }
    // The model point under the pointer (the face the ray meets first; an edge lies on one), or null.
    function clickedAt(x, y) {
        if (x === undefined)
            return null
        const r = selection.rayAt(x, y), hit = doc.pick(r.origin, r.direction, 0, 0, false)
        if (!(hit.depth > 0))
            return null
        const d = r.direction.normalized(), p = r.origin.plus(d.times(hit.depth))
        return [p.x, p.y, p.z]
    }
    function candidates(part, x, y) {
        const out = []
        const drawn = x === undefined ? null : sketchAt(x, y)
        if (drawn) {
            const cats = drawn.kind === "sketch_point" ? ["point"] : drawn.kind === "sketch_line" ? ["line", "path"] : ["path"]
            out.push({ ref: { kind: drawn.kind, sketch: drawn.sketch, index: drawn.index, label: "sketch " + drawn.kind.slice(7) },
                       part: drawn, cats: cats })
        }
        if (!part)
            return out
        if (part.kind === "origin") {
            if (part.part === "plane")
                out.push({ ref: { kind: "origin_plane", name: part.name, label: part.name + " plane" }, part: part, cats: ["plane"] })
            else if (part.part === "axis")
                out.push({ ref: { kind: "axis", name: part.name, label: part.name + " axis" }, part: part, cats: ["line", "path"] })
            else
                out.push({ ref: { kind: "origin_point", label: "origin" }, part: part, cats: ["point"] })
        } else if (part.kind === "cplane") {
            const p = (selection.cplanes.find(c => c.id === part.index) || {}).name || "plane"
            out.push({ ref: { kind: "cplane", id: part.index, label: p }, part: part, cats: ["plane"] })
        } else if (part.kind === "face") {
            const at = clickedAt(x, y)
            const flat = doc.facePlane(part.index).flat
            const ref = { kind: "face", face: part.index, label: flat ? "flat face" : "curved face" }
            if (at)
                ref.at = at
            out.push({ ref: ref, part: part, cats: flat ? ["plane", "face"] : ["face", "curved"] })
        } else if (part.kind === "edge") {
            // Where it was clicked (owner, 2026-12-04): a path along it starts from its end nearest there, as in Fusion.
            const at = clickedAt(x, y)
            const ref = { kind: "edge", edge: part.index, label: "edge" }
            if (at)
                ref.at = at
            out.push({ ref: ref, part: part, cats: ["line", "path"] })
        } else if (part.kind === "point") {
            out.push({ ref: { kind: "point", point: part.index, label: "corner" }, part: part, cats: ["point"] })
        }
        return out
    }
    function viewClicked(part, adding, x, y) {
        take(candidates(part, x, y))
    }
    // Something clicked: taken back if it was picked, else into the next slot (the last, when all are full).
    function take(cands) {
        if (!cands.length)
            return
        const was = refs.findIndex(r => cands.some(c => same(c.ref, r)))
        if (was >= 0) {
            setRefs(refs.filter((r, i) => i !== was), parts.filter((p, i) => i !== was))
            return
        }
        let nextRefs = null, nextParts = null
        if (method === "along_path") {
            const point = pathExtent === "object" ? cands.find(c => c.cats.includes("point")) : null
            const piece = cands.find(c => c.cats.includes("path"))
            const hasPoint = refs.length && isPoint(refs[refs.length - 1])
            if (point && !piece) {
                nextRefs = (hasPoint ? refs.slice(0, -1) : refs).concat([point.ref])
                nextParts = (hasPoint ? parts.slice(0, -1) : parts).concat([point.part])
            } else if (piece) {
                const at = hasPoint ? refs.length - 1 : refs.length
                nextRefs = refs.slice(0, at).concat([piece.ref], refs.slice(at))
                nextParts = parts.slice(0, at).concat([piece.part], parts.slice(at))
            }
        } else {
            const s = slots()
            const at = Math.min(refs.length, s.length - 1)
            const fit = cands.find(c => c.cats.some(k => s[at].accepts.includes(k)))
            if (fit) {
                nextRefs = refs.slice(0, at).concat([fit.ref])
                nextParts = parts.slice(0, at).concat([fit.part])
            }
        }
        if (!nextRefs) {
            say("That can't be used here. " + hints[method] + ".", 0)
            return
        }
        const f = doc.planeFrame(spec(nextRefs))
        if (!f.ok && f.why) {
            say(f.why, 0)
            return
        }
        setRefs(nextRefs, nextParts)
    }
    function setRefs(r, p) {
        refs = r
        parts = p
        selection.selected = p.slice()
        refresh()
    }
    function clearFrom(i) {
        setRefs(refs.slice(0, i), parts.slice(0, i))
    }

    // --- values ------------------------------------------------------------------------------------------------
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
    function parseShare(text) {
        const s = String(text).trim()
        const v = Number(s.endsWith("%") ? s.slice(0, -1) : s) / (s.endsWith("%") ? 100 : 1)
        return s !== "" && isFinite(v) ? { ok: true, value: v } : { ok: false }
    }
    function lenText(mm) { return Units.plain(mm, "in") }
    function degText(deg) { return String(parseFloat(deg.toFixed(3))) + "°" }
    function spec(withRefs) {
        const d = parseLen(distanceText), o = parseLen(offsetText), a = parseDeg(angleText), p = parseShare(proportionText)
        return { method: method, refs: withRefs || refs, distance: d.ok ? d.mm : 0, offset: o.ok ? o.mm : 0, angle: a.ok ? a.deg : 0,
                 extent: method === "along_path" ? pathExtent : extent, proportion: p.ok ? p.value : 0,
                 direction: direction, resize: resize }
    }
    // The value the handle drags and the box beside it shows: "distance" | "angle" | "offset" | "proportion" | "".
    readonly property string drives: {
        switch (method) {
        case "offset": return extent === "object" ? "offset" : "distance"
        case "angle": case "tangent": return "angle"
        case "midplane": return ""
        case "perpendicular": return "distance"
        case "along_path": return pathExtent === "object" ? "offset" : pathExtent === "proportional" ? "proportion" : "distance"
        }
        return "offset"
    }
    // An Offset box besides the main one (At Angle, Tangent: the angle is the main one).
    readonly property bool offsetToo: method === "angle" || method === "tangent"
    function textOf(which) {
        return which === "distance" ? distanceText : which === "angle" ? angleText : which === "proportion" ? proportionText : offsetText
    }
    function setText(which, t) {
        if (which === "distance") distanceText = t
        else if (which === "angle") angleText = t
        else if (which === "proportion") proportionText = t
        else offsetText = t
    }
    function validText(which, t) {
        return which === "angle" ? parseDeg(t).ok : which === "proportion" ? parseShare(t).ok : parseLen(t).ok
    }

    // --- open, close, make ------------------------------------------------------------------------------------
    function blank() {
        refs = []; parts = []
        distanceText = lenText(0); offsetText = lenText(0); angleText = "0°"; proportionText = "0"
        extent = "distance"; pathExtent = "proportional"; direction = "u"; resize = "default"
        frame = null
    }
    function begin(m) {
        blank()
        method = m
        const before = selection.selected.slice()
        open = true
        // What was picked first is used, in order, as far as it fits.
        for (const p of before)
            take(candidates(p))
        selection.selected = parts.slice()
        refresh()
        say(titles[method] + ": " + hints[method].charAt(0).toLowerCase() + hints[method].slice(1) + ".", 0)
        Qt.callLater(() => { if (valueBox.visible) { valueBox.input.forceActiveFocus(); valueBox.input.selectAll() } })
    }
    // GB-102: opened again from the Timeline, with what it was made from and its values (Main.editStep).
    function editFrom(s) {
        begin(s.method || "offset")
        const r = [], p = []
        for (const ref of s.refs || []) {
            const one = Object.assign({}, ref)
            delete one.held
            if (ref.held && (ref.kind === "face" || ref.kind === "edge" || ref.kind === "point")) {
                const i = doc.globalPart(ref.kind, ref.held)
                if (i < 0)
                    continue                      // gone (a red step): left out, to be picked again
                one[ref.kind] = i
            }
            r.push(one)
            if (one.kind === "face") p.push({ kind: "face", index: one.face })
            else if (one.kind === "edge") p.push({ kind: "edge", index: one.edge })
            else if (one.kind === "point") p.push({ kind: "point", index: one.point })
            else if (one.kind === "cplane") p.push({ kind: "cplane", index: one.id })
            else if (one.kind === "origin_plane") p.push({ kind: "origin", name: one.name, part: "plane" })
            else if (one.kind === "axis") p.push({ kind: "origin", name: one.name, part: "axis" })
            else if (one.kind === "origin_point") p.push({ kind: "origin", name: "O", part: "point" })
            else p.push({ kind: one.kind, sketch: one.sketch, index: one.index })
        }
        distanceText = lenText(s.distance || 0)
        offsetText = lenText(s.offset || 0)
        angleText = degText(s.angle || 0)
        proportionText = String(parseFloat((s.proportion || 0).toFixed(3)))
        if (method === "along_path")
            pathExtent = s.extent || "proportional"
        else
            extent = s.extent || "distance"
        direction = s.direction || "u"
        resize = s.resize || "default"
        setRefs(r, p)
    }
    function cancel() {
        if (!open)
            return
        open = false
        frame = null
        selection.clear()
        finished()
    }
    function done() {
        if (!ready) {
            if (!refs.length) { cancel(); return }
            say(frame && frame.why ? frame.why : "Pick what the plane needs first: " + hints[method].toLowerCase() + ".", 0)
            return
        }
        const r = doc.addConstructionPlane(spec())
        if (!r.ok) {
            say(r.why, 0)
            return
        }
        open = false
        frame = null
        selection.clear()
        say(r.name + " made (" + titles[method] + ")", 0)
        finished()
    }
    function refresh() {
        if (!open)
            return
        frame = doc.planeFrame(spec())
    }
    onMethodChanged: refresh()
    onDistanceTextChanged: refresh()
    onOffsetTextChanged: refresh()
    onAngleTextChanged: refresh()
    onProportionTextChanged: refresh()
    onDirectionChanged: refresh()
    onResizeChanged: refresh()
    onExtentChanged: {
        // Switching back from To Object: its point goes.
        if (extent !== "object" && refs.length > 1)
            setRefs(refs.slice(0, 1), parts.slice(0, 1))
        refresh()
    }
    onPathExtentChanged: {
        if (pathExtent !== "object" && refs.length && isPoint(refs[refs.length - 1]))
            setRefs(refs.slice(0, -1), parts.slice(0, -1))
        refresh()
    }
    Timer { running: tool.open; repeat: true; interval: 33; onTriggered: tool.tick++ }
    Connections {
        target: doc
        function onStructureChanged() { if (tool.open) tool.refresh() }
    }

    // --- the drag handle: an arrow on the plane, along the way its value moves it ------------------------------
    property int arrowHeld: 0
    readonly property var handle: {
        tick
        if (!open || !ready || !frame.drives)
            return null
        const h = frame.handle, d = frame.handleDir, step = frame.perUnit * (frame.drives === "proportion" ? 0.01 : 1)
        const at = project(h), one = project(Qt.vector3d(h.x + d.x * step, h.y + d.y * step, h.z + d.z * step))
        const dx = one.x - at.x, dy = one.y - at.y, len = Math.hypot(dx, dy)
        return { at: at, ux: len > 1e-6 ? dx / len : 1, uy: len > 1e-6 ? dy / len : 0, perStep: len,
                 step: frame.drives === "proportion" ? 0.01 : 1 }
    }
    function valueNow(which) {
        if (which === "angle") { const a = parseDeg(angleText); return a.ok ? a.deg : 0 }
        if (which === "proportion") { const p = parseShare(proportionText); return p.ok ? p.value : 0 }
        const l = parseLen(textOf(which))
        return l.ok ? l.mm : 0
    }
    function setValue(which, v) {
        if (which === "angle")
            angleText = degText(Math.round(Math.max(-360, Math.min(360, v))))
        else if (which === "proportion")
            proportionText = String(parseFloat(Math.max(0, Math.min(1, v)).toFixed(3)))
        else
            setText(which, lenText(Math.round(v / 0.254) * 0.254))    // a hundredth of an inch while dragging
    }
    Item {
        id: arrow
        objectName: "planeHandle"
        visible: !!tool.handle
        readonly property var h: tool.handle || ({ at: Qt.point(-1000, -1000), ux: 1, uy: 0, perStep: 0, step: 1 })
        readonly property real ang: Math.atan2(h.uy, h.ux) * 180 / Math.PI
        x: h.at.x
        y: h.at.y
        z: 2
        Rectangle {
            x: -46
            y: -1.5
            width: 92
            height: 3
            color: tool.theme.accent
            transformOrigin: Item.Center
            rotation: arrow.ang
        }
        Repeater {
            model: [1, -1]
            Text {
                required property int modelData
                x: arrow.h.ux * 46 * modelData - width / 2
                y: arrow.h.uy * 46 * modelData - height / 2
                text: "➤"
                rotation: arrow.ang + (modelData < 0 ? 180 : 0)
                color: tool.theme.accent
                font.pixelSize: 15
            }
        }
        Rectangle {
            objectName: "planeGrip"
            x: -15
            y: -15
            width: 30
            height: 30
            radius: 15
            color: gripArea.pressed || gripArea.containsMouse ? tool.theme.accent : tool.theme.panelRaised
            border.color: tool.theme.accent
            border.width: 2
            Text {
                anchors.centerIn: parent
                text: tool.drives === "angle" ? "↻" : "↕"
                color: gripArea.pressed || gripArea.containsMouse ? tool.theme.windowBg : tool.theme.accent
                font.pixelSize: 16
            }
            MouseArea {
                id: gripArea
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
                property string which: ""
                onPressed: mouse => {
                    last = mapToItem(tool, mouse.x, mouse.y)
                    which = tool.frame.drives
                    raw = tool.valueNow(which)
                }
                onPositionChanged: mouse => {
                    const hd = tool.handle
                    if (!pressed || !hd || hd.perStep < 1e-3)
                        return
                    const p = mapToItem(tool, mouse.x, mouse.y)
                    raw += ((p.x - last.x) * hd.ux + (p.y - last.y) * hd.uy) / hd.perStep * hd.step
                    last = p
                    tool.setValue(which, raw)
                }
            }
        }
    }

    // --- the value box, beside the handle (in the middle of the view until there is one) ----------------------
    component Box: Rectangle {
        id: box
        property string which: "distance"
        property string label: ""
        property alias input: input
        height: 34
        width: 150
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.96)
        border.color: !tool.validText(box.which, input.text) ? tool.theme.warning : input.activeFocus ? tool.theme.accent : tool.theme.border
        border.width: 1.5
        Text {
            id: boxLabel
            anchors.left: parent.left
            anchors.leftMargin: 10
            anchors.verticalCenter: parent.verticalCenter
            text: box.label
            color: tool.theme.textSecondary
            font.pixelSize: 12
        }
        TextInput {
            id: input
            anchors.left: boxLabel.right
            anchors.leftMargin: 8
            anchors.right: parent.right
            anchors.rightMargin: 10
            anchors.verticalCenter: parent.verticalCenter
            text: tool.textOf(box.which)
            color: tool.theme.textPrimary
            selectionColor: tool.theme.selection
            selectedTextColor: tool.theme.windowBg
            font.pixelSize: 14
            clip: true
            onTextEdited: tool.setText(box.which, text)
            onAccepted: tool.done()
        }
    }
    readonly property var boxPoint: {
        tick
        return handle ? Qt.point(handle.at.x + 30, handle.at.y + 22) : Qt.point(-1000, -1000)
    }
    Box {
        id: valueBox
        objectName: "planeValueBox"
        visible: tool.open && tool.drives !== ""
        which: tool.drives
        label: tool.drives === "distance" ? "Distance" : tool.drives === "angle" ? "Angle" : tool.drives === "proportion" ? "Proportion" : "Offset"
        x: tool.handle ? tool.boxPoint.x : (tool.width - width) / 2
        y: tool.handle ? tool.boxPoint.y : options.y + options.height + 54
    }

    // --- the options: Revolve's rows of chips at the top -------------------------------------------------------
    component Chip: Rectangle {
        id: chip
        property string label
        property bool on: false
        property bool clearable: false
        signal clicked()
        signal cleared()
        height: 34
        width: Math.max(110, chipText.implicitWidth + 28 + (clearable ? 22 : 0))
        radius: 8
        color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
        border.color: on ? tool.theme.accent : chipArea.containsMouse ? tool.theme.textSecondary : tool.theme.border
        border.width: 1.5
        Text {
            id: chipText
            anchors.centerIn: parent
            anchors.horizontalCenterOffset: chip.clearable ? -11 : 0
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
    // The slots as chips: what each holds (✕ takes it and the ones after it back), the next one lit.
    readonly property var slotChips: {
        refs
        if (method === "along_path") {
            const pieces = refs.filter(r => !isPoint(r)).length, point = refs.length && isPoint(refs[refs.length - 1])
            const out = [{ label: pieces ? "Path: " + pieces + (pieces === 1 ? " piece" : " pieces") : "Click the path…", on: true, at: 0, filled: pieces > 0 }]
            if (pathExtent === "object")
                out.push({ label: point ? "To: " + refs[refs.length - 1].label : "To point (optional)…", on: false, at: point ? refs.length - 1 : -1, filled: point })
            return out
        }
        return slots().map((s, i) => ({ label: i < refs.length ? s.label + ": " + refs[i].label : i === refs.length ? "Click " + s.label.toLowerCase() + (s.optional ? " (optional)" : "") + "…" : s.label + (s.optional ? " (optional)" : ""),
                                         on: i === refs.length, at: i, filled: i < refs.length }))
    }
    Column {
        id: options
        objectName: "planeOptions"
        visible: tool.open
        anchors.top: parent.top
        anchors.topMargin: 14
        anchors.horizontalCenter: parent.horizontalCenter
        spacing: 8
        Rectangle {
            x: (options.width - width) / 2
            width: hintText.implicitWidth + 36
            height: 34
            radius: 8
            color: Qt.rgba(tool.theme.panelBg.r, tool.theme.panelBg.g, tool.theme.panelBg.b, 0.92)
            border.color: tool.ready ? tool.theme.border : tool.theme.accent
            border.width: 1.5
            Text {
                id: hintText
                objectName: "planeHint"
                anchors.centerIn: parent
                text: tool.titles[tool.method] + (tool.ready ? "" : ": " + tool.hints[tool.method])
                color: tool.theme.textPrimary
                font.pixelSize: 12
                font.bold: tool.ready
            }
        }
        Row {
            x: (options.width - width) / 2
            spacing: 8
            Repeater {
                model: tool.slotChips
                Chip {
                    required property var modelData
                    required property int index
                    objectName: "planeSlot" + index
                    width: Math.max(150, implicitWidth)
                    label: modelData.label
                    on: modelData.on
                    clearable: modelData.filled
                    onCleared: tool.method === "along_path" && modelData.at === 0 ? tool.setRefs(tool.refs.filter(r => tool.isPoint(r)), tool.parts.filter((p, i) => tool.isPoint(tool.refs[i])))
                                                                               : tool.clearFrom(modelData.at)
                }
            }
            Rectangle {
                objectName: "planeDone"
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
            // Offset Plane's extent
            Chip { visible: tool.method === "offset"; objectName: "planeExtentDistance"; label: "Distance"; on: tool.extent === "distance"; onClicked: tool.extent = "distance" }
            Chip { visible: tool.method === "offset"; objectName: "planeExtentObject"; label: "To Object"; on: tool.extent === "object"; onClicked: tool.extent = "object" }
            // Plane Along Path's
            Chip { visible: tool.method === "along_path"; objectName: "planePathProportional"; label: "Proportional"; on: tool.pathExtent === "proportional"; onClicked: tool.pathExtent = "proportional" }
            Chip { visible: tool.method === "along_path"; objectName: "planePathAbsolute"; label: "Absolute"; on: tool.pathExtent === "absolute"; onClicked: tool.pathExtent = "absolute" }
            Chip { visible: tool.method === "along_path"; objectName: "planePathObject"; label: "To Object"; on: tool.pathExtent === "object"; onClicked: tool.pathExtent = "object" }
            // Perpendicular Plane's direction
            Chip { visible: tool.method === "perpendicular"; objectName: "planeDirU"; label: "Direction U"; on: tool.direction === "u"; onClicked: tool.direction = "u" }
            Chip { visible: tool.method === "perpendicular"; objectName: "planeDirV"; label: "Direction V"; on: tool.direction === "v"; onClicked: tool.direction = "v" }
            Box { visible: tool.offsetToo; objectName: "planeOffsetBox"; which: "offset"; label: "Offset" }
            Chip { objectName: "planeResizeDefault"; label: "Size: Default"; on: tool.resize === "default"; onClicked: tool.resize = "default" }
            Chip { objectName: "planeResizeExtended"; label: "Size: Extended"; on: tool.resize === "extended"; onClicked: tool.resize = "extended" }
        }
    }
}
