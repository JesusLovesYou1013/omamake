import QtQuick
import QtQuick.Shapes

// The Browser (Fusion's name): the design's tree on the left, top down. The root
// component holds Origin, Bodies, Sketches and further components, which can hold
// the same again, nested as deep as wanted (Fusion's "hybrid design", always on).
//   arrow tab, middle of the left edge   shows or hides the tree; it never moves
//   click a row with children    open or close it
//   round button on a component  make it the active one: new sketches and components go in it
//   target left of the eye        Find in Window: the view flies to it, in full view
//   eye on every row but the top  show or hide it (and all inside it); hidden things fade out
//   while sketching, the planes' eyes show or hide them for this sketch only (they start
//   hidden in every sketch, and nothing goes in the history)
//   right-click Origin or a plane  the planes' style (PlaneStyleMenu, opened by Main.qml)
// No panel behind it: each row is its own floating button, so the 3D space shows
// around them. Longer than the window, the list scrolls.
Item {
    id: browser

    required property var theme
    property bool shown: true
    // Runs a show/hide so it fades cleanly (Main.qml's crossfade).
    property var crossfade: change => change()
    property var sketch: null           // Sketch.qml: its planes are its own while it's open
    // Held still while the Timeline's marker is dragged (owner, 2026-11-07: scrubbing must stay fluid):
    // the tree as it was, brought up to date when the marker is let go.
    property bool held: false
    property var heldTree: null
    onHeldChanged: heldTree = held ? doc.browser : null
    readonly property var tree: held && heldTree ? heldTree : doc.browser

    // Right-click on Origin or one of its planes; x, y in the Browser's own coordinates.
    signal planeMenuRequested(real x, real y)
    // Double-click a sketch's row: back into it (Fusion's Edit Sketch; owner, 2026-10-29).
    signal sketchEditRequested(int id)
    // Double-click a body's or a component's row: select it (a component: every body inside it).
    signal selectRequested(string key)
    // A construction plane's row clicked (owner, 2026-11-19): picked as if clicked in the view.
    signal cplanePicked(int id)
    // The rows to underline with dots: what is selected, and the components above it
    // (Selection.treeKeys; owner, 2026-11-02).
    property var underlined: ({})
    // The target button: bring the row's things into view (Navigation.findInWindow).
    signal findRequested(string key, string name)

    // GB-106 (owner, 2026-11-19): one click picks a row (a subtle ring round it); Delete then slides its X
    // ("Delete from here on") and flame (delete from the whole project, asked first) out from under it, to the
    // right. The pencil right of a name renames it there.
    property string selectedKey: ""
    property bool deleteOpen: false
    property string renaming: ""
    signal removeRequested(string key)
    signal obliterateRequested(string key)
    signal renameDone(string key, string name)
    onSelectedKeyChanged: deleteOpen = false
    function deletable(node) {
        return !!node && !node.future && (node.kind === "body" || node.kind === "sketch" || node.kind === "cplane"
                                          || (node.kind === "component" && node.id !== 0))
    }
    function findNode(key) {
        const walk = n => { if (n.key === key) return n; for (const c of n.children || []) { const f = walk(c); if (f) return f } return null }
        return tree ? walk(tree) : null
    }

    readonly property int rowHeight: 28
    readonly property int treeWidth: 250
    readonly property int indent: 18             // per level (owner, 2026-11-19: 14 was too slight to see)
    // Every row the same width, both edges stepping in a level at a time (owner, 2026-11-20: "consistently
    // indented"); an ordinary design (bodies and sketches two levels in) still ends where it always did, and the
    // tree widens only as far as its deepest open row (the tab still hides it all into the left edge).
    readonly property int rowWidth: treeWidth - 2 * indent
    readonly property int treeRight: {
        let deepest = 0
        for (const r of rows)
            deepest = Math.max(deepest, r.depth)
        return deepest * indent + rowWidth
    }
    readonly property int pitch: rowHeight + 3   // a row and the gap under it

    // Folding and unfolding glide (owner, 2026-11-20): a row's arrow slides everything under it up behind it,
    // as one block, top row first, or out from under it again (foldGlide sets how long). Each row fades out over its last 50 px before it's under its parent (it sits further
    // right than the parent, so it would otherwise blink out), and in again over its first 50 px. Rows after
    // the block move with it. foldFirst..foldLast: the block's rows (index in `rows`); foldShift: how far up.
    property string foldKey: ""
    property int foldFirst: -1
    property int foldLast: -1
    property real foldShift: 0
    property bool foldClosing: false
    readonly property int foldMs: foldGlide.duration
    NumberAnimation {
        id: foldGlide
        target: browser
        property: "foldShift"
        // Owner, 2026-11-20: the 8 rows under Component1:1 in 0.5 s; shorter lists quicker (0.4 s at least),
        // long ones up to 0.8 s (between: 0.3 s + 25 ms a row). A slow start, a slight slowing at the end.
        duration: 500
        easing.type: Easing.BezierSpline
        easing.bezierCurve: [0.55, 0.0, 0.75, 0.95, 1, 1]
        onFinished: browser.foldDone()
    }
    function foldDone() {
        if (foldClosing) {
            const next = Object.assign({}, expanded)
            next[foldKey] = false
            foldClosing = false
            expanded = next
        }
        foldKey = ""
        foldFirst = -1
        foldLast = -1
        foldShift = 0
    }
    // How many rows open under a node when it's open (its open branches).
    function shownUnder(node) {
        let n = 0
        for (const c of node.children) {
            ++n
            if (isOpen(c))
                n += shownUnder(c)
        }
        return n
    }

    // Open or closed, by node key. Unlisted: components and folders open, the rest closed.
    property var expanded: ({})

    // Extrude cutting into several bodies (owner, 2026-11-02): while it runs, {body number: cut or not}; the
    // branches holding those bodies open, each with a checkbox. Cleared, the tree is as the owner had it.
    property var cutChoices: null
    signal cutToggled(int body, bool on)
    // Export DXF: while it's open a click on a sketch row picks it (or takes it away) instead; picked rows are outlined.
    property var sketchPick: null
    property var pickedSketches: ({})
    // Export STEP (GB-082): while set, a click on a body or component row (the design's too) picks it,
    // (key, name); a click on its arrow still opens or closes it. pickedKeys: the rows shown picked.
    property var bodyPick: null
    property var pickedKeys: ({})
    // New Component (owner, 2026-11-19): while set, only component rows (the design's too) can be clicked, and a click
    // gives that component's id; every other row is greyed and only opens or closes.
    property var componentPick: null
    // Drag a row into a component (owner, 2026-11-19): bodies, sketches, construction planes and components.
    // Main allows it only with no tool open; the drop asks Main (moveRequested -> Document::moveInto).
    property bool dragAllowed: true
    property string dragKey: ""
    property string dragName: ""
    property int dropInto: -1                   // the component it would go in (-1: nowhere it can go)
    property point dragAt: Qt.point(0, 0)        // the pointer, in the Browser
    signal moveRequested(string key, int into)
    // Triple-click a component to make it the active one (owner, 2026-11-19: never by accident).
    signal activateRequested(int id)
    // Presses counted per row key, here: a click on a component opens or closes it, which makes every row
    // again, so the second and third clicks land on new rows that never see a double-click of their own.
    property string pressKey: ""
    property real pressTime: 0
    property int pressCount: 0
    // A double-click's action, held until a third click can't come any more.
    property var doubleNode: null
    property Timer doubleWait: Timer {
        interval: 450
        onTriggered: {
            const node = browser.doubleNode
            browser.doubleNode = null
            if (node)
                browser.doubleAction(node)
        }
    }
    function waitDouble(node) {
        doubleNode = node
        doubleWait.restart()
    }
    function doubleAction(node) {
        if (node.kind === "dxf")
            return dxfReopenRequested(node.row)
        if (node.kind === "sketch")
            return sketchPick ? undefined : sketchEditRequested(parseInt(node.key.slice(1)))
        if (node.kind === "body" || node.kind === "component")
            return selectRequested(node.key)
        if (node.kind === "cplane")
            return cplanePicked(node.id)
    }
    function notePress(key) {
        const now = Date.now()
        pressCount = key === pressKey && now - pressTime < 450 ? pressCount + 1 : 1
        pressKey = key
        pressTime = now
        if (pressCount >= 3) {           // a triple-click: the double-click it began never happens
            doubleWait.stop()
            doubleNode = null
        }
    }
    function draggable(node) {
        return dragAllowed && !node.future && !componentPick && !bodyPick && !sketchPick && !cutChoices
               && (node.kind === "body" || node.kind === "sketch" || node.kind === "cplane" || (node.kind === "component" && node.id !== 0))
    }
    // The row under a point of the list (all rows are the same height).
    function rowAtY(y) {
        const i = Math.floor((y + list.contentY - column.y) / pitch)
        return i >= 0 && i < rows.length ? rows[i] : null
    }
    function dragMove(at) {
        dragAt = at
        const r = rowAtY(at.y - list.y)
        const into = r ? r.owner : -1
        dropInto = into >= 0 && doc.moveWhy(dragKey, into) === "" ? into : -1
    }
    // An Export DXF row (under its sketch) double-clicked: export it again, its saved settings in the panel.
    signal dxfReopenRequested(int row)
    // Export rows whose sketch changed since: {row: true}; each gets a red triangle (owner, 2026-11-13).
    // Checked a moment after the sketches stop changing, not on every step of a drag.
    property var dxfOutdated: ({})
    Timer {
        id: outdatedCheck
        interval: 300
        onTriggered: { const m = {}; for (const r of doc.dxfOutdated()) m[r] = true; browser.dxfOutdated = m }
    }
    Connections {
        target: doc
        function onSketchesChanged() { outdatedCheck.restart() }
        function onStructureChanged() { outdatedCheck.restart() }
        function onHistoryChanged() { outdatedCheck.restart() }
    }
    Component.onCompleted: outdatedCheck.restart()
    function holdsCut(node) {
        if (!cutChoices)
            return false
        if (node.kind === "body")
            return Number(node.key.slice(1)) in cutChoices
        return node.children.some(c => holdsCut(c))
    }

    function isOpen(node) {
        if (holdsCut(node))
            return true
        return node.key in expanded ? expanded[node.key] : (node.kind === "component" || node.kind === "folder" || node.kind === "sketch")
    }

    function toggle(node) {
        if (foldGlide.running) {             // one at a time: the one gliding finishes at once
            foldGlide.stop()
            foldDone()
        }
        const at = rows.findIndex(r => r.node.key === node.key)
        const closing = isOpen(node)
        const n = closing ? shownUnder(node) : (() => { const was = expanded; const e = Object.assign({}, was); e[node.key] = true
                                                         expanded = e; const k = shownUnder(node); expanded = was; return k })()
        if (at < 0 || n === 0) {
            const next = Object.assign({}, expanded)
            next[node.key] = !closing
            expanded = next
            return
        }
        foldKey = node.key
        foldFirst = at + 1
        foldLast = at + n
        foldClosing = closing
        if (closing) {
            foldShift = 0
            foldGlide.from = 0
            foldGlide.to = n * pitch
        } else {
            foldShift = n * pitch            // the rows start under it, then come out
            const next = Object.assign({}, expanded)
            next[node.key] = true
            expanded = next
            foldGlide.from = n * pitch
            foldGlide.to = 0
        }
        foldGlide.duration = Math.round(Math.max(400, Math.min(800, 300 + 25 * n)))
        foldGlide.start()
    }

    // The tree as the rows on screen: [{node, depth}], open branches only.
    readonly property var rows: {
        const out = []
        // owner: the component a row sits in (a component's own row: itself), where a drop on it goes.
        const walk = (node, depth, owner) => {
            if (node.kind === "component")
                owner = node.id
            out.push({ node: node, depth: depth, owner: owner })
            if (isOpen(node))
                for (const child of node.children)
                    walk(child, depth + 1, owner)
        }
        walk(tree, 0, 0)
        return out
    }

    // The tab on the edge, halfway down: always in the same place, whatever the tree does.
    Rectangle {
        id: tab
        x: -8
        anchors.verticalCenter: parent.verticalCenter
        width: 26
        height: 40
        radius: 8
        color: tabArea.containsMouse ? browser.theme.controlHover
             : Qt.rgba(browser.theme.panelRaised.r, browser.theme.panelRaised.g, browser.theme.panelRaised.b, 0.9)
        border.color: browser.theme.borderStrong
        Behavior on color { ColorAnimation { duration: 120 } }

        Text {
            x: 8
            width: parent.width - 8
            height: parent.height
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
            text: browser.shown ? "‹" : "›"
            color: tabArea.containsMouse ? browser.theme.textPrimary : browser.theme.textSecondary
            font.pixelSize: 20
        }
        MouseArea {
            id: tabArea
            anchors.fill: parent
            hoverEnabled: true
            cursorShape: Qt.PointingHandCursor
            onClicked: browser.shown = !browser.shown
        }
    }

    // The wheel over the tree (or within 5 px of it) is the tree's (owner, 2026-11-19): it scrolls the tree
    // when there's more above or below, and otherwise does nothing; it never zooms the view behind.
    MouseArea {
        objectName: "treeWheel"
        x: list.x - 5
        y: list.y - 5
        width: browser.treeRight + 10 + (browser.deleteOpen ? 64 : 0)   // the rows' own right edge, not the star's spare room
        height: list.height + 10
        enabled: list.visible
        acceptedButtons: Qt.NoButton
        onWheel: wheel => {
            if (list.contentHeight > list.height) {
                const step = wheel.pixelDelta.y !== 0 ? wheel.pixelDelta.y : wheel.angleDelta.y / 120 * 3 * browser.rowHeight
                list.contentY = Math.max(0, Math.min(list.contentHeight - list.height, list.contentY - step))
            }
            wheel.accepted = true
        }
    }

    Flickable {
        id: list
        x: browser.shown ? tab.x + tab.width + 16 : -browser.treeRight - 10   // a clear gap after the tab
        y: 14
        width: browser.treeRight + 30 + (browser.deleteOpen ? 64 : 0)   // room for the active component's star (and the delete buttons)
        height: Math.min(contentHeight, browser.height - y - 70)
        contentHeight: column.height
        interactive: contentHeight > height     // otherwise clicks and the wheel pass through
        clip: true
        boundsBehavior: Flickable.StopAtBounds
        opacity: browser.shown ? 1 : 0
        visible: opacity > 0
        Behavior on x { NumberAnimation { duration: 180; easing.type: Easing.OutCubic } }
        Behavior on opacity { NumberAnimation { duration: 180 } }

        Item {
            id: column
            width: browser.treeRight
            height: Math.max(0, browser.rows.length * browser.pitch - 3 - browser.foldShift)

            Repeater {
                model: browser.rows

                Rectangle {
                    id: row
                    required property var modelData
                    required property int index
                    // Where it sits, and how far through a fold or unfold (browser.foldShift).
                    readonly property bool inFold: browser.foldKey !== "" && index >= browser.foldFirst && index <= browser.foldLast
                    readonly property real anchorY: (browser.foldFirst - 1) * browser.pitch       // the folding row's own place
                    readonly property real restY: index * browser.pitch
                    readonly property real slidY: browser.foldKey !== "" && index >= browser.foldFirst ? restY - browser.foldShift : restY
                    readonly property real fade: inFold ? Math.max(0, Math.min(1, (slidY - anchorY) / Math.min(50, restY - anchorY))) : 1
                    y: inFold ? Math.max(anchorY, slidY) : slidY
                    z: inFold ? -1 : 0                 // under its parent
                    readonly property var node: modelData.node
                    readonly property bool parentNode: node.children.length > 0
                    readonly property bool isComponent: node.kind === "component"
                    readonly property bool active: isComponent && node.id === doc.activeComponent
                    readonly property bool isDesign: modelData.depth === 0   // the design itself: no eye
                    readonly property bool sketchPlane: node.kind === "plane" && !!browser.sketch && browser.sketch.active
                    readonly property bool shown: sketchPlane ? !!browser.sketch.shownPlanes[node.key] : node.shown
                    readonly property bool seen: sketchPlane ? shown : node.visible
                    readonly property bool picked: node.kind === "sketch" ? !!browser.pickedSketches[parseInt(node.key.slice(1))]
                                                                          : !!browser.pickedKeys[node.key]
                    readonly property bool bodyPickable: !!browser.bodyPick && (node.kind === "body" || node.kind === "component")
                    readonly property bool dimmed: !!browser.componentPick && !isComponent
                    // Outside the active component (owner, 2026-11-19, as Fusion): greyed, still usable. The
                    // components holding the active one keep their own rows; their other contents grey.
                    readonly property bool outside: { doc.activeComponent; return isComponent ? !doc.inActive(node.id) && !doc.holdsActive(node.id)
                                                                                              : !doc.inActive(modelData.owner) }
                    readonly property bool dropHere: isComponent && browser.dragKey !== "" && browser.dropInto === node.id
                    readonly property bool dragged: browser.dragKey !== "" && browser.dragKey === node.key
                    readonly property bool chosen: browser.selectedKey === node.key && !browser.componentPick

                    x: modelData.depth * browser.indent
                    width: browser.rowWidth
                    height: browser.rowHeight
                    radius: 7
                    opacity: fade * (browser.componentPick ? (dimmed ? 0.3 : 1) : dragged ? 0.45 : outside ? 0.4 : 1)
                    visible: fade > 0
                    Behavior on opacity { enabled: browser.foldKey === ""; NumberAnimation { duration: 150 } }
                    color: dropHere ? Qt.rgba(browser.theme.accent.r, browser.theme.accent.g, browser.theme.accent.b, 0.25)
                         : (rowArea.containsMouse || nameTipArea.containsMouse) && browser.dragKey === "" ? browser.theme.controlHover
                         : Qt.rgba(browser.theme.panelRaised.r, browser.theme.panelRaised.g, browser.theme.panelRaised.b, 0.88)
                    border.width: picked || dropHere ? 2 : chosen ? 1.5 : 1
                    border.color: active || picked || dropHere ? browser.theme.accent
                                : chosen ? Qt.rgba(browser.theme.accent.r, browser.theme.accent.g, browser.theme.accent.b, 0.6)
                                : Qt.rgba(browser.theme.border.r, browser.theme.border.g, browser.theme.border.b, 0.8)

                    MouseArea {
                        id: rowArea
                        anchors.fill: parent
                        hoverEnabled: true
                        acceptedButtons: Qt.LeftButton | Qt.RightButton
                        cursorShape: browser.componentPick ? (row.isComponent || row.parentNode ? Qt.PointingHandCursor : Qt.ArrowCursor)
                                   : row.parentNode || row.bodyPickable || row.node.kind === "sketch" || row.node.kind === "dxf" || row.node.kind === "cplane" ? Qt.PointingHandCursor : Qt.ArrowCursor
                        property point pressAt: Qt.point(0, 0)
                        property bool dragging: false
                        onPressed: mouse => { pressAt = Qt.point(mouse.x, mouse.y); dragging = false; browser.notePress(row.node.key) }
                        onPositionChanged: mouse => {
                            if (!pressed || !(mouse.buttons & Qt.LeftButton))
                                return
                            if (!dragging) {
                                if (!browser.draggable(row.node) || Math.hypot(mouse.x - pressAt.x, mouse.y - pressAt.y) < 8)
                                    return
                                dragging = true
                                browser.dragKey = row.node.key
                                browser.dragName = row.node.name
                            }
                            browser.dragMove(mapToItem(browser, mouse.x, mouse.y))
                        }
                        onReleased: mouse => {
                            if (!dragging)
                                return
                            const key = browser.dragKey, into = browser.dropInto
                            browser.dragKey = ""
                            browser.dropInto = -1
                            if (into >= 0)
                                browser.moveRequested(key, into)
                        }
                        onCanceled: { dragging = false; browser.dragKey = ""; browser.dropInto = -1 }
                        // Double-click (owner, 2026-11-19): a sketch opens, anything else is selected in the view; it
                        // waits until a third click can't come (Browser.doubleWait), so a triple-click does only
                        // what a triple-click does: a component becomes active, anything else nothing.
                        onDoubleClicked: mouse => {
                            if (mouse.button !== Qt.LeftButton || browser.componentPick)
                                return
                            browser.waitDouble(row.node)
                        }
                        onClicked: mouse => {
                            if (dragging) {                  // the end of a drag, not a click
                                dragging = false
                                return
                            }
                            if (mouse.button === Qt.LeftButton && !browser.componentPick
                                    && browser.pressKey === row.node.key && browser.pressCount === 3) {
                                browser.doubleWait.stop()        // the double-click it began never happens
                                browser.pressCount = 0
                                if (row.isComponent)
                                    browser.activateRequested(row.node.id)
                                return
                            }
                            // One click never opens or closes a row (owner, 2026-11-19): only its arrow does.
                            if (browser.componentPick) {
                                if (mouse.button === Qt.LeftButton && row.isComponent)
                                    browser.componentPick(row.node.id)
                                return
                            }
                            if (mouse.button === Qt.RightButton) {
                                if (row.node.kind === "origin" || row.node.kind === "plane") {
                                    const at = mapToItem(browser, mouse.x, mouse.y)
                                    browser.planeMenuRequested(at.x, at.y)
                                }
                            } else if (row.node.kind === "cplane") {
                                browser.cplanePicked(row.node.id)
                            } else if (row.node.kind === "sketch" && browser.sketchPick) {
                                browser.sketchPick(parseInt(row.node.key.slice(1)), row.node.name)
                            } else if (row.bodyPickable) {
                                browser.bodyPick(row.node.key, row.node.name)
                            }
                            // Picked (GB-106): the ring; Delete then offers to delete it.
                            if (mouse.button === Qt.LeftButton && !browser.sketchPick && !browser.bodyPick && row.node.kind !== "folder")
                                browser.selectedKey = row.node.key
                        }
                    }

                    // Open/closed arrow.
                    // The only way to open or close a row (owner, 2026-11-19): 25 % larger (11 -> 14 px) and 25 %
                    // nearer the text colour than it was (textMuted towards textPrimary).
                    Text {
                        id: arrow
                        objectName: "arrow " + row.node.key
                        x: 5
                        width: 14
                        height: parent.height
                        verticalAlignment: Text.AlignVCenter
                        horizontalAlignment: Text.AlignHCenter
                        text: row.parentNode ? (browser.isOpen(row.node) ? "▾" : "▸") : ""
                        readonly property color muted: browser.theme.textMuted
                        readonly property color strong: browser.theme.textPrimary
                        color: arrowArea.containsMouse ? strong
                             : Qt.rgba(muted.r + (strong.r - muted.r) * 0.25, muted.g + (strong.g - muted.g) * 0.25, muted.b + (strong.b - muted.b) * 0.25, 1)
                        font.pixelSize: 14
                        MouseArea {
                            id: arrowArea
                            anchors.fill: parent
                            anchors.margins: -3
                            enabled: row.parentNode
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            onClicked: browser.toggle(row.node)
                        }
                    }

                    BrowserIcon {
                        id: icon
                        opacity: row.seen ? 1 : 0.4
                        x: arrow.x + arrow.width + 2
                        anchors.verticalCenter: parent.verticalCenter
                        theme: browser.theme
                        kind: row.node.kind
                        name: row.node.name
                    }

                    Text {
                        id: nameText
                        anchors.left: icon.right
                        anchors.leftMargin: 7
                        anchors.right: cutBox.visible ? cutBox.left : finder.left
                        anchors.rightMargin: 6 + (pencil.can ? 18 : 0)
                        height: parent.height
                        verticalAlignment: Text.AlignVCenter
                        elide: Text.ElideRight
                        text: row.node.name
                        opacity: row.seen ? 1 : 0.5
                        color: row.node.kind === "folder" || row.node.kind === "origin" ? browser.theme.textSecondary
                                                                                         : browser.theme.textPrimary
                        font.pixelSize: 13
                        font.bold: row.active
                        // The whole name, however long, in a tooltip (owner, 2026-11-19).
                        MouseArea {
                            id: nameTipArea
                            objectName: "nameTip " + row.node.key
                            width: Math.min(nameText.contentWidth, nameText.width)
                            height: parent.height
                            enabled: row.node.kind !== "folder" && row.node.kind !== "origin" && browser.renaming !== row.node.key
                            hoverEnabled: true
                            acceptedButtons: Qt.NoButton
                            cursorShape: rowArea.cursorShape
                        }
                        HoverTip { theme: browser.theme; area: nameTipArea; text: row.node.name }
                    }

                    // Imported (GB-106): a small arrow into the icon's corner, so what came from a file stands apart
                    // from what was modelled here.
                    Canvas {
                        objectName: "imported " + row.node.key
                        visible: !!row.node.imported
                        x: icon.x + icon.width - 5
                        y: icon.y + icon.height - 6
                        width: 9
                        height: 9
                        readonly property color ink: browser.theme.accent
                        onInkChanged: requestPaint()
                        onPaint: {
                            const c = getContext("2d")
                            c.reset()
                            c.fillStyle = browser.theme.windowBg      // a dark disc behind, so it reads over the icon
                            c.beginPath(); c.arc(4.5, 4.5, 4.5, 0, Math.PI * 2); c.fill()
                            c.strokeStyle = ink
                            c.fillStyle = ink
                            c.lineWidth = 1.5
                            c.lineCap = "round"
                            c.beginPath(); c.moveTo(7.2, 7.2); c.lineTo(3.4, 3.4); c.stroke()     // pointing in, up and left
                            c.beginPath(); c.moveTo(1.6, 1.6); c.lineTo(5.6, 2.2); c.lineTo(2.2, 5.6); c.closePath(); c.fill()
                        }
                    }

                    // Rename (GB-106): the pencil just right of the name; clicked, the name can be typed over
                    // (Enter or clicking away keeps it, Esc leaves it as it was).
                    Canvas {
                        id: pencil
                        objectName: "pencil " + row.node.key
                        readonly property bool can: !row.isDesign && !row.node.future
                                                    && (row.node.kind === "component" || row.node.kind === "body" || row.node.kind === "sketch" || row.node.kind === "cplane")
                        visible: can && browser.renaming !== row.node.key
                        x: nameText.x + Math.min(nameText.contentWidth, nameText.width) + 5
                        anchors.verticalCenter: parent.verticalCenter
                        width: 13
                        height: 13
                        opacity: pencilArea.containsMouse ? 1 : 0.6
                        readonly property color ink: pencilArea.containsMouse ? browser.theme.accent : browser.theme.textSecondary
                        onInkChanged: requestPaint()
                        onPaint: {
                            const c = getContext("2d")
                            c.reset()
                            c.translate(6.5, 6.5)
                            c.rotate(Math.PI / 4)
                            c.fillStyle = ink
                            c.fillRect(-1.8, -6.2, 3.6, 8.6)               // the body
                            c.beginPath(); c.moveTo(-1.8, 3.2); c.lineTo(1.8, 3.2); c.lineTo(0, 6.4); c.closePath(); c.fill()   // the point
                            c.clearRect(-1.8, -3.6, 3.6, 0.9)              // the ferrule's line
                        }
                        MouseArea {
                            id: pencilArea
                            anchors.fill: parent
                            anchors.margins: -3
                            hoverEnabled: true
                            cursorShape: Qt.PointingHandCursor
                            enabled: pencil.can && !browser.componentPick
                            onClicked: { browser.selectedKey = row.node.key; browser.renaming = row.node.key }
                        }
                    }
                    Rectangle {
                        objectName: "renameBox " + row.node.key
                        visible: browser.renaming === row.node.key
                        x: nameText.x - 4
                        width: finder.x - 6 - x
                        height: 22
                        anchors.verticalCenter: parent.verticalCenter
                        radius: 5
                        color: browser.theme.windowBg
                        border.width: 1.5
                        border.color: browser.theme.accent
                        onVisibleChanged: if (visible) { renameInput.text = row.node.name; renameInput.selectAll(); renameInput.forceActiveFocus() }
                        TextInput {
                            id: renameInput
                            objectName: "renameInput"
                            anchors.fill: parent
                            anchors.leftMargin: 4
                            anchors.rightMargin: 4
                            verticalAlignment: TextInput.AlignVCenter
                            color: browser.theme.textPrimary
                            selectionColor: browser.theme.accent
                            font.pixelSize: 13
                            selectByMouse: true
                            clip: true
                            function commit() {
                                if (browser.renaming !== row.node.key)
                                    return                     // Esc'd (or done) already
                                browser.renaming = ""
                                browser.renameDone(row.node.key, text)
                            }
                            onAccepted: commit()
                            // Esc is the input's own (before the window's Esc shortcut): the name left as it was.
                            Keys.onShortcutOverride: event => event.accepted = event.key === Qt.Key_Escape
                            Keys.onEscapePressed: browser.renaming = ""
                            onActiveFocusChanged: if (!activeFocus) commit()
                        }
                    }

                    // The dotted underline: this row holds something that is selected.
                    Shape {
                        objectName: "underline " + row.node.key
                        x: nameText.x
                        y: parent.height / 2 + 9
                        width: Math.min(nameText.contentWidth, nameText.width)
                        height: 2
                        opacity: !row.isDesign && !!browser.underlined[row.node.key] ? 1 : 0
                        visible: opacity > 0
                        Behavior on opacity { NumberAnimation { duration: 250 } }
                        ShapePath {
                            strokeColor: browser.theme.accent
                            strokeWidth: 1.5
                            strokeStyle: ShapePath.DashLine
                            dashPattern: [1, 2.5]
                            capStyle: ShapePath.RoundCap
                            fillColor: "transparent"
                            startX: 0; startY: 1
                            PathLine { x: Math.min(nameText.contentWidth, nameText.width); y: 1 }
                        }
                    }

                    // Extrude: this body is in the way of the cut; ticked, it is cut.
                    Rectangle {
                        id: cutBox
                        objectName: "cutBox " + row.node.key
                        readonly property int bodyId: row.node.kind === "body" ? Number(row.node.key.slice(1)) : -1
                        readonly property bool on: !!browser.cutChoices && !!browser.cutChoices[bodyId]
                        anchors.right: finder.left
                        anchors.rightMargin: 6
                        anchors.verticalCenter: parent.verticalCenter
                        width: 16
                        height: 16
                        radius: 4
                        visible: !!browser.cutChoices && bodyId in browser.cutChoices
                        color: on ? browser.theme.accent : "transparent"
                        border.width: 1.5
                        border.color: on ? browser.theme.accent : browser.theme.textMuted
                        opacity: visible ? 1 : 0
                        Behavior on opacity { NumberAnimation { duration: 250 } }
                        Text {
                            anchors.centerIn: parent
                            text: "✓"
                            color: browser.theme.windowBg
                            font.pixelSize: 12
                            font.bold: true
                            visible: cutBox.on
                        }
                        MouseArea {
                            anchors.fill: parent
                            anchors.margins: -4
                            cursorShape: Qt.PointingHandCursor
                            onClicked: browser.cutToggled(cutBox.bodyId, !cutBox.on)
                        }
                    }

                    FindButton {
                        id: finder
                        objectName: "find " + row.node.key
                        anchors.right: eye.left
                        anchors.rightMargin: 4
                        anchors.verticalCenter: parent.verticalCenter
                        theme: browser.theme
                        visible: row.node.kind !== "dxf"            // a file, not in the model: nothing to find
                        enabled: !browser.componentPick
                        onClicked: browser.findRequested(row.node.key, row.node.name)
                    }

                    // An export whose sketch changed since: its file is out of date (export it again to clear it).
                    Canvas {
                        id: outdatedMark
                        objectName: "outdated " + row.node.key
                        readonly property bool on: row.node.kind === "dxf" && !!browser.dxfOutdated[row.node.row]
                        visible: on
                        anchors.right: parent.right
                        anchors.rightMargin: 32
                        anchors.verticalCenter: parent.verticalCenter
                        width: 16; height: 14
                        onVisibleChanged: requestPaint()
                        onPaint: {
                            const ctx = getContext("2d")
                            ctx.reset()
                            ctx.fillStyle = browser.theme.danger
                            ctx.beginPath(); ctx.moveTo(8, 0); ctx.lineTo(16, 14); ctx.lineTo(0, 14); ctx.closePath(); ctx.fill()
                            ctx.fillStyle = "#ffffff"
                            ctx.fillRect(7.2, 4, 1.6, 5.5); ctx.fillRect(7.2, 10.8, 1.6, 1.6)
                        }
                        HoverTip { theme: browser.theme; area: outdatedTip; text: "DXF export is likely out of date since last changes made to sketch." }
                        MouseArea { id: outdatedTip; anchors.fill: parent; hoverEnabled: true; acceptedButtons: Qt.NoButton }
                    }

                    EyeButton {
                        id: eye
                        anchors.right: parent.right
                        anchors.rightMargin: 8
                        anchors.verticalCenter: parent.verticalCenter
                        theme: browser.theme
                        visible: !row.isDesign && row.node.kind !== "dxf"     // nothing of it shows in the model
                        enabled: !row.node.future && !browser.componentPick   // made after the sketch being edited: out of reach
                        open: row.shown
                        onClicked: browser.crossfade(() => row.sketchPlane ? browser.sketch.showPlane(row.node.key, !row.shown)
                                                                           : doc.setShown(row.node.key, !row.node.shown))
                    }

                    // The active component (owner, 2026-11-19): a large eight-point star in the theme's accent,
                    // just right of its row. Triple-click a component to make it the active one.
                    ActiveStar {
                        objectName: "activeStar " + row.node.key
                        visible: row.active
                        x: row.width + 6
                        anchors.verticalCenter: parent.verticalCenter
                        size: 20
                        color: browser.theme.accent
                    }

                    // Delete (GB-106): slid out from under the row to its right (past the star) once Delete is pressed.
                    Row {
                        objectName: "deleteButtons " + row.node.key
                        readonly property bool on: browser.deleteOpen && row.chosen
                        z: -1                                  // under the row: it slides out from behind it
                        spacing: 6
                        x: on ? row.width + 6 + (row.active ? 26 : 0) : row.width - width - 4
                        anchors.verticalCenter: parent.verticalCenter
                        opacity: on ? 1 : 0
                        visible: opacity > 0
                        Behavior on x { NumberAnimation { duration: 200; easing.type: Easing.OutCubic } }
                        Behavior on opacity { NumberAnimation { duration: 160 } }
                        DeleteButton {
                            objectName: "removeButton"
                            theme: browser.theme
                            kind: "x"
                            tip: "Delete from here on"
                            onClicked: browser.removeRequested(row.node.key)
                        }
                        DeleteButton {
                            objectName: "obliterateButton"
                            theme: browser.theme
                            kind: "flame"
                            tip: "Delete from the whole project"
                            onClicked: browser.obliterateRequested(row.node.key)
                        }
                    }
                }
            }
        }
    }

    // What is being dragged, by the pointer: its name, and where it would go (or that it can't).
    Rectangle {
        objectName: "dragGhost"
        visible: browser.dragKey !== ""
        x: browser.dragAt.x + 14
        y: browser.dragAt.y - height / 2
        width: ghostText.implicitWidth + 20
        height: 26
        radius: 13
        color: browser.theme.panelRaised
        border.width: 1.5
        border.color: browser.dropInto >= 0 ? browser.theme.accent : browser.theme.borderStrong
        Text {
            id: ghostText
            anchors.centerIn: parent
            text: browser.dragName + (browser.dropInto >= 0 ? "  →  " + doc.componentNameOf(browser.dropInto) : "")
            color: browser.theme.textPrimary
            font.pixelSize: 12
        }
    }
}
