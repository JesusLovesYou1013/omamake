import QtQuick
import "Threads.js" as Threads
import "Units.js" as Units

// Hole/Thread phase 1 (owner, 2026-11-20): the thread list on its own, opened by searching "Thread", so the
// list and its search can be tried before anything is modelled. Type the hole's (or shaft's) diameter, the
// way it will come from the picked hole later; the list puts the threads within 0.010 in (0.25 mm in mm)
// first, the user's units and their country's pipe threads above the rest, then a line, the near ones in the
// other units and other countries' pipes, a line, and every other thread. The drop-down has a search box.
// Units: the unit typed with the diameter stands in for the user's mm / inch preference (OmaMake has no
// such setting yet); inches when none is typed, as everywhere else.
Item {
    id: win

    required property var theme
    property int fadeMs: 250
    property bool open: false
    property string diameterText: ""
    property string kind: "standard"              // Threads.kinds: Standard | Hydraulic
    property bool shaft: false                    // false: a hole (internal thread); true: a shaft (external)
    property string pickedKey: ""
    property bool listOpen: false
    property string query: ""
    property int highlight: -1
    property var place: ({ zone: "", country: "", name: "" })

    readonly property var parsed: Units.parse(diameterText)
    // A thread's name typed instead of a size (owner, 2026-11-20: "M5" is a 5 mm bolt): the best match's size
    // and units, and that thread picked.
    readonly property var named: {
        if (parsed || !diameterText.trim()) return null
        const r = Threads.listFor(0, false, place.country, diameterText).filter(x => !x.sep)
        return r.length ? r[0] : null
    }
    readonly property real diameterMm: parsed ? parsed.mm : named ? named.major : 0
    readonly property bool metric: parsed ? ["mm", "cm", "m"].indexOf(parsed.unit) >= 0 : !!named && named.system === "metric"
    readonly property string unit: metric ? "mm" : "in"
    readonly property var pipes: Threads.pipeFamiliesFor(place.country)
    readonly property var baseRows: Threads.listFor(diameterMm, metric, place.country, "", kind)
    readonly property var rows: Threads.listed(query, kind)   // SAE, Metric, Hydraulic, smallest to biggest (owner, 2026-12-05)
    readonly property var picked: Threads.byKey(pickedKey)

    anchors.fill: parent
    visible: opacity > 0.001
    opacity: open ? 1 : 0
    Behavior on opacity { NumberAnimation { duration: win.fadeMs } }

    function openIt() {
        place = doc.systemPlace()
        listOpen = false
        query = ""
        pickTop()
        open = true
        diameterBox.forceActiveFocus()
        diameterBox.selectAll()
    }
    function closeIt() { listOpen = false; open = false }
    // The Thread step's cut for a thread of the list (by its key), in a hole or on a shaft (Threads.cutFor).
    function cutFor(key, shaft) { const t = Threads.byKey(key); return t ? Threads.cutFor(t, shaft) : null }
    function pickTop() {
        if (named) { pickedKey = named.key; return }
        for (const r of baseRows) if (!r.sep) { pickedKey = r.key; return }
        pickedKey = ""
    }
    onBaseRowsChanged: pickTop()
    onNamedChanged: pickTop()                  // a new diameter, units or country: the top match again
    function openList() {
        query = ""
        search.text = ""
        listOpen = true
        highlight = rows.findIndex(r => r.key === pickedKey)
        search.forceActiveFocus()
        list.positionViewAtIndex(Math.max(0, highlight), ListView.Contain)
    }
    function choose(key) { pickedKey = key; listOpen = false; panel.forceActiveFocus() }
    function step(by) {
        let i = highlight
        for (let n = 0; n < rows.length; ++n) {
            i = Math.max(0, Math.min(rows.length - 1, i + by))
            if (!rows[i].sep) break
        }
        if (rows[i] && !rows[i].sep) { highlight = i; list.positionViewAtIndex(i, ListView.Contain) }
    }
    onRowsChanged: highlight = rows.findIndex(r => !r.sep)
    // Esc (Main.escPressed): one shuts the list (or lets go of a box); two quick ones close the window, as with Parameters.
    function escStep() {
        if (listOpen) { listOpen = false; panel.forceActiveFocus(); return true }
        return false
    }

    function len(mm) { return Units.show(mm, unit) }
    function pitchText(t) {
        if (t.tpi) return Threads.num(t.tpi) + " threads per inch (" + Units.inUnit(t.pitch, "mm") + " pitch)"
        return Units.inUnit(t.pitch, "mm") + " pitch (" + Threads.num(25.4 / t.pitch) + " per inch)"
    }
    function details(t) {
        if (!t) return []
        const out = [["Family", t.family + (t.pipe ? (win.pipes.indexOf(t.fam) >= 0 ? "  (pipe, your country's)" : "  (pipe)") : "")],
                     ["Pitch", pitchText(t)]]
        if (t.starts > 1) out.push(["Lead", Units.inUnit(t.pitch * t.starts, "mm") + " (" + t.starts + " starts)"])
        out.push(["Thread angle", Threads.num(t.angle) + "°"])
        if (t.taper) out.push(["Taper", "1:16 on the diameter (" + Threads.num(Math.atan(1 / 32) * 180 / Math.PI) + "° a side), gauge length " + len(t.gauge)])
        out.push([t.taper ? "Major ⌀ at the gauge plane" : "Major ⌀", len(t.major)])
        if (!win.shaft) out.push(["The hole becomes", "⌀ " + len(t.holeMinor) + "  (the thread's minor; its crests cut out to the major)"])
        else out.push(["The shaft becomes", "⌀ " + len(t.major) + "  (its roots cut in to ⌀ " + len(t.shaftMinor) + ")"])
        if (win.diameterMm > 0) {
            const d = t.major - win.diameterMm
            out.push(["Against yours", (Math.abs(d) < 1e-6 ? "the same size" : (d > 0 ? "+" : "−") + Units.inUnit(Math.abs(d), win.unit))
                                       + (Threads.near(t, win.diameterMm, win.metric) ? "" : "  (outside the near list)")])
        }
        return out
    }

    // ---- the look --------------------------------------------------------------------------
    MouseArea { anchors.fill: parent; hoverEnabled: true; acceptedButtons: Qt.AllButtons; onWheel: wheel => wheel.accepted = true }
    Rectangle { anchors.fill: parent; color: Qt.rgba(0, 0, 0, 0.45) }

    Rectangle {
        id: panel
        objectName: "threadWindow"
        focus: true
        anchors.centerIn: parent
        width: Math.min(640, win.width - 80)
        height: Math.min(600, win.height - 80)
        radius: 10
        color: win.theme.panelBg
        border.color: win.theme.borderStrong
        MouseArea { anchors.fill: parent; onClicked: { win.listOpen = false; panel.forceActiveFocus() } }

        Item {
            id: title
            width: parent.width; height: 44
            Row {
                x: 16; anchors.verticalCenter: parent.verticalCenter; spacing: 10
                Text { text: "THREADS"; color: win.theme.textPrimary; font.pixelSize: 14; font.bold: true; font.letterSpacing: 1 }
                Text { text: "the list only: nothing is modelled yet"; color: win.theme.textMuted; font.pixelSize: 12; anchors.baseline: parent.children[0].baseline }
            }
            Rectangle {
                width: 30; height: 30; radius: 6; anchors.right: parent.right; anchors.rightMargin: 10; anchors.verticalCenter: parent.verticalCenter
                color: xArea.containsMouse ? win.theme.controlHover : "transparent"
                Text { anchors.centerIn: parent; text: "✕"; color: win.theme.textSecondary; font.pixelSize: 14 }
                MouseArea { id: xArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.closeIt() }
            }
            Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: win.theme.border }
        }

        Column {
            id: body
            x: 16; y: title.height + 14; width: panel.width - 32; spacing: 12

            Row {
                spacing: 10
                Text { text: "Diameter"; width: 70; color: win.theme.textSecondary; font.pixelSize: 13; anchors.verticalCenter: parent.verticalCenter }
                Rectangle {
                    width: 180; height: 32; radius: 7
                    color: win.theme.controlBg
                    border.color: diameterBox.activeFocus ? win.theme.accent : (win.diameterText && !win.parsed && !win.named ? win.theme.danger : win.theme.border)
                    TextInput {
                        id: diameterBox
                        objectName: "threadDiameter"
                        anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 10
                        verticalAlignment: TextInput.AlignVCenter
                        color: win.theme.textPrimary; font.pixelSize: 13; clip: true
                        selectionColor: win.theme.selection; selectedTextColor: win.theme.windowBg
                        onTextChanged: win.diameterText = text
                        Keys.onReturnPressed: win.openList()
                        Text { visible: !diameterBox.text; anchors.verticalCenter: parent.verticalCenter
                               text: "1/4, 6mm, M5, 1/4-20 …"; color: win.theme.textMuted; font.pixelSize: 13 }
                    }
                }
                Repeater {
                    model: [{ label: "Hole", on: false }, { label: "Shaft", on: true }]
                    Rectangle {
                        required property var modelData
                        objectName: "threadKind " + modelData.label
                        width: 64; height: 32; radius: 7
                        color: win.shaft === modelData.on ? win.theme.accent : (kindArea.containsMouse ? win.theme.controlHover : win.theme.controlBg)
                        border.color: win.theme.border
                        Text { anchors.centerIn: parent; text: modelData.label; font.pixelSize: 13
                               color: win.shaft === modelData.on ? win.theme.windowBg : win.theme.textPrimary }
                        MouseArea { id: kindArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.shaft = modelData.on }
                    }
                }
            }
            Row {
                spacing: 10
                Text { text: "Kind"; width: 70; color: win.theme.textSecondary; font.pixelSize: 13; anchors.verticalCenter: parent.verticalCenter }
                Repeater {
                    model: Threads.kinds
                    Rectangle {
                        required property var modelData
                        objectName: "threadKindOf " + modelData.id
                        width: 96; height: 32; radius: 7
                        color: win.kind === modelData.id ? win.theme.accent : (kindOfArea.containsMouse ? win.theme.controlHover : win.theme.controlBg)
                        border.color: win.theme.border
                        Text { anchors.centerIn: parent; text: modelData.label; font.pixelSize: 13
                               color: win.kind === modelData.id ? win.theme.windowBg : win.theme.textPrimary }
                        MouseArea { id: kindOfArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.kind = modelData.id }
                    }
                }
            }
            Text {
                objectName: "threadWhere"
                width: body.width; wrapMode: Text.WordWrap
                color: win.theme.textMuted; font.pixelSize: 12
                text: "Units: " + (win.metric ? "mm" : "inches") + (win.parsed ? " (as typed)" : win.named ? " (from " + win.named.name + ")" : " (none typed)")
                      + "     Pipe threads: " + (win.place.name || "unknown") + (win.place.zone ? " (time zone " + win.place.zone + ")" : "")
                      + ", " + (win.pipes[0] === "npt" ? "American (NPT, straight, hose)" : "British (ISO 7 / ISO 228)")
            }

            // the drop-down's button
            Rectangle {
                id: drop
                objectName: "threadDrop"
                width: body.width; height: 36; radius: 7
                color: dropArea.containsMouse ? win.theme.controlHover : win.theme.controlBg
                border.color: win.listOpen ? win.theme.accent : win.theme.border
                Text {
                    x: 12; anchors.verticalCenter: parent.verticalCenter; width: parent.width - 150; elide: Text.ElideRight
                    text: win.picked ? win.picked.name : "No thread"; color: win.theme.textPrimary; font.pixelSize: 14; font.bold: true
                }
                Text {
                    anchors.right: chev.left; anchors.rightMargin: 10; anchors.verticalCenter: parent.verticalCenter
                    text: win.picked ? win.picked.family : ""; color: win.theme.textSecondary; font.pixelSize: 12
                }
                Text { id: chev; anchors.right: parent.right; anchors.rightMargin: 12; anchors.verticalCenter: parent.verticalCenter
                       text: win.listOpen ? "▴" : "▾"; color: win.theme.textSecondary; font.pixelSize: 14 }
                MouseArea { id: dropArea; anchors.fill: parent; hoverEnabled: true
                            onClicked: win.listOpen ? win.choose(win.pickedKey) : win.openList() }
            }

            // what the picked thread is
            Column {
                spacing: 7
                Repeater {
                    model: win.details(win.picked)
                    Row {
                        required property var modelData
                        spacing: 10
                        Text { width: 190; text: modelData[0]; color: win.theme.textSecondary; font.pixelSize: 13 }
                        Text { width: body.width - 200; text: modelData[1]; color: win.theme.textPrimary; font.pixelSize: 13; wrapMode: Text.WordWrap }
                    }
                }
            }
        }

        // the drop-down: a search box over the list
        Rectangle {
            id: dropList
            objectName: "threadList"
            visible: win.listOpen
            x: body.x; y: body.y + drop.y + drop.height + 4
            width: body.width; height: panel.height - y - 16
            radius: 8
            color: win.theme.panelRaised
            border.color: win.theme.borderStrong
            MouseArea { anchors.fill: parent; acceptedButtons: Qt.AllButtons; onWheel: wheel => wheel.accepted = false }
            Rectangle {
                id: searchBox
                x: 8; y: 8; width: parent.width - 16; height: 32; radius: 7
                color: win.theme.controlBg
                border.color: search.activeFocus ? win.theme.accent : win.theme.border
                TextInput {
                    id: search
                    objectName: "threadSearch"
                    anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 10
                    verticalAlignment: TextInput.AlignVCenter
                    color: win.theme.textPrimary; font.pixelSize: 13; clip: true
                    selectionColor: win.theme.selection; selectedTextColor: win.theme.windowBg
                    onTextChanged: win.query = text
                    Keys.onDownPressed: win.step(1)
                    Keys.onUpPressed: win.step(-1)
                    Keys.onReturnPressed: if (win.rows[win.highlight] && !win.rows[win.highlight].sep) win.choose(win.rows[win.highlight].key)
                    Text { visible: !search.text; anchors.verticalCenter: parent.verticalCenter
                           text: "Search: 1/4-20, M6, 3/8 NPT, G 1/2, ACME, Tr8, 0.25, 6mm …"; color: win.theme.textMuted; font.pixelSize: 13 }
                }
            }
            Text {
                visible: win.rows.length === 0
                anchors.centerIn: parent
                text: "No thread matches “" + win.query + "”"; color: win.theme.textMuted; font.pixelSize: 13
            }
            ListView {
                id: list
                x: 4; y: searchBox.y + searchBox.height + 6; width: parent.width - 8; height: parent.height - y - 6
                clip: true
                model: win.rows
                boundsBehavior: Flickable.StopAtBounds
                delegate: Item {
                    id: rowItem
                    required property var modelData
                    required property int index
                    width: list.width
                    height: modelData.sep ? 11 : 30
                    objectName: modelData.sep ? "threadSep" : "threadRow " + modelData.key
                    Rectangle { visible: !!rowItem.modelData.sep; anchors.verticalCenter: parent.verticalCenter; x: 8; width: parent.width - 16; height: 1; color: win.theme.borderStrong }
                    Rectangle {
                        visible: !rowItem.modelData.sep
                        anchors.fill: parent; anchors.margins: 1; radius: 5
                        color: rowItem.index === win.highlight ? win.theme.controlHover : "transparent"
                        border.width: rowItem.modelData.key === win.pickedKey ? 1 : 0
                        border.color: win.theme.accent
                        Text { x: 10; anchors.verticalCenter: parent.verticalCenter; text: rowItem.modelData.name || ""
                               color: win.theme.textPrimary; font.pixelSize: 13 }
                        Text { anchors.right: parent.right; anchors.rightMargin: 10; anchors.verticalCenter: parent.verticalCenter
                               text: rowItem.modelData.sep ? "" : rowItem.modelData.family + "   ⌀ " + Units.inUnit(rowItem.modelData.major, win.unit)
                               color: win.theme.textMuted; font.pixelSize: 12 }
                        MouseArea { anchors.fill: parent; hoverEnabled: true
                                    onEntered: win.highlight = rowItem.index
                                    onClicked: win.choose(rowItem.modelData.key) }
                    }
                }
            }
        }
    }
}
