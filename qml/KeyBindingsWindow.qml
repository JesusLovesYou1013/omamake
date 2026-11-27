import QtQuick

// The Keyboard Bindings window (owner, GB-097): every function that can have a key, with the key it has now.
// Opened by searching "Keyboard Bindings", in or out of a sketch. Same look as the Parameters window.
//  - The box at the top filters the list as you type (by the function's name).
//  - Two binding boxes per row, under "Model Mode" and "Sketch Mode" (owner, 2026-11-19). A function that works in
//    only one mode has the other mode's box faded, and it can't be recorded. A function that works in both has
//    "Same" ticked when it has the same keys in each: recording either box then sets both. Untick it to give each
//    mode its own keys; ticking it again gives Sketch Mode the Model Mode keys (or Model the Sketch keys, when
//    Model has none).
//  - Double-click a row's binding box to record: hold any modifiers (Ctrl, Shift, Alt, Super) and press the
//    key last (Ctrl+Shift+Alt+H, or just P). Ok takes the keys; pressing other keys first just replaces them.
//    Esc is never a binding: it cancels the recording, the old binding stays ("Recording canceled").
//  - Clear shows on every row that has a binding. While recording it clears that box at once ("Same": both);
//    otherwise it asks first, then clears the row in both modes.
//  - Keys already bound to another function in the same mode are refused, naming that function and mode; the row
//    keeps its old keys. One function's Model keys and another's Sketch keys may be the same (they never both work).
//  - Restore Defaults (bottom right) asks first; Yes puts every function back to its default keys, from the one
//    defaults table, qml/DefaultKeys.js.
// The window only says what changed (changeBinding); Main.qml keeps the bindings (Settings, "keys") and every
// Shortcut reads them, so a change works straight away and after a restart.
Item {
    id: win

    required property var theme
    property int fadeMs: 250
    property bool open: false
    // [{id, label, tag, inModel, inSketch, model, sketch, same, defModel, defSketch, defSame}] from Main.qml: what
    // can be bound, the modes it works in, and its keys in each now and by default.
    property var bindables: []
    // [{seq, label, modes}]: keys the app keeps for itself in those modes, which can't be given to anything else there.
    property var reserved: []
    property string filterText: ""
    property int recordRow: -1               // the row being recorded, -1: none
    property string recordMode: ""           // its box being recorded: "model" or "sketch"
    property string recorded: ""             // the keys pressed so far while recording ("" until a key comes)
    property int askRow: -1                  // the row whose Clear is being asked about
    property bool askRestore: false          // Restore Defaults is being asked about
    property bool askedRestore: false        // the question's words: kept while it fades out
    signal changeBinding(string id, var keys)   // a string (the same in every mode) or {model, sketch}
    signal restoreDefaults()
    signal closed()

    anchors.fill: parent
    visible: opacity > 0.001
    opacity: open ? 1 : 0
    Behavior on opacity { NumberAnimation { duration: win.fadeMs } }

    ListModel { id: rows }

    // ---- actions -------------------------------------------------------------------------
    function openIt() {
        rows.clear()
        const sorted = bindables.slice().sort((a, b) => a.label.localeCompare(b.label) || a.tag.localeCompare(b.tag))
        for (const b of sorted)
            rows.append({ bid: b.id, label: b.label, tag: b.tag, inModel: b.inModel, inSketch: b.inSketch, keys_model: b.model, keys_sketch: b.sketch,
                          same: b.same, defModel: b.defModel, defSketch: b.defSketch, defSame: b.defSame })
        recordRow = -1
        recorded = ""
        askRow = -1
        askRestore = false
        toast.text = ""
        filter.text = ""
        open = true
        list.positionViewAtBeginning()
        filter.forceActiveFocus()
    }
    function closeIt() {
        recordRow = -1
        recorded = ""
        askRow = -1
        askRestore = false
        open = false
        closed()
    }
    // Esc (Main.escPressed): one Esc shuts the Clear or Restore Defaults question, or lets go of the filter box (its text stays);
    // two quick ones close the window, as its X does. While recording, Esc never gets here (the row takes it).
    function escStep() {
        if (askRow >= 0 || askRestore) {
            askRow = -1
            askRestore = false
            return true
        }
        if (filter.activeFocus) {
            filter.deselect()
            panel.forceActiveFocus()
            return true
        }
        return false
    }
    function matches(label) {
        const f = filterText.trim().toLowerCase()
        return !f || label.toLowerCase().indexOf(f) >= 0
    }
    readonly property int shownCount: {
        filterText
        let n = 0
        for (let i = 0; i < rows.count; ++i)
            if (matches(rows.get(i).label))
                ++n
        return n
    }

    // Recording on a row: its box takes the keys (all of them, before any of the app's shortcuts).
    function startRecording(i, mode, keysItem) {
        askRow = -1
        recorded = ""
        recordMode = mode
        recordRow = i
        keysItem.forceActiveFocus()
    }
    function stopRecording() {
        const was = recordRow
        recordRow = -1
        recordMode = ""
        recorded = ""
        if (was >= 0)
            panel.forceActiveFocus()
    }
    function keyPressed(event) {
        event.accepted = true
        if (event.isAutoRepeat)
            return
        if (event.key === Qt.Key_Escape) {
            stopRecording()
            say("Recording canceled")
            return
        }
        const s = keyText.sequence(event.key, event.modifiers)
        if (s)
            recorded = s                     // a modifier on its own waits for the key that comes with it
    }
    // Both modes ("Same" ticked on a two-mode row) or just the one recorded/named.
    function modesOf(r, mode) {
        return r.inModel && r.inSketch && r.same ? ["model", "sketch"] : [mode]
    }
    function confirmRecording() {
        const i = recordRow
        const mode = recordMode
        const s = recorded
        stopRecording()
        if (i < 0 || !s)
            return
        const r = rows.get(i)
        const modes = modesOf(r, mode)
        if (modes.every(m => keyText.normal(s) === keyText.normal(r["keys_" + m])))
            return
        for (const m of modes) {
            const owner = ownerOf(s, r.bid, m)
            if (owner) {
                say(keyText.show(s) + " is already in use by " + owner)
                return
            }
        }
        setKeys(i, modes, s)
    }
    function clearPressed(i) {
        if (recordRow === i) {               // while recording: that box's binding goes at once ("Same": both)
            const modes = modesOf(rows.get(i), recordMode)
            stopRecording()
            setKeys(i, modes, "")
        } else {
            stopRecording()
            askedRestore = false
            askRow = i
        }
    }
    function answerClear(yes) {
        const i = askRow
        const restore = askRestore
        askRow = -1
        askRestore = false
        if (yes && restore)
            restoreAll()
        else if (yes && i >= 0)
            setKeys(i, ["model", "sketch"], "")
    }
    function restorePressed() {
        stopRecording()
        askRow = -1
        askedRestore = true
        askRestore = true
    }
    // Every row back to its default keys (Main.qml drops every saved binding: DefaultKeys.js again).
    function restoreAll() {
        for (let i = 0; i < rows.count; ++i) {
            const r = rows.get(i)
            rows.set(i, { keys_model: r.defModel, keys_sketch: r.defSketch, same: r.defSame })
        }
        restoreDefaults()
    }
    // "Same" clicked on a two-mode row. Unticked: each mode keeps the keys it has, now its own. Ticked: Sketch Mode
    // takes the Model Mode keys (Model takes the Sketch ones when it has none), unless another function has them
    // in Sketch Mode.
    function sameClicked(i) {
        stopRecording()
        const r = rows.get(i)
        if (!(r.inModel && r.inSketch))
            return
        if (r.same) {
            rows.setProperty(i, "same", false)
            send(i)
            return
        }
        const s = r.keys_model || r.keys_sketch
        for (const m of ["model", "sketch"]) {
            const owner = s && keyText.normal(s) !== keyText.normal(r["keys_" + m]) ? ownerOf(s, r.bid, m) : ""
            if (owner) {
                say("Not the same: " + keyText.show(s) + " is already in use by " + owner)
                return
            }
        }
        rows.set(i, { keys_model: s, keys_sketch: s, same: true })
        send(i)
    }
    function setKeys(i, modes, s) {
        const r = rows.get(i)
        for (const m of modes)
            if (m === "model" ? r.inModel : r.inSketch)
                rows.setProperty(i, "keys_" + m, s)
        send(i)
    }
    // The row's keys to Main.qml: one string when they're the same in every mode it works in, else {model, sketch}.
    function send(i) {
        const r = rows.get(i)
        changeBinding(r.bid, r.inModel && r.inSketch && !r.same ? { model: r.keys_model, sketch: r.keys_sketch } : r.inModel ? r.keys_model : r.keys_sketch)
    }
    // The function these keys are bound to now in `mode` ("model" / "sketch"), other than `exceptId`, with the
    // mode ("" if none).
    function ownerOf(s, exceptId, mode) {
        const n = keyText.normal(s)
        const where = mode === "model" ? "Model" : "Sketch"
        for (let i = 0; i < rows.count; ++i) {
            const r = rows.get(i)
            if (r.bid !== exceptId && (mode === "model" ? r.inModel : r.inSketch) && r["keys_" + mode] && keyText.normal(r["keys_" + mode]) === n)
                return r.label + " (" + where + ")"
        }
        for (const k of reserved)
            if (k.modes.includes(mode) && keyText.normal(k.seq) === n)
                return k.label
        return ""
    }
    function say(text) {
        toast.text = text
        toastTimer.restart()
    }

    // ---- the look --------------------------------------------------------------------------
    MouseArea {                               // modal: nothing behind it takes clicks or wheel
        anchors.fill: parent
        hoverEnabled: true
        acceptedButtons: Qt.AllButtons
        onWheel: wheel => wheel.accepted = true
    }
    Rectangle { anchors.fill: parent; color: Qt.rgba(0, 0, 0, 0.45) }

    Rectangle {
        id: panel
        focus: true
        anchors.centerIn: parent
        width: Math.min(900, win.width - 80)
        height: Math.min(660, win.height - 80)
        radius: 10
        color: win.theme.panelBg
        border.color: win.theme.borderStrong

        readonly property real inner: width - 32

        MouseArea { anchors.fill: parent; onClicked: { win.stopRecording(); panel.forceActiveFocus() } }

        // title
        Item {
            id: title
            width: parent.width; height: 44
            Text {
                x: 16; anchors.verticalCenter: parent.verticalCenter
                text: "KEYBOARD BINDINGS"; color: win.theme.textPrimary; font.pixelSize: 14; font.bold: true; font.letterSpacing: 1
            }
            Rectangle {
                width: 30; height: 30; radius: 6; anchors.right: parent.right; anchors.rightMargin: 10; anchors.verticalCenter: parent.verticalCenter
                color: xArea.containsMouse ? win.theme.controlHover : "transparent"
                Text { anchors.centerIn: parent; text: "✕"; color: win.theme.textSecondary; font.pixelSize: 14 }
                MouseArea { id: xArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.closeIt() }
            }
            Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: win.theme.border }
        }

        // the search box
        Item {
            id: bar
            y: title.height; x: 16; width: panel.inner; height: 56
            Rectangle {
                anchors.verticalCenter: parent.verticalCenter
                width: parent.width; height: 32; radius: 7
                color: win.theme.controlBg
                border.color: filter.activeFocus ? win.theme.accent : win.theme.border
                TextInput {
                    id: filter
                    anchors.fill: parent; anchors.leftMargin: 10; anchors.rightMargin: 10
                    verticalAlignment: TextInput.AlignVCenter
                    color: win.theme.textPrimary; font.pixelSize: 13; clip: true
                    selectionColor: win.theme.selection; selectedTextColor: win.theme.windowBg
                    onTextChanged: win.filterText = text
                    onActiveFocusChanged: if (activeFocus) win.stopRecording()
                    Text { visible: !filter.text; anchors.verticalCenter: parent.verticalCenter
                           text: "Search functions"; color: win.theme.textMuted; font.pixelSize: 13 }
                }
            }
        }

        // the list
        Rectangle {
            id: table
            x: 16; y: title.height + bar.height; width: panel.inner
            height: panel.height - title.height - bar.height - foot.height
            radius: 6; color: win.theme.panelRaised; border.color: win.theme.border; clip: true

            // The right side of every row, fixed (nothing moves when Ok or Clear shows): "Same" and its tick, the
            // Model Mode box, the Sketch Mode box, Ok, Clear.
            readonly property real clearW: 60
            readonly property real okW: 46
            readonly property real boxW: 160
            readonly property real sameW: 58
            readonly property real clearX: width - 12 - clearW
            readonly property real okX: clearX - 8 - okW
            readonly property real sketchX: okX - 8 - boxW
            readonly property real modelX: sketchX - 8 - boxW
            readonly property real sameX: modelX - 12 - sameW

            Item {
                id: head
                height: 30; width: parent.width
                Text { x: 14; anchors.verticalCenter: parent.verticalCenter; text: "Function"; color: win.theme.textSecondary; font.pixelSize: 12 }
                Text {
                    objectName: "modelHeader"
                    x: table.modelX; width: table.boxW; horizontalAlignment: Text.AlignHCenter; anchors.verticalCenter: parent.verticalCenter
                    text: "Model Mode"; color: win.theme.textSecondary; font.pixelSize: 12
                }
                Text {
                    objectName: "sketchHeader"
                    x: table.sketchX; width: table.boxW; horizontalAlignment: Text.AlignHCenter; anchors.verticalCenter: parent.verticalCenter
                    text: "Sketch Mode"; color: win.theme.textSecondary; font.pixelSize: 12
                }
                Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: win.theme.border }
            }
            Text {
                visible: win.shownCount === 0 && rows.count > 0
                anchors.centerIn: parent
                text: "No function matches “" + win.filterText.trim() + "”"
                color: win.theme.textMuted; font.pixelSize: 13
            }
            ListView {
                id: list
                y: head.height; width: parent.width; height: parent.height - head.height
                model: rows
                clip: true
                boundsBehavior: Flickable.StopAtBounds
                cacheBuffer: 4000
                delegate: Item {
                    id: row
                    required property int index
                    required property string bid
                    required property string label
                    required property string tag
                    required property bool inModel
                    required property bool inSketch
                    required property string keys_model
                    required property string keys_sketch
                    required property bool same
                    readonly property bool both: inModel && inSketch
                    readonly property bool recording: win.recordRow === index
                    width: list.width
                    readonly property bool shown: win.matches(label)
                    visible: shown
                    height: shown ? 40 : 0
                    Rectangle { anchors.bottom: parent.bottom; width: parent.width; height: 1; color: win.theme.border; opacity: 0.6 }

                    Text {
                        id: nameText
                        x: 14; anchors.verticalCenter: parent.verticalCenter
                        width: Math.min(implicitWidth, table.sameX - 14 - 16 - tagText.implicitWidth - 10)
                        elide: Text.ElideRight
                        text: row.label; color: win.theme.textPrimary; font.pixelSize: 13
                    }
                    Text {
                        id: tagText
                        x: nameText.x + nameText.width + 10; anchors.verticalCenter: parent.verticalCenter
                        text: row.tag; color: win.theme.textMuted; font.pixelSize: 11
                    }

                    // "Same" and its tick: faded, and does nothing, on a one-mode row
                    Item {
                        objectName: "sameTick"
                        readonly property bool on: row.same
                        x: table.sameX; width: table.sameW; height: 28; anchors.verticalCenter: parent.verticalCenter
                        opacity: row.both ? 1 : 0.3
                        Text {
                            anchors.verticalCenter: parent.verticalCenter
                            text: "Same"; color: win.theme.textSecondary; font.pixelSize: 12
                        }
                        Rectangle {
                            id: tickBox
                            anchors.right: parent.right; anchors.verticalCenter: parent.verticalCenter
                            width: 16; height: 16; radius: 4
                            color: row.same && row.both ? win.theme.accent : "transparent"
                            border.width: 1.5
                            border.color: row.same && row.both ? win.theme.accent : win.theme.textMuted
                            Text {
                                anchors.centerIn: parent
                                text: "✓"; color: win.theme.windowBg; font.pixelSize: 12; font.bold: true
                                visible: row.same && row.both
                            }
                        }
                        MouseArea {
                            anchors.fill: parent
                            enabled: row.both
                            cursorShape: Qt.PointingHandCursor
                            onClicked: win.sameClicked(row.index)
                        }
                    }

                    // the two binding boxes: double-click to record; a mode the function doesn't work in is faded
                    Repeater {
                        model: ["model", "sketch"]
                        delegate: Rectangle {
                            id: box
                            required property string modelData
                            readonly property string mode: modelData
                            readonly property bool works: mode === "model" ? row.inModel : row.inSketch
                            readonly property string keys: mode === "model" ? row.keys_model : row.keys_sketch
                            // the box being recorded, and (Same) the other one with it
                            readonly property bool taking: row.recording && works && (win.recordMode === mode || (row.both && row.same))
                            objectName: mode === "model" ? "bindingBox" : "sketchBox"
                            x: mode === "model" ? table.modelX : table.sketchX; anchors.verticalCenter: parent.verticalCenter
                            width: table.boxW; height: 28; radius: 6
                            opacity: works ? 1 : 0.3
                            color: taking ? win.theme.controlHover : win.theme.controlBg
                            border.width: taking ? 1.5 : 1
                            border.color: taking ? win.theme.accent : boxArea.containsMouse && works ? win.theme.borderStrong : win.theme.border
                            Text {
                                anchors.centerIn: parent
                                width: parent.width - 16; horizontalAlignment: Text.AlignHCenter; elide: Text.ElideRight
                                text: !box.works ? "" : box.taking ? (win.recorded ? keyText.show(win.recorded) : "Press keys…") : keyText.show(box.keys)
                                color: box.taking && !win.recorded ? win.theme.textMuted : win.theme.textPrimary
                                font.pixelSize: 13
                                font.bold: box.taking && win.recorded !== ""
                            }
                            MouseArea {
                                id: boxArea
                                anchors.fill: parent; hoverEnabled: true
                                enabled: box.works
                                onDoubleClicked: win.startRecording(row.index, box.mode, keysIn)
                            }
                            // Takes every key while recording, Esc and the app's shortcuts included (ShortcutOverride).
                            Item {
                                id: keysIn
                                Keys.onShortcutOverride: event => event.accepted = row.recording
                                Keys.onPressed: event => { if (row.recording) win.keyPressed(event) }
                                onActiveFocusChanged: if (!activeFocus && row.recording && win.recordMode === box.mode) win.stopRecording()
                            }
                        }
                    }
                    // Ok: only while recording
                    Rectangle {
                        objectName: "okButton"
                        visible: row.recording
                        x: table.okX; anchors.verticalCenter: parent.verticalCenter
                        width: table.okW; height: 28; radius: 6
                        color: okArea.containsMouse ? win.theme.controlHover : win.theme.controlBg
                        border.color: win.recorded ? win.theme.accent : win.theme.border
                        Text { anchors.centerIn: parent; text: "Ok"; color: win.theme.textPrimary; font.pixelSize: 13 }
                        MouseArea { id: okArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.confirmRecording() }
                    }
                    // Clear: on every row that has a binding (while recording, it clears the box being recorded)
                    Rectangle {
                        objectName: "clearButton"
                        visible: row.keys_model !== "" || row.keys_sketch !== ""
                        x: table.clearX; anchors.verticalCenter: parent.verticalCenter
                        width: table.clearW; height: 28; radius: 6
                        color: clearArea.containsMouse ? win.theme.controlHover : win.theme.controlBg
                        border.color: win.theme.border
                        Text { anchors.centerIn: parent; text: "Clear"; color: win.theme.textPrimary; font.pixelSize: 13 }
                        MouseArea { id: clearArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.clearPressed(row.index) }
                    }
                }
            }
        }

        // the line under the list
        Item {
            id: foot
            anchors.bottom: parent.bottom; x: 16; width: panel.inner; height: 40
            Text {
                anchors.verticalCenter: parent.verticalCenter
                width: parent.width - restoreButton.width - 12; elide: Text.ElideRight
                text: win.recordRow >= 0 ? "Hold any modifiers and press the key last, then Ok. Esc cancels."
                                         : "Double-click a binding to record new keys."
                color: win.theme.textMuted; font.pixelSize: 12
            }
            // Restore Defaults: right, under the list (asks first)
            Rectangle {
                id: restoreButton
                objectName: "restoreButton"
                anchors.right: parent.right; anchors.verticalCenter: parent.verticalCenter
                width: restoreText.implicitWidth + 24; height: 28; radius: 6
                color: restoreArea.containsMouse ? win.theme.controlHover : win.theme.controlBg
                border.color: win.theme.border
                Text { id: restoreText; anchors.centerIn: parent; text: "Restore Defaults"; color: win.theme.textPrimary; font.pixelSize: 13 }
                MouseArea { id: restoreArea; anchors.fill: parent; hoverEnabled: true; onClicked: win.restorePressed() }
            }
        }

        // the small message: keys refused, or a recording cancelled
        Rectangle {
            id: toastBox
            objectName: "bindingsToast"
            z: 5
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: parent.bottom; anchors.bottomMargin: 50
            width: Math.min(toast.implicitWidth + 32, panel.width - 48); height: 34; radius: 8
            color: win.theme.panelRaised
            border.color: win.theme.borderStrong
            opacity: toastTimer.running && toast.text !== "" ? 1 : 0
            visible: opacity > 0.01
            Behavior on opacity { NumberAnimation { duration: 150 } }
            Text {
                id: toast
                anchors.centerIn: parent
                width: Math.min(implicitWidth, panel.width - 80); elide: Text.ElideRight
                color: win.theme.textPrimary; font.pixelSize: 13
            }
            Timer { id: toastTimer; interval: 2600 }
        }

        // "Are you sure?" before Clear (not while recording) and before Restore Defaults
        Item {
            id: clearAsk
            objectName: "clearAsk"
            anchors.fill: parent
            z: 10
            opacity: win.askRow >= 0 || win.askRestore ? 1 : 0
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 150 } }
            Rectangle {
                anchors.fill: parent; radius: panel.radius
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent; onClicked: win.answerClear(false) }
            }
            Rectangle {
                anchors.centerIn: parent
                width: 360; height: 128
                radius: 12
                color: win.theme.panelBg
                border.color: win.theme.borderStrong
                MouseArea { anchors.fill: parent }          // a click on the box itself isn't "No"
                Text {
                    x: 22; y: 22; width: parent.width - 44
                    text: win.askedRestore ? "Are you sure you want to restore the default bindings?"
                                         : "Are you sure you want to clear this binding?"
                    color: win.theme.textPrimary; font.pixelSize: 14; font.bold: true
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right; anchors.rightMargin: 18
                    anchors.bottom: parent.bottom; anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "No", yes: false }, { label: "Yes", yes: true }]
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "clearAsk" + modelData.label
                            width: 70; height: 32; radius: 8
                            color: askArea.containsMouse ? win.theme.controlHover
                                                         : Qt.rgba(win.theme.panelRaised.r, win.theme.panelRaised.g, win.theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: win.theme.border
                            Text { anchors.centerIn: parent; text: parent.modelData.label; color: win.theme.textPrimary; font.pixelSize: 12; font.bold: true }
                            MouseArea {
                                id: askArea; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor
                                onClicked: win.answerClear(parent.modelData.yes)
                            }
                        }
                    }
                }
            }
        }
    }
}
