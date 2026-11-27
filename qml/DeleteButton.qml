import QtQuick

// The delete buttons that slide out once Delete is pressed on a picked row (Browser) or item (Timeline)
// (owner, 2026-11-19, GB-106): "x" deletes from here on (the Timeline's: this one step), "flame" deletes it
// from the whole project (asked first). Drawn here (no icon files): a round button with its glyph. The glyphs keep
// their own colours whatever the theme (owner, 2026-11-20: so they stand out): a red X, a flame in fire colours.
Rectangle {
    id: button
    required property var theme
    property string kind: "x"            // "x" | "flame"
    property string tip: ""
    signal clicked()

    width: 26
    height: 26
    radius: 13
    color: area.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 0.96)
    border.width: 1.5
    border.color: area.containsMouse ? theme.danger : theme.borderStrong
    Behavior on color { ColorAnimation { duration: 120 } }

    Canvas {
        id: glyph
        anchors.centerIn: parent
        width: 16
        height: 16
        readonly property color ink: button.kind === "flame" ? "#ff5a1f" : "#ff3b30"     // flame orange-red; X red
        readonly property color glow: "#ffd23f"                                             // the flame's yellow heart
        onInkChanged: requestPaint()
        onPaint: {
            const c = getContext("2d")
            c.reset()
            if (button.kind === "x") {
                c.strokeStyle = ink
                c.lineWidth = 2.2
                c.lineCap = "round"
                c.beginPath()
                c.moveTo(3.5, 3.5); c.lineTo(12.5, 12.5)
                c.moveTo(12.5, 3.5); c.lineTo(3.5, 12.5)
                c.stroke()
                return
            }
            // A flame: an outer tongue in the danger colour, a smaller inner one in the warning colour.
            c.fillStyle = ink
            c.beginPath()
            c.moveTo(8.5, 0.5)
            c.bezierCurveTo(10.5, 4, 14, 6, 13.6, 10.4)
            c.bezierCurveTo(13.3, 13.6, 10.8, 15.6, 8, 15.6)
            c.bezierCurveTo(5, 15.6, 2.4, 13.4, 2.4, 10.4)
            c.bezierCurveTo(2.4, 8, 4, 6.8, 4.8, 5)
            c.bezierCurveTo(5.4, 6.4, 6.2, 7.2, 6.8, 7.6)
            c.bezierCurveTo(7, 5, 7, 3, 8.5, 0.5)
            c.closePath()
            c.fill()
            c.fillStyle = glow
            c.beginPath()
            c.moveTo(8.2, 7.4)
            c.bezierCurveTo(9.4, 9.2, 10.8, 10.4, 10.6, 12.2)
            c.bezierCurveTo(10.4, 13.6, 9.3, 14.4, 8, 14.4)
            c.bezierCurveTo(6.6, 14.4, 5.5, 13.4, 5.5, 12.1)
            c.bezierCurveTo(5.5, 10.8, 6.6, 10.2, 7.1, 9.3)
            c.bezierCurveTo(7.6, 8.8, 7.9, 8.2, 8.2, 7.4)
            c.closePath()
            c.fill()
        }
    }
    MouseArea {
        id: area
        objectName: "deleteArea " + button.kind
        anchors.fill: parent
        hoverEnabled: true
        cursorShape: Qt.PointingHandCursor
        onClicked: button.clicked()
    }
    HoverTip { theme: button.theme; area: area; text: button.tip; delay: 300 }
}
