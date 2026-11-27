import QtQuick

// The active component's mark (owner, 2026-11-19): an eight-point star, "a nice large asterisk", in the theme's
// accent. Beside its row in the Browser and in the view's pill.
Canvas {
    id: star
    property real size: 18
    property color color: "steelblue"
    width: size
    height: size
    onColorChanged: requestPaint()
    onSizeChanged: requestPaint()
    onPaint: {
        const ctx = getContext("2d")
        ctx.reset()
        const c = size / 2, outer = size / 2 - 0.5, inner = outer * 0.48, points = 8
        ctx.beginPath()
        for (let i = 0; i < points * 2; ++i) {
            const r = i % 2 ? inner : outer
            const a = -Math.PI / 2 + i * Math.PI / points
            const x = c + r * Math.cos(a), y = c + r * Math.sin(a)
            if (i === 0)
                ctx.moveTo(x, y)
            else
                ctx.lineTo(x, y)
        }
        ctx.closePath()
        ctx.fillStyle = star.color
        ctx.fill()
    }
}
