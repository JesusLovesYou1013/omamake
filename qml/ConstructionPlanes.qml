import QtQuick
import QtQuick3D

// Construction planes (owner, 2026-11-19), drawn in model space as the origin planes are (OriginShapes): a
// see-through square in the planes' colour with an outline, lit when hovered or selected (Selection gives them the
// names "p<id>" in OriginShapes' hovered / selected). `planes`: Document::constructionPlanes(). `preview`: the plane
// tool's frame (Document::planeFrame) while it is open, drawn in the accent colour.
Node {
    id: shapes

    required property var theme
    property var planes: []
    property var preview: null
    property real lineRadius: 1
    property string hovered: ""
    property var selected: []
    property var tweens: []          // the Timeline part way across a plane step (Main.qml rewind.tweenPlane): frames + opacity

    // The turn that takes the Node's own X, Y, Z to x, y, z (unit, square to each other, x × y = z): the
    // quaternion of the matrix whose columns they are.
    function turnTo(x, y, z) {
        const tr = x.x + y.y + z.z
        if (tr > 0) {
            const s = Math.sqrt(tr + 1) * 2
            return Qt.quaternion(s / 4, (y.z - z.y) / s, (z.x - x.z) / s, (x.y - y.x) / s)
        }
        if (x.x > y.y && x.x > z.z) {
            const s = Math.sqrt(1 + x.x - y.y - z.z) * 2
            return Qt.quaternion((y.z - z.y) / s, s / 4, (y.x + x.y) / s, (z.x + x.z) / s)
        }
        if (y.y > z.z) {
            const s = Math.sqrt(1 + y.y - x.x - z.z) * 2
            return Qt.quaternion((z.x - x.z) / s, (y.x + x.y) / s, s / 4, (z.y + y.z) / s)
        }
        const s = Math.sqrt(1 + z.z - x.x - y.y) * 2
        return Qt.quaternion((x.y - y.x) / s, (z.x + x.z) / s, (z.y + y.z) / s, s / 4)
    }

    component Edge: Model {
        property bool alongX: true
        property real length: 100
        property real radius: 1
        property color color: "white"
        source: "#Cylinder"              // 100 long along its own Y, radius 50
        eulerRotation: alongX ? Qt.vector3d(0, 0, 90) : Qt.vector3d(0, 0, 0)
        scale: Qt.vector3d(radius / 50, length / 100, radius / 50)
        castsShadows: false
        receivesShadows: false
        materials: PrincipledMaterial {
            lighting: PrincipledMaterial.NoLighting
            baseColor: color
        }
    }

    // One plane: a Node turned so its own X, Y, Z are the plane's xAxis, yAxis and normal.
    component Square: Node {
        id: sq
        property var frame: null
        property color edge: shapes.theme.warning
        property real fill: 0.16
        property real thick: 0.6
        readonly property real half: frame ? frame.half : 1
        visible: !!frame
        position: frame ? frame.origin : Qt.vector3d(0, 0, 0)
        rotation: frame ? shapes.turnTo(frame.xAxis, frame.yAxis, frame.normal) : Qt.quaternion(1, 0, 0, 0)
        Model {
            source: "#Rectangle"         // 100 × 100 in its own XY plane
            scale: Qt.vector3d(sq.half / 50, sq.half / 50, 1)
            castsShadows: false
            receivesShadows: false
            materials: PrincipledMaterial {
                lighting: PrincipledMaterial.NoLighting
                cullMode: Material.NoCulling
                baseColor: Qt.rgba(sq.edge.r, sq.edge.g, sq.edge.b, sq.fill)
                alphaMode: PrincipledMaterial.Blend
            }
        }
        Edge { alongX: true; position: Qt.vector3d(0, -sq.half, 0); length: sq.half * 2; radius: shapes.lineRadius * sq.thick; color: sq.edge }
        Edge { alongX: true; position: Qt.vector3d(0, sq.half, 0); length: sq.half * 2; radius: shapes.lineRadius * sq.thick; color: sq.edge }
        Edge { alongX: false; position: Qt.vector3d(-sq.half, 0, 0); length: sq.half * 2; radius: shapes.lineRadius * sq.thick; color: sq.edge }
        Edge { alongX: false; position: Qt.vector3d(sq.half, 0, 0); length: sq.half * 2; radius: shapes.lineRadius * sq.thick; color: sq.edge }
    }

    Repeater3D {
        model: shapes.planes
        Square {
            required property var modelData
            readonly property bool lit: shapes.hovered === modelData.key || shapes.selected.includes(modelData.key)
            objectName: "cplane " + modelData.name
            frame: modelData
            edge: shapes.selected.includes(modelData.key) ? shapes.theme.selection
                : shapes.hovered === modelData.key ? shapes.theme.hover
                : modelData.outside ? shapes.theme.textMuted : shapes.theme.warning
            // Outside the active component (owner, 2026-11-19, as Fusion): grey and see-through.
            opacity: modelData.outside && !lit ? 0.25 : 1
            fill: lit ? 0.3 : 0.16
            thick: lit ? 0.9 : 0.6
        }
    }
    Repeater3D {
        model: shapes.tweens
        Square {
            required property var modelData
            objectName: "cplaneTween"
            frame: modelData
            opacity: modelData.opacity
        }
    }
    Square {
        objectName: "cplanePreview"
        frame: shapes.preview && shapes.preview.ok ? shapes.preview : null
        edge: shapes.theme.accent
        fill: 0.22
        thick: 1.0
    }
}
