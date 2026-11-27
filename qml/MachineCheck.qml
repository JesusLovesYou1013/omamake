// The first-start machine check's graphics test (machinecheck.cpp, owner 2026-11-25): about two seconds of drawing
// with the full look (MSAA, a spotlight's shadow, metal) on a field of rounded shapes, about as many corners as a
// threaded model, turning slowly. Only its GPU time a frame is used; nothing here is kept.
import QtQuick
import QtQuick3D

Rectangle {
    color: "#16181d"

    View3D {
        anchors.fill: parent
        environment: SceneEnvironment {
            backgroundMode: SceneEnvironment.Color
            clearColor: "#16181d"
            antialiasingMode: SceneEnvironment.MSAA
            antialiasingQuality: SceneEnvironment.High
        }
        PerspectiveCamera { position: Qt.vector3d(0, 900, 1500); eulerRotation.x: -30; clipFar: 10000 }
        SpotLight {
            position: Qt.vector3d(-900, 1400, 900)
            eulerRotation: Qt.vector3d(-50, -40, 0)
            coneAngle: 100
            innerConeAngle: 75
            brightness: 1.45
            castsShadow: true
            shadowFactor: 35
            shadowMapQuality: Light.ShadowMapQualityHigh
            shadowMapFar: 8000
        }
        DirectionalLight { eulerRotation: Qt.vector3d(-25, 150, 0); brightness: 0.4 }
        Node {
            id: field
            NumberAnimation on eulerRotation.y { from: 0; to: 360; duration: 20000; loops: Animation.Infinite }
            Model {
                source: "#Rectangle"
                scale: Qt.vector3d(20, 20, 1)
                eulerRotation.x: -90
                receivesShadows: true
                materials: PrincipledMaterial { baseColor: "#8d96a8"; metalness: 0.85; roughness: 0.34 }
            }
            Repeater3D {
                model: 64     // 8 x 8 spheres, drawn twice (view and shadow)
                Model {
                    source: "#Sphere"
                    x: (index % 8 - 3.5) * 220
                    z: (Math.floor(index / 8) - 3.5) * 220
                    y: 60
                    scale: Qt.vector3d(0.9, 0.9, 0.9)
                    castsShadows: true
                    receivesShadows: true
                    materials: PrincipledMaterial { baseColor: "#9aa6bb"; metalness: 0.85; roughness: 0.34 }
                }
            }
        }
    }
    Text {
        anchors.horizontalCenter: parent.horizontalCenter
        anchors.bottom: parent.bottom
        anchors.bottomMargin: 24
        text: "Getting OmaMake ready for this computer…"
        color: "#e6e9ef"
        font.pixelSize: 18
    }
}
