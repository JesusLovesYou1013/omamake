import QtQuick
import QtQuick3D

// A CNC thread's graphic (owner, 2026-12-10, after Fusion's cosmetic thread): see-through bands over the drilled or
// turned face, a lit flank and a shadowed one each pitch, following the helix (Document::fillThreadMarks). It only
// lightens and darkens, so the wall's own colour shows through.
CustomMaterial {
    property real lightness: 0.35    // the lit flank's most, white over the face
    property real darkness: 0.55     // the shadowed flank's most, black over the face
    shadingMode: CustomMaterial.Unshaded
    cullMode: Material.NoCulling
    sourceBlend: CustomMaterial.One
    destinationBlend: CustomMaterial.OneMinusSrcAlpha
    depthDrawMode: Material.NeverDepthDraw
    vertexShader: "shaders/threadskin.vert"
    fragmentShader: "shaders/threadskin.frag"
}
