import QtQuick
import QtQuick.Window
import QtQuick3D
import QtCore
import QtQuick3D.Helpers
import QtQuick.Dialogs
import QtQuick.Shapes
import QtQuick.Effects
import OmaMake
import "Units.js" as Units
import "ShapeTools.js" as Shapes
import "Families.js" as Families
import "SketchKeys.js" as SketchKeys
import "DefaultKeys.js" as DefaultKeys
import "Threads.js" as Threads

// OmaMake's window: nothing but the 3D space, edge to edge. Every command lives
// behind the command search (S, or Ctrl+Space anywhere; GB-087). Anything added later floats over the viewport and hides away.
Window {
    id: root
    width: 1400
    height: 900
    visible: true
    title: "OmaMake"
    color: "transparent"

    // Everything the window shows, in one layer (owner, 2026-11-26): the frozen Save / Export popup (fileJobCover,
    // after it) shows it blurred and still, and leaves it undrawn meanwhile. Only the popup is outside it.
    Item {
        id: appLayer
        anchors.fill: parent
        Theme {
            id: theme
            locked: saveDialog.visible || loadDialog.visible || filePicker.visible
        }

        // Remembered between launches.
        Settings {
            location: StandardPaths.writableLocation(StandardPaths.ConfigLocation) + "/omamake/omamake.conf"
            category: "look"
            property alias light: theme.light
            property alias followSystem: theme.followSystem
            property alias lightFollowsView: root.lightFollowsView
            property alias browserShown: browserTree.shown
            property alias timelineShown: historyTimeline.shown
            property alias searchTimesOpened: search.timesOpened
            property alias planeStyle: root.planeStyle
            property alias planeStyleOverrides: root.planeStyleOverrides
        }

        Settings {
            location: StandardPaths.writableLocation(StandardPaths.ConfigLocation) + "/omamake/omamake.conf"
            category: "tools"
            property alias uses: root.toolUses
            property alias defaults: root.toolDefaults
        }

        Settings {
            location: StandardPaths.writableLocation(StandardPaths.ConfigLocation) + "/omamake/omamake.conf"
            category: "keys"
            property alias bindings: root.keyBindings
        }

        Settings {
            location: StandardPaths.writableLocation(StandardPaths.ConfigLocation) + "/omamake/omamake.conf"
            category: "thread"
            property alias fits: threadTool.fitMemory       // the class of fit last picked, per kind
        }

        View3D {
            id: view
            anchors.fill: parent
            camera: root.sketchOrtho ? orthoCamera : camera

            environment: SceneEnvironment {
                backgroundMode: SceneEnvironment.Color
                clearColor: Qt.rgba(theme.windowBg.r, theme.windowBg.g, theme.windowBg.b, root.spaceOpacity)
                antialiasingMode: navigation.simpleLook || root.testOff("noaa") ? SceneEnvironment.NoAA : SceneEnvironment.MSAA
                antialiasingQuality: SceneEnvironment.High
                // Soft studio light from all around (sky above, ground below): gives every
                // face a gentle glow and sheen. Only light comes from it; the background stays ours.
                lightProbe: navigation.simpleLook || root.testOff("noprobe") ? null : studio
                probeExposure: 1.1   // bright: metal shows the studio sky, its reflections are most of its look

            }

            // Camera rig: pivot (what we look at) → yaw → pitch → roll (Export DXF only) → camera at a distance.
            Node {
                id: pivot
                Node {
                    id: yawNode
                    eulerRotation.y: navigation.yaw

                    Node {
                        id: pitchNode
                        eulerRotation.x: navigation.pitch
                        Node {
                        id: rollNode
                        eulerRotation.z: -navigation.roll   // the camera turns the other way to the picture
                        PerspectiveCamera {
                            id: camera
                            z: navigation.distance
                            fieldOfView: navigation.fov
                            // Near the part when zoomed right in, or the camera cuts away what it's looking at.
                            clipNear: Math.min(1, navigation.distance / 10)
                            clipFar: 200000
                        }
                        // The same view without perspective, as big as the perspective one is at
                        // the pivot (so swapping between them doesn't jump): see sketchOrtho.
                        OrthographicCamera {
                            id: orthoCamera
                            z: navigation.distance
                            clipNear: Math.min(1, navigation.distance / 10)
                            clipFar: 200000
                            horizontalMagnification: view.height / (2 * navigation.distance * Math.tan(navigation.fov * Math.PI / 360))
                            verticalMagnification: horizontalMagnification
                        }
                        }
                    }
                }
            }

            // Lights: a lamp near the model, set at a distance from the model's own size (not the
            // camera's), so light falls off naturally across each face: strong on the edge nearest
            // the lamp, fading toward the far edge (inverse-square, softened). The rig sits on the
            // model's centre and turns with the view (lightFollowsView) or stays put in the room.
            Node {
                id: lightRig
                readonly property var bounds: navigation.sceneBounds()
                position: bounds.center
                eulerRotation.y: root.lightFollowsView ? navigation.yaw : 35   // 35 = the home view's angle

                // A spotlight aimed at the model's centre (owner, 2026-11-25: "low resources and fast", highlights and
                // shadows kept): a point lamp's shadow drew every triangle six times a frame (a cube around it), half
                // the graphics time with a threaded model up (8.6 ms a frame, 4.5 without it); a spotlight's is drawn
                // once. Same place, brightness and falloff; its cone takes in the whole model (the model is about 27
                // degrees either side of the beam's middle from here) at full strength, fading only past that.
                SpotLight {
                    id: keyLight
                    readonly property real reach: lightRig.bounds.radius * 2.2   // lamp ↔ model centre
                    // Up, and to the left of the viewer (at the home view when fixed).
                    position: Qt.vector3d(-0.62, 0.62, 0.48).normalized().times(reach)
                    rotation: Quaternion.lookAt(position, Qt.vector3d(0, 0, 0), Qt.vector3d(0, 0, -1), Qt.vector3d(0, 1, 0))
                    coneAngle: 100            // edge to edge
                    innerConeAngle: 75
                    brightness: theme.light ? 1.35 : 1.45
                    // Strength = 1 / (0.4 + 0.6·(d/reach)²): full at the model's centre, about
                    // 1.6× on the nearest corner, about 0.8× on the far side. (Qt scales
                    // quadraticFade by 0.0001.)
                    constantFade: 0.4
                    linearFade: 0
                    quadraticFade: 0.6 * 10000 / (reach * reach)
                    castsShadow: !navigation.simpleLook && !root.testOff("noshadow")
                    shadowFactor: 35
                    shadowMapQuality: Light.ShadowMapQualityHigh
                    shadowMapFar: reach * 4
                    visible: !root.testOff("pointlamp")
                }
                // Test only (OMAMAKE_FRAME_TEST "pointlamp", A/B runs): the point lamp as it was before the spotlight, with
                // its gloss (modelRough 0.28). Off and costing nothing otherwise.
                PointLight {
                    visible: root.testOff("pointlamp") && root.cycleOff !== "everything"
                    position: keyLight.position
                    brightness: keyLight.brightness
                    constantFade: 0.4
                    linearFade: 0
                    quadraticFade: keyLight.quadraticFade
                    castsShadow: !navigation.simpleLook && !root.testOff("noshadow")
                    shadowFactor: 35
                    shadowMapQuality: Light.ShadowMapQualityHigh
                    shadowMapFar: keyLight.reach * 4
                }
                // Rim light from behind on the right: lifts the dark side's edges off the background.
                DirectionalLight {
                    eulerRotation: Qt.vector3d(-25, 150, 0)
                    brightness: 0.35
                }
                // A little fill from the right, so the shadow side keeps its colour.
                DirectionalLight {
                    eulerRotation: Qt.vector3d(-10, 35, 0)
                    brightness: 0.12
                }
            }

            FloorGrid {
                visible: navigation.gridVisible && !sketch.active && !root.testOff("nogrid")
                theme: theme
                fadeDistance: Math.max(3000, navigation.distance * 4)
            }

            // Extrude's cut region over its profile's plane (Document::extrudeRegion, BodyMaterial).
            Texture {
                id: cutMaskTexture
                textureData: RegionMask { id: cutMask }
                minFilter: Texture.Linear
                magFilter: Texture.Linear
                mipFilter: Texture.None
                generateMipmaps: false
                tilingModeHorizontal: Texture.ClampToEdge
                tilingModeVertical: Texture.ClampToEdge
            }
            Texture {
                id: studio
                textureData: ProceduralSkyTextureData {
                    textureQuality: ProceduralSkyTextureData.SkyTextureQualityHigh
                    skyTopColor: "#dfe7f2"
                    skyHorizonColor: "#9ca8ba"
                    skyEnergy: 1.0
                    groundHorizonColor: "#6b7380"
                    groundBottomColor: "#2a2f37"
                    groundEnergy: 1.0
                    sunEnergy: 0
                }
            }

            // The model, in engine coordinates (mm, Z up) turned to Quick 3D's Y up.
            Node {
                id: modelSpace
                eulerRotation.x: -90

                // The body, hidden by its eye in the Browser (the fade is the view's crossfade).
                Node {
                    visible: root.bodyVisible && !rewind.showing && !rewind.framesShowing && !previewOnScreen

                    Model {
                        objectName: "bodyFaces"
                        geometry: MeshGeometry { id: faces }
                        visible: !root.testOff("nomodel")
                        // The body's look; while Extrude shows a cut, a hole where the cut's volume is (GB-084
                        // correction), filled by the faded copy below. Everywhere else exactly as always.
                        materials: BodyMaterial {
                            roleOf: 0
                            tint: theme.model
                            curveTint: doc.debugCurves ? 1 : 0        // TrueCurve test switch (OMAMAKE_DEBUG_CURVES)
                            metal: navigation.simpleLook ? 0.08 : 0.85   // Simple Look has no sky to reflect
                            rough: root.modelRough
                            region: extrudeTool.region
                            regionMask: TextureInput { texture: cutMaskTexture }
                        }
                        castsShadows: true
                        receivesShadows: true
                    }
                    // Inside the cut's region, the bodies as the cut will leave them (GB-084 second correction, owner:
                    // "the new solid surface that will be created" when Done is hit): the pocket's walls and floor,
                    // solid, in the body's own look; made on a worker (Document::fillExtrudeCutResult), and the region
                    // only switched on once the drawing for it is in, so the body never flashes.
                    Model {
                        objectName: "bodyCutResult"
                        geometry: MeshGeometry { id: cutResultFaces }
                        visible: !!(extrudeTool.region && extrudeTool.region.on)
                        castsShadows: true
                        receivesShadows: true
                        materials: BodyMaterial {
                            roleOf: 1
                            tint: theme.model
                            metal: navigation.simpleLook ? 0.08 : 0.85
                            rough: root.modelRough
                            region: extrudeTool.region
                            regionMask: TextureInput { texture: cutMaskTexture }
                        }
                    }
                    Model {
                        objectName: "bodyCutResultEdges"
                        geometry: MeshGeometry { id: cutResultEdges; lines: true }
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        visible: !!(extrudeTool.region && extrudeTool.region.on)
                        depthBias: -40
                        materials: RegionLineMaterial {
                            roleOf: 1
                            tint: theme.modelEdge
                            region: extrudeTool.region
                            regionMask: TextureInput { texture: cutMaskTexture }
                        }
                    }
                    // CNC threads' graphic (owner, 2026-12-10, as Fusion's cosmetic thread): see-through light and shade
                    // bands at the thread's pitch on the drilled or turned face (Document::fillThreadMarks).
                    Model {
                        objectName: "threadMarks"
                        geometry: MeshGeometry { id: threadMarks }
                        castsShadows: false
                        receivesShadows: false
                        pickable: false
                        depthBias: -40
                        materials: ThreadSkinMaterial {}
                    }
                    Model {
                        geometry: MeshGeometry { id: edges; lines: true }
                        visible: !root.testOff("noedges")
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        depthBias: -40
                        // As PrincipledMaterial NoLighting drew them, with none inside Extrude's cut region (GB-084).
                        materials: RegionLineMaterial {
                            roleOf: 0
                            tint: theme.modelEdge
                            region: extrudeTool.region
                            regionMask: TextureInput { texture: cutMaskTexture }
                        }
                    }
                    // The shown bodies outside the active component (owner, 2026-11-19, as Fusion): faded, still there
                    // to look at, to sketch on and to project; tools that change bodies leave them alone.
                    Model {
                        objectName: "outsideFaces"
                        geometry: MeshGeometry { id: outsideFaces }
                        castsShadows: false
                        receivesShadows: false
                        materials: PrincipledMaterial {
                            baseColor: theme.model
                            metalness: 0
                            roughness: 0.6
                            opacity: 0.25            // owner: about 75 % see-through, as Fusion
                            alphaMode: PrincipledMaterial.Blend
                            depthDrawMode: Material.NeverDepthDraw
                        }
                    }
                    Model {
                        objectName: "outsideEdges"
                        geometry: MeshGeometry { id: outsideEdges; lines: true }
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        depthBias: -40
                        materials: PrincipledMaterial {
                            lighting: PrincipledMaterial.NoLighting
                            baseColor: theme.modelEdge
                            opacity: 0.25
                            alphaMode: PrincipledMaterial.Blend
                        }
                    }
                }

                // Chamfer's preview: the model as the chamfer would leave it, in place of the model (ChamferTool).
                Node {
                    visible: root.bodyVisible && !rewind.showing && !rewind.framesShowing && previewOnScreen
                    Model {
                        objectName: "chamferPreview"
                        visible: root.previewShownSet < 0       // else the pieces below hold it
                        geometry: MeshGeometry { id: chamferFaces }
                        materials: PrincipledMaterial {
                            baseColor: theme.model
                            metalness: navigation.simpleLook ? 0.08 : 0.85
                            roughness: root.modelRough
                        }
                        castsShadows: true
                        receivesShadows: true
                    }
                    Model {
                        visible: !root.testOff("noedges")   // test only (FrameMeter.test)
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        geometry: MeshGeometry { id: chamferEdges; lines: true }
                        depthBias: -40
                        materials: PrincipledMaterial {
                            lighting: PrincipledMaterial.NoLighting
                            baseColor: theme.modelEdge
                        }
                    }
                }

                // The Thread tool's CNC graphic while it's open (ThreadTool.skinNow): over the preview once it's up,
                // over the model as it is until then.
                Model {
                    objectName: "threadPreviewSkin"
                    visible: threadTool.open && threadTool.cnc && root.bodyVisible && !rewind.showing && !rewind.framesShowing
                    geometry: MeshGeometry { id: threadPreviewSkin }
                    castsShadows: false
                    receivesShadows: false
                    pickable: false
                    depthBias: -40
                    materials: ThreadSkinMaterial {}
                }

                // A big preview in pieces (Document::setPreviewPieces): two sets, one shown (beside the preview's own Node,
                // which is hidden until the preview is announced: a hidden model is never taken in). The set coming is made
                // visible a piece a frame, too small to see, so the graphics card takes in one piece each frame
                // (owner, 2026-11-25: 25 MB at once held one frame 110-130 ms); then it's shown and the other hidden.
                Repeater3D {
                    id: previewPieceModels
                    model: 2 * root.previewPieceCount
                    Model {
                        required property int index
                        readonly property int pieceSet: Math.floor(index / root.previewPieceCount)
                        readonly property int piece: index % root.previewPieceCount
                        readonly property bool shownHere: root.previewDrawn && pieceSet === root.previewShownSet && piece < root.previewShownPieces
                        readonly property bool takingIn: pieceSet === root.previewTakingSet && piece < root.previewTakenPieces
                        visible: shownHere || takingIn
                        scale: shownHere ? Qt.vector3d(1, 1, 1) : Qt.vector3d(1e-6, 1e-6, 1e-6)
                        geometry: MeshGeometry {}
                        materials: PrincipledMaterial {
                            baseColor: theme.model
                            metalness: navigation.simpleLook ? 0.08 : 0.85
                            roughness: root.modelRough
                        }
                        castsShadows: true        // the same from the start: showing them changes only their size
                        receivesShadows: true
                    }
                    onObjectAdded: (index, object) => { if (index === count - 1) root.handPreviewPieces() }
                }

                // The Timeline's rewind across an Extrude, Chamfer or Fillet (GB-057, GB-058): the model with the step
                // grown, as real solids, to where the marker is (Document::rewindFramesShow's frame), in place of the model.
                Node {
                    id: rewindFrameNode
                    visible: rewind.framesShowing     // its own bodies' eyes are in the frame (a first body isn't there yet)
                    Model {
                        objectName: "rewindFrameModel"
                        geometry: MeshGeometry { id: rewindFrameFaces }
                        materials: PrincipledMaterial {
                            baseColor: theme.model
                            metalness: navigation.simpleLook ? 0.08 : 0.85
                            roughness: root.modelRough
                        }
                        castsShadows: true
                        receivesShadows: true
                    }
                    Model {
                        geometry: MeshGeometry { id: rewindFrameEdges; lines: true }
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        depthBias: -40
                        materials: PrincipledMaterial {
                            lighting: PrincipledMaterial.NoLighting
                            baseColor: theme.modelEdge
                        }
                    }
                }

                // The Timeline's rewind (owner, 2026-11-07): while the marker is part way across an extrude,
                // the design before it (the body's own geometry, which is the design now) and after it
                // (rewind's afterFaces), each cut where the rewind has got to (RewindMaterial).
                Node {
                    visible: rewind.showing
                    Model {
                        geometry: faces
                        materials: RewindMaterial {
                            keepInside: 0
                            origin: rewind.origin; axis: rewind.axis; low: rewind.low; high: rewind.high; glowWidth: rewind.glowWidth
                            xDir: rewind.xDir; yDir: rewind.yDir; box: rewind.box
                            tint: theme.model; glow: theme.accent
                            metal: navigation.simpleLook ? 0.08 : 0.85
                            rough: root.modelRough
                        }
                    }
                    Model {
                        geometry: edges
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        depthBias: -40
                        materials: RewindMaterial {
                            lines: true; keepInside: 0
                            origin: rewind.origin; axis: rewind.axis; low: rewind.low; high: rewind.high; glowWidth: rewind.glowWidth
                            xDir: rewind.xDir; yDir: rewind.yDir; box: rewind.box
                            ink: theme.modelEdge; glow: theme.accent
                        }
                    }
                    Model {
                        geometry: MeshGeometry { id: afterFaces }
                        materials: RewindMaterial {
                            keepInside: 1
                            origin: rewind.origin; axis: rewind.axis; low: rewind.low; high: rewind.high; glowWidth: rewind.glowWidth
                            xDir: rewind.xDir; yDir: rewind.yDir; box: rewind.box
                            tint: theme.model; glow: theme.accent
                            metal: navigation.simpleLook ? 0.08 : 0.85
                            rough: root.modelRough
                        }
                    }
                    Model {
                        geometry: MeshGeometry { id: afterEdges; lines: true }
                        castsShadows: root.testOff("oldlineshadow")   // lines cast no shadow (2026-11-25); the switch: as before, A/B
                        depthBias: -40
                        materials: RewindMaterial {
                            lines: true; keepInside: 1
                            origin: rewind.origin; axis: rewind.axis; low: rewind.low; high: rewind.high; glowWidth: rewind.glowWidth
                            xDir: rewind.xDir; yDir: rewind.yDir; box: rewind.box
                            ink: theme.modelEdge; glow: theme.accent
                        }
                    }
                }

                // Selected parts, then the hovered part on top (Selection.qml fills these): the body's,
                // and lines and points in sketches, so outside the body's node.
                Model {
                    objectName: "selectedParts"
                    geometry: MeshGeometry { id: selectedParts }
                    depthBias: -60
                    // Faded with the body inside a cut's volume (GB-084 correction), as always elsewhere.
                    materials: BodyMaterial {
                        roleOf: 2
                        tint: theme.selection
                        metal: 0.05
                        rough: 0.45
                        region: extrudeTool.region
                        regionMask: TextureInput { texture: cutMaskTexture }
                    }
                }
                // GB-102: what a step with a red or yellow mark made, tinted that colour (owner, 2026-11-19), and the
                // marked step the mouse rests on in the Timeline, in the selection colour.
                Model {
                    objectName: "issueRedParts"
                    geometry: MeshGeometry { id: issueRedParts }
                    depthBias: -55
                    materials: BodyMaterial {
                        roleOf: 2
                        tint: theme.danger
                        metal: 0.05
                        rough: 0.45
                        region: extrudeTool.region
                        regionMask: TextureInput { texture: cutMaskTexture }
                    }
                }
                Model {
                    objectName: "issueYellowParts"
                    geometry: MeshGeometry { id: issueYellowParts }
                    depthBias: -55
                    materials: BodyMaterial {
                        roleOf: 2
                        tint: theme.warning
                        metal: 0.05
                        rough: 0.45
                        region: extrudeTool.region
                        regionMask: TextureInput { texture: cutMaskTexture }
                    }
                }
                Model {
                    objectName: "issueHoverParts"
                    geometry: MeshGeometry { id: issueHoverParts }
                    depthBias: -70
                    materials: BodyMaterial {
                        roleOf: 2
                        tint: theme.selection
                        metal: 0.05
                        rough: 0.45
                        region: extrudeTool.region
                        regionMask: TextureInput { texture: cutMaskTexture }
                    }
                }
                Model {
                    geometry: MeshGeometry { id: hoverParts }
                    depthBias: -80
                    // Faded with the body inside a cut's volume (GB-084 correction), as always elsewhere.
                    materials: BodyMaterial {
                        roleOf: 2
                        tint: theme.hover
                        metal: 0.05
                        rough: 0.45
                        region: extrudeTool.region
                        regionMask: TextureInput { texture: cutMaskTexture }
                    }
                }
                // What Project has picked so far (Selection.drawProject): faces shaded translucent purple,
                // edges and corners as thick lines drawn in front (owner, 2026-11-02).
                Model {
                    objectName: "projectFaces"
                    geometry: MeshGeometry { id: projectFaceParts }
                    depthBias: -50
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: Qt.rgba(0.62, 0.30, 0.95, 0.42)
                        alphaMode: PrincipledMaterial.Blend
                        cullMode: Material.NoCulling
                        depthDrawMode: Material.NeverDepthDraw
                    }
                }
                Model {
                    objectName: "projectEdges"
                    geometry: MeshGeometry { id: projectEdgeParts }
                    depthBias: -400
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.selection
                    }
                }
                OriginShapes {
                    id: originShapes
                    theme: theme
                    opacity: doc.activeComponent === 0 ? 1 : 0.25   // the design's: outside a component made active (as Fusion)
                    // Export DXF: only the origin's axes lying in the sketch's plane, the ones it can measure from (owner)
                    shown: dxfTool.axesShown || root.originVisible
                    styles: root.planeStyles
                    size: 150         // fixed, half-width in mm (owner, 2026-11-08: it followed the model and resized while scrubbing)
                    lineRadius: navigation.distance * 0.0011
                }
                // Construction planes (owner, 2026-11-19), and the plane tool's preview.
                ConstructionPlanes {
                    theme: theme
                    planes: root.cplanes
                    preview: planeTool.open ? planeTool.frame : null
                    lineRadius: navigation.distance * 0.0011
                    hovered: originShapes.hovered
                    selected: originShapes.selected
                    tweens: rewind.planeTweens
                }
                SketchGrid {
                    theme: theme
                    plane: sketch.plane
                    fadeDistance: Math.max(3000, navigation.distance * 4)
                }
                // A profile under the mouse and picked ones (Selection), over the shading, under the lines.
                Model {
                    objectName: "profileHover"
                    geometry: MeshGeometry { id: profileHoverParts }
                    depthBias: -25
                    castsShadows: false
                    receivesShadows: false
                    materials: ProfileMaterial { tint: Qt.rgba(theme.hover.r, theme.hover.g, theme.hover.b, 0.30) }
                }
                Model {
                    objectName: "profileSelected"
                    geometry: MeshGeometry { id: profileSelectedParts }
                    // Not while Extrude shows a cut's result: the red preview's top is the profile, and the pocket
                    // under it must show (GB-084 second correction).
                    visible: !(extrudeTool.region && extrudeTool.region.on)
                    depthBias: -25
                    castsShadows: false
                    receivesShadows: false
                    materials: ProfileMaterial { tint: Qt.rgba(theme.selection.r, theme.selection.g, theme.selection.b, 0.40) }
                }
                // Extrude's preview per side: a faint fill and an outline (blue adds, red cuts; a cut that reaches a body
                // a stronger red), one shape each (GB-084). Drawn last of the see-through things, whatever the camera:
                // over the faded body when cutting, never sometimes under it (the sort is by distance, depthBias moves it).
                Model {
                    objectName: "extrudePreviewA"
                    geometry: MeshGeometry { id: extrudePreviewA }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: extrudeTool.fillOf(0) }
                }
                Model {
                    objectName: "extrudeWireA"
                    geometry: MeshGeometry { id: extrudeWireA; lines: true }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: extrudeTool.lineOf(0) }
                }
                Model {
                    objectName: "extrudePreviewB"
                    geometry: MeshGeometry { id: extrudePreviewB }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: extrudeTool.fillOf(1) }
                }
                Model {
                    objectName: "extrudeWireB"
                    geometry: MeshGeometry { id: extrudeWireB; lines: true }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: extrudeTool.lineOf(1) }
                }
                // Revolve's preview (GB-098): one shape, Extrude's colours (blue adds, red cuts).
                Model {
                    objectName: "revolvePreview"
                    geometry: MeshGeometry { id: revolvePreview }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: revolveTool.fillOf() }
                }
                Model {
                    objectName: "revolveWire"
                    geometry: MeshGeometry { id: revolveWire; lines: true }
                    depthBias: -1e6
                    castsShadows: false
                    receivesShadows: false
                    materials: XrayMaterial { tint: revolveTool.lineOf() }
                }
                // Closed profiles, lightly shaded (Main.drawProfiles), under the lines.
                Model {
                    objectName: "profileShading"
                    geometry: MeshGeometry { id: sketchProfiles }
                    visible: !root.testOff("noprofiles")
                    depthBias: -20
                    castsShadows: false
                    receivesShadows: false
                    materials: ProfileMaterial { tint: theme.sketchProfile }
                }
                // Sketches outside the active component (owner, 2026-11-19, as Fusion): grey, see-through.
                Model {
                    objectName: "outsideProfiles"
                    geometry: MeshGeometry { id: outsideProfiles }
                    depthBias: -20
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        cullMode: Material.NoCulling
                        baseColor: theme.textMuted
                        opacity: 0.08
                        alphaMode: PrincipledMaterial.Blend
                        depthDrawMode: Material.NeverDepthDraw
                    }
                }
                Repeater3D {
                    id: outsideSketchLines
                    model: 6                 // free, full, construction, construction full, projected, projected dashed
                    onCountChanged: if (count === 6) root.drawSketches()
                    Model {
                        objectName: "outsideSketch " + index
                        geometry: MeshGeometry {}
                        depthBias: -40
                        castsShadows: false
                        receivesShadows: false
                        materials: PrincipledMaterial {
                            lighting: PrincipledMaterial.NoLighting
                            baseColor: theme.textMuted
                            opacity: 0.3
                            alphaMode: PrincipledMaterial.Blend
                        }
                    }
                }
                // What's drawn in sketches (Main.drawSketches), and a tool's preview.
                Model {
                    geometry: MeshGeometry { id: sketchDrawn }
                    visible: !root.testOff("nosketch")
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchFree
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchFull }
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchFull
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchConstruction }
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchConstruction
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchProjected }
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchProjected
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchProjectedDashed }
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchProjected
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchConstructionFull }
                    depthBias: -40
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.sketchConstructionFull
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchSelectedParts }
                    depthBias: -60
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.selection
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchHoverParts }
                    depthBias: -80
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: theme.hover
                    }
                }
                Model {
                    geometry: MeshGeometry { id: sketchPreview }
                    depthBias: -50
                    castsShadows: false
                    receivesShadows: false
                    materials: PrincipledMaterial {
                        lighting: PrincipledMaterial.NoLighting
                        baseColor: sketchTools.construction ? theme.sketchConstruction : theme.accent
                    }
                }
            }
        }

        // The crossfade itself: the snapshot and the live view (kept off screen meanwhile),
        // mixed by a small shader.
        Image {
            id: beforeShot
            anchors.fill: view
            cache: false
            visible: false
        }

        ShaderEffectSource {
            id: afterLive
            anchors.fill: view
            sourceItem: fading.on ? view : null
            hideSource: true
            visible: false
        }

        ShaderEffect {
            id: fading
            property bool on: false
            property real progress: 0
            property var before: beforeShot
            property var after: afterLive
            anchors.fill: view
            visible: on
            fragmentShader: "shaders/crossfade.frag.qsb"
            NumberAnimation on progress {
                id: fadeAway
                running: false
                to: 1
                duration: root.fadeMs
                easing.type: Easing.InOutQuad
                onFinished: fading.on = false
            }
        }

        Connections {
            target: navigation
            function onYawChanged() { root.stopCrossfade() }
            function onPitchChanged() { root.stopCrossfade() }
            function onDistanceChanged() { root.stopCrossfade() }
        }

        Navigation {
            id: navigation
            anchors.fill: parent
            surfaceAt: (x, y) => selection.surfaceAt(x, y)
            view: view
            pivot: pivot
            camera: camera
            onHoverAt: (x, y) => dxfTool.wantsClicks ? dxfTool.move(x, y) : stepTool.open ? stepTool.move(x, y) : sketchTools.tool ? sketchTools.move(x, y)
                               : (extrudeTool.open && extrudeTool.arrowHeld > 0) || (revolveTool.open && revolveTool.arrowHeld > 0) || (planeTool.open && planeTool.arrowHeld > 0) ? selection.clearHover() : selection.hoverAt(x, y)
            onClickAt: (x, y, modifiers) => dxfTool.wantsClicks ? dxfTool.click(x, y)
                                          : stepTool.open ? stepTool.click(x, y)
                                          : sketch.picking ? sketch.startAt(x, y)
                                          : sketchTools.tool ? sketchTools.click(x, y)
                                          : selection.clickAt(x, y, modifiers)
            onDoubleClickAt: (x, y) => {
                if (!sketch.active && !sketchTools.tool) {
                    const written = selection.textAt(x, y)       // a text in a finished sketch: back into it to edit
                    if (written) {
                        root.editText(written.sketch, written.index)
                        return
                    }
                    selection.selectBodyAt(x, y)       // the whole body only, never its component
                    return
                }
                if (!sketch.active || sketchTools.tool)
                    return
                const part = selection.partAt(x, y)
                if (part && part.kind === "sketch_curve" && sketch.sketchId) {      // a text: open it for editing (t60u)
                    const k = doc.sketchGeometry(sketch.sketchId).curves.find(c => c.id === part.index)
                    if (k && k.type === "text") {
                        root.editText(sketch.sketchId, part.index)
                        return
                    }
                }
                // The model in view while sketching: its whole body too, the clicked item let go (owner, t50u).
                if (part && (part.kind === "face" || part.kind === "edge" || part.kind === "point")) {
                    selection.selectBodyAt(x, y)
                    return
                }
                const chain = part && part.kind.startsWith("sketch_") ? sketchTools.profileOf(part) : []
                if (chain.length) {
                    selection.selected = chain
                    selection.redraw()
                }
            }
            leftDrag: ({
                begin: (x, y, modifiers) => {
                    // DRAGDIAG (temporary, owner t72u): what a press-drag did, in the window's log.
                    const pa = sketch.active ? selection.partAt(x, y) : null
                    const r = sketchTools.dragBegin(x, y, modifiers)
                    console.log("DRAGDIAG", Math.round(x), Math.round(y), "tool=" + sketchTools.tool, "shape=" + sketchTools.shape, "sketchActive=" + sketch.active,
                                "gather=" + sketchTools.gather.length, "sel=" + selection.selected.length, "part=" + (pa ? pa.kind + ":" + pa.index : "none"),
                                "slide=" + sketchTools.slide, "result=" + r)
                    return r
                },
                move: (x, y) => sketchTools.dragMove(x, y),
                end: () => sketchTools.dragEnd()
            })
            onTripleClickAt: (x, y) => { if (!sketch.active && !sketch.picking) sketch.startAt(x, y) }
            onHoverLeft: selection.clearHover()
        }

        // A new angle's, while its value is typed (askDimension).
        AngleMarks { look: dimInput.open ? root.newAngle : null }

        // Find Profile Gaps: a red ring round each place lines nearly meet (root.profileCheck), big
        // enough to hold both sides of the gap however far the view is zoomed in. Fades out.
        Item {
            anchors.fill: parent
            visible: root.openSketchShown && opacity > 0
            opacity: root.gapsOn ? 1 : 0
            Behavior on opacity { NumberAnimation { duration: 300 } }
            onOpacityChanged: if (opacity === 0) root.gapsFading = false
            Repeater {
                model: root.profileCheck.gaps
                delegate: Rectangle {
                    required property var modelData
                    required property int index
                    readonly property bool current: index === root.gapAt     // the one stepped to
                    readonly property var a: { root.viewTick; root.width; return root.toScreen(modelData.a.at) }
                    readonly property var b: { root.viewTick; root.width; return root.toScreen(modelData.b.at) }
                    objectName: "gapRing"
                    width: 2 * Math.max(14, Math.hypot(b.x - a.x, b.y - a.y) / 2 + 8)
                    height: width
                    radius: width / 2
                    x: (a.x + b.x) / 2 - width / 2
                    y: (a.y + b.y) / 2 - height / 2
                    color: Qt.rgba(theme.danger.r, theme.danger.g, theme.danger.b, current ? 0.22 : 0.12)
                    border.color: theme.danger
                    border.width: current ? 3.5 : 2
                }
            }
        }

        // The open sketch's dimension values, over the view but under every panel: double-click
        // one to change it.
        // Distances between points get a thin line between them; a line's length sits beside it.
        Item {
            anchors.fill: parent
            visible: root.openSketchShown && root.showDimensions || root.dxfDimsPreview
            Repeater {
                model: root.dimensions
                delegate: Item {
                    id: dim
                    required property var modelData
                    required property int index
                    readonly property var a: { root.viewTick; width; return root.toScreen(modelData.a) }
                    readonly property var b: { root.viewTick; width; return root.toScreen(modelData.b) }
                    property bool dragging: false
                    property point dragSpot
                    // An angle's arc, arrows and value (root.angleLook); it follows a drag round the corner.
                    readonly property var look: modelData.type !== "angle" ? null
                                              : dragging ? root.angleLook(modelData, sketchTools.onPlane(dragSpot.x, dragSpot.y))
                                              : root.angleLooks[index] || null
                    // Kept near its line while dragged; once let go (or pinned where it first showed) it's exactly
                    // at its place on the sketch at any zoom, as Export DXF draws it.
                    readonly property point spot: look ? look.spot
                                                : dragging ? root.keptNear(dragSpot, a, b)
                                                : (root.labelSpots[index] || root.dimensionSpot(a, b, modelData.type))
                    // The dashed line from the value back to what it measures: from wherever on the
                    // box is closest to wherever on the line is closest, so it stays short and tidy.
                    readonly property var leader: {
                        if (look)
                            return null
                        const near = root.nearestOn(spot, a, b)
                        const at = Qt.point(Math.max(spot.x - tag.width / 2, Math.min(spot.x + tag.width / 2, near.x)),
                                            Math.max(spot.y - tag.height / 2, Math.min(spot.y + tag.height / 2, near.y)))
                        const to = root.nearestOn(at, a, b)
                        return Math.hypot(at.x - to.x, at.y - to.y) > 14 ? { x: at.x, y: at.y, x2: to.x, y2: to.y } : null
                    }
                    anchors.fill: parent

                    AngleMarks { look: dim.look }
                    Rectangle {
                        visible: dim.modelData.type !== "length" && !dim.look
                        x: dim.a.x
                        y: dim.a.y
                        width: Math.hypot(dim.b.x - dim.a.x, dim.b.y - dim.a.y)
                        height: 1
                        transformOrigin: Item.TopLeft
                        rotation: Math.atan2(dim.b.y - dim.a.y, dim.b.x - dim.a.x) * 180 / Math.PI
                        color: theme.textSecondary
                        opacity: 0.8
                    }
                    Shape {
                        objectName: "dimensionLeader"
                        visible: !!dim.leader
                        ShapePath {
                            strokeColor: theme.textSecondary
                            strokeWidth: 1
                            fillColor: "transparent"
                            strokeStyle: ShapePath.DashLine
                            dashPattern: [3, 3]
                            startX: dim.leader ? dim.leader.x : 0
                            startY: dim.leader ? dim.leader.y : 0
                            PathLine { x: dim.leader ? dim.leader.x2 : 0; y: dim.leader ? dim.leader.y2 : 0 }
                        }
                    }
                    // Says what a driven dimension is, for a few seconds after it appears (or when clicked), under it.
                    Rectangle {
                        id: drivenToast
                        readonly property bool shown: !!dim.modelData.driven && root.drivenToastId === dim.modelData.id
                        visible: opacity > 0
                        opacity: shown ? 1 : 0
                        Behavior on opacity { NumberAnimation { duration: root.fadeMs } }
                        x: Math.round(Math.max(8, Math.min(root.width - width - 8, dim.spot.x - width / 2)))
                        y: Math.round(dim.spot.y + 18)
                        width: toastText.implicitWidth + 20
                        height: toastText.implicitHeight + 12
                        radius: 8
                        color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.95)
                        border.color: theme.warning
                        Text {
                            id: toastText
                            anchors.centerIn: parent
                            text: "Driven dimension: the other dimensions decide it,\nso it can't be set by hand"
                            color: theme.warning
                            font.pixelSize: 12
                            horizontalAlignment: Text.AlignHCenter
                        }
                    }
                    Rectangle {
                        id: tag
                        readonly property var tipTheme: theme
                        readonly property var hitArea: area
                        x: Math.round(dim.spot.x - width / 2)
                        y: Math.round(dim.spot.y - height / 2)
                        width: label.implicitWidth + 14
                        height: 22
                        radius: 6
                        readonly property bool picked: sketchTools.pickedConstraints.includes(dim.modelData.id)
                        color: picked ? theme.accent : Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.85)
                        border.color: dim.modelData.driven ? "transparent" : picked || area.containsMouse ? theme.accent : theme.border
                        // A driven dimension: a dotted border and amber italic text, so it can't be mistaken for one you set.
                        Shape {
                            visible: !!dim.modelData.driven
                            anchors.fill: parent
                            ShapePath {
                                strokeColor: parent.parent.picked || area.containsMouse ? theme.accent : theme.warning
                                strokeWidth: 1.5
                                fillColor: "transparent"
                                strokeStyle: ShapePath.DashLine
                                dashPattern: [1.5, 2.5]
                                capStyle: ShapePath.RoundCap
                                PathRectangle { x: 1; y: 1; width: tag.width - 2; height: tag.height - 2; radius: 6 }
                            }
                        }
                        Text {
                            id: label
                            anchors.centerIn: parent
                            text: (dim.modelData.driven ? "(" : "") + (dim.modelData.expr ? "Fx " : "") + Units.show(dim.look ? dim.look.shown : dim.modelData.value, dim.modelData.unit)
                                  + (dim.modelData.driven ? ")" : "")
                            color: parent.picked ? theme.panelBg : dim.modelData.driven ? theme.warning : theme.textPrimary
                            font.pixelSize: 12
                            font.italic: !!dim.modelData.driven
                        }
                        // Fx: which parameter (or formula) gives this value (owner, 2026-11-02, t91u).
                        Loader {
                            active: !!dim.modelData.expr
                            sourceComponent: HoverTip {
                                theme: tag.tipTheme
                                area: tag.hitArea
                                title: dim.modelData.expr
                                text: "Parameter formula: open Parameters to change it"
                                delay: 600
                            }
                        }
                        // Click: pick it, like a constraint's badge, for Delete. Double-click: change the
                        // value. Drag: move it where you like (it stays there).
                        MouseArea {
                            id: area
                            property point pressAt
                            property bool wasDragged: false
                            anchors.fill: parent
                            enabled: !root.dxfDimsPreview      // in the Export DXF preview: shown only
                            hoverEnabled: true
                            cursorShape: dim.dragging ? Qt.ClosedHandCursor : Qt.PointingHandCursor
                            onPressed: m => pressAt = Qt.point(m.x, m.y)
                            onPositionChanged: m => {
                                if (!pressed || (!dim.dragging && Math.hypot(m.x - pressAt.x, m.y - pressAt.y) < 4))
                                    return
                                const p = mapToItem(dim, m.x, m.y)
                                dim.dragSpot = Qt.point(p.x - pressAt.x + width / 2, p.y - pressAt.y + height / 2)
                                dim.dragging = true
                            }
                            onReleased: {
                                wasDragged = dim.dragging
                                if (!dim.dragging)
                                    return
                                const at = sketchTools.onPlane(dim.spot.x, dim.spot.y)
                                if (dim.look)
                                    doc.placeDimensionLabel(sketch.sketchId, dim.modelData.id, dim.look.along1, dim.look.along2)
                                else if (at)
                                    doc.placeDimensionLabel(sketch.sketchId, dim.modelData.id,
                                                            at.u - dim.modelData.mid_u, at.v - dim.modelData.mid_v)
                                dim.dragging = false
                            }
                            onClicked: if (!wasDragged) sketchTools.pickConstraint(dim.modelData.id, "Dimension")
                            onDoubleClicked: {
                                if (sketchTools.pickedConstraints.includes(dim.modelData.id))
                                    sketchTools.pickConstraint(dim.modelData.id, "Dimension")
                                root.editDimension(dim.modelData, dim.look)
                            }
                        }
                    }
                }
            }
        }

        Connections {
            target: doc
            function onStructureChanged() { root.refreshCplanes() }
            function onHistoryChanged() { root.refreshCplanes() }
        }

        Selection {
            id: selection
            cplanes: root.cplanes
            view: view
            camera: camera
            nav: navigation
            ortho: root.sketchOrtho
            hoverGeometry: hoverParts
            selectedGeometry: selectedParts
            issueRedGeometry: issueRedParts
            issueYellowGeometry: issueYellowParts
            issueHoverGeometry: issueHoverParts
            sketchHoverGeometry: sketchHoverParts
            sketchSelectedGeometry: sketchSelectedParts
            profileHoverGeometry: profileHoverParts
            profileSelectedGeometry: profileSelectedParts
            projectEdgeGeometry: projectEdgeParts
            projectFaceGeometry: projectFaceParts
            projectPicks: sketchTools.tool === "project" ? sketchTools.projectPicks : []
            through: root.selectThrough
            origin: originShapes
            sketchId: root.openSketchShown ? sketch.sketchId : 0
            pickable: root.bodyVisible
        }

        Browser {
            id: browserTree
            anchors.left: parent.left
            anchors.top: parent.top
            anchors.bottom: parent.bottom
            width: 300
            theme: theme
            crossfade: root.crossfade
            sketch: sketch
            held: historyTimeline.frozen
            onSketchEditRequested: id => root.editSketch(id)
            underlined: selection.treeKeys
            cutChoices: extrudeTool.open ? extrudeTool.cutChoices : null
            sketchPick: dxfTool.open ? dxfTool.toggle : null
            pickedSketches: dxfTool.pickedMap
            bodyPick: stepTool.open ? stepTool.pick : root.fitPicking ? root.fitRowPicked : null       // Export STEP: a body or component row is what's exported; Fit: rows add their bodies
            componentPick: root.componentPicking ? root.componentPicked : null      // New Component: its parent
            dragAllowed: !root.toolInUse && !sketch.active && !doc.editing && !doc.working
            onMoveRequested: (key, into) => {
                const why = doc.moveInto(key, into)
                if (why)
                    sketch.say(why, 3000)
            }
            onActivateRequested: id => {
                selection.clear()                    // the triple-click's double-click picked its bodies
                doc.activeComponent = id
            }
            pickedKeys: stepTool.pickedMap
            onDxfReopenRequested: row => dxfTool.reopen(row)
            // GB-106: rename, the X ("Delete from here on"), the flame (asked first)
            onRenameDone: (key, name) => { const why = doc.renameItem(key, name); if (why) sketch.say(why, 3000) }
            onRemoveRequested: key => root.deleteBy(() => doc.removeItem(key))
            onObliterateRequested: key => { deleteAsk.key = key; deleteAsk.shown = true }
            onSelectedKeyChanged: if (selectedKey) historyTimeline.pickedStep = -1
            onCutToggled: (body, on) => extrudeTool.toggleCut(body, on)
            // Double-click on a body row: that body. On a component row: every body inside it, and in
            // the components within it (owner, 2026-11-02). Not while sketching.
            // A construction plane's row (owner, 2026-11-19): Create Sketch's plane while it's waiting for one, a plane
            // tool's input while one is open, else picked.
            onCplanePicked: id => {
                const part = { kind: "cplane", index: id, name: "p" + id }
                if (sketch.picking) {
                    const p = sketch.cplaneFacing(id)
                    if (p)
                        sketch.start(p)
                } else if (sketch.active || sketchTools.tool) {
                    return
                } else if (selection.clickHook) {
                    selection.clickHook(part, false)
                    selection.redraw()
                } else {
                    selection.selected = [part]
                    selection.redraw()
                }
            }
            onSelectRequested: key => {
                if (sketch.active || sketchTools.tool || stepTool.open || root.fitPicking)    // Export STEP, Fit: one click picks (bodyPick)
                    return
                const id = parseInt(key.slice(1))
                selection.selectBodies(key[0] === "b" ? [id] : doc.bodiesUnder(id))
            }
            onFindRequested: (key, name) => {
                const r = navigation.findInWindow(key)
                if (!r.found)
                    sketch.say(name + " has nothing to show yet")
                else if (r.inside)
                    sketch.say(name + " is inside a body: zoomed to where it is")
            }
            onPlaneMenuRequested: (x, y) => {
                const at = mapToItem(root.contentItem, x, y)
                planeMenu.show(at.x + 4, at.y + 4)
            }
        }

        Sketch {
            id: sketch
            nav: navigation
            selection: selection
            crossfade: root.crossfade
            fadeBusy: () => fading.on
            fadeMs: root.fadeMs
            onActiveChanged: {
                sketchTools.cancel(); sketchTools.construction = false; root.gapsOn = false; root.gapsFading = false; root.gapAt = -1
                if (!active && root.pendingExtrude)
                    Qt.callLater(root.startPendingExtrude)       // E in the sketch: Extrude once it's finished (GB-083)
            }
        }

        SketchTools {
            id: sketchTools
            sketch: sketch
            selection: selection
            selectThrough: root.selectThrough
            geometryShown: root.openSketchShown
            free: navigation.ctrlHeld
            screenOf: p => root.toScreen(p)
        }

        // A box drag in a sketch: dashed takes what's wholly inside, solid anything it touches (owner, 2026-11-02).
        Rectangle {
            id: boxOverlay
            readonly property var box: sketchTools.box
            readonly property bool crossing: !!box && box.x2 < box.x
            readonly property bool dashed: !!box && !crossing   // left to right: wholly inside, dashed
            // Ctrl (taking off) is drawn in a colour that never matches the box for adding, whatever the
            // theme: red when that sits well away from the accent's hue, else the next of yellow, green,
            // else the accent's opposite (owner, 2026-11-02: a red Omarchy theme made the two alike).
            function hueGap(c) {
                const acc = theme.accent
                if (c.hslSaturation < 0.12 || acc.hslSaturation < 0.12)
                    return c.hslSaturation < 0.12 && acc.hslSaturation < 0.12 ? 0 : 0.5
                const d = Math.abs(c.hslHue - acc.hslHue)
                return Math.min(d, 1 - d)
            }
            readonly property color removeTint: {
                const pool = [theme.danger, theme.warning, theme.success]
                for (const c of pool)
                    if (hueGap(c) > 0.14)
                        return c
                return Qt.hsla((theme.accent.hslHue + 0.5) % 1, 0.8, theme.accent.hslLightness < 0.5 ? 0.6 : 0.4, 1)
            }
            readonly property color tint: box && box.mode === "remove" ? removeTint : theme.accent
            visible: !!box
            x: box ? Math.min(box.x, box.x2) : 0
            y: box ? Math.min(box.y, box.y2) : 0
            width: box ? Math.abs(box.x2 - box.x) : 0
            height: box ? Math.abs(box.y2 - box.y) : 0
            z: 50
            color: Qt.alpha(tint, dashed ? 0.08 : 0.14)
            border.color: tint
            border.width: dashed ? 0 : 1
            // Left to right takes only what is wholly inside: a dashed edge; right to left a solid one.
            Repeater {
                model: boxOverlay.dashed ? 4 : 0
                Item {
                    required property int index
                    readonly property bool horiz: index < 2
                    x: horiz ? 0 : (index === 2 ? 0 : boxOverlay.width - 1)
                    y: horiz ? (index === 0 ? 0 : boxOverlay.height - 1) : 0
                    width: horiz ? boxOverlay.width : 1
                    height: horiz ? 1 : boxOverlay.height
                    Repeater {
                        model: Math.ceil((horiz ? boxOverlay.width : boxOverlay.height) / 7)
                        Rectangle {
                            required property int index
                            x: parent.horiz ? index * 7 : 0
                            y: parent.horiz ? 0 : index * 7
                            width: parent.horiz ? 4 : 1
                            height: parent.horiz ? 1 : 4
                            color: boxOverlay.tint
                        }
                    }
                }
            }
        }

        Connections {
            target: dimInput
            function onClosed() { root.newAngle = null }
        }

        Timer { id: drivenToastTimer; interval: 5000; onTriggered: root.drivenToastId = 0 }

        // Where each dimension's value sits (owner, 2026-10-30): where it was dragged to if it was;
        // otherwise its usual spot, moved off any point you'd click (a corner, a centre, a line's
        // middle, the Origin) and off the values already placed. It may sit on a line. It slides
        // along what it measures first for a radius or diameter (it stays on its line), out to the
        // side first for the rest.
        FontMetrics {
            id: dimMetrics
            font.pixelSize: 12
        }

        Connections {
            target: camera
            function onScenePositionChanged() { root.viewTick++ }
            function onSceneRotationChanged() { root.viewTick++ }
        }

        Connections {
            target: sketchTools
            function onDimensionWanted(type, first, second, otherSide) { root.askDimension(type, first, second, otherSide) }
            function onConstraintWanted(type, first, second, third, keep) {
                const why = doc.addSketchConstraint(sketch.sketchId, type, first, second, third, keep)
                sketch.say(why || (type === "curvature" ? "Curvature made: the spline now runs on from it with the same direction and bend" : ""))
            }
        }

        FileDialog {
            id: saveDialog
            title: "Save As"
            fileMode: FileDialog.SaveFile
            nameFilters: ["OmaMake designs (*.omamake)"]
            defaultSuffix: "omamake"
            onAccepted: {
                const why = doc.saveInBackground(selectedFile.toString())
                if (why)
                    sketch.say(why)
            }
        }

        FileDialog {
            id: loadDialog
            title: "Load"
            fileMode: FileDialog.OpenFile
            nameFilters: ["OmaMake designs (*.omamake)"]
            onAccepted: root.loadFile(selectedFile.toString())
        }

        FileDialog {
            id: filePicker
            onAccepted: {
                const done = root.pickDone
                root.pickDone = null
                if (done)
                    done(selectedFile.toString())
            }
            onRejected: root.pickDone = null
        }

        Connections {
            target: doc
            function onImportChanged() {
                if (doc.importing) {
                    importPanel.started = Date.now()
                    importPanel.elapsed = 0
                }
            }
            function onFitFinished(why, seconds, cylinders, cones, spheres, bowls, trianglesLeft, worstMm, threads, fitted) {
                if (why && !fitted)
                    return sketch.say(why)
                // Several bodies (owner, 2026-12-07): how many, and those it couldn't fit with why.
                const many = fitted > 1 ? fitted + " bodies: " : ""
                const missed = why ? " · Couldn't fit " + why : ""
                // The threads it found (owner, 2026-12-05): named with the closest standard; the Thread tool changes them.
                const named = (threads || []).map(t => {
                    const c = Threads.closestTo(t)
                    return !c ? "a custom thread" : c.custom ? "a custom thread (closest " + c.name + ")" : "a " + c.name + " thread"
                })
                const said = named.length ? " · " + named.join(", ") + " (Thread changes it)" : ""
                const made = [[cylinders, "cylinder"], [cones, "cone"], [spheres, "sphere"], [bowls, "smooth cap"]].filter(k => k[0]).map(k => k[0] + " " + k[1] + (k[0] > 1 ? "s" : ""))
                if (!made.length)           // Low Poly: its facets joined into flats, no curves
                    return sketch.say(many + "Joined facets at nearly the same angle into flats in " + seconds.toFixed(1) + " s" + missed)
                sketch.say(many + "Fitted " + made.join(", ") + " in " + seconds.toFixed(1) + " s · at most " + (worstMm / 25.4).toFixed(4) + " in off · " + trianglesLeft.toLocaleString(Qt.locale(), "f", 0) + " triangles left as facets" + said + missed)
            }
            function onImportFinished(why, seconds, faces, triangles) {
                if (why)
                    return sketch.say(why)
                navigation.fit()
                sketch.say("Imported " + doc.importName + " in " + seconds.toFixed(1) + " s · " + faces.toLocaleString(Qt.locale(), "f", 0) + " faces, " + triangles.toLocaleString(Qt.locale(), "f", 0) + " triangles")
            }
        }

        // While an extrude's solid work runs: the view still turns, so this only says it's busy.
        Rectangle {
            id: workingCard
            objectName: "workingCard"
            property double started: 0
            property real elapsed: 0
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 90
            width: 240
            height: 54
            radius: 12
            z: 900
            opacity: doc.working ? 1 : 0
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 250 } }
            color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.92)
            Connections {
                target: doc
                function onWorkingChanged() {
                    if (doc.working) {
                        workingCard.started = Date.now()
                        workingCard.elapsed = 0
                    }
                }
            }
            Timer {
                interval: 100
                repeat: true
                running: doc.working
                onTriggered: workingCard.elapsed = (Date.now() - workingCard.started) / 1000
            }
            Text {
                x: 16; y: 10
                text: doc.workingWhat || "Working"
                color: theme.textPrimary
                font.pixelSize: 14
                font.bold: true
            }
            Text {
                x: parent.width - 86; y: 10; width: 70
                horizontalAlignment: Text.AlignRight
                text: workingCard.elapsed.toFixed(1) + " s"
                color: theme.textPrimary
                font.pixelSize: 14
                font.features: { "tnum": 1 }
            }
            Rectangle {
                x: 16; y: 36; width: parent.width - 32; height: 4; radius: 2
                clip: true
                color: Qt.rgba(theme.textPrimary.r, theme.textPrimary.g, theme.textPrimary.b, 0.15)
                Rectangle {
                    width: 60; height: 4; radius: 2
                    color: theme.selection
                    NumberAnimation on x {
                        from: -60; to: 210; duration: 1200
                        loops: Animation.Infinite
                        running: doc.working
                    }
                }
            }
        }

        // The frozen Save / Export popup (owner, 2026-11-26: "show a popup over the window and blur the viewport and UI
        // elements ... interacting with the window is fully disabled"; Document::saveInBackground / exportInBackground,
        // filejob.cpp). From the first moment nothing in the window takes the mouse or a key; past 0.3 s (quick saves
        // don't flash) the window as it was is shown blurred, still, with the file, the stage and the time over it.
        // Stop (owner: Export after about 30 s; Save after 60 s, Lite only): asks "are you sure" first.
        Connections {
            target: doc
            function onFileJobChanged() {
                if (doc.fileJob) {
                    fileJobCover.started = Date.now()
                    fileJobCover.elapsed = 0
                    fileJobCover.asking = false
                    fileJobCover.shown = false
                    fileJobCover.focusBefore = root.activeFocusItem
                        fileJobCover.forceActiveFocus()
                    fileJobShow.restart()
                } else {
                    fileJobShow.stop()
                    fileJobCover.shown = false
                    fileJobCover.asking = false
                    // The keys go back where they were; when nothing had them (a Save picked in the file dialog: the
                    // window had no focused item yet as the save began), to the window's own key handler. Left on
                    // the cover, every key and shortcut was swallowed after the save (owner, 2026-12-11).
                    if (fileJobCover.focusBefore && fileJobCover.focusBefore.visible)
                        fileJobCover.focusBefore.forceActiveFocus()
                    else
                        enterKey.forceActiveFocus()
                    fileJobCover.focusBefore = null
                }
            }
            function onFileJobFinished(kind, why, stopped, file, count, seconds) {
                if (stopped)
                    return sketch.say(kind === "save" ? "Save stopped: " + file + " on disk is as it was"
                                                      : "Export stopped: nothing was written")
                if (kind === "open")    // a Lite design opened by the Heavy engine (Document::startTranslation)
                    return sketch.say(why ? "Opened " + file + " without " + count + (count === 1 ? " body" : " bodies") + " Lite made: " + why
                                          : "Opened " + file + ": " + count + (count === 1 ? " body" : " bodies") + " made exact from Lite's steps")
                if (why)
                    return sketch.say(why)
                if (kind === "save")
                    return sketch.say("Saved " + file)
                sketch.say("Exported " + count + (count === 1 ? " body" : " bodies") + " to " + file)
                stepTool.cancel()
            }
        }

        // Past 0.3 s: the window as it is now (nothing in it moves: it takes no input) made into a still, shown blurred;
        // the window itself is left undrawn meanwhile (appLayer hidden by the still), so it costs the job nothing.
        Timer { id: fileJobShow; interval: 300; onTriggered: { fileJobShot.scheduleUpdate(); fileJobCover.shown = true } }

        // Over everything, and takes the mouse, while the model is on its way.
        MouseArea {
            anchors.fill: parent
            z: 1000
            visible: doc.importing
            hoverEnabled: true
            acceptedButtons: Qt.AllButtons
            onWheel: wheel => wheel.accepted = true
            Rectangle {
                id: importPanel
                property double started: 0
                property real elapsed: 0
                objectName: "importPanel"
                anchors.centerIn: parent
                width: 380
                height: 92
                radius: 14
                color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.92)
                Timer {
                    interval: 100
                    repeat: true
                    running: doc.importing
                    onTriggered: importPanel.elapsed = (Date.now() - importPanel.started) / 1000
                }
                Text {
                    x: 20; y: 14; width: parent.width - 100
                    text: doc.importName
                    elide: Text.ElideMiddle
                    color: theme.textPrimary
                    font.pixelSize: 15
                    font.bold: true
                }
                Text {
                    objectName: "importTime"
                    x: parent.width - 90; y: 14; width: 70
                    horizontalAlignment: Text.AlignRight
                    text: importPanel.elapsed.toFixed(1) + " s"
                    color: theme.textPrimary
                    font.pixelSize: 15
                    font.features: { "tnum": 1 }
                }
                Text {
                    objectName: "importStage"
                    x: 20; y: 38
                    text: doc.importStage
                    color: theme.textPrimary
                    opacity: 0.7
                    font.pixelSize: 13
                }
                Rectangle {
                    x: 20; y: 66; width: parent.width - 40; height: 4; radius: 2
                    clip: true
                    color: Qt.rgba(theme.textPrimary.r, theme.textPrimary.g, theme.textPrimary.b, 0.15)
                    Rectangle {
                        width: 90; height: 4; radius: 2
                        color: theme.selection
                        NumberAnimation on x {
                            from: -90; to: 340; duration: 1400
                            loops: Animation.Infinite
                            running: doc.importing
                        }
                    }
                }
            }
        }

        Shortcut {
            sequence: root.keyFor("Load")          // Keyboard Bindings (GB-097); default in DefaultKeys.js
            enabled: !search.open && !dimInput.open && !keyBindingsWindow.open
            onActivated: root.load()
        }

        Shortcut {
            sequence: root.keyFor("Save")          // Keyboard Bindings (GB-097); default in DefaultKeys.js
            enabled: !search.open && !dimInput.open && !keyBindingsWindow.open
            onActivated: root.save()
        }

        Shortcut {
            sequence: root.keyFor("Save As")          // Keyboard Bindings (GB-097); default in DefaultKeys.js
            enabled: !search.open && !dimInput.open && !keyBindingsWindow.open
            onActivated: root.saveAs()
        }

        Timer { id: gapsTimer; interval: 10000; onTriggered: root.hideGaps() }

        Binding {
            target: selection
            property: "allow"
            // Outside sketching the sketch-only switches are not in the menu, so they never hold anything back.
            value: ({ lines: !sketch.active || root.selLines, points: !sketch.active || root.selPoints,
                      construction: !sketch.active || root.selConstruction,
                      projected: !sketch.active || root.selProjected, profiles: root.selProfiles, origin: root.selOrigin,
                      bodies: root.selFaces || root.selEdges || root.selBodyPoints, faces: root.selFaces, edges: root.selEdges, bodyPoints: root.selBodyPoints,
                      outside: root.selOutside })
        }

        Binding {
            target: selection
            property: "activeOnly"
            value: chamferTool.open || filletTool.open || threadTool.open
        }

        Binding {
            target: selection
            property: "filtered"
            value: !sketch.active || (!sketch.picking && !sketchTools.tool)
        }

        Binding {
            target: selection
            property: "bodyFiltered"
            value: !sketch.active || (!sketch.picking && (!sketchTools.tool || sketchTools.tool === "project"))
        }

        Connections {
            target: doc
            function onSketchesChanged() {
                if (doc.takeLiveTween()) {
                    root.liveT = 0
                    liveGlide.restart()
                }
                root.sketchTick++
                selection.keepIn(sketch.active ? doc.sketchGeometry(sketch.sketchId) : { lines: [], points: [] })
                root.drawSketches()
                root.drawProfiles()
                root.refreshDimensions()
            }
        }

        Connections {
            target: navigation
            // While zooming, redraw the sketch lines at most every 50 ms (the last step always lands).
            function onDistanceChanged() { root.redrawSketchesPaced() }
        }

        // Line widths are worked out from the view's height (Selection.perPixel), so the lines are made again when it
        // changes (owner, 2026-11-26: a light band over the view while a file opened: its sketch was drawn before the
        // window had its size, a pixel taken as the whole view, so its lines were about a metre wide until the first
        // zoom). Same pace as zooming.
        Connections {
            target: view
            function onHeightChanged() { root.redrawSketchesPaced() }
        }

        Timer { id: sketchRedrawLater; interval: 50; onTriggered: { root.sketchDrawnAt = Date.now(); root.drawSketches() } }

        Connections {
            target: sketchTools
            function onPreviewChanged() { doc.fillSegments(sketchPreview, sketchTools.preview, navigation.distance * selection.perPixel() * 1.1, sketchTools.construction) }
            function onConstructionChanged() { onPreviewChanged() }
        }

        Connections {
            target: sketch
            function onActiveChanged() { root.drawSketches(); root.drawProfiles(); root.refreshDimensions(); dimInput.close() }
        }

        SketchBar {
            id: sketchBar
            anchors.top: parent.top
            anchors.topMargin: 14
            guideBelow: Math.max(extrudeTool.rowsBottom, revolveTool.rowsBottom, planeTool.rowsBottom, chamferTool.rowsBottom, filletTool.rowsBottom, threadTool.rowsBottom) - 14
            anchors.horizontalCenter: parent.horizontalCenter
            theme: theme
            sketch: sketch
            pickText: root.componentPicking ? "Click the component to put the new one in (Browser, left)"
                    : root.fitPicking ? "Select the components or bodies to fit curved surfaces to (Ctrl adds)" : ""
            pickDone: root.fitPicking ? "Fit" : ""
            onPickCancelled: root.componentPicking ? root.endComponentPick() : root.endFitPick()
            onPickConfirmed: root.fitConfirm()
            toolName: sketchTools.toolName
            toolCount: sketchTools.tool === "project" ? sketchTools.projectCount : -1
            toolSkipped: sketchTools.tool === "project" ? sketchTools.projectSkipped.length : 0
            onClearCount: sketchTools.projectClearAll()
            toolHint: (search.commands.find(c => c.name === sketchTools.toolName) || {}).hint || ""
            construction: sketchTools.construction
            onToggleConstruction: root.toggleConstruction()
            gaps: root.gapsOn
            gapCount: root.gapCount
            gapAt: root.gapAt
            gapNote: root.profileCheck.profiles.length + (root.profileCheck.profiles.length === 1 ? " closed profile" : " closed profiles")
            onFindGaps: root.showGaps()
            onStepGap: by => root.stepGap(by)
        }

        // The tool's options (ToolOptions), under the sketch bar.
        ToolOptions {
            id: toolOptions
            anchors.top: parent.top
            anchors.topMargin: 14 + 116 + 6
            anchors.horizontalCenter: parent.horizontalCenter
            z: 9
            theme: theme
            tool: sketchTools.shape
            fontList: sketchTools.shape === "text" || sketchTools.shape === "textpath" ? doc.fontFamilies() : []
            fields: textEdit.curve ? [] : sketchTools.shapeDef && sketchTools.shapeDef.options ? sketchTools.shapeDef.options : []
            values: sketchTools.optionValues[sketchTools.shape] || ({})
            twoRows: sketchTools.shape === "text" || sketchTools.shape === "textpath"
            doneLabel: twoRows ? "Done" : ""
            // Done writes the text (as Enter does); the tool then ends. With nothing picked it simply ends the tool.
            onDone: {
                if (sketchTools.gather.length || sketchTools.clicks.length) {
                    sketchTools.confirm()     // writes it and ends the tool; with no words typed it says so and waits
                } else {
                    sketchTools.cancel()      // nothing picked: Done just ends the tool, like Project's Done
                }
            }
            onChanged: (key, value) => sketchTools.setOption(key, value)
            onConfirmed: sketchTools.confirm()
            onCancelled: sketchTools.cancel()
            onUndo: root.undoLast()
            onRedo: root.redoLast()
        }

        // The one text picked (nothing else, no tool on): its words, font, size and look, changed
        // here as they were made (owner, 2026-11-02). Each change is one undoable step.
        ToolOptions {
            id: textEdit
            // The edit session of a text is kept by the document (same text, nothing else recorded since); the
            // panel hiding for a moment (tool changed, a drag re-picking the text) must not end it.
            readonly property var curve: {
                sketchTools.drawnTick
                // Also while a text tool is on with nothing picked for it yet: a written text picked then
                // is edited here, in every detail (owner, t77u), not the tool's options for the next one.
                const textTool = sketchTools.tool === "shape" && (sketchTools.shape === "text" || sketchTools.shape === "textpath")
                               && !sketchTools.gather.length && !sketchTools.clicks.length
                if (!sketch.active || (sketchTools.tool !== "" && !textTool) || selection.selected.length !== 1)
                    return null
                const p = selection.selected[0]
                if (p.kind !== "sketch_curve")
                    return null
                const k = doc.sketchGeometry(sketch.sketchId).curves.find(c => c.id === p.index)
                return k && k.type === "text" ? k : null
            }
            anchors.top: parent.top
            anchors.topMargin: 14 + 116 + 6
            anchors.horizontalCenter: parent.horizontalCenter
            z: 9
            theme: theme
            tool: curve ? "text-edit" + curve.id : ""
            fontList: curve ? doc.fontFamilies() : []
            readonly property bool along: !!(curve && curve.path && curve.path.length)
            readonly property bool single: !!(curve && !along && curve.points.length < 2)    // older text: one point
            fields: !curve ? [] : single
                    ? [{ key: "text", label: "Text", kind: "text" }, { key: "font", label: "Font", kind: "font" },
                       { key: "height", label: "Height", kind: "length" }, { key: "bold", label: "Bold", kind: "toggle" },
                       { key: "italic", label: "Italic", kind: "toggle" }]
                    : along
                    ? [{ key: "text", label: "Text", kind: "text" }, { key: "font", label: "Font", kind: "font" },
                       { key: "height", label: "Height", kind: "length" }, { key: "bold", label: "Bold", kind: "toggle" },
                       { key: "italic", label: "Italic", kind: "toggle" },
                       { key: "across", label: "Justify", kind: "choice", choices: ["Left", "Centre", "Right"] },
                       { key: "flip", label: "Flip", kind: "toggle" }]
                    : [{ key: "text", label: "Text", kind: "text" }, { key: "font", label: "Font", kind: "font" },
                       { key: "height", label: "Height", kind: "length" }, { key: "fit", label: "Fit to box", kind: "toggle" },
                       { key: "bold", label: "Bold", kind: "toggle" }, { key: "italic", label: "Italic", kind: "toggle" },
                       { key: "across", label: "Across", kind: "choice", choices: ["Left", "Centre", "Right"] },
                       { key: "down", label: "Down", kind: "choice", choices: ["Top", "Middle", "Bottom"] }]
            values: curve ? { text: curve.text, font: curve.font, height: curve.value, fit: !!(curve.flags & 4), bold: !!(curve.flags & 1),
                              italic: !!(curve.flags & 2), across: (curve.flags >> 4) & 3, down: (curve.flags >> 6) & 3,
                              flip: !!(curve.flags & 256) } : ({})
            onChanged: (key, value) => {
                if (!curve)
                    return
                const v = Object.assign({}, values)
                v[key] = value
                if (key === "height")
                    v.fit = false
                const flags = (v.bold ? 1 : 0) | (v.italic ? 2 : 0) | (v.fit && !along ? 4 : 0) | ((v.across || 0) << 4)
                            | (along ? (v.flip ? 256 : 0) : (v.down || 0) << 6)
                const why = doc.editSketchText(sketch.sketchId, curve.id, { text: v.text, font: v.font, flags: flags, height: v.height })
                if (why)
                    sketch.say(why)
            }
            twoRows: true
            doneLabel: "Done"
            // Done finishes the text: it stays as written, is put down (deselected), and the tool ends.
            onDone: textEdit.finish()
            function finish() {
                textEdit.leave()
                doc.closeTextEdit()
                selection.selected = []
                selection.redraw()
                if (sketchTools.tool !== "")
                    sketchTools.cancel()
            }
            onConfirmed: textEdit.finish()
            onCancelled: textEdit.finish()   // Esc on a written text just puts it down; nothing is removed
            onUndo: root.undoLast()
            onRedo: root.redoLast()
        }

        // Project's two choices, where a tool's options go.
        Row {
            anchors.top: parent.top
            anchors.topMargin: 14 + 116 + 6
            anchors.horizontalCenter: parent.horizontalCenter
            z: 9
            spacing: 8
            visible: sketchTools.tool === "project"
            Repeater {
                model: [{ key: "model", label: "Whole Model" }, { key: "face", label: "Face" }, { key: "edge", label: "Edges / Points" },
                        { key: "sketch", label: "Sketch Parts" }, { key: "wholesketch", label: "Whole Sketch" }]
                delegate: Rectangle {
                    required property var modelData
                    readonly property bool on: sketchTools.projectWhat === modelData.key
                    width: 110
                    height: 34
                    radius: 8
                    color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.92)
                    border.color: on ? theme.accent : theme.border
                    border.width: 1.5
                    Text {
                        anchors.centerIn: parent
                        text: parent.modelData.label
                        color: parent.on ? theme.textPrimary : theme.textSecondary
                        font.pixelSize: 12
                    }
                    MouseArea {
                        anchors.fill: parent
                        cursorShape: Qt.PointingHandCursor
                        onClicked: { sketchTools.projectWhat = parent.modelData.key; selection.clearHover() }
                    }
                }
            }
            Rectangle {
                objectName: "projectDone"
                width: 80
                height: 34
                radius: 8
                color: theme.success
                Text {
                    anchors.centerIn: parent
                    text: "Done"
                    color: theme.windowBg
                    font.pixelSize: 12
                    font.bold: true
                }
                MouseArea {
                    anchors.fill: parent
                    cursorShape: Qt.PointingHandCursor
                    onClicked: sketchTools.cancel()
                }
            }
        }

        // Picking a line or shape in the view leaves the option boxes, so Enter then finishes the tool
        // (in the Text box Enter is a new line); owner t73u: his four picks were never turned into text.
        Connections {
            target: sketchTools
            // After a path is picked the cursor jumps into the Text box, so typing never reaches the shortcuts
            // (owner, t84u); other gathering tools keep the keys for Enter.
            function onGatherChanged() {
                if (sketchTools.gather.length > 0 && (sketchTools.shape === "text" || sketchTools.shape === "textpath"))
                    Qt.callLater(toolOptions.focusFirst)
                else if (sketchTools.gather.length > 0) { toolOptions.leave(); enterKey.forceActiveFocus() }
            }
        }

        // Where the keys land once the option boxes are left: Enter finishes the tool even if the
        // window's shortcut doesn't see it.
        Item {
            id: enterKey
            Keys.onReturnPressed: event => { event.accepted = sketchTools.tool === "shape" && sketchTools.confirm() }
            Keys.onEnterPressed: event => { event.accepted = sketchTools.tool === "shape" && sketchTools.confirm() }
        }

        // Enter: a tool gathering things (Mirror, Offset, a spline's points…) carries on.
        Shortcut {
            sequences: ["Return", "Enter"]
            enabled: sketchTools.tool === "shape" && !search.open && !dimInput.open && !toolOptions.typing && !textEdit.typing
            onActivated: sketchTools.confirm()
        }

        SketchDisplay {
            objectName: "sketchDisplay"
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 10
            anchors.right: parent.right
            anchors.rightMargin: 100
            visible: sketch.active
            z: 40
            theme: theme
            rows: [
                { name: "Show Points", on: root.showPoints, flip: () => { root.showPoints = !root.showPoints; root.sketchShows() } },
                { name: "Show Dimensions", on: root.showDimensions, flip: () => root.showDimensions = !root.showDimensions },
                { name: "Show Constraints", on: root.showConstraints, flip: () => root.showConstraints = !root.showConstraints },
                { name: "Show Projected Geometries", on: root.showProjected, flip: () => { root.showProjected = !root.showProjected; root.sketchShows() } }
            ]
        }

        SketchDisplay {
            objectName: "sketchSelectable"
            idName: "selectable"
            title: "Selection"
            buttonWidth: 84
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 10
            anchors.right: parent.right
            anchors.rightMargin: 8
            visible: sketch.active
            z: 40
            theme: theme
            rows: [
                { name: "Lines", on: root.selLines, flip: () => root.selLines = !root.selLines },
                { name: "Points", on: root.selPoints, flip: () => root.selPoints = !root.selPoints },
                { name: "Constraints", on: root.selConstraints, flip: () => root.selConstraints = !root.selConstraints },
                { name: "Profile Areas", on: root.selProfiles, flip: () => root.selProfiles = !root.selProfiles },
                { name: "Construction Lines", on: root.selConstruction, flip: () => root.selConstruction = !root.selConstruction },
                { name: "Projections", on: root.selProjected, flip: () => root.selProjected = !root.selProjected },
                { name: "Origin", on: root.selOrigin, flip: () => root.selOrigin = !root.selOrigin },
                { name: "Components", on: false, enabled: false, flip: () => {}, children: [
                    { name: "Bodies", on: false, flip: () => {}, children: [
                        { name: "Faces", on: root.selFaces, flip: () => root.selFaces = !root.selFaces },
                        { name: "Edges", on: root.selEdges, flip: () => root.selEdges = !root.selEdges },
                        { name: "Points", on: root.selBodyPoints, flip: () => root.selBodyPoints = !root.selBodyPoints }
                    ] },
                    { name: "Outside Sketches", on: root.selOutside, flip: () => root.selOutside = !root.selOutside }
                ] },
                { name: "Select Through", divider: true, on: root.selectThrough, flip: () => root.selectThrough = !root.selectThrough }
            ]
        }

        // The same menu outside sketching: only what can be selected there (owner, 2026-11-02).
        SketchDisplay {
            objectName: "modelSelection"
            idName: "modelSelect"
            title: "Selection"
            buttonWidth: 84
            anchors.bottom: parent.bottom
            anchors.bottomMargin: 10
            anchors.right: parent.right
            anchors.rightMargin: 8
            visible: !sketch.active
            z: 40
            theme: theme
            rows: [
                { name: "Profile Areas", on: root.selProfiles, flip: () => root.selProfiles = !root.selProfiles },
                { name: "Origin", on: root.selOrigin, flip: () => root.selOrigin = !root.selOrigin },
                { name: "Components", on: false, enabled: false, flip: () => {}, children: [
                    { name: "Bodies", on: false, flip: () => {}, children: [
                        { name: "Faces", on: root.selFaces, flip: () => root.selFaces = !root.selFaces },
                        { name: "Edges", on: root.selEdges, flip: () => root.selEdges = !root.selEdges },
                        { name: "Points", on: root.selBodyPoints, flip: () => root.selBodyPoints = !root.selBodyPoints }
                    ] }
                ] },
                { name: "Select Through", divider: true, on: root.selectThrough, flip: () => root.selectThrough = !root.selectThrough }
            ]
        }

        ViewCube {
            id: viewCube
            anchors.top: parent.top
            anchors.topMargin: 26
            anchors.right: parent.right
            anchors.rightMargin: 16
            theme: theme
            nav: navigation
        }

        HandButton {
            anchors.right: viewCube.left
            anchors.rightMargin: -4
            anchors.top: viewCube.top
            anchors.topMargin: 4
            theme: theme
            nav: navigation
        }

        ModeButton {
            id: modeButton
            anchors.top: parent.top
            anchors.right: parent.right
            anchors.margins: 10
            theme: theme
            onMenuRequested: modeMenu.show()
        }

        Connections {
            target: doc
            function onChanged() { root.fillModel() }
            function onStructureChanged() {       // a component activated or moved: what is faded
                if (!frameMeter.on) {
                    root.fillModel()
                    root.drawSketches()
                    root.drawProfiles()
                    root.refreshCplanes()
                    return
                }
                // measuring (OMAMAKE_FRAME_METER): each part timed
                let t = Date.now()
                const lap = what => { const n = Date.now(); console.log("structure stage " + what + " " + (n - t) + " ms"); t = n }
                root.fillModel(); lap("model")
                root.drawSketches(); lap("sketches")
                root.drawProfiles(); lap("profiles")
                root.refreshCplanes(); lap("planes")
                const b = doc.browser; lap("browser tree")
            }
        }

        CommandSearch {
            id: search
            theme: theme
            families: root.familiesNow
            onUsed: command => root.noteUse(command)
            // Things you DO, not ways to look around: view moves stay on the mouse and the
            // view cube (owner, 2026-10-29). Each command says which modes it shows in (Model,
            // Sketch); onlyOmarchy commands are left out on other systems. Names are Fusion's
            // exact ones wherever Fusion has the function (history/DUNE-VS-FUSION.md).
            // Every command of both modes, its keys as bound (root.boundCommand, Keyboard Bindings GB-097); `commands`
            // is this mode's.
            commands: allCommands.filter(c => c.modes.includes(sketch.active ? "sketch" : "model"))
            readonly property var allCommands: [
                { name: "Parameters", words: "parameter variables formulas equations values fx user named expressions", hint: "Named values and formulas that dimensions can use", group: "Look", modes: both, keys: "", run: () => Qt.callLater(parametersWindow.openIt) },
                // Hole/Thread phase 1 (owner, 2026-11-20): the thread list on its own, to try before any modelling.
                { name: "Thread", sym: "threadmodel", words: "threads thread tap tapped hole shaft screw bolt metric unc unf unef npt nptf npsm bsp bspt bspp pipe whitworth bsw bsf ba acme trapezoidal buttress", hint: "Cut a thread into round holes or onto shafts: pick them, pick the size", group: "Create", modes: ["model"], keys: "", run: () => { chamferTool.cancel(); filletTool.cancel(); Qt.callLater(threadTool.begin) } },
                { name: "Thread Sizes", words: "threads thread list sizes table chart tap drill pitch tpi lookup", hint: "Browse every thread size and its numbers (nothing is changed)", group: "Inspect", modes: ["model"], keys: "", run: () => Qt.callLater(threadWindow.openIt) },
                { name: "Keyboard Bindings", words: "keyboard bindings binding shortcuts shortcut keys key hotkeys", hint: "See and change the keys for every function", group: "App", modes: both, keys: "", run: () => Qt.callLater(keyBindingsWindow.openIt) },
                { name: theme.light ? "Dark Mode" : "Light Mode", id: "Dark/Light Mode", label: "Dark / Light Mode", words: "dark light theme colours", hint: "Switch the look", group: "Look", modes: both, keys: "", run: () => theme.setLight(!theme.light) },
                { name: "Follow Omarchy Theme", words: "colours", onlyOmarchy: true, hint: theme.followSystem ? "Back to OmaMake's own colours" : "Take colours from the current Omarchy theme", group: "Look", modes: both, keys: "", run: () => theme.followSystem = !theme.followSystem },
                { name: "Light Follows View", hint: root.lightFollowsView ? "On: the lamp turns with you. Turn off to keep it fixed in the room" : "Off: the lamp stays put in the room. Turn on to have it turn with you", group: "Look", modes: ["model"], keys: "", run: () => root.lightFollowsView = !root.lightFollowsView },
                { name: "Grid", hint: navigation.gridVisible ? "Hide the floor grid" : "Show the floor grid", group: "Look", modes: ["model"], keys: "", run: () => navigation.gridVisible = !navigation.gridVisible },
                { name: "Simple Look", words: "fast performance effects", hint: navigation.simpleLook ? "Back to full shading and shadows" : "Fewer effects, for slower computers", group: "Look", modes: ["model"], keys: "", run: () => navigation.simpleLook = !navigation.simpleLook },
                // In a sketch too (owner, GB-083): as Fusion's E there, it finishes the sketch and starts Extrude with the
                // profile areas selected in it.
                { name: "Extrude", words: "extrude push pull pad boss cut join profile area face distance symmetric two sides new body", hint: sketch.active ? "Finish the sketch and push its selected profiles out into a body, a join, or a cut" : "Push profiles or flat faces out into a body, a join, or a cut", group: "Create", modes: both, keys: "", letter: "e", run: () => sketch.active ? root.extrudeFromSketch() : Qt.callLater(extrudeTool.begin) },
                // Revolve (owner, GB-098): Extrude's areas and operations, turned about an axis.
                { name: "Revolve", words: "revolve revolution turn spin lathe rotate axis angle degrees profile body join cut new body component", hint: "Turn profiles or flat faces about an axis into a body, a join, or a cut", group: "Create", modes: ["model"], keys: "", run: () => Qt.callLater(revolveTool.begin) },
                // Construction planes (owner, 2026-11-19): Fusion's Construct menu's, one dialog (PlaneTool.qml).
                { name: "Offset Plane", words: "construction plane offset parallel distance work plane datum", hint: "A plane parallel to a face or plane, a distance away (or through a point)", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("offset")) },
                { name: "Plane At Angle", words: "construction plane angle hinge tilt rotate line axis edge", hint: "A plane turned from a face or plane about a line in it, by an angle", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("angle")) },
                { name: "Tangent Plane", words: "construction plane tangent cylinder cone round touch", hint: "A plane touching a cylinder or cone, turned round it by an angle", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("tangent")) },
                { name: "Midplane", words: "construction plane mid middle half between bisect center", hint: "A plane halfway between two faces or planes (halving the angle if they meet)", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("midplane")) },
                { name: "Perpendicular Plane", words: "construction plane perpendicular normal square upright cross section", hint: "A plane square to a face or plane, along its U or V direction", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("perpendicular")) },
                { name: "Plane Through Two Edges", words: "construction plane two edges lines axes through", hint: "A plane through two lines (edges, sketch lines, axes) that lie in one plane", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("two_edges")) },
                { name: "Plane Through Three Points", words: "construction plane three points vertices corners through", hint: "A plane through three points (corners, sketch points, the origin)", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("three_points")) },
                { name: "Plane Tangent To Face At Point", words: "construction plane tangent face point touch surface", hint: "A plane touching a face where you click it, or at a point", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("tangent_at_point")) },
                { name: "Plane Along Path", words: "construction plane path along curve edge normal sweep station", hint: "A plane square to a path (edges, sketch lines, arcs, curves), part way along it", group: "Construct", modes: ["model"], keys: "", run: () => Qt.callLater(() => planeTool.begin("along_path")) },
                { name: "Chamfer", words: "chamfer bevel edge corner equal distance two distances angle miter blend tangent chain", hint: "Bevel edges: equal, two distances or distance and angle; runs on through where it's too big", group: "Modify", modes: ["model"], keys: "", run: () => { filletTool.cancel(); threadTool.cancel(); Qt.callLater(chamferTool.begin) } },
                { name: "Fillet", sym: "filletmodel", words: "fillet round radius edge corner constant chord length tangent chain blend", hint: "Round edges: a constant radius or chord length; runs on through where it's too big", group: "Modify", modes: ["model"], keys: "", run: () => { chamferTool.cancel(); threadTool.cancel(); Qt.callLater(filletTool.begin) } },
                { name: "Delete Edge", words: "delete remove heal join merge split line edge seam faces one surface", hint: "Delete the picked edges: the faces either side of each become one surface (key: Delete)", group: "Modify", modes: ["model"], keys: "", run: () => root.deleteEdges() },
                // (Listed before New Component: "new" finds New Sketch first, owner 2026-11-19.)
                // New Sketch (owner, 2026-11-19; was Create Sketch, its keys kept by the id): one flat face or plane picked
                // already is sketched on straight away; none, or several, asks for one.
                { id: "Create Sketch", name: "New Sketch", words: "create sketch start draw drawing 2d profile",
                  hint: "Sketches on the face or plane picked; else pick a flat face, a plane, or empty space for an origin plane (or triple-click one)",
                  group: "Create", modes: ["model"], keys: "", run: () => Qt.callLater(sketch.newSketch) },
                // New Component (owner, 2026-11-19): asks which component it goes in, by a click in the Browser (only
                // components can be clicked there meanwhile); the active one stays as it was.
                { name: "New Component", hint: "Click the component (or the design at the top) to put a new empty one in; the active one stays", group: "Assemble", modes: ["model"], keys: "", run: () => Qt.callLater(root.startComponentPick) },
                { name: "Browser", hint: browserTree.shown ? "Hide the design tree" : "Show the design tree", group: "Look", modes: both, keys: "", run: () => browserTree.shown = !browserTree.shown },
                { name: "Origin Planes: Cross", hint: "All planes full size, through the centre (how OmaMake opens)", group: "Look", modes: ["model"], keys: "", run: () => root.setPlaneStyle("", "cross") },
                { name: "Origin Planes: Cube Corner", hint: "All planes smaller, plus side only, apart (how OmaMake opens)", group: "Look", modes: ["model"], keys: "", run: () => root.setPlaneStyle("", "corner") },
                { name: "Line", letter: "l", hint: "Click the start, then each next point; Esc stops", group: "Create", modes: ["sketch"], keys: "", run: () => sketchTools.use("line") },
                { name: "2-Point Rectangle", hint: "Click one corner, then the opposite one", group: "Create", modes: ["sketch"], keys: "", run: () => sketchTools.use("rectangle") },
                { name: "Project", letter: "p", words: "project geometry include silhouette outline profile shadow", hint: "Choose Whole Model, Face or Edges / Points, click the model as often as you like, then Done", group: "Create", modes: ["sketch"], keys: "", run: () => sketchTools.use("project") },
                { name: "Center Diameter Circle", hint: "Click the centre, then the edge", group: "Create", modes: ["sketch"], keys: "", run: () => sketchTools.use("circle") },
                { name: "Center Point Arc", words: "arc", hint: "Click the centre, where it starts, then where it ends", group: "Create", modes: ["sketch"], keys: "", run: () => sketchTools.use("arc") },
                { name: "Curvature", words: "g2 smooth blend continuity spline bend match", hint: "Click a spline, then the line, arc or spline it meets at its end: they run on with the same direction and bend", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("curvature") },
                { name: "Tangent", hint: "Click a line, arc or circle, then an arc or circle: they touch smoothly", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("tangent") },
                { name: "Concentric", hint: "Click two arcs or circles: they share a centre", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("concentric") },
                // Fillet right after the basic shapes, so "fi" finds it before Fix/UnFix (owner: easy to find).
                { name: "Fillet", letter: "f", words: Shapes.tools.fillet.words, hint: Shapes.tools.fillet.hint, group: "Modify", modes: ["sketch"], keys: "", run: () => sketchTools.use("fillet") },
                { name: "Parallel", hint: "Click two lines (or select them first): the second turns to match the first", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("parallel") },
                { name: "Perpendicular", hint: "Click two lines (or select them first): the second turns square to the first", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("perpendicular") },
                { name: "Sketch Dimension", letter: "d", hint: "A line's length, an arc's radius, a circle's diameter, the distance between two points, a point and a line, or two parallel lines, or the angle between two lines; inches unless you type a unit", group: "Create", modes: ["sketch"], keys: "", run: () => root.dimensionSelected() },
                { name: "Equal", letter: "e", hint: "Click two lines (or two arcs or circles): the second matches the first", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("equal") },
                { name: "Horizontal/Vertical", letter: "h", hint: "Click a line to make it level or upright (whichever it's nearer), or two points to line them up", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("hv") },
                { name: "Coincident", hint: "Click a point, then a point to join it to, or a line, arc or circle to put it on", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("coincident") },
                { name: "Midpoint", letter: "m", hint: "Click a point and a line (either first): the point goes to the line's middle", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("midpoint") },
                { name: "Collinear", hint: "Click two lines (or select them first): the second lines up along the first", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("collinear") },
                { name: "Symmetry", hint: "Click two points or two lines, then the line to mirror them across", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.constrain("symmetry") },
                { name: "Show Points", words: "sketch palette display hide", hint: root.showPoints ? "Hide the sketch's points" : "Show the sketch's points", group: "Look", modes: ["sketch"], keys: "", run: () => { root.showPoints = !root.showPoints; root.sketchShows() } },
                { name: "Show Dimensions", words: "sketch palette display hide", hint: root.showDimensions ? "Hide the dimensions" : "Show the dimensions", group: "Look", modes: ["sketch"], keys: "", run: () => root.showDimensions = !root.showDimensions },
                { name: "Show Constraints", words: "sketch palette display hide badges", hint: root.showConstraints ? "Hide the constraint badges" : "Show the constraint badges", group: "Look", modes: ["sketch"], keys: "", run: () => root.showConstraints = !root.showConstraints },
                { name: "Show Projected Geometries", words: "sketch palette display hide purple", hint: root.showProjected ? "Hide what's projected from the model" : "Show what's projected from the model", group: "Look", modes: ["sketch"], keys: "", run: () => { root.showProjected = !root.showProjected; root.sketchShows() } },
                { name: "Toggle Construction", letter: "x", words: "construction normal reference guide dashed", hint: "Turn the selected lines construction or back; with nothing selected or while drawing, what you draw next", group: "Sketch", modes: ["sketch"], keys: "", keepsTool: true, run: () => root.toggleConstruction() },
                { name: "Find Profile Gaps", words: "gap gaps break broken open leak profile closed close not closing", hint: "Rings in red, for 10 s (Esc sooner), where lines come within 0.039 in without being joined", group: "Sketch", modes: ["sketch"], keys: "", keepsTool: true, run: () => root.showGaps() },
                { name: "Fix/UnFix", hint: "Click points or lines (or select them first) to hold them where they are, or let them go", group: "Constraints", modes: ["sketch"], keys: "", run: () => root.fixSelected() },
                // Every other Fusion sketch tool (ShapeTools.js), in Fusion's menu order.
                ...Shapes.order.filter(key => key !== "fillet").map(key => {
                    const t = Shapes.tools[key]
                    return { name: t.name, letter: ({ fillet: "f", offset: "o", trim: "t" })[key], words: t.words, hint: t.hint,
                             group: t.group, modes: ["sketch"], keys: "", run: () => sketchTools.use(key) }
                }),
                { name: "Finish Sketch", hint: "Back to the model", group: "Sketch", modes: ["sketch"], keys: "", run: () => sketch.finish() },
                { name: "Load", words: "open file design", hint: "Load an .omamake design (in a new window if this one holds work)", group: "File", modes: both, keys: "", run: () => root.load() },
                { name: "Save", hint: doc.filePath ? "Save to " + doc.filePath.split("/").pop() : "Save the design as an .omamake file", group: "File", modes: both, keys: "", run: () => root.save() },
                { name: "Import STEP", words: "insert open stp step cad solid model file", hint: "Bring in a STEP file as a solid", group: "File", modes: ["model"], keys: "", run: () => root.importFrom("step") },
                { name: "Import Mesh", words: "insert open stl obj mesh triangles 3d print model file", hint: "Bring in an STL or OBJ as a solid, flats merged", group: "File", modes: ["model"], keys: "", run: () => root.importFrom("mesh") },
                { name: "Export STEP", words: "export save step stp cad file send fusion body bodies component solid", hint: "Write a body, or every body in a component, to a STEP file: click it in the view or the Browser first", group: "File", modes: ["model"], keys: "", run: () => Qt.callLater(stepTool.begin) },
                { name: "Export DXF", words: "export sketch sketches dxf drawing 2d save file fusion compare layers overlay", hint: "One sketch laid flat: which side faces you, a reference line for the bottom, dimensions optional; listed under the sketch to export again", group: "File", modes: ["model"], keys: "", run: () => Qt.callLater(dxfTool.begin) },
                { name: "Fit Curved Surfaces", words: "facets mesh smooth round cylinder cone sphere convert repair triangles", hint: "Turn facets that follow a curve into true curved surfaces, on the bodies or components selected; undoable", group: "Modify", modes: ["model"], keys: "", run: () => root.startFit() },
                { name: "Save As", hint: "Save the design under a new name", group: "File", modes: both, keys: "", run: () => root.saveAs() },
                { name: "Quit OmaMake", hint: "Close the window", group: "App", modes: both, keys: "", run: () => Qt.quit() }
            ].filter(c => !c.onlyOmarchy || omarchyTheme.onOmarchy)
             .map(c => root.boundCommand(c))   // keys as bound, defaults from DefaultKeys.js
            readonly property var both: ["model", "sketch"]
        }

        // Ctrl+Space: the command search from anywhere, even while a box is being typed in (a text box doesn't take
        // Ctrl keys), and again to close it; never while a tool is in use (root.toolInUse, GB-087 follow-up), but
        // always to close an open search. It was Alt+Space until Omarchy's dictation (Voxtype) took Alt+Space and
        // the held Right Alt (owner, GB-087). Every window of the app: the Parameters window's too.
        Shortcut {
            id: searchAnywhereKey
            sequence: "Ctrl+Space"
            context: Qt.ApplicationShortcut
            enabled: search.open || !root.toolInUse
            onActivated: search.toggle()
        }

        PlaneStyleMenu {
            id: planeMenu
            theme: theme
            styles: root.planeStyles
            onChose: (plane, style) => root.setPlaneStyle(plane, style)
        }

        ModeMenu {
            id: modeMenu
            theme: theme
            anchorItem: modeButton
        }

        // Esc, the app's one (GB-056, then owner GB-081): every tool's Esc comes here, whatever focus has, so a new
        // tool gets the same keys without doing anything.
        //  - One Esc steps out of the part being used, never the tool: a question/menu/search shut; the dimension
        //    box shut (nothing set, the Dimension tool stays on); a box being typed in let go (the text stays as
        //    typed, neither confirmed nor undone; its highlight dropped; a font list shut); a pick waiting for its
        //    click (Extrude's To Object, Export DXF's half-drawn bottom line) stopped; lit constraint badges, Find Profile Gaps' rings and the hand put away; with no tool on,
        //    the selection cleared. In a sketch (owner, GB-081 correction): one Esc stops the sketch tool in use at
        //    once (its box left too), puts a text being edited down, and never finishes the sketch (sketchEscStep). A part with more of its own says so with an escStep() that returns true
        //    (asked from the focused item outwards: ToolOptions' font list, the Parameters window).
        //  - Two Esc presses in quick succession (escKeys.interval: the double-click time, a fifth longer;
        //    src/view/esckeys.h) leave the tool: the top one is cancelled (Extrude, Chamfer, Fillet, Export DXF,
        //    Create Sketch's pick, the Parameters window, a question); in a sketch it's Finish Sketch, whether a
        //    tool was on or not. The file dialogs (STEP,
        //    DXF, Load, Save As) count the same way (escKeys.watchGtkDialogs).
        Shortcut {
            id: escKey
            sequence: "Esc"
            context: Qt.ApplicationShortcut
            onActivated: root.escPressed()
        }

        Instantiator {
            id: oneKeys
            model: root.oneKeyTools
            delegate: Shortcut {
                required property var modelData
                sequence: modelData.seq
                enabled: root.sketchKeysOn
                onActivated: root.runKey(modelData)
            }
        }

        Instantiator {
            id: modelKeys
            model: root.modelKeyTools
            delegate: Shortcut {
                required property var modelData
                sequence: modelData.seq
                enabled: root.modelKeysOn && !root.toolInUse
                onActivated: root.runKey(modelData)
            }
        }

        Shortcut {
            id: repeatKey
            sequence: root.keyFor("Repeat Last Tool")
            enabled: root.sketchKeysOn && root.lastSketchTool !== ""
            onActivated: {
                const c = search.commands.find(c => c.name === root.lastSketchTool)
                if (c)
                    root.runKey(c)
            }
        }

        // E: Extrude, as in Fusion, with whatever profile or faces are selected. This one is Model mode's; in a sketch
        // E is the sketch keys' (oneKeys: Extrude's command, extrudeFromSketch, GB-083).
        Shortcut {
            id: extrudeKey
            sequence: root.keyFor("Extrude")
            enabled: !keyBindingsWindow.open && !sketch.active && !sketch.picking && !search.open && !modeMenu.open && !planeMenu.open
                     && !dimInput.open && !toolOptions.typing && !extrudeTool.open && !revolveTool.open && !planeTool.open && !chamferTool.open && !filletTool.open && !threadTool.open && !doc.working
            onActivated: {
                noteUse("Extrude")
                extrudeTool.begin()
            }
        }

        Shortcut {
            id: filletKey
            sequence: root.keyFor("Fillet")
            enabled: root.modelKeysOn && !filletTool.open
            onActivated: {
                noteUse("Fillet")
                chamferTool.cancel()
                threadTool.cancel()
                filletTool.begin()
            }
        }

        Shortcut {
            id: chamferKey
            sequence: root.keyFor("Chamfer")
            enabled: root.modelKeysOn && !chamferTool.open
            onActivated: {
                noteUse("Chamfer")
                filletTool.cancel()
                threadTool.cancel()
                chamferTool.begin()
            }
        }

        Shortcut {
            id: searchKey
            sequence: root.keyFor("Command Search")
            enabled: !root.textBoxFocused && !root.toolInUse && !search.open && !modeMenu.open && !planeMenu.open
            onActivated: search.toggle()
        }

        // Delete (or Backspace): constraints picked on their badges go first, and only them, so the
        // lines selected to reach those badges stay (owner, 2026-10-30); otherwise what's selected.
        Shortcut {
            sequences: ["Delete", "Backspace"]
            enabled: !keyBindingsWindow.open && sketch.active && !sketchTools.tool
                     && (sketchTools.pickedConstraints.length > 0 || selection.selected.some(p => p.kind.startsWith("sketch_")))
                     && !search.open && !modeMenu.open && !planeMenu.open && !dimInput.open
            onActivated: sketchTools.pickedConstraints.length ? sketchTools.deleteConstraints() : sketchTools.deleteSelected()
        }

        Shortcut {
            sequences: ["Delete", "Backspace"]
            enabled: root.deleteKeyReady
            onActivated: root.deleteKey()
        }

        Timer {
            id: pendingTextTimer
            interval: 60
            repeat: true
            property int tries: 0
            onTriggered: {
                const w = root.pendingText
                if (!w || ++tries > 40) {
                    stop()
                    tries = 0
                    root.pendingText = null
                    return
                }
                if (!(sketch.active && sketch.sketchId === w.sketch))
                    return
                stop()
                tries = 0
                root.pendingText = null
                sketchTools.cancel()
                selection.selected = [{ kind: "sketch_curve", index: w.curve, sketch: w.sketch }]
                selection.redraw()
                Qt.callLater(() => textEdit.focusFirst())
            }
        }

        Connections {
            target: doc
            function onEditFinished(r) {
                root.editSketches = []
                root.drawProfiles()
                root.drawSketches()
                selection.refreshIssues()
                if (r.cancelled)
                    return
                const marks = (r.red ? r.red + " red" : "") + (r.red && r.yellow ? ", " : "") + (r.yellow ? r.yellow + " yellow" : "")
                sketch.say("Made " + r.rebuilt + " later step" + (r.rebuilt === 1 ? "" : "s") + " again in " + r.seconds.toFixed(1) + " s"
                           + (marks ? " (" + marks + ": hover the marked steps in the Timeline)" : ""), marks ? 8000 : 0)
            }
            function onHistoryChanged() { selection.refreshIssues() }
            function onChanged() { selection.refreshIssues() }
        }

        Shortcut {
            id: undoKey
            sequence: root.keyFor("Undo")
            enabled: !keyBindingsWindow.open && !search.open && !modeMenu.open && !planeMenu.open && !dimInput.open && !toolOptions.typing
            onActivated: root.undoLast()
        }

        Shortcut {
            id: redoKey
            sequence: root.keyFor("Redo")
            enabled: undoKey.enabled
            onActivated: root.redoLast()
        }

        Shortcut {
            sequence: root.keyFor("Quit OmaMake")
            enabled: !keyBindingsWindow.open
            onActivated: Qt.quit()
        }

        // The history along the bottom (owner, 2026-10-29): the design's, or the open sketch's own.
        // The constraints on what's selected (SketchTools.badges): a point's in a row just below and
        // right of it, a line's in a row beside its middle, on the side that's up on screen.
        Item {
            anchors.fill: parent
            z: 8
            visible: root.openSketchShown && root.showConstraints
            Repeater {
                model: sketchTools.badges
                delegate: Row {
                    id: group
                    required property var modelData
                    readonly property var plane: sketch.plane
                    readonly property var look: theme
                    function screen(q) {
                        return root.toScreen(plane.origin.plus(plane.xAxis.times(q.u)).plus(plane.yAxis.times(q.v)))
                    }
                    readonly property point spot: {
                        root.viewTick
                        root.width
                        if (!plane)
                            return Qt.point(-100, -100)
                        if (modelData.at === "point") {
                            const p = screen(modelData)
                            return Qt.point(p.x + 9, p.y + 7)
                        }
                        const a = screen(modelData.a), b = screen(modelData.b)
                        let nx = -(b.y - a.y), ny = b.x - a.x
                        const len = Math.hypot(nx, ny) || 1
                        if (ny > 0) { nx = -nx; ny = -ny }       // the side that's up on screen
                        const gap = 14 + height / 2
                        return Qt.point((a.x + b.x) / 2 + nx / len * gap - width / 2,
                                        (a.y + b.y) / 2 + ny / len * gap - height / 2)
                    }
                    x: Math.round(spot.x)
                    y: Math.round(spot.y)
                    spacing: 3
                    Repeater {
                        model: group.modelData.badges
                        delegate: ConstraintBadge {
                            required property var modelData
                            theme: group.look
                            kind: modelData.kind
                            label: modelData.label
                            picked: modelData.picked
                            enabled: root.selConstraints || !!sketchTools.tool
                            onClicked: sketchTools.pickConstraint(modelData.id, modelData.label)
                        }
                    }
                }
            }
        }

        // The mark beside a spot on a line (SketchTools.glyph): a small triangle at a line's middle
        // (Midpoint), a small ring anywhere else along it (on the line), as the owner asked
        // (2026-10-30). Just above and right of the spot, so the point itself stays in view.
        Canvas {
            id: snapMark
            readonly property var mark: sketchTools.glyph
            readonly property point spot: {
                root.viewTick
                root.width
                const p = sketch.plane
                return mark && p ? root.toScreen(p.origin.plus(p.xAxis.times(mark.u)).plus(p.yAxis.times(mark.v))) : Qt.point(0, 0)
            }
            readonly property string kind: mark ? mark.kind : ""
            readonly property color ink: theme.accent
            visible: kind !== ""
            x: Math.round(spot.x + 7)
            y: Math.round(spot.y - 21)
            z: 9
            width: 14
            height: 14
            onKindChanged: requestPaint()
            onInkChanged: requestPaint()
            onPaint: {
                const c = getContext("2d")
                c.reset()
                c.fillStyle = ink
                c.strokeStyle = ink
                c.lineWidth = 2
                c.beginPath()
                if (kind === "midpoint") {
                    c.moveTo(7, 1.5)
                    c.lineTo(13, 12.5)
                    c.lineTo(1, 12.5)
                    c.closePath()
                    c.fill()
                } else if (kind === "online") {
                    c.arc(7, 7, 4.5, 0, Math.PI * 2)
                    c.stroke()
                }
            }
        }

        // What the drawing tool snapped to, beside the mouse ("Midpoint of Line3", "Horizontal"…).
        Rectangle {
            visible: sketchTools.snapLabel !== ""
            x: sketchTools.mouse.x + 16
            y: sketchTools.mouse.y + 18
            z: 9
            width: snapText.implicitWidth + 16
            height: 22
            radius: 11
            color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.95)
            border.color: theme.accent
            Text {
                id: snapText
                anchors.centerIn: parent
                text: sketchTools.snapLabel
                color: theme.textPrimary
                font.pixelSize: 12
            }
        }

        ExtrudeTool {
            id: extrudeTool
            anchors.fill: parent
            theme: theme
            selection: selection
            previewA: extrudePreviewA
            previewB: extrudePreviewB
            regionMask: cutMask
            onArrowHeldChanged: if (arrowHeld > 0) selection.clearHover()
            wireA: extrudeWireA
            cutFaces: cutResultFaces
            cutEdges: cutResultEdges
            wireB: extrudeWireB
            project: p => root.toScreen(p)
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
        }

        // Revolve (GB-098): Extrude's look and Extrude's path (Document::extrudeInBackground with spec.kind "revolve").
        RevolveTool {
            id: revolveTool
            anchors.fill: parent
            theme: theme
            selection: selection
            previewA: revolvePreview
            wireA: revolveWire
            project: p => root.toScreen(p)
            // A shown sketch's line (a construction line too) under the pointer: the axis (sketch lines aren't
            // picked in Model mode otherwise).
            lineAt: (x, y) => {
                const r = selection.rayAt(x, y), k = selection.perPixel()
                for (const id of selection.profileSketches) {
                    const hit = doc.pickSketch(id, r.origin, r.direction, k * 8, selection.edgePixels * k, 13)
                    if (hit.kind === "sketch_line")
                        return { kind: "sketch_line", sketch: id, index: hit.index }
                }
                return null
            }
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
            onArrowHeldChanged: if (arrowHeld > 0) selection.clearHover()
        }

        // Construction planes (owner, 2026-11-19): every Construct-menu plane, one dialog.
        PlaneTool {
            id: planeTool
            anchors.fill: parent
            theme: theme
            selection: selection
            project: p => root.toScreen(p)
            // A shown sketch's point, line, arc or curve under the pointer (sketch parts aren't picked in Model mode otherwise).
            sketchAt: (x, y) => {
                const r = selection.rayAt(x, y), k = selection.perPixel()
                for (const id of selection.profileSketches) {
                    const hit = doc.pickSketch(id, r.origin, r.direction, selection.sketchPointPixels * k, selection.edgePixels * k, 15)
                    if (hit.kind)
                        return { kind: hit.kind, sketch: id, index: hit.index }
                }
                return null
            }
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
            onArrowHeldChanged: if (arrowHeld > 0) selection.clearHover()
        }

        DxfTool {
            id: dxfTool
            anchors.fill: parent
            theme: theme
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
            onExportRequested: (id, way) => root.exportDxf(id, way)
            toScreen: p => root.toScreen(p)
            rayAt: (x, y) => selection.rayAt(x, y)
            viewForward: () => camera.forward
            lookAlong: (d, around) => navigation.lookAlong(d, around)
            rollTo: (d, about) => navigation.rollTo(d, about)
            viewRoll: navigation.roll
            levelDegrees: sketchTools.levelDegrees
            showHover: part => { selection.hovered = part; selection.redraw() }
            hitOrigin: (x, y) => { const r = selection.rayAt(x, y), k = selection.perPixel(); return originShapes.hitAt(r.origin, r.direction, selection.pointPixels * k, selection.edgePixels * k) }
            pickPart: (id, x, y) => {   // a point, line, arc or curve of the sketch, else a closed area of it, under the pointer
                const r = selection.rayAt(x, y), k = selection.perPixel()
                const hit = doc.pickSketch(id, r.origin, r.direction, selection.sketchPointPixels * k, selection.edgePixels * k, 15)
                if (hit.kind)
                    return { kind: hit.kind, sketch: id, index: hit.index }
                const area = doc.pickProfile([id], r.origin, r.direction)
                return area.kind ? { kind: "profile", sketch: id, index: area.index, u: area.u, v: area.v } : null
            }
            pickLine: (id, x, y) => { const r = selection.rayAt(x, y), k = selection.perPixel(), hit = doc.pickSketch(id, r.origin, r.direction, k * 8, selection.edgePixels * k, 13); return hit.kind === "sketch_line" ? hit.index : 0 }   // 13: lines, construction, projected (no points)
            viewTick: root.viewTick
        }

        // Export STEP's pick (GB-082): what to export, a body or a component; then the file picker.
        StepTool {
            id: stepTool
            anchors.fill: parent
            theme: theme
            selection: selection
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
            onExportRequested: (bodies, name) => root.exportBody(bodies, name)
            // Another tool or a sketch taking over ends it (they set the view's clicks for themselves).
            readonly property bool otherTool: extrudeTool.open || revolveTool.open || planeTool.open || dxfTool.open || chamferTool.open || filletTool.open || threadTool.open || sketch.active || sketch.picking
            onOtherToolChanged: if (otherTool) cancel()
        }

        // Model Chamfer and Model Fillet: one tool (EdgeTool.qml), one at a time, sharing the preview's meshes.
        EdgeTool {
            id: chamferTool
            feature: "chamfer"
            anchors.fill: parent
            theme: theme
            selection: selection
            previewFaces: chamferFaces
            previewEdges: chamferEdges
            project: p => root.toScreen(p)
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
        }

        EdgeTool {
            id: filletTool
            feature: "fillet"
            anchors.fill: parent
            theme: theme
            selection: selection
            previewFaces: chamferFaces
            previewEdges: chamferEdges
            project: p => root.toScreen(p)
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
        }

        // Thread (Hole/Thread phase 2): the same preview meshes and pipeline as Chamfer and Fillet.
        ThreadTool {
            id: threadTool
            anchors.fill: parent
            askFirst: (title, text, then) => askFirstPopup.ask(title, text, then)
            belowCube: viewCube.y + viewCube.height
            theme: theme
            selection: selection
            viewForward: () => camera.forward
            previewFaces: chamferFaces
            previewEdges: chamferEdges
            previewSkin: threadPreviewSkin
            fadeMs: root.fadeMs
            z: 35
            onSay: (text, ms) => sketch.say(text, ms)
        }

        FrameAnimation {
            running: root.previewTakingSet >= 0
            onTriggered: {
                if (root.previewTakenPieces < root.previewTakingCount) {
                    ++root.previewTakenPieces         // drawn (tiny) next frame: the card takes that piece in
                    return
                }
                root.previewShownPieces = root.previewTakingCount
                root.previewShownSet = root.previewTakingSet
                root.previewTakingSet = -1
                root.previewTakenPieces = 0
                if (frameMeter.on) console.log("preview pieces shown: " + root.previewShownPieces)
                doc.previewPiecesShown(root.previewShownSet)
            }
        }

        Connections {
            target: doc
            function onModelHandingChanged() { if (!doc.modelHanding) root.previewHeld = false }
            function onPreviewPiecesReady(set, count) {
                root.previewTakenPieces = 0
                root.previewTakingCount = count
                root.previewTakingSet = set
            }
            function onPreviewSingle() { root.previewShownSet = -1; root.previewTakingSet = -1; root.previewTakenPieces = 0 }
            // A sketch's areas worked out in the background after opening a file (Document::workOutAreasLater)
            function onAreasReady() { root.drawProfiles() }
            // Load's homing, once the opened file's bodies are drawn (it can't frame them before); only for Load.
            function onOpenMeshLanded() { if (root.homeWhenDrawn) { root.homeWhenDrawn = false; navigation.home() } }
        }

        Binding { target: doc; property: "chamferPreviewShown"; value: root.edgePreviewShown }

        // Frame times on screen (OMAMAKE_FRAME_METER=1 only, for measuring: src/view/framemeter.h); not made at all otherwise.
        Loader {
            active: frameMeter.on
            z: 1000
            x: 8
            y: 8
            sourceComponent: Rectangle {
                color: "#c0000000"
                radius: 4
                width: meterText.implicitWidth + 12
                height: meterText.implicitHeight + 8
                Text {
                    id: meterText
                    x: 6
                    y: 4
                    color: "white"
                    font.family: "monospace"
                    font.pixelSize: 12
                    text: frameMeter.line
                }
            }
        }

        // Work counts (OMAMAKE_FRAME_TEST=counts, test only, 2026-11-25): what the main view asked the graphics card for in
        // its last frame (draw calls, vertices, render passes, pixels), every second, plus each pass's own share when the
        // passes change. Counts don't drift with the VM's shared graphics as times do; collecting them costs a little, so
        // timed runs leave it off.
        Timer {
            running: frameMeter.test.includes("counts")
            repeat: true
            interval: 1000
            property string passes: ""
            property string meshes: ""
            onTriggered: {
                const s = view.renderStats
                s.extendedDataCollectionEnabled = true
                const px = Math.round(view.width * Screen.devicePixelRatio) * Math.round(view.height * Screen.devicePixelRatio)
                console.log("work: draws " + s.drawCallCount + " vertices " + s.drawVertexCount + " passes " + s.renderPassCount +
                            " pipelines " + s.pipelineCount + " pixels " + px + " mesh MB " + (s.meshDataSize / 1048576).toFixed(1) +
                            " image MB " + (s.imageDataSize / 1048576).toFixed(1) + " gpu mem MB " + (s.vmemUsedBytes / 1048576).toFixed(1))
                if (s.renderPassDetails !== passes) {
                    passes = s.renderPassDetails
                    console.log("work passes:\n" + passes)
                }
                if (s.meshDetails !== meshes) {
                    meshes = s.meshDetails
                    console.log("work meshes:\n" + meshes)
                }
            }
        }

        KeyBindingsWindow {
            id: keyBindingsWindow
            objectName: "keyBindingsWindow"
            theme: theme
            fadeMs: root.fadeMs
            z: 40
            bindables: root.bindables
            reserved: root.keysReserved
            onChangeBinding: (id, keys) => root.setBinding(id, keys)
            onRestoreDefaults: root.restoreDefaultKeys()
            onClosed: enterKey.forceActiveFocus()      // the keys back to the window (its search box had them)
        }

        ThreadWindow {
            id: threadWindow
            theme: theme
            fadeMs: root.fadeMs
            z: 40
        }

        ParametersWindow {
            id: parametersWindow
            theme: theme
            fadeMs: root.fadeMs
            z: 40
            onSay: text => sketch.say(text)
            onImportRequested: {
                parameterImportDialog.currentFolder = doc.filePath ? "file://" + doc.filePath.substring(0, doc.filePath.lastIndexOf("/")) : saveFolder
                dialogLook.setDark(!theme.light)
                parameterImportDialog.open()
            }
            onExportRequested: {
                parameterExportDialog.currentFolder = doc.filePath ? "file://" + doc.filePath.substring(0, doc.filePath.lastIndexOf("/")) : saveFolder
                parameterExportDialog.selectedFile = parameterExportDialog.currentFolder + "/Parameters.ods"
                dialogLook.setDark(!theme.light)
                parameterExportDialog.open()
            }
        }

        // Parameters as spreadsheets (owner, t95u/t96u): OpenDocument first, CSV for Fusion 360.
        FileDialog {
            id: parameterImportDialog
            title: "Import Parameters"
            fileMode: FileDialog.OpenFile
            nameFilters: ["Spreadsheets (*.ods *.csv *.xlsx)", "OpenDocument spreadsheet (*.ods)", "CSV (Fusion 360) (*.csv)", "Excel (*.xlsx)"]
            onAccepted: parametersWindow.importFrom(selectedFile.toString())
        }

        // Picking the other file type in the dialog changes the ending of the name shown.
        Connections {
            target: parameterExportDialog.selectedNameFilter
            function onIndexChanged() {
                const name = parameterExportDialog.selectedFile.toString()
                const want = parameterExportDialog.selectedNameFilter.index === 1 ? ".csv" : ".ods"
                if (/\.(ods|csv)$/i.test(name) && !name.toLowerCase().endsWith(want))
                    parameterExportDialog.selectedFile = name.replace(/\.(ods|csv)$/i, want)
            }
        }

        FileDialog {
            id: parameterExportDialog
            title: "Export Parameters"
            fileMode: FileDialog.SaveFile
            nameFilters: ["OpenDocument spreadsheet (*.ods)", "CSV for Fusion 360 (*.csv)"]
            defaultSuffix: "ods"
            onAccepted: {
                let path = selectedFile.toString()
                if (!/\.(ods|csv)$/i.test(path))
                    path += selectedNameFilter.index === 1 ? ".csv" : ".ods"
                parametersWindow.exportTo(path)
            }
        }

        DimensionInput {
            id: dimInput
            theme: theme
            z: 10
            onCancelled: sketchTools.dimLine = 0
        }

        HistoryTimeline {
            id: historyTimeline
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.bottom: parent.bottom
            width: parent.width - 160
            theme: theme
            history: doc.history
            future: doc.future
            totalSteps: doc.presentCount + doc.future.length
            presentCount: doc.presentCount
            // What can be scrubbed to (owner, 2026-11-07: a translucent fill, newest to oldest, while it's worked out):
            // in a sketch, the history from doc.sketchReadyFrom on (and this opening's own steps, always).
            readyCount: sketch.active ? doc.sketchReadyFrom : doc.modelReadyFrom
            readyDone: sketch.active ? doc.sketchWalkDone : doc.modelBuildDone
            builtCount: sketch.active ? -1 : Math.max(doc.modelBuiltTo, doc.modelBuildingTo)   // the progress fill follows the rebuild itself (GB-062)
            marker: rewind.pos
            markerEnabled: !extrudeTool.open && !revolveTool.open && !planeTool.open && !chamferTool.open && !filletTool.open && !threadTool.open && !sketchTools.tool && !doc.working && !doc.editing
            frozen: markerHeld || settling.running
            onMarkerDragged: position => rewind.goTo(position)
            onMarkerDropped: rewind.settle()
            sketchId: sketch.active ? sketch.sketchId : 0
            onSketchEditRequested: id => root.editSketch(id)
            onEditRequested: step => root.editStep(step)
            onIssueHovered: step => selection.issueHover = step
            onBreakLinkRequested: (sketchId, link) => { breakAsk.sketchId = sketchId; breakAsk.link = link; breakAsk.shown = true }
            onDeleteStepRequested: step => root.deleteBy(() => doc.deleteStep(step))     // GB-106
            onPickedStepChanged: if (pickedStep >= 0) browserTree.selectedKey = ""
        }

        // The Timeline's marker (owner, 2026-11-07; history/2026-11-07_timeline-rewind.md): where it is (in the
        // design row's items, in between while dragged), and the design following it. Going over an item
        // takes it back (or puts it back) at once, as Ctrl+Z / Ctrl+Y do, with nothing built again.
        QtObject {
            id: rewind
            property real pos: 0
            property bool moving: false      // the design is being moved by the marker (not Ctrl+Z, a new step...)
            property real glide: 0           // where the settle animation has got to
            // Part way across an extrude: how far it is built (0 none, 1 all), and the split's place in the
            // scene (Y up): the extrude's plane and direction, and how far from it the split is.
            property real built: 0
            property var step: null          // doc.rewindStep for item `stepItem`
            property int stepItem: -1
            property vector3d origin: Qt.vector3d(0, 0, 0)
            property vector3d axis: Qt.vector3d(0, 1, 0)
            property vector3d xDir: Qt.vector3d(1, 0, 0)
            property vector3d yDir: Qt.vector3d(0, 0, -1)
            property vector4d box: Qt.vector4d(-1e9, 1e9, -1e9, 1e9)
            property real spanLow: 0          // the extrude's span along its axis, mm (negative: below its plane)
            property real spanHigh: 0
            readonly property real reach: spanHigh - spanLow
            readonly property real low: built * spanLow
            readonly property real high: built * spanHigh
            readonly property real glowWidth: Math.max(0.3, reach * 0.04)
            readonly property bool showing: built > 0 && built < 1 && stepItem >= 0 && reach > 0 && !framesStep
            // Part way across an Extrude, Chamfer or Fillet (GB-057 pt159u, GB-058 pt160u: "represent the actual object
            // in real time, in real space"): the step grown to `built` as real solids (frames off the main thread,
            // Document::rewindFramesBegin). The plane split above is left for the other steps.
            property bool framesStep: false
            property int frameShown: 0         // the frame drawn (0: none, the design as it is shows)
            readonly property bool framesShowing: built > 0 && built < 1 && stepItem >= 0 && framesStep && frameShown > 0
            function showFrame() {
                frameShown = framesStep && built > 0 && built < 1 ? doc.rewindFramesShow(built, rewindFrameFaces, rewindFrameEdges) : 0
            }
            onBuiltChanged: {
                if (framesStep)
                    showFrame()
                planeTweens = planeSpec && built > 0 && built < 1 ? tweenPlane(built) : []
            }
            // Part way across a construction plane (owner, 2026-11-19): the plane grows out of what it was made from, in
            // real space, eased as a sketch step is: Offset slides out of its face or plane; At Angle swings about its
            // hinge from 0°; Tangent rolls round its face from 0°; Along Path slides along the path from its start;
            // Perpendicular stands up from its face; Midplane: a copy leaves each of its two planes and they meet in the
            // middle; Two Edges, Three Points and Tangent At Point fade in where they are. Always the plane's own size.
            property var planeSpec: null       // the step's spec (Document::rewindStep), null for other steps
            property var planeFinal: null      // where it ends (Document::planeFrame, the design as it was before it)
            property var planeTweens: []       // the frames drawn now (ConstructionPlanes.tweens), each with an opacity
            function tweenPlane(f) {
                const s = planeSpec, F = planeFinal
                if (!F || !F.ok)
                    return []
                const e = f * f * (3 - 2 * f)
                const fadeIn = Math.min(1, f / 0.3)
                const sized = (fr, op) => fr && fr.ok ? Object.assign({}, fr, { half: F.half, opacity: op }) : null
                const scaled = changes => sized(doc.planeFrame(Object.assign({}, s, changes)), fadeIn)
                // The plane a reference lies on: a face's own (curved too: touching where it was clicked), else the plane.
                const sourceOf = r => doc.planeFrame(r.kind === "face" ? { method: "tangent_at_point", refs: [r] }
                                                                      : { method: "offset", refs: [r], distance: 0 })
                const out = (() => {
                    switch (s.method) {
                    case "offset":
                        return [s.extent === "object" ? between(sourceOf(s.refs[0]), F, e, fadeIn) : scaled({ distance: s.distance * e })]
                    case "angle":
                        return [scaled({ angle: s.angle * e, offset: (s.offset || 0) * e })]
                    case "tangent":
                        return [scaled({ angle: (s.angle || 0) * e })]
                    case "along_path": {
                        const pts = ["point", "origin_point", "sketch_point"]
                        const refs = s.extent === "object" && pts.includes(s.refs[s.refs.length - 1].kind) ? s.refs.slice(0, -1) : s.refs
                        return [F.along === undefined ? sized(F, e) : scaled({ extent: "absolute", refs: refs, distance: F.along * e })]
                    }
                    case "perpendicular":
                        return [between(sourceOf(s.refs[0]), F, e, fadeIn)]
                    case "midplane": {
                        const op = fadeIn * (1 - 0.5 * e)        // two copies meeting look like the one plane
                        return [between(sourceOf(s.refs[0]), F, e, op), between(sourceOf(s.refs[1]), F, e, op)]
                    }
                    }
                    return [sized(F, e)]
                })()
                return out.filter(x => !!x)
            }
            // From the plane S to the plane F at e (0 on S, 1 on F): parallel, straight across; else turned about the
            // line they meet on. F's own size and axes all the way.
            function between(S, F, e, op) {
                if (!S || !S.ok)
                    return Object.assign({}, F, { opacity: e })
                const nF = F.normal
                let nS = S.normal
                if (nS.dotProduct(nF) < 0)
                    nS = nS.times(-1)
                const d = nS.crossProduct(nF), sin = d.length()
                if (sin < 1e-6) {
                    const start = F.origin.minus(nF.times(F.origin.minus(S.origin).dotProduct(nF)))
                    return Object.assign({}, F, { origin: start.plus(F.origin.minus(start).times(e)), opacity: op })
                }
                const k = d.normalized(), theta = Math.atan2(sin, nS.dotProduct(nF))
                // A point on the line both planes share.
                const h1 = nS.dotProduct(S.origin), h2 = nF.dotProduct(F.origin), c = nS.dotProduct(nF)
                const q0 = nS.times(h1 - h2 * c).plus(nF.times(h2 - h1 * c)).times(1 / (1 - c * c))
                const q = q0.plus(k.times(F.origin.minus(q0).dotProduct(k)))
                const a = -(1 - e) * theta, ca = Math.cos(a), sa = Math.sin(a)
                const turn = v => v.times(ca).plus(k.crossProduct(v).times(sa)).plus(k.times(k.dotProduct(v) * (1 - ca)))
                return Object.assign({}, F, { origin: q.plus(turn(F.origin.minus(q))), normal: turn(nF), xAxis: turn(F.xAxis),
                                              yAxis: turn(F.yAxis), opacity: op })
            }
            function prepare(k) {
                if (stepItem === k)
                    return
                stepItem = k
                const n = historyTimeline.countAt(k + 1) - historyTimeline.countAt(k)
                const st = doc.rewindStep(n)
                step = st
                planeSpec = st.type === "construction_plane" && st.spec ? st.spec : null
                planeFinal = planeSpec ? doc.planeFrame(planeSpec) : null
                planeTweens = []
                framesStep = doc.rewindFramesBegin(n)
                if (!st.axis) {
                    spanLow = 0
                    spanHigh = 0
                    return
                }
                const toScene = v => Qt.vector3d(v.x, v.z, -v.y)      // engine (Z up) to the scene (Y up)
                origin = toScene(st.origin)
                axis = toScene(st.axis)
                if (st.box) {
                    xDir = toScene(st.xAxis)
                    yDir = toScene(st.yAxis)
                    box = Qt.vector4d(st.box[0], st.box[1], st.box[2], st.box[3])
                } else {
                    box = Qt.vector4d(-1e9, 1e9, -1e9, 1e9)
                }
                spanLow = st.low
                spanHigh = st.high
                doc.fillBodies(afterFaces, afterEdges, st.after)
            }
            Component.onCompleted: Qt.callLater(() => pos = historyTimeline.presentItems)
            onGlideChanged: if (settling.running) goTo(glide)
            // In a sketch (its own row): part way across a step, the sketch is drawn part way to how that step
            // leaves it (Document::setSketchTween), eased so it starts and lands gently.
            readonly property bool inSketch: historyTimeline.sketchId !== 0
            property bool sketchBetween: false
            function drawBetween(k, f) {
                const n = k >= 0 ? historyTimeline.countAt(k + 1) - historyTimeline.countAt(k) : 0
                const e = f * f * (3 - 2 * f)
                const was = sketchBetween
                sketchBetween = k >= 0 && doc.setSketchTween(historyTimeline.sketchId, n, e)
                if (sketchBetween || was) {
                    root.drawSketches()
                    root.drawProfiles()
                    root.refreshDimensions()
                }
            }
            // A sketch opened again (owner, 2026-11-07: the marker moves over all its steps): before this
            // opening the document stays where it is and the sketch is only drawn as it was
            // (Document::prepareSketchPast, worked out once per opening and history).
            property int pastFor: 0
            property int pastAt: -1
            property int pastReady: -1        // doc.sketchReadyFrom when it was worked out
            property int pastCount: 0         // how many of the newest gaps before this opening are known
            property bool pastShowing: false
            // The first gap the marker can go to: before this opening, as far back as the background walk has got.
            readonly property int firstReady: inSketch ? historyTimeline.firstMovable + 1 - Math.max(1, pastCount) : 0
            function preparePast() {
                const live = historyTimeline.firstMovable
                if (!inSketch || live === 0) {
                    pastCount = 0
                    return
                }
                if (pastFor === historyTimeline.sketchId && pastAt === historyTimeline.countAt(live) && pastReady === doc.sketchReadyFrom)
                    return
                const counts = []
                for (let k = 0; k <= live; ++k)
                    counts.push(historyTimeline.countAt(k))
                pastFor = historyTimeline.sketchId
                pastAt = historyTimeline.countAt(live)
                pastReady = doc.sketchReadyFrom
                pastCount = doc.prepareSketchPast(pastFor, counts)
            }
            function clearPast() {
                pastFor = 0
                pastAt = -1
                pastReady = -1
                pastCount = 0
                if (pastShowing) {
                    pastShowing = false
                    doc.showSketchPast(0, -1, 0)
                    root.drawSketches()
                    root.drawProfiles()
                    root.refreshDimensions()
                }
            }
            // Leaving the sketch: its steps behind the marker come back first.
            function sketchToEnd() {
                if (!inSketch)
                    return
                settling.stop()
                clearPast()
                const end = historyTimeline.countAt(historyTimeline.items.length)
                if (doc.presentCount < end) {
                    moving = true
                    doc.rewindTo(end, true)
                    moving = false
                }
                drawBetween(-1, 0)
                pos = historyTimeline.presentItems
            }
            function goTo(p) {
                const n = historyTimeline.items.length
                const live = historyTimeline.firstMovable
                if (inSketch && p < live)
                    preparePast()
                p = Math.max(inSketch ? Math.min(live, firstReady) : historyTimeline.readyItem, Math.min(n, p))
                if (inSketch && p < live) {
                    // Before this opening: the document at its start, the sketch drawn as it was.
                    const start = historyTimeline.countAt(live)
                    if (doc.presentCount !== start) {
                        moving = true
                        doc.rewindTo(start, true)
                        moving = false
                    }
                    pos = p
                    const j = Math.floor(p), f = p - j
                    sketchBetween = false
                    doc.setSketchTween(0, 0, 0)
                    pastShowing = doc.showSketchPast(historyTimeline.sketchId, j, f * f * (3 - 2 * f))
                    root.drawSketches()
                    root.drawProfiles()
                    root.refreshDimensions()
                    return
                }
                if (pastShowing) {
                    pastShowing = false
                    doc.showSketchPast(0, -1, 0)
                    root.drawSketches()
                    root.drawProfiles()
                    root.refreshDimensions()
                }
                const k = Math.min(n, Math.floor(p))
                const want = historyTimeline.countAt(k)
                if (doc.presentCount !== want) {
                    moving = true
                    const got = doc.rewindTo(want, inSketch)
                    moving = false
                    if (got !== want) {
                        // Stopped at a step that can't be taken back or put back: the marker stays there.
                        let at = 0
                        while (at < n && historyTimeline.countAt(at) < got)
                            ++at
                        p = at
                    }
                    stepItem = -1            // the design moved: the next step's shapes are another's
                }
                pos = p
                const f = p - Math.floor(p)
                if (inSketch) {
                    drawBetween(f > 0 && Math.floor(p) < n && doc.presentCount === historyTimeline.countAt(Math.floor(p)) ? Math.floor(p) : -1, f)
                    return
                }
                if (f > 0 && Math.floor(p) < n && doc.presentCount === historyTimeline.countAt(Math.floor(p))) {
                    prepare(Math.floor(p))
                    built = f
                } else {
                    built = 0
                }
            }
            function settle() {
                settling.stop()
                glide = pos
                settling.to = Math.round(pos)
                settling.start()
            }
        }

        NumberAnimation {
            id: settling
            target: rewind
            property: "glide"
            duration: 140
            easing.type: Easing.OutCubic
        }

        // Ctrl+Z, Ctrl+Y, a new step, a file opened: the marker goes to where the design now is. So it does
        // when the row changes under it (a sketch opened or left, a run of moves opened out or folded).
        Connections {
            target: doc
            function onRewindFrameReady() { rewind.showFrame() }
            function onHistoryChanged() {
                if (!rewind.moving && !historyTimeline.markerHeld && !settling.running) {
                    rewind.stepItem = -1
                    rewind.built = 0
                    rewind.clearPast()
                    Qt.callLater(() => rewind.pos = historyTimeline.presentItems)   // once the Timeline has the new history
                }
            }
        }

        Connections {
            target: historyTimeline
            function onItemsChanged() {
                // Resting on a sketch's earlier steps (only drawn as they were) it stays where it is.
                if (!rewind.moving && !historyTimeline.frozen && !rewind.pastShowing)
                    Qt.callLater(() => { if (!historyTimeline.frozen && !rewind.pastShowing) rewind.pos = historyTimeline.presentItems })
            }
            function onFrozenChanged() { doc.holdLive(historyTimeline.frozen && rewind.inSketch) }
        }

        Connections {
            target: sketch
            function onLeaving() { rewind.sketchToEnd() }
        }

        NumberAnimation {
            id: liveGlide
            target: root
            property: "liveT"
            from: 0
            to: 1
            duration: 220
            easing.type: Easing.OutCubic
        }

        // "Break the link?" (owner, 2026-11-01): the app's own yes / no, in the theme. Asked after
        // Break Link in the timeline is clicked; Yes adds a step to the sketch's history.
        Item {
            id: breakAsk
            property int sketchId: 0
            property int link: 0
            property bool shown: false
            anchors.fill: parent
            z: 90
            opacity: shown ? 1 : 0
            visible: opacity > 0
            focus: shown
            Behavior on opacity { NumberAnimation { duration: 150 } }
            function answer(yes) {
                shown = false
                if (!yes)
                    return
                const r = doc.breakLink(sketchId, link)
                sketch.say(r.summary || r.why)
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }          // nothing behind it can be clicked
            }
            Rectangle {
                anchors.centerIn: parent
                width: 360
                height: askText.implicitHeight + askSub.implicitHeight + 98
                radius: 12
                color: theme.panelBg
                border.color: theme.borderStrong
                Text {
                    id: askText
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: "Do you want to break the link for this projected geometry?"
                    color: theme.textPrimary
                    font.pixelSize: 14
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    id: askSub
                    x: 22
                    y: askText.y + askText.implicitHeight + 8
                    width: parent.width - 44
                    text: "It stays on the sketch as ordinary geometry and stops following where it came from. Ctrl+Z puts the link back."
                    color: theme.textSecondary
                    font.pixelSize: 12
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "No", yes: false }, { label: "Yes, break it", yes: true }]
                        delegate: Rectangle {
                            required property var modelData
                            width: modelData.yes ? 120 : 70
                            height: 32
                            radius: 8
                            color: area.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: modelData.yes ? theme.danger : theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: parent.modelData.yes ? theme.danger : theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: area
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: breakAsk.answer(parent.modelData.yes)
                            }
                        }
                    }
                }
            }
        }

        // The flame (GB-106, owner's words): asked first; Yes deletes it from the whole project (Ctrl+Z puts it back).
        Item {
            id: deleteAsk
            objectName: "deleteAsk"
            property string key: ""
            property bool shown: false
            anchors.fill: parent
            z: 90
            opacity: shown ? 1 : 0
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 150 } }
            function answer(yes) {
                shown = false
                if (yes)
                    root.deleteBy(() => doc.obliterate(key))
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }          // nothing behind it can be clicked
            }
            Rectangle {
                anchors.centerIn: parent
                width: 380
                height: deleteText.implicitHeight + 90
                radius: 12
                color: theme.panelBg
                border.color: theme.borderStrong
                Text {
                    id: deleteText
                    objectName: "deleteAskText"
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: deleteAsk.shown || deleteAsk.opacity > 0
                          ? "Are you sure you want to remove " + doc.kindWord(deleteAsk.key) + " " + doc.nameOf(deleteAsk.key)
                            + " from the project? It has a high risk of causing wider breakages with other parts." : ""
                    color: theme.textPrimary
                    font.pixelSize: 14
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "No", yes: false }, { label: "Yes", yes: true }]
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "deleteAsk " + modelData.label
                            width: 70
                            height: 32
                            radius: 8
                            color: deleteArea.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: modelData.yes ? theme.danger : theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: parent.modelData.yes ? theme.danger : theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: deleteArea
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: deleteAsk.answer(parent.modelData.yes)
                            }
                        }
                    }
                }
            }
        }

        // What the mesh is (owner, 2026-11-10, round 4: "faceted holes and corners are almost never intended,
        // so ask"), asked when Fit Curved Surfaces is run (owner, 2026-11-12: part of Fit, not of importing),
        // in the "Break the link?" box's look. First: is it Low Poly styled (its facets are the look: Fit
        // joins near-same-angle ones into flats and fits no curves)? If not: was it exported at a low
        // resolution, a coarse mesh (Fit then takes a corner's curve from as few as 2 facets, and a whole hole
        // or boss from 10 facets round it, fewer staying flat)? Worded as the export's coarseness, not the
        // model's style (owner, round 6). The answer goes in the fit's step; Esc fits nothing.
        Item {
            id: meshAsk
            objectName: "meshAsk"
            property int step: 0            // 0: Low Poly?  1: low resolution?
            property bool shown: false
            property var redoing: null      // the fit step being redone, if asked for a redo
            anchors.fill: parent
            z: 90
            opacity: shown ? 1 : 0
            visible: opacity > 0
            focus: shown
            Behavior on opacity { NumberAnimation { duration: 150 } }
            function ask(redo) {
                redoing = redo || null
                step = 0
                shown = true
            }
            function answer(yes) {
                if (step === 0 && !yes) {
                    step = 1
                    return
                }
                shown = false
                const style = step === 0 ? "low_poly" : yes ? "low_res" : "detailed"
                const redo = redoing
                redoing = null
                if (redo && style === (redo.style || "detailed"))
                    root.redoNow(redo)
                else if (redo)      // fitted again with other answers: the bodies it fitted before (none named: the newest)
                    doc.fitSurfaces(style, (redo.fits || []).map(f => f.from))
                else
                    doc.fitSurfaces(style, root.fitBodies)
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }          // nothing behind it can be clicked
            }
            Rectangle {
                anchors.centerIn: parent
                width: 360
                // Fixed to the taller of its two questions, so the box doesn't change size between them.
                height: 196
                radius: 12
                color: theme.panelBg
                border.color: theme.borderStrong
                Text {
                    id: meshAskText
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: (meshAsk.shown && doc.fitName(meshAsk.redoing ? [] : root.fitBodies) ? "Fit " + doc.fitName(meshAsk.redoing ? [] : root.fitBodies) + "\n" : "") + (meshAsk.step === 0 ? "Is this a Low Poly styled model?"
                                             : "Was it exported at a low resolution (a coarse mesh)?")
                    color: theme.textPrimary
                    font.pixelSize: 14
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    x: 22
                    y: meshAskText.y + meshAskText.implicitHeight + 8
                    width: parent.width - 44
                    text: meshAsk.step === 0
                          ? "Yes: its flat facets are the look. Facets at nearly the same angle are joined into one flat, and it isn't fitted to curves."
                          : "This is about how finely the file was exported, not the model's style. Yes: its round holes and corners came out as a few flat facets each. Fit then rounds a corner from two facets, and a hole from 10 facets round it."
                    color: theme.textSecondary
                    font.pixelSize: 12
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "Yes", yes: true }, { label: "No", yes: false }]   // Yes first, as most apps (owner, 2026-12-07)
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "meshAsk" + modelData.label
                            width: 70
                            height: 32
                            radius: 8
                            color: meshArea.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: meshArea
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: meshAsk.answer(parent.modelData.yes)
                            }
                        }
                    }
                }
            }
        }

        // GB-089 (owner, 2026-11-16): the memory guard's popup. Heavy work ran the system's free memory under 15 %
        // (src/document/recovery.cpp): every job has been told to stop, the design is in its recovery file, and OmaMake
        // closes itself 3 s after this shows, before the system's out-of-memory killer would (that took the whole
        // desktop session once). In the "Fit" questions' look; nothing behind it can be clicked.
        Item {
            id: memoryStop
            objectName: "memoryStop"
            property string message: ""
            property string detail: ""
            property bool shown: false
            anchors.fill: parent
            z: 1000
            visible: shown
            function show(text, more) {
                message = text
                detail = more
                shown = true
                recovery.acknowledge()
                memoryClose.start()
            }
            Timer {
                id: memoryClose
                interval: 3000
                onTriggered: recovery.closeNow()
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.45)
                MouseArea { anchors.fill: parent }
            }
            Rectangle {
                anchors.centerIn: parent
                width: 400
                height: memoryText.implicitHeight + memoryDetail.implicitHeight + 64
                radius: 12
                color: theme.panelBg
                border.color: theme.danger
                border.width: 1.5
                Text {
                    id: memoryText
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: memoryStop.message
                    color: theme.textPrimary
                    font.pixelSize: 15
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    id: memoryDetail
                    x: 22
                    y: memoryText.y + memoryText.implicitHeight + 10
                    width: parent.width - 44
                    text: memoryStop.detail
                    color: theme.textSecondary
                    font.pixelSize: 12
                    wrapMode: Text.WordWrap
                }
            }
        }

        // Owner, 2026-11-21: memory ran out, the work was stopped and OmaMake stays open. The window says what happened,
        // how much memory OmaMake itself is using, and how much of it is only kept for Undo, Redo and the Timeline (written
        // to disk while this shows: Document::memoryReport). OK moves that to disk (read back by itself when needed) and
        // carries on, the open tool's preview starting again at once; Cancel closes the open tool without applying it.
        // For any tool, not only Thread. Nothing behind it can be clicked while it shows.
        Item {
            id: memoryAborted
            objectName: "memoryAborted"
            property string message: ""
            property string detail: ""
            property bool shown: false
            property var report: ({})
            property var tool: null
            readonly property var tools: [[extrudeTool, "Extrude"], [revolveTool, "Revolve"], [planeTool, "Construction Plane"],
                                          [chamferTool, "Chamfer"], [filletTool, "Fillet"], [threadTool, "Thread"],
                                          [dxfTool, "DXF Export"], [stepTool, "STEP Import"]]
            property string toolName: ""
            anchors.fill: parent
            z: 999
            visible: shown
            function mb(v) { return Math.round(v).toLocaleString(Qt.locale("en_US"), "f", 0) + " MB" }
            function show(text, more) {
                message = text
                detail = more
                tool = null
                toolName = ""
                for (const t of tools)
                    if (t[0] && t[0].open) {
                        tool = t[0]
                        toolName = t[1]
                        break
                    }
                if (tool && tool.stopPreview)
                    tool.stopPreview()               // nothing started again behind the popup
                report = doc.memoryReport(true)
                shown = true
            }
            function answer(ok) {
                shown = false
                const t = tool
                tool = null
                if (!ok) {
                    doc.dropPrepared()
                    if (t && t.open)
                        t.cancel()
                    return
                }
                const r = doc.moveKeptToDisk()
                if (r.moved > 0)
                    sketch.say("Moved " + r.moved + " solid" + (r.moved === 1 ? "" : "s") + " kept for Undo, Redo and the Timeline to disk: OmaMake "
                               + mb(r.beforeMb) + " → " + mb(r.afterMb) + ".", 8000)
                if (t && t.open) {
                    if (t.shownKey !== undefined)
                        t.shownKey = ""              // the stopped preview isn't what's shown: made again
                    Qt.callLater(t.refresh)
                }
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }
            }
            Rectangle {
                anchors.centerIn: parent
                width: 460
                height: abortedText.implicitHeight + abortedDetail.implicitHeight + 104
                radius: 12
                color: theme.panelBg
                border.color: theme.danger
                border.width: 2
                Text {
                    id: abortedText
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: memoryAborted.toolName ? "Memory ran out: " + memoryAborted.toolName + " stopped" : memoryAborted.message
                    color: theme.danger
                    font.pixelSize: 18
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    id: abortedDetail
                    x: 22
                    anchors.top: abortedText.bottom
                    anchors.topMargin: 10
                    width: parent.width - 44
                    text: {
                        const r = memoryAborted.report || {}, m = memoryAborted.mb
                        const t = memoryAborted.toolName
                        let out = (t ? t + "'s work was" : "It was") + " stopped before it finished, to protect the system. Nothing was changed."
                        out += "\n\nOmaMake itself is using " + m(r.ownMb || 0) + " of the " + m(r.limitMb || 0) + " it can use."
                        out += r.keptMb >= 1 ? "\n\n" + m(r.keptMb) + " of that is only kept for Undo, Redo and the Timeline. OK moves it to disk"
                                               + " (it comes back by itself when it's needed) and carries on."
                                             : "\n\nNothing in memory can be moved to disk."
                        if (t)
                            out += "\n\nOK: carry on with " + t + ", its preview starting again. Cancel: close " + t + " without applying it."
                        return out
                    }
                    color: theme.textPrimary
                    font.pixelSize: 13
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: memoryAborted.toolName ? [{ label: "Cancel", ok: false }, { label: "OK", ok: true }] : [{ label: "OK", ok: true }]
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "memoryAborted" + modelData.label
                            width: 84
                            height: 32
                            radius: 8
                            color: abortArea.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: abortArea
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: memoryAborted.answer(parent.modelData.ok)
                            }
                        }
                    }
                }
            }
        }

        // A question before a tool goes on (owner, 2026-12-09: a warning before changing a custom thread Fit built, "If
        // they click OK then it will allow editing"): Cancel / OK, as the memory popup above looks. Nothing behind it
        // can be clicked while it shows; Escape is Cancel.
        Item {
            id: askFirstPopup
            objectName: "askFirst"
            property string title: ""
            property string text: ""
            property bool shown: false
            property var then: null
            anchors.fill: parent
            z: 999
            visible: shown
            function ask(t, words, after) {
                title = t
                text = words
                then = after
                shown = true
                forceActiveFocus()
            }
            function answer(ok) {
                shown = false
                const f = then
                then = null
                if (f)
                    f(ok)
            }
            Keys.onEscapePressed: answer(false)
            Keys.onReturnPressed: answer(true)
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }
            }
            Rectangle {
                anchors.centerIn: parent
                width: 460
                height: askFirstTitle.implicitHeight + askFirstText.implicitHeight + 104
                radius: 12
                color: theme.panelBg
                border.color: theme.danger
                border.width: 2
                Text {
                    id: askFirstTitle
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: askFirstPopup.title
                    color: theme.danger
                    font.pixelSize: 18
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    id: askFirstText
                    x: 22
                    anchors.top: askFirstTitle.bottom
                    anchors.topMargin: 10
                    width: parent.width - 44
                    text: askFirstPopup.text
                    color: theme.textPrimary
                    font.pixelSize: 13
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "Cancel", ok: false }, { label: "OK", ok: true }]
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "askFirst" + modelData.label
                            width: 84
                            height: 32
                            radius: 8
                            color: askFirstArea.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: askFirstArea
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: askFirstPopup.answer(parent.modelData.ok)
                            }
                        }
                    }
                }
            }
        }

        Connections {
            target: recovery
            function onMemoryLow(message, detail) { memoryStop.show(message, detail) }
            function onMemoryAborted(message, detail) { memoryAborted.show(message, detail) }
        }

        // GB-089: at start, a design left by a memory stop (or by a window that ended without closing) is offered.
        // Recover opens it; after a memory stop, as it stood 2 Timeline items before the operation (the owner: "saving
        // progress 2 history items prior to this issue"), the newest state kept beside it to Load. No sets
        // the file aside (~/.local/state/omamake/recovery/set-aside, the newest 5 kept), so a wrong click loses nothing.
        Item {
            id: recoverAsk
            objectName: "recoverAsk"
            property var info: ({})
            property bool shown: false
            property var restored: null
            property double waitFrom: 0
            anchors.fill: parent
            z: 950
            opacity: shown ? 1 : 0
            visible: opacity > 0
            focus: shown
            Behavior on opacity { NumberAnimation { duration: 150 } }
            readonly property bool memory: info.reason === "memory"
            readonly property bool goesBack: memory && info.rewindTo < info.steps
            function ask() {
                info = recovery.pending
                if (info && info.reason)
                    shown = true
            }
            function answer(yes) {
                shown = false
                if (!yes) {
                    recovery.decline()
                    return
                }
                const p = info
                const r = recovery.recover()
                if (r.why)
                    return sketch.say(r.why, 8000)
                const label = (p.name && p.name !== "(Unsaved)" ? p.name : "the unsaved design") + (p.filePath ? "" : " (not saved to a file yet: use Save to keep it)")
                if (r.mode === "earlier") {
                    // The state 2 items before the operation, from its own recovery file; the newest is kept to Load.
                    return sketch.say("Recovered " + label + " from the memory stop " + p.when + ", as it stood " + r.itemsBack + " history item"
                                      + (r.itemsBack === 1 ? "" : "s") + " before the operation that ran out of memory. The newer state is kept as "
                                      + String(r.newest).replace(/^\/home\/[^\/]+/, "~") + " (Load it to get those items back).", 25000)
                }
                if (r.mode === "newest")
                    return sketch.say("Recovered " + label + " as it was last kept, " + p.when + ".", 15000)
                restored = p
                waitFrom = Date.now()
                sketch.say("Recovering " + (p.name || "the design") + "…", 60000)
                recoverStep.start()
            }
            // No file of the earlier state (steps made too quickly to be written one by one): the newest was opened, and
            // the marker goes back once the opened file's steps are built again (Document modelReadyFrom).
            Timer {
                id: recoverStep
                interval: 250
                repeat: true
                onTriggered: {
                    const p = recoverAsk.restored
                    const label = (p.name && p.name !== "(Unsaved)" ? p.name : "the unsaved design") + (p.filePath ? "" : " (not saved to a file yet: use Save to keep it)")
                    const ready = doc.modelBuildDone && doc.modelReadyFrom <= p.rewindTo && !doc.working && !doc.importing
                    if (!ready && Date.now() - recoverAsk.waitFrom < 120000)
                        return
                    stop()
                    if (!ready || doc.rewindTo(p.rewindTo) !== p.rewindTo) {
                        sketch.say("Recovered " + label + " from the memory stop " + p.when + ", at its newest step (the Timeline's marker couldn't go back over the opened steps).", 15000)
                        return
                    }
                    const behind = doc.future.filter(a => !a.in_sketch && a.type !== "finish_sketch" && a.type !== "edit_sketch").length
                    sketch.say("Recovered " + label + " from the memory stop " + p.when + ": shown " + behind + " history item" + (behind === 1 ? "" : "s")
                               + " before the operation that ran out of memory. Drag the Timeline's marker forward to bring "
                               + (behind === 1 ? "it" : "them") + " back.", 20000)
                }
            }
            Rectangle {
                anchors.fill: parent
                color: Qt.rgba(0, 0, 0, 0.35)
                MouseArea { anchors.fill: parent }
            }
            Rectangle {
                anchors.centerIn: parent
                width: 420
                height: recoverTitle.implicitHeight + recoverText.implicitHeight + 92
                radius: 12
                color: theme.panelBg
                border.color: theme.borderStrong
                Text {
                    id: recoverTitle
                    x: 22
                    y: 20
                    width: parent.width - 44
                    text: recoverAsk.memory ? "Recover the design from the memory stop?" : "Recover the design OmaMake was closed with?"
                    color: theme.textPrimary
                    font.pixelSize: 14
                    font.bold: true
                    wrapMode: Text.WordWrap
                }
                Text {
                    id: recoverText
                    x: 22
                    y: recoverTitle.y + recoverTitle.implicitHeight + 8
                    width: parent.width - 44
                    text: {
                        const i = recoverAsk.info
                        const what = (i.name && i.name !== "(Unsaved)" ? "\"" + i.name + "\"" : "the design") + (i.filePath ? " (" + i.filePath.split("/").pop() + ")" : " (never saved to a file)")
                        if (recoverAsk.memory)
                            return "OmaMake closed " + i.when + " because system memory was running low. Recover " + what
                                   + (recoverAsk.goesBack ? " as it stood 2 history items before the operation that used the memory? The newest state is kept too, to Load if you want those items back."
                                                          : "?")
                        return "OmaMake ended without closing " + i.when + ". Recover " + what + " as it was last kept?"
                    }
                    color: theme.textSecondary
                    font.pixelSize: 12
                    wrapMode: Text.WordWrap
                }
                Row {
                    anchors.right: parent.right
                    anchors.rightMargin: 18
                    anchors.bottom: parent.bottom
                    anchors.bottomMargin: 16
                    spacing: 10
                    Repeater {
                        model: [{ label: "No", yes: false }, { label: "Recover", yes: true }]
                        delegate: Rectangle {
                            required property var modelData
                            objectName: "recoverAsk" + modelData.label
                            width: 84
                            height: 32
                            radius: 8
                            color: recoverArea.containsMouse ? theme.controlHover : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: theme.border
                            Text {
                                anchors.centerIn: parent
                                text: parent.modelData.label
                                color: theme.textPrimary
                                font.pixelSize: 12
                                font.bold: true
                            }
                            MouseArea {
                                id: recoverArea
                                anchors.fill: parent
                                hoverEnabled: true
                                cursorShape: Qt.PointingHandCursor
                                onClicked: recoverAsk.answer(parent.modelData.yes)
                            }
                        }
                    }
                }
            }
        }

        // A faint hint at the top until the search has been opened 3 times (owner, 2026-10-29:
        // learnt by then). It steps aside for the sketch bar and the search itself, which
        // use the same spot.
        Rectangle {
            anchors.horizontalCenter: parent.horizontalCenter
            anchors.top: parent.top
            anchors.topMargin: 17
            width: hintRow.implicitWidth + 28
            height: 34
            radius: height / 2
            color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.6)
            border.color: Qt.rgba(theme.border.r, theme.border.g, theme.border.b, 0.6)
            opacity: search.timesOpened >= 3 || search.open || sketch.active || sketch.picking || extrudeTool.open || revolveTool.open || planeTool.open || chamferTool.open || filletTool.open || threadTool.open || dxfTool.open || stepTool.open ? 0 : 0.85
            visible: opacity > 0
            Behavior on opacity { NumberAnimation { duration: 400 } }

            Row {
                id: hintRow
                anchors.centerIn: parent
                spacing: 8
                KeyCap { theme: theme; text: "S" }
                Text { anchors.verticalCenter: parent.verticalCenter; text: "or"; color: theme.textSecondary; font.pixelSize: 13 }
                KeyCap { theme: theme; text: "Ctrl" }
                KeyCap { theme: theme; text: "Space" }
                Text {
                    anchors.verticalCenter: parent.verticalCenter
                    text: "search every command"
                    color: theme.textSecondary
                    font.pixelSize: 13
                }
            }
        }
    }

    FocusScope {
        id: fileJobCover
        objectName: "fileJobCover"
        property double started: 0
        property real elapsed: 0
        property bool shown: false
        property bool asking: false
        property var focusBefore: null
        readonly property bool canStop: doc.fileJobStopAfter >= 0
        readonly property real stopIn: Math.max(0, Math.ceil(doc.fileJobStopAfter - elapsed))
        anchors.fill: parent
        z: 1001
        visible: doc.fileJob
        // Every key held here: no shortcut, tool or typing reaches the window underneath.
        // Only while a file job runs: an idle cover that still had the focus must never eat a key.
        Keys.onShortcutOverride: event => event.accepted = doc.fileJob
        Keys.onPressed: event => event.accepted = doc.fileJob
        Keys.onReleased: event => event.accepted = doc.fileJob
        MouseArea {
            anchors.fill: parent
            hoverEnabled: true
            acceptedButtons: Qt.AllButtons
            preventStealing: true
            onWheel: wheel => wheel.accepted = true
            cursorShape: Qt.BusyCursor
        }
        Timer {
            interval: 100
            repeat: true
            running: doc.fileJob
            onTriggered: fileJobCover.elapsed = (Date.now() - fileJobCover.started) / 1000
        }
        // The window as it was, still (made once, never again while the job runs) and blurred.
        ShaderEffectSource {
            id: fileJobShot
            anchors.fill: parent
            sourceItem: appLayer
            live: false
            hideSource: fileJobCover.shown
            visible: false
        }
        MultiEffect {
            anchors.fill: parent
            source: fileJobShot
            blurEnabled: true
            blur: 1.0
            blurMax: 40
            visible: fileJobCover.shown   // at once: it takes the window's place the same frame (no fade over nothing)
        }
        Rectangle {
            id: fileJobPanel
            objectName: "fileJobPanel"
            anchors.centerIn: parent
            width: 400
            height: fileJobCover.canStop ? 140 : 92   // the same all through a job (no layout shift)
            radius: 14
            color: Qt.rgba(theme.panelBg.r, theme.panelBg.g, theme.panelBg.b, 0.94)
            border.color: theme.borderStrong
            opacity: fileJobCover.shown ? 1 : 0
            Behavior on opacity { NumberAnimation { duration: 200 } }
            // The job: its file, time, stage, a bar going along; Stop under them.
            Item {
                anchors.fill: parent
                visible: !fileJobCover.asking
                Text {
                    objectName: "fileJobName"
                    x: 20; y: 14; width: parent.width - 110
                    text: doc.fileJobTitle + " " + doc.fileJobName
                    elide: Text.ElideMiddle
                    color: theme.textPrimary
                    font.pixelSize: 15
                    font.bold: true
                }
                Text {
                    objectName: "fileJobTime"
                    x: parent.width - 90; y: 14; width: 70
                    horizontalAlignment: Text.AlignRight
                    text: fileJobCover.elapsed.toFixed(1) + " s"
                    color: theme.textPrimary
                    font.pixelSize: 15
                    font.features: { "tnum": 1 }
                }
                Text {
                    objectName: "fileJobStage"
                    x: 20; y: 38; width: parent.width - 40
                    text: doc.fileJobStage
                    elide: Text.ElideRight
                    color: theme.textPrimary
                    opacity: 0.7
                    font.pixelSize: 13
                }
                Rectangle {
                    x: 20; y: 66; width: parent.width - 40; height: 4; radius: 2
                    clip: true
                    color: Qt.rgba(theme.textPrimary.r, theme.textPrimary.g, theme.textPrimary.b, 0.15)
                    Rectangle {
                        width: 90; height: 4; radius: 2
                        color: theme.selection
                        NumberAnimation on x {
                            from: -90; to: 360; duration: 1400
                            loops: Animation.Infinite
                            running: doc.fileJob && fileJobCover.shown
                        }
                    }
                }
                Rectangle {
                    id: fileJobStop
                    objectName: "fileJobStop"
                    visible: fileJobCover.canStop
                    readonly property bool ready: fileJobCover.stopIn <= 0
                    anchors.right: parent.right; anchors.rightMargin: 18
                    anchors.bottom: parent.bottom; anchors.bottomMargin: 16
                    width: 120; height: 32; radius: 8
                    opacity: ready ? 1 : 0.45
                    color: ready && stopArea.containsMouse ? theme.controlHover
                                                           : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                    border.width: 1.5
                    border.color: theme.border
                    Text {
                        anchors.centerIn: parent
                        // Its width held for the longest wording, so the text never moves the button.
                        text: fileJobStop.ready ? "Stop" : "Stop in " + fileJobCover.stopIn + " s"
                        color: theme.textPrimary; font.pixelSize: 12; font.bold: true
                        font.features: { "tnum": 1 }
                    }
                    MouseArea {
                        id: stopArea
                        anchors.fill: parent
                        hoverEnabled: true
                        enabled: fileJobStop.ready
                        cursorShape: fileJobStop.ready ? Qt.PointingHandCursor : Qt.BusyCursor
                        onClicked: fileJobCover.asking = true
                    }
                }
            }
            // "Are you sure" in the same box (same size).
            Item {
                anchors.fill: parent
                visible: fileJobCover.asking
                Text {
                    objectName: "fileJobAsk"
                    x: 20; y: 16; width: parent.width - 40
                    text: doc.fileJobTitle === "Saving"
                          ? "Are you sure you want to stop saving? " + doc.fileJobName + " on disk stays as it was; nothing new is saved."
                          : "Are you sure you want to stop exporting? Nothing is written; a file already there stays as it was."
                    color: theme.textPrimary; font.pixelSize: 14; font.bold: true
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
                            objectName: "fileJobAsk" + modelData.label
                            width: 70; height: 32; radius: 8
                            color: askStopArea.containsMouse ? theme.controlHover
                                                             : Qt.rgba(theme.panelRaised.r, theme.panelRaised.g, theme.panelRaised.b, 1)
                            border.width: 1.5
                            border.color: theme.border
                            Text { anchors.centerIn: parent; text: parent.modelData.label; color: theme.textPrimary; font.pixelSize: 12; font.bold: true }
                            MouseArea {
                                id: askStopArea; anchors.fill: parent; hoverEnabled: true; cursorShape: Qt.PointingHandCursor
                                onClicked: {
                                    if (parent.modelData.yes)
                                        doc.stopFileJob()
                                    fileJobCover.asking = false
                                }
                            }
                        }
                    }
                }
            }
        }
    }


    // Which kind of each tool family (Families.js) is its default: what the search's Enter and
    // the family's key run. JSON: family → its last 20 uses / the kind that became its default.
    property string toolUses: "{}"
    property string toolDefaults: "{}"
    function readJson(text) {
        try {
            const v = JSON.parse(text)
            return v && typeof v === "object" ? v : {}
        } catch (e) {
            return {}
        }
    }
    readonly property var familiesNow: {
        const defaults = readJson(toolDefaults)
        return Families.families.map(f => {
            const mode = f.mode || "sketch"
            const id = mode === "sketch" ? "sketch:" + f.name : f.name
            const seq = keysOf(id, [mode], boundKeys)[mode]
            return Object.assign({}, f, { def: Families.defaultOf(f, defaults), id: id, seq: seq, keys: showKeys(seq) })
        })
    }

    // Keyboard Bindings (owner, GB-097): the keys each function has, changed in the Keyboard Bindings window
    // (KeyBindingsWindow.qml) and kept between launches (Settings, "keys"). JSON: function id → its keys as a
    // Shortcut's sequence ("Ctrl+Shift+H"); "" when cleared; a function not in it has its default keys, from
    // the one defaults table, qml/DefaultKeys.js (a first run has nothing saved, and Restore Defaults empties
    // it, so both use that table). Every Shortcut and the search's rows read the keys from here (keyFor,
    // boundCommand), so a change works at once.
    // Model and Sketch keys (owner, 2026-11-19): a function that works in both modes can have its own keys in
    // each. Then it's kept as {"model": keys, "sketch": keys} ("Same" unticked in the window); a plain string is
    // the same keys in every mode the function works in ("Same" ticked, and every one-mode function).
    // A function's id: its name; a sketch-only one's "sketch:" + its name (the sketch's Fillet and Chamfer
    // share names with the model's); a family's "sketch:" + the family's name; or the command's own `id`.
    property string keyBindings: "{}"
    readonly property var boundKeys: readJson(keyBindings)
    // A function's keys in each mode, from `saved` (boundKeys, or {} for the defaults): {model, sketch, same}.
    // A mode the function doesn't work in has "".
    function keysOf(id, modes, saved) {
        const b = saved[id]
        const v = typeof b === "string" || (b && typeof b === "object") ? b : DefaultKeys.of(id)
        const split = typeof v === "object"
        const inModel = modes.includes("model"), inSketch = modes.includes("sketch")
        return { model: inModel ? (split ? v.model || "" : v) : "", sketch: inSketch ? (split ? v.sketch || "" : v) : "",
                 same: !(inModel && inSketch) || !split }
    }
    // "Shift+H" (a sequence) → "Shift H" (how the search shows keys). A + key itself stays: "Ctrl++" → "Ctrl +".
    function showKeys(seq) {
        return seq ? seq.split(/\+(?=.)/).join(" ") : ""
    }
    function commandId(c) {
        return c.id || (c.modes.length === 1 && c.modes[0] === "sketch" ? "sketch:" + c.name : c.name)
    }
    // A command with its keys as bound: `id`, `seq` (this mode's, the Shortcut's), `keys` shown in the search.
    function boundCommand(c) {
        const d = c.modes.includes("model") ? c : SketchKeys.apply(c)
        const id = commandId(c)
        const seq = keysOf(id, c.modes, boundKeys)[c.modes.length === 1 ? c.modes[0] : sketch.active ? "sketch" : "model"]
        return Object.assign({}, d, { id: id, seq: seq, keys: showKeys(seq) })
    }
    // Functions with keys that aren't search commands.
    readonly property var keyExtras: [
        { id: "Undo", label: "Undo", modes: ["model", "sketch"] },
        { id: "Redo", label: "Redo", modes: ["model", "sketch"] },
        { id: "Command Search", label: "Command Search", modes: ["model", "sketch"] },
        { id: "Repeat Last Tool", label: "Repeat Last Tool", modes: ["sketch"] }
    ]
    // Keys the app keeps for itself, in the modes given: never bindable to anything else there (Esc is refused
    // while recording).
    readonly property var keysReserved: [
        { seq: "Ctrl+Space", label: "Command Search (Ctrl+Space, always)", modes: ["model", "sketch"] },
        { seq: "Delete", label: "Delete (Sketch)", modes: ["sketch"] },
        { seq: "Backspace", label: "Delete (Sketch)", modes: ["sketch"] }
    ]
    function modesTag(modes) {
        return modes.length === 2 ? "Model and Sketch" : modes[0] === "sketch" ? "Sketch" : "Model"
    }
    // Every function that can have keys, both modes: what the Keyboard Bindings window lists, with its keys in
    // each mode now and by default.
    function bindable(id, label, modes) {
        const now = keysOf(id, modes, boundKeys), def = keysOf(id, modes, {})
        return { id: id, label: label, tag: modesTag(modes), inModel: modes.includes("model"), inSketch: modes.includes("sketch"),
                 model: now.model, sketch: now.sketch, same: now.same, defModel: def.model, defSketch: def.sketch, defSame: def.same }
    }
    readonly property var bindables: {
        const out = search.allCommands.map(c => bindable(c.id, c.label || c.name, c.modes))
        for (const f of familiesNow)
            out.push(bindable(f.id, f.name + " (default kind)", [f.mode || "sketch"]))
        for (const e of keyExtras)
            out.push(bindable(e.id, e.label, e.modes))
        return out
    }
    // A function's keys now, in the mode the app is in, as a Shortcut's sequence ("" for none); a one-mode
    // function's own keys.
    function keyFor(id) {
        const b = bindables.find(x => x.id === id)
        return !b ? "" : b.inModel && b.inSketch ? (sketch.active ? b.sketch : b.model) : b.model || b.sketch
    }
    // The window changed a binding: `keys` a string (the same in every mode) or {model, sketch}; kept as given,
    // or left out when it's the default again.
    function setBinding(id, keys) {
        const spell = v => typeof v === "object" ? "m:" + keyText.normal(v.model || "") + " s:" + keyText.normal(v.sketch || "") : keyText.normal(v)
        const all = Object.assign({}, boundKeys)
        if (spell(keys) === spell(DefaultKeys.of(id)))
            delete all[id]
        else
            all[id] = keys
        keyBindings = JSON.stringify(all)
    }
    // Restore Defaults (Keyboard Bindings window): nothing of the owner's kept, every key from DefaultKeys.js.
    function restoreDefaultKeys() {
        keyBindings = "{}"
    }
    function noteUse(command) {
        if (sketch.active && !["Toggle Construction", "Finish Sketch"].includes(command) && !command.startsWith("Show ")
                && search.commands.some(c => c.name === command && c.modes.length === 1))
            lastSketchTool = command
        const n = Families.next(readJson(toolUses), readJson(toolDefaults), command)
        toolUses = JSON.stringify(n.uses)
        toolDefaults = JSON.stringify(n.defaults)
    }

    // How the origin planes look (PlaneStyleMenu): "cross" or "corner". planeStyle is the
    // default, set by the menu's "all" choice; single planes chosen apart from it are kept
    // in planeStyleOverrides (JSON, {XY: "corner"}), until "all" is chosen again.
    property string planeStyle: "cross"
    property string planeStyleOverrides: "{}"
    readonly property var planeStyles: {
        let over = {}
        try { over = JSON.parse(planeStyleOverrides) } catch (e) {}
        const out = {}
        for (const p of ["XY", "XZ", "YZ"])
            out[p] = over[p] === "cross" || over[p] === "corner" ? over[p] : planeStyle
        return out
    }
    function setPlaneStyle(plane, style) {
        if (plane === "" ? (planeStyle === style && planeStyleOverrides === "{}") : planeStyles[plane] === style)
            return
        crossfade(() => {
            if (plane === "") {
                planeStyle = style
                planeStyleOverrides = "{}"
            } else {
                const over = {}
                for (const p of ["XY", "XZ", "YZ"]) {
                    const s = p === plane ? style : planeStyles[p]
                    if (s !== planeStyle)
                        over[p] = s
                }
                planeStyleOverrides = JSON.stringify(over)
            }
        })
    }

    // Only the space behind the model follows OmaSkins' transparency; models stay solid.
    // The lamp turns with the view, or stays put in the room (search "Light Follows View").
    property bool lightFollowsView: true
    // Test only (OMAMAKE_FRAME_TEST, frame meter on): a part of the drawing turned off, by the switch or, cycling through
    // them in one window (a probe sets cycleOff), one at a time, so each part's cost is timed in the same conditions.
    property string cycleOff: ""
    function testOff(what) { return frameMeter.test !== "" && (frameMeter.test.includes(what) || cycleOff === what || cycleOff === "everything") }
    property bool homeWhenDrawn: false   // Load: home the view once the opened bodies are drawn (onOpenMeshLanded)
    // How glossy the model is (every copy of its look: the body, a tool's preview, the Timeline's frames). 0.34, was
    // 0.28 (owner, 2026-11-25: the lamp's highlight "very harsh ... like an actual sunlight reflecting off"): the
    // highlight spreads a little wider and so is less blinding at its middle; still a clear highlight.
    readonly property real modelRough: navigation.simpleLook ? 0.42 : testOff("pointlamp") ? 0.28 : 0.34   // 0.28: test only, the old look

    // What the Browser's eyes leave visible, by node key (a row counts as visible only
    // when every row above it is shown too).
    readonly property var visibleKeys: doc.visibleKeys   // flat, made in C++ (Document::visibleKeys)
    // Is any body visible? One mesh holds the model until bodies are separate meshes.
    // The model is drawn and picked as one mesh of the bodies that are shown (their eyes, and a
    // past sketch's rewind): the document joins those; it's told whenever that changes.
    readonly property bool bodyVisible: Object.keys(visibleKeys).some(k => k.startsWith("b") && visibleKeys[k])
    // Each origin part, shown if it's visible in any component (they share one place for now).
    // While sketching, the planes are hidden unless shown again with their eye during the
    // sketch (sketch.shownPlanes; owner, 2026-10-29); the point and axes stay as they are.
    readonly property var originVisible: {
        const out = {}
        for (const k in visibleKeys) {
            const part = k.split("/")[1]
            const plane = ["XY", "XZ", "YZ"].includes(part)
            if (plane && sketch.active ? !!sketch.shownPlanes[k]
                                       : visibleKeys[k] && (plane || ["O", "X", "Y", "Z"].includes(part)))
                out[part] = true
        }
        return out
    }

    property int fadeMs: 250                 // how long showing or hiding takes (owner, 2026-10-29)

    // Show or hide something cleanly: a snapshot of the view as it is now goes on top, the
    // change happens underneath at once, and the snapshot fades away. Everything (body,
    // edges, origin lines and planes, grid, shading) goes from before to after together,
    // with no part of it changing ahead of the rest. Moving the view ends it early, so the
    // snapshot never lags behind the camera.
    function crossfade(change) {
        // The grab can't always start (owner, 2026-12-10: Ctrl+Z then did nothing at all): the change made all the same, unfaded.
        if (!view.grabToImage(result => {
            beforeShot.source = result.url
            fading.progress = 0
            fading.on = true
            change()
            fadeAway.restart()
        }))
            change()
    }

    readonly property real spaceOpacity: root.active ? transparency.focused : transparency.unfocused


    function stopCrossfade() {
        if (fading.on) {
            fadeAway.stop()
            fading.on = false
        }
    }


    // An angle dimension's marks (angleLook): its arc and the lines out to it dashed, an
    // arrow at each end.
    component AngleMarks: Shape {
        property var look: null
        visible: !!look
        anchors.fill: parent
        ShapePath {
            strokeColor: theme.textSecondary
            strokeWidth: 1
            fillColor: "transparent"
            strokeStyle: ShapePath.DashLine
            dashPattern: [3, 3]
            PathMultiline { paths: look ? [look.arc].concat(look.ext) : [] }
        }
        ShapePath {
            strokeColor: "transparent"
            fillColor: theme.textSecondary
            PathMultiline { paths: look ? look.arrows : [] }
        }
    }



    // The construction planes shown (owner, 2026-11-19): drawn, picked, and the plane tool's inputs.
    property var cplanes: []
    function refreshCplanes() { cplanes = doc.constructionPlanes() }



    // A constraint from the search (SketchTools.ruleFor): what's selected counts as the first
    // picks, in the order it was selected; if that's all it needs it's done at once, otherwise
    // the tool starts and waits for clicks, as in Fusion (owner, 2026-10-29).
    readonly property var constraintStarts: ({
        parallel: "Click the first line, then the second.", perpendicular: "Click the first line, then the second.",
        equal: "Click the first line, then the second.", collinear: "Click the first line, then the second.",
        hv: "Click a line, or two points.", coincident: "Click a point, then a point or a line.",
        midpoint: "Click a point and a line.", symmetry: "Click two points or two lines, then the line to mirror across.",
        tangent: "Click a line, arc or circle, then an arc or circle.", concentric: "Click two arcs or circles.",
        curvature: "Click a spline, then the line, arc or spline it meets at its end."
    })
    function constrain(type) {
        const parts = selection.selected.filter(p => p.kind.startsWith("sketch_") || p.kind === "origin")
        const plan = type === "fix" ? { more: "" } : sketchTools.batchPlan(type, parts)
        // The selection is all it needs: every constraint is made now, at once (Fusion with things
        // picked beforehand); the first pick is the one the others follow (SketchTools.batchPlan).
        if (plan.steps) {
            let made = 0, said = ""
            for (const s of plan.steps) {
                const why = doc.addSketchConstraint(sketch.sketchId, s.type, s.first, s.second, s.third, s.keep)
                if (!why)
                    made++
                else if (!said || !/already/.test(why))
                    said = said || why
            }
            selection.clear()
            if (made === 0 && !said)
                said = "Those already have that."
            sketch.say(said ? (made ? made + " made; " : "") + said
                            : made === 1 ? "Made it" : "Made " + made)
            return
        }
        if (plan.wrong) {
            sketch.say(plan.wrong)
            return
        }
        // Too little selected: the tool starts with those as its first picks and waits for clicks.
        sketchTools.use(type)
        for (const part of parts)
            sketchTools.pickWith(part)
        if (parts.length === 0)
            sketch.say(constraintStarts[type])
    }

    // Sketch Dimension from the search: a selected line → its length (the tool stays on, so a
    // click on a parallel line turns it into the gap); two parallel lines → the gap; two
    // points, or a point and a line → the distance; one point → waits for the second;
    // nothing → waits for a pick.
    function dimensionSelected() {
        // The origin's point and axes count too, as the sketch's own (SketchTools.asSketchPart).
        const chosen = selection.selected.filter(p => p.kind.startsWith("sketch_") || p.kind === "origin")
        const parts = chosen.map(p => sketchTools.asSketchPart(p)).filter(p => p && !p.why)
        const lines = parts.filter(p => p.kind === "sketch_line")
        const points = parts.filter(p => p.kind === "sketch_point")
        if (parts.length === 1) {
            sketchTools.use("dimension")
            return sketchTools.measureWith(chosen[0])
        }
        if (lines.length === 2 && points.length === 0) {
            const axisFirst = lines[1].index < 0     // an axis first: the gap is measured from the line
            if (!sketchTools.linesParallel(lines[0].index, lines[1].index))
                return askDimension("angle", lines[axisFirst ? 1 : 0].index, lines[axisFirst ? 0 : 1].index,
                                    sketchTools.angleOtherSide(lines[axisFirst ? 1 : 0].index, lines[axisFirst ? 0 : 1].index))
            return askDimension("lineline", lines[axisFirst ? 1 : 0].index, lines[axisFirst ? 0 : 1].index)
        }
        if (points.length === 2 && lines.length === 0)
            return askDimension("distance", points[0].index, points[1].index)
        if (points.length === 1 && lines.length === 1)
            return askDimension("pointline", points[0].index, lines[0].index)
        // An arc or circle with another arc, circle or a point: the distance from its centre.
        const arcs = parts.filter(p => p.kind === "sketch_arc")
        if (arcs.length && parts.length === 2 && lines.length === 0) {
            const g = doc.sketchGeometry(sketch.sketchId)
            const centre = p => p.kind === "sketch_arc" ? g.arcs.find(q => q.id === p.index).c : p.index
            return askDimension("distance", centre(parts[0]), centre(parts[1]))
        }
        if (parts.length === 0 && chosen.length === 0) {
            sketchTools.use("dimension")
            sketch.say("Click a line, an arc or circle, or a point and then another point or a line.")
            return
        }
        sketch.say("Sketch Dimension: a line, an arc or circle, two points, a point and a line, or two lines.")
    }

    // The value box, where the new dimension will show, starting at what it measures now.
    // otherSide: an angle on the corner's other side (SketchTools.angleOtherSide).
    function askDimension(type, first, second, otherSide) {
        const m = doc.sketchMeasure(sketch.sketchId, type, first, second, !!otherSide)
        if (m.why) {
            dimInput.close()
            return sketch.say(m.why)
        }
        if (m.value === undefined)
            return sketch.say("Those can't be dimensioned.")
        // The other dimensions already decide it (owner, t88u): no value to type, it goes in as a driven
        // (reference) dimension showing what it is.
        if (doc.dimensionIsDriven(sketch.sketchId, type, first, second, !!otherSide)) {
            dimInput.close()
            const unit = type === "angle" ? "deg" : "in"
            const why = doc.addSketchDimension(sketch.sketchId, type, first, second, m.value, unit,
                                               Units.show(m.value, unit), !!otherSide)
            if (why)
                return sketch.say(why)
            sketchTools.dimLine = 0
            const drivenNow = doc.sketchDimensions(sketch.sketchId).filter(d => d.driven).pop()
            if (drivenNow)
                showDrivenToast(drivenNow.id)
            return sketch.say("The other dimensions already decide that one, so it's a driven dimension: shown in brackets, it follows them.")
        }
        // An angle shows on the side of the corner where its lines were clicked (between the
        // spots, SketchTools.angleSpots), as in Fusion; picked beforehand: towards their middles.
        let look = null
        if (type === "angle") {
            const d = { frame: m.frame, side: otherSide ? -1 : 1, value: m.value }, spots = sketchTools.angleSpots
            sketchTools.angleSpots = null
            let toward = null
            if (spots && m.frame && !m.frame.parallel) {
                const X = m.frame.cross, unit = s => { const l = Math.hypot(s.u - X[0], s.v - X[1]) || 1; return [(s.u - X[0]) / l, (s.v - X[1]) / l] }
                const a = unit(spots[0]), b = unit(spots[1])
                toward = { u: X[0] + a[0] + b[0], v: X[1] + a[1] + b[1], sideOnly: true }
            }
            look = angleLook(d, toward, 0)
        }
        newAngle = look
        const at = look ? look.spot : dimensionSpot(toScreen(m.a), toScreen(m.b), type)
        // Later, so a closing search box doesn't take the typing focus straight back.
        Qt.callLater(() => dimInput.show(at.x, at.y, m.value, type === "angle" ? "deg" : "in",
            v => {
                if (type === "angle" && !(v.mm > 1e-9 && v.mm < Math.PI - 1e-9))
                    return "An angle has to be more than 0° and less than 180°."
                const why = doc.addSketchDimension(sketch.sketchId, type, first, second, v.mm, v.unit,
                                                   Units.show(v.mm, v.unit), !!otherSide, v.expr || "")
                if (!why)
                    sketchTools.dimLine = 0
                if (!why && look) {
                    const made = doc.sketchDimensions(sketch.sketchId).filter(d => d.type === "angle").pop()
                    if (made)
                        doc.placeDimensionLabel(sketch.sketchId, made.id, look.along1, look.along2, false)
                }
                return why
            }))
    }
    // A new angle's arc while its value box is open (askDimension).
    property var newAngle: null

    // The driven dimension whose explanation is showing (fades after a few seconds).
    property int drivenToastId: 0
    function showDrivenToast(id) { drivenToastId = id; drivenToastTimer.restart() }

    // An angle shown on the other side of its corner (angleLook) is typed as that side's angle.
    function editDimension(d, look) {
        if (d.driven) {
            showDrivenToast(d.id)
            return sketch.say("That one is driven by the other dimensions, so it can't be typed. Change those instead.")
        }
        const at = look ? look.spot : dimensionSpot(toScreen(d.a), toScreen(d.b), d.type)
        const flip = !!(look && look.flipped)
        dimInput.show(at.x, at.y, look ? look.shown : d.value, d.unit,
            v => {
                if (d.type === "angle" && !(v.mm > 1e-9 && v.mm < Math.PI - 1e-9))
                    return "An angle has to be more than 0° and less than 180°."
                return doc.setSketchDimension(sketch.sketchId, d.id, flip ? Math.PI - v.mm : v.mm, v.unit,
                                              Units.show(v.mm, v.unit), v.expr || "", !!v.expr && flip)
            }, d.expr || "")
    }

    // Engine coordinates → window pixels.
    function toScreen(p) {
        return view.mapFrom3DScene(modelSpace.mapPositionToScene(p))
    }
    // Where a dimension's value sits: halfway along, a little off to one side (above, for a
    // line's own length, so it doesn't sit on the line).
    // The closest place on the line a-b to p, in pixels.
    function nearestOn(p, a, b) {
        const dx = b.x - a.x, dy = b.y - a.y, l = dx * dx + dy * dy
        const t = l > 0 ? Math.max(0, Math.min(1, ((p.x - a.x) * dx + (p.y - a.y) * dy) / l)) : 0
        return Qt.point(a.x + dx * t, a.y + dy * t)
    }
    // A dimension's value stays within twice what it measures of it, so it can't lose its line.
    // 44 px at least, or a tiny dimension's value could never clear its line.
    function keptNear(p, a, b) {
        const near = nearestOn(p, a, b), far = Math.hypot(p.x - near.x, p.y - near.y)
        const most = Math.max(44, 1.98 * Math.hypot(b.x - a.x, b.y - a.y))
        return far <= most ? p : Qt.point(near.x + (p.x - near.x) * most / far, near.y + (p.y - near.y) * most / far)
    }
    function dimensionSpot(a, b, type) {
        const mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2
        if (type !== "length")
            return Qt.point(mx, my)
        let nx = -(b.y - a.y), ny = b.x - a.x
        const len = Math.hypot(nx, ny) || 1
        if (ny > 0 || (ny === 0 && nx > 0)) { nx = -nx; ny = -ny }
        return Qt.point(mx + nx / len * 20, my + ny / len * 20)
    }

    // A sketch place (u, v mm) → window pixels.
    function planeToScreen(u, v) {
        const p = dimPlane
        return toScreen(p.origin.plus(p.xAxis.times(u)).plus(p.yAxis.times(v)))
    }
    readonly property var labelPlaces: { viewTick; width; height; return placeLabels(dimensions) }
    // A value is pinned on the sketch where it first shows (owner, 2026-11-13): from then on it stays there at any
    // zoom until dragged, and Export DXF puts it exactly there. Values from older files are pinned when shown.
    onLabelPlacesChanged: Qt.callLater(pinLabels)
    function pinLabels() {
        if (!dimSketchId || !dimPlane || !labelSpots.length)
            return
        const pins = []
        for (let i = 0; i < dimensions.length; i++) {
            const d = dimensions[i]
            if (d.placed)
                continue
            const look = angleLooks[i]
            if (d.type === "angle") {
                if (look)
                    pins.push({ id: d.id, u: look.along1, v: look.along2 })
                continue
            }
            const s = labelSpots[i]
            const at = s ? dimOnPlane(s.x, s.y) : null
            if (at)
                pins.push({ id: d.id, u: at.u - d.mid_u, v: at.v - d.mid_v })
        }
        if (pins.length)
            doc.pinDimensionLabels(dimSketchId, pins)
    }
    readonly property var labelSpots: labelPlaces.spots || []
    readonly property var angleLooks: labelPlaces.looks || []
    function placeLabels(dims) {
        if (!dimSketchId || !dimPlane || !dims.length)
            return {}
        const g = doc.sketchGeometry(dimSketchId)
        const avoid = [planeToScreen(0, 0)]
        for (const p of g.points)
            if (!p.rim && !p.hidden)
                avoid.push(planeToScreen(p.u, p.v))
        for (const l of g.lines) {
            const a = g.points.find(q => q.id === l.a), b = g.points.find(q => q.id === l.b)
            if (a && b)
                avoid.push(planeToScreen((a.u + b.u) / 2, (a.v + b.v) / 2))
        }
        const taken = [], spots = [], looks = []
        const clear = (c, w, h) => avoid.every(q => Math.abs(q.x - c.x) >= w / 2 + 8 || Math.abs(q.y - c.y) >= h / 2 + 8)
                                   && taken.every(r => Math.abs(r.x - c.x) >= (r.w + w) / 2 + 4 || Math.abs(r.y - c.y) >= (r.h + h) / 2 + 4)
        for (const d of dims) {
            let look = d.type === "angle" ? angleLook(d, null, 0) : null
            const w = dimMetrics.advanceWidth(Units.show(look ? look.shown : d.value, d.unit)) + 14, h = 22
            const a = toScreen(d.a), b = toScreen(d.b)
            let spot
            if (look) {
                // An angle's value stays in the middle of its arc: the arc grows (or shrinks) to
                // take it clear.
                if (!d.placed)
                    for (let k = 0; k <= 14 && !clear(look.spot, w, h); k++)
                        for (const g of k ? [k * 10, -k * 10] : [0]) {
                            const next = angleLook(d, null, g)
                            if (clear(next.spot, w, h)) {
                                look = next
                                k = 99
                                break
                            }
                        }
                spot = look.spot
            } else if (d.placed) {
                spot = planeToScreen(d.mid_u + d.label_u, d.mid_v + d.label_v)
            } else {
                const base = dimensionSpot(a, b, d.type)
                const len = Math.hypot(b.x - a.x, b.y - a.y)
                const along = len > 1e-6 ? Qt.point((b.x - a.x) / len, (b.y - a.y) / len) : Qt.point(1, 0)
                const side = Qt.point(-along.y, along.x), back = p => Qt.point(-p.x, -p.y)
                // A length's spot is already out to one side: further out that way first.
                const mx = (a.x + b.x) / 2, my = (a.y + b.y) / 2, off = Math.hypot(base.x - mx, base.y - my)
                const out = off > 1 ? Qt.point((base.x - mx) / off, (base.y - my) / off) : side
                const ways = d.type === "radius" || d.type === "diameter" ? [along, back(along), out, back(out)]
                                                                         : [out, back(out), along, back(along)]
                spot = base
                search: for (let k = 0; k <= 14; k++)
                    for (const dir of k ? ways : [Qt.point(0, 0)]) {
                        const c = Qt.point(base.x + dir.x * k * 10, base.y + dir.y * k * 10)
                        if (clear(c, w, h)) {
                            spot = c
                            break search
                        }
                    }
            }
            taken.push({ x: spot.x, y: spot.y, w: w, h: h })
            spots.push(spot)
            looks.push(look)
        }
        return { spots: spots, looks: looks }
    }

    // An angle dimension's look (owner, 2026-10-30): a dashed arc round the corner, from one
    // line to the other, an arrow at each end, dashed lines out from a line's end when the arc
    // is past it (or short of it), and the value in the middle of the arc. Which of the
    // corner's four sides it's on is where it was dragged to (`at`, a sketch place; with
    // sideOnly, just the side), else where it was left (label_u/v: along the first line and the
    // second from the corner), else the side it was made on, towards the lines' middles. Between the arms it shows that
    // side's angle: so the inside of a corner shows the inside angle, and dragged across a
    // line it shows the other one (180° less it). Its radius is how far out it was dragged;
    // left alone, 60% of the way to the nearer middle, 90 to 150 px (plus `grow` px when a
    // value's in the way; never under 50 px). Returns {arc, arrows, ext (screen polylines), spot, shown (the
    // value it shows, radians), flipped (shown = 180° less the stored value), along1, along2}
    // or null when the lines don't cross.
    function angleLook(d, at, grow) {
        const f = d.frame
        if (!f || f.parallel || !dimPlane)
            return null
        const X = { u: f.cross[0], v: f.cross[1] }, e1 = { u: f.e1[0], v: f.e1[1] }, e2 = { u: f.e2[0], v: f.e2[1] }
        const den = e1.u * e2.v - e1.v * e2.u
        const toPx = (u, v) => { const q = planeToScreen(u, v); return Qt.point(q.x, q.y) }
        const x0 = toPx(X.u, X.v), x1 = toPx(X.u + e1.u * 10, X.v + e1.v * 10)
        const perMm = Math.max(1e-6, Math.hypot(x1.x - x0.x, x1.y - x0.y) / 10)
        const mid = e => ({ u: (e[0] + e[2]) / 2, v: (e[1] + e[3]) / 2 })
        const m1 = mid(f.ends1), m2 = mid(f.ends2)
        const t1 = (m1.u - X.u) * e1.u + (m1.v - X.v) * e1.v, t2 = (m2.u - X.u) * e2.u + (m2.v - X.v) * e2.v
        let s1, s2, r = Math.min(150, Math.max(90, Math.min(Math.abs(t1), Math.abs(t2)) * perMm * 0.6)) / perMm
        // label_u/v without `placed`: only which side it was made on (askDimension), not where.
        const w = at ? { u: at.u - X.u, v: at.v - X.v }
                : d.label_u || d.label_v ? { u: e1.u * d.label_u + e2.u * d.label_v, v: e1.v * d.label_u + e2.v * d.label_v } : null
        if (w && Math.hypot(w.u, w.v) > 1e-9) {
            const a = (w.u * e2.v - w.v * e2.u) / den, b = (e1.u * w.v - e1.v * w.u) / den
            s1 = a < 0 ? -1 : 1
            s2 = b < 0 ? -1 : 1
            if (at ? !at.sideOnly : d.placed)
                r = Math.hypot(w.u, w.v)
        } else if (Math.abs(t1) >= Math.abs(t2)) {      // towards the middle of the line further out
            s1 = t1 < 0 ? -1 : 1
            s2 = s1 * d.side
        } else {
            s2 = t2 < 0 ? -1 : 1
            s1 = s2 * d.side
        }
        if (at || !d.placed)          // a pinned one is exactly where it was left, at any zoom (Export DXF draws it there)
            r = Math.max(50 / perMm, r + (grow || 0) / perMm)
        const a1 = { u: e1.u * s1, v: e1.v * s1 }, a2 = { u: e2.u * s2, v: e2.v * s2 }
        const from = Math.atan2(a1.v, a1.u)
        const sweep = Math.atan2(a1.u * a2.v - a1.v * a2.u, a1.u * a2.u + a1.v * a2.v)
        const arc = []
        for (let i = 0; i <= 40; i++) {
            const t = from + sweep * i / 40
            arc.push(toPx(X.u + r * Math.cos(t), X.v + r * Math.sin(t)))
        }
        const arrow = (tip, back) => {
            const l = Math.hypot(tip.x - back.x, tip.y - back.y) || 1
            const dx = (tip.x - back.x) / l, dy = (tip.y - back.y) / l
            const w1 = Qt.point(tip.x - dx * 8 - dy * 3.5, tip.y - dy * 8 + dx * 3.5)
            const w2 = Qt.point(tip.x - dx * 8 + dy * 3.5, tip.y - dy * 8 - dx * 3.5)
            return [tip, w1, w2, tip]
        }
        // From a line's nearer end to just past the arc, when the arc isn't on the line itself.
        const ext = []
        for (const [ends, arm, axis] of [[f.ends1, a1, f.axis1], [f.ends2, a2, f.axis2]]) {
            if (axis)
                continue
            const ta = (ends[0] - X.u) * arm.u + (ends[1] - X.v) * arm.v, tb = (ends[2] - X.u) * arm.u + (ends[3] - X.v) * arm.v
            const lo = Math.min(ta, tb), hi = Math.max(ta, tb), over = 3 / perMm
            const run = r > hi ? [hi, r + over] : r < lo ? [r - over, lo] : null
            if (run && run[1] - run[0] > over * 1.5)
                ext.push([toPx(X.u + arm.u * run[0], X.v + arm.v * run[0]), toPx(X.u + arm.u * run[1], X.v + arm.v * run[1])])
        }
        const flipped = s1 * s2 !== d.side
        const half = from + sweep / 2
        const along = { u: X.u + r * Math.cos(half) - X.u, v: X.v + r * Math.sin(half) - X.v }
        return {
            arc: arc, ext: ext,
            arrows: [arrow(arc[0], arc[1]), arrow(arc[40], arc[39])],
            spot: toPx(X.u + along.u, X.v + along.v),
            shown: flipped ? Math.PI - d.value : d.value, flipped: flipped,
            along1: (along.u * e2.v - along.v * e2.u) / den, along2: (e1.u * along.v - e1.v * along.u) / den
        }
    }

    // Fusion's "Perspective with Ortho Faces" (owner, 2026-10-30 in Sketch mode; everywhere 2026-11-20: "general off
    // direct face viewing to be perspective. And then when you click a face of the cube, it switches to orthographic"):
    // no perspective while the view looks straight along one of the cube's faces (Top, Front, Right...: the model's
    // axes), or straight at the open sketch (as it opens, and through any pan or zoom), so a box drawn takes just what
    // it looks to; turned off square (orbiting, a cube corner or edge) it's perspective again. Within about 0.8°.
    // A switch between the camera modes (perspective, orthographic, this) is to come.
    readonly property bool sketchOrtho: {
        viewTick
        const f = camera.forward
        if (Math.max(Math.abs(f.x), Math.abs(f.y), Math.abs(f.z)) > 0.9999)
            return true
        if (!sketch.active || !sketch.plane)
            return false
        const n = sketch.plane.normal
        return Math.abs(f.x * n.x + f.y * n.z - f.z * n.y) > 0.9999      // engine → scene: (x, z, -y)
    }

    // The open sketch's dimensions, and a tick whenever the view moves (their labels follow).
    property var dimensions: []
    property int viewTick: 0
    function refreshDimensions() {
        dimensions = dimSketchId ? doc.sketchDimensions(dimSketchId) : []
    }
    // Whose dimensions are drawn: the open sketch's, or, in Export DXF with "Include dimensions" ticked, the
    // exported sketch's, as a preview of the file (owner, 2026-11-13; shown only, not draggable or editable).
    readonly property bool dxfDimsPreview: !sketch.active && dxfTool.open && dxfTool.dims && dxfTool.picked.length > 0
    readonly property int dimSketchId: sketch.active ? sketch.sketchId : dxfDimsPreview ? dxfTool.picked[0].id : 0
    readonly property var dimPlane: sketch.active ? sketch.plane : dimSketchId ? doc.sketchPlane(dimSketchId) : null
    onDimSketchIdChanged: refreshDimensions()
    // A window point on that sketch's plane, {u, v} mm, or null.
    function dimOnPlane(x, y) {
        const p = dimPlane
        if (!p)
            return null
        const r = selection.rayAt(x, y), along = r.direction.dotProduct(p.normal)
        if (Math.abs(along) < 1e-9)
            return null
        const at = r.origin.plus(r.direction.times(p.origin.minus(r.origin).dotProduct(p.normal) / along)).minus(p.origin)
        return { u: at.dotProduct(p.xAxis), v: at.dotProduct(p.yAxis) }
    }

    // Fusion's Save / Save As. Save asks for a name only the first time.
    function save() {
        if (!doc.filePath)
            return saveAs()
        const why = doc.saveInBackground(doc.filePath)   // the popup while it runs; fileJobFinished says how it went
        if (why)
            sketch.say(why)
    }
    function saveAs() {
        saveDialog.currentFolder = doc.filePath ? "file://" + doc.filePath.substring(0, doc.filePath.lastIndexOf("/")) : saveFolder
        saveDialog.selectedFile = saveDialog.currentFolder + "/" + (doc.filePath ? doc.filePath.split("/").pop() : "Untitled.omamake")
        dialogLook.setDark(!theme.light)
        saveDialog.open()
    }
    // Load (Fusion's Open; owner, 2026-10-30: Load and Save, "open" still finds it): into this
    // window while it holds nothing yet, else a new window (so nothing here is lost, like
    // Fusion's new tab).
    function load() {
        loadDialog.currentFolder = doc.filePath ? "file://" + doc.filePath.substring(0, doc.filePath.lastIndexOf("/")) : saveFolder
        dialogLook.setDark(!theme.light)
        loadDialog.open()
    }
    function loadFile(url) {
        if (!doc.untouched()) {
            doc.openInNewWindow(url)
            return
        }
        sketch.picking = false
        sketchTools.cancel()
        selection.clear()
        const why = doc.openFrom(url)
        if (why)
            return sketch.say(why)
        if (doc.openMeshComing())
            root.homeWhenDrawn = true   // homed when they land (onOpenMeshLanded), once
        else
            navigation.home()
        sketch.say("Loaded " + doc.filePath.split("/").pop())
    }
    // The one file picker for importing and exporting (owner, 2026-11-13): Import STEP, Import Mesh, Export (STEP)
    // and Export DXF all open this same dialog, so a change to it reaches every one of them.
    // `spec`: {title, save, filters, suffix, folder, name, done(url)}; folder defaults to the design's own.
    property var pickDone: null
    function pickFile(spec) {
        filePicker.title = spec.title
        filePicker.fileMode = spec.save ? FileDialog.SaveFile : FileDialog.OpenFile
        filePicker.nameFilters = spec.filters
        filePicker.defaultSuffix = spec.suffix || ""
        filePicker.currentFolder = spec.folder || (doc.filePath ? "file://" + doc.filePath.substring(0, doc.filePath.lastIndexOf("/")) : saveFolder)
        if (spec.name)
            filePicker.selectedFile = filePicker.currentFolder + "/" + spec.name
        pickDone = spec.done
        dialogLook.setDark(!theme.light)
        filePicker.open()
    }
    // Export STEP (owner, 2026-10-31; GB-082): the bodies StepTool picked (one body, or every body in a
    // component; the top one is the whole design), named after what was picked.
    function exportBody(bodies, name) {
        pickFile({ title: "Export STEP", save: true, filters: ["STEP files (*.step *.stp)"], suffix: "step", name: (name || doc.exportName()) + ".step",
                   done: url => {
                       const why = doc.exportInBackground(url, bodies)   // the popup while it runs; onFileJobFinished
                       if (why)
                           sketch.say(why)
                   } })
    }
    // Export DXF (owner, 2026-11-13): the sketch DxfTool set up, laid flat as the user oriented it. A reopened
    // export starts in its own file's folder, under its own name.
    function exportDxf(id, way) {
        const saved = way.row >= 0 ? doc.dxfExport(way.row).path : ""
        pickFile({ title: "Export DXF", save: true, filters: ["DXF drawings (*.dxf)"], suffix: "dxf",
                   folder: saved ? "file://" + saved.substring(0, saved.lastIndexOf("/")) : "",
                   // a saved design's name goes first; an unsaved one has none yet ("(Unsaved)" isn't a name, owner)
                   name: saved ? saved.split("/").pop() : (doc.filePath ? doc.exportName() + "-" : "") + (dxfTool.picked.length ? dxfTool.picked[0].name : "Sketch") + ".dxf",
                   done: url => {
                       const why = doc.exportSketchDxf(url, id, way)
                       sketch.say(why ? why : "Exported the sketch" + (way.dims ? " with its dimensions" : "") + " to " + url.split("/").pop()
                                              + ". It's listed under the sketch in the Browser: double-click it to export it again.")
                       if (!why)
                           dxfTool.cancel()
                   } })
    }
    // Import STEP and Mesh (owner, 2026-10-30): reads in the background, the panel below shows how far
    // it's got and for how long; the view flies to the model when it lands.
    function importFrom(kind) {
        pickFile(kind === "mesh" ? { title: "Import Mesh", filters: ["Mesh files (*.stl *.obj *.STL *.OBJ)"], done: url => doc.importFile(url) }
                                 : { title: "Import STEP", filters: ["STEP files (*.step *.stp *.STEP *.STP)"], done: url => doc.importFile(url) })
    }

    // Toggle Construction (Fusion's Normal/Construction; X or its sketch bar button, owner
    // 2026-10-30): the selected lines, arcs, circles and curves all turn construction, a mixed
    // selection too (or all back to normal, when they all are); with nothing selected, or while a
    // tool is on, it flips the Construction switch for what's drawn next.
    function toggleConstruction() {
        const parts = sketchTools.tool ? []
                    : selection.selected.filter(p => ["sketch_line", "sketch_arc", "sketch_curve"].includes(p.kind))
        if (parts.length) {
            doc.toggleSketchConstruction(sketch.sketchId, parts)
            return
        }
        sketchTools.construction = !sketchTools.construction
        sketch.say(sketchTools.construction ? "What you draw now is construction (X again for normal)" : "What you draw now is normal again")
    }

    // Find Profile Gaps (owner, 2026-10-30; not in Fusion): one click rings in red, for 10 s,
    // every place two lines come within 1 mm without being joined (profiles.h), kept up to date
    // as lines are drawn and moved meanwhile. Esc, or leaving the sketch, takes them away
    // sooner; clicking again starts the 10 s again. Not a switch (owner). The sketch bar's
    // stepper shows how many, and its arrows fly the view to each in turn: once stepping, the
    // rings stay until Esc (owner, round 19).
    property bool gapsOn: false                                 // the rings are showing
    property int gapAt: -1                                      // the gap stepped to, -1 before stepping
    property bool gapsFading: false                             // ...or still fading out
    readonly property real gapLimit: 1.0                        // mm
    property int sketchTick: 0                                  // counts sketch changes
    readonly property var profileCheck: { sketchTick; return (gapsOn || gapsFading) && sketch.active ? doc.sketchProfiles(sketch.sketchId, gapLimit)
                                                                                                    : { profiles: [], gaps: [] } }
    readonly property int gapCount: profileCheck.gaps.length
    onGapCountChanged: {                                        // a gap closed or opened
        if (gapAt >= gapCount)
            gapAt = gapCount - 1
        if (gapsOn && gapCount === 0)
            gapsTimer.restart()                                 // all closed: end in 10 s as usual
        if (gapsOn)
            tellGaps()
    }
    function showGaps() {
        gapsOn = true
        gapsFading = false
        if (gapAt < 0)                                          // stepping: no timer
            gapsTimer.restart()
        tellGaps()
    }
    // Fly to the next (by +1) or previous (-1) gap, keeping the view's direction, close enough
    // that the gap shows clearly inside its ring. Stops the 10 s.
    function stepGap(by) {
        const n = gapCount
        if (!gapsOn || n === 0)
            return
        gapsTimer.stop()
        gapAt = gapAt < 0 ? (by > 0 ? 0 : n - 1) : (gapAt + by + n) % n
        const g = profileCheck.gaps[gapAt], a = g.a.at, b = g.b.at
        const radius = Math.max(3, g.size * 10)                 // mm round the gap
        navigation.restoreView({ yaw: navigation.yaw, pitch: navigation.pitch,
                                 distance: radius / Math.sin(navigation.fov * Math.PI / 360) * 1.6,
                                 center: Qt.vector3d((a.x + b.x) / 2, (a.z + b.z) / 2, -(a.y + b.y) / 2) })
    }
    function hideGaps() {
        if (!gapsOn)
            return
        gapsTimer.stop()
        gapAt = -1
        gapsFading = true
        gapsOn = false
    }
    // Gaps found: the stepper says how many. None: the guide says so.
    function tellGaps() {
        const closed = profileCheck.profiles.length
        if (!gapCount)
            sketch.say("No gaps under 0.039 in · " + closed + (closed === 1 ? " closed profile" : " closed profiles"))
    }

    function fixSelected() {
        const points = sketchTools.selectedPoints()
        if (!points.length) {
            sketchTools.use("fix")
            sketch.say("Click points or lines to fix them, or to let them go.")
            return
        }
        doc.fixSketchPoints(sketch.sketchId, points)
    }

    // The lines and points drawn in sketches: every shown sketch. The open one too unless its
    // eye hid it (owner, 2026-10-30: hidden to see the model behind it while still in it); then
    // its values and constraint badges go too, and nothing of it can be picked. Tools still
    // work, and what they draw stays hidden with it until its eye shows it again.
    // Their thickness stays the same on screen at any zoom.
    readonly property bool openSketchShown: sketch.active && visibleKeys["s" + sketch.sketchId] !== false
    readonly property string hiddenNote: "This sketch is hidden; you're still in it. Its eye in the Browser shows it again."
    onOpenSketchShownChanged: {
        if (sketch.active && !openSketchShown) {
            selection.clear()
            sketch.say(hiddenNote)
        } else if (sketch.message === hiddenNote) {
            sketch.say("")
        }
    }
    // Every shown sketch's closed profiles, lightly shaded (Fusion's profile shading): only when
    // a sketch changes or is shown or hidden, never on a zoom.
    // Fusion's Sketch Palette switches, for this run: Show Points and Show Projected Geometries
    // leave what's off neither drawn nor picked; profiles still count it, as snapping does.
    property bool showDimensions: true
    property bool showConstraints: true
    property bool showPoints: true
    property bool showProjected: true
    // The Selection menu (was Selectable): what a plain click or hover may pick while sketching (Selection.allow).
    property bool selLines: true
    property bool selPoints: true
    property bool selConstraints: true
    property bool selProfiles: true
    property bool selConstruction: true
    property bool selProjected: true
    property bool selOrigin: true
    property bool selFaces: true
    property bool selEdges: true
    property bool selBodyPoints: true
    property bool selOutside: true
    // Select Through (owner, 2026-11-02): global, in the Selection menu of both modes; what a box
    // takes, and what a click or hover can reach, no longer stops at the model's front.
    property bool selectThrough: false
    function sketchShows() {
        doc.setSketchShows(showPoints, showProjected)
        selection.clear()
        drawSketches()
    }
    function drawProfiles() {
        const ids = []
        for (const k in visibleKeys)
            if (k[0] === "s" && visibleKeys[k])
                ids.push(parseInt(k.slice(1)))
        for (const id of root.editSketches)       // GB-102: an edited extrude's sketch, shown while it is open
            if (!ids.includes(id))
                ids.push(id)
        // Outside the active component (owner, 2026-11-19, as Fusion): drawn grey and see-through.
        const out = ids.filter(id => id !== sketch.sketchId && !doc.sketchInActive(id))
        doc.fillProfiles(sketchProfiles, ids.filter(id => !out.includes(id)))
        doc.fillProfiles(outsideProfiles, out)
        // Picking: every shown sketch's profiles; while sketching, the open sketch's only.
        selection.profileSketches = sketch.active ? (openSketchShown ? [sketch.sketchId] : []) : ids
        selection.outsideSketches = ids
    }
    function drawSketches() {
        const ids = []
        for (const k in visibleKeys)
            if (k[0] === "s" && visibleKeys[k])
                ids.push(parseInt(k.slice(1)))
        for (const id of root.editSketches)
            if (!ids.includes(id))
                ids.push(id)
        let t = Date.now()
        const lap = what => { if (frameMeter.on) { const n = Date.now(); console.log("sketch stage " + what + " " + (n - t) + " ms, " + ids.length + " sketch(es)"); t = n } }
        if (view.height < 1)   // no size yet: drawn when it has one (onHeightChanged below), never a pixel as the whole view
            return
        const radius = navigation.distance * selection.perPixel() * 1.1
        const out = ids.filter(id => id !== sketch.sketchId && !doc.sketchInActive(id))
        lap("which")
        doc.fillSketches(sketchDrawn, sketchFull, sketchConstruction, sketchConstructionFull, sketchProjected, sketchProjectedDashed,
                         ids.filter(id => !out.includes(id)), radius)
        lap("active ones filled")
        if (outsideSketchLines.count === 6) {   // made once the scene is (onCountChanged draws again)
            const o = i => outsideSketchLines.objectAt(i).geometry
            doc.fillSketches(o(0), o(1), o(2), o(3), o(4), o(5), out, radius)
        }
        lap("others filled")
        doc.fillSegments(sketchPreview, sketchTools.preview, radius, sketchTools.construction)
        lap("preview filled")
    }
    onVisibleKeysChanged: {
        let t = Date.now()
        const lap = what => { if (frameMeter.on) { const n = Date.now(); console.log("visible stage " + what + " " + (n - t) + " ms"); t = n } }
        doc.showBodies(Object.keys(visibleKeys).filter(k => k[0] === "b" && visibleKeys[k]).map(k => Number(k.slice(1))))
        lap("bodies shown")
        drawSketches(); lap("sketches")
        drawProfiles(); lap("profiles")
    }
    function redrawSketchesPaced() {
        if (Date.now() - root.sketchDrawnAt >= 50) { root.sketchDrawnAt = Date.now(); sketchRedrawLater.stop(); root.drawSketches() }
        else sketchRedrawLater.restart()
    }
    property double sketchDrawnAt: 0






    function fillModel() { doc.fillSplit(faces, edges, outsideFaces, outsideEdges); doc.fillThreadMarks(threadMarks) }

    Component.onCompleted: {
        for (const p of [extrudeTool, revolveTool, planeTool, chamferTool, filletTool, threadTool, dxfTool, stepTool])   // keysBackFrom
            p.openChanged.connect(() => root.keysBackFrom(p))
        root.fillModel()
        refreshCplanes()
        if (doc.openMeshComing())
            root.homeWhenDrawn = true   // a file given at start: homed once its bodies are drawn (onOpenMeshLanded)
        else
            navigation.home()
        if (openNote)
            sketch.say(openNote)
        recoverAsk.ask()          // GB-089: a design left by a memory stop
    }



    function escPressed() {
        if (escKeys.press())
            root.escExit()
        else
            root.escStep()
    }
    // A box being typed in: TextInput / TextEdit (they have both of these; so do TextField and TextArea, which
    // inherit them). Used by Esc and by S (textBoxFocused).
    function typingIn(item) {
        return !!item && item.cursorPosition !== undefined && typeof item.deselect === "function"
    }
    // One Esc. True when something was stepped out of.
    function escStep() {
        if (componentPicking) { endComponentPick(); return true }      // New Component's pick: one Esc is enough
        if (fitPicking) { endFitPick(); return true }                  // Fit's pick: one Esc too
        if (search.open) { search.open = false; return true }
        if (modeMenu.open) { modeMenu.close(); return true }
        if (planeMenu.open) { planeMenu.close(); return true }
        if (!parametersWindow.open && !threadWindow.open && !keyBindingsWindow.open && !breakAsk.shown && !meshAsk.shown && sketch.active)
            return root.sketchEscStep()
        if (dimInput.open) { dimInput.cancel(); return true }     // the box only
        const focused = root.activeFocusItem
        for (let f = focused; f; f = f.parent)
            if (typeof f.escStep === "function" && f.escStep())
                return true
        if (typingIn(focused)) {
            focused.deselect()
            enterKey.forceActiveFocus()                           // the keys back to the window, the text as typed
            return true
        }
        if (parametersWindow.open || threadWindow.open || keyBindingsWindow.open || breakAsk.shown || meshAsk.shown)
            return false                                          // over everything: nothing under them is touched
        if (extrudeTool.open && extrudeTool.stopPick())
            return true
        if (revolveTool.open && revolveTool.stopPick())
            return true
        if (dxfTool.open && dxfTool.stopLine())
            return true
        if (stepTool.open && stepTool.stopHover())
            return true
        if (threadTool.open && threadTool.escStep())
            return true
        if (sketchTools.pickedConstraints.length) { sketchTools.pickedConstraints = []; return true }
        if (root.gapsOn) { root.hideGaps(); return true }
        if (navigation.panMode) { navigation.panMode = false; return true }
        if (!root.toolInUse && selection.selected.length) {               // nothing on: the highlight goes
            selection.clear()
            return true
        }
        return false
    }
    // One Esc in a sketch (owner, GB-081 correction): the sketch tool in use stops at once, as before GB-081
    // (a box of its being typed in is left too); a text being edited is put down as written; never the
    // sketch itself, that's two quick presses.
    function sketchEscStep() {
        const focused = root.activeFocusItem
        if (dimInput.open)
            dimInput.cancel()
        if (sketchTools.tool) {
            toolOptions.leave()
            sketchTools.cancel()
            if (typingIn(root.activeFocusItem))
                enterKey.forceActiveFocus()
            return true
        }
        if (textEdit.typing || textEdit.curve) {
            textEdit.finish()                     // put down as written; nothing is removed
            return true
        }
        if (typingIn(focused)) {
            focused.deselect()
            enterKey.forceActiveFocus()
            return true
        }
        if (sketchTools.pickedConstraints.length) { sketchTools.pickedConstraints = []; return true }
        if (root.gapsOn) { root.hideGaps(); return true }
        if (navigation.panMode) { navigation.panMode = false; return true }
        if (selection.selected.length) { selection.clear(); return true }
        return false
    }
    // Two quick Esc presses: the top tool goes (the first press has already stepped out of its part).
    // In a sketch it's Finish Sketch, tool or not (the first press has already stopped the tool).
    // A tool in use (owner, GB-087 follow-up, t395u): the one test for it, the same tools a double Esc leaves
    // (escExit below; keep the two in step when a tool is added) plus a file dialog or an import on its way.
    // The search keys (S, Ctrl+Space) are off while it's true: finish or cancel the tool first. One Esc uses it
    // too (escStep: with no tool on, the selection is cleared). In a sketch with no sketch tool on it's false.
    readonly property bool toolInUse: parametersWindow.open || threadWindow.open || keyBindingsWindow.open || breakAsk.shown || meshAsk.shown || sketch.picking || componentPicking || fitPicking
                                      || deleteAsk.shown
                                      || extrudeTool.open || revolveTool.open || planeTool.open || dxfTool.open || stepTool.open || chamferTool.open || filletTool.open || threadTool.open
                                      || dimInput.open || sketchTools.tool !== "" || !!textEdit.curve
                                      || doc.importing || filePicker.visible || saveDialog.visible || loadDialog.visible
    // GB-106: a delete from the Browser or the Timeline; the picks let go, what happened said.
    function deleteBy(run) {
        browserTree.deleteOpen = false
        historyTimeline.deleteOpen = false
        crossfade(() => {
            const r = run()
            if (r.ok) {
                browserTree.selectedKey = ""
                historyTimeline.pickedStep = -1
                selection.clear()
            }
            sketch.say(r.ok ? r.summary : r.why, 3000)
        })
    }

    function escExit() {
        if (browserTree.renaming !== "") {       // GB-106: the name left as it was
            browserTree.renaming = ""
            return
        }
        if (deleteAsk.shown) {
            deleteAsk.shown = false
            return
        }
        if (browserTree.deleteOpen || historyTimeline.deleteOpen) {
            browserTree.deleteOpen = false
            historyTimeline.deleteOpen = false
            return
        }
        if (componentPicking) {
            endComponentPick()
            return
        }
        if (search.open) search.open = false
        if (modeMenu.open) modeMenu.close()
        if (planeMenu.open) planeMenu.close()
        if (dimInput.open) dimInput.cancel()
        if (parametersWindow.open)
            parametersWindow.closeIt(false)
        else if (threadWindow.open)
            threadWindow.closeIt()
        else if (keyBindingsWindow.open)
            keyBindingsWindow.closeIt()
        else if (breakAsk.shown)
            breakAsk.shown = false
        else if (meshAsk.shown) {
            meshAsk.shown = false
            meshAsk.redoing = null
        }
        else if (sketch.active) {
            toolOptions.leave()
            if (sketchTools.tool)
                sketchTools.cancel()
            if (textEdit.curve)
                textEdit.finish()
            sketchTools.pickedConstraints = []
            sketch.finish()
        }
        else if (sketch.picking)
            sketch.picking = false
        else if (extrudeTool.open) {
            extrudeTool.stopPick()
            extrudeTool.cancel()
        }
        else if (revolveTool.open)
            revolveTool.cancel()
        else if (planeTool.open)
            planeTool.cancel()
        else if (dxfTool.open)
            dxfTool.cancel()
        else if (stepTool.open)
            stepTool.cancel()
        else if (chamferTool.open || filletTool.open || threadTool.open) {
            chamferTool.cancel()
            filletTool.cancel()
            threadTool.cancel()
        } else
            selection.clear()
    }
    // Sketch mode's keys (DefaultKeys.js; owner, 2026-10-30): every sketch tool's and
    // constraint's `keys`, and each family's (Families.js). A family's key runs its default
    // kind, the same one the search's Enter runs, and counts as a use of it. Only in a sketch,
    // only sketch tools (the search holds nothing else there), and never while a box is being
    // typed in. Ctrl keys (Save, Load…) are their own Shortcuts below.
    readonly property bool sketchKeysOn: sketch.active && !sketch.picking && !search.open && !modeMenu.open
                                         && !planeMenu.open && !dimInput.open && !toolOptions.typing && !keyBindingsWindow.open
    // Keyboard Bindings (GB-097): any bound command, whatever its keys (Ctrl ones too), except those with a
    // Shortcut of their own (Load, Save, Save As, Quit).
    readonly property var ownShortcuts: ["Load", "Save", "Save As", "Quit OmaMake"]
    readonly property var oneKeyTools: sketch.active ? search.commands.concat(Object.values(search.familyRows))
                                                       .filter(c => c.seq && !ownShortcuts.includes(c.id)) : []
    // Model mode's keys for any other command given keys in Keyboard Bindings (GB-097); Extrude, Fillet and
    // Chamfer have their own below. Not while a tool is in use, as S.
    readonly property var modelKeyTools: sketch.active ? []
        : search.commands.concat(Object.values(search.familyRows))     // a model family's key too (Construction Plane)
            .filter(c => c.seq && !ownShortcuts.includes(c.id) && !["Extrude", "Fillet", "Chamfer"].includes(c.id))
    // Space: the last sketch tool or constraint again (Fusion's Repeat Last Command).
    property string lastSketchTool: ""
    // Shift+F Fillet, Shift+C Chamfer (owner, pt157u, GB-055: Fusion has F for Fillet and none for Chamfer;
    // F is the sketch's Fillet here, and in a sketch Shift+F / Shift+C stay Fix/UnFix and Coincident).
    // Model only, as E; not while a box is being typed in (a text box takes its own keys first).
    readonly property bool modelKeysOn: !keyBindingsWindow.open && !sketch.active && !sketch.picking && !search.open && !modeMenu.open && !planeMenu.open
                                        && !dimInput.open && !toolOptions.typing && !extrudeTool.open && !revolveTool.open && !planeTool.open && !doc.working
    // S: the command search, in the model and in a sketch (Fusion's S opens its shortcuts box; owner, GB-087).
    // Never while a text cursor is in a box (any TextInput / TextEdit that takes typing: the dimension box,
    // Extrude's and the tools' number boxes, the search field, a sketch text, ...): there S is typed.
    // Ctrl+Space works there too. Neither while a tool is in use (root.toolInUse; owner, GB-087 follow-up).
    readonly property bool textBoxFocused: {
        const f = root.activeFocusItem
        return typingIn(f) && !f.readOnly
    }
    // Extrude from a sketch (owner, GB-083; Fusion's E in a sketch): the sketch is finished, as Fusion does when
    // Extrude starts there, and Extrude opens with the closed profile areas that were selected in it (none: it
    // waits for them, as when E is pressed in the model). A drawing tool on, a dimension box, a written text
    // being edited are all put away first, as Finish Sketch does.
    property var pendingExtrude: null
    function extrudeFromSketch() {
        if (!sketch.active || doc.working)
            return
        const profiles = selection.selected.filter(p => p.kind === "profile")
        if (dimInput.open)
            dimInput.cancel()
        toolOptions.leave()
        if (sketchTools.tool)
            sketchTools.cancel()
        if (textEdit.curve)
            textEdit.finish()
        sketchTools.pickedConstraints = []
        root.pendingExtrude = profiles
        sketch.finish()
    }
    function startPendingExtrude() {
        const profiles = root.pendingExtrude
        root.pendingExtrude = null
        if (!profiles || sketch.active)
            return
        selection.selected = profiles
        selection.redraw()
        extrudeTool.begin()
    }
    function runKey(command) {
        if (sketchTools.tool && !command.keepsTool) {
            sketchTools.cancel()                 // the tool that was on stops first, prompt and all
            sketch.say("")
        }
        const kind = command.family ? command.def : command
        noteUse(kind.name)
        kind.run()
    }
    // Delete on a picked Browser row or Timeline item (GB-106): its delete buttons slide out.
    readonly property bool deleteKeyReady: !keyBindingsWindow.open && !sketch.active && !root.toolInUse && !search.open && !modeMenu.open
                                           && !planeMenu.open && browserTree.renaming === "" && !doc.editing
                                           && (root.pickedEdges.length > 0
                                               || (browserTree.selectedKey !== "" && browserTree.deletable(browserTree.findNode(browserTree.selectedKey)))
                                               || (historyTimeline.pickedStep >= 0 && historyTimeline.pickedItem >= 0))
    // Edges picked on the model (Delete Edge, owner 2026-12-11): Delete joins the faces either side of each into one.
    readonly property var pickedEdges: selection.selected.filter(p => p.kind === "edge")
    function deleteKey() {
        if (root.pickedEdges.length > 0)
            root.deleteEdges()
        else if (browserTree.selectedKey !== "")
            browserTree.deleteOpen = true
        else
            historyTimeline.deleteOpen = true
    }
    // Delete Edge (owner, 2026-12-11): the picked edges deleted, the faces either side of each joined into ONE surface
    // (no blend, no bow). One history item each time; back-to-back ones share one Timeline marker. A failure says why
    // and changes nothing.
    function deleteEdges() {
        const refs = []
        for (const p of root.pickedEdges) {
            const r = doc.edgeRef(p.index)
            if (r.body)
                refs.push(r)
        }
        if (!refs.length)
            return sketch.say("Those edges aren't on a body.", 6000)
        const r = doc.deleteEdges(refs)
        if (!r.ok)
            return sketch.say(r.why, 10000)
        selection.clear()
    }
    // Ctrl+Z: take back the newest action in the document's history, in Model and Sketch
    // mode alike, one at a time in the order they were done (owner, 2026-10-29). The
    // window follows: undoing a finish reopens that sketch, undoing a start leaves it.
    // Closing a tool panel hands the keys back to the window: a hidden box kept them and swallowed the next key
    // (an E after Extrude, owner 2026-11-03; Ctrl+Z after a Thread change, taken as the box's own text undo,
    // owner 2026-12-10). One rule for every panel.
    function keysBackFrom(panel) {
        if (panel.open)
            return
        for (let f = root.activeFocusItem; f; f = f.parent)
            if (f === panel) {
                enterKey.forceActiveFocus()
                return
            }
    }

    // Ctrl+Z presses waiting for running work or a reopened file's rebuild (undoLast); each done in turn when it can be.
    property int undoWaiting: 0
    function undoWhenReady() {
        if (undoWaiting <= 0)
            return
        const wait = doc.undoWait()
        if (wait === "busy" || wait === "building")
            return
        undoWaiting -= 1
        const left = undoWaiting
        undoWaiting = 0              // undoLast counts this press again if it has to wait after all
        undoLast()
        undoWaiting += left
        if (undoWaiting > 0)
            Qt.callLater(undoWhenReady)
    }
    Connections {
        target: doc
        function onWorkingChanged() { Qt.callLater(root.undoWhenReady) }
        function onImportChanged() { Qt.callLater(root.undoWhenReady) }
        function onBuildChanged() { Qt.callLater(root.undoWhenReady) }
    }

    function undoLast() {
        // Ctrl+Z in the middle of an operation (owner, 2026-11-19): it's let go of, as Esc does, and nothing else is
        // taken back: a tool open (a Timeline edit's too: cancelled, the design as it was), a pick waiting, a question.
        if (componentPicking || sketch.picking || extrudeTool.open || revolveTool.open || planeTool.open || chamferTool.open
                || filletTool.open || threadTool.open || dxfTool.open || stepTool.open || meshAsk.shown || breakAsk.shown) {
            escExit()
            return
        }
        // A sketch reopened from the Timeline with nothing done in it yet (or all of it taken back): out of it,
        // unchanged (the edit is cancelled).
        if (sketch.active && doc.editing && doc.history.length <= editBase) {
            sketchTools.reset()
            sketch.leave()
            return
        }
        // Never dropped (owner, 2026-12-10: Ctrl+Z must ALWAYS work): pressed while work runs, or before a reopened
        // file's rebuild has reached the step, it waits and is done the moment it can be; otherwise it says why not.
        const wait = doc.undoWait()
        if (wait === "busy" || wait === "building") {
            undoWaiting += 1
            sketch.say("Undo" + (undoWaiting > 1 ? " ×" + undoWaiting : "") + " will happen as soon as "
                       + (wait === "busy" ? (doc.workingWhat || "the work").toLowerCase() + " is done" : "the file's steps are rebuilt"), 0)
            return
        }
        if (wait === "failed") {
            sketch.say("Can't undo this step: the file's steps couldn't be rebuilt" + (doc.buildWhy() ? " (" + doc.buildWhy() + ")" : ""), 8000)
            return
        }
        if (wait === "none") {
            sketch.say("Nothing to undo", 3000)
            return
        }
        sketch.picking = false
        sketchTools.reset()
        // GB-102: a whole Timeline edit is one Ctrl+Z (owner, 2026-11-19); the Timeline itself gets no new item.
        if (doc.undoIsEdit()) {
            crossfade(() => { const a = doc.undo(); if (a.summary) sketch.say("Undid: " + a.summary, 0) })
            return
        }
        const history = doc.history
        const next = history.length ? history[history.length - 1] : null
        if (next && next.type === "visibility") {
            crossfade(() => doc.undo())
            return
        }
        const run = () => {
            const action = doc.undo()
            if (action.type === "finish_sketch")
                sketch.open(action.sketch, doc.sketchPlane(action.sketch))
            else if (action.type === "sketch" && sketch.active && sketch.sketchId === action.id)
                sketch.leave()
            else if (action.type === "edit_sketch" && sketch.active && sketch.sketchId === action.sketch)
                sketch.leave()
        }
        // Going back into or out of a sketch from the past fades what was made after it.
        if (next && ((next.type === "finish_sketch" && doc.rewinds(next.sketch))
                     || (next.type === "edit_sketch" && doc.rewinds(0))))
            crossfade(run)
        else
            run()
    }

    // Fusion's Edit Sketch, from a double-click on a sketch in the Timeline or the Browser.
    // A text opened for editing (double click): into its sketch if need be, picked, its words ready to type.
    property var pendingText: null
    function editText(sketchId, curveId) {
        pendingText = { sketch: sketchId, curve: curveId }
        if (!(sketch.active && sketch.sketchId === sketchId))
            editSketch(sketchId)
        pendingTextTimer.restart()
    }
    // Ctrl+Y (owner, 2026-11-07): put back the newest action Ctrl+Z took back, exactly as it was.
    // The window follows, the other way round from undo: redoing a sketch's start or an Edit Sketch
    // goes into it, redoing a finish leaves it.
    function redoLast() {
        undoWaiting = 0          // Ctrl+Y after a waiting Ctrl+Z: the wait let go of, nothing taken back
        sketch.picking = false
        sketchTools.reset()
        if (doc.redoIsEdit()) {
            crossfade(() => { const a = doc.redo(); if (a.summary) sketch.say("Redid: " + a.summary, 0) })
            return
        }
        const next = doc.redoNext()
        if (!next.type)
            return
        // A fit asks its two questions again (owner, 2026-11-11, moved to Fit 2026-11-12): the same answers
        // put it back as it was, others fit again with them, Esc leaves it taken back.
        if (next.type === "fit_surfaces" && !meshAsk.shown)
            return meshAsk.ask(next)
        redoNow(next)
    }
    function redoNow(next) {
        const run = () => {
            const action = doc.redo()
            if (action.type === "finish_sketch" && sketch.active)
                sketch.leave()
            else if (action.type === "sketch")
                sketch.open(action.id, doc.sketchPlane(action.id))
            else if (action.type === "edit_sketch")
                sketch.open(action.sketch, doc.sketchPlane(action.sketch))
        }
        // Into or out of a sketch, or showing or hiding something: faded, as undo does.
        if (next.type === "visibility" || next.type === "finish_sketch" || next.type === "edit_sketch")
            crossfade(run)
        else
            run()
    }
    function editSketch(id) {
        sketchTools.cancel()
        dimInput.close()
        sketch.picking = false
        sketch.edit(id)
    }
    // GB-102 (owner, 2026-11-19): a Timeline item double-clicked goes back in time and reopens its tool with the
    // settings it was made with (Document::beginEdit). When the tool (or the sketch) closes, the edit ends:
    // nothing new, the design is back as it was; else every later step is made again (Document::endEdit).
    // A new kind of step: its tool's editFrom(spec) here, and Document::replayOne (timelineedit.cpp).
    property bool editOpening: false
    property var editSketches: []                 // an extrude's sketches, shown while it is edited
    readonly property bool editHeld: root.toolInUse || sketch.active
    property int editBase: 0               // the history's length when a Timeline edit began (Ctrl+Z out of its sketch)
    // Fit Curved Surfaces on what is selected (owner, 2026-12-07): whole bodies (picked in the view or the Browser) and
    // the Browser's component row, never faces, edges or points alone. Nothing such selected: the bar asks for them,
    // a click picks a body (Ctrl or Shift adds or takes one off), a Browser row adds its bodies or takes them off, and
    // Enter (or the bar's Fit) goes on to the two questions; Esc or Cancel leaves it.
    property bool fitPicking: false
    property var fitBodies: []
    function fitKeys() {
        const keys = selection.selected.filter(p => p.kind === "body").map(p => "b" + p.index)
        const row = browserTree.selectedKey
        if (row && (row[0] === "b" || row[0] === "c"))
            keys.push(row)
        return keys
    }
    function startFit() {
        const bodies = doc.fitBodiesOf(fitKeys())
        if (bodies.length) {
            fitBodies = bodies
            return meshAsk.ask()
        }
        selection.clear()
        browserTree.selectedKey = ""
        browserWasShown = browserTree.shown
        browserTree.shown = true
        selection.clickHook = fitClicked
        fitPicking = true
    }
    function endFitPick() {
        fitPicking = false
        if (selection.clickHook === fitClicked)
            selection.clickHook = null
        browserTree.shown = browserWasShown
    }
    function pickedBodies() { return selection.selected.filter(p => p.kind === "body").map(p => p.index) }
    function fitClicked(part, adding) {
        const ok = part && (part.kind === "face" || part.kind === "edge" || part.kind === "point" || part.kind === "body")
        const body = !ok ? 0 : part.kind === "body" ? part.index : (part.body || doc.currentBody())
        if (!body) {
            if (!adding)
                selection.clear()
            return
        }
        const now = pickedBodies()
        if (!adding)
            return selection.selectBodies([body])
        selection.selectBodies(now.includes(body) ? now.filter(b => b !== body) : now.concat([body]))
    }
    function fitRowPicked(key, name) {
        const ids = key[0] === "b" ? [parseInt(key.slice(1))] : doc.bodiesUnder(parseInt(key.slice(1)))
        const now = pickedBodies()
        const all = ids.every(b => now.includes(b))
        selection.selectBodies(all ? now.filter(b => !ids.includes(b)) : now.concat(ids.filter(b => !now.includes(b))))
    }
    function fitConfirm() {
        const bodies = pickedBodies()
        if (!bodies.length)
            return sketch.say("Select a component or body to fit curved surfaces to first", 3000)
        endFitPick()
        fitBodies = bodies
        meshAsk.ask()
    }
    Shortcut {
        sequences: ["Return", "Enter"]
        enabled: root.fitPicking && !search.open
        onActivated: root.fitConfirm()
    }
    // New Component's parent pick (owner, 2026-11-19).
    property bool componentPicking: false
    property bool browserWasShown: true
    function startComponentPick() {
        selection.clear()
        browserWasShown = browserTree.shown
        browserTree.shown = true
        componentPicking = true
    }
    function endComponentPick() {
        componentPicking = false
        browserTree.shown = browserWasShown
    }
    function componentPicked(id) {
        endComponentPick()
        doc.newComponent(id, false)
    }
    function editStep(step) {
        if (root.toolInUse || sketch.active || doc.working || doc.editing)
            return
        selection.clear()
        const r = doc.beginEdit(step)
        if (!r.ok) {
            sketch.say(r.why, 0)
            return
        }
        editOpening = true
        editBase = doc.history.length
        root.editSketches = r.type === "extrude" ? (r.spec.areas || []).filter(a => a.kind === "sketch").map(a => a.sketch) : []
        Qt.callLater(() => {
            root.drawProfiles()
            root.drawSketches()
            if (r.type === "sketch")
                sketch.open(r.sketch, doc.sketchPlane(r.sketch))
            else if (r.type === "extrude")
                (r.spec.kind === "revolve" ? revolveTool : extrudeTool).editFrom(r.spec)
            else if (r.type === "chamfer")
                chamferTool.editFrom(r.spec)
            else if (r.type === "fillet")
                filletTool.editFrom(r.spec)
            else if (r.type === "thread")
                threadTool.editFrom(r.spec)
            else if (r.type === "construction_plane")
                planeTool.editFrom(r.spec)
            root.editOpening = false
            if (!root.editHeld)
                doc.endEdit()                     // nothing opened: as it was
            else
                sketch.say("Changing " + r.record.summary + ". " + (r.type === "sketch" ? "Finish Sketch" : "OK")
                           + " makes every later step again; " + (r.type === "sketch" ? "nothing changed leaves it as it was." : "Cancel leaves it as it was."), 6000)
        })
    }
    onEditHeldChanged: {
        if (editHeld || !doc.editing || editOpening)
            return
        Qt.callLater(() => { if (!root.editHeld && doc.editing && !root.editOpening) doc.endEdit() })
    }

    readonly property bool edgePreviewShown: chamferTool.previewShown || filletTool.previewShown || threadTool.previewShown
    // What's drawn: the preview stays up after its tool lets go while the model's new triangles are still on their
    // way (Document.modelHanding: a big model is packed off the window's thread), so Done never flashes the old model.
    property bool previewHeld: false
    readonly property bool previewOnScreen: edgePreviewShown || previewHeld
    // The preview's pieces (see previewPieceModels): which set is shown (-1: the one model), and the set being taken in.
    readonly property int previewPieceCount: 16      // Document::kPreviewPieces
    readonly property bool previewDrawn: root.bodyVisible && !rewind.showing && !rewind.framesShowing && previewOnScreen
    property int previewShownSet: -1
    property int previewShownPieces: 0
    property int previewTakingSet: -1
    property int previewTakingCount: 0
    property int previewTakenPieces: 0
    function handPreviewPieces() {
        const all = []
        for (let i = 0; i < previewPieceModels.count; ++i)
            all.push(previewPieceModels.objectAt(i).geometry)
        doc.setPreviewPieces(all)
    }
    onPreviewOnScreenChanged: if (frameMeter.on) console.log("preview " + (previewOnScreen ? "on screen" : "off screen") + (doc.modelHanding ? ", model still on its way (would flash)" : ", model in place"))
    onEdgePreviewShownChanged: if (!edgePreviewShown && doc.modelHanding) previewHeld = true




    // While sketching, what a constraint, a dimension or Ctrl+Z moves glides there (owner, 2026-11-07: "not
    // taking more than 250 ms"): Document::liveTween, drawn each frame of this.
    property real liveT: 1
    onLiveTChanged: {
        if (!liveGlide.running && liveT < 1)
            return
        doc.liveTween(liveT)
        drawSketches()
        drawProfiles()
        refreshDimensions()
    }






}
