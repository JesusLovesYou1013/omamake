    // Both-engine parity probe (tests/parity/run.sh appends this to a copy of Main.qml; test only).
    // Opens PARITY_DOC (a design with its saved solids taken out, so every step is made again in this engine),
    // logs each body's volume, area and face count, then exports STEP the way File > Export STEP does.
    // Lines start "PARITY ".
    property var parPlan: []
    property double parT: 0
    property double parStart: 0
    function parSay(what) { console.log("PARITY " + what) }
    function parThen(list) { root.parPlan = list; root.parT = Date.now() }
    Timer {
        interval: 50; running: root.parPlan.length > 0; repeat: true
        onTriggered: if (!doc.working && Date.now() - root.parT > 300) { root.parT = Date.now(); const next = root.parPlan.shift(); if (next) next() }
    }
    function parBodies() { return doc.bodiesUnder(0) }
    // Built: not working, for 2 s on end (a rebuild runs in steps, with quiet moments between them).
    property double parQuietSince: 0
    function parWaitBodies() {
        if (doc.working || !doc.modelBuildDone) root.parQuietSince = 0
        else if (!root.parQuietSince) root.parQuietSince = Date.now()
        if ((!root.parQuietSince || Date.now() - root.parQuietSince < 2000) && Date.now() - root.parStart < 600000) root.parPlan.unshift(root.parWaitBodies)
    }
    Timer {
        interval: 1500; running: true
        onTriggered: {
            root.parSay("engine " + doc.engineName)
            root.parStart = Date.now()
            const why = doc.openFrom("PARITY_DOC")
            root.parSay("open " + (why ? "FAILED " + why : "asked"))
            root.parThen([root.parWaitBodies,
                () => {
                    const b = root.parBodies()
                    root.parSay("built in " + (Date.now() - root.parStart - 2000) + " ms | bodies " + b.length + " | faces " + doc.faceTotal() + " | built to step " + doc.modelBuiltTo + " | build done " + doc.modelBuildDone)
                    for (const x of b) root.parSay("body " + x + " | volume " + doc.volumeOf(x).toFixed(6) + " | area " + doc.surfaceAreaOf(x).toFixed(6))
                    root.parSay("issue steps " + JSON.stringify(doc.issueSteps()) + " | build why " + JSON.stringify(doc.buildWhy()))
                    if ("PARITY_SAVE" !== "") { const sw = doc.saveTo("PARITY_SAVE"); root.parSay("saved " + (sw ? "FAILED " + sw : "ok")) }
                    if (!b.length) { root.parSay("export skipped: no bodies"); root.parPlan = [() => {}, () => root.parSay("done")]; return }
                    // The export runs in the background; run.sh waits for its "export: wrote" or "export: FAILED" line.
                    const w = doc.exportInBackground("PARITY_OUT/model.step")
                    root.parSay("export asked " + (w ? "FAILED " + w : ""))
                },
                () => root.parSay("done")])
        }
    }
