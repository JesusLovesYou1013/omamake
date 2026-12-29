# Heavy/Lite parity: the check and the gaps it found

## The check

- **`sweep.sh <list> <out> [jobs]`:** takes each saved design (`.omamake`) with its solids removed. It rebuilds every step
  headless in both engines (`run.sh`), exports STEP as File > Export STEP does, and compares the two files (`compare.cpp`:
  volume, area, face types, and how far each surface lies from the other, in mm). It writes `results.tsv`
  (`summary.py`): MATCH (within 0.01 mm), DIFFERS, LITE-FAILS, HEAVY-FAILS or BOTH-FAIL, plus build time and peak
  memory per engine, and the route Lite's export took.
- **`make.sh <name> <out.omamake>`** builds the coverage designs in `designs.qml`: revolves, fillets, chamfers, tapers,
  intersect, face push, threads, and delete edge + fillet (this one needs an imported STEP with a split line).
- Also compare each engine's own body volumes (the `PARITY body` lines). When Lite's export goes "made again in
  Heavy", the STEP file is Heavy's work and says nothing about Lite.

## Gaps found (2026-12-24, first run)

1. **Face references by number only. Wrong geometry, silently. FIXED for extrudes (2026-12-24).**
   - Extrude/push of a body's face (`spec.areas[]` kind face) saved only the face's number. The engines number faces
     differently, so a design made in Heavy and opened in Lite pushed a different face: face-push came out
     30 x 26 mm instead of 36 x 20 (5460 vs 5040 mm3).
   - **Fixed:** `Document::facesPlaced` now saves each face's `where`, and the rebuild finds the face with `faceByWhere`.
     An older file with numbers only, opened in the other engine, is refused with the reason instead of guessed.
     face-push now matches 0.00000 mm both ways (made in Heavy, rebuilt in Lite, and the reverse).
   - **Still by number:** construction-plane refs, and sketches that follow a face. A plain rebuild uses their saved
     plane, so they're right; only a Timeline edit of an earlier step, after an engine swap, would follow the wrong face.
2. **Lite can't write these STEP files itself**, so the export rebuilds the whole design in Heavy.
   - **Cost:** the speaker took 41 s and 522 MB from Lite, against 0.4 s in Heavy. That's too heavy for an N200 or a 4 GB PC.
   - **2026-12-28: what Lite now writes itself.**
     - Threads: a flank is a ruled B-spline through its exact helices, as Heavy's are. A crest or root strip winding
       round more than once is written the same way, not on a cylinder that would lie over itself. Each face's
       trimming curves are its edges' own (turn, s), not OpenCascade's projections.
       - Result: M6 holes and M8 peg match Heavy, volumes to 1e-7, export about 0.3 s.
     - A file's B-spline faces: every one now reaches Lite as its own NURBS surface (only fillet corners did), and the
       writer writes it as it is.
       - Edges beside such a face are allowed the file's own gap (`spline::Patch::gap`: the speaker's edges sit up to
         0.025 mm off its faces). Elsewhere the limits are unchanged.
     - A face with unmarked triangles that all lie on its one surface (a fillet tool's far side kept in a flat face)
       counts as that surface.
     - The writer's volume check measures again to 1e-7 before refusing, since the quick measure misreads long
       B-spline faces.
   - **Still through Heavy:**
     - The speaker after delete-the-line and fillet: Lite's own fillet leaves a flat wall where Heavy's round runs into
       a turned surface. That is gap 4, a shape difference, and Lite rightly refuses to write it.
     - Rounds along sketch curves (Swept), turned and pushed sketch curves (Revolution, Extrusion) and chamfer corner
       blends (Blend): Lite tracks them exactly but doesn't write them yet. None blocked a saved design.
     - STL meshes and pre-tracking files (saved before 2026-12): only triangles, written as flat facets by both engines.
   - **Speaker, line deleted only** (`OMAMAKE_LITE_OWN_WRITER=1`): Lite writes it. It is within about 0.012 mm of Heavy
     at a few edges between nearly tangent B-spline faces, where Lite puts the edge where the faces come nearest and
     Heavy keeps the file's edge curve (file tolerance there 0.002-0.008 mm). The volume agrees to 0.0001 %, with the
     same 152 faces. Not yet counted a match.
3. **Lite can't read some STEP files that Heavy reads** ("the imported body couldn't be read back (Imported rule)").
   - **Cause:** the file has a zero-area sliver face whose outline crosses itself. Lite's mesher leaves gaps beside it
     ("open side ... 20.97 mm long"), so the body isn't closed and is refused.
   - Importing such a file straight into Lite would fail the same way.
   - **Fix:** in Lite's import, drop or mend degenerate faces before closing the mesh (`liteimport`).
4. **Fillets differ between engines on some parts, inside Lite only:** duct reducer 315.6 vs 297.2 mm3 removed, gear 2 %.
   - 2026-12-28: imported and filleted as designs (`make.sh import-fillet-top`, MAKE_R), all three exported STEP files
     match, because Lite's export makes them again in Heavy (gap 2).
   - The difference stays in Lite's own model (duct 18 mm3, gear 1.5 mm3). It shows in what Lite draws and measures,
     and makes the export slow.
5. **An oversized chamfer that runs off its face.** FIXED 2026-12-28.
   - suitechamfer: a 1.5 in chamfer on a 31.9 mm part, chained edges.
   - Before the fix, Lite's cutting tool stood out past the face by its margin and cut a 40 x 1 mm shelf into the block
     below.
   - Lite now checks (in the middle of the edge) whether the bevel runs past its face into material. If it does, that
     side of the tool stays on the face's plane (`litechamfer`: `inMaterial`, `Section::pinA/pinB`).
   - Now 0.00000 mm apart, with the same 14 faces.
6. **A cut leaves a different number of separate bodies in Lite.** FIXED 2026-12-28.
   - The error was "an extrude made a different number of bodies" (suite, suitebig).
   - The cause: needle pieces of 0.0002 mm3 along a cut's curved rim (facet artifacts). The smallest piece width that
     counts is now relative to the body: at least 1e-3 mm, or 1e-6 of its box diagonal (`liteSliverWidth`).
   - Extrude faces are now refound on the step's own body, then on any body. The body is saved with the face.
   - suite (once resaved in Heavy) now gives the same STEP in both engines, to 1e-9.
   - suitebig (the same design x 30.48) still times out in Lite: 600 s, 1.4 GB, folding thousands of near-zero faces.
     That is speed, not shape.
7. **Fillet edges not found in Heavy, on designs Lite made** ("The picked edges aren't on the model any more", 2 designs).
   - 2026-12-28: once opened and saved in Lite with this build, both designs match exactly in both engines.
   - Older files need that one resave.
8. **Rebuild limits in both engines** (52 of 140 old test designs, with their saved solids taken out). These aren't parity,
   but they make Timeline edits of old files fragile:
   - "a kept shape couldn't be read back" (15);
   - "the sketch of step N isn't known as it was then" (14);
   - "Only flat faces can be extruded";
   - imported bodies "not in the file as it was imported";
   - "Pick a face ... to extrude up to".

## Regression run (2026-12-29, Lite writes threads and B-spline faces)

- **Coverage:** 17 of 17 MATCH (adds `slot-and-pocket`), 0 worse.
- **Saved designs:** 141 checked; 137 unchanged, 4 changed (all still MATCH), 0 worse.
  - Lite's own volume moved on four designs; only the Fit spacer's comes out much closer to Heavy (it was -42.4 mm3, now +3.9: its fitted faces keep their exact surfaces). The others are small shifts: Test Sketch +3.13 to +1.86, ProectIssue +36.3 to +34.8, speaker-try -9.5 to -10.2.
- **Found and fixed during the run:**
  - The speaker-suite cut came out as 69 chips. Lite refined a grazing cut on B-spline faces past the file's own gap, up to its triangle cap; it no longer refines a face whose gap exceeds the tolerance.
  - ProectIssue's Lite volume took 13 minutes. Points were put onto B-spline faces by normal steps (about 18 nearest-point searches each); now one search.
- **Test runs are capped:** `run.sh` runs each app under a `PARITY_MEM` cap (default 4G, the low-end machine's size) and reports "over the 4G memory cap". Each run deletes its working copies when done.
  - The old `suitehammer/result.omamake` makes Heavy use 12-19 GB uncapped. Under the cap, OmaMake's own memory guard stopped it cleanly at 4 GB. Already a both-fail.

## Gaps still open (2026-12-29)

1. **Heavy's memory on long designs:** `suitehammer/result.omamake` (86 extrudes) takes 12-19 GB in Heavy. That is far past a 4 GB PC.
2. **Lite doesn't write Swept, Revolution, Extrusion or Blend faces yet.** It tracks them exactly but hands their export to Heavy.
3. **ProectIssue:** Lite's own volume is 0.1 % high. One cylinder-to-torus edge can't be put on both surfaces, so the volume falls back to triangles. The export matches.
4. **Edges between nearly tangent B-spline faces** (speaker, line deleted) sit about 0.001 mm past the file's tolerance.
5. **Faces holding mixed surfaces** (the face-split probes) still go through Heavy.
6. **Lite's fillet where a straight round meets a turned surface** (speaker, delete the line and fillet): it leaves a flat wall.

## Tools added 2026-12-28

- `OMAMAKE_LITE_OWN_WRITER=1`: Lite writes from its own true surfaces even when every body carries an exact solid,
  so the check measures what Lite itself tracks.
- `OMAMAKE_DEBUG_EXACTSTEP_DUMP=<folder>`: keeps each solid Lite's writer makes (`body<n>.brep`), to look at one it
  refused.
- `compare.cpp`: points farther apart than 0.01 mm are allowed 1.5 x the tolerance of the loosest Heavy-file edge
  whose zone reaches them (a CAD file's faces meet only to that). `summary.py` counts all-within as MATCH.
- `designs.qml`: `slot-and-pocket` (lines into tangent arcs), `delete-edge` (the speaker's line deleted, no fillet),
  `import-fillet-top`.

## Regression run (2026-12-28, after fixes 5 and 6)

| Check | Result |
|---|---|
| Coverage designs | 15/15 MATCH, all unchanged |
| Saved designs | 141: MATCH 74, BOTH-FAIL 50, LITE-FAILS 13, HEAVY-FAILS 4. Against the baseline: 139 unchanged, 1 better (suitechamfer, DIFFERS to MATCH), 0 worse |
| The speaker in the app | delete line then fillet r 2.54: Heavy 119.4493 / Lite 119.5570 mm3, unchanged, no yellow |

`summary.py` now calls two exports MATCH when they are the same STEP, every number within 1e-9. The sampled distance
misreads solids OpenCascade calls invalid, even against an exact copy.

## Sweep of 140 saved designs (2026-12-24)

| Result | Designs |
|---|---|
| MATCH | 72 |
| BOTH-FAIL | 52 (gap 8) |
| LITE-FAILS | 13 (see below) |
| HEAVY-FAILS | 2 (gap 7) |
| DIFFERS | 1 (gap 5) |

- **LITE-FAILS (13):**
  - 7 old Heavy files whose fillets or chamfers saved face numbers only. They're refused on purpose: open and save once
    in Heavy to upgrade them.
  - 3 to gap 6, 2 to gap 3, 1 "That face isn't there any more".
- **Lite's exports on the matched designs:** its own writer 39, a kept exact solid 23, made again in Heavy 11 (gap 2).
- **Regression check for the extrude fix:** the 28 designs that extrude a body's face were run on both builds. None got
  worse: none of them matched before. Where the other engine used to guess, it now refuses with the reason.
- **Coverage designs:** all 15 match, with the same volumes as before the fix.
- **The speaker in the app:** delete line then fillet r 2.54, Heavy 119.449 / Lite 119.557 mm3, unchanged.
