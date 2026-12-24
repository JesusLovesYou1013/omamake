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
2. **Lite can't write these STEP files itself**, so the export rebuilds the whole design in Heavy:
   - fillets on round edges (the writer's solid comes out 5-8 % small and is refused);
   - fillets meeting at a box corner ("edge couldn't be made");
   - threads and free-form/imported faces (stages 2-3 of Lite's writer, not built yet).
   - **Cost:** the speaker took 41 s and 522 MB from Lite, against 0.4 s in Heavy. That's too heavy for an N200 or a 4 GB PC.
3. **Lite can't read some STEP files that Heavy reads** ("the imported body couldn't be read back (Imported rule)").
   - **Cause:** the file has a zero-area sliver face whose outline crosses itself. Lite's mesher leaves gaps beside it
     ("open side ... 20.97 mm long"), so the body isn't closed and is refused.
   - Importing such a file straight into Lite would fail the same way.
   - **Fix:** in Lite's import, drop or mend degenerate faces before closing the mesh (`liteimport`).
4. **Fillets differ between engines on some parts:** duct reducer 315.6 vs 297.2 mm3 removed (6 %), gear 2 %.
5. **An oversized chamfer that runs off its face** (suitechamfer: 1.5 in chamfer on a 31.9 mm part, chained edges).
   - Lite moves a step wall 1 mm, to y 19 with a 0.002 tilt, and leaves a 40 x 1 mm shelf at z 11.9.
   - Heavy keeps the wall at y 20, as drawn: 0.27 % volume, 1.0 mm apart.
   - **Fix:** in `litechamfer`, where a chamfer runs past its face.
6. **A cut leaves a different number of separate bodies in Lite** ("an extrude made a different number of bodies",
   suite and suitebig designs). The rebuild then can't follow the bodies.
7. **Fillet edges not found in Heavy, on designs Lite made** ("The picked edges aren't on the model any more", 2 designs).
   Edge positions saved by Lite aren't matched by Heavy's edge search.
8. **Rebuild limits in both engines** (52 of 140 old test designs, with their saved solids taken out). These aren't parity,
   but they make Timeline edits of old files fragile:
   - "a kept shape couldn't be read back" (15);
   - "the sketch of step N isn't known as it was then" (14);
   - "Only flat faces can be extruded";
   - imported bodies "not in the file as it was imported";
   - "Pick a face ... to extrude up to".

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
