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

1. **Face references by number only. Wrong geometry, silently.**
   - Extrude/push of a body's face (`spec.areas[]` kind face), some construction-plane refs, and sketches that follow
     a face save only the face's number.
   - The engines number faces differently, so a design made in Heavy and opened in Lite pushed a different face:
     face-push came out 30 x 26 mm instead of 36 x 20 (5460 vs 5040 mm3).
   - Fillet, chamfer, thread and Delete Edge already save positions (`faceWhere`) and matched.
   - **Fix:** save `where` for these too, find faces with `faceByWhere` on rebuild, and refuse, never guess, when an old
     file has numbers only.
2. **Lite can't write these STEP files itself**, so the export rebuilds the whole design in Heavy:
   - fillets on round edges (the writer's solid comes out 5-8 % small and is refused);
   - fillets meeting at a box corner ("edge couldn't be made");
   - threads and free-form/imported faces (stages 2-3 of Lite's writer, not built yet).
   - **Cost:** the speaker took 41 s and 522 MB from Lite, against 0.4 s in Heavy. That's too heavy for an N200 or a 4 GB PC.
3. **Lite can't rebuild some imported bodies** that Heavy can ("the imported body couldn't be read back (Imported rule)").
4. **Fillets differ between engines on some parts:** duct reducer 315.6 vs 297.2 mm3 removed (6 %), gear 2 %.
5. **Some old designs rebuild in neither engine** (for example "Extrude: cut ... Pick a face ... to extrude up to"). That's a
   rebuild problem, not a parity one.

Lite's own geometry matched Heavy on 13 of the 14 coverage designs (exact, or within 0.005 mm3 on fillets), threads
and revolves included.
