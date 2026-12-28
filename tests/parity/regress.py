"""regress.py <baseline results.tsv> <new results.tsv> : what changed between two sweeps, design by design (by source).

WORSE: a design that matched no longer does, or an engine that made it no longer does, or an engine's own volume moved
more than 0.001 % (or 0.0005 mm3). BETTER: the other way. Prints both lists and exits 1 if anything is WORSE.
"""
import csv, sys

def load(p):
    return {r["source"]: r for r in csv.DictReader(open(p), delimiter="\t")}

base, new = load(sys.argv[1]), load(sys.argv[2])
rank = {"MATCH": 3, "DIFFERS": 2, "LITE-FAILS": 1, "HEAVY-FAILS": 1, "NO-COMPARE": 1, "BOTH-FAIL": 0}
worse, better, same = [], [], 0
for src, n in new.items():
    b = base.get(src)
    if not b:
        continue
    notes = []
    for e in ("heavy", "lite"):
        bv, nv = float(b.get(e + " volume") or 0), float(n.get(e + " volume") or 0)
        if bv and nv and abs(nv - bv) > max(5e-4, 1e-5 * abs(bv)):
            notes.append(f"{e} volume {bv:.4f} -> {nv:.4f}")
        if bv and not nv:
            notes.append(f"{e} no longer makes it")
    bw, nw = rank.get(b["verdict"], 0), rank.get(n["verdict"], 0)
    line = f'{b["verdict"]} -> {n["verdict"]} | {"; ".join(notes)} | {(n["lite stopped"] or n["heavy stopped"])[:90]} | {src[-60:]}'
    if nw < bw or any("no longer" in x for x in notes) or (notes and nw <= bw and n["verdict"] != "MATCH"):
        worse.append(line)
    elif nw > bw or notes:
        better.append(line)
    else:
        same += 1
print(f"{len(new)} designs: {same} unchanged, {len(better)} better or changed, {len(worse)} WORSE")
for x in better: print("  better/changed:", x)
for x in worse: print("  WORSE:", x)
sys.exit(1 if worse else 0)
