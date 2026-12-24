"""summary.py <out dir> : results.tsv and a verdict count from a sweep.sh run (test only).

Verdicts, per design:
  MATCH        both engines made and exported it; their surfaces lie within TOL mm of each other everywhere sampled
  DIFFERS      both made it, but some point of one lies more than TOL mm from the other (the shape differs)
  LITE-FAILS   Heavy made it, Lite stopped (or made no body, or didn't export)
  HEAVY-FAILS  the other way round
  BOTH-FAIL    neither made it again from its steps (a rebuild problem, not a parity one)
"""
import collections, os, re, sys

TOL = 0.01   # mm: Lite's own STEP writer holds its edges within 0.00002 mm of the true surfaces
out = sys.argv[1]


def read(path):
    try:
        return open(path, errors="replace").read()
    except OSError:
        return ""


def engine(d, e):
    t = read(os.path.join(d, e, "parity.txt"))
    why = re.search(r'build why "(.*?)"', t)
    vols = [float(v) for v in re.findall(r"body \d+ \| volume ([\d.eE+-]+)", t)]
    route = ("Lite's own writer" if "Lite wrote it from its true surfaces" in t else
             "made again in Heavy" if "the design made again in the Heavy engine" in t else
             "through Heavy" if "couldn't write it itself" in t else ("kept exact solid" if e == "lite" and "export: wrote" in t else ""))
    m = re.search(r"wall ([\d.]+) s \| peak memory (\d+) MB", t)
    built = re.search(r"built in (\d+) ms", t)
    return {"ran": bool(t), "why": why.group(1) if why else ("(no result)" if not t else ""), "bodies": len(vols), "volume": sum(vols),
            "exported": "LOG export: wrote" in t, "route": route, "wall": float(m.group(1)) if m else 0, "mb": int(m.group(2)) if m else 0,
            "build_ms": int(built.group(1)) if built else 0}


rows, count = [], collections.Counter()
for name in sorted(os.listdir(out)):
    d = os.path.join(out, name)
    if not (name.startswith("d") and os.path.isdir(d)):
        continue
    src = read(os.path.join(d, "source.txt")).strip()
    h, l = engine(d, "heavy"), engine(d, "lite")
    if not h["ran"] or not l["ran"]:
        continue
    c = read(os.path.join(d, "compare.txt"))
    m = re.search(r"A to B: most ([\d.]+) mm at \(([^)]*)\).*?B to A: most ([\d.]+) mm at \(([^)]*)\)", c)
    dev = max(float(m.group(1)), float(m.group(3))) if m else None
    where = (m.group(2) if float(m.group(1)) >= float(m.group(3)) else m.group(4)) if m else ""
    vo = re.search(r"volume off ([-\d.]+) %", c)
    hok = h["exported"] and h["bodies"] > 0 and not h["why"]
    lok = l["exported"] and l["bodies"] > 0 and not l["why"]
    if not hok and not lok:
        v = "BOTH-FAIL"
    elif not lok:
        v = "LITE-FAILS"
    elif not hok:
        v = "HEAVY-FAILS"
    elif dev is None:
        v = "NO-COMPARE"
    else:
        v = "MATCH" if dev <= TOL else "DIFFERS"
    count[v] += 1
    rows.append([name, v, f"{dev:.5f}" if dev is not None else "", where, vo.group(1) if vo else "",
                 f"{h['build_ms'] / 1000:.1f}", f"{l['build_ms'] / 1000:.1f}", str(h["mb"]), str(l["mb"]), l["route"],
                 h["why"][:160], l["why"][:160], src])
with open(os.path.join(out, "results.tsv"), "w") as f:
    f.write("\t".join(["design", "verdict", "most apart mm", "where (heavy file coords)", "volume off %", "heavy build s", "lite build s",
                       "heavy peak MB", "lite peak MB", "lite export", "heavy stopped", "lite stopped", "source"]) + "\n")
    for r in rows:
        f.write("\t".join(r) + "\n")
print(f"{len(rows)} designs: " + ", ".join(f"{k} {v}" for k, v in count.most_common()))
