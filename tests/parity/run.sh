#!/bin/bash
# run.sh <design.omamake> <out dir> <lite|heavy> : make the design again from its steps in one engine, headless,
# and export STEP as File > Export STEP does. Writes <out>/log.txt (the app's log), <out>/parity.txt (the
# "PARITY" lines), <out>/model.step. PARITY_SAVE_TO=<path>: the rebuilt design saved there too.
# PARITY_KEEP_STEPS=N: only the first N steps (to look at a step that differs). Test only; never touches the owner's settings (own XDG folders under <out>).
set -u
HERE=$(dirname "$(realpath "$0")"); PROJ=$(realpath "$HERE/../.."); DOC=$(realpath "$1"); OUT=$(realpath -m "$2"); ENG=$3
BIN=${PARITY_BIN:-$PROJ/build/omamake}
rm -rf "$OUT"; mkdir -p "$OUT"/{xdg/config,xdg/data,xdg/state,xdg/cache,run}; chmod 700 "$OUT/run"
cp -r "$PROJ/qml" "$OUT/qml"
# The design without its saved solids: opening it makes every body again from its steps in this engine.
python3 -I - "$DOC" "$OUT/design.omamake" <<'PY'
import json, os, sys
d = json.load(open(sys.argv[1]))
d["solids"] = []
keep = os.environ.get("PARITY_KEEP_STEPS")   # test only: the design cut off after its first N steps
if keep:
    d["history"] = d["history"][:int(keep)]
    made = set()   # the bodies those steps made (the rebuild checks it ends with the file's bodies)
    for h in d["history"]:
        c = h.get("created"); c = json.loads(c) if isinstance(c, str) else (c or [])
        made.update(int(x) for x in c)
        if h.get("body") is not None and h.get("type", "").startswith("import"): made.add(int(h["body"]))
    d["bodies"] = [b for b in d["bodies"] if int(b["id"]) in made]
json.dump(d, open(sys.argv[2], "w"))
PY
python3 -I - "$HERE/probe.qml" "$OUT" "${PARITY_SAVE_TO:-}" <<'PY'
import sys
probe, out, save = sys.argv[1:]
t = open(probe).read().replace("PARITY_DOC", out + "/design.omamake").replace("PARITY_OUT", out).replace("PARITY_SAVE", save)
m = open(out + "/qml/Main.qml").read(); i = m.rstrip().rfind('}')
open(out + "/qml/Main.qml", "w").write(m[:i] + t + "\n}\n")
PY
cd "$OUT"
start=$(date +%s.%N)
# Each run capped at PARITY_MEM (default 4G, the low-end test machine's whole memory; 2026-12-29: one old Heavy file
# took 19 GB and the owner's desktop ran out). Over it the run is stopped and says so, instead of filling the machine.
MEM=${PARITY_MEM:-4G}
CAP=(); command -v systemd-run >/dev/null && CAP=(systemd-run --user --scope --quiet -p MemoryMax="$MEM" -p MemorySwapMax=0)
"${CAP[@]}" env QT_QPA_PLATFORM=${PARITY_QPA:-offscreen} QT_FORCE_STDERR_LOGGING=1 OMAMAKE_MACHINE=full OMAMAKE_ENGINE=$ENG OMAMAKE_TEST_INPUT=1 OMAMAKE_QML_DIR="$OUT/qml" \
XDG_CONFIG_HOME="$OUT/xdg/config" XDG_DATA_HOME="$OUT/xdg/data" XDG_STATE_HOME="$OUT/xdg/state" XDG_CACHE_HOME="$OUT/xdg/cache" \
XDG_RUNTIME_DIR="$OUT/run" HOME="$OUT" \
    timeout "${PARITY_TIMEOUT:-900}" "$BIN" > "$OUT/log.txt" 2>&1 &
PID=$!
peak=0
while kill -0 $PID 2>/dev/null; do
    APP=$(pgrep -P $PID | head -1); rss=$(awk '/VmHWM/ {print $2}' /proc/${APP:-$PID}/status 2>/dev/null); [ -n "$rss" ] && peak=$rss
    # Done: the probe finished, and the export (if one was asked for) wrote its file or failed.
    if grep -q "PARITY done" "$OUT/log.txt" 2>/dev/null; then
        if ! grep -q "PARITY export asked" "$OUT/log.txt" || grep -q -E "^export: (wrote|FAILED)|PARITY export asked FAILED" "$OUT/log.txt"; then
            sleep 0.3; kill $APP $PID 2>/dev/null; break
        fi
    fi
    sleep 0.2
done
wait $PID 2>/dev/null; code=$?
{ grep -oE "PARITY .*" "$OUT/log.txt"; [ $code = 137 ] && ! grep -q "PARITY done" "$OUT/log.txt" && echo "PARITY stopped: over the $MEM memory cap"; grep -E "^export:|export: " "$OUT/log.txt" | cut -c1-400 | sed 's/^/LOG /'
  echo "PARITY wall $(awk -v a=$start -v b=$(date +%s.%N) 'BEGIN {printf "%.1f", b - a}') s | peak memory $((peak / 1024)) MB"; } > "$OUT/parity.txt"
# Only the log, the result and the STEP stay (2026-12-29: a full regression's copies of qml/, the design and its
# settings came to gigabytes in /tmp, which is memory).
rm -rf "${OUT:?}/qml" "${OUT:?}/xdg" "${OUT:?}/run" "${OUT:?}/Documents" "${OUT:?}/design.omamake"
