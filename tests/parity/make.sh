#!/bin/bash
# make.sh <design name> <out.omamake> [step file] [delete points json] (MAKE_R=<mm>: a fillet radius) : build one parity test design (designs.qml) in
# the Heavy engine (MAKE_ENGINE=lite: Lite), headless, and save it. The sweep then makes it again in both engines. Test only.
set -u
HERE=$(dirname "$(realpath "$0")"); PROJ=$(realpath "$HERE/../.."); NAME=$1; OUTF=$(realpath -m "$2"); STEP=${3:-}; PTS=${4:-[]}; RAD=${MAKE_R:-1}
W=$(mktemp -d); mkdir -p "$W"/{xdg/config,xdg/data,xdg/state,xdg/cache,run}; chmod 700 "$W/run"; cp -r "$PROJ/qml" "$W/qml"
python3 -I - "$HERE/designs.qml" "$W" "$NAME" "$OUTF" "$STEP" "$PTS" "$RAD" <<'PY'
import sys
src, w, name, out, step, pts, rad = sys.argv[1:]
t = open(src).read().replace("MAKE_DESIGN", name).replace("MAKE_OUT", out).replace("MAKE_STEP", step).replace("MAKE_DELPTS", pts).replace("MAKE_R", rad)
m = open(w + "/qml/Main.qml").read(); i = m.rstrip().rfind('}'); open(w + "/qml/Main.qml", "w").write(m[:i] + t + "\n}\n")
PY
cd "$W"
QT_QPA_PLATFORM=offscreen QT_FORCE_STDERR_LOGGING=1 OMAMAKE_MACHINE=full OMAMAKE_ENGINE=${MAKE_ENGINE:-heavy} OMAMAKE_TEST_INPUT=1 OMAMAKE_QML_DIR="$W/qml" \
XDG_CONFIG_HOME="$W/xdg/config" XDG_DATA_HOME="$W/xdg/data" XDG_STATE_HOME="$W/xdg/state" XDG_CACHE_HOME="$W/xdg/cache" XDG_RUNTIME_DIR="$W/run" HOME="$W" \
    timeout 600 "${PARITY_BIN:-$PROJ/build/omamake}" > "$W/log.txt" 2>&1 &
PID=$!
while kill -0 $PID 2>/dev/null; do grep -q "MAKE done" "$W/log.txt" && { sleep 0.3; kill $(pgrep -P $PID) $PID 2>/dev/null; break; }; sleep 0.2; done
wait $PID 2>/dev/null
grep -oE "MAKE .*" "$W/log.txt" | sed "s/^/$NAME: /"; grep -E "qml: .*Error|\.qml:[0-9]+:.*(Error|error)" "$W/log.txt" | grep -v usedbeforedeclared | head -3
rm -rf "$W"
