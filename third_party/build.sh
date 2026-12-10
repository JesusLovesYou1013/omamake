#!/bin/bash
# Builds OmaMake's frozen engines into build/third_party/ (run once, before OmaMake itself; see README.md here).
# Plain qmake and make, the same tools OmaMake is built with (no CMake). OpenCascade takes about an hour on 3 cores.
set -eu
HERE=$(dirname "$(realpath "$0")")
OUT=$(realpath "$HERE/..")/build/third_party
JOBS=${JOBS:-3}

mkdir -p "$OUT/truecurve" "$OUT/occt"
cd "$OUT/truecurve"
qmake6 "$HERE/truecurve.pro" > qmake.log
make -j"$JOBS" -s

cd "$OUT/occt"
python3 -I "$HERE/occt-frozen/generate.py" "$OUT/occt"
qmake6 occt-frozen.pro > qmake.log
make -j"$JOBS" -s
echo "frozen engines built in $OUT"
