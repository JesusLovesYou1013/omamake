#!/bin/bash
# sweep.sh <list of .omamake paths, one a line> <out dir> [jobs] : every design made again from its steps in both
# engines (run.sh), both exports compared (compare), one row each in <out>/results.tsv; then summary.py.
# Test only. A design already done in <out> is skipped (delete its folder to run it again).
set -u
HERE=$(dirname "$(realpath "$0")"); PROJ=$(realpath "$HERE/../.."); LIST=$(realpath "$1"); OUT=$(realpath -m "$2"); JOBS=${3:-4}
mkdir -p "$OUT"
CMP=$OUT/compare
if [ ! -x "$CMP" ] || [ "$HERE/compare.cpp" -nt "$CMP" ]; then
    O=$PROJ/build/third_party/occt
    g++ -O1 -std=c++17 -w -I"$O/inc" "$HERE/compare.cpp" -o "$CMP" "$O/libocct-frozen.a" -ltbb -lpthread -ldl || exit 1
fi
# One job per design and engine; a design's folder is its list line number (names repeat across folders).
n=0
while IFS= read -r doc; do
    [ -n "$doc" ] || continue
    case $doc in /*) ;; *) doc=$(dirname "$LIST")/$doc ;; esac
    n=$((n + 1)); d=$(printf "%s/d%03d" "$OUT" $n)
    mkdir -p "$d"; printf "%s\n" "$doc" > "$d/source.txt"
    for e in heavy lite; do [ -s "$d/$e/parity.txt" ] || printf "%s\t%s\t%s\n" "$doc" "$d/$e" "$e"; done
done < "$LIST" > "$OUT/jobs.tsv"
echo "$(wc -l < "$OUT/jobs.tsv") runs to do, $JOBS at a time"
tr '\n' '\0' < "$OUT/jobs.tsv" | xargs -0 -P "$JOBS" -I{} bash -c 'IFS=$(printf "\t") read -r doc out eng <<< "$1"; bash "$0" "$doc" "$out" "$eng"' "$HERE/run.sh" {}
for d in "$OUT"/d[0-9]*; do
    [ -s "$d/compare.txt" ] && continue
    if [ -s "$d/heavy/model.step" ] && [ -s "$d/lite/model.step" ]; then
        timeout 600 "$CMP" "$d/heavy/model.step" "$d/lite/model.step" > "$d/compare.txt" 2>/dev/null || echo "compare failed" >> "$d/compare.txt"
    else
        echo "no compare: heavy $([ -s "$d/heavy/model.step" ] && echo exported || echo none), lite $([ -s "$d/lite/model.step" ] && echo exported || echo none)" > "$d/compare.txt"
    fi
done
python3 -I "$HERE/summary.py" "$OUT"
