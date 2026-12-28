#!/bin/bash
# regress.sh <out dir> [jobs] : the parity regression set after a change, compared with the baseline.
#   - the coverage designs (tests/parity/designs, plus history/parity-private if there), both engines;
#   - every saved design in history/parity-baseline/real-list.txt (the owner's and the tests'), both engines;
# compared with history/parity-baseline/{coverage,real-140}.tsv by regress.py. Exit 1 if anything got worse.
# After an accepted change: copy <out>/cov/results.tsv and <out>/real/results.tsv over the baseline.
set -u
HERE=$(dirname "$(realpath "$0")"); PROJ=$(realpath "$HERE/../.."); OUT=$(realpath -m "$1"); JOBS=${2:-4}; B=$PROJ/history/parity-baseline
mkdir -p "$OUT"
ls "$HERE"/designs/*.omamake "$PROJ"/history/parity-private/*.omamake 2>/dev/null > "$OUT/cov-list.txt"
bash "$HERE/sweep.sh" "$OUT/cov-list.txt" "$OUT/cov" "$JOBS" | tail -1
bash "$HERE/sweep.sh" "$B/real-list.txt" "$OUT/real" "$JOBS" | tail -1
fail=0
echo "== coverage"; python3 -I "$HERE/regress.py" "$B/coverage.tsv" "$OUT/cov/results.tsv" || fail=1
echo "== saved designs"; python3 -I "$HERE/regress.py" "$B/real-140.tsv" "$OUT/real/results.tsv" || fail=1
exit $fail
