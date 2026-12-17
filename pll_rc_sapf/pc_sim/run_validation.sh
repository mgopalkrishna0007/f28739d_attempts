#!/bin/sh
# Rebuilds the C code for the PC, runs the block tests, the C simulations,
# the independent switched reference and the comparisons.
# Output: ../docs/validation/   (about 1-2 minutes)
set -e
cd "$(dirname "$0")"
OUT=../docs/validation
TMP=${TMPDIR:-/tmp}/sapf_validation
mkdir -p "$OUT" "$TMP"

make -s sapf_sim test_blocks
./test_blocks "$TMP"
python3 test_blocks.py "$TMP" | tee "$OUT/block_tests.txt"

./sapf_sim 0 1.5 "$TMP/c_slx.csv"                | tee    "$OUT/c_runs.txt"
./sapf_sim 1 3.0 "$TMP/c_tuned.csv"              | tee -a "$OUT/c_runs.txt"
./sapf_sim 1 1.5 "$TMP/c_tuned_mod.csv" rc_modified=1 | tee -a "$OUT/c_runs.txt"

python3 reference_switched.py 0 1.5 "$TMP/ref_slx.csv" h=1e-6 &
python3 reference_switched.py 1 3.0 "$TMP/ref_tuned.csv" h=1e-6 &
python3 reference_switched.py 1 1.5 "$TMP/ref_tuned_mod.csv" h=1e-6 modified=1 &
wait

python3 compare.py "$TMP/c_slx.csv"       "$TMP/ref_slx.csv"       "SLX preset (exact SLX values)" "$OUT/slx"
python3 compare.py "$TMP/c_tuned.csv"     "$TMP/ref_tuned.csv"     "Tuned preset"                  "$OUT/tuned"
python3 compare.py "$TMP/c_tuned_mod.csv" "$TMP/ref_tuned_mod.csv" "Tuned preset + modified RC"    "$OUT/tuned_modified_rc"
python3 board_preview.py "$TMP/c_tuned.csv" "What the CCS graphs should show (tuned preset)" "$OUT/board_preview_tuned.png"
./sapf_sim 0 3.0 "$TMP/c_slx3.csv" > /dev/null
python3 board_preview.py "$TMP/c_slx3.csv" "What the CCS graphs should show (SLX preset)" "$OUT/board_preview_slx.png"
echo "done: $OUT"
