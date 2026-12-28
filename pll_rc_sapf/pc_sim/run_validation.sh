#!/bin/sh
# Rebuilds the C code for the PC and runs:
#   1. the block tests (each controller block vs its SLX equations)
#   2. the C code vs the independent switched reference (Python, 1 us)
#   3. all report figures (make_figures.py)
# Output: ../docs/validation/ and ../docs/figures/   (about 2 minutes)
set -e
cd "$(dirname "$0")"
OUT=../docs/validation
TMP=${TMPDIR:-/tmp}/sapf_validation
mkdir -p "$OUT" "$TMP"

make -s sapf_sim test_blocks
./test_blocks "$TMP"
python3 test_blocks.py "$TMP" | tee "$OUT/block_tests.txt"

./sapf_sim 0 2.0 "$TMP/c_slx"   fine=0.05:0.07 fine=1.90:1.92   | tee    "$OUT/c_runs.txt"
./sapf_sim 1 4.5 "$TMP/c_tuned" fine=2.90:2.92 fine=3.00:3.04   | tee -a "$OUT/c_runs.txt"
./sapf_sim 1 4.5 "$TMP/c_tuned_mod" rc_modified=1               | tee -a "$OUT/c_runs.txt"

python3 reference_switched.py 0 2.0 "$TMP/ref_slx"   fine=0.05:0.07 fine=1.90:1.92 &
python3 reference_switched.py 1 4.5 "$TMP/ref_tuned" fine=2.90:2.92 fine=3.00:3.04 &
python3 reference_switched.py 1 4.5 "$TMP/ref_tuned_mod" modified=1 &
wait

python3 compare.py "$TMP/c_slx"       "$TMP/ref_slx"       "SLX preset"                 "$OUT/slx"   2.0 0.05
python3 compare.py "$TMP/c_tuned"     "$TMP/ref_tuned"     "Tuned preset"               "$OUT/tuned" 4.5 2.90
python3 compare.py "$TMP/c_tuned_mod" "$TMP/ref_tuned_mod" "Tuned preset + modified RC" "$OUT/tuned_modified_rc" 4.5

python3 make_figures.py
echo "done: $OUT ../docs/figures"
