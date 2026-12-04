#!/bin/bash
# Run the floating-point audit: same test cases on Spike (reference) and Arches,
# then write results/report.md.
#
# The test kernel is passed to Arches with --kernel-path, so the class kernel in
# src/trax-kernel/riscv/ is never touched.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
RES="$HERE/results"
mkdir -p "$RES"
SCENE="${SCENE:-cornell-box}"                    # any scene works: only one thread does real work
DATASETS="${DATASETS:-$REPO/arches-datasets/datasets}"
ARCHES="${ARCHES:-$REPO/build/release/arches}"   # where `make` puts the simulator

echo "== 1. generate test code";  python3 "$HERE/gen.py"

echo "== 2. Spike (reference)"
make -s -C "$HERE/spike"
spike --isa=rv64imaf +signature="$RES/spike.sig" +signature-granularity=4 "$HERE/spike/fp_test.elf"
echo "   Spike done: $(wc -l < "$RES/spike.sig") words"

echo "== 3. Arches"
make -s -C "$HERE/arches"
(cd "$RES" && "$ARCHES" --kernel-path="$HERE/arches/fp_test_kernel" --dataset-dir="$DATASETS" --scene-name="$SCENE" > arches_log.txt 2>&1)
echo "   Arches done (log: results/arches_log.txt)"

echo "== 4. compare"
python3 "$HERE/compare.py"
echo "report: $RES/report.md"
