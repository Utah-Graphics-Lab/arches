#!/bin/bash
# Run the floating-point audit: same test cases on Spike (reference) and Arches,
# then write results/report.md.
#
# Arches always loads src/trax-kernel/riscv/kernel, so this script temporarily
# puts the test kernel there and ALWAYS restores the original afterwards.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
RES="$HERE/results"
mkdir -p "$RES"
SCENE="${SCENE:-triangle}"                       # any scene works: only one thread does real work
DATASETS="${DATASETS:-$REPO/arches-datasets/datasets}"

echo "== 1. generate test code";  python3 "$HERE/gen.py"

echo "== 2. Spike (reference)"
make -s -C "$HERE/spike"
spike --isa=rv64imaf +signature="$RES/spike.sig" +signature-granularity=4 "$HERE/spike/fp_test.elf"
echo "   Spike done: $(wc -l < "$RES/spike.sig") words"

echo "== 3. Arches"
make -s -C "$HERE/arches"
K="$REPO/src/trax-kernel/riscv/kernel"
D="$REPO/src/trax-kernel/riscv/kernel.dump"
cp "$K" "$RES/.kernel.bak"; cp "$D" "$RES/.kernel.dump.bak"
restore() { cp "$RES/.kernel.bak" "$K"; cp "$RES/.kernel.dump.bak" "$D"; echo "   original kernel restored"; }
trap restore EXIT
cp "$HERE/arches/fp_test_kernel" "$K"
cp "$HERE/arches/fp_test_kernel.dump" "$D"
(cd "$RES" && "$REPO/build/src/arches-v2/arches-v2" --dataset-dir="$DATASETS" --scene-name="$SCENE" > arches_log.txt 2>&1)
echo "   Arches done (log: results/arches_log.txt)"
restore; trap - EXIT

echo "== 4. compare"
python3 "$HERE/compare.py"
echo "report: $RES/report.md"
