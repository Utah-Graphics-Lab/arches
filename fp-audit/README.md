# fp-audit: RISC-V floating-point compliance tests for Arches

Runs the same single-instruction floating-point tests on **Spike** (the RISC-V
reference simulator) and on **Arches**, and reports every case where the result
bits differ.

    ./fp-audit/run_audit.sh            # report -> fp-audit/results/report.md

Requirements: the RISC-V toolchain (`riscv64-unknown-elf-gcc`), Spike on PATH,
a built Arches (`build/src/arches-v2/arches-v2`), Python 3 with Pillow.
Options: `SCENE=<name>` (default `triangle`), `DATASETS=<dir>`.

| File | Purpose |
|---|---|
| `cases.py` | the test list: instruction, input bit patterns, rounding mode, expected result |
| `gen.py` | generates `cases_gen.h` (one `asm volatile` instruction per test) |
| `spike/` | bare-metal wrapper; results dumped with `spike +signature=...` |
| `arches/` | TRaX-kernel wrapper; results written to the framebuffer, read back from `out.png` |
| `compare.py` | compares both, writes `results/report.md` |
| `run_audit.sh` | runs everything; temporarily installs the test kernel as `src/trax-kernel/riscv/kernel` and always restores it |

Two groups: **shared** tests (82) and **CSR** tests (15: exception flags,
dynamic rounding). Both run on both simulators. Before `11e2d10`, the CSR
tests ran on Spike only, because CSR instructions crashed Arches (SYSTEM
opcode decoded without `funct3`).

Results (shared tests that differ from Spike):

| Code | Differ | Why |
|---|---|---|
| `1466426` (class code) | 41 of 82 (42 when Arches is built on an AVX-512 host, which changes the `fcvt.l.s` cast) | rounding mode ignored, x86 NaN bits, `fmin`/`fmax` via `std::min`/`std::max`, float->int conversions, `fclass.s` decoded as `fmv.x.w` |
| `4d0aea3` (SoftFloat for the 13 rounding instructions) | **24 of 82** | `fmin`/`fmax`, float->int conversions, `fclass.s` |
| `11e2d10` (CSR decode, `fcsr`, flags) | 24 of 82; CSR group 4 of 15 | the same three; `flt`, `fmin`, `fcvt.w.s` set no flags yet |
| D4 (SoftFloat for min/max, comparisons, float->int, `fclass.s`) | **0 of 82; CSR group 0 of 15** | none |
