# SoftFloat, as used by Spike

Berkeley SoftFloat Release 3e, by John R. Hauser, with the RISC-V specialization (canonical NaN `0x7FC00000`), plus Spike's own additions.

- Copied unchanged on 2026-11-01 from Spike, `riscv-isa-sim` commit `c597c6514c013442d001133fcf0c34702481cf82`, folder `softfloat/`. Most of that folder is links into Spike's `berkeley-softfloat-3` submodule (commit `497c81c1f5016dc6ef5b3219ece2f3c261d4d8f1`); the copy contains the files the links point to.
- Added: this README; `config.h` (empty: `platform.h` includes it); `LICENSE` (Spike's) and `COPYING.txt` (SoftFloat's). Both are BSD 3-clause, and every source file keeps its own copyright header.
- Built by `external/CMakeLists.txt` as the static library `softfloat`, from the same files Spike builds (`softfloat.mk.in`). Used by `src/arches-v2/isa/riscv.cpp`.
- The rounding mode and the exception flags are `thread_local` (`softfloat.h`, `softfloat_state.c`), so each simulation thread has its own.
