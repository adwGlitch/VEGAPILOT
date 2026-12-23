# VEGAPILOT Phase 7.2.1 — Firmware RV32IM Compatibility Report

Static read-only scan across all **74** files under `firmware/**/*.{c,h}`:

| Metric | Observed Count | RV32IM Compatibility Implication |
| :--- | :---: | :--- |
| Heap calls (`malloc`/`calloc`/`realloc`/`free`) | **`0`** | Clean — zero dynamic allocation |
| Inline assembly / `_Atomic` / compiler builtins | **`0`** | Clean — portable C99 (target `mstatus.MIE` CSR asm goes strictly in `vp_hal_aries_v3.c` later) |
| `double` & math library references (`sqrt`, `sin`, `cos`, `atan2`, `pow`, `fmod`, `llround`, `lroundf`, `hypot`, `fabs`) | **`96`** | Requires soft-float `libgcc` + `libm` (`-lm`) on `RV32IM` (no FPU); WCET must be measured on physical `100 MHz` hardware |

Full firmware compatibility cannot be claimed until cross-compiled with `riscv32-vega-elf-gcc` (`-std=c99 -march=rv32im -mabi=ilp32 -mstrict-align`) and inspected via `size` / `-fstack-usage`.
