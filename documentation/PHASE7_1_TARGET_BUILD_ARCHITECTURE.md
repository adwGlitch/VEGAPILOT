# VEGAPILOT Phase 7.1 — Target Build Architecture & Toolchain Feasibility

## 1. Local Workstation Toolchain Probe (Executed 2026-12-23)

| Tool | Result |
| :--- | :--- |
| `riscv32-unknown-elf-gcc` | **NOT FOUND** |
| `riscv64-unknown-elf-gcc` | **NOT FOUND** |
| `riscv32-esp-elf-gcc` | **NOT FOUND** |
| `clang` | **NOT FOUND** |
| `openocd` | **NOT FOUND** |
| `dfu-util` / `avrdude` | **NOT FOUND** |

No target ELF binary has been compiled or inspected on this host.

## 2. Target Cross-Compilation Profile (Provisional — from `riscv-vega/vega-bsp`)

- **Compiler (Windows host):** `riscv32-vega-elf-gcc` (v002) via `package_vega_index.json`
- **Flags:** `-std=c99 -march=rv32im -mabi=ilp32 -mstrict-align -ffunction-sections -fdata-sections`
- **Flash utilities:** `vegaxmodem` (v002, `UART0` XMODEM) and `vegaflasher` (v002)
- **CMake gate:** `CMakeLists.txt` intentionally fails with `FATAL_ERROR` for `VEGAPILOT_TARGET=ARIES_V3` until Phase 7 SDK/hardware verification.
- **License constraint:** Official `cdac-vega/vega-sdk` (MIT) is HTTP 404. Public `riscv-vega/vega-bsp` mixes MIT headers (`thejas32/include/*.h`) with **GPL-3.0** Arduino library files (`SPI.cpp`, `Wire.cpp`). Phase 7 bare-metal drivers must be written clean-room without copying GPL-3.0 files.
