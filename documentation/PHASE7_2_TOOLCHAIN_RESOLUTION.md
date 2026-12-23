# VEGAPILOT Phase 7.2 — Toolchain Resolution

**Status:** **`BLOCKED`** (`BLK-01` — no RISC-V compiler or flashing tool currently installed on host)  
**Baseline:** `7214b2d2eae52cf27dde9c959aa2b8af32bde2d8` (`feature/phase7-1-hardware-bringup-preparation`)

## 1. Toolchain Options Evaluated

| Option | Availability | Arch / ABI | THEJAS32 Compatibility | Status |
| :--- | :--- | :--- | :--- | :---: |
| **C-DAC `riscv32-vega-elf-gcc` (v002)** | Public archive indexed via `https://gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json` | `-march=rv32im -mabi=ilp32` | Official Windows target toolchain for ARIES v3 (`boards.txt` / `platform.txt`) | **VERIFIED** *(not yet installed locally)* |
| **Upstream `riscv32-unknown-elf-gcc`** | Not installed locally | `rv32im` / `ilp32` | Compatible ISA/ABI, requires C-DAC linker script (`link.lds`) & startup code | **PARTIALLY VERIFIED** *(requires target test)* |
| **LLVM / Clang** | Not installed locally | `rv32im` / `ilp32` | Unverified against `THEJAS32` startup/BSP flags | **UNVERIFIED** |
| **Flashing: `vegaxmodem` (v002) & `vegaflasher` (v002)** | Public archives in `package_vega_index.json` | Windows `x86_64-mingw32` | `vegaxmodem` (`BOOT_SEL` open, `UART0` XMODEM `115200 8N1`); `vegaflasher` (`BOOT_SEL` closed, `SPI3` flash) | **VERIFIED** *(not yet installed; flashing requires physical board)* |
| **OpenOCD / JTAG** | Not installed locally | — | ARIES v3.0 does **not** expose JTAG pins (`21–23, 28–30` RFIU/NC/tied GND) | **BLOCKED** *(hardware limitation)* |

## 2. Reproducible Installation Plan (Pending Explicit Approval)

1. Download `riscv32-vega-elf-gcc`, `vegaxmodem`, and `vegaflasher` from the official `package_vega_index.json` URLs (verify SHA-256 checksums from the index JSON).
2. Add a standalone `cmake/toolchains/aries_v3_rv32im.cmake` toolchain file (outside desktop SIL defaults).
3. Run an isolated bare-metal compile + link test against a clean-room `link.lds` (`SRAM 0x0020_0000`, `250 KB` load limit), then inspect `.elf` sections via `riscv32-vega-elf-size` and `-fstack-usage`.
4. Do **not** declare board compatibility until flashed and executed on physical ARIES v3.0 hardware.
