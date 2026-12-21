# M2 Hardware Research — ARIES v3.0, THEJAS32 SoC & VEGA ET1031

**Branch:** `feature/m2-sensor-drivers`  
**Date:** 2026-12-21  
**Primary Authoritative Sources Archived Locally:**
- [ARIESv3_0_Datasheet_14-10-24.pdf](../research/vega_official/ARIESv3_0_Datasheet_14-10-24.pdf) (`https://vegaprocessors.in/files/ARIESv3%200_Datasheet_14-10-24.pdf`, C-DAC Product Reference Manual, March 2023, 17 pages)
- [PINOUT_ARIES_V3_0.pdf](../research/vega_official/PINOUT_ARIES_V3_0.pdf) (`https://vegaprocessors.in/files/PINOUT_ARIES%20V3.0.pdf`, 1 page)
- [THEJAS32_Datasheet.pdf](../research/vega_official/THEJAS32_Datasheet.pdf) (`https://vegaprocessors.in/files/THEJAS32_Datasheet.pdf`, Rev 1.0, 15/12/2023, 36 pages)
- [THEJAS_SoC_Pindescription.pdf](../research/vega_official/THEJAS_SoC_Pindescription.pdf) (`https://vegaprocessors.in/files/THEJAS%20SoC%20PIindescription.pdf`, 8 pages)
- [THEJAS32_Flash_Programming_manual.pdf](../research/vega_official/THEJAS32_Flash_Programming_manual.pdf) (`https://vegaprocessors.in/files/THEJAS32%20Flash%20Programming%20manual-2.pdf`, Rev 1.0, 14 pages)
- [DS-VEGA_ET1031_V1.0.pdf](../research/vega_official/DS-VEGA_ET1031_V1.0.pdf) (`https://vegaprocessors.in/files/DS-VEGA_ET1031%20V1.0.pdf`, August 2021, 2 pages)
- C-DAC Sphinx Documentation (`https://cdac-vega.gitlab.io/`)
- C-DAC Public BSP (`https://gitlab.com/riscv-vega/vega-bsp`, branch `main`, v1.1.3) & Board Index (`https://gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json`)

**Verification Legend:**
- **VERIFIED:** Supported directly by authoritative C-DAC datasheets, pinouts, or public C-DAC BSP source files inspected in this session.
- **REPORTED:** Found in secondary/BSP/community references without explicit confirmation in the board/SoC datasheet.
- **UNKNOWN:** Insufficient or missing authoritative evidence (explicitly blocked pending hardware/SDK/vendor data).

---

## 1. Processor & SoC Specifications (VEGA ET1031 / THEJAS32)

| Specification | Finding | Status | Authoritative Source & Section |
| :--- | :--- | :--- | :--- |
| **Processor Core** | C-DAC VEGA ET1031, 32-bit single-core, 3-stage in-order, Harvard architecture, Machine privilege mode | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1–1.3 (p. 1); `THEJAS32_Datasheet.pdf` §2.2.1 (p. 8) |
| **ISA & Extensions** | RISC-V `RV32IM` (32 integer registers + hardware multiply/divide; **no hardware FPU**) | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1 (p. 1); `THEJAS32_Datasheet.pdf` §2.2.1 (p. 8); `vega-bsp/boards.txt` |
| **ABI & Compiler Flags** | `-march=rv32im -mabi=ilp32` on Windows (`-march=rv32i_zicsr` noted in Linux `boards.txt` entry) | **VERIFIED** (in BSP) | `riscv-vega/vega-bsp` (`boards.txt`, `platform.txt`) |
| **Benchmarks** | `1.3 DMIPS/MHz`, `3.33 CoreMark/MHz` | **VERIFIED** | `THEJAS32_Datasheet.pdf` Features (p. 1) |
| **System Clock** | `100 MHz` external oscillator (`U4`, recommended `SIT8008AC-33-33E-100.000000`, `THEJAS32` supports 50–100 MHz) | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.3 (p. 8); `ARIESv3_0_Datasheet` §3.2 (p. 5) |
| **Internal SRAM** | `256 KB` (`0x0020_0000`–`0x0023_FFFF`), accessed at CPU clock speed; bootloader loads initial `250 KB` | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.5 (p. 10), Table 4 (p. 26); `vega-bsp/thejas32/link.lds` |
| **External SPI Flash** | `2 MB` SPI boot flash (`U5`) connected internally to `SPI3` | **VERIFIED** | `ARIESv3_0_Datasheet` Features (p. 2), §5 (p. 13); `vega-bsp/boards.txt` (`2097152`) |
| **Interrupt Controller** | SoC: 32 maskable active-high interrupt lines (`0–2`: UART0–2, `3–4`: SPI0–1, `5–6`: I2C0–1, `7–9`: TIMER0–2, `10–22`: GPIO0–11, `23`: SPI2, `24–31`: PWM0–7); PLIC mapped `0x2001_0000`–`0x2001_FFFF` | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.13 (p. 17), Table 4 (p. 26). *(Note: `cdac-vega.gitlab.io` states `GPIO0–GPIO12` whereas `THEJAS32_Datasheet` §2.2.13 states `GPIO0–GPIO11`.)* |
| **Interrupt Priorities** | Exact PLIC priority register layout / threshold bit widths on THEJAS32 | **UNKNOWN** | Not detailed in `THEJAS32_Datasheet.pdf` or public `vega-bsp` (`cdac-vega/vega-sdk` is 404) |
| **DMA Controller** | **None documented** in THEJAS32 features, block diagram, or Table 4 Memory Map | **UNKNOWN** (likely absent) | `THEJAS32_Datasheet.pdf` Table 1 (p. 6), Table 4 (p. 26) |
| **Hardware Watchdog** | **None documented** in `THEJAS32_Datasheet.pdf` peripheral list or memory map | **UNKNOWN** | `THEJAS32_Datasheet.pdf` Table 1 & Table 4 (only 3 general 32-bit countdown timers documented) |
| **Timers** | `3` × 32-bit countdown timers (`TIMER0` `0x1000_0A00`, `TIMER1` `0x1000_0A14`, `TIMER2` `0x1000_0A28`), free-running & user-defined modes | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.12 (p. 17), Table 4 (p. 26); `platform.h` |
| **Boot Process** | `BOOT_SEL` (`J12`): `HIGH`/open = `UART0` XMODEM (`115200 8N1`, `GPIO25–31` strapped `0110110` for baud divisor `54`); `LOW`/closed = `SPI3` Flash copies initial `250 KB` to SRAM and jumps | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.5 (p. 10); `THEJAS32_Flash_Programming_manual.pdf` §2.3 (p. 8–13) |

---

## 2. ARIES v3.0 Board Interfaces, Pinout & Constraints

| Subsystem | ARIES v3.0 Availability & Exact Header Mapping | Status | Source |
| :--- | :--- | :--- | :--- |
| **Power & Voltages** | `VIN` `7–12 V` (`J8` barrel / `J11` / `J10_13-15`? see `PINOUT_ARIES_V3_0.pdf` `VIN`), USB-C `J6` (`5.5 V` max), `3.3 V` I/O (`VDDIO`), `1.2 V` core (`VDD`), max `12 mA` GPIO/SPI I/O (`8 mA` I2C/PWM/UART I/O) | **VERIFIED** | `ARIESv3_0_Datasheet` §2.2 (p. 4), §3.4 (p. 11); `THEJAS32_Datasheet` Table 5 (p. 27) |
| **UART (`3` total, `2` external)** | `UART0` (`0x1000_0100`): internal `CP2102N` USB-UART (`U10`) on USB-C `J6` (console/upload). **`UART1` (`0x1000_0200`):** `J2_13 (TX1)`, `J2_15 (RX1)`. **`UART2` (`0x1000_0300`):** `J5_2 (TX2)`, `J5_1 (RX2)` | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13–14); `THEJAS32_Datasheet` Table 4 (p. 26) |
| **SPI (`4` total, `3` external)** | **`SPI0` (`0x1000_0600`):** `J1_5 (SCLK0), J1_6 (MISO0), J1_7 (MOSI0), J1_8 (SS0)`. **`SPI1` (`0x1000_0700`):** `J7_4 (SCLK1), J7_2 (MISO1), J7_3 (MOSI1), J7_6 (SS1)`. **`SPI2` (`0x1020_0100`):** `J4_4 (SCLK2), J4_2 (MISO2), J4_3 (MOSI2), J4_6 (SS2)`. **`SPI3`:** reserved internally for `U5` SPI Boot Flash | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13); `THEJAS32_Datasheet` Table 4 (p. 26) |
| **I2C (`3` total, `2` external)** | Master-mode only (requires external `10K` pull-ups). **`I2C0` (`0x1000_0800`):** `J10_12 (SCL0)`, `J10_10 (SDA0)`. **`I2C1` (`0x1000_0900`):** `J1_1 (SCL1)`, `J1_2 (SDA1)`. **`I2C2` (`0x1000_1000`):** reserved internally for `U9` on-board I2C ADC IC | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13); `THEJAS32_Datasheet` §2.2.7 (p. 13), Table 4 (p. 26) |
| **PWM (`8` channels)** | `PWM0–2` (`J2_5, J2_3, J2_1`), `PWM3–4` (`J1_10, J1_9`), `PWM5–7` (`J3_3, J3_2, J3_1`); `0x1040_0000`–`0x1040_00FF`; 32-bit period & ON/OFF counters | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 14); `THEJAS32_Datasheet` §2.2.9 (p. 14) |
| **ADC (`4` channels)** | `ADC_CH0–CH3` (`J10_2, J10_4, J10_6, J10_8`) via external I2C ADC IC (`U9`) on `I2C2` (`0x1000_1000`) | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13, 16) |
| **ADC IC Part Number** | `vega-bsp/cores/arduino/wiring_analog.cpp` accesses `U9` as 12-bit **`ADS1015`** (`ADS1015_REG_CONFIG_PGA_4_096V`); not named in ARIES v3 datasheet text | **REPORTED** | `riscv-vega/vega-bsp` (`cores/arduino/wiring_analog.cpp`) |
| **GPIO (`32` total)** | `GPIO0–10` on `J2`, `GPIO11–15` on `J3`, `GPIO16–21` on `J10`, `GPIO22–24` internal RGB LED (`LD1`), `GPIO25–31` on `J9` (**boot-strapped for UART0 baud at reset — do NOT load externally without caution!**) | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 14–15); `THEJAS32_Datasheet` §2.2.5 (p. 10) |
| **JTAG / Debug Header** | ET1031 IP supports JTAG/OpenOCD/GDB, **but on THEJAS32 / ARIES v3.0 Pins 21–23 & 28–30 (`JTAG TDO/TMS/TDI/TCK/TRST`) are marked `RFIU` (`TDO` NC, others tied to GND via `1K`)** — no exposed JTAG header | **VERIFIED** | `ARIESv3_0_Datasheet` §3.3 (p. 6–7); `THEJAS32_Datasheet` Table 3 (p. 20–21) |
| **Board Schematics** | Full electrical schematics (PDF) for ARIES v3.0 | **UNKNOWN** | Not published on `vegaprocessors.in/ariesv3.php` |

---

## 3. Development Tools, SDK & Licensing Findings

| Tool / Component | Finding | Status | Source |
| :--- | :--- | :--- | :--- |
| **RISC-V Compiler (Windows)** | `riscv32-vega-elf-gcc` (v002) & `riscv64-vega-elf-gcc` (v001) `x86_64-mingw32` archives hosted publicly | **VERIFIED** | `gitlab.com/riscv-vega/vega-arduino/-/raw/main/package_vega_index.json` |
| **Flashing Utilities (Windows)** | `vegaxmodem` (v002) and `vegaflasher` (v002) `x86_64-mingw32` archives hosted publicly | **VERIFIED** | `package_vega_index.json`; `THEJAS32_Flash_Programming_manual.pdf` |
| **Official `cdac-vega/vega-sdk`** | Hosted on GitLab (`cdac-vega/vega-sdk` `aries` branch, MIT license), Linux-only official instructions; **currently HTTP 404 (access-restricted)** | **VERIFIED** (restriction confirmed) | `cdac-vega.gitlab.io/sdkuserguide/installing.html` & `license.html` |
| **Public `riscv-vega/vega-bsp`** | Public BSP (`v1.1.3`, updated Sep 2026); `thejas32/include/*.h` and `cores/arduino/wiring_digital.c` carry permissive/MIT notices, **HOWEVER `libraries/SPI/src/SPI.cpp` and `libraries/Wire/src/Wire.cpp` carry GPL-3.0 headers** | **VERIFIED** | `gitlab.com/riscv-vega/vega-bsp` inspected directly |
| **Legal/Clean-Room Constraint** | VEGAPILOT Phase 7 bare-metal `hal_aries_v3` drivers MUST be written cleanly from C-DAC register documentation / MIT `platform.h` without copying GPL-3.0 Arduino library files | **VERIFIED** | `riscv-vega/vega-bsp` license header audit |
