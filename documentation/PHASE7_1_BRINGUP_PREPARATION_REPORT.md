# VEGAPILOT Phase 7.1 — ARIES v3 Hardware Bring-Up Preparation Report

**Branch:** `feature/phase7-1-hardware-bringup-preparation`  
**Baseline:** `3ff7802db8a0b2d6656b3c8f176d8b839192852b` (`feature/phase6-4-software-qualification`, `QUALIFIED WITH ACCEPTED RISKS`, desktop SIL RC only)  
**Production Code Modified:** **None** (0 files in `firmware/`, `gcs/`, `simulation/`, `tests/`)  
**Final Decision:** **`BLOCKED`** *(for physical HAL driver implementation and target flashing until toolchain, physical board, sensor BOM, and open silicon unknowns are resolved)*

## 1. Hardware Documentation Verification Matrix

Cross-referenced against locally archived C-DAC PDFs in `research/vega_official/` and [M2_HARDWARE_RESEARCH.md](M2_HARDWARE_RESEARCH.md):

| Item | Specification | Classification | Source / Section |
| :--- | :--- | :---: | :--- |
| CPU Core | C-DAC VEGA ET1031 (32-bit, single-core, 3-stage in-order, Machine mode) | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1–1.3 (p. 1) |
| ISA / Extensions | `RV32IM` (hardware mul/div; **no hardware FPU**) | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1 (p. 1); `THEJAS32_Datasheet.pdf` §2.2.1 (p. 8) |
| System Clock | `100 MHz` external oscillator (`U4`; SoC supports 50–100 MHz) | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.3 (p. 8); `ARIESv3_0_Datasheet` §3.2 (p. 5) |
| Internal SRAM | `256 KB` (`0x0020_0000`–`0x0023_FFFF`); bootloader loads initial `250 KB` | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.5 (p. 10), Table 4 (p. 26) |
| External Flash | `2 MB` SPI boot flash (`U5`) on `SPI3` | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13) |
| FPU | None (`RV32IM` soft-float only) | **VERIFIED** | `DS-VEGA_ET1031_V1.0.pdf` §1.1 |
| GPIO | `32` total (`GPIO25–31` boot-strapped for `UART0` baud; `GPIO22–24` RGB LED) | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 14–15) |
| PWM | `8` channels (`0x1040_0000`–`0x1040_00FF`), 32-bit period/ON-OFF counters; divider/shadow registers undocumented | **PARTIALLY VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.9 (p. 14) |
| UART | `3` total (`UART0` USB-UART `CP2102N`; `UART1` & `UART2` external) | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13–14) |
| SPI | `4` total (`SPI0–2` external; `SPI3` reserved for boot flash) | **VERIFIED** | `ARIESv3_0_Datasheet` §5 (p. 13) |
| I2C | `3` total, master-only (`I2C0–1` external; `I2C2` reserved for `U9` ADC IC) | **VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.7 (p. 13) |
| Interrupt Controller | 32 maskable active-high lines; PLIC `0x2001_0000`–`0x2001_FFFF`; exact priority register bit widths undocumented | **PARTIALLY VERIFIED** | `THEJAS32_Datasheet.pdf` §2.2.13 (p. 17) |
| Hardware Watchdog / DMA | None documented in `THEJAS32_Datasheet.pdf` | **NOT AVAILABLE** *(likely absent)* | `THEJAS32_Datasheet.pdf` Table 1 & Table 4 |
| JTAG / Debug Header | ET1031 supports JTAG, **but ARIES v3.0 pins 21–23 & 28–30 are RFIU/NC/tied to GND** | **VERIFIED** *(unavailable)* | `ARIESv3_0_Datasheet` §3.3 (p. 6–7) |
| Bootloader / Flashing | `BOOT_SEL` (`J12`): open = `UART0` XMODEM (`115200 8N1`), closed = `SPI3` boot | **VERIFIED** | `THEJAS32_Flash_Programming_manual.pdf` §2.3 (p. 8–13) |
| Board Schematics | Full electrical schematics PDF for ARIES v3.0 | **UNVERIFIED** | Not published on `vegaprocessors.in` |

## 2. Firmware Portability Matrix

| Module | Classification | Notes |
| :--- | :--- | :--- |
| `vp_hal` (`vp_hal.h`, `vp_hal_aries_v3_stub.c`) | Hardware dependent / Requires target adaptation | Stub intentionally `#error`s on `VEGAPILOT_TARGET_ARIES_V3` |
| `vp_scheduler` | Hardware independent | Consumes `vp_hal_micros()` only |
| `vp_mixer` | Hardware independent | Pure C99 math; feeds `vp_hal_pwm_write_us()` |
| `vp_arming` / safety | Hardware independent | Consumes `vp_hal_critical_enter/exit()`, `vp_hal_micros()` |
| `vp_imu` (`vp_imu_proc.c`) | Hardware independent (driver UNK-01 blocked) | Concrete IC driver blocked on BOM |
| `vp_ahrs`, `vp_nav_est`, `vp_alt_ctl`, `vp_mode_manager`, `vp_rtl`, `vp_land`, `vp_mission` | Hardware independent / Requires physical validation | Soft-float WCET on `RV32IM @ 100 MHz` unverified |
