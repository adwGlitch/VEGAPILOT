# VEGAPILOT Phase 7.1 — Memory & Resource Budget (Provisional)

> **Warning:** Host `x86_64` measurements are **NOT** RV32IM SRAM or WCET qualification.

## 1. Verified Target Memory Envelope

- **Total Internal SRAM:** `256 KB` (`0x0020_0000`–`0x0023_FFFF`)
- **Bootloader Load Limit:** Initial `250 KB` (`THEJAS32_Flash_Programming_manual.pdf`)
- **External SPI Flash:** `2 MB` (`SPI3`)
- **Provisional Firmware SRAM Budget:** `<= 180 KB` (leaves ~`70 KB` headroom within the `250 KB` load window; **must** be re-verified from target `.elf` `size` and `-fstack-usage` once `riscv32-vega-elf-gcc` is installed).

## 2. Static Buffers Audited

- **Heap allocation (`firmware/**/*.{c,h}`):** **0 bytes** (`0` calls to `malloc`/`calloc`/`realloc`/`free`).
- **MAVLink RX/TX rings (`vp_comm.h`):** `1024 B` RX + `2048 B` TX = `3072 B` static.
- **Telemetry ring (`vp_config.h`):** `1024 B` static.
- **Mission storage:** Fixed-size 5-waypoint array (zero heap).

## 3. Unverified Target Timing Items

- Soft-float execution time of AHRS (`vp_ahrs`), nav estimator (`vp_nav_est`), PID loops, `fmodf`, `llround`, and `sqrtf` on `RV32IM @ 100 MHz` (`no FPU`).
- Main stack and ISR stack worst-case depth.
- Interrupt latency and scheduler jitter at `250 Hz` / `400 Hz`.
