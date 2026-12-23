# VEGAPILOT Phase 7.2 — SDK & Licensing Audit

**Status:** **`PARTIALLY VERIFIED`** (`BLK-03` clean-room strategy established)

| Repository | Ownership | Availability | License Findings |
| :--- | :--- | :--- | :--- |
| `cdac-vega/vega-sdk` (`aries` branch) | C-DAC VEGA | **HTTP 404** (access-restricted) | Officially documented as **MIT License** on `cdac-vega.gitlab.io` |
| `riscv-vega/vega-bsp` (`v1.1.3`) | Public VEGA org | **Public / Accessible** | **Mixed licensing**: `thejas32/include/*.h` & `wiring_digital.c` carry permissive/MIT notices; **`libraries/SPI/src/SPI.cpp` and `libraries/Wire/src/Wire.cpp` carry GPL-3.0 headers** |
| `riscv-vega/vega-arduino` (`package_vega_index.json`) | Public VEGA org | **Public / Accessible** | Indexes Windows toolchain/flasher archives (`riscv32-vega-elf-gcc`, `vegaxmodem`, `vegaflasher`) |

## Clean-Room Recommendation (Mandatory)

1. Do **NOT** copy `SPI.cpp`, `Wire.cpp`, or any GPL-3.0 file from `vega-bsp` into VEGAPILOT's MIT-compatible firmware tree.
2. Author Phase 7 `firmware/hal/vp_hal_aries_v3.c` clean-room from official C-DAC datasheets, register documentation, and MIT-licensed headers only.
3. Submit an institutional access request to C-DAC (`vega@cdac.in`) for official `cdac-vega/vega-sdk` access.
