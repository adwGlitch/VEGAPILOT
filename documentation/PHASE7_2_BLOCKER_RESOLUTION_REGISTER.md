# VEGAPILOT Phase 7.2 — Blocker Resolution Register

| ID | Description | Classification | Phase 7.2 Outcome & Owner |
| :--- | :--- | :---: | :--- |
| **BLK-01** | RISC-V cross-compiler & flash tools | **BLOCKED** | **Install path VERIFIED** (`package_vega_index.json` → `riscv32-vega-elf-gcc`, `vegaxmodem`, `vegaflasher`); local install + standalone test pending explicit approval |
| **BLK-02** | Physical ARIES v3.0 board | **REQUIRES PHYSICAL HARDWARE** | Team procurement / hardware arrival required |
| **BLK-03** | Official SDK/BSP & licensing | **PARTIALLY VERIFIED** | **Clean-room strategy RESOLVED** (no GPL-3.0 `SPI.cpp`/`Wire.cpp`); `cdac-vega/vega-sdk` still HTTP 404 |
| **BLK-04** | Sensor BOM unconfirmed | **BLOCKED** | **Proposed BOM documented** (with PPM RC solving UART conflict); team/organiser confirmation pending |
| **BLK-05** | Full ARIES v3.0 schematics | **UNVERIFIED** | Request from C-DAC (`vega@cdac.in`) or bench-verify |
| **BLK-06** | Watchdog, DMA, PLIC & PWM details | **BLOCKED** / **REQUIRES PHYSICAL HARDWARE** | External WDT IC + oscilloscope PWM verification required |
| **BLK-07** | No exposed JTAG header | **VERIFIED** *(permanent hardware limitation)* | Mitigated via `UART0` diagnostic logging & desktop SIL |
| **BLK-08** | MAVLink v2 signing & replay protection | **PARTIALLY VERIFIED** *(plan complete)* | Implementation deferred to Phase 7 security task |
