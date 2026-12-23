# VEGAPILOT Phase 7.2 — Hardware Safety Dependencies

**Status:** **`REQUIRES PHYSICAL HARDWARE`** (`BLK-06`)

All existing VEGAPILOT safety invariants remain mandatory and unchanged (`VP_FLIGHT_UNKNOWN` at boot, zero motor auth while `UNKNOWN`, Policy B airborne latch, physical AGL required for production touchdown, stale evidence denied, emergency disarm never marks `LANDED`).

| Safety Requirement | Satisfied by Bare ARIES v3.0? | Required External Hardware / Verification |
| :--- | :---: | :--- |
| **Hardware Watchdog** | **No** *(none documented on THEJAS32)* | External supervisor IC (e.g., windowed WDT toggled by GPIO heartbeat, asserting board `RESET` / motor-disable line on stall) |
| **Independent Kill Switch** | **No** | Hardware ESC power/signal cutoff independent of CPU execution (governed by airborne hazard analysis) |
| **Safe PWM Startup (`1000 us` / low)** | **Unverified** | External pull-down resistors on `PWM0–3` holding ESC inputs inactive during reset/bootloader |
| **Interrupt-Safe Critical Sections** | **Partial** | RV32IM `mstatus.MIE` save/restore (`csrrci`/`csrs`) with compiler barrier; NMI/bus faults remain unmasked |
| **Brownout Detection** | **Unverified** | External voltage supervisor IC resetting CPU below safe `3.3 V` / `1.2 V` rail threshold |
| **Battery Monitoring** | **Partial** (`U9` ADC on `I2C2`) | Confirm `U9` IC + calibrated PDB voltage/current divider (`UNK-05`) |
| **AGL Touchdown Sensing** | **No** *(not on board)* | External physical AGL rangefinder validated over intended NIDAR terrain |
