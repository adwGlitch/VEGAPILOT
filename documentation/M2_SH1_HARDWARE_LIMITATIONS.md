# M2-SH1 Hardware Limitations & Phase 7 Requirements

Desktop SIL verification does **not** establish:
1. **ARIES v3 / THEJAS32 hardware compatibility** — `vp_hal_aries_v3_stub.c` remains intentionally unimplemented.
2. **RV32IM execution timing / WCET** — host builds are `x86_64` with hardware FPU; target is `RV32IM` soft-float @ `100 MHz`.
3. **Interrupt latency & real `mstatus.MIE` masking** — `vp_hal_sim.c` provides logical nesting stubs only; NMI, synchronous traps, and CPU lockup are unmasked.
4. **Synchronized PWM updates** — double-buffered timer shadow-register support on THEJAS32 is `[UNVERIFIED]`.
5. **External watchdog / kill-switch IC** — `THEJAS32_Datasheet.pdf` documents no internal hardware watchdog and no DMA.
6. **Physical AGL rangefinder reliability** — touchdown threshold (`0.25 m`), quality (`0.60`), and debounce (`600 ms`) are `[UNVALIDATED]`.
7. **Battery reserve capability** — discharge/sag/power-draw curves are `[MISSING DATA]`; `batt_rtl_status` / `batt_land_status` cannot be safely calibrated without pack characterization.
8. **Flight safety** — do not treat any desktop SIL pass as flight readiness.
