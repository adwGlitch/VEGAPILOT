# VEGAPILOT Phase 6.2 — Hardware Validation Gaps (Phase 7)

Desktop SIL and GCS verification cannot establish:

1. **ARIES v3 / THEJAS32 Board Compatibility** — `vp_hal_aries_v3_stub.c` remains intentionally unimplemented.
2. **RV32IM Cross-Compilation & Soft-Float WCET** — Host builds run on `x86_64` with hardware FPU.
3. **Static SRAM (`<= 180 KB`) & Stack Depth** — Must be measured from target ELF map/stack-usage reports.
4. **Interrupt Latency & Real `mstatus.MIE` Masking** — `vp_hal_sim.c` provides logical nesting stubs only; NMI and CPU lockup are unmasked.
5. **Synchronized PWM Timer Updates** — Double-buffered shadow-register support on THEJAS32 is `[UNVERIFIED]`.
6. **External Watchdog & Airborne Kill-Switch Policy** — `THEJAS32_Datasheet.pdf` documents no internal hardware watchdog or DMA.
7. **Physical AGL Rangefinder & Battery Characterization** — Touchdown thresholds (`0.25 m`, quality `0.60`, debounce `600 ms`) and battery reserve/grace parameters remain `[UNVALIDATED]`.
8. **Cryptographic MAVLink v2 Signing** — Key storage, SHA-256 signing, and non-volatile replay protection remain unimplemented.
9. **Flight Readiness / NIDAR Compliance** — Neither desktop SIL tests nor GCS checks establish flight readiness.
