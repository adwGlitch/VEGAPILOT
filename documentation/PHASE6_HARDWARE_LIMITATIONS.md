# VEGAPILOT Phase 6 Hardware Limitations & Phase 7 Requirements

Desktop SIL verification of Phase 6 Safety Integration does **not** establish:

1. **ARIES v3 / THEJAS32 Hardware Compatibility:** `vp_hal_aries_v3_stub.c` remains intentionally unimplemented pending physical board access and official SDK validation.
2. **RV32IM Execution Timing & SRAM Budget:** All tests executed on `x86_64` with hardware FPU. Target `RV32IM` soft-float execution time (including MAVLink parsing, CRC-16, and `fmodf`/`llround`) and static SRAM (`<= 180 KB` budget) are unverified.
3. **Cryptographic Link Authentication:** `VP_MAV2_IFLAG_SIGNED` frames are deterministically dropped. Unsigned links remain vulnerable to active spoofing until Phase 7 key provisioning, SHA-256 signing, and non-volatile replay protection.
4. **Hardware Interrupts & Synchronized PWM:** `vp_hal_sim.c` provides logical nesting stubs only; real `mstatus.MIE` masking, NMI handling, and double-buffered PWM shadow-register support on THEJAS32 remain `[UNVERIFIED]`.
5. **External Watchdog & Kill Switch:** `THEJAS32_Datasheet.pdf` documents no internal hardware watchdog or DMA; external supervisor hardware and airborne motor-cut hazard policy remain Phase 7 decisions.
6. **Physical AGL Rangefinder & Battery Pack Characterization:** Touchdown thresholds (`VP_AGL_TD_MAX_M`, `VP_AGL_MIN_QUALITY`, `VP_TD_CONFIRM_MS`) and battery reserve/grace limits (`VP_BATT_UNMON_LAND_GRACE_MS`, `VP_LAND_MAX_DURATION_MS`) remain `[UNVALIDATED]`.
7. **Flight Readiness:** Do **not** interpret any desktop SIL or GCS pass as flight readiness or NIDAR compliance.
