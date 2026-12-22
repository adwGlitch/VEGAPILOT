# VEGAPILOT Phase 6.3 — Hardware Limitations & Phase 7 Gates

Desktop SIL remediation does **not** establish:

1. **ARIES v3 / THEJAS32 hardware compatibility** (`vp_hal_aries_v3_stub.c` remains unimplemented).
2. **RV32IM soft-float WCET, SRAM (`<= 180 KB`), or stack depth.**
3. **Real `mstatus.MIE` interrupt masking, NMI handling, or CPU lockup protection.**
4. **Synchronized double-buffered PWM timer shadow registers.**
5. **External watchdog / airborne kill-switch hardware policy.**
6. **Physical AGL rangefinder reliability** (desktop SIL uses synthetic AGL from `nav_state.altitude_m`).
7. **Battery sag/discharge characterization.**
8. **Cryptographic MAVLink v2 signing** (`VP_MAV2_IFLAG_SIGNED` frames remain dropped).
9. **Flight readiness or NIDAR compliance.**
