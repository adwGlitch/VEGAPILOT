# VEGAPILOT Phase 6.4 — Hardware Validation Gaps (Phase 7)

Desktop software qualification does **not** establish:

1. **ARIES v3 / THEJAS32 hardware compatibility** (`vp_hal_aries_v3_stub.c` unimplemented).
2. **RV32IM soft-float WCET, static SRAM (`<= 180 KB`), and stack depth.**
3. **Real `mstatus.MIE` interrupt masking, NMI handling, and CPU lockup protection.**
4. **Synchronized double-buffered PWM timer shadow registers.**
5. **External watchdog IC and airborne kill-switch hardware policy.**
6. **Physical AGL rangefinder reliability** (desktop SIL uses synthetic AGL from `nav_state.altitude_m`).
7. **Battery sag, discharge, and propulsion-reserve curves.**
8. **Cryptographic MAVLink v2 signing** (`VP_MAV2_IFLAG_SIGNED` frames remain dropped).
9. **Flight readiness or NIDAR 2026–27 compliance.**
