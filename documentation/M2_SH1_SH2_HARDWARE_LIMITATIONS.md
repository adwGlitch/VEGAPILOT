# M2-SH1 / SH2 Hardware Limitations

Desktop SIL verification does **not** establish:
1. ARIES v3 / THEJAS32 hardware compatibility (`vp_hal_aries_v3_stub.c` remains unimplemented).
2. RV32IM execution timing, soft-float WCET, or static SRAM (`<= 180 KB`).
3. Real `mstatus.MIE` interrupt masking, NMI behavior, or CPU lockup protection.
4. Synchronized double-buffered PWM timer shadow registers on THEJAS32.
5. External watchdog / kill-switch IC policy (no internal watchdog or DMA documented on THEJAS32).
6. Physical AGL rangefinder performance (`VP_AGL_TD_MAX_M`, `VP_AGL_MIN_QUALITY`, `VP_TD_CONFIRM_MS` are `[UNVALIDATED]`).
7. Battery sag, discharge, and power-draw curves (`VP_BATT_UNMON_LAND_GRACE_MS`, `VP_LAND_MAX_DURATION_MS` are `[UNVALIDATED]`).
8. Flight safety or NIDAR compliance.
