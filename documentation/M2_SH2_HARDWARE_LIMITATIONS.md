# M2-SH2 Hardware Limitations & Phase 7 Requirements

Desktop SIL verification does **not** establish:
1. ARIES v3 / THEJAS32 hardware compatibility (`vp_hal_aries_v3_stub.c` remains unimplemented).
2. RV32IM execution timing, soft-float WCET, or static SRAM footprint (`<= 180 KB` budget).
3. Real `mstatus.MIE` interrupt masking, NMI handling, or CPU lockup protection.
4. Synchronized double-buffered PWM timer shadow registers on THEJAS32.
5. External hardware watchdog / kill-switch IC policy (no internal watchdog or DMA documented in `THEJAS32_Datasheet.pdf`).
6. Physical AGL rangefinder performance (`VP_AGL_TD_MAX_M=0.25f`, `VP_AGL_MIN_QUALITY=0.60f`, `VP_TD_CONFIRM_MS=600U` are `[UNVALIDATED]`).
7. Battery discharge, voltage-sag, and power-draw curves (`VP_BATT_UNMON_LAND_GRACE_MS=5000U` and `VP_LAND_MAX_DURATION_MS=60000U` are `[UNVALIDATED]`).
8. Physical flight safety or NIDAR compliance.
