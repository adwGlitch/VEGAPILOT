# M2-SH2 Recovery Integration Implementation Report

**Branch:** `feature/m2-safety-hardening` (from `d7d36bd`)  
**Status:** **SH1 DEFECTS CLOSED — SH2 COMPLETE — DESKTOP SIL VERIFIED** (Local Only — Not Pushed, Not Merged)

## Summary of Changes
- `firmware/failsafe/vp_arming.h` & `vp_arming.c`:
  - Closed **SH1-D1**, **SH1-D2**, **SH1-D3**.
  - Added mode-specific authorization queries: `vp_safety_rtl_authorized_at()`, `vp_safety_land_authorized_at()`, and `vp_safety_clear_td_contradiction()`.
- `firmware/flight_modes/vp_mode_manager.c`:
  - Replaced generic `h.armed` checks on `VP_FM_RETURN_TO_HOME` and `VP_FM_LAND` with separate `h.rtl_auth` and `h.land_auth`.
  - Added explicit `h.imu_ok && h.att_ok` guard for `VP_FM_RETURN_TO_HOME` inside `VP_ARM_FAILSAFE_ACTIVE` (fixes F-04).
- `firmware/navigation/rtl/vp_rtl.h` & `vp_rtl.c`:
  - Replaced generic `vp_safety_motors_allowed()` / `VP_ARM_ARMED` gates with `vp_safety_rtl_authorized_at(mode_in->safety, now_us)`.
  - Added `max_gnss_discont_ms = 1500U` (`[UNVALIDATED]`), `gnss_discont_active`, and `gnss_discont_start_us`.
  - Fixed GNSS discontinuity handling to **always advance `elapsed_ms`** monotonically and abort RTL (`VP_RTL_ERR_GNSS_LOSS`) after bounded discontinuity timeout.
- `firmware/navigation/landing/vp_land.c`:
  - Replaced generic `vp_safety_motors_allowed()` checks with `vp_safety_land_authorized_at(safety, now_us)`.
  - Guarded legacy `vp_safety_set_landed(safety, true)` calls strictly under `#ifdef VEGAPILOT_DESKTOP_SIL` and `!safety->producers_locked` (no direct production call remains).
- `firmware/control/vp_alt_ctl.c`:
  - Unconditionally rejects `!nav->attitude_healthy` when invoked under `VP_ARM_FAILSAFE_ACTIVE && VP_REC_AUTH_LAND`.
- `tests/unit/test_recovery_auth.c` & `tests/unit/test_rtl.c`:
  - Extended `test_recovery_auth.c` (`120` assertions, `0` failed) for SH1-D1/D2/D3, mode-specific auth separation, and `vp_alt_ctl` recovery check.
  - Updated `test_rtl.c:282` to verify the SH2 fix (carrot freezes while `elapsed_ms` advances by `+20 ms` during GNSS discontinuity).

## Desktop SIL Disclaimer
Desktop SIL verification does **not** establish ARIES v3 hardware compatibility, RV32IM timing, interrupt latency, PWM synchronization, physical AGL reliability, battery reserve capability, or flight readiness.
