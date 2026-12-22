# M2-SH1 Safety Core Implementation Report

**Branch:** `feature/m2-safety-hardening` (branched from `cb4d0bbb0eace6f3b9308f965d01a4b6e4ca5dc5`)  
**Status:** **SH1 COMPLETE — DESKTOP SIL VERIFIED** (Local Only — Not Pushed, Not Merged)

## Summary of Changes
- `firmware/core/vp_config.h`: Added `[UNVALIDATED]` firmware-controlled freshness, debounce, grace-window, timeout, and AGL constants.
- `firmware/core/vp_types.h`: Added `VP_FS_LAND_TIMEOUT (1U << 11)` and `VP_FS_PROPULSION_FAULT (1U << 12)`.
- `firmware/hal/vp_hal.h`: Added `vp_hal_critical_enter(void)` and `vp_hal_critical_exit(uint32_t saved_mie)` contracts. Preserved `void vp_hal_pwm_disarm_all(void)` signature unchanged.
- `firmware/hal/vp_hal_sim.h` & `firmware/hal/vp_hal_sim.c`: Implemented logical nesting-counter critical-section stubs, critical-section-wrapped `vp_hal_pwm_write_us()` and `vp_hal_pwm_disarm_all()`, and simulation inspection helpers.
- `firmware/failsafe/vp_arming.h` & `firmware/failsafe/vp_arming.c`:
  - Boot default `flight_state = VP_FLIGHT_UNKNOWN` (`landed = false`), `recovery_auth = VP_REC_AUTH_NONE`.
  - Policy B airborne latching (`AIRBORNE` preserved across emergency disarm and transient faults until independently validated touchdown).
  - Separate `vp_safety_normal_motors_allowed()` vs. `vp_safety_recovery_motors_allowed_at()`.
  - Init-only producer handle registration (`vp_safety_register_evidence_producer()` + `vp_safety_lock_producers()`) — software provenance only, not cryptographic security.
  - Tri-state battery energy (`SUFFICIENT`, `UNKNOWN` + bounded `VP_BATT_UNMON_LAND_GRACE_MS` grace timer, `INSUFFICIENT` → immediate `VP_FS_PROPULSION_FAULT`).
  - Rev 4 9-row AGL touchdown truth table (`contact_state` 4-state enum, identical requirements for `UNKNOWN -> LANDED` and `AIRBORNE -> LANDED`).
  - `VP_FS_LAND_TIMEOUT` latches fault flag only without auto-disarming or cutting motors.
  - F-02 recoverable fault-clear debounce (`VP_FAULT_CLEAR_CONFIRM_MS`); sticky critical/E-STOP faults never auto-clear in flight.
  - Guarded `vp_safety_set_landed()` under `#ifdef VEGAPILOT_DESKTOP_SIL`.
- `tests/unit/test_recovery_auth.c` & `CMakeLists.txt`: Added and registered `test_recovery_auth` (96 assertions, 0 failed).

## Desktop SIL Disclaimer
Desktop SIL verification does **not** establish ARIES v3 hardware compatibility, RV32IM execution timing, interrupt latency, PWM synchronization, physical AGL sensor reliability, battery reserve capability, or flight safety.
