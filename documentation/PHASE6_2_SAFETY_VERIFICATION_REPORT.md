# VEGAPILOT Phase 6.2 — Safety Verification Report

**Overall Status:** **FAIL** *(unresolved HIGH findings documented below; no firmware changes made pending explicit user approval per Section 11 Fix Policy)*  
**Baseline:** `6d4d7d6` (`feature/phase6-safety-integration`)  
**Verification Branch:** `feature/phase6-2-system-verification`

## Confirmed HIGH Findings (Firmware Safety & Navigation)

| ID | Agent | Verdict (Agent F) | Location | Summary & Minimal Proposed Fix |
| :--- | :---: | :---: | :--- | :--- |
| **P62-SA-01** | A | **CONFIRMED** *(SIL-guarded)* | `firmware/navigation/landing/vp_land.c:336-340, 495-499` | Calls desktop-SIL-only `vp_safety_set_landed()` under `#ifdef VEGAPILOT_DESKTOP_SIL && !safety->producers_locked`, bypassing SH1 touchdown validation in unlocked SIL. **Fix:** Remove direct calls and submit `vp_touchdown_evidence_t` via locked `VP_EVID_ROLE_LAND` handle. |
| **P62-SA-02** | A | **CONFIRMED** | `firmware/failsafe/vp_arming.c:987-992` | `vp_safety_recovery_motors_allowed()` delegates to stale `ctx->last_eval_us` rather than live `vp_hal_micros()`. **Fix:** Pass `vp_hal_micros()` inside `vp_safety_recovery_motors_allowed()` (and verify freshness of `last_eval_us`). |
| **P62-NC-01** | B | **CONFIRMED** | `firmware/core/vp_autopilot_sil_api.c` | Never registers/locks SH1 producers or submits recovery caps / liftoff / touchdown evidence; runs on legacy unlocked path. **Fix:** Wire SH1 producer registration, locking, and evidence submission in `vp_ap_sil_init()` / `vp_ap_sil_step()`. |
| **P62-NC-02** | B | **CONFIRMED** | `firmware/flight_modes/vp_mode_manager.c:568-579`, `vp_autopilot_sil_api.c:447-489` | 1-tick setpoint lag in `LAND` and permanent `POS_HOLD` latch-out after transient GNSS dropout. **Fix:** Propagate landing horizontal-hold recovery intent without latching on `req_mode != VP_OUTER_REQ_ALT_HOLD` and eliminate 1-tick lag. |
| **P62-NC-03** | B | **CONFIRMED** | `firmware/navigation/rtl/vp_rtl.c:577`, `vp_autopilot_sil_api.c:447-467` | `vp_mode_mgr_step()` runs inside `vp_rtl_step()` before `vp_safety_request_recovery_land_handoff()`. Under `producers_locked == true`, causes a 1-tick `VP_FM_DEGRADED` / disabled-controller glitch during RTL-to-LAND handoff/abort. **Fix:** Call handoff before `vp_mode_mgr_step()`. |
| **P62-NC-04** | B | **CONFIRMED** | `firmware/navigation/rtl/vp_rtl.c:531, 560` | Discards return value of `vp_mode_mgr_request(..., VP_FM_LAND, ...)` during RTL abort/timeout. **Fix:** Check return value and record `VP_RTL_ERR_LAND_UNAVAIL` on failure. |

## MEDIUM / LOW Safety & Control Findings

- **P62-SA-03 (MEDIUM):** Legacy unlocked branch in `vp_safety_request_mode_at()` / `arm()` / `disarm()` bypasses F-02 debounce and Policy B `UNKNOWN` protection.
- **P62-SA-04 (MEDIUM):** `vp_safety_update()` (`vp_arming.c:698-701`) can overwrite `ctx->flight_mode` back to `VP_MODE_RTL` during `VP_FS_LOW_BATT_CRIT` or after `land_phase_latched`.
- **P62-SA-05 (MEDIUM):** `gcs_ok_timing_active` is updated in `vp_safety_update()` but never enforced in `vp_safety_can_exit_failsafe_to_armed_at()`.
- **P62-SA-06 (MEDIUM):** `ap_sil_motor_auth_cb()` omits watchdog check; Step 8 discards `vp_hal_pwm_write_us()` return status.
- **P62-SA-07 (MEDIUM):** `td_contradiction_latched` is set and auto-cleared on confirmation without blocking touchdown confirmation.
- **P62-NC-05 (MEDIUM):** `vp_ap_sil_set_setpoint_ned()` ignores `yaw_deg` and retains `has_custom_sp` across automatic mode exits.
- **P62-NC-06 (MEDIUM):** `vp_nav_est_step()` refreshes `last_baro_ok_us` / `last_gnss_ok_us` on repeated stale samples.
- **P62-NC-07 (MEDIUM):** Baro-vs-GNSS vertical disagreement check omits GNSS sample age.
- **P62-NC-08 (MEDIUM):** `vp_mission_step()` drops sub-millisecond dwell remainder and is not wired into `vp_ap_sil_step()`.
- **LOW:** `P62-SA-08`, `P62-SA-09`, `P62-SA-10`, `P62-NC-09`, `P62-NC-10`, `P62-NC-11`.
- **INFO:** `P62-SA-11`, `P62-SA-12`, `P62-NC-12` (zero dynamic memory allocation confirmed).
