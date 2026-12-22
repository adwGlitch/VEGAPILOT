# VEGAPILOT Phase 6.2 — System Architecture Audit

**Overall Audit Status:** **FAIL** *(12 unresolved HIGH findings confirmed by Agent F; awaiting user approval to fix)*  
**Branch:** `feature/phase6-2-system-verification`  
**Frozen Baseline:** `6d4d7d66a5772eb0207ab1ce30c69bfcf11411a7` (`feature/phase6-safety-integration`)  
**Scope:** Desktop SIL only — **NOT** hardware-validated, **NOT** flight-ready.

## End-to-End Runtime Pipeline

```text
Sensor Acquisition -> Sensor Processing -> AHRS -> Nav Estimator -> Safety (Fast 250 Hz + 50 Hz)
  -> Flight Mode Manager -> Mission Manager -> RTL/LAND Controller -> Setpoint Ownership
  -> Quad-X Mixer -> Final PWM Authorization Gate -> HAL Output
```

| Stage | Module(s) | Input & Validity / Freshness | Authority & Ownership | Observed Failure Behavior / Gaps |
| :--- | :--- | :--- | :--- | :--- |
| **Sensor Acquisition** | `firmware/drivers/*` (`*_sim.c`) | Raw timestamps (`uint32_t`), `valid` bools | HAL/SIL caller | Hardware drivers unimplemented (Phase 7) |
| **Sensor Processing** | `firmware/sensors/vp_imu_proc.c` | Finite accel/gyro, `max_dt_us = 100000` | Read-only sample output | Rejects NaN/Inf/stale cleanly |
| **Attitude Estimation** | `firmware/estimator/vp_ahrs.c` | Gyro (rad/s), accel (m/s²), optional mag | `vp_ahrs_t` | IMU-only yaw is relative (no absolute heading) |
| **Nav Estimation** | `firmware/estimator/vp_nav_est.c` | IMU, AHRS, baro, GNSS | `vp_nav_state_t` | **P62-NC-06**: refreshes `last_baro_ok_us`/`last_gnss_ok_us` on repeated stale samples; **P62-NC-07**: baro/GNSS disagreement ignores time skew |
| **Safety Core** | `firmware/failsafe/vp_arming.c` | IMU, batt, RC, GNSS, att, WDT, caps | `vp_safety_ctx_t` (sole authority) | **P62-SA-02**: `vp_safety_recovery_motors_allowed()` uses stale `last_eval_us`; **P62-SA-03**: unlocked legacy branches bypass F-02/Policy B; **P62-SA-04/05**: `flight_mode` overwrite & unenforced `gcs_ok_timing_active` |
| **Mode Manager** | `firmware/flight_modes/vp_mode_manager.c` | `vp_mode_inputs_t`, safety auth | `vp_mode_mgr_t` | **P62-NC-02**: `VP_FM_LAND` permanently latches out `POS_HOLD` after transient GNSS dropout |
| **Mission Manager** | `firmware/navigation/mission/vp_mission.c` | Waypoints, GNSS origin, normal arm auth | `vp_mission_mgr_t` | **P62-NC-08**: `vp_mission_step()` not wired into `vp_ap_sil_step()`, sub-ms dwell remainder dropped; safe from overriding RTL/LAND |
| **RTL / LAND** | `firmware/navigation/rtl/vp_rtl.c`, `landing/vp_land.c` | Nav state, GNSS discontinuity, alt/vvel | `vp_rtl_mgr_t`, `vp_land_ctx_t` | **P62-NC-01**: `vp_autopilot_sil_api.c` never locks producers; **P62-NC-03**: `vp_mode_mgr_step()` runs before `vp_safety_request_recovery_land_handoff()`; **P62-NC-04**: ignored `vp_mode_mgr_request()` return value |
| **Mixer & PWM Gate** | `firmware/mixer/vp_mixer.c`, `firmware/hal/vp_hal_sim.c` | Normalized thrust/moments, `motors_allowed` | Final fail-closed gate | Zero heap, NaN-safe; **P62-SA-06**: `ap_sil_motor_auth_cb` omits WDT check & ignores write return |

## Dynamic Allocation Audit

Repo-wide search across `firmware/**/*.{c,h}` confirmed **zero** occurrences of `malloc`, `calloc`, `realloc`, or `free`.
