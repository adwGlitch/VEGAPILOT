# M2-B5.2 — Return-to-Home, Controlled Landing & Closed-Loop 6-DOF SIL

**Project:** VEGAPILOT (Team VAZA — NIDAR 2026–27 PS3)  
**Branch:** `feature/m2-sensor-drivers`  
**Status:** COMPLETE (Local Desktop SIL — NOT Hardware-Validated)  

---

## 1. Swarm Architecture & File Ownership

M2-B5.2 was architected and executed via specialized agent roles coordinated by Agent 0 (Orchestrator):

| Agent Role | Assigned Ownership | Output & Integration Status |
| :--- | :--- | :--- |
| **Agent 0 — Orchestrator** | Shared contracts (`vp_mode_manager.c`, `vp_autopilot_sil_api.h/.c`), `CMakeLists.txt`, final integration & test gates | Completed & integrated across C99 firmware + Python SIL |
| **Agent 1 — Navigation Engineer** | `firmware/navigation/rtl/vp_rtl.h`, `firmware/navigation/rtl/vp_rtl.c`, RTL architecture | Completed Stage A + `vp_rtl.h/.c`; `tests/unit/test_rtl.c` completed & verified by Orchestrator |
| **Agent 2 — Landing Engineer** | `firmware/navigation/landing/vp_land.h`, `firmware/navigation/landing/vp_land.c`, `tests/unit/test_landing.c` | Completed Stage A + implementation + unit tests (Orchestrator fixed single-tick `target_descent_mps` transition lag + test header include) |
| **Agent 3 — Safety Engineer** | Safety interface review & adversarial RTL/LAND fault tests | Completed Stage A review; `tests/unit/test_rtl_land_safety.c` completed & verified by Orchestrator |
| **Agent 4 — Simulation Engineer** | `simulation/configuration/vehicle_params.py`, `simulation/models/{wind_field.py,actuators_battery.py,rigid_body_6dof.py,sensors.py}`, `simulation/adapters/sil_bridge.py`, `simulation/scenarios/{runner.py,presets.py}`, `tests/simulation/*` | Completed Stage A + 4 model files; `sensors.py`, `sil_bridge.py`, `runner.py`, `presets.py`, `tests/simulation/*` completed & verified by Orchestrator after agent 429 quota exhaustion |
| **Agent 5 — Independent Reviewer** | Static heap/blocking checks, binary size audit, rollover/NaN audit, SIL-vs-hardware gap analysis | Executed independently on final tree before verification run |

---

## 2. Implemented Navigation Subsystems (Portable C99)

### 2.1 Return-to-Home (`firmware/navigation/rtl/`)
- **State Machine:** `VP_RTL_IDLE -> VP_RTL_CLIMB_TO_SAFE_ALT -> VP_RTL_CRUISE_HOME -> VP_RTL_FINAL_HOVER -> VP_RTL_HANDOFF_TO_LAND` (or `VP_RTL_ABORTED`).
- **Home Validation:** Validates home against an initialized WGS-84 tangent-plane origin (`vp_gnss_proc_t`) with `fix_type >= 3`, `satellites >= VP_GNSS_MIN_SATS`, valid finite `hdop <= VP_GNSS_MAX_HDOP`, and `max_home_radius_m` bounds.
- **Safe-Altitude & Carrot Guidance:**
  - `target_alt_m = clamp(max(nav->altitude_m, home.rel_alt_m + min_rtl_alt_m), ..., home.rel_alt_m + max_rtl_alt_m)`.
  - Holds current `[N, E]` while climbing to safe altitude, then smoothly drives a speed-limited & lag-clamped horizontal carrot (`max_carrot_lag_s`) toward home `[N, E]` along a direct World NED bearing, settles for `hover_settle_ms` within `acceptance_radius_m` and `max_handoff_speed_mps`, and requests `VP_FM_LAND` cleanly via `vp_mode_mgr_request()`.
- **Fault Handling:** Freezes carrot & timers during single-tick `discontinuity_detected`, aborts safely on GNSS loss (demoting via `vp_mode_mgr_step()` to `VP_FM_LAND` if `land_capable && alt_ok`, else `VP_FM_DEGRADED`), and aborts cleanly on `rtl_timeout_ms` or any M1 safety/E-STOP condition.

### 2.2 Controlled Landing (`firmware/navigation/landing/`)
- **State Machine:** `VP_LAND_IDLE -> VP_LAND_ALIGN_HOLD -> VP_LAND_FAST_DESCENT -> VP_LAND_FINAL_APPROACH -> VP_LAND_TOUCHDOWN_CONFIRM -> VP_LAND_COMPLETE` (or `VP_LAND_ABORTED`).
- **Two-Stage Descent Profile:**
  - `VP_LAND_ALIGN_HOLD`: Bumplessly anchors altitude and horizontal target (`POS_HOLD` when GNSS usable, leveled `ALT_HOLD` fallback when GNSS absent) until horizontal velocity settles or settle timer expires.
  - `VP_LAND_FAST_DESCENT`: Steps `cmd_alt_m` down at `fast_descent_mps` (`1.0 m/s` default) clamped by a tracking leash above `min_alt_pushdown_m` until `nav->altitude_m <= slow_down_alt_m` (`2.0 m` default).
  - `VP_LAND_FINAL_APPROACH` & `VP_LAND_TOUCHDOWN_CONFIRM`: Slows descent to `final_descent_mps` (`0.35 m/s` default), pushing down softly (`min_alt_pushdown_m = -2.0 m` default) to absorb positive/negative barometer drift without stalling in mid-air.
- **Sensor-Agnostic Touchdown Confirmation:** Requires continuous confirmation (`td_confirm_ms = 400 ms` default) across `|vertical_vel_mps| <= td_max_vvel_mps`, `alt_ctl.desired_climb_mps <= -td_min_cmd_descent_mps`, `nav->altitude_m - cmd_alt_m >= td_min_alt_lag_m`, normalized thrust `<= td_max_thrust_norm`, and altitude ceiling `<= td_max_alt_m`.
- **Clean M1 Safety Coordination:** Calls `vp_safety_set_landed(safety, true)` only upon `VP_LAND_COMPLETE` without bypassing `vp_safety_motors_allowed()`. Inside `vp_autopilot_sil_api.c`, the integrated autopilot then disarms cleanly through `vp_safety_request_disarm()`.

### 2.3 Safety Integration & M1 Preservation
- `firmware/failsafe/vp_arming.c`, `firmware/core/vp_core.c`, `firmware/core/vp_sil_api.*`, and `vegapilot_sil.dll` remain **100% untouched**.
- `vp_mode_manager.c` gates `VP_FM_RETURN_TO_HOME` and `VP_FM_LAND` on explicit M1 `vp_safety_motors_allowed()` plus `rtl_capable` / `land_capable` capability flags and required sensor health (`alt_ok`, `pos_vel_ok`, `gnss_fresh`, `home_ok`).
- `VP_ARM_FAILSAFE_ACTIVE` and `VP_ARM_EMERGENCY_STOP` continue to lock HAL PWM strictly to `1000 us` (`VP_ERR_SAFETY_LOCK`).

---

## 3. Upgraded 6-DOF Closed-Loop Desktop SIL

A separate additive SIL bridge (`vegapilot_autopilot_sil.dll` declared in `firmware/core/vp_autopilot_sil_api.h`) connects compiled C99 firmware (sensor pipelines, Mahony AHRS, complementary NavEst, rate/attitude/alt/pos controllers, mode manager, RTL, landing, M1 safety, HAL PWM auth) to pure-Python stdlib plant physics (`simulation/`):

- **6-DOF Rigid Body (`rigid_body_6dof.py`):** 4x sub-stepped quaternion kinematics (`q_body_to_ned`), Euler torque dynamics with gyroscopic coupling (`vp_mixer_quad_x` FRD polarity), linear+quadratic aero drag, and penalty spring-damper ground contact plane (`900 s^-2` stiffness, `60 s^-1` damping, Coulomb ground friction).
- **Actuators & 4S LiPo (`actuators_battery.py`):** First-order ESC/rotor lag (`tau = 40 ms`), PWM linearization `[1000..2000 us]`, per-motor efficiency injection, Coulomb counting, and `0.020 ohm` ESR terminal voltage sag.
- **Wind & Gusts (`wind_field.py`):** Steady NED wind with ground boundary-layer cosine shear and smooth 1-cosine gust pulses.
- **Multi-Rate Sensors (`sensors.py`):** 250 Hz IMU/Mag, 50 Hz Baro/Batt/RC, 10 Hz WGS-84 GNSS with deterministic PRNG noise, baro bias injection, GNSS outage/jump pulses, and battery/RC/IMU fault controls.

---

## 4. Verification Results & Static Footprint

- **Compiler:** MinGW-w64 GCC 16.2.0 (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`) — **0 warnings, 0 errors**.
- **CTest (15/15 Suites Passed):** `test_rtl` (`45` assertions), `test_landing` (`30805` assertions), `test_rtl_land_safety` (`74` assertions), plus all `12` M1–M2-B5.1 regression suites (`86,682` total assertions, `0` failed).
- **Pytest (24/24 Passed):** `12/12` M1 `tests/integration` + `tests/safety`, `5/5` `test_sil_plant_physics.py` (plant unit tests), and `7/7` `test_sil_rtl_landing.py` closed-loop 6-DOF scenarios (hover+step, full RTL->Hover->LAND->Disarm, RTL under headwind+gust, RTL GNSS outage fallback to leveled LAND, landing with +0.8m baro drift + low-SoC sag, mid-flight E-STOP PWM cut, and 15% single-motor degradation stabilization).
- **Static Heap & Blocking Audit:** `0` dynamic allocation calls (`malloc`/`calloc`/`realloc`/`free`) and `0` blocking delays across all C99 firmware modules.
- **Measured x86_64 `.a` Object Text Footprint (`size.exe --totals`):** `92,156 bytes` (`0x167fc` bytes `.text`, `0` static `.data`, `0` static `.bss`) across `core`, `drivers`, `sensors`, `estimator`, `control`, `flight_modes`, and `navigation`. **RV32IM compiled size and WCET remain unmeasured until Phase 7.**

---

## 5. Independent Review Findings & Known Limitations

1. **Touchdown Shock vs AHRS Accel Gate (`vp_autopilot_sil_api.c`):** Default `vp_ahrs_default_config()` uses `[0.5g, 1.5g]` (`accel_gate_max_mps2`). In closed-loop 6-DOF flight, `TWR=2.0` full-throttle takeoff exceeds `1.5g` and ground spring impact reaches `~3.6g`, which triggered transient `VP_EST_STATE_DEGRADED` -> `!vp_ahrs_is_healthy()` -> `VP_FM_EMERGENCY_STOP` in `vp_mode_mgr`. `vp_autopilot_sil_api.c` configures `[0.20g, 4.50g]` while keeping `vp_ahrs_default_config()` unchanged for `test_estimator.c`. Bench drop/vibration testing on ARIES v3 must characterize hardware accel gating.
2. **Zero-`dt` `vp_land_step` Calls:** Calling `vp_land_step` twice with identical `now_us` yields `dt_s = 0.0f` (`VP_OK` no-op on descent integrator); duplicate timestamps inside flight control are still rejected downstream by `vp_pid_update_ts` (`VP_ERR_TIMEOUT`).
3. **Plant Physics vs Real Airframe:** `VehicleParams` (`1.5 kg`, `tau=40ms`, `0.020 ohm` ESR, rigid penalty ground) approximates a typical 4S quadrotor for desktop regression. It does **not** prove physical thrust curves, ESC calibration, prop-wash dynamics, or flight readiness.
4. **Yaw Hold Without Magnetometer Calibration:** `set_setpoint_ned(..., yaw_deg)` leaves `yaw_heading_hold = false` unless calibrated magnetometer fusion (`VP_YAW_AUTH_MAG_FUSED`) is verified active.
