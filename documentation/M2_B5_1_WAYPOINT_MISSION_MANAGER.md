# M2-B5.1 Autonomous Five-Waypoint Mission Manager

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 five-waypoint mission data model, upfront validator, progression state machine, dwell timer, and bounded setpoint generator under `firmware/navigation/mission/` ([vp_mission.h](../firmware/navigation/mission/vp_mission.h), [vp_mission.c](../firmware/navigation/mission/vp_mission.c)).  
**Scope Boundary:** Return-to-Home (RTL) execution, controlled landing trajectories, physical motor outputs, and ARIES v3 hardware drivers are **NOT** implemented in M2-B5.1 (deferred to M2-B5.2 / Phase 7). Desktop SIL passing does **not** prove real-world navigation accuracy.

---

## 1. Mission Data Model & Waypoint Representation

Fixed-size zero-heap storage (`VP_MISSION_MAX_WAYPOINTS = 5U`):
- **`vp_waypoint_t`:**
  - `lat_deg`, `lon_deg` (`double`): WGS-84 coordinates (`lat in [-89.5, 89.5]`, `lon in [-180, 180]`)
  - `rel_alt_m` (`float`): Relative target altitude **+Up** above home origin (`[1.0, 120.0] m`)
  - `acceptance_radius_m` (`float`): Horizontal acceptance cylinder radius (`[0.5, 20.0] m`)
  - `max_speed_mps` (`float`): Maximum horizontal leg approach speed (`(0, 5.0] m/s`)
  - `dwell_ms` (`uint32_t`): Continuous hover hold duration inside acceptance zone (`<= 60000 ms`; NIDAR rulebook requires `5000 ms`)
  - `valid` (`bool`): Explicit slot validity guard
- **`vp_mission_t` & `vp_mission_report_t`:** Holds `mission_id`, `waypoint_count`, `waypoints[5]`, `validated` flag, `state`, `last_error` (`vp_mission_err_t`), `current_index`, `completed_count`, `progress_pct`, `dist_to_wp_horiz_m`, `dist_to_wp_vert_m`, `dwell_elapsed_ms`, and `outer_sp`.

---

## 2. Upfront Mission Validation Rules (`vp_mission_load_and_validate`)

Validates the full mission before execution starts and **never** silently clamps or modifies invalid fields:
1. Count strictly `1 <= waypoint_count <= 5`.
2. Home origin initialized in `vp_gnss_proc_t` (`origin_set == true`).
3. Every active waypoint has `valid == true`, finite coordinate/scalar fields, and valid `lat/lon`.
4. Relative altitude, acceptance radius, approach speed, and dwell time satisfy `vp_mission_config_t` limits.
5. `vp_gnss_geodetic_to_ned()` succeeds and horizontal distance from home satisfies `<= max_geofence_radius_m` (`1000.0 m` default).
6. Every pair of waypoints has 3D separation `>= min_wp_spacing_m` (`1.0 m` default) to catch accidental duplicates.

On validation pass, sets `mission_uploaded = true`, `mission_ready = true`, `home_valid = true`, and `autonomous_capable = true` cleanly on `vp_mode_mission_status_t`.

---

## 3. Execution State Machine & Setpoint Generation

```mermaid
stateDiagram-v2
    [*] --> VP_MISSION_EMPTY
    VP_MISSION_EMPTY --> VP_MISSION_VALIDATED : "load_and_validate() OK"
    VP_MISSION_EMPTY --> VP_MISSION_INVALID : "validation error"
    VP_MISSION_VALIDATED --> VP_MISSION_RUNNING : "start() + AUTONOMOUS"
    VP_MISSION_RUNNING --> VP_MISSION_DWELLING : "in 3D accept zone"
    VP_MISSION_DWELLING --> VP_MISSION_RUNNING : "advance next WP / left zone"
    VP_MISSION_DWELLING --> VP_MISSION_COMPLETED : "final WP dwell done"
    VP_MISSION_RUNNING --> VP_MISSION_PAUSED : "pause()"
    VP_MISSION_DWELLING --> VP_MISSION_PAUSED : "pause()"
    VP_MISSION_PAUSED --> VP_MISSION_RUNNING : "resume()"
    VP_MISSION_COMPLETED --> VP_MISSION_RUNNING : "explicit restart()"
    VP_MISSION_RUNNING --> VP_MISSION_ABORTED : "abort() / Safety Fault"
    VP_MISSION_DWELLING --> VP_MISSION_ABORTED : "abort() / Safety Fault"
    VP_MISSION_PAUSED --> VP_MISSION_ABORTED : "abort() / Safety Fault"
```

- **Setpoint Generation:** A speed-limited carrot `ref_pos_ned_m` starts at the craft's current position on leg start and advances toward `wp_ned_m[current_index]` at `<= wp->max_speed_mps` (bounded ahead of actual craft position by `2.0 * max_speed_mps` lookahead) while commanding `desired_alt_m = wp->rel_alt_m` into `vp_mode_mgr->active_sp`.
- **Waypoint Acceptance & Dwell:** Requires BOTH `dist_horiz <= wp->acceptance_radius_m` AND `dist_vert <= vert_accept_tol_m` (`1.5 m`). Leaving the zone resets `dwell_elapsed_ms` to `0` so continuous dwell inside tolerance is enforced before advancing.
- **No Auto-Resume After Abort:** `vp_mission_resume()` and `vp_mission_restart()` explicitly reject `VP_MISSION_ABORTED`; re-execution requires fresh `vp_mission_load_and_validate()`.

---

## 4. Failure Handling & Safety Integration

- Executes exclusively when `mode_mgr->status.active_mode == VP_FM_AUTONOMOUS` and delegates actuator/loop execution to `vp_mode_mgr_step()` (retaining M1 safety priority).
- **GNSS Loss / Stale Navigation:** Stops mission progression immediately and clears `mission_ready`, prompting `vp_mode_mgr_step()` to demote `AUTONOMOUS -> VP_FM_DEGRADED` (`ALT_HOLD` leveled).
- **GNSS Discontinuity Glitch (`discontinuity_detected`):** Freezes carrot & dwell timers cleanly on affected ticks (`VP_MERR_COORD`) so position jumps never cause false waypoint acceptance.
- **IMU / Attitude / Watchdog / E-STOP:** Immediately calls `vp_mission_abort()`, locks `VP_MISSION_ABORTED`, propagates into M2-B4.3 `VP_FM_EMERGENCY_STOP`, resets all PIDs, and enforces `1000 us` M1 HAL PWM lockout.

---

## 5. SIL Simulation Results & Test Counts

Executed in [test_mission.c](../tests/unit/test_mission.c) across all 16 deterministic scenarios against a closed-loop 250 Hz 3D SIL quadrotor plant (`vp_ahrs` + `vp_nav_est` + `vp_flight_loop` + `vp_mode_mgr` + `vp_mission_mgr` + `vp_safety`):
- Validation failures (0/6 WPs, missing home, NaN/out-of-range lat/lon, alt/radius/speed/dwell limits, duplicate WPs, >1000 m geofence boundary).
- Full 5-waypoint square+altitude circuit (`[8,0,-10] -> [8,8,-12] -> [0,8,-12] -> [-6,4,-9] -> [0,0,-8]`) with dwell, mid-leg pause & resume, completion (`100%`, `< 0.8 m` horizontal & `< 0.6 m` vertical final error), and clean post-completion restart.
- Altitude-deviation hold gating, GNSS discontinuity freeze, GNSS loss -> `DEGRADED`, manual abort restart block, and `EMERGENCY_STOP` abort + `1000 us` lockout.

**Verified Totals (`x86_64` SIL):**
- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings under `-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- **CTest (`ctest --test-dir build-sim -V`):** **12/12 PASSED (`55758` total assertions, `0` failed)** (`test_mission`: **5182 assertions, 0 failed**).
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.
- **Host Object Size:** `vp_mission.c.obj` (`text=7016, data=0, bss=0`), `libvegapilot_navigation.a` (`9470` B).

---

## 6. Known Limitations & Hardware Validation Requirements

- **Limitations:** Return-to-Home (`RTL`) and controlled autonomous `LAND` executors are deferred to M2-B5.2; carrot lookahead assumes moderate wind disturbances without cross-track integral wind compensation. `RV32IM` timing is unmeasured.
- **Hardware Validation (Phase 7):** Verify full 5-waypoint mission with NIDAR-mandated `5000 ms` dwell, telemetry upload/progress reporting, and live GNSS/barometer variance in calm outdoor flight tests after bench validation.
