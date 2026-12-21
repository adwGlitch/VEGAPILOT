# M2-B4.3 Flight Mode Manager & Supervisory Control

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 flight-mode manager and supervisory coordinator under `firmware/flight_modes/` ([vp_mode_manager.h](../firmware/flight_modes/vp_mode_manager.h), [vp_mode_manager.c](../firmware/flight_modes/vp_mode_manager.c)).  
**Architecture Boundary:** M1 `vp_safety_ctx_t` retains sole authority over arming state and motor authorization; M2-B4.3 coordinates controller activation, preconditions, bumpless setpoint ownership, and failsafe priority arbitration without duplicating control or safety algorithms. Waypoint navigation, RTL, and autonomous landing trajectory executors belong to **M2-B5** (`rtl_capable = false`, `land_capable = false`, `autonomous_capable = false` by default).

---

## 1. Flight Mode Definitions & Transition Diagram

| Mode ID | Setpoint Owner | Underlying Controller Request | Summary |
| :--- | :--- | :--- | :--- |
| `VP_FM_DISARMED` | `VP_SP_OWNER_NONE` | `VP_OUTER_REQ_DISABLED` | Safe disarmed baseline (`1000 us` locked) |
| `VP_FM_MANUAL` | `VP_SP_OWNER_RC_MANUAL` | `VP_OUTER_REQ_MANUAL` | Pilot attitude + normalized throttle |
| `VP_FM_ALTITUDE_HOLD` | `VP_SP_OWNER_ALT_CTL` | `VP_OUTER_REQ_ALT_HOLD` | Vertical alt/climb loop + pilot attitude |
| `VP_FM_POSITION_HOLD` | `VP_SP_OWNER_POS_CTL` | `VP_OUTER_REQ_POS_HOLD` | Vertical + horizontal NED hold |
| `VP_FM_AUTONOMOUS` | `VP_SP_OWNER_MISSION` | `VP_OUTER_REQ_POS_HOLD` *(pending M2-B5)* | Mission eligibility gated mode |
| `VP_FM_RETURN_TO_HOME` | `VP_SP_OWNER_FAILSAFE` | `VP_OUTER_REQ_DISABLED` *(pending M2-B5)* | Supervisory RTL target state |
| `VP_FM_LAND` | `VP_SP_OWNER_FAILSAFE` | `VP_OUTER_REQ_DISABLED` *(pending M2-B5)* | Supervisory Auto Land target state |
| `VP_FM_DEGRADED` | `VP_SP_OWNER_ALT_CTL` / `NONE` | `ALT_HOLD` (level) or `DISABLED` | GNSS/Baro contingency mode |
| `VP_FM_EMERGENCY_STOP` | `VP_SP_OWNER_NONE` | `VP_OUTER_REQ_DISABLED` | Terminal failsafe lock (`1000 us`) |

```mermaid
stateDiagram-v2
    [*] --> VP_FM_DISARMED
    VP_FM_DISARMED --> VP_FM_MANUAL : "ARMED + RC + IMU + AHRS"
    VP_FM_MANUAL --> VP_FM_ALTITUDE_HOLD : "nav.alt_valid + baro"
    VP_FM_ALTITUDE_HOLD --> VP_FM_POSITION_HOLD : "nav.pos/vel + 3D GNSS"
    VP_FM_POSITION_HOLD --> VP_FM_AUTONOMOUS : "mission_ready + M2-B5 cap"
    VP_FM_POSITION_HOLD --> VP_FM_DEGRADED : "GNSS loss (alt_valid)"
    VP_FM_AUTONOMOUS --> VP_FM_DEGRADED : "GNSS or mission loss"
    VP_FM_ALTITUDE_HOLD --> VP_FM_DEGRADED : "Baro/Alt loss"
    VP_FM_DEGRADED --> VP_FM_MANUAL : "User request (RC + AHRS)"
    VP_FM_MANUAL --> VP_FM_EMERGENCY_STOP : "IMU/Att/Watchdog/Abort"
    VP_FM_ALTITUDE_HOLD --> VP_FM_EMERGENCY_STOP : "IMU/Att/Watchdog/Abort"
    VP_FM_POSITION_HOLD --> VP_FM_EMERGENCY_STOP : "IMU/Att/Watchdog/Abort"
    VP_FM_AUTONOMOUS --> VP_FM_EMERGENCY_STOP : "IMU/Att/Watchdog/Abort"
    VP_FM_DEGRADED --> VP_FM_EMERGENCY_STOP : "IMU/Att/Watchdog/Abort"
    VP_FM_EMERGENCY_STOP --> VP_FM_DISARMED : "Landed + M1 clear"
```

---

## 2. Mode Preconditions & Bumpless Ownership

Before `vp_mode_mgr_request()` accepts any transition:
- **`MANUAL`:** `ARMED`, controller initialized, `RC` link fresh, `IMU` fresh, `AHRS` healthy, battery above critical (`!batt_crit_or_fault`), `!watchdog`, `!estop`.
- **`ALTITUDE_HOLD`:** All `MANUAL` checks + valid navigation `alt_valid` + fresh barometer (`require_baro_to_enter_alt`). Seeds `desired_alt_m = nav->altitude_m` cleanly on entry.
- **`POSITION_HOLD`:** All `ALTITUDE_HOLD` checks + valid `nav->pos_valid`, `nav->vel_valid`, fresh 3D GNSS (`satellites >= 6`, `hdop <= 3.0`). Seeds `desired_pos_ned_m = nav->pos_ned_m[0..1]`.
- **`AUTONOMOUS` / `RETURN_TO_HOME` / `LAND`:** Rejects with `VP_MODE_REASON_MISSION_UNREADY` or `VP_MODE_REASON_UNIMPLEMENTED_CAP` unless mission/home/GNSS preconditions and M2-B5 capability flags hold.
- **Rejected Transitions:** Never mutate active mode or ownership; record failed `vp_mode_event_t` in static 16-entry circular buffer and store `last_reject_reason`.
- **Deactivation Reset:** Leaving `POSITION_HOLD` / `AUTONOMOUS` for `ALTITUDE_HOLD`, `DEGRADED`, or `MANUAL` resets `vp_pos_ctl`; entering `MANUAL`, `DISARMED`, or `EMERGENCY_STOP` resets deactivated outer/inner PID integrators.

---

## 3. Failsafe Priority Hierarchy (Highest -> Lowest)

1. **Priority 1 — Emergency Stop (`VP_FM_EMERGENCY_STOP`):** Watchdog trip, `IMU_FAULT`, `ATTITUDE_FAULT`, `ATTITUDE_LIMIT`, `!ahrs_healthy`, or `EMERGENCY_STOP` request. Overrides every mode, disables controllers (`VP_OUTER_REQ_DISABLED`), resets all loops, locks `1000 us`. Requires `landed == true` + M1 `vp_safety_clear_emergency_stop()` before returning to `VP_FM_DISARMED`.
2. **Priority 2 — Recoverable Failsafes (RC Loss, Critical Battery / Battery Fault):** Delegates arm/motor authorization to M1 `vp_safety_ctx_t`; while M2-B5 RTL/Auto-Land trajectories are absent (`!rtl_capable && !land_capable`), never fakes autonomous recovery and selects fail-closed `VP_OUTER_REQ_DISABLED` (`1000 us`).
3. **Priority 3 — Non-Armed States:** Locks `VP_FM_DISARMED` and rejects armed flight mode requests (`VP_ERR_SAFETY_LOCK`).
4. **Priority 4 — GNSS Loss (`!pos_valid || !gnss_fresh`):** Immediately demotes `POSITION_HOLD`, `AUTONOMOUS`, or `RETURN_TO_HOME` to `VP_FM_DEGRADED`, resetting horizontal PIDs and commanding level attitude (`roll=0, pitch=0`) under `ALT_HOLD` while `alt_valid` holds.
5. **Priority 5 — Barometer / Total Altitude Loss:** Transient `!baro_fresh` with `alt_valid` flags `VP_FM_DEGRADED`; total `!alt_valid` forces fail-closed `VP_OUTER_REQ_DISABLED` (`VP_ERR_STATE`) without silently jumping to manual throttle.
6. **Priority 6 — Valid Operator Requests:** Applied with bumpless setpoint transfer and event logging.

---

## 4. Test Scenarios & Verified Results

Implemented in [test_flight_modes.c](../tests/unit/test_flight_modes.c) covering all 17 verification scenarios:
- Disarmed lockout & mode rejection; `MANUAL -> ALTITUDE_HOLD -> POSITION_HOLD` bumpless seeding; `AUTONOMOUS` / `RTL` / `LAND` unready & capability rejection; eligibility transition; PID integrator reset on downgrade; ring event logging.
- GNSS loss in `AUTONOMOUS` -> immediate `DEGRADED`; total barometer/alt loss -> fail-closed `DISABLED` (`1000 us`); RC loss failsafe override; critical `12.8 V` battery fault lockout; IMU/Attitude/Watchdog `EMERGENCY_STOP` override; airborne clear lockout -> landed clear back to `VP_FM_DISARMED`.

**Verified Totals (`x86_64` SIL):**
- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings).
- **CTest (`ctest --test-dir build-sim -V`):** **11/11 PASSED (`50576` total assertions, `0` failed)** (`test_flight_modes`: **81 assertions, 0 failed**).
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.
- **Host Object Size:** `vp_mode_manager.c.obj` (`text=5756, data=0, bss=0`), `libvegapilot_flight_modes.a` (`8364` B).

---

## 5. Known Limitations

1. `VP_FM_AUTONOMOUS`, `VP_FM_RETURN_TO_HOME`, and `VP_FM_LAND` enforce preconditions and eligibility only; trajectory execution belongs to **M2-B5** (`firmware/navigation/`).
2. RC mode-switch hardware debouncing/channel mapping is deferred until physical RC receiver driver selection (`Phase 7`).
3. `RV32IM` execution latency is unmeasured on desktop SIL.
