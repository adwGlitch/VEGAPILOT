# M2-B4.2 Altitude & Position Control Foundation

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 normalized thrust allocation, altitude/vertical-velocity PIDs, horizontal NED position/velocity PIDs, NED-to-attitude transform, and outer flight-loop state gating under `firmware/control/` ([vp_thrust_alloc.h](../firmware/control/vp_thrust_alloc.h), [vp_thrust_alloc.c](../firmware/control/vp_thrust_alloc.c), [vp_alt_ctl.h](../firmware/control/vp_alt_ctl.h), [vp_alt_ctl.c](../firmware/control/vp_alt_ctl.c), [vp_pos_ctl.h](../firmware/control/vp_pos_ctl.h), [vp_pos_ctl.c](../firmware/control/vp_pos_ctl.c)).  
**Scope Boundary:** Autonomous waypoint navigation, RTL, Safe Land state sequences, and ARIES v3 hardware peripheral drivers are **NOT** implemented in M2-B4.2. Desktop SIL results do **not** prove physical airframe stability or RV32IM timing compliance.

---

## 1. Controller Architecture

```text
  desired_pos_ned[0..1] ──▶ vp_pos_ctl_step() ──▶ (roll_deg, pitch_deg) ──┐
                                  ▲                                        ▼
  M2-B3 vp_nav_state_t ───────────┼─▶ vp_alt_ctl_step() ──▶ thrust_norm ──▶ vp_cascaded_ctl_step() ──▶ vp_mixer_quad_x()
                                                                                  ▲
                                                                           M1 vp_safety_ctx_t
```

- **Vertical Loop (`vp_alt_ctl`):** Cascaded `alt_pid` (`altitude_m` Up $\to$ `desired_climb_mps` Up) driving `vvel_pid` (`vertical_vel_mps` Up $\to \Delta u_{\text{thrust}}$) added to baseline `hover_thrust_norm` and validated by `vp_thrust_allocate()`.
- **Horizontal Loop (`vp_pos_ctl`):** Independent `N` and `E` outer position P-loops driving inner `N` and `E` velocity PIDs (`desired_vel_ned_mps` $\to$ `desired_accel_ned_mps2`), transformed across current heading $\psi$ into bounded Body `FRD` `(roll_deg, pitch_deg)` inside `vp_att_setpoint_t`.
- **Combined Loop (`vp_flight_loop_step`):** Coordinates mode states, feeds normalized `thrust.norm` and `att_sp` into M2-B4.1 `vp_cascaded_ctl_step()`, and resets all outer/inner PIDs cleanly on disarm or faults.

---

## 2. Mathematical Equations & NED Transformations

1. **Vertical Control Law:**
   $$\dot{h}_{\text{des}} = \text{clamp}\!\left(\text{PID}_{\text{alt}}(h_{\text{des}}, h),\; -v_{\text{desc},\max},\; +v_{\text{climb},\max}\right)$$
   $$u_{\text{req}} = u_{\text{hover}} + \text{PID}_{v_z}(\dot{h}_{\text{des}}, \dot{h}), \qquad u_{\text{alloc}} = \text{vp\_thrust\_allocate}(u_{\text{req}}) \in [u_{\min}, u_{\max}]$$
2. **Horizontal NED Control Law & Radial Limiters:**
   - Position loop outputs $[v_{N,\text{des}}, v_{E,\text{des}}]^T$, radially scaled such that $\|\mathbf{v}_{xy,\text{des}}\| \le v_{h,\max}$.
   - Velocity loop outputs $[a_{N,\text{des}}, a_{E,\text{des}}]^T$, radially scaled such that $\|\mathbf{a}_{xy,\text{des}}\| \le \min(a_{h,\max},\; g\tan\phi_{\max})$.
3. **Yaw-Aligned `NED` Acceleration $\to$ Body `FRD` Attitude (`vp_pos_accel_ned_to_attitude_deg`):**
   Rotate horizontal world acceleration by current yaw $\psi$:
   $$a_{\text{fwd}} = a_N \cos\psi + a_E \sin\psi, \qquad a_{\text{right}} = -a_N \sin\psi + a_E \cos\psi$$
   Invert $R_y(\theta) R_x(\phi)[0, 0, -c]^T = [a_{\text{fwd}}, a_{\text{right}}, -g]^T$ cleanly across all valid tilt angles:
   $$\theta^{\text{des}} = -\text{atan2}(a_{\text{fwd}},\; g) \quad (\text{+Fwd accel} \implies \text{nose down})$$
   $$\phi^{\text{des}} = +\text{atan2}\!\left(a_{\text{right}},\; \sqrt{a_{\text{fwd}}^2 + g^2}\right) \quad (\text{+Right accel} \implies \text{right wing down})$$
   Clamped strictly inside $[-\phi_{\max}, +\phi_{\max}]$.

---

## 3. Setpoint Limits, Thrust Interface & Saturation Handling

| Parameter | Default Value | Enforced Limit / Contract |
| :--- | :--- | :--- |
| `max_climb_mps` / `max_descent_mps` | `3.0` / `2.0 m/s` | Asymmetric climb/descent rate bounds |
| `thrust.min` / `max` / `hover` | `0.08` / `0.90` / `0.50` | Strictly normalized; reserves `0.10` mixer headroom; disarmed = `0.0` |
| `max_horiz_speed_mps` | `3.8 m/s` | Circular NED speed ceiling |
| `max_horiz_accel_mps2` / `max_tilt_deg` | `4.5 m/s^2` / `25.0 deg` | Combined radial accel & tilt cone (well below M1 `65 deg` limit) |

- **Anti-Windup & Saturation:** Inner `vvel_pid` (`[-0.45, +0.50]`) and `vel_pid` (`[-5.0, +5.0]`) use clamping + conditional-integration anti-windup from `vp_pid`. `vp_thrust_allocate()` flags `saturated = true` at `[0.08, 0.90]`, enforces M1 `vp_safety_motors_allowed(safety)`, and never computes ESC microseconds or calls HAL PWM directly.

---

## 4. Control Modes & Sensor Failure Behavior

Supported states (`vp_outer_state_t`):
- `VP_OUTER_STATE_DISABLED`: Disarmed or requested `DISABLED`; all outer/inner PIDs reset, thrust = `0.0f` (`valid = false`, `authorized = false`), mixer locked to `1000 us`.
- `VP_OUTER_STATE_MANUAL`: Direct `manual_att` + `vp_thrust_allocate(manual_throttle)` (requires healthy AHRS & fresh IMU).
- `VP_OUTER_STATE_ALT_HOLD`: Active vertical alt/climb controller + manual roll/pitch/yaw setpoints.
- `VP_OUTER_STATE_POS_HOLD`: Active vertical + horizontal NED controllers. Allowed **only** when `nav->pos_valid && nav->vel_valid && nav->alt_valid && nav->attitude_healthy && nav->gnss_fresh` (if not fresh, degrades!).
- `VP_OUTER_STATE_DEGRADED`:
  - **GNSS Loss:** Never silently claims healthy `POS_HOLD`. On `!nav->pos_valid || !nav->vel_valid`, resets `pos_pid`/`vel_pid`, zeroes desired roll/pitch setpoints (`0 deg` level), sets `horiz_ctl_active = false`, and falls back to altitude hold if `nav->alt_valid` holds.
  - **Barometer Loss with GNSS Alt:** Marks `degraded = true`; falls closed into `FAULT` immediately on `!nav->alt_valid` or when `require_baro_fresh == true`.
- `VP_OUTER_STATE_FAULT`: Invalid attitude, stale navigation state, `VP_NAV_STATE_FAULT`, or M1 `EMERGENCY_STOP`; resets all loops cleanly and forces `1000 us` disarmed mixer output.

---

## 5. SIL Simulation Results & Verified Test Counts

Tested in [test_alt_pos_control.c](../tests/unit/test_alt_pos_control.c) using a closed-loop 250 Hz 3D quadrotor plant coupled with M2-B2 `vp_ahrs`, M2-B3 `vp_nav_est` (`50 Hz` `vp_baro_proc` + `10 Hz` `vp_gnss_proc`), M2-B4.1 `vp_cascaded_ctl`, M1 `vp_safety`, `vp_mixer_quad_x`, and `vp_hal_sim`:
- **Vertical:** `0 -> +10 -> +18 -> +8 m` step/climb/descent settled within `< 0.4 m` with `< 20%` overshoot; `+1.5 m/s^2` vertical disturbance + `±0.25 m` baro noise held `< 0.5 m` error; `+80 m` step exercised `thrust.saturated` at `0.90` cleanly without integral windup; baro loss degraded safely via GNSS alt until dual-loss triggered `VP_OUTER_STATE_FAULT` & `1000 us`.
- **Horizontal:** `[+12 m N, +10 m E]` at rotated heading `yaw = +45 deg` settled `< 0.4 m` respecting `25 deg` max tilt; `+1.0 m/s^2` East gust + `±0.6 m` GNSS jitter held `< 0.7 m`; sustained GNSS dropout reset horizontal PIDs cleanly to `VP_OUTER_STATE_DEGRADED` (`roll=0, pitch=0`) while preserving `alt_ctl_active`; GNSS restoration re-acquired `VP_OUTER_STATE_POS_HOLD` (`< 0.5 m`); invalid attitude and `EMERGENCY_STOP` reset all PIDs and locked HAL PWM to `1000 us`.

**Verified Totals (`x86_64` SIL):**
- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings under `-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- **CTest (`ctest --test-dir build-sim -V`):** **10/10 PASSED (`50495` total assertions, `0` failed)**:
  - `test_scheduler`: 59 | `test_mixer`: 42 | `test_arming`: 54 | `test_hal_sim`: 39 | `test_sensor_drivers`: 78 | `test_sensor_processing`: 147 | `test_estimator`: 5432 | `test_nav_estimator`: 7080 | `test_control`: 7312 | **`test_alt_pos_control`: 30252**.
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.
- **Static Host Sizes (`build-sim/libvegapilot_control.a` = `31032` B):** `vp_thrust_alloc.c.obj` (`text=616`), `vp_alt_ctl.c.obj` (`text=2036`), `vp_pos_ctl.c.obj` (`text=6684`), plus M2-B4.1 objects (`data=0, bss=0`).

---

## 6. Known Limitations & Hardware Validation Requirements

- **Limitations:** Simulation uses a simplified linear hover-centered thrust model and point-mass drag without rotor inflow/ground-effect nonlinearity, wind-drag feedforward, or battery-voltage thrust droop compensation. `RV32IM` soft-float execution cycles are unmeasured.
- **Hardware Validation Requirements (Phase 7):**
  1. Characterize actual hover throttle percentage vs 4S battery voltage on the physical NIDAR frame to calibrate `hover_thrust_norm`.
  2. Perform supervised tethered `ALT_HOLD` then `POS_HOLD` tuning in calm outdoor air after prop-free mixer verification and RV32IM timing profiling.
