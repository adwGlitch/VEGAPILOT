# M2-B4.1 Cascaded Rate & Attitude Control Foundation

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 PID foundation, inner angular-rate controllers, outer attitude controllers, and safety-gated Quad-X mixer integration under `firmware/control/` ([vp_pid.h](../firmware/control/vp_pid.h), [vp_pid.c](../firmware/control/vp_pid.c), [vp_rate_ctl.h](../firmware/control/vp_rate_ctl.h), [vp_rate_ctl.c](../firmware/control/vp_rate_ctl.c), [vp_att_ctl.h](../firmware/control/vp_att_ctl.h), [vp_att_ctl.c](../firmware/control/vp_att_ctl.c)).  
**Scope Boundary:** Altitude control, position control, autonomous waypoint navigation, RTL, and physical ARIES v3 peripheral drivers are **NOT** implemented in M2-B4.1. Host SIL success does **not** establish real-world flight stability or RV32IM timing compliance.

---

## 1. Control Architecture

```text
  sp (roll/pitch/yaw) ─▶ vp_att_ctl_step() ─▶ desired_rate_rps[3] (rad/s)
        ▲                                              │
   M2-B2 vp_ahrs_t                                     ▼
  (attitude + yaw_auth)                     vp_rate_ctl_step() ─▶ norm_cmd[3] in [-1, 1]
                                                       ▲                     │
                                              vp_imu_sample_t                ▼
                                            (gyro_rps, ts)          vp_mixer_quad_x()
                                                                    (gated by vp_safety)
```

- **Outer Loop (`vp_att_ctl`):** Proportional attitude error controller with shortest-arc wrapping (`(-180, +180] deg`), bounded target tilt (`<= max_tilt_deg`), and explicit yaw authority enforcement (`VP_YAW_AUTH_MAG_FUSED` vs `VP_YAW_AUTH_RELATIVE_GYRO`). Produces bounded desired body angular rates in $\text{rad/s}$.
- **Inner Loop (`vp_rate_ctl`):** Three independent PID controllers (`Roll`, `Pitch`, `Yaw` in Body `FRD`) operating on desired vs gyroscope $\text{rad/s}$ rates and timestamp-derived $\Delta t$, outputting strictly normalized commands $u \in [-1.0, +1.0]$.
- **Actuator Separation:** Normalized controller commands `norm_cmd[3]` remain strictly distinct from ESC microseconds `motors_out->pwm_us` (`[1050, 2000] us` armed, `1000 us` disarmed). Physical motor writes still require M1 HAL `vp_hal_pwm_is_authorized()`.

---

## 2. PID Equations, Anti-Windup & Derivative Filtering

1. **Discrete Control Law (`vp_pid_update_dt` / `vp_pid_update_ts`):**
   Given setpoint $r_k$, measurement $y_k$, error $e_k = r_k - y_k$, and rollover-safe interval $\Delta t = (t_k - t_{k-1}) \times 10^{-6}\text{ s}$:
   - $P_k = K_p e_k$
   - **Derivative-on-Measurement (default `derivative_on_measurement = true`):** Prevents setpoint-step derivative kick:
     $$D_{\text{raw}, k} = -\frac{y_k - y_{k-1}}{\Delta t}$$
   - **Derivative Filtering:** When `d_lpf_cutoff_hz > 0`, $D_{\text{raw}, k}$ passes through M2-B1 `vp_lpf_apply_dt()` (`1st-order backward-Euler RC LPF`), then $D_k = K_d\, D_{\text{filt}, k}$.
   - **Integral with Clamping + Conditional Anti-Windup:**
     $$I_{\text{cand}} = \text{clamp}\!\left(I_{k-1} + K_i e_k \Delta t,\; I_{\min},\; I_{\max}\right)$$
     If unsaturated sum $u_{\text{raw}} = P_k + I_{\text{cand}} + D_k$ exceeds $u_{\max}$ with $e_k > 0$, or falls below $u_{\min}$ with $e_k < 0$, integration freezes ($I_k = I_{k-1}$). Upon sign reversal of $e_k$, $I_k$ unwinds immediately.
   - Final output $u_k = \text{clamp}(P_k + I_k + D_k,\; u_{\min},\; u_{\max})$.

2. **Default & SIL Gain Configurations:**
   - Outer `vp_att_ctl_default_config()`: `kp_roll = 4.5f`, `kp_pitch = 4.5f`, `kp_yaw = 2.5f` $\text{s}^{-1}$; `max_tilt_deg = 35.0f` (`<= 55 deg` limit, below M1 `VP_MAX_SAFE_TILT_DEG = 65 deg`); `max_rate_rps = {4.0, 4.0, 2.5} rad/s`; `allow_relative_yaw_hold = false`.
   - Inner `vp_rate_ctl_default_config()`: Roll/Pitch `{kp=0.18, ki=0.15, kd=0.004, i_lim=±0.30, d_lpf=35 Hz}`, Yaw `{kp=0.25, ki=0.10, kd=0.0, i_lim=±0.25}`. (SIL plant test uses `{0.35, 0.50, 0.012}` roll/pitch and `{0.45, 0.65, 0.0}` yaw for rigid-body torque gain `{28, 28, 18} rad/s^2`).

---

## 3. Coordinate Conventions & Yaw Authority

- **Body Frame (`FRD`):** `+X` Roll (Right Wing Down), `+Y` Pitch (Nose Up), `+Z` Yaw (Nose Clockwise from above). Matched identically to `vp_mixer_quad_x()`:
  - `+roll_cmd` raises Left motors (`m1, m2`) and lowers Right motors (`m0, m3`).
  - `+pitch_cmd` raises Front motors (`m0, m2`) and lowers Rear motors (`m1, m3`).
  - `+yaw_cmd` raises CCW motors (`m0, m1`) and lowers CW motors (`m2, m3`).
- **Explicit Yaw Authority:** When `yaw_heading_hold == true` and `allow_relative_yaw_hold == false`, heading control is enabled **only** if `ahrs->health.yaw_authority == VP_YAW_AUTH_MAG_FUSED` (`absolute_heading_active = true`). Under IMU-only relative yaw (`VP_YAW_AUTH_RELATIVE_GYRO`), `absolute_heading_active` is strictly `false` and the controller degrades safely to bounded `yaw_rate_rps`.

---

## 4. Safety Integration (`vp_cascaded_ctl_step`)

1. Rejects non-finite setpoints, rates, throttle, or non-finite IMU `accel_mps2` / `gyro_rps` (`VP_ERR_NAN`), stale IMU/attitude (`VP_ERR_TIMEOUT` / `VP_ERR_STATE`), and uninitialized calls.
2. Enforces M1 `vp_safety_motors_allowed(safety)` prior to mixing: if not `VP_ARM_ARMED` (e.g., `DISARMED`, `FAILSAFE_ACTIVE`, `EMERGENCY_STOP`), resets all outer/inner PID integrators and filters cleanly (`vp_cascaded_ctl_reset`) and forces `vp_mixer_output_disarmed(motors_out)` (`norm = 0.0f`, `pwm_us = 1000`).

---

## 5. SIL Simulation Results & Test Counts

Executed in [test_control.c](../tests/unit/test_control.c) (14 scenarios on a discrete 250 Hz rigid-body rotational plant coupled with M2-B2 `vp_ahrs`, M1 `vp_safety`, `vp_mixer_quad_x`, and `vp_hal_sim`):
- **Roll Step (`0 -> +20 deg`):** Settling `< 1.0 s`, overshoot `< 15%` (`< 23 deg`), final error `< 0.25 deg`, verified Left > Right Quad-X polarity.
- **Pitch Step (`0 -> -15 -> +10 deg`):** Final tracking error `< 0.25 deg`, verified Rear > Front polarity.
- **Yaw-Rate Tracking (`+1.0 rad/s`):** Steady error `< 0.04 rad/s`, verified CCW > CW polarity.
- **Constant Torque Disturbance (`+1.5 rad/s^2` roll):** Attenuated to `< 0.35 deg` steady error.
- **Gyro Noise (`±0.06 rad/s`) & Gyro Bias (`+0.05/-0.04 rad/s`):** Bounded `< 1.0 deg` without control saturation.
- **Angle Wrapping (`+175 -> -175 deg`):** Wrapped shortest delta (`+10 deg`) cleanly clockwise; relative-yaw fallback verified (`absolute_heading_active = false`).
- **Saturation & Anti-Windup:** `+80 deg` clamped cleanly to `max_tilt_deg = 35.0f` (`±1.0 deg` settled), PID integral strictly `<= integral_max`.
- **Safety Propagation:** `NaN` IMU accel/gyro, stale attitude, mid-flight disarm, and `EMERGENCY_STOP` all reset PIDs and lock mixer & HAL PWM outputs to `1000 us`.

**Verified Totals (`x86_64` SIL):**
- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings).
- **CTest (`ctest --test-dir build-sim -V`):** **9/9 PASSED (`20243` total assertions, `0` failed)**:
  - `test_scheduler`: 59 | `test_mixer`: 42 | `test_arming`: 54 | `test_hal_sim`: 39 | `test_sensor_drivers`: 78 | `test_sensor_processing`: 147 | `test_estimator`: 5432 | `test_nav_estimator`: 7080 | **`test_control`: 7312**.
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.
- **Static Host Sizes (`build-sim/libvegapilot_control.a` = `15006` B):** `vp_pid.c.obj` (`text=2880`), `vp_rate_ctl.c.obj` (`text=2064`), `vp_att_ctl.c.obj` (`text=4332`), all `data=0, bss=0`.

---

## 6. Numerical Assumptions, Limitations & Hardware Validation Requirements

- **Assumptions:** Single-precision `float`; `fmodf`-based angle wrapping in `(-180, +180] deg` / `(-pi, +pi] rad`; `uint32_t` microsecond timestamps modulo $2^{32}$; zero heap allocation.
- **Limitations:** Tested against a simplified linear rigid-body rotational inertia model without ESC motor lag, thrust-torque coupling nonlinearity, battery voltage sag compensation, or airframe structural resonance. `RV32IM` timing is unmeasured.
- **Hardware Validation Requirements (Phase 7):**
  1. Perform **propeller-free** motor direction, Quad-X mixer sign, and stick/attitude response polarity verification on the physical frame.
  2. Measure `vp_cascaded_ctl_step` WCET on ARIES v3 @ 100 MHz (`RV32IM`) and tune rate PID/D-LPF parameters using real gyro noise spectra on a constrained thrust stand before untethered hover.
