# M2-B3 Navigation State Estimation Foundation

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 barometer processing, GNSS local-NED conversion, and complementary navigation state estimator under `firmware/estimator/` ([vp_baro_proc.h](../firmware/estimator/vp_baro_proc.h), [vp_baro_proc.c](../firmware/estimator/vp_baro_proc.c), [vp_gnss_proc.h](../firmware/estimator/vp_gnss_proc.h), [vp_gnss_proc.c](../firmware/estimator/vp_gnss_proc.c), [vp_nav_est.h](../firmware/estimator/vp_nav_est.h), [vp_nav_est.c](../firmware/estimator/vp_nav_est.c)).  
**Architecture Note:** This subsystem implements a deterministic **complementary navigation filter**, **NOT** an Extended Kalman Filter (EKF).  
**Scope Boundary:** PID controllers, altitude control, position control, waypoint navigation, RTL, and ARIES v3 physical peripheral drivers are **NOT** implemented in M2-B3. Desktop SIL success does **not** establish flight readiness or RV32IM timing validation.

---

## 1. Coordinate Conventions & State Representation

### Coordinate Conventions
- **Body Frame (`FRD`):** $+X$ Forward, $+Y$ Right, $+Z$ Down (inherited unchanged from M2-B2).
- **World / Navigation Frame (`NED`):** $+X$ North, $+Y$ East, $+Z$ Down.
- **Vertical Scalar Fields:** `altitude_m` and `vertical_vel_mps` are explicitly defined **positive Up** relative to home reference so control loops remain unambiguous:
  $$\text{altitude\_m} = -p_D, \qquad \text{vertical\_vel\_mps} = -v_D$$

### State Structure (`vp_nav_state_t`)
- Kinematics: `pos_ned_m[3]` (`m`), `vel_ned_mps[3]` (`m/s`), `altitude_m` (`m` Up), `vertical_vel_mps` (`m/s` Up)
- Attitude (from M2-B2 `vp_ahrs_t`): `attitude_q`, `attitude_euler`, `attitude_healthy`
- Validity & Freshness Flags: `pos_valid`, `vel_valid`, `alt_valid`, `imu_fresh`, `baro_fresh`, `gnss_fresh`
- Health Diagnostics (`vp_nav_health_t`): `state` (`UNINIT`, `INITIALIZING`, `HEALTHY`, `DEGRADED_NO_GNSS`, `DEGRADED_NO_BARO`, `DEGRADED_ATTITUDE`, `FAULT`), `healthy`, `sensor_disagreement`, `disagreement_baro_gnss_m`, `disagreement_pos_m`, `disagreement_vel_mps`, `baro_bias_est_m`, `accel_bias_ned_mps2[3]`

---

## 2. Barometer Processing (`vp_baro_proc`)

Does **not** assume any physical barometer IC model; operates strictly on abstract driver samples (`pressure_pa`, `temperature_c`, `timestamp_us`).

1. **Standard ISA Altitude Model (default, matches `vp_baro_sim`):**
   $$h_{\text{ISA}}(P, P_0) = 44330.0 \left(1 - \left(\frac{P}{P_0}\right)^{0.19029495}\right), \qquad h_{\text{rel}} = h_{\text{ISA}}(P) - h_{\text{ISA}}(P_{\text{ref}})$$
2. **Optional Hypsometric Temperature-Compensated Model (`use_temperature_compensation = true`):**
   $$h_{\text{rel}} = \frac{R_{\text{air}}\,(T_C + 273.15)}{g_0} \ln\!\left(\frac{P_{\text{ref}}}{P}\right) \qquad (R_{\text{air}} = 287.05287\;\text{J/(kg}\cdot\text{K)})$$
3. **Reference Pressure & Filtering:** Averages `ref_samples` valid readings (or accepts `vp_baro_proc_set_ref_pressure()`), rejects `NaN`/`Inf`, pressure outside `[30000, 120000] Pa`, temperature outside `[-55, +100] °C`, stale/non-monotonic timestamps, and step spikes `> max_step_jump_m`. Relative altitude and finite-difference climb rate are smoothed using M2-B1 `vp_lpf_apply_dt()`.

---

## 3. GNSS Processing & Geodetic Conversion (`vp_gnss_proc`)

1. **WGS-84 Tangent-Plane Local `NED` Approximation:**
   Given reference home origin $(\phi_0, \lambda_0, h_0)$ (where $a = 6378137.0\text{ m}$, $e^2 = 6.69437999014 \times 10^{-3}$):
   $$R_N(\phi_0) = \frac{a (1 - e^2)}{(1 - e^2 \sin^2\phi_0)^{3/2}}, \qquad R_M(\phi_0) = \frac{a}{\sqrt{1 - e^2 \sin^2\phi_0}}$$
   $$p_N = (\phi - \phi_0)_{\text{rad}}\, R_N(\phi_0), \qquad p_E = \text{wrap}(\lambda - \lambda_0)_{\text{rad}}\, R_M(\phi_0)\cos\phi_0, \qquad p_D = -(h - h_0)$$
   Lat/lon deltas use `double` precision prior to meter conversion to prevent single-precision quantization (~1.5 m at planetary scale).
2. **Valid Operating Region:** Enforces $|\phi_0| \le 89.5^\circ$ (tangent-plane polar avoidance) and horizontal distance `<= max_local_radius_m` (`10,000 m` default). Earth curvature vertical drop is $<0.08\text{ m}$ within a `1 km` NIDAR mission radius.
3. **Quality, Outage & Jump Detection:** Requires `valid == true`, `fix_type >= 3`, `satellites >= 6`, `0 < hdop <= 3.0`, valid freshness (`vp_safety_timestamp_fresh`), and continuous step motion $\|\Delta \mathbf{p}\| \le \text{max\_pos\_jump\_m} + v_{\max}\Delta t$. Teleports set `discontinuity_detected = true` and reject the corrupted fix cleanly without resetting trajectory truth.

---

## 4. Sensor-Fusion Architecture (`vp_nav_est`)

```text
  vp_imu_proc_step() ──▶ imu ──┐
                               ├──▶ vp_ahrs_step() ──▶ q_bn, attitude_euler
  vp_mag_read() ──────▶ mag ───┘          │
                                          ▼
  vp_baro_proc_step() ──▶ alt, v_z ──▶ vp_nav_est_step() ──▶ vp_nav_state_t
  vp_gnss_proc_step() ──▶ p_ned, v_ned ───┘
```

1. **Gravity Cancellation (Zero Double-Counting):**
   In `FRD`/`NED`, IMU accelerometer measures $\mathbf{f}_b = R(q)^T (\mathbf{a}_{\text{ned}} - [0, 0, +g]^T)$. Transforming back into `NED` and adding $[0, 0, +g]^T$ isolates true linear acceleration:
   $$\mathbf{a}_{\text{ned}} = R(q)\,\mathbf{f}_b + \begin{bmatrix} 0 \\ 0 \\ +g \end{bmatrix} - \mathbf{b}_{a,\text{ned}}$$
2. **Inertial Kinematics Propagation:**
   Using wraparound-safe $\Delta t = (t_k - t_{k-1}) \times 10^{-6}\text{ s}$ (`0 < dt_us <= max_dt_us`):
   $$\mathbf{p}_{k} = \mathbf{p}_{k-1} + \mathbf{v}_{k-1}\Delta t + \frac{1}{2}\mathbf{a}_{\text{ned}}\Delta t^2, \qquad \mathbf{v}_{k} = \mathbf{v}_{k-1} + \mathbf{a}_{\text{ned}}\Delta t$$
3. **Multi-Rate Complementary Corrections & Degradation Policy:**
   - Corrections apply strictly on **new sensor arrival** (`timestamp_us != last_*_sample_us`) with gains clamped by $\alpha = \text{clamp}(k_p \Delta t, 0, 0.8)$ for rate independence (`250 Hz` IMU vs `50 Hz` Baro vs `10 Hz` GNSS).
   - **Vertical:** Barometer drives fast vertical stability; slow atmospheric drift (`baro_bias_est_m`) is trimmed smoothly against GNSS altitude when residuals stay within `max_baro_gnss_disagree_m` (`4.0 m`). Exceeding the threshold flags `sensor_disagreement = true`.
   - **Horizontal:** GNSS position and velocity trim $\mathbf{p}_{xy}, \mathbf{v}_{xy}$ and bounded horizontal accel bias $\mathbf{b}_{a, xy}$.
   - **Fail-Closed & Outage Behavior:** Invalid/stale IMU or invalid M2-B2 attitude immediately sets `VP_NAV_STATE_FAULT` (`pos_valid = vel_valid = alt_valid = false`). GNSS dropout transitions to `VP_NAV_STATE_DEGRADED_NO_GNSS` within `gnss_dead_reckon_timeout_ms` (`1500 ms`), then sets `pos_valid = vel_valid = false` while keeping `alt_valid = true` via barometer; restoring valid GNSS recovers `VP_NAV_STATE_HEALTHY`.

---

## 5. Simulation Scenarios & Verified Host Test Results

Tested in [test_nav_estimator.c](../tests/unit/test_nav_estimator.c) using `vp_ahrs`, `vp_baro_proc`, `vp_gnss_proc`, and `vp_nav_est`:
1. Stationary tilted vehicle (`+15°` roll, `-10°` pitch): zero phantom gravity drift (`< 0.05 m`, `< 0.05 m/s`).
2. Constant horizontal velocity (`[4.0, -2.5, 0] m/s`): tracks within `< 0.2 m`, `< 0.1 m/s`.
3. Constant horizontal acceleration (`[1.5, -0.8, 0] m/s^2`): tracks within `< 0.25 m`, `< 0.15 m/s`.
4. Climb (`+2.0 m/s`) & descent (`-1.5 m/s`): tracks relative altitude (`-pos_ned_m[2]`) and `vertical_vel_mps` within `< 0.35 m` / `< 0.35 m/s`.
5. GNSS alternating `±1.2 m` noise: steady-state filtered position error `< 0.5 m`.
6. GNSS fix dropout (`< 3D`): degrades inside coast timeout -> fails closed past timeout -> recovers cleanly after restoration.
7. Slow barometer drift (`2.5 m`): trimmed via `baro_bias_est_m` -> altitude stays within `< 0.5 m`; large `+12 m` baro/GNSS conflict triggers `sensor_disagreement = true`.
8. Sudden GNSS position teleport (`+80 m`): rejected cleanly (`discontinuity_detected = true`), recovers on continuous fix.
9. `uint32_t` timestamp rollover (`0xFFFFD8F0U -> wrap`) & `NaN` IMU -> fail-closed `VP_NAV_STATE_FAULT` -> propagates into M1 `VP_ARM_EMERGENCY_STOP` + `1000 us` HAL PWM lockout.

**Verified Suite Totals (`x86_64` SIL):**
- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings under `-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- **CTest (`ctest --test-dir build-sim -V`):** **8/8 PASSED (`12931` total assertions)**:
  - `test_scheduler`: 59 | `test_mixer`: 42 | `test_arming`: 54 | `test_hal_sim`: 39 | `test_sensor_drivers`: 78 | `test_sensor_processing`: 147 | `test_estimator`: 5432 | **`test_nav_estimator`: 7080** (`0` failed).
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.
- **Static Host Sizes (`build-sim/libvegapilot_estimator.a` = `36590` B):** `vp_quat.c.obj` (`text=5408`), `vp_ahrs.c.obj` (`text=6616`), `vp_baro_proc.c.obj` (`text=3036`), `vp_gnss_proc.c.obj` (`text=3676`), `vp_nav_est.c.obj` (`text=7356`), all `data=0, bss=0`.

---

## 6. Known Limitations & Hardware Validation Requirements

- **Limitations:**
  1. Complementary gains are fixed scalars (no innovation covariance adaptation or full 15-state EKF cross-coupling).
  2. Double-precision trig (`sin`, `cos`, `sqrt`) in `vp_gnss_proc_set_origin` runs once at origin lock, while per-sample `geodetic_to_ned` executes floating-point multiplies; `RV32IM` soft-float cycles are unmeasured.
  3. Assumes small barometer drift relative to GNSS; sustained uncompensated ground-effect pressure spikes near takeoff/landing require physical tuning.
- **Hardware Validation Requirements (Phase 7):**
  1. Profile `vp_nav_est_step`, `vp_baro_proc_step`, and `vp_gnss_proc_step` execution time on physical ARIES v3 @ 100 MHz (`RV32IM`).
  2. Characterize real barometer variance, propeller wash pressure offset, and GNSS update latency/jitter before tuning complementary gains (`kp_baro_*`, `kp_gnss_*`) for flight tests.
