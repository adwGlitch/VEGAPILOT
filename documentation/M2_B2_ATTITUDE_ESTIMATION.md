# M2-B2 Attitude Estimation Foundation

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 quaternion math and Mahony complementary AHRS under `firmware/estimator/` ([vp_quat.h](../firmware/estimator/vp_quat.h), [vp_quat.c](../firmware/estimator/vp_quat.c), [vp_ahrs.h](../firmware/estimator/vp_ahrs.h), [vp_ahrs.c](../firmware/estimator/vp_ahrs.c)).  
**Scope Boundary:** PID controllers, altitude control, Baro/GNSS fusion, position control, waypoint navigation, RTL, and physical ARIES v3 hardware drivers are **NOT** implemented in M2-B2. Host SIL passing does **not** establish flight readiness or RV32IM real-time performance.

---

## 1. Coordinate Frame & Quaternion Convention

### Coordinate Frames (Aerospace Standard)
- **Body Frame (`FRD`):** $+X$ Forward, $+Y$ Right, $+Z$ Down.
  - Positive roll ($\phi > 0$): right wing down (right-hand rotation about $+X$).
  - Positive pitch ($\theta > 0$): nose up (right-hand rotation about $+Y$).
  - Positive yaw ($\psi > 0$): nose clockwise from above (right-hand rotation about $+Z$).
  - Stationary level accelerometer measures specific force $\mathbf{f}_b = [0,\; 0,\; -g]^T\text{ m/s}^2$ ($g = 9.80665\text{ m/s}^2$), opposite the gravity vector $[0,\; 0,\; +g]^T$.
- **World / Navigation Frame (`NED`):** $+X$ North, $+Y$ East, $+Z$ Down.

### Quaternion Convention
- **Scalar-First Hamilton Quaternion:** $q = [w, x, y, z]^T$ with $i^2 = j^2 = k^2 = ijk = -1$, normalized to $\|q\| = 1$.
- **Rotation Direction:** $q$ represents the rotation $R(q) = R_{nb}$ transforming vectors from **Body (`FRD`)** to **Navigation (`NED`)**:
  $$\mathbf{v}_n = R(q)\mathbf{v}_b, \qquad \mathbf{v}_b = R(q)^T \mathbf{v}_n = R(q^*)\mathbf{v}_n$$
- **Intrinsic Euler Order:** `ZYX` ($\text{Yaw } \psi \to \text{Pitch } \theta \to \text{Roll } \phi$), using `asinf` clamping and deterministic gimbal-lock resolution at $|\sin\theta| \ge 0.99999$.

---

## 2. Mathematical Equations

1. **Quaternion Multiplication (`vp_quat_multiply`):**
   $$(a \otimes b) = \begin{bmatrix} a_w b_w - a_x b_x - a_y b_y - a_z b_z \\ a_w b_x + a_x b_w + a_y b_z - a_z b_y \\ a_w b_y - a_x b_z + a_y b_w + a_z b_x \\ a_w b_z + a_x b_y - a_y b_x + a_z b_w \end{bmatrix}$$
2. **Exact Exponential-Map Gyro Propagation (`vp_quat_integrate_gyro`):**
   For $\boldsymbol{\theta} = \boldsymbol{\omega}_{\text{corr}}\,\Delta t$, $\theta = \|\boldsymbol{\theta}\|$ (with Taylor fallback $\frac{\sin(\theta/2)}{\theta} \approx \frac{1}{2} - \frac{\theta^2}{48}$ for $\theta < 10^{-4}\text{ rad}$):
   $$\Delta q = \left[\cos\frac{\theta}{2},\; \frac{\sin(\theta/2)}{\theta}\boldsymbol{\theta}\right], \qquad q_{k+1} = \text{normalize}(q_k \otimes \Delta q)$$
3. **Accelerometer Gravity Error (`err_acc`):**
   With gated measured gravity unit vector $\hat{\mathbf{g}}_b = -\mathbf{a}/\|\mathbf{a}\|$ and estimated gravity axis $\mathbf{v}_b = R(q)^T [0, 0, 1]^T$:
   $$\mathbf{e}_{\text{acc}} = \hat{\mathbf{g}}_b \times \mathbf{v}_b$$
4. **Decoupled Optional Magnetometer Yaw Error (`err_mag`):**
   Measured field $\hat{\mathbf{m}}_b$ is rotated to NED ($\mathbf{h}_n = R(q)\hat{\mathbf{m}}_b$). When horizontal strength passes `mag_min_horiz_ut`:
   $$\Delta\psi = \text{atan2}(-h_{n,y},\; h_{n,x}), \qquad \mathbf{e}_{\text{mag}} = R(q)^T \begin{bmatrix} 0 \\ 0 \\ \Delta\psi \end{bmatrix}$$
   Decoupling heading correction around NED $+Z$ prevents magnetic inclination disturbance from corrupting gravity-referenced roll and pitch.
5. **Mahony PI Feedback & Gyro Bias Estimation:**
   $$\mathbf{b}_{\text{int}, k} = \text{clamp}\!\left(\mathbf{b}_{\text{int}, k-1} + \left(k_{i,\text{acc}}\mathbf{e}_{\text{acc}} + k_{i,\text{mag}}\mathbf{e}_{\text{mag}}\right)\Delta t,\; -b_{\max},\; +b_{\max}\right)$$
   $$\boldsymbol{\omega}_{\text{corr}} = \boldsymbol{\omega}_{\text{meas}} + k_{p,\text{acc}}\mathbf{e}_{\text{acc}} + k_{p,\text{mag}}\mathbf{e}_{\text{mag}} + \mathbf{b}_{\text{int}, k}, \qquad \hat{\mathbf{b}}_{\text{gyro}} = -\mathbf{b}_{\text{int}, k}$$
6. **Initial Alignment (`align_on_first_sample = true`):**
   Roll/pitch initialize directly from $\mathbf{g}_b = -\mathbf{a}$; tilt-compensated magnetometer azimuth initializes yaw only if a valid, non-disturbed magnetometer sample is present (otherwise yaw starts at $0^\circ$ relative).

---

## 3. Configuration & Sensor Requirements

| Parameter (`vp_ahrs_config_t`) | Nominal Default | Purpose |
| :--- | :--- | :--- |
| `kp_acc` / `ki_acc` | `1.2f` / `0.05f` | Gravity proportional & bias integral gains |
| `kp_mag` / `ki_mag` | `0.8f` / `0.01f` | Optional heading proportional & Z-bias integral gains |
| `accel_gate_min_mps2` / `max` | `0.5g` / `1.5g` | Accelerometer magnitude acceptance gate (`[4.90, 14.71] m/s^2`) |
| `mag_min_ut` / `max_ut` | `20.0f` / `80.0f uT` | Total field magnitude acceptance window |
| `mag_min_horiz_ut` | `5.0f uT` | Minimum NED horizontal magnetic component |
| `max_bias_rps` | `0.25f rad/s` | Anti-windup bias clamp per axis |
| `max_dt_us` / `imu_timeout_ms` | `50000 us` / `20 ms` | Max step interval & freshness check |
| `mag_timeout_ms` / `accel_outage_timeout_ms` | `200 ms` / `500 ms` | Optional mag age limit & degraded gyro-only hold limit |

**Sensor Requirements:**
- **IMU (`vp_imu_sample_t`, required):** `gyro_rps` in $\text{rad/s}$, `accel_mps2` in $\text{m/s}^2$, monotonic `uint32_t` microsecond timestamps (`0 < dt_us < 0x80000000U && dt_us <= max_dt_us`), validated with `vp_safety_timestamp_fresh()`. Typically supplied by M2-B1 `vp_imu_proc_step()`.
- **Magnetometer (`vp_mag_sample_t *`, optional):** `field_ut` in $\mu\text{T}$; may be `NULL`. Rejecting stale, `NaN`, zero, or disturbed mag samples never degrades roll/pitch or corrupts quaternion/bias states.

---

## 4. Yaw Observability & Health Reporting

The estimator explicitly separates heading authority (`vp_yaw_authority_t`) from roll/pitch gravity observability:
- `VP_YAW_AUTH_NONE`: Uninitialized, unaligned, or faulted (`attitude.valid == false`).
- `VP_YAW_AUTH_RELATIVE_GYRO`: IMU-only mode (`mag == NULL`, missing, or disturbed). Roll and pitch are gravity-referenced; **yaw is relative gyro integration only** and drifts with uncompensated Z-axis gyro bias/noise.
- `VP_YAW_AUTH_MAG_FUSED`: Valid magnetometer sample passed magnitude, freshness, and horizontal-component checks; heading is corrected toward magnetic reference.

Health states (`vp_est_state_t`):
- `VP_EST_STATE_HEALTHY`: Valid IMU progression + in-gate gravity correction + fresh output (`healthy = true`, `attitude.valid = true`).
- `VP_EST_STATE_DEGRADED`: Valid IMU gyro + accel temporarily outside `[accel_gate_min, accel_gate_max]` within `accel_outage_timeout_ms` (`healthy = false`, `gravity_referenced = false`, `attitude.valid = true` via gyro propagation).
- `VP_EST_STATE_FAULT`: Invalid/stale/duplicate/NaN/excessive-gap IMU, sustained accel outage `> accel_outage_timeout_ms`, or unaligned start without valid accel (`healthy = false`, `attitude.valid = false`).

---

## 5. Computational Complexity & Numerical Assumptions

- **Complexity:** $O(1)$ per step, deterministic control flow, **zero heap allocation**, zero blocking delays.
- **Numerical Assumptions:** IEEE-754 single-precision `float` arithmetic (`sqrtf`, `sinf`, `cosf`, `atan2f`, `asinf`); near-zero quaternion guard `VP_QUAT_MIN_NORM_F = 1e-6f`; `uint32_t` microsecond clock wraps cleanly modulo $2^{32}$.
- **Static Size (`x86_64` host reference):** See build report for host `.obj`/`.a` measurements; actual `RV32IM` soft-float code size and execution latency are **unmeasured** pending Phase 7 toolchain/hardware.

---

## 6. Verified Host Test Results (`x86_64` SIL)

- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings under `-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- **CTest (`ctest --test-dir build-sim -V`):** **7/7 PASSED (`5851` total assertions)**:
  - `test_scheduler`: 59 assertions, 0 failed
  - `test_mixer`: 42 assertions, 0 failed
  - `test_arming`: 54 assertions, 0 failed
  - `test_hal_sim`: 39 assertions, 0 failed
  - `test_sensor_drivers`: 78 assertions, 0 failed
  - `test_sensor_processing`: 147 assertions, 0 failed
  - `test_estimator` ([test_estimator.c](../tests/unit/test_estimator.c)): **5432 assertions, 0 failed** (covers quaternion math/normalization/gimbal lock, static convergence, constant rate roll/pitch/yaw rotations, noisy accelerometer rejection, gyro bias convergence, `uint32_t` rollover, duplicate/stale/future/gap/`NaN` faults, accel dropout degradation -> timeout fault, optional mag yaw recovery, iron-spike mag disturbance isolation, `vp_imu_proc` + `vp_mag_sim` pipeline, and M1 safety `VP_ARM_EMERGENCY_STOP` / `1000 us` PWM lockout propagation).
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.

---

## 7. Known Limitations & Hardware Validation Requirements

- **Limitations:**
  1. Sustained linear acceleration (turning/braking) inside `[0.5g, 1.5g]` biases apparent gravity until GNSS velocity aiding is integrated in a later navigation stage.
  2. True North vs magnetic North declination offset is not applied yet (`0 deg` magnetic declination assumed).
  3. High-G accel outage beyond `accel_outage_timeout_ms` intentionally transitions to `VP_EST_STATE_FAULT` (fail-closed) rather than silently allowing unbounded drift.
  4. `RV32IM` @ 100 MHz soft-float cycle cost (`sqrtf`, `atan2f`, `asinf`, `sinf`, `cosf`) has not been profiled on target silicon.
- **Hardware Validation Requirements (Phase 7):**
  1. Benchmark `vp_ahrs_step` soft-float WCET on ARIES v3 @ 100 MHz against the `250 Hz` (`4 ms`) fast-loop budget.
  2. Tune `kp_acc`, `ki_acc`, `kp_mag`, and accel/mag gate windows using recorded bench vibration and motor-current magnetic interference logs on the competition frame.
