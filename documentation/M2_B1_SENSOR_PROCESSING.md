# M2-B1 Sensor Processing Foundation

**Branch:** `feature/m2-sensor-drivers`  
**Scope:** Portable C99 sensor-processing modules under `firmware/sensors/` (LPF, stationary gyroscope bias calibration, accelerometer validation/calibration, and timestamp-aware IMU pipeline).  
**Scope Boundary:** AHRS, PID controllers, navigation, and physical hardware register drivers are **NOT** implemented in M2-B1. Desktop simulation passing does **not** establish flight readiness or ARIES v3 hardware validation.

---

## 1. Implemented Modules & Algorithms

### A. Configurable First-Order Low-Pass Filter ([vp_lpf.h](../firmware/sensors/vp_lpf.h), [vp_lpf.c](../firmware/sensors/vp_lpf.c))
- **Discrete Backward-Euler RC Model:**
  $$\tau = \frac{1}{2 \pi f_c}, \qquad \alpha = \frac{\Delta t}{\tau + \Delta t} = \frac{2 \pi f_c \Delta t}{1 + 2 \pi f_c \Delta t}$$
  $$y[k] = y[k-1] + \alpha \cdot (x[k] - y[k-1])$$
- **Bumpless Startup:** First valid sample initializes $y[0] = x[0]$.
- **Modes:** Fixed smoothing factor (`vp_lpf_init_alpha`, $\alpha \in (0, 1]$) or cutoff frequency (`vp_lpf_init_cutoff`, $f_c > 0\text{ Hz}$, $f_s > 0\text{ Hz}$) supporting both fixed-step (`vp_lpf_apply`) and timestamp-derived $\Delta t$ (`vp_lpf_apply_dt`). Shared 3-axis wrapper (`vp_lpf3_t`) delegates directly to scalar `vp_lpf_t`.
- **Error Protection:** Rejects uninitialized filters (`VP_ERR_STATE`), invalid $\alpha$/$f_c$/$f_s$/$\Delta t$ (`VP_ERR_INVALID_ARG`), and `NaN`/`Inf` inputs (`VP_ERR_NAN`) without corrupting internal filter state.

### B. Stationary Gyroscope Bias Calibration & Accelerometer Validation ([vp_imu_calib.h](../firmware/sensors/vp_imu_calib.h), [vp_imu_calib.c](../firmware/sensors/vp_imu_calib.c))
- **Stationary Gyroscope Bias Calibration (`vp_gyro_cal_t`):**
  - Accumulates stationary `double` sums ($\sum \omega_i$, $\sum \omega_i^2$) and checks finalize count (`sample_count >= min_samples`).
  - Final bias & sample variance:
    $$\hat{b}_i = \frac{1}{N} \sum_{k=0}^{N-1} \omega_{i,k}, \qquad \sigma_i^2 = \frac{1}{N} \sum_{k=0}^{N-1} \omega_{i,k}^2 - \hat{b}_i^2$$
  - **Motion & Fault Rejection:** Rejects `sample->valid == false`, stale/excessively-future timestamps (`vp_safety_timestamp_fresh`), duplicate/non-monotonic timestamps, `NaN`/`Inf`, $|\omega_i| > \text{max\_abs\_gyro\_rps}$, $|\omega_i - \bar{\omega}_i| > \text{max\_gyro\_spread\_rps}$, $|\|\mathbf{a}\| - g| > \text{max\_accel\_dev\_mps2}$ ($g = 9.80665\text{ m/s}^2$), or final variance exceeding $\text{max\_gyro\_spread\_rps}^2$. Motion latches `VP_GYRO_CAL_FAILED_MOTION` until `vp_gyro_cal_reset()`.
- **Accelerometer Validation & Calibration (`vp_accel_validator_t`):**
  - Applies linear calibration:
    $$\mathbf{a}_{\text{cal},i} = (\mathbf{a}_{\text{raw},i} - b_{\text{accel},i}) \cdot s_i \qquad (s_i > 0)$$
  - Rejects non-finite inputs, zero/negative scale, per-axis overshoot (`|a_cal,i| > max_axis_mps2`), and unphysical Euclidean norm ($\|\mathbf{a}_{\text{cal}}\| < \text{min\_norm}$ or $> \text{max\_norm}$).

### C. Timestamp-Aware IMU Processing Pipeline ([vp_imu_proc.h](../firmware/sensors/vp_imu_proc.h), [vp_imu_proc.c](../firmware/sensors/vp_imu_proc.c))
- Consumes `vp_imu_driver_t` (currently backed by `vp_imu_sim.c` in host SIL).
- Enforces strict `uint32_t` rollover-safe monotonic step intervals (`0 < dt_us < 0x80000000U && dt_us <= max_dt_us`), converting `dt_s = dt_us * 1e-6f`.
- Executes accelerometer validation/calibration -> gyro bias subtraction -> timestamp-aware accel & gyro 1st-order LPF.
- Guarantees `out->valid == false` on any driver, timestamp, calibration, range, or `NaN`/`Inf` fault.

---

## 2. Configuration Parameters & Units

| Parameter | Unit | Typical Nominal SIL Value |
| :--- | :--- | :--- |
| `nominal_rate_hz` | $\text{Hz}$ | `250.0f` |
| `accel_lpf_cutoff_hz` / `gyro_lpf_cutoff_hz` | $\text{Hz}$ | `20.0f` / `30.0f` |
| `max_dt_us` | $\mu\text{s}$ | `50000U` (`50 ms`) |
| `min_samples` | samples | `20`–`250` |
| `max_abs_gyro_rps` / `max_gyro_spread_rps` | $\text{rad/s}$ | `0.15f` / `0.03f` |
| `max_accel_dev_mps2` | $\text{m/s}^2$ | `1.5f` around `9.80665 m/s^2` |
| `accel_min_norm_mps2` / `accel_max_norm_mps2` | $\text{m/s}^2$ | `2.0f` / `60.0f` |

---

## 3. Assumptions

1. **Units:** Accelerometer in $\text{m/s}^2$ (`VP_GRAVITY_MPS2 = 9.80665f`), gyroscope in $\text{rad/s}$, timestamps in `uint32_t` microseconds wrapping at `2^32`.
2. **Sampling Cadence:** Intended for periodic `250 Hz` (`4000 us`) polling with bounded jitter (`<= max_dt_us`).
3. **Stationary Craft During Gyro Calibration:** Assumes the airframe is stationary on level or tilted ground experiencing near-$1g$ gravity magnitude without rotational motion.
4. **Linear Calibration Model:** Assumes pre-characterized axis-aligned bias and scale factors; cross-axis misalignment and temperature compensation are not modeled in M2-B1.

---

## 4. Verified Test Results (`x86_64` Host SIL)

- **Build (`scripts/build_sim.ps1`):** PASS (`0` errors, `0` warnings under `-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`).
- **CTest (`ctest --test-dir build-sim -V`):** **6/6 PASSED (`419` total assertions)**:
  - `test_scheduler`: 59 assertions, 0 failed
  - `test_mixer`: 42 assertions, 0 failed
  - `test_arming`: 54 assertions, 0 failed
  - `test_hal_sim`: 39 assertions, 0 failed
  - `test_sensor_drivers`: 78 assertions, 0 failed
  - `test_sensor_processing` ([test_sensor_processing.c](../tests/unit/test_sensor_processing.c)): **147** assertions, 0 failed (covers filter init, step response, constant input, invalid coefficients, `NaN`/`Inf`, gyro bias convergence, insufficient samples, motion during calibration, timestamp rollover, stale/duplicate data, invalid sensor data, and M1 safety fault propagation to `1000 us` PWM lockout).
- **Python `pytest` (`tests/integration`, `tests/safety`):** **12/12 PASSED**.

---

## 5. Known Limitations & Hardware-Validation Requirements

- **Limitations:**
  1. Uses `double` accumulators inside `vp_gyro_cal_t` and single-precision `float` + `sqrtf` inside `vp_accel_validate_and_calibrate` / `vp_lpf`; soft-float cycle cost on `RV32IM` @ 100 MHz is unmeasured.
  2. Free-fall conditions ($||\mathbf{a}|| < \text{min\_norm\_mps2}$) will trigger accelerometer norm validation errors unless `min_norm_mps2` is tuned for expected dynamic flight envelopes.
  3. No notch filtering, temperature compensation, or magnetometer/barometer processing pipelines yet.
- **Hardware-Validation Requirements (Phase 7):**
  1. Measure actual `RV32IM` soft-float execution time of `vp_imu_proc_step` (`vp_lpf3_apply_dt` + `sqrtf`) on ARIES v3 silicon.
  2. Verify real IMU noise floor, vibration spectrum, and stationary calibration thresholds (`max_gyro_spread_rps`, `max_accel_dev_mps2`) on the physical NIDAR airframe.
