# M2 Sensor Driver Test Plan

**Branch:** `feature/m2-sensor-drivers`  
**Test Harness:** CTest (`tests/unit/test_sensor_drivers.c`) + existing M1 CTest & pytest suites.

---

## 1. Executed Host-Side Tests (Implemented & Passing)

All categories below are implemented in [test_sensor_drivers.c](../tests/unit/test_sensor_drivers.c) (78 assertions) and executed against the compiled C99 `vegapilot_drivers` + `vegapilot_core` + `vegapilot_hal_sim` libraries:

| Test Category | Covered Cases | Execution Status |
| :--- | :--- | :--- |
| **Sensor Interface Lifecycle** | `init()`, `configure()`, `set_calibration()`, `read()`, `is_healthy()` across IMU, Barometer, Magnetometer, GNSS, RC | **COMPLETED & PASSING** |
| **Initialization Failures** | `fail_init = true`, invalid zero-rate/zero-range configs, `read()` before `init()` returning `VP_ERR_STATE` (`VP_DRV_ERR_NOT_INIT`) | **COMPLETED & PASSING** |
| **Invalid Data & Calibration** | `NaN` accel/pressure, invalid accel scale (`0.0`), out-of-range accel (`500 m/s^2`), pressure (`5000 Pa`), mag interference spike (`200 uT`), RC throttle (`1.5`) | **COMPLETED & PASSING** |
| **Stale & Future Timestamps** | Driver health expiration after `timeout_ms` (`20 ms` IMU), excessive future skew (`+10,000 us` rejected with `VP_ERR_TIMEOUT`) | **COMPLETED & PASSING** |
| **Timestamp Rollover** | `0xFFFFF060U` sample evaluated at `now_us = 2000U` across `uint32_t` wraparound (`6 ms` age accepted, health true) | **COMPLETED & PASSING** |
| **Communication Errors & Loss-of-Fix** | Injected `VP_DRV_ERR_COMM`, RC `failsafe_active = true`, GNSS `fix_type = 2` (2D loss of 3D fix) forcing `valid = false` | **COMPLETED & PASSING** |
| **Sensor Disconnect & Recovery** | `3` consecutive errors -> `VP_DRV_STATE_DISCONNECTED`; explicit `VP_DRV_ERR_DISCONNECTED`; recovery to `READY` on clean read | **COMPLETED & PASSING** |
| **M1 Safety Fault Propagation** | GNSS 3D fix loss while armed in `POS_HOLD` -> `FAILSAFE_ACTIVE` + `LAND` + HAL rejects PWM (`VP_ERR_SAFETY_LOCK`, `1000 us`); IMU disconnect -> `EMERGENCY_STOP` | **COMPLETED & PASSING** |

---

## 2. Planned / Deferred M2 Tests (Not Yet Implemented)

| Planned Test Suite | Scope | Status |
| :--- | :--- | :--- |
| **UART Ring-Buffer Protocol Parsers** | Framing, CRC/checksum errors, partial packets, and buffer overflow for NMEA/UBX (GNSS) and SBUS/PPM (RC) | **Designed (Pending protocol confirmation)** |
| **IMU Digital Filter & Static Calibration** | 2nd-order Butterworth LPF step response, static gyro bias convergence, motion-abort during bias calibration | **Deferred to M2 Estimator Stage** |
| **Hardware-in-the-Loop Driver Tests** | Live SPI/I2C/UART transactions with physical IMU, Barometer, GNSS, RC receiver, and `I2C2` ADC on ARIES v3 | **Blocked (No hardware / Phase 7)** |
