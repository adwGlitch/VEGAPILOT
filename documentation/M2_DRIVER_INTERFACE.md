# M2 Driver Interface Specification

**Branch:** `feature/m2-sensor-drivers`  
**Language Standard:** Portable C99 (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`)  

---

## 1. Directory Organization (`firmware/`)

```text
firmware/
  include/
    vp_sensor_driver.h        # Shared bus, state, error, metadata & validation APIs
  drivers/
    vp_driver_common.c        # Shared non-duplicated lifecycle, error-streak & health logic
    imu/
      vp_imu_driver.h         # IMU driver interface + calibration + sim context
      vp_imu_sim.c            # Host simulation / mock IMU backend
    barometer/
      vp_baro_driver.h        # Barometer driver interface + sim context
      vp_baro_sim.c           # Host simulation / mock barometer backend
    magnetometer/
      vp_mag_driver.h         # Magnetometer driver interface + calibration + sim context
      vp_mag_sim.c            # Host simulation / mock magnetometer backend
    gnss/
      vp_gnss_driver.h        # GNSS driver interface + sim context
      vp_gnss_sim.c           # Host simulation / mock GNSS backend
    rc/
      vp_rc_driver.h          # Protocol-agnostic RC driver interface + sim context
      vp_rc_sim.c             # Host simulation / mock RC backend
```

**Implementation Status:**
- **Implemented & Verified on Host SIL:** `vp_sensor_driver.h`, `vp_driver_common.c`, all 5 `vp_*_driver.h` contracts, and all 5 `vp_*_sim.c` simulation/mock backends.
- **Unimplemented / Blocked on Hardware Info:** Concrete physical IC drivers (e.g., IMU SPI/I2C driver, Barometer driver, NMEA/UBX UART parser, SBUS/PPM RC decoder, `ADS1015` battery ADC driver) — intentionally deferred until exact hardware parts and ARIES v3 board are verified.

---

## 2. Common Driver Lifecycle & Health Contract (`vp_sensor_driver.h`)

Every driver embeds `vp_driver_meta_t`:
- `state`: `VP_DRV_STATE_UNINIT` -> `VP_DRV_STATE_READY` -> `VP_DRV_STATE_FAULT` -> `VP_DRV_STATE_DISCONNECTED`
- `last_error`: `VP_DRV_ERR_NONE`, `NOT_INIT`, `INVALID_ARG`, `INIT_FAIL`, `COMM`, `TIMEOUT`, `NAN_INF`, `RANGE`, `DISCONNECTED`, `CALIB`
- `consecutive_errors` / `max_consecutive_errors` (default `3`): automatic disconnect transition on persistent comm/read failure.
- **Health Query (`vp_<sensor>_is_healthy(drv, now_us)`):** Returns `true` ONLY if `initialized && has_sample && state == VP_DRV_STATE_READY && last_error == VP_DRV_ERR_NONE && vp_safety_timestamp_fresh(now_us, last_sample_us, timeout_ms)`.

---

## 3. Mandatory Driver Rules

1. **Zero Heap (`malloc` banned):** All driver structs and simulation contexts are statically allocated by the caller.
2. **Non-Blocking Acquisition:** `read()` operations never block on hardware or `delay()`; asynchronous UART/SPI state machines will read available FIFO/ring bytes only.
3. **Fail-Closed Outputs:** On ANY validation or communication error, `read()` zeroes output structs (`valid = false` / `link_ok = false`) and returns a negative `vp_status_t` error code.
4. **Single Source of Truth for Timestamp Rules:** All drivers call `vp_safety_timestamp_fresh()` from [vp_arming.h](../firmware/failsafe/vp_arming.h), enforcing identical `uint32_t` rollover and `<= 4000 us` future-skew semantics across drivers and failsafe logic.
5. **No Safety Bypass:** Drivers produce validated sensor structs consumed by M1's `vp_safety_update()` and `vp_safety_fast_check()`. Drivers cannot arm the vehicle or write PWM directly.
