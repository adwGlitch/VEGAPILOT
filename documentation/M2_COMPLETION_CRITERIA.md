# M2 Completion Criteria

**Branch:** `feature/m2-sensor-drivers`  
**Engineering Principle:** Evidence before implementation. Safety before functionality. Verification before claims.

---

## 1. Stage M2-A: Hardware-Independent Driver Foundation (Current Scope)
- [x] Verify M1 `origin/main` baseline (`0d89a2d`) and confirm `4/4` CTest (`194` assertions) + `12/12` pytest passing.
- [x] Complete primary-source hardware research (`M2_HARDWARE_RESEARCH.md`) and sensor compatibility matrix (`M2_SENSOR_ARCHITECTURE.md`) with `VERIFIED`/`REPORTED`/`UNKNOWN` classifications.
- [x] Implement portable C99 sensor driver interfaces (`vp_sensor_driver.h`, `vp_imu_driver.h`, `vp_baro_driver.h`, `vp_mag_driver.h`, `vp_gnss_driver.h`, `vp_rc_driver.h`) and host simulation/mock backends (`*_sim.c`).
- [x] Pass all M1 tests (`4/4`, `194` assertions; `12/12` pytest) plus M2 driver unit & fault-propagation tests (`test_sensor_drivers`: `78` assertions).
- [x] Document all blockers and unknowns (`M2_UNKNOWNS.md`) without fabricating registers or unverified hardware drivers.

## 2. Stage M2-B: Portable Flight-Control & Estimation Algorithms (Next Desktop SIL Stage)
*(May proceed on desktop SIL using validated mock/sim sensor drivers, keeping concrete IC drivers isolated until hardware arrival)*
- [ ] `firmware/sensors/`: Sensor calibration routines & 2nd-order Butterworth low-pass filters.
- [ ] `firmware/estimator/`: Single-precision Mahony AHRS attitude estimator (replacing M1 external simulation attitude dependency) + Baro/Accel altitude fusion + GNSS/Accel horizontal velocity/position estimator.
- [ ] `firmware/control/`: Cascaded rate, attitude, altitude-hold, and position-hold PID controllers with anti-windup.
- [ ] `firmware/navigation/` & `firmware/flight_modes/`: 5-waypoint autonomous mission engine (`5 s` dwell), `RTL`, and controlled `LAND`.
- [ ] All unit, step-response, and M1 safety tests passing with zero warnings under `-Werror`.

## 3. Hardware Driver Porting Gate (Strictly Blocked Until Phase 7 / Kit Confirmation)
Concrete physical drivers (`hal_aries_v3`, SPI/I2C IMU driver, Baro driver, UBX/NMEA UART parser, SBUS/PPM RC decoder, `ADS1015` battery driver) **SHALL NOT** be marked complete until:
1. Exact IC part numbers and bus assignments are confirmed (`UNK-01`–`UNK-05`).
2. Physical ARIES v3.0 hardware and `riscv32-vega-elf-gcc` toolchain are available.
3. `RV32IM` ELF static footprint (`<= 180 KB` inside `250 KB` bootable SRAM) and loop WCET are measured on target.
4. All ESC/PWM bench tests execute **propeller-free** with verified `400 Hz` / `1000–2000 us` oscilloscope or logic-analyzer capture.
