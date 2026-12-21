# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Verify merged M1 baseline, research ARIES v3 / THEJAS32 datasheets, build sensor compatibility matrix, implement M2 C99 driver interfaces + simulation backends (`5/5` CTest 272 assertions, `12/12` pytest)

## M2-B1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local @ `fa8ef53`)
- [x] Implement configurable 1st-order LPF (`vp_lpf.h/.c`), stationary gyro bias calibration & accel validation (`vp_imu_calib.h/.c`), timestamp-aware IMU pipeline (`vp_imu_proc.h/.c`), `test_sensor_processing` (147 assertions), and `documentation/M2_B1_SENSOR_PROCESSING.md`

## M2-B2 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement scalar-first Hamilton quaternion library (`vp_quat.h/.c`, Body FRD -> NED, exponential-map gyro integration, gimbal-lock safe Euler extraction)
- [x] Implement Mahony complementary AHRS (`vp_ahrs.h/.c`) with timestamp validation, `uint32_t` rollover support, accel outage degradation/fault gating, optional decoupled magnetometer yaw correction, and explicit `vp_yaw_authority_t` / health reporting
- [x] Add deterministic estimator test suite (`test_estimator`: 5432 assertions) and verify `7/7` CTest (5851 assertions) + `12/12` pytest
- [x] Create `documentation/M2_B2_ATTITUDE_ESTIMATION.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B3 / Control & Navigation (Desktop SIL):** Implement Baro/GNSS altitude & position estimation, cascaded PIDs (`firmware/control/`), 5-WP mission & RTL (`firmware/navigation/`, `firmware/flight_modes/`)
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
