# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local @ `ef61b38`)
- [x] Verify merged M1 baseline, research ARIES v3 / THEJAS32 datasheets, build sensor compatibility matrix, implement M2 C99 driver interfaces + simulation backends (`5/5` CTest 272 assertions, `12/12` pytest)

## M2-B1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local @ `fa8ef53`)
- [x] Implement configurable 1st-order LPF (`vp_lpf.h/.c`), stationary gyro bias calibration & accel validation (`vp_imu_calib.h/.c`), timestamp-aware IMU pipeline (`vp_imu_proc.h/.c`), `test_sensor_processing` (147 assertions), and `documentation/M2_B1_SENSOR_PROCESSING.md`

## M2-B2 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local @ `cc10ff2`)
- [x] Implement scalar-first Hamilton quaternion library (`vp_quat.h/.c`) and Mahony complementary AHRS (`vp_ahrs.h/.c`) with optional mag heading, yaw authority tracking, `test_estimator` (5432 assertions), and `documentation/M2_B2_ATTITUDE_ESTIMATION.md`

## M2-B3 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement barometer processor (`vp_baro_proc.h/.c`: ISA + optional hypsometric compensation, LPF, climb rate, spike rejection)
- [x] Implement GNSS processor (`vp_gnss_proc.h/.c`: WGS-84 local NED conversion, outage/jump discontinuity detection)
- [x] Implement complementary navigation state estimator (`vp_nav_est.h/.c`: gravity-cancelled IMU kinematics + Baro/GNSS fusion + disagreement/outage fail-closed health)
- [x] Add deterministic navigation suite (`test_nav_estimator`: 7080 assertions) and verify `8/8` CTest (12931 total assertions) + `12/12` pytest
- [x] Create `documentation/M2_B3_NAVIGATION_STATE_ESTIMATION.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B4 / Control & Navigation (Desktop SIL):** Implement cascaded PID controllers (`firmware/control/`), 5-WP mission & RTL (`firmware/navigation/`, `firmware/flight_modes/`)
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
