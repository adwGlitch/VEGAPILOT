# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Verify merged M1 baseline, research ARIES v3 / THEJAS32 datasheets, build sensor compatibility matrix, implement M2 C99 driver interfaces + simulation backends (`5/5` CTest 272 assertions, `12/12` pytest)

## M2-B1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement configurable 1st-order LPF (`vp_lpf.h/.c`, scalar + 3-axis, fixed alpha/cutoff & dynamic `dt`)
- [x] Implement stationary gyro bias calibration & accel validation/calibration (`vp_imu_calib.h/.c`)
- [x] Implement timestamp-aware IMU processing pipeline integrated with `vp_imu_driver_t` (`vp_imu_proc.h/.c`)
- [x] Add comprehensive C unit + fault-propagation tests (`test_sensor_processing`: 147 assertions) and verify `6/6` CTest (419 assertions) + `12/12` pytest
- [x] Create `documentation/M2_B1_SENSOR_PROCESSING.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B2 (Desktop SIL):** Implement `firmware/estimator/` (Mahony AHRS + Baro/GNSS fusion)
- [ ] **M2-B3 (Desktop SIL):** Implement `firmware/control/` (cascaded PIDs), `firmware/navigation/` (5-WP + RTL), `firmware/flight_modes/`
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
