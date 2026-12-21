# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A through M2-B3 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] **M2-A (`ef61b38`):** Hardware research, compatibility matrix, M2 C99 driver interfaces + sim backends (`5/5` CTest, 272 assertions)
- [x] **M2-B1 (`fa8ef53`):** Sensor processing (`vp_lpf`, `vp_imu_calib`, `vp_imu_proc`, `test_sensor_processing`: 147 assertions)
- [x] **M2-B2 (`cc10ff2`):** Attitude estimation (`vp_quat`, `vp_ahrs`, `test_estimator`: 5432 assertions)
- [x] **M2-B3 (`f1073cd`):** Navigation estimation (`vp_baro_proc`, `vp_gnss_proc`, `vp_nav_est`, `test_nav_estimator`: 7080 assertions)

## M2-B4.1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement portable C99 PID controller (`vp_pid.h/.c`: conditional anti-windup, derivative-on-measurement, `vp_lpf` D-filtering, rollover-safe `dt`)
- [x] Implement 3-axis angular-rate controller (`vp_rate_ctl.h/.c`) & outer attitude controller (`vp_att_ctl.h/.c`) with `±180 deg` wrapping and `vp_yaw_authority_t` gating
- [x] Implement M1 safety-gated cascaded Quad-X mixer integration (`vp_cascaded_ctl_step`) resetting cleanly on disarm/faults
- [x] Add closed-loop 14-scenario control simulation suite (`test_control`: 7312 assertions) and verify `9/9` CTest (20243 total assertions) + `12/12` pytest
- [x] Create `documentation/M2_B4_1_RATE_ATTITUDE_CONTROL.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B4.2 / Altitude & Position Control (Desktop SIL):** Implement vertical altitude/climb PID and horizontal velocity/position controllers feeding `vp_att_setpoint_t`
- [ ] **M2-B5 / Navigation & Flight Modes (Desktop SIL):** Implement 5-WP mission manager, RTL, Safe Land, and `firmware/flight_modes/`
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
