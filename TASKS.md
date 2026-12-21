# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A through M2-B4.1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] **M2-A (`ef61b38`):** Hardware research, compatibility matrix, M2 C99 driver interfaces + sim backends (`5/5` CTest, 272 assertions)
- [x] **M2-B1 (`fa8ef53`):** Sensor processing (`vp_lpf`, `vp_imu_calib`, `vp_imu_proc`, `test_sensor_processing`: 147 assertions)
- [x] **M2-B2 (`cc10ff2`):** Attitude estimation (`vp_quat`, `vp_ahrs`, `test_estimator`: 5432 assertions)
- [x] **M2-B3 (`f1073cd`):** Navigation estimation (`vp_baro_proc`, `vp_gnss_proc`, `vp_nav_est`, `test_nav_estimator`: 7080 assertions)
- [x] **M2-B4.1 (`c6910a6`):** Rate & attitude controllers (`vp_pid`, `vp_rate_ctl`, `vp_att_ctl`, `test_control`: 7312 assertions)

## M2-B4.2 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement safety-gated normalized thrust allocator (`vp_thrust_alloc.h/.c`) distinct from PWM
- [x] Implement cascaded vertical altitude & climb-rate controller (`vp_alt_ctl.h/.c`) with baro-loss handling
- [x] Implement cascaded horizontal NED position & velocity controller (`vp_pos_ctl.h/.c`) with exact yaw-aligned accel-to-attitude transform, radial tilt clamping, and GNSS-loss degradation (`VP_OUTER_STATE_DEGRADED`)
- [x] Add closed-loop 3D SIL simulation suite (`test_alt_pos_control`: 30252 assertions) and verify `10/10` CTest (50495 total assertions) + `12/12` pytest
- [x] Create `documentation/M2_B4_2_ALTITUDE_POSITION_CONTROL.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B5 / Navigation & Flight Modes (Desktop SIL):** Implement 5-WP mission manager, RTL, Safe Land, and `firmware/flight_modes/`
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
