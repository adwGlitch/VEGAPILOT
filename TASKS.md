# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A through M2-B4.3 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] **M2-A (`ef61b38`):** Hardware research, compatibility matrix, M2 C99 driver interfaces + sim backends (`5/5` CTest, 272 assertions)
- [x] **M2-B1 (`fa8ef53`):** Sensor processing (`vp_lpf`, `vp_imu_calib`, `vp_imu_proc`, `test_sensor_processing`: 147 assertions)
- [x] **M2-B2 (`cc10ff2`):** Attitude estimation (`vp_quat`, `vp_ahrs`, `test_estimator`: 5432 assertions)
- [x] **M2-B3 (`f1073cd`):** Navigation estimation (`vp_baro_proc`, `vp_gnss_proc`, `vp_nav_est`, `test_nav_estimator`: 7080 assertions)
- [x] **M2-B4.1 (`c6910a6`):** Rate & attitude controllers (`vp_pid`, `vp_rate_ctl`, `vp_att_ctl`, `test_control`: 7312 assertions)
- [x] **M2-B4.2 (`be5b440`):** Thrust allocator, vertical & horizontal control (`vp_thrust_alloc`, `vp_alt_ctl`, `vp_pos_ctl`, `test_alt_pos_control`: 30252 assertions)
- [x] **M2-B4.3 (`1bcb4a0`):** Flight-mode manager & failsafe priority (`vp_mode_manager`, `test_flight_modes`: 81 assertions)

## M2-B5.1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement 5-waypoint mission model & upfront validator (`vp_mission.h/.c`: WGS-84 bounds, geofence, duplicate, alt/radius/speed/dwell checks)
- [x] Implement speed-limited carrot progression, 3D acceptance + dwell timer, pause/resume/abort/restart state machine integrated with `vp_mode_mgr` & M1 safety
- [x] Add 16-scenario SIL simulation suite (`test_mission`: 5182 assertions) and verify `12/12` CTest (55758 total assertions) + `12/12` pytest
- [x] Create `documentation/M2_B5_1_WAYPOINT_MISSION_MANAGER.md` and update memory files

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B5.2 / RTL & Controlled Landing (Desktop SIL):** Implement Return-to-Home trajectory, autonomous safe landing sequence, and wire `rtl_capable` / `land_capable` into `vp_mode_mgr`
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
