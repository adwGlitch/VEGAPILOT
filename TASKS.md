# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A through M2-B5.1 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] **M2-A (`ef61b38`):** Hardware research, compatibility matrix, M2 C99 driver interfaces + sim backends (`5/5` CTest, 272 assertions)
- [x] **M2-B1 (`fa8ef53`):** Sensor processing (`vp_lpf`, `vp_imu_calib`, `vp_imu_proc`, `test_sensor_processing`: 147 assertions)
- [x] **M2-B2 (`cc10ff2`):** Attitude estimation (`vp_quat`, `vp_ahrs`, `test_estimator`: 5432 assertions)
- [x] **M2-B3 (`f1073cd`):** Navigation estimation (`vp_baro_proc`, `vp_gnss_proc`, `vp_nav_est`, `test_nav_estimator`: 7080 assertions)
- [x] **M2-B4.1 (`c6910a6`):** Rate & attitude controllers (`vp_pid`, `vp_rate_ctl`, `vp_att_ctl`, `test_control`: 7312 assertions)
- [x] **M2-B4.2 (`be5b440`):** Thrust allocator, vertical & horizontal control (`vp_thrust_alloc`, `vp_alt_ctl`, `vp_pos_ctl`, `test_alt_pos_control`: 30252 assertions)
- [x] **M2-B4.3 (`1bcb4a0`):** Flight-mode manager & failsafe priority (`vp_mode_manager`, `test_flight_modes`: 81 assertions)
- [x] **M2-B5.1 (`3542a6a`):** Autonomous 5-waypoint mission manager (`vp_mission`, `test_mission`: 5182 assertions)

## M2-B5.2 Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Implement portable C99 Return-to-Home (`vp_rtl.h/.c`: WGS-84 home validation, safe-altitude climb, lag-clamped carrot cruise, settle hover, handoff to `VP_FM_LAND`, GNSS/timeout/safety fault guards)
- [x] Implement portable C99 Controlled Landing (`vp_land.h/.c`: align hold, two-stage descent/flare, baro-drift pushdown, sensor-agnostic touchdown debounce, M1 landed notification)
- [x] Integrate `rtl_capable`/`land_capable` and GNSS-loss `RTL -> LAND/DEGRADED` fallback cleanly inside `vp_mode_manager.c`
- [x] Build additive M2 SIL shared library `vegapilot_autopilot_sil.dll` + pure-Python stdlib 6-DOF SIL (`simulation/`) with wind gusts, ESC lag, 4S LiPo sag, penalty ground plane, and multi-rate sensors
- [x] Add C suites (`test_rtl`, `test_landing`, `test_rtl_land_safety`) and Python 6-DOF suites (`tests/simulation/*`); verify `15/15` CTest (`86,682` assertions) + `24/24` pytest
- [x] Create `documentation/M2_B5_2_RTL_LANDING_AND_SIL.md` and complete Independent Reviewer audit

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **Phase 5 (`VEGAPILOT GCS`):** FastAPI + WebSockets + SQLite backend (`gcs/backend/`) and 12-screen React/TS/Tailwind/MapLibre aerospace UI (`gcs/frontend/`)
- [ ] **Phase 6 (Communication & E2E SIL Integration):** MAVLink v2 framing (`communication/`) & closed-loop SIL <-> GCS mission/telemetry control
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
