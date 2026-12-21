# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A Tasks (`feature/m2-sensor-drivers`) — COMPLETE (Local)
- [x] Verify merged M1 baseline (`origin/main` @ `0d89a2d`, `4/4` CTest 194 assertions, `12/12` pytest)
- [x] Create `feature/m2-sensor-drivers` branch from `origin/main`
- [x] Archive & verify primary C-DAC datasheets (`ARIESv3_0_Datasheet_14-10-24.pdf`, `PINOUT_ARIES_V3_0.pdf`, `THEJAS32_Datasheet.pdf`, `THEJAS_SoC_Pindescription.pdf`, `THEJAS32_Flash_Programming_manual.pdf`, `DS-VEGA_ET1031_V1.0.pdf`)
- [x] Complete hardware research (`M2_HARDWARE_RESEARCH.md`), sensor compatibility matrix (`M2_SENSOR_ARCHITECTURE.md`), unknowns register (`M2_UNKNOWNS.md`), driver spec (`M2_DRIVER_INTERFACE.md`), test plan (`M2_TEST_PLAN.md`), and completion criteria (`M2_COMPLETION_CRITERIA.md`)
- [x] Implement portable C99 sensor driver interfaces + simulation backends (`firmware/include/vp_sensor_driver.h`, `firmware/drivers/*`)
- [x] Pass M2 unit + fault-propagation suite (`test_sensor_drivers`: 78 assertions) alongside all M1 tests (`5/5` CTest 272 assertions, `12/12` pytest)

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **M2-B (Desktop SIL):** Implement `firmware/sensors/` (LPF + boot gyro calib), `firmware/estimator/` (Mahony AHRS + Baro/GNSS fusion), `firmware/control/` (cascaded PIDs), `firmware/navigation/` (5-WP + RTL)
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
