# VEGAPILOT GCS Simulation Integration Contract

**Autopilot Library:** `build-sim/vegapilot_autopilot_sil.dll` (`firmware/core/vp_autopilot_sil_api.h`)  
**Plant Environment:** `simulation/` (`RigidBody6DOF`, `ActuatorBatteryModel`, `WindField`, `SensorSuite`, `VehicleParams`)

---

## 1. Verified C ABI Symbols Integrated

Verified via `objdump -p build-sim/vegapilot_autopilot_sil.dll`:
- Lifecycle & Stepping: `vp_ap_sil_init`, `vp_ap_sil_step`, `vp_ap_sil_get_status`
- Sensor Feeds: `vp_ap_sil_set_imu`, `vp_ap_sil_set_mag`, `vp_ap_sil_set_baro`, `vp_ap_sil_set_gnss`, `vp_ap_sil_set_battery`, `vp_ap_sil_set_rc`
- Plant/Fault Hooks: `vp_ap_sil_set_landed`, `vp_ap_sil_force_watchdog_trip`
- Safety/Flight Commands: `vp_ap_sil_command_arm`, `vp_ap_sil_command_disarm`, `vp_ap_sil_command_mode`, `vp_ap_sil_set_home_current`, `vp_ap_sil_command_rtl`, `vp_ap_sil_command_land`, `vp_ap_sil_set_setpoint_ned`, `vp_ap_sil_command_emergency_stop`, `vp_ap_sil_clear_emergency_stop`

## 2. Telemetry Attribution (No Fabricated Readings)

| Category | Source in GCS Packet | Honesty Guarantee |
| :--- | :--- | :--- |
| Arming, Mode, Setpoint Owner, RTL/Land states, PWM `[0..3]`, Attitude Euler, Estimated NED Pos/Vel/Alt, Failsafe bitmasks | Directly from `vp_ap_sil_get_status()` | 100% C99 firmware output |
| Vehicle Lat/Lon | Geodetic projection around configured `VehicleParams.sensors` origin using C99 `est_pos_ned_m` | Derived from C99 nav estimate |
| Battery V / SoC %, GNSS Fix/Sats/HDOP, Raw Sensor Timestamps | `ActuatorBatteryModel` + `SensorSuite` (`SIMULATED_PLANT`) | Explicitly marked simulated |
| Hardware serial number, ARIES v3 MCU temp, physical board status, autonomous `vp_mission` firmware execution | `null` / `UNSUPPORTED_IN_SIL_ABI` | Never fabricated |
