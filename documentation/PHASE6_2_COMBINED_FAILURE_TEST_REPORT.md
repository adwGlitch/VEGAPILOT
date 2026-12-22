# VEGAPILOT Phase 6.2 — Combined Failure Test Report

**Environment:** Windows 10, Python 3.11.9, MinGW-W64 GCC 16.2.0 (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`), CMake 4.4.4, Ninja 1.13.2.

## Existing Regression Suites (Executed Unmodified)

| Suite | Command | Result |
| :--- | :--- | :--- |
| **Strict C99 Build + CTest** | `powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1` | **20/20 PASSED** (`0.47 s`, 0 warnings) |
| **M1 Safety & Integration pytest** | *(via `build_sim.ps1`)* | **12/12 PASSED** (`0.13 s`) |
| **6-DOF Closed-Loop SIL pytest** | `python -m pytest tests/simulation -v` | **18/18 PASSED** (`5.93 s`, includes 6 new Phase 6.2 tests) |
| **GCS Backend pytest** | `cd gcs/backend; python -m pytest -v` | **41/41 PASSED** (`25.65 s`) |
| **GCS Frontend Build + Vitest** | `cd gcs/frontend; cmd /c npm run build; cmd /c npm test` | **PASS** (0 TS errors, 3/3 files, **21/21 PASSED**, `8.71 s`) |

## New Phase 6.2 Combined Failure Tests (`tests/simulation/test_phase6_2_combined_failures.py`)

1. `test_scenario_b_gcs_heartbeat_loss_and_reconnect_no_auto_rearm`: Verifies valid GCS `HEARTBEAT`, 3 s timeout, and reconnect never auto-arm and keep PWM locked at `1000 us`.
2. `test_scenario_f_estop_airborne_and_command_long_nan_rejected`: Verifies airborne E-STOP forces `1000 us`, drains saturated 2048 B TX ring, and rejects `NaN` `ARM_DISARM`, `DO_SET_MODE(EMERGENCY_STOP=8)`, and bad force-disarm magic (`12345.0`) with `MAV_RESULT_DENIED`.
3. `test_scenario_f_global_position_int_invalid_sentinels`: Verifies `INT32_MAX` lat/lon/alt and `UINT16_MAX` heading when GNSS/baro/attitude are absent.
4. `test_scenario_a_c_rc_and_gnss_combined_rtl_land`: Verifies nominal closed-loop RTL climb → cruise → hover → LAND handoff → disarmed `LANDED`.
5. `test_scenario_d_invalid_battery_telemetry_not_treated_as_ok_for_arming`: Verifies invalid battery telemetry blocks arming and keeps PWM locked at `1000 us`.
6. `test_scenario_f_audit_p62_ms01_unsigned_non_gcs_sender_documented`: Reproduces and documents confirmed open finding **P62-MS-01** (`COMMAND_LONG` from `sysid=42, compid=7` is not rejected for sender identity).
