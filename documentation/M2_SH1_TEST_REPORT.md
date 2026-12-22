# M2-SH1 Test Report

**Branch:** `feature/m2-safety-hardening` (from `cb4d0bb`)  
**Compiler:** MinGW-w64 GCC `16.2.0` (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`)  
**Build Tool:** CMake `4.4.4` + Ninja `1.13.2`

## Observed Test Results

| Suite | Command | Result |
| :--- | :--- | :--- |
| **Firmware Build** | `powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1` | **PASS** (`0` warnings, `0` errors) |
| **CTest (16 Suites)** | `ctest --test-dir build-sim -V` | **16/16 PASSED** (`0.38 s`), incl. `test_recovery_auth` (`96` assertions, `0` failed) |
| **Root M1 Safety & Integration** | `pytest tests/integration tests/safety` | **12/12 PASSED** (via `build_sim.ps1`, exit `0`) |
| **Root 6-DOF Closed-Loop SIL** | `python -m pytest tests/simulation -v` | **12/12 PASSED** (`6.26 s`) |

## Bug Caught & Fixed During SH1 Testing
- Fixed 3 `-Werror=sign-conversion` warnings on bitwise complement of anonymous enum flags (`~(uint32_t)(...)`).
- Fixed timer-reset defect in `evaluate_recovery_auth_locked()` where stale `caps` previously called `clear_land_timers()` and reset `land_elapsed_start_us` / `batt_unmon_land_start_us`. Auth is now revoked immediately while elapsed timers stay monotonic.
- Preserved legacy M1 compatibility for unmodified `test_arming` and `test_control` when `producers_locked == false`.

## Not Tested on Host
- RV32IM cross-compilation & static SRAM (`<= 180 KB`) measurement.
- Real `mstatus.MIE` CSR masking, NMI behavior, and synchronized PWM shadow registers.
- Physical AGL rangefinder, battery curves, and ESC shutdown latency.
