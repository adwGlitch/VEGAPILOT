# M2-SH2 Test Report

**Branch:** `feature/m2-safety-hardening`  
**Compiler:** MinGW-w64 GCC `16.2.0` (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`)  
**Build Tool:** CMake `4.4.4` + Ninja `1.13.2`

## Observed Verification Results

| Suite | Command | Result |
| :--- | :--- | :--- |
| **CMake / Ninja Build** | `powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1` | **PASS** (`0` warnings, `0` errors) |
| **CTest (16 Suites)** | `ctest --test-dir build-sim --output-on-failure` | **16/16 PASSED** (`0.35 s`), incl. `test_recovery_auth` (`120` assertions, `0` failed) & `test_rtl` (`45` assertions, `0` failed) |
| **Root M1 Safety & Integration** | `pytest tests/integration tests/safety` | **12/12 PASSED** (`0.08 s`) |
| **Root 6-DOF Closed-Loop SIL** | `python -m pytest tests/simulation -v` | **12/12 PASSED** (`5.06 s`) |

## Note on Updated Assertion in `tests/unit/test_rtl.c`
Line `282` previously asserted the old defect (`elapsed_ms` paused at `20 ms` during a `20 ms` GNSS discontinuity pulse). Updated to assert the Rev 4 / SH2 requirement that the carrot remains frozen while `elapsed_ms` advances monotonically to `40 ms`.

## Not Tested on Host
- RV32IM cross-compilation & static SRAM (`<= 180 KB`) measurement.
- Bare-metal `mstatus.MIE` CSR masking, NMI handling, and synchronized PWM shadow registers.
- Physical AGL rangefinder, battery curves, and ESC shutoff latency.
