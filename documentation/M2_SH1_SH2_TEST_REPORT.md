# M2-SH1 / SH2 Audit Closure Test Report

**Branch:** `feature/m2-safety-hardening`  
**Compiler:** MinGW-w64 GCC `16.2.0` (`-std=c99 -Wall -Wextra -Wpedantic -Werror -Wshadow -Wconversion`)

## Observed Verification Results

| Suite | Command | Result |
| :--- | :--- | :--- |
| **CMake / Ninja Build** | `powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1` | **PASS** (`0` warnings, `0` errors) |
| **CTest (16 Suites)** | `ctest --test-dir build-sim --output-on-failure` | **16/16 PASSED** (`0.45 s`) |
| **Root M1 Safety & Integration** | `pytest tests/integration tests/safety` | **12/12 PASSED** (`0.18 s`) |
| **Root 6-DOF Closed-Loop SIL** | `python -m pytest tests/simulation -v` | **12/12 PASSED** (`6.37 s`) |

## Notable Verification Observation
- Updated `test_recovery_auth.c` lines `356` and `361` to call `vp_safety_request_mode_at(&ctx, t, VP_MODE_MANUAL_STABILIZE)`, confirming **AUD-06**: `vp_safety_request_mode()` now uses real `vp_hal_micros()` rather than reusing stale `ctx->last_eval_us`.

## Not Tested on Host
- RV32IM cross-compilation & static SRAM (`<= 180 KB`) measurement.
- Real `mstatus.MIE` CSR masking, NMI handling, and synchronized PWM shadow registers.
- Physical AGL rangefinder, battery curves, and ESC shutoff latency.
