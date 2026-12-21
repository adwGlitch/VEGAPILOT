# Phase 6 Test Report

**Branch:** `feature/phase6-mavlink` (from `feature/phase5-gcs @ 6daefba`)  

## Observed Verification Results

| Suite | Command | Result |
| :--- | :--- | :--- |
| **Firmware CTest (19 Suites)** | `scripts/build_sim.ps1` + `ctest --test-dir build-sim -V` | **19/19 PASSED** (`86,767` total assertions, 0 failed): 15 M1/M2 regression suites + `test_ringbuf` (33), `test_mavlink` (16), `test_mission_proto` (27), `test_comm_link` (9) |
| **Root M1 Safety & Integration** | `pytest tests/integration tests/safety` | **12/12 PASSED** (`0.07 s`) |
| **Root 6-DOF Closed-Loop SIL** | `python -m pytest tests/simulation -v` | **12/12 PASSED** (`5.05 s`): 5 plant physics tests + 7 closed-loop RTL/landing/failsafe scenarios |
| **GCS Backend + Phase 6 MAVLink/TLOG** | `cd gcs/backend && python -m pytest -v` | **39/39 PASSED** (`25.45 s`), including `test_phase6_mavlink_and_tlog.py` (2 E2E suites) |
| **GCS Frontend Build & Vitest** | `cd gcs/frontend && cmd /c npm run build && cmd /c npm test` | **0 TypeScript errors**, `vite build` succeeded (`dist/index.html` `0.49 kB`, CSS `112.47 kB`, JS `1,686.89 kB`), **19/19 Vitest PASSED** (`6.96 s`) |
| **C99 Static Audit & Size** | `size.exe --totals build-sim/libvegapilot_comm.a` | `13,940 B` `.text`, `0` `.data`, `0` `.bss`, `0` heap/blocking/Windows.h matches |
