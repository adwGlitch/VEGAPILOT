# VEGAPILOT Phase 6.4 — System Regression Report

**Baseline:** `23bd439` (`feature/phase6-3-defect-remediation`)  
**Branch:** `feature/phase6-4-software-qualification`

| Suite | Command | Result |
| :--- | :--- | :--- |
| Strict C99 Build + CTest | `powershell -ExecutionPolicy Bypass -File .\scripts\build_sim.ps1` | **20/20 PASSED** (`0.42 s`, 0 warnings) |
| M1 Safety & Integration pytest | *(via `build_sim.ps1`)* | **12/12 PASSED** (`0.06 s`) |
| 6-DOF Closed-Loop SIL pytest | `python -m pytest tests/simulation -v` | **18/18 PASSED** (`5.98 s`, `producers_locked == true`) |
| GCS Backend pytest (single full run) | `Set-Location gcs/backend; python -m pytest -v` | **41/41 PASSED** (`24.53 s`, 0 skipped, 0 failed) |
| GCS Frontend build + Vitest | `Set-Location gcs/frontend; cmd /c npm run build; cmd /c npm test` | **PASS** (0 TS errors, 3/3 files, **21/21 PASSED**, `7.45 s`) |
| Firmware heap-allocation audit | `Select-String ... \b(malloc\|calloc\|realloc\|free)\s*\(` | **0** occurrences |
