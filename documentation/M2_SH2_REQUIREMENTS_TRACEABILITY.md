# M2-SH2 Requirements Traceability Matrix

| Req ID | Requirement | File(s) | Test Coverage | Status |
| :--- | :--- | :--- | :--- | :---: |
| SH1-D1 | Invalid/NULL/stale caps must not reset land/grace timers | `vp_arming.c` | `test_recovery_auth` | **PASS** |
| SH1-D2 | Touchdown contradiction stays genuinely latched | `vp_arming.c` | `test_recovery_auth` | **PASS** |
| SH1-D3 | Unlocked/unhealthy producers reject evidence | `vp_arming.c` | `test_recovery_auth` | **PASS** |
| SH2-01 | Mode-specific `RTL` vs. `LAND` authorization separation | `vp_arming.c`, `vp_mode_manager.c`, `vp_rtl.c`, `vp_land.c` | `test_recovery_auth`, `test_flight_modes` | **PASS** |
| SH2-02 | Explicit `imu_ok && att_ok` check for recovery `RTL` | `vp_mode_manager.c` | `test_flight_modes`, `test_rtl_land_safety` | **PASS** |
| SH2-03 | Bounded GNSS discontinuity & monotonic `elapsed_ms` in `RTL` | `vp_rtl.h`, `vp_rtl.c` | `test_rtl` | **PASS** |
| SH2-04 | Unconditional `!attitude_healthy` rejection in `vp_alt_ctl` recovery `LAND` | `vp_alt_ctl.c` | `test_recovery_auth` | **PASS** |
| SH2-05 | Zero unguarded production `vp_safety_set_landed()` calls in `vp_land.c` | `vp_land.c` | Build + `git grep` | **PASS** |
| SH2-06 | Zero regressions in M1/M2 CTest & 6-DOF SIL | All | `16/16` CTest, `24/24` pytest | **PASS** |
