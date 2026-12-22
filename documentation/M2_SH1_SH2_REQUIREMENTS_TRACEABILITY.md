# M2-SH1 / SH2 Requirements Traceability Matrix

| Finding | Requirement | Modified File(s) | Test Coverage | Status |
| :--- | :--- | :--- | :--- | :---: |
| AUD-01 | Failsafe `RTL -> LAND` handoff without normal `ARMED` | `vp_arming.{h,c}`, `vp_mode_manager.c`, `vp_autopilot_sil_api.c` | `test_recovery_auth` (`test_aud01_to_aud08_closure`) | **PASS** |
| AUD-02 | No unintended `1000 us` cutoff on `max_gnss_discont_ms` | `vp_rtl.c`, `vp_mode_manager.c` | `test_rtl`, `test_sil_rtl_landing.py` | **PASS** |
| AUD-03 | `vp_land` AGL evidence producer submission API | `vp_land.{h,c}` | `test_recovery_auth` (`test_aud01_to_aud08_closure`) | **PASS** |
| AUD-04 | Mission requires normal auth, aborts on recovery | `vp_mission.c` | `test_mission`, `test_recovery_auth` | **PASS** |
| AUD-05 | Sticky `land_phase_latched` blocks `LAND->NONE->RTL` | `vp_arming.{h,c}` | `test_recovery_auth` (`test_aud01_to_aud08_closure`) | **PASS** |
| AUD-06 | Real monotonic `now_us` on failsafe-exit check | `vp_arming.{h,c}` | `test_recovery_auth` (`test_aud01_to_aud08_closure`) | **PASS** |
| AUD-07 | Reset & overflow-check `max_gnss_discont_ms` | `vp_rtl.c` | `test_recovery_auth` (`test_aud01_to_aud08_closure`) | **PASS** |
| AUD-08 | Critical-section guard on producer validation | `vp_arming.c` | `test_recovery_auth` | **PASS** |
| AUD-09 | Deterministic `vp_ap_sil_step()` tick ordering | `vp_autopilot_sil_api.c` | `test_sil_rtl_landing.py` | **PASS** |
