# M2-SH1 / SH2 Audit Defect Closure Report

**Branch:** `feature/m2-safety-hardening` (from `4a8d7d9`)  
**Status:** All 9 independent audit findings (**AUD-01 through AUD-09**) addressed and verified in desktop SIL.

| Finding | Severity | Resolution |
| :--- | :---: | :--- |
| **AUD-01** | **HIGH** | Added `vp_safety_request_recovery_land_handoff(ctx, now_us)` and allowed `VP_FM_LAND` transition during `VP_ARM_FAILSAFE_ACTIVE` when `h->rtl_auth || h->land_auth` without requiring normal `VP_ARM_ARMED`. Wired handoff/abort call in `vp_autopilot_sil_api.c`. |
| **AUD-02** | **HIGH** | `vp_rtl_step()` now requests `VP_FM_LAND` on `max_gnss_discont_ms` timeout (when `can_land && nav->alt_valid`). `vp_mode_mgr_step()` now transitions out of `VP_FM_RETURN_TO_HOME` on `!h.rtl_capable` even when `gnss_fresh` remains true, preventing mid-air `1000 us` cutoff. |
| **AUD-03** | **HIGH** | Added `vp_land_set_evidence_producer()` and `vp_land_set_agl_sample()` to `vp_land.{h,c}` so `vp_land_step()` submits validated AGL touchdown evidence via `vp_safety_submit_touchdown_evidence()` when `safety->producers_locked` is true. Legacy `vp_safety_set_landed()` remains strictly `#ifdef VEGAPILOT_DESKTOP_SIL && !safety->producers_locked`. |
| **AUD-04** | **HIGH** | Changed `vp_mission_step()` (`vp_mission.c:370`) from `vp_safety_motors_allowed()` to `vp_safety_normal_motors_allowed()`, ensuring mission execution aborts immediately when recovery auth takes over. |
| **AUD-05** | **MEDIUM** | Added sticky `land_phase_latched` in `vp_safety_ctx_t`; once `LAND` is entered or handed off, stale/NULL caps followed by valid RTL caps cannot climb back into `VP_REC_AUTH_RTL` or reset `land_elapsed_start_us` / `batt_unmon_land_start_us`. |
| **AUD-06** | **MEDIUM** | Added `vp_safety_request_mode_at(ctx, now_us, mode)` taking explicit caller monotonic time; `vp_safety_request_mode()` now uses `vp_hal_micros()` when `producers_locked` instead of stale `ctx->last_eval_us`. |
| **AUD-07** | **MEDIUM** | Cleared `gnss_discont_active`/`gnss_discont_start_us` in `begin_rtl_sequence()`, `vp_rtl_reset()`, and `vp_rtl_abort()`; added `max_gnss_discont_ms <= (VP_RTL_HALF_U32_RANGE / 1000U)` bounds check in `valid_rtl_cfg()`. |
| **AUD-08** | **LOW** | Moved `producers_locked`, `producers_healthy`, and `handle_valid_for_role()` validation inside `vp_hal_critical_enter()` / `vp_hal_critical_exit()` across all 3 `vp_safety_submit_*()` functions. |
| **AUD-09** | **LOW** | Re-ordered `vp_ap_sil_step()` so `vp_rtl_step()` / `vp_mode_mgr_step()` run before `vp_land_step()`, ensuring `LAND` uses current-tick `active_mode` and `outer_out.alt_out`. |
