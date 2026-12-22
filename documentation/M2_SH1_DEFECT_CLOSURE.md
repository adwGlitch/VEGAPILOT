# M2-SH1 Defect Closure Report

**Branch:** `feature/m2-safety-hardening` (base `d7d36bd`)

| Defect ID | Severity | Resolution | Regression Evidence |
| :--- | :---: | :--- | :--- |
| **SH1-D1** | **HIGH** | Removed `clear_land_timers(ctx)` from `vp_safety_submit_recovery_caps()` on NULL/invalid/stale caps while keeping immediate `ctx->recovery_auth = VP_REC_AUTH_NONE` revocation. | `test_sh1_defects_and_sh2_mode_auth_separation` verifies both `land_elapsed_start_us` and `batt_unmon_land_start_us` stay unchanged. |
| **SH1-D2** | **MEDIUM** | Stopped clearing `ctx->td_contradiction_latched` at the top of `vp_safety_submit_touchdown_evidence()`. Now latches until confirmed touchdown or explicit `vp_safety_clear_td_contradiction()`. | `test_sh1_defects_and_sh2_mode_auth_separation` verifies flag remains latched across a subsequent valid candidate. |
| **SH1-D3** | **MEDIUM** | Added `ctx->producers_locked && ctx->producers_healthy` guards inside `vp_safety_submit_recovery_caps()`, `vp_safety_submit_liftoff_evidence()`, and `vp_safety_submit_touchdown_evidence()`. | `test_sh1_defects_and_sh2_mode_auth_separation` verifies evidence submitted while unlocked is rejected. |
| **SH1-D4** | **LOW** | Guarded remaining `vp_safety_set_landed(safety, true)` calls in `vp_land.c` strictly under `#ifdef VEGAPILOT_DESKTOP_SIL` and `!safety->producers_locked`. | Verified via build and `git grep`. |
