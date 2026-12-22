# VEGAPILOT Phase 6.3 — Firmware Safety Report

## Key Fixes

1. **Touchdown Validation (`P62-SA-01`):** Removed both `#ifdef VEGAPILOT_DESKTOP_SIL` calls to `vp_safety_set_landed(safety, true)` from `vp_land_step()`. Touchdown evidence (`vp_touchdown_evidence_t`) is now submitted continuously throughout `VP_LAND_TOUCHDOWN_CONFIRM` via the locked `VP_EVID_ROLE_LAND` handle so `vp_safety_submit_touchdown_evidence()` runs its full `VP_TD_CONFIRM_MS` (600 ms) AGL truth-table debounce.
2. **Freshness Timebase (`P62-SA-02`):** `vp_safety_recovery_motors_allowed()` now delegates to `vp_safety_recovery_motors_allowed_at(ctx, vp_hal_micros())`, eliminating stale `ctx->last_eval_us` checks when the safety loop stalls.
3. **Locked SH1 Producer Lifecycle (`P62-NC-01`):** `vp_ap_sil_init()` registers all 3 mandatory SH1 producer roles (`CAPS`, `LAND`, `LIFTOFF`), binds `vp_land_set_evidence_producer()`, and calls `vp_safety_lock_producers()`. Also fixed a swapped `(contact_state, valid)` argument order in `vp_land_set_agl_sample()` callers.
4. **RTL-to-LAND Ordering (`P62-NC-03`):** Added `vp_rtl_step_with_safety()` so `vp_safety_request_recovery_land_handoff()` runs **before** `vp_mode_mgr_step()` without casting away `const` on `mode_in->safety`.
5. **Watchdog Lockout (`P62-SA-06`):** Enforced `!g_ap.watchdog_forced && !vp_hal_watchdog_tripped()` inside `ap_sil_motor_auth_cb()` and checked `vp_hal_pwm_write_us()` return status before keeping armed motor outputs.

## Limitations

Desktop SIL uses a synthetic AGL feed derived from `nav_state.altitude_m`. Physical AGL rangefinder validation, RV32IM timing, and `mstatus.MIE` masking remain Phase 7 deliverables.
