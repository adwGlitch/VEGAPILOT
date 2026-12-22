# M2-SH1 Independent Safety Review Notes

**Reviewer:** Principal Architect / Integration Lead (self-review — no separate reviewer subagent spawned in this session).

## Findings Resolved Before Completion
1. **Stale-Caps Timer Reset (HIGH):** Initial `evaluate_recovery_auth_locked()` called `clear_land_timers()` on stale `caps`, which would have reset the bounded battery-grace and `LAND` timeout clocks. **Fixed:** Stale caps revoke `recovery_auth = VP_REC_AUTH_NONE` immediately while preserving elapsed timers until exit from `FAILSAFE_ACTIVE`, entry into `RTL`, `EMERGENCY_STOP`, or confirmed `LANDED`.
2. **Sign Conversion Warnings (MEDIUM):** GCC `-Werror=sign-conversion` caught bitwise complement on anonymous enum values. **Fixed** with explicit `~(uint32_t)(...)` casts.
3. **Legacy M1 Disarm/Sticky Compatibility (MEDIUM):** `test_arming` and `test_control` assume legacy M1 `landed = true` and non-sticky disarmed flags when SH1 producers are not bound. **Fixed** cleanly via `ctx->producers_locked` gating without weakening any SH1 invariant or editing any legacy test.

## Remaining SH2 / Phase 7 Items
- **SH2:** Wire `vp_mode_manager.c`, `vp_rtl.c`, `vp_land.c` (replace direct `vp_safety_set_landed()` calls at lines `302, 439`), `vp_alt_ctl.c`, and `vp_autopilot_sil_api.c` to SH1 producer handles and evidence submission APIs.
- **Phase 7:** Hardware watchdog IC, synchronized PWM shadow registers, real `mstatus.MIE` critical sections, battery characterization, and AGL rangefinder validation.
