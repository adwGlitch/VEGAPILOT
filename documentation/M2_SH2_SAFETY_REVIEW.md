# M2-SH2 Independent Safety Review Notes

**Reviewer:** Principal Architect / Integration Lead (self-review — no separate reviewer subagent spawned in this session).

## Verified Safety Properties
- **Mode-Specific Authorization:** `RTL` rejects `VP_REC_AUTH_LAND`, `LAND` rejects `VP_REC_AUTH_RTL`, and generic `vp_safety_motors_allowed()` is no longer sufficient for `vp_rtl` or `vp_land`.
- **Timer Integrity:** Invalid/NULL/stale `vp_recovery_caps_t` submissions revoke `VP_REC_AUTH_NONE` immediately without resetting `land_elapsed_start_us` or `batt_unmon_land_start_us`.
- **Contradiction Latching:** `td_contradiction_latched` stays latched across subsequent valid submissions until confirmed touchdown or explicit `vp_safety_clear_td_contradiction()`.
- **Producer Lock Enforcement:** All 3 `vp_safety_submit_*()` functions enforce `producers_locked && producers_healthy` plus valid handle/role/token.
- **No Unbounded GNSS Wait:** `vp_rtl_step()` advances `elapsed_ms` during discontinuity ticks and aborts after `max_gnss_discont_ms` (`1500 ms` `[UNVALIDATED]`).
- **No Production `vp_safety_set_landed()` Bypass:** `vp_land.c` guards legacy calls strictly under `#ifdef VEGAPILOT_DESKTOP_SIL` and `!safety->producers_locked`.

## Remaining Risks & Deferred Items
- **Phase 6 Follow-up (F-03, F-08, F-09):** Wire MAVLink v2 GCS `HEARTBEAT` (with `sysid`/`compid` + arrival-time checks) to `vp_safety_notify_gcs_heartbeat()` on the Phase 6 branch.
- **Phase 7 Hardware:** External watchdog/kill-switch IC, synchronized PWM shadow registers, real `mstatus.MIE` critical sections, battery characterization, and physical AGL rangefinder.
