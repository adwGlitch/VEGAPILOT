# VEGAPILOT Phase 6.4 — MEDIUM, LOW & Follow-Up Findings Register

## Disposition Summary

- **Closed in Phase 6.3:** `P62-SA-06` (`CLOSED` — watchdog check in `ap_sil_motor_auth_cb` + `vp_hal_pwm_write_us` return status checked).
- **Remaining MEDIUM (18):** `ACCEPTED RISK` (non-blocking for desktop SIL RC; tracked for Phase 6.5 hardening / Phase 7):
  - Safety: `P62-SA-03` (legacy unlocked branch in `vp_core.c`), `P62-SA-04` (`flight_mode` overwrite on stale caps), `P62-SA-05` (`gcs_ok_timing_active` unenforced), `P62-SA-07` (`td_contradiction_latched` diagnostic-only).
  - Nav/Control: `P62-NC-05` (unused `yaw_deg` / stale `has_custom_sp`), `P62-NC-06` (stale `last_baro_ok_us`/`last_gnss_ok_us` refresh), `P62-NC-07` (baro/GNSS skew), `P62-NC-08` (`vp_mission_step` sub-ms dwell & SIL wiring).
  - MAVLink: `P62-MS-03` (`MISSION_*` sender/target check), `P62-MS-04` (unknown `incompat_flags`), `P62-MS-05` (rollback resets `mgr->report`), `P62-MS-06` (`SYS_STATUS`/`ATTITUDE`/`VFR_HUD` clamping/guards).
  - GCS: `P62-GCS-05` (`wp.seq` contiguity), `P62-GCS-06` (blank/`NaN` coerced to `0`), `P62-GCS-07` (`MISSION_REQUEST_INT` retry), `P62-GCS-08` (`max_speed_mps` readback diff), `P62-GCS-09` (dirty draft readback badge), `P62-GCS-10` (in-memory upload store & TX-only `heartbeat_age_ms`).
- **Remaining LOW (16):** `ACCEPTED RISK` (`P62-SA-08..10`, `P62-NC-09..11`, `P62-MS-07..11`, `P62-GCS-11..15`).
- **Phase 6.3 Reviewer Follow-Up Notes (5):**
  1. `vp_autopilot_sil_api.c`: `caps.gnss_discont_exceeded = g_ap.rtl.gnss_discont_active` (fail-closed; `ACCEPTED RISK`).
  2. `vp_autopilot_sil_api.c`: post-step `recovery_land_handoff` fallback (`STILL OPEN` — low risk; guard with `active_mode == VP_FM_LAND` in next pass).
  3. `vp_land.c`: `td_ev.baro_channel_ok = nav->baro_fresh || nav->alt_valid` (`ACCEPTED RISK` for SIL; tighten to `nav->baro_fresh` for Phase 7).
  4. `routes_mavlink.py`: `mission_status` WS event not emitted on `409`/`422` pre-upload rejection (`STILL OPEN` — minor UX).
  5. `tests/unit/test_landing.c:542`: cosmetic indentation (`STILL OPEN` — trivial).
