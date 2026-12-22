# VEGAPILOT Phase 6.3 — MAVLink Security Report

## Remediations

- **`P62-MS-01` (Sender Identity Policy):** `vp_comm_poll()` now verifies `msg.sysid == 255U && msg.compid == 190U` on `COMMAND_LONG` before invoking `cmd_cb`, returning `VP_MAV_RESULT_DENIED` to unauthorized senders. Confirmed by `test_scenario_f_audit_p62_ms01_unsigned_non_gcs_sender_documented`.
- **`P62-MS-02` (Failsafe/Recovery Upload Lockout):** `vp_ap_sil_mav_poll()` now sets `upload_blocked = true` during `VP_ARM_EMERGENCY_STOP`, `VP_ARM_FAILSAFE_ACTIVE`, `VP_FM_RETURN_TO_HOME`, and `VP_FM_LAND`.

## Residual Risk (Phase 7)

Unsigned MAVLink v2 packets are **not** cryptographically authenticated. `sysid=255, compid=190` enforces link-level identity hygiene only; `VP_MAV2_IFLAG_SIGNED` frames remain dropped pending Phase 7 key provisioning, SHA-256 signing, and non-volatile replay protection.
