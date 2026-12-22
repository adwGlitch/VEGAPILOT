# VEGAPILOT Phase 6 Communication Security Report

**Evidence Status:** Desktop SIL only — unsigned transport is **not** cryptographically authenticated.

## 1. Threat Mitigations Implemented in This Integration

1. **Spoofed / Malformed GCS Heartbeats (F-03):**
   - Previously `vp_comm.c` accepted frames using `sender_type == VP_MAV_TYPE_GCS || msg.sysid == 255U`, without checking `compid`, payload length, duplicate sequence numbers, or monotonic receiver arrival time.
   - Now requires **all** of: `msg.len >= 9U`, `msg.sysid == 255U`, `msg.compid == 190U`, `type == VP_MAV_TYPE_GCS`, non-duplicate per-GCS `seq`, and forward-monotonic `vp_hal_micros()` arrival timestamp.
   - **Separation of Authority:** `HEARTBEAT` arrival notifies `vp_safety_notify_gcs_heartbeat()` for link-liveness timing only. It does **not** arm the vehicle, change flight mode, grant recovery motor authorization, or clear latched faults.

2. **Malformed / Unauthorized `COMMAND_LONG` Frames (F-08):**
   - `vp_comm.c` enforces `msg.len >= 32U` (denying truncated payloads before invoking callbacks) and checks `target_system`/`target_component` (`0` broadcast or exact match to `comm->sysid`/`comm->compid`).
   - `ap_sil_mav_cmd_cb()` verifies `isfinite()` on all used parameters. `NaN` can no longer silently fall through to disarm.
   - `ARM_DISARM` requires exact `1.0f` (arm) or `0.0f` (disarm), and force-disarm requires exact `21196.0f`.
   - `DO_SET_MODE` uses an explicit allow-list (`MANUAL`, `ALTITUDE_HOLD`, `POSITION_HOLD`, `AUTONOMOUS`, `RETURN_TO_HOME`, `LAND`), rejecting `DISARMED`, `DEGRADED`, `EMERGENCY_STOP`, negative, fractional, and out-of-range values.

3. **Invalid Telemetry Sentinels & C99 UB Prevention (F-09):**
   - `GLOBAL_POSITION_INT` emits `INT32_MAX` for invalid/non-finite latitude, longitude, or altitude and `UINT16_MAX` for invalid/non-finite heading.
   - Heading normalization uses `fmodf(yaw_deg, 360.0f)` into `[0, 35999]` cdeg instead of a single `+ 360.0f`.
   - Velocity fields saturate cleanly into `int16_t` only when `vel_valid` and finite.

## 2. Residual Security Limitations (Phase 7)

- **No Cryptographic Authentication on Unsigned Links:** CRC-16/X.25 protects against accidental bit corruption only, not an active attacker forging `sysid=255, compid=190, type=GCS`.
- **Signed Frames Dropped:** `VP_MAV2_IFLAG_SIGNED` packets are drained and deterministically dropped (`rx_signed_dropped++`). Hardware key storage, SHA-256 signing, and persistent replay-counter storage remain Phase 7 deliverables.
