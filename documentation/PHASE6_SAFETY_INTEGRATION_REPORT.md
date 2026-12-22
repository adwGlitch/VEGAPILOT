# VEGAPILOT Phase 6 Safety Integration Report

**Branch:** `feature/phase6-safety-integration`  
**Safety Base:** `e9bede8cc99f13ef09cc79d120ad52211eee071a` (`feature/m2-safety-hardening`, AUD-01..AUD-09 closed)  
**Merged Communication/GCS Branch:** `8ce5182b142f5fff8afce277f4d323c09c2b79d9` (`feature/phase6-1-mission-planner`)  
**Scope:** Desktop SIL integration only — **NOT** hardware-validated, **NOT** flight-ready.

## 1. Summary

This integration merges the Phase 6 MAVLink v2 communication stack and Phase 6.1 GCS Mission Planner onto the hardened M2-SH1/SH2 safety baseline (`e9bede8`) via a `--no-ff` merge. Only `CMakeLists.txt` conflicted during the merge and was resolved to preserve:

- All 20 C99 unit tests (`test_recovery_auth` from M2-SH1/SH2 + `test_ringbuf`, `test_mavlink`, `test_mission_proto`, `test_comm_link` from Phase 6).
- Decoupling of `vegapilot_core` from `vegapilot_hal_sim` via `$<LINK_GROUP:RESCAN,...>` in the SIM unit-test target link list.
- SH2 AUD-01 / AUD-09 execution order in `firmware/core/vp_autopilot_sil_api.c` (`vp_rtl_step` executes before `vp_land_step`, and failsafe RTL-to-LAND handoff calls `vp_safety_request_recovery_land_handoff`).

## 2. Hardening Implemented

| Finding | Summary | Files Modified |
| :--- | :--- | :--- |
| **F-03** | Strict GCS `HEARTBEAT` validation (`len >= 9`, `sysid == 255 && compid == 190 && type == VP_MAV_TYPE_GCS`), per-GCS duplicate `seq` rejection, monotonic receiver arrival-time check (`uint32_t` half-range wrap-safe), and decoupled `vp_comm_gcs_hb_cb_t` wired to `vp_safety_notify_gcs_heartbeat()`. | `firmware/communication/include/vp_comm.h`, `firmware/communication/src/vp_comm.c`, `firmware/core/vp_autopilot_sil_api.c` |
| **F-08** | `COMMAND_LONG` minimum payload length (`>= 32` bytes), `target_system`/`target_component` addressing check, `isfinite()` checks on all used `params[]`, exact `0.0f`/`1.0f` for `ARM_DISARM`, exact `0.0f`/`21196.0f` for force-disarm, and explicit allow-list for `DO_SET_MODE` (rejects `DISARMED`, `DEGRADED`, `EMERGENCY_STOP`, negative, fractional, and unknown values). | `firmware/communication/src/vp_comm.c`, `firmware/core/vp_autopilot_sil_api.c` |
| **F-09** | `GLOBAL_POSITION_INT` emits `INT32_MAX` when origin, position, or altitude is invalid or non-finite; velocity fields saturate safely to `int16_t` when `vel_valid`; heading uses `fmodf(yaw_deg, 360.0f)` normalized to `[0, 35999]` cdeg when valid/finite, else `UINT16_MAX`. `VFR_HUD` guards all float-to-integer conversions against `NaN`/`Inf`. | `firmware/core/vp_autopilot_sil_api.c` |

## 3. Preserved Safety Boundaries

- `vp_comm` does **not** include `vp_arming.h` and cannot grant normal or recovery motor authorization.
- Receiving a valid GCS `HEARTBEAT` updates link liveness only; it never arms the vehicle or clears latched critical faults.
- Physical hardware actuation remains impossible on desktop (`VEGAPILOT_DESKTOP_SIL=1`).
- Unsigned MAVLink v2 links are **not** cryptographically authenticated; `VP_MAV2_IFLAG_SIGNED` frames continue to be deterministically dropped (`rx_signed_dropped++`) until Phase 7 key provisioning and replay protection.
