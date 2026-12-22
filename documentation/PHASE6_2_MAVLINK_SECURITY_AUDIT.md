# VEGAPILOT Phase 6.2 — MAVLink Security Audit

**Agent:** Agent C (MAVLink Security Auditor), verified by Agent F (Independent Principal Reviewer)  
**Overall Status:** **FAIL** *(2 confirmed HIGH findings open awaiting approval)*

## Liveness vs. Identity vs. Cryptographic Authentication

| Property | Status | Evidence |
| :--- | :--- | :--- |
| **Link Liveness (F-03)** | Implemented *(non-consecutive replay caveat)* | `HEARTBEAT` 3 s timeout, monotonic `now_us`, `dup_seq` check; callback updates liveness only. |
| **Sender Identity** | **Partial / Inconsistent** | Enforced on `HEARTBEAT` (`255/190`, `MAV_TYPE_GCS`). **Missing** on `COMMAND_LONG` (`P62-MS-01`) and `MISSION_*` (`P62-MS-03`). |
| **Cryptographic Auth** | **Not Implemented (Phase 7)** | `VP_MAV2_IFLAG_SIGNED` frames are deterministically dropped (`rx_signed_dropped++`). |

## Findings

| ID | Severity | Location | Summary |
| :--- | :---: | :--- | :--- |
| **P62-MS-01** | **HIGH** | `firmware/communication/src/vp_comm.c:171-193` | `COMMAND_LONG` accepts commands from any `sysid`/`compid` (confirmed by Agent F and reproduced in `test_scenario_f_audit_p62_ms01_unsigned_non_gcs_sender_documented`). |
| **P62-MS-02** | **HIGH** | `firmware/core/vp_autopilot_sil_api.c:914-928` | `vp_ap_sil_mav_poll()` only blocks mission upload on `VP_ARM_EMERGENCY_STOP`, not `VP_ARM_FAILSAFE_ACTIVE`. |
| **P62-MS-03** | **MEDIUM** | `firmware/communication/src/vp_mission_proto.c:180-383` | `MISSION_*` handlers omit sender and payload target identity checks. |
| **P62-MS-04** | **MEDIUM** | `firmware/communication/src/vp_mavlink.c:167-191` | Unknown MAVLink v2 `incompat_flags` bits `1..7` silently accepted. |
| **P62-MS-05** | **MEDIUM** | `firmware/communication/src/vp_mission_proto.c:352-375`, `vp_mission.c:183-199` | Mission upload rollback calls `vp_mission_load_and_validate()`, resetting `mgr->report` progress. |
| **P62-MS-06** | **MEDIUM** | `firmware/core/vp_autopilot_sil_api.c:515-538` | `SYS_STATUS` float-to-int conversions unclamped; `ATTITUDE` lacks `valid`/`isfinite()` guards; `VFR_HUD` `sqrtf` lacks post-`isfinite` check. |
| **P62-MS-07..11** | **LOW** | `vp_comm.c`, `vp_mavlink.c`, `vp_mission_proto.c` | Consecutive-only `dup_seq`; unchecked secondary `COMMAND_LONG` params; `tx_ring_overflow` not incremented on pre-check drop; global `last_seq`; missing min-len checks in `vp_mproto_handle_msg`. |
