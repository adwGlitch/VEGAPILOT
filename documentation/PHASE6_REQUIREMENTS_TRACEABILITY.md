# VEGAPILOT Phase 6 Requirements Traceability Matrix

| Requirement | Design / Implementation | Verification | Status |
| :--- | :--- | :--- | :--- |
| **F-03**: Strict GCS `HEARTBEAT` identity (`sysid == 255 && compid == 190 && type == VP_MAV_TYPE_GCS`) | `firmware/communication/src/vp_comm.c` (`vp_comm_poll`) | `tests/unit/test_comm_link.c` (`test_comm_f03_adversarial_heartbeat`) | Implemented & SIL-verified |
| **F-03**: Minimum `HEARTBEAT` payload length (`>= 9`) | `firmware/communication/src/vp_comm.c` (`vp_comm_poll`) | `tests/unit/test_comm_link.c` (`test_comm_f03_adversarial_heartbeat`) | Implemented & SIL-verified |
| **F-03**: Duplicate `seq` rejection & `255 -> 0` wraparound | `vp_comm_t.{has_gcs_seq,last_gcs_seq}` in `vp_comm.{h,c}` | `tests/unit/test_comm_link.c` (`test_comm_f03_adversarial_heartbeat`) | Implemented & SIL-verified |
| **F-03**: Monotonic receiver arrival time (`vp_hal_micros()`) | `firmware/communication/src/vp_comm.c` (`VP_HALF_U32_RANGE`) | Code audit + wrap-safe arithmetic | Implemented |
| **F-03**: Decoupled liveness callback to safety core | `vp_comm_gcs_hb_cb_t` -> `ap_sil_gcs_hb_cb` -> `vp_safety_notify_gcs_heartbeat()` | `tests/unit/test_comm_link.c` + independent review | Implemented & SIL-verified |
| **F-08**: `COMMAND_LONG` length (`>= 32`) & target addressing | `firmware/communication/src/vp_comm.c` (`vp_comm_poll`) | `tests/unit/test_comm_link.c` (`test_comm_f08_command_target_and_length`) | Implemented & SIL-verified |
| **F-08**: `NaN`/`Inf` rejection & exact float values for `ARM_DISARM` / force-disarm | `firmware/core/vp_autopilot_sil_api.c` (`ap_sil_mav_cmd_cb`) | Code audit + strict C99 build + independent review | Implemented |
| **F-08**: Explicit allow-list for `DO_SET_MODE` (blocks `DISARMED`, `DEGRADED`, `EMERGENCY_STOP`) | `firmware/core/vp_autopilot_sil_api.c` (`ap_sil_mav_cmd_cb`) | Code audit + independent review | Implemented |
| **F-09**: `GLOBAL_POSITION_INT` `INT32_MAX`/`UINT16_MAX` validity sentinels & `fmodf` yaw normalization | `firmware/core/vp_autopilot_sil_api.c` (`vp_ap_sil_step`) | Code audit + strict C99 build + independent review | Implemented |
| **F-09**: `VFR_HUD` finite/bounds guards | `firmware/core/vp_autopilot_sil_api.c` (`vp_ap_sil_step`) | Code audit + strict C99 build | Implemented |
| **AUD-01 / AUD-09**: SH2 tick ordering & RTL-to-LAND recovery handoff preserved | `firmware/core/vp_autopilot_sil_api.c` (`vp_ap_sil_step`) | `tests/simulation/test_sil_rtl_landing.py` (12/12) | Preserved & SIL-verified |
| **M1/SH1/SH2 Safety Invariants** | `firmware/failsafe/vp_arming.c` | `test_arming`, `test_recovery_auth`, `tests/safety/test_safety_invariants.py` | Preserved & SIL-verified |
| **MAVLink v2 Signing / Replay Auth** | `VP_MAV2_IFLAG_SIGNED` dropped (`rx_signed_dropped++`) | `tests/unit/test_mavlink.c` | Deferred to Phase 7 |
