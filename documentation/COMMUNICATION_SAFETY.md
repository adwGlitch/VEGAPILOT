# Communication Safety & Failure-Mode Policies

| Scenario | Observed System Behavior |
| :--- | :--- |
| Corrupted CRC / garbage bytes | Rejected by X.25 CRC-16 check (`rx_crc_err++`), parser resets cleanly to `STX` (`0xFD`) |
| Unknown MAVLink message ID | Counted (`rx_unknown_id++`) and safely skipped without desynchronizing subsequent frames |
| Signed MAVLink v2 packet (`incompat & 0x01`) | 13-byte signature consumed cleanly; packet dropped deterministically (`rx_signed_dropped++`) |
| Sequence gap vs 255->0 rollover | Rollover `255 -> 0` is clean; gaps increment `rx_seq_gaps` |
| GCS heartbeat timeout (`> 3 s`) | `vp_comm.link_state` transitions to `VP_COMM_LINK_TIMEOUT`; onboard M1/M2 safety remains authoritative |
| Interrupted / out-of-order mission upload | Rejected with `MAV_MISSION_INVALID_SEQUENCE` or `TIMEOUT` (`5 s`); prior committed mission preserved |
| E-STOP during upload | Active transfer aborts with `MAV_MISSION_OPERATION_CANCELLED`; HAL PWM locked to `[1000,1000,1000,1000]` |
| `COMMAND_LONG` arm/mode/RTL/land | Routed through `vp_ap_sil_command_*` / M1 `vp_safety_request_arm`; never bypasses pre-arm or E-STOP checks |
| `.tlog` replay active | Read-only isolated session; zero live TX path |
