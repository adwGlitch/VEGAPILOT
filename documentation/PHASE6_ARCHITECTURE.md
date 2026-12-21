# Phase 6 Architecture — MAVLink v2 Communication & Autonomous Mission Upload

**Branch:** `feature/phase6-mavlink` (branched from `feature/phase5-gcs @ 6daefba`)  
**Status:** COMPLETE (Local Desktop SIL — Zero Physical Hardware Claims)  

## Data Flow

```
VEGAPILOT GCS Frontend (React/TS/Vite)
        |
        | REST (/api/v1/mavlink/*, /api/v1/logs/tlog/*) + WebSocket (/ws/telemetry)
        v
FastAPI Backend (gcs/backend/)
        |
        | MavlinkV2Codec (pymavlink 2.4.50, MIT) + SilMavlinkTransport
        v
Raw MAVLink v2 Byte Stream (0xFD, CRC-16/MCRF4XX)
        |
        | vp_ap_sil_mav_{write_rx,read_tx,poll,get_stats}
        v
C99 Firmware Communication Layer (firmware/communication/)
   - vp_ringbuf (RX 1024 B / TX 2048 B)
   - vp_mavlink (streaming parser + encoder, zero-heap, zero unaligned casts)
   - vp_mission_proto (atomic staging/validation/commit/readback FSM)
   - vp_comm (heartbeat 1 Hz TX / 3 s RX timeout, COMMAND_LONG/ACK dispatch)
        |
        v
Existing C99 Autopilot (vp_mission_mgr, vp_mode_mgr, vp_safety_*, vp_rtl, vp_land)
```

## Non-Negotiable Safety Rules Preserved
1. `vp_comm` never touches PWM outputs or directly arms motors.
2. Mission acceptance/storage (`MAV_MISSION_ACCEPTED`) is strictly separate from execution authorization.
3. Failed, malformed, out-of-order, timed-out, or aborted transfers preserve the previously committed mission atomically.
4. `.tlog` replay runs strictly read-only, completely isolated from live autopilot TX.
5. `feature/m2-sensor-drivers` (`cb4d0bb`) and `feature/phase5-gcs` (`6daefba`) remain untouched.
