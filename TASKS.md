# VEGAPILOT Active Task Board

## M1 Tasks — MERGED (`origin/main` @ `0d89a2d`)
- [x] M1 firmware foundation, PR #1 safety review corrections, and merge into `origin/main`

## M2-A through M2-B5.2 Tasks (`feature/m2-sensor-drivers @ cb4d0bb`) — COMPLETE (Local)
- [x] M2-A driver contracts, M2-B1 sensor processing, M2-B2 Mahony AHRS, M2-B3 NavEst, M2-B4.1..B4.3 controllers + mode manager, M2-B5.1 5-WP mission manager, M2-B5.2 RTL + Controlled Landing + 6-DOF closed-loop SIL (`15/15` CTest, `24/24` pytest)

## Phase 5 Tasks (`feature/phase5-gcs`) — COMPLETE (Local)
- [x] Define GCS architecture, REST v1 & WebSocket `schema 1.0.0` contracts, security/safety boundaries (`gcs/*.md`)
- [x] Build SIL telemetry adapter (`SilRuntime`) binding `vegapilot_autopilot_sil.dll` + `simulation/` 6-DOF plant (`9/9` unit tests)
- [x] Build FastAPI + SQLite (`missions`, `events`, bounded `telemetry_samples`) + WebSocket broadcaster + `vp_mission.c` WGS-84 validator + honest HTTP `501` mission upload preview boundary
- [x] Build 12-screen dark aerospace React/TS/Tailwind/MapLibre/Chart.js frontend (`AppShell`, `ArtificialHorizon`, offline `TacticalMapCanvas` + SVG fallback, `TelemetryChart`, `MotorBarGrid`, all 12 screens)
- [x] Execute Independent QA, Security, Adversarial (`NaN`/Inf, recursion depth, SQLi, E-STOP, WS reconnect, SQLite restart) & Live Proxy E2E (`37/37` backend pytest, `19/19` frontend Vitest, `vite build`, live Uvicorn+Vite E2E, `15/15` CTest + `24/24` root pytest regression)

## Phase 6 Tasks (`feature/phase6-mavlink`) — COMPLETE (Local)
- [x] Verify official MAVLink v2 IDs, wire formats & `CRC_EXTRA` bytes against `pymavlink 2.4.50`
- [x] Implement portable C99 `vegapilot_comm` (`vp_ringbuf`, `vp_mavlink`, `vp_mission_proto`, `vp_comm`) with zero heap & zero warnings
- [x] Expose additive `vp_ap_sil_mav_*` C ABI inside `vegapilot_autopilot_sil.dll` + Python `gcs/communication/` transport & mission upload/readback coordinator
- [x] Implement binary `.tlog` recording & strictly isolated read-only replay (`gcs/backend/app/services/logging/tlog.py`) + `/api/v1/mavlink/*` & `/api/v1/logs/tlog/*` routes + `MavlinkTlogPanel`
- [x] Verify `19/19` CTest (`86,767` assertions), `12/12` M1 integration/safety, `39/39` GCS backend pytest

## Phase 6.1 Tasks (`feature/phase6-1-mission-planner`) — COMPLETE (Local)
- [x] Integrate `<MissionUploadPanel />` into `MissionPlannerPage` with explicit confirmation gate, firmware `MISSION_ACK`, side-by-side readback comparison, and locked execution boundary
- [x] Add bounded `MissionTransactionStore` (`50` max, idempotency keys, concurrent upload `409`, `/uploads`, `/uploads/{id}`, `/cancel`) + `heartbeat_age_ms` & transfer counters
- [x] Add replay timeline scrubber, `playback_speed` (`0.25x–8.0x`), `duration_ms`, and `progress` to `.tlog` replay UX
- [x] Document MAVLink v2 signing readiness (`documentation/MAVLINK_SIGNING_READINESS.md`) and verify `41/41` backend pytest, `0` TS errors / `vite build`, `21/21` frontend Vitest

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **Phase 7 (Blocked on Hardware):** ARIES v3 `hal_aries_v3`, UART RF driver plugging into `vp_comm_write_rx`/`vp_comm_read_tx`, concrete IMU/Baro/RC IC drivers, RV32IM size/WCET profiling, prop-free bench & supervised flight
