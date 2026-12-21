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

## Next Pending Tasks (Awaiting Lead Authorization)
- [ ] **Phase 6 (Communication & MAVLink v2 Integration):** Implement C99 transport-independent MAVLink v2 framing (`firmware/telemetry/`, `communication/`), export mission upload C ABI / MAVLink `MISSION_ITEM_INT` protocol, and wire end-to-end MAVLink <-> GCS telemetry
- [ ] **Phase 7 (Blocked on Hardware):** Confirm exact IMU, Barometer, RC receiver wire protocol, and `U9` ADC IC; implement clean-room ARIES v3 peripheral drivers
