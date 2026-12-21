# VEGAPILOT GCS REST API Specification (`v1`)

**Base URL:** `http://127.0.0.1:8000/api/v1`  
**Binding Default:** `127.0.0.1:8000` (localhost only; no external network exposure).  

---

## 1. Required Endpoints

| Method | Path | Purpose & Contract |
| :--- | :--- | :--- |
| `GET` | `/health` | Backend liveness, SQLite connectivity, DLL availability, version metadata |
| `GET` | `/vehicle/status` | Latest decoded C99 autopilot + simulated environment status, or `DISCONNECTED` state with `null` fields |
| `GET` | `/telemetry/latest` | Latest versioned `TelemetryPacket` (`schema_version = "1.0.0"`) |
| `GET` | `/telemetry/history?limit=200` | Bounded recent telemetry packets from in-memory ring (`limit` clamped `[1, 1200]`) |
| `GET` | `/missions` | List persisted missions in SQLite (most recent first) |
| `POST` | `/missions` | Create a new mission (1–5 waypoints); validates schema + computes validation summary |
| `GET` | `/missions/{mission_id}` | Fetch one mission with waypoints & validation report |
| `POST` | `/missions/{mission_id}/validate` | Validate mission against exact C99 `vp_mission.c` WGS-84 geometric & safety limits |
| `POST` | `/missions/{mission_id}/upload` | Stages local GCS preview, rejects unverified firmware upload with HTTP `501` (`UNSUPPORTED_FIRMWARE_CAPABILITY`) |
| `GET` | `/simulation/status` | Runtime status (`STOPPED`, `RUNNING`, `PAUSED`, `ERROR`), active preset, wind, faults, C ABI capability flags |
| `POST` | `/simulation/start` | Initialize and start a deterministic 6-DOF closed-loop C99 SIL run (optionally selecting preset & speed) |
| `POST` | `/simulation/pause` | Freeze 6-DOF + C99 simulation stepping |
| `POST` | `/simulation/resume` | Resume paused simulation stepping |
| `POST` | `/simulation/reset` | Re-initialize 6-DOF plant and C99 DLL (`vp_ap_sil_init`) to initial ground pad state |
| `POST` | `/simulation/stop` | Cleanly halt simulation loop and clear live vehicle authorization |

## 2. Auxiliary Diagnostics, Simulation Controls & Event Endpoints

| Method | Path | Purpose & Contract |
| :--- | :--- | :--- |
| `GET` | `/simulation/presets` | List verified deterministic SIL presets (`hover_and_step`, `rtl_full`, `rtl_headwind_gust`, `rtl_gnss_outage`, `landing_baro_sag`, `estop_cut`, `motor_degradation`) |
| `POST` | `/simulation/command` | Dispatch validated simulation-only command (`arm`, `disarm`, `mode`, `setpoint_ned`, `set_home`, `rtl`, `land`, `emergency_stop`, `clear_emergency_stop`) through C ABI; rejects unsupported raw PWM or while stopped (`409`) |
| `POST` | `/simulation/faults` | Inject/clear simulation wind, SoC, motor degradation, watchdog, or sensor faults |
| `GET` | `/events?limit=100&severity=...` | Query persistent timestamped SQLite alert/event log |
| `GET` | `/diagnostics` | Backend uptime, WS client count, observed telemetry Hz, DLL path & hash/presence, DB path |
| `GET` | `/config/vehicle` | Read-only system identity & verified C99 configuration bounds (`VP_MISSION_*`, `VP_BATT_*`, `VehicleParams`) |

## 3. Mission Validation Rules (Matching `firmware/navigation/mission/vp_mission.c`)

- Waypoint count: `1 <= N <= 5` (`VP_MISSION_MAX_WAYPOINTS = 5U`)
- `lat_deg` in `[-89.5, 89.5]`, `lon_deg` in `[-180.0, 180.0]`
- `rel_alt_m` in `[1.0, 120.0] m`
- `acceptance_radius_m` in `[0.5, 20.0] m`
- `max_speed_mps` in `(0.0, 5.0] m/s`
- `dwell_ms` in `[0, 60000] ms` (UI highlights `< 5000 ms` advisory per NIDAR `REQ-FM-05`)
- Pairwise horizontal spacing `>= 1.0 m` (`min_wp_spacing_m`)
- Distance from home origin `<= 1000.0 m` (`max_geofence_radius_m`)
