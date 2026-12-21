# VEGAPILOT GCS WebSocket Protocol (`schema_version = "1.0.0"`)

**Endpoint:** `ws://127.0.0.1:8000/ws/telemetry`

---

## 1. Envelope Format

Every frame serialized over the WebSocket is UTF-8 JSON conforming to:

```json
{
  "schema_version": "1.0.0",
  "type": "<message_type>",
  "timestamp_ms": 1734781200123,
  "sequence": 104,
  "data": { ... }
}
```

### Supported Message Types (`type`)
1. `telemetry` — Complete `TelemetryPayload` emitted at `10 Hz` while simulation is `RUNNING` (and immediately upon state-change commands / `PAUSED` snapshots).
2. `vehicle_status` — Armed state, flight mode, setpoint owner, RTL/Land state, failsafe flags.
3. `mission_status` — Active GCS staged mission preview state & explicit C ABI firmware upload status.
4. `alert` — Warnings, critical failsafes, E-STOP activations, and fault injections.
5. `simulation_status` — Lifecycle transitions (`STOPPED`, `RUNNING`, `PAUSED`, `RESET`).
6. `connection_status` — Link quality, `stale_threshold_ms` (`1500`), backend clock sync.
7. `system_event` — Persisted backend/SIL lifecycle and operator command audit events.

## 2. Stale Data Semantics

- Telemetry packets carry both server wall-clock `timestamp_ms` and C99 simulation `sim_time_us`.
- `stale_threshold_ms = 1500`.
- If the client receives no valid `telemetry` frame for `> 1500 ms` while socket is open, UI transitions state badge to `STALE` and disables stale confidence styling cleanly.
- If the WebSocket closes, client enters `DISCONNECTED` with exponential backoff reconnection (`500 ms .. 5000 ms`) while continuing cleanly once restored.
- Clients may send `{"type": "ping"}` and receive a `connection_status` pong response. Any malformed client frame triggers structured validation warning without crashing the server loop.
