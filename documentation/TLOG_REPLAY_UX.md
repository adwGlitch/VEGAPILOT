# .TLOG Recording & Isolated Read-Only Replay UX

## Visual State Separation
- `LIVE` / `CONNECTED` — Live telemetry from backend SIL runtime.
- `RECORDING` — Active binary `.tlog` capture (`>Q` Unix µs + raw MAVLink v2 bytes + `.tlog.meta.json`).
- `REPLAY — READ ONLY` — Isolated replay session active (`read_only=true`, `isolated_from_live_tx=true`).
- `DISCONNECTED` — No live backend/simulation link.

## Phase 6.1 Enhancements
- **Timeline scrubber** (`seek` by record index) and displayed `duration_ms`.
- **Playback speed selector** (`0.5x`, `1x`, `2x`, `4x`; backend accepts `[0.25, 8.0]`).
- **Progress ratio** (`0.0–1.0`) reported by backend replay status.
- **Direct `.tlog` download link** with path-traversal protection.

## Isolation Guarantee
`TlogReplaySession` holds no reference to `SilMavlinkTransport`, `GcsService`, or any command/TX path. Replay can never transmit commands to the autopilot.
