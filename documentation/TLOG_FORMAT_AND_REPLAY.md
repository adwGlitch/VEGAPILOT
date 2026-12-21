# Binary `.tlog` Format & Isolated Read-Only Replay

## Wire Format
Compatible with standard QGroundControl / Mission Planner / `pymavlink` `.tlog` files:
- Each entry is `[uint64 big-endian Unix timestamp (us)] + [raw MAVLink v2 frame bytes]`.
- Sidecar `.tlog.meta.json` stores `filename`, `start_ms`, `end_ms`, `packet_count`, `bytes_written`, and `msg_counts`.

## Fault-Tolerant Parsing (`gcs/backend/app/services/logging/tlog.py`)
- Empty files, truncated headers/frames, corrupted payloads, missing/bad STX alignment, and duplicate timestamps are counted (`valid_packets`, `truncated_entries`, `corrupted_entries`, `duplicate_timestamps`) without crashing.
- Path-traversal protection (`_safe_filename` + resolved parent directory check) blocks arbitrary file download or open requests.

## Replay Isolation
- `TlogReplaySession` holds `read_only = True` and `isolated_from_live_tx = True`, with **no** reference to `SilMavlinkTransport` or `AutopilotSILBridge`.
- Replay controls (`play`, `pause`, `resume`, `seek`, `step`, `reset`, `stop`) can never transmit commands or affect the live autopilot.
