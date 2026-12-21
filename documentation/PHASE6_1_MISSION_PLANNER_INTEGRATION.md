# Phase 6.1 — Mission Planner Integration

**Branch:** `feature/phase6-1-mission-planner` (from `feature/phase6-mavlink @ d4eefa4`)

## Summary
Integrates live MAVLink v2 atomic mission upload, firmware acknowledgement (`MISSION_ACK`), readback comparison, and bounded upload transaction tracking directly into `MissionPlannerPage` via `MissionUploadPanel`.

## End-to-End Workflow
1. **Create (`DRAFT`)** — Edit waypoints on the tactical map or table (max `5` WPs).
2. **Validate (`LOCALLY_VALIDATED`)** — Client + backend validation against `vp_mission.c` bounds (altitude `1–120 m`, radius `0.5–20 m`, speed `<= 5 m/s`, geofence `<= 1000 m`, NIDAR `5000 ms` dwell advisory).
3. **Confirm Upload** — Explicit operator confirmation dialog (`Upload via MAVLink v2`). Saving never triggers upload.
4. **MAVLink v2 Transfer (`UPLOADING`)** — Backend executes `POST /api/v1/mavlink/missions/{mission_id}/upload` with transaction ID and optional `idempotency_key`.
5. **Firmware Acknowledgement (`FIRMWARE_ACCEPTED` / `FIRMWARE_REJECTED`)** — Displays exact `MISSION_ACK` code and name. HTTP `200` is never conflated with firmware acceptance.
6. **Readback Comparison (`READBACK_VERIFIED`)** — Reads stored waypoints back via `MISSION_REQUEST_LIST` → `MISSION_COUNT` → `MISSION_REQUEST_INT` → `MISSION_ITEM_INT` and displays per-waypoint deltas.
7. **Execution Separation** — Mission storage/acceptance never activates flight. Execution activation remains locked/unsupported until explicitly authorized.

## Legacy Compatibility
- `POST /api/v1/missions/{id}/upload` continues to return Phase 5 `HTTP 501` for backward compatibility, but is no longer used by `MissionPlannerPage`.
