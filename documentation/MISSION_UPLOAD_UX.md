# Mission Upload UX & Transaction Lifecycle

## Distinct Lifecycle States
- `DRAFT` — Local unsaved or modified mission draft.
- `LOCALLY_VALIDATED` — Passed local/backend `vp_mission.c` bounds checks.
- `UPLOAD_REQUESTED` — Operator confirmed upload; backend assigned `transaction_id`.
- `UPLOADING` — MAVLink v2 `MISSION_COUNT` / `MISSION_ITEM_INT` exchange in progress.
- `FIRMWARE_ACCEPTED` — Firmware returned `MAV_MISSION_ACCEPTED (0)`.
- `FIRMWARE_REJECTED` — Firmware returned non-zero `MISSION_ACK`; prior committed mission preserved.
- `READBACK_VERIFIED` — Stored mission read back and matched uploaded waypoints within tolerances.
- `TIMEOUT` / `ABORTED` — Transfer timed out or cancelled before commit.
- `ACTIVE` / `COMPLETED` — Reserved for future explicitly authorized mission execution.

## Backend Transaction Endpoints
- `POST /api/v1/mavlink/missions/{mission_id}/upload` (optional `{ "idempotency_key": "...", "verify_readback": true }`)
- `GET /api/v1/mavlink/missions/uploads` (bounded history, max `50` entries)
- `GET /api/v1/mavlink/missions/uploads/{transaction_id}` (`404` on unknown or post-restart ID)
- `POST /api/v1/mavlink/missions/uploads/{transaction_id}/cancel` (`409` if already terminal)
- `GET /api/v1/mavlink/missions/readback`
