# Mission Upload & Readback Protocol (`vp_mission_proto`)

## State Machine
- Nominal: `IDLE -> RECEIVING_COUNT -> REQUESTING_ITEMS -> VALIDATING_ITEMS -> VALIDATED -> ACKNOWLEDGED`
- Failure states: `REJECTED`, `TIMEOUT`, `ABORTED`, `PROTOCOL_ERROR`

## Atomicity & Safety Guarantees
1. Fixed maximum capacity preserved (`VP_MISSION_MAX_WAYPOINTS = 5`). `count == 0` returns `MAV_MISSION_INVALID`; `count > 5` returns `MAV_MISSION_NO_SPACE`.
2. Every item validates sequence order (`next_seq`), frame (`GLOBAL_RELATIVE_ALT_INT=6` or `GLOBAL_RELATIVE_ALT=3`), command (`NAV_WAYPOINT=16`), finite dwell (`0..60 s`), radius (`>0`), speed (`>=0`, `0` defaults to `3.0 m/s`), and altitude.
3. Incoming items accumulate in `staging`; only after the final item arrives does `vp_mission_load_and_validate()` validate coordinates, bounds, geofence (`<= 1000 m`), and 3D spacing (`>= 1.0 m`).
4. On **any** failure, timeout (`5000 ms`), or `E-STOP` abort, `staging` is wiped and the previous `committed` mission (and `vp_mission_mgr_t` state) is preserved intact.
5. **Acceptance != Execution:** A successful `MAV_MISSION_ACCEPTED` commits storage only; it never arms or changes flight mode automatically.
6. **Readback:** `MISSION_REQUEST_LIST -> MISSION_COUNT -> MISSION_REQUEST_INT -> MISSION_ITEM_INT` returns exact stored waypoints for GCS diff verification.
