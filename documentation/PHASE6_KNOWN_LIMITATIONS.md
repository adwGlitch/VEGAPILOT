# Phase 6 Known Limitations & Hardware Blockers

1. **Desktop SIL Transport Only:** `SilMavlinkTransport` uses in-process `vp_ap_sil_mav_*` byte rings over `vegapilot_autopilot_sil.dll`. Physical UART RF links (`TARANG TELE 86520` / `FxMesh V1.2`) and DMA/IRQ-driven RX on ARIES v3 belong to Phase 7.
2. **Unsigned Local Link Policy:** Signed MAVLink v2 packets (`MAVLINK_IFLAG_SIGNED`) are parsed cleanly to avoid stream desync and deterministically dropped (`rx_signed_dropped`). Full HMAC-SHA256 link signing is deferred pending shared-key provisioning and RV32IM CPU timing budgets.
3. **5-Waypoint Mission Limit Preserved:** `VP_MISSION_MAX_WAYPOINTS = 5U` matches NIDAR PS3 minimum and M2-B5.1 validation. Larger missions return `MAV_MISSION_NO_SPACE`.
4. **Phase 5 Backward-Compat Endpoint Preserved:** `POST /api/v1/missions/{id}/upload` retains its Phase 5 `HTTP 501` contract for existing Phase 5 tests; the live MAVLink v2 atomic upload + readback transaction runs on `POST /api/v1/mavlink/missions/{id}/upload`.
5. **RV32IM Target Measurements Pending:** `libvegapilot_comm.a` is measured at `13,940 B` on x86_64 `.a` object text (`106,096 B` total across all 8 firmware libraries). RV32IM compiled size, stack depth, and soft-float timing remain unmeasured until Phase 7.
