# MAVLink v2 Diagnostics & Observability

All diagnostics metrics on `SystemDiagnosticsPage` (`MavlinkTlogPanel`) originate directly from the C99 `vp_ap_sil_mav_get_stats()` ABI and backend monotonic tracking:

- **Link State:** `INIT`, `CONNECTED`, `TIMEOUT`, or `UNAVAILABLE`.
- **GCS Heartbeat Seen / Age (`ms`):** Reported as `N/A` until the first heartbeat is sent in the current session.
- **RX / TX Frames OK:** Exact C99 parser/encoder counters.
- **CRC Errors / Unknown IDs / Signed Drops:** Actual parser rejection counters.
- **Sequence Gaps:** Tracked across `0..255` wraparound.
- **Ring Buffer Usage / Overflows:** `1024 B` RX / `2048 B` TX fixed-size C99 rings.
- **Mission Transfer Counters:** `transfers_ok`, `transfers_failed`, `transfers_aborted`, `transfers_timed_out`.
- **Active Upload Transaction ID:** Shown when an upload is in flight.

No packet rates or link-quality percentages are fabricated.
