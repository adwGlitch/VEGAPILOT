# VEGAPILOT Phase 7.2 — MAVLink v2 Security Implementation Plan

**Status:** Specification complete — **zero cryptographic code added to production in Phase 7.2** (`BLK-08`)

## Design Specification (Phase 7 Implementation)

1. **Algorithm:** Standard MAVLink v2 SHA-256 packet signing (`IFLAG_SIGNED = 0x01`, 13-byte signature: 1-byte `link_id`, 6-byte `timestamp` at 10 µs resolution, 6-byte truncated SHA-256 MAC).
2. **Key Provisioning & Storage:** Pre-shared 256-bit key per vehicle/GCS pair generated offline with CSPRNG; stored in a dedicated protected flash sector (outside code image) — note THEJAS32 lacks a documented hardware secure element/TPM, so physical flash readout protection is a **residual risk**.
3. **Replay Protection & Persistent Timestamps:** Persist monotonic `last_timestamp_10us` (periodic wear-leveled updates to external SPI flash, advancing forward by a safety margin on boot) so reboot/power-loss never accepts replayed pre-reboot frames.
4. **Sender Policy:** Retain Phase 6.3 `sysid == 255 && compid == 190` check in addition to cryptographic MAC verification.
5. **Key Rotation:** Support dual-slot active/pending key IDs rotated offline via physical USB-UART (`UART0`), never over an unsigned RF link.
6. **GCS Interoperability:** Match `pymavlink` native signing API (`set_send_callback` / `signing.secret_key`).
7. **Current Baseline:** `VP_MAV2_IFLAG_SIGNED` frames continue to be deterministically dropped (`rx_signed_dropped++`) until this plan is implemented and tested.
