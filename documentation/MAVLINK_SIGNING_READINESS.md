# MAVLink v2 Signing Readiness Assessment

## Current Security Boundary
- **Signing Status:** **DISABLED / UNSUPPORTED** on the current desktop SIL link.
- **Parser Behavior:** Incoming frames with `VP_MAV2_IFLAG_SIGNED (0x01)` have their 13-byte signature trailer consumed cleanly so framing never desyncs, and are deterministically dropped (`rx_signed_dropped++`).
- **No Fake Security:** No placeholder or weak signature check is implemented. Do not treat the unsigned local link as authenticated.

## Standard MAVLink v2 Signing Architecture
Per the MAVLink 2 specification, packet signing appends a **13-byte signature**:
- `link_id` (`1 B`)
- `timestamp` (`6 B`, little-endian 48-bit `10 µs` ticks since 2015-01-01 UTC)
- `signature` (`6 B`, first 48 bits of `SHA-256(secret_key[32] || header || payload || crc || link_id || timestamp)`)

## Embedded ARIES v3 (RV32IM) Implementation Plan
1. **Crypto Primitive:** Compact, clean-room/MIT C99 SHA-256 (~2–3 KB `.text`, zero heap, no OS dependency). Never copy GPL code.
2. **Key Provisioning:** 32-byte pre-shared secret stored in protected flash/provisioning sector (never committed to Git).
3. **Replay Protection:** Per-`link_id` monotonic 48-bit timestamp table persisted across resets or seeded with authenticated boot counter.
4. **Budget & Timing:** Measure SHA-256 execution latency on physical RV32IM @ 100 MHz (no FPU, no DMA) before enabling signing on `250 Hz` telemetry paths.
