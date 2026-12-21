# Phase 6.1 Known Limitations

1. **In-Memory Transaction Store:** `MissionTransactionStore` holds up to `50` recent upload transactions in memory. A backend restart clears transaction history (`GET /uploads/{id}` returns `404`), while SQLite-saved missions and committed C99 firmware missions are preserved independently.
2. **No Concurrent Uploads:** Only one mission upload transaction may execute at a time (`HTTP 409 UPLOAD_IN_PROGRESS`).
3. **Mission Execution Activation Locked:** Firmware acceptance and readback verification do not activate autonomous flight. Mission execution remains gated by explicit future authorization.
4. **MAVLink v2 Signing Unsupported:** Signed frames are safely dropped; see `documentation/MAVLINK_SIGNING_READINESS.md`.
5. **Desktop SIL Only:** No physical ARIES v3 / THEJAS32 hardware, UART/SPI/I2C drivers, RV32IM footprint, or WCET measurements exist yet.
6. **Hardware Blockers for Phase 7:** ARIES v3.0 has only 2 external UARTs (`UART1`, `UART2`), no documented DMA or hardware watchdog, and no exposed JTAG header.
