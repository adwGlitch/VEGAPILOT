# MAVLink v2 Protocol Profile

**Dialect:** `common` subset (18 standard messages)  
**Reference Verification:** Verified against installed `pymavlink 2.4.50` (`dialects.v20.common`, MIT license)  
**Signing Policy:** Unsigned local link (`VP_MAV2_IFLAG_SIGNED` frames have their 13-byte signature consumed cleanly and are dropped deterministically with `rx_signed_dropped++`).  
**C99 Implementation:** Original zero-heap implementation in `firmware/communication/src/vp_mavlink.c` using trailing-zero truncation on TX and zero-extension on RX.

| Message | ID | CRC_EXTRA | Base Len | Phase 6 Status |
| :--- | ---: | ---: | ---: | :--- |
| `HEARTBEAT` | 0 | 50 | 9 | Implemented TX/RX (1 Hz TX, 3 s RX timeout) |
| `SYS_STATUS` | 1 | 124 | 43 | Implemented TX (2 Hz) |
| `SYSTEM_TIME` | 2 | 137 | 12 | Defined & CRC-verified |
| `GPS_RAW_INT` | 24 | 24 | 52 | Defined & CRC-verified |
| `ATTITUDE` | 30 | 39 | 28 | Implemented TX (10 Hz) |
| `GLOBAL_POSITION_INT` | 33 | 104 | 28 | Implemented TX (10 Hz) |
| `MISSION_CURRENT` | 42 | 28 | 6 | Implemented TX helper |
| `MISSION_REQUEST_LIST` | 43 | 132 | 3 | Implemented RX readback |
| `MISSION_COUNT` | 44 | 221 | 5 | Implemented TX/RX |
| `MISSION_ITEM_REACHED` | 46 | 11 | 2 | Implemented TX helper |
| `MISSION_ACK` | 47 | 153 | 4 | Implemented TX |
| `MISSION_REQUEST_INT` | 51 | 196 | 5 | Implemented TX/RX |
| `MISSION_ITEM_INT` | 73 | 38 | 38 | Implemented TX/RX |
| `VFR_HUD` | 74 | 20 | 20 | Implemented TX (10 Hz) |
| `COMMAND_LONG` | 76 | 152 | 33 | Implemented RX dispatch |
| `COMMAND_ACK` | 77 | 143 | 10 | Implemented TX |
| `BATTERY_STATUS` | 147 | 154 | 54 | Defined & CRC-verified |
| `STATUSTEXT` | 253 | 83 | 54 | Implemented TX helper |
