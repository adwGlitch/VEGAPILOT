# Firmware Communication Interface Specification

## Static Byte Rings (`vp_ringbuf.h/.c`)
- **RX Ring Capacity:** `1024` bytes (`VP_COMM_RX_RING_BYTES`)
- **TX Ring Capacity:** `2048` bytes (`VP_COMM_TX_RING_BYTES`)
- **Overflow Policy:** Non-blocking drop-newest with monotonic `overflow_cnt` counter.
- **Full vs Empty:** Tracked via explicit `count`, allowing 100% of allocated bytes to be used.

## Bounded Processing (`vp_comm.h/.c`)
- Default frame budget: `VP_COMM_MAX_FRAMES_DEFAULT = 16` frames per poll (byte budget = `max_frames * VP_MAV2_MAX_FRAME_LEN`).
- Zero heap (`malloc`/`calloc`/`realloc`/`free` = 0).
- Zero blocking I/O and zero hardware register assumptions (future ARIES v3 UART driver plugs solely into `vp_comm_write_rx` / `vp_comm_read_tx`).

## Additive SIL C ABI (`vp_autopilot_sil_api.h`)
All 20 Phase 3/5 exports remain unchanged. Phase 6 adds:
- `vp_ap_sil_mav_write_rx(const uint8_t *data, uint32_t len)`
- `vp_ap_sil_mav_read_tx(uint8_t *out, uint32_t max_len)`
- `vp_ap_sil_mav_poll(uint32_t max_frames)`
- `vp_ap_sil_mav_get_stats(vp_ap_sil_mav_stats_t *out)`
