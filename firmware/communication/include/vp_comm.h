#ifndef VP_COMM_H
#define VP_COMM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "vp_mavlink.h"
#include "vp_mission_proto.h"
#include "vp_ringbuf.h"

#define VP_COMM_RX_RING_BYTES      1024U
#define VP_COMM_TX_RING_BYTES      2048U
#define VP_COMM_MAX_FRAMES_DEFAULT 16U
#define VP_COMM_HB_TX_PERIOD_MS    1000U
#define VP_COMM_HB_TIMEOUT_MS      3000U

typedef enum {
    VP_COMM_LINK_INIT = 0,
    VP_COMM_LINK_CONNECTED,
    VP_COMM_LINK_TIMEOUT
} vp_comm_link_state_t;

typedef uint8_t (*vp_comm_cmd_cb_t)(
    void *ctx,
    uint16_t command,
    const float params[7]
);

typedef void (*vp_comm_gcs_hb_cb_t)(
    void *ctx,
    uint32_t now_us
);

typedef struct {
    vp_comm_link_state_t link_state;
    bool gcs_heartbeat_seen;
    uint32_t last_gcs_hb_us;
    uint32_t rx_ring_used;
    uint32_t rx_ring_overflow;
    uint32_t tx_ring_used;
    uint32_t tx_ring_overflow;
    vp_mav_stats_t mav;
    vp_mproto_stats_t mission;
} vp_comm_stats_t;

typedef struct {
    uint8_t rx_storage[VP_COMM_RX_RING_BYTES];
    uint8_t tx_storage[VP_COMM_TX_RING_BYTES];
    vp_ringbuf_t rx_ring;
    vp_ringbuf_t tx_ring;
    vp_mav_parser_t parser;
    vp_mission_proto_t mproto;
    uint8_t sysid;
    uint8_t compid;
    vp_comm_link_state_t link_state;
    bool gcs_hb_seen;
    uint32_t last_gcs_hb_us;
    bool has_gcs_seq;
    uint8_t last_gcs_seq;
    bool hb_tx_initialized;
    uint32_t last_hb_tx_us;
    bool initialized;
} vp_comm_t;

void vp_comm_init(vp_comm_t *comm, uint8_t sysid, uint8_t compid);
void vp_comm_reset(vp_comm_t *comm);

/* Byte-stream transport boundaries (non-blocking, bounded). */
size_t vp_comm_write_rx(vp_comm_t *comm, const uint8_t *data, size_t len);
size_t vp_comm_read_tx(vp_comm_t *comm, uint8_t *out, size_t max_len);

/* Low-level frame enqueue helper. */
bool vp_comm_send_msg(
    vp_comm_t *comm,
    uint32_t msgid,
    const uint8_t *payload,
    uint8_t payload_len
);

/* Scheduled poll: parses up to `max_frames` RX messages, updates mission/HB timeouts. */
uint32_t vp_comm_poll(
    vp_comm_t *comm,
    uint32_t now_us,
    uint32_t max_frames,
    bool emergency_stop_active,
    vp_mission_mgr_t *mission_mgr,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *mode_mission,
    vp_comm_cmd_cb_t cmd_cb,
    void *cmd_ctx,
    vp_comm_gcs_hb_cb_t gcs_hb_cb,
    void *gcs_hb_ctx
);

/* Standard MAVLink v2 telemetry emitters (zero dynamic allocation). */
bool vp_comm_send_heartbeat(
    vp_comm_t *comm,
    uint32_t custom_mode,
    bool armed,
    uint8_t system_status
);
bool vp_comm_send_sys_status(
    vp_comm_t *comm,
    uint32_t sensors_present,
    uint32_t sensors_health,
    uint16_t voltage_mv,
    int16_t current_ca,
    int8_t battery_remaining
);
bool vp_comm_send_attitude(
    vp_comm_t *comm,
    uint32_t time_boot_ms,
    float roll_rad,
    float pitch_rad,
    float yaw_rad,
    float rollspeed,
    float pitchspeed,
    float yawspeed
);
bool vp_comm_send_global_position_int(
    vp_comm_t *comm,
    uint32_t time_boot_ms,
    int32_t lat_e7,
    int32_t lon_e7,
    int32_t alt_mm,
    int32_t rel_alt_mm,
    int16_t vx_cms,
    int16_t vy_cms,
    int16_t vz_cms,
    uint16_t hdg_cdeg
);
bool vp_comm_send_vfr_hud(
    vp_comm_t *comm,
    float groundspeed,
    float alt_m,
    float climb_mps,
    int16_t heading_deg,
    uint16_t throttle_pct
);
bool vp_comm_send_mission_current(
    vp_comm_t *comm,
    uint16_t seq,
    uint16_t total,
    uint8_t mission_state
);
bool vp_comm_send_mission_item_reached(vp_comm_t *comm, uint16_t seq);
bool vp_comm_send_statustext(vp_comm_t *comm, uint8_t severity, const char *text);

void vp_comm_get_stats(const vp_comm_t *comm, vp_comm_stats_t *out);

#endif /* VP_COMM_H */
