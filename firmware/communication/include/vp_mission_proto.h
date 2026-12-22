#ifndef VP_MISSION_PROTO_H
#define VP_MISSION_PROTO_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_gnss_proc.h"
#include "vp_mavlink.h"
#include "vp_mission.h"
#include "vp_mode_manager.h"

#define VP_MISSION_PROTO_TIMEOUT_MS  5000U
#define VP_MISSION_DEFAULT_SPEED_MPS 3.0f

typedef enum {
    VP_MPROTO_IDLE = 0,
    VP_MPROTO_RECEIVING_COUNT,
    VP_MPROTO_REQUESTING_ITEMS,
    VP_MPROTO_VALIDATING_ITEMS,
    VP_MPROTO_VALIDATED,
    VP_MPROTO_ACKNOWLEDGED,
    VP_MPROTO_REJECTED,
    VP_MPROTO_TIMEOUT,
    VP_MPROTO_ABORTED,
    VP_MPROTO_PROTOCOL_ERROR
} vp_mproto_state_t;

typedef struct {
    uint8_t sysid;
    uint8_t compid;
    uint8_t gcs_sysid;
    uint8_t gcs_compid;
    uint32_t transfer_timeout_ms;
} vp_mproto_config_t;

typedef struct {
    vp_mproto_state_t state;
    uint8_t last_ack_result;
    uint8_t expected_count;
    uint8_t next_seq;
    uint32_t committed_count;
    uint32_t committed_mission_id;
    bool has_committed;
    uint32_t transfers_ok;
    uint32_t transfers_failed;
    uint32_t transfers_aborted;
    uint32_t transfers_timed_out;
} vp_mproto_stats_t;

typedef struct {
    vp_mproto_config_t config;
    vp_mproto_state_t state;
    vp_mission_t staging;
    vp_mission_t committed;
    bool has_committed;
    uint8_t expected_count;
    uint8_t next_seq;
    uint32_t next_mission_id;
    uint32_t last_activity_us;
    bool transfer_active;
    uint8_t last_ack_result;
    uint32_t transfers_ok;
    uint32_t transfers_failed;
    uint32_t transfers_aborted;
    uint32_t transfers_timed_out;
} vp_mission_proto_t;

/* Callback used to enqueue encoded MAVLink frames without coupling to transport */
typedef bool (*vp_mproto_tx_fn_t)(
    void *ctx,
    uint32_t msgid,
    const uint8_t *payload,
    uint8_t payload_len
);

vp_mproto_config_t vp_mproto_default_config(void);
void vp_mproto_init(vp_mission_proto_t *mp, const vp_mproto_config_t *cfg);
void vp_mproto_abort(
    vp_mission_proto_t *mp,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
);
void vp_mproto_tick(
    vp_mission_proto_t *mp,
    uint32_t now_us,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
);

/* Handle incoming MAVLink mission protocol messages (IDs 43, 44, 51, 73). */
void vp_mproto_handle_msg(
    vp_mission_proto_t *mp,
    uint32_t now_us,
    const vp_mav_msg_t *msg,
    bool emergency_stop_active,
    vp_mission_mgr_t *mission_mgr,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *mode_mission,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
);

void vp_mproto_get_stats(const vp_mission_proto_t *mp, vp_mproto_stats_t *out);

#endif /* VP_MISSION_PROTO_H */
