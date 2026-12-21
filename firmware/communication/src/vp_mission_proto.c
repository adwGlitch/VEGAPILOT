#include "vp_mission_proto.h"
#include <math.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

vp_mproto_config_t vp_mproto_default_config(void) {
    vp_mproto_config_t cfg;
    cfg.sysid = 1U;
    cfg.compid = 1U;
    cfg.gcs_sysid = 255U;
    cfg.gcs_compid = 190U;
    cfg.transfer_timeout_ms = VP_MISSION_PROTO_TIMEOUT_MS;
    return cfg;
}

void vp_mproto_init(vp_mission_proto_t *mp, const vp_mproto_config_t *cfg) {
    if (mp == NULL) {
        return;
    }
    memset(mp, 0, sizeof(*mp));
    mp->config = (cfg != NULL) ? *cfg : vp_mproto_default_config();
    mp->state = VP_MPROTO_IDLE;
    mp->next_mission_id = 1U;
}

static void send_mission_ack(
    vp_mission_proto_t *mp,
    uint8_t result,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    mp->last_ack_result = result;
    if (tx_fn == NULL) {
        return;
    }
    uint8_t pl[4];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u8(pl, 0U, mp->config.gcs_sysid);
    vp_mav_put_u8(pl, 1U, mp->config.gcs_compid);
    vp_mav_put_u8(pl, 2U, result);
    vp_mav_put_u8(pl, 3U, VP_MAV_MISSION_TYPE_MISSION);
    (void)tx_fn(tx_ctx, VP_MAV_MSG_MISSION_ACK, pl, 4U);
}

static void send_mission_request_int(
    vp_mission_proto_t *mp,
    uint16_t seq,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    if (tx_fn == NULL) {
        return;
    }
    uint8_t pl[5];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u16(pl, 0U, seq);
    vp_mav_put_u8(pl, 2U, mp->config.gcs_sysid);
    vp_mav_put_u8(pl, 3U, mp->config.gcs_compid);
    vp_mav_put_u8(pl, 4U, VP_MAV_MISSION_TYPE_MISSION);
    (void)tx_fn(tx_ctx, VP_MAV_MSG_MISSION_REQUEST_INT, pl, 5U);
}

static void send_mission_count(
    vp_mission_proto_t *mp,
    uint16_t count,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    if (tx_fn == NULL) {
        return;
    }
    uint8_t pl[5];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u16(pl, 0U, count);
    vp_mav_put_u8(pl, 2U, mp->config.gcs_sysid);
    vp_mav_put_u8(pl, 3U, mp->config.gcs_compid);
    vp_mav_put_u8(pl, 4U, VP_MAV_MISSION_TYPE_MISSION);
    (void)tx_fn(tx_ctx, VP_MAV_MSG_MISSION_COUNT, pl, 5U);
}

static void send_mission_item_int(
    vp_mission_proto_t *mp,
    uint16_t seq,
    const vp_waypoint_t *wp,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    if (tx_fn == NULL || wp == NULL) {
        return;
    }
    uint8_t pl[38];
    memset(pl, 0, sizeof(pl));
    /* param1=dwell(s), param2=acceptance_radius(m), param3=max_speed(m/s) */
    vp_mav_put_f32(pl, 0U, (float)wp->dwell_ms * 1e-3f);
    vp_mav_put_f32(pl, 4U, wp->acceptance_radius_m);
    vp_mav_put_f32(pl, 8U, wp->max_speed_mps);
    vp_mav_put_f32(pl, 12U, 0.0f);
    vp_mav_put_i32(pl, 16U, (int32_t)llround(wp->lat_deg * 1e7));
    vp_mav_put_i32(pl, 20U, (int32_t)llround(wp->lon_deg * 1e7));
    vp_mav_put_f32(pl, 24U, wp->rel_alt_m);
    vp_mav_put_u16(pl, 28U, seq);
    vp_mav_put_u16(pl, 30U, VP_MAV_CMD_NAV_WAYPOINT);
    vp_mav_put_u8(pl, 32U, mp->config.gcs_sysid);
    vp_mav_put_u8(pl, 33U, mp->config.gcs_compid);
    vp_mav_put_u8(pl, 34U, VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    vp_mav_put_u8(pl, 35U, (seq == 0U) ? 1U : 0U);
    vp_mav_put_u8(pl, 36U, 1U);
    vp_mav_put_u8(pl, 37U, VP_MAV_MISSION_TYPE_MISSION);
    (void)tx_fn(tx_ctx, VP_MAV_MSG_MISSION_ITEM_INT, pl, 38U);
}

static uint8_t map_mission_err_to_mav_ack(vp_mission_err_t err) {
    switch (err) {
        case VP_MERR_NONE:           return VP_MAV_MISSION_ACCEPTED;
        case VP_MERR_COUNT:          return VP_MAV_MISSION_NO_SPACE;
        case VP_MERR_COORD:          return VP_MAV_MISSION_INVALID_PARAM5_X;
        case VP_MERR_ALTITUDE:       return VP_MAV_MISSION_INVALID_PARAM7;
        case VP_MERR_RADIUS:         return VP_MAV_MISSION_INVALID_PARAM2;
        case VP_MERR_SPEED:          return VP_MAV_MISSION_INVALID_PARAM4;
        case VP_MERR_DWELL:          return VP_MAV_MISSION_INVALID_PARAM1;
        case VP_MERR_DUPLICATE:      return VP_MAV_MISSION_INVALID;
        case VP_MERR_NO_HOME:        return VP_MAV_MISSION_DENIED;
        case VP_MERR_BOUNDARY:       return VP_MAV_MISSION_INVALID_PARAM5_X;
        case VP_MERR_NAV_CAPABILITY: return VP_MAV_MISSION_DENIED;
        default:                     return VP_MAV_MISSION_ERROR;
    }
}

void vp_mproto_abort(
    vp_mission_proto_t *mp,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    if (mp == NULL) {
        return;
    }
    if (mp->transfer_active) {
        mp->transfer_active = false;
        memset(&mp->staging, 0, sizeof(mp->staging));
        mp->state = VP_MPROTO_ABORTED;
        mp->transfers_aborted++;
        send_mission_ack(mp, VP_MAV_MISSION_OPERATION_CANCELLED, tx_fn, tx_ctx);
    }
}

void vp_mproto_tick(
    vp_mission_proto_t *mp,
    uint32_t now_us,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    if (mp == NULL || !mp->transfer_active) {
        return;
    }
    uint32_t elapsed_us = now_us - mp->last_activity_us;
    if (elapsed_us < VP_HALF_U32_RANGE &&
        elapsed_us >= (mp->config.transfer_timeout_ms * 1000U)) {
        mp->transfer_active = false;
        memset(&mp->staging, 0, sizeof(mp->staging));
        mp->state = VP_MPROTO_TIMEOUT;
        mp->transfers_timed_out++;
        send_mission_ack(mp, VP_MAV_MISSION_ERROR, tx_fn, tx_ctx);
    }
}

static void fail_transfer(
    vp_mission_proto_t *mp,
    vp_mproto_state_t st,
    uint8_t mav_ack,
    vp_mproto_tx_fn_t tx_fn,
    void *tx_ctx
) {
    mp->transfer_active = false;
    memset(&mp->staging, 0, sizeof(mp->staging));
    mp->state = st;
    mp->transfers_failed++;
    send_mission_ack(mp, mav_ack, tx_fn, tx_ctx);
}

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
) {
    if (mp == NULL || msg == NULL) {
        return;
    }

    const uint8_t *pl = msg->payload;
    size_t len = msg->len;

    if (msg->msgid == VP_MAV_MSG_MISSION_REQUEST_LIST) {
        uint8_t mtype = vp_mav_get_u8(pl, 2U, len);
        if (mtype != VP_MAV_MISSION_TYPE_MISSION) {
            send_mission_ack(mp, VP_MAV_MISSION_UNSUPPORTED, tx_fn, tx_ctx);
            return;
        }
        uint16_t cnt = mp->has_committed ? (uint16_t)mp->committed.waypoint_count : 0U;
        send_mission_count(mp, cnt, tx_fn, tx_ctx);
        return;
    }

    if (msg->msgid == VP_MAV_MSG_MISSION_REQUEST_INT) {
        uint16_t seq = vp_mav_get_u16(pl, 0U, len);
        uint8_t mtype = vp_mav_get_u8(pl, 4U, len);
        if (mtype != VP_MAV_MISSION_TYPE_MISSION) {
            send_mission_ack(mp, VP_MAV_MISSION_UNSUPPORTED, tx_fn, tx_ctx);
            return;
        }
        if (!mp->has_committed || seq >= mp->committed.waypoint_count) {
            send_mission_ack(mp, VP_MAV_MISSION_INVALID_SEQUENCE, tx_fn, tx_ctx);
            return;
        }
        send_mission_item_int(mp, seq, &mp->committed.waypoints[seq], tx_fn, tx_ctx);
        return;
    }

    if (emergency_stop_active &&
        (msg->msgid == VP_MAV_MSG_MISSION_COUNT || msg->msgid == VP_MAV_MSG_MISSION_ITEM_INT)) {
        mp->transfer_active = false;
        memset(&mp->staging, 0, sizeof(mp->staging));
        mp->state = VP_MPROTO_ABORTED;
        mp->transfers_aborted++;
        send_mission_ack(mp, VP_MAV_MISSION_OPERATION_CANCELLED, tx_fn, tx_ctx);
        return;
    }

    if (msg->msgid == VP_MAV_MSG_MISSION_COUNT) {
        mp->state = VP_MPROTO_RECEIVING_COUNT;
        uint16_t count = vp_mav_get_u16(pl, 0U, len);
        uint8_t mtype = vp_mav_get_u8(pl, 4U, len);
        if (mtype != VP_MAV_MISSION_TYPE_MISSION) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_UNSUPPORTED, tx_fn, tx_ctx);
            return;
        }
        if (count == 0U) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_INVALID, tx_fn, tx_ctx);
            return;
        }
        if (count > VP_MISSION_MAX_WAYPOINTS) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_NO_SPACE, tx_fn, tx_ctx);
            return;
        }

        memset(&mp->staging, 0, sizeof(mp->staging));
        mp->staging.mission_id = mp->next_mission_id++;
        mp->staging.waypoint_count = (uint8_t)count;
        mp->expected_count = (uint8_t)count;
        mp->next_seq = 0U;
        mp->last_activity_us = now_us;
        mp->transfer_active = true;
        mp->state = VP_MPROTO_REQUESTING_ITEMS;
        send_mission_request_int(mp, 0U, tx_fn, tx_ctx);
        return;
    }

    if (msg->msgid == VP_MAV_MSG_MISSION_ITEM_INT) {
        if (!mp->transfer_active || mp->state != VP_MPROTO_REQUESTING_ITEMS) {
            fail_transfer(mp, VP_MPROTO_PROTOCOL_ERROR, VP_MAV_MISSION_INVALID_SEQUENCE, tx_fn, tx_ctx);
            return;
        }

        uint16_t seq = vp_mav_get_u16(pl, 28U, len);
        uint16_t cmd = vp_mav_get_u16(pl, 30U, len);
        uint8_t frame = vp_mav_get_u8(pl, 34U, len);
        uint8_t mtype = vp_mav_get_u8(pl, 37U, len);

        if (mtype != VP_MAV_MISSION_TYPE_MISSION) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_UNSUPPORTED, tx_fn, tx_ctx);
            return;
        }
        if (seq != (uint16_t)mp->next_seq) {
            fail_transfer(mp, VP_MPROTO_PROTOCOL_ERROR, VP_MAV_MISSION_INVALID_SEQUENCE, tx_fn, tx_ctx);
            return;
        }
        if (frame != VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT &&
            frame != VP_MAV_FRAME_GLOBAL_RELATIVE_ALT) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_UNSUPPORTED_FRAME, tx_fn, tx_ctx);
            return;
        }
        if (cmd != VP_MAV_CMD_NAV_WAYPOINT) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_UNSUPPORTED, tx_fn, tx_ctx);
            return;
        }

        float dwell_s = vp_mav_get_f32(pl, 0U, len);
        float radius_m = vp_mav_get_f32(pl, 4U, len);
        float speed_mps = vp_mav_get_f32(pl, 8U, len);
        int32_t x_e7 = vp_mav_get_i32(pl, 16U, len);
        int32_t y_e7 = vp_mav_get_i32(pl, 20U, len);
        float alt_m = vp_mav_get_f32(pl, 24U, len);

        if (!isfinite(dwell_s) || dwell_s < 0.0f || dwell_s > 60.0f) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_INVALID_PARAM1, tx_fn, tx_ctx);
            return;
        }
        if (!isfinite(radius_m) || radius_m <= 0.0f) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_INVALID_PARAM2, tx_fn, tx_ctx);
            return;
        }
        if (!isfinite(speed_mps) || speed_mps < 0.0f) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_INVALID_PARAM4, tx_fn, tx_ctx);
            return;
        }
        if (speed_mps == 0.0f) {
            speed_mps = VP_MISSION_DEFAULT_SPEED_MPS;
        }
        if (!isfinite(alt_m)) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_INVALID_PARAM7, tx_fn, tx_ctx);
            return;
        }

        vp_waypoint_t *wp = &mp->staging.waypoints[mp->next_seq];
        wp->lat_deg = (double)x_e7 * 1e-7;
        wp->lon_deg = (double)y_e7 * 1e-7;
        wp->rel_alt_m = alt_m;
        wp->acceptance_radius_m = radius_m;
        wp->max_speed_mps = speed_mps;
        wp->dwell_ms = (uint32_t)llround((double)dwell_s * 1000.0);
        wp->valid = true;

        mp->last_activity_us = now_us;
        mp->next_seq++;

        if (mp->next_seq < mp->expected_count) {
            send_mission_request_int(mp, (uint16_t)mp->next_seq, tx_fn, tx_ctx);
            return;
        }

        /* Complete sequence received -> validate atomically via existing vp_mission_mgr */
        mp->transfer_active = false;
        mp->state = VP_MPROTO_VALIDATING_ITEMS;

        if (mission_mgr == NULL || gnss_proc == NULL) {
            fail_transfer(mp, VP_MPROTO_REJECTED, VP_MAV_MISSION_ERROR, tx_fn, tx_ctx);
            return;
        }

        /* Preserve previous committed mission on failure by passing staging copy */
        vp_mission_t prev_backup;
        bool had_prev = mp->has_committed;
        if (had_prev) {
            prev_backup = mp->committed;
        }
        vp_mode_mission_status_t tmp_ms;
        if (mode_mission != NULL) {
            tmp_ms = *mode_mission;
        } else {
            memset(&tmp_ms, 0, sizeof(tmp_ms));
        }

        vp_status_t vst = vp_mission_load_and_validate(mission_mgr, &mp->staging, gnss_proc, &tmp_ms);
        if (vst != VP_OK) {
            uint8_t ack = map_mission_err_to_mav_ack(mission_mgr->report.last_error);
            /* Restore prior committed mission in mission_mgr if one existed */
            if (had_prev) {
                (void)vp_mission_load_and_validate(mission_mgr, &prev_backup, gnss_proc, &tmp_ms);
            }
            fail_transfer(mp, VP_MPROTO_REJECTED, ack, tx_fn, tx_ctx);
            return;
        }

        /* Atomic commit (acceptance/storage strictly separate from execution) */
        mp->committed = mp->staging;
        mp->committed.validated = true;
        mp->has_committed = true;
        if (mode_mission != NULL) {
            *mode_mission = tmp_ms;
        }
        mp->state = VP_MPROTO_VALIDATED;
        mp->transfers_ok++;
        send_mission_ack(mp, VP_MAV_MISSION_ACCEPTED, tx_fn, tx_ctx);
        mp->state = VP_MPROTO_ACKNOWLEDGED;
    }
}

void vp_mproto_get_stats(const vp_mission_proto_t *mp, vp_mproto_stats_t *out) {
    if (mp == NULL || out == NULL) {
        return;
    }
    out->state = mp->state;
    out->last_ack_result = mp->last_ack_result;
    out->expected_count = mp->expected_count;
    out->next_seq = mp->next_seq;
    out->committed_count = mp->has_committed ? (uint32_t)mp->committed.waypoint_count : 0U;
    out->committed_mission_id = mp->has_committed ? mp->committed.mission_id : 0U;
    out->has_committed = mp->has_committed;
    out->transfers_ok = mp->transfers_ok;
    out->transfers_failed = mp->transfers_failed;
    out->transfers_aborted = mp->transfers_aborted;
    out->transfers_timed_out = mp->transfers_timed_out;
}
