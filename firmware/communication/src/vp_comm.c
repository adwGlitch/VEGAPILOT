#include "vp_comm.h"
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

static bool comm_tx_adapter(
    void *ctx,
    uint32_t msgid,
    const uint8_t *payload,
    uint8_t payload_len
) {
    return vp_comm_send_msg((vp_comm_t *)ctx, msgid, payload, payload_len);
}

void vp_comm_init(vp_comm_t *comm, uint8_t sysid, uint8_t compid) {
    if (comm == NULL) {
        return;
    }
    memset(comm, 0, sizeof(*comm));
    (void)vp_ringbuf_init(&comm->rx_ring, comm->rx_storage, sizeof(comm->rx_storage));
    (void)vp_ringbuf_init(&comm->tx_ring, comm->tx_storage, sizeof(comm->tx_storage));
    vp_mav_parser_init(&comm->parser);
    vp_mproto_config_t mcfg = vp_mproto_default_config();
    mcfg.sysid = sysid;
    mcfg.compid = compid;
    vp_mproto_init(&comm->mproto, &mcfg);
    comm->sysid = sysid;
    comm->compid = compid;
    comm->link_state = VP_COMM_LINK_INIT;
    comm->initialized = true;
}

void vp_comm_reset(vp_comm_t *comm) {
    if (comm == NULL) {
        return;
    }
    vp_comm_init(comm, comm->sysid, comm->compid);
}

size_t vp_comm_write_rx(vp_comm_t *comm, const uint8_t *data, size_t len) {
    if (comm == NULL || !comm->initialized) {
        return 0U;
    }
    return vp_ringbuf_write(&comm->rx_ring, data, len);
}

size_t vp_comm_read_tx(vp_comm_t *comm, uint8_t *out, size_t max_len) {
    if (comm == NULL || !comm->initialized) {
        return 0U;
    }
    return vp_ringbuf_read(&comm->tx_ring, out, max_len);
}

bool vp_comm_send_msg(
    vp_comm_t *comm,
    uint32_t msgid,
    const uint8_t *payload,
    uint8_t payload_len
) {
    if (comm == NULL || !comm->initialized) {
        return false;
    }
    uint8_t crc_extra = 0U;
    if (!vp_mav_lookup_crc_extra(msgid, &crc_extra)) {
        return false;
    }
    uint8_t frame[VP_MAV2_MAX_FRAME_LEN];
    size_t flen = vp_mav_encode_frame(
        comm->parser.tx_seq,
        comm->sysid,
        comm->compid,
        msgid,
        payload,
        payload_len,
        crc_extra,
        frame,
        sizeof(frame)
    );
    if (flen == 0U || vp_ringbuf_free(&comm->tx_ring) < flen) {
        return false;
    }
    size_t w = vp_ringbuf_write(&comm->tx_ring, frame, flen);
    if (w != flen) {
        return false;
    }
    comm->parser.tx_seq++;
    comm->parser.stats.tx_ok++;
    return true;
}

static void send_command_ack(vp_comm_t *comm, uint16_t cmd, uint8_t result, uint8_t tgt_sys, uint8_t tgt_comp) {
    uint8_t pl[10];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u16(pl, 0U, cmd);
    vp_mav_put_u8(pl, 2U, result);
    vp_mav_put_u8(pl, 3U, 0U);
    vp_mav_put_i32(pl, 4U, 0);
    vp_mav_put_u8(pl, 8U, tgt_sys);
    vp_mav_put_u8(pl, 9U, tgt_comp);
    (void)vp_comm_send_msg(comm, VP_MAV_MSG_COMMAND_ACK, pl, 10U);
}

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
) {
    if (comm == NULL || !comm->initialized) {
        return 0U;
    }

    if (emergency_stop_active) {
        vp_mproto_abort(&comm->mproto, comm_tx_adapter, comm);
    }

    uint32_t budget = (max_frames == 0U) ? VP_COMM_MAX_FRAMES_DEFAULT : max_frames;
    uint32_t handled = 0U;
    uint32_t byte_budget = budget * VP_MAV2_MAX_FRAME_LEN;
    uint32_t bytes_seen = 0U;
    uint8_t b = 0U;
    vp_mav_msg_t msg;

    while (handled < budget && bytes_seen < byte_budget && vp_ringbuf_pop(&comm->rx_ring, &b)) {
        bytes_seen++;
        vp_mav_step_result_t st = vp_mav_parse_byte(&comm->parser, b, &msg);
        if (st != VP_MAV_STEP_FRAME_OK) {
            continue;
        }
        handled++;

        if (msg.msgid == VP_MAV_MSG_HEARTBEAT) {
            /* F-03: Strict GCS HEARTBEAT validation (AND, compid, len, dup seq, monotonic arrival). */
            if (msg.len >= 9U &&
                msg.sysid == 255U &&
                msg.compid == 190U &&
                vp_mav_get_u8(msg.payload, 4U, msg.len) == VP_MAV_TYPE_GCS) {
                bool dup_seq = comm->has_gcs_seq && (msg.seq == comm->last_gcs_seq);
                bool non_monotonic = comm->gcs_hb_seen &&
                                     ((uint32_t)(now_us - comm->last_gcs_hb_us) >= VP_HALF_U32_RANGE);
                if (!dup_seq && !non_monotonic) {
                    comm->has_gcs_seq = true;
                    comm->last_gcs_seq = msg.seq;
                    comm->gcs_hb_seen = true;
                    comm->last_gcs_hb_us = now_us;
                    comm->link_state = VP_COMM_LINK_CONNECTED;
                    if (gcs_hb_cb != NULL) {
                        gcs_hb_cb(gcs_hb_ctx, now_us);
                    }
                }
            }
        } else if (msg.msgid == VP_MAV_MSG_MISSION_COUNT ||
                   msg.msgid == VP_MAV_MSG_MISSION_ITEM_INT ||
                   msg.msgid == VP_MAV_MSG_MISSION_REQUEST_LIST ||
                   msg.msgid == VP_MAV_MSG_MISSION_REQUEST_INT) {
            vp_mproto_handle_msg(
                &comm->mproto,
                now_us,
                &msg,
                emergency_stop_active,
                mission_mgr,
                gnss_proc,
                mode_mission,
                comm_tx_adapter,
                comm
            );
        } else if (msg.msgid == VP_MAV_MSG_COMMAND_LONG) {
            /* F-08: Validate minimum payload length & target system/component addressing. */
            if (msg.len < 32U) {
                uint16_t cmd_short = (msg.len >= 30U) ? vp_mav_get_u16(msg.payload, 28U, msg.len) : 0U;
                send_command_ack(comm, cmd_short, VP_MAV_RESULT_DENIED, msg.sysid, msg.compid);
            } else {
                uint8_t tgt_sys = vp_mav_get_u8(msg.payload, 30U, msg.len);
                uint8_t tgt_comp = vp_mav_get_u8(msg.payload, 31U, msg.len);
                bool addressed = (tgt_sys == 0U || tgt_sys == comm->sysid) &&
                                 (tgt_comp == 0U || tgt_comp == comm->compid);
                if (addressed) {
                    uint16_t cmd = vp_mav_get_u16(msg.payload, 28U, msg.len);
                    /* P62-MS-01: Enforce explicit trusted GCS sender policy (identity only, NOT crypto auth). */
                    if (msg.sysid != 255U || msg.compid != 190U) {
                        send_command_ack(comm, cmd, VP_MAV_RESULT_DENIED, msg.sysid, msg.compid);
                    } else {
                        float params[7];
                        for (size_t i = 0U; i < 7U; ++i) {
                            params[i] = vp_mav_get_f32(msg.payload, i * 4U, msg.len);
                        }
                        uint8_t res = VP_MAV_RESULT_UNSUPPORTED;
                        if (cmd_cb != NULL) {
                            res = cmd_cb(cmd_ctx, cmd, params);
                        }
                        send_command_ack(comm, cmd, res, msg.sysid, msg.compid);
                    }
                }
            }
        }
    }

    vp_mproto_tick(&comm->mproto, now_us, comm_tx_adapter, comm);

    if (comm->gcs_hb_seen) {
        uint32_t age_us = now_us - comm->last_gcs_hb_us;
        if (age_us < VP_HALF_U32_RANGE && age_us >= (VP_COMM_HB_TIMEOUT_MS * 1000U)) {
            comm->link_state = VP_COMM_LINK_TIMEOUT;
        }
    }

    return handled;
}

bool vp_comm_send_heartbeat(
    vp_comm_t *comm,
    uint32_t custom_mode,
    bool armed,
    uint8_t system_status
) {
    uint8_t pl[9];
    memset(pl, 0, sizeof(pl));
    uint8_t base_mode = VP_MAV_MODE_FLAG_CUSTOM_MODE | (armed ? VP_MAV_MODE_FLAG_SAFETY_ARMED : 0U);
    vp_mav_put_u32(pl, 0U, custom_mode);
    vp_mav_put_u8(pl, 4U, VP_MAV_TYPE_QUADROTOR);
    vp_mav_put_u8(pl, 5U, VP_MAV_AUTOPILOT_GENERIC);
    vp_mav_put_u8(pl, 6U, base_mode);
    vp_mav_put_u8(pl, 7U, system_status);
    vp_mav_put_u8(pl, 8U, 3U); /* MAVLink protocol version 2 */
    return vp_comm_send_msg(comm, VP_MAV_MSG_HEARTBEAT, pl, 9U);
}

bool vp_comm_send_sys_status(
    vp_comm_t *comm,
    uint32_t sensors_present,
    uint32_t sensors_health,
    uint16_t voltage_mv,
    int16_t current_ca,
    int8_t battery_remaining
) {
    uint8_t pl[43];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u32(pl, 0U, sensors_present);
    vp_mav_put_u32(pl, 4U, sensors_present);
    vp_mav_put_u32(pl, 8U, sensors_health);
    vp_mav_put_u16(pl, 12U, 0U);
    vp_mav_put_u16(pl, 14U, voltage_mv);
    vp_mav_put_i16(pl, 16U, current_ca);
    vp_mav_put_u8(pl, 30U, (uint8_t)battery_remaining);
    return vp_comm_send_msg(comm, VP_MAV_MSG_SYS_STATUS, pl, 43U);
}

bool vp_comm_send_attitude(
    vp_comm_t *comm,
    uint32_t time_boot_ms,
    float roll_rad,
    float pitch_rad,
    float yaw_rad,
    float rollspeed,
    float pitchspeed,
    float yawspeed
) {
    uint8_t pl[28];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u32(pl, 0U, time_boot_ms);
    vp_mav_put_f32(pl, 4U, roll_rad);
    vp_mav_put_f32(pl, 8U, pitch_rad);
    vp_mav_put_f32(pl, 12U, yaw_rad);
    vp_mav_put_f32(pl, 16U, rollspeed);
    vp_mav_put_f32(pl, 20U, pitchspeed);
    vp_mav_put_f32(pl, 24U, yawspeed);
    return vp_comm_send_msg(comm, VP_MAV_MSG_ATTITUDE, pl, 28U);
}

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
) {
    uint8_t pl[28];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u32(pl, 0U, time_boot_ms);
    vp_mav_put_i32(pl, 4U, lat_e7);
    vp_mav_put_i32(pl, 8U, lon_e7);
    vp_mav_put_i32(pl, 12U, alt_mm);
    vp_mav_put_i32(pl, 16U, rel_alt_mm);
    vp_mav_put_i16(pl, 20U, vx_cms);
    vp_mav_put_i16(pl, 22U, vy_cms);
    vp_mav_put_i16(pl, 24U, vz_cms);
    vp_mav_put_u16(pl, 26U, hdg_cdeg);
    return vp_comm_send_msg(comm, VP_MAV_MSG_GLOBAL_POSITION_INT, pl, 28U);
}

bool vp_comm_send_vfr_hud(
    vp_comm_t *comm,
    float groundspeed,
    float alt_m,
    float climb_mps,
    int16_t heading_deg,
    uint16_t throttle_pct
) {
    uint8_t pl[20];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_f32(pl, 0U, groundspeed);
    vp_mav_put_f32(pl, 4U, groundspeed);
    vp_mav_put_f32(pl, 8U, alt_m);
    vp_mav_put_f32(pl, 12U, climb_mps);
    vp_mav_put_i16(pl, 16U, heading_deg);
    vp_mav_put_u16(pl, 18U, throttle_pct);
    return vp_comm_send_msg(comm, VP_MAV_MSG_VFR_HUD, pl, 20U);
}

bool vp_comm_send_mission_current(
    vp_comm_t *comm,
    uint16_t seq,
    uint16_t total,
    uint8_t mission_state
) {
    uint8_t pl[6];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u16(pl, 0U, seq);
    vp_mav_put_u16(pl, 2U, total);
    vp_mav_put_u8(pl, 4U, mission_state);
    vp_mav_put_u8(pl, 5U, 0U);
    return vp_comm_send_msg(comm, VP_MAV_MSG_MISSION_CURRENT, pl, 6U);
}

bool vp_comm_send_mission_item_reached(vp_comm_t *comm, uint16_t seq) {
    uint8_t pl[2];
    vp_mav_put_u16(pl, 0U, seq);
    return vp_comm_send_msg(comm, VP_MAV_MSG_MISSION_ITEM_REACHED, pl, 2U);
}

bool vp_comm_send_statustext(vp_comm_t *comm, uint8_t severity, const char *text) {
    uint8_t pl[54];
    memset(pl, 0, sizeof(pl));
    vp_mav_put_u8(pl, 0U, severity);
    if (text != NULL) {
        size_t n = strlen(text);
        if (n > 50U) {
            n = 50U;
        }
        memcpy(&pl[1], text, n);
    }
    return vp_comm_send_msg(comm, VP_MAV_MSG_STATUSTEXT, pl, 54U);
}

void vp_comm_get_stats(const vp_comm_t *comm, vp_comm_stats_t *out) {
    if (comm == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->link_state = comm->link_state;
    out->gcs_heartbeat_seen = comm->gcs_hb_seen;
    out->last_gcs_hb_us = comm->last_gcs_hb_us;
    out->rx_ring_used = (uint32_t)vp_ringbuf_count(&comm->rx_ring);
    out->rx_ring_overflow = comm->rx_ring.overflow_cnt;
    out->tx_ring_used = (uint32_t)vp_ringbuf_count(&comm->tx_ring);
    out->tx_ring_overflow = comm->tx_ring.overflow_cnt;
    out->mav = comm->parser.stats;
    vp_mproto_get_stats(&comm->mproto, &out->mission);
}
