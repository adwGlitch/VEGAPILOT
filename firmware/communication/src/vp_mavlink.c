#include "vp_mavlink.h"
#include <string.h>

uint16_t vp_mav_crc_init(void) {
    return 0xFFFFU;
}

uint16_t vp_mav_crc_accumulate(uint8_t byte, uint16_t crc) {
    uint8_t tmp = (uint8_t)(byte ^ (uint8_t)(crc & 0xFFU));
    tmp = (uint8_t)(tmp ^ (uint8_t)(tmp << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

bool vp_mav_lookup_crc_extra(uint32_t msgid, uint8_t *out_crc_extra) {
    if (out_crc_extra == NULL) {
        return false;
    }
    switch (msgid) {
        case VP_MAV_MSG_HEARTBEAT:            *out_crc_extra = VP_MAV_CRC_HEARTBEAT; return true;
        case VP_MAV_MSG_SYS_STATUS:           *out_crc_extra = VP_MAV_CRC_SYS_STATUS; return true;
        case VP_MAV_MSG_SYSTEM_TIME:          *out_crc_extra = VP_MAV_CRC_SYSTEM_TIME; return true;
        case VP_MAV_MSG_GPS_RAW_INT:          *out_crc_extra = VP_MAV_CRC_GPS_RAW_INT; return true;
        case VP_MAV_MSG_ATTITUDE:             *out_crc_extra = VP_MAV_CRC_ATTITUDE; return true;
        case VP_MAV_MSG_GLOBAL_POSITION_INT:  *out_crc_extra = VP_MAV_CRC_GLOBAL_POSITION_INT; return true;
        case VP_MAV_MSG_MISSION_CURRENT:      *out_crc_extra = VP_MAV_CRC_MISSION_CURRENT; return true;
        case VP_MAV_MSG_MISSION_REQUEST_LIST: *out_crc_extra = VP_MAV_CRC_MISSION_REQUEST_LIST; return true;
        case VP_MAV_MSG_MISSION_COUNT:        *out_crc_extra = VP_MAV_CRC_MISSION_COUNT; return true;
        case VP_MAV_MSG_MISSION_ITEM_REACHED: *out_crc_extra = VP_MAV_CRC_MISSION_ITEM_REACHED; return true;
        case VP_MAV_MSG_MISSION_ACK:          *out_crc_extra = VP_MAV_CRC_MISSION_ACK; return true;
        case VP_MAV_MSG_MISSION_REQUEST_INT:  *out_crc_extra = VP_MAV_CRC_MISSION_REQUEST_INT; return true;
        case VP_MAV_MSG_MISSION_ITEM_INT:     *out_crc_extra = VP_MAV_CRC_MISSION_ITEM_INT; return true;
        case VP_MAV_MSG_VFR_HUD:              *out_crc_extra = VP_MAV_CRC_VFR_HUD; return true;
        case VP_MAV_MSG_COMMAND_LONG:         *out_crc_extra = VP_MAV_CRC_COMMAND_LONG; return true;
        case VP_MAV_MSG_COMMAND_ACK:          *out_crc_extra = VP_MAV_CRC_COMMAND_ACK; return true;
        case VP_MAV_MSG_BATTERY_STATUS:       *out_crc_extra = VP_MAV_CRC_BATTERY_STATUS; return true;
        case VP_MAV_MSG_STATUSTEXT:           *out_crc_extra = VP_MAV_CRC_STATUSTEXT; return true;
        default: return false;
    }
}

void vp_mav_parser_init(vp_mav_parser_t *p) {
    if (p == NULL) {
        return;
    }
    memset(p, 0, sizeof(*p));
    p->state = VP_MAV_PARSE_STX;
    p->crc = vp_mav_crc_init();
}

void vp_mav_parser_reset(vp_mav_parser_t *p) {
    if (p == NULL) {
        return;
    }
    vp_mav_stats_t stats = p->stats;
    bool has_seq = p->has_last_seq;
    uint8_t last_seq = p->last_seq;
    uint8_t tx_seq = p->tx_seq;
    memset(p, 0, sizeof(*p));
    p->state = VP_MAV_PARSE_STX;
    p->crc = vp_mav_crc_init();
    p->stats = stats;
    p->has_last_seq = has_seq;
    p->last_seq = last_seq;
    p->tx_seq = tx_seq;
}

static uint8_t mav_trimmed_len(const uint8_t *payload, uint8_t len) {
    while (len > 1U && payload[len - 1U] == 0U) {
        len--;
    }
    return len;
}

vp_mav_step_result_t vp_mav_parse_byte(vp_mav_parser_t *p, uint8_t byte, vp_mav_msg_t *out_msg) {
    if (p == NULL) {
        return VP_MAV_STEP_NONE;
    }

    switch (p->state) {
        case VP_MAV_PARSE_STX:
            if (byte == VP_MAV2_STX) {
                memset(&p->cur, 0, sizeof(p->cur));
                p->payload_idx = 0U;
                p->sig_idx = 0U;
                p->crc = vp_mav_crc_init();
                p->state = VP_MAV_PARSE_LEN;
            }
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_LEN:
            p->cur.len = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_INCOMPAT;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_INCOMPAT:
            p->cur.incompat_flags = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_COMPAT;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_COMPAT:
            p->cur.compat_flags = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_SEQ;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_SEQ:
            p->cur.seq = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_SYSID;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_SYSID:
            p->cur.sysid = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_COMPID;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_COMPID:
            p->cur.compid = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_MSGID0;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_MSGID0:
            p->cur.msgid = (uint32_t)byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_MSGID1;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_MSGID1:
            p->cur.msgid |= ((uint32_t)byte << 8);
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            p->state = VP_MAV_PARSE_MSGID2;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_MSGID2:
            p->cur.msgid |= ((uint32_t)byte << 16);
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            if (p->cur.len == 0U) {
                p->state = VP_MAV_PARSE_CRC_L;
            } else {
                p->state = VP_MAV_PARSE_PAYLOAD;
            }
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_PAYLOAD:
            p->cur.payload[p->payload_idx++] = byte;
            p->crc = vp_mav_crc_accumulate(byte, p->crc);
            if (p->payload_idx >= p->cur.len) {
                p->state = VP_MAV_PARSE_CRC_L;
            }
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_CRC_L:
            p->crc_low = byte;
            p->state = VP_MAV_PARSE_CRC_H;
            return VP_MAV_STEP_NONE;

        case VP_MAV_PARSE_CRC_H: {
            uint16_t rx_crc = (uint16_t)((uint16_t)p->crc_low | ((uint16_t)byte << 8));
            uint8_t crc_extra = 0U;
            bool is_signed = ((p->cur.incompat_flags & VP_MAV2_IFLAG_SIGNED) != 0U);
            bool known = vp_mav_lookup_crc_extra(p->cur.msgid, &crc_extra);

            if (!known) {
                p->stats.rx_unknown_id++;
                p->state = is_signed ? VP_MAV_PARSE_SIGNATURE : VP_MAV_PARSE_STX;
                return VP_MAV_STEP_UNKNOWN_MSG;
            }

            uint16_t calc_crc = vp_mav_crc_accumulate(crc_extra, p->crc);
            if (calc_crc != rx_crc) {
                p->stats.rx_crc_err++;
                p->state = VP_MAV_PARSE_STX;
                return VP_MAV_STEP_CRC_ERROR;
            }

            if (is_signed) {
                p->sig_idx = 0U;
                p->state = VP_MAV_PARSE_SIGNATURE;
                return VP_MAV_STEP_NONE;
            }

            if (p->has_last_seq) {
                uint8_t expected = (uint8_t)(p->last_seq + 1U);
                if (p->cur.seq != expected) {
                    p->stats.rx_seq_gaps++;
                }
            }
            p->has_last_seq = true;
            p->last_seq = p->cur.seq;
            p->stats.rx_ok++;
            if (out_msg != NULL) {
                *out_msg = p->cur;
            }
            p->state = VP_MAV_PARSE_STX;
            return VP_MAV_STEP_FRAME_OK;
        }

        case VP_MAV_PARSE_SIGNATURE:
            p->sig_idx++;
            if (p->sig_idx >= VP_MAV2_SIGNATURE_LEN) {
                p->stats.rx_signed_dropped++;
                p->state = VP_MAV_PARSE_STX;
                return VP_MAV_STEP_SIGNED_DROPPED;
            }
            return VP_MAV_STEP_NONE;

        default:
            p->state = VP_MAV_PARSE_STX;
            return VP_MAV_STEP_NONE;
    }
}

size_t vp_mav_encode_frame(
    uint8_t seq,
    uint8_t sysid,
    uint8_t compid,
    uint32_t msgid,
    const uint8_t *payload,
    uint8_t payload_len,
    uint8_t crc_extra,
    uint8_t *out_buf,
    size_t out_cap
) {
    if (out_buf == NULL || (payload_len > 0U && payload == NULL)) {
        return 0U;
    }
    uint8_t trimmed = (payload_len == 0U) ? 0U : mav_trimmed_len(payload, payload_len);
    size_t total = (size_t)VP_MAV2_HEADER_LEN + (size_t)trimmed + (size_t)VP_MAV2_CHECKSUM_LEN;
    if (total > out_cap) {
        return 0U;
    }

    out_buf[0] = VP_MAV2_STX;
    out_buf[1] = trimmed;
    out_buf[2] = 0U; /* incompat_flags (unsigned local link) */
    out_buf[3] = 0U; /* compat_flags */
    out_buf[4] = seq;
    out_buf[5] = sysid;
    out_buf[6] = compid;
    out_buf[7] = (uint8_t)(msgid & 0xFFU);
    out_buf[8] = (uint8_t)((msgid >> 8) & 0xFFU);
    out_buf[9] = (uint8_t)((msgid >> 16) & 0xFFU);

    uint16_t crc = vp_mav_crc_init();
    for (size_t i = 1U; i < VP_MAV2_HEADER_LEN; ++i) {
        crc = vp_mav_crc_accumulate(out_buf[i], crc);
    }
    for (size_t i = 0U; i < (size_t)trimmed; ++i) {
        out_buf[VP_MAV2_HEADER_LEN + i] = payload[i];
        crc = vp_mav_crc_accumulate(payload[i], crc);
    }
    crc = vp_mav_crc_accumulate(crc_extra, crc);

    out_buf[VP_MAV2_HEADER_LEN + trimmed] = (uint8_t)(crc & 0xFFU);
    out_buf[VP_MAV2_HEADER_LEN + trimmed + 1U] = (uint8_t)((crc >> 8) & 0xFFU);
    return total;
}

uint8_t vp_mav_get_u8(const uint8_t *p, size_t off, size_t len) {
    if (p == NULL || off >= len) {
        return 0U;
    }
    return p[off];
}

uint16_t vp_mav_get_u16(const uint8_t *p, size_t off, size_t len) {
    uint16_t b0 = (uint16_t)vp_mav_get_u8(p, off, len);
    uint16_t b1 = (uint16_t)vp_mav_get_u8(p, off + 1U, len);
    return (uint16_t)(b0 | (uint16_t)(b1 << 8));
}

int16_t vp_mav_get_i16(const uint8_t *p, size_t off, size_t len) {
    uint16_t u = vp_mav_get_u16(p, off, len);
    int16_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

uint32_t vp_mav_get_u32(const uint8_t *p, size_t off, size_t len) {
    uint32_t b0 = (uint32_t)vp_mav_get_u8(p, off, len);
    uint32_t b1 = (uint32_t)vp_mav_get_u8(p, off + 1U, len);
    uint32_t b2 = (uint32_t)vp_mav_get_u8(p, off + 2U, len);
    uint32_t b3 = (uint32_t)vp_mav_get_u8(p, off + 3U, len);
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

int32_t vp_mav_get_i32(const uint8_t *p, size_t off, size_t len) {
    uint32_t u = vp_mav_get_u32(p, off, len);
    int32_t v = 0;
    memcpy(&v, &u, sizeof(v));
    return v;
}

float vp_mav_get_f32(const uint8_t *p, size_t off, size_t len) {
    uint32_t u = vp_mav_get_u32(p, off, len);
    float v = 0.0f;
    memcpy(&v, &u, sizeof(v));
    return v;
}

void vp_mav_put_u8(uint8_t *p, size_t off, uint8_t v) {
    p[off] = v;
}

void vp_mav_put_u16(uint8_t *p, size_t off, uint16_t v) {
    p[off] = (uint8_t)(v & 0xFFU);
    p[off + 1U] = (uint8_t)((v >> 8) & 0xFFU);
}

void vp_mav_put_i16(uint8_t *p, size_t off, int16_t v) {
    uint16_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    vp_mav_put_u16(p, off, u);
}

void vp_mav_put_u32(uint8_t *p, size_t off, uint32_t v) {
    p[off] = (uint8_t)(v & 0xFFU);
    p[off + 1U] = (uint8_t)((v >> 8) & 0xFFU);
    p[off + 2U] = (uint8_t)((v >> 16) & 0xFFU);
    p[off + 3U] = (uint8_t)((v >> 24) & 0xFFU);
}

void vp_mav_put_i32(uint8_t *p, size_t off, int32_t v) {
    uint32_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    vp_mav_put_u32(p, off, u);
}

void vp_mav_put_u64(uint8_t *p, size_t off, uint64_t v) {
    for (size_t i = 0U; i < 8U; ++i) {
        p[off + i] = (uint8_t)((v >> (i * 8U)) & 0xFFU);
    }
}

void vp_mav_put_f32(uint8_t *p, size_t off, float v) {
    uint32_t u = 0U;
    memcpy(&u, &v, sizeof(u));
    vp_mav_put_u32(p, off, u);
}
