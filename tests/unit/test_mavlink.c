#include "vp_test.h"
#include "vp_mavlink.h"
#include <string.h>

static void test_mavlink_roundtrip_crc_unknown_signed_seq(void) {
    vp_mav_parser_t p;
    vp_mav_parser_init(&p);

    /* 1. Valid HEARTBEAT roundtrip with trailing-zero truncation */
    uint8_t pl[9] = {0};
    vp_mav_put_u32(pl, 0U, 3U);
    vp_mav_put_u8(pl, 4U, VP_MAV_TYPE_GCS);
    vp_mav_put_u8(pl, 5U, VP_MAV_AUTOPILOT_INVALID);
    vp_mav_put_u8(pl, 6U, 0U);
    vp_mav_put_u8(pl, 7U, VP_MAV_STATE_ACTIVE);
    vp_mav_put_u8(pl, 8U, 3U);

    uint8_t frame[VP_MAV2_MAX_FRAME_LEN];
    size_t flen = vp_mav_encode_frame(
        255U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame)
    );
    VP_ASSERT_TRUE(flen > 12U);

    vp_mav_msg_t msg;
    vp_mav_step_result_t st = VP_MAV_STEP_NONE;
    for (size_t i = 0U; i < flen; ++i) {
        st = vp_mav_parse_byte(&p, frame[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_FRAME_OK, st);
    VP_ASSERT_EQ_INT(VP_MAV_MSG_HEARTBEAT, (int)msg.msgid);
    VP_ASSERT_EQ_INT(255, msg.seq);
    VP_ASSERT_EQ_INT(255, msg.sysid);
    VP_ASSERT_EQ_INT(VP_MAV_TYPE_GCS, vp_mav_get_u8(msg.payload, 4U, msg.len));

    /* 2. Sequence rollover 255 -> 0 is NOT a gap */
    size_t flen0 = vp_mav_encode_frame(
        0U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame)
    );
    for (size_t i = 0U; i < flen0; ++i) {
        st = vp_mav_parse_byte(&p, frame[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_FRAME_OK, st);
    VP_ASSERT_EQ_INT(0, (int)p.stats.rx_seq_gaps);

    /* 3. Sequence gap 0 -> 5 IS counted */
    size_t flen5 = vp_mav_encode_frame(
        5U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame)
    );
    for (size_t i = 0U; i < flen5; ++i) {
        st = vp_mav_parse_byte(&p, frame[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_FRAME_OK, st);
    VP_ASSERT_EQ_INT(1, (int)p.stats.rx_seq_gaps);

    /* 4. Corrupted CRC rejected cleanly */
    frame[flen5 - 1U] ^= 0xFFU;
    for (size_t i = 0U; i < flen5; ++i) {
        st = vp_mav_parse_byte(&p, frame[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_CRC_ERROR, st);
    VP_ASSERT_EQ_INT(1, (int)p.stats.rx_crc_err);

    /* 5. Unknown message ID rejected cleanly without desync */
    uint8_t unk[VP_MAV2_MAX_FRAME_LEN];
    size_t ulen = vp_mav_encode_frame(6U, 1U, 1U, 12345U, pl, 4U, 42U, unk, sizeof(unk));
    for (size_t i = 0U; i < ulen; ++i) {
        st = vp_mav_parse_byte(&p, unk[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_UNKNOWN_MSG, st);
    VP_ASSERT_EQ_INT(1, (int)p.stats.rx_unknown_id);

    /* 6. Signed frame dropped deterministically (unsigned local link policy) */
    uint8_t sig_frame[VP_MAV2_MAX_FRAME_LEN];
    size_t base_len = vp_mav_encode_frame(
        7U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, pl, 9U, VP_MAV_CRC_HEARTBEAT, sig_frame, sizeof(sig_frame)
    );
    /* Recompute CRC with incompat_flags = 0x01 */
    sig_frame[2] = VP_MAV2_IFLAG_SIGNED;
    uint16_t crc = vp_mav_crc_init();
    for (size_t i = 1U; i < base_len - 2U; ++i) {
        crc = vp_mav_crc_accumulate(sig_frame[i], crc);
    }
    crc = vp_mav_crc_accumulate(VP_MAV_CRC_HEARTBEAT, crc);
    sig_frame[base_len - 2U] = (uint8_t)(crc & 0xFFU);
    sig_frame[base_len - 1U] = (uint8_t)((crc >> 8) & 0xFFU);
    memset(&sig_frame[base_len], 0xAA, VP_MAV2_SIGNATURE_LEN);
    size_t sig_total = base_len + VP_MAV2_SIGNATURE_LEN;
    for (size_t i = 0U; i < sig_total; ++i) {
        st = vp_mav_parse_byte(&p, sig_frame[i], &msg);
    }
    VP_ASSERT_EQ_INT(VP_MAV_STEP_SIGNED_DROPPED, st);
    VP_ASSERT_EQ_INT(1, (int)p.stats.rx_signed_dropped);
}

int main(void) {
    test_mavlink_roundtrip_crc_unknown_signed_seq();
    VP_TEST_SUMMARY("test_mavlink");
}
