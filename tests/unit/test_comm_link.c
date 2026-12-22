#include "vp_test.h"
#include "vp_comm.h"
#include <string.h>

static uint32_t g_hb_cb_count = 0U;
static uint32_t g_hb_cb_last_us = 0U;

static void dummy_hb_cb(void *ctx, uint32_t now_us) {
    (void)ctx;
    g_hb_cb_count++;
    g_hb_cb_last_us = now_us;
}

static uint8_t dummy_cmd_cb(void *ctx, uint16_t cmd, const float params[7]) {
    (void)ctx;
    (void)params;
    return (cmd == VP_MAV_CMD_NAV_LAND) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_UNSUPPORTED;
}

static void test_comm_heartbeat_timeout_and_command_ack(void) {
    vp_comm_t comm;
    vp_comm_init(&comm, 1U, 1U);
    g_hb_cb_count = 0U;
    g_hb_cb_last_us = 0U;

    uint8_t hb_pl[9] = {0};
    vp_mav_put_u8(hb_pl, 4U, VP_MAV_TYPE_GCS);
    vp_mav_put_u8(hb_pl, 8U, 3U);

    uint8_t frame[VP_MAV2_MAX_FRAME_LEN];
    size_t flen = vp_mav_encode_frame(
        0U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame)
    );
    VP_ASSERT_EQ_INT((int)flen, (int)vp_comm_write_rx(&comm, frame, flen));

    uint32_t t = 100000U;
    uint32_t n = vp_comm_poll(&comm, t, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_EQ_INT(1, (int)n);
    VP_ASSERT_EQ_INT(VP_COMM_LINK_CONNECTED, comm.link_state);
    VP_ASSERT_TRUE(comm.gcs_hb_seen);
    VP_ASSERT_EQ_INT(1, (int)g_hb_cb_count);
    VP_ASSERT_EQ_INT((int)t, (int)g_hb_cb_last_us);

    /* Advance beyond 3s timeout -> link transitions to TIMEOUT */
    (void)vp_comm_poll(&comm, t + 3100000U, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_EQ_INT(VP_COMM_LINK_TIMEOUT, comm.link_state);

    /* Command routing produces valid COMMAND_ACK on TX ring */
    uint8_t cmd_pl[33] = {0};
    vp_mav_put_u16(cmd_pl, 28U, VP_MAV_CMD_NAV_LAND);
    vp_mav_put_u8(cmd_pl, 30U, 1U);
    vp_mav_put_u8(cmd_pl, 31U, 1U);
    size_t clen = vp_mav_encode_frame(
        1U, 255U, 190U, VP_MAV_MSG_COMMAND_LONG, cmd_pl, 33U, VP_MAV_CRC_COMMAND_LONG, frame, sizeof(frame)
    );
    (void)vp_comm_write_rx(&comm, frame, clen);
    (void)vp_comm_poll(&comm, t + 3200000U, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);

    uint8_t tx_buf[128];
    size_t tx_n = vp_comm_read_tx(&comm, tx_buf, sizeof(tx_buf));
    VP_ASSERT_TRUE(tx_n > 10U);

    vp_mav_parser_t rxp;
    vp_mav_parser_init(&rxp);
    vp_mav_msg_t rxm;
    bool got_ack = false;
    for (size_t i = 0U; i < tx_n; ++i) {
        if (vp_mav_parse_byte(&rxp, tx_buf[i], &rxm) == VP_MAV_STEP_FRAME_OK &&
            rxm.msgid == VP_MAV_MSG_COMMAND_ACK) {
            got_ack = true;
            VP_ASSERT_EQ_INT(VP_MAV_CMD_NAV_LAND, (int)vp_mav_get_u16(rxm.payload, 0U, rxm.len));
            VP_ASSERT_EQ_INT(VP_MAV_RESULT_ACCEPTED, (int)vp_mav_get_u8(rxm.payload, 2U, rxm.len));
        }
    }
    VP_ASSERT_TRUE(got_ack);
}

static void test_comm_f03_adversarial_heartbeat(void) {
    vp_comm_t comm;
    vp_comm_init(&comm, 1U, 1U);
    g_hb_cb_count = 0U;
    uint8_t frame[VP_MAV2_MAX_FRAME_LEN];
    uint8_t hb_pl[9] = {0};
    vp_mav_put_u8(hb_pl, 4U, VP_MAV_TYPE_GCS);
    vp_mav_put_u8(hb_pl, 8U, 3U);

    /* 1. Wrong sysid -> rejected */
    size_t flen = vp_mav_encode_frame(1U, 254U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    /* 2. Wrong compid -> rejected */
    flen = vp_mav_encode_frame(2U, 255U, 191U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    /* 3. Wrong sender type (quadrotor) with GCS sysid/compid -> rejected */
    hb_pl[4] = VP_MAV_TYPE_QUADROTOR;
    flen = vp_mav_encode_frame(3U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    /* 4. Short payload (8 bytes < 9) -> rejected */
    hb_pl[4] = VP_MAV_TYPE_GCS;
    flen = vp_mav_encode_frame(4U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 8U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);

    (void)vp_comm_poll(&comm, 100000U, 16U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_TRUE(!comm.gcs_hb_seen);
    VP_ASSERT_EQ_INT(VP_COMM_LINK_INIT, comm.link_state);
    VP_ASSERT_EQ_INT(0, (int)g_hb_cb_count);

    /* 5. Valid HB seq=255 -> accepted */
    flen = vp_mav_encode_frame(255U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 200000U, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_TRUE(comm.gcs_hb_seen);
    VP_ASSERT_EQ_INT(1, (int)g_hb_cb_count);

    /* 6. Duplicate seq=255 -> ignored */
    flen = vp_mav_encode_frame(255U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 300000U, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_EQ_INT(1, (int)g_hb_cb_count);

    /* 7. Sequence wraparound 255 -> 0 -> accepted */
    flen = vp_mav_encode_frame(0U, 255U, 190U, VP_MAV_MSG_HEARTBEAT, hb_pl, 9U, VP_MAV_CRC_HEARTBEAT, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 400000U, 8U, false, NULL, NULL, NULL, dummy_cmd_cb, NULL, dummy_hb_cb, NULL);
    VP_ASSERT_EQ_INT(2, (int)g_hb_cb_count);
    VP_ASSERT_EQ_INT(400000, (int)g_hb_cb_last_us);
}

static uint32_t g_cmd_cb_count = 0U;

static uint8_t counting_cmd_cb(void *ctx, uint16_t cmd, const float params[7]) {
    (void)ctx;
    (void)cmd;
    (void)params;
    g_cmd_cb_count++;
    return VP_MAV_RESULT_ACCEPTED;
}

static void test_comm_f08_command_target_and_length(void) {
    vp_comm_t comm;
    vp_comm_init(&comm, 1U, 1U);
    g_cmd_cb_count = 0U;
    uint8_t frame[VP_MAV2_MAX_FRAME_LEN];
    uint8_t cmd_pl[33] = {0};
    vp_mav_put_u16(cmd_pl, 28U, VP_MAV_CMD_NAV_LAND);

    /* 1. Short payload (30 bytes < 32) -> denied, callback NOT called */
    size_t flen = vp_mav_encode_frame(0U, 255U, 190U, VP_MAV_MSG_COMMAND_LONG, cmd_pl, 30U, VP_MAV_CRC_COMMAND_LONG, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 100000U, 8U, false, NULL, NULL, NULL, counting_cmd_cb, NULL, NULL, NULL);
    VP_ASSERT_EQ_INT(0, (int)g_cmd_cb_count);

    /* 2. Wrong target_system (2 != 1) -> ignored, callback NOT called */
    vp_mav_put_u8(cmd_pl, 30U, 2U);
    vp_mav_put_u8(cmd_pl, 31U, 1U);
    flen = vp_mav_encode_frame(1U, 255U, 190U, VP_MAV_MSG_COMMAND_LONG, cmd_pl, 33U, VP_MAV_CRC_COMMAND_LONG, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 200000U, 8U, false, NULL, NULL, NULL, counting_cmd_cb, NULL, NULL, NULL);
    VP_ASSERT_EQ_INT(0, (int)g_cmd_cb_count);

    /* 3. Matching target_system/component -> dispatched */
    vp_mav_put_u8(cmd_pl, 30U, 1U);
    vp_mav_put_u8(cmd_pl, 31U, 1U);
    flen = vp_mav_encode_frame(2U, 255U, 190U, VP_MAV_MSG_COMMAND_LONG, cmd_pl, 33U, VP_MAV_CRC_COMMAND_LONG, frame, sizeof(frame));
    (void)vp_comm_write_rx(&comm, frame, flen);
    (void)vp_comm_poll(&comm, 300000U, 8U, false, NULL, NULL, NULL, counting_cmd_cb, NULL, NULL, NULL);
    VP_ASSERT_EQ_INT(1, (int)g_cmd_cb_count);
}

int main(void) {
    test_comm_heartbeat_timeout_and_command_ack();
    test_comm_f03_adversarial_heartbeat();
    test_comm_f08_command_target_and_length();
    VP_TEST_SUMMARY("test_comm_link");
}
