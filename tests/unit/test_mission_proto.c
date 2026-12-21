#include "vp_test.h"
#include "vp_gnss_proc.h"
#include "vp_mavlink.h"
#include "vp_mission.h"
#include "vp_mission_proto.h"
#include <math.h>
#include <string.h>

typedef struct {
    uint32_t last_msgid;
    uint8_t last_payload[64];
    uint8_t last_len;
    uint32_t tx_count;
} fake_tx_t;

static bool fake_tx_cb(void *ctx, uint32_t msgid, const uint8_t *pl, uint8_t len) {
    fake_tx_t *tx = (fake_tx_t *)ctx;
    tx->last_msgid = msgid;
    tx->last_len = len;
    if (len > 0U && pl != NULL) {
        memcpy(tx->last_payload, pl, len <= sizeof(tx->last_payload) ? len : sizeof(tx->last_payload));
    }
    tx->tx_count++;
    return true;
}

static vp_mav_msg_t make_count_msg(uint16_t count) {
    vp_mav_msg_t m;
    memset(&m, 0, sizeof(m));
    m.msgid = VP_MAV_MSG_MISSION_COUNT;
    m.len = 5U;
    vp_mav_put_u16(m.payload, 0U, count);
    vp_mav_put_u8(m.payload, 2U, 1U);
    vp_mav_put_u8(m.payload, 3U, 1U);
    vp_mav_put_u8(m.payload, 4U, VP_MAV_MISSION_TYPE_MISSION);
    return m;
}

static vp_mav_msg_t make_item_msg(uint16_t seq, double lat, double lon, float alt, float radius, float speed, float dwell_s) {
    vp_mav_msg_t m;
    memset(&m, 0, sizeof(m));
    m.msgid = VP_MAV_MSG_MISSION_ITEM_INT;
    m.len = 38U;
    vp_mav_put_f32(m.payload, 0U, dwell_s);
    vp_mav_put_f32(m.payload, 4U, radius);
    vp_mav_put_f32(m.payload, 8U, speed);
    vp_mav_put_i32(m.payload, 16U, (int32_t)llround(lat * 1e7));
    vp_mav_put_i32(m.payload, 20U, (int32_t)llround(lon * 1e7));
    vp_mav_put_f32(m.payload, 24U, alt);
    vp_mav_put_u16(m.payload, 28U, seq);
    vp_mav_put_u16(m.payload, 30U, VP_MAV_CMD_NAV_WAYPOINT);
    vp_mav_put_u8(m.payload, 34U, VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT);
    vp_mav_put_u8(m.payload, 37U, VP_MAV_MISSION_TYPE_MISSION);
    return m;
}

static void test_atomic_upload_rejections_timeout_estop_and_readback(void) {
    vp_gnss_proc_t gp;
    vp_gnss_proc_config_t gcfg = vp_gnss_proc_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_init(&gp, &gcfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_set_origin(&gp, 13.0, 77.5, 900.0));

    vp_mission_mgr_t mgr;
    vp_mission_config_t mcfg = vp_mission_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_init(&mgr, &mcfg));

    vp_mode_mission_status_t ms;
    memset(&ms, 0, sizeof(ms));

    vp_mission_proto_t mp;
    vp_mproto_init(&mp, NULL);
    fake_tx_t tx;
    memset(&tx, 0, sizeof(tx));

    uint32_t t = 100000U;

    /* 1. Reject 0 and 6 waypoints */
    vp_mav_msg_t m0 = make_count_msg(0U);
    vp_mproto_handle_msg(&mp, t, &m0, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_REJECTED, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MISSION_INVALID, mp.last_ack_result);

    vp_mav_msg_t m6 = make_count_msg(6U);
    vp_mproto_handle_msg(&mp, t, &m6, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_REJECTED, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MISSION_NO_SPACE, mp.last_ack_result);

    /* 2. Upload valid 5-waypoint mission atomically */
    vp_mav_msg_t c5 = make_count_msg(5U);
    vp_mproto_handle_msg(&mp, t, &c5, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_REQUESTING_ITEMS, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MSG_MISSION_REQUEST_INT, (int)tx.last_msgid);

    for (uint16_t i = 0U; i < 5U; ++i) {
        t += 10000U;
        vp_mav_msg_t it = make_item_msg(i, 13.0 + (double)i * 0.0001, 77.5, 10.0f + (float)i, 2.0f, 3.0f, 5.0f);
        vp_mproto_handle_msg(&mp, t, &it, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    }
    VP_ASSERT_EQ_INT(VP_MPROTO_ACKNOWLEDGED, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MISSION_ACCEPTED, mp.last_ack_result);
    VP_ASSERT_TRUE(mp.has_committed);
    VP_ASSERT_EQ_INT(5, (int)mp.committed.waypoint_count);
    VP_ASSERT_TRUE(ms.mission_uploaded && ms.mission_ready);

    /* 3. Interrupted transfer with out-of-order seq preserves previous 5-WP mission */
    uint32_t committed_id_before = mp.committed.mission_id;
    vp_mav_msg_t c2 = make_count_msg(2U);
    vp_mproto_handle_msg(&mp, t, &c2, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    vp_mav_msg_t bad_seq = make_item_msg(1U, 13.0001, 77.5, 12.0f, 2.0f, 3.0f, 5.0f);
    vp_mproto_handle_msg(&mp, t + 1000U, &bad_seq, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_PROTOCOL_ERROR, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MISSION_INVALID_SEQUENCE, mp.last_ack_result);
    VP_ASSERT_EQ_INT((int)committed_id_before, (int)mp.committed.mission_id);
    VP_ASSERT_EQ_INT(5, (int)mp.committed.waypoint_count);

    /* 4. Transfer timeout preserves committed mission */
    vp_mproto_handle_msg(&mp, t, &c2, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    vp_mproto_tick(&mp, t + (VP_MISSION_PROTO_TIMEOUT_MS + 100U) * 1000U, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_TIMEOUT, mp.state);
    VP_ASSERT_EQ_INT((int)committed_id_before, (int)mp.committed.mission_id);

    /* 5. E-STOP aborts active upload safely */
    vp_mproto_handle_msg(&mp, t, &c2, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    vp_mproto_abort(&mp, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MPROTO_ABORTED, mp.state);
    VP_ASSERT_EQ_INT(VP_MAV_MISSION_OPERATION_CANCELLED, mp.last_ack_result);
    VP_ASSERT_EQ_INT((int)committed_id_before, (int)mp.committed.mission_id);

    /* 6. Readback returns stored count and exact waypoint fields */
    vp_mav_msg_t rlist;
    memset(&rlist, 0, sizeof(rlist));
    rlist.msgid = VP_MAV_MSG_MISSION_REQUEST_LIST;
    rlist.len = 3U;
    vp_mproto_handle_msg(&mp, t, &rlist, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MAV_MSG_MISSION_COUNT, (int)tx.last_msgid);
    VP_ASSERT_EQ_INT(5, (int)vp_mav_get_u16(tx.last_payload, 0U, tx.last_len));

    vp_mav_msg_t rreq;
    memset(&rreq, 0, sizeof(rreq));
    rreq.msgid = VP_MAV_MSG_MISSION_REQUEST_INT;
    rreq.len = 5U;
    vp_mav_put_u16(rreq.payload, 0U, 2U);
    vp_mproto_handle_msg(&mp, t, &rreq, false, &mgr, &gp, &ms, fake_tx_cb, &tx);
    VP_ASSERT_EQ_INT(VP_MAV_MSG_MISSION_ITEM_INT, (int)tx.last_msgid);
    VP_ASSERT_NEAR(12.0f, vp_mav_get_f32(tx.last_payload, 24U, tx.last_len), 1e-4f);
}

int main(void) {
    test_atomic_upload_rejections_timeout_estop_and_readback();
    VP_TEST_SUMMARY("test_mission_proto");
}
