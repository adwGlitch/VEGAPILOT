#ifndef VP_MAVLINK_H
#define VP_MAVLINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/*
 * Original zero-heap C99 MAVLink v2 framing codec for VEGAPILOT.
 * All message IDs, payload lengths, wire orders, and CRC_EXTRA bytes verified
 * directly against pymavlink 2.4.50 (dialects.v20.common, MIT license).
 */

#define VP_MAV2_STX              0xFDU
#define VP_MAV2_HEADER_LEN       10U
#define VP_MAV2_CHECKSUM_LEN     2U
#define VP_MAV2_SIGNATURE_LEN    13U
#define VP_MAV2_MAX_PAYLOAD_LEN  255U
#define VP_MAV2_MAX_FRAME_LEN    (VP_MAV2_HEADER_LEN + VP_MAV2_MAX_PAYLOAD_LEN + VP_MAV2_CHECKSUM_LEN + VP_MAV2_SIGNATURE_LEN)
#define VP_MAV2_IFLAG_SIGNED     0x01U

/* Verified standard MAVLink v2 Message IDs */
#define VP_MAV_MSG_HEARTBEAT            0U
#define VP_MAV_MSG_SYS_STATUS           1U
#define VP_MAV_MSG_SYSTEM_TIME          2U
#define VP_MAV_MSG_GPS_RAW_INT          24U
#define VP_MAV_MSG_ATTITUDE             30U
#define VP_MAV_MSG_GLOBAL_POSITION_INT  33U
#define VP_MAV_MSG_MISSION_CURRENT      42U
#define VP_MAV_MSG_MISSION_REQUEST_LIST 43U
#define VP_MAV_MSG_MISSION_COUNT        44U
#define VP_MAV_MSG_MISSION_ITEM_REACHED 46U
#define VP_MAV_MSG_MISSION_ACK          47U
#define VP_MAV_MSG_MISSION_REQUEST_INT  51U
#define VP_MAV_MSG_MISSION_ITEM_INT     73U
#define VP_MAV_MSG_VFR_HUD              74U
#define VP_MAV_MSG_COMMAND_LONG         76U
#define VP_MAV_MSG_COMMAND_ACK          77U
#define VP_MAV_MSG_BATTERY_STATUS       147U
#define VP_MAV_MSG_STATUSTEXT           253U

/* Verified MAVLink common CRC_EXTRA values (pymavlink 2.4.50) */
#define VP_MAV_CRC_HEARTBEAT            50U
#define VP_MAV_CRC_SYS_STATUS           124U
#define VP_MAV_CRC_SYSTEM_TIME          137U
#define VP_MAV_CRC_GPS_RAW_INT          24U
#define VP_MAV_CRC_ATTITUDE             39U
#define VP_MAV_CRC_GLOBAL_POSITION_INT  104U
#define VP_MAV_CRC_MISSION_CURRENT      28U
#define VP_MAV_CRC_MISSION_REQUEST_LIST 132U
#define VP_MAV_CRC_MISSION_COUNT        221U
#define VP_MAV_CRC_MISSION_ITEM_REACHED 11U
#define VP_MAV_CRC_MISSION_ACK          153U
#define VP_MAV_CRC_MISSION_REQUEST_INT  196U
#define VP_MAV_CRC_MISSION_ITEM_INT     38U
#define VP_MAV_CRC_VFR_HUD              20U
#define VP_MAV_CRC_COMMAND_LONG         152U
#define VP_MAV_CRC_COMMAND_ACK          143U
#define VP_MAV_CRC_BATTERY_STATUS       154U
#define VP_MAV_CRC_STATUSTEXT           83U

/* Verified MAVLink enums used by Phase 6 */
#define VP_MAV_TYPE_QUADROTOR           2U
#define VP_MAV_TYPE_GCS                 6U
#define VP_MAV_AUTOPILOT_INVALID        8U
#define VP_MAV_AUTOPILOT_GENERIC        0U
#define VP_MAV_MODE_FLAG_SAFETY_ARMED   128U
#define VP_MAV_MODE_FLAG_CUSTOM_MODE    1U
#define VP_MAV_STATE_STANDBY            3U
#define VP_MAV_STATE_ACTIVE             4U
#define VP_MAV_STATE_CRITICAL           5U
#define VP_MAV_STATE_EMERGENCY          6U

#define VP_MAV_FRAME_GLOBAL_RELATIVE_ALT     3U
#define VP_MAV_FRAME_GLOBAL_RELATIVE_ALT_INT 6U
#define VP_MAV_CMD_NAV_WAYPOINT              16U
#define VP_MAV_CMD_NAV_RETURN_TO_LAUNCH      20U
#define VP_MAV_CMD_NAV_LAND                  21U
#define VP_MAV_CMD_COMPONENT_ARM_DISARM      400U
#define VP_MAV_CMD_DO_SET_MODE               176U

#define VP_MAV_RESULT_ACCEPTED               0U
#define VP_MAV_RESULT_TEMPORARILY_REJECTED   1U
#define VP_MAV_RESULT_DENIED                 2U
#define VP_MAV_RESULT_UNSUPPORTED            3U
#define VP_MAV_RESULT_FAILED                 4U

#define VP_MAV_MISSION_TYPE_MISSION          0U
#define VP_MAV_MISSION_ACCEPTED              0U
#define VP_MAV_MISSION_ERROR                 1U
#define VP_MAV_MISSION_UNSUPPORTED_FRAME     2U
#define VP_MAV_MISSION_UNSUPPORTED           3U
#define VP_MAV_MISSION_NO_SPACE              4U
#define VP_MAV_MISSION_INVALID               5U
#define VP_MAV_MISSION_INVALID_PARAM1        6U
#define VP_MAV_MISSION_INVALID_PARAM2        7U
#define VP_MAV_MISSION_INVALID_PARAM4        9U
#define VP_MAV_MISSION_INVALID_PARAM5_X      10U
#define VP_MAV_MISSION_INVALID_PARAM6_Y      11U
#define VP_MAV_MISSION_INVALID_PARAM7        12U
#define VP_MAV_MISSION_INVALID_SEQUENCE      13U
#define VP_MAV_MISSION_DENIED                14U
#define VP_MAV_MISSION_OPERATION_CANCELLED   15U

typedef struct {
    uint8_t len;
    uint8_t incompat_flags;
    uint8_t compat_flags;
    uint8_t seq;
    uint8_t sysid;
    uint8_t compid;
    uint32_t msgid;
    uint8_t payload[VP_MAV2_MAX_PAYLOAD_LEN];
} vp_mav_msg_t;

typedef enum {
    VP_MAV_PARSE_STX = 0,
    VP_MAV_PARSE_LEN,
    VP_MAV_PARSE_INCOMPAT,
    VP_MAV_PARSE_COMPAT,
    VP_MAV_PARSE_SEQ,
    VP_MAV_PARSE_SYSID,
    VP_MAV_PARSE_COMPID,
    VP_MAV_PARSE_MSGID0,
    VP_MAV_PARSE_MSGID1,
    VP_MAV_PARSE_MSGID2,
    VP_MAV_PARSE_PAYLOAD,
    VP_MAV_PARSE_CRC_L,
    VP_MAV_PARSE_CRC_H,
    VP_MAV_PARSE_SIGNATURE
} vp_mav_parse_state_t;

typedef enum {
    VP_MAV_STEP_NONE = 0,
    VP_MAV_STEP_FRAME_OK,
    VP_MAV_STEP_CRC_ERROR,
    VP_MAV_STEP_UNKNOWN_MSG,
    VP_MAV_STEP_SIGNED_DROPPED,
    VP_MAV_STEP_LEN_ERROR
} vp_mav_step_result_t;

typedef struct {
    uint32_t rx_ok;
    uint32_t rx_crc_err;
    uint32_t rx_unknown_id;
    uint32_t rx_len_err;
    uint32_t rx_signed_dropped;
    uint32_t rx_seq_gaps;
    uint32_t tx_ok;
} vp_mav_stats_t;

typedef struct {
    vp_mav_parse_state_t state;
    uint8_t payload_idx;
    uint8_t sig_idx;
    uint8_t crc_low;
    uint16_t crc;
    bool has_last_seq;
    uint8_t last_seq;
    uint8_t tx_seq;
    vp_mav_msg_t cur;
    vp_mav_stats_t stats;
} vp_mav_parser_t;

/* CRC-16/MCRF4XX (X.25) helpers */
uint16_t vp_mav_crc_init(void);
uint16_t vp_mav_crc_accumulate(uint8_t byte, uint16_t crc);
bool vp_mav_lookup_crc_extra(uint32_t msgid, uint8_t *out_crc_extra);

/* Parser lifecycle & byte-by-byte ingestion */
void vp_mav_parser_init(vp_mav_parser_t *p);
void vp_mav_parser_reset(vp_mav_parser_t *p);
vp_mav_step_result_t vp_mav_parse_byte(vp_mav_parser_t *p, uint8_t byte, vp_mav_msg_t *out_msg);

/* MAVLink v2 encoder with trailing-zero truncation */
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
);

/* Safe little-endian readers/writers (zero unaligned pointer casts) */
uint16_t vp_mav_get_u16(const uint8_t *p, size_t off, size_t len);
int16_t vp_mav_get_i16(const uint8_t *p, size_t off, size_t len);
uint32_t vp_mav_get_u32(const uint8_t *p, size_t off, size_t len);
int32_t vp_mav_get_i32(const uint8_t *p, size_t off, size_t len);
float vp_mav_get_f32(const uint8_t *p, size_t off, size_t len);
uint8_t vp_mav_get_u8(const uint8_t *p, size_t off, size_t len);

void vp_mav_put_u8(uint8_t *p, size_t off, uint8_t v);
void vp_mav_put_u16(uint8_t *p, size_t off, uint16_t v);
void vp_mav_put_i16(uint8_t *p, size_t off, int16_t v);
void vp_mav_put_u32(uint8_t *p, size_t off, uint32_t v);
void vp_mav_put_i32(uint8_t *p, size_t off, int32_t v);
void vp_mav_put_u64(uint8_t *p, size_t off, uint64_t v);
void vp_mav_put_f32(uint8_t *p, size_t off, float v);

#endif /* VP_MAVLINK_H */
