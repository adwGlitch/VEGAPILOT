#ifndef VP_MODE_MANAGER_H
#define VP_MODE_MANAGER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_ahrs.h"
#include "vp_arming.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_types.h"

#define VP_MODE_EVENT_CAP 16U

typedef enum {
    VP_FM_DISARMED = 0,
    VP_FM_MANUAL = 1,
    VP_FM_ALTITUDE_HOLD = 2,
    VP_FM_POSITION_HOLD = 3,
    VP_FM_AUTONOMOUS = 4,
    VP_FM_RETURN_TO_HOME = 5,
    VP_FM_LAND = 6,
    VP_FM_DEGRADED = 7,
    VP_FM_EMERGENCY_STOP = 8
} vp_fm_id_t;

typedef enum {
    VP_SP_OWNER_NONE = 0,
    VP_SP_OWNER_RC_MANUAL = 1,
    VP_SP_OWNER_ALT_CTL = 2,
    VP_SP_OWNER_POS_CTL = 3,
    VP_SP_OWNER_MISSION = 4,
    VP_SP_OWNER_FAILSAFE = 5
} vp_sp_owner_t;

typedef enum {
    VP_MODE_REASON_NONE = 0,
    VP_MODE_REASON_INIT = 1,
    VP_MODE_REASON_USER_REQ = 2,
    VP_MODE_REASON_DISARMED = 3,
    VP_MODE_REASON_EMERGENCY_STOP = 4,
    VP_MODE_REASON_IMU_FAULT = 5,
    VP_MODE_REASON_ATTITUDE_FAULT = 6,
    VP_MODE_REASON_WATCHDOG = 7,
    VP_MODE_REASON_BATTERY_FAULT = 8,
    VP_MODE_REASON_RC_LOSS = 9,
    VP_MODE_REASON_GCS_LOSS = 10,
    VP_MODE_REASON_GNSS_LOSS = 11,
    VP_MODE_REASON_BARO_LOSS = 12,
    VP_MODE_REASON_NAV_INVALID = 13,
    VP_MODE_REASON_MISSION_UNREADY = 14,
    VP_MODE_REASON_UNIMPLEMENTED_CAP = 15,
    VP_MODE_REASON_NOT_ARMED = 16
} vp_mode_reason_t;

typedef struct {
    bool mission_uploaded;
    bool mission_ready;
    bool home_valid;
    bool rtl_capable;       /* false in M2-B4.3 until M2-B5 implements RTL */
    bool land_capable;      /* false in M2-B4.3 until M2-B5 implements Auto Land */
    bool autonomous_capable;/* false in M2-B4.3 until M2-B5 implements 5-WP executor */
} vp_mode_mission_status_t;

typedef struct {
    uint32_t max_pilot_age_ms;
    bool require_baro_to_enter_alt;
    bool fail_closed_on_crit_batt;
    bool gcs_loss_triggers_failsafe;
} vp_mode_mgr_config_t;

typedef struct {
    uint32_t timestamp_us;
    vp_fm_id_t from_mode;
    vp_fm_id_t to_mode;
    vp_mode_reason_t reason;
    bool accepted;
} vp_mode_event_t;

typedef struct {
    vp_fm_id_t active_mode;
    vp_sp_owner_t setpoint_owner;
    vp_outer_req_mode_t outer_req_mode;
    vp_mode_reason_t last_reject_reason;
    vp_mode_reason_t last_transition_reason;
    bool controllers_active;
    bool failsafe_override;
    bool degraded;
} vp_mode_status_t;

typedef struct {
    vp_mode_mgr_config_t config;
    vp_mode_status_t status;
    vp_outer_setpoint_t active_sp;
    bool has_seeded_alt;
    bool has_seeded_pos;
    vp_mode_event_t events[VP_MODE_EVENT_CAP];
    uint32_t event_head;
    uint32_t event_count;
    uint32_t reject_count;
    bool initialized;
} vp_mode_mgr_t;

typedef struct {
    const vp_safety_ctx_t *safety;
    const vp_imu_sample_t *imu;
    const vp_rc_input_t *rc;
    const vp_battery_sample_t *batt;
    const vp_gnss_sample_t *gnss;
    const vp_ahrs_t *ahrs;
    const vp_nav_state_t *nav;
    const vp_flight_loop_t *flight_loop;
    const vp_mode_mission_status_t *mission;
    bool watchdog_tripped;
} vp_mode_inputs_t;

vp_mode_mgr_config_t vp_mode_mgr_default_config(void);
vp_status_t vp_mode_mgr_init(vp_mode_mgr_t *mgr, const vp_mode_mgr_config_t *cfg);
void vp_mode_mgr_reset(vp_mode_mgr_t *mgr, uint32_t now_us);

/*
 * Validates and applies an explicit operator/GCS flight mode transition request.
 * Never bypasses M1 vp_safety_motors_allowed(); rejects unmet preconditions explicitly
 * and preserves the prior safe mode when rejected.
 */
vp_status_t vp_mode_mgr_request(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    vp_fm_id_t requested_mode,
    const vp_mode_inputs_t *in
);

/*
 * Runs supervisory priority arbitration, sensor/failsafe monitoring, controller ownership
 * transitions, bumpless setpoint seeding, and executes the coordinated vp_flight_loop_step().
 * M1 safety remains sole authority over motor authorization and PWM locking.
 */
vp_status_t vp_mode_mgr_step(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    const vp_mode_inputs_t *in,
    vp_flight_loop_t *loop,
    float manual_yaw_rate_rps,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out
);

bool vp_mode_mgr_get_recent_event(const vp_mode_mgr_t *mgr, uint32_t age_index, vp_mode_event_t *out);

#endif /* VP_MODE_MANAGER_H */
