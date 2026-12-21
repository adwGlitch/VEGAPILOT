#ifndef VP_POS_CTL_H
#define VP_POS_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_alt_ctl.h"
#include "vp_att_ctl.h"
#include "vp_nav_est.h"
#include "vp_pid.h"
#include "vp_types.h"

typedef enum {
    VP_OUTER_REQ_DISABLED = 0,
    VP_OUTER_REQ_MANUAL = 1,
    VP_OUTER_REQ_ALT_HOLD = 2,
    VP_OUTER_REQ_POS_HOLD = 3
} vp_outer_req_mode_t;

typedef enum {
    VP_OUTER_STATE_DISABLED = 0,
    VP_OUTER_STATE_MANUAL = 1,
    VP_OUTER_STATE_ALT_HOLD = 2,
    VP_OUTER_STATE_POS_HOLD = 3,
    VP_OUTER_STATE_DEGRADED = 4,
    VP_OUTER_STATE_FAULT = 5
} vp_outer_state_t;

typedef struct {
    vp_pid_config_t pos_pid_cfg; /* Used identically for N [0] and E [1] */
    vp_pid_config_t vel_pid_cfg; /* Used identically for vN [0] and vE [1] */
    float max_horiz_speed_mps;
    float max_horiz_accel_mps2;
    float max_tilt_deg;
    uint32_t nav_timeout_ms;
    bool disable_horiz_on_gnss_stale; /* true stops horizontal control immediately on !gnss_fresh */
} vp_pos_ctl_config_t;

typedef struct {
    float desired_vel_ned_mps[2];
    float desired_accel_ned_mps2[2];
    float roll_deg;
    float pitch_deg;
    bool degraded;
    bool valid;
} vp_pos_ctl_out_t;

typedef struct {
    vp_pos_ctl_config_t config;
    vp_pid_t pos_pid[2];
    vp_pid_t vel_pid[2];
    vp_pos_ctl_out_t last_out;
    vp_status_t last_error;
    bool initialized;
} vp_pos_ctl_t;

typedef struct {
    float desired_pos_ned_m[2]; /* North, East (m) */
    float desired_alt_m;        /* Up (m) */
    float manual_throttle;      /* [0, 1] in MANUAL */
    vp_att_setpoint_t manual_att;
    vp_outer_req_mode_t req_mode;
} vp_outer_setpoint_t;

typedef struct {
    vp_outer_state_t state;
    vp_att_setpoint_t att_sp;
    vp_thrust_cmd_t thrust;
    vp_pos_ctl_out_t pos_out;
    vp_alt_ctl_out_t alt_out;
    bool horiz_ctl_active;
    bool alt_ctl_active;
    bool degraded;
    bool valid;
} vp_outer_ctl_out_t;

typedef struct {
    vp_alt_ctl_t alt_ctl;
    vp_pos_ctl_t pos_ctl;
    vp_cascaded_ctl_t inner_ctl;
    vp_outer_ctl_out_t last_outer;
    bool initialized;
} vp_flight_loop_t;

vp_pos_ctl_config_t vp_pos_ctl_default_config(void);
vp_status_t vp_pos_ctl_init(vp_pos_ctl_t *ctl, const vp_pos_ctl_config_t *cfg);
void vp_pos_ctl_reset(vp_pos_ctl_t *ctl);

/*
 * Converts desired NED horizontal acceleration [aN, aE] (m/s^2) at current yaw (deg)
 * into bounded Body FRD roll_deg and pitch_deg commands inside [-max_tilt_deg, +max_tilt_deg].
 */
vp_status_t vp_pos_accel_ned_to_attitude_deg(
    float accel_n_mps2,
    float accel_e_mps2,
    float current_yaw_deg,
    float max_tilt_deg,
    float *out_roll_deg,
    float *out_pitch_deg
);

vp_status_t vp_pos_ctl_step(
    vp_pos_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    const float desired_pos_ned_m[2],
    const vp_nav_state_t *nav,
    vp_pos_ctl_out_t *out
);

/* Complete M2-B4 (B4.2 outer + B4.1 inner + Quad-X mixer) closed-loop step */
vp_status_t vp_flight_loop_init(
    vp_flight_loop_t *loop,
    const vp_alt_ctl_config_t *alt_cfg,
    const vp_pos_ctl_config_t *pos_cfg,
    const vp_att_ctl_config_t *att_cfg,
    const vp_rate_ctl_config_t *rate_cfg
);
void vp_flight_loop_reset(vp_flight_loop_t *loop);

vp_status_t vp_flight_loop_step(
    vp_flight_loop_t *loop,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    const vp_outer_setpoint_t *sp,
    const vp_nav_state_t *nav,
    const vp_ahrs_t *ahrs,
    const vp_imu_sample_t *imu,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out
);

#endif /* VP_POS_CTL_H */
