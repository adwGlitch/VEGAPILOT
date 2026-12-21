#ifndef VP_ATT_CTL_H
#define VP_ATT_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_ahrs.h"
#include "vp_arming.h"
#include "vp_rate_ctl.h"
#include "vp_types.h"

typedef struct {
    float roll_deg;
    float pitch_deg;
    float yaw_deg;          /* Target heading when yaw_heading_hold == true */
    float yaw_rate_rps;     /* Target yaw rate when yaw_heading_hold == false or mag absent */
    bool yaw_heading_hold;
} vp_att_setpoint_t;

typedef struct {
    float kp_roll;
    float kp_pitch;
    float kp_yaw;
    float max_tilt_deg;
    float max_rate_rps[3];
    uint32_t attitude_timeout_ms;
    bool allow_relative_yaw_hold; /* false refuses heading lock without mag authority */
} vp_att_ctl_config_t;

typedef struct {
    float desired_rate_rps[3];
    vp_yaw_authority_t yaw_authority;
    bool heading_hold_active;
    bool absolute_heading_active; /* true ONLY when VP_YAW_AUTH_MAG_FUSED is active */
    bool valid;
} vp_att_ctl_out_t;

typedef struct {
    vp_att_ctl_config_t config;
    vp_att_ctl_out_t last_out;
    vp_status_t last_error;
    bool initialized;
} vp_att_ctl_t;

typedef struct {
    vp_att_ctl_t att_ctl;
    vp_rate_ctl_t rate_ctl;
    float norm_cmd[3];
    vp_att_ctl_out_t att_out;
    bool initialized;
} vp_cascaded_ctl_t;

vp_att_ctl_config_t vp_att_ctl_default_config(void);
vp_status_t vp_att_ctl_init(vp_att_ctl_t *ctl, const vp_att_ctl_config_t *cfg);
void vp_att_ctl_reset(vp_att_ctl_t *ctl);

/* Wraps angle delta cleanly into (-180, +180] deg and (-pi, +pi] rad */
float vp_ctl_wrap_deg_180(float angle_deg);
float vp_ctl_wrap_rad_pi(float angle_rad);

vp_status_t vp_att_ctl_step(
    vp_att_ctl_t *ctl,
    uint32_t now_us,
    const vp_att_setpoint_t *sp,
    const vp_ahrs_t *ahrs,
    vp_att_ctl_out_t *out
);

vp_status_t vp_cascaded_ctl_init(
    vp_cascaded_ctl_t *ctl,
    const vp_att_ctl_config_t *att_cfg,
    const vp_rate_ctl_config_t *rate_cfg
);
void vp_cascaded_ctl_reset(vp_cascaded_ctl_t *ctl);

/*
 * Full safety-gated inner flight controller -> Quad-X mixer integration.
 * - Requires M1 vp_safety_motors_allowed(safety) == true AND healthy AHRS + fresh IMU.
 * - Resets controllers and forces vp_mixer_output_disarmed() (1000 us) whenever
 *   disarmed, in failsafe/emergency-stop, or on any invalid/stale sensor input.
 */
vp_status_t vp_cascaded_ctl_step(
    vp_cascaded_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    float throttle_norm,
    const vp_att_setpoint_t *sp,
    const vp_ahrs_t *ahrs,
    const vp_imu_sample_t *imu,
    vp_motor_output_t *motors_out
);

#endif /* VP_ATT_CTL_H */
