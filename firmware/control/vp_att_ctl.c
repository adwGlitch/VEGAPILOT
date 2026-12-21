#include "vp_att_ctl.h"
#include "vp_mixer.h"
#include "vp_quat.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp_sym_f32(float v, float abs_max) {
    if (v > abs_max) {
        return abs_max;
    }
    if (v < -abs_max) {
        return -abs_max;
    }
    return v;
}

float vp_ctl_wrap_deg_180(float angle_deg) {
    if (!isfinite(angle_deg)) {
        return 0.0f;
    }
    float wrapped = fmodf(angle_deg + 180.0f, 360.0f);
    if (wrapped <= 0.0f) {
        wrapped += 360.0f;
    }
    return wrapped - 180.0f;
}

float vp_ctl_wrap_rad_pi(float angle_rad) {
    if (!isfinite(angle_rad)) {
        return 0.0f;
    }
    float two_pi = 2.0f * VP_PI_F;
    float wrapped = fmodf(angle_rad + VP_PI_F, two_pi);
    if (wrapped <= 0.0f) {
        wrapped += two_pi;
    }
    return wrapped - VP_PI_F;
}

vp_att_ctl_config_t vp_att_ctl_default_config(void) {
    vp_att_ctl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.kp_roll = 4.5f;
    cfg.kp_pitch = 4.5f;
    cfg.kp_yaw = 2.5f;
    cfg.max_tilt_deg = 35.0f;
    cfg.max_rate_rps[0] = 4.0f;
    cfg.max_rate_rps[1] = 4.0f;
    cfg.max_rate_rps[2] = 2.5f;
    cfg.attitude_timeout_ms = VP_ATTITUDE_TIMEOUT_MS;
    cfg.allow_relative_yaw_hold = false;
    return cfg;
}

vp_status_t vp_att_ctl_init(vp_att_ctl_t *ctl, const vp_att_ctl_config_t *cfg) {
    if (ctl == NULL || cfg == NULL || cfg->attitude_timeout_ms == 0U) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->kp_roll) || !isfinite(cfg->kp_pitch) || !isfinite(cfg->kp_yaw) ||
        !isfinite(cfg->max_tilt_deg) || cfg->kp_roll < 0.0f || cfg->kp_pitch < 0.0f ||
        cfg->kp_yaw < 0.0f || cfg->max_tilt_deg <= 0.0f || cfg->max_tilt_deg > 55.0f) {
        return VP_ERR_INVALID_ARG;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(cfg->max_rate_rps[i]) || cfg->max_rate_rps[i] <= 0.0f) {
            return VP_ERR_INVALID_ARG;
        }
    }

    memset(ctl, 0, sizeof(*ctl));
    ctl->config = *cfg;
    ctl->last_error = VP_OK;
    ctl->initialized = true;
    return VP_OK;
}

void vp_att_ctl_reset(vp_att_ctl_t *ctl) {
    if (ctl == NULL || !ctl->initialized) {
        return;
    }
    memset(&ctl->last_out, 0, sizeof(ctl->last_out));
    ctl->last_out.yaw_authority = VP_YAW_AUTH_NONE;
}

vp_status_t vp_att_ctl_step(
    vp_att_ctl_t *ctl,
    uint32_t now_us,
    const vp_att_setpoint_t *sp,
    const vp_ahrs_t *ahrs,
    vp_att_ctl_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (ctl == NULL || !ctl->initialized) {
        return (ctl == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (sp == NULL || ahrs == NULL || out == NULL) {
        ctl->last_error = VP_ERR_INVALID_ARG;
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(sp->roll_deg) || !isfinite(sp->pitch_deg) ||
        !isfinite(sp->yaw_deg) || !isfinite(sp->yaw_rate_rps)) {
        vp_att_ctl_reset(ctl);
        ctl->last_error = VP_ERR_NAN;
        return VP_ERR_NAN;
    }
    if (!vp_ahrs_is_healthy(ahrs, now_us)) {
        vp_att_ctl_reset(ctl);
        ctl->last_error = VP_ERR_STATE;
        return VP_ERR_STATE;
    }
    if (!isfinite(ahrs->attitude.roll_deg) || !isfinite(ahrs->attitude.pitch_deg) ||
        !isfinite(ahrs->attitude.yaw_deg) || !vp_safety_timestamp_fresh(now_us, ahrs->attitude.timestamp_us,
                                                                       ctl->config.attitude_timeout_ms)) {
        vp_att_ctl_reset(ctl);
        ctl->last_error = VP_ERR_TIMEOUT;
        return VP_ERR_TIMEOUT;
    }
    if (ahrs->health.yaw_authority == VP_YAW_AUTH_NONE) {
        vp_att_ctl_reset(ctl);
        ctl->last_error = VP_ERR_STATE;
        return VP_ERR_STATE;
    }

    float target_roll_deg = clamp_sym_f32(sp->roll_deg, ctl->config.max_tilt_deg);
    float target_pitch_deg = clamp_sym_f32(sp->pitch_deg, ctl->config.max_tilt_deg);

    float roll_err_rad = vp_ctl_wrap_deg_180(target_roll_deg - ahrs->attitude.roll_deg) * VP_DEG_TO_RAD_F;
    float pitch_err_rad = vp_ctl_wrap_deg_180(target_pitch_deg - ahrs->attitude.pitch_deg) * VP_DEG_TO_RAD_F;

    float des_p = clamp_sym_f32(ctl->config.kp_roll * roll_err_rad, ctl->config.max_rate_rps[0]);
    float des_q = clamp_sym_f32(ctl->config.kp_pitch * pitch_err_rad, ctl->config.max_rate_rps[1]);

    float des_r = 0.0f;
    bool hold_active = false;
    bool abs_heading = false;
    if (sp->yaw_heading_hold &&
        (ahrs->health.yaw_authority == VP_YAW_AUTH_MAG_FUSED || ctl->config.allow_relative_yaw_hold)) {
        float yaw_err_rad = vp_ctl_wrap_deg_180(sp->yaw_deg - ahrs->attitude.yaw_deg) * VP_DEG_TO_RAD_F;
        des_r = clamp_sym_f32(ctl->config.kp_yaw * yaw_err_rad, ctl->config.max_rate_rps[2]);
        hold_active = true;
        abs_heading = (ahrs->health.yaw_authority == VP_YAW_AUTH_MAG_FUSED);
    } else {
        des_r = clamp_sym_f32(sp->yaw_rate_rps, ctl->config.max_rate_rps[2]);
        hold_active = false;
        abs_heading = false;
    }

    out->desired_rate_rps[0] = des_p;
    out->desired_rate_rps[1] = des_q;
    out->desired_rate_rps[2] = des_r;
    out->yaw_authority = ahrs->health.yaw_authority;
    out->heading_hold_active = hold_active;
    out->absolute_heading_active = abs_heading;
    out->valid = true;

    ctl->last_out = *out;
    ctl->last_error = VP_OK;
    return VP_OK;
}

vp_status_t vp_cascaded_ctl_init(
    vp_cascaded_ctl_t *ctl,
    const vp_att_ctl_config_t *att_cfg,
    const vp_rate_ctl_config_t *rate_cfg
) {
    if (ctl == NULL || att_cfg == NULL || rate_cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(ctl, 0, sizeof(*ctl));
    vp_status_t st = vp_att_ctl_init(&ctl->att_ctl, att_cfg);
    if (st != VP_OK) {
        return st;
    }
    st = vp_rate_ctl_init(&ctl->rate_ctl, rate_cfg);
    if (st != VP_OK) {
        return st;
    }
    ctl->initialized = true;
    return VP_OK;
}

void vp_cascaded_ctl_reset(vp_cascaded_ctl_t *ctl) {
    if (ctl == NULL || !ctl->initialized) {
        return;
    }
    vp_att_ctl_reset(&ctl->att_ctl);
    vp_rate_ctl_reset(&ctl->rate_ctl);
    ctl->norm_cmd[0] = 0.0f;
    ctl->norm_cmd[1] = 0.0f;
    ctl->norm_cmd[2] = 0.0f;
    memset(&ctl->att_out, 0, sizeof(ctl->att_out));
}

vp_status_t vp_cascaded_ctl_step(
    vp_cascaded_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    float throttle_norm,
    const vp_att_setpoint_t *sp,
    const vp_ahrs_t *ahrs,
    const vp_imu_sample_t *imu,
    vp_motor_output_t *motors_out
) {
    if (motors_out != NULL) {
        vp_mixer_output_disarmed(motors_out);
    }
    if (ctl == NULL || !ctl->initialized) {
        return (ctl == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (motors_out == NULL) {
        vp_cascaded_ctl_reset(ctl);
        return VP_ERR_INVALID_ARG;
    }

    /* Fail-closed M1 safety gate: reset controllers cleanly when not ARMED */
    if (safety == NULL || !vp_safety_motors_allowed(safety)) {
        vp_cascaded_ctl_reset(ctl);
        vp_mixer_output_disarmed(motors_out);
        return VP_ERR_SAFETY_LOCK;
    }

    if (!isfinite(throttle_norm)) {
        vp_cascaded_ctl_reset(ctl);
        vp_mixer_output_disarmed(motors_out);
        return VP_ERR_NAN;
    }

    vp_att_ctl_out_t att_out;
    vp_status_t st = vp_att_ctl_step(&ctl->att_ctl, now_us, sp, ahrs, &att_out);
    if (st != VP_OK || !att_out.valid) {
        vp_cascaded_ctl_reset(ctl);
        vp_mixer_output_disarmed(motors_out);
        return (st != VP_OK) ? st : VP_ERR_STATE;
    }

    float cmd[3] = { 0.0f, 0.0f, 0.0f };
    st = vp_rate_ctl_step(&ctl->rate_ctl, now_us, att_out.desired_rate_rps, imu, cmd);
    if (st != VP_OK) {
        vp_cascaded_ctl_reset(ctl);
        vp_mixer_output_disarmed(motors_out);
        return st;
    }

    st = vp_mixer_quad_x(true, throttle_norm, cmd[0], cmd[1], cmd[2], motors_out);
    if (st != VP_OK) {
        vp_cascaded_ctl_reset(ctl);
        vp_mixer_output_disarmed(motors_out);
        return st;
    }

    ctl->att_out = att_out;
    ctl->norm_cmd[0] = cmd[0];
    ctl->norm_cmd[1] = cmd[1];
    ctl->norm_cmd[2] = cmd[2];
    return VP_OK;
}
