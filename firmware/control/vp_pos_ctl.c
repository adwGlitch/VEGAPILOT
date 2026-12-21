#include "vp_pos_ctl.h"
#include "vp_arming.h"
#include "vp_imu_calib.h"
#include "vp_mixer.h"
#include "vp_quat.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static void limit_vec2_radius(float *v0, float *v1, float max_rad) {
    float n = sqrtf((*v0 * *v0) + (*v1 * *v1));
    if (n > max_rad && n > 1e-6f) {
        float scale = max_rad / n;
        *v0 *= scale;
        *v1 *= scale;
    }
}

static float clamp_sym_f32(float v, float abs_max) {
    if (v > abs_max) {
        return abs_max;
    }
    if (v < -abs_max) {
        return -abs_max;
    }
    return v;
}

static vp_status_t pos_ctl_fail(vp_pos_ctl_t *ctl, vp_status_t err, vp_pos_ctl_out_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (ctl != NULL) {
        vp_pos_ctl_reset(ctl);
        ctl->last_error = err;
    }
    return err;
}

vp_pos_ctl_config_t vp_pos_ctl_default_config(void) {
    vp_pos_ctl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    vp_pid_config_t pos_p = {
        0.8f,   /* kp (m -> m/s) */
        0.0f,   /* ki */
        0.0f,   /* kd */
        -5.0f,  /* output_min */
        5.0f,   /* output_max */
        -1.0f,  /* integral_min */
        1.0f,   /* integral_max */
        0.0f,   /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true
    };
    vp_pid_config_t vel_p = {
        1.8f,   /* kp (m/s -> m/s^2) */
        0.15f,  /* ki */
        0.05f,  /* kd */
        -5.0f,  /* output_min */
        5.0f,   /* output_max */
        -2.0f,  /* integral_min */
        2.0f,   /* integral_max */
        15.0f,  /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true
    };

    cfg.pos_pid_cfg = pos_p;
    cfg.vel_pid_cfg = vel_p;
    cfg.max_horiz_speed_mps = 3.8f;
    cfg.max_horiz_accel_mps2 = 4.5f;
    cfg.max_tilt_deg = 25.0f;
    cfg.nav_timeout_ms = 50U;
    cfg.disable_horiz_on_gnss_stale = false;
    return cfg;
}

vp_status_t vp_pos_ctl_init(vp_pos_ctl_t *ctl, const vp_pos_ctl_config_t *cfg) {
    if (ctl == NULL || cfg == NULL || cfg->nav_timeout_ms == 0U) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->max_horiz_speed_mps) || !isfinite(cfg->max_horiz_accel_mps2) ||
        !isfinite(cfg->max_tilt_deg) || cfg->max_horiz_speed_mps <= 0.0f ||
        cfg->max_horiz_accel_mps2 <= 0.0f || cfg->max_tilt_deg <= 0.0f || cfg->max_tilt_deg > 45.0f) {
        return VP_ERR_INVALID_ARG;
    }

    memset(ctl, 0, sizeof(*ctl));
    for (uint32_t i = 0U; i < 2U; ++i) {
        vp_status_t st = vp_pid_init(&ctl->pos_pid[i], &cfg->pos_pid_cfg);
        if (st != VP_OK) {
            return st;
        }
        st = vp_pid_init(&ctl->vel_pid[i], &cfg->vel_pid_cfg);
        if (st != VP_OK) {
            return st;
        }
    }

    ctl->config = *cfg;
    ctl->last_error = VP_OK;
    ctl->initialized = true;
    return VP_OK;
}

void vp_pos_ctl_reset(vp_pos_ctl_t *ctl) {
    if (ctl == NULL || !ctl->initialized) {
        return;
    }
    for (uint32_t i = 0U; i < 2U; ++i) {
        vp_pid_reset(&ctl->pos_pid[i]);
        vp_pid_reset(&ctl->vel_pid[i]);
    }
    memset(&ctl->last_out, 0, sizeof(ctl->last_out));
}

vp_status_t vp_pos_accel_ned_to_attitude_deg(
    float accel_n_mps2,
    float accel_e_mps2,
    float current_yaw_deg,
    float max_tilt_deg,
    float *out_roll_deg,
    float *out_pitch_deg
) {
    if (out_roll_deg == NULL || out_pitch_deg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *out_roll_deg = 0.0f;
    *out_pitch_deg = 0.0f;

    if (!isfinite(accel_n_mps2) || !isfinite(accel_e_mps2) ||
        !isfinite(current_yaw_deg) || !isfinite(max_tilt_deg)) {
        return VP_ERR_NAN;
    }
    if (max_tilt_deg <= 0.0f || max_tilt_deg > 55.0f) {
        return VP_ERR_INVALID_ARG;
    }

    /* Rotate horizontal NED acceleration into heading-aligned Forward/Right frame */
    float yaw_rad = current_yaw_deg * VP_DEG_TO_RAD_F;
    float cy = cosf(yaw_rad);
    float sy = sinf(yaw_rad);
    float a_fwd = (accel_n_mps2 * cy) + (accel_e_mps2 * sy);
    float a_right = (-accel_n_mps2 * sy) + (accel_e_mps2 * cy);

    /* Radially limit acceleration to stay inside the combined tilt cone */
    float max_accel_tilt = VP_GRAVITY_MPS2 * tanf(max_tilt_deg * VP_DEG_TO_RAD_F);
    limit_vec2_radius(&a_fwd, &a_right, max_accel_tilt);

    /*
     * Exact inverse for R_y(pitch) * R_x(roll) * [0, 0, -c]^T = [a_fwd, a_right, -g]^T:
     *   pitch = -atan2(a_fwd, g)                      (+pitch = nose up -> -a_fwd)
     *   roll  = +atan2(a_right, sqrt(a_fwd^2 + g^2))  (+roll  = right down -> +a_right)
     */
    float pitch_deg = -atan2f(a_fwd, VP_GRAVITY_MPS2) * VP_RAD_TO_DEG_F;
    float roll_deg = atan2f(a_right, sqrtf((a_fwd * a_fwd) + (VP_GRAVITY_MPS2 * VP_GRAVITY_MPS2))) * VP_RAD_TO_DEG_F;

    *out_roll_deg = clamp_sym_f32(roll_deg, max_tilt_deg);
    *out_pitch_deg = clamp_sym_f32(pitch_deg, max_tilt_deg);
    return VP_OK;
}

vp_status_t vp_pos_ctl_step(
    vp_pos_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    const float desired_pos_ned_m[2],
    const vp_nav_state_t *nav,
    vp_pos_ctl_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (ctl == NULL || !ctl->initialized) {
        return (ctl == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (out == NULL || nav == NULL || desired_pos_ned_m == NULL) {
        return pos_ctl_fail(ctl, VP_ERR_INVALID_ARG, out);
    }
    if (safety == NULL || !vp_safety_motors_allowed(safety)) {
        return pos_ctl_fail(ctl, VP_ERR_SAFETY_LOCK, out);
    }
    if (!isfinite(desired_pos_ned_m[0]) || !isfinite(desired_pos_ned_m[1]) ||
        !isfinite(nav->pos_ned_m[0]) || !isfinite(nav->pos_ned_m[1]) ||
        !isfinite(nav->vel_ned_mps[0]) || !isfinite(nav->vel_ned_mps[1]) ||
        !isfinite(nav->attitude_euler.yaw_deg)) {
        return pos_ctl_fail(ctl, VP_ERR_NAN, out);
    }
    if (!vp_safety_timestamp_fresh(now_us, nav->timestamp_us, ctl->config.nav_timeout_ms)) {
        return pos_ctl_fail(ctl, VP_ERR_TIMEOUT, out);
    }
    if (!nav->imu_fresh || !nav->attitude_healthy || !nav->pos_valid || !nav->vel_valid ||
        nav->health.state == VP_NAV_STATE_FAULT) {
        return pos_ctl_fail(ctl, VP_ERR_STATE, out);
    }
    if (ctl->config.disable_horiz_on_gnss_stale && !nav->gnss_fresh) {
        return pos_ctl_fail(ctl, VP_ERR_STATE, out);
    }

    float des_vel[2] = { 0.0f, 0.0f };
    for (uint32_t i = 0U; i < 2U; ++i) {
        vp_status_t st = vp_pid_update_ts(
            &ctl->pos_pid[i], nav->timestamp_us, desired_pos_ned_m[i], nav->pos_ned_m[i], &des_vel[i]
        );
        if (st != VP_OK) {
            return pos_ctl_fail(ctl, st, out);
        }
    }
    limit_vec2_radius(&des_vel[0], &des_vel[1], ctl->config.max_horiz_speed_mps);

    float des_acc[2] = { 0.0f, 0.0f };
    for (uint32_t i = 0U; i < 2U; ++i) {
        vp_status_t st = vp_pid_update_ts(
            &ctl->vel_pid[i], nav->timestamp_us, des_vel[i], nav->vel_ned_mps[i], &des_acc[i]
        );
        if (st != VP_OK) {
            return pos_ctl_fail(ctl, st, out);
        }
    }
    limit_vec2_radius(&des_acc[0], &des_acc[1], ctl->config.max_horiz_accel_mps2);

    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    vp_status_t st = vp_pos_accel_ned_to_attitude_deg(
        des_acc[0], des_acc[1], nav->attitude_euler.yaw_deg, ctl->config.max_tilt_deg, &roll_deg, &pitch_deg
    );
    if (st != VP_OK) {
        return pos_ctl_fail(ctl, st, out);
    }

    out->desired_vel_ned_mps[0] = des_vel[0];
    out->desired_vel_ned_mps[1] = des_vel[1];
    out->desired_accel_ned_mps2[0] = des_acc[0];
    out->desired_accel_ned_mps2[1] = des_acc[1];
    out->roll_deg = roll_deg;
    out->pitch_deg = pitch_deg;
    out->degraded = !nav->gnss_fresh || nav->health.sensor_disagreement;
    out->valid = true;

    ctl->last_out = *out;
    ctl->last_error = VP_OK;
    return VP_OK;
}

vp_status_t vp_flight_loop_init(
    vp_flight_loop_t *loop,
    const vp_alt_ctl_config_t *alt_cfg,
    const vp_pos_ctl_config_t *pos_cfg,
    const vp_att_ctl_config_t *att_cfg,
    const vp_rate_ctl_config_t *rate_cfg
) {
    if (loop == NULL || alt_cfg == NULL || pos_cfg == NULL || att_cfg == NULL || rate_cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(loop, 0, sizeof(*loop));
    vp_status_t st = vp_alt_ctl_init(&loop->alt_ctl, alt_cfg);
    if (st != VP_OK) {
        return st;
    }
    st = vp_pos_ctl_init(&loop->pos_ctl, pos_cfg);
    if (st != VP_OK) {
        return st;
    }
    st = vp_cascaded_ctl_init(&loop->inner_ctl, att_cfg, rate_cfg);
    if (st != VP_OK) {
        return st;
    }
    loop->last_outer.state = VP_OUTER_STATE_DISABLED;
    loop->initialized = true;
    return VP_OK;
}

void vp_flight_loop_reset(vp_flight_loop_t *loop) {
    if (loop == NULL || !loop->initialized) {
        return;
    }
    vp_alt_ctl_reset(&loop->alt_ctl);
    vp_pos_ctl_reset(&loop->pos_ctl);
    vp_cascaded_ctl_reset(&loop->inner_ctl);
    memset(&loop->last_outer, 0, sizeof(loop->last_outer));
    vp_thrust_cmd_disarmed(&loop->last_outer.thrust);
    loop->last_outer.state = VP_OUTER_STATE_DISABLED;
}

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
) {
    if (motors_out != NULL) {
        vp_mixer_output_disarmed(motors_out);
    }
    if (outer_out != NULL) {
        memset(outer_out, 0, sizeof(*outer_out));
        vp_thrust_cmd_disarmed(&outer_out->thrust);
    }
    if (loop == NULL || !loop->initialized) {
        return (loop == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (sp == NULL || motors_out == NULL) {
        vp_flight_loop_reset(loop);
        return VP_ERR_INVALID_ARG;
    }

    vp_outer_ctl_out_t oout;
    memset(&oout, 0, sizeof(oout));
    vp_thrust_cmd_disarmed(&oout.thrust);

    if (sp->req_mode == VP_OUTER_REQ_DISABLED || safety == NULL || !vp_safety_motors_allowed(safety)) {
        vp_flight_loop_reset(loop);
        oout.state = (safety != NULL && safety->arm_state == VP_ARM_EMERGENCY_STOP)
                         ? VP_OUTER_STATE_FAULT
                         : VP_OUTER_STATE_DISABLED;
        loop->last_outer = oout;
        if (outer_out != NULL) {
            *outer_out = oout;
        }
        return (sp->req_mode == VP_OUTER_REQ_DISABLED) ? VP_OK : VP_ERR_SAFETY_LOCK;
    }

    /* Validate inner attitude/IMU before executing any flight loop */
    if (!vp_ahrs_is_healthy(ahrs, now_us) || imu == NULL || !imu->valid) {
        vp_flight_loop_reset(loop);
        oout.state = VP_OUTER_STATE_FAULT;
        loop->last_outer = oout;
        if (outer_out != NULL) {
            *outer_out = oout;
        }
        return VP_ERR_STATE;
    }

    oout.att_sp = sp->manual_att;

    if (sp->req_mode == VP_OUTER_REQ_MANUAL) {
        vp_alt_ctl_reset(&loop->alt_ctl);
        vp_pos_ctl_reset(&loop->pos_ctl);
        vp_status_t st = vp_thrust_allocate(&loop->alt_ctl.config.thrust_cfg, safety, sp->manual_throttle, &oout.thrust);
        if (st != VP_OK) {
            vp_flight_loop_reset(loop);
            oout.state = VP_OUTER_STATE_FAULT;
            loop->last_outer = oout;
            if (outer_out != NULL) {
                *outer_out = oout;
            }
            return st;
        }
        oout.state = VP_OUTER_STATE_MANUAL;
        oout.valid = true;
    } else {
        /* ALT_HOLD or POS_HOLD: both require healthy vertical altitude control */
        vp_status_t ast = vp_alt_ctl_step(&loop->alt_ctl, safety, now_us, sp->desired_alt_m, nav, &oout.alt_out);
        if (ast != VP_OK || !oout.alt_out.valid) {
            vp_flight_loop_reset(loop);
            oout.state = VP_OUTER_STATE_FAULT;
            loop->last_outer = oout;
            if (outer_out != NULL) {
                *outer_out = oout;
            }
            return (ast != VP_OK) ? ast : VP_ERR_STATE;
        }
        oout.thrust = oout.alt_out.thrust;
        oout.alt_ctl_active = true;
        oout.degraded = oout.alt_out.degraded;

        if (sp->req_mode == VP_OUTER_REQ_POS_HOLD) {
            vp_status_t pst = vp_pos_ctl_step(&loop->pos_ctl, safety, now_us, sp->desired_pos_ned_m, nav, &oout.pos_out);
            if (pst == VP_OK && oout.pos_out.valid) {
                oout.att_sp.roll_deg = oout.pos_out.roll_deg;
                oout.att_sp.pitch_deg = oout.pos_out.pitch_deg;
                oout.horiz_ctl_active = true;
                oout.degraded = oout.degraded || oout.pos_out.degraded;
                oout.state = oout.degraded ? VP_OUTER_STATE_DEGRADED : VP_OUTER_STATE_POS_HOLD;
            } else {
                /*
                 * GNSS/position lost: never silently hold stale position integrators.
                 * Reset horizontal PIDs, level roll/pitch safely, and degrade to alt hold.
                 */
                vp_pos_ctl_reset(&loop->pos_ctl);
                oout.att_sp.roll_deg = 0.0f;
                oout.att_sp.pitch_deg = 0.0f;
                oout.horiz_ctl_active = false;
                oout.degraded = true;
                oout.state = VP_OUTER_STATE_DEGRADED;
            }
        } else {
            vp_pos_ctl_reset(&loop->pos_ctl);
            oout.state = oout.degraded ? VP_OUTER_STATE_DEGRADED : VP_OUTER_STATE_ALT_HOLD;
        }
        oout.valid = true;
    }

    vp_status_t mst = vp_cascaded_ctl_step(
        &loop->inner_ctl,
        safety,
        now_us,
        oout.thrust.norm,
        &oout.att_sp,
        ahrs,
        imu,
        motors_out
    );
    if (mst != VP_OK) {
        vp_flight_loop_reset(loop);
        vp_thrust_cmd_disarmed(&oout.thrust);
        oout.state = VP_OUTER_STATE_FAULT;
        oout.valid = false;
        loop->last_outer = oout;
        if (outer_out != NULL) {
            *outer_out = oout;
        }
        return mst;
    }

    loop->last_outer = oout;
    if (outer_out != NULL) {
        *outer_out = oout;
    }
    return VP_OK;
}
