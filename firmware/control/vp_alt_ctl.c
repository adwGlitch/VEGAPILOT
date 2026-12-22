#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp_f32(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static vp_status_t alt_ctl_fail(vp_alt_ctl_t *ctl, vp_status_t err, vp_alt_ctl_out_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        vp_thrust_cmd_disarmed(&out->thrust);
    }
    if (ctl != NULL) {
        vp_alt_ctl_reset(ctl);
        ctl->last_error = err;
    }
    return err;
}

vp_alt_ctl_config_t vp_alt_ctl_default_config(void) {
    vp_alt_ctl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    vp_pid_config_t alt_p = {
        1.2f,   /* kp */
        0.0f,   /* ki */
        0.0f,   /* kd */
        -2.0f,  /* output_min (m/s) */
        3.0f,   /* output_max (m/s) */
        -0.5f,  /* integral_min */
        0.5f,   /* integral_max */
        0.0f,   /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true
    };
    vp_pid_config_t vvel_p = {
        0.22f,  /* kp -> delta normalized thrust per (m/s) */
        0.12f,  /* ki */
        0.02f,  /* kd */
        -0.45f, /* output_min (allows hitting thrust min limiter 0.08 cleanly) */
        0.50f,  /* output_max (allows hitting thrust max limiter 0.90 cleanly) */
        -0.25f, /* integral_min */
        0.25f,  /* integral_max */
        15.0f,  /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true
    };

    cfg.alt_pid_cfg = alt_p;
    cfg.vvel_pid_cfg = vvel_p;
    cfg.thrust_cfg = vp_thrust_default_config();
    cfg.max_climb_mps = 3.0f;
    cfg.max_descent_mps = 2.0f;
    cfg.nav_timeout_ms = 50U;
    cfg.require_baro_fresh = false;
    return cfg;
}

vp_status_t vp_alt_ctl_init(vp_alt_ctl_t *ctl, const vp_alt_ctl_config_t *cfg) {
    if (ctl == NULL || cfg == NULL || cfg->nav_timeout_ms == 0U ||
        !vp_thrust_config_valid(&cfg->thrust_cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(cfg->max_climb_mps) || !isfinite(cfg->max_descent_mps) ||
        cfg->max_climb_mps <= 0.0f || cfg->max_descent_mps <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }

    memset(ctl, 0, sizeof(*ctl));
    vp_status_t st = vp_pid_init(&ctl->alt_pid, &cfg->alt_pid_cfg);
    if (st != VP_OK) {
        return st;
    }
    st = vp_pid_init(&ctl->vvel_pid, &cfg->vvel_pid_cfg);
    if (st != VP_OK) {
        return st;
    }

    ctl->config = *cfg;
    ctl->last_error = VP_OK;
    ctl->initialized = true;
    return VP_OK;
}

void vp_alt_ctl_reset(vp_alt_ctl_t *ctl) {
    if (ctl == NULL || !ctl->initialized) {
        return;
    }
    vp_pid_reset(&ctl->alt_pid);
    vp_pid_reset(&ctl->vvel_pid);
    memset(&ctl->last_out, 0, sizeof(ctl->last_out));
    vp_thrust_cmd_disarmed(&ctl->last_out.thrust);
}

vp_status_t vp_alt_ctl_step(
    vp_alt_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    float desired_alt_m,
    const vp_nav_state_t *nav,
    vp_alt_ctl_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        vp_thrust_cmd_disarmed(&out->thrust);
    }
    if (ctl == NULL || !ctl->initialized) {
        return (ctl == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (out == NULL || nav == NULL) {
        return alt_ctl_fail(ctl, VP_ERR_INVALID_ARG, out);
    }
    if (safety == NULL || !vp_safety_motors_allowed(safety)) {
        return alt_ctl_fail(ctl, VP_ERR_SAFETY_LOCK, out);
    }
    if (!isfinite(desired_alt_m) || !isfinite(nav->altitude_m) || !isfinite(nav->vertical_vel_mps)) {
        return alt_ctl_fail(ctl, VP_ERR_NAN, out);
    }
    if (!vp_safety_timestamp_fresh(now_us, nav->timestamp_us, ctl->config.nav_timeout_ms)) {
        return alt_ctl_fail(ctl, VP_ERR_TIMEOUT, out);
    }
    if (!nav->imu_fresh || !nav->alt_valid || nav->health.state == VP_NAV_STATE_FAULT) {
        return alt_ctl_fail(ctl, VP_ERR_STATE, out);
    }
    /* SH2: Unconditionally reject unhealthy attitude during recovery LAND */
    if (safety->arm_state == VP_ARM_FAILSAFE_ACTIVE &&
        safety->recovery_auth == VP_REC_AUTH_LAND &&
        !nav->attitude_healthy) {
        return alt_ctl_fail(ctl, VP_ERR_STATE, out);
    }
    if (ctl->config.require_baro_fresh && !nav->baro_fresh) {
        return alt_ctl_fail(ctl, VP_ERR_STATE, out);
    }

    float raw_climb = 0.0f;
    vp_status_t st = vp_pid_update_ts(
        &ctl->alt_pid, nav->timestamp_us, desired_alt_m, nav->altitude_m, &raw_climb
    );
    if (st != VP_OK) {
        return alt_ctl_fail(ctl, st, out);
    }
    float des_climb = clamp_f32(raw_climb, -ctl->config.max_descent_mps, ctl->config.max_climb_mps);

    float delta_thrust = 0.0f;
    st = vp_pid_update_ts(
        &ctl->vvel_pid, nav->timestamp_us, des_climb, nav->vertical_vel_mps, &delta_thrust
    );
    if (st != VP_OK) {
        return alt_ctl_fail(ctl, st, out);
    }

    float req_thrust = ctl->config.thrust_cfg.hover_thrust_norm + delta_thrust;
    vp_thrust_cmd_t thrust_cmd;
    st = vp_thrust_allocate(&ctl->config.thrust_cfg, safety, req_thrust, &thrust_cmd);
    if (st != VP_OK || !thrust_cmd.valid || !thrust_cmd.authorized) {
        return alt_ctl_fail(ctl, (st != VP_OK) ? st : VP_ERR_SAFETY_LOCK, out);
    }

    out->desired_climb_mps = des_climb;
    out->thrust = thrust_cmd;
    out->degraded = !nav->baro_fresh || !nav->attitude_healthy;
    out->valid = true;

    ctl->last_out = *out;
    ctl->last_error = VP_OK;
    return VP_OK;
}
