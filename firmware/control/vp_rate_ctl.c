#include "vp_rate_ctl.h"
#include "vp_arming.h"
#include "vp_sensor_driver.h"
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

static vp_status_t rate_ctl_fail(vp_rate_ctl_t *ctl, vp_status_t err, float out_cmd[3]) {
    if (out_cmd != NULL) {
        out_cmd[0] = 0.0f;
        out_cmd[1] = 0.0f;
        out_cmd[2] = 0.0f;
    }
    if (ctl != NULL) {
        vp_rate_ctl_reset(ctl);
        ctl->last_error = err;
        ctl->fault_count++;
    }
    return err;
}

vp_rate_ctl_config_t vp_rate_ctl_default_config(void) {
    vp_rate_ctl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));

    vp_pid_config_t rp = {
        0.18f,  /* kp */
        0.15f,  /* ki */
        0.004f, /* kd */
        -1.0f,  /* output_min */
        1.0f,   /* output_max */
        -0.30f, /* integral_min */
        0.30f,  /* integral_max */
        35.0f,  /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true    /* derivative_on_measurement */
    };
    vp_pid_config_t yaw = {
        0.25f,  /* kp */
        0.10f,  /* ki */
        0.0f,   /* kd */
        -1.0f,  /* output_min */
        1.0f,   /* output_max */
        -0.25f, /* integral_min */
        0.25f,  /* integral_max */
        25.0f,  /* d_lpf_cutoff_hz */
        50000U, /* max_dt_us */
        true    /* derivative_on_measurement */
    };

    cfg.axis_cfg[0] = rp;
    cfg.axis_cfg[1] = rp;
    cfg.axis_cfg[2] = yaw;
    cfg.max_rate_rps[0] = 4.0f;
    cfg.max_rate_rps[1] = 4.0f;
    cfg.max_rate_rps[2] = 2.5f;
    cfg.imu_timeout_ms = VP_IMU_TIMEOUT_MS;
    return cfg;
}

vp_status_t vp_rate_ctl_init(vp_rate_ctl_t *ctl, const vp_rate_ctl_config_t *cfg) {
    if (ctl == NULL || cfg == NULL || cfg->imu_timeout_ms == 0U) {
        return VP_ERR_INVALID_ARG;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(cfg->max_rate_rps[i]) || cfg->max_rate_rps[i] <= 0.0f) {
            return VP_ERR_INVALID_ARG;
        }
        if (cfg->axis_cfg[i].output_min < -1.0f || cfg->axis_cfg[i].output_max > 1.0f) {
            return VP_ERR_INVALID_ARG;
        }
    }

    memset(ctl, 0, sizeof(*ctl));
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_status_t st = vp_pid_init(&ctl->axis_pid[i], &cfg->axis_cfg[i]);
        if (st != VP_OK) {
            return st;
        }
    }

    ctl->config = *cfg;
    ctl->last_error = VP_OK;
    ctl->initialized = true;
    return VP_OK;
}

void vp_rate_ctl_reset(vp_rate_ctl_t *ctl) {
    if (ctl == NULL || !ctl->initialized) {
        return;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_pid_reset(&ctl->axis_pid[i]);
        ctl->last_cmd[i] = 0.0f;
    }
    ctl->saturated = false;
}

vp_status_t vp_rate_ctl_step(
    vp_rate_ctl_t *ctl,
    uint32_t now_us,
    const float desired_rate_rps[3],
    const vp_imu_sample_t *imu,
    float out_norm_cmd[3]
) {
    if (out_norm_cmd != NULL) {
        out_norm_cmd[0] = 0.0f;
        out_norm_cmd[1] = 0.0f;
        out_norm_cmd[2] = 0.0f;
    }
    if (ctl == NULL || !ctl->initialized) {
        return (ctl == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (desired_rate_rps == NULL || imu == NULL || out_norm_cmd == NULL) {
        return rate_ctl_fail(ctl, VP_ERR_INVALID_ARG, out_norm_cmd);
    }
    if (!imu->valid) {
        return rate_ctl_fail(ctl, VP_ERR_STATE, out_norm_cmd);
    }
    if (!vp_safety_timestamp_fresh(now_us, imu->timestamp_us, ctl->config.imu_timeout_ms)) {
        return rate_ctl_fail(ctl, VP_ERR_TIMEOUT, out_norm_cmd);
    }
    if (!vp_driver_vec3_finite(desired_rate_rps) ||
        !vp_driver_vec3_finite(imu->accel_mps2) ||
        !vp_driver_vec3_finite(imu->gyro_rps)) {
        return rate_ctl_fail(ctl, VP_ERR_NAN, out_norm_cmd);
    }

    float cmd[3] = { 0.0f, 0.0f, 0.0f };
    bool any_sat = false;
    for (uint32_t i = 0U; i < 3U; ++i) {
        float target = clamp_sym_f32(desired_rate_rps[i], ctl->config.max_rate_rps[i]);
        vp_status_t st = vp_pid_update_ts(
            &ctl->axis_pid[i],
            imu->timestamp_us,
            target,
            imu->gyro_rps[i],
            &cmd[i]
        );
        if (st != VP_OK) {
            return rate_ctl_fail(ctl, st, out_norm_cmd);
        }
        any_sat = any_sat || ctl->axis_pid[i].last_saturated;
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        ctl->last_cmd[i] = cmd[i];
        out_norm_cmd[i] = cmd[i];
    }
    ctl->saturated = any_sat;
    ctl->last_error = VP_OK;
    return VP_OK;
}
