#include "vp_imu_proc.h"
#include <math.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

static vp_status_t proc_fail(vp_imu_proc_t *proc, vp_status_t err, vp_imu_sample_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (proc != NULL) {
        proc->state = VP_PROC_STATE_FAULT;
        proc->last_error = err;
        proc->rejected_count++;
    }
    return err;
}

vp_status_t vp_imu_proc_init(
    vp_imu_proc_t *proc,
    vp_imu_driver_t *imu_drv,
    const vp_imu_proc_config_t *cfg
) {
    if (proc == NULL || imu_drv == NULL || cfg == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(proc, 0, sizeof(*proc));

    if (!isfinite(cfg->nominal_rate_hz) || cfg->nominal_rate_hz <= 0.0f || cfg->max_dt_us == 0U) {
        return VP_ERR_INVALID_ARG;
    }

    vp_status_t st = vp_accel_validator_init(
        &proc->accel_val,
        cfg->accel_bias_mps2,
        cfg->accel_scale,
        cfg->accel_min_norm_mps2,
        cfg->accel_max_norm_mps2,
        cfg->accel_max_axis_mps2
    );
    if (st != VP_OK) {
        return st;
    }

    st = vp_lpf3_init_cutoff(&proc->accel_lpf, cfg->accel_lpf_cutoff_hz, cfg->nominal_rate_hz);
    if (st != VP_OK) {
        return st;
    }

    st = vp_lpf3_init_cutoff(&proc->gyro_lpf, cfg->gyro_lpf_cutoff_hz, cfg->nominal_rate_hz);
    if (st != VP_OK) {
        return st;
    }

    proc->imu_drv = imu_drv;
    proc->config = *cfg;
    proc->state = VP_PROC_STATE_READY;
    proc->last_error = VP_OK;
    proc->initialized = true;
    return VP_OK;
}

vp_status_t vp_imu_proc_set_gyro_bias(vp_imu_proc_t *proc, const float bias_rps[3]) {
    if (proc == NULL || bias_rps == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!proc->initialized) {
        return VP_ERR_STATE;
    }
    if (!vp_driver_vec3_finite(bias_rps)) {
        return VP_ERR_NAN;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        proc->gyro_bias_rps[i] = bias_rps[i];
    }
    proc->gyro_bias_valid = true;
    return VP_OK;
}

void vp_imu_proc_reset(vp_imu_proc_t *proc) {
    if (proc == NULL || !proc->initialized) {
        return;
    }
    vp_lpf3_reset(&proc->accel_lpf);
    vp_lpf3_reset(&proc->gyro_lpf);
    proc->has_prev_sample = false;
    proc->last_sample_us = 0U;
    proc->state = VP_PROC_STATE_READY;
    proc->last_error = VP_OK;
}

vp_status_t vp_imu_proc_step(vp_imu_proc_t *proc, uint32_t now_us, vp_imu_sample_t *out) {
    if (proc == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!proc->initialized || proc->imu_drv == NULL) {
        return VP_ERR_STATE;
    }

    vp_imu_sample_t raw;
    vp_status_t st = vp_imu_read(proc->imu_drv, now_us, &raw);
    if (st != VP_OK || !raw.valid) {
        return proc_fail(proc, (st != VP_OK) ? st : VP_ERR_STATE, out);
    }

    float dt_s = 1.0f / proc->config.nominal_rate_hz;
    if (proc->has_prev_sample) {
        uint32_t dt_us = raw.timestamp_us - proc->last_sample_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE || dt_us > proc->config.max_dt_us) {
            return proc_fail(proc, VP_ERR_TIMEOUT, out);
        }
        dt_s = (float)dt_us * 1e-6f;
    }

    float acc_cal[3];
    st = vp_accel_validate_and_calibrate(&proc->accel_val, raw.accel_mps2, acc_cal);
    if (st != VP_OK) {
        return proc_fail(proc, st, out);
    }

    float gyro_cal[3];
    for (uint32_t i = 0U; i < 3U; ++i) {
        float g = raw.gyro_rps[i] - (proc->gyro_bias_valid ? proc->gyro_bias_rps[i] : 0.0f);
        if (!isfinite(g)) {
            return proc_fail(proc, VP_ERR_NAN, out);
        }
        gyro_cal[i] = g;
    }

    float acc_filt[3];
    float gyro_filt[3];
    st = vp_lpf3_apply_dt(&proc->accel_lpf, acc_cal, dt_s, acc_filt);
    if (st != VP_OK) {
        return proc_fail(proc, st, out);
    }
    st = vp_lpf3_apply_dt(&proc->gyro_lpf, gyro_cal, dt_s, gyro_filt);
    if (st != VP_OK) {
        return proc_fail(proc, st, out);
    }

    out->timestamp_us = raw.timestamp_us;
    for (uint32_t i = 0U; i < 3U; ++i) {
        out->accel_mps2[i] = acc_filt[i];
        out->gyro_rps[i] = gyro_filt[i];
    }
    out->valid = true;

    proc->last_sample_us = raw.timestamp_us;
    proc->has_prev_sample = true;
    proc->processed_count++;
    proc->state = VP_PROC_STATE_READY;
    proc->last_error = VP_OK;
    return VP_OK;
}
