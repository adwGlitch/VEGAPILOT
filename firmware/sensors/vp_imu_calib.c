#include "vp_imu_calib.h"
#include "vp_arming.h"
#include "vp_sensor_driver.h"
#include <math.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

static bool is_valid_gyro_cal_cfg(const vp_gyro_cal_config_t *cfg) {
    if (cfg == NULL || cfg->min_samples == 0U || cfg->sample_timeout_ms == 0U) {
        return false;
    }
    if (!isfinite(cfg->max_abs_gyro_rps) || !isfinite(cfg->max_gyro_spread_rps) ||
        !isfinite(cfg->max_accel_dev_mps2)) {
        return false;
    }
    if (cfg->max_abs_gyro_rps <= 0.0f || cfg->max_gyro_spread_rps <= 0.0f ||
        cfg->max_accel_dev_mps2 <= 0.0f) {
        return false;
    }
    return true;
}

vp_status_t vp_gyro_cal_init(vp_gyro_cal_t *cal, const vp_gyro_cal_config_t *cfg) {
    if (cal == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(cal, 0, sizeof(*cal));
    if (!is_valid_gyro_cal_cfg(cfg)) {
        cal->state = VP_GYRO_CAL_FAILED_INVALID;
        return VP_ERR_INVALID_ARG;
    }
    cal->config = *cfg;
    cal->state = VP_GYRO_CAL_COLLECTING;
    cal->initialized = true;
    return VP_OK;
}

void vp_gyro_cal_reset(vp_gyro_cal_t *cal) {
    if (cal == NULL || !cal->initialized) {
        return;
    }
    vp_gyro_cal_config_t saved = cal->config;
    memset(cal, 0, sizeof(*cal));
    cal->config = saved;
    cal->state = VP_GYRO_CAL_COLLECTING;
    cal->initialized = true;
}

vp_status_t vp_gyro_cal_add_sample(vp_gyro_cal_t *cal, uint32_t now_us, const vp_imu_sample_t *sample) {
    if (cal == NULL || sample == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!cal->initialized) {
        return VP_ERR_STATE;
    }
    if (cal->state == VP_GYRO_CAL_FAILED_MOTION || cal->state == VP_GYRO_CAL_FAILED_INVALID) {
        return VP_ERR_STATE;
    }

    if (!sample->valid) {
        cal->state = VP_GYRO_CAL_FAILED_INVALID;
        return VP_ERR_INVALID_ARG;
    }
    if (!vp_safety_timestamp_fresh(now_us, sample->timestamp_us, cal->config.sample_timeout_ms)) {
        cal->state = VP_GYRO_CAL_FAILED_INVALID;
        return VP_ERR_TIMEOUT;
    }
    if (cal->has_last_ts) {
        uint32_t dt_us = sample->timestamp_us - cal->last_sample_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE) {
            cal->state = VP_GYRO_CAL_FAILED_INVALID;
            return VP_ERR_INVALID_ARG;
        }
    }
    if (!vp_driver_vec3_finite(sample->accel_mps2) || !vp_driver_vec3_finite(sample->gyro_rps)) {
        cal->state = VP_GYRO_CAL_FAILED_INVALID;
        return VP_ERR_NAN;
    }

    /* Stationary check 1: acceleration norm near 1g */
    double ax = (double)sample->accel_mps2[0];
    double ay = (double)sample->accel_mps2[1];
    double az = (double)sample->accel_mps2[2];
    double acc_norm = sqrt(ax * ax + ay * ay + az * az);
    if (fabs(acc_norm - (double)VP_GRAVITY_MPS2) > (double)cal->config.max_accel_dev_mps2) {
        cal->state = VP_GYRO_CAL_FAILED_MOTION;
        return VP_ERR_SAFETY_LOCK;
    }

    /* Stationary check 2: gyro absolute rate and spread vs running mean */
    for (uint32_t i = 0U; i < 3U; ++i) {
        double g = (double)sample->gyro_rps[i];
        if (fabs(g) > (double)cal->config.max_abs_gyro_rps) {
            cal->state = VP_GYRO_CAL_FAILED_MOTION;
            return VP_ERR_SAFETY_LOCK;
        }
        if (cal->sample_count > 0U) {
            double mean = cal->gyro_sum[i] / (double)cal->sample_count;
            if (fabs(g - mean) > (double)cal->config.max_gyro_spread_rps) {
                cal->state = VP_GYRO_CAL_FAILED_MOTION;
                return VP_ERR_SAFETY_LOCK;
            }
        }
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        double g = (double)sample->gyro_rps[i];
        cal->gyro_sum[i] += g;
        cal->gyro_sq_sum[i] += g * g;
    }
    cal->accel_norm_sum += acc_norm;
    cal->sample_count++;
    cal->last_sample_us = sample->timestamp_us;
    cal->has_last_ts = true;
    return VP_OK;
}

vp_status_t vp_gyro_cal_finalize(vp_gyro_cal_t *cal, float out_bias_rps[3]) {
    if (cal == NULL || out_bias_rps == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!cal->initialized || cal->state != VP_GYRO_CAL_COLLECTING) {
        return VP_ERR_STATE;
    }
    if (cal->sample_count < cal->config.min_samples) {
        return VP_ERR_STATE;
    }

    double n = (double)cal->sample_count;
    double max_var = (double)cal->config.max_gyro_spread_rps * (double)cal->config.max_gyro_spread_rps;
    for (uint32_t i = 0U; i < 3U; ++i) {
        double mean = cal->gyro_sum[i] / n;
        double var = (cal->gyro_sq_sum[i] / n) - (mean * mean);
        if (!isfinite(mean) || !isfinite(var) || var > max_var) {
            cal->state = VP_GYRO_CAL_FAILED_MOTION;
            return VP_ERR_SAFETY_LOCK;
        }
        cal->bias_rps[i] = (float)mean;
        out_bias_rps[i] = cal->bias_rps[i];
    }

    cal->bias_valid = true;
    cal->state = VP_GYRO_CAL_COMPLETE;
    return VP_OK;
}

vp_status_t vp_accel_validator_init(
    vp_accel_validator_t *val,
    const float bias_mps2[3],
    const float scale[3],
    float min_norm_mps2,
    float max_norm_mps2,
    float max_axis_mps2
) {
    if (val == NULL || bias_mps2 == NULL || scale == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(val, 0, sizeof(*val));
    if (!vp_driver_vec3_finite(bias_mps2) || !vp_driver_vec3_finite(scale)) {
        return VP_ERR_NAN;
    }
    if (!isfinite(min_norm_mps2) || !isfinite(max_norm_mps2) || !isfinite(max_axis_mps2) ||
        min_norm_mps2 <= 0.0f || max_norm_mps2 <= min_norm_mps2 || max_axis_mps2 <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (scale[i] <= 0.0f) {
            return VP_ERR_INVALID_ARG;
        }
        val->bias_mps2[i] = bias_mps2[i];
        val->scale[i] = scale[i];
    }
    val->min_norm_mps2 = min_norm_mps2;
    val->max_norm_mps2 = max_norm_mps2;
    val->max_axis_mps2 = max_axis_mps2;
    val->initialized = true;
    return VP_OK;
}

vp_status_t vp_accel_validate_and_calibrate(
    const vp_accel_validator_t *val,
    const float raw_accel_mps2[3],
    float out_accel_mps2[3]
) {
    if (val == NULL || raw_accel_mps2 == NULL || out_accel_mps2 == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!val->initialized) {
        return VP_ERR_STATE;
    }
    if (!vp_driver_vec3_finite(raw_accel_mps2)) {
        return VP_ERR_NAN;
    }

    float cal[3];
    float norm_sq = 0.0f;
    for (uint32_t i = 0U; i < 3U; ++i) {
        float a = (raw_accel_mps2[i] - val->bias_mps2[i]) * val->scale[i];
        if (!isfinite(a) || fabsf(a) > val->max_axis_mps2) {
            return VP_ERR_INVALID_ARG;
        }
        cal[i] = a;
        norm_sq += a * a;
    }

    float norm = sqrtf(norm_sq);
    if (!isfinite(norm) || norm < val->min_norm_mps2 || norm > val->max_norm_mps2) {
        return VP_ERR_INVALID_ARG;
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        out_accel_mps2[i] = cal[i];
    }
    return VP_OK;
}
