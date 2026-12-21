#include "vp_imu_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

static vp_status_t imu_sim_init(vp_imu_driver_t *drv, const vp_imu_config_t *cfg) {
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)drv->backend_ctx;
    if (ctx == NULL || ctx->fail_init) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INIT_FAIL);
    }
    drv->config = *cfg;
    drv->meta.initialized = true;
    drv->meta.state = VP_DRV_STATE_READY;
    drv->meta.last_error = VP_DRV_ERR_NONE;
    return VP_OK;
}

static vp_status_t imu_sim_configure(vp_imu_driver_t *drv, const vp_imu_config_t *cfg) {
    if (cfg->sample_rate_hz == 0U || cfg->accel_range_mps2 <= 0.0f || cfg->gyro_range_rps <= 0.0f) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    drv->config = *cfg;
    return VP_OK;
}

static vp_status_t imu_sim_read(vp_imu_driver_t *drv, uint32_t now_us, vp_imu_sample_t *out) {
    vp_imu_sim_ctx_t *ctx = (vp_imu_sim_ctx_t *)drv->backend_ctx;
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_DISCONNECTED);
    }
    if (ctx->inject_err != VP_DRV_ERR_NONE) {
        return vp_driver_record_error(&drv->meta, ctx->inject_err);
    }

    vp_imu_sample_t raw = ctx->next_sample;
    if (!raw.valid) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_COMM);
    }
    if (!vp_safety_timestamp_fresh(now_us, raw.timestamp_us, drv->meta.timeout_ms)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_TIMEOUT);
    }
    if (!vp_driver_vec3_finite(raw.accel_mps2) || !vp_driver_vec3_finite(raw.gyro_rps)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NAN_INF);
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        float acc = raw.accel_mps2[i];
        float gyr = raw.gyro_rps[i];
        if (drv->calib.valid) {
            acc = (acc - drv->calib.accel_bias_mps2[i]) * drv->calib.accel_scale[i];
            gyr = gyr - drv->calib.gyro_bias_rps[i];
        }
        if (fabsf(acc) > drv->config.accel_range_mps2 || fabsf(gyr) > drv->config.gyro_range_rps) {
            memset(out, 0, sizeof(*out));
            return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
        }
        out->accel_mps2[i] = acc;
        out->gyro_rps[i] = gyr;
    }

    out->timestamp_us = raw.timestamp_us;
    out->valid = true;
    vp_driver_record_success(&drv->meta, raw.timestamp_us);
    return VP_OK;
}

static const vp_imu_ops_t g_imu_sim_ops = {
    imu_sim_init,
    imu_sim_configure,
    imu_sim_read
};

void vp_imu_sim_bind(vp_imu_driver_t *drv, vp_imu_sim_ctx_t *sim_ctx) {
    if (drv == NULL) {
        return;
    }
    memset(drv, 0, sizeof(*drv));
    vp_driver_meta_init(&drv->meta, "imu_sim", VP_BUS_SIM, VP_IMU_TIMEOUT_MS, 3U);
    drv->ops = &g_imu_sim_ops;
    drv->backend_ctx = sim_ctx;
}

vp_status_t vp_imu_init(vp_imu_driver_t *drv, const vp_imu_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->sample_rate_hz == 0U || cfg->accel_range_mps2 <= 0.0f || cfg->gyro_range_rps <= 0.0f) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    return drv->ops->init(drv, cfg);
}

vp_status_t vp_imu_configure(vp_imu_driver_t *drv, const vp_imu_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->configure == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->configure(drv, cfg);
}

vp_status_t vp_imu_set_calibration(vp_imu_driver_t *drv, const vp_imu_calib_t *calib) {
    if (drv == NULL || calib == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!calib->valid || !vp_driver_vec3_finite(calib->accel_bias_mps2) ||
        !vp_driver_vec3_finite(calib->accel_scale) || !vp_driver_vec3_finite(calib->gyro_bias_rps)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_CALIB);
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (calib->accel_scale[i] <= 0.0f) {
            return vp_driver_record_error(&drv->meta, VP_DRV_ERR_CALIB);
        }
    }
    drv->calib = *calib;
    return VP_OK;
}

vp_status_t vp_imu_read(vp_imu_driver_t *drv, uint32_t now_us, vp_imu_sample_t *out) {
    if (drv == NULL || out == NULL || drv->ops == NULL || drv->ops->read == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->read(drv, now_us, out);
}

bool vp_imu_is_healthy(const vp_imu_driver_t *drv, uint32_t now_us) {
    return (drv != NULL) && vp_driver_is_healthy(&drv->meta, now_us);
}
