#include "vp_mag_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

#define VP_MAG_TIMEOUT_MS 200U

static vp_status_t mag_sim_init(vp_mag_driver_t *drv, const vp_mag_config_t *cfg) {
    vp_mag_sim_ctx_t *ctx = (vp_mag_sim_ctx_t *)drv->backend_ctx;
    if (ctx == NULL || ctx->fail_init) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INIT_FAIL);
    }
    drv->config = *cfg;
    drv->meta.initialized = true;
    drv->meta.state = VP_DRV_STATE_READY;
    drv->meta.last_error = VP_DRV_ERR_NONE;
    return VP_OK;
}

static vp_status_t mag_sim_configure(vp_mag_driver_t *drv, const vp_mag_config_t *cfg) {
    if (cfg->sample_rate_hz == 0U || cfg->min_field_ut <= 0.0f || cfg->max_field_ut <= cfg->min_field_ut) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    drv->config = *cfg;
    return VP_OK;
}

static vp_status_t mag_sim_read(vp_mag_driver_t *drv, uint32_t now_us, vp_mag_sample_t *out) {
    vp_mag_sim_ctx_t *ctx = (vp_mag_sim_ctx_t *)drv->backend_ctx;
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_DISCONNECTED);
    }
    if (ctx->inject_err != VP_DRV_ERR_NONE) {
        return vp_driver_record_error(&drv->meta, ctx->inject_err);
    }

    vp_mag_sample_t raw = ctx->next_sample;
    if (!raw.valid) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_COMM);
    }
    if (!vp_safety_timestamp_fresh(now_us, raw.timestamp_us, drv->meta.timeout_ms)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_TIMEOUT);
    }
    if (!vp_driver_vec3_finite(raw.field_ut)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NAN_INF);
    }

    float norm_sq = 0.0f;
    float cal[3];
    for (uint32_t i = 0U; i < 3U; ++i) {
        float v = raw.field_ut[i];
        if (drv->calib.valid) {
            v = (v - drv->calib.hard_iron_ut[i]) * drv->calib.soft_iron_scale[i];
        }
        cal[i] = v;
        norm_sq += v * v;
    }

    float norm = sqrtf(norm_sq);
    if (norm < drv->config.min_field_ut || norm > drv->config.max_field_ut) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        out->field_ut[i] = cal[i];
    }
    out->timestamp_us = raw.timestamp_us;
    out->valid = true;
    vp_driver_record_success(&drv->meta, raw.timestamp_us);
    return VP_OK;
}

static const vp_mag_ops_t g_mag_sim_ops = {
    mag_sim_init,
    mag_sim_configure,
    mag_sim_read
};

void vp_mag_sim_bind(vp_mag_driver_t *drv, vp_mag_sim_ctx_t *sim_ctx) {
    if (drv == NULL) {
        return;
    }
    memset(drv, 0, sizeof(*drv));
    vp_driver_meta_init(&drv->meta, "mag_sim", VP_BUS_SIM, VP_MAG_TIMEOUT_MS, 3U);
    drv->ops = &g_mag_sim_ops;
    drv->backend_ctx = sim_ctx;
}

vp_status_t vp_mag_init(vp_mag_driver_t *drv, const vp_mag_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->sample_rate_hz == 0U || cfg->min_field_ut <= 0.0f || cfg->max_field_ut <= cfg->min_field_ut) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    return drv->ops->init(drv, cfg);
}

vp_status_t vp_mag_configure(vp_mag_driver_t *drv, const vp_mag_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->configure == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->configure(drv, cfg);
}

vp_status_t vp_mag_set_calibration(vp_mag_driver_t *drv, const vp_mag_calib_t *calib) {
    if (drv == NULL || calib == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!calib->valid || !vp_driver_vec3_finite(calib->hard_iron_ut) ||
        !vp_driver_vec3_finite(calib->soft_iron_scale)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_CALIB);
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (calib->soft_iron_scale[i] <= 0.0f) {
            return vp_driver_record_error(&drv->meta, VP_DRV_ERR_CALIB);
        }
    }
    drv->calib = *calib;
    return VP_OK;
}

vp_status_t vp_mag_read(vp_mag_driver_t *drv, uint32_t now_us, vp_mag_sample_t *out) {
    if (drv == NULL || out == NULL || drv->ops == NULL || drv->ops->read == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->read(drv, now_us, out);
}

bool vp_mag_is_healthy(const vp_mag_driver_t *drv, uint32_t now_us) {
    return (drv != NULL) && vp_driver_is_healthy(&drv->meta, now_us);
}
