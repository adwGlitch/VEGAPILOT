#include "vp_baro_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

#define VP_BARO_MIN_PA 30000.0f
#define VP_BARO_MAX_PA 120000.0f
#define VP_BARO_TIMEOUT_MS 200U

static float pressure_to_alt_m(float pressure_pa, float sea_level_pa) {
    return 44330.0f * (1.0f - powf(pressure_pa / sea_level_pa, 0.19029495f));
}

static vp_status_t baro_sim_init(vp_baro_driver_t *drv, const vp_baro_config_t *cfg) {
    vp_baro_sim_ctx_t *ctx = (vp_baro_sim_ctx_t *)drv->backend_ctx;
    if (ctx == NULL || ctx->fail_init) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INIT_FAIL);
    }
    drv->config = *cfg;
    drv->meta.initialized = true;
    drv->meta.state = VP_DRV_STATE_READY;
    drv->meta.last_error = VP_DRV_ERR_NONE;
    return VP_OK;
}

static vp_status_t baro_sim_configure(vp_baro_driver_t *drv, const vp_baro_config_t *cfg) {
    if (cfg->sample_rate_hz == 0U || !isfinite(cfg->sea_level_pa) ||
        cfg->sea_level_pa < VP_BARO_MIN_PA || cfg->sea_level_pa > VP_BARO_MAX_PA ||
        !isfinite(cfg->pressure_offset_pa)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    drv->config = *cfg;
    return VP_OK;
}

static vp_status_t baro_sim_read(vp_baro_driver_t *drv, uint32_t now_us, vp_baro_sample_t *out) {
    vp_baro_sim_ctx_t *ctx = (vp_baro_sim_ctx_t *)drv->backend_ctx;
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_DISCONNECTED);
    }
    if (ctx->inject_err != VP_DRV_ERR_NONE) {
        return vp_driver_record_error(&drv->meta, ctx->inject_err);
    }

    vp_baro_sample_t raw = ctx->next_sample;
    if (!raw.valid) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_COMM);
    }
    if (!vp_safety_timestamp_fresh(now_us, raw.timestamp_us, drv->meta.timeout_ms)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_TIMEOUT);
    }
    if (!isfinite(raw.pressure_pa) || !isfinite(raw.temperature_c)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NAN_INF);
    }

    float corrected_pa = raw.pressure_pa + drv->config.pressure_offset_pa;
    if (corrected_pa < VP_BARO_MIN_PA || corrected_pa > VP_BARO_MAX_PA ||
        raw.temperature_c < -55.0f || raw.temperature_c > 100.0f) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
    }

    out->timestamp_us = raw.timestamp_us;
    out->pressure_pa = corrected_pa;
    out->temperature_c = raw.temperature_c;
    out->altitude_m = pressure_to_alt_m(corrected_pa, drv->config.sea_level_pa);
    out->valid = true;
    vp_driver_record_success(&drv->meta, raw.timestamp_us);
    return VP_OK;
}

static const vp_baro_ops_t g_baro_sim_ops = {
    baro_sim_init,
    baro_sim_configure,
    baro_sim_read
};

void vp_baro_sim_bind(vp_baro_driver_t *drv, vp_baro_sim_ctx_t *sim_ctx) {
    if (drv == NULL) {
        return;
    }
    memset(drv, 0, sizeof(*drv));
    vp_driver_meta_init(&drv->meta, "baro_sim", VP_BUS_SIM, VP_BARO_TIMEOUT_MS, 3U);
    drv->ops = &g_baro_sim_ops;
    drv->backend_ctx = sim_ctx;
}

vp_status_t vp_baro_init(vp_baro_driver_t *drv, const vp_baro_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->sample_rate_hz == 0U || !isfinite(cfg->sea_level_pa) ||
        cfg->sea_level_pa < VP_BARO_MIN_PA || cfg->sea_level_pa > VP_BARO_MAX_PA) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    return drv->ops->init(drv, cfg);
}

vp_status_t vp_baro_configure(vp_baro_driver_t *drv, const vp_baro_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->configure == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->configure(drv, cfg);
}

vp_status_t vp_baro_read(vp_baro_driver_t *drv, uint32_t now_us, vp_baro_sample_t *out) {
    if (drv == NULL || out == NULL || drv->ops == NULL || drv->ops->read == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->read(drv, now_us, out);
}

bool vp_baro_is_healthy(const vp_baro_driver_t *drv, uint32_t now_us) {
    return (drv != NULL) && vp_driver_is_healthy(&drv->meta, now_us);
}
