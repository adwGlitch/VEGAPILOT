#include "vp_gnss_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

static vp_status_t gnss_sim_init(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg) {
    vp_gnss_sim_ctx_t *ctx = (vp_gnss_sim_ctx_t *)drv->backend_ctx;
    if (ctx == NULL || ctx->fail_init) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INIT_FAIL);
    }
    drv->config = *cfg;
    drv->meta.initialized = true;
    drv->meta.state = VP_DRV_STATE_READY;
    drv->meta.last_error = VP_DRV_ERR_NONE;
    return VP_OK;
}

static vp_status_t gnss_sim_configure(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg) {
    if (cfg->baud_rate == 0U || cfg->update_rate_hz == 0U) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    drv->config = *cfg;
    return VP_OK;
}

static vp_status_t gnss_sim_read(vp_gnss_driver_t *drv, uint32_t now_us, vp_gnss_nav_sample_t *out) {
    vp_gnss_sim_ctx_t *ctx = (vp_gnss_sim_ctx_t *)drv->backend_ctx;
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_DISCONNECTED);
    }
    if (ctx->inject_err != VP_DRV_ERR_NONE) {
        return vp_driver_record_error(&drv->meta, ctx->inject_err);
    }

    vp_gnss_nav_sample_t raw = ctx->next_sample;
    if (!raw.base.valid) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_COMM);
    }
    if (!vp_safety_timestamp_fresh(now_us, raw.base.timestamp_us, drv->meta.timeout_ms)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_TIMEOUT);
    }
    if (!isfinite(raw.base.lat_deg) || !isfinite(raw.base.lon_deg) ||
        !isfinite(raw.base.alt_m) || !isfinite(raw.base.hdop) ||
        (raw.vel_valid && !vp_driver_vec3_finite(raw.vel_ned_mps))) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NAN_INF);
    }
    if (raw.base.lat_deg < -90.0 || raw.base.lat_deg > 90.0 ||
        raw.base.lon_deg < -180.0 || raw.base.lon_deg > 180.0 ||
        raw.base.hdop <= 0.0f) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
    }

    /* Loss-of-fix check: valid serial packet with < 3D fix or degraded sats/HDOP reports fault */
    if (raw.base.fix_type < 3U || raw.base.satellites < VP_GNSS_MIN_SATS ||
        raw.base.hdop > VP_GNSS_MAX_HDOP) {
        *out = raw;
        out->base.valid = false;
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
    }

    *out = raw;
    out->base.valid = true;
    vp_driver_record_success(&drv->meta, raw.base.timestamp_us);
    return VP_OK;
}

static const vp_gnss_ops_t g_gnss_sim_ops = {
    gnss_sim_init,
    gnss_sim_configure,
    gnss_sim_read
};

void vp_gnss_sim_bind(vp_gnss_driver_t *drv, vp_gnss_sim_ctx_t *sim_ctx) {
    if (drv == NULL) {
        return;
    }
    memset(drv, 0, sizeof(*drv));
    vp_driver_meta_init(&drv->meta, "gnss_sim", VP_BUS_SIM, VP_GNSS_TIMEOUT_MS, 3U);
    drv->ops = &g_gnss_sim_ops;
    drv->backend_ctx = sim_ctx;
}

vp_status_t vp_gnss_init(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (cfg->baud_rate == 0U || cfg->update_rate_hz == 0U) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    return drv->ops->init(drv, cfg);
}

vp_status_t vp_gnss_configure(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->configure == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->configure(drv, cfg);
}

vp_status_t vp_gnss_read(vp_gnss_driver_t *drv, uint32_t now_us, vp_gnss_nav_sample_t *out) {
    if (drv == NULL || out == NULL || drv->ops == NULL || drv->ops->read == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->read(drv, now_us, out);
}

bool vp_gnss_is_healthy(const vp_gnss_driver_t *drv, uint32_t now_us) {
    return (drv != NULL) && vp_driver_is_healthy(&drv->meta, now_us);
}
