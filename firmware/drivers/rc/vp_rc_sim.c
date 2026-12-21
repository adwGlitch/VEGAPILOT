#include "vp_rc_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

static vp_status_t rc_sim_init(vp_rc_driver_t *drv, const vp_rc_config_t *cfg) {
    vp_rc_sim_ctx_t *ctx = (vp_rc_sim_ctx_t *)drv->backend_ctx;
    if (ctx == NULL || ctx->fail_init) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INIT_FAIL);
    }
    drv->config = *cfg;
    drv->meta.initialized = true;
    drv->meta.state = VP_DRV_STATE_READY;
    drv->meta.last_error = VP_DRV_ERR_NONE;
    return VP_OK;
}

static vp_status_t rc_sim_configure(vp_rc_driver_t *drv, const vp_rc_config_t *cfg) {
    if (cfg->protocol > VP_RC_PROTO_MAVLINK) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_INVALID_ARG);
    }
    drv->config = *cfg;
    return VP_OK;
}

static vp_status_t rc_sim_read(vp_rc_driver_t *drv, uint32_t now_us, vp_rc_frame_t *out) {
    vp_rc_sim_ctx_t *ctx = (vp_rc_sim_ctx_t *)drv->backend_ctx;
    memset(out, 0, sizeof(*out));
    if (ctx == NULL) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_DISCONNECTED);
    }
    if (ctx->inject_err != VP_DRV_ERR_NONE) {
        return vp_driver_record_error(&drv->meta, ctx->inject_err);
    }

    vp_rc_frame_t raw = ctx->next_frame;
    if (!raw.base.link_ok || raw.failsafe_active) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_COMM);
    }
    if (!vp_safety_timestamp_fresh(now_us, raw.base.timestamp_us, drv->meta.timeout_ms)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_TIMEOUT);
    }
    if (!isfinite(raw.base.roll) || !isfinite(raw.base.pitch) ||
        !isfinite(raw.base.yaw) || !isfinite(raw.base.throttle)) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NAN_INF);
    }
    if (raw.base.roll < -1.0f || raw.base.roll > 1.0f ||
        raw.base.pitch < -1.0f || raw.base.pitch > 1.0f ||
        raw.base.yaw < -1.0f || raw.base.yaw > 1.0f ||
        raw.base.throttle < 0.0f || raw.base.throttle > 1.0f) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_RANGE);
    }

    *out = raw;
    out->base.link_ok = true;
    vp_driver_record_success(&drv->meta, raw.base.timestamp_us);
    return VP_OK;
}

static const vp_rc_ops_t g_rc_sim_ops = {
    rc_sim_init,
    rc_sim_configure,
    rc_sim_read
};

void vp_rc_sim_bind(vp_rc_driver_t *drv, vp_rc_sim_ctx_t *sim_ctx) {
    if (drv == NULL) {
        return;
    }
    memset(drv, 0, sizeof(*drv));
    vp_driver_meta_init(&drv->meta, "rc_sim", VP_BUS_SIM, VP_RC_TIMEOUT_MS, 3U);
    drv->ops = &g_rc_sim_ops;
    drv->backend_ctx = sim_ctx;
}

vp_status_t vp_rc_init(vp_rc_driver_t *drv, const vp_rc_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->init == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    return drv->ops->init(drv, cfg);
}

vp_status_t vp_rc_configure(vp_rc_driver_t *drv, const vp_rc_config_t *cfg) {
    if (drv == NULL || cfg == NULL || drv->ops == NULL || drv->ops->configure == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->configure(drv, cfg);
}

vp_status_t vp_rc_read(vp_rc_driver_t *drv, uint32_t now_us, vp_rc_frame_t *out) {
    if (drv == NULL || out == NULL || drv->ops == NULL || drv->ops->read == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));
    if (!drv->meta.initialized) {
        return vp_driver_record_error(&drv->meta, VP_DRV_ERR_NOT_INIT);
    }
    return drv->ops->read(drv, now_us, out);
}

bool vp_rc_is_healthy(const vp_rc_driver_t *drv, uint32_t now_us) {
    return (drv != NULL) && vp_driver_is_healthy(&drv->meta, now_us);
}
