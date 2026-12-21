#include "vp_sensor_driver.h"
#include "vp_arming.h"
#include <math.h>
#include <string.h>

void vp_driver_meta_init(
    vp_driver_meta_t *meta,
    const char *name,
    vp_bus_type_t bus,
    uint32_t timeout_ms,
    uint32_t max_consecutive_errors
) {
    if (meta == NULL) {
        return;
    }
    memset(meta, 0, sizeof(*meta));
    meta->name = name;
    meta->bus = bus;
    meta->timeout_ms = timeout_ms;
    meta->max_consecutive_errors = (max_consecutive_errors == 0U) ? 3U : max_consecutive_errors;
    meta->state = VP_DRV_STATE_UNINIT;
    meta->last_error = VP_DRV_ERR_NONE;
}

vp_status_t vp_driver_record_error(vp_driver_meta_t *meta, vp_driver_err_t err) {
    if (meta == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    meta->last_error = err;
    meta->error_count++;
    meta->consecutive_errors++;
    if (err == VP_DRV_ERR_DISCONNECTED || meta->consecutive_errors >= meta->max_consecutive_errors) {
        meta->state = VP_DRV_STATE_DISCONNECTED;
    } else if (meta->initialized) {
        meta->state = VP_DRV_STATE_FAULT;
    }

    if (err == VP_DRV_ERR_NAN_INF) {
        return VP_ERR_NAN;
    }
    if (err == VP_DRV_ERR_TIMEOUT) {
        return VP_ERR_TIMEOUT;
    }
    if (err == VP_DRV_ERR_INVALID_ARG || err == VP_DRV_ERR_CALIB || err == VP_DRV_ERR_RANGE) {
        return VP_ERR_INVALID_ARG;
    }
    return VP_ERR_STATE;
}

void vp_driver_record_success(vp_driver_meta_t *meta, uint32_t timestamp_us) {
    if (meta == NULL) {
        return;
    }
    meta->initialized = true;
    meta->state = VP_DRV_STATE_READY;
    meta->last_error = VP_DRV_ERR_NONE;
    meta->consecutive_errors = 0U;
    meta->last_sample_us = timestamp_us;
    meta->sample_count++;
    meta->has_sample = true;
}

bool vp_driver_is_healthy(const vp_driver_meta_t *meta, uint32_t now_us) {
    if (meta == NULL || !meta->initialized || !meta->has_sample) {
        return false;
    }
    if (meta->state != VP_DRV_STATE_READY || meta->last_error != VP_DRV_ERR_NONE) {
        return false;
    }
    return vp_safety_timestamp_fresh(now_us, meta->last_sample_us, meta->timeout_ms);
}

bool vp_driver_vec3_finite(const float v[3]) {
    if (v == NULL) {
        return false;
    }
    return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}
