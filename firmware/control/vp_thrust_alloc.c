#include "vp_thrust_alloc.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

vp_thrust_config_t vp_thrust_default_config(void) {
    vp_thrust_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.min_thrust_norm = 0.08f;
    cfg.max_thrust_norm = 0.90f;
    cfg.hover_thrust_norm = 0.50f;
    return cfg;
}

bool vp_thrust_config_valid(const vp_thrust_config_t *cfg) {
    if (cfg == NULL) {
        return false;
    }
    if (!isfinite(cfg->min_thrust_norm) || !isfinite(cfg->max_thrust_norm) ||
        !isfinite(cfg->hover_thrust_norm)) {
        return false;
    }
    if (cfg->min_thrust_norm < 0.0f || cfg->max_thrust_norm > 1.0f ||
        cfg->max_thrust_norm <= cfg->min_thrust_norm) {
        return false;
    }
    if (cfg->hover_thrust_norm < cfg->min_thrust_norm ||
        cfg->hover_thrust_norm > cfg->max_thrust_norm) {
        return false;
    }
    return true;
}

void vp_thrust_cmd_disarmed(vp_thrust_cmd_t *out) {
    if (out == NULL) {
        return;
    }
    out->norm = 0.0f;
    out->saturated = false;
    out->valid = false;
    out->authorized = false;
}

vp_status_t vp_thrust_allocate(
    const vp_thrust_config_t *cfg,
    const vp_safety_ctx_t *safety,
    float requested_norm,
    vp_thrust_cmd_t *out
) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    vp_thrust_cmd_disarmed(out);

    if (!vp_thrust_config_valid(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    if (safety == NULL || !vp_safety_motors_allowed(safety)) {
        return VP_ERR_SAFETY_LOCK;
    }
    if (!isfinite(requested_norm)) {
        return VP_ERR_NAN;
    }

    float val = requested_norm;
    bool sat = false;
    if (val < cfg->min_thrust_norm) {
        val = cfg->min_thrust_norm;
        sat = true;
    } else if (val > cfg->max_thrust_norm) {
        val = cfg->max_thrust_norm;
        sat = true;
    }

    out->norm = val;
    out->saturated = sat;
    out->valid = true;
    out->authorized = true;
    return VP_OK;
}
