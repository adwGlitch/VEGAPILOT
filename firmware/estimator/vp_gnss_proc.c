#include "vp_gnss_proc.h"
#include "vp_arming.h"
#include "vp_quat.h"
#include "vp_sensor_driver.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U
#define VP_WGS84_A_M      6378137.0
#define VP_WGS84_E2       6.69437999014e-3
#define VP_DEG_TO_RAD_D   (3.14159265358979323846 / 180.0)

static bool valid_gnss_cfg(const vp_gnss_proc_config_t *cfg) {
    if (cfg == NULL || cfg->min_origin_samples == 0U || cfg->timeout_ms == 0U ||
        cfg->min_fix_type < 3U || cfg->min_satellites == 0U) {
        return false;
    }
    if (!isfinite(cfg->max_hdop) || !isfinite(cfg->max_local_radius_m) ||
        !isfinite(cfg->max_speed_mps) || !isfinite(cfg->max_pos_jump_m)) {
        return false;
    }
    if (cfg->max_hdop <= 0.0f || cfg->max_local_radius_m <= 0.0f ||
        cfg->max_speed_mps <= 0.0f || cfg->max_pos_jump_m <= 0.0f) {
        return false;
    }
    return true;
}

static void compute_radii_of_curvature(double lat_deg, double *out_rn, double *out_rm_cos) {
    double lat_rad = lat_deg * VP_DEG_TO_RAD_D;
    double sin_lat = sin(lat_rad);
    double cos_lat = cos(lat_rad);
    double denom = 1.0 - (VP_WGS84_E2 * sin_lat * sin_lat);
    double sqrt_denom = sqrt(denom);
    *out_rn = (VP_WGS84_A_M * (1.0 - VP_WGS84_E2)) / (denom * sqrt_denom);
    *out_rm_cos = (VP_WGS84_A_M / sqrt_denom) * cos_lat;
}

static double wrap_lon_delta_deg(double dlon_deg) {
    while (dlon_deg > 180.0) {
        dlon_deg -= 360.0;
    }
    while (dlon_deg < -180.0) {
        dlon_deg += 360.0;
    }
    return dlon_deg;
}

static vp_status_t gnss_fail(
    vp_gnss_proc_t *proc,
    vp_status_t err,
    bool outage,
    bool discontinuity,
    vp_gnss_proc_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->outage = outage;
        out->discontinuity_detected = discontinuity;
    }
    if (proc != NULL) {
        proc->last_error = err;
        proc->rejected_count++;
        if (discontinuity) {
            proc->jump_rejected_count++;
        }
    }
    return err;
}

vp_gnss_proc_config_t vp_gnss_proc_default_config(void) {
    vp_gnss_proc_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.min_origin_samples = 1U;
    cfg.timeout_ms = VP_GNSS_TIMEOUT_MS;
    cfg.min_fix_type = 3U;
    cfg.min_satellites = (uint8_t)VP_GNSS_MIN_SATS;
    cfg.max_hdop = VP_GNSS_MAX_HDOP;
    cfg.max_local_radius_m = 10000.0f;
    cfg.max_speed_mps = 45.0f;
    cfg.max_pos_jump_m = 15.0f;
    return cfg;
}

vp_status_t vp_gnss_proc_init(vp_gnss_proc_t *proc, const vp_gnss_proc_config_t *cfg) {
    if (proc == NULL || !valid_gnss_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(proc, 0, sizeof(*proc));
    proc->config = *cfg;
    proc->last_error = VP_OK;
    proc->initialized = true;
    return VP_OK;
}

void vp_gnss_proc_reset(vp_gnss_proc_t *proc) {
    if (proc == NULL || !proc->initialized) {
        return;
    }
    vp_gnss_proc_config_t saved = proc->config;
    (void)vp_gnss_proc_init(proc, &saved);
}

vp_status_t vp_gnss_proc_set_origin(vp_gnss_proc_t *proc, double lat_deg, double lon_deg, double alt_m) {
    if (proc == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!proc->initialized) {
        return VP_ERR_STATE;
    }
    if (!isfinite(lat_deg) || !isfinite(lon_deg) || !isfinite(alt_m)) {
        return VP_ERR_NAN;
    }
    if (lat_deg < -89.5 || lat_deg > 89.5 || lon_deg < -180.0 || lon_deg > 180.0) {
        return VP_ERR_INVALID_ARG;
    }
    proc->origin_lat_deg = lat_deg;
    proc->origin_lon_deg = lon_deg;
    proc->origin_alt_m = alt_m;
    compute_radii_of_curvature(lat_deg, &proc->rn_m, &proc->rm_cos_lat_m);
    proc->origin_set = true;
    proc->has_last_pos = false;
    return VP_OK;
}

vp_status_t vp_gnss_geodetic_to_ned(
    const vp_gnss_proc_t *proc,
    double lat_deg,
    double lon_deg,
    double alt_m,
    float out_ned_m[3]
) {
    if (proc == NULL || out_ned_m == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!proc->initialized || !proc->origin_set) {
        return VP_ERR_STATE;
    }
    if (!isfinite(lat_deg) || !isfinite(lon_deg) || !isfinite(alt_m)) {
        return VP_ERR_NAN;
    }
    if (lat_deg < -90.0 || lat_deg > 90.0 || lon_deg < -180.0 || lon_deg > 180.0) {
        return VP_ERR_INVALID_ARG;
    }

    double dlat_rad = (lat_deg - proc->origin_lat_deg) * VP_DEG_TO_RAD_D;
    double dlon_rad = wrap_lon_delta_deg(lon_deg - proc->origin_lon_deg) * VP_DEG_TO_RAD_D;
    float p_n = (float)(dlat_rad * proc->rn_m);
    float p_e = (float)(dlon_rad * proc->rm_cos_lat_m);
    float p_d = (float)(-(alt_m - proc->origin_alt_m));

    if (!isfinite(p_n) || !isfinite(p_e) || !isfinite(p_d)) {
        return VP_ERR_NAN;
    }
    float horiz = sqrtf((p_n * p_n) + (p_e * p_e));
    if (!isfinite(horiz) || horiz > proc->config.max_local_radius_m) {
        return VP_ERR_INVALID_ARG;
    }

    out_ned_m[0] = p_n;
    out_ned_m[1] = p_e;
    out_ned_m[2] = p_d;
    return VP_OK;
}

vp_status_t vp_gnss_proc_step(
    vp_gnss_proc_t *proc,
    uint32_t now_us,
    const vp_gnss_nav_sample_t *sample,
    vp_gnss_proc_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (proc == NULL || !proc->initialized) {
        return (proc == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (sample == NULL || !sample->base.valid) {
        return gnss_fail(proc, (sample == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE, true, false, out);
    }
    if (!vp_safety_timestamp_fresh(now_us, sample->base.timestamp_us, proc->config.timeout_ms)) {
        return gnss_fail(proc, VP_ERR_TIMEOUT, true, false, out);
    }
    if (!isfinite(sample->base.lat_deg) || !isfinite(sample->base.lon_deg) ||
        !isfinite(sample->base.alt_m) || !isfinite(sample->base.hdop)) {
        return gnss_fail(proc, VP_ERR_NAN, true, false, out);
    }
    if (sample->base.lat_deg < -89.5 || sample->base.lat_deg > 89.5 ||
        sample->base.lon_deg < -180.0 || sample->base.lon_deg > 180.0 ||
        sample->base.hdop <= 0.0f) {
        return gnss_fail(proc, VP_ERR_INVALID_ARG, true, false, out);
    }
    if (sample->base.fix_type < proc->config.min_fix_type ||
        sample->base.satellites < proc->config.min_satellites ||
        sample->base.hdop > proc->config.max_hdop) {
        return gnss_fail(proc, VP_ERR_STATE, true, false, out);
    }

    if (proc->has_last_pos) {
        uint32_t dt_us = sample->base.timestamp_us - proc->last_pos_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE) {
            return gnss_fail(proc, VP_ERR_TIMEOUT, true, false, out);
        }
    }

    if (!proc->origin_set) {
        proc->origin_sum_lat += sample->base.lat_deg;
        proc->origin_sum_lon += sample->base.lon_deg;
        proc->origin_sum_alt += (double)sample->base.alt_m;
        proc->origin_samples++;
        if (proc->origin_samples >= proc->config.min_origin_samples) {
            double inv_n = 1.0 / (double)proc->origin_samples;
            vp_status_t st = vp_gnss_proc_set_origin(
                proc,
                proc->origin_sum_lat * inv_n,
                proc->origin_sum_lon * inv_n,
                proc->origin_sum_alt * inv_n
            );
            if (st != VP_OK) {
                return gnss_fail(proc, st, true, false, out);
            }
        } else {
            return gnss_fail(proc, VP_ERR_STATE, false, false, out);
        }
    }

    float pos_ned[3];
    vp_status_t st = vp_gnss_geodetic_to_ned(
        proc, sample->base.lat_deg, sample->base.lon_deg, (double)sample->base.alt_m, pos_ned
    );
    if (st != VP_OK) {
        return gnss_fail(proc, st, true, false, out);
    }

    if (proc->has_last_pos) {
        uint32_t dt_us = sample->base.timestamp_us - proc->last_pos_us;
        float dt_s = (float)dt_us * 1e-6f;
        float dx = pos_ned[0] - proc->last_pos_ned_m[0];
        float dy = pos_ned[1] - proc->last_pos_ned_m[1];
        float dz = pos_ned[2] - proc->last_pos_ned_m[2];
        float step_dist = sqrtf((dx * dx) + (dy * dy) + (dz * dz));
        float max_allowed = proc->config.max_pos_jump_m + (proc->config.max_speed_mps * dt_s);
        if (!isfinite(step_dist) || step_dist > max_allowed) {
            return gnss_fail(proc, VP_ERR_INVALID_ARG, false, true, out);
        }
    }

    bool vel_ok = false;
    float vel_ned[3] = { 0.0f, 0.0f, 0.0f };
    if (sample->vel_valid) {
        if (!vp_driver_vec3_finite(sample->vel_ned_mps)) {
            return gnss_fail(proc, VP_ERR_NAN, false, false, out);
        }
        float speed = sqrtf(
            (sample->vel_ned_mps[0] * sample->vel_ned_mps[0]) +
            (sample->vel_ned_mps[1] * sample->vel_ned_mps[1]) +
            (sample->vel_ned_mps[2] * sample->vel_ned_mps[2])
        );
        if (isfinite(speed) && speed <= proc->config.max_speed_mps) {
            vel_ned[0] = sample->vel_ned_mps[0];
            vel_ned[1] = sample->vel_ned_mps[1];
            vel_ned[2] = sample->vel_ned_mps[2];
            vel_ok = true;
        }
    }

    for (uint32_t i = 0U; i < 3U; ++i) {
        proc->last_pos_ned_m[i] = pos_ned[i];
    }
    proc->last_pos_us = sample->base.timestamp_us;
    proc->has_last_pos = true;
    proc->valid_count++;
    proc->last_error = VP_OK;

    if (out != NULL) {
        out->timestamp_us = sample->base.timestamp_us;
        for (uint32_t i = 0U; i < 3U; ++i) {
            out->pos_ned_m[i] = pos_ned[i];
            out->vel_ned_mps[i] = vel_ned[i];
        }
        out->pos_valid = true;
        out->vel_valid = vel_ok;
        out->outage = false;
        out->discontinuity_detected = false;
    }
    return VP_OK;
}
