#include "vp_pid.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

static float clamp_f32(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static bool valid_pid_cfg(const vp_pid_config_t *cfg) {
    if (cfg == NULL || cfg->max_dt_us == 0U) {
        return false;
    }
    if (!isfinite(cfg->kp) || !isfinite(cfg->ki) || !isfinite(cfg->kd) ||
        !isfinite(cfg->output_min) || !isfinite(cfg->output_max) ||
        !isfinite(cfg->integral_min) || !isfinite(cfg->integral_max) ||
        !isfinite(cfg->d_lpf_cutoff_hz)) {
        return false;
    }
    if (cfg->kp < 0.0f || cfg->ki < 0.0f || cfg->kd < 0.0f || cfg->d_lpf_cutoff_hz < 0.0f) {
        return false;
    }
    if (cfg->output_max <= cfg->output_min || cfg->integral_max < cfg->integral_min) {
        return false;
    }
    return true;
}

static vp_status_t pid_step_core(
    vp_pid_t *pid,
    float setpoint,
    float measurement,
    float dt_s,
    bool apply_id_terms,
    float *out
) {
    if (out != NULL) {
        *out = 0.0f;
    }
    if (pid == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!pid->initialized) {
        return VP_ERR_STATE;
    }
    if (!isfinite(setpoint) || !isfinite(measurement)) {
        return VP_ERR_NAN;
    }
    if (apply_id_terms && (!isfinite(dt_s) || dt_s <= 0.0f)) {
        return isfinite(dt_s) ? VP_ERR_INVALID_ARG : VP_ERR_NAN;
    }

    float error = setpoint - measurement;
    float p_term = pid->config.kp * error;
    float d_term = 0.0f;
    float i_candidate = pid->integral;

    if (apply_id_terms && pid->has_prev_step) {
        float d_raw = 0.0f;
        if (pid->config.derivative_on_measurement) {
            d_raw = -(measurement - pid->prev_measurement) / dt_s;
        } else {
            d_raw = (error - pid->prev_error) / dt_s;
        }

        if (!isfinite(d_raw)) {
            return VP_ERR_NAN;
        }

        float d_filt = d_raw;
        if (pid->config.d_lpf_cutoff_hz > 0.0f) {
            vp_status_t lpf_st = vp_lpf_apply_dt(&pid->d_lpf, d_raw, dt_s, &d_filt);
            if (lpf_st != VP_OK) {
                return lpf_st;
            }
        }
        d_term = pid->config.kd * d_filt;
        i_candidate = clamp_f32(
            pid->integral + (pid->config.ki * error * dt_s),
            pid->config.integral_min,
            pid->config.integral_max
        );
    } else if (apply_id_terms && !pid->has_prev_step) {
        /* First sample after reset: integrate safely with zero derivative spike */
        i_candidate = clamp_f32(
            pid->integral + (pid->config.ki * error * dt_s),
            pid->config.integral_min,
            pid->config.integral_max
        );
    }

    float unsat = p_term + i_candidate + d_term;
    if (!isfinite(unsat)) {
        return VP_ERR_NAN;
    }

    /* Conditional integration anti-windup: freeze integral when saturated in error direction */
    bool sat_hi = (unsat > pid->config.output_max) && (error > 0.0f);
    bool sat_lo = (unsat < pid->config.output_min) && (error < 0.0f);
    float i_next = (sat_hi || sat_lo) ? pid->integral : i_candidate;

    float final_unsat = p_term + i_next + d_term;
    float clamped = clamp_f32(final_unsat, pid->config.output_min, pid->config.output_max);
    if (!isfinite(clamped)) {
        return VP_ERR_NAN;
    }

    pid->integral = i_next;
    pid->prev_error = error;
    pid->prev_measurement = measurement;
    pid->last_p = p_term;
    pid->last_i = i_next;
    pid->last_d = d_term;
    pid->last_output = clamped;
    pid->last_saturated = (final_unsat > pid->config.output_max) || (final_unsat < pid->config.output_min);
    pid->has_prev_step = true;

    *out = clamped;
    return VP_OK;
}

vp_status_t vp_pid_init(vp_pid_t *pid, const vp_pid_config_t *cfg) {
    if (pid == NULL || !valid_pid_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(pid, 0, sizeof(*pid));
    if (cfg->d_lpf_cutoff_hz > 0.0f) {
        /* Nominal rate only seeds metadata; runtime always executes vp_lpf_apply_dt */
        vp_status_t st = vp_lpf_init_cutoff(&pid->d_lpf, cfg->d_lpf_cutoff_hz, 250.0f);
        if (st != VP_OK) {
            return st;
        }
    }
    pid->config = *cfg;
    pid->initialized = true;
    return VP_OK;
}

void vp_pid_reset(vp_pid_t *pid) {
    if (pid == NULL || !pid->initialized) {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->last_p = 0.0f;
    pid->last_i = 0.0f;
    pid->last_d = 0.0f;
    pid->last_output = 0.0f;
    pid->last_saturated = false;
    pid->last_update_us = 0U;
    pid->has_prev_step = false;
    pid->has_timestamp = false;
    if (pid->config.d_lpf_cutoff_hz > 0.0f) {
        vp_lpf_reset(&pid->d_lpf);
    }
}

vp_status_t vp_pid_update_dt(
    vp_pid_t *pid,
    float setpoint,
    float measurement,
    float dt_s,
    float *out
) {
    if (pid == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!pid->initialized) {
        return VP_ERR_STATE;
    }
    if (!isfinite(dt_s)) {
        return VP_ERR_NAN;
    }
    if (dt_s <= 0.0f || (dt_s * 1e6f) > (float)pid->config.max_dt_us) {
        return VP_ERR_TIMEOUT;
    }
    return pid_step_core(pid, setpoint, measurement, dt_s, true, out);
}

vp_status_t vp_pid_update_ts(
    vp_pid_t *pid,
    uint32_t timestamp_us,
    float setpoint,
    float measurement,
    float *out
) {
    if (pid == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!pid->initialized) {
        return VP_ERR_STATE;
    }

    if (!pid->has_timestamp) {
        vp_status_t st = pid_step_core(pid, setpoint, measurement, 0.0f, false, out);
        if (st == VP_OK) {
            pid->last_update_us = timestamp_us;
            pid->has_timestamp = true;
        }
        return st;
    }

    uint32_t dt_us = timestamp_us - pid->last_update_us;
    if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE || dt_us > pid->config.max_dt_us) {
        *out = 0.0f;
        return VP_ERR_TIMEOUT;
    }

    float dt_s = (float)dt_us * 1e-6f;
    vp_status_t st = pid_step_core(pid, setpoint, measurement, dt_s, true, out);
    if (st == VP_OK) {
        pid->last_update_us = timestamp_us;
    }
    return st;
}
