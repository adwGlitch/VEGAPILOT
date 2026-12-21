#include "vp_lpf.h"
#include <math.h>
#include <string.h>

#define VP_TWO_PI_F 6.2831853071795864769f

static vp_status_t compute_alpha_from_dt(float cutoff_hz, float dt_s, float *out_alpha) {
    if (!isfinite(cutoff_hz) || !isfinite(dt_s) || cutoff_hz <= 0.0f || dt_s <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    float w_dt = VP_TWO_PI_F * cutoff_hz * dt_s;
    float alpha = w_dt / (1.0f + w_dt);
    if (!isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return VP_ERR_INVALID_ARG;
    }
    *out_alpha = alpha;
    return VP_OK;
}

vp_status_t vp_lpf_init_alpha(vp_lpf_t *f, float alpha) {
    if (f == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(f, 0, sizeof(*f));
    if (!isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return VP_ERR_INVALID_ARG;
    }
    f->alpha = alpha;
    f->cutoff_hz = 0.0f;
    f->initialized = true;
    return VP_OK;
}

vp_status_t vp_lpf_init_cutoff(vp_lpf_t *f, float cutoff_hz, float sample_rate_hz) {
    if (f == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(f, 0, sizeof(*f));
    if (!isfinite(sample_rate_hz) || sample_rate_hz <= 0.0f) {
        return VP_ERR_INVALID_ARG;
    }
    float alpha = 0.0f;
    vp_status_t st = compute_alpha_from_dt(cutoff_hz, 1.0f / sample_rate_hz, &alpha);
    if (st != VP_OK) {
        return st;
    }
    f->cutoff_hz = cutoff_hz;
    f->alpha = alpha;
    f->initialized = true;
    return VP_OK;
}

void vp_lpf_reset(vp_lpf_t *f) {
    if (f == NULL) {
        return;
    }
    f->state = 0.0f;
    f->has_sample = false;
}

static vp_status_t lpf_step_with_alpha(vp_lpf_t *f, float input, float alpha, float *out) {
    if (f == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!f->initialized) {
        return VP_ERR_STATE;
    }
    if (!isfinite(input)) {
        return VP_ERR_NAN;
    }
    if (!isfinite(alpha) || alpha <= 0.0f || alpha > 1.0f) {
        return VP_ERR_INVALID_ARG;
    }

    if (!f->has_sample) {
        f->state = input;
        f->has_sample = true;
    } else {
        f->state = f->state + alpha * (input - f->state);
    }
    *out = f->state;
    return VP_OK;
}

vp_status_t vp_lpf_apply(vp_lpf_t *f, float input, float *out) {
    if (f == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    return lpf_step_with_alpha(f, input, f->alpha, out);
}

vp_status_t vp_lpf_apply_dt(vp_lpf_t *f, float input, float dt_s, float *out) {
    if (f == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!f->initialized) {
        return VP_ERR_STATE;
    }
    if (f->cutoff_hz <= 0.0f) {
        return VP_ERR_STATE; /* Dynamic dt requires cutoff_hz initialization */
    }
    if (!isfinite(input)) {
        return VP_ERR_NAN;
    }
    float alpha = 0.0f;
    vp_status_t st = compute_alpha_from_dt(f->cutoff_hz, dt_s, &alpha);
    if (st != VP_OK) {
        return st;
    }
    return lpf_step_with_alpha(f, input, alpha, out);
}

vp_status_t vp_lpf3_init_alpha(vp_lpf3_t *f, float alpha) {
    if (f == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(f, 0, sizeof(*f));
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_status_t st = vp_lpf_init_alpha(&f->axis[i], alpha);
        if (st != VP_OK) {
            memset(f, 0, sizeof(*f));
            return st;
        }
    }
    f->initialized = true;
    return VP_OK;
}

vp_status_t vp_lpf3_init_cutoff(vp_lpf3_t *f, float cutoff_hz, float sample_rate_hz) {
    if (f == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    memset(f, 0, sizeof(*f));
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_status_t st = vp_lpf_init_cutoff(&f->axis[i], cutoff_hz, sample_rate_hz);
        if (st != VP_OK) {
            memset(f, 0, sizeof(*f));
            return st;
        }
    }
    f->initialized = true;
    return VP_OK;
}

void vp_lpf3_reset(vp_lpf3_t *f) {
    if (f == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_lpf_reset(&f->axis[i]);
    }
}

vp_status_t vp_lpf3_apply(vp_lpf3_t *f, const float in[3], float out[3]) {
    if (f == NULL || in == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!f->initialized) {
        return VP_ERR_STATE;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(in[i])) {
            return VP_ERR_NAN;
        }
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_status_t st = vp_lpf_apply(&f->axis[i], in[i], &out[i]);
        if (st != VP_OK) {
            return st;
        }
    }
    return VP_OK;
}

vp_status_t vp_lpf3_apply_dt(vp_lpf3_t *f, const float in[3], float dt_s, float out[3]) {
    if (f == NULL || in == NULL || out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!f->initialized) {
        return VP_ERR_STATE;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(in[i])) {
            return VP_ERR_NAN;
        }
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        vp_status_t st = vp_lpf_apply_dt(&f->axis[i], in[i], dt_s, &out[i]);
        if (st != VP_OK) {
            return st;
        }
    }
    return VP_OK;
}
