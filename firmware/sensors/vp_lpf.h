#ifndef VP_LPF_H
#define VP_LPF_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

/*
 * Configurable First-Order Low-Pass Filter (discrete backward-Euler RC model):
 *   tau   = 1 / (2 * pi * fc)
 *   alpha = dt / (tau + dt)   in (0, 1]
 *   y[k]  = y[k-1] + alpha * (x[k] - y[k-1])
 *
 * Units: cutoff_hz [Hz], sample_rate_hz [Hz], dt_s [s].
 * First valid sample initializes filter output to input (bumpless start).
 */
typedef struct {
    float cutoff_hz;
    float alpha;
    float state;
    bool initialized;
    bool has_sample;
} vp_lpf_t;

typedef struct {
    vp_lpf_t axis[3];
    bool initialized;
} vp_lpf3_t;

vp_status_t vp_lpf_init_alpha(vp_lpf_t *f, float alpha);
vp_status_t vp_lpf_init_cutoff(vp_lpf_t *f, float cutoff_hz, float sample_rate_hz);
void vp_lpf_reset(vp_lpf_t *f);
vp_status_t vp_lpf_apply(vp_lpf_t *f, float input, float *out);
vp_status_t vp_lpf_apply_dt(vp_lpf_t *f, float input, float dt_s, float *out);

vp_status_t vp_lpf3_init_alpha(vp_lpf3_t *f, float alpha);
vp_status_t vp_lpf3_init_cutoff(vp_lpf3_t *f, float cutoff_hz, float sample_rate_hz);
void vp_lpf3_reset(vp_lpf3_t *f);
vp_status_t vp_lpf3_apply(vp_lpf3_t *f, const float in[3], float out[3]);
vp_status_t vp_lpf3_apply_dt(vp_lpf3_t *f, const float in[3], float dt_s, float out[3]);

#endif /* VP_LPF_H */
