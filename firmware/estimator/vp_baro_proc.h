#ifndef VP_BARO_PROC_H
#define VP_BARO_PROC_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_baro_driver.h"
#include "vp_lpf.h"
#include "vp_types.h"

typedef struct {
    float nominal_rate_hz;
    float alt_lpf_cutoff_hz;
    float vvel_lpf_cutoff_hz;
    float sea_level_pa;
    float max_step_jump_m;
    uint32_t ref_samples;
    uint32_t timeout_ms;
    uint32_t max_dt_us;
    bool use_temperature_compensation;
} vp_baro_proc_config_t;

typedef struct {
    uint32_t timestamp_us;
    float pressure_pa;
    float temperature_c;
    float raw_rel_alt_m;       /* Positive Up relative to ref_pressure_pa */
    float filtered_rel_alt_m;  /* Positive Up filtered relative altitude */
    float climb_rate_mps;      /* Positive Up filtered vertical velocity */
    bool valid;
} vp_baro_proc_out_t;

typedef struct {
    vp_baro_proc_config_t config;
    vp_lpf_t alt_lpf;
    vp_lpf_t vvel_lpf;
    double ref_sum_pa;
    uint32_t ref_count;
    float ref_pressure_pa;
    bool ref_initialized;
    bool has_prev_sample;
    uint32_t last_sample_us;
    float prev_filtered_alt_m;
    uint32_t valid_count;
    uint32_t rejected_count;
    vp_status_t last_error;
    bool initialized;
} vp_baro_proc_t;

vp_baro_proc_config_t vp_baro_proc_default_config(void);
vp_status_t vp_baro_proc_init(vp_baro_proc_t *proc, const vp_baro_proc_config_t *cfg);
void vp_baro_proc_reset(vp_baro_proc_t *proc);
vp_status_t vp_baro_proc_set_ref_pressure(vp_baro_proc_t *proc, float ref_pressure_pa);

/* Convert static pressure (Pa) to ISA altitude (m, positive Up) relative to sea_level_pa */
vp_status_t vp_baro_pressure_to_isa_alt_m(float pressure_pa, float sea_level_pa, float *out_alt_m);

/*
 * Validates barometer sample (freshness, monotonic rollover-safe timestamp, physical range),
 * initializes local reference pressure over ref_samples, computes relative altitude (Up),
 * rejects unphysical step jumps, and filters altitude + vertical climb rate.
 */
vp_status_t vp_baro_proc_step(
    vp_baro_proc_t *proc,
    uint32_t now_us,
    const vp_baro_sample_t *sample,
    vp_baro_proc_out_t *out
);

#endif /* VP_BARO_PROC_H */
