#include "vp_baro_proc.h"
#include "vp_arming.h"
#include "vp_imu_calib.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE       0x80000000U
#define VP_BARO_MIN_PA          30000.0f
#define VP_BARO_MAX_PA          120000.0f
#define VP_BARO_TEMP_MIN_C      (-55.0f)
#define VP_BARO_TEMP_MAX_C      100.0f
#define VP_BARO_ISA_SCALE_M     44330.0f
#define VP_BARO_ISA_EXP         0.19029495f
#define VP_GAS_CONST_DRY_AIR    287.05287f
#define VP_KELVIN_OFFSET        273.15f

static bool valid_baro_cfg(const vp_baro_proc_config_t *cfg) {
    if (cfg == NULL || cfg->ref_samples == 0U || cfg->timeout_ms == 0U || cfg->max_dt_us == 0U) {
        return false;
    }
    if (!isfinite(cfg->nominal_rate_hz) || !isfinite(cfg->alt_lpf_cutoff_hz) ||
        !isfinite(cfg->vvel_lpf_cutoff_hz) || !isfinite(cfg->sea_level_pa) ||
        !isfinite(cfg->max_step_jump_m)) {
        return false;
    }
    if (cfg->nominal_rate_hz <= 0.0f || cfg->alt_lpf_cutoff_hz <= 0.0f ||
        cfg->vvel_lpf_cutoff_hz <= 0.0f || cfg->max_step_jump_m <= 0.0f) {
        return false;
    }
    if (cfg->sea_level_pa < VP_BARO_MIN_PA || cfg->sea_level_pa > VP_BARO_MAX_PA) {
        return false;
    }
    return true;
}

static vp_status_t baro_fail(vp_baro_proc_t *proc, vp_status_t err, vp_baro_proc_out_t *out) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (proc != NULL) {
        proc->last_error = err;
        proc->rejected_count++;
    }
    return err;
}

vp_baro_proc_config_t vp_baro_proc_default_config(void) {
    vp_baro_proc_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.nominal_rate_hz = 50.0f;
    cfg.alt_lpf_cutoff_hz = 4.0f;
    cfg.vvel_lpf_cutoff_hz = 2.0f;
    cfg.sea_level_pa = 101325.0f;
    cfg.max_step_jump_m = 5.0f;
    cfg.ref_samples = 10U;
    cfg.timeout_ms = 200U;
    cfg.max_dt_us = 200000U;
    cfg.use_temperature_compensation = false;
    return cfg;
}

vp_status_t vp_baro_pressure_to_isa_alt_m(float pressure_pa, float sea_level_pa, float *out_alt_m) {
    if (out_alt_m == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(pressure_pa) || !isfinite(sea_level_pa)) {
        return VP_ERR_NAN;
    }
    if (pressure_pa < VP_BARO_MIN_PA || pressure_pa > VP_BARO_MAX_PA ||
        sea_level_pa < VP_BARO_MIN_PA || sea_level_pa > VP_BARO_MAX_PA) {
        return VP_ERR_INVALID_ARG;
    }
    float alt = VP_BARO_ISA_SCALE_M * (1.0f - powf(pressure_pa / sea_level_pa, VP_BARO_ISA_EXP));
    if (!isfinite(alt)) {
        return VP_ERR_NAN;
    }
    *out_alt_m = alt;
    return VP_OK;
}

vp_status_t vp_baro_proc_init(vp_baro_proc_t *proc, const vp_baro_proc_config_t *cfg) {
    if (proc == NULL || !valid_baro_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(proc, 0, sizeof(*proc));
    vp_status_t st = vp_lpf_init_cutoff(&proc->alt_lpf, cfg->alt_lpf_cutoff_hz, cfg->nominal_rate_hz);
    if (st != VP_OK) {
        return st;
    }
    st = vp_lpf_init_cutoff(&proc->vvel_lpf, cfg->vvel_lpf_cutoff_hz, cfg->nominal_rate_hz);
    if (st != VP_OK) {
        return st;
    }
    proc->config = *cfg;
    proc->last_error = VP_OK;
    proc->initialized = true;
    return VP_OK;
}

void vp_baro_proc_reset(vp_baro_proc_t *proc) {
    if (proc == NULL || !proc->initialized) {
        return;
    }
    vp_baro_proc_config_t saved = proc->config;
    (void)vp_baro_proc_init(proc, &saved);
}

vp_status_t vp_baro_proc_set_ref_pressure(vp_baro_proc_t *proc, float ref_pressure_pa) {
    if (proc == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!proc->initialized) {
        return VP_ERR_STATE;
    }
    if (!isfinite(ref_pressure_pa)) {
        return VP_ERR_NAN;
    }
    if (ref_pressure_pa < VP_BARO_MIN_PA || ref_pressure_pa > VP_BARO_MAX_PA) {
        return VP_ERR_INVALID_ARG;
    }
    proc->ref_pressure_pa = ref_pressure_pa;
    proc->ref_initialized = true;
    proc->ref_count = proc->config.ref_samples;
    return VP_OK;
}

vp_status_t vp_baro_proc_step(
    vp_baro_proc_t *proc,
    uint32_t now_us,
    const vp_baro_sample_t *sample,
    vp_baro_proc_out_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (proc == NULL || !proc->initialized) {
        return (proc == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (sample == NULL || !sample->valid) {
        return baro_fail(proc, (sample == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE, out);
    }
    if (!vp_safety_timestamp_fresh(now_us, sample->timestamp_us, proc->config.timeout_ms)) {
        return baro_fail(proc, VP_ERR_TIMEOUT, out);
    }
    if (!isfinite(sample->pressure_pa) || !isfinite(sample->temperature_c)) {
        return baro_fail(proc, VP_ERR_NAN, out);
    }
    if (sample->pressure_pa < VP_BARO_MIN_PA || sample->pressure_pa > VP_BARO_MAX_PA ||
        sample->temperature_c < VP_BARO_TEMP_MIN_C || sample->temperature_c > VP_BARO_TEMP_MAX_C) {
        return baro_fail(proc, VP_ERR_INVALID_ARG, out);
    }

    float dt_s = 1.0f / proc->config.nominal_rate_hz;
    if (proc->has_prev_sample) {
        uint32_t dt_us = sample->timestamp_us - proc->last_sample_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE || dt_us > proc->config.max_dt_us) {
            return baro_fail(proc, VP_ERR_TIMEOUT, out);
        }
        dt_s = (float)dt_us * 1e-6f;
    }

    if (!proc->ref_initialized) {
        proc->ref_sum_pa += (double)sample->pressure_pa;
        proc->ref_count++;
        proc->ref_pressure_pa = (float)(proc->ref_sum_pa / (double)proc->ref_count);
        if (proc->ref_count >= proc->config.ref_samples) {
            proc->ref_initialized = true;
        }
    }

    float rel_alt = 0.0f;
    if (proc->config.use_temperature_compensation) {
        float temp_k = sample->temperature_c + VP_KELVIN_OFFSET;
        float ratio = proc->ref_pressure_pa / sample->pressure_pa;
        if (!isfinite(ratio) || ratio <= 0.0f || temp_k <= 0.0f) {
            return baro_fail(proc, VP_ERR_INVALID_ARG, out);
        }
        rel_alt = (VP_GAS_CONST_DRY_AIR * temp_k / VP_GRAVITY_MPS2) * logf(ratio);
    } else {
        float alt_curr = 0.0f;
        float alt_ref = 0.0f;
        vp_status_t st = vp_baro_pressure_to_isa_alt_m(sample->pressure_pa, proc->config.sea_level_pa, &alt_curr);
        if (st != VP_OK) {
            return baro_fail(proc, st, out);
        }
        st = vp_baro_pressure_to_isa_alt_m(proc->ref_pressure_pa, proc->config.sea_level_pa, &alt_ref);
        if (st != VP_OK) {
            return baro_fail(proc, st, out);
        }
        rel_alt = alt_curr - alt_ref;
    }

    if (!isfinite(rel_alt)) {
        return baro_fail(proc, VP_ERR_NAN, out);
    }

    if (proc->has_prev_sample && proc->ref_initialized) {
        if (fabsf(rel_alt - proc->prev_filtered_alt_m) > proc->config.max_step_jump_m) {
            return baro_fail(proc, VP_ERR_INVALID_ARG, out);
        }
    }

    float filt_alt = 0.0f;
    vp_status_t st = vp_lpf_apply_dt(&proc->alt_lpf, rel_alt, dt_s, &filt_alt);
    if (st != VP_OK) {
        return baro_fail(proc, st, out);
    }

    float raw_climb = 0.0f;
    if (proc->has_prev_sample) {
        raw_climb = (filt_alt - proc->prev_filtered_alt_m) / dt_s;
    }
    float filt_climb = 0.0f;
    st = vp_lpf_apply_dt(&proc->vvel_lpf, raw_climb, dt_s, &filt_climb);
    if (st != VP_OK) {
        return baro_fail(proc, st, out);
    }

    proc->prev_filtered_alt_m = filt_alt;
    proc->last_sample_us = sample->timestamp_us;
    proc->has_prev_sample = true;
    proc->valid_count++;
    proc->last_error = VP_OK;

    if (out != NULL) {
        out->timestamp_us = sample->timestamp_us;
        out->pressure_pa = sample->pressure_pa;
        out->temperature_c = sample->temperature_c;
        out->raw_rel_alt_m = rel_alt;
        out->filtered_rel_alt_m = filt_alt;
        out->climb_rate_mps = filt_climb;
        out->valid = true;
    }
    return VP_OK;
}
