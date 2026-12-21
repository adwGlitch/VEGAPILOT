#ifndef VP_IMU_PROC_H
#define VP_IMU_PROC_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_imu_calib.h"
#include "vp_imu_driver.h"
#include "vp_lpf.h"

typedef enum {
    VP_PROC_STATE_UNINIT = 0,
    VP_PROC_STATE_READY = 1,
    VP_PROC_STATE_FAULT = 2
} vp_proc_state_t;

typedef struct {
    float nominal_rate_hz;
    float accel_lpf_cutoff_hz;
    float gyro_lpf_cutoff_hz;
    uint32_t max_dt_us;
    float accel_bias_mps2[3];
    float accel_scale[3];
    float accel_min_norm_mps2;
    float accel_max_norm_mps2;
    float accel_max_axis_mps2;
} vp_imu_proc_config_t;

typedef struct {
    vp_imu_driver_t *imu_drv;
    vp_imu_proc_config_t config;
    vp_accel_validator_t accel_val;
    vp_lpf3_t accel_lpf;
    vp_lpf3_t gyro_lpf;
    float gyro_bias_rps[3];
    bool gyro_bias_valid;
    vp_proc_state_t state;
    vp_status_t last_error;
    uint32_t last_sample_us;
    uint32_t processed_count;
    uint32_t rejected_count;
    bool has_prev_sample;
    bool initialized;
} vp_imu_proc_t;

vp_status_t vp_imu_proc_init(
    vp_imu_proc_t *proc,
    vp_imu_driver_t *imu_drv,
    const vp_imu_proc_config_t *cfg
);

vp_status_t vp_imu_proc_set_gyro_bias(vp_imu_proc_t *proc, const float bias_rps[3]);
void vp_imu_proc_reset(vp_imu_proc_t *proc);

/*
 * Acquires one sample from imu_drv, validates timestamp & monotonicity, calibrates
 * accel and gyro, applies timestamp-aware 1st-order LPF, and outputs filtered sample.
 * On any fault, out->valid is guaranteed false.
 */
vp_status_t vp_imu_proc_step(vp_imu_proc_t *proc, uint32_t now_us, vp_imu_sample_t *out);

#endif /* VP_IMU_PROC_H */
