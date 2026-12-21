#ifndef VP_IMU_CALIB_H
#define VP_IMU_CALIB_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

#define VP_GRAVITY_MPS2 9.80665f

typedef enum {
    VP_GYRO_CAL_UNINIT = 0,
    VP_GYRO_CAL_COLLECTING = 1,
    VP_GYRO_CAL_COMPLETE = 2,
    VP_GYRO_CAL_FAILED_MOTION = 3,
    VP_GYRO_CAL_FAILED_INVALID = 4
} vp_gyro_cal_state_t;

typedef struct {
    uint32_t min_samples;         /* Minimum stationary samples required */
    float max_abs_gyro_rps;       /* Upper bound on |gyro_i| during stationary cal [rad/s] */
    float max_gyro_spread_rps;    /* Max deviation from running mean [rad/s] */
    float max_accel_dev_mps2;     /* Max | ||accel|| - g | allowed [m/s^2] */
    uint32_t sample_timeout_ms;   /* Freshness window [ms] */
} vp_gyro_cal_config_t;

typedef struct {
    vp_gyro_cal_config_t config;
    vp_gyro_cal_state_t state;
    double gyro_sum[3];
    double gyro_sq_sum[3];
    double accel_norm_sum;
    uint32_t sample_count;
    uint32_t last_sample_us;
    float bias_rps[3];
    bool has_last_ts;
    bool bias_valid;
    bool initialized;
} vp_gyro_cal_t;

typedef struct {
    float bias_mps2[3];
    float scale[3];
    float min_norm_mps2;
    float max_norm_mps2;
    float max_axis_mps2;
    bool initialized;
} vp_accel_validator_t;

vp_status_t vp_gyro_cal_init(vp_gyro_cal_t *cal, const vp_gyro_cal_config_t *cfg);
void vp_gyro_cal_reset(vp_gyro_cal_t *cal);
vp_status_t vp_gyro_cal_add_sample(vp_gyro_cal_t *cal, uint32_t now_us, const vp_imu_sample_t *sample);
vp_status_t vp_gyro_cal_finalize(vp_gyro_cal_t *cal, float out_bias_rps[3]);

vp_status_t vp_accel_validator_init(
    vp_accel_validator_t *val,
    const float bias_mps2[3],
    const float scale[3],
    float min_norm_mps2,
    float max_norm_mps2,
    float max_axis_mps2
);

vp_status_t vp_accel_validate_and_calibrate(
    const vp_accel_validator_t *val,
    const float raw_accel_mps2[3],
    float out_accel_mps2[3]
);

#endif /* VP_IMU_CALIB_H */
