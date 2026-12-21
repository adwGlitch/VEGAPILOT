#ifndef VP_AHRS_H
#define VP_AHRS_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_mag_driver.h"
#include "vp_quat.h"
#include "vp_types.h"

typedef enum {
    VP_EST_STATE_UNINIT = 0,
    VP_EST_STATE_UNALIGNED = 1,
    VP_EST_STATE_HEALTHY = 2,
    VP_EST_STATE_DEGRADED = 3,
    VP_EST_STATE_FAULT = 4
} vp_est_state_t;

typedef enum {
    VP_YAW_AUTH_NONE = 0,          /* Estimator invalid / unaligned */
    VP_YAW_AUTH_RELATIVE_GYRO = 1, /* IMU-only: gravity roll/pitch + gyro-integrated relative yaw */
    VP_YAW_AUTH_MAG_FUSED = 2      /* Optional magnetometer heading correction active */
} vp_yaw_authority_t;

typedef struct {
    float kp_acc;
    float ki_acc;
    float kp_mag;
    float ki_mag;
    float accel_gate_min_mps2;
    float accel_gate_max_mps2;
    float mag_min_ut;
    float mag_max_ut;
    float mag_min_horiz_ut;
    float max_bias_rps;
    uint32_t max_dt_us;
    uint32_t imu_timeout_ms;
    uint32_t mag_timeout_ms;
    uint32_t accel_outage_timeout_ms;
    bool align_on_first_sample;
} vp_ahrs_config_t;

typedef struct {
    bool healthy;
    bool gravity_referenced;
    bool accel_correction_active;
    bool mag_correction_active;
    bool mag_disturbed;
    vp_est_state_t state;
    vp_yaw_authority_t yaw_authority;
    vp_status_t last_error;
    uint32_t last_imu_us;
    uint32_t last_accel_ok_us;
    uint32_t last_mag_ok_us;
    uint32_t step_count;
    uint32_t fault_count;
    uint32_t accel_rejected_count;
    uint32_t mag_rejected_count;
} vp_ahrs_health_t;

typedef struct {
    vp_ahrs_config_t config;
    vp_quat_t q;
    float integral_err_rps[3]; /* Added directly to gyro rate inside Mahony feedback */
    float gyro_bias_est_rps[3];/* Estimated positive sensor bias (-integral_err_rps) */
    vp_attitude_t attitude;
    vp_ahrs_health_t health;
    bool has_imu_sample;
    bool has_accel_ref;
    bool has_mag_ref;
    bool initialized;
} vp_ahrs_t;

vp_ahrs_config_t vp_ahrs_default_config(void);
vp_status_t vp_ahrs_init(vp_ahrs_t *est, const vp_ahrs_config_t *cfg);
void vp_ahrs_reset(vp_ahrs_t *est);
vp_status_t vp_ahrs_set_attitude_euler_deg(vp_ahrs_t *est, float roll_deg, float pitch_deg, float yaw_deg);

/*
 * Executes one timestamp-aware Mahony complementary attitude update.
 * - imu is required and usually comes from M2-B1 vp_imu_proc_step().
 * - mag is optional (pass NULL if unavailable); invalid/disturbed mag never corrupts roll/pitch/bias.
 * - Outputs attitude with valid=true only when estimator has valid alignment and valid IMU progression.
 */
vp_status_t vp_ahrs_step(
    vp_ahrs_t *est,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_mag_sample_t *mag,
    vp_attitude_t *att_out
);

bool vp_ahrs_is_healthy(const vp_ahrs_t *est, uint32_t now_us);

#endif /* VP_AHRS_H */
