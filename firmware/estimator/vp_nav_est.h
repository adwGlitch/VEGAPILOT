#ifndef VP_NAV_EST_H
#define VP_NAV_EST_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_ahrs.h"
#include "vp_baro_proc.h"
#include "vp_gnss_proc.h"
#include "vp_quat.h"
#include "vp_types.h"

typedef enum {
    VP_NAV_STATE_UNINIT = 0,
    VP_NAV_STATE_INITIALIZING = 1,
    VP_NAV_STATE_HEALTHY = 2,
    VP_NAV_STATE_DEGRADED_NO_GNSS = 3,
    VP_NAV_STATE_DEGRADED_NO_BARO = 4,
    VP_NAV_STATE_DEGRADED_ATTITUDE = 5,
    VP_NAV_STATE_FAULT = 6
} vp_nav_mode_state_t;

typedef struct {
    float kp_baro_pos;
    float kp_baro_vel;
    float ki_baro_drift;
    float kp_gnss_pos;
    float kp_gnss_vel;
    float ki_accel_bias;
    float max_accel_bias_mps2;
    float max_baro_bias_m;
    float max_baro_gnss_disagree_m;
    float max_pos_disagree_m;
    float max_vel_disagree_mps;
    uint32_t max_dt_us;
    uint32_t imu_timeout_ms;
    uint32_t baro_timeout_ms;
    uint32_t gnss_timeout_ms;
    uint32_t gnss_dead_reckon_timeout_ms;
    uint32_t vertical_outage_timeout_ms;
} vp_nav_est_config_t;

typedef struct {
    bool healthy;
    bool baro_valid;
    bool gnss_pos_valid;
    bool gnss_vel_valid;
    bool sensor_disagreement;
    vp_nav_mode_state_t state;
    vp_status_t last_error;
    float disagreement_baro_gnss_m;
    float disagreement_pos_m;
    float disagreement_vel_mps;
    float baro_bias_est_m;
    float accel_bias_ned_mps2[3];
    uint32_t step_count;
    uint32_t fault_count;
    uint32_t disagree_count;
} vp_nav_health_t;

/*
 * Portable navigation state representation in Aerospace World NED (+Z Down),
 * with explicit scalar altitude_m and vertical_vel_mps defined positive Up.
 */
typedef struct {
    uint32_t timestamp_us;
    float pos_ned_m[3];        /* [N, E, D] in meters (D = -altitude_m) */
    float vel_ned_mps[3];      /* [vN, vE, vD] in m/s (vD = -vertical_vel_mps) */
    float altitude_m;          /* Relative altitude above home origin (+Up, m) */
    float vertical_vel_mps;    /* Vertical climb rate (+Up, m/s) */
    vp_quat_t attitude_q;      /* Body FRD -> World NED quaternion */
    vp_attitude_t attitude_euler;
    bool attitude_healthy;
    bool pos_valid;
    bool vel_valid;
    bool alt_valid;
    bool imu_fresh;
    bool baro_fresh;
    bool gnss_fresh;
    vp_nav_health_t health;
} vp_nav_state_t;

typedef struct {
    vp_nav_est_config_t config;
    vp_nav_state_t state;
    bool has_imu;
    bool has_baro;
    bool has_gnss;
    uint32_t last_imu_us;
    uint32_t last_baro_sample_us;
    uint32_t last_baro_ok_us;
    uint32_t last_gnss_sample_us;
    uint32_t last_gnss_ok_us;
    bool initialized;
} vp_nav_est_t;

vp_nav_est_config_t vp_nav_est_default_config(void);
vp_status_t vp_nav_est_init(vp_nav_est_t *nav, const vp_nav_est_config_t *cfg);
void vp_nav_est_reset(vp_nav_est_t *nav);

/*
 * Complementary navigation state estimator (not an EKF):
 * - Rotates Body FRD IMU acceleration by M2-B2 quaternion and adds [0, 0, +g] NED
 *   so stationary level gravity cancels cleanly without double-counting.
 * - Integrates velocity & position using timestamp-derived dt_s.
 * - Fuses optional processed barometer (vertical) & GNSS (horizontal + slow baro drift).
 * - Fail-closed if attitude or IMU is invalid/stale or sensor outages exceed timeouts.
 */
vp_status_t vp_nav_est_step(
    vp_nav_est_t *nav,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_ahrs_t *ahrs,
    const vp_baro_proc_out_t *baro,
    const vp_gnss_proc_out_t *gnss,
    vp_nav_state_t *out
);

bool vp_nav_est_is_healthy(const vp_nav_est_t *nav, uint32_t now_us);

#endif /* VP_NAV_EST_H */
