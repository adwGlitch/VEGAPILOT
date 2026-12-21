#include "vp_nav_est.h"
#include "vp_arming.h"
#include "vp_imu_calib.h"
#include "vp_sensor_driver.h"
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

static bool valid_nav_cfg(const vp_nav_est_config_t *cfg) {
    if (cfg == NULL || cfg->max_dt_us == 0U || cfg->imu_timeout_ms == 0U ||
        cfg->baro_timeout_ms == 0U || cfg->gnss_timeout_ms == 0U) {
        return false;
    }
    if (!isfinite(cfg->kp_baro_pos) || !isfinite(cfg->kp_baro_vel) || !isfinite(cfg->ki_baro_drift) ||
        !isfinite(cfg->kp_gnss_pos) || !isfinite(cfg->kp_gnss_vel) || !isfinite(cfg->ki_accel_bias) ||
        !isfinite(cfg->max_accel_bias_mps2) || !isfinite(cfg->max_baro_bias_m) ||
        !isfinite(cfg->max_baro_gnss_disagree_m) || !isfinite(cfg->max_pos_disagree_m) ||
        !isfinite(cfg->max_vel_disagree_mps)) {
        return false;
    }
    if (cfg->kp_baro_pos < 0.0f || cfg->kp_baro_vel < 0.0f || cfg->ki_baro_drift < 0.0f ||
        cfg->kp_gnss_pos < 0.0f || cfg->kp_gnss_vel < 0.0f || cfg->ki_accel_bias < 0.0f ||
        cfg->max_accel_bias_mps2 < 0.0f || cfg->max_baro_bias_m < 0.0f ||
        cfg->max_baro_gnss_disagree_m <= 0.0f || cfg->max_pos_disagree_m <= 0.0f ||
        cfg->max_vel_disagree_mps <= 0.0f) {
        return false;
    }
    return true;
}

static vp_status_t nav_fault(vp_nav_est_t *nav, vp_status_t err, vp_nav_state_t *out) {
    if (nav != NULL) {
        nav->state.pos_valid = false;
        nav->state.vel_valid = false;
        nav->state.alt_valid = false;
        nav->state.attitude_healthy = false;
        nav->state.health.healthy = false;
        nav->state.health.state = VP_NAV_STATE_FAULT;
        nav->state.health.last_error = err;
        nav->state.health.fault_count++;
        if (out != NULL) {
            *out = nav->state;
        }
    } else if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    return err;
}

vp_nav_est_config_t vp_nav_est_default_config(void) {
    vp_nav_est_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.kp_baro_pos = 2.5f;
    cfg.kp_baro_vel = 2.0f;
    cfg.ki_baro_drift = 0.25f;
    cfg.kp_gnss_pos = 2.0f;
    cfg.kp_gnss_vel = 3.0f;
    cfg.ki_accel_bias = 0.05f;
    cfg.max_accel_bias_mps2 = 0.5f;
    cfg.max_baro_bias_m = 20.0f;
    cfg.max_baro_gnss_disagree_m = 4.0f;
    cfg.max_pos_disagree_m = 5.0f;
    cfg.max_vel_disagree_mps = 3.0f;
    cfg.max_dt_us = 50000U;
    cfg.imu_timeout_ms = VP_IMU_TIMEOUT_MS;
    cfg.baro_timeout_ms = 200U;
    cfg.gnss_timeout_ms = VP_GNSS_TIMEOUT_MS;
    cfg.gnss_dead_reckon_timeout_ms = 1500U;
    cfg.vertical_outage_timeout_ms = 1000U;
    return cfg;
}

vp_status_t vp_nav_est_init(vp_nav_est_t *nav, const vp_nav_est_config_t *cfg) {
    if (nav == NULL || !valid_nav_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(nav, 0, sizeof(*nav));
    nav->config = *cfg;
    nav->state.attitude_q = vp_quat_identity();
    nav->state.health.state = VP_NAV_STATE_INITIALIZING;
    nav->state.health.last_error = VP_OK;
    nav->initialized = true;
    return VP_OK;
}

void vp_nav_est_reset(vp_nav_est_t *nav) {
    if (nav == NULL || !nav->initialized) {
        return;
    }
    vp_nav_est_config_t saved = nav->config;
    (void)vp_nav_est_init(nav, &saved);
}

vp_status_t vp_nav_est_step(
    vp_nav_est_t *nav,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_ahrs_t *ahrs,
    const vp_baro_proc_out_t *baro,
    const vp_gnss_proc_out_t *gnss,
    vp_nav_state_t *out
) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
    }
    if (nav == NULL || !nav->initialized) {
        return (nav == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }

    /* Validate IMU input and timestamp progression */
    if (imu == NULL || !imu->valid) {
        nav->state.imu_fresh = false;
        return nav_fault(nav, (imu == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE, out);
    }
    if (!vp_safety_timestamp_fresh(now_us, imu->timestamp_us, nav->config.imu_timeout_ms)) {
        nav->state.imu_fresh = false;
        return nav_fault(nav, VP_ERR_TIMEOUT, out);
    }
    if (!vp_driver_vec3_finite(imu->accel_mps2) || !vp_driver_vec3_finite(imu->gyro_rps)) {
        nav->state.imu_fresh = false;
        return nav_fault(nav, VP_ERR_NAN, out);
    }

    float dt_s = 0.0f;
    if (nav->has_imu) {
        uint32_t dt_us = imu->timestamp_us - nav->last_imu_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE || dt_us > nav->config.max_dt_us) {
            nav->state.imu_fresh = false;
            return nav_fault(nav, VP_ERR_TIMEOUT, out);
        }
        dt_s = (float)dt_us * 1e-6f;
    }
    nav->state.imu_fresh = true;

    /* Validate M2-B2 attitude authority before rotating IMU acceleration */
    if (ahrs == NULL || !ahrs->initialized || !ahrs->attitude.valid ||
        ahrs->health.state == VP_EST_STATE_FAULT || !vp_quat_is_finite(&ahrs->q) ||
        !vp_safety_timestamp_fresh(now_us, ahrs->attitude.timestamp_us, VP_ATTITUDE_TIMEOUT_MS)) {
        nav->state.attitude_healthy = false;
        return nav_fault(nav, VP_ERR_STATE, out);
    }

    bool att_healthy = (ahrs->health.state == VP_EST_STATE_HEALTHY) && ahrs->health.healthy;
    nav->state.attitude_q = ahrs->q;
    nav->state.attitude_euler = ahrs->attitude;
    nav->state.attitude_healthy = att_healthy;

    /* Transform Body FRD specific force -> NED and cancel gravity ([0, 0, +g] in NED) */
    float f_ned[3];
    if (vp_quat_rotate_vec(&ahrs->q, imu->accel_mps2, f_ned) != VP_OK ||
        !vp_driver_vec3_finite(f_ned)) {
        return nav_fault(nav, VP_ERR_NAN, out);
    }
    float a_ned[3];
    a_ned[0] = f_ned[0] - nav->state.health.accel_bias_ned_mps2[0];
    a_ned[1] = f_ned[1] - nav->state.health.accel_bias_ned_mps2[1];
    a_ned[2] = (f_ned[2] + VP_GRAVITY_MPS2) - nav->state.health.accel_bias_ned_mps2[2];

    /* Inertial kinematics prediction when dt_s > 0 */
    if (nav->has_imu) {
        float half_dt2 = 0.5f * dt_s * dt_s;
        for (uint32_t i = 0U; i < 3U; ++i) {
            float p_next = nav->state.pos_ned_m[i] +
                           (nav->state.vel_ned_mps[i] * dt_s) +
                           (a_ned[i] * half_dt2);
            float v_next = nav->state.vel_ned_mps[i] + (a_ned[i] * dt_s);
            if (!isfinite(p_next) || !isfinite(v_next)) {
                return nav_fault(nav, VP_ERR_NAN, out);
            }
            nav->state.pos_ned_m[i] = p_next;
            nav->state.vel_ned_mps[i] = v_next;
        }
    }

    /* Validate optional barometer sample freshness and monotonicity */
    bool baro_fresh = false;
    bool baro_is_new = false;
    if (baro != NULL && baro->valid &&
        isfinite(baro->filtered_rel_alt_m) && isfinite(baro->climb_rate_mps) &&
        vp_safety_timestamp_fresh(now_us, baro->timestamp_us, nav->config.baro_timeout_ms)) {
        baro_fresh = true;
        if (!nav->has_baro) {
            baro_is_new = true;
        } else if (baro->timestamp_us != nav->last_baro_sample_us) {
            uint32_t b_dt = baro->timestamp_us - nav->last_baro_sample_us;
            if (b_dt < VP_HALF_U32_RANGE) {
                baro_is_new = true;
            } else {
                baro_fresh = false;
            }
        }
    }

    /* Validate optional GNSS sample freshness and monotonicity */
    bool gnss_pos_fresh = false;
    bool gnss_pos_new = false;
    bool gnss_vel_fresh = false;
    if (gnss != NULL && gnss->pos_valid && !gnss->outage && !gnss->discontinuity_detected &&
        vp_driver_vec3_finite(gnss->pos_ned_m) &&
        vp_safety_timestamp_fresh(now_us, gnss->timestamp_us, nav->config.gnss_timeout_ms)) {
        gnss_pos_fresh = true;
        gnss_vel_fresh = gnss->vel_valid && vp_driver_vec3_finite(gnss->vel_ned_mps);
        if (!nav->has_gnss) {
            gnss_pos_new = true;
        } else if (gnss->timestamp_us != nav->last_gnss_sample_us) {
            uint32_t g_dt = gnss->timestamp_us - nav->last_gnss_sample_us;
            if (g_dt < VP_HALF_U32_RANGE) {
                gnss_pos_new = true;
            } else {
                gnss_pos_fresh = false;
                gnss_vel_fresh = false;
            }
        }
    }

    /* Seed initial vertical/horizontal states on first valid measurements */
    if (baro_is_new) {
        if (!nav->has_baro) {
            nav->state.pos_ned_m[2] = -baro->filtered_rel_alt_m;
            nav->state.vel_ned_mps[2] = -baro->climb_rate_mps;
            nav->last_baro_sample_us = baro->timestamp_us;
        }
        float dt_baro_s = dt_s;
        if (nav->has_baro) {
            uint32_t b_dt_us = baro->timestamp_us - nav->last_baro_sample_us;
            dt_baro_s = clamp_f32((float)b_dt_us * 1e-6f, 0.002f, 0.2f);
            float baro_z_corr_ned = -baro->filtered_rel_alt_m + nav->state.health.baro_bias_est_m;
            float err_z = baro_z_corr_ned - nav->state.pos_ned_m[2];
            float err_vz = (-baro->climb_rate_mps) - nav->state.vel_ned_mps[2];
            float alpha_bz = clamp_f32(nav->config.kp_baro_pos * dt_baro_s, 0.0f, 0.8f);
            float alpha_bv = clamp_f32(nav->config.kp_baro_vel * dt_baro_s, 0.0f, 0.8f);

            nav->state.pos_ned_m[2] += alpha_bz * err_z;
            nav->state.vel_ned_mps[2] += alpha_bv * err_vz;
            nav->state.health.accel_bias_ned_mps2[2] = clamp_f32(
                nav->state.health.accel_bias_ned_mps2[2] - (nav->config.ki_accel_bias * err_vz * dt_baro_s),
                -nav->config.max_accel_bias_mps2,
                nav->config.max_accel_bias_mps2
            );
            nav->last_baro_sample_us = baro->timestamp_us;
        }
        nav->has_baro = true;
        nav->last_baro_ok_us = baro->timestamp_us;
    } else if (baro_fresh) {
        nav->last_baro_ok_us = now_us;
    }

    bool disagree = nav->state.health.sensor_disagreement;
    float baro_gnss_diff = nav->state.health.disagreement_baro_gnss_m;
    float pos_disagree_m = nav->state.health.disagreement_pos_m;
    float vel_disagree_mps = nav->state.health.disagreement_vel_mps;

    if (baro_is_new && nav->has_gnss && gnss_pos_fresh && !gnss_pos_new && gnss != NULL) {
        float corr_baro_z = (-baro->filtered_rel_alt_m) + nav->state.health.baro_bias_est_m;
        baro_gnss_diff = fabsf(corr_baro_z - gnss->pos_ned_m[2]);
        disagree = (baro_gnss_diff > nav->config.max_baro_gnss_disagree_m);
    }

    if (gnss_pos_new) {
        disagree = false;
        baro_gnss_diff = 0.0f;
        pos_disagree_m = 0.0f;
        vel_disagree_mps = 0.0f;
        if (!nav->has_gnss) {
            nav->state.pos_ned_m[0] = gnss->pos_ned_m[0];
            nav->state.pos_ned_m[1] = gnss->pos_ned_m[1];
            if (!nav->has_baro) {
                nav->state.pos_ned_m[2] = gnss->pos_ned_m[2];
            }
            if (gnss_vel_fresh) {
                nav->state.vel_ned_mps[0] = gnss->vel_ned_mps[0];
                nav->state.vel_ned_mps[1] = gnss->vel_ned_mps[1];
                if (!nav->has_baro) {
                    nav->state.vel_ned_mps[2] = gnss->vel_ned_mps[2];
                }
            }
            nav->last_gnss_sample_us = gnss->timestamp_us;
            nav->has_gnss = true;
            nav->last_gnss_ok_us = gnss->timestamp_us;
        } else {
            uint32_t g_dt_us = gnss->timestamp_us - nav->last_gnss_sample_us;
            float dt_gnss_s = clamp_f32((float)g_dt_us * 1e-6f, 0.01f, 0.5f);

            float ex = gnss->pos_ned_m[0] - nav->state.pos_ned_m[0];
            float ey = gnss->pos_ned_m[1] - nav->state.pos_ned_m[1];
            pos_disagree_m = sqrtf((ex * ex) + (ey * ey));
            if (pos_disagree_m > nav->config.max_pos_disagree_m) {
                disagree = true;
            }

            float alpha_gp = clamp_f32(nav->config.kp_gnss_pos * dt_gnss_s, 0.0f, 0.8f);
            nav->state.pos_ned_m[0] += alpha_gp * ex;
            nav->state.pos_ned_m[1] += alpha_gp * ey;

            if (gnss_vel_fresh) {
                float evx = gnss->vel_ned_mps[0] - nav->state.vel_ned_mps[0];
                float evy = gnss->vel_ned_mps[1] - nav->state.vel_ned_mps[1];
                vel_disagree_mps = sqrtf((evx * evx) + (evy * evy));
                if (vel_disagree_mps > nav->config.max_vel_disagree_mps) {
                    disagree = true;
                }
                float alpha_gv = clamp_f32(nav->config.kp_gnss_vel * dt_gnss_s, 0.0f, 0.8f);
                nav->state.vel_ned_mps[0] += alpha_gv * evx;
                nav->state.vel_ned_mps[1] += alpha_gv * evy;
                nav->state.health.accel_bias_ned_mps2[0] = clamp_f32(
                    nav->state.health.accel_bias_ned_mps2[0] - (nav->config.ki_accel_bias * evx * dt_gnss_s),
                    -nav->config.max_accel_bias_mps2,
                    nav->config.max_accel_bias_mps2
                );
                nav->state.health.accel_bias_ned_mps2[1] = clamp_f32(
                    nav->state.health.accel_bias_ned_mps2[1] - (nav->config.ki_accel_bias * evy * dt_gnss_s),
                    -nav->config.max_accel_bias_mps2,
                    nav->config.max_accel_bias_mps2
                );
            }

            /* Slow barometer pressure drift trimming & vertical disagreement check against GNSS */
            if (baro_fresh) {
                float raw_baro_z = -baro->filtered_rel_alt_m;
                float corr_baro_z = raw_baro_z + nav->state.health.baro_bias_est_m;
                baro_gnss_diff = fabsf(corr_baro_z - gnss->pos_ned_m[2]);
                if (baro_gnss_diff > nav->config.max_baro_gnss_disagree_m) {
                    disagree = true;
                } else {
                    float target_bias = gnss->pos_ned_m[2] - raw_baro_z;
                    float alpha_bd = clamp_f32(nav->config.ki_baro_drift * dt_gnss_s, 0.0f, 0.3f);
                    nav->state.health.baro_bias_est_m = clamp_f32(
                        nav->state.health.baro_bias_est_m +
                        alpha_bd * (target_bias - nav->state.health.baro_bias_est_m),
                        -nav->config.max_baro_bias_m,
                        nav->config.max_baro_bias_m
                    );
                }
            } else {
                /* Baro unavailable -> GNSS 3D altitude aids vertical channel cleanly */
                float ez = gnss->pos_ned_m[2] - nav->state.pos_ned_m[2];
                float alpha_gpz = clamp_f32(nav->config.kp_gnss_pos * dt_gnss_s, 0.0f, 0.6f);
                nav->state.pos_ned_m[2] += alpha_gpz * ez;
                if (gnss_vel_fresh) {
                    float evz = gnss->vel_ned_mps[2] - nav->state.vel_ned_mps[2];
                    float alpha_gvz = clamp_f32(nav->config.kp_gnss_vel * dt_gnss_s, 0.0f, 0.6f);
                    nav->state.vel_ned_mps[2] += alpha_gvz * evz;
                }
            }

            nav->last_gnss_sample_us = gnss->timestamp_us;
            nav->last_gnss_ok_us = gnss->timestamp_us;
        }
    } else if (gnss_pos_fresh) {
        nav->last_gnss_ok_us = now_us;
    }

    /* Evaluate outages, validity flags, and mode/health state */
    uint32_t baro_outage_us = nav->has_baro ? (now_us - nav->last_baro_ok_us) : VP_HALF_U32_RANGE;
    bool alt_ok = nav->has_baro &&
                  (baro_fresh || (baro_outage_us < VP_HALF_U32_RANGE &&
                                  baro_outage_us <= (nav->config.vertical_outage_timeout_ms * 1000U)));
    if (!alt_ok && gnss_pos_fresh) {
        alt_ok = true;
    }

    uint32_t gnss_outage_us = nav->has_gnss ? (now_us - nav->last_gnss_ok_us) : VP_HALF_U32_RANGE;
    bool pos_ok = nav->has_gnss &&
                  (gnss_pos_fresh || (gnss_outage_us < VP_HALF_U32_RANGE &&
                                      gnss_outage_us <= (nav->config.gnss_dead_reckon_timeout_ms * 1000U)));
    bool vel_ok = pos_ok;

    nav->has_imu = true;
    nav->last_imu_us = imu->timestamp_us;

    nav->state.timestamp_us = imu->timestamp_us;
    nav->state.altitude_m = -nav->state.pos_ned_m[2];
    nav->state.vertical_vel_mps = -nav->state.vel_ned_mps[2];
    nav->state.pos_valid = pos_ok;
    nav->state.vel_valid = vel_ok;
    nav->state.alt_valid = alt_ok;
    nav->state.baro_fresh = baro_fresh;
    nav->state.gnss_fresh = gnss_pos_fresh;

    nav->state.health.baro_valid = baro_fresh;
    nav->state.health.gnss_pos_valid = gnss_pos_fresh;
    nav->state.health.gnss_vel_valid = gnss_vel_fresh;
    nav->state.health.sensor_disagreement = disagree;
    nav->state.health.disagreement_baro_gnss_m = baro_gnss_diff;
    nav->state.health.disagreement_pos_m = pos_disagree_m;
    nav->state.health.disagreement_vel_mps = vel_disagree_mps;
    if (disagree) {
        nav->state.health.disagree_count++;
    }

    if (!att_healthy) {
        nav->state.health.state = VP_NAV_STATE_DEGRADED_ATTITUDE;
        nav->state.health.healthy = false;
    } else if (!gnss_pos_fresh && !baro_fresh && !alt_ok) {
        nav->state.health.state = VP_NAV_STATE_FAULT;
        nav->state.health.healthy = false;
    } else if (!gnss_pos_fresh) {
        nav->state.health.state = VP_NAV_STATE_DEGRADED_NO_GNSS;
        nav->state.health.healthy = false;
    } else if (!baro_fresh) {
        nav->state.health.state = VP_NAV_STATE_DEGRADED_NO_BARO;
        nav->state.health.healthy = false;
    } else {
        nav->state.health.state = VP_NAV_STATE_HEALTHY;
        nav->state.health.healthy = !disagree;
    }
    nav->state.health.last_error = disagree ? VP_ERR_SAFETY_LOCK : VP_OK;
    nav->state.health.step_count++;

    if (out != NULL) {
        *out = nav->state;
    }
    return VP_OK;
}

bool vp_nav_est_is_healthy(const vp_nav_est_t *nav, uint32_t now_us) {
    if (nav == NULL || !nav->initialized || !nav->state.health.healthy) {
        return false;
    }
    if (!nav->state.attitude_healthy || !nav->state.pos_valid || !nav->state.alt_valid) {
        return false;
    }
    if (nav->state.health.state != VP_NAV_STATE_HEALTHY) {
        return false;
    }
    return vp_safety_timestamp_fresh(now_us, nav->last_imu_us, nav->config.imu_timeout_ms);
}
