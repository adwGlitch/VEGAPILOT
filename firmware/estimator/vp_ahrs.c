#include "vp_ahrs.h"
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

static bool config_is_valid(const vp_ahrs_config_t *cfg) {
    if (cfg == NULL || cfg->max_dt_us == 0U || cfg->imu_timeout_ms == 0U || cfg->mag_timeout_ms == 0U) {
        return false;
    }
    if (!isfinite(cfg->kp_acc) || !isfinite(cfg->ki_acc) ||
        !isfinite(cfg->kp_mag) || !isfinite(cfg->ki_mag) ||
        !isfinite(cfg->accel_gate_min_mps2) || !isfinite(cfg->accel_gate_max_mps2) ||
        !isfinite(cfg->mag_min_ut) || !isfinite(cfg->mag_max_ut) ||
        !isfinite(cfg->mag_min_horiz_ut) || !isfinite(cfg->max_bias_rps)) {
        return false;
    }
    if (cfg->kp_acc < 0.0f || cfg->ki_acc < 0.0f || cfg->kp_mag < 0.0f || cfg->ki_mag < 0.0f) {
        return false;
    }
    if (cfg->accel_gate_min_mps2 <= 0.0f || cfg->accel_gate_max_mps2 <= cfg->accel_gate_min_mps2) {
        return false;
    }
    if (cfg->mag_min_ut <= 0.0f || cfg->mag_max_ut <= cfg->mag_min_ut || cfg->mag_min_horiz_ut <= 0.0f) {
        return false;
    }
    if (cfg->max_bias_rps <= 0.0f) {
        return false;
    }
    return true;
}

static vp_status_t ahrs_fault(vp_ahrs_t *est, vp_status_t err, vp_attitude_t *att_out) {
    if (att_out != NULL) {
        memset(att_out, 0, sizeof(*att_out));
    }
    if (est != NULL) {
        est->attitude.valid = false;
        est->health.healthy = false;
        est->health.gravity_referenced = false;
        est->health.accel_correction_active = false;
        est->health.mag_correction_active = false;
        est->health.state = VP_EST_STATE_FAULT;
        est->health.yaw_authority = VP_YAW_AUTH_NONE;
        est->health.last_error = err;
        est->health.fault_count++;
    }
    return err;
}

static bool mag_sample_usable(
    const vp_ahrs_t *est,
    uint32_t now_us,
    const vp_mag_sample_t *mag,
    float m_unit[3],
    bool *out_disturbed
) {
    *out_disturbed = false;
    if (mag == NULL || !mag->valid) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, mag->timestamp_us, est->config.mag_timeout_ms)) {
        *out_disturbed = true;
        return false;
    }
    if (!vp_driver_vec3_finite(mag->field_ut)) {
        *out_disturbed = true;
        return false;
    }
    float mx = mag->field_ut[0];
    float my = mag->field_ut[1];
    float mz = mag->field_ut[2];
    float norm = sqrtf((mx * mx) + (my * my) + (mz * mz));
    if (!isfinite(norm) || norm < est->config.mag_min_ut || norm > est->config.mag_max_ut) {
        *out_disturbed = true;
        return false;
    }
    float inv_n = 1.0f / norm;
    m_unit[0] = mx * inv_n;
    m_unit[1] = my * inv_n;
    m_unit[2] = mz * inv_n;
    return true;
}

static vp_status_t align_from_accel_and_optional_mag(
    vp_ahrs_t *est,
    const float acc_mps2[3],
    const float *mag_ut_or_null,
    bool mag_ok,
    bool *out_used_mag
) {
    *out_used_mag = false;
    /* Specific force is -g when stationary; gravity vector in Body FRD is g_b = -acc */
    float gx = -acc_mps2[0];
    float gy = -acc_mps2[1];
    float gz = -acc_mps2[2];

    float roll = atan2f(gy, gz);
    float pitch = atan2f(-gx, sqrtf((gy * gy) + (gz * gz)));
    float yaw = 0.0f;

    if (mag_ok && mag_ut_or_null != NULL) {
        float cr = cosf(roll);
        float sr = sinf(roll);
        float cp = cosf(pitch);
        float sp = sinf(pitch);
        float mx = mag_ut_or_null[0];
        float my = mag_ut_or_null[1];
        float mz = mag_ut_or_null[2];

        float hx = (mx * cp) + (my * sr * sp) + (mz * cr * sp);
        float hy = (my * cr) - (mz * sr);
        float h_horiz = sqrtf((hx * hx) + (hy * hy));
        if (isfinite(h_horiz) && h_horiz >= est->config.mag_min_horiz_ut) {
            yaw = atan2f(-hy, hx);
            *out_used_mag = true;
        }
    }

    return vp_quat_from_euler_rad(roll, pitch, yaw, &est->q);
}

vp_ahrs_config_t vp_ahrs_default_config(void) {
    vp_ahrs_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.kp_acc = 1.2f;
    cfg.ki_acc = 0.05f;
    cfg.kp_mag = 0.8f;
    cfg.ki_mag = 0.01f;
    cfg.accel_gate_min_mps2 = 0.5f * VP_GRAVITY_MPS2;
    cfg.accel_gate_max_mps2 = 1.5f * VP_GRAVITY_MPS2;
    cfg.mag_min_ut = 20.0f;
    cfg.mag_max_ut = 80.0f;
    cfg.mag_min_horiz_ut = 5.0f;
    cfg.max_bias_rps = 0.25f;
    cfg.max_dt_us = 50000U;
    cfg.imu_timeout_ms = VP_IMU_TIMEOUT_MS;
    cfg.mag_timeout_ms = 200U;
    cfg.accel_outage_timeout_ms = 500U;
    cfg.align_on_first_sample = true;
    return cfg;
}

vp_status_t vp_ahrs_init(vp_ahrs_t *est, const vp_ahrs_config_t *cfg) {
    if (est == NULL || !config_is_valid(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(est, 0, sizeof(*est));
    est->config = *cfg;
    est->q = vp_quat_identity();
    est->health.state = VP_EST_STATE_UNALIGNED;
    est->health.yaw_authority = VP_YAW_AUTH_NONE;
    est->health.last_error = VP_OK;
    est->initialized = true;
    return VP_OK;
}

void vp_ahrs_reset(vp_ahrs_t *est) {
    if (est == NULL || !est->initialized) {
        return;
    }
    vp_ahrs_config_t saved = est->config;
    memset(est, 0, sizeof(*est));
    est->config = saved;
    est->q = vp_quat_identity();
    est->health.state = VP_EST_STATE_UNALIGNED;
    est->health.yaw_authority = VP_YAW_AUTH_NONE;
    est->health.last_error = VP_OK;
    est->initialized = true;
}

vp_status_t vp_ahrs_set_attitude_euler_deg(vp_ahrs_t *est, float roll_deg, float pitch_deg, float yaw_deg) {
    if (est == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    if (!est->initialized) {
        return VP_ERR_STATE;
    }
    vp_quat_t q;
    vp_status_t st = vp_quat_from_euler_rad(
        roll_deg * VP_DEG_TO_RAD_F,
        pitch_deg * VP_DEG_TO_RAD_F,
        yaw_deg * VP_DEG_TO_RAD_F,
        &q
    );
    if (st != VP_OK) {
        return st;
    }
    est->q = q;
    return VP_OK;
}

vp_status_t vp_ahrs_step(
    vp_ahrs_t *est,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_mag_sample_t *mag,
    vp_attitude_t *att_out
) {
    if (att_out != NULL) {
        memset(att_out, 0, sizeof(*att_out));
    }
    if (est == NULL || !est->initialized) {
        return (est == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (imu == NULL || !imu->valid) {
        return ahrs_fault(est, (imu == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE, att_out);
    }
    if (!vp_safety_timestamp_fresh(now_us, imu->timestamp_us, est->config.imu_timeout_ms)) {
        return ahrs_fault(est, VP_ERR_TIMEOUT, att_out);
    }
    if (!vp_driver_vec3_finite(imu->gyro_rps) || !vp_driver_vec3_finite(imu->accel_mps2)) {
        return ahrs_fault(est, VP_ERR_NAN, att_out);
    }

    /* Check timestamp ordering and excessive-gap threshold when prior IMU sample exists */
    float dt_s = 0.0f;
    if (est->has_imu_sample) {
        uint32_t dt_us = imu->timestamp_us - est->health.last_imu_us;
        if (dt_us == 0U || dt_us >= VP_HALF_U32_RANGE || dt_us > est->config.max_dt_us) {
            return ahrs_fault(est, VP_ERR_TIMEOUT, att_out);
        }
        dt_s = (float)dt_us * 1e-6f;
    }

    float ax = imu->accel_mps2[0];
    float ay = imu->accel_mps2[1];
    float az = imu->accel_mps2[2];
    float acc_norm = sqrtf((ax * ax) + (ay * ay) + (az * az));
    bool accel_ok = isfinite(acc_norm) &&
                    (acc_norm >= est->config.accel_gate_min_mps2) &&
                    (acc_norm <= est->config.accel_gate_max_mps2);

    float m_unit[3] = { 0.0f, 0.0f, 0.0f };
    bool mag_disturbed = false;
    bool mag_ok = mag_sample_usable(est, now_us, mag, m_unit, &mag_disturbed);
    if (mag != NULL && !mag_ok) {
        est->health.mag_rejected_count++;
    }

    /* First valid sample handling */
    if (!est->has_imu_sample) {
        if (!accel_ok) {
            est->health.accel_rejected_count++;
            est->health.mag_disturbed = mag_disturbed;
            return ahrs_fault(est, VP_ERR_STATE, att_out);
        }

        bool used_mag = false;
        if (est->config.align_on_first_sample) {
            vp_status_t st = align_from_accel_and_optional_mag(
                est, imu->accel_mps2, (mag_ok ? mag->field_ut : NULL), mag_ok, &used_mag
            );
            if (st != VP_OK) {
                return ahrs_fault(est, st, att_out);
            }
        }

        float r_deg = 0.0f;
        float p_deg = 0.0f;
        float y_deg = 0.0f;
        vp_status_t st = vp_quat_to_euler_deg(&est->q, &r_deg, &p_deg, &y_deg);
        if (st != VP_OK) {
            return ahrs_fault(est, st, att_out);
        }

        est->has_imu_sample = true;
        est->has_accel_ref = true;
        est->has_mag_ref = used_mag;
        est->health.last_imu_us = imu->timestamp_us;
        est->health.last_accel_ok_us = imu->timestamp_us;
        if (used_mag) {
            est->health.last_mag_ok_us = mag->timestamp_us;
        }
        est->health.healthy = true;
        est->health.gravity_referenced = true;
        est->health.accel_correction_active = true;
        est->health.mag_correction_active = used_mag;
        est->health.mag_disturbed = mag_disturbed;
        est->health.state = VP_EST_STATE_HEALTHY;
        est->health.yaw_authority = used_mag ? VP_YAW_AUTH_MAG_FUSED : VP_YAW_AUTH_RELATIVE_GYRO;
        est->health.last_error = VP_OK;
        est->health.step_count++;

        est->attitude.timestamp_us = imu->timestamp_us;
        est->attitude.roll_deg = r_deg;
        est->attitude.pitch_deg = p_deg;
        est->attitude.yaw_deg = y_deg;
        est->attitude.valid = true;
        if (att_out != NULL) {
            *att_out = est->attitude;
        }
        return VP_OK;
    }

    /* Check unit quaternion integrity before applying corrections */
    vp_quat_t q_curr;
    if (vp_quat_normalize(&est->q, &q_curr) != VP_OK) {
        return ahrs_fault(est, VP_ERR_STATE, att_out);
    }

    float err_acc[3] = { 0.0f, 0.0f, 0.0f };
    if (accel_ok) {
        /* Measured gravity direction in Body FRD: g_b = -a / ||a|| */
        float inv_a = 1.0f / acc_norm;
        float gx_meas = -ax * inv_a;
        float gy_meas = -ay * inv_a;
        float gz_meas = -az * inv_a;

        /* Estimated gravity direction in Body FRD: v_b = R(q)^T * [0, 0, 1]^T */
        float vx_est = 2.0f * ((q_curr.x * q_curr.z) - (q_curr.w * q_curr.y));
        float vy_est = 2.0f * ((q_curr.y * q_curr.z) + (q_curr.w * q_curr.x));
        float vz_est = 1.0f - 2.0f * ((q_curr.x * q_curr.x) + (q_curr.y * q_curr.y));

        err_acc[0] = (gy_meas * vz_est) - (gz_meas * vy_est);
        err_acc[1] = (gz_meas * vx_est) - (gx_meas * vz_est);
        err_acc[2] = (gx_meas * vy_est) - (gy_meas * vx_est);

        est->has_accel_ref = true;
        est->health.last_accel_ok_us = imu->timestamp_us;
    } else {
        est->health.accel_rejected_count++;
        uint32_t acc_age_us = imu->timestamp_us - est->health.last_accel_ok_us;
        if (!est->has_accel_ref || acc_age_us >= VP_HALF_U32_RANGE ||
            acc_age_us > (est->config.accel_outage_timeout_ms * 1000U)) {
            est->health.mag_disturbed = mag_disturbed;
            return ahrs_fault(est, VP_ERR_TIMEOUT, att_out);
        }
    }

    float err_mag[3] = { 0.0f, 0.0f, 0.0f };
    bool mag_used = false;
    if (mag_ok) {
        float h_ned[3];
        if (vp_quat_rotate_vec(&q_curr, m_unit, h_ned) == VP_OK) {
            float h_horiz_unit = sqrtf((h_ned[0] * h_ned[0]) + (h_ned[1] * h_ned[1]));
            float norm_mag_ut = sqrtf(
                (mag->field_ut[0] * mag->field_ut[0]) +
                (mag->field_ut[1] * mag->field_ut[1]) +
                (mag->field_ut[2] * mag->field_ut[2])
            );
            /* Decoupled heading-only correction around NED Down axis avoids magnetic dip corrupting tilt */
            if ((h_horiz_unit * norm_mag_ut) >= est->config.mag_min_horiz_ut) {
                float yaw_err_rad = atan2f(-h_ned[1], h_ned[0]);
                float err_ned[3] = { 0.0f, 0.0f, yaw_err_rad };
                if (vp_quat_rotate_vec_inv(&q_curr, err_ned, err_mag) == VP_OK &&
                    vp_driver_vec3_finite(err_mag)) {
                    mag_used = true;
                    est->has_mag_ref = true;
                    est->health.last_mag_ok_us = mag->timestamp_us;
                }
            } else {
                mag_disturbed = true;
                est->health.mag_rejected_count++;
            }
        }
    }

    /* Update integral gyro-bias feedback safely (never driven by invalid/rejected sensors) */
    float omega_corr[3];
    for (uint32_t i = 0U; i < 3U; ++i) {
        float int_rate = (accel_ok ? (est->config.ki_acc * err_acc[i]) : 0.0f) +
                         (mag_used ? (est->config.ki_mag * err_mag[i]) : 0.0f);
        float next_int = clamp_f32(
            est->integral_err_rps[i] + (int_rate * dt_s),
            -est->config.max_bias_rps,
            est->config.max_bias_rps
        );
        if (!isfinite(next_int)) {
            return ahrs_fault(est, VP_ERR_NAN, att_out);
        }
        est->integral_err_rps[i] = next_int;
        est->gyro_bias_est_rps[i] = -next_int;

        float prop = (accel_ok ? (est->config.kp_acc * err_acc[i]) : 0.0f) +
                     (mag_used ? (est->config.kp_mag * err_mag[i]) : 0.0f);
        omega_corr[i] = imu->gyro_rps[i] + prop + next_int;
    }

    vp_quat_t q_next;
    vp_status_t st = vp_quat_integrate_gyro(&q_curr, omega_corr, dt_s, &q_next);
    if (st != VP_OK) {
        return ahrs_fault(est, st, att_out);
    }

    float r_deg = 0.0f;
    float p_deg = 0.0f;
    float y_deg = 0.0f;
    st = vp_quat_to_euler_deg(&q_next, &r_deg, &p_deg, &y_deg);
    if (st != VP_OK) {
        return ahrs_fault(est, st, att_out);
    }

    est->q = q_next;
    est->health.last_imu_us = imu->timestamp_us;
    est->health.accel_correction_active = accel_ok;
    est->health.gravity_referenced = accel_ok;
    est->health.mag_correction_active = mag_used;
    est->health.mag_disturbed = mag_disturbed;
    est->health.healthy = accel_ok;
    est->health.state = accel_ok ? VP_EST_STATE_HEALTHY : VP_EST_STATE_DEGRADED;
    est->health.yaw_authority = mag_used ? VP_YAW_AUTH_MAG_FUSED : VP_YAW_AUTH_RELATIVE_GYRO;
    est->health.last_error = VP_OK;
    est->health.step_count++;

    est->attitude.timestamp_us = imu->timestamp_us;
    est->attitude.roll_deg = r_deg;
    est->attitude.pitch_deg = p_deg;
    est->attitude.yaw_deg = y_deg;
    est->attitude.valid = true;

    if (att_out != NULL) {
        *att_out = est->attitude;
    }
    return VP_OK;
}

bool vp_ahrs_is_healthy(const vp_ahrs_t *est, uint32_t now_us) {
    if (est == NULL || !est->initialized || !est->attitude.valid || !est->health.healthy) {
        return false;
    }
    if (est->health.state != VP_EST_STATE_HEALTHY) {
        return false;
    }
    return vp_safety_timestamp_fresh(now_us, est->health.last_imu_us, est->config.imu_timeout_ms);
}
