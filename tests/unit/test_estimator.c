#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_arming.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_imu_driver.h"
#include "vp_imu_proc.h"
#include "vp_mag_driver.h"
#include "vp_quat.h"
#include <math.h>
#include <string.h>

static bool safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

static float wrap_deg_180(float deg) {
    while (deg > 180.0f) {
        deg -= 360.0f;
    }
    while (deg <= -180.0f) {
        deg += 360.0f;
    }
    return deg;
}

static void make_gravity_specific_force(float roll_deg, float pitch_deg, float accel_out[3]) {
    vp_quat_t q;
    (void)vp_quat_from_euler_rad(roll_deg * VP_DEG_TO_RAD_F, pitch_deg * VP_DEG_TO_RAD_F, 0.0f, &q);
    float f_ned[3] = { 0.0f, 0.0f, -VP_GRAVITY_MPS2 };
    (void)vp_quat_rotate_vec_inv(&q, f_ned, accel_out);
}

static void make_mag_body(float roll_deg, float pitch_deg, float yaw_deg, const float mag_ned[3], float mag_out[3]) {
    vp_quat_t q;
    (void)vp_quat_from_euler_rad(
        roll_deg * VP_DEG_TO_RAD_F,
        pitch_deg * VP_DEG_TO_RAD_F,
        yaw_deg * VP_DEG_TO_RAD_F,
        &q
    );
    (void)vp_quat_rotate_vec_inv(&q, mag_ned, mag_out);
}

static void test_quaternion_math_and_conventions(void) {
    vp_quat_t id = vp_quat_identity();
    float norm = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_norm(&id, &norm));
    VP_ASSERT_NEAR(1.0f, norm, 1e-6);

    /* Reject zero-norm, tiny-norm, and NaN quaternions cleanly */
    vp_quat_t zero_q = { 0.0f, 0.0f, 0.0f, 0.0f };
    vp_quat_t out_q;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_quat_normalize(&zero_q, &out_q));
    vp_quat_t nan_q = { 1.0f, NAN, 0.0f, 0.0f };
    VP_ASSERT_TRUE(!vp_quat_is_finite(&nan_q));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_normalize(&nan_q, &out_q));

    /* Non-commutative multiplication and conjugate inverse */
    vp_quat_t qx, qy, qxy, qyx, qx_conj, check_id;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_from_euler_rad(0.5f, 0.0f, 0.0f, &qx));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_from_euler_rad(0.0f, 0.5f, 0.0f, &qy));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_multiply(&qx, &qy, &qxy));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_multiply(&qy, &qx, &qyx));
    VP_ASSERT_TRUE(fabsf(qxy.z - qyx.z) > 1e-3f);
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_conjugate(&qx, &qx_conj));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_multiply(&qx, &qx_conj, &check_id));
    VP_ASSERT_NEAR(1.0f, check_id.w, 1e-6);
    VP_ASSERT_NEAR(0.0f, check_id.x, 1e-6);
    VP_ASSERT_NEAR(0.0f, check_id.y, 1e-6);
    VP_ASSERT_NEAR(0.0f, check_id.z, 1e-6);

    /* Euler round-trip and FRD->NED rotation consistency */
    vp_quat_t q_rpy;
    VP_ASSERT_EQ_INT(
        VP_OK,
        vp_quat_from_euler_rad(25.0f * VP_DEG_TO_RAD_F, -18.0f * VP_DEG_TO_RAD_F, 110.0f * VP_DEG_TO_RAD_F, &q_rpy)
    );
    float r_deg = 0.0f, p_deg = 0.0f, y_deg = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_deg(&q_rpy, &r_deg, &p_deg, &y_deg));
    VP_ASSERT_NEAR(25.0f, r_deg, 1e-3);
    VP_ASSERT_NEAR(-18.0f, p_deg, 1e-3);
    VP_ASSERT_NEAR(110.0f, y_deg, 1e-3);

    /* Rotate Body -> NED -> Body restores original vector */
    float vb[3] = { 1.5f, -0.7f, 2.2f };
    float vn[3], vb_back[3];
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_vec(&q_rpy, vb, vn));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_rotate_vec_inv(&q_rpy, vn, vb_back));
    VP_ASSERT_NEAR(vb[0], vb_back[0], 1e-5);
    VP_ASSERT_NEAR(vb[1], vb_back[1], 1e-5);
    VP_ASSERT_NEAR(vb[2], vb_back[2], 1e-5);

    /* Gimbal lock (+90 deg pitch) remains finite and singularity-free */
    vp_quat_t q_gimbal;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_from_euler_rad(0.2f, 90.0f * VP_DEG_TO_RAD_F, 0.7f, &q_gimbal));
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_to_euler_deg(&q_gimbal, &r_deg, &p_deg, &y_deg));
    VP_ASSERT_TRUE(isfinite(r_deg) && isfinite(p_deg) && isfinite(y_deg));
    VP_ASSERT_NEAR(90.0f, p_deg, 0.05);

    /* Gyro integration invalid dt_s rejected */
    float w0[3] = { 0.1f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_quat_integrate_gyro(&id, w0, 0.0f, &out_q));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_quat_integrate_gyro(&id, w0, NAN, &out_q));
}

static void test_init_reset_and_static_convergence(void) {
    vp_ahrs_t ahrs;
    vp_attitude_t att;
    memset(&ahrs, 0, sizeof(ahrs));

    /* Uninitialized step fails closed */
    vp_imu_sample_t imu = { 4000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_ahrs_step(&ahrs, 4000U, &imu, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);

    /* Invalid configs rejected */
    vp_ahrs_config_t bad_cfg = vp_ahrs_default_config();
    bad_cfg.kp_acc = -1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_ahrs_init(&ahrs, &bad_cfg));
    bad_cfg = vp_ahrs_default_config();
    bad_cfg.accel_gate_min_mps2 = 20.0f;
    bad_cfg.accel_gate_max_mps2 = 10.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_ahrs_init(&ahrs, &bad_cfg));

    /* Static tilted orientation (+20 deg roll, -15 deg pitch) converges cleanly from identity */
    vp_ahrs_config_t cfg = vp_ahrs_default_config();
    cfg.align_on_first_sample = false;
    cfg.kp_acc = 2.0f;
    cfg.ki_acc = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &cfg));

    float acc_tilt[3];
    make_gravity_specific_force(20.0f, -15.0f, acc_tilt);
    uint32_t t = 4000U;
    for (uint32_t i = 0U; i < 600U; ++i) {
        t += 4000U;
        vp_imu_sample_t s = { t, {acc_tilt[0], acc_tilt[1], acc_tilt[2]}, {0.0f, 0.0f, 0.0f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &s, NULL, &att));
    }
    VP_ASSERT_TRUE(att.valid);
    VP_ASSERT_TRUE(vp_ahrs_is_healthy(&ahrs, t));
    VP_ASSERT_EQ_INT(VP_YAW_AUTH_RELATIVE_GYRO, ahrs.health.yaw_authority);
    VP_ASSERT_NEAR(20.0f, att.roll_deg, 0.25);
    VP_ASSERT_NEAR(-15.0f, att.pitch_deg, 0.25);
    float qn = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_quat_norm(&ahrs.q, &qn));
    VP_ASSERT_NEAR(1.0f, qn, 1e-5);

    /* Reset restores UNALIGNED state and identity quaternion */
    vp_ahrs_reset(&ahrs);
    VP_ASSERT_EQ_INT(VP_EST_STATE_UNALIGNED, ahrs.health.state);
    VP_ASSERT_TRUE(!ahrs.attitude.valid);
    VP_ASSERT_NEAR(1.0f, ahrs.q.w, 1e-6);
}

static void test_rotations_constant_rate_noise_and_gyro_bias(void) {
    /* 1. Pure roll (+X), pitch (+Y), and yaw (+Z) constant angular rates */
    vp_ahrs_t ahrs;
    vp_ahrs_config_t cfg = vp_ahrs_default_config();
    cfg.kp_acc = 0.0f; /* Pure gyro propagation test over 0.5 s */
    cfg.ki_acc = 0.0f;
    cfg.kp_mag = 0.0f;
    cfg.ki_mag = 0.0f;

    const float rate_rps = 0.5f; /* ~28.6479 deg/s -> 0.5 s = +14.3239 deg */
    const float expected_deg = (rate_rps * 0.5f) * VP_RAD_TO_DEG_F;

    for (uint32_t axis = 0U; axis < 3U; ++axis) {
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &cfg));
        uint32_t t = 10000U;
        vp_attitude_t att;
        vp_imu_sample_t init_s = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &init_s, NULL, &att));

        for (uint32_t step = 0U; step < 125U; ++step) {
            t += 4000U; /* 125 * 4 ms = 0.500 s */
            vp_imu_sample_t s = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
            s.gyro_rps[axis] = rate_rps;
            VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &s, NULL, &att));
        }
        if (axis == 0U) {
            VP_ASSERT_NEAR(expected_deg, att.roll_deg, 0.05);
            VP_ASSERT_NEAR(0.0f, att.pitch_deg, 0.05);
        } else if (axis == 1U) {
            VP_ASSERT_NEAR(0.0f, att.roll_deg, 0.05);
            VP_ASSERT_NEAR(expected_deg, att.pitch_deg, 0.05);
        } else {
            VP_ASSERT_NEAR(0.0f, att.roll_deg, 0.05);
            VP_ASSERT_NEAR(expected_deg, att.yaw_deg, 0.05);
            VP_ASSERT_EQ_INT(VP_YAW_AUTH_RELATIVE_GYRO, ahrs.health.yaw_authority);
        }
    }

    /* 2. High-frequency noisy accelerometer keeps tilt estimate tightly bounded */
    cfg = vp_ahrs_default_config();
    cfg.kp_acc = 1.0f;
    cfg.ki_acc = 0.02f;
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &cfg));
    uint32_t t = 4000U;
    vp_attitude_t att;
    vp_imu_sample_t s0 = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &s0, NULL, &att));

    for (uint32_t i = 0U; i < 500U; ++i) {
        t += 4000U;
        float n = ((i % 2U) == 0U) ? 1.2f : -1.2f;
        vp_imu_sample_t noisy = { t, {n, -n, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &noisy, NULL, &att));
    }
    VP_ASSERT_TRUE(fabsf(att.roll_deg) < 0.5f);
    VP_ASSERT_TRUE(fabsf(att.pitch_deg) < 0.5f);

    /* 3. Gyroscope bias convergence via integral feedback */
    cfg.kp_acc = 2.0f;
    cfg.ki_acc = 0.5f;
    cfg.kp_mag = 1.5f;
    cfg.ki_mag = 0.4f;
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &cfg));

    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    t = 4000U;
    vp_mag_sample_t mag_lvl = { t, {24.0f, 0.0f, 40.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &s0, &mag_lvl, &att));

    /* Stationary vehicle with constant uncalibrated gyro bias */
    for (uint32_t i = 0U; i < 2000U; ++i) {
        t += 4000U;
        vp_imu_sample_t biased = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.04f, -0.03f, 0.02f}, true };
        mag_lvl.timestamp_us = t;
        mag_lvl.field_ut[0] = mag_ned[0];
        mag_lvl.field_ut[1] = mag_ned[1];
        mag_lvl.field_ut[2] = mag_ned[2];
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &biased, &mag_lvl, &att));
    }
    VP_ASSERT_NEAR(0.04f, ahrs.gyro_bias_est_rps[0], 0.005);
    VP_ASSERT_NEAR(-0.03f, ahrs.gyro_bias_est_rps[1], 0.005);
    VP_ASSERT_NEAR(0.02f, ahrs.gyro_bias_est_rps[2], 0.005);
    VP_ASSERT_NEAR(0.0f, att.roll_deg, 0.3);
    VP_ASSERT_NEAR(0.0f, att.pitch_deg, 0.3);
    VP_ASSERT_NEAR(0.0f, wrap_deg_180(att.yaw_deg), 0.5);
}

static void test_timestamps_rollover_and_sensor_dropouts(void) {
    vp_ahrs_t ahrs;
    vp_ahrs_config_t cfg = vp_ahrs_default_config();
    cfg.accel_outage_timeout_ms = 20U; /* 5 ticks @ 250 Hz */
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &cfg));

    /* 1. Timestamp rollover across UINT32_MAX */
    uint32_t t = 0xFFFFE000U;
    vp_attitude_t att;
    for (uint32_t i = 0U; i < 6U; ++i) {
        vp_imu_sample_t s = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.25f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &s, NULL, &att));
        t += 4000U; /* wraps cleanly across 2^32 */
    }
    VP_ASSERT_TRUE(att.valid);
    VP_ASSERT_TRUE(vp_ahrs_is_healthy(&ahrs, t - 4000U));
    /* 5 intervals of 4 ms = 0.020 s @ 0.25 rad/s = 0.2865 deg */
    VP_ASSERT_NEAR(0.2865f, att.yaw_deg, 0.02);

    /* 2. Duplicate timestamp rejected cleanly without advancing last_imu_us */
    uint32_t prev_t = ahrs.health.last_imu_us;
    vp_imu_sample_t dup = { prev_t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_ahrs_step(&ahrs, prev_t, &dup, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);
    VP_ASSERT_EQ_INT(VP_EST_STATE_FAULT, ahrs.health.state);

    /* Next valid sample on schedule recovers */
    t = prev_t + 4000U;
    vp_imu_sample_t ok = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &ok, NULL, &att));
    VP_ASSERT_TRUE(att.valid);

    /* 3. Stale IMU and excessive future lead rejected */
    vp_imu_sample_t stale = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_ahrs_step(&ahrs, t + 25000U, &stale, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);

    vp_imu_sample_t future_bad = { t + 20000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_ahrs_step(&ahrs, t + 4000U, &future_bad, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);

    /* 4. NaN / Inf rejects without corrupting quaternion state */
    vp_quat_t q_before = ahrs.q;
    vp_imu_sample_t nan_gyro = { t + 4000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {NAN, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_ahrs_step(&ahrs, t + 4000U, &nan_gyro, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);
    VP_ASSERT_NEAR(q_before.w, ahrs.q.w, 1e-6);

    vp_imu_sample_t inf_acc = { t + 4000U, {INFINITY, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_ahrs_step(&ahrs, t + 4000U, &inf_acc, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);

    /* 5. Excessive time gap (> max_dt_us) faults until explicit reset */
    t += 80000U;
    vp_imu_sample_t gap = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_ahrs_step(&ahrs, t, &gap, NULL, &att));
    VP_ASSERT_EQ_INT(VP_EST_STATE_FAULT, ahrs.health.state);
    vp_ahrs_reset(&ahrs);

    /* 6. Accel dropout: degraded gyro-only propagation inside timeout, fault beyond timeout */
    t = 4000U;
    vp_imu_sample_t clean = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &clean, NULL, &att));

    for (uint32_t i = 0U; i < 4U; ++i) {
        t += 4000U; /* 4..16 ms <= 20 ms timeout */
        vp_imu_sample_t drop_acc = { t, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &drop_acc, NULL, &att));
        VP_ASSERT_EQ_INT(VP_EST_STATE_DEGRADED, ahrs.health.state);
        VP_ASSERT_TRUE(!ahrs.health.healthy);
        VP_ASSERT_TRUE(!ahrs.health.accel_correction_active);
        VP_ASSERT_TRUE(att.valid);
    }
    /* Past 20 ms outage -> FAULT */
    t += 8000U;
    vp_imu_sample_t drop_late = { t, {0.0f, 0.0f, 0.0f}, {0.5f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_ahrs_step(&ahrs, t, &drop_late, NULL, &att));
    VP_ASSERT_EQ_INT(VP_EST_STATE_FAULT, ahrs.health.state);
    VP_ASSERT_TRUE(!att.valid);
}

static void test_mag_disturbance_imu_proc_and_safety_integration(void) {
    /* Integrate M2-B1 vp_imu_proc (vp_imu_sim) + M2 vp_mag_sim + M2-B2 vp_ahrs + M1 safety */
    vp_imu_sim_ctx_t imu_sim;
    vp_mag_sim_ctx_t mag_sim;
    memset(&imu_sim, 0, sizeof(imu_sim));
    memset(&mag_sim, 0, sizeof(mag_sim));

    vp_imu_driver_t imu_drv;
    vp_mag_driver_t mag_drv;
    vp_imu_sim_bind(&imu_drv, &imu_sim);
    vp_mag_sim_bind(&mag_drv, &mag_sim);

    vp_imu_config_t imu_cfg = { 250U, 160.0f, 35.0f };
    vp_mag_config_t mag_cfg = { 50U, 20.0f, 80.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&imu_drv, &imu_cfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_mag_init(&mag_drv, &mag_cfg));

    vp_imu_proc_t proc;
    vp_imu_proc_config_t proc_cfg = {
        250.0f, 30.0f, 40.0f, 50000U,
        {0.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f},
        2.0f, 60.0f, 50.0f
    };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_init(&proc, &imu_drv, &proc_cfg));

    vp_ahrs_t ahrs;
    vp_ahrs_config_t ahrs_cfg = vp_ahrs_default_config();
    ahrs_cfg.kp_mag = 2.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_init(&ahrs, &ahrs_cfg));

    /* Initialize yaw off by +35 deg (aligned at +35 deg, then mag pulls toward 0 deg) */
    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    uint32_t t = 4000U;
    imu_sim.next_sample.timestamp_us = t;
    imu_sim.next_sample.accel_mps2[2] = -VP_GRAVITY_MPS2;
    imu_sim.next_sample.valid = true;

    vp_imu_sample_t proc_imu;
    vp_attitude_t att;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, t, &proc_imu));
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &proc_imu, NULL, &att));
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_set_attitude_euler_deg(&ahrs, 0.0f, 0.0f, 35.0f));

    /* Valid mag reading corrects drifted yaw back toward 0 deg (600 steps = 2.4 s) */
    vp_mag_sample_t mag_s;
    for (uint32_t i = 0U; i < 600U; ++i) {
        t += 4000U;
        imu_sim.next_sample.timestamp_us = t;
        mag_sim.next_sample.timestamp_us = t;
        make_mag_body(0.0f, 0.0f, 0.0f, mag_ned, mag_sim.next_sample.field_ut);
        mag_sim.next_sample.valid = true;

        VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, t, &proc_imu));
        VP_ASSERT_EQ_INT(VP_OK, vp_mag_read(&mag_drv, t, &mag_s));
        VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &proc_imu, &mag_s, &att));
    }
    VP_ASSERT_EQ_INT(VP_YAW_AUTH_MAG_FUSED, ahrs.health.yaw_authority);
    VP_ASSERT_TRUE(ahrs.health.mag_correction_active);
    VP_ASSERT_NEAR(0.0f, wrap_deg_180(att.yaw_deg), 1.0);
    VP_ASSERT_NEAR(0.0f, att.roll_deg, 0.2);

    /* Magnetometer iron disturbance (220 uT spike) rejected cleanly without corrupting yaw/tilt */
    vp_mag_sample_t iron_spike = { t + 4000U, {220.0f, -80.0f, 40.0f}, true };
    t += 4000U;
    imu_sim.next_sample.timestamp_us = t;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, t, &proc_imu));
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&ahrs, t, &proc_imu, &iron_spike, &att));
    VP_ASSERT_TRUE(ahrs.health.mag_disturbed);
    VP_ASSERT_TRUE(!ahrs.health.mag_correction_active);
    VP_ASSERT_EQ_INT(VP_YAW_AUTH_RELATIVE_GYRO, ahrs.health.yaw_authority);
    VP_ASSERT_TRUE(ahrs.health.healthy);
    VP_ASSERT_NEAR(0.0f, wrap_deg_180(att.yaw_deg), 1.0);
    VP_ASSERT_NEAR(0.0f, att.roll_deg, 0.2);

    /* Wire AHRS attitude into M1 safety + HAL motor authorization */
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_init());
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &safety);

    vp_battery_sample_t batt = { t, 15.8f, 3.0f, 85.0f, true };
    vp_rc_input_t rc = { t, 0.0f, 0.0f, 0.0f, 0.0f, true };
    vp_gnss_sample_t gnss = { t, 13.0, 80.0, 100.0f, 3U, 10U, 1.0f, true };

    vp_safety_update(&safety, t, &proc_imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&safety));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, safety.arm_state);

    uint16_t cmd[VP_MOTOR_COUNT] = { 1250U, 1250U, 1250U, 1250U };
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_write_us(cmd));

    /* Inject IMU NaN -> proc rejects -> AHRS fails closed -> M1 safety triggers E-STOP + PWM lockout */
    t += 4000U;
    imu_sim.next_sample.timestamp_us = t;
    imu_sim.next_sample.gyro_rps[0] = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_proc_step(&proc, t, &proc_imu));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_ahrs_step(&ahrs, t, &proc_imu, NULL, &att));
    VP_ASSERT_TRUE(!att.valid);
    VP_ASSERT_TRUE(!vp_ahrs_is_healthy(&ahrs, t));

    vp_safety_fast_check(&safety, t, &proc_imu, &rc, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(cmd));
    uint16_t motors_out[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(motors_out);
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors_out[m]);
    }
}

int main(void) {
    test_quaternion_math_and_conventions();
    test_init_reset_and_static_convergence();
    test_rotations_constant_rate_noise_and_gyro_bias();
    test_timestamps_rollover_and_sensor_dropouts();
    test_mag_disturbance_imu_proc_and_safety_integration();
    VP_TEST_SUMMARY("test_estimator");
}
