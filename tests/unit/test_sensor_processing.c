#include "vp_test.h"
#include "vp_arming.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_imu_driver.h"
#include "vp_imu_proc.h"
#include "vp_lpf.h"
#include "vp_mixer.h"
#include <math.h>
#include <string.h>

static bool safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

static void test_lpf_init_coeffs_step_constant_and_nan(void) {
    vp_lpf_t f;
    float out = 0.0f;

    /* 1. Uninitialized filter fails */
    memset(&f, 0, sizeof(f));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_lpf_apply(&f, 1.0f, &out));

    /* 2. Invalid coefficients & parameters rejected */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_alpha(&f, 0.0f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_alpha(&f, -0.2f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_alpha(&f, 1.1f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_alpha(&f, NAN));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_cutoff(&f, 0.0f, 250.0f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_cutoff(&f, 30.0f, 0.0f));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_init_cutoff(&f, INFINITY, 250.0f));

    /* 3. Constant input invariance & step response (alpha = 0.25) */
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_init_alpha(&f, 0.25f));
    for (int k = 0; k < 10; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply(&f, 5.0f, &out));
        VP_ASSERT_NEAR(5.0f, out, 1e-6);
    }

    /* Step from 5.0 -> 9.0: y[1] = 5 + 0.25*(9-5) = 6.0, y[2] = 6 + 0.25*(9-6) = 6.75 */
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply(&f, 9.0f, &out));
    VP_ASSERT_NEAR(6.0f, out, 1e-6);
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply(&f, 9.0f, &out));
    VP_ASSERT_NEAR(6.75f, out, 1e-6);

    /* 4. NaN / Inf does NOT corrupt filter state */
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_lpf_apply(&f, NAN, &out));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_lpf_apply(&f, INFINITY, &out));
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply(&f, 9.0f, &out));
    VP_ASSERT_NEAR(7.3125f, out, 1e-6);

    /* 5. Cutoff-based dynamic dt & reset */
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_init_cutoff(&f, 20.0f, 250.0f));
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply_dt(&f, 0.0f, 0.004f, &out));
    VP_ASSERT_NEAR(0.0f, out, 1e-6);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_apply_dt(&f, 1.0f, 0.0f, &out));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_lpf_apply_dt(&f, 1.0f, -0.004f, &out));
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply_dt(&f, 10.0f, 0.004f, &out));
    VP_ASSERT_TRUE(out > 2.5f && out < 4.5f);
    vp_lpf_reset(&f);
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf_apply_dt(&f, 10.0f, 0.004f, &out));
    VP_ASSERT_NEAR(10.0f, out, 1e-6);

    /* 6. 3-axis LPF constant & NaN handling */
    vp_lpf3_t f3;
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf3_init_cutoff(&f3, 30.0f, 250.0f));
    const float c[3] = { 1.0f, -2.0f, 3.0f };
    float o3[3] = { 0.0f, 0.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_lpf3_apply(&f3, c, o3));
    VP_ASSERT_NEAR(1.0f, o3[0], 1e-6);
    VP_ASSERT_NEAR(-2.0f, o3[1], 1e-6);
    VP_ASSERT_NEAR(3.0f, o3[2], 1e-6);
    const float bad[3] = { 1.0f, NAN, 3.0f };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_lpf3_apply(&f3, bad, o3));
}

static void test_gyro_bias_calibration_and_edge_cases(void) {
    vp_gyro_cal_t cal;
    vp_gyro_cal_config_t bad_cfg = { 0U, 0.1f, 0.05f, 1.5f, 20U };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_gyro_cal_init(&cal, &bad_cfg));

    vp_gyro_cal_config_t cfg = { 20U, 0.15f, 0.03f, 1.5f, 20U };
    VP_ASSERT_EQ_INT(VP_OK, vp_gyro_cal_init(&cal, &cfg));

    float bias[3] = { 0.0f, 0.0f, 0.0f };
    uint32_t t = 10000U;

    /* 1. Insufficient samples rejected */
    for (uint32_t i = 0U; i < 10U; ++i) {
        t += 4000U;
        vp_imu_sample_t s = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.015f, -0.022f, 0.008f}, true };
        VP_ASSERT_EQ_INT(VP_OK, vp_gyro_cal_add_sample(&cal, t, &s));
    }
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_gyro_cal_finalize(&cal, bias));

    /* 2. Motion during calibration (excess gyro rate & accel deviation) */
    t += 4000U;
    vp_imu_sample_t shake = { t, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.40f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_gyro_cal_add_sample(&cal, t, &shake));
    VP_ASSERT_EQ_INT(VP_GYRO_CAL_FAILED_MOTION, cal.state);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_gyro_cal_finalize(&cal, bias));

    /* Reset and test accel-norm motion rejection */
    vp_gyro_cal_reset(&cal);
    t += 4000U;
    vp_imu_sample_t tilt_move = { t, {0.0f, 0.0f, -15.0f}, {0.01f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_gyro_cal_add_sample(&cal, t, &tilt_move));
    VP_ASSERT_EQ_INT(VP_GYRO_CAL_FAILED_MOTION, cal.state);

    /* 3. Stale & invalid samples rejected */
    vp_gyro_cal_reset(&cal);
    vp_imu_sample_t stale = { 1000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_gyro_cal_add_sample(&cal, 50000U, &stale));
    vp_gyro_cal_reset(&cal);
    vp_imu_sample_t nan_s = { 50000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {NAN, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_gyro_cal_add_sample(&cal, 50000U, &nan_s));

    /* 4. Stationary gyro bias convergence across UINT32_MAX rollover */
    vp_gyro_cal_reset(&cal);
    uint32_t ts = 0xFFFF8AD0U; /* 30,000 us before wrap */
    for (uint32_t i = 0U; i < 40U; ++i) {
        ts += 4000U; /* wraps cleanly past 0 after ~8 samples */
        float dither = ((i % 2U) == 0U) ? 0.002f : -0.002f;
        vp_imu_sample_t s = {
            ts,
            { 0.05f, -0.04f, -VP_GRAVITY_MPS2 },
            { 0.015f + dither, -0.022f - dither, 0.008f + dither },
            true
        };
        VP_ASSERT_EQ_INT(VP_OK, vp_gyro_cal_add_sample(&cal, ts, &s));
    }
    VP_ASSERT_EQ_INT(VP_OK, vp_gyro_cal_finalize(&cal, bias));
    VP_ASSERT_EQ_INT(VP_GYRO_CAL_COMPLETE, cal.state);
    VP_ASSERT_NEAR(0.015f, bias[0], 1e-5);
    VP_ASSERT_NEAR(-0.022f, bias[1], 1e-5);
    VP_ASSERT_NEAR(0.008f, bias[2], 1e-5);
}

static void test_accel_validation_and_sim_imu_processing_pipeline(void) {
    /* 1. Direct accel validator checks */
    vp_accel_validator_t aval;
    const float bias[3] = { 0.1f, -0.1f, 0.0f };
    const float bad_scale[3] = { 1.0f, 0.0f, 1.0f };
    const float scale[3] = { 1.0f, 1.0f, 1.0f };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_accel_validator_init(&aval, bias, bad_scale, 2.0f, 60.0f, 50.0f));
    VP_ASSERT_EQ_INT(VP_OK, vp_accel_validator_init(&aval, bias, scale, 2.0f, 60.0f, 50.0f));

    float aout[3] = { 0.0f, 0.0f, 0.0f };
    const float a_zero[3] = { 0.1f, -0.1f, 0.0f }; /* calibrated norm = 0 < 2.0 */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_accel_validate_and_calibrate(&aval, a_zero, aout));
    const float a_nan[3] = { 0.0f, INFINITY, -9.81f };
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_accel_validate_and_calibrate(&aval, a_nan, aout));
    const float a_ok[3] = { 0.1f, -0.1f, -VP_GRAVITY_MPS2 };
    VP_ASSERT_EQ_INT(VP_OK, vp_accel_validate_and_calibrate(&aval, a_ok, aout));
    VP_ASSERT_NEAR(0.0f, aout[0], 1e-5);
    VP_ASSERT_NEAR(0.0f, aout[1], 1e-5);
    VP_ASSERT_NEAR(-VP_GRAVITY_MPS2, aout[2], 1e-5);

    /* 2. Full M2 simulation IMU driver -> M2-B1 processing -> M1 safety/HAL integration */
    vp_imu_sim_ctx_t isim;
    memset(&isim, 0, sizeof(isim));
    vp_imu_driver_t imu;
    vp_imu_sim_bind(&imu, &isim);
    vp_imu_config_t icfg = { 250U, 160.0f, 35.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&imu, &icfg));

    vp_imu_proc_t proc;
    vp_imu_proc_config_t pcfg = {
        250.0f,
        20.0f,
        30.0f,
        50000U,
        { 0.1f, -0.1f, 0.0f },
        { 1.0f, 1.0f, 1.0f },
        2.0f,
        60.0f,
        50.0f
    };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_init(&proc, &imu, &pcfg));
    const float gbias[3] = { 0.015f, -0.022f, 0.008f };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_set_gyro_bias(&proc, gbias));

    /* Feed calibrated stationary sample across timestamp rollover */
    uint32_t ts = 0xFFFFF060U;
    isim.next_sample = (vp_imu_sample_t){
        ts,
        { 0.1f, -0.1f, -VP_GRAVITY_MPS2 },
        { 0.015f, -0.022f, 0.008f },
        true
    };
    vp_imu_sample_t pout;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, ts, &pout));
    VP_ASSERT_TRUE(pout.valid);
    VP_ASSERT_NEAR(0.0f, pout.gyro_rps[0], 1e-6);
    VP_ASSERT_NEAR(0.0f, pout.gyro_rps[1], 1e-6);
    VP_ASSERT_NEAR(0.0f, pout.gyro_rps[2], 1e-6);

    /* Next step wraps past UINT32_MAX (+4000 us) with dynamic LPF convergence */
    ts += 4000U;
    isim.next_sample.timestamp_us = ts;
    isim.next_sample.gyro_rps[0] = 0.015f + 0.5f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, ts, &pout));
    VP_ASSERT_TRUE(pout.valid);
    VP_ASSERT_TRUE(pout.gyro_rps[0] > 0.15f && pout.gyro_rps[0] < 0.35f);

    /* Stale / duplicate sample rejected cleanly */
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_proc_step(&proc, ts + 2000U, &pout));
    VP_ASSERT_TRUE(!pout.valid);

    /* Connect processed IMU fault to M1 safety & fail-closed HAL */
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_init());
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &safety);

    ts += 4000U;
    isim.next_sample.timestamp_us = ts;
    isim.next_sample.gyro_rps[0] = 0.015f;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_proc_step(&proc, ts, &pout));

    vp_battery_sample_t batt = { ts, 16.0f, 2.0f, 95.0f, true };
    vp_rc_input_t rc = { ts, 0.0f, 0.0f, 0.0f, 0.0f, true };
    vp_gnss_sample_t gnss = { ts, 28.6139, 77.2090, 215.0f, 3U, 12U, 0.9f, true };
    vp_attitude_t att = { ts, 0.0f, 0.0f, 0.0f, true };
    vp_safety_update(&safety, ts, &pout, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&safety));
    vp_safety_set_landed(&safety, false);

    /* Inject invalid IMU data (zero norm accel) -> proc rejects -> M1 safety triggers EMERGENCY_STOP */
    ts += 4000U;
    isim.next_sample.timestamp_us = ts;
    isim.next_sample.accel_mps2[0] = 0.1f;
    isim.next_sample.accel_mps2[1] = -0.1f;
    isim.next_sample.accel_mps2[2] = 0.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_proc_step(&proc, ts, &pout));
    VP_ASSERT_TRUE(!pout.valid);

    vp_safety_fast_check(&safety, ts, &pout, &rc, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, safety.arm_state);
    vp_motor_output_t mix;
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(vp_safety_motors_allowed(&safety), 0.5f, 0.0f, 0.0f, 0.0f, &mix));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(mix.pwm_us));
}

int main(void) {
    test_lpf_init_coeffs_step_constant_and_nan();
    test_gyro_bias_calibration_and_edge_cases();
    test_accel_validation_and_sim_imu_processing_pipeline();
    VP_TEST_SUMMARY("test_sensor_processing");
}
