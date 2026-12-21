#include "vp_test.h"
#include "vp_arming.h"
#include "vp_baro_driver.h"
#include "vp_gnss_driver.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_driver.h"
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_rc_driver.h"
#include <math.h>
#include <string.h>

static bool test_safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

static void test_imu_lifecycle_calib_and_faults(void) {
    vp_imu_sim_ctx_t sim;
    memset(&sim, 0, sizeof(sim));
    vp_imu_driver_t imu;
    vp_imu_sim_bind(&imu, &sim);

    vp_imu_config_t bad_cfg = { 0U, 100.0f, 35.0f };
    vp_imu_config_t cfg = { 250U, 160.0f, 35.0f };
    vp_imu_sample_t out;

    /* Read before init fails */
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_read(&imu, 10000U, &out));
    VP_ASSERT_EQ_INT(VP_DRV_ERR_NOT_INIT, imu.meta.last_error);
    VP_ASSERT_TRUE(!out.valid);

    /* Invalid config & fail_init */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_init(&imu, &bad_cfg));
    sim.fail_init = true;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_init(&imu, &cfg));
    VP_ASSERT_EQ_INT(VP_DRV_ERR_INIT_FAIL, imu.meta.last_error);

    /* Valid init & calibration */
    sim.fail_init = false;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&imu, &cfg));
    vp_imu_calib_t bad_cal = { {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 1.0f}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_set_calibration(&imu, &bad_cal));

    vp_imu_calib_t cal = { {0.1f, -0.2f, 0.0f}, {1.0f, 1.0f, 1.0f}, {0.01f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_set_calibration(&imu, &cal));

    /* Nominal calibrated read */
    sim.next_sample.timestamp_us = 100000U;
    sim.next_sample.accel_mps2[0] = 0.1f;
    sim.next_sample.accel_mps2[1] = -0.2f;
    sim.next_sample.accel_mps2[2] = -9.81f;
    sim.next_sample.gyro_rps[0] = 0.01f;
    sim.next_sample.gyro_rps[1] = 0.05f;
    sim.next_sample.gyro_rps[2] = -0.02f;
    sim.next_sample.valid = true;

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_read(&imu, 102000U, &out));
    VP_ASSERT_TRUE(out.valid);
    VP_ASSERT_NEAR(0.0f, out.accel_mps2[0], 1e-5);
    VP_ASSERT_NEAR(0.0f, out.accel_mps2[1], 1e-5);
    VP_ASSERT_NEAR(0.0f, out.gyro_rps[0], 1e-5);
    VP_ASSERT_TRUE(vp_imu_is_healthy(&imu, 105000U));

    /* Stale check via driver health */
    VP_ASSERT_TRUE(!vp_imu_is_healthy(&imu, 125000U));

    /* Timestamp rollover across UINT32_MAX */
    sim.next_sample.timestamp_us = 0xFFFFF060U; /* 4000 us before wrap */
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_read(&imu, 2000U, &out));
    VP_ASSERT_TRUE(out.valid);
    VP_ASSERT_TRUE(vp_imu_is_healthy(&imu, 4000U));

    /* Excessive future timestamp rejected */
    sim.next_sample.timestamp_us = 15000U;
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_imu_read(&imu, 5000U, &out));
    VP_ASSERT_TRUE(!out.valid);

    /* NaN rejection */
    sim.next_sample.timestamp_us = 20000U;
    sim.next_sample.accel_mps2[0] = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_imu_read(&imu, 20000U, &out));
    VP_ASSERT_TRUE(!out.valid);
    VP_ASSERT_EQ_INT(VP_DRV_ERR_NAN_INF, imu.meta.last_error);

    /* Out-of-range rejection */
    sim.next_sample.accel_mps2[0] = 500.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_imu_read(&imu, 20000U, &out));
    VP_ASSERT_TRUE(!out.valid);
    VP_ASSERT_EQ_INT(VP_DRV_ERR_RANGE, imu.meta.last_error);

    /* Disconnect after 3 consecutive comm errors */
    sim.next_sample.accel_mps2[0] = 0.0f;
    sim.inject_err = VP_DRV_ERR_COMM;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_read(&imu, 24000U, &out));
    VP_ASSERT_EQ_INT(VP_DRV_STATE_DISCONNECTED, imu.meta.state); /* already 2 prior errors -> 3rd */

    /* Recovery on valid read */
    sim.inject_err = VP_DRV_ERR_NONE;
    sim.next_sample.timestamp_us = 28000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_read(&imu, 28000U, &out));
    VP_ASSERT_EQ_INT(VP_DRV_STATE_READY, imu.meta.state);
}

static void test_baro_and_mag_drivers(void) {
    /* Barometer */
    vp_baro_sim_ctx_t bsim;
    memset(&bsim, 0, sizeof(bsim));
    vp_baro_driver_t baro;
    vp_baro_sim_bind(&baro, &bsim);

    vp_baro_config_t bcfg = { 50U, 101325.0f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_init(&baro, &bcfg));

    bsim.next_sample.timestamp_us = 50000U;
    bsim.next_sample.pressure_pa = 101325.0f;
    bsim.next_sample.temperature_c = 25.0f;
    bsim.next_sample.valid = true;

    vp_baro_sample_t bout;
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_read(&baro, 60000U, &bout));
    VP_ASSERT_TRUE(bout.valid);
    VP_ASSERT_NEAR(0.0f, bout.altitude_m, 0.1f);
    VP_ASSERT_TRUE(vp_baro_is_healthy(&baro, 100000U));

    /* Invalid pressure range & NaN */
    bsim.next_sample.pressure_pa = 5000.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_baro_read(&baro, 70000U, &bout));
    VP_ASSERT_TRUE(!bout.valid);
    bsim.next_sample.pressure_pa = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_baro_read(&baro, 70000U, &bout));
    VP_ASSERT_TRUE(!bout.valid);

    /* Magnetometer */
    vp_mag_sim_ctx_t msim;
    memset(&msim, 0, sizeof(msim));
    vp_mag_driver_t mag;
    vp_mag_sim_bind(&mag, &msim);

    vp_mag_config_t mcfg = { 50U, 20.0f, 80.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_mag_init(&mag, &mcfg));
    vp_mag_calib_t mcal = { {5.0f, 0.0f, 0.0f}, {1.0f, 1.0f, 1.0f}, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_mag_set_calibration(&mag, &mcal));

    msim.next_sample.timestamp_us = 80000U;
    msim.next_sample.field_ut[0] = 35.0f; /* calibrated = 30 uT */
    msim.next_sample.field_ut[1] = 0.0f;
    msim.next_sample.field_ut[2] = 40.0f; /* norm = 50 uT */
    msim.next_sample.valid = true;

    vp_mag_sample_t mout;
    VP_ASSERT_EQ_INT(VP_OK, vp_mag_read(&mag, 90000U, &mout));
    VP_ASSERT_TRUE(mout.valid);
    VP_ASSERT_NEAR(30.0f, mout.field_ut[0], 1e-5);

    /* Magnetic interference spike (> 80 uT) rejected */
    msim.next_sample.field_ut[0] = 200.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mag_read(&mag, 95000U, &mout));
    VP_ASSERT_TRUE(!mout.valid);
}

static void test_gnss_and_rc_drivers_and_fault_propagation(void) {
    vp_gnss_sim_ctx_t gsim;
    memset(&gsim, 0, sizeof(gsim));
    vp_gnss_driver_t gnss;
    vp_gnss_sim_bind(&gnss, &gsim);
    vp_gnss_config_t gcfg = { 115200U, 5U };
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_init(&gnss, &gcfg));

    vp_rc_sim_ctx_t rsim;
    memset(&rsim, 0, sizeof(rsim));
    vp_rc_driver_t rc;
    vp_rc_sim_bind(&rc, &rsim);
    vp_rc_config_t rcfg = { VP_RC_PROTO_SIM, 0U };
    VP_ASSERT_EQ_INT(VP_OK, vp_rc_init(&rc, &rcfg));

    vp_imu_sim_ctx_t isim;
    memset(&isim, 0, sizeof(isim));
    vp_imu_driver_t imu;
    vp_imu_sim_bind(&imu, &isim);
    vp_imu_config_t icfg = { 250U, 160.0f, 35.0f };
    VP_ASSERT_EQ_INT(VP_OK, vp_imu_init(&imu, &icfg));

    /* Wire up M1 safety + HAL + mixer */
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_init());
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_hal_pwm_set_auth_callback(test_safety_auth_cb, &safety);

    uint32_t now_us = 100000U;
    isim.next_sample = (vp_imu_sample_t){ now_us, {0.0f, 0.0f, -9.81f}, {0.0f, 0.0f, 0.0f}, true };
    gsim.next_sample.base = (vp_gnss_sample_t){ now_us, 28.6139, 77.2090, 215.0f, 3U, 12U, 0.9f, true };
    rsim.next_frame.base = (vp_rc_input_t){ now_us, 0.0f, 0.0f, 0.0f, 0.0f, true };

    vp_imu_sample_t imu_out;
    vp_gnss_nav_sample_t gnss_out;
    vp_rc_frame_t rc_out;
    vp_battery_sample_t batt = { now_us, 16.0f, 2.0f, 95.0f, true };
    vp_attitude_t att = { now_us, 0.0f, 0.0f, 0.0f, true };

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_read(&imu, now_us, &imu_out));
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_read(&gnss, now_us, &gnss_out));
    VP_ASSERT_EQ_INT(VP_OK, vp_rc_read(&rc, now_us, &rc_out));

    vp_safety_update(&safety, now_us, &imu_out, &batt, &rc_out.base, &gnss_out.base, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_DISARMED, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&safety, VP_MODE_POS_HOLD));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&safety));
    vp_safety_set_landed(&safety, false);

    /* Authorized flight PWM write works */
    vp_motor_output_t mix;
    VP_ASSERT_EQ_INT(VP_OK, vp_mixer_quad_x(vp_safety_motors_allowed(&safety), 0.5f, 0.0f, 0.0f, 0.0f, &mix));
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_write_us(mix.pwm_us));

    /* 1. GNSS loss-of-fix (2D fix) propagates to M1 POS_HOLD -> FAILSAFE_ACTIVE and blocks PWM */
    now_us = 120000U;
    isim.next_sample.timestamp_us = now_us;
    rsim.next_frame.base.timestamp_us = now_us;
    rsim.next_frame.base.throttle = 0.5f;
    gsim.next_sample.base.timestamp_us = now_us;
    gsim.next_sample.base.fix_type = 2U; /* lost 3D fix */
    batt.timestamp_us = now_us;
    att.timestamp_us = now_us;

    VP_ASSERT_EQ_INT(VP_OK, vp_imu_read(&imu, now_us, &imu_out));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_gnss_read(&gnss, now_us, &gnss_out));
    VP_ASSERT_TRUE(!gnss_out.base.valid);
    VP_ASSERT_EQ_INT(VP_OK, vp_rc_read(&rc, now_us, &rc_out));

    vp_safety_update(&safety, now_us, &imu_out, &batt, &rc_out.base, &gnss_out.base, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_MODE_LAND, safety.flight_mode);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(mix.pwm_us));

    uint16_t pwm_out[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(pwm_out);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, pwm_out[0]);

    /* 2. IMU disconnect propagates to EMERGENCY_STOP */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode(&safety, VP_MODE_MANUAL_STABILIZE));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, safety.arm_state);
    now_us = 124000U;
    isim.inject_err = VP_DRV_ERR_DISCONNECTED;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_imu_read(&imu, now_us, &imu_out));
    VP_ASSERT_EQ_INT(VP_DRV_STATE_DISCONNECTED, imu.meta.state);
    vp_safety_fast_check(&safety, now_us, &imu_out, &rc_out.base, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(mix.pwm_us));

    /* 3. RC failsafe & out-of-range checks */
    rsim.next_frame.failsafe_active = true;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_rc_read(&rc, now_us, &rc_out));
    VP_ASSERT_TRUE(!rc_out.base.link_ok);
    rsim.next_frame.failsafe_active = false;
    rsim.next_frame.base.throttle = 1.5f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_rc_read(&rc, now_us, &rc_out));
    VP_ASSERT_TRUE(!rc_out.base.link_ok);
}

int main(void) {
    test_imu_lifecycle_calib_and_faults();
    test_baro_and_mag_drivers();
    test_gnss_and_rc_drivers_and_fault_propagation();
    VP_TEST_SUMMARY("test_sensor_drivers");
}
