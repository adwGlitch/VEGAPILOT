#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_pid.h"
#include "vp_quat.h"
#include "vp_rate_ctl.h"
#include <math.h>
#include <string.h>

static bool safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

typedef struct {
    vp_quat_t q_true;
    float omega_true_rps[3];
    uint32_t t_us;
    vp_ahrs_t ahrs;
    vp_cascaded_ctl_t ctl;
    vp_safety_ctx_t safety;
} ctl_sim_plant_t;

static void plant_init(ctl_sim_plant_t *p, float roll0_deg, float pitch0_deg, float yaw0_deg) {
    memset(p, 0, sizeof(*p));
    (void)vp_quat_from_euler_rad(
        roll0_deg * VP_DEG_TO_RAD_F,
        pitch0_deg * VP_DEG_TO_RAD_F,
        yaw0_deg * VP_DEG_TO_RAD_F,
        &p->q_true
    );
    p->t_us = 100000U;

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&p->ahrs, &acfg);

    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    att_cfg.kp_roll = 5.0f;
    att_cfg.kp_pitch = 5.0f;
    att_cfg.kp_yaw = 3.0f;

    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    for (uint32_t i = 0U; i < 2U; ++i) {
        rate_cfg.axis_cfg[i].kp = 0.35f;
        rate_cfg.axis_cfg[i].ki = 0.50f;
        rate_cfg.axis_cfg[i].kd = 0.012f;
    }
    rate_cfg.axis_cfg[2].kp = 0.45f;
    rate_cfg.axis_cfg[2].ki = 0.65f;
    (void)vp_cascaded_ctl_init(&p->ctl, &att_cfg, &rate_cfg);

    (void)vp_hal_init();
    (void)vp_hal_pwm_init();
    vp_safety_init(&p->safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &p->safety);
}

static void plant_arm_clean(ctl_sim_plant_t *p) {
    float f_ned[3] = { 0.0f, 0.0f, -VP_GRAVITY_MPS2 };
    vp_imu_sample_t imu;
    imu.timestamp_us = p->t_us;
    (void)vp_quat_rotate_vec_inv(&p->q_true, f_ned, imu.accel_mps2);
    imu.gyro_rps[0] = 0.0f;
    imu.gyro_rps[1] = 0.0f;
    imu.gyro_rps[2] = 0.0f;
    imu.valid = true;

    vp_attitude_t att;
    (void)vp_ahrs_step(&p->ahrs, p->t_us, &imu, NULL, &att);

    vp_battery_sample_t batt = { p->t_us, 15.8f, 2.0f, 90.0f, true };
    vp_rc_input_t rc = { p->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    vp_gnss_sample_t gnss = { p->t_us, 13.0, 77.5, 900.0f, 3U, 10U, 1.0f, true };
    vp_safety_update(&p->safety, p->t_us, &imu, &batt, &rc, &gnss, &att, false);
    (void)vp_safety_request_arm(&p->safety);
}

static vp_status_t plant_step(
    ctl_sim_plant_t *p,
    float throttle,
    const vp_att_setpoint_t *sp,
    const float disturbance_rps2[3],
    const float gyro_bias_rps[3],
    const float noise_gyro[3],
    const vp_mag_sample_t *mag_or_null,
    vp_motor_output_t *motors_out
) {
    const float dt_s = 0.004f; /* 250 Hz */
    p->t_us += 4000U;

    /* 1. Synthesize IMU measurement from true quaternion + angular velocity */
    float f_ned[3] = { 0.0f, 0.0f, -VP_GRAVITY_MPS2 };
    vp_imu_sample_t imu;
    imu.timestamp_us = p->t_us;
    (void)vp_quat_rotate_vec_inv(&p->q_true, f_ned, imu.accel_mps2);
    for (uint32_t i = 0U; i < 3U; ++i) {
        imu.gyro_rps[i] = p->omega_true_rps[i] +
                          (gyro_bias_rps != NULL ? gyro_bias_rps[i] : 0.0f) +
                          (noise_gyro != NULL ? noise_gyro[i] : 0.0f);
    }
    imu.valid = true;

    /* 2. Run M2-B2 AHRS */
    vp_attitude_t att;
    (void)vp_ahrs_step(&p->ahrs, p->t_us, &imu, mag_or_null, &att);

    /* 3. Keep M1 safety fresh */
    vp_rc_input_t rc = { p->t_us, 0.0f, 0.0f, 0.0f, 0.1f, true };
    vp_safety_fast_check(&p->safety, p->t_us, &imu, &rc, &att, false);

    /* 4. Execute cascaded controller -> mixer */
    vp_status_t st = vp_cascaded_ctl_step(
        &p->ctl, &p->safety, p->t_us, throttle, sp, &p->ahrs, &imu, motors_out
    );

    /* 5. Advance rigid-body rotational dynamics from normalized control command */
    const float torque_gain[3] = { 28.0f, 28.0f, 18.0f };
    const float damping = 1.2f;
    for (uint32_t i = 0U; i < 3U; ++i) {
        float u = (st == VP_OK) ? p->ctl.norm_cmd[i] : 0.0f;
        float alpha = (torque_gain[i] * u) - (damping * p->omega_true_rps[i]) +
                      (disturbance_rps2 != NULL ? disturbance_rps2[i] : 0.0f);
        p->omega_true_rps[i] += alpha * dt_s;
    }
    vp_quat_t q_next;
    (void)vp_quat_integrate_gyro(&p->q_true, p->omega_true_rps, dt_s, &q_next);
    p->q_true = q_next;

    return st;
}

static void test_pid_foundation_rollover_antidkick_and_windup(void) {
    vp_pid_t pid;
    float out = 0.0f;
    memset(&pid, 0, sizeof(pid));

    /* Uninitialized and invalid configurations rejected */
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_pid_update_dt(&pid, 1.0f, 0.0f, 0.004f, &out));
    vp_pid_config_t bad = { -1.0f, 0.0f, 0.0f, -1.0f, 1.0f, -0.5f, 0.5f, 20.0f, 50000U, true };
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_pid_init(&pid, &bad));
    bad.kp = 1.0f;
    bad.output_min = 1.0f;
    bad.output_max = 1.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_pid_init(&pid, &bad));

    /* Anti-derivative-kick on setpoint step & NaN preservation */
    vp_pid_config_t cfg = { 1.0f, 2.0f, 0.5f, -1.0f, 1.0f, -0.5f, 0.5f, 30.0f, 50000U, true };
    VP_ASSERT_EQ_INT(VP_OK, vp_pid_init(&pid, &cfg));
    uint32_t t = 0xFFFFE000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_pid_update_ts(&pid, t, 0.0f, 0.0f, &out));
    VP_ASSERT_NEAR(0.0f, out, 1e-6);

    /* Step setpoint 0 -> 0.5 with stationary measurement = 0: D-term must stay 0! */
    t += 4000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_pid_update_ts(&pid, t, 0.5f, 0.0f, &out));
    VP_ASSERT_NEAR(0.0f, pid.last_d, 1e-6);

    /* Timestamp rollover & duplicate/gap rejection */
    t += 4000U;
    VP_ASSERT_EQ_INT(VP_OK, vp_pid_update_ts(&pid, t, 0.5f, 0.0f, &out));
    t += 4000U; /* across UINT32_MAX */
    VP_ASSERT_TRUE(t < 10000U);
    VP_ASSERT_EQ_INT(VP_OK, vp_pid_update_ts(&pid, t, 0.5f, 0.0f, &out));
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_pid_update_ts(&pid, t, 0.5f, 0.0f, &out));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_pid_update_ts(&pid, t + 4000U, NAN, 0.0f, &out));
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_pid_update_ts(&pid, t + 80000U, 0.5f, 0.0f, &out));

    /* Anti-windup saturation check under huge sustained error */
    vp_pid_reset(&pid);
    t = 10000U;
    for (uint32_t k = 0U; k < 500U; ++k) {
        t += 4000U;
        VP_ASSERT_EQ_INT(VP_OK, vp_pid_update_ts(&pid, t, 10.0f, 0.0f, &out));
        VP_ASSERT_NEAR(1.0f, out, 1e-6);
        VP_ASSERT_TRUE(pid.last_saturated);
    }
    VP_ASSERT_TRUE(fabsf(pid.integral) <= cfg.integral_max + 1e-5f);
}

static void test_roll_pitch_yaw_tracking_disturbance_noise_and_bias(void) {
    ctl_sim_plant_t p;
    vp_motor_output_t motors;
    const float zero3[3] = { 0.0f, 0.0f, 0.0f };

    /* 1. Roll step (0 -> +20 deg): track settling, overshoot, and Quad-X polarity */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp = { 20.0f, 0.0f, 0.0f, 0.0f, false };
    float max_roll = -100.0f;
    uint32_t settle_step = 999U;
    for (uint32_t k = 0U; k < 375U; ++k) { /* 1.5 s */
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp, NULL, NULL, NULL, NULL, &motors));
        if (k == 1U) {
            /* +Roll torque increases Left motors (m1, m2) vs Right motors (m0, m3) */
            VP_ASSERT_TRUE(motors.pwm_us[1] > motors.pwm_us[0]);
            VP_ASSERT_TRUE(motors.pwm_us[2] > motors.pwm_us[3]);
        }
        float r = p.ahrs.attitude.roll_deg;
        if (r > max_roll) {
            max_roll = r;
        }
        if (fabsf(r - 20.0f) < 0.5f && settle_step == 999U) {
            settle_step = k;
        } else if (fabsf(r - 20.0f) >= 0.5f) {
            settle_step = 999U;
        }
    }
    VP_ASSERT_NEAR(20.0f, p.ahrs.attitude.roll_deg, 0.25);
    VP_ASSERT_TRUE(max_roll < 23.0f); /* < 15% overshoot */
    VP_ASSERT_TRUE(settle_step < 250U); /* settled within < 1.0 s */

    /* 2. Pitch step (0 -> -15 deg) + setpoint reversal (-15 -> +10 deg) */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp_p = { 0.0f, -15.0f, 0.0f, 0.0f, false };
    for (uint32_t k = 0U; k < 350U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_p, NULL, NULL, NULL, NULL, &motors));
        if (k == 1U) {
            /* -Pitch decreases Front motors (m0, m2) vs Rear motors (m1, m3) */
            VP_ASSERT_TRUE(motors.pwm_us[1] > motors.pwm_us[0]);
        }
    }
    VP_ASSERT_NEAR(-15.0f, p.ahrs.attitude.pitch_deg, 0.25);

    sp_p.pitch_deg = 10.0f;
    for (uint32_t k = 0U; k < 500U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_p, NULL, NULL, NULL, NULL, &motors));
    }
    VP_ASSERT_NEAR(10.0f, p.ahrs.attitude.pitch_deg, 0.25);

    /* 3. Yaw-rate tracking (+1.0 rad/s) */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp_y = { 0.0f, 0.0f, 0.0f, 1.0f, false };
    for (uint32_t k = 0U; k < 250U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_y, NULL, NULL, NULL, NULL, &motors));
        if (k == 1U) {
            /* +Yaw increases CCW motors (m0, m1) vs CW motors (m2, m3) */
            VP_ASSERT_TRUE(motors.pwm_us[0] > motors.pwm_us[2]);
            VP_ASSERT_TRUE(motors.pwm_us[1] > motors.pwm_us[3]);
        }
    }
    VP_ASSERT_NEAR(1.0f, p.omega_true_rps[2], 0.04);

    /* 4. Constant disturbance torque (+1.5 rad/s^2 on roll) attenuated by integral term */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp_lvl = { 0.0f, 0.0f, 0.0f, 0.0f, false };
    float dist[3] = { 1.5f, 0.0f, 0.0f };
    for (uint32_t k = 0U; k < 750U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_lvl, dist, NULL, NULL, NULL, &motors));
    }
    VP_ASSERT_NEAR(0.0f, p.ahrs.attitude.roll_deg, 0.35);

    /* 5. Gyro noise (+/-0.08 rad/s) & 6. Gyro bias (+0.05 rad/s) remain stable & bounded */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    float gbias[3] = { 0.05f, -0.04f, 0.0f };
    for (uint32_t k = 0U; k < 1000U; ++k) {
        float sgn = ((k % 2U) == 0U) ? 0.06f : -0.06f;
        float n[3] = { sgn, -sgn, 0.0f };
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_lvl, NULL, gbias, n, NULL, &motors));
    }
    VP_ASSERT_TRUE(fabsf(p.ahrs.attitude.roll_deg) < 1.0f);
    VP_ASSERT_TRUE(fabsf(p.ahrs.attitude.pitch_deg) < 1.0f);
    VP_ASSERT_TRUE(!p.ctl.rate_ctl.saturated);
    (void)zero3;
}

static void test_yaw_wrapping_authority_saturation_and_safety_gates(void) {
    ctl_sim_plant_t p;
    vp_motor_output_t motors;

    /* 8. Yaw angle wrapping near +-180 deg + explicit yaw authority check */
    plant_init(&p, 0.0f, 0.0f, 175.0f);
    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    vp_mag_sample_t mag;
    float f_ned[3] = { 0.0f, 0.0f, -VP_GRAVITY_MPS2 };
    vp_imu_sample_t imu0 = { p.t_us, {0}, {0}, true };
    (void)vp_quat_rotate_vec_inv(&p.q_true, f_ned, imu0.accel_mps2);
    (void)vp_quat_rotate_vec_inv(&p.q_true, mag_ned, mag.field_ut);
    mag.timestamp_us = p.t_us;
    mag.valid = true;

    vp_attitude_t att0;
    VP_ASSERT_EQ_INT(VP_OK, vp_ahrs_step(&p.ahrs, p.t_us, &imu0, &mag, &att0));
    VP_ASSERT_EQ_INT(VP_YAW_AUTH_MAG_FUSED, p.ahrs.health.yaw_authority);

    /* Target -175 deg from +175 deg -> shortest delta is +10 deg (+des_r > 0!) */
    vp_att_setpoint_t sp_wrap = { 0.0f, 0.0f, -175.0f, -0.5f, true };
    vp_att_ctl_out_t aout;
    VP_ASSERT_EQ_INT(VP_OK, vp_att_ctl_step(&p.ctl.att_ctl, p.t_us, &sp_wrap, &p.ahrs, &aout));
    VP_ASSERT_TRUE(aout.valid && aout.heading_hold_active && aout.absolute_heading_active);
    VP_ASSERT_TRUE(aout.desired_rate_rps[2] > 0.0f);

    /* Without mag (relative yaw only), heading hold MUST NOT claim absolute heading */
    p.ahrs.health.yaw_authority = VP_YAW_AUTH_RELATIVE_GYRO;
    VP_ASSERT_EQ_INT(VP_OK, vp_att_ctl_step(&p.ctl.att_ctl, p.t_us, &sp_wrap, &p.ahrs, &aout));
    VP_ASSERT_TRUE(!aout.absolute_heading_active && !aout.heading_hold_active);
    VP_ASSERT_NEAR(-0.5f, aout.desired_rate_rps[2], 1e-5); /* fell back to yaw_rate_rps */

    /* 9/10. Saturation clamping & clean recovery from huge roll command (+80 deg -> clamped 35 deg) */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp_huge = { 80.0f, 0.0f, 0.0f, 0.0f, false };
    for (uint32_t k = 0U; k < 500U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.9f, &sp_huge, NULL, NULL, NULL, NULL, &motors));
        for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
            VP_ASSERT_TRUE(motors.pwm_us[m] >= VP_PWM_IDLE_ARMED_US && motors.pwm_us[m] <= VP_PWM_MAX_US);
        }
    }
    VP_ASSERT_NEAR(35.0f, p.ahrs.attitude.roll_deg, 1.0); /* safely clamped to max_tilt_deg */

    /* 11. Stale AHRS & 12. Invalid/NaN IMU force controller reset & 1000 us disarmed output */
    vp_att_setpoint_t sp_lvl = { 0.0f, 0.0f, 0.0f, 0.0f, false };
    vp_imu_sample_t imu_bad = { p.t_us + 4000U, {NAN, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(
        VP_ERR_NAN,
        vp_cascaded_ctl_step(&p.ctl, &p.safety, p.t_us + 4000U, 0.5f, &sp_lvl, &p.ahrs, &imu_bad, &motors)
    );
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[m]);
        VP_ASSERT_NEAR(0.0f, motors.norm[m], 1e-6);
    }
    VP_ASSERT_NEAR(0.0f, p.ctl.rate_ctl.axis_pid[0].integral, 1e-6);

    /* Stale attitude blocks control */
    vp_imu_sample_t imu_ok = { p.t_us + 4000U, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    VP_ASSERT_EQ_INT(
        VP_ERR_STATE,
        vp_cascaded_ctl_step(&p.ctl, &p.safety, p.t_us + 100000U, 0.5f, &sp_lvl, &p.ahrs, &imu_ok, &motors)
    );
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);

    /* 13. Disarm mid-flight resets PIDs and locks mixer + HAL PWM to 1000 us */
    plant_init(&p, 0.0f, 0.0f, 0.0f);
    plant_arm_clean(&p);
    vp_att_setpoint_t sp_r = { 10.0f, 0.0f, 0.0f, 0.0f, false };
    for (uint32_t k = 0U; k < 25U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, plant_step(&p, 0.5f, &sp_r, NULL, NULL, NULL, NULL, &motors));
    }
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_write_us(motors.pwm_us));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_disarm(&p.safety, false));
    VP_ASSERT_EQ_INT(
        VP_ERR_SAFETY_LOCK,
        vp_cascaded_ctl_step(&p.ctl, &p.safety, p.t_us, 0.5f, &sp_r, &p.ahrs, &imu_ok, &motors)
    );
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
    VP_ASSERT_NEAR(0.0f, p.ctl.rate_ctl.axis_pid[0].integral, 1e-6);

    /* 14. Emergency stop propagation cuts HAL motor writes to 1000 us */
    vp_safety_trigger_emergency_stop(&p.safety, VP_FS_MISSION_ABORT);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, p.safety.arm_state);
    uint16_t high_pwm[VP_MOTOR_COUNT] = { 1600U, 1600U, 1600U, 1600U };
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(high_pwm));
    uint16_t readback[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(readback);
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, readback[m]);
    }
}

int main(void) {
    test_pid_foundation_rollover_antidkick_and_windup();
    test_roll_pitch_yaw_tracking_disturbance_noise_and_bias();
    test_yaw_wrapping_authority_saturation_and_safety_gates();
    VP_TEST_SUMMARY("test_control");
}
