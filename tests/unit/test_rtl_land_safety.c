#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_gnss_proc.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_land.h"
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_rtl.h"
#include <math.h>
#include <string.h>

static bool safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

typedef struct {
    vp_safety_ctx_t safety;
    vp_imu_sample_t imu;
    vp_rc_input_t rc;
    vp_battery_sample_t batt;
    vp_gnss_sample_t gnss;
    vp_gnss_proc_t gnss_proc;
    vp_gnss_proc_out_t gnss_out;
    vp_ahrs_t ahrs;
    vp_nav_state_t nav;
    vp_flight_loop_t loop;
    vp_mode_mission_status_t mission;
    vp_mode_mgr_t mode_mgr;
    vp_rtl_mgr_t rtl;
    vp_land_ctx_t land;
    uint32_t t_us;
} safety_rig_t;

static void safety_rig_init(safety_rig_t *s, bool arm) {
    memset(s, 0, sizeof(*s));
    s->t_us = 100000U;

    (void)vp_hal_init();
    vp_hal_sim_reset();
    (void)vp_hal_pwm_init();
    vp_safety_init(&s->safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &s->safety);

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&s->ahrs, &acfg);
    s->imu = (vp_imu_sample_t){ s->t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_mag_sample_t mag = { s->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&s->ahrs, s->t_us, &s->imu, &mag, &att);

    s->rc = (vp_rc_input_t){ s->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    s->batt = (vp_battery_sample_t){ s->t_us, 15.8f, 2.0f, 90.0f, true };
    s->gnss = (vp_gnss_sample_t){ s->t_us, 12.9716, 77.5946, 920.0f, 3U, 10U, 1.0f, true };

    vp_gnss_proc_config_t gcfg = vp_gnss_proc_default_config();
    (void)vp_gnss_proc_init(&s->gnss_proc, &gcfg);
    (void)vp_gnss_proc_set_origin(&s->gnss_proc, 12.9716, 77.5946, 920.0);

    s->nav.timestamp_us = s->t_us;
    s->nav.altitude_m = 12.0f;
    s->nav.pos_ned_m[0] = 25.0f;
    s->nav.pos_ned_m[1] = -10.0f;
    s->nav.pos_ned_m[2] = -12.0f;
    s->nav.attitude_q = s->ahrs.q;
    s->nav.attitude_euler = att;
    s->nav.attitude_healthy = true;
    s->nav.pos_valid = true;
    s->nav.vel_valid = true;
    s->nav.alt_valid = true;
    s->nav.imu_fresh = true;
    s->nav.baro_fresh = true;
    s->nav.gnss_fresh = true;
    s->nav.health.healthy = true;
    s->nav.health.baro_valid = true;
    s->nav.health.gnss_pos_valid = true;
    s->nav.health.gnss_vel_valid = true;
    s->nav.health.state = VP_NAV_STATE_HEALTHY;

    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    vp_pos_ctl_config_t pos_cfg = vp_pos_ctl_default_config();
    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    (void)vp_flight_loop_init(&s->loop, &alt_cfg, &pos_cfg, &att_cfg, &rate_cfg);

    vp_mode_mgr_config_t mcfg = vp_mode_mgr_default_config();
    (void)vp_mode_mgr_init(&s->mode_mgr, &mcfg);

    vp_rtl_config_t rcfg = vp_rtl_default_config();
    (void)vp_rtl_init(&s->rtl, &rcfg);
    vp_land_config_t lcfg = vp_land_default_config();
    (void)vp_land_init(&s->land, &lcfg);

    s->mission.land_capable = true;
    (void)vp_rtl_capture_home_from_gnss(&s->rtl, &s->gnss_proc, &s->mission);

    vp_safety_fast_check(&s->safety, s->t_us, &s->imu, &s->rc, &att, false);
    vp_safety_update(&s->safety, s->t_us, &s->imu, &s->batt, &s->rc, &s->gnss, &att, false);
    if (arm) {
        VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&s->safety));
    }
}

static vp_mode_inputs_t safety_inputs(const safety_rig_t *s, bool wdt) {
    vp_mode_inputs_t in = {
        &s->safety, &s->imu, &s->rc, &s->batt, &s->gnss,
        &s->ahrs, &s->nav, &s->loop, &s->mission, wdt
    };
    return in;
}

static void assert_all_motors_locked_disarmed(const vp_motor_output_t *m) {
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, (int)m->pwm_us[i]);
        VP_ASSERT_NEAR(0.0f, m->norm[i], 1e-6f);
    }
}

static void test_safety_estop_preempts_rtl_and_land(void) {
    safety_rig_t s;
    safety_rig_init(&s, true);
    vp_mode_inputs_t in = safety_inputs(&s, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&s.rtl, s.t_us, &s.nav, &s.mode_mgr, &in));

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rtl_rep;

    /* Trigger M1 emergency stop during active RTL */
    vp_safety_trigger_emergency_stop(&s.safety, VP_FS_MISSION_ABORT);
    s.t_us += 4000U;
    s.nav.timestamp_us = s.t_us;
    in = safety_inputs(&s, false);

    vp_status_t st = vp_rtl_step(&s.rtl, s.t_us, &s.gnss_out, &in, &s.mode_mgr, &s.mission, &s.loop, &motors, &outer, &rtl_rep);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, st);
    VP_ASSERT_EQ_INT(VP_FM_EMERGENCY_STOP, s.mode_mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_RTL_ABORTED, rtl_rep.state);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&s.safety));
    assert_all_motors_locked_disarmed(&motors);

    /* Attempt HAL write bypass while in E-STOP */
    uint16_t rogue_pwm[4] = {1500U, 1500U, 1500U, 1500U};
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(rogue_pwm));
    uint16_t actual_pwm[4] = {0};
    vp_hal_sim_get_motors_us(actual_pwm);
    for (uint32_t i = 0U; i < 4U; ++i) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, (int)actual_pwm[i]);
    }
}

static void test_safety_gnss_loss_during_rtl_falls_back_to_land_or_degraded(void) {
    /* Case A: LAND capable + alt_ok -> RTL GNSS loss transitions safely to LAND */
    safety_rig_t s;
    safety_rig_init(&s, true);
    vp_mode_inputs_t in = safety_inputs(&s, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&s.rtl, s.t_us, &s.nav, &s.mode_mgr, &in));

    s.t_us += 20000U;
    s.imu.timestamp_us = s.t_us;
    s.rc.timestamp_us = s.t_us;
    s.batt.timestamp_us = s.t_us;
    s.nav.timestamp_us = s.t_us;
    s.nav.gnss_fresh = false;
    s.nav.pos_valid = false;
    in = safety_inputs(&s, false);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rtl_rep;
    (void)vp_rtl_step(&s.rtl, s.t_us, &s.gnss_out, &in, &s.mode_mgr, &s.mission, &s.loop, &motors, &outer, &rtl_rep);
    VP_ASSERT_EQ_INT(VP_RTL_ABORTED, rtl_rep.state);
    VP_ASSERT_EQ_INT(VP_RTL_ERR_GNSS_LOSS, rtl_rep.last_error);
    VP_ASSERT_EQ_INT(VP_FM_LAND, s.mode_mgr.status.active_mode);

    /* Case B: LAND unavailable -> RTL GNSS loss falls back to DEGRADED (not silent RTL continue) */
    safety_rig_init(&s, true);
    s.mission.land_capable = false;
    in = safety_inputs(&s, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&s.rtl, s.t_us, &s.nav, &s.mode_mgr, &in));

    s.t_us += 20000U;
    s.imu.timestamp_us = s.t_us;
    s.rc.timestamp_us = s.t_us;
    s.batt.timestamp_us = s.t_us;
    s.nav.timestamp_us = s.t_us;
    s.nav.gnss_fresh = false;
    in = safety_inputs(&s, false);
    (void)vp_rtl_step(&s.rtl, s.t_us, &s.gnss_out, &in, &s.mode_mgr, &s.mission, &s.loop, &motors, &outer, &rtl_rep);
    VP_ASSERT_EQ_INT(VP_RTL_ABORTED, rtl_rep.state);
    VP_ASSERT_EQ_INT(VP_FM_DEGRADED, s.mode_mgr.status.active_mode);
}

static void test_safety_imu_or_attitude_fault_locks_motors(void) {
    safety_rig_t s;
    safety_rig_init(&s, true);
    vp_mode_inputs_t in = safety_inputs(&s, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&s.rtl, s.t_us, &s.nav, &s.mode_mgr, &in));

    /* Corrupt IMU validity */
    s.t_us += 4000U;
    s.imu.timestamp_us = s.t_us;
    s.imu.valid = false;
    s.nav.timestamp_us = s.t_us;
    vp_safety_fast_check(&s.safety, s.t_us, &s.imu, &s.rc, &s.ahrs.attitude, false);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rtl_rep;
    in = safety_inputs(&s, false);
    vp_status_t st = vp_rtl_step(&s.rtl, s.t_us, &s.gnss_out, &in, &s.mode_mgr, &s.mission, &s.loop, &motors, &outer, &rtl_rep);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, st);
    VP_ASSERT_EQ_INT(VP_FM_EMERGENCY_STOP, s.mode_mgr.status.active_mode);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&s.safety));
    assert_all_motors_locked_disarmed(&motors);
}

static void test_safety_altitude_loss_aborts_landing_and_fails_closed(void) {
    safety_rig_t s;
    safety_rig_init(&s, true);
    vp_mode_inputs_t in = safety_inputs(&s, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&s.mode_mgr, s.t_us, VP_FM_LAND, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&s.land, s.t_us, &s.safety, &s.nav));

    /* Drop altitude validity during descent */
    s.t_us += 20000U;
    s.imu.timestamp_us = s.t_us;
    s.rc.timestamp_us = s.t_us;
    s.batt.timestamp_us = s.t_us;
    s.nav.timestamp_us = s.t_us;
    s.nav.alt_valid = false;

    vp_land_report_t lrep;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_land_step(&s.land, s.t_us, &s.safety, &s.nav, NULL, &lrep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, lrep.state);
    VP_ASSERT_EQ_INT(VP_LAND_ERR_ALT_INVALID, lrep.last_error);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    in = safety_inputs(&s, false);
    vp_status_t st = vp_mode_mgr_step(&s.mode_mgr, s.t_us, &in, &s.loop, 0.0f, &motors, &outer);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, st);
    VP_ASSERT_EQ_INT(VP_FM_DEGRADED, s.mode_mgr.status.active_mode);
    /* DEGRADED without alt_ok fails closed (controllers inactive -> disarmed output) */
    VP_ASSERT_TRUE(!s.mode_mgr.status.controllers_active);
    assert_all_motors_locked_disarmed(&motors);
}

static void test_safety_disarmed_rejects_rtl_and_land_start(void) {
    safety_rig_t s;
    safety_rig_init(&s, false); /* disarmed */
    vp_mode_inputs_t in = safety_inputs(&s, false);

    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_rtl_start(&s.rtl, s.t_us, &s.nav, &s.mode_mgr, &in));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_land_start(&s.land, s.t_us, &s.safety, &s.nav));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_request(&s.mode_mgr, s.t_us, VP_FM_RETURN_TO_HOME, &in));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_request(&s.mode_mgr, s.t_us, VP_FM_LAND, &in));
}

static void test_safety_m1_failsafe_active_always_blocks_motors_and_land_no_bypass(void) {
    safety_rig_t s;
    safety_rig_init(&s, true);

    /* Simulate M1 entering VP_ARM_FAILSAFE_ACTIVE via RC loss */
    s.t_us += (VP_RC_TIMEOUT_MS + 50U) * 1000U;
    s.imu.timestamp_us = s.t_us;
    s.batt.timestamp_us = s.t_us;
    s.gnss.timestamp_us = s.t_us;
    s.nav.timestamp_us = s.t_us;
    s.rc.link_ok = false;
    vp_attitude_t att = s.ahrs.attitude;
    att.timestamp_us = s.t_us;
    vp_safety_fast_check(&s.safety, s.t_us, &s.imu, &s.rc, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, s.safety.arm_state);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&s.safety));

    /* Landing cannot bypass M1 VP_ARM_FAILSAFE_ACTIVE or re-authorize motors */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_land_start(&s.land, s.t_us, &s.safety, &s.nav));
    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rtl_rep;
    vp_mode_inputs_t in = safety_inputs(&s, false);
    (void)vp_rtl_step(&s.rtl, s.t_us, &s.gnss_out, &in, &s.mode_mgr, &s.mission, &s.loop, &motors, &outer, &rtl_rep);
    assert_all_motors_locked_disarmed(&motors);
}

int main(void) {
    test_safety_estop_preempts_rtl_and_land();
    test_safety_gnss_loss_during_rtl_falls_back_to_land_or_degraded();
    test_safety_imu_or_attitude_fault_locks_motors();
    test_safety_altitude_loss_aborts_landing_and_fails_closed();
    test_safety_disarmed_rejects_rtl_and_land_start();
    test_safety_m1_failsafe_active_always_blocks_motors_and_land_no_bypass();
    VP_TEST_SUMMARY("test_rtl_land_safety");
}
