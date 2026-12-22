#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_gnss_proc.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_rtl.h"
#include <math.h>
#include <string.h>

static bool rtl_auth_cb(const void *ctx) {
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
    uint32_t t_us;
} rtl_rig_t;

static void rig_init(rtl_rig_t *r) {
    memset(r, 0, sizeof(*r));
    r->t_us = 100000U;

    (void)vp_hal_init();
    vp_hal_sim_reset();
    (void)vp_hal_pwm_init();
    vp_safety_init(&r->safety);
    vp_hal_pwm_set_auth_callback(rtl_auth_cb, &r->safety);

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&r->ahrs, &acfg);
    r->imu = (vp_imu_sample_t){ r->t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_mag_sample_t mag = { r->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &r->imu, &mag, &att);

    r->rc = (vp_rc_input_t){ r->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    r->batt = (vp_battery_sample_t){ r->t_us, 15.8f, 2.0f, 90.0f, true };
    r->gnss = (vp_gnss_sample_t){ r->t_us, 12.9716, 77.5946, 920.0f, 3U, 10U, 1.0f, true };

    vp_gnss_proc_config_t gcfg = vp_gnss_proc_default_config();
    (void)vp_gnss_proc_init(&r->gnss_proc, &gcfg);
    (void)vp_gnss_proc_set_origin(&r->gnss_proc, 12.9716, 77.5946, 920.0);

    r->nav.timestamp_us = r->t_us;
    r->nav.altitude_m = 5.0f;
    r->nav.pos_ned_m[0] = 30.0f;
    r->nav.pos_ned_m[1] = 0.0f;
    r->nav.pos_ned_m[2] = -5.0f;
    r->nav.attitude_q = r->ahrs.q;
    r->nav.attitude_euler = att;
    r->nav.attitude_healthy = true;
    r->nav.pos_valid = true;
    r->nav.vel_valid = true;
    r->nav.alt_valid = true;
    r->nav.imu_fresh = true;
    r->nav.baro_fresh = true;
    r->nav.gnss_fresh = true;
    r->nav.health.healthy = true;
    r->nav.health.baro_valid = true;
    r->nav.health.gnss_pos_valid = true;
    r->nav.health.gnss_vel_valid = true;
    r->nav.health.state = VP_NAV_STATE_HEALTHY;

    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    vp_pos_ctl_config_t pos_cfg = vp_pos_ctl_default_config();
    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    (void)vp_flight_loop_init(&r->loop, &alt_cfg, &pos_cfg, &att_cfg, &rate_cfg);

    vp_mode_mgr_config_t mcfg = vp_mode_mgr_default_config();
    (void)vp_mode_mgr_init(&r->mode_mgr, &mcfg);

    vp_rtl_config_t rcfg = vp_rtl_default_config();
    (void)vp_rtl_init(&r->rtl, &rcfg);

    r->mission.land_capable = true;

    vp_safety_fast_check(&r->safety, r->t_us, &r->imu, &r->rc, &att, false);
    vp_safety_update(&r->safety, r->t_us, &r->imu, &r->batt, &r->rc, &r->gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&r->safety));
}

static vp_mode_inputs_t rig_inputs(const rtl_rig_t *r) {
    vp_mode_inputs_t in = {
        &r->safety, &r->imu, &r->rc, &r->batt, &r->gnss,
        &r->ahrs, &r->nav, &r->loop, &r->mission, false
    };
    return in;
}

static void rig_refresh_sensors(rtl_rig_t *r, uint32_t dt_us) {
    r->t_us += dt_us;
    r->imu.timestamp_us = r->t_us;
    r->rc.timestamp_us = r->t_us;
    r->batt.timestamp_us = r->t_us;
    r->gnss.timestamp_us = r->t_us;
    r->nav.timestamp_us = r->t_us;
    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &r->imu, NULL, &att);
    r->nav.attitude_q = r->ahrs.q;
    r->nav.attitude_euler = att;
    vp_safety_fast_check(&r->safety, r->t_us, &r->imu, &r->rc, &att, false);
    vp_safety_update(&r->safety, r->t_us, &r->imu, &r->batt, &r->rc, &r->gnss, &att, false);
}

static void test_rtl_home_capture_and_reject_invalid(void) {
    rtl_rig_t r;
    rig_init(&r);

    /* Reject start before home captured */
    vp_mode_inputs_t in = rig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_rtl_start(&r.rtl, r.t_us, &r.nav, &r.mode_mgr, &in));
    VP_ASSERT_EQ_INT(VP_RTL_ERR_NO_HOME, r.rtl.report.last_error);
    VP_ASSERT_TRUE(!r.mission.home_valid);
    VP_ASSERT_TRUE(!r.mission.rtl_capable);

    /* Reject bad GNSS fix when setting home explicitly */
    vp_gnss_sample_t bad = r.gnss;
    bad.fix_type = 2U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_rtl_set_home(&r.rtl, &r.gnss_proc, &bad, &r.mission));
    VP_ASSERT_TRUE(!r.mission.home_valid);

    bad = r.gnss;
    bad.satellites = 3U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_rtl_set_home(&r.rtl, &r.gnss_proc, &bad, &r.mission));

    bad = r.gnss;
    bad.lat_deg += 0.1; /* > 11 km away > max_home_radius_m */
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_rtl_set_home(&r.rtl, &r.gnss_proc, &bad, &r.mission));

    /* Capture valid home from initialized origin */
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_capture_home_from_gnss(&r.rtl, &r.gnss_proc, &r.mission));
    VP_ASSERT_TRUE(r.mission.home_valid);
    VP_ASSERT_TRUE(r.mission.rtl_capable);
    VP_ASSERT_NEAR(0.0f, r.rtl.home.ned_m[0], 1e-4f);
    VP_ASSERT_NEAR(0.0f, r.rtl.home.ned_m[1], 1e-4f);
}

static void test_rtl_full_climb_cruise_hover_and_land_handoff(void) {
    rtl_rig_t r;
    rig_init(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_capture_home_from_gnss(&r.rtl, &r.gnss_proc, &r.mission));

    r.nav.altitude_m = 4.0f;
    r.nav.pos_ned_m[0] = 20.0f;
    r.nav.pos_ned_m[1] = 10.0f;
    r.nav.pos_ned_m[2] = -4.0f;

    vp_mode_inputs_t in = rig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&r.rtl, r.t_us, &r.nav, &r.mode_mgr, &in));
    VP_ASSERT_EQ_INT(VP_RTL_CLIMB_TO_SAFE_ALT, r.rtl.report.state);
    VP_ASSERT_NEAR(15.0f, r.rtl.report.target_alt_m, 1e-4f);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rep;

    /* 1. Hold XY during climb until altitude reaches min_rtl_alt_m */
    for (int i = 0; i < 60; ++i) {
        rig_refresh_sensors(&r, 20000U);
        r.nav.altitude_m += 0.25f;
        r.nav.pos_ned_m[2] = -r.nav.altitude_m;
        if (r.nav.altitude_m > 15.0f) {
            r.nav.altitude_m = 15.0f;
            r.nav.pos_ned_m[2] = -15.0f;
        }
        in = rig_inputs(&r);
        (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
        if (rep.state == VP_RTL_CRUISE_HOME) {
            break;
        }
    }
    VP_ASSERT_EQ_INT(VP_RTL_CRUISE_HOME, rep.state);
    VP_ASSERT_NEAR(20.0f, r.mode_mgr.active_sp.desired_pos_ned_m[0], 0.5f);

    /* 2. Cruise carrot smoothly back toward home (0, 0) */
    for (int i = 0; i < 600; ++i) {
        rig_refresh_sensors(&r, 20000U);
        float dx = rep.outer_sp.desired_pos_ned_m[0] - r.nav.pos_ned_m[0];
        float dy = rep.outer_sp.desired_pos_ned_m[1] - r.nav.pos_ned_m[1];
        r.nav.pos_ned_m[0] += 0.25f * dx;
        r.nav.pos_ned_m[1] += 0.25f * dy;
        in = rig_inputs(&r);
        (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
        if (rep.state == VP_RTL_FINAL_HOVER) {
            break;
        }
    }
    VP_ASSERT_EQ_INT(VP_RTL_FINAL_HOVER, rep.state);

    /* 3. Settle in final hover for hover_settle_ms -> handoff cleanly to VP_FM_LAND */
    r.nav.pos_ned_m[0] = 0.0f;
    r.nav.pos_ned_m[1] = 0.0f;
    r.nav.vel_ned_mps[0] = 0.0f;
    r.nav.vel_ned_mps[1] = 0.0f;
    for (int i = 0; i < 150; ++i) {
        rig_refresh_sensors(&r, 20000U);
        in = rig_inputs(&r);
        (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
        if (rep.state == VP_RTL_HANDOFF_TO_LAND) {
            break;
        }
    }
    VP_ASSERT_EQ_INT(VP_RTL_HANDOFF_TO_LAND, rep.state);
    VP_ASSERT_TRUE(rep.handoff_to_land);
    VP_ASSERT_EQ_INT(VP_FM_LAND, r.mode_mgr.status.active_mode);
}

static void test_rtl_above_min_alt_keeps_current_altitude(void) {
    rtl_rig_t r;
    rig_init(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_capture_home_from_gnss(&r.rtl, &r.gnss_proc, &r.mission));

    r.nav.altitude_m = 22.0f;
    r.nav.pos_ned_m[0] = 18.0f;
    r.nav.pos_ned_m[1] = 0.0f;
    r.nav.pos_ned_m[2] = -22.0f;

    vp_mode_inputs_t in = rig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&r.rtl, r.t_us, &r.nav, &r.mode_mgr, &in));
    VP_ASSERT_NEAR(22.0f, r.rtl.report.target_alt_m, 1e-4f);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rep;
    rig_refresh_sensors(&r, 20000U);
    in = rig_inputs(&r);
    (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
    VP_ASSERT_EQ_INT(VP_RTL_CRUISE_HOME, rep.state);
}

static void test_rtl_gnss_discontinuity_freezes_without_crash(void) {
    rtl_rig_t r;
    rig_init(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_capture_home_from_gnss(&r.rtl, &r.gnss_proc, &r.mission));

    r.nav.altitude_m = 16.0f;
    r.nav.pos_ned_m[0] = 25.0f;
    r.nav.pos_ned_m[1] = 0.0f;
    r.nav.pos_ned_m[2] = -16.0f;
    vp_mode_inputs_t in = rig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&r.rtl, r.t_us, &r.nav, &r.mode_mgr, &in));

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rep;
    rig_refresh_sensors(&r, 20000U);
    in = rig_inputs(&r);
    (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
    VP_ASSERT_EQ_INT(VP_RTL_CRUISE_HOME, rep.state);
    float prev_carrot_n = rep.outer_sp.desired_pos_ned_m[0];

    /* SH2 Rev 4 fix: discontinuity pulse freezes carrot, while elapsed_ms continues advancing */
    uint32_t prev_elapsed = rep.elapsed_ms;
    r.gnss_out.discontinuity_detected = true;
    rig_refresh_sensors(&r, 20000U);
    in = rig_inputs(&r);
    (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
    VP_ASSERT_EQ_INT(VP_RTL_CRUISE_HOME, rep.state);
    VP_ASSERT_NEAR(prev_carrot_n, rep.outer_sp.desired_pos_ned_m[0], 1e-6f);
    VP_ASSERT_EQ_INT((int)(prev_elapsed + 20U), (int)rep.elapsed_ms);
}

static void rig_init_at(rtl_rig_t *r, uint32_t start_us) {
    rig_init(r);
    r->t_us = start_us;
    (void)vp_ahrs_init(&r->ahrs, &(vp_ahrs_config_t){0});
    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&r->ahrs, &acfg);
    r->imu.timestamp_us = start_us;
    vp_mag_sample_t mag = { start_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, start_us, &r->imu, &mag, &att);
    r->rc.timestamp_us = start_us;
    r->batt.timestamp_us = start_us;
    r->gnss.timestamp_us = start_us;
    r->nav.timestamp_us = start_us;
    r->nav.attitude_q = r->ahrs.q;
    r->nav.attitude_euler = att;
    vp_safety_init(&r->safety);
    vp_safety_fast_check(&r->safety, start_us, &r->imu, &r->rc, &att, false);
    vp_safety_update(&r->safety, start_us, &r->imu, &r->batt, &r->rc, &r->gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&r->safety));
}

static void test_rtl_timeout_and_uint32_rollover(void) {
    rtl_rig_t r;
    rig_init_at(&r, 0xFFFF0000U);
    vp_rtl_config_t rcfg = vp_rtl_default_config();
    rcfg.rtl_timeout_ms = 500U;
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_init(&r.rtl, &rcfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_capture_home_from_gnss(&r.rtl, &r.gnss_proc, &r.mission));

    r.nav.altitude_m = 16.0f;
    r.nav.pos_ned_m[0] = 50.0f;
    r.nav.pos_ned_m[2] = -16.0f;

    vp_mode_inputs_t in = rig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_start(&r.rtl, r.t_us, &r.nav, &r.mode_mgr, &in));

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_rtl_report_t rep;
    for (int i = 0; i < 40; ++i) {
        rig_refresh_sensors(&r, 20000U);
        in = rig_inputs(&r);
        (void)vp_rtl_step(&r.rtl, r.t_us, &r.gnss_out, &in, &r.mode_mgr, &r.mission, &r.loop, &motors, &outer, &rep);
        if (rep.state == VP_RTL_ABORTED) {
            break;
        }
    }
    VP_ASSERT_EQ_INT(VP_RTL_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_RTL_ERR_TIMEOUT, rep.last_error);
    VP_ASSERT_EQ_INT(VP_FM_LAND, r.mode_mgr.status.active_mode);
}

int main(void) {
    test_rtl_home_capture_and_reject_invalid();
    test_rtl_full_climb_cruise_hover_and_land_handoff();
    test_rtl_above_min_alt_keeps_current_altitude();
    test_rtl_gnss_discontinuity_freezes_without_crash();
    test_rtl_timeout_and_uint32_rollover();
    VP_TEST_SUMMARY("test_rtl");
}
