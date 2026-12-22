#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_baro_proc.h"
#include "vp_gnss_proc.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_land.h"
#include "vp_mixer.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_quat.h"
#include <math.h>
#include <string.h>

static bool safety_auth_cb(const void *ctx) {
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

static float isa_pressure_from_alt_m(float alt_m, float sea_level_pa) {
    float ratio = 1.0f - (alt_m / 44330.0f);
    return sea_level_pa * powf(ratio, 1.0f / 0.19029495f);
}

static void ned_to_geodetic_approx(
    double lat0_deg,
    double lon0_deg,
    double alt0_m,
    const float ned_m[3],
    double *out_lat_deg,
    double *out_lon_deg,
    float *out_alt_m
) {
    const double deg2rad = 3.14159265358979323846 / 180.0;
    const double a = 6378137.0;
    const double e2 = 6.69437999014e-3;
    double lat_rad = lat0_deg * deg2rad;
    double s = sin(lat_rad);
    double d = 1.0 - (e2 * s * s);
    double sd = sqrt(d);
    double rn = (a * (1.0 - e2)) / (d * sd);
    double rm_cos = (a / sd) * cos(lat_rad);

    *out_lat_deg = lat0_deg + ((double)ned_m[0] / rn) / deg2rad;
    *out_lon_deg = lon0_deg + ((double)ned_m[1] / rm_cos) / deg2rad;
    *out_alt_m = (float)(alt0_m - (double)ned_m[2]);
}

typedef struct {
    float pos_ned[3];
    float vel_ned[3];
    float ground_alt_m;
    float baro_bias_m;
    vp_quat_t q_true;
    float omega_true_rps[3];
    double lat0_deg;
    double lon0_deg;
    double alt0_m;
    float sea_level_pa;
    uint32_t t_us;
    vp_ahrs_t ahrs;
    vp_baro_proc_t baro_proc;
    vp_gnss_proc_t gnss_proc;
    vp_nav_est_t nav;
    vp_baro_proc_out_t last_baro;
    vp_gnss_proc_out_t last_gnss;
    vp_imu_sample_t imu;
    vp_rc_input_t rc;
    vp_battery_sample_t batt;
    vp_gnss_sample_t gnss_m1;
    vp_flight_loop_t loop;
    vp_safety_ctx_t safety;
    vp_nav_state_t nav_state;
    vp_land_ctx_t land;
} land_rig_t;

static void lrig_init(land_rig_t *r, float start_alt_m) {
    memset(r, 0, sizeof(*r));
    r->lat0_deg = 13.0;
    r->lon0_deg = 77.5;
    r->alt0_m = 900.0;
    r->sea_level_pa = 101325.0f;
    r->t_us = 100000U;
    r->pos_ned[0] = 3.0f;
    r->pos_ned[1] = -2.0f;
    r->pos_ned[2] = -start_alt_m;
    r->q_true = vp_quat_identity();

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&r->ahrs, &acfg);

    vp_baro_proc_config_t bcfg = vp_baro_proc_default_config();
    bcfg.ref_samples = 1U;
    (void)vp_baro_proc_init(&r->baro_proc, &bcfg);
    (void)vp_baro_proc_set_ref_pressure(&r->baro_proc, r->sea_level_pa);

    vp_gnss_proc_config_t gcfg = vp_gnss_proc_default_config();
    (void)vp_gnss_proc_init(&r->gnss_proc, &gcfg);
    (void)vp_gnss_proc_set_origin(&r->gnss_proc, r->lat0_deg, r->lon0_deg, r->alt0_m);

    vp_nav_est_config_t ncfg = vp_nav_est_default_config();
    (void)vp_nav_est_init(&r->nav, &ncfg);

    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    vp_pos_ctl_config_t pos_cfg = vp_pos_ctl_default_config();
    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    att_cfg.kp_roll = 5.5f;
    att_cfg.kp_pitch = 5.5f;
    att_cfg.kp_yaw = 3.0f;
    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    for (uint32_t i = 0U; i < 2U; ++i) {
        rate_cfg.axis_cfg[i].kp = 0.35f;
        rate_cfg.axis_cfg[i].ki = 0.45f;
        rate_cfg.axis_cfg[i].kd = 0.012f;
    }
    rate_cfg.axis_cfg[2].kp = 0.45f;
    rate_cfg.axis_cfg[2].ki = 0.60f;
    (void)vp_flight_loop_init(&r->loop, &alt_cfg, &pos_cfg, &att_cfg, &rate_cfg);

    (void)vp_hal_init();
    (void)vp_hal_pwm_init();
    vp_safety_init(&r->safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &r->safety);

    vp_land_config_t lcfg = vp_land_default_config();
    (void)vp_land_init(&r->land, &lcfg);

    /* P62-SA-01 / P62-NC-01: Register & lock SH1 producers so landing uses validated AGL evidence. */
    vp_evidence_handle_t h_caps, h_land, h_lift;
    (void)vp_safety_register_evidence_producer(&r->safety, VP_EVID_ROLE_CAPS, &h_caps);
    (void)vp_safety_register_evidence_producer(&r->safety, VP_EVID_ROLE_LAND, &h_land);
    (void)vp_safety_register_evidence_producer(&r->safety, VP_EVID_ROLE_LIFTOFF, &h_lift);
    (void)vp_safety_lock_producers(&r->safety);
    vp_land_set_evidence_producer(&r->land, &h_land);
}

static void lrig_arm_and_seed(land_rig_t *r) {
    r->imu = (vp_imu_sample_t){ r->t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_mag_sample_t mag = { r->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &r->imu, &mag, &att);

    float baro_alt_m = -r->pos_ned[2] + r->baro_bias_m;
    vp_baro_sample_t bs = {
        r->t_us, isa_pressure_from_alt_m(baro_alt_m, r->sea_level_pa), 15.0f, 0.0f, true
    };
    (void)vp_baro_proc_step(&r->baro_proc, r->t_us, &bs, &r->last_baro);

    vp_gnss_nav_sample_t gs;
    memset(&gs, 0, sizeof(gs));
    gs.base.timestamp_us = r->t_us;
    ned_to_geodetic_approx(r->lat0_deg, r->lon0_deg, r->alt0_m, r->pos_ned,
                           &gs.base.lat_deg, &gs.base.lon_deg, &gs.base.alt_m);
    gs.base.fix_type = 3U;
    gs.base.satellites = 10U;
    gs.base.hdop = 1.0f;
    gs.base.valid = true;
    gs.vel_valid = true;
    (void)vp_gnss_proc_step(&r->gnss_proc, r->t_us, &gs, &r->last_gnss);
    (void)vp_nav_est_step(&r->nav, r->t_us, &r->imu, &r->ahrs, &r->last_baro, &r->last_gnss, &r->nav_state);

    r->rc = (vp_rc_input_t){ r->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    r->batt = (vp_battery_sample_t){ r->t_us, 15.8f, 2.0f, 90.0f, true };
    r->gnss_m1 = (vp_gnss_sample_t){ r->t_us, r->lat0_deg, r->lon0_deg, (float)r->alt0_m, 3U, 10U, 1.0f, true };
    vp_safety_update(&r->safety, r->t_us, &r->imu, &r->batt, &r->rc, &r->gnss_m1, &att, false);
    vp_safety_set_landed(&r->safety, true);
    (void)vp_safety_request_arm(&r->safety);
    vp_safety_set_landed(&r->safety, false);
    r->rc.throttle = 0.5f;
}

static vp_status_t lrig_step(
    land_rig_t *r,
    uint32_t k,
    bool gnss_present,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out,
    vp_land_report_t *rep_out
) {
    const float dt_s = 0.004f;
    r->t_us += 4000U;

    const float hover_norm = r->loop.alt_ctl.config.thrust_cfg.hover_thrust_norm;
    float t_norm = (r->loop.last_outer.valid && r->loop.last_outer.thrust.authorized)
                       ? r->loop.last_outer.thrust.norm
                       : hover_norm;
    float spec_z_b = -(1.0f + (t_norm - hover_norm)) * VP_GRAVITY_MPS2;
    float f_b[3] = { 0.0f, 0.0f, spec_z_b };
    float f_ned[3];
    (void)vp_quat_rotate_vec(&r->q_true, f_b, f_ned);

    /* Attitude tilt proxy driven by outer controller roll/pitch setpoints */
    if (r->loop.last_outer.valid) {
        float roll_rad = r->loop.last_outer.att_sp.roll_deg * VP_DEG_TO_RAD_F;
        float pitch_rad = r->loop.last_outer.att_sp.pitch_deg * VP_DEG_TO_RAD_F;
        (void)vp_quat_from_euler_rad(roll_rad, pitch_rad, 0.0f, &r->q_true);
    }

    float a_ned[3] = {
        f_ned[0] - (0.45f * r->vel_ned[0]),
        f_ned[1] - (0.45f * r->vel_ned[1]),
        (f_ned[2] + VP_GRAVITY_MPS2) - (0.50f * r->vel_ned[2])
    };
    for (uint32_t i = 0U; i < 3U; ++i) {
        r->pos_ned[i] += (r->vel_ned[i] * dt_s) + (0.5f * a_ned[i] * dt_s * dt_s);
        r->vel_ned[i] += a_ned[i] * dt_s;
    }

    /* Rigid ground contact plane at z = -ground_alt_m */
    float ground_ned_d = -r->ground_alt_m;
    if (r->pos_ned[2] >= ground_ned_d) {
        r->pos_ned[2] = ground_ned_d;
        if (r->vel_ned[2] > 0.0f) {
            r->vel_ned[2] = 0.0f;
            a_ned[2] = 0.0f;
        }
        r->vel_ned[0] *= 0.70f;
        r->vel_ned[1] *= 0.70f;
    }

    float f_true_ned[3] = { a_ned[0], a_ned[1], a_ned[2] - VP_GRAVITY_MPS2 };
    r->imu.timestamp_us = r->t_us;
    (void)vp_quat_rotate_vec_inv(&r->q_true, f_true_ned, r->imu.accel_mps2);
    for (uint32_t i = 0U; i < 3U; ++i) {
        r->imu.gyro_rps[i] = r->omega_true_rps[i];
    }
    r->imu.valid = true;

    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    vp_mag_sample_t mag = { r->t_us, {0}, true };
    (void)vp_quat_rotate_vec_inv(&r->q_true, mag_ned, mag.field_ut);

    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &r->imu, &mag, &att);

    if ((k % 5U) == 0U) {
        float baro_alt_m = -r->pos_ned[2] + r->baro_bias_m;
        vp_baro_sample_t bs = {
            r->t_us, isa_pressure_from_alt_m(baro_alt_m, r->sea_level_pa), 15.0f, 0.0f, true
        };
        (void)vp_baro_proc_step(&r->baro_proc, r->t_us, &bs, &r->last_baro);
    }

    const vp_gnss_proc_out_t *gnss_ptr = NULL;
    if (gnss_present) {
        if ((k % 25U) == 0U) {
            vp_gnss_nav_sample_t gs;
            memset(&gs, 0, sizeof(gs));
            gs.base.timestamp_us = r->t_us;
            ned_to_geodetic_approx(r->lat0_deg, r->lon0_deg, r->alt0_m, r->pos_ned,
                                   &gs.base.lat_deg, &gs.base.lon_deg, &gs.base.alt_m);
            gs.base.fix_type = 3U;
            gs.base.satellites = 10U;
            gs.base.hdop = 1.0f;
            gs.base.valid = true;
            gs.vel_ned_mps[0] = r->vel_ned[0];
            gs.vel_ned_mps[1] = r->vel_ned[1];
            gs.vel_ned_mps[2] = r->vel_ned[2];
            gs.vel_valid = true;
            (void)vp_gnss_proc_step(&r->gnss_proc, r->t_us, &gs, &r->last_gnss);
        }
        gnss_ptr = &r->last_gnss;
    }

    (void)vp_nav_est_step(&r->nav, r->t_us, &r->imu, &r->ahrs, &r->last_baro, gnss_ptr, &r->nav_state);

    r->rc.timestamp_us = r->t_us;
    r->batt.timestamp_us = r->t_us;
    if (gnss_present) {
        r->gnss_m1.timestamp_us = r->t_us;
        r->gnss_m1.valid = true;
    } else {
        r->gnss_m1.valid = false;
    }
    if ((k % 5U) == 0U) {
        vp_safety_update(&r->safety, r->t_us, &r->imu, &r->batt, &r->rc, &r->gnss_m1, &att, false);
    }

    const vp_alt_ctl_out_t *alt_out_ptr = r->loop.last_outer.alt_ctl_active
                                              ? &r->loop.last_outer.alt_out
                                              : NULL;
    vp_land_set_agl_sample(
        &r->land,
        r->t_us,
        -r->pos_ned[2] - (-r->ground_alt_m),
        1.0f,
        VP_CONTACT_ABSENT,
        true
    );
    vp_status_t lst = vp_land_step(&r->land, r->t_us, &r->safety, &r->nav_state, alt_out_ptr, rep_out);
    if (lst == VP_OK && rep_out->setpoint_valid) {
        (void)vp_flight_loop_step(
            &r->loop, &r->safety, r->t_us, &rep_out->outer_sp,
            &r->nav_state, &r->ahrs, &r->imu, motors_out, outer_out
        );
    } else {
        vp_mixer_output_disarmed(motors_out);
        memset(outer_out, 0, sizeof(*outer_out));
        vp_thrust_cmd_disarmed(&outer_out->thrust);
    }
    return lst;
}

static vp_nav_state_t make_healthy_nav(uint32_t t_us, float alt_m, float vvel_mps, bool gnss_ok) {
    vp_nav_state_t nav;
    memset(&nav, 0, sizeof(nav));
    nav.timestamp_us = t_us;
    nav.pos_ned_m[0] = 2.0f;
    nav.pos_ned_m[1] = -1.5f;
    nav.pos_ned_m[2] = -alt_m;
    nav.vel_ned_mps[2] = -vvel_mps;
    nav.altitude_m = alt_m;
    nav.vertical_vel_mps = vvel_mps;
    nav.attitude_q = vp_quat_identity();
    nav.attitude_healthy = true;
    nav.alt_valid = true;
    nav.imu_fresh = true;
    nav.baro_fresh = true;
    nav.pos_valid = gnss_ok;
    nav.vel_valid = gnss_ok;
    nav.gnss_fresh = gnss_ok;
    nav.health.healthy = true;
    nav.health.baro_valid = true;
    nav.health.gnss_pos_valid = gnss_ok;
    nav.health.gnss_vel_valid = gnss_ok;
    nav.health.state = gnss_ok ? VP_NAV_STATE_HEALTHY : VP_NAV_STATE_DEGRADED_NO_GNSS;
    return nav;
}

static void test_land_init_and_validation(void) {
    vp_land_ctx_t ctx;
    vp_land_config_t cfg = vp_land_default_config();
    vp_land_report_t rep;

    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(NULL, &cfg));
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(&ctx, NULL));

    vp_land_config_t bad = cfg;
    bad.fast_descent_mps = -0.5f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(&ctx, &bad));

    bad = cfg;
    bad.final_descent_mps = cfg.fast_descent_mps + 0.5f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(&ctx, &bad));

    bad = cfg;
    bad.slow_down_alt_m = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(&ctx, &bad));

    bad = cfg;
    bad.td_confirm_ms = 0U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_land_init(&ctx, &bad));

    memset(&ctx, 0, sizeof(ctx));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_land_step(&ctx, 1000U, NULL, NULL, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ERR_UNINIT, rep.last_error);

    VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&ctx, &cfg));
    VP_ASSERT_EQ_INT(VP_LAND_IDLE, ctx.state);

    /* Unarmed safety rejects start */
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_nav_state_t nav = make_healthy_nav(10000U, 5.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_land_start(&ctx, 10000U, &safety, &nav));
    VP_ASSERT_EQ_INT(VP_LAND_IDLE, ctx.state);
}

static void test_land_nominal_two_stage_descent_and_touchdown(void) {
    land_rig_t r;
    lrig_init(&r, 8.0f);
    lrig_arm_and_seed(&r);

    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&r.land, r.t_us, &r.safety, &r.nav_state));
    VP_ASSERT_EQ_INT(VP_LAND_ALIGN_HOLD, r.land.state);

    bool saw_fast = false;
    bool saw_final = false;
    bool saw_td_confirm = false;
    bool completed = false;
    float prev_cmd_alt = r.land.cmd_alt_m;

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_land_report_t rep;
    memset(&rep, 0, sizeof(rep));

    for (uint32_t k = 1U; k <= 5000U; ++k) {
        vp_status_t st = lrig_step(&r, k, true, &motors, &outer, &rep);
        VP_ASSERT_EQ_INT(VP_OK, st);

        if (rep.state == VP_LAND_FAST_DESCENT) {
            saw_fast = true;
            VP_ASSERT_TRUE(rep.horiz_hold_active);
            VP_ASSERT_EQ_INT(VP_OUTER_REQ_POS_HOLD, rep.outer_sp.req_mode);
            VP_ASSERT_NEAR(r.land.config.fast_descent_mps, rep.target_descent_mps, 1e-4);
        }
        if (rep.state == VP_LAND_FINAL_APPROACH) {
            saw_final = true;
            VP_ASSERT_NEAR(r.land.config.final_descent_mps, rep.target_descent_mps, 1e-4);
        }
        if (rep.state == VP_LAND_TOUCHDOWN_CONFIRM) {
            saw_td_confirm = true;
        }
        /* Monotonic non-increasing vertical setpoint (bumpless transition) */
        VP_ASSERT_TRUE(rep.cmd_alt_m <= (prev_cmd_alt + 1e-4f));
        prev_cmd_alt = rep.cmd_alt_m;

        if (rep.state == VP_LAND_COMPLETE) {
            completed = true;
            break;
        }
    }

    VP_ASSERT_TRUE(saw_fast);
    VP_ASSERT_TRUE(saw_final);
    VP_ASSERT_TRUE(saw_td_confirm);
    VP_ASSERT_TRUE(completed);
    VP_ASSERT_TRUE(rep.landed_confirmed);
    VP_ASSERT_TRUE(!rep.setpoint_valid);
    VP_ASSERT_EQ_INT(VP_OUTER_REQ_DISABLED, rep.outer_sp.req_mode);
    VP_ASSERT_TRUE(r.safety.landed);
    VP_ASSERT_NEAR(0.0f, -r.pos_ned[2], 0.05f);

    /* M1 landed -> disarm handoff */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_disarm(&r.safety, false));
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&r.safety));

    /* Post-disarm step preserves VP_LAND_COMPLETE cleanly */
    VP_ASSERT_EQ_INT(VP_OK, lrig_step(&r, 5001U, true, &motors, &outer, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_COMPLETE, rep.state);
    VP_ASSERT_TRUE(rep.landed_confirmed);
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[m]);
    }
}

static void test_land_baro_drift_touchdown(void) {
    land_rig_t r;
    lrig_init(&r, 4.0f);
    /* Simulate +0.85 m positive barometer drift: ground contact occurs at baro alt +0.85 m */
    r.baro_bias_m = 0.85f;
    lrig_arm_and_seed(&r);

    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&r.land, r.t_us, &r.safety, &r.nav_state));

    bool completed = false;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_land_report_t rep;

    for (uint32_t k = 1U; k <= 5000U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, lrig_step(&r, k, false, &motors, &outer, &rep));
        if (rep.state == VP_LAND_COMPLETE) {
            completed = true;
            break;
        }
    }

    VP_ASSERT_TRUE(completed);
    VP_ASSERT_TRUE(rep.landed_confirmed);
    VP_ASSERT_TRUE(r.safety.landed);
    VP_ASSERT_TRUE(r.nav_state.altitude_m > 0.5f);
}

static void test_land_touchdown_bounce_and_u32_rollover(void) {
    vp_land_ctx_t ctx;
    vp_land_config_t cfg = vp_land_default_config();
    cfg.align_hold_ms = 100U;
    cfg.td_confirm_ms = 600U;
    VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&ctx, &cfg));

    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_evidence_handle_t h_caps, h_land, h_lift;
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_CAPS, &h_caps);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LAND, &h_land);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LIFTOFF, &h_lift);
    (void)vp_safety_lock_producers(&safety);
    vp_land_set_evidence_producer(&ctx, &h_land);
    safety.arm_state = VP_ARM_ARMED;
    vp_safety_set_landed(&safety, false);

    /* Start just before uint32_t rollover to verify wraparound-safe debounce */
    uint32_t t_us = 0xFFFF0000U;
    vp_nav_state_t nav = make_healthy_nav(t_us, 1.0f, -0.35f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));

    vp_alt_ctl_out_t alt_out;
    memset(&alt_out, 0, sizeof(alt_out));
    alt_out.valid = true;
    alt_out.thrust.valid = true;
    alt_out.thrust.authorized = true;
    alt_out.thrust.norm = 0.45f;
    alt_out.desired_climb_mps = -0.35f;

    vp_land_report_t rep;
    /* Advance past align_hold_ms -> FINAL_APPROACH */
    for (uint32_t i = 0U; i < 15U; ++i) {
        t_us += 10000U;
        nav.timestamp_us = t_us;
        VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, &alt_out, &rep));
    }
    VP_ASSERT_EQ_INT(VP_LAND_FINAL_APPROACH, rep.state);

    /* Ramp cmd_alt_m below nav.altitude_m, simulate ground contact for 300 ms */
    for (uint32_t i = 0U; i < 100U; ++i) {
        t_us += 10000U;
        nav.timestamp_us = t_us;
        VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, &alt_out, &rep));
    }
    nav.vertical_vel_mps = 0.02f;
    alt_out.thrust.norm = 0.15f;
    alt_out.desired_climb_mps = -0.50f;

    for (uint32_t i = 0U; i < 30U; ++i) {
        t_us += 10000U;
        nav.timestamp_us = t_us;
        VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, &alt_out, &rep));
    }
    VP_ASSERT_EQ_INT(VP_LAND_TOUCHDOWN_CONFIRM, rep.state);
    VP_ASSERT_TRUE(!rep.landed_confirmed);

    /* Bounce upward -> resets debounce and returns to FINAL_APPROACH */
    nav.vertical_vel_mps = 0.40f;
    alt_out.thrust.norm = 0.40f;
    t_us += 10000U;
    nav.timestamp_us = t_us;
    VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, &alt_out, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_FINAL_APPROACH, rep.state);
    VP_ASSERT_EQ_INT(0U, rep.td_debounce_ms);

    /* Now settle continuously across uint32_t 0xFFFFFFFF -> 0x00000000 rollover */
    nav.vertical_vel_mps = 0.0f;
    alt_out.thrust.norm = 0.12f;
    alt_out.desired_climb_mps = -0.45f;
    t_us = 0xFFFC0000U; /* Jump forward cleanly within max_step_dt_ms? No, step smoothly across boundary */
    /* Step smoothly from current t_us (~0x00130000 or near rollover): reset at 0xFFF80000U */
        VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&ctx, &cfg));
    vp_land_set_evidence_producer(&ctx, &h_land);
    t_us = 0xFFF80000U; /* ~524 ms before uint32 rollover */
    nav = make_healthy_nav(t_us, 0.5f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    for (uint32_t i = 0U; i < 120U; ++i) {
        t_us += 10000U; /* Crosses 0xFFFFFFFF -> 0x00000000 mid-debounce */
        nav.timestamp_us = t_us;
        if (i > 45U) {
            alt_out.thrust.norm = 0.12f;
            alt_out.desired_climb_mps = -0.45f;
        } else {
            alt_out.thrust.norm = 0.48f;
            alt_out.desired_climb_mps = -0.35f;
        }
        vp_land_set_agl_sample(&ctx, t_us, (i > 45U) ? 0.05f : 0.50f, 1.0f, VP_CONTACT_ABSENT, true);
        VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, &alt_out, &rep));
        if (rep.state == VP_LAND_COMPLETE) {
            break;
        }
    }
    VP_ASSERT_EQ_INT(VP_LAND_COMPLETE, rep.state);
    VP_ASSERT_TRUE(rep.landed_confirmed);
    VP_ASSERT_TRUE(safety.landed);
}

static void test_land_gnss_loss_graceful_leveled_descent(void) {
    land_rig_t r;
    lrig_init(&r, 7.0f);
    lrig_arm_and_seed(&r);

    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&r.land, r.t_us, &r.safety, &r.nav_state));

    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer;
    vp_land_report_t rep;
    bool saw_pos_hold = false;
    bool saw_leveled_alt_hold = false;
    bool completed = false;

    for (uint32_t k = 1U; k <= 5000U; ++k) {
        bool gnss_on = (k < 400U); /* Drop GNSS mid-descent at t = 1.6 s */
        VP_ASSERT_EQ_INT(VP_OK, lrig_step(&r, k, gnss_on, &motors, &outer, &rep));

        if (gnss_on && rep.state == VP_LAND_FAST_DESCENT) {
            saw_pos_hold = (rep.outer_sp.req_mode == VP_OUTER_REQ_POS_HOLD);
        }
        if (!gnss_on && rep.setpoint_valid) {
            VP_ASSERT_TRUE(!rep.horiz_hold_active);
            VP_ASSERT_EQ_INT(VP_OUTER_REQ_ALT_HOLD, rep.outer_sp.req_mode);
            VP_ASSERT_NEAR(0.0f, rep.outer_sp.manual_att.roll_deg, 1e-6);
            VP_ASSERT_NEAR(0.0f, rep.outer_sp.manual_att.pitch_deg, 1e-6);
            saw_leveled_alt_hold = true;
        }
        if (rep.state == VP_LAND_COMPLETE) {
            completed = true;
            break;
        }
    }

    VP_ASSERT_TRUE(saw_pos_hold);
    VP_ASSERT_TRUE(saw_leveled_alt_hold);
    VP_ASSERT_TRUE(completed);
    VP_ASSERT_TRUE(r.safety.landed);
}

static void test_land_fault_abort_and_safety_lockout(void) {
    vp_land_ctx_t ctx;
    vp_land_config_t cfg = vp_land_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&ctx, &cfg));

    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_evidence_handle_t h_caps, h_land, h_lift;
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_CAPS, &h_caps);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LAND, &h_land);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LIFTOFF, &h_lift);
    (void)vp_safety_lock_producers(&safety);
    vp_land_set_evidence_producer(&ctx, &h_land);
    safety.arm_state = VP_ARM_ARMED;
    vp_safety_set_landed(&safety, false);

    uint32_t t_us = 100000U;
    vp_nav_state_t nav = make_healthy_nav(t_us, 6.0f, 0.0f, true);
    vp_land_report_t rep;

    /* 1. Altitude loss -> immediate abort */
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    t_us += 10000U;
    nav.timestamp_us = t_us;
    nav.alt_valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_land_step(&ctx, t_us, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_LAND_ERR_ALT_INVALID, rep.last_error);
    VP_ASSERT_TRUE(!rep.setpoint_valid);
    VP_ASSERT_TRUE(!safety.landed);

    /* 2. IMU fault -> immediate abort */
    nav = make_healthy_nav(t_us, 6.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    t_us += 10000U;
    nav.timestamp_us = t_us;
    nav.imu_fresh = false;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_land_step(&ctx, t_us, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_LAND_ERR_IMU_FAULT, rep.last_error);

    /* 3. Stale nav timeout -> immediate abort */
    nav = make_healthy_nav(t_us, 6.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    t_us += (cfg.nav_timeout_ms + 10U) * 1000U;
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_land_step(&ctx, t_us, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_LAND_ERR_NAV_TIMEOUT, rep.last_error);

    /* 4. M1 E-STOP / disarm lockout -> immediate abort */
    nav = make_healthy_nav(t_us, 6.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    t_us += 10000U;
    nav.timestamp_us = t_us;
    vp_safety_trigger_emergency_stop(&safety, VP_FS_MISSION_ABORT);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_land_step(&ctx, t_us, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_LAND_ERR_SAFETY_LOCK, rep.last_error);
}

static void test_land_pilot_override_abort_and_restart(void) {
    vp_land_ctx_t ctx;
    vp_land_config_t cfg = vp_land_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&ctx, &cfg));

    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_evidence_handle_t h_caps, h_land, h_lift;
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_CAPS, &h_caps);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LAND, &h_land);
    (void)vp_safety_register_evidence_producer(&safety, VP_EVID_ROLE_LIFTOFF, &h_lift);
    (void)vp_safety_lock_producers(&safety);
    vp_land_set_evidence_producer(&ctx, &h_land);
    safety.arm_state = VP_ARM_ARMED;
    vp_safety_set_landed(&safety, false);

    uint32_t t_us = 200000U;
    vp_nav_state_t nav = make_healthy_nav(t_us, 5.0f, 0.0f, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));

    vp_land_report_t rep;
    t_us += 10000U;
    nav.timestamp_us = t_us;
    VP_ASSERT_EQ_INT(VP_OK, vp_land_step(&ctx, t_us, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ALIGN_HOLD, rep.state);

    /* Explicit pilot override abort */
    VP_ASSERT_EQ_INT(VP_OK, vp_land_abort(&ctx, VP_LAND_ERR_ABORTED_BY_USER));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, ctx.state);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_land_step(&ctx, t_us + 10000U, &safety, &nav, NULL, &rep));
    VP_ASSERT_EQ_INT(VP_LAND_ABORTED, rep.state);
    VP_ASSERT_TRUE(!rep.landed_confirmed);
    VP_ASSERT_TRUE(!rep.setpoint_valid);

    /* Clean re-start after abort */
    t_us += 20000U;
    nav.timestamp_us = t_us;
    nav.altitude_m = 2.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_land_start(&ctx, t_us, &safety, &nav));
    VP_ASSERT_EQ_INT(VP_LAND_ALIGN_HOLD, ctx.state);
    VP_ASSERT_NEAR(2.0f, ctx.cmd_alt_m, 1e-6);
}

int main(void) {
    test_land_init_and_validation();
    test_land_nominal_two_stage_descent_and_touchdown();
    test_land_baro_drift_touchdown();
    test_land_touchdown_bounce_and_u32_rollover();
    test_land_gnss_loss_graceful_leveled_descent();
    test_land_fault_abort_and_safety_lockout();
    test_land_pilot_override_abort_and_restart();
    VP_TEST_SUMMARY("test_landing");
}
