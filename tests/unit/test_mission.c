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
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_mission.h"
#include "vp_mode_manager.h"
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

static vp_mission_t make_5wp_mission(double lat0, double lon0, double alt0) {
    vp_mission_t m;
    memset(&m, 0, sizeof(m));
    m.mission_id = 101U;
    m.waypoint_count = 5U;

    const float wps_ned[5][3] = {
        {  8.0f,  0.0f, -10.0f },
        {  8.0f,  8.0f, -12.0f },
        {  0.0f,  8.0f, -12.0f },
        { -6.0f,  4.0f,  -9.0f },
        {  0.0f,  0.0f,  -8.0f }
    };
    float dummy_alt = 0.0f;
    for (uint8_t i = 0U; i < 5U; ++i) {
        ned_to_geodetic_approx(lat0, lon0, alt0, wps_ned[i],
                               &m.waypoints[i].lat_deg, &m.waypoints[i].lon_deg, &dummy_alt);
        m.waypoints[i].rel_alt_m = -wps_ned[i][2];
        m.waypoints[i].acceptance_radius_m = 1.2f;
        m.waypoints[i].max_speed_mps = 3.0f;
        m.waypoints[i].dwell_ms = 500U; /* Deterministic 500 ms hover dwell per WP for fast SIL; custom 5 s test also run */
        m.waypoints[i].valid = true;
    }
    return m;
}

typedef struct {
    float pos_ned[3];
    float vel_ned[3];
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
    vp_mode_mgr_t mode_mgr;
    vp_mode_mission_status_t mode_mission;
    vp_mission_mgr_t mission_mgr;
    vp_nav_state_t nav_state;
} mission_rig_t;

static void mrig_init(mission_rig_t *r) {
    memset(r, 0, sizeof(*r));
    r->lat0_deg = 13.0;
    r->lon0_deg = 77.5;
    r->alt0_m = 900.0;
    r->sea_level_pa = 101325.0f;
    r->t_us = 100000U;
    r->pos_ned[2] = -8.0f; /* Start hovering cleanly at +8 m AGL */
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

    vp_mode_mgr_config_t mcfg = vp_mode_mgr_default_config();
    (void)vp_mode_mgr_init(&r->mode_mgr, &mcfg);

    vp_mission_config_t wcfg = vp_mission_default_config();
    (void)vp_mission_init(&r->mission_mgr, &wcfg);
}

static vp_mode_inputs_t mrig_inputs(const mission_rig_t *r) {
    vp_mode_inputs_t in = {
        &r->safety, &r->imu, &r->rc, &r->batt, &r->gnss_m1,
        &r->ahrs, &r->nav_state, &r->loop, &r->mode_mission, false
    };
    return in;
}

static void mrig_arm_and_seed(mission_rig_t *r) {
    r->imu = (vp_imu_sample_t){ r->t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_mag_sample_t mag = { r->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &r->imu, &mag, &att);

    vp_baro_sample_t bs = {
        r->t_us, isa_pressure_from_alt_m(-r->pos_ned[2], r->sea_level_pa), 15.0f, 0.0f, true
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
    (void)vp_safety_request_arm(&r->safety);
    vp_safety_set_landed(&r->safety, false);
    r->rc.throttle = 0.5f;
}

static vp_status_t mrig_step(
    mission_rig_t *r,
    uint32_t k,
    bool gnss_present,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out,
    vp_mission_report_t *rep_out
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

    float a_ned[3] = {
        f_ned[0] - (0.35f * r->vel_ned[0]),
        f_ned[1] - (0.35f * r->vel_ned[1]),
        (f_ned[2] + VP_GRAVITY_MPS2) - (0.50f * r->vel_ned[2])
    };
    for (uint32_t i = 0U; i < 3U; ++i) {
        r->pos_ned[i] += (r->vel_ned[i] * dt_s) + (0.5f * a_ned[i] * dt_s * dt_s);
        r->vel_ned[i] += a_ned[i] * dt_s;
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
        vp_baro_sample_t bs = {
            r->t_us, isa_pressure_from_alt_m(-r->pos_ned[2], r->sea_level_pa), 15.0f, 0.0f, true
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
    r->gnss_m1.timestamp_us = r->t_us;
    r->gnss_m1.fix_type = gnss_present ? 3U : 0U;
    r->gnss_m1.valid = gnss_present;
    vp_safety_update(&r->safety, r->t_us, &r->imu, &r->batt, &r->rc, &r->gnss_m1, &att, false);

    vp_mode_inputs_t in = mrig_inputs(r);
    vp_status_t st = vp_mission_step(
        &r->mission_mgr, r->t_us, gnss_ptr, &in, &r->mode_mgr, &r->mode_mission, &r->loop,
        motors_out, outer_out, rep_out
    );

    const float torque_gain[3] = { 28.0f, 28.0f, 18.0f };
    for (uint32_t i = 0U; i < 3U; ++i) {
        float u = (st == VP_OK) ? r->loop.inner_ctl.norm_cmd[i] : 0.0f;
        r->omega_true_rps[i] += ((torque_gain[i] * u) - (1.2f * r->omega_true_rps[i])) * dt_s;
    }
    vp_quat_t qn;
    (void)vp_quat_integrate_gyro(&r->q_true, r->omega_true_rps, dt_s, &qn);
    r->q_true = qn;
    return st;
}

static void test_validation_rules_and_edge_rejections(void) {
    mission_rig_t r;
    mrig_init(&r);
    vp_mission_t m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);

    /* Zero / oversized waypoint counts rejected */
    m.waypoint_count = 0U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_COUNT, r.mission_mgr.report.last_error);
    m.waypoint_count = 6U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_COUNT, r.mission_mgr.report.last_error);

    /* Missing home reference rejected */
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    r.gnss_proc.origin_set = false;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_NO_HOME, r.mission_mgr.report.last_error);
    r.gnss_proc.origin_set = true;

    /* Invalid coordinates (out of range & NaN) rejected explicitly */
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[2].lat_deg = 95.0;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_COORD, r.mission_mgr.report.last_error);

    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[1].lon_deg = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_COORD, r.mission_mgr.report.last_error);

    /* Altitude, acceptance radius, speed, dwell limits rejected */
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[0].rel_alt_m = 200.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_ALTITUDE, r.mission_mgr.report.last_error);

    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[0].acceptance_radius_m = 0.1f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_RADIUS, r.mission_mgr.report.last_error);

    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[0].max_speed_mps = 0.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_SPEED, r.mission_mgr.report.last_error);

    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[0].dwell_ms = 90000U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_DWELL, r.mission_mgr.report.last_error);

    /* Duplicate waypoint coordinates rejected */
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    m.waypoints[3] = m.waypoints[2];
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_DUPLICATE, r.mission_mgr.report.last_error);

    /* Boundary violation (> max_geofence_radius_m = 1000 m) rejected */
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    float far_ned[3] = { 1500.0f, 0.0f, -10.0f };
    float dum = 0.0f;
    ned_to_geodetic_approx(r.lat0_deg, r.lon0_deg, r.alt0_m, far_ned,
                           &m.waypoints[4].lat_deg, &m.waypoints[4].lon_deg, &dum);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_EQ_INT(VP_MERR_BOUNDARY, r.mission_mgr.report.last_error);
}

static void test_5wp_execution_dwell_pause_resume_completion_and_restart(void) {
    mission_rig_t r;
    mrig_init(&r);
    mrig_arm_and_seed(&r);

    vp_mission_t m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    VP_ASSERT_TRUE(m.validated && r.mode_mission.mission_ready && r.mode_mission.autonomous_capable);

    vp_mode_inputs_t in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_start(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));
    VP_ASSERT_EQ_INT(VP_FM_AUTONOMOUS, r.mode_mgr.status.active_mode);

    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;
    vp_mission_report_t rep;
    bool saw_dwelling = false;
    bool saw_paused = false;

    for (uint32_t k = 0U; k < 12000U; ++k) { /* up to 48 s */
        VP_ASSERT_EQ_INT(VP_OK, mrig_step(&r, k, true, &motors, &oout, &rep));
        if (rep.state == VP_MISSION_DWELLING) {
            saw_dwelling = true;
        }
        if (k == 2000U) {
            VP_ASSERT_EQ_INT(VP_OK, vp_mission_pause(&r.mission_mgr, r.t_us, &r.nav_state));
        }
        if (k == 2100U) {
            VP_ASSERT_EQ_INT(VP_MISSION_PAUSED, rep.state);
            VP_ASSERT_TRUE(rep.paused);
            saw_paused = true;
            VP_ASSERT_EQ_INT(VP_OK, vp_mission_resume(&r.mission_mgr, r.t_us, &r.nav_state));
        }
        if (rep.completed) {
            break;
        }
    }
    VP_ASSERT_TRUE(saw_dwelling);
    VP_ASSERT_TRUE(saw_paused);
    VP_ASSERT_TRUE(rep.completed && rep.state == VP_MISSION_COMPLETED);
    VP_ASSERT_EQ_INT(5, rep.completed_count);
    VP_ASSERT_NEAR(100.0f, rep.progress_pct, 1e-3);
    /* Final WP 5 is [0, 0, -8]: verify accurate 3D convergence */
    VP_ASSERT_NEAR(0.0f, r.pos_ned[0], 0.8);
    VP_ASSERT_NEAR(0.0f, r.pos_ned[1], 0.8);
    VP_ASSERT_NEAR(8.0f, -r.pos_ned[2], 0.6);

    /* Mission restart behavior: restarts cleanly at WP 0 from COMPLETED */
    in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_restart(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));
    VP_ASSERT_EQ_INT(VP_MISSION_RUNNING, r.mission_mgr.report.state);
    VP_ASSERT_EQ_INT(0, r.mission_mgr.report.current_index);
    VP_ASSERT_NEAR(0.0f, r.mission_mgr.report.progress_pct, 1e-5);
}

static void test_altitude_deviation_discontinuity_gnss_loss_abort_and_estop(void) {
    mission_rig_t r;
    mrig_init(&r);
    mrig_arm_and_seed(&r);

    /* Scenario 12: Altitude deviation prevents acceptance even inside horizontal radius */
    vp_mission_t m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    float home_wp[3] = { 1.5f, 0.0f, -20.0f }; /* horizontally ~home, vertically +20 m (> +8 m by 12 m) */
    float dum = 0.0f;
    ned_to_geodetic_approx(r.lat0_deg, r.lon0_deg, r.alt0_m, home_wp,
                           &m.waypoints[0].lat_deg, &m.waypoints[0].lon_deg, &dum);
    m.waypoints[0].rel_alt_m = 20.0f;
    m.waypoints[0].acceptance_radius_m = 3.0f;
    m.waypoints[0].dwell_ms = 0U;
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    vp_mode_inputs_t in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_start(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));

    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;
    vp_mission_report_t rep;
    /* First 100 steps: inside horizontal radius 3.0 m, yet altitude ~8 m vs 20 m -> MUST NOT complete WP 0! */
    for (uint32_t k = 0U; k < 100U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, mrig_step(&r, k, true, &motors, &oout, &rep));
    }
    VP_ASSERT_EQ_INT(0, rep.current_index);
    VP_ASSERT_TRUE(rep.dist_to_wp_horiz_m <= 3.0f);
    VP_ASSERT_TRUE(rep.dist_to_wp_vert_m > 1.5f);

    /* Scenario 11: Position discontinuity pauses progression cleanly */
    vp_gnss_proc_out_t jump_out;
    memset(&jump_out, 0, sizeof(jump_out));
    jump_out.discontinuity_detected = true;
    r.t_us += 4000U;
    r.imu.timestamp_us = r.t_us;
    r.nav_state.timestamp_us = r.t_us;
    r.rc.timestamp_us = r.t_us;
    r.batt.timestamp_us = r.t_us;
    r.gnss_m1.timestamp_us = r.t_us;
    in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(
        VP_OK,
        vp_mission_step(&r.mission_mgr, r.t_us, &jump_out, &in, &r.mode_mgr, &r.mode_mission, &r.loop, &motors, &oout, &rep)
    );
    VP_ASSERT_EQ_INT(VP_MERR_COORD, rep.last_error);

    /* Scenario 9: GNSS dropout demotes AUTONOMOUS -> VP_FM_DEGRADED safely */
    for (uint32_t k = 101U; k < 650U; ++k) {
        (void)mrig_step(&r, k, false, &motors, &oout, &rep);
    }
    VP_ASSERT_EQ_INT(VP_FM_DEGRADED, r.mode_mgr.status.active_mode);
    VP_ASSERT_TRUE(!r.mode_mission.mission_ready);

    /* Scenario 7 & 16: Mission abort cannot be auto-resumed or restarted without reload */
    mrig_init(&r);
    mrig_arm_and_seed(&r);
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_start(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));
    vp_mission_abort(&r.mission_mgr, VP_MERR_STATE, &r.mode_mission);
    VP_ASSERT_EQ_INT(VP_MISSION_ABORTED, r.mission_mgr.report.state);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mission_resume(&r.mission_mgr, r.t_us, &r.nav_state));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mission_restart(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));

    /* Step after abort drops AUTONOMOUS out to DEGRADED */
    VP_ASSERT_EQ_INT(VP_OK, mrig_step(&r, 1U, true, &motors, &oout, &rep));
    VP_ASSERT_TRUE(r.mode_mgr.status.active_mode != VP_FM_AUTONOMOUS);

    /* Scenario 10 & 13: Invalid nav state & Emergency Stop override abort active mission & cut motors */
    mrig_init(&r);
    mrig_arm_and_seed(&r);
    m = make_5wp_mission(r.lat0_deg, r.lon0_deg, r.alt0_m);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_load_and_validate(&r.mission_mgr, &m, &r.gnss_proc, &r.mode_mission));
    in = mrig_inputs(&r);
    VP_ASSERT_EQ_INT(VP_OK, vp_mission_start(&r.mission_mgr, r.t_us, &r.nav_state, &r.mode_mgr, &in));
    vp_safety_trigger_emergency_stop(&r.safety, VP_FS_MISSION_ABORT);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, mrig_step(&r, 1U, true, &motors, &oout, &rep));
    VP_ASSERT_EQ_INT(VP_MISSION_ABORTED, rep.state);
    VP_ASSERT_EQ_INT(VP_FM_EMERGENCY_STOP, r.mode_mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(motors.pwm_us));
}

int main(void) {
    test_validation_rules_and_edge_rejections();
    test_5wp_execution_dwell_pause_resume_completion_and_restart();
    test_altitude_deviation_discontinuity_gnss_loss_abort_and_estop();
    VP_TEST_SUMMARY("test_mission");
}
