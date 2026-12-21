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
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_quat.h"
#include "vp_thrust_alloc.h"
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
    vp_flight_loop_t loop;
    vp_safety_ctx_t safety;
    vp_nav_state_t nav_state;
} sil_3d_rig_t;

static void rig3d_init(sil_3d_rig_t *r, float yaw0_deg) {
    memset(r, 0, sizeof(*r));
    r->lat0_deg = 13.0;
    r->lon0_deg = 77.5;
    r->alt0_m = 900.0;
    r->sea_level_pa = 101325.0f;
    r->t_us = 100000U;
    (void)vp_quat_from_euler_rad(0.0f, 0.0f, yaw0_deg * VP_DEG_TO_RAD_F, &r->q_true);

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
}

static void rig3d_arm_clean(sil_3d_rig_t *r) {
    float f_ned[3] = { 0.0f, 0.0f, -VP_GRAVITY_MPS2 };
    vp_imu_sample_t imu = { r->t_us, {0}, {0}, true };
    (void)vp_quat_rotate_vec_inv(&r->q_true, f_ned, imu.accel_mps2);

    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    vp_mag_sample_t mag = { r->t_us, {0}, true };
    (void)vp_quat_rotate_vec_inv(&r->q_true, mag_ned, mag.field_ut);

    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &imu, &mag, &att);

    vp_battery_sample_t batt = { r->t_us, 15.8f, 2.0f, 90.0f, true };
    vp_rc_input_t rc = { r->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    vp_gnss_sample_t gnss = { r->t_us, r->lat0_deg, r->lon0_deg, (float)r->alt0_m, 3U, 10U, 1.0f, true };
    vp_safety_update(&r->safety, r->t_us, &imu, &batt, &rc, &gnss, &att, false);
    (void)vp_safety_request_arm(&r->safety);
}

static vp_status_t rig3d_step(
    sil_3d_rig_t *r,
    uint32_t k,
    const vp_outer_setpoint_t *sp,
    const float dist_ned[3],
    float baro_noise_m,
    bool baro_present,
    const float gnss_noise_ned[3],
    bool gnss_present,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out
) {
    const float dt_s = 0.004f; /* 250 Hz */
    r->t_us += 4000U;

    /* 1. Compute specific force & rigid-body acceleration from last outer/inner commands */
    const float hover_norm = r->loop.alt_ctl.config.thrust_cfg.hover_thrust_norm;
    float t_norm = (r->loop.last_outer.valid && r->loop.last_outer.thrust.authorized)
                       ? r->loop.last_outer.thrust.norm
                       : hover_norm;
    float thrust_g = 1.0f + (1.0f * (t_norm - hover_norm));
    float spec_z_b = -thrust_g * VP_GRAVITY_MPS2;
    float f_b[3] = { 0.0f, 0.0f, spec_z_b };
    float f_ned[3];
    (void)vp_quat_rotate_vec(&r->q_true, f_b, f_ned);

    const float drag_horiz = 0.35f;
    const float drag_vert = 0.50f;
    float a_ned[3] = {
        f_ned[0] - (drag_horiz * r->vel_ned[0]) + (dist_ned != NULL ? dist_ned[0] : 0.0f),
        f_ned[1] - (drag_horiz * r->vel_ned[1]) + (dist_ned != NULL ? dist_ned[1] : 0.0f),
        (f_ned[2] + VP_GRAVITY_MPS2) - (drag_vert * r->vel_ned[2]) + (dist_ned != NULL ? dist_ned[2] : 0.0f)
    };

    for (uint32_t i = 0U; i < 3U; ++i) {
        r->pos_ned[i] += (r->vel_ned[i] * dt_s) + (0.5f * a_ned[i] * dt_s * dt_s);
        r->vel_ned[i] += a_ned[i] * dt_s;
    }

    /* 2. Synthesize IMU + Mag measurements */
    float f_true_ned[3] = { a_ned[0], a_ned[1], a_ned[2] - VP_GRAVITY_MPS2 };
    vp_imu_sample_t imu;
    imu.timestamp_us = r->t_us;
    (void)vp_quat_rotate_vec_inv(&r->q_true, f_true_ned, imu.accel_mps2);
    imu.gyro_rps[0] = r->omega_true_rps[0];
    imu.gyro_rps[1] = r->omega_true_rps[1];
    imu.gyro_rps[2] = r->omega_true_rps[2];
    imu.valid = true;

    const float mag_ned[3] = { 24.0f, 0.0f, 40.0f };
    vp_mag_sample_t mag = { r->t_us, {0}, true };
    (void)vp_quat_rotate_vec_inv(&r->q_true, mag_ned, mag.field_ut);

    vp_attitude_t att;
    (void)vp_ahrs_step(&r->ahrs, r->t_us, &imu, &mag, &att);

    /* 3. Update Baro (50 Hz) & GNSS (10 Hz) processors when present */
    if (baro_present && (k % 5U) == 0U) {
        vp_baro_sample_t bs = {
            r->t_us,
            isa_pressure_from_alt_m((-r->pos_ned[2]) + baro_noise_m, r->sea_level_pa),
            15.0f,
            0.0f,
            true
        };
        (void)vp_baro_proc_step(&r->baro_proc, r->t_us, &bs, &r->last_baro);
    }

    const vp_gnss_proc_out_t *gnss_ptr = NULL;
    if (gnss_present) {
        if ((k % 25U) == 0U) {
            float meas_pos[3] = {
                r->pos_ned[0] + (gnss_noise_ned != NULL ? gnss_noise_ned[0] : 0.0f),
                r->pos_ned[1] + (gnss_noise_ned != NULL ? gnss_noise_ned[1] : 0.0f),
                r->pos_ned[2] + (gnss_noise_ned != NULL ? gnss_noise_ned[2] : 0.0f)
            };
            vp_gnss_nav_sample_t gs;
            memset(&gs, 0, sizeof(gs));
            gs.base.timestamp_us = r->t_us;
            ned_to_geodetic_approx(
                r->lat0_deg, r->lon0_deg, r->alt0_m, meas_pos,
                &gs.base.lat_deg, &gs.base.lon_deg, &gs.base.alt_m
            );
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

    const vp_baro_proc_out_t *baro_ptr = baro_present ? &r->last_baro : NULL;
    (void)vp_nav_est_step(&r->nav, r->t_us, &imu, &r->ahrs, baro_ptr, gnss_ptr, &r->nav_state);

    /* 4. Update M1 safety supervisor / fast gate & execute outer+inner flight loop */
    vp_rc_input_t rc = { r->t_us, 0.0f, 0.0f, 0.0f, 0.1f, true };
    vp_battery_sample_t batt = { r->t_us, 15.8f, 3.0f, 88.0f, true };
    vp_gnss_sample_t gnss_m1 = {
        r->t_us, r->lat0_deg, r->lon0_deg, (float)r->alt0_m,
        gnss_present ? 3U : 0U, gnss_present ? 10U : 2U, 1.0f, gnss_present
    };
    vp_safety_update(&r->safety, r->t_us, &imu, &batt, &rc, &gnss_m1, &att, false);

    vp_status_t st = vp_flight_loop_step(
        &r->loop, &r->safety, r->t_us, sp, &r->nav_state, &r->ahrs, &imu, motors_out, outer_out
    );

    /* 5. Advance rigid-body attitude from inner rate-loop output */
    const float torque_gain[3] = { 28.0f, 28.0f, 18.0f };
    const float ang_damp = 1.2f;
    for (uint32_t i = 0U; i < 3U; ++i) {
        float u = (st == VP_OK) ? r->loop.inner_ctl.norm_cmd[i] : 0.0f;
        float alpha = (torque_gain[i] * u) - (ang_damp * r->omega_true_rps[i]);
        r->omega_true_rps[i] += alpha * dt_s;
    }
    vp_quat_t q_next;
    (void)vp_quat_integrate_gyro(&r->q_true, r->omega_true_rps, dt_s, &q_next);
    r->q_true = q_next;

    return st;
}

static void test_thrust_interface_and_ned_accel_to_attitude(void) {
    vp_thrust_config_t bad_tcfg = { 0.5f, 0.4f, 0.45f };
    VP_ASSERT_TRUE(!vp_thrust_config_valid(&bad_tcfg));

    vp_thrust_config_t tcfg = vp_thrust_default_config();
    vp_thrust_cmd_t tcmd;
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);

    /* Disarmed safety rejects thrust allocation strictly */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_thrust_allocate(&tcfg, &safety, 0.5f, &tcmd));
    VP_ASSERT_TRUE(!tcmd.valid && !tcmd.authorized);
    VP_ASSERT_NEAR(0.0f, tcmd.norm, 1e-6);

    /* Armed authorizes bounded clamped thrust & rejects NaN */
    safety.arm_state = VP_ARM_ARMED;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_thrust_allocate(&tcfg, &safety, NAN, &tcmd));
    VP_ASSERT_EQ_INT(VP_OK, vp_thrust_allocate(&tcfg, &safety, 1.2f, &tcmd));
    VP_ASSERT_TRUE(tcmd.valid && tcmd.authorized && tcmd.saturated);
    VP_ASSERT_NEAR(tcfg.max_thrust_norm, tcmd.norm, 1e-6);

    /* NED accel -> Body attitude polarity + yaw heading rotation + max tilt enforcement */
    float roll_d = 0.0f, pitch_d = 0.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_pos_accel_ned_to_attitude_deg(2.0f, 0.0f, 0.0f, 25.0f, &roll_d, &pitch_d));
    VP_ASSERT_TRUE(pitch_d < -10.0f && fabs(roll_d) < 1e-4); /* +North accel -> nose DOWN (-pitch) */

    VP_ASSERT_EQ_INT(VP_OK, vp_pos_accel_ned_to_attitude_deg(0.0f, 2.0f, 0.0f, 25.0f, &roll_d, &pitch_d));
    VP_ASSERT_TRUE(roll_d > 10.0f && fabs(pitch_d) < 1e-4); /* +East accel @ yaw 0 -> right DOWN (+roll) */

    /* At yaw = +90 deg (nose East), +East accel must pitch nose DOWN (-pitch), not roll */
    VP_ASSERT_EQ_INT(VP_OK, vp_pos_accel_ned_to_attitude_deg(0.0f, 2.0f, 90.0f, 25.0f, &roll_d, &pitch_d));
    VP_ASSERT_TRUE(pitch_d < -10.0f && fabs(roll_d) < 1e-3);

    /* Huge horizontal acceleration clamped safely within [-25, +25] deg */
    VP_ASSERT_EQ_INT(VP_OK, vp_pos_accel_ned_to_attitude_deg(30.0f, 30.0f, 0.0f, 25.0f, &roll_d, &pitch_d));
    VP_ASSERT_TRUE(fabsf(roll_d) <= 25.001f && fabsf(pitch_d) <= 25.001f);
}

static void test_vertical_altitude_step_climb_disturbance_sat_and_baro_faults(void) {
    sil_3d_rig_t r;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;

    /* 1. Altitude step (0 -> +10 m), climb (+10 -> +18 m), descent (+18 -> +8 m) */
    rig3d_init(&r, 0.0f);
    rig3d_arm_clean(&r);
    vp_outer_setpoint_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.req_mode = VP_OUTER_REQ_ALT_HOLD;
    sp.desired_alt_m = 10.0f;

    float max_alt = -10.0f;
    for (uint32_t k = 0U; k < 2500U; ++k) { /* 10 s */
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
        VP_ASSERT_EQ_INT(VP_OUTER_STATE_ALT_HOLD, oout.state);
        float alt = -r.pos_ned[2];
        if (alt > max_alt) {
            max_alt = alt;
        }
    }
    VP_ASSERT_NEAR(10.0f, -r.pos_ned[2], 0.35);
    VP_ASSERT_TRUE(max_alt < 12.0f); /* < 20% overshoot */

    /* Climb & descent */
    sp.desired_alt_m = 18.0f;
    for (uint32_t k = 2500U; k < 4250U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
    }
    VP_ASSERT_NEAR(18.0f, -r.pos_ned[2], 0.4);

    sp.desired_alt_m = 8.0f;
    for (uint32_t k = 4250U; k < 6250U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
    }
    VP_ASSERT_NEAR(8.0f, -r.pos_ned[2], 0.4);

    /* 2. Vertical load disturbance (+1.5 m/s^2 downward) & Barometer noise (+/-0.25 m) */
    float dist_v[3] = { 0.0f, 0.0f, 1.5f };
    for (uint32_t k = 6250U; k < 8750U; ++k) {
        float bnoise = (((k / 5U) % 2U) == 0U) ? 0.25f : -0.25f;
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, dist_v, bnoise, true, NULL, true, &motors, &oout));
    }
    VP_ASSERT_NEAR(8.0f, -r.pos_ned[2], 0.5);

    /* 3. Thrust saturation check (+80 m target) -> saturates cleanly at 0.90 & bounds integral */
    sp.desired_alt_m = 88.0f;
    uint32_t sat_ticks = 0U;
    for (uint32_t k = 8750U; k < 9250U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
        if (oout.thrust.saturated) {
            sat_ticks++;
        }
        VP_ASSERT_TRUE(oout.thrust.norm <= r.loop.alt_ctl.config.thrust_cfg.max_thrust_norm + 1e-6f);
        VP_ASSERT_TRUE(fabsf(r.loop.alt_ctl.vvel_pid.integral) <=
                       r.loop.alt_ctl.config.vvel_pid_cfg.integral_max + 1e-5f);
    }
    VP_ASSERT_TRUE(sat_ticks > 10U);

    /* 4. Barometer dropout -> degrades cleanly with GNSS alt, then full alt loss faults closed */
    for (uint32_t k = 9250U; k < 9600U; ++k) { /* 1.4 s baro outage past 1.0 s timeout -> GNSS alt fallback */
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, false, NULL, true, &motors, &oout));
        if (k > 9550U) {
            VP_ASSERT_EQ_INT(VP_OUTER_STATE_DEGRADED, oout.state);
            VP_ASSERT_TRUE(oout.degraded);
        }
    }
    /* Now drop GNSS too while baro is still absent -> both alt sources lost -> FAULT + 1000 us */
    r.nav.last_gnss_ok_us = r.t_us - 3000000U;
    r.nav.last_baro_ok_us = r.t_us - 3000000U;
    VP_ASSERT_EQ_INT(
        VP_ERR_STATE,
        rig3d_step(&r, 9600U, &sp, NULL, 0.0f, false, NULL, false, &motors, &oout)
    );
    VP_ASSERT_EQ_INT(VP_OUTER_STATE_FAULT, oout.state);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
}

static void test_horizontal_pos_vel_rotated_yaw_noise_gnss_dropout_and_safety(void) {
    sil_3d_rig_t r;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;

    /* 1. North (+12 m), East (+10 m), combined diagonal N/E tracking at rotated yaw (+45 deg!) */
    rig3d_init(&r, 45.0f);
    rig3d_arm_clean(&r);
    vp_outer_setpoint_t sp;
    memset(&sp, 0, sizeof(sp));
    sp.req_mode = VP_OUTER_REQ_POS_HOLD;
    sp.manual_att.yaw_heading_hold = true;
    sp.manual_att.yaw_deg = 45.0f;
    sp.desired_alt_m = 10.0f;
    sp.desired_pos_ned_m[0] = 12.0f;
    sp.desired_pos_ned_m[1] = 10.0f;

    float max_speed = 0.0f;
    for (uint32_t k = 0U; k < 3000U; ++k) { /* 12 s */
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
        VP_ASSERT_TRUE(fabsf(oout.att_sp.roll_deg) <= r.loop.pos_ctl.config.max_tilt_deg + 1e-3f);
        VP_ASSERT_TRUE(fabsf(oout.att_sp.pitch_deg) <= r.loop.pos_ctl.config.max_tilt_deg + 1e-3f);
        float spd = sqrtf((r.vel_ned[0] * r.vel_ned[0]) + (r.vel_ned[1] * r.vel_ned[1]));
        if (spd > max_speed) {
            max_speed = spd;
        }
    }
    VP_ASSERT_NEAR(12.0f, r.pos_ned[0], 0.4);
    VP_ASSERT_NEAR(10.0f, r.pos_ned[1], 0.4);
    VP_ASSERT_NEAR(10.0f, -r.pos_ned[2], 0.4);
    VP_ASSERT_TRUE(max_speed < 5.5f);

    /* 2. Horizontal wind disturbance (+1.0 m/s^2 East) & GNSS noise (+/-0.8 m) */
    float dist_e[3] = { 0.0f, 1.0f, 0.0f };
    for (uint32_t k = 3000U; k < 5500U; ++k) {
        float j = (((k / 25U) % 2U) == 0U) ? 0.6f : -0.6f;
        float gnoise[3] = { j, -j, 0.0f };
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, dist_e, 0.0f, true, gnoise, true, &motors, &oout));
    }
    VP_ASSERT_NEAR(12.0f, r.pos_ned[0], 0.7);
    VP_ASSERT_NEAR(10.0f, r.pos_ned[1], 0.7);

    /* 3. GNSS dropout must NOT silently leave POS_HOLD active -> degrades -> disables horizontal tilt */
    for (uint32_t k = 5500U; k < 7000U; ++k) { /* 6.0 s outage (> 2 s GNSS timeout + 1.5 s coast) */
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, false, &motors, &oout));
        if (k == 5525U) {
            VP_ASSERT_TRUE(oout.state != VP_OUTER_STATE_POS_HOLD);
        }
    }
    VP_ASSERT_EQ_INT(VP_OUTER_STATE_DEGRADED, oout.state);
    VP_ASSERT_TRUE(!oout.horiz_ctl_active && oout.alt_ctl_active);
    VP_ASSERT_NEAR(0.0f, oout.att_sp.roll_deg, 1e-6);
    VP_ASSERT_NEAR(0.0f, oout.att_sp.pitch_deg, 1e-6);
    VP_ASSERT_NEAR(0.0f, r.loop.pos_ctl.vel_pid[0].integral, 1e-6);

    /* 4. Restore GNSS -> re-acquires POS_HOLD cleanly & returns to [12, 10] */
    for (uint32_t k = 7000U; k < 11000U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig3d_step(&r, k, &sp, NULL, 0.0f, true, NULL, true, &motors, &oout));
    }
    VP_ASSERT_EQ_INT(VP_OUTER_STATE_POS_HOLD, oout.state);
    VP_ASSERT_TRUE(oout.horiz_ctl_active);
    VP_ASSERT_NEAR(12.0f, r.pos_ned[0], 0.5);
    VP_ASSERT_NEAR(10.0f, r.pos_ned[1], 0.5);

    /* 5. Invalid attitude blocks controller & resets integrators cleanly */
    r.nav_state.attitude_healthy = false;
    vp_pos_ctl_out_t bad_pout;
    VP_ASSERT_EQ_INT(
        VP_ERR_STATE,
        vp_pos_ctl_step(&r.loop.pos_ctl, &r.safety, r.t_us, sp.desired_pos_ned_m, &r.nav_state, &bad_pout)
    );
    VP_ASSERT_TRUE(!bad_pout.valid);
    VP_ASSERT_NEAR(0.0f, r.loop.pos_ctl.vel_pid[1].integral, 1e-6);

    /* 6. Disarm & emergency stop reset outer/inner controllers and lock HAL PWM to 1000 us */
    vp_safety_trigger_emergency_stop(&r.safety, VP_FS_MISSION_ABORT);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, r.safety.arm_state);
    VP_ASSERT_EQ_INT(
        VP_ERR_SAFETY_LOCK,
        vp_flight_loop_step(
            &r.loop, &r.safety, r.t_us, &sp, &r.nav_state, &r.ahrs,
            &(vp_imu_sample_t){ r.t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true },
            &motors, &oout
        )
    );
    VP_ASSERT_TRUE(!oout.valid && !oout.thrust.authorized);
    VP_ASSERT_NEAR(0.0f, oout.thrust.norm, 1e-6);
    VP_ASSERT_NEAR(0.0f, r.loop.alt_ctl.vvel_pid.integral, 1e-6);
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[m]);
    }
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(motors.pwm_us));
}

int main(void) {
    test_thrust_interface_and_ned_accel_to_attitude();
    test_vertical_altitude_step_climb_disturbance_sat_and_baro_faults();
    test_horizontal_pos_vel_rotated_yaw_noise_gnss_dropout_and_safety();
    VP_TEST_SUMMARY("test_alt_pos_control");
}
