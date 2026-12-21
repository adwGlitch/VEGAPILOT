#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_arming.h"
#include "vp_baro_driver.h"
#include "vp_baro_proc.h"
#include "vp_gnss_driver.h"
#include "vp_gnss_proc.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_imu_driver.h"
#include "vp_imu_proc.h"
#include "vp_nav_est.h"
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

static void make_imu_from_truth(
    uint32_t ts_us,
    float roll_deg,
    float pitch_deg,
    float yaw_deg,
    const float a_ned[3],
    vp_imu_sample_t *out_imu
) {
    /* Body FRD specific force f_b = R(q)^T * (a_ned - g_ned), where g_ned = [0, 0, +g] */
    vp_quat_t q;
    (void)vp_quat_from_euler_rad(
        roll_deg * VP_DEG_TO_RAD_F,
        pitch_deg * VP_DEG_TO_RAD_F,
        yaw_deg * VP_DEG_TO_RAD_F,
        &q
    );
    float f_ned[3] = {
        a_ned[0],
        a_ned[1],
        a_ned[2] - VP_GRAVITY_MPS2
    };
    out_imu->timestamp_us = ts_us;
    (void)vp_quat_rotate_vec_inv(&q, f_ned, out_imu->accel_mps2);
    out_imu->gyro_rps[0] = 0.0f;
    out_imu->gyro_rps[1] = 0.0f;
    out_imu->gyro_rps[2] = 0.0f;
    out_imu->valid = true;
}

static void test_baro_processing(void) {
    vp_baro_proc_t bp;
    vp_baro_proc_out_t out;
    memset(&bp, 0, sizeof(bp));

    vp_baro_sample_t s = { 20000U, 101325.0f, 20.0f, 0.0f, true };
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_baro_proc_step(&bp, 20000U, &s, &out));

    vp_baro_proc_config_t bad_cfg = vp_baro_proc_default_config();
    bad_cfg.ref_samples = 0U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_baro_proc_init(&bp, &bad_cfg));

    vp_baro_proc_config_t cfg = vp_baro_proc_default_config();
    cfg.ref_samples = 5U;
    cfg.nominal_rate_hz = 50.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_init(&bp, &cfg));

    /* Establish 5-sample reference at 101325 Pa */
    uint32_t t = 20000U;
    for (uint32_t i = 0U; i < 5U; ++i) {
        t += 20000U;
        s.timestamp_us = t;
        s.pressure_pa = 101325.0f;
        VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_step(&bp, t, &s, &out));
    }
    VP_ASSERT_TRUE(bp.ref_initialized);
    VP_ASSERT_NEAR(0.0f, out.filtered_rel_alt_m, 1e-3);

    /* Reject NaN, stale, out-of-range pressure/temp, and unphysical step jump */
    s.pressure_pa = NAN;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_baro_proc_step(&bp, t, &s, &out));
    VP_ASSERT_TRUE(!out.valid);
    s.pressure_pa = 101325.0f;
    VP_ASSERT_EQ_INT(VP_ERR_TIMEOUT, vp_baro_proc_step(&bp, t + 300000U, &s, &out));
    s.temperature_c = -70.0f;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_baro_proc_step(&bp, t, &s, &out));
    s.temperature_c = 20.0f;

    /* Climb at +2.0 m/s for 2.5 s -> +5.0 m */
    float alt_true = 0.0f;
    for (uint32_t i = 0U; i < 125U; ++i) {
        t += 20000U;
        alt_true += 2.0f * 0.02f;
        s.timestamp_us = t;
        s.pressure_pa = isa_pressure_from_alt_m(alt_true, 101325.0f);
        VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_step(&bp, t, &s, &out));
    }
    VP_ASSERT_NEAR(5.0f, out.filtered_rel_alt_m, 0.25);
    VP_ASSERT_NEAR(2.0f, out.climb_rate_mps, 0.25);

    /* Sudden +25 m pressure spike rejected as invalid jump */
    s.timestamp_us = t + 20000U;
    s.pressure_pa = isa_pressure_from_alt_m(30.0f, 101325.0f);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_baro_proc_step(&bp, s.timestamp_us, &s, &out));
    VP_ASSERT_TRUE(!out.valid);

    /* Temperature-compensated hypsometric mode check */
    cfg.use_temperature_compensation = true;
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_init(&bp, &cfg));
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_set_ref_pressure(&bp, 101325.0f));
    s.timestamp_us = 100000U;
    s.pressure_pa = 100129.0f; /* ~100 m */
    s.temperature_c = 15.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_baro_proc_step(&bp, 100000U, &s, &out));
    VP_ASSERT_TRUE(out.valid);
    VP_ASSERT_TRUE(out.raw_rel_alt_m > 95.0f && out.raw_rel_alt_m < 105.0f);
}

static void test_gnss_processing(void) {
    vp_gnss_proc_t gp;
    vp_gnss_proc_out_t out;
    vp_gnss_proc_config_t cfg = vp_gnss_proc_default_config();
    cfg.max_pos_jump_m = 10.0f;
    cfg.max_speed_mps = 30.0f;
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_init(&gp, &cfg));

    const double lat0 = 13.000000;
    const double lon0 = 77.500000;
    const double alt0 = 900.0;
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_set_origin(&gp, lat0, lon0, alt0));

    /* Exact NED coordinate conversion at +100 m N, +50 m E, +12 m Up */
    float expected_ned[3] = { 100.0f, 50.0f, -12.0f };
    double lat = 0.0, lon = 0.0;
    float alt_m = 0.0f;
    ned_to_geodetic_approx(lat0, lon0, alt0, expected_ned, &lat, &lon, &alt_m);

    float out_ned[3];
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_geodetic_to_ned(&gp, lat, lon, (double)alt_m, out_ned));
    VP_ASSERT_NEAR(100.0f, out_ned[0], 0.05);
    VP_ASSERT_NEAR(50.0f, out_ned[1], 0.05);
    VP_ASSERT_NEAR(-12.0f, out_ned[2], 0.05);

    /* Reject out-of-radius coordinate (> 10 km) */
    float far_ned[3] = { 15000.0f, 0.0f, 0.0f };
    ned_to_geodetic_approx(lat0, lon0, alt0, far_ned, &lat, &lon, &alt_m);
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_gnss_geodetic_to_ned(&gp, lat, lon, (double)alt_m, out_ned));

    /* Nominal GNSS step near origin */
    uint32_t t = 100000U;
    vp_gnss_nav_sample_t gs;
    memset(&gs, 0, sizeof(gs));
    gs.base.timestamp_us = t;
    gs.base.lat_deg = lat0;
    gs.base.lon_deg = lon0;
    gs.base.alt_m = (float)alt0;
    gs.base.fix_type = 3U;
    gs.base.satellites = 10U;
    gs.base.hdop = 1.0f;
    gs.base.valid = true;
    gs.vel_ned_mps[0] = 2.0f;
    gs.vel_valid = true;
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_step(&gp, t, &gs, &out));
    VP_ASSERT_TRUE(out.pos_valid && out.vel_valid && !out.outage);

    /* Fix loss (< 3D) -> outage flagged */
    t += 100000U;
    gs.base.timestamp_us = t;
    gs.base.fix_type = 2U;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_gnss_proc_step(&gp, t, &gs, &out));
    VP_ASSERT_TRUE(!out.pos_valid && out.outage);

    /* Restore fix with 80 m instantaneous jump -> discontinuity rejected */
    gs.base.fix_type = 3U;
    float jump_ned[3] = { 80.0f, 0.0f, 0.0f };
    ned_to_geodetic_approx(lat0, lon0, alt0, jump_ned, &lat, &lon, &alt_m);
    t += 100000U;
    gs.base.timestamp_us = t;
    gs.base.lat_deg = lat;
    gs.base.lon_deg = lon;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_gnss_proc_step(&gp, t, &gs, &out));
    VP_ASSERT_TRUE(out.discontinuity_detected && !out.pos_valid);

    /* Recover back on real continuous position */
    t += 100000U;
    float real_ned[3] = { 0.6f, 0.0f, 0.0f };
    ned_to_geodetic_approx(lat0, lon0, alt0, real_ned, &lat, &lon, &alt_m);
    gs.base.timestamp_us = t;
    gs.base.lat_deg = lat;
    gs.base.lon_deg = lon;
    VP_ASSERT_EQ_INT(VP_OK, vp_gnss_proc_step(&gp, t, &gs, &out));
    VP_ASSERT_TRUE(out.pos_valid && !out.discontinuity_detected);
    VP_ASSERT_NEAR(0.6f, out.pos_ned_m[0], 0.05);
}

typedef struct {
    vp_ahrs_t ahrs;
    vp_baro_proc_t baro_proc;
    vp_gnss_proc_t gnss_proc;
    vp_nav_est_t nav;
    vp_baro_proc_out_t last_baro;
    vp_gnss_proc_out_t last_gnss;
    double lat0_deg;
    double lon0_deg;
    double alt0_m;
    float sea_level_pa;
    uint32_t t_us;
} nav_rig_t;

static void rig_init(nav_rig_t *rig) {
    memset(rig, 0, sizeof(*rig));
    rig->lat0_deg = 13.0;
    rig->lon0_deg = 77.5;
    rig->alt0_m = 900.0;
    rig->sea_level_pa = 101325.0f;
    rig->t_us = 100000U;

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&rig->ahrs, &acfg);

    vp_baro_proc_config_t bcfg = vp_baro_proc_default_config();
    bcfg.ref_samples = 1U;
    (void)vp_baro_proc_init(&rig->baro_proc, &bcfg);
    (void)vp_baro_proc_set_ref_pressure(&rig->baro_proc, rig->sea_level_pa);

    vp_gnss_proc_config_t gcfg = vp_gnss_proc_default_config();
    (void)vp_gnss_proc_init(&rig->gnss_proc, &gcfg);
    (void)vp_gnss_proc_set_origin(&rig->gnss_proc, rig->lat0_deg, rig->lon0_deg, rig->alt0_m);

    vp_nav_est_config_t ncfg = vp_nav_est_default_config();
    (void)vp_nav_est_init(&rig->nav, &ncfg);
}

static vp_status_t rig_step(
    nav_rig_t *rig,
    uint32_t step_idx,
    float roll_deg,
    float pitch_deg,
    float yaw_deg,
    const float pos_ned[3],
    const float vel_ned[3],
    const float acc_ned[3],
    float baro_offset_m,
    const float gnss_noise_ned[3],
    bool gnss_present,
    vp_nav_state_t *out_state
) {
    rig->t_us += 4000U; /* 250 Hz tick */
    vp_imu_sample_t imu;
    make_imu_from_truth(rig->t_us, roll_deg, pitch_deg, yaw_deg, acc_ned, &imu);

    vp_attitude_t att;
    vp_status_t st = vp_ahrs_step(&rig->ahrs, rig->t_us, &imu, NULL, &att);
    if (st != VP_OK) {
        return st;
    }

    if ((step_idx % 5U) == 0U) { /* 50 Hz baro */
        vp_baro_sample_t bs;
        bs.timestamp_us = rig->t_us;
        bs.pressure_pa = isa_pressure_from_alt_m((-pos_ned[2]) + baro_offset_m, rig->sea_level_pa);
        bs.temperature_c = 15.0f;
        bs.altitude_m = 0.0f;
        bs.valid = true;
        (void)vp_baro_proc_step(&rig->baro_proc, rig->t_us, &bs, &rig->last_baro);
    }

    const vp_gnss_proc_out_t *gnss_ptr = NULL;
    if (gnss_present) {
        if ((step_idx % 25U) == 0U) { /* 10 Hz GNSS */
            float meas_pos[3] = {
                pos_ned[0] + (gnss_noise_ned != NULL ? gnss_noise_ned[0] : 0.0f),
                pos_ned[1] + (gnss_noise_ned != NULL ? gnss_noise_ned[1] : 0.0f),
                pos_ned[2] + (gnss_noise_ned != NULL ? gnss_noise_ned[2] : 0.0f)
            };
            vp_gnss_nav_sample_t gs;
            memset(&gs, 0, sizeof(gs));
            gs.base.timestamp_us = rig->t_us;
            ned_to_geodetic_approx(
                rig->lat0_deg, rig->lon0_deg, rig->alt0_m, meas_pos,
                &gs.base.lat_deg, &gs.base.lon_deg, &gs.base.alt_m
            );
            gs.base.fix_type = 3U;
            gs.base.satellites = 10U;
            gs.base.hdop = 1.0f;
            gs.base.valid = true;
            gs.vel_ned_mps[0] = vel_ned[0];
            gs.vel_ned_mps[1] = vel_ned[1];
            gs.vel_ned_mps[2] = vel_ned[2];
            gs.vel_valid = true;
            (void)vp_gnss_proc_step(&rig->gnss_proc, rig->t_us, &gs, &rig->last_gnss);
        }
        gnss_ptr = &rig->last_gnss;
    }

    return vp_nav_est_step(
        &rig->nav,
        rig->t_us,
        &imu,
        &rig->ahrs,
        &rig->last_baro,
        gnss_ptr,
        out_state
    );
}

static void test_nav_kinematics_and_climb_scenarios(void) {
    nav_rig_t rig;
    vp_nav_state_t ns;
    const float zero3[3] = { 0.0f, 0.0f, 0.0f };

    /* 1. Stationary tilted vehicle (+15 deg roll, -10 deg pitch): zero gravity leak */
    rig_init(&rig);
    for (uint32_t k = 0U; k < 250U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 15.0f, -10.0f, 0.0f, zero3, zero3, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_TRUE(vp_nav_est_is_healthy(&rig.nav, rig.t_us));
    VP_ASSERT_NEAR(0.0f, ns.pos_ned_m[0], 0.05);
    VP_ASSERT_NEAR(0.0f, ns.pos_ned_m[1], 0.05);
    VP_ASSERT_NEAR(0.0f, ns.altitude_m, 0.05);
    VP_ASSERT_NEAR(0.0f, ns.vel_ned_mps[0], 0.05);

    /* 2. Constant horizontal velocity (v = [4.0, -2.5, 0.0] m/s over 3 s) */
    rig_init(&rig);
    float pos[3] = { 0.0f, 0.0f, 0.0f };
    float vel[3] = { 4.0f, -2.5f, 0.0f };
    for (uint32_t k = 0U; k < 750U; ++k) {
        if (k > 0U) {
            pos[0] += vel[0] * 0.004f;
            pos[1] += vel[1] * 0.004f;
        }
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos, vel, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_NEAR(pos[0], ns.pos_ned_m[0], 0.2);
    VP_ASSERT_NEAR(pos[1], ns.pos_ned_m[1], 0.2);
    VP_ASSERT_NEAR(vel[0], ns.vel_ned_mps[0], 0.1);
    VP_ASSERT_NEAR(vel[1], ns.vel_ned_mps[1], 0.1);

    /* 3. Constant acceleration (stationary init k=0, then a = [1.5, -0.8, 0.0] m/s^2 over 2 s) */
    rig_init(&rig);
    rig.ahrs.config.kp_acc = 0.1f;
    rig.ahrs.config.ki_acc = 0.0f;
    float pos_a[3] = { 0.0f, 0.0f, 0.0f };
    float vel_a[3] = { 0.0f, 0.0f, 0.0f };
    float acc_a[3] = { 1.5f, -0.8f, 0.0f };
    VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, 0U, 0.0f, 0.0f, 0.0f, pos_a, vel_a, zero3, 0.0f, NULL, true, &ns));
    for (uint32_t k = 1U; k <= 500U; ++k) {
        pos_a[0] += (vel_a[0] * 0.004f) + (0.5f * acc_a[0] * 0.004f * 0.004f);
        pos_a[1] += (vel_a[1] * 0.004f) + (0.5f * acc_a[1] * 0.004f * 0.004f);
        vel_a[0] += acc_a[0] * 0.004f;
        vel_a[1] += acc_a[1] * 0.004f;
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos_a, vel_a, acc_a, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_NEAR(pos_a[0], ns.pos_ned_m[0], 0.25);
    VP_ASSERT_NEAR(pos_a[1], ns.pos_ned_m[1], 0.25);
    VP_ASSERT_NEAR(vel_a[0], ns.vel_ned_mps[0], 0.15);

    /* 4. Climb (+2.0 m/s for 3 s -> +6 m) then descend (-1.5 m/s for 2 s -> +3 m) */
    rig_init(&rig);
    float pos_c[3] = { 0.0f, 0.0f, 0.0f };
    float vel_c[3] = { 0.0f, 0.0f, -2.0f }; /* vD = -2.0 -> +2.0 Up */
    for (uint32_t k = 0U; k < 750U; ++k) {
        if (k > 0U) {
            pos_c[2] += vel_c[2] * 0.004f;
        }
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos_c, vel_c, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_NEAR(6.0f, ns.altitude_m, 0.35);
    VP_ASSERT_NEAR(-ns.altitude_m, ns.pos_ned_m[2], 1e-5);
    VP_ASSERT_NEAR(2.0f, ns.vertical_vel_mps, 0.35);

    vel_c[2] = 1.5f; /* vD = +1.5 -> -1.5 Up */
    for (uint32_t k = 750U; k < 1250U; ++k) {
        pos_c[2] += vel_c[2] * 0.004f;
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos_c, vel_c, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_NEAR(3.0f, ns.altitude_m, 0.35);
    VP_ASSERT_NEAR(-1.5f, ns.vertical_vel_mps, 0.35);
}

static void test_nav_noise_dropout_drift_disagree_rollover_and_safety(void) {
    nav_rig_t rig;
    vp_nav_state_t ns;
    const float zero3[3] = { 0.0f, 0.0f, 0.0f };

    /* 5. GNSS position noise attenuation (steady-state after initial 0.6 s settle) */
    rig_init(&rig);
    float max_err = 0.0f;
    for (uint32_t k = 0U; k < 600U; ++k) {
        float sign = ((k / 25U) % 2U == 0U) ? 1.2f : -1.2f;
        float noise[3] = { (k == 0U) ? 0.0f : sign, (k == 0U) ? 0.0f : -sign, 0.0f };
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, zero3, zero3, zero3, 0.0f, noise, true, &ns));
        float e = fabsf(ns.pos_ned_m[0]);
        if (k > 150U && e > max_err) {
            max_err = e;
        }
    }
    VP_ASSERT_TRUE(max_err < 0.5f);

    /* 6. GNSS dropout degradation -> coast timeout -> clean recovery after restoration */
    rig_init(&rig);
    float pos[3] = { 0.0f, 0.0f, 0.0f };
    float vel[3] = { 2.0f, 0.0f, 0.0f };
    for (uint32_t k = 0U; k < 100U; ++k) {
        if (k > 0U) {
            pos[0] += vel[0] * 0.004f;
        }
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos, vel, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_TRUE(ns.pos_valid && vp_nav_est_is_healthy(&rig.nav, rig.t_us));

    /* Drop GNSS inside dead-reckon timeout (0.8 s = 200 steps), then past timeout (1.5 s) */
    for (uint32_t k = 100U; k < 625U; ++k) { /* 525 * 4 ms = 2.1 s outage */
        pos[0] += vel[0] * 0.004f;
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos, vel, zero3, 0.0f, NULL, false, &ns));
        if (k == 200U) {
            VP_ASSERT_EQ_INT(VP_NAV_STATE_DEGRADED_NO_GNSS, ns.health.state);
            VP_ASSERT_TRUE(ns.pos_valid && ns.alt_valid && !ns.gnss_fresh);
        }
    }
    /* Past 1.5 s + 2.0 s GNSS timeout: pos_valid must fail closed while alt_valid stays alive via baro */
    VP_ASSERT_TRUE(!ns.pos_valid && ns.alt_valid && !ns.health.healthy);

    /* Restore GNSS -> recovers cleanly back to HEALTHY ground truth */
    for (uint32_t k = 625U; k < 900U; ++k) {
        pos[0] += vel[0] * 0.004f;
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos, vel, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_TRUE(ns.pos_valid && vp_nav_est_is_healthy(&rig.nav, rig.t_us));
    VP_ASSERT_NEAR(pos[0], ns.pos_ned_m[0], 0.35);

    /* 7. Barometer drift trim (2.5 m slow drift trimmed against GNSS alt) */
    rig_init(&rig);
    float pos_z[3] = { 0.0f, 0.0f, -10.0f };
    for (uint32_t k = 0U; k < 2500U; ++k) {
        float drift_m = (k < 25U) ? 0.0f : (k < 1000U ? (2.5f * ((float)(k - 25U) / 975.0f)) : 2.5f);
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos_z, zero3, zero3, drift_m, NULL, true, &ns));
    }
    VP_ASSERT_NEAR(10.0f, ns.altitude_m, 0.5);
    VP_ASSERT_TRUE(ns.health.baro_bias_est_m > 1.5f);

    /* Ramp large Baro/GNSS disagreement (+12 m offset inside per-step jump gate) -> flagged & unhealthy */
    for (uint32_t k = 2500U; k < 2600U; ++k) {
        float drift_m = 2.5f + (9.5f * ((float)(k - 2500U) / 99.0f));
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, pos_z, zero3, zero3, drift_m, NULL, true, &ns));
    }
    VP_ASSERT_TRUE(ns.health.sensor_disagreement);
    VP_ASSERT_TRUE(ns.health.disagreement_baro_gnss_m > 4.0f);
    VP_ASSERT_TRUE(!vp_nav_est_is_healthy(&rig.nav, rig.t_us));

    /* 8. Timestamp rollover across UINT32_MAX + invalid measurement -> M1 safety lockout */
    rig_init(&rig);
    rig.t_us = 0xFFFFD8F0U; /* wraps cleanly across 2^32 during 20 steps */
    for (uint32_t k = 0U; k < 20U; ++k) {
        VP_ASSERT_EQ_INT(VP_OK, rig_step(&rig, k, 0.0f, 0.0f, 0.0f, zero3, zero3, zero3, 0.0f, NULL, true, &ns));
    }
    VP_ASSERT_TRUE(rig.t_us < 100000U);
    VP_ASSERT_TRUE(vp_nav_est_is_healthy(&rig.nav, rig.t_us));

    /* Connect with M1 safety & HAL PWM lock */
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_init());
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_init());
    vp_safety_ctx_t safety;
    vp_safety_init(&safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &safety);

    vp_imu_sample_t imu_ok;
    make_imu_from_truth(rig.t_us, 0.0f, 0.0f, 0.0f, zero3, &imu_ok);
    vp_battery_sample_t batt = { rig.t_us, 15.8f, 3.0f, 85.0f, true };
    vp_rc_input_t rc = { rig.t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    vp_gnss_sample_t gnss_ok = { rig.t_us, 13.0, 77.5, 900.0f, 3U, 10U, 1.0f, true };

    vp_safety_update(&safety, rig.t_us, &imu_ok, &batt, &rc, &gnss_ok, &ns.attitude_euler, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&safety));
    uint16_t cmd[VP_MOTOR_COUNT] = { 1300U, 1300U, 1300U, 1300U };
    VP_ASSERT_EQ_INT(VP_OK, vp_hal_pwm_write_us(cmd));

    /* Inject IMU NaN -> AHRS fault -> NAV fails closed -> M1 triggers EMERGENCY_STOP + 1000 us PWM */
    uint32_t bad_t = rig.t_us + 4000U;
    vp_imu_sample_t imu_bad = { bad_t, {NAN, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_attitude_t bad_att;
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_ahrs_step(&rig.ahrs, bad_t, &imu_bad, NULL, &bad_att));
    VP_ASSERT_EQ_INT(VP_ERR_NAN, vp_nav_est_step(&rig.nav, bad_t, &imu_bad, &rig.ahrs, &rig.last_baro, &rig.last_gnss, &ns));
    VP_ASSERT_TRUE(!ns.pos_valid && !ns.alt_valid && !ns.attitude_healthy && !ns.health.healthy);
    VP_ASSERT_EQ_INT(VP_NAV_STATE_FAULT, ns.health.state);

    vp_safety_fast_check(&safety, bad_t, &imu_bad, &rc, &ns.attitude_euler, false);
    VP_ASSERT_EQ_INT(VP_ARM_EMERGENCY_STOP, safety.arm_state);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(cmd));
    uint16_t motors_out[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(motors_out);
    for (uint32_t m = 0U; m < VP_MOTOR_COUNT; ++m) {
        VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors_out[m]);
    }
}

int main(void) {
    test_baro_processing();
    test_gnss_processing();
    test_nav_kinematics_and_climb_scenarios();
    test_nav_noise_dropout_drift_disagree_rollover_and_safety();
    VP_TEST_SUMMARY("test_nav_estimator");
}
