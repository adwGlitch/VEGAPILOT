#include "vp_test.h"
#include "vp_ahrs.h"
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_calib.h"
#include "vp_mag_driver.h"
#include "vp_mixer.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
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
    vp_ahrs_t ahrs;
    vp_nav_state_t nav;
    vp_flight_loop_t loop;
    vp_mode_mission_status_t mission;
    vp_mode_mgr_t mgr;
    uint32_t t_us;
} fm_harness_t;

static void harness_init_healthy(fm_harness_t *h, bool arm_vehicle) {
    memset(h, 0, sizeof(*h));
    h->t_us = 100000U;

    (void)vp_hal_init();
    (void)vp_hal_pwm_init();
    vp_safety_init(&h->safety);
    vp_hal_pwm_set_auth_callback(safety_auth_cb, &h->safety);

    vp_ahrs_config_t acfg = vp_ahrs_default_config();
    (void)vp_ahrs_init(&h->ahrs, &acfg);

    h->imu = (vp_imu_sample_t){ h->t_us, {0.0f, 0.0f, -VP_GRAVITY_MPS2}, {0.0f, 0.0f, 0.0f}, true };
    vp_mag_sample_t mag = { h->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&h->ahrs, h->t_us, &h->imu, &mag, &att);

    h->rc = (vp_rc_input_t){ h->t_us, 0.0f, 0.0f, 0.0f, 0.0f, true };
    h->batt = (vp_battery_sample_t){ h->t_us, 15.8f, 2.0f, 90.0f, true };
    h->gnss = (vp_gnss_sample_t){ h->t_us, 13.0, 77.5, 900.0f, 3U, 10U, 1.0f, true };

    h->nav.timestamp_us = h->t_us;
    h->nav.altitude_m = 12.5f;
    h->nav.pos_ned_m[0] = 5.0f;
    h->nav.pos_ned_m[1] = -3.0f;
    h->nav.pos_ned_m[2] = -12.5f;
    h->nav.attitude_q = h->ahrs.q;
    h->nav.attitude_euler = att;
    h->nav.attitude_healthy = true;
    h->nav.pos_valid = true;
    h->nav.vel_valid = true;
    h->nav.alt_valid = true;
    h->nav.imu_fresh = true;
    h->nav.baro_fresh = true;
    h->nav.gnss_fresh = true;
    h->nav.health.healthy = true;
    h->nav.health.baro_valid = true;
    h->nav.health.gnss_pos_valid = true;
    h->nav.health.gnss_vel_valid = true;
    h->nav.health.state = VP_NAV_STATE_HEALTHY;

    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    vp_pos_ctl_config_t pos_cfg = vp_pos_ctl_default_config();
    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    (void)vp_flight_loop_init(&h->loop, &alt_cfg, &pos_cfg, &att_cfg, &rate_cfg);

    vp_mode_mgr_config_t mcfg = vp_mode_mgr_default_config();
    (void)vp_mode_mgr_init(&h->mgr, &mcfg);

    vp_safety_update(&h->safety, h->t_us, &h->imu, &h->batt, &h->rc, &h->gnss, &att, false);
    if (arm_vehicle) {
        (void)vp_safety_request_arm(&h->safety);
        vp_safety_set_landed(&h->safety, false);
        h->rc.throttle = 0.5f;
    }
}

static void harness_refresh_time(fm_harness_t *h) {
    h->t_us += 4000U;
    h->imu.timestamp_us = h->t_us;
    h->rc.timestamp_us = h->t_us;
    h->batt.timestamp_us = h->t_us;
    h->gnss.timestamp_us = h->t_us;
    vp_mag_sample_t mag = { h->t_us, {24.0f, 0.0f, 40.0f}, true };
    vp_attitude_t att;
    (void)vp_ahrs_step(&h->ahrs, h->t_us, &h->imu, &mag, &att);
    h->nav.timestamp_us = h->t_us;
    h->nav.attitude_euler = att;
    h->nav.attitude_q = h->ahrs.q;
    vp_safety_update(&h->safety, h->t_us, &h->imu, &h->batt, &h->rc, &h->gnss, &att, false);
}

static vp_mode_inputs_t harness_inputs(const fm_harness_t *h, bool watchdog_tripped) {
    vp_mode_inputs_t in = {
        &h->safety,
        &h->imu,
        &h->rc,
        &h->batt,
        &h->gnss,
        &h->ahrs,
        &h->nav,
        &h->loop,
        &h->mission,
        watchdog_tripped
    };
    return in;
}

static void test_modes_eligibility_bumpless_transitions_and_resets(void) {
    fm_harness_t h;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;

    /* 1. Disarmed mode refuses armed flight modes and keeps mixer locked at 1000 us */
    harness_init_healthy(&h, false);
    vp_mode_inputs_t in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_FM_DISARMED, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_MANUAL, &in));
    VP_ASSERT_EQ_INT(VP_MODE_REASON_NOT_ARMED, h.mgr.status.last_reject_reason);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_POSITION_HOLD, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(motors.pwm_us));
    VP_ASSERT_EQ_INT(VP_SP_OWNER_NONE, h.mgr.status.setpoint_owner);

    /* 2. Manual -> Altitude Hold -> Position Hold bumpless setpoint seeding */
    harness_init_healthy(&h, true);
    in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_MANUAL, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_MANUAL, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_SP_OWNER_RC_MANUAL, h.mgr.status.setpoint_owner);
    VP_ASSERT_TRUE(motors.pwm_us[0] >= VP_PWM_IDLE_ARMED_US);

    harness_refresh_time(&h);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_ALTITUDE_HOLD, &in));
    VP_ASSERT_NEAR(12.5f, h.mgr.active_sp.desired_alt_m, 1e-5); /* Bumpless alt seed */
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_ALTITUDE_HOLD, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_SP_OWNER_ALT_CTL, h.mgr.status.setpoint_owner);

    harness_refresh_time(&h);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_POSITION_HOLD, &in));
    VP_ASSERT_NEAR(5.0f, h.mgr.active_sp.desired_pos_ned_m[0], 1e-5);
    VP_ASSERT_NEAR(-3.0f, h.mgr.active_sp.desired_pos_ned_m[1], 1e-5);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_POSITION_HOLD, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_SP_OWNER_POS_CTL, h.mgr.status.setpoint_owner);

    /* 3. Autonomous / RTL / Land eligibility checks (do NOT implement mission/RTL in B4.3) */
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_AUTONOMOUS, &in));
    VP_ASSERT_EQ_INT(VP_MODE_REASON_MISSION_UNREADY, h.mgr.status.last_reject_reason);
    VP_ASSERT_EQ_INT(VP_FM_POSITION_HOLD, h.mgr.status.active_mode); /* Rejected transition preserves mode */

    h.mission.mission_uploaded = true;
    h.mission.mission_ready = true;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_AUTONOMOUS, &in));
    VP_ASSERT_EQ_INT(VP_MODE_REASON_UNIMPLEMENTED_CAP, h.mgr.status.last_reject_reason);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_RETURN_TO_HOME, &in));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_LAND, &in));

    /* When future autonomous capability flag is enabled, transitions cleanly & reports MISSION owner */
    h.mission.autonomous_capable = true;
    harness_refresh_time(&h);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_AUTONOMOUS, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_AUTONOMOUS, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_SP_OWNER_MISSION, h.mgr.status.setpoint_owner);

    /* 4. Controller reset verification on AUTONOMOUS -> MANUAL downgrade */
    h.loop.pos_ctl.vel_pid[0].integral = 0.75f;
    h.loop.alt_ctl.vvel_pid.integral = 0.20f;
    harness_refresh_time(&h);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_MANUAL, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_NEAR(0.0f, h.loop.pos_ctl.vel_pid[0].integral, 1e-6);
    VP_ASSERT_NEAR(0.0f, h.loop.alt_ctl.vvel_pid.integral, 1e-6);

    /* Recent event history verification */
    vp_mode_event_t ev;
    VP_ASSERT_TRUE(vp_mode_mgr_get_recent_event(&h.mgr, 0U, &ev));
    VP_ASSERT_EQ_INT(VP_FM_MANUAL, ev.to_mode);
    VP_ASSERT_TRUE(ev.accepted);
}

static void test_sensor_failures_and_failsafe_priorities(void) {
    fm_harness_t h;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t oout;

    /* 1. GNSS loss in AUTONOMOUS / POSITION_HOLD demotes immediately to DEGRADED (alt hold) */
    harness_init_healthy(&h, true);
    h.mission.mission_uploaded = true;
    h.mission.mission_ready = true;
    h.mission.autonomous_capable = true;
    vp_mode_inputs_t in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_AUTONOMOUS, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));

    harness_refresh_time(&h);
    h.gnss.fix_type = 2U;
    h.nav.gnss_fresh = false;
    h.nav.pos_valid = false;
    h.nav.vel_valid = false;
    vp_safety_update(&h.safety, h.t_us, &h.imu, &h.batt, &h.rc, &h.gnss, &h.ahrs.attitude, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_DEGRADED, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_MODE_REASON_GNSS_LOSS, h.mgr.status.last_transition_reason);
    VP_ASSERT_TRUE(h.mgr.status.degraded);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_POSITION_HOLD, &in));

    /* 2. Barometer failure & total invalid nav state force fail-closed DEGRADED (DISABLED motors) */
    harness_refresh_time(&h);
    h.nav.baro_fresh = false;
    h.nav.alt_valid = false;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_OUTER_REQ_DISABLED, h.mgr.status.outer_req_mode);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_ALTITUDE_HOLD, &in));

    /* 3. RC loss triggers failsafe override & fail-closed motor cutoff until M2-B5 auto land exists */
    harness_init_healthy(&h, true);
    in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_POSITION_HOLD, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    harness_refresh_time(&h);
    h.rc.link_ok = false;
    vp_safety_update(&h.safety, h.t_us, &h.imu, &h.batt, &h.rc, &h.gnss, &h.ahrs.attitude, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_TRUE(h.mgr.status.failsafe_override);
    VP_ASSERT_EQ_INT(VP_OUTER_REQ_DISABLED, h.mgr.status.outer_req_mode);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);

    /* 4. Critical battery fault forces failsafe lockout */
    harness_init_healthy(&h, true);
    in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_MANUAL, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    harness_refresh_time(&h);
    h.batt.voltage_v = 12.8f; /* < VP_BATT_CRIT_V (13.4 V) */
    vp_safety_update(&h.safety, h.t_us, &h.imu, &h.batt, &h.rc, &h.gnss, &h.ahrs.attitude, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_TRUE(h.mgr.status.failsafe_override);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);

    /* 5. IMU failure, Attitude failure, Watchdog & Emergency-Stop Priority 1 override */
    harness_init_healthy(&h, true);
    in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_POSITION_HOLD, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));

    /* Attitude failure */
    harness_refresh_time(&h);
    h.ahrs.attitude.valid = false;
    vp_safety_update(&h.safety, h.t_us, &h.imu, &h.batt, &h.rc, &h.gnss, &h.ahrs.attitude, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_EMERGENCY_STOP, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);

    /* 6. Re-arming / recovery restrictions after Emergency Stop */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_MANUAL, &in));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_arm(&h.safety));
    vp_safety_set_landed(&h.safety, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_clear_emergency_stop(&h.safety)); /* blocked airborne */

    /* Only after landing + clean sensors + clearing M1 E-stop does mode return to DISARMED */
    vp_safety_set_landed(&h.safety, true);
    harness_refresh_time(&h);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_clear_emergency_stop(&h.safety));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_DISARMED, h.mgr.status.active_mode);

    /* IMU failure & watchdog override check */
    harness_init_healthy(&h, true);
    in = harness_inputs(&h, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_request(&h.mgr, h.t_us, VP_FM_ALTITUDE_HOLD, &in));
    VP_ASSERT_EQ_INT(VP_OK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    harness_refresh_time(&h);
    h.imu.valid = false;
    vp_safety_update(&h.safety, h.t_us, &h.imu, &h.batt, &h.rc, &h.gnss, &h.ahrs.attitude, true);
    in.watchdog_tripped = true;
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_mode_mgr_step(&h.mgr, h.t_us, &in, &h.loop, 0.0f, &motors, &oout));
    VP_ASSERT_EQ_INT(VP_FM_EMERGENCY_STOP, h.mgr.status.active_mode);
    VP_ASSERT_EQ_INT(VP_PWM_DISARMED_US, motors.pwm_us[0]);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(motors.pwm_us));
}

int main(void) {
    test_modes_eligibility_bumpless_transitions_and_resets();
    test_sensor_failures_and_failsafe_priorities();
    VP_TEST_SUMMARY("test_flight_modes");
}
