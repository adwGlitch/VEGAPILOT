#include <math.h>
#include <stdio.h>
#include <string.h>
#include "vp_arming.h"
#include "vp_alt_ctl.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_land.h"
#include "vp_rtl.h"
#include "vp_test.h"

static void make_healthy_sensors(
    uint32_t now_us,
    vp_imu_sample_t *imu,
    vp_battery_sample_t *batt,
    vp_rc_input_t *rc,
    vp_gnss_sample_t *gnss,
    vp_attitude_t *att
) {
    memset(imu, 0, sizeof(*imu));
    imu->timestamp_us = now_us;
    imu->accel_mps2[2] = -9.80665f;
    imu->valid = true;

    memset(batt, 0, sizeof(*batt));
    batt->timestamp_us = now_us;
    batt->voltage_v = 16.0f;
    batt->current_a = 10.0f;
    batt->remaining_pct = 85.0f;
    batt->valid = true;

    memset(rc, 0, sizeof(*rc));
    rc->timestamp_us = now_us;
    rc->throttle = 0.0f;
    rc->link_ok = true;

    memset(gnss, 0, sizeof(*gnss));
    gnss->timestamp_us = now_us;
    gnss->lat_deg = 13.0;
    gnss->lon_deg = 77.5;
    gnss->alt_m = 10.0f;
    gnss->fix_type = 3U;
    gnss->satellites = 10U;
    gnss->hdop = 1.2f;
    gnss->valid = true;

    memset(att, 0, sizeof(*att));
    att->timestamp_us = now_us;
    att->roll_deg = 0.0f;
    att->pitch_deg = 0.0f;
    att->yaw_deg = 0.0f;
    att->valid = true;
}

static vp_recovery_caps_t make_full_caps(uint32_t now_us) {
    vp_recovery_caps_t c;
    memset(&c, 0, sizeof(c));
    c.timestamp_us = now_us;
    c.valid = true;
    c.rtl_capable = true;
    c.home_valid = true;
    c.land_capable = true;
    c.alt_ok = true;
    c.baro_fresh = true;
    c.vvel_ok = true;
    c.pos_vel_ok = true;
    c.gnss_fresh = true;
    c.gnss_discont_exceeded = false;
    c.batt_telem_valid = true;
    c.batt_crit = false;
    c.batt_rtl_status = VP_BATT_ENERGY_SUFFICIENT;
    c.batt_land_status = VP_BATT_ENERGY_SUFFICIENT;
    c.propulsion_capable = true;
    return c;
}

static vp_touchdown_evidence_t make_td_ev(uint32_t now_us) {
    vp_touchdown_evidence_t ev;
    memset(&ev, 0, sizeof(ev));
    ev.timestamp_us = now_us;
    ev.valid = true;
    ev.baro_channel_ok = true;
    ev.baro_td_met = true;
    ev.imu_quiet_ok = true;
    ev.thrust_floor_ok = true;
    ev.agl_valid = true;
    ev.agl_timestamp_us = now_us;
    ev.agl_m = 0.05f;
    ev.agl_quality = 0.95f;
    ev.contact_state = VP_CONTACT_ABSENT;
    ev.producer_contradiction = false;
    return ev;
}

static void bind_all_producers(
    vp_safety_ctx_t *ctx,
    vp_evidence_handle_t *h_caps,
    vp_evidence_handle_t *h_land,
    vp_evidence_handle_t *h_lift
) {
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(ctx, VP_EVID_ROLE_CAPS, h_caps));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(ctx, VP_EVID_ROLE_LAND, h_land));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(ctx, VP_EVID_ROLE_LIFTOFF, h_lift));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_lock_producers(ctx));
}

static void test_boot_unknown_and_producers(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift, h_dup;
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 1000000U;

    vp_safety_init(&ctx);
    VP_ASSERT_EQ_INT(VP_FLIGHT_UNKNOWN, ctx.flight_state);
    VP_ASSERT_TRUE(!ctx.landed);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));
    VP_ASSERT_TRUE(!vp_safety_recovery_motors_allowed(&ctx));

    /* Missing role -> lock fails and marks producers unhealthy */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_CAPS, &h_caps));
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_safety_lock_producers(&ctx));
    VP_ASSERT_TRUE(!ctx.producers_healthy);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_LAND, &h_land));

    /* Full valid binding */
    vp_safety_init(&ctx);
    bind_all_producers(&ctx, &h_caps, &h_land, &h_lift);
    VP_ASSERT_TRUE(ctx.producers_healthy);
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_CAPS, &h_dup));

    /* Arm rejected while flight_state == UNKNOWN */
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_arm(&ctx));
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_disarm(&ctx, false));

    /* Wrong producer handle rejected for touchdown */
    vp_touchdown_evidence_t td = make_td_ev(t);
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_caps, &td));

    /* Valid AGL touchdown evidence confirms UNKNOWN -> LANDED after debounce */
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    t += (VP_TD_CONFIRM_MS * 1000U);
    td = make_td_ev(t);
    VP_ASSERT_TRUE(vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_EQ_INT(VP_FLIGHT_LANDED, ctx.flight_state);

    /* Now arm succeeds */
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    VP_ASSERT_TRUE(vp_safety_normal_motors_allowed(&ctx));
    VP_ASSERT_TRUE(!vp_safety_recovery_motors_allowed_at(&ctx, t));
}

static void test_policy_b_liftoff_recovery_and_disarm_truth(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift;
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 2000000U;

    vp_safety_init(&ctx);
    bind_all_producers(&ctx, &h_caps, &h_land, &h_lift);
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);

    vp_touchdown_evidence_t td = make_td_ev(t);
    (void)vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td);
    t += (VP_TD_CONFIRM_MS * 1000U);
    td = make_td_ev(t);
    VP_ASSERT_TRUE(vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));

    /* Liftoff debounce */
    vp_liftoff_evidence_t lo = { t, true, true, false };
    vp_safety_submit_liftoff_evidence(&ctx, t, &h_lift, &lo);
    VP_ASSERT_EQ_INT(VP_FLIGHT_LANDED, ctx.flight_state);
    t += (VP_LIFTOFF_CONFIRM_MS * 1000U);
    lo.timestamp_us = t;
    vp_safety_submit_liftoff_evidence(&ctx, t, &h_lift, &lo);
    VP_ASSERT_EQ_INT(VP_FLIGHT_AIRBORNE, ctx.flight_state);

    /* Ordinary disarm denied while AIRBORNE */
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_disarm(&ctx, false));

    /* RC loss -> FAILSAFE_ACTIVE; stale/missing caps -> NONE (1000 us) */
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));

    /* Submit fresh valid caps -> grants RTL; normal auth remains FALSE */
    vp_hal_sim_reset();
    vp_hal_sim_advance_time_us(t);
    vp_recovery_caps_t caps = make_full_caps(t);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_RTL, ctx.recovery_auth);
    VP_ASSERT_TRUE(!vp_safety_normal_motors_allowed(&ctx));
    VP_ASSERT_TRUE(vp_safety_recovery_motors_allowed_at(&ctx, t));
    VP_ASSERT_TRUE(vp_safety_motors_allowed(&ctx));

    /* Stale caps revoke recovery auth immediately */
    VP_ASSERT_TRUE(!vp_safety_recovery_motors_allowed_at(&ctx, t + ((VP_CAPS_MAX_AGE_MS + 1U) * 1000U)));

    /* Emergency disarm forces NONE/DISARMED while PRESERVING AIRBORNE */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_disarm(&ctx, true));
    VP_ASSERT_EQ_INT(VP_FLIGHT_AIRBORNE, ctx.flight_state);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
    VP_ASSERT_TRUE(!vp_safety_motors_allowed(&ctx));
}

static void test_battery_tristate_grace_and_land_timeout(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift;
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 0xFFFFFF00U; /* Start near uint32_t wraparound! */

    vp_safety_init(&ctx);
    bind_all_producers(&ctx, &h_caps, &h_land, &h_lift);
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_set_landed(&ctx, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false); /* AIRBORNE */

    /* Trigger RC loss + valid LAND caps */
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_recovery_caps_t caps = make_full_caps(t);
    caps.batt_rtl_status = VP_BATT_ENERGY_UNKNOWN;
    caps.batt_land_status = VP_BATT_ENERGY_UNKNOWN;
    caps.batt_telem_valid = false;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);
    VP_ASSERT_TRUE(ctx.batt_unmon_land_active);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_BATT_FAULT) != 0U);

    /* Recovery within grace clears timer */
    t += 1000000U; /* crosses wraparound cleanly */
    caps = make_full_caps(t);
    caps.rtl_capable = false;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_TRUE(!ctx.batt_unmon_land_active);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);

    /* LAND timeout latches VP_FS_LAND_TIMEOUT WITHOUT auto-disarm or cutting motors */
    t += (VP_LAND_MAX_DURATION_MS * 1000U);
    caps = make_full_caps(t);
    caps.rtl_capable = false;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_LAND_TIMEOUT) != 0U);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);
    VP_ASSERT_EQ_INT(VP_FLIGHT_AIRBORNE, ctx.flight_state);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);

    /* Unknown battery grace expiration revokes LAND -> NONE */
    caps.batt_land_status = VP_BATT_ENERGY_UNKNOWN;
    caps.batt_telem_valid = false;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    t += (VP_BATT_UNMON_LAND_GRACE_MS * 1000U);
    caps.timestamp_us = t;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);

    /* Confirmed INSUFFICIENT raises VP_FS_PROPULSION_FAULT immediately */
    t += 10000U;
    caps = make_full_caps(t);
    caps.batt_land_status = VP_BATT_ENERGY_INSUFFICIENT;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_TRUE((ctx.failsafe_flags & VP_FS_PROPULSION_FAULT) != 0U);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
}

static void test_agl_truth_table_and_f02_debounce(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift;
    uint32_t t = 5000000U;
    vp_safety_init(&ctx);
    bind_all_producers(&ctx, &h_caps, &h_land, &h_lift);

    /* AGL too high -> contradiction */
    vp_touchdown_evidence_t td = make_td_ev(t);
    td.agl_m = 1.5f;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_TRUE(ctx.td_contradiction_latched);

    /* AGL NaN -> rejected */
    td = make_td_ev(t);
    td.agl_m = (float)NAN;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));

    /* AGL low quality -> rejected */
    td = make_td_ev(t);
    td.agl_quality = 0.2f;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));

    /* Contact VALID_OPEN contradicts grounded candidate */
    td = make_td_ev(t);
    td.contact_state = VP_CONTACT_VALID_OPEN;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_TRUE(ctx.td_contradiction_latched);

    /* Contact INVALID warns but does not contradict */
    td = make_td_ev(t);
    td.contact_state = VP_CONTACT_INVALID;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_TRUE(ctx.td_contact_warning);
    t += (VP_TD_CONFIRM_MS * 1000U);
    td.timestamp_us = t;
    td.agl_timestamp_us = t;
    VP_ASSERT_TRUE(vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_EQ_INT(VP_FLIGHT_LANDED, ctx.flight_state);

    /* F-02 debounce: single healthy sample must NOT exit FAILSAFE_ACTIVE */
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);

    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ARM_FAILSAFE_ACTIVE, ctx.arm_state);

    t += 10000U;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_safety_request_mode_at(&ctx, t, VP_MODE_MANUAL_STABILIZE));

    t += (VP_FAULT_CLEAR_CONFIRM_MS * 1000U);
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_mode_at(&ctx, t, VP_MODE_MANUAL_STABILIZE));
    VP_ASSERT_EQ_INT(VP_ARM_ARMED, ctx.arm_state);
}

static void test_critical_section_nesting_and_hal_pwm(void) {
    (void)vp_hal_init();
    vp_hal_sim_set_sim_mie(1U);
    uint32_t k1 = vp_hal_critical_enter();
    VP_ASSERT_EQ_INT(1, (int)k1);
    VP_ASSERT_EQ_INT(0, (int)vp_hal_sim_get_sim_mie());
    uint32_t k2 = vp_hal_critical_enter();
    VP_ASSERT_EQ_INT(0, (int)k2);
    VP_ASSERT_EQ_INT(2, (int)vp_hal_sim_get_crit_depth());
    vp_hal_critical_exit(k2);
    VP_ASSERT_EQ_INT(0, (int)vp_hal_sim_get_sim_mie()); /* stays masked! */
    vp_hal_critical_exit(k1);
    VP_ASSERT_EQ_INT(1, (int)vp_hal_sim_get_sim_mie());
    VP_ASSERT_EQ_INT(0, (int)vp_hal_sim_get_crit_depth());

    /* Initially disabled MIE stays disabled */
    vp_hal_sim_set_sim_mie(0U);
    uint32_t k0 = vp_hal_critical_enter();
    VP_ASSERT_EQ_INT(0, (int)k0);
    vp_hal_critical_exit(k0);
    VP_ASSERT_EQ_INT(0, (int)vp_hal_sim_get_sim_mie());

    /* Unauthorized PWM write rejected and forced to 1000 us */
    uint16_t cmd[VP_MOTOR_COUNT] = { 1700U, 1700U, 1700U, 1700U };
    uint16_t out[VP_MOTOR_COUNT] = { 0U, 0U, 0U, 0U };
    VP_ASSERT_EQ_INT(VP_ERR_SAFETY_LOCK, vp_hal_pwm_write_us(cmd));
    vp_hal_sim_get_motors_us(out);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        VP_ASSERT_EQ_INT(1000, (int)out[i]);
    }
    vp_hal_pwm_disarm_all();
    VP_ASSERT_TRUE(vp_hal_sim_get_disarm_call_count() >= 1U);
}

static void test_sh1_defects_and_sh2_mode_auth_separation(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift;
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 9000000U;

    /* SH1-D3: Unlocked producers reject evidence submission */
    vp_safety_init(&ctx);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_CAPS, &h_caps));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_LAND, &h_land));
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_register_evidence_producer(&ctx, VP_EVID_ROLE_LIFTOFF, &h_lift));
    vp_recovery_caps_t caps = make_full_caps(t);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_TRUE(!ctx.has_caps);

    /* Lock now; confirm healthy */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_lock_producers(&ctx));

    /* SH1-D2: Contradiction remains LATCHED across subsequent valid candidate */
    vp_touchdown_evidence_t td = make_td_ev(t);
    td.agl_m = 2.0f;
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_TRUE(ctx.td_contradiction_latched);
    td = make_td_ev(t);
    VP_ASSERT_TRUE(!vp_safety_submit_touchdown_evidence(&ctx, t, &h_land, &td));
    VP_ASSERT_TRUE(ctx.td_contradiction_latched); /* Still latched! */
    vp_safety_clear_td_contradiction(&ctx);
    VP_ASSERT_TRUE(!ctx.td_contradiction_latched);

    /* Arm & enter AIRBORNE -> RC loss -> LAND auth */
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_set_landed(&ctx, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);

    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    caps = make_full_caps(t);
    caps.rtl_capable = false;
    caps.batt_telem_valid = false;
    caps.batt_land_status = VP_BATT_ENERGY_UNKNOWN;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);
    VP_ASSERT_TRUE(vp_safety_land_authorized_at(&ctx, t));
    VP_ASSERT_TRUE(!vp_safety_rtl_authorized_at(&ctx, t)); /* SH2: RTL denied under LAND auth! */

    /* SH1-D1: NULL/invalid/stale caps revoke auth WITHOUT resetting land/grace timers */
    uint32_t saved_land_start = ctx.land_elapsed_start_us;
    uint32_t saved_batt_start = ctx.batt_unmon_land_start_us;
    VP_ASSERT_TRUE(ctx.land_timing_active);
    VP_ASSERT_TRUE(ctx.batt_unmon_land_active);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, NULL);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
    VP_ASSERT_TRUE(ctx.land_timing_active);
    VP_ASSERT_EQ_INT((int)saved_land_start, (int)ctx.land_elapsed_start_us);
    VP_ASSERT_TRUE(ctx.batt_unmon_land_active);
    VP_ASSERT_EQ_INT((int)saved_batt_start, (int)ctx.batt_unmon_land_start_us);

    /* SH2: vp_alt_ctl rejects unhealthy attitude unconditionally during recovery LAND */
    vp_hal_sim_reset();
    vp_hal_sim_advance_time_us(t);
    caps = make_full_caps(t);
    caps.rtl_capable = false;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);
    vp_alt_ctl_t alt_ctl;
    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_alt_ctl_init(&alt_ctl, &alt_cfg));
    vp_nav_state_t nav;
    memset(&nav, 0, sizeof(nav));
    nav.timestamp_us = t;
    nav.imu_fresh = true;
    nav.alt_valid = true;
    nav.baro_fresh = true;
    nav.altitude_m = 5.0f;
    nav.vertical_vel_mps = 0.0f;
    nav.attitude_healthy = false;
    nav.health.state = VP_NAV_STATE_HEALTHY;
    vp_alt_ctl_out_t alt_out;
    VP_ASSERT_EQ_INT(VP_ERR_STATE, vp_alt_ctl_step(&alt_ctl, &ctx, t, 4.0f, &nav, &alt_out));
}

static void test_aud01_to_aud08_closure(void) {
    vp_safety_ctx_t ctx;
    vp_evidence_handle_t h_caps, h_land, h_lift;
    vp_imu_sample_t imu;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    vp_attitude_t att;
    uint32_t t = 12000000U;

    vp_safety_init(&ctx);
    bind_all_producers(&ctx, &h_caps, &h_land, &h_lift);
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_safety_set_landed(&ctx, true);
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_arm(&ctx));
    vp_safety_set_landed(&ctx, false);

    /* RC loss -> RTL auth (normal auth is FALSE!) */
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    vp_recovery_caps_t caps = make_full_caps(t);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_RTL, ctx.recovery_auth);
    VP_ASSERT_TRUE(!vp_safety_normal_motors_allowed(&ctx)); /* AUD-04 precondition */
    VP_ASSERT_TRUE(vp_safety_rtl_authorized_at(&ctx, t));
    VP_ASSERT_TRUE(!vp_safety_land_authorized_at(&ctx, t));

    /* AUD-01: Failsafe RTL -> LAND handoff succeeds WITHOUT normal ARMED auth */
    VP_ASSERT_EQ_INT(VP_OK, vp_safety_request_recovery_land_handoff(&ctx, t));
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth);
    VP_ASSERT_TRUE(ctx.land_phase_latched);
    VP_ASSERT_TRUE(vp_safety_land_authorized_at(&ctx, t));
    VP_ASSERT_TRUE(!vp_safety_rtl_authorized_at(&ctx, t));

    /* AUD-05: LAND -> NULL/stale caps -> valid RTL caps MUST NOT climb back into RTL */
    uint32_t saved_land_start = ctx.land_elapsed_start_us;
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, NULL);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_NONE, ctx.recovery_auth);
    VP_ASSERT_TRUE(ctx.land_phase_latched);
    t += 10000U;
    make_healthy_sensors(t, &imu, &batt, &rc, &gnss, &att);
    rc.link_ok = false;
    vp_safety_update(&ctx, t, &imu, &batt, &rc, &gnss, &att, false);
    caps = make_full_caps(t);
    vp_safety_submit_recovery_caps(&ctx, t, &h_caps, &caps);
    VP_ASSERT_EQ_INT(VP_REC_AUTH_LAND, ctx.recovery_auth); /* stays LAND, never RTL! */
    VP_ASSERT_EQ_INT((int)saved_land_start, (int)ctx.land_elapsed_start_us);

    /* AUD-06: Stale now_us passed to vp_safety_request_mode_at() rejected */
    VP_ASSERT_EQ_INT(
        VP_ERR_SAFETY_LOCK,
        vp_safety_request_mode_at(&ctx, t + ((VP_CAPS_MAX_AGE_MS + 10U) * 1000U), VP_MODE_MANUAL_STABILIZE)
    );

    /* AUD-07: vp_rtl_init rejects overflow-prone max_gnss_discont_ms; reset clears flag */
    vp_rtl_mgr_t rtl;
    vp_rtl_config_t rcfg = vp_rtl_default_config();
    rcfg.max_gnss_discont_ms = 0x80000000U / 1000U + 1U;
    VP_ASSERT_EQ_INT(VP_ERR_INVALID_ARG, vp_rtl_init(&rtl, &rcfg));
    rcfg = vp_rtl_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_rtl_init(&rtl, &rcfg));
    rtl.gnss_discont_active = true;
    rtl.gnss_discont_start_us = 1234U;
    vp_rtl_reset(&rtl, NULL);
    VP_ASSERT_TRUE(!rtl.gnss_discont_active);
    VP_ASSERT_EQ_INT(0, (int)rtl.gnss_discont_start_us);

    /* AUD-03: vp_land_set_evidence_producer & vp_land_set_agl_sample compile & persist across reset */
    vp_land_ctx_t land;
    vp_land_config_t lcfg = vp_land_default_config();
    VP_ASSERT_EQ_INT(VP_OK, vp_land_init(&land, &lcfg));
    vp_land_set_evidence_producer(&land, &h_land);
    vp_land_set_agl_sample(&land, t, 0.05f, 0.95f, VP_CONTACT_ABSENT, true);
    VP_ASSERT_TRUE(land.has_land_handle);
    vp_land_reset(&land);
    VP_ASSERT_TRUE(land.has_land_handle);
}

int main(void) {
    test_boot_unknown_and_producers();
    test_policy_b_liftoff_recovery_and_disarm_truth();
    test_battery_tristate_grace_and_land_timeout();
    test_agl_truth_table_and_f02_debounce();
    test_critical_section_nesting_and_hal_pwm();
    test_sh1_defects_and_sh2_mode_auth_separation();
    test_aud01_to_aud08_closure();
    VP_TEST_SUMMARY("test_recovery_auth");
}
