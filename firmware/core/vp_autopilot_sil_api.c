#include "vp_autopilot_sil_api.h"

#include <limits.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "vp_ahrs.h"
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_att_ctl.h"
#include "vp_baro_proc.h"
#include "vp_comm.h"
#include "vp_gnss_proc.h"
#include "vp_hal.h"
#include "vp_hal_sim.h"
#include "vp_imu_driver.h"
#include "vp_imu_proc.h"
#include "vp_land.h"
#include "vp_mag_driver.h"
#include "vp_mission.h"
#include "vp_mixer.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_rate_ctl.h"
#include "vp_rtl.h"
#include "vp_types.h"

#define VP_AP_SIL_50HZ_US 20000U

typedef struct {
    bool initialized;

    vp_safety_ctx_t safety;
    vp_imu_driver_t imu_drv;
    vp_imu_sim_ctx_t imu_sim;
    vp_imu_proc_t imu_proc;

    vp_baro_proc_t baro_proc;
    vp_gnss_proc_t gnss_proc;
    vp_ahrs_t ahrs;
    vp_nav_est_t nav_est;

    vp_flight_loop_t loop;
    vp_mode_mgr_t mode_mgr;
    vp_mode_mission_status_t mission_status;
    vp_mission_mgr_t mission_mgr;
    vp_comm_t comm;
    vp_rtl_mgr_t rtl;
    vp_land_ctx_t land;
    vp_evidence_handle_t caps_handle;
    vp_evidence_handle_t land_handle;
    vp_evidence_handle_t liftoff_handle;
    uint32_t last_mav_hb_us;
    uint32_t last_mav_telem_us;
    uint32_t last_mav_sys_us;
    bool mav_sched_init;

    vp_imu_sample_t imu_raw;
    vp_imu_sample_t imu_proc_sample;
    vp_mag_sample_t mag_sample;
    vp_baro_sample_t baro_sample;
    vp_baro_proc_out_t baro_out;
    vp_gnss_nav_sample_t gnss_sample;
    vp_gnss_proc_out_t gnss_out;
    vp_battery_sample_t batt;
    vp_rc_input_t rc;

    vp_attitude_t attitude;
    vp_nav_state_t nav_state;
    vp_motor_output_t motors;
    vp_outer_ctl_out_t outer_out;
    vp_rtl_report_t rtl_report;
    vp_land_report_t land_report;

    bool imu_dirty;
    bool has_mag;
    bool baro_dirty;
    bool has_baro_out;
    bool gnss_dirty;
    bool has_gnss_out;
    bool watchdog_forced;
    bool has_safety_50hz;
    uint32_t last_safety_50hz_us;

    bool has_custom_sp;
    float custom_north_m;
    float custom_east_m;
    float custom_alt_m;
    float custom_yaw_deg;
    bool custom_yaw_hold;
} vp_ap_sil_ctx_t;

static vp_ap_sil_ctx_t g_ap;

static bool ap_sil_motor_auth_cb(const void *ctx) {
    /* P62-SA-06: Enforce watchdog lockout directly inside HAL motor auth callback. */
    if (g_ap.watchdog_forced || vp_hal_watchdog_tripped()) {
        return false;
    }
    return vp_safety_motors_allowed((const vp_safety_ctx_t *)ctx);
}

static vp_mode_inputs_t build_mode_inputs(void) {
    vp_mode_inputs_t in;
    in.safety = &g_ap.safety;
    in.imu = &g_ap.imu_proc_sample;
    in.rc = &g_ap.rc;
    in.batt = &g_ap.batt;
    in.gnss = &g_ap.gnss_sample.base;
    in.ahrs = &g_ap.ahrs;
    in.nav = &g_ap.nav_state;
    in.flight_loop = &g_ap.loop;
    in.mission = &g_ap.mission_status;
    in.watchdog_tripped = g_ap.watchdog_forced || vp_hal_watchdog_tripped();
    return in;
}

int32_t vp_ap_sil_init(
    double lat0_deg,
    double lon0_deg,
    double alt0_m,
    float sea_level_pa
) {
    memset(&g_ap, 0, sizeof(g_ap));

    if (!isfinite(lat0_deg) || !isfinite(lon0_deg) || !isfinite(alt0_m) ||
        !isfinite(sea_level_pa) || sea_level_pa <= 0.0f) {
        return (int32_t)VP_ERR_INVALID_ARG;
    }

    (void)vp_hal_init();
    vp_hal_sim_reset();
    (void)vp_hal_pwm_init();
    vp_safety_init(&g_ap.safety);
    vp_hal_pwm_set_auth_callback(ap_sil_motor_auth_cb, &g_ap.safety);

    /* Configure IMU simulation backend + M2-B1 IMU processing pipeline */
    memset(&g_ap.imu_drv, 0, sizeof(g_ap.imu_drv));
    vp_imu_sim_bind(&g_ap.imu_drv, &g_ap.imu_sim);
    vp_imu_config_t imu_drv_cfg = { 250U, 80.0f, 35.0f };
    if (vp_imu_init(&g_ap.imu_drv, &imu_drv_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    vp_imu_proc_config_t imu_proc_cfg;
    memset(&imu_proc_cfg, 0, sizeof(imu_proc_cfg));
    imu_proc_cfg.nominal_rate_hz = 250.0f;
    imu_proc_cfg.accel_lpf_cutoff_hz = 35.0f;
    imu_proc_cfg.gyro_lpf_cutoff_hz = 45.0f;
    imu_proc_cfg.max_dt_us = 100000U;
    imu_proc_cfg.accel_scale[0] = 1.0f;
    imu_proc_cfg.accel_scale[1] = 1.0f;
    imu_proc_cfg.accel_scale[2] = 1.0f;
    imu_proc_cfg.accel_min_norm_mps2 = 0.1f;
    imu_proc_cfg.accel_max_norm_mps2 = 80.0f;
    imu_proc_cfg.accel_max_axis_mps2 = 75.0f;
    if (vp_imu_proc_init(&g_ap.imu_proc, &g_ap.imu_drv, &imu_proc_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    /* Configure barometer processor with explicit sea-level & ground reference pressure */
    vp_baro_proc_config_t baro_cfg = vp_baro_proc_default_config();
    baro_cfg.sea_level_pa = sea_level_pa;
    baro_cfg.nominal_rate_hz = 50.0f;
    baro_cfg.max_dt_us = 250000U;
    if (vp_baro_proc_init(&g_ap.baro_proc, &baro_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }
    double isa_factor = 1.0 - 2.25577e-5 * alt0_m;
    if (isa_factor <= 0.1) {
        return (int32_t)VP_ERR_INVALID_ARG;
    }
    float ground_ref_pa = sea_level_pa * (float)pow(isa_factor, 5.25588);
    if (vp_baro_proc_set_ref_pressure(&g_ap.baro_proc, ground_ref_pa) != VP_OK) {
        return (int32_t)VP_ERR_INVALID_ARG;
    }

    /* Configure GNSS processor with local tangent-plane origin */
    vp_gnss_proc_config_t gnss_cfg = vp_gnss_proc_default_config();
    if (vp_gnss_proc_init(&g_ap.gnss_proc, &gnss_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }
    if (vp_gnss_proc_set_origin(&g_ap.gnss_proc, lat0_deg, lon0_deg, alt0_m) != VP_OK) {
        return (int32_t)VP_ERR_INVALID_ARG;
    }

    /* Configure M2-B2 AHRS and M2-B3 Navigation State Estimator */
    vp_ahrs_config_t ahrs_cfg = vp_ahrs_default_config();
    ahrs_cfg.accel_gate_min_mps2 = 0.20f * 9.80665f;
    ahrs_cfg.accel_gate_max_mps2 = 4.50f * 9.80665f;
    if (vp_ahrs_init(&g_ap.ahrs, &ahrs_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    vp_nav_est_config_t nav_cfg = vp_nav_est_default_config();
    if (vp_nav_est_init(&g_ap.nav_est, &nav_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    /* Configure M2-B4 flight control loop */
    vp_alt_ctl_config_t alt_cfg = vp_alt_ctl_default_config();
    vp_pos_ctl_config_t pos_cfg = vp_pos_ctl_default_config();
    vp_att_ctl_config_t att_cfg = vp_att_ctl_default_config();
    vp_rate_ctl_config_t rate_cfg = vp_rate_ctl_default_config();
    if (vp_flight_loop_init(&g_ap.loop, &alt_cfg, &pos_cfg, &att_cfg, &rate_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    /* Configure M2-B4.3 mode manager & M2-B5.2 RTL + Landing managers */
    vp_mode_mgr_config_t mode_cfg = vp_mode_mgr_default_config();
    if (vp_mode_mgr_init(&g_ap.mode_mgr, &mode_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    vp_rtl_config_t rtl_cfg = vp_rtl_default_config();
    if (vp_rtl_init(&g_ap.rtl, &rtl_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    vp_land_config_t land_cfg = vp_land_default_config();
    if (vp_land_init(&g_ap.land, &land_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }

    /* P62-NC-01: Register & lock all 3 mandatory SH1 evidence producers at init. */
    if (vp_safety_register_evidence_producer(&g_ap.safety, VP_EVID_ROLE_CAPS, &g_ap.caps_handle) != VP_OK ||
        vp_safety_register_evidence_producer(&g_ap.safety, VP_EVID_ROLE_LAND, &g_ap.land_handle) != VP_OK ||
        vp_safety_register_evidence_producer(&g_ap.safety, VP_EVID_ROLE_LIFTOFF, &g_ap.liftoff_handle) != VP_OK ||
        vp_safety_lock_producers(&g_ap.safety) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }
    vp_land_set_evidence_producer(&g_ap.land, &g_ap.land_handle);

    vp_mission_config_t msn_cfg = vp_mission_default_config();
    if (vp_mission_init(&g_ap.mission_mgr, &msn_cfg) != VP_OK) {
        return (int32_t)VP_ERR_STATE;
    }
    vp_comm_init(&g_ap.comm, 1U, 1U);
    g_ap.mav_sched_init = false;

    memset(&g_ap.mission_status, 0, sizeof(g_ap.mission_status));
    g_ap.mission_status.rtl_capable = false;
    g_ap.mission_status.land_capable = true;
    g_ap.mission_status.autonomous_capable = false;

    vp_mixer_output_disarmed(&g_ap.motors);
    vp_thrust_cmd_disarmed(&g_ap.outer_out.thrust);
    g_ap.rtl_report = g_ap.rtl.report;
    g_ap.land_report = g_ap.land.report;
    g_ap.initialized = true;
    return (int32_t)VP_OK;
}

void vp_ap_sil_set_imu(
    uint32_t ts_us,
    float ax_mps2,
    float ay_mps2,
    float az_mps2,
    float gx_rps,
    float gy_rps,
    float gz_rps,
    bool valid
) {
    g_ap.imu_raw.timestamp_us = ts_us;
    g_ap.imu_raw.accel_mps2[0] = ax_mps2;
    g_ap.imu_raw.accel_mps2[1] = ay_mps2;
    g_ap.imu_raw.accel_mps2[2] = az_mps2;
    g_ap.imu_raw.gyro_rps[0] = gx_rps;
    g_ap.imu_raw.gyro_rps[1] = gy_rps;
    g_ap.imu_raw.gyro_rps[2] = gz_rps;
    g_ap.imu_raw.valid = valid;
    g_ap.imu_sim.next_sample = g_ap.imu_raw;
    g_ap.imu_dirty = true;
}

void vp_ap_sil_set_mag(
    uint32_t ts_us,
    float mx_ut,
    float my_ut,
    float mz_ut,
    bool valid
) {
    g_ap.mag_sample.timestamp_us = ts_us;
    g_ap.mag_sample.field_ut[0] = mx_ut;
    g_ap.mag_sample.field_ut[1] = my_ut;
    g_ap.mag_sample.field_ut[2] = mz_ut;
    g_ap.mag_sample.valid = valid;
    g_ap.has_mag = true;
}

void vp_ap_sil_set_baro(
    uint32_t ts_us,
    float pressure_pa,
    float temperature_c,
    bool valid
) {
    g_ap.baro_sample.timestamp_us = ts_us;
    g_ap.baro_sample.pressure_pa = pressure_pa;
    g_ap.baro_sample.temperature_c = temperature_c;
    g_ap.baro_sample.altitude_m = 0.0f;
    g_ap.baro_sample.valid = valid;
    g_ap.baro_dirty = true;
}

void vp_ap_sil_set_gnss(
    uint32_t ts_us,
    double lat_deg,
    double lon_deg,
    float alt_m,
    float vn_mps,
    float ve_mps,
    float vd_mps,
    bool vel_valid,
    uint8_t fix_type,
    uint8_t satellites,
    float hdop,
    bool valid
) {
    g_ap.gnss_sample.base.timestamp_us = ts_us;
    g_ap.gnss_sample.base.lat_deg = lat_deg;
    g_ap.gnss_sample.base.lon_deg = lon_deg;
    g_ap.gnss_sample.base.alt_m = alt_m;
    g_ap.gnss_sample.base.fix_type = fix_type;
    g_ap.gnss_sample.base.satellites = satellites;
    g_ap.gnss_sample.base.hdop = hdop;
    g_ap.gnss_sample.base.valid = valid;
    g_ap.gnss_sample.vel_ned_mps[0] = vn_mps;
    g_ap.gnss_sample.vel_ned_mps[1] = ve_mps;
    g_ap.gnss_sample.vel_ned_mps[2] = vd_mps;
    g_ap.gnss_sample.vel_valid = vel_valid;
    g_ap.gnss_dirty = true;
    vp_hal_sim_set_gnss(&g_ap.gnss_sample.base);
}

void vp_ap_sil_set_battery(
    uint32_t ts_us,
    float voltage_v,
    float current_a,
    float remaining_pct,
    bool valid
) {
    g_ap.batt.timestamp_us = ts_us;
    g_ap.batt.voltage_v = voltage_v;
    g_ap.batt.current_a = current_a;
    g_ap.batt.remaining_pct = remaining_pct;
    g_ap.batt.valid = valid;
    vp_hal_sim_set_battery(&g_ap.batt);
}

void vp_ap_sil_set_rc(
    uint32_t ts_us,
    float roll,
    float pitch,
    float yaw,
    float throttle,
    bool link_ok
) {
    g_ap.rc.timestamp_us = ts_us;
    g_ap.rc.roll = roll;
    g_ap.rc.pitch = pitch;
    g_ap.rc.yaw = yaw;
    g_ap.rc.throttle = throttle;
    g_ap.rc.link_ok = link_ok;
    vp_hal_sim_set_rc(&g_ap.rc);
}

void vp_ap_sil_set_landed(bool landed) {
    if (!g_ap.initialized) {
        return;
    }
    vp_safety_set_landed(&g_ap.safety, landed);
}

void vp_ap_sil_force_watchdog_trip(bool tripped) {
    g_ap.watchdog_forced = tripped;
    vp_hal_sim_force_watchdog_trip(tripped);
}

int32_t vp_ap_sil_step(uint32_t dt_us) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }

    vp_hal_sim_advance_time_us(dt_us);
    uint32_t now_us = vp_hal_micros();

    /* 1. Process new IMU sample -> AHRS */
    if (g_ap.imu_dirty) {
        g_ap.imu_dirty = false;
        (void)vp_imu_proc_step(&g_ap.imu_proc, now_us, &g_ap.imu_proc_sample);
        vp_hal_sim_set_imu(&g_ap.imu_proc_sample);
        (void)vp_ahrs_step(
            &g_ap.ahrs,
            now_us,
            &g_ap.imu_proc_sample,
            g_ap.has_mag ? &g_ap.mag_sample : NULL,
            &g_ap.attitude
        );
    }

    /* 2. Process barometer & GNSS updates only when fresh samples arrive */
    if (g_ap.baro_dirty) {
        g_ap.baro_dirty = false;
        (void)vp_baro_proc_step(&g_ap.baro_proc, now_us, &g_ap.baro_sample, &g_ap.baro_out);
        g_ap.has_baro_out = true;
    }
    if (g_ap.gnss_dirty) {
        g_ap.gnss_dirty = false;
        (void)vp_gnss_proc_step(&g_ap.gnss_proc, now_us, &g_ap.gnss_sample, &g_ap.gnss_out);
        g_ap.has_gnss_out = true;
    }

    /* 3. Navigation state estimation */
    (void)vp_nav_est_step(
        &g_ap.nav_est,
        now_us,
        &g_ap.imu_proc_sample,
        &g_ap.ahrs,
        g_ap.has_baro_out ? &g_ap.baro_out : NULL,
        g_ap.has_gnss_out ? &g_ap.gnss_out : NULL,
        &g_ap.nav_state
    );

    /* 4. M1 Safety checks: 250 Hz fast-path + P62-NC-01 SH1 evidence submissions + 50 Hz supervisor */
    bool wdt_tripped = g_ap.watchdog_forced || vp_hal_watchdog_tripped();
    vp_safety_fast_check(&g_ap.safety, now_us, &g_ap.imu_proc_sample, &g_ap.rc, &g_ap.attitude, wdt_tripped);

    vp_recovery_caps_t caps;
    memset(&caps, 0, sizeof(caps));
    caps.timestamp_us = now_us;
    caps.valid = true;
    caps.rtl_capable = g_ap.mission_status.rtl_capable;
    caps.home_valid = g_ap.rtl.home.valid;
    caps.land_capable = g_ap.mission_status.land_capable;
    caps.alt_ok = g_ap.nav_state.alt_valid;
    caps.baro_fresh = g_ap.nav_state.baro_fresh;
    caps.vvel_ok = g_ap.nav_state.alt_valid && isfinite(g_ap.nav_state.vertical_vel_mps);
    caps.pos_vel_ok = g_ap.nav_state.pos_valid && g_ap.nav_state.vel_valid;
    caps.gnss_fresh = g_ap.nav_state.gnss_fresh;
    caps.gnss_discont_exceeded = g_ap.rtl.gnss_discont_active;
    caps.batt_telem_valid = g_ap.batt.valid && isfinite(g_ap.batt.voltage_v);
    caps.batt_crit = (g_ap.safety.failsafe_flags & VP_FS_LOW_BATT_CRIT) != 0U;
    caps.batt_rtl_status = caps.batt_telem_valid
                               ? (caps.batt_crit ? VP_BATT_ENERGY_INSUFFICIENT : VP_BATT_ENERGY_SUFFICIENT)
                               : VP_BATT_ENERGY_UNKNOWN;
    caps.batt_land_status = caps.batt_telem_valid
                                ? (caps.batt_crit ? VP_BATT_ENERGY_INSUFFICIENT : VP_BATT_ENERGY_SUFFICIENT)
                                : VP_BATT_ENERGY_UNKNOWN;
    caps.propulsion_capable = !wdt_tripped && g_ap.imu_proc_sample.valid && g_ap.attitude.valid;
    vp_safety_submit_recovery_caps(&g_ap.safety, now_us, &g_ap.caps_handle, &caps);

    if (g_ap.nav_state.alt_valid && g_ap.nav_state.imu_fresh) {
        vp_liftoff_evidence_t lo_ev;
        lo_ev.timestamp_us = now_us;
        lo_ev.valid = true;
        lo_ev.alt_above_liftoff = (g_ap.nav_state.altitude_m > 0.35f);
        lo_ev.vvel_above_liftoff = (g_ap.nav_state.vertical_vel_mps > 0.25f);
        vp_safety_submit_liftoff_evidence(&g_ap.safety, now_us, &g_ap.liftoff_handle, &lo_ev);
    }

    /* Desktop-SIL synthetic AGL feed ONLY (not a physical rangefinder; Phase 7 hardware required). */
    vp_land_set_agl_sample(
        &g_ap.land,
        now_us,
        g_ap.nav_state.altitude_m,
        1.0f,
        VP_CONTACT_ABSENT,
        g_ap.nav_state.alt_valid && isfinite(g_ap.nav_state.altitude_m)
    );

    uint32_t age_50hz = (uint32_t)(now_us - g_ap.last_safety_50hz_us);
    if (!g_ap.has_safety_50hz || age_50hz >= VP_AP_SIL_50HZ_US) {
        g_ap.has_safety_50hz = true;
        g_ap.last_safety_50hz_us = now_us;
        vp_safety_update(
            &g_ap.safety,
            now_us,
            &g_ap.imu_proc_sample,
            &g_ap.batt,
            &g_ap.rc,
            &g_ap.gnss_sample.base,
            &g_ap.attitude,
            wdt_tripped
        );
    }
    if (!wdt_tripped) {
        vp_hal_watchdog_kick();
    }

    /* 5. Apply optional caller position/altitude setpoint when in HOLD modes */
    vp_fm_id_t active = g_ap.mode_mgr.status.active_mode;
    if (g_ap.has_custom_sp &&
        (active == VP_FM_ALTITUDE_HOLD || active == VP_FM_POSITION_HOLD)) {
        g_ap.mode_mgr.active_sp.desired_alt_m = g_ap.custom_alt_m;
        g_ap.mode_mgr.has_seeded_alt = true;
        if (active == VP_FM_POSITION_HOLD) {
            g_ap.mode_mgr.active_sp.desired_pos_ned_m[0] = g_ap.custom_north_m;
            g_ap.mode_mgr.active_sp.desired_pos_ned_m[1] = g_ap.custom_east_m;
            g_ap.mode_mgr.has_seeded_pos = true;
        }
    }

    /* 6. AUD-09: Execute RTL + Flight Mode Manager + Inner/Outer Control Loops FIRST
     *    so LAND uses current-tick active_mode and outer_out.alt_out (never stale prior tick). */
    vp_mode_inputs_t mode_in = build_mode_inputs();
    vp_status_t st = vp_rtl_step_with_safety(
        &g_ap.rtl,
        now_us,
        g_ap.has_gnss_out ? &g_ap.gnss_out : NULL,
        &mode_in,
        &g_ap.safety,
        &g_ap.mode_mgr,
        &g_ap.mission_status,
        &g_ap.loop,
        &g_ap.motors,
        &g_ap.outer_out,
        &g_ap.rtl_report
    );

    /* AUD-01: If failsafe RTL just handed off or aborted into LAND, transition safety recovery auth atomically */
    if (g_ap.safety.arm_state == VP_ARM_FAILSAFE_ACTIVE &&
        g_ap.safety.recovery_auth == VP_REC_AUTH_RTL &&
        (g_ap.rtl_report.handoff_to_land || g_ap.rtl_report.state == VP_RTL_ABORTED)) {
        (void)vp_safety_request_recovery_land_handoff(&g_ap.safety, now_us);
    }

    /* 7. Coordinate Controlled Landing using CURRENT-TICK mode & alt_ctl output */
    active = g_ap.mode_mgr.status.active_mode;
    if (active == VP_FM_LAND) {
        if (g_ap.land.state == VP_LAND_IDLE) {
            (void)vp_land_start(&g_ap.land, now_us, &g_ap.safety, &g_ap.nav_state);
        }
        (void)vp_land_step(
            &g_ap.land,
            now_us,
            &g_ap.safety,
            &g_ap.nav_state,
            &g_ap.outer_out.alt_out,
            &g_ap.land_report
        );
        if (g_ap.land_report.setpoint_valid) {
            g_ap.mode_mgr.active_sp.desired_alt_m = g_ap.land_report.outer_sp.desired_alt_m;
            g_ap.mode_mgr.has_seeded_alt = true;
            if (g_ap.land_report.horiz_hold_active) {
                g_ap.mode_mgr.active_sp.desired_pos_ned_m[0] = g_ap.land_report.outer_sp.desired_pos_ned_m[0];
                g_ap.mode_mgr.active_sp.desired_pos_ned_m[1] = g_ap.land_report.outer_sp.desired_pos_ned_m[1];
                g_ap.mode_mgr.has_seeded_pos = true;
            }
        }
        /* Clean post-landing disarm through M1 safety API once touchdown is debounced */
        if (g_ap.land_report.landed_confirmed && g_ap.safety.landed) {
            (void)vp_safety_request_disarm(&g_ap.safety, false);
        }
    } else if (g_ap.land.state == VP_LAND_ALIGN_HOLD ||
               g_ap.land.state == VP_LAND_FAST_DESCENT ||
               g_ap.land.state == VP_LAND_FINAL_APPROACH ||
               g_ap.land.state == VP_LAND_TOUCHDOWN_CONFIRM) {
        (void)vp_land_abort(&g_ap.land, VP_LAND_ERR_ABORTED_BY_USER);
        g_ap.land_report = g_ap.land.report;
    }

    /* 8. Final fail-closed HAL PWM authorization gate (P62-SA-06: check write return status) */
    if (vp_safety_motors_allowed(&g_ap.safety) &&
        vp_hal_pwm_write_us(g_ap.motors.pwm_us) == VP_OK) {
        /* Motors authorized & written */
    } else {
        vp_hal_pwm_disarm_all();
        vp_mixer_output_disarmed(&g_ap.motors);
    }

    /* 9. Scheduled Phase 6 MAVLink v2 telemetry emitters & RX poll */
    (void)vp_ap_sil_mav_poll(VP_COMM_MAX_FRAMES_DEFAULT);
    if (!g_ap.mav_sched_init) {
        g_ap.mav_sched_init = true;
        g_ap.last_mav_hb_us = now_us;
        g_ap.last_mav_telem_us = now_us;
        g_ap.last_mav_sys_us = now_us;
    }
    if ((uint32_t)(now_us - g_ap.last_mav_hb_us) >= 1000000U) {
        g_ap.last_mav_hb_us = now_us;
        uint8_t sys_st = (g_ap.safety.arm_state == VP_ARM_EMERGENCY_STOP)
                             ? VP_MAV_STATE_EMERGENCY
                             : ((g_ap.safety.arm_state == VP_ARM_FAILSAFE_ACTIVE)
                                    ? VP_MAV_STATE_CRITICAL
                                    : ((g_ap.safety.arm_state == VP_ARM_ARMED)
                                           ? VP_MAV_STATE_ACTIVE
                                           : VP_MAV_STATE_STANDBY));
        (void)vp_comm_send_heartbeat(
            &g_ap.comm,
            (uint32_t)g_ap.mode_mgr.status.active_mode,
            g_ap.safety.arm_state == VP_ARM_ARMED,
            sys_st
        );
    }
    if ((uint32_t)(now_us - g_ap.last_mav_sys_us) >= 500000U) {
        g_ap.last_mav_sys_us = now_us;
        uint16_t v_mv = (g_ap.batt.valid && isfinite(g_ap.batt.voltage_v) && g_ap.batt.voltage_v >= 0.0f)
                            ? (uint16_t)(g_ap.batt.voltage_v * 1000.0f)
                            : 0U;
        int16_t c_ca = (g_ap.batt.valid && isfinite(g_ap.batt.current_a))
                           ? (int16_t)(g_ap.batt.current_a * 100.0f)
                           : -1;
        int8_t pct = (g_ap.batt.valid && isfinite(g_ap.batt.remaining_pct))
                         ? (int8_t)g_ap.batt.remaining_pct
                         : -1;
        (void)vp_comm_send_sys_status(&g_ap.comm, 0x3FU, g_ap.imu_proc_sample.valid ? 0x3FU : 0x0U, v_mv, c_ca, pct);
    }
    if ((uint32_t)(now_us - g_ap.last_mav_telem_us) >= 100000U) {
        g_ap.last_mav_telem_us = now_us;
        uint32_t boot_ms = now_us / 1000U;
        float deg2rad = 0.017453292519943295f;
        (void)vp_comm_send_attitude(
            &g_ap.comm,
            boot_ms,
            g_ap.attitude.roll_deg * deg2rad,
            g_ap.attitude.pitch_deg * deg2rad,
            g_ap.attitude.yaw_deg * deg2rad,
            g_ap.imu_proc_sample.gyro_rps[0],
            g_ap.imu_proc_sample.gyro_rps[1],
            g_ap.imu_proc_sample.gyro_rps[2]
        );
        /* F-09: GLOBAL_POSITION_INT validity sentinels & safe heading normalization. */
        int32_t lat_e7 = INT32_MAX;
        int32_t lon_e7 = INT32_MAX;
        if (g_ap.gnss_proc.origin_set && g_ap.nav_state.pos_valid &&
            isfinite(g_ap.nav_state.pos_ned_m[0]) && isfinite(g_ap.nav_state.pos_ned_m[1])) {
            double lat_deg = g_ap.gnss_proc.origin_lat_deg +
                             ((double)g_ap.nav_state.pos_ned_m[0] / (g_ap.gnss_proc.rn_m > 1.0 ? g_ap.gnss_proc.rn_m : 6378137.0)) * 57.29577951308232;
            double lon_deg = g_ap.gnss_proc.origin_lon_deg +
                             ((double)g_ap.nav_state.pos_ned_m[1] / (g_ap.gnss_proc.rm_cos_lat_m > 1.0 ? g_ap.gnss_proc.rm_cos_lat_m : 6378137.0)) * 57.29577951308232;
            if (isfinite(lat_deg) && isfinite(lon_deg) &&
                lat_deg >= -90.0 && lat_deg <= 90.0 &&
                lon_deg >= -180.0 && lon_deg <= 180.0) {
                lat_e7 = (int32_t)llround(lat_deg * 1e7);
                lon_e7 = (int32_t)llround(lon_deg * 1e7);
            }
        }
        int32_t alt_mm = INT32_MAX;
        int32_t rel_mm = INT32_MAX;
        if (g_ap.gnss_proc.origin_set && g_ap.nav_state.alt_valid && isfinite(g_ap.nav_state.altitude_m)) {
            double abs_alt_mm = (g_ap.gnss_proc.origin_alt_m + (double)g_ap.nav_state.altitude_m) * 1000.0;
            double rel_alt_mm = (double)g_ap.nav_state.altitude_m * 1000.0;
            if (isfinite(abs_alt_mm) && isfinite(rel_alt_mm) &&
                abs_alt_mm > (double)INT32_MIN && abs_alt_mm < (double)INT32_MAX &&
                rel_alt_mm > (double)INT32_MIN && rel_alt_mm < (double)INT32_MAX) {
                alt_mm = (int32_t)llround(abs_alt_mm);
                rel_mm = (int32_t)llround(rel_alt_mm);
            }
        }
        int16_t vx_cms = 0;
        int16_t vy_cms = 0;
        int16_t vz_cms = 0;
        if (g_ap.nav_state.vel_valid) {
            float vn = g_ap.nav_state.vel_ned_mps[0] * 100.0f;
            float ve = g_ap.nav_state.vel_ned_mps[1] * 100.0f;
            float vd = g_ap.nav_state.vel_ned_mps[2] * 100.0f;
            if (isfinite(vn)) {
                vx_cms = (vn > 32767.0f) ? INT16_MAX : ((vn < -32768.0f) ? INT16_MIN : (int16_t)vn);
            }
            if (isfinite(ve)) {
                vy_cms = (ve > 32767.0f) ? INT16_MAX : ((ve < -32768.0f) ? INT16_MIN : (int16_t)ve);
            }
            if (isfinite(vd)) {
                vz_cms = (vd > 32767.0f) ? INT16_MAX : ((vd < -32768.0f) ? INT16_MIN : (int16_t)vd);
            }
        }
        uint16_t hdg_cdeg = UINT16_MAX;
        int16_t hud_hdg_deg = 0;
        if (g_ap.attitude.valid && isfinite(g_ap.attitude.yaw_deg)) {
            float hdg_deg = fmodf(g_ap.attitude.yaw_deg, 360.0f);
            if (hdg_deg < 0.0f) {
                hdg_deg += 360.0f;
            }
            long cdeg = lroundf(hdg_deg * 100.0f);
            if (cdeg >= 36000L) {
                cdeg = 0L;
            } else if (cdeg < 0L) {
                cdeg = 0L;
            }
            hdg_cdeg = (uint16_t)cdeg;
            hud_hdg_deg = (int16_t)(cdeg / 100L);
        }
        (void)vp_comm_send_global_position_int(
            &g_ap.comm,
            boot_ms,
            lat_e7,
            lon_e7,
            alt_mm,
            rel_mm,
            vx_cms,
            vy_cms,
            vz_cms,
            hdg_cdeg
        );
        float gs = (g_ap.nav_state.vel_valid &&
                    isfinite(g_ap.nav_state.vel_ned_mps[0]) &&
                    isfinite(g_ap.nav_state.vel_ned_mps[1]))
                       ? sqrtf(g_ap.nav_state.vel_ned_mps[0] * g_ap.nav_state.vel_ned_mps[0] +
                               g_ap.nav_state.vel_ned_mps[1] * g_ap.nav_state.vel_ned_mps[1])
                       : 0.0f;
        float hud_alt = (g_ap.nav_state.alt_valid && isfinite(g_ap.nav_state.altitude_m))
                            ? g_ap.nav_state.altitude_m
                            : 0.0f;
        float hud_climb = (g_ap.nav_state.alt_valid && isfinite(g_ap.nav_state.vertical_vel_mps))
                              ? g_ap.nav_state.vertical_vel_mps
                              : 0.0f;
        float avg_norm = 0.25f * (g_ap.motors.norm[0] + g_ap.motors.norm[1] +
                                  g_ap.motors.norm[2] + g_ap.motors.norm[3]);
        uint16_t thr_pct = (isfinite(avg_norm) && avg_norm >= 0.0f)
                               ? ((avg_norm >= 1.0f) ? 100U : (uint16_t)(avg_norm * 100.0f))
                               : 0U;
        (void)vp_comm_send_vfr_hud(
            &g_ap.comm,
            gs,
            hud_alt,
            hud_climb,
            hud_hdg_deg,
            thr_pct
        );
    }

    return (int32_t)st;
}

int32_t vp_ap_sil_command_arm(void) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    vp_status_t st = vp_safety_request_arm(&g_ap.safety);
    if (st == VP_OK) {
        vp_land_reset(&g_ap.land);
        g_ap.land_report = g_ap.land.report;
        vp_mode_inputs_t mode_in = build_mode_inputs();
        (void)vp_mode_mgr_step(
            &g_ap.mode_mgr,
            vp_hal_micros(),
            &mode_in,
            &g_ap.loop,
            0.0f,
            &g_ap.motors,
            &g_ap.outer_out
        );
    }
    return (int32_t)st;
}

int32_t vp_ap_sil_command_disarm(bool force_emergency) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    g_ap.has_custom_sp = false;
    return (int32_t)vp_safety_request_disarm(&g_ap.safety, force_emergency);
}

int32_t vp_ap_sil_command_mode(uint8_t vp_fm_id) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    g_ap.has_custom_sp = false;
    vp_mode_inputs_t mode_in = build_mode_inputs();
    return (int32_t)vp_mode_mgr_request(
        &g_ap.mode_mgr,
        vp_hal_micros(),
        (vp_fm_id_t)vp_fm_id,
        &mode_in
    );
}

int32_t vp_ap_sil_set_home_current(void) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    vp_status_t st;
    if (g_ap.gnss_sample.base.valid) {
        st = vp_rtl_set_home(&g_ap.rtl, &g_ap.gnss_proc, &g_ap.gnss_sample.base, &g_ap.mission_status);
    } else {
        st = vp_rtl_capture_home_from_gnss(&g_ap.rtl, &g_ap.gnss_proc, &g_ap.mission_status);
    }
    g_ap.rtl_report = g_ap.rtl.report;
    return (int32_t)st;
}

int32_t vp_ap_sil_command_rtl(void) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    g_ap.has_custom_sp = false;
    vp_mode_inputs_t mode_in = build_mode_inputs();
    vp_status_t st = vp_rtl_start(
        &g_ap.rtl,
        vp_hal_micros(),
        &g_ap.nav_state,
        &g_ap.mode_mgr,
        &mode_in
    );
    g_ap.rtl_report = g_ap.rtl.report;
    return (int32_t)st;
}

int32_t vp_ap_sil_command_land(void) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    g_ap.has_custom_sp = false;
    uint32_t now_us = vp_hal_micros();
    vp_mode_inputs_t mode_in = build_mode_inputs();
    vp_status_t st = vp_mode_mgr_request(&g_ap.mode_mgr, now_us, VP_FM_LAND, &mode_in);
    if (st == VP_OK) {
        st = vp_land_start(&g_ap.land, now_us, &g_ap.safety, &g_ap.nav_state);
        g_ap.land_report = g_ap.land.report;
    }
    return (int32_t)st;
}

int32_t vp_ap_sil_set_setpoint_ned(
    float north_m,
    float east_m,
    float alt_m,
    float yaw_deg
) {
    if (!g_ap.initialized || !isfinite(north_m) || !isfinite(east_m) ||
        !isfinite(alt_m) || !isfinite(yaw_deg)) {
        return (int32_t)VP_ERR_INVALID_ARG;
    }
    g_ap.custom_north_m = north_m;
    g_ap.custom_east_m = east_m;
    g_ap.custom_alt_m = alt_m;
    g_ap.custom_yaw_deg = yaw_deg;
    g_ap.custom_yaw_hold = false;
    g_ap.has_custom_sp = true;
    return (int32_t)VP_OK;
}

void vp_ap_sil_command_emergency_stop(void) {
    if (!g_ap.initialized) {
        return;
    }
    g_ap.has_custom_sp = false;
    vp_safety_trigger_emergency_stop(&g_ap.safety, VP_FS_MISSION_ABORT);
    vp_hal_pwm_disarm_all();
    vp_mixer_output_disarmed(&g_ap.motors);
}

int32_t vp_ap_sil_clear_emergency_stop(void) {
    if (!g_ap.initialized) {
        return (int32_t)VP_ERR_STATE;
    }
    return (int32_t)vp_safety_clear_emergency_stop(&g_ap.safety);
}

void vp_ap_sil_get_status(vp_ap_sil_status_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    out->now_us = vp_hal_micros();
    out->arm_state = (uint8_t)g_ap.safety.arm_state;
    out->active_mode = (uint8_t)g_ap.mode_mgr.status.active_mode;
    out->setpoint_owner = (uint8_t)g_ap.mode_mgr.status.setpoint_owner;
    out->motors_allowed = vp_safety_motors_allowed(&g_ap.safety) ? 1U : 0U;
    out->saturated = g_ap.motors.saturated ? 1U : 0U;
    out->rtl_state = (uint8_t)g_ap.rtl_report.state;
    out->land_state = (uint8_t)g_ap.land_report.state;
    out->nav_state = (uint8_t)g_ap.nav_state.health.state;
    out->nav_healthy = g_ap.nav_state.health.healthy ? 1U : 0U;
    out->att_valid = g_ap.attitude.valid ? 1U : 0U;
    out->landed_confirmed = g_ap.land_report.landed_confirmed ? 1U : 0U;
    out->failsafe_flags = g_ap.safety.failsafe_flags;
    out->latched_failsafes = g_ap.safety.latched_failsafes;

    uint16_t hal_pwm[VP_MOTOR_COUNT];
    vp_hal_sim_get_motors_us(hal_pwm);
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        out->pwm_us[i] = hal_pwm[i];
        out->motor_norm[i] = g_ap.motors.norm[i];
    }

    out->att_roll_deg = g_ap.attitude.roll_deg;
    out->att_pitch_deg = g_ap.attitude.pitch_deg;
    out->att_yaw_deg = g_ap.attitude.yaw_deg;
    out->est_pos_ned_m[0] = g_ap.nav_state.pos_ned_m[0];
    out->est_pos_ned_m[1] = g_ap.nav_state.pos_ned_m[1];
    out->est_pos_ned_m[2] = g_ap.nav_state.pos_ned_m[2];
    out->est_vel_ned_mps[0] = g_ap.nav_state.vel_ned_mps[0];
    out->est_vel_ned_mps[1] = g_ap.nav_state.vel_ned_mps[1];
    out->est_vel_ned_mps[2] = g_ap.nav_state.vel_ned_mps[2];
    out->est_alt_m = g_ap.nav_state.altitude_m;
    out->est_vvel_mps = g_ap.nav_state.vertical_vel_mps;
}

static void ap_sil_gcs_hb_cb(void *ctx, uint32_t now_us) {
    (void)ctx;
    if (!g_ap.initialized) {
        return;
    }
    /* F-03: Liveness notification only — never grants arming or command authority. */
    vp_safety_notify_gcs_heartbeat(&g_ap.safety, now_us);
}

static uint8_t ap_sil_mav_cmd_cb(void *ctx, uint16_t command, const float params[7]) {
    (void)ctx;
    if (!g_ap.initialized || params == NULL) {
        return VP_MAV_RESULT_FAILED;
    }
    /* F-08: Reject NaN/Inf on all used parameters; exact float values for arm/disarm/mode. */
    if (command == VP_MAV_CMD_COMPONENT_ARM_DISARM) {
        if (!isfinite(params[0]) || !isfinite(params[1])) {
            return VP_MAV_RESULT_DENIED;
        }
        if (params[0] == 1.0f) {
            int32_t rc = vp_ap_sil_command_arm();
            return (rc == (int32_t)VP_OK) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_DENIED;
        }
        if (params[0] == 0.0f) {
            if (params[1] != 0.0f && params[1] != 21196.0f) {
                return VP_MAV_RESULT_DENIED;
            }
            int32_t rc = vp_ap_sil_command_disarm(params[1] == 21196.0f);
            return (rc == (int32_t)VP_OK) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_DENIED;
        }
        return VP_MAV_RESULT_DENIED;
    }
    if (command == VP_MAV_CMD_NAV_RETURN_TO_LAUNCH) {
        int32_t rc = vp_ap_sil_command_rtl();
        return (rc == (int32_t)VP_OK) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_DENIED;
    }
    if (command == VP_MAV_CMD_NAV_LAND) {
        int32_t rc = vp_ap_sil_command_land();
        return (rc == (int32_t)VP_OK) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_DENIED;
    }
    if (command == VP_MAV_CMD_DO_SET_MODE) {
        if (!isfinite(params[1])) {
            return VP_MAV_RESULT_DENIED;
        }
        uint8_t mode_id = 0U;
        if (params[1] == (float)VP_FM_MANUAL) {
            mode_id = (uint8_t)VP_FM_MANUAL;
        } else if (params[1] == (float)VP_FM_ALTITUDE_HOLD) {
            mode_id = (uint8_t)VP_FM_ALTITUDE_HOLD;
        } else if (params[1] == (float)VP_FM_POSITION_HOLD) {
            mode_id = (uint8_t)VP_FM_POSITION_HOLD;
        } else if (params[1] == (float)VP_FM_AUTONOMOUS) {
            mode_id = (uint8_t)VP_FM_AUTONOMOUS;
        } else if (params[1] == (float)VP_FM_RETURN_TO_HOME) {
            mode_id = (uint8_t)VP_FM_RETURN_TO_HOME;
        } else if (params[1] == (float)VP_FM_LAND) {
            mode_id = (uint8_t)VP_FM_LAND;
        } else {
            /* Explicitly reject DISARMED, DEGRADED, EMERGENCY_STOP, negative, fractional, and unknown values. */
            return VP_MAV_RESULT_DENIED;
        }
        int32_t rc = vp_ap_sil_command_mode(mode_id);
        return (rc == (int32_t)VP_OK) ? VP_MAV_RESULT_ACCEPTED : VP_MAV_RESULT_DENIED;
    }
    return VP_MAV_RESULT_UNSUPPORTED;
}

uint32_t vp_ap_sil_mav_write_rx(const uint8_t *data, uint32_t len) {
    if (!g_ap.initialized || data == NULL || len == 0U) {
        return 0U;
    }
    return (uint32_t)vp_comm_write_rx(&g_ap.comm, data, (size_t)len);
}

uint32_t vp_ap_sil_mav_read_tx(uint8_t *out, uint32_t max_len) {
    if (!g_ap.initialized || out == NULL || max_len == 0U) {
        return 0U;
    }
    return (uint32_t)vp_comm_read_tx(&g_ap.comm, out, (size_t)max_len);
}

uint32_t vp_ap_sil_mav_poll(uint32_t max_frames) {
    if (!g_ap.initialized) {
        return 0U;
    }
    /* P62-MS-02: Block mission upload/modification during E-STOP, FAILSAFE_ACTIVE, RTL, or LAND. */
    bool upload_blocked = (g_ap.safety.arm_state == VP_ARM_EMERGENCY_STOP) ||
                          (g_ap.safety.arm_state == VP_ARM_FAILSAFE_ACTIVE) ||
                          (g_ap.mode_mgr.status.active_mode == VP_FM_RETURN_TO_HOME) ||
                          (g_ap.mode_mgr.status.active_mode == VP_FM_LAND);
    return vp_comm_poll(
        &g_ap.comm,
        vp_hal_micros(),
        max_frames,
        upload_blocked,
        &g_ap.mission_mgr,
        &g_ap.gnss_proc,
        &g_ap.mission_status,
        ap_sil_mav_cmd_cb,
        NULL,
        ap_sil_gcs_hb_cb,
        NULL
    );
}

void vp_ap_sil_mav_get_stats(vp_ap_sil_mav_stats_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (!g_ap.initialized) {
        return;
    }
    vp_comm_stats_t st;
    vp_comm_get_stats(&g_ap.comm, &st);
    out->link_state = (uint8_t)st.link_state;
    out->gcs_heartbeat_seen = st.gcs_heartbeat_seen ? 1U : 0U;
    out->mission_proto_state = (uint8_t)st.mission.state;
    out->last_mission_ack = st.mission.last_ack_result;
    out->has_committed_mission = st.mission.has_committed ? 1U : 0U;
    out->committed_mission_id = st.mission.committed_mission_id;
    out->committed_waypoint_count = st.mission.committed_count;
    out->last_gcs_hb_us = st.last_gcs_hb_us;
    out->rx_ring_used = st.rx_ring_used;
    out->rx_ring_overflow = st.rx_ring_overflow;
    out->tx_ring_used = st.tx_ring_used;
    out->tx_ring_overflow = st.tx_ring_overflow;
    out->rx_ok = st.mav.rx_ok;
    out->rx_crc_err = st.mav.rx_crc_err;
    out->rx_unknown_id = st.mav.rx_unknown_id;
    out->rx_signed_dropped = st.mav.rx_signed_dropped;
    out->rx_seq_gaps = st.mav.rx_seq_gaps;
    out->tx_ok = st.mav.tx_ok;
    out->transfers_ok = st.mission.transfers_ok;
    out->transfers_failed = st.mission.transfers_failed;
    out->transfers_aborted = st.mission.transfers_aborted;
    out->transfers_timed_out = st.mission.transfers_timed_out;
}
