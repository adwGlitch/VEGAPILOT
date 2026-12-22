#include "vp_rtl.h"
#include "vp_arming.h"
#include "vp_mixer.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_RTL_HALF_U32_RANGE 0x80000000U

static bool valid_rtl_cfg(const vp_rtl_config_t *cfg) {
    if (cfg == NULL || cfg->max_step_dt_ms == 0U || cfg->rtl_timeout_ms == 0U ||
        cfg->max_gnss_discont_ms > (VP_RTL_HALF_U32_RANGE / 1000U)) {
        return false;
    }
    if (!isfinite(cfg->min_rtl_alt_m) || !isfinite(cfg->max_rtl_alt_m) ||
        !isfinite(cfg->climb_speed_mps) || !isfinite(cfg->cruise_speed_mps) ||
        !isfinite(cfg->acceptance_radius_m) || !isfinite(cfg->vert_accept_tol_m) ||
        !isfinite(cfg->max_handoff_speed_mps) || !isfinite(cfg->max_home_radius_m) ||
        !isfinite(cfg->max_carrot_lag_s)) {
        return false;
    }
    if (cfg->min_rtl_alt_m <= 0.0f || cfg->max_rtl_alt_m < cfg->min_rtl_alt_m ||
        cfg->climb_speed_mps <= 0.0f || cfg->cruise_speed_mps <= 0.0f ||
        cfg->acceptance_radius_m <= 0.0f || cfg->vert_accept_tol_m <= 0.0f ||
        cfg->max_handoff_speed_mps <= 0.0f || cfg->max_home_radius_m <= 0.0f ||
        cfg->max_carrot_lag_s <= 0.0f) {
        return false;
    }
    return true;
}

static bool valid_geodetic_coords(double lat_deg, double lon_deg, double alt_msl_m) {
    return isfinite(lat_deg) && isfinite(lon_deg) && isfinite(alt_msl_m) &&
           lat_deg >= -89.5 && lat_deg <= 89.5 &&
           lon_deg >= -180.0 && lon_deg <= 180.0;
}

static bool nav_ready_for_rtl(uint32_t now_us, const vp_nav_state_t *nav) {
    if (nav == NULL) {
        return false;
    }
    return nav->imu_fresh && nav->attitude_healthy &&
           nav->pos_valid && nav->vel_valid && nav->alt_valid && nav->gnss_fresh &&
           (nav->health.state != VP_NAV_STATE_FAULT) &&
           isfinite(nav->pos_ned_m[0]) && isfinite(nav->pos_ned_m[1]) &&
           isfinite(nav->vel_ned_mps[0]) && isfinite(nav->vel_ned_mps[1]) &&
           isfinite(nav->altitude_m) &&
           vp_safety_timestamp_fresh(now_us, nav->timestamp_us, VP_ATTITUDE_TIMEOUT_MS);
}

static float compute_target_alt_m(const vp_rtl_config_t *cfg, float current_alt_m) {
    float safe_alt = fmaxf(current_alt_m, cfg->min_rtl_alt_m);
    if (safe_alt > cfg->max_rtl_alt_m) {
        safe_alt = cfg->max_rtl_alt_m;
    }
    return safe_alt;
}

static void update_home_metrics(vp_rtl_mgr_t *mgr, const vp_nav_state_t *nav) {
    if (!mgr->home.valid || nav == NULL || !nav->pos_valid ||
        !isfinite(nav->pos_ned_m[0]) || !isfinite(nav->pos_ned_m[1])) {
        mgr->report.dist_to_home_horiz_m = 0.0f;
        mgr->report.bearing_to_home_rad = 0.0f;
        return;
    }
    float dn = mgr->home.ned_m[0] - nav->pos_ned_m[0];
    float de = mgr->home.ned_m[1] - nav->pos_ned_m[1];
    float dist_h = sqrtf((dn * dn) + (de * de));
    mgr->report.dist_to_home_horiz_m = dist_h;
    mgr->report.bearing_to_home_rad = (dist_h > 1e-4f) ? atan2f(de, dn) : 0.0f;
}

static void begin_rtl_sequence(vp_rtl_mgr_t *mgr, uint32_t now_us, const vp_nav_state_t *nav) {
    mgr->climb_hold_ned_m[0] = nav->pos_ned_m[0];
    mgr->climb_hold_ned_m[1] = nav->pos_ned_m[1];
    mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
    mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
    mgr->ref_alt_m = nav->altitude_m;
    mgr->has_ref = true;
    mgr->last_step_us = now_us;
    mgr->has_last_step = true;
    mgr->sub_ms_us = 0U;
    mgr->gnss_discont_active = false;
    mgr->gnss_discont_start_us = 0U;

    mgr->report.state = VP_RTL_CLIMB_TO_SAFE_ALT;
    mgr->report.last_error = VP_RTL_ERR_NONE;
    mgr->report.target_alt_m = compute_target_alt_m(&mgr->config, nav->altitude_m);
    mgr->report.elapsed_ms = 0U;
    mgr->report.hover_elapsed_ms = 0U;
    mgr->report.home_valid = mgr->home.valid;
    mgr->report.setpoint_valid = true;
    mgr->report.handoff_to_land = false;
    mgr->report.aborted = false;
    update_home_metrics(mgr, nav);
}

static vp_status_t commit_validated_home(
    vp_rtl_mgr_t *mgr,
    const vp_gnss_proc_t *gnss_proc,
    double lat_deg,
    double lon_deg,
    double alt_msl_m,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (!valid_geodetic_coords(lat_deg, lon_deg, alt_msl_m)) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_INVALID_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_INVALID_ARG;
    }

    float ned_m[3] = { 0.0f, 0.0f, 0.0f };
    if (vp_gnss_geodetic_to_ned(gnss_proc, lat_deg, lon_deg, alt_msl_m, ned_m) != VP_OK) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_INVALID_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_INVALID_ARG;
    }

    float offset_h = sqrtf((ned_m[0] * ned_m[0]) + (ned_m[1] * ned_m[1]));
    if (!isfinite(offset_h) || !isfinite(ned_m[2]) || offset_h > mgr->config.max_home_radius_m) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_INVALID_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_INVALID_ARG;
    }

    mgr->home.lat_deg = lat_deg;
    mgr->home.lon_deg = lon_deg;
    mgr->home.alt_msl_m = alt_msl_m;
    mgr->home.ned_m[0] = ned_m[0];
    mgr->home.ned_m[1] = ned_m[1];
    mgr->home.ned_m[2] = ned_m[2];
    mgr->home.rel_alt_m = -ned_m[2];
    mgr->home.valid = true;

    mgr->report.home_valid = true;
    mgr->report.last_error = VP_RTL_ERR_NONE;

    if (out_mode_mission != NULL) {
        out_mode_mission->home_valid = true;
        out_mode_mission->rtl_capable = true;
    }
    return VP_OK;
}

vp_rtl_config_t vp_rtl_default_config(void) {
    vp_rtl_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.min_rtl_alt_m = 15.0f;
    cfg.max_rtl_alt_m = 50.0f;
    cfg.climb_speed_mps = 1.5f;
    cfg.cruise_speed_mps = 4.0f;
    cfg.acceptance_radius_m = 1.5f;
    cfg.vert_accept_tol_m = 0.75f;
    cfg.max_handoff_speed_mps = 0.6f;
    cfg.max_home_radius_m = 1000.0f;
    cfg.max_carrot_lag_s = 2.0f;
    cfg.hover_settle_ms = 1500U;
    cfg.rtl_timeout_ms = 180000U;
    cfg.max_step_dt_ms = 200U;
    cfg.max_gnss_discont_ms = 1500U; /* [UNVALIDATED] matches gnss_dead_reckon_timeout_ms */
    return cfg;
}

vp_status_t vp_rtl_init(vp_rtl_mgr_t *mgr, const vp_rtl_config_t *cfg) {
    if (mgr == NULL || !valid_rtl_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(mgr, 0, sizeof(*mgr));
    mgr->config = *cfg;
    mgr->report.state = VP_RTL_IDLE;
    mgr->report.last_error = VP_RTL_ERR_NONE;
    mgr->initialized = true;
    return VP_OK;
}

void vp_rtl_reset(vp_rtl_mgr_t *mgr, vp_mode_mission_status_t *out_mode_mission) {
    if (mgr == NULL || !mgr->initialized) {
        return;
    }
    vp_rtl_home_t saved_home = mgr->home;
    mgr->has_ref = false;
    mgr->has_last_step = false;
    mgr->last_step_us = 0U;
    mgr->sub_ms_us = 0U;
    mgr->gnss_discont_active = false;
    mgr->gnss_discont_start_us = 0U;
    memset(mgr->climb_hold_ned_m, 0, sizeof(mgr->climb_hold_ned_m));
    memset(mgr->ref_pos_ned_m, 0, sizeof(mgr->ref_pos_ned_m));
    mgr->ref_alt_m = 0.0f;
    memset(&mgr->report, 0, sizeof(mgr->report));
    mgr->home = saved_home;
    mgr->report.state = VP_RTL_IDLE;
    mgr->report.last_error = VP_RTL_ERR_NONE;
    mgr->report.home_valid = mgr->home.valid;
    if (out_mode_mission != NULL) {
        out_mode_mission->home_valid = mgr->home.valid;
        out_mode_mission->rtl_capable = mgr->home.valid;
    }
}

vp_status_t vp_rtl_capture_home_from_gnss(
    vp_rtl_mgr_t *mgr,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (gnss_proc == NULL || !gnss_proc->initialized || !gnss_proc->origin_set) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_NO_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_STATE;
    }
    return commit_validated_home(
        mgr,
        gnss_proc,
        gnss_proc->origin_lat_deg,
        gnss_proc->origin_lon_deg,
        gnss_proc->origin_alt_m,
        out_mode_mission
    );
}

vp_status_t vp_rtl_set_home(
    vp_rtl_mgr_t *mgr,
    const vp_gnss_proc_t *gnss_proc,
    const vp_gnss_sample_t *sample,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (gnss_proc == NULL || !gnss_proc->initialized || !gnss_proc->origin_set) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_NO_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_STATE;
    }
    if (sample == NULL || !sample->valid ||
        sample->fix_type < 3U ||
        sample->satellites < VP_GNSS_MIN_SATS ||
        !isfinite(sample->hdop) || sample->hdop <= 0.0f || sample->hdop > VP_GNSS_MAX_HDOP) {
        mgr->home.valid = false;
        mgr->report.home_valid = false;
        mgr->report.last_error = VP_RTL_ERR_INVALID_HOME;
        if (out_mode_mission != NULL) {
            out_mode_mission->home_valid = false;
            out_mode_mission->rtl_capable = false;
        }
        return VP_ERR_INVALID_ARG;
    }
    return commit_validated_home(
        mgr,
        gnss_proc,
        sample->lat_deg,
        sample->lon_deg,
        (double)sample->alt_m,
        out_mode_mission
    );
}

vp_status_t vp_rtl_start(
    vp_rtl_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
) {
    if (mgr == NULL || !mgr->initialized || mode_mgr == NULL || mode_in == NULL) {
        return (mgr == NULL || mode_mgr == NULL || mode_in == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (mode_in->safety == NULL ||
        !vp_safety_rtl_authorized_at(mode_in->safety, now_us)) {
        mgr->report.last_error = VP_RTL_ERR_SAFETY_LOCK;
        return VP_ERR_SAFETY_LOCK;
    }
    if (!mgr->home.valid) {
        mgr->report.last_error = VP_RTL_ERR_NO_HOME;
        return VP_ERR_STATE;
    }
    if (!nav_ready_for_rtl(now_us, nav)) {
        mgr->report.last_error = VP_RTL_ERR_NAV_FAULT;
        return VP_ERR_STATE;
    }

    vp_status_t mst = vp_mode_mgr_request(mode_mgr, now_us, VP_FM_RETURN_TO_HOME, mode_in);
    if (mst != VP_OK) {
        mgr->report.last_error = (mst == VP_ERR_SAFETY_LOCK) ? VP_RTL_ERR_SAFETY_LOCK : VP_RTL_ERR_STATE;
        return mst;
    }

    begin_rtl_sequence(mgr, now_us, nav);
    return VP_OK;
}

void vp_rtl_abort(
    vp_rtl_mgr_t *mgr,
    vp_rtl_err_t reason,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (mgr == NULL || !mgr->initialized) {
        return;
    }
    mgr->has_ref = false;
    mgr->has_last_step = false;
    mgr->gnss_discont_active = false;
    mgr->gnss_discont_start_us = 0U;
    mgr->report.state = VP_RTL_ABORTED;
    mgr->report.last_error = (reason != VP_RTL_ERR_NONE) ? reason : VP_RTL_ERR_STATE;
    mgr->report.setpoint_valid = false;
    mgr->report.handoff_to_land = false;
    mgr->report.aborted = true;
    if (out_mode_mission != NULL) {
        out_mode_mission->rtl_capable = false;
    }
}

static void step_climb_phase(vp_rtl_mgr_t *mgr, float dt_s, const vp_nav_state_t *nav, vp_mode_mgr_t *mode_mgr) {
    if (dt_s > 0.0f) {
        float alt_step = mgr->config.climb_speed_mps * dt_s;
        if (mgr->ref_alt_m < mgr->report.target_alt_m) {
            mgr->ref_alt_m = fminf(mgr->report.target_alt_m, mgr->ref_alt_m + alt_step);
        } else if (mgr->ref_alt_m > mgr->report.target_alt_m) {
            mgr->ref_alt_m = fmaxf(mgr->report.target_alt_m, mgr->ref_alt_m - alt_step);
        }
    }

    mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->climb_hold_ned_m[0];
    mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->climb_hold_ned_m[1];
    mode_mgr->active_sp.desired_alt_m = mgr->ref_alt_m;
    mgr->report.setpoint_valid = true;

    if (fabsf(mgr->report.target_alt_m - nav->altitude_m) <= mgr->config.vert_accept_tol_m) {
        mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
        mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
        mgr->ref_alt_m = mgr->report.target_alt_m;
        mgr->report.state = VP_RTL_CRUISE_HOME;
    }
}

static void step_cruise_phase(vp_rtl_mgr_t *mgr, float dt_s, const vp_nav_state_t *nav, vp_mode_mgr_t *mode_mgr) {
    float dx_ref = mgr->home.ned_m[0] - mgr->ref_pos_ned_m[0];
    float dy_ref = mgr->home.ned_m[1] - mgr->ref_pos_ned_m[1];
    float d_ref = sqrtf((dx_ref * dx_ref) + (dy_ref * dy_ref));
    float lag_x = mgr->ref_pos_ned_m[0] - nav->pos_ned_m[0];
    float lag_y = mgr->ref_pos_ned_m[1] - nav->pos_ned_m[1];
    float lag = sqrtf((lag_x * lag_x) + (lag_y * lag_y));
    float max_lag = mgr->config.cruise_speed_mps * mgr->config.max_carrot_lag_s;

    if (d_ref > 1e-4f && dt_s > 0.0f && lag <= max_lag) {
        float carrot_step = mgr->config.cruise_speed_mps * dt_s;
        if (carrot_step >= d_ref) {
            mgr->ref_pos_ned_m[0] = mgr->home.ned_m[0];
            mgr->ref_pos_ned_m[1] = mgr->home.ned_m[1];
        } else {
            float scale = carrot_step / d_ref;
            mgr->ref_pos_ned_m[0] += dx_ref * scale;
            mgr->ref_pos_ned_m[1] += dy_ref * scale;
        }
    }

    mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->ref_pos_ned_m[0];
    mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->ref_pos_ned_m[1];
    mode_mgr->active_sp.desired_alt_m = mgr->report.target_alt_m;
    mgr->report.setpoint_valid = true;

    float dist_v = fabsf(mgr->report.target_alt_m - nav->altitude_m);
    if (mgr->report.dist_to_home_horiz_m <= mgr->config.acceptance_radius_m &&
        dist_v <= mgr->config.vert_accept_tol_m) {
        mgr->report.state = VP_RTL_FINAL_HOVER;
        mgr->report.hover_elapsed_ms = 0U;
    }
}

static void step_final_hover_phase(
    vp_rtl_mgr_t *mgr,
    uint32_t now_us,
    uint32_t dt_ms,
    const vp_nav_state_t *nav,
    const vp_mode_inputs_t *mode_in,
    vp_mode_mgr_t *mode_mgr,
    vp_mode_mission_status_t *mode_mission
) {
    mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->home.ned_m[0];
    mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->home.ned_m[1];
    mode_mgr->active_sp.desired_alt_m = mgr->report.target_alt_m;
    mgr->report.setpoint_valid = true;

    float speed_h = sqrtf((nav->vel_ned_mps[0] * nav->vel_ned_mps[0]) +
                          (nav->vel_ned_mps[1] * nav->vel_ned_mps[1]));
    float dist_v = fabsf(mgr->report.target_alt_m - nav->altitude_m);
    bool settled = (mgr->report.dist_to_home_horiz_m <= mgr->config.acceptance_radius_m) &&
                   (dist_v <= mgr->config.vert_accept_tol_m) &&
                   (speed_h <= mgr->config.max_handoff_speed_mps);

    if (!settled) {
        mgr->report.hover_elapsed_ms = 0U;
        return;
    }

    mgr->report.hover_elapsed_ms += dt_ms;
    if (mgr->report.hover_elapsed_ms < mgr->config.hover_settle_ms) {
        return;
    }

    bool can_land = (mode_mission != NULL) ? mode_mission->land_capable
                                           : (mode_in->mission != NULL && mode_in->mission->land_capable);
    if (!can_land) {
        mgr->report.last_error = VP_RTL_ERR_LAND_UNAVAIL;
        return;
    }

    if (vp_mode_mgr_request(mode_mgr, now_us, VP_FM_LAND, mode_in) == VP_OK) {
        mgr->report.state = VP_RTL_HANDOFF_TO_LAND;
        mgr->report.handoff_to_land = true;
        mgr->report.setpoint_valid = false;
        mgr->report.last_error = VP_RTL_ERR_NONE;
    } else {
        mgr->report.last_error = VP_RTL_ERR_LAND_UNAVAIL;
    }
}

vp_status_t vp_rtl_step_with_safety(
    vp_rtl_mgr_t *mgr,
    uint32_t now_us,
    const vp_gnss_proc_out_t *gnss_proc_out,
    const vp_mode_inputs_t *mode_in,
    vp_safety_ctx_t *safety_mut,
    vp_mode_mgr_t *mode_mgr,
    vp_mode_mission_status_t *mode_mission,
    vp_flight_loop_t *loop,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out,
    vp_rtl_report_t *out_report
) {
    if (motors_out != NULL) {
        vp_mixer_output_disarmed(motors_out);
    }
    if (outer_out != NULL) {
        memset(outer_out, 0, sizeof(*outer_out));
        vp_thrust_cmd_disarmed(&outer_out->thrust);
    }
    if (mgr == NULL || !mgr->initialized || mode_in == NULL || mode_mgr == NULL || loop == NULL) {
        return (mgr == NULL || mode_in == NULL || mode_mgr == NULL || loop == NULL)
                   ? VP_ERR_INVALID_ARG
                   : VP_ERR_STATE;
    }

    const vp_nav_state_t *nav = mode_in->nav;
    bool safety_fault = (mode_in->safety == NULL) ||
                        !vp_safety_rtl_authorized_at(mode_in->safety, now_us) ||
                        mode_in->watchdog_tripped ||
                        (mode_in->imu == NULL) || !mode_in->imu->valid ||
                        (mode_in->ahrs == NULL) || !vp_ahrs_is_healthy(mode_in->ahrs, now_us);

    bool active_exec = (mgr->report.state == VP_RTL_CLIMB_TO_SAFE_ALT ||
                        mgr->report.state == VP_RTL_CRUISE_HOME ||
                        mgr->report.state == VP_RTL_FINAL_HOVER);

    /* If mode_mgr entered VP_FM_RETURN_TO_HOME externally, synchronize RTL state safely */
    if (mgr->report.state == VP_RTL_IDLE && mode_mgr->status.active_mode == VP_FM_RETURN_TO_HOME) {
        if (safety_fault) {
            vp_rtl_abort(mgr, VP_RTL_ERR_SAFETY_LOCK, mode_mission);
        } else if (!mgr->home.valid) {
            vp_rtl_abort(mgr, VP_RTL_ERR_NO_HOME, mode_mission);
        } else if (!nav_ready_for_rtl(now_us, nav)) {
            vp_rtl_abort(mgr, VP_RTL_ERR_GNSS_LOSS, mode_mission);
        } else {
            begin_rtl_sequence(mgr, now_us, nav);
            active_exec = true;
        }
    }

    if (active_exec && safety_fault) {
        vp_rtl_abort(mgr, VP_RTL_ERR_SAFETY_LOCK, mode_mission);
    } else if (active_exec) {
        if (!nav_ready_for_rtl(now_us, nav)) {
            /* GNSS/nav loss during active RTL: abort RTL; mode_mgr transitions to LAND or DEGRADED */
            vp_rtl_abort(mgr, VP_RTL_ERR_GNSS_LOSS, mode_mission);
        } else if (gnss_proc_out != NULL && gnss_proc_out->discontinuity_detected) {
            /* SH2: Always advance elapsed_ms during GNSS discontinuity & bound waiting interval */
            uint32_t dt_us = mgr->has_last_step ? (now_us - mgr->last_step_us) : 0U;
            if (!mgr->has_last_step || dt_us >= VP_RTL_HALF_U32_RANGE) {
                dt_us = 0U;
            } else {
                uint32_t max_dt_us = mgr->config.max_step_dt_ms * 1000U;
                if (dt_us > max_dt_us) {
                    dt_us = max_dt_us;
                }
            }
            mgr->last_step_us = now_us;
            mgr->has_last_step = true;
            mgr->sub_ms_us += dt_us;
            mgr->report.elapsed_ms += (mgr->sub_ms_us / 1000U);
            mgr->sub_ms_us %= 1000U;

            if (!mgr->gnss_discont_active) {
                mgr->gnss_discont_active = true;
                mgr->gnss_discont_start_us = now_us;
            }
            uint32_t disc_us = now_us - mgr->gnss_discont_start_us;
            uint32_t max_disc_ms = (mgr->config.max_gnss_discont_ms > 0U)
                                       ? mgr->config.max_gnss_discont_ms
                                       : 1500U;
            if ((disc_us < VP_RTL_HALF_U32_RANGE && disc_us >= (max_disc_ms * 1000U)) ||
                mgr->report.elapsed_ms >= mgr->config.rtl_timeout_ms) {
                mgr->gnss_discont_active = false;
                mgr->gnss_discont_start_us = 0U;
                vp_rtl_abort(mgr, VP_RTL_ERR_GNSS_LOSS, mode_mission);
                /* AUD-02: Transition cleanly to LAND instead of disabling outputs mid-air */
                bool can_land = (mode_mission != NULL) ? mode_mission->land_capable
                                                       : (mode_in->mission != NULL && mode_in->mission->land_capable);
                if (can_land && nav->alt_valid) {
                    /* P62-NC-04: Check LAND transition return value explicitly. */
                    if (vp_mode_mgr_request(mode_mgr, now_us, VP_FM_LAND, mode_in) != VP_OK) {
                        mgr->report.last_error = VP_RTL_ERR_LAND_UNAVAIL;
                    }
                }
            } else {
                update_home_metrics(mgr, nav);
            }
        } else if (mode_mgr->status.active_mode == VP_FM_RETURN_TO_HOME) {
            mgr->gnss_discont_active = false;
            mgr->gnss_discont_start_us = 0U;
            uint32_t dt_us = mgr->has_last_step ? (now_us - mgr->last_step_us) : 0U;
            if (!mgr->has_last_step || dt_us >= VP_RTL_HALF_U32_RANGE) {
                dt_us = 0U;
            } else {
                uint32_t max_dt_us = mgr->config.max_step_dt_ms * 1000U;
                if (dt_us > max_dt_us) {
                    dt_us = max_dt_us;
                }
            }
            mgr->last_step_us = now_us;
            mgr->has_last_step = true;

            mgr->sub_ms_us += dt_us;
            uint32_t dt_ms = mgr->sub_ms_us / 1000U;
            mgr->sub_ms_us %= 1000U;
            mgr->report.elapsed_ms += dt_ms;
            float dt_s = (float)dt_us * 1e-6f;

            update_home_metrics(mgr, nav);

            if (mgr->report.elapsed_ms >= mgr->config.rtl_timeout_ms) {
                vp_rtl_abort(mgr, VP_RTL_ERR_TIMEOUT, mode_mission);
                bool can_land = (mode_mission != NULL) ? mode_mission->land_capable
                                                       : (mode_in->mission != NULL && mode_in->mission->land_capable);
                if (can_land && nav->alt_valid) {
                    /* P62-NC-04: Check LAND transition return value explicitly. */
                    if (vp_mode_mgr_request(mode_mgr, now_us, VP_FM_LAND, mode_in) != VP_OK) {
                        mgr->report.last_error = VP_RTL_ERR_LAND_UNAVAIL;
                    }
                }
            } else if (mgr->report.state == VP_RTL_CLIMB_TO_SAFE_ALT) {
                step_climb_phase(mgr, dt_s, nav, mode_mgr);
            } else if (mgr->report.state == VP_RTL_CRUISE_HOME) {
                step_cruise_phase(mgr, dt_s, nav, mode_mgr);
            } else if (mgr->report.state == VP_RTL_FINAL_HOVER) {
                step_final_hover_phase(mgr, now_us, dt_ms, nav, mode_in, mode_mgr, mode_mission);
            }
        }
    }

    mgr->report.outer_sp = mode_mgr->active_sp;
    if (out_report != NULL) {
        *out_report = mgr->report;
    }

    /* P62-NC-03: Transition recovery auth RTL -> LAND BEFORE vp_mode_mgr_step()
     * so producers_locked builds never suffer a 1-tick DEGRADED / motor-cut glitch. */
    if (safety_mut != NULL &&
        safety_mut->arm_state == VP_ARM_FAILSAFE_ACTIVE &&
        safety_mut->recovery_auth == VP_REC_AUTH_RTL &&
        (mgr->report.handoff_to_land || mgr->report.state == VP_RTL_ABORTED) &&
        mode_mgr->status.active_mode == VP_FM_LAND) {
        (void)vp_safety_request_recovery_land_handoff(safety_mut, now_us);
    }

    vp_status_t st = vp_mode_mgr_step(mode_mgr, now_us, mode_in, loop, 0.0f, motors_out, outer_out);

    /* Guarantee fail-closed motor output whenever M1 disallows motors */
    if ((mode_in->safety == NULL || !vp_safety_motors_allowed(mode_in->safety)) && motors_out != NULL) {
        vp_mixer_output_disarmed(motors_out);
    }

    if (active_exec &&
        mgr->report.state != VP_RTL_HANDOFF_TO_LAND &&
        mgr->report.state != VP_RTL_ABORTED &&
        (mode_mgr->status.active_mode == VP_FM_EMERGENCY_STOP ||
         mode_mgr->status.failsafe_override ||
         mode_mgr->status.active_mode == VP_FM_DEGRADED ||
         mode_mgr->status.active_mode == VP_FM_DISARMED)) {
        vp_rtl_abort(mgr, VP_RTL_ERR_SAFETY_LOCK, mode_mission);
    }

    if (out_report != NULL) {
        *out_report = mgr->report;
    }
    return st;
}

vp_status_t vp_rtl_step(
    vp_rtl_mgr_t *mgr,
    uint32_t now_us,
    const vp_gnss_proc_out_t *gnss_proc_out,
    const vp_mode_inputs_t *mode_in,
    vp_mode_mgr_t *mode_mgr,
    vp_mode_mission_status_t *mode_mission,
    vp_flight_loop_t *loop,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out,
    vp_rtl_report_t *out_report
) {
    return vp_rtl_step_with_safety(
        mgr,
        now_us,
        gnss_proc_out,
        mode_in,
        NULL,
        mode_mgr,
        mode_mission,
        loop,
        motors_out,
        outer_out,
        out_report
    );
}
