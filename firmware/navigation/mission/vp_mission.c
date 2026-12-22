#include "vp_mission.h"
#include "vp_arming.h"
#include "vp_mixer.h"
#include "vp_sensor_driver.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U

static bool valid_mission_cfg(const vp_mission_config_t *cfg) {
    if (cfg == NULL || cfg->max_step_dt_ms == 0U) {
        return false;
    }
    if (!isfinite(cfg->min_alt_m) || !isfinite(cfg->max_alt_m) ||
        !isfinite(cfg->min_accept_radius_m) || !isfinite(cfg->max_accept_radius_m) ||
        !isfinite(cfg->max_speed_limit_mps) || !isfinite(cfg->min_wp_spacing_m) ||
        !isfinite(cfg->max_geofence_radius_m) || !isfinite(cfg->vert_accept_tol_m)) {
        return false;
    }
    if (cfg->max_alt_m <= cfg->min_alt_m || cfg->min_accept_radius_m <= 0.0f ||
        cfg->max_accept_radius_m < cfg->min_accept_radius_m || cfg->max_speed_limit_mps <= 0.0f ||
        cfg->min_wp_spacing_m <= 0.0f || cfg->max_geofence_radius_m <= 0.0f ||
        cfg->vert_accept_tol_m <= 0.0f) {
        return false;
    }
    return true;
}

static vp_status_t validation_fail(
    vp_mission_mgr_t *mgr,
    vp_mission_t *mission,
    vp_mission_err_t merr,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (mission != NULL) {
        mission->validated = false;
    }
    if (mgr != NULL) {
        mgr->report.state = VP_MISSION_INVALID;
        mgr->report.last_error = merr;
        mgr->report.setpoint_valid = false;
    }
    if (out_mode_mission != NULL) {
        out_mode_mission->mission_uploaded = false;
        out_mode_mission->mission_ready = false;
        out_mode_mission->autonomous_capable = false;
    }
    return VP_ERR_INVALID_ARG;
}

static void update_progress_pct(vp_mission_mgr_t *mgr) {
    if (mgr->mission.waypoint_count == 0U) {
        mgr->report.progress_pct = 0.0f;
        return;
    }
    if (mgr->report.state == VP_MISSION_COMPLETED) {
        mgr->report.progress_pct = 100.0f;
        return;
    }
    float total = (float)mgr->mission.waypoint_count;
    float done = (float)mgr->report.completed_count;
    if (mgr->report.state == VP_MISSION_DWELLING &&
        mgr->report.current_index < mgr->mission.waypoint_count) {
        uint32_t dwell_req = mgr->mission.waypoints[mgr->report.current_index].dwell_ms;
        if (dwell_req > 0U) {
            float frac = (float)mgr->report.dwell_elapsed_ms / (float)dwell_req;
            if (frac > 1.0f) {
                frac = 1.0f;
            }
            done += frac * 0.5f;
        }
    }
    float pct = (done / total) * 100.0f;
    if (pct > 100.0f) {
        pct = 100.0f;
    }
    mgr->report.progress_pct = pct;
}

vp_mission_config_t vp_mission_default_config(void) {
    vp_mission_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.min_alt_m = 1.0f;
    cfg.max_alt_m = 120.0f;
    cfg.min_accept_radius_m = 0.5f;
    cfg.max_accept_radius_m = 20.0f;
    cfg.max_speed_limit_mps = 5.0f;
    cfg.max_dwell_ms = 60000U;
    cfg.min_wp_spacing_m = 1.0f;
    cfg.max_geofence_radius_m = 1000.0f;
    cfg.vert_accept_tol_m = 1.5f;
    cfg.max_step_dt_ms = 200U;
    cfg.check_3d_acceptance = true;
    return cfg;
}

vp_status_t vp_mission_init(vp_mission_mgr_t *mgr, const vp_mission_config_t *cfg) {
    if (mgr == NULL || !valid_mission_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(mgr, 0, sizeof(*mgr));
    mgr->config = *cfg;
    mgr->report.state = VP_MISSION_EMPTY;
    mgr->report.last_error = VP_MERR_NONE;
    mgr->initialized = true;
    return VP_OK;
}

vp_status_t vp_mission_load_and_validate(
    vp_mission_mgr_t *mgr,
    vp_mission_t *mission,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *out_mode_mission
) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (mission == NULL) {
        return validation_fail(mgr, NULL, VP_MERR_NULL_ARG, out_mode_mission);
    }
    if (mission->waypoint_count == 0U || mission->waypoint_count > VP_MISSION_MAX_WAYPOINTS) {
        return validation_fail(mgr, mission, VP_MERR_COUNT, out_mode_mission);
    }
    if (gnss_proc == NULL || !gnss_proc->initialized || !gnss_proc->origin_set) {
        return validation_fail(mgr, mission, VP_MERR_NO_HOME, out_mode_mission);
    }

    float parsed_ned[VP_MISSION_MAX_WAYPOINTS][3];
    memset(parsed_ned, 0, sizeof(parsed_ned));

    for (uint8_t i = 0U; i < mission->waypoint_count; ++i) {
        const vp_waypoint_t *wp = &mission->waypoints[i];
        if (!wp->valid) {
            return validation_fail(mgr, mission, VP_MERR_COORD, out_mode_mission);
        }
        if (!isfinite(wp->lat_deg) || !isfinite(wp->lon_deg) ||
            wp->lat_deg < -89.5 || wp->lat_deg > 89.5 ||
            wp->lon_deg < -180.0 || wp->lon_deg > 180.0) {
            return validation_fail(mgr, mission, VP_MERR_COORD, out_mode_mission);
        }
        if (!isfinite(wp->rel_alt_m) ||
            wp->rel_alt_m < mgr->config.min_alt_m ||
            wp->rel_alt_m > mgr->config.max_alt_m) {
            return validation_fail(mgr, mission, VP_MERR_ALTITUDE, out_mode_mission);
        }
        if (!isfinite(wp->acceptance_radius_m) ||
            wp->acceptance_radius_m < mgr->config.min_accept_radius_m ||
            wp->acceptance_radius_m > mgr->config.max_accept_radius_m) {
            return validation_fail(mgr, mission, VP_MERR_RADIUS, out_mode_mission);
        }
        if (!isfinite(wp->max_speed_mps) ||
            wp->max_speed_mps <= 0.0f ||
            wp->max_speed_mps > mgr->config.max_speed_limit_mps) {
            return validation_fail(mgr, mission, VP_MERR_SPEED, out_mode_mission);
        }
        if (wp->dwell_ms > mgr->config.max_dwell_ms) {
            return validation_fail(mgr, mission, VP_MERR_DWELL, out_mode_mission);
        }

        double abs_alt_m = gnss_proc->origin_alt_m + (double)wp->rel_alt_m;
        if (vp_gnss_geodetic_to_ned(gnss_proc, wp->lat_deg, wp->lon_deg, abs_alt_m, parsed_ned[i]) != VP_OK) {
            return validation_fail(mgr, mission, VP_MERR_BOUNDARY, out_mode_mission);
        }

        float dist_home = sqrtf((parsed_ned[i][0] * parsed_ned[i][0]) +
                                (parsed_ned[i][1] * parsed_ned[i][1]));
        if (!isfinite(dist_home) || dist_home > mgr->config.max_geofence_radius_m) {
            return validation_fail(mgr, mission, VP_MERR_BOUNDARY, out_mode_mission);
        }

        /* Reject duplicate or overly close waypoints */
        for (uint8_t j = 0U; j < i; ++j) {
            float dx = parsed_ned[i][0] - parsed_ned[j][0];
            float dy = parsed_ned[i][1] - parsed_ned[j][1];
            float dz = parsed_ned[i][2] - parsed_ned[j][2];
            float spacing = sqrtf((dx * dx) + (dy * dy) + (dz * dz));
            if (spacing < mgr->config.min_wp_spacing_m) {
                return validation_fail(mgr, mission, VP_MERR_DUPLICATE, out_mode_mission);
            }
        }
    }

    mission->validated = true;
    mgr->mission = *mission;
    memcpy(mgr->wp_ned_m, parsed_ned, sizeof(parsed_ned));
    mgr->has_ref_pos = false;
    mgr->has_last_step = false;

    memset(&mgr->report, 0, sizeof(mgr->report));
    mgr->report.mission_id = mission->mission_id;
    mgr->report.state = VP_MISSION_VALIDATED;
    mgr->report.last_error = VP_MERR_NONE;
    mgr->report.waypoint_count = mission->waypoint_count;

    if (out_mode_mission != NULL) {
        out_mode_mission->mission_uploaded = true;
        out_mode_mission->mission_ready = true;
        out_mode_mission->home_valid = true;
        out_mode_mission->autonomous_capable = true;
    }
    return VP_OK;
}

static vp_status_t begin_execution(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
) {
    if (nav == NULL || !nav->attitude_healthy || !nav->pos_valid || !nav->vel_valid ||
        !nav->alt_valid || !nav->gnss_fresh || !nav->imu_fresh) {
        mgr->report.last_error = VP_MERR_NAV_CAPABILITY;
        return VP_ERR_STATE;
    }

    vp_status_t mst = vp_mode_mgr_request(mode_mgr, now_us, VP_FM_AUTONOMOUS, mode_in);
    if (mst != VP_OK) {
        mgr->report.last_error = VP_MERR_NAV_CAPABILITY;
        return mst;
    }

    mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
    mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
    mgr->has_ref_pos = true;
    mgr->last_step_us = now_us;
    mgr->has_last_step = true;

    mgr->report.state = VP_MISSION_RUNNING;
    mgr->report.last_error = VP_MERR_NONE;
    mgr->report.current_index = 0U;
    mgr->report.completed_count = 0U;
    mgr->report.dwell_elapsed_ms = 0U;
    mgr->report.completed = false;
    mgr->report.paused = false;
    mgr->report.aborted = false;
    mgr->report.setpoint_valid = true;
    update_progress_pct(mgr);
    return VP_OK;
}

vp_status_t vp_mission_start(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
) {
    if (mgr == NULL || !mgr->initialized || mode_mgr == NULL || mode_in == NULL) {
        return (mgr == NULL || mode_mgr == NULL || mode_in == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (!mgr->mission.validated || mgr->report.state != VP_MISSION_VALIDATED) {
        mgr->report.last_error = VP_MERR_STATE;
        return VP_ERR_STATE;
    }
    return begin_execution(mgr, now_us, nav, mode_mgr, mode_in);
}

vp_status_t vp_mission_restart(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
) {
    if (mgr == NULL || !mgr->initialized || mode_mgr == NULL || mode_in == NULL) {
        return (mgr == NULL || mode_mgr == NULL || mode_in == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    /* Never automatically restart an aborted mission without explicit reload/revalidation */
    if (!mgr->mission.validated ||
        (mgr->report.state != VP_MISSION_VALIDATED && mgr->report.state != VP_MISSION_COMPLETED)) {
        mgr->report.last_error = VP_MERR_STATE;
        return VP_ERR_STATE;
    }
    return begin_execution(mgr, now_us, nav, mode_mgr, mode_in);
}

vp_status_t vp_mission_pause(vp_mission_mgr_t *mgr, uint32_t now_us, const vp_nav_state_t *nav) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (mgr->report.state != VP_MISSION_RUNNING && mgr->report.state != VP_MISSION_DWELLING) {
        mgr->report.last_error = VP_MERR_STATE;
        return VP_ERR_STATE;
    }
    if (nav == NULL || !nav->pos_valid || !nav->alt_valid) {
        mgr->report.last_error = VP_MERR_NAV_CAPABILITY;
        return VP_ERR_STATE;
    }
    mgr->pause_pos_ned_m[0] = nav->pos_ned_m[0];
    mgr->pause_pos_ned_m[1] = nav->pos_ned_m[1];
    mgr->pause_pos_ned_m[2] = nav->altitude_m;
    mgr->last_step_us = now_us;
    mgr->report.state = VP_MISSION_PAUSED;
    mgr->report.paused = true;
    return VP_OK;
}

vp_status_t vp_mission_resume(vp_mission_mgr_t *mgr, uint32_t now_us, const vp_nav_state_t *nav) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    /* Explicitly reject resuming aborted missions */
    if (mgr->report.state != VP_MISSION_PAUSED) {
        mgr->report.last_error = VP_MERR_STATE;
        return VP_ERR_STATE;
    }
    if (nav == NULL || !nav->pos_valid || !nav->alt_valid || !nav->gnss_fresh || !nav->attitude_healthy) {
        mgr->report.last_error = VP_MERR_NAV_CAPABILITY;
        return VP_ERR_STATE;
    }
    mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
    mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
    mgr->has_ref_pos = true;
    mgr->last_step_us = now_us;
    mgr->report.state = (mgr->report.dwell_elapsed_ms > 0U) ? VP_MISSION_DWELLING : VP_MISSION_RUNNING;
    mgr->report.paused = false;
    return VP_OK;
}

void vp_mission_abort(vp_mission_mgr_t *mgr, vp_mission_err_t reason, vp_mode_mission_status_t *out_mode_mission) {
    if (mgr == NULL || !mgr->initialized) {
        return;
    }
    mgr->mission.validated = false;
    mgr->report.state = VP_MISSION_ABORTED;
    mgr->report.last_error = (reason != VP_MERR_NONE) ? reason : VP_MERR_STATE;
    mgr->report.aborted = true;
    mgr->report.paused = false;
    mgr->report.setpoint_valid = false;
    if (out_mode_mission != NULL) {
        out_mode_mission->mission_ready = false;
        out_mode_mission->autonomous_capable = false;
    }
}

vp_status_t vp_mission_step(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_gnss_proc_out_t *gnss_proc_out,
    const vp_mode_inputs_t *mode_in,
    vp_mode_mgr_t *mode_mgr,
    vp_mode_mission_status_t *mode_mission,
    vp_flight_loop_t *loop,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out,
    vp_mission_report_t *out_report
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

    bool active_exec = (mgr->report.state == VP_MISSION_RUNNING ||
                        mgr->report.state == VP_MISSION_DWELLING ||
                        mgr->report.state == VP_MISSION_PAUSED ||
                        mgr->report.state == VP_MISSION_COMPLETED);

    /* Hard safety & essential capability monitoring during active mission */
    const vp_nav_state_t *nav = mode_in->nav;
    /* AUD-04: Mission requires ordinary normal authorization — never executes under recovery auth */
    bool safety_fault = (mode_in->safety == NULL) || !vp_safety_normal_motors_allowed(mode_in->safety) ||
                        (mode_in->safety->arm_state == VP_ARM_EMERGENCY_STOP) ||
                        mode_in->watchdog_tripped ||
                        (mode_in->imu == NULL) || !mode_in->imu->valid ||
                        (mode_in->ahrs == NULL) || !vp_ahrs_is_healthy(mode_in->ahrs, now_us);

    if (active_exec && safety_fault) {
        vp_mission_abort(mgr, VP_MERR_NAV_CAPABILITY, mode_mission);
    } else if (active_exec) {
        bool nav_ok = (nav != NULL) && nav->imu_fresh && nav->attitude_healthy &&
                      nav->pos_valid && nav->vel_valid && nav->alt_valid && nav->gnss_fresh &&
                      (nav->health.state != VP_NAV_STATE_FAULT) &&
                      vp_safety_timestamp_fresh(now_us, nav->timestamp_us, VP_ATTITUDE_TIMEOUT_MS);

        if (!nav_ok) {
            /* Stop progression & release AUTONOMOUS cleanly so mode_mgr executes degraded/failsafe policy */
            if (mode_mission != NULL) {
                mode_mission->mission_ready = false;
            }
            mgr->report.last_error = VP_MERR_NAV_CAPABILITY;
            mgr->report.setpoint_valid = false;
        } else if (gnss_proc_out != NULL && gnss_proc_out->discontinuity_detected) {
            /* Transient GNSS jump rejected by vp_gnss_proc: hold setpoint safely without advancing dwell/index */
            mgr->report.last_error = VP_MERR_COORD;
            mgr->last_step_us = now_us;
        } else if (mode_mgr->status.active_mode == VP_FM_AUTONOMOUS) {
            uint32_t dt_us = mgr->has_last_step ? (now_us - mgr->last_step_us) : 0U;
            float dt_s = 0.0f;
            if (mgr->has_last_step && dt_us > 0U && dt_us < VP_HALF_U32_RANGE) {
                uint32_t max_dt_us = mgr->config.max_step_dt_ms * 1000U;
                if (dt_us > max_dt_us) {
                    dt_us = max_dt_us;
                }
                dt_s = (float)dt_us * 1e-6f;
            }
            mgr->last_step_us = now_us;
            mgr->has_last_step = true;

            if (mgr->report.state == VP_MISSION_PAUSED) {
                mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->pause_pos_ned_m[0];
                mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->pause_pos_ned_m[1];
                mode_mgr->active_sp.desired_alt_m = mgr->pause_pos_ned_m[2];
                mgr->report.setpoint_valid = true;
            } else if (mgr->report.state == VP_MISSION_COMPLETED) {
                uint8_t last_idx = (uint8_t)(mgr->mission.waypoint_count - 1U);
                mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->wp_ned_m[last_idx][0];
                mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->wp_ned_m[last_idx][1];
                mode_mgr->active_sp.desired_alt_m = mgr->mission.waypoints[last_idx].rel_alt_m;
                mgr->report.setpoint_valid = true;
            } else if (mgr->report.current_index < mgr->mission.waypoint_count) {
                uint8_t idx = mgr->report.current_index;
                const vp_waypoint_t *wp = &mgr->mission.waypoints[idx];
                const float *wp_ned = mgr->wp_ned_m[idx];

                if (!mgr->has_ref_pos) {
                    mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
                    mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
                    mgr->has_ref_pos = true;
                }

                /* Speed-limited carrot progression toward target waypoint */
                float dx_ref = wp_ned[0] - mgr->ref_pos_ned_m[0];
                float dy_ref = wp_ned[1] - mgr->ref_pos_ned_m[1];
                float d_ref = sqrtf((dx_ref * dx_ref) + (dy_ref * dy_ref));
                float lag_x = mgr->ref_pos_ned_m[0] - nav->pos_ned_m[0];
                float lag_y = mgr->ref_pos_ned_m[1] - nav->pos_ned_m[1];
                float lag = sqrtf((lag_x * lag_x) + (lag_y * lag_y));
                float max_lag = wp->max_speed_mps * 2.0f;

                if (d_ref > 1e-4f && dt_s > 0.0f && lag <= max_lag) {
                    float step = wp->max_speed_mps * dt_s;
                    if (step >= d_ref) {
                        mgr->ref_pos_ned_m[0] = wp_ned[0];
                        mgr->ref_pos_ned_m[1] = wp_ned[1];
                    } else {
                        float scale = step / d_ref;
                        mgr->ref_pos_ned_m[0] += dx_ref * scale;
                        mgr->ref_pos_ned_m[1] += dy_ref * scale;
                    }
                }

                mode_mgr->active_sp.desired_pos_ned_m[0] = mgr->ref_pos_ned_m[0];
                mode_mgr->active_sp.desired_pos_ned_m[1] = mgr->ref_pos_ned_m[1];
                mode_mgr->active_sp.desired_alt_m = wp->rel_alt_m;
                mgr->report.setpoint_valid = true;

                /* Acceptance check evaluated against true craft navigation estimate */
                float ex = wp_ned[0] - nav->pos_ned_m[0];
                float ey = wp_ned[1] - nav->pos_ned_m[1];
                float dist_h = sqrtf((ex * ex) + (ey * ey));
                float dist_v = fabsf(wp->rel_alt_m - nav->altitude_m);
                mgr->report.dist_to_wp_horiz_m = dist_h;
                mgr->report.dist_to_wp_vert_m = dist_v;

                bool in_horiz = (dist_h <= wp->acceptance_radius_m);
                bool in_vert = !mgr->config.check_3d_acceptance || (dist_v <= mgr->config.vert_accept_tol_m);
                if (in_horiz && in_vert) {
                    mgr->report.state = VP_MISSION_DWELLING;
                    mgr->report.dwell_elapsed_ms += (dt_us / 1000U);
                    if (mgr->report.dwell_elapsed_ms >= wp->dwell_ms) {
                        mgr->report.completed_count++;
                        mgr->report.dwell_elapsed_ms = 0U;
                        if ((uint8_t)(idx + 1U) < mgr->mission.waypoint_count) {
                            mgr->report.current_index = (uint8_t)(idx + 1U);
                            mgr->report.state = VP_MISSION_RUNNING;
                            mgr->ref_pos_ned_m[0] = nav->pos_ned_m[0];
                            mgr->ref_pos_ned_m[1] = nav->pos_ned_m[1];
                        } else {
                            mgr->report.state = VP_MISSION_COMPLETED;
                            mgr->report.completed = true;
                        }
                    }
                } else {
                    mgr->report.state = VP_MISSION_RUNNING;
                    mgr->report.dwell_elapsed_ms = 0U;
                }
                update_progress_pct(mgr);
            }
        }
    }

    mgr->report.outer_sp = mode_mgr->active_sp;
    if (out_report != NULL) {
        *out_report = mgr->report;
    }

    vp_status_t st = vp_mode_mgr_step(mode_mgr, now_us, mode_in, loop, 0.0f, motors_out, outer_out);

    /* Ensure final report reflects any mode downgrade enforced by mode_mgr */
    if (active_exec && (mode_mgr->status.active_mode == VP_FM_EMERGENCY_STOP || mode_mgr->status.failsafe_override)) {
        vp_mission_abort(mgr, VP_MERR_NAV_CAPABILITY, mode_mission);
    }
    if (out_report != NULL) {
        *out_report = mgr->report;
    }
    return st;
}
