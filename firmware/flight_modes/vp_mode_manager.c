#include "vp_mode_manager.h"
#include "vp_mixer.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    bool initialized_ctrl;
    bool armed;
    bool rtl_auth;
    bool land_auth;
    bool estop;
    bool recoverable_fs;
    bool watchdog;
    bool imu_ok;
    bool att_ok;
    bool rc_ok;
    bool batt_ok;
    bool batt_crit_or_fault;
    bool gcs_lost;
    bool nav_imu_ok;
    bool alt_ok;
    bool baro_ok;
    bool pos_vel_ok;
    bool gnss_fresh;
    bool home_ok;
    bool mission_ready;
    bool mission_capable;
    bool rtl_capable;
    bool land_capable;
} evaluated_health_t;

static void record_event(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    vp_fm_id_t from_m,
    vp_fm_id_t to_m,
    vp_mode_reason_t reason,
    bool accepted
) {
    vp_mode_event_t *ev = &mgr->events[mgr->event_head];
    ev->timestamp_us = now_us;
    ev->from_mode = from_m;
    ev->to_mode = to_m;
    ev->reason = reason;
    ev->accepted = accepted;

    mgr->event_head = (mgr->event_head + 1U) % VP_MODE_EVENT_CAP;
    if (mgr->event_count < VP_MODE_EVENT_CAP) {
        mgr->event_count++;
    }
}

static evaluated_health_t eval_inputs(const vp_mode_mgr_t *mgr, uint32_t now_us, const vp_mode_inputs_t *in) {
    evaluated_health_t h;
    memset(&h, 0, sizeof(h));
    if (in == NULL) {
        return h;
    }

    h.initialized_ctrl = (in->flight_loop != NULL) && in->flight_loop->initialized;
    h.watchdog = in->watchdog_tripped;

    if (in->safety != NULL) {
        h.armed = vp_safety_normal_motors_allowed(in->safety);
        h.rtl_auth = vp_safety_rtl_authorized_at(in->safety, now_us);
        h.land_auth = vp_safety_land_authorized_at(in->safety, now_us);
        h.estop = (in->safety->arm_state == VP_ARM_EMERGENCY_STOP) ||
                  ((in->safety->failsafe_flags &
                    (VP_FS_WATCHDOG | VP_FS_IMU_FAULT | VP_FS_ATTITUDE_FAULT |
                     VP_FS_ATTITUDE_LIMIT | VP_FS_MISSION_ABORT)) != 0U);
        h.recoverable_fs = (in->safety->arm_state == VP_ARM_FAILSAFE_ACTIVE);
        h.gcs_lost = ((in->safety->failsafe_flags & VP_FS_GCS_LOSS) != 0U);
    }

    h.imu_ok = (in->imu != NULL) && in->imu->valid &&
               vp_safety_timestamp_fresh(now_us, in->imu->timestamp_us, VP_IMU_TIMEOUT_MS);
    if (in->safety != NULL && (in->safety->failsafe_flags & VP_FS_IMU_FAULT) != 0U) {
        h.imu_ok = false;
    }

    h.att_ok = (in->ahrs != NULL) && vp_ahrs_is_healthy(in->ahrs, now_us);
    if (in->safety != NULL &&
        (in->safety->failsafe_flags & (VP_FS_ATTITUDE_FAULT | VP_FS_ATTITUDE_LIMIT)) != 0U) {
        h.att_ok = false;
    }

    uint32_t rc_to = mgr->config.max_pilot_age_ms > 0U ? mgr->config.max_pilot_age_ms : VP_RC_TIMEOUT_MS;
    h.rc_ok = (in->rc != NULL) && in->rc->link_ok &&
              vp_safety_timestamp_fresh(now_us, in->rc->timestamp_us, rc_to);
    if (in->safety != NULL && (in->safety->failsafe_flags & VP_FS_RC_LOSS) != 0U) {
        h.rc_ok = false;
    }

    h.batt_ok = (in->batt != NULL) && in->batt->valid &&
                isfinite(in->batt->voltage_v) && in->batt->voltage_v >= VP_BATT_CRIT_V &&
                vp_safety_timestamp_fresh(now_us, in->batt->timestamp_us, VP_BATTERY_TIMEOUT_MS);
    h.batt_crit_or_fault = !h.batt_ok ||
                           (in->safety != NULL &&
                            (in->safety->failsafe_flags & (VP_FS_LOW_BATT_CRIT | VP_FS_BATT_FAULT)) != 0U);

    if (in->nav != NULL &&
        vp_safety_timestamp_fresh(now_us, in->nav->timestamp_us, VP_ATTITUDE_TIMEOUT_MS)) {
        h.nav_imu_ok = in->nav->imu_fresh && (in->nav->health.state != VP_NAV_STATE_FAULT);
        h.alt_ok = h.nav_imu_ok && in->nav->alt_valid && isfinite(in->nav->altitude_m);
        h.baro_ok = h.alt_ok && in->nav->baro_fresh;
        h.pos_vel_ok = h.nav_imu_ok && in->nav->attitude_healthy &&
                       in->nav->pos_valid && in->nav->vel_valid &&
                       isfinite(in->nav->pos_ned_m[0]) && isfinite(in->nav->pos_ned_m[1]);
        h.gnss_fresh = in->nav->gnss_fresh && h.pos_vel_ok;
    }
    if (in->gnss != NULL) {
        bool drv_gnss = in->gnss->valid &&
                        (in->gnss->fix_type >= 3U) &&
                        (in->gnss->satellites >= VP_GNSS_MIN_SATS) &&
                        isfinite(in->gnss->hdop) && (in->gnss->hdop > 0.0f) &&
                        (in->gnss->hdop <= VP_GNSS_MAX_HDOP) &&
                        vp_safety_timestamp_fresh(now_us, in->gnss->timestamp_us, VP_GNSS_TIMEOUT_MS);
        if (!drv_gnss) {
            h.gnss_fresh = false;
        }
    }
    if (in->safety != NULL && (in->safety->failsafe_flags & VP_FS_GNSS_LOSS) != 0U) {
        h.gnss_fresh = false;
    }

    if (in->mission != NULL) {
        h.mission_ready = in->mission->mission_uploaded && in->mission->mission_ready;
        h.home_ok = in->mission->home_valid;
        h.mission_capable = in->mission->autonomous_capable;
        h.rtl_capable = in->mission->rtl_capable;
        h.land_capable = in->mission->land_capable;
    }
    return h;
}

static vp_mode_reason_t check_request_preconditions(
    const vp_mode_mgr_t *mgr,
    vp_fm_id_t req,
    const evaluated_health_t *h
) {
    if (req == VP_FM_EMERGENCY_STOP) {
        return VP_MODE_REASON_NONE; /* Emergency stop request is always permitted */
    }
    if (h->estop || h->watchdog) {
        return VP_MODE_REASON_EMERGENCY_STOP;
    }
    if (req == VP_FM_DISARMED) {
        return h->armed ? VP_MODE_REASON_NOT_ARMED : VP_MODE_REASON_NONE;
    }
    if (!h->initialized_ctrl) {
        return VP_MODE_REASON_NAV_INVALID;
    }
    /* AUD-01: Allow legitimate failsafe RTL -> LAND handoff without requiring normal ARMED auth */
    if (req == VP_FM_LAND && h->recoverable_fs && (h->rtl_auth || h->land_auth)) {
        if (!h->imu_ok) {
            return VP_MODE_REASON_IMU_FAULT;
        }
        if (!h->att_ok) {
            return VP_MODE_REASON_ATTITUDE_FAULT;
        }
        if (!h->alt_ok) {
            return VP_MODE_REASON_BARO_LOSS;
        }
        if (!h->land_capable) {
            return VP_MODE_REASON_UNIMPLEMENTED_CAP;
        }
        return VP_MODE_REASON_NONE;
    }
    if (!h->armed) {
        return VP_MODE_REASON_NOT_ARMED;
    }
    if (!h->imu_ok) {
        return VP_MODE_REASON_IMU_FAULT;
    }
    if (!h->att_ok) {
        return VP_MODE_REASON_ATTITUDE_FAULT;
    }
    if (mgr->config.fail_closed_on_crit_batt && h->batt_crit_or_fault) {
        return VP_MODE_REASON_BATTERY_FAULT;
    }

    switch (req) {
        case VP_FM_MANUAL:
            if (!h->rc_ok) {
                return VP_MODE_REASON_RC_LOSS;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_ALTITUDE_HOLD:
            if (!h->rc_ok) {
                return VP_MODE_REASON_RC_LOSS;
            }
            if (!h->alt_ok || (mgr->config.require_baro_to_enter_alt && !h->baro_ok)) {
                return VP_MODE_REASON_BARO_LOSS;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_POSITION_HOLD:
            if (!h->rc_ok) {
                return VP_MODE_REASON_RC_LOSS;
            }
            if (!h->alt_ok) {
                return VP_MODE_REASON_BARO_LOSS;
            }
            if (!h->pos_vel_ok || !h->gnss_fresh) {
                return VP_MODE_REASON_GNSS_LOSS;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_AUTONOMOUS:
            if (!h->alt_ok) {
                return VP_MODE_REASON_BARO_LOSS;
            }
            if (!h->pos_vel_ok || !h->gnss_fresh) {
                return VP_MODE_REASON_GNSS_LOSS;
            }
            if (!h->mission_ready) {
                return VP_MODE_REASON_MISSION_UNREADY;
            }
            if (!h->mission_capable) {
                return VP_MODE_REASON_UNIMPLEMENTED_CAP;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_RETURN_TO_HOME:
            if (!h->alt_ok) {
                return VP_MODE_REASON_BARO_LOSS;
            }
            if (!h->pos_vel_ok || !h->gnss_fresh || !h->home_ok) {
                return VP_MODE_REASON_GNSS_LOSS;
            }
            if (!h->rtl_capable) {
                return VP_MODE_REASON_UNIMPLEMENTED_CAP;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_LAND:
            if (!h->alt_ok) {
                return VP_MODE_REASON_BARO_LOSS;
            }
            if (!h->land_capable) {
                return VP_MODE_REASON_UNIMPLEMENTED_CAP;
            }
            return VP_MODE_REASON_NONE;

        case VP_FM_DEGRADED:
        case VP_FM_DISARMED:
        case VP_FM_EMERGENCY_STOP:
        default:
            return VP_MODE_REASON_UNIMPLEMENTED_CAP;
    }
}

static void seed_setpoints_for_transition(
    vp_mode_mgr_t *mgr,
    vp_fm_id_t prev_mode,
    vp_fm_id_t next_mode,
    const vp_mode_inputs_t *in
) {
    if (in == NULL || in->nav == NULL) {
        return;
    }
    if ((next_mode == VP_FM_ALTITUDE_HOLD || next_mode == VP_FM_DEGRADED) &&
        prev_mode != VP_FM_ALTITUDE_HOLD && prev_mode != VP_FM_POSITION_HOLD &&
        prev_mode != VP_FM_AUTONOMOUS && prev_mode != VP_FM_DEGRADED) {
        if (in->nav->alt_valid && isfinite(in->nav->altitude_m)) {
            mgr->active_sp.desired_alt_m = in->nav->altitude_m;
            mgr->has_seeded_alt = true;
        }
    }
    if ((next_mode == VP_FM_POSITION_HOLD || next_mode == VP_FM_AUTONOMOUS ||
         next_mode == VP_FM_RETURN_TO_HOME) &&
        prev_mode != VP_FM_POSITION_HOLD && prev_mode != VP_FM_AUTONOMOUS &&
        prev_mode != VP_FM_RETURN_TO_HOME) {
        if (in->nav->alt_valid && isfinite(in->nav->altitude_m) && !mgr->has_seeded_alt) {
            mgr->active_sp.desired_alt_m = in->nav->altitude_m;
            mgr->has_seeded_alt = true;
        }
        if (in->nav->pos_valid && isfinite(in->nav->pos_ned_m[0]) && isfinite(in->nav->pos_ned_m[1])) {
            mgr->active_sp.desired_pos_ned_m[0] = in->nav->pos_ned_m[0];
            mgr->active_sp.desired_pos_ned_m[1] = in->nav->pos_ned_m[1];
            mgr->has_seeded_pos = true;
        }
    }
    if (next_mode == VP_FM_LAND && prev_mode != VP_FM_LAND) {
        if (in->nav->alt_valid && isfinite(in->nav->altitude_m)) {
            mgr->active_sp.desired_alt_m = in->nav->altitude_m;
            mgr->has_seeded_alt = true;
        }
        if (in->nav->pos_valid && isfinite(in->nav->pos_ned_m[0]) && isfinite(in->nav->pos_ned_m[1])) {
            mgr->active_sp.desired_pos_ned_m[0] = in->nav->pos_ned_m[0];
            mgr->active_sp.desired_pos_ned_m[1] = in->nav->pos_ned_m[1];
            mgr->has_seeded_pos = true;
        }
    }
}

static void apply_transition(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    vp_fm_id_t next_mode,
    vp_mode_reason_t reason,
    const vp_mode_inputs_t *in,
    vp_flight_loop_t *loop
) {
    vp_fm_id_t prev = mgr->status.active_mode;
    if (prev == next_mode) {
        return;
    }

    seed_setpoints_for_transition(mgr, prev, next_mode, in);

    /* Safe controller resets on downgrade, disarm, or fault boundaries */
    if (loop != NULL && loop->initialized) {
        if (next_mode == VP_FM_DISARMED || next_mode == VP_FM_EMERGENCY_STOP) {
            vp_flight_loop_reset(loop);
            mgr->has_seeded_alt = false;
            mgr->has_seeded_pos = false;
        } else if (next_mode == VP_FM_MANUAL) {
            vp_alt_ctl_reset(&loop->alt_ctl);
            vp_pos_ctl_reset(&loop->pos_ctl);
            mgr->has_seeded_alt = false;
            mgr->has_seeded_pos = false;
        } else if (next_mode == VP_FM_ALTITUDE_HOLD || next_mode == VP_FM_DEGRADED) {
            vp_pos_ctl_reset(&loop->pos_ctl);
            mgr->has_seeded_pos = false;
        }
    }

    mgr->status.active_mode = next_mode;
    mgr->status.last_transition_reason = reason;
    record_event(mgr, now_us, prev, next_mode, reason, true);
}

vp_mode_mgr_config_t vp_mode_mgr_default_config(void) {
    vp_mode_mgr_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.max_pilot_age_ms = VP_RC_TIMEOUT_MS;
    cfg.require_baro_to_enter_alt = true;
    cfg.fail_closed_on_crit_batt = true;
    cfg.gcs_loss_triggers_failsafe = false;
    return cfg;
}

vp_status_t vp_mode_mgr_init(vp_mode_mgr_t *mgr, const vp_mode_mgr_config_t *cfg) {
    if (mgr == NULL || cfg == NULL || cfg->max_pilot_age_ms == 0U) {
        return VP_ERR_INVALID_ARG;
    }
    memset(mgr, 0, sizeof(*mgr));
    mgr->config = *cfg;
    mgr->status.active_mode = VP_FM_DISARMED;
    mgr->status.setpoint_owner = VP_SP_OWNER_NONE;
    mgr->status.outer_req_mode = VP_OUTER_REQ_DISABLED;
    mgr->status.last_transition_reason = VP_MODE_REASON_INIT;
    mgr->initialized = true;
    record_event(mgr, 0U, VP_FM_DISARMED, VP_FM_DISARMED, VP_MODE_REASON_INIT, true);
    return VP_OK;
}

void vp_mode_mgr_reset(vp_mode_mgr_t *mgr, uint32_t now_us) {
    if (mgr == NULL || !mgr->initialized) {
        return;
    }
    vp_mode_mgr_config_t saved = mgr->config;
    (void)vp_mode_mgr_init(mgr, &saved);
    record_event(mgr, now_us, VP_FM_DISARMED, VP_FM_DISARMED, VP_MODE_REASON_DISARMED, true);
}

vp_status_t vp_mode_mgr_request(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    vp_fm_id_t requested_mode,
    const vp_mode_inputs_t *in
) {
    if (mgr == NULL || !mgr->initialized) {
        return (mgr == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    evaluated_health_t h = eval_inputs(mgr, now_us, in);
    vp_mode_reason_t fail_reason = check_request_preconditions(mgr, requested_mode, &h);
    if (fail_reason != VP_MODE_REASON_NONE) {
        mgr->status.last_reject_reason = fail_reason;
        mgr->reject_count++;
        record_event(mgr, now_us, mgr->status.active_mode, requested_mode, fail_reason, false);
        return (fail_reason == VP_MODE_REASON_NOT_ARMED || fail_reason == VP_MODE_REASON_EMERGENCY_STOP)
                   ? VP_ERR_SAFETY_LOCK
                   : VP_ERR_STATE;
    }

    vp_mode_reason_t ok_reason = (requested_mode == VP_FM_EMERGENCY_STOP)
                                     ? VP_MODE_REASON_EMERGENCY_STOP
                                     : VP_MODE_REASON_USER_REQ;
    apply_transition(mgr, now_us, requested_mode, ok_reason, in, NULL);
    return VP_OK;
}

static void populate_manual_sp(vp_mode_mgr_t *mgr, const vp_rc_input_t *rc, float manual_yaw_rate_rps) {
    if (rc != NULL && rc->link_ok &&
        isfinite(rc->roll) && isfinite(rc->pitch) && isfinite(rc->throttle)) {
        mgr->active_sp.manual_throttle = rc->throttle;
        mgr->active_sp.manual_att.roll_deg = rc->roll * 30.0f;
        mgr->active_sp.manual_att.pitch_deg = rc->pitch * 30.0f;
        mgr->active_sp.manual_att.yaw_rate_rps = isfinite(manual_yaw_rate_rps) ? manual_yaw_rate_rps : 0.0f;
        mgr->active_sp.manual_att.yaw_heading_hold = false;
    } else {
        mgr->active_sp.manual_throttle = 0.0f;
        mgr->active_sp.manual_att.roll_deg = 0.0f;
        mgr->active_sp.manual_att.pitch_deg = 0.0f;
        mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
        mgr->active_sp.manual_att.yaw_heading_hold = false;
    }
}

vp_status_t vp_mode_mgr_step(
    vp_mode_mgr_t *mgr,
    uint32_t now_us,
    const vp_mode_inputs_t *in,
    vp_flight_loop_t *loop,
    float manual_yaw_rate_rps,
    vp_motor_output_t *motors_out,
    vp_outer_ctl_out_t *outer_out
) {
    if (motors_out != NULL) {
        vp_mixer_output_disarmed(motors_out);
    }
    if (outer_out != NULL) {
        memset(outer_out, 0, sizeof(*outer_out));
        vp_thrust_cmd_disarmed(&outer_out->thrust);
    }
    if (mgr == NULL || !mgr->initialized || in == NULL || loop == NULL) {
        return (mgr == NULL || in == NULL || loop == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }

    evaluated_health_t h = eval_inputs(mgr, now_us, in);

    /*
     * Strict Failsafe Priority Hierarchy:
     *   1. Emergency Stop / Watchdog / IMU or Attitude failure
     *   2. Disarmed / Non-ARMED states (retains M1 safety ownership)
     *   3. Critical battery or RC link loss while armed
     *   4. GNSS / navigation loss while in position-dependent modes
     *   5. Barometer / altitude loss while in altitude-dependent modes
     */
    if (h.estop || h.watchdog || ((h.armed || h.rtl_auth || h.land_auth) && (!h.imu_ok || !h.att_ok))) {
        vp_mode_reason_t r = h.watchdog ? VP_MODE_REASON_WATCHDOG
                                        : (!h.imu_ok ? VP_MODE_REASON_IMU_FAULT
                                                     : (!h.att_ok ? VP_MODE_REASON_ATTITUDE_FAULT
                                                                  : VP_MODE_REASON_EMERGENCY_STOP));
        apply_transition(mgr, now_us, VP_FM_EMERGENCY_STOP, r, in, loop);
        mgr->status.failsafe_override = true;
        mgr->status.degraded = false;
    } else if (!h.armed) {
        if (h.recoverable_fs) {
            /* M1 is in FAILSAFE_ACTIVE: follow safety-granted recovery authorization strictly */
            if (h.rtl_auth && in->safety->recovery_auth == VP_REC_AUTH_RTL &&
                h.imu_ok && h.att_ok && h.rtl_capable && h.alt_ok && h.pos_vel_ok && h.gnss_fresh && h.home_ok) {
                apply_transition(mgr, now_us, VP_FM_RETURN_TO_HOME, VP_MODE_REASON_RC_LOSS, in, loop);
            } else if (h.land_auth && in->safety->recovery_auth == VP_REC_AUTH_LAND &&
                       h.imu_ok && h.att_ok && h.land_capable && h.alt_ok) {
                apply_transition(mgr, now_us, VP_FM_LAND, VP_MODE_REASON_RC_LOSS, in, loop);
            } else if (!in->safety->producers_locked &&
                       in->safety->flight_mode == VP_MODE_RTL &&
                       h.imu_ok && h.att_ok && h.rtl_capable && h.alt_ok && h.pos_vel_ok && h.gnss_fresh && h.home_ok) {
                apply_transition(mgr, now_us, VP_FM_RETURN_TO_HOME, VP_MODE_REASON_RC_LOSS, in, loop);
            } else if (!in->safety->producers_locked &&
                       h.land_capable && h.alt_ok && h.att_ok && h.imu_ok) {
                apply_transition(mgr, now_us, VP_FM_LAND, VP_MODE_REASON_RC_LOSS, in, loop);
            } else {
                apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_UNIMPLEMENTED_CAP, in, loop);
            }
            mgr->status.failsafe_override = true;
            mgr->status.degraded = true;
        } else {
            apply_transition(mgr, now_us, VP_FM_DISARMED, VP_MODE_REASON_DISARMED, in, loop);
            mgr->status.failsafe_override = false;
            mgr->status.degraded = false;
        }
    } else if ((mgr->config.fail_closed_on_crit_batt && h.batt_crit_or_fault) ||
               !h.rc_ok ||
               (mgr->config.gcs_loss_triggers_failsafe && h.gcs_lost)) {
        vp_mode_reason_t r = h.batt_crit_or_fault ? VP_MODE_REASON_BATTERY_FAULT
                                                 : (!h.rc_ok ? VP_MODE_REASON_RC_LOSS : VP_MODE_REASON_GCS_LOSS);
        if (h.land_capable && h.alt_ok) {
            apply_transition(mgr, now_us, VP_FM_LAND, r, in, loop);
        } else {
            apply_transition(mgr, now_us, VP_FM_DEGRADED, r, in, loop);
        }
        mgr->status.failsafe_override = true;
        mgr->status.degraded = true;
    } else {
        mgr->status.failsafe_override = false;
        vp_fm_id_t cur = mgr->status.active_mode;

        if (cur == VP_FM_DISARMED) {
            /* Once armed from DISARMED without a prior transition, start cleanly in MANUAL if RC is valid */
            if (h.rc_ok) {
                apply_transition(mgr, now_us, VP_FM_MANUAL, VP_MODE_REASON_USER_REQ, in, loop);
            } else {
                apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_RC_LOSS, in, loop);
            }
        } else if ((cur == VP_FM_POSITION_HOLD || cur == VP_FM_AUTONOMOUS) &&
                   (!h.pos_vel_ok || !h.gnss_fresh)) {
            apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_GNSS_LOSS, in, loop);
        } else if (cur == VP_FM_RETURN_TO_HOME && (!h.pos_vel_ok || !h.gnss_fresh || !h.rtl_capable)) {
            /* AUD-02: Never leave VP_FM_RETURN_TO_HOME active with disabled outputs when rtl_capable drops */
            if (h.land_capable && h.alt_ok) {
                apply_transition(mgr, now_us, VP_FM_LAND, VP_MODE_REASON_GNSS_LOSS, in, loop);
            } else {
                apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_GNSS_LOSS, in, loop);
            }
        } else if (cur == VP_FM_AUTONOMOUS && (!h.mission_ready || !h.mission_capable)) {
            apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_MISSION_UNREADY, in, loop);
        } else if ((cur == VP_FM_ALTITUDE_HOLD || cur == VP_FM_LAND) && !h.alt_ok) {
            apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_BARO_LOSS, in, loop);
        } else if (cur == VP_FM_ALTITUDE_HOLD && !h.baro_ok) {
            /* Transient baro dropout while GNSS alt fallback remains valid -> flag DEGRADED */
            apply_transition(mgr, now_us, VP_FM_DEGRADED, VP_MODE_REASON_BARO_LOSS, in, loop);
        }

        mgr->status.degraded = (mgr->status.active_mode == VP_FM_DEGRADED);
    }

    /* Map active flight mode to setpoint ownership & underlying controller command */
    switch (mgr->status.active_mode) {
        case VP_FM_MANUAL:
            mgr->status.setpoint_owner = VP_SP_OWNER_RC_MANUAL;
            mgr->status.outer_req_mode = VP_OUTER_REQ_MANUAL;
            mgr->status.controllers_active = true;
            populate_manual_sp(mgr, in->rc, manual_yaw_rate_rps);
            break;

        case VP_FM_ALTITUDE_HOLD:
            mgr->status.setpoint_owner = VP_SP_OWNER_ALT_CTL;
            mgr->status.outer_req_mode = VP_OUTER_REQ_ALT_HOLD;
            mgr->status.controllers_active = true;
            populate_manual_sp(mgr, in->rc, manual_yaw_rate_rps);
            break;

        case VP_FM_POSITION_HOLD:
            mgr->status.setpoint_owner = VP_SP_OWNER_POS_CTL;
            mgr->status.outer_req_mode = VP_OUTER_REQ_POS_HOLD;
            mgr->status.controllers_active = true;
            mgr->active_sp.manual_att.yaw_rate_rps = isfinite(manual_yaw_rate_rps) ? manual_yaw_rate_rps : 0.0f;
            break;

        case VP_FM_AUTONOMOUS:
            /* Eligible autonomous frame holds validated POS_HOLD hover until M2-B5 trajectory executor */
            mgr->status.setpoint_owner = VP_SP_OWNER_MISSION;
            mgr->status.outer_req_mode = VP_OUTER_REQ_POS_HOLD;
            mgr->status.controllers_active = true;
            mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
            break;

        case VP_FM_RETURN_TO_HOME:
            if (h.rtl_auth && h.imu_ok && h.att_ok && h.rtl_capable && h.home_ok && h.alt_ok && h.pos_vel_ok && h.gnss_fresh) {
                mgr->status.setpoint_owner = VP_SP_OWNER_FAILSAFE;
                mgr->status.outer_req_mode = VP_OUTER_REQ_POS_HOLD;
                mgr->status.controllers_active = true;
                mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
            } else {
                mgr->status.setpoint_owner = VP_SP_OWNER_FAILSAFE;
                mgr->status.outer_req_mode = VP_OUTER_REQ_DISABLED;
                mgr->status.controllers_active = false;
            }
            break;

        case VP_FM_LAND:
            if (h.land_auth && h.land_capable && h.alt_ok && h.att_ok && h.imu_ok) {
                mgr->status.setpoint_owner = VP_SP_OWNER_FAILSAFE;
                mgr->status.controllers_active = true;
                /* P62-NC-02: Allow POS_HOLD to resume once valid GNSS position/velocity recovers. */
                if (h.pos_vel_ok && h.gnss_fresh) {
                    mgr->status.outer_req_mode = VP_OUTER_REQ_POS_HOLD;
                    mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
                } else {
                    mgr->status.outer_req_mode = VP_OUTER_REQ_ALT_HOLD;
                    mgr->active_sp.manual_att.roll_deg = 0.0f;
                    mgr->active_sp.manual_att.pitch_deg = 0.0f;
                    mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
                    mgr->active_sp.manual_att.yaw_heading_hold = false;
                }
            } else {
                mgr->status.setpoint_owner = VP_SP_OWNER_FAILSAFE;
                mgr->status.outer_req_mode = VP_OUTER_REQ_DISABLED;
                mgr->status.controllers_active = false;
            }
            break;

        case VP_FM_DEGRADED:
            if (h.armed && !mgr->status.failsafe_override && h.att_ok && h.imu_ok && h.alt_ok) {
                mgr->status.setpoint_owner = VP_SP_OWNER_ALT_CTL;
                mgr->status.outer_req_mode = VP_OUTER_REQ_ALT_HOLD;
                mgr->status.controllers_active = true;
                mgr->active_sp.manual_att.roll_deg = 0.0f;
                mgr->active_sp.manual_att.pitch_deg = 0.0f;
                mgr->active_sp.manual_att.yaw_rate_rps = 0.0f;
                mgr->active_sp.manual_att.yaw_heading_hold = false;
            } else {
                mgr->status.setpoint_owner = VP_SP_OWNER_NONE;
                mgr->status.outer_req_mode = VP_OUTER_REQ_DISABLED;
                mgr->status.controllers_active = false;
            }
            break;

        case VP_FM_DISARMED:
        case VP_FM_EMERGENCY_STOP:
        default:
            mgr->status.setpoint_owner = VP_SP_OWNER_NONE;
            mgr->status.outer_req_mode = VP_OUTER_REQ_DISABLED;
            mgr->status.controllers_active = false;
            break;
    }

    mgr->active_sp.req_mode = mgr->status.outer_req_mode;
    vp_status_t fl_st = vp_flight_loop_step(
        loop,
        in->safety,
        now_us,
        &mgr->active_sp,
        in->nav,
        in->ahrs,
        in->imu,
        motors_out,
        outer_out
    );

    if (mgr->status.active_mode == VP_FM_EMERGENCY_STOP || mgr->status.failsafe_override) {
        return VP_ERR_SAFETY_LOCK;
    }
    if (mgr->status.active_mode == VP_FM_DEGRADED && !mgr->status.controllers_active) {
        return VP_ERR_STATE;
    }
    return fl_st;
}

bool vp_mode_mgr_get_recent_event(const vp_mode_mgr_t *mgr, uint32_t age_index, vp_mode_event_t *out) {
    if (mgr == NULL || out == NULL || !mgr->initialized || age_index >= mgr->event_count) {
        return false;
    }
    uint32_t idx = (mgr->event_head + VP_MODE_EVENT_CAP - 1U - age_index) % VP_MODE_EVENT_CAP;
    *out = mgr->events[idx];
    return true;
}
