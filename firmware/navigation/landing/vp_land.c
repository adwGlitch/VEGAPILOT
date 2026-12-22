#include "vp_land.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U
#define VP_LAND_FAST_LEASH_M 1.0f

static bool valid_land_cfg(const vp_land_config_t *cfg) {
    if (cfg == NULL || cfg->align_hold_ms == 0U ||
        cfg->nav_timeout_ms == 0U || cfg->max_step_dt_ms == 0U ||
        cfg->td_confirm_ms == 0U ||
        cfg->max_step_dt_ms > (VP_HALF_U32_RANGE / 1000U) ||
        cfg->align_hold_ms > (VP_HALF_U32_RANGE / 2000U) ||
        cfg->td_confirm_ms > (VP_HALF_U32_RANGE / 1000U)) {
        return false;
    }
    if (!isfinite(cfg->slow_down_alt_m) || !isfinite(cfg->fast_descent_mps) ||
        !isfinite(cfg->final_descent_mps) || !isfinite(cfg->min_alt_pushdown_m) ||
        !isfinite(cfg->align_max_horiz_vel_mps) || !isfinite(cfg->td_max_vvel_mps) ||
        !isfinite(cfg->td_max_hvel_mps) || !isfinite(cfg->td_min_cmd_descent_mps) ||
        !isfinite(cfg->td_min_alt_lag_m) || !isfinite(cfg->td_max_thrust_norm) ||
        !isfinite(cfg->td_max_alt_m)) {
        return false;
    }
    if (cfg->slow_down_alt_m < 0.0f || cfg->fast_descent_mps <= 0.0f ||
        cfg->final_descent_mps <= 0.0f || cfg->fast_descent_mps < cfg->final_descent_mps ||
        cfg->min_alt_pushdown_m > 0.0f || cfg->align_max_horiz_vel_mps <= 0.0f ||
        cfg->td_max_vvel_mps <= 0.0f || cfg->td_max_hvel_mps <= 0.0f ||
        cfg->td_min_cmd_descent_mps <= 0.0f || cfg->td_min_alt_lag_m < 0.0f ||
        cfg->td_max_thrust_norm <= 0.0f || cfg->td_max_thrust_norm > 1.0f ||
        cfg->td_max_alt_m < 0.0f) {
        return false;
    }
    return true;
}

static bool elapsed_ms_u32(uint32_t now_us, uint32_t start_us, uint32_t *out_ms) {
    uint32_t diff_us = now_us - start_us;
    if (diff_us >= VP_HALF_U32_RANGE) {
        return false;
    }
    *out_ms = diff_us / 1000U;
    return true;
}

static void clear_outer_setpoint(vp_outer_setpoint_t *sp) {
    memset(sp, 0, sizeof(*sp));
    sp->req_mode = VP_OUTER_REQ_DISABLED;
}

static void sync_report_basics(vp_land_ctx_t *ctx) {
    ctx->report.state = ctx->state;
    ctx->report.last_error = ctx->last_error;
    ctx->report.cmd_alt_m = ctx->cmd_alt_m;
    ctx->report.target_pos_ned_m[0] = ctx->target_pos_ned_m[0];
    ctx->report.target_pos_ned_m[1] = ctx->target_pos_ned_m[1];
    ctx->report.aborted = (ctx->state == VP_LAND_ABORTED);
    ctx->report.landed_confirmed = (ctx->state == VP_LAND_COMPLETE);
}

static vp_status_t abort_landing(
    vp_land_ctx_t *ctx,
    vp_land_err_t err,
    vp_status_t ret_status,
    vp_land_report_t *out_report
) {
    if (ctx != NULL) {
        ctx->state = VP_LAND_ABORTED;
        ctx->last_error = err;
        ctx->td_timing_active = false;
        ctx->has_last_step = false;
        ctx->report.target_descent_mps = 0.0f;
        ctx->report.td_debounce_ms = 0U;
        ctx->report.horiz_hold_active = false;
        ctx->report.setpoint_valid = false;
        clear_outer_setpoint(&ctx->report.outer_sp);
        sync_report_basics(ctx);
        if (out_report != NULL) {
            *out_report = ctx->report;
        }
    } else if (out_report != NULL) {
        memset(out_report, 0, sizeof(*out_report));
        out_report->state = VP_LAND_ABORTED;
        out_report->last_error = err;
        out_report->aborted = true;
        out_report->outer_sp.req_mode = VP_OUTER_REQ_DISABLED;
    }
    return ret_status;
}

static bool nav_gnss_pos_usable(const vp_nav_state_t *nav) {
    return nav->pos_valid && nav->vel_valid && nav->gnss_fresh &&
           isfinite(nav->pos_ned_m[0]) && isfinite(nav->pos_ned_m[1]) &&
           isfinite(nav->vel_ned_mps[0]) && isfinite(nav->vel_ned_mps[1]);
}

static bool touchdown_criteria_met(
    const vp_land_ctx_t *ctx,
    const vp_nav_state_t *nav,
    const vp_alt_ctl_out_t *alt_ctl_out
) {
    if (alt_ctl_out == NULL || !alt_ctl_out->valid ||
        !alt_ctl_out->thrust.valid || !alt_ctl_out->thrust.authorized ||
        !isfinite(alt_ctl_out->desired_climb_mps) ||
        !isfinite(alt_ctl_out->thrust.norm)) {
        return false;
    }

    if (fabsf(nav->vertical_vel_mps) > ctx->config.td_max_vvel_mps) {
        return false;
    }
    if (nav->altitude_m > ctx->config.td_max_alt_m) {
        return false;
    }
    if (alt_ctl_out->desired_climb_mps > -ctx->config.td_min_cmd_descent_mps) {
        return false;
    }
    if ((nav->altitude_m - ctx->cmd_alt_m) < ctx->config.td_min_alt_lag_m) {
        return false;
    }
    if (alt_ctl_out->thrust.norm > ctx->config.td_max_thrust_norm) {
        return false;
    }

    if (nav->vel_valid && isfinite(nav->vel_ned_mps[0]) && isfinite(nav->vel_ned_mps[1])) {
        float hspd = sqrtf((nav->vel_ned_mps[0] * nav->vel_ned_mps[0]) +
                           (nav->vel_ned_mps[1] * nav->vel_ned_mps[1]));
        if (hspd > ctx->config.td_max_hvel_mps) {
            return false;
        }
    }

    return true;
}

static void populate_active_setpoint(vp_land_ctx_t *ctx, const vp_nav_state_t *nav) {
    vp_outer_setpoint_t *sp = &ctx->report.outer_sp;
    clear_outer_setpoint(sp);

    sp->desired_alt_m = ctx->cmd_alt_m;

    if (nav_gnss_pos_usable(nav)) {
        if (!ctx->has_target_pos) {
            ctx->target_pos_ned_m[0] = nav->pos_ned_m[0];
            ctx->target_pos_ned_m[1] = nav->pos_ned_m[1];
            ctx->has_target_pos = true;
        }
        sp->req_mode = VP_OUTER_REQ_POS_HOLD;
        sp->desired_pos_ned_m[0] = ctx->target_pos_ned_m[0];
        sp->desired_pos_ned_m[1] = ctx->target_pos_ned_m[1];
        ctx->report.horiz_hold_active = true;
    } else {
        /* Clear stale target so recovery re-seeds at current XY without snap-back */
        ctx->has_target_pos = false;
        ctx->target_pos_ned_m[0] = 0.0f;
        ctx->target_pos_ned_m[1] = 0.0f;
        sp->req_mode = VP_OUTER_REQ_ALT_HOLD;
        ctx->report.horiz_hold_active = false;
    }

    ctx->report.setpoint_valid = true;
}

vp_land_config_t vp_land_default_config(void) {
    vp_land_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.slow_down_alt_m = 2.5f;
    cfg.fast_descent_mps = 1.0f;
    cfg.final_descent_mps = 0.35f;
    cfg.min_alt_pushdown_m = -2.5f;
    cfg.align_max_horiz_vel_mps = 0.35f;
    cfg.align_hold_ms = 500U;
    cfg.nav_timeout_ms = 50U;
    cfg.max_step_dt_ms = 100U;

    cfg.td_max_vvel_mps = 0.15f;
    cfg.td_max_hvel_mps = 0.30f;
    cfg.td_min_cmd_descent_mps = 0.20f;
    cfg.td_min_alt_lag_m = 0.15f;
    cfg.td_max_thrust_norm = 0.28f;
    cfg.td_max_alt_m = 3.0f;
    cfg.td_confirm_ms = 600U;
    cfg.require_baro_fresh = false;
    return cfg;
}

vp_status_t vp_land_init(vp_land_ctx_t *ctx, const vp_land_config_t *cfg) {
    if (ctx == NULL || !valid_land_cfg(cfg)) {
        return VP_ERR_INVALID_ARG;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->config = *cfg;
    ctx->state = VP_LAND_IDLE;
    ctx->last_error = VP_LAND_ERR_NONE;
    clear_outer_setpoint(&ctx->report.outer_sp);
    sync_report_basics(ctx);
    ctx->initialized = true;
    return VP_OK;
}

void vp_land_reset(vp_land_ctx_t *ctx) {
    if (ctx == NULL || !ctx->initialized) {
        return;
    }
    vp_land_config_t saved = ctx->config;
    vp_evidence_handle_t saved_h = ctx->land_handle;
    bool saved_has_h = ctx->has_land_handle;
    (void)vp_land_init(ctx, &saved);
    ctx->land_handle = saved_h;
    ctx->has_land_handle = saved_has_h;
}

void vp_land_set_evidence_producer(vp_land_ctx_t *ctx, const vp_evidence_handle_t *h_land) {
    if (ctx == NULL) {
        return;
    }
    if (h_land != NULL && h_land->registered) {
        ctx->land_handle = *h_land;
        ctx->has_land_handle = true;
    } else {
        memset(&ctx->land_handle, 0, sizeof(ctx->land_handle));
        ctx->has_land_handle = false;
    }
}

void vp_land_set_agl_sample(
    vp_land_ctx_t *ctx,
    uint32_t timestamp_us,
    float agl_m,
    float agl_quality,
    vp_contact_state_t contact_state,
    bool valid
) {
    if (ctx == NULL) {
        return;
    }
    ctx->agl_timestamp_us = timestamp_us;
    ctx->agl_m = agl_m;
    ctx->agl_quality = agl_quality;
    ctx->contact_state = contact_state;
    ctx->agl_valid = valid;
}

vp_status_t vp_land_start(
    vp_land_ctx_t *ctx,
    uint32_t now_us,
    const vp_safety_ctx_t *safety,
    const vp_nav_state_t *nav
) {
    if (ctx == NULL || !ctx->initialized) {
        return (ctx == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    if (safety == NULL || !vp_safety_land_authorized_at(safety, now_us)) {
        ctx->last_error = VP_LAND_ERR_SAFETY_LOCK;
        sync_report_basics(ctx);
        return VP_ERR_SAFETY_LOCK;
    }
    if (nav == NULL) {
        ctx->last_error = VP_LAND_ERR_NULL_ARG;
        sync_report_basics(ctx);
        return VP_ERR_INVALID_ARG;
    }
    if (!isfinite(nav->altitude_m) || !isfinite(nav->vertical_vel_mps)) {
        ctx->last_error = VP_LAND_ERR_NAN;
        sync_report_basics(ctx);
        return VP_ERR_NAN;
    }
    if (!vp_safety_timestamp_fresh(now_us, nav->timestamp_us, ctx->config.nav_timeout_ms)) {
        ctx->last_error = VP_LAND_ERR_NAV_TIMEOUT;
        sync_report_basics(ctx);
        return VP_ERR_TIMEOUT;
    }
    if (!nav->imu_fresh || nav->health.state == VP_NAV_STATE_FAULT) {
        ctx->last_error = VP_LAND_ERR_IMU_FAULT;
        sync_report_basics(ctx);
        return VP_ERR_STATE;
    }
    if (!nav->attitude_healthy) {
        ctx->last_error = VP_LAND_ERR_ATTITUDE_FAULT;
        sync_report_basics(ctx);
        return VP_ERR_STATE;
    }
    if (!nav->alt_valid || (ctx->config.require_baro_fresh && !nav->baro_fresh)) {
        ctx->last_error = VP_LAND_ERR_ALT_INVALID;
        sync_report_basics(ctx);
        return VP_ERR_STATE;
    }

    ctx->state = VP_LAND_ALIGN_HOLD;
    ctx->last_error = VP_LAND_ERR_NONE;
    ctx->cmd_alt_m = nav->altitude_m;
    ctx->has_last_step = true;
    ctx->last_step_us = now_us;
    ctx->state_enter_us = now_us;
    ctx->td_start_us = 0U;
    ctx->td_timing_active = false;
    ctx->has_target_pos = false;
    ctx->target_pos_ned_m[0] = 0.0f;
    ctx->target_pos_ned_m[1] = 0.0f;

    memset(&ctx->report, 0, sizeof(ctx->report));
    populate_active_setpoint(ctx, nav);
    sync_report_basics(ctx);
    return VP_OK;
}

vp_status_t vp_land_abort(vp_land_ctx_t *ctx, vp_land_err_t reason) {
    if (ctx == NULL || !ctx->initialized) {
        return (ctx == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }
    vp_land_err_t eff = (reason == VP_LAND_ERR_NONE) ? VP_LAND_ERR_ABORTED_BY_USER : reason;
    (void)abort_landing(ctx, eff, VP_OK, NULL);
    return VP_OK;
}

vp_status_t vp_land_step(
    vp_land_ctx_t *ctx,
    uint32_t now_us,
    vp_safety_ctx_t *safety,
    const vp_nav_state_t *nav,
    const vp_alt_ctl_out_t *alt_ctl_out,
    vp_land_report_t *out_report
) {
    if (ctx == NULL || !ctx->initialized) {
        if (out_report != NULL) {
            memset(out_report, 0, sizeof(*out_report));
            out_report->state = VP_LAND_IDLE;
            out_report->last_error = (ctx == NULL) ? VP_LAND_ERR_NULL_ARG : VP_LAND_ERR_UNINIT;
            out_report->outer_sp.req_mode = VP_OUTER_REQ_DISABLED;
        }
        return (ctx == NULL) ? VP_ERR_INVALID_ARG : VP_ERR_STATE;
    }

    if (ctx->state == VP_LAND_COMPLETE) {
        /* P62-SA-01: Never bypass SH1 touchdown evidence via vp_safety_set_landed(). */
        ctx->report.target_descent_mps = 0.0f;
        ctx->report.setpoint_valid = false;
        clear_outer_setpoint(&ctx->report.outer_sp);
        sync_report_basics(ctx);
        if (out_report != NULL) {
            *out_report = ctx->report;
        }
        return VP_OK;
    }

    if (ctx->state == VP_LAND_IDLE || ctx->state == VP_LAND_ABORTED) {
        ctx->report.setpoint_valid = false;
        clear_outer_setpoint(&ctx->report.outer_sp);
        sync_report_basics(ctx);
        if (out_report != NULL) {
            *out_report = ctx->report;
        }
        return VP_ERR_STATE;
    }

    if (safety == NULL || !vp_safety_land_authorized_at(safety, now_us)) {
        return abort_landing(ctx, VP_LAND_ERR_SAFETY_LOCK, VP_ERR_SAFETY_LOCK, out_report);
    }

    if (nav == NULL) {
        return abort_landing(ctx, VP_LAND_ERR_NULL_ARG, VP_ERR_INVALID_ARG, out_report);
    }
    if (!isfinite(nav->altitude_m) || !isfinite(nav->vertical_vel_mps)) {
        return abort_landing(ctx, VP_LAND_ERR_NAN, VP_ERR_NAN, out_report);
    }
    if (!vp_safety_timestamp_fresh(now_us, nav->timestamp_us, ctx->config.nav_timeout_ms)) {
        return abort_landing(ctx, VP_LAND_ERR_NAV_TIMEOUT, VP_ERR_TIMEOUT, out_report);
    }
    if (!nav->imu_fresh || nav->health.state == VP_NAV_STATE_FAULT) {
        return abort_landing(ctx, VP_LAND_ERR_IMU_FAULT, VP_ERR_STATE, out_report);
    }
    if (!nav->attitude_healthy) {
        return abort_landing(ctx, VP_LAND_ERR_ATTITUDE_FAULT, VP_ERR_STATE, out_report);
    }
    if (!nav->alt_valid || (ctx->config.require_baro_fresh && !nav->baro_fresh)) {
        return abort_landing(ctx, VP_LAND_ERR_ALT_INVALID, VP_ERR_STATE, out_report);
    }

    float dt_s = 0.0f;
    if (!ctx->has_last_step) {
        ctx->has_last_step = true;
        ctx->last_step_us = now_us;
    } else {
        uint32_t diff_us = now_us - ctx->last_step_us;
        if (diff_us >= VP_HALF_U32_RANGE || diff_us > (ctx->config.max_step_dt_ms * 1000U)) {
            return abort_landing(ctx, VP_LAND_ERR_DT_JUMP, VP_ERR_TIMEOUT, out_report);
        }
        dt_s = (float)diff_us * 1.0e-6f;
        ctx->last_step_us = now_us;
    }

    uint32_t state_ms = 0U;
    if (!elapsed_ms_u32(now_us, ctx->state_enter_us, &state_ms)) {
        return abort_landing(ctx, VP_LAND_ERR_DT_JUMP, VP_ERR_TIMEOUT, out_report);
    }
    ctx->report.state_elapsed_ms = state_ms;

    if (ctx->state == VP_LAND_ALIGN_HOLD) {
        ctx->report.target_descent_mps = 0.0f;
        ctx->report.td_debounce_ms = 0U;

        bool horiz_settled = true;
        if (nav_gnss_pos_usable(nav)) {
            float hspd = sqrtf((nav->vel_ned_mps[0] * nav->vel_ned_mps[0]) +
                               (nav->vel_ned_mps[1] * nav->vel_ned_mps[1]));
            horiz_settled = (hspd <= ctx->config.align_max_horiz_vel_mps);
        }

        if (state_ms >= ctx->config.align_hold_ms &&
            (horiz_settled || state_ms >= (ctx->config.align_hold_ms * 2U))) {
            ctx->state = (nav->altitude_m > ctx->config.slow_down_alt_m)
                             ? VP_LAND_FAST_DESCENT
                             : VP_LAND_FINAL_APPROACH;
            ctx->state_enter_us = now_us;
            ctx->report.state_elapsed_ms = 0U;
            ctx->report.target_descent_mps = (ctx->state == VP_LAND_FAST_DESCENT)
                                                 ? ctx->config.fast_descent_mps
                                                 : ctx->config.final_descent_mps;
        }
    } else if (ctx->state == VP_LAND_FAST_DESCENT) {
        ctx->report.target_descent_mps = ctx->config.fast_descent_mps;
        ctx->report.td_debounce_ms = 0U;

        ctx->cmd_alt_m -= ctx->config.fast_descent_mps * dt_s;
        float leash_floor = nav->altitude_m - VP_LAND_FAST_LEASH_M;
        if (ctx->cmd_alt_m < leash_floor) {
            ctx->cmd_alt_m = leash_floor;
        }
        if (ctx->cmd_alt_m < ctx->config.min_alt_pushdown_m) {
            ctx->cmd_alt_m = ctx->config.min_alt_pushdown_m;
        }

        if (nav->altitude_m <= ctx->config.slow_down_alt_m) {
            ctx->state = VP_LAND_FINAL_APPROACH;
            ctx->state_enter_us = now_us;
            ctx->report.state_elapsed_ms = 0U;
            ctx->report.target_descent_mps = ctx->config.final_descent_mps;
        }
    } else if (ctx->state == VP_LAND_FINAL_APPROACH || ctx->state == VP_LAND_TOUCHDOWN_CONFIRM) {
        ctx->report.target_descent_mps = ctx->config.final_descent_mps;
        ctx->cmd_alt_m -= ctx->config.final_descent_mps * dt_s;
        if (ctx->cmd_alt_m < ctx->config.min_alt_pushdown_m) {
            ctx->cmd_alt_m = ctx->config.min_alt_pushdown_m;
        }

        if (touchdown_criteria_met(ctx, nav, alt_ctl_out)) {
            if (safety->producers_locked && ctx->has_land_handle) {
                vp_touchdown_evidence_t td_ev;
                memset(&td_ev, 0, sizeof(td_ev));
                td_ev.timestamp_us = now_us;
                td_ev.valid = true;
                td_ev.baro_channel_ok = nav->baro_fresh || nav->alt_valid;
                td_ev.baro_td_met = (nav->altitude_m <= ctx->config.td_max_alt_m);
                td_ev.imu_quiet_ok = nav->imu_fresh && (fabsf(nav->vertical_vel_mps) <= ctx->config.td_max_vvel_mps);
                td_ev.thrust_floor_ok = (alt_ctl_out != NULL && alt_ctl_out->thrust.valid &&
                                         alt_ctl_out->thrust.norm <= ctx->config.td_max_thrust_norm);
                td_ev.agl_valid = ctx->agl_valid;
                td_ev.agl_timestamp_us = ctx->agl_timestamp_us;
                td_ev.agl_m = ctx->agl_m;
                td_ev.agl_quality = ctx->agl_quality;
                td_ev.contact_state = ctx->contact_state;
                td_ev.producer_contradiction = false;
                (void)vp_safety_submit_touchdown_evidence(safety, now_us, &ctx->land_handle, &td_ev);
            }
            if (ctx->state == VP_LAND_FINAL_APPROACH) {
                ctx->state = VP_LAND_TOUCHDOWN_CONFIRM;
                ctx->state_enter_us = now_us;
                ctx->td_start_us = now_us;
                ctx->td_timing_active = true;
                ctx->report.state_elapsed_ms = 0U;
                ctx->report.td_debounce_ms = 0U;
            } else {
                uint32_t td_ms = 0U;
                if (!ctx->td_timing_active || !elapsed_ms_u32(now_us, ctx->td_start_us, &td_ms)) {
                    ctx->td_start_us = now_us;
                    ctx->td_timing_active = true;
                    td_ms = 0U;
                }
                ctx->report.td_debounce_ms = td_ms;
                if (td_ms >= ctx->config.td_confirm_ms) {
                    ctx->state = VP_LAND_COMPLETE;
                    ctx->state_enter_us = now_us;
                    ctx->td_timing_active = false;
                    ctx->report.target_descent_mps = 0.0f;
                    ctx->report.state_elapsed_ms = 0U;
                    ctx->report.setpoint_valid = false;
                    ctx->report.horiz_hold_active = false;
                    clear_outer_setpoint(&ctx->report.outer_sp);
                    /* AUD-03: Submit validated AGL evidence through SH1 producer when locked */
                    if (safety->producers_locked && ctx->has_land_handle) {
                        vp_touchdown_evidence_t td_ev;
                        memset(&td_ev, 0, sizeof(td_ev));
                        td_ev.timestamp_us = now_us;
                        td_ev.valid = true;
                        td_ev.baro_channel_ok = nav->baro_fresh || nav->alt_valid;
                        td_ev.baro_td_met = (nav->altitude_m <= ctx->config.td_max_alt_m);
                        td_ev.imu_quiet_ok = nav->imu_fresh && (fabsf(nav->vertical_vel_mps) <= ctx->config.td_max_vvel_mps);
                        td_ev.thrust_floor_ok = (alt_ctl_out != NULL && alt_ctl_out->thrust.valid &&
                                                 alt_ctl_out->thrust.norm <= ctx->config.td_max_thrust_norm);
                        td_ev.agl_valid = ctx->agl_valid;
                        td_ev.agl_timestamp_us = ctx->agl_timestamp_us;
                        td_ev.agl_m = ctx->agl_m;
                        td_ev.agl_quality = ctx->agl_quality;
                        td_ev.contact_state = ctx->contact_state;
                        td_ev.producer_contradiction = false;
                        (void)vp_safety_submit_touchdown_evidence(safety, now_us, &ctx->land_handle, &td_ev);
                    }
                    /* P62-SA-01: Removed unlocked desktop-SIL vp_safety_set_landed() bypass. */
                    sync_report_basics(ctx);
                    if (out_report != NULL) {
                        *out_report = ctx->report;
                    }
                    return VP_OK;
                }
            }
        } else {
            ctx->td_timing_active = false;
            ctx->report.td_debounce_ms = 0U;
            if (ctx->state == VP_LAND_TOUCHDOWN_CONFIRM) {
                ctx->state = VP_LAND_FINAL_APPROACH;
                ctx->state_enter_us = now_us;
                ctx->report.state_elapsed_ms = 0U;
            }
        }
    }

    populate_active_setpoint(ctx, nav);
    sync_report_basics(ctx);
    if (out_report != NULL) {
        *out_report = ctx->report;
    }
    return VP_OK;
}
