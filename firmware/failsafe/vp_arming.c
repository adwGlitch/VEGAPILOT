#include "vp_arming.h"
#include "vp_hal.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define VP_HALF_U32_RANGE 0x80000000U
#define VP_TOKEN_SEED     0x56504831U /* "VPH1" non-cryptographic software tag base */

bool vp_safety_timestamp_fresh(uint32_t now_us, uint32_t sample_us, uint32_t max_age_ms) {
    uint32_t forward_age = now_us - sample_us;
    if (forward_age < VP_HALF_U32_RANGE) {
        return forward_age <= (max_age_ms * 1000U);
    }

    /* Sample appears ahead of now_us within modular half-range: permit bounded skew only */
    uint32_t future_lead = sample_us - now_us;
    if (future_lead > 0U && future_lead < VP_HALF_U32_RANGE) {
        return future_lead <= VP_MAX_FUTURE_TIMESTAMP_US;
    }

    return false;
}

static bool elapsed_ge_ms(uint32_t now_us, uint32_t start_us, uint32_t threshold_ms) {
    uint32_t diff = now_us - start_us;
    if (diff >= VP_HALF_U32_RANGE) {
        return false;
    }
    return diff >= (threshold_ms * 1000U);
}

static bool handle_valid_for_role(
    const vp_safety_ctx_t *ctx,
    const vp_evidence_handle_t *handle,
    vp_evidence_role_t role
) {
    if (ctx == NULL || handle == NULL || !handle->registered) {
        return false;
    }
    if ((uint32_t)role >= (uint32_t)VP_EVID_ROLE_COUNT) {
        return false;
    }
    if (!ctx->producer_bound[role] || handle->role != (uint8_t)role) {
        return false;
    }
    return (handle->token != 0U && handle->token == ctx->producer_tokens[role]);
}

static bool imu_sample_healthy(uint32_t now_us, const vp_imu_sample_t *imu) {
    if (imu == NULL || !imu->valid) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, imu->timestamp_us, VP_IMU_TIMEOUT_MS)) {
        return false;
    }
    for (uint32_t i = 0U; i < 3U; ++i) {
        if (!isfinite(imu->accel_mps2[i]) || !isfinite(imu->gyro_rps[i])) {
            return false;
        }
    }
    return true;
}

static bool battery_sample_healthy(uint32_t now_us, const vp_battery_sample_t *batt) {
    if (batt == NULL || !batt->valid) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, batt->timestamp_us, VP_BATTERY_TIMEOUT_MS)) {
        return false;
    }
    if (!isfinite(batt->voltage_v) || batt->voltage_v <= 0.0f ||
        !isfinite(batt->current_a) || !isfinite(batt->remaining_pct)) {
        return false;
    }
    return true;
}

static bool rc_sample_healthy(uint32_t now_us, const vp_rc_input_t *rc) {
    if (rc == NULL || !rc->link_ok) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, rc->timestamp_us, VP_RC_TIMEOUT_MS)) {
        return false;
    }
    if (!isfinite(rc->roll) || !isfinite(rc->pitch) ||
        !isfinite(rc->yaw) || !isfinite(rc->throttle)) {
        return false;
    }
    if (rc->throttle < -0.05f || rc->throttle > 1.05f) {
        return false;
    }
    return true;
}

static bool gnss_sample_healthy(uint32_t now_us, const vp_gnss_sample_t *gnss) {
    if (gnss == NULL || !gnss->valid) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, gnss->timestamp_us, VP_GNSS_TIMEOUT_MS)) {
        return false;
    }
    if (!isfinite(gnss->lat_deg) || !isfinite(gnss->lon_deg) || !isfinite(gnss->alt_m)) {
        return false;
    }
    if (gnss->fix_type < 3U || gnss->satellites < VP_GNSS_MIN_SATS ||
        !isfinite(gnss->hdop) || gnss->hdop <= 0.0f || gnss->hdop > VP_GNSS_MAX_HDOP) {
        return false;
    }
    return true;
}

static bool attitude_sample_healthy(uint32_t now_us, const vp_attitude_t *att) {
    if (att == NULL || !att->valid) {
        return false;
    }
    if (!vp_safety_timestamp_fresh(now_us, att->timestamp_us, VP_ATTITUDE_TIMEOUT_MS)) {
        return false;
    }
    if (!isfinite(att->roll_deg) || !isfinite(att->pitch_deg) || !isfinite(att->yaw_deg)) {
        return false;
    }
    return true;
}

static bool mode_requires_gnss(vp_flight_mode_t mode) {
    return (mode == VP_MODE_POS_HOLD || mode == VP_MODE_AUTO_MISSION || mode == VP_MODE_RTL);
}

static bool caps_valid_and_fresh(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (!ctx->has_caps || !ctx->last_caps.valid) {
        return false;
    }
    return vp_safety_timestamp_fresh(now_us, ctx->last_caps.timestamp_us, VP_CAPS_MAX_AGE_MS);
}

static bool rtl_gate_holds(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (!caps_valid_and_fresh(ctx, now_us)) {
        return false;
    }
    const vp_recovery_caps_t *c = &ctx->last_caps;
    return c->rtl_capable && c->home_valid && c->alt_ok && c->vvel_ok &&
           c->pos_vel_ok && c->gnss_fresh && !c->gnss_discont_exceeded &&
           c->batt_telem_valid && !c->batt_crit &&
           (c->batt_rtl_status == VP_BATT_ENERGY_SUFFICIENT) &&
           c->propulsion_capable;
}

static bool land_gate_holds_ignoring_batt_grace(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (!caps_valid_and_fresh(ctx, now_us)) {
        return false;
    }
    const vp_recovery_caps_t *c = &ctx->last_caps;
    return c->land_capable && c->alt_ok && c->vvel_ok && c->propulsion_capable &&
           (c->batt_land_status != VP_BATT_ENERGY_INSUFFICIENT);
}

static void update_debounce_timer(bool cond, uint32_t now_us, bool *active, uint32_t *start_us) {
    if (cond) {
        if (!(*active)) {
            *active = true;
            *start_us = now_us;
        }
    } else {
        *active = false;
        *start_us = 0U;
    }
}

static void clear_land_timers(vp_safety_ctx_t *ctx) {
    ctx->land_timing_active = false;
    ctx->land_elapsed_start_us = 0U;
    ctx->batt_unmon_land_active = false;
    ctx->batt_unmon_land_start_us = 0U;
    ctx->land_phase_latched = false;
}

static void evaluate_recovery_auth_locked(vp_safety_ctx_t *ctx, uint32_t now_us) {
    /*
     * Strict Rev 4 preconditions:
     * - Only in VP_ARM_FAILSAFE_ACTIVE
     * - Only when producers are bound & locked healthy
     * - Only when flight_state == VP_FLIGHT_AIRBORNE (UNKNOWN/LANDED -> NONE)
     * - Only when essential control health holds
     */
    if (ctx->arm_state != VP_ARM_FAILSAFE_ACTIVE ||
        !ctx->producers_locked || !ctx->producers_healthy ||
        ctx->flight_state != VP_FLIGHT_AIRBORNE ||
        !ctx->has_eval_time || ctx->last_eval_wdt_tripped ||
        !ctx->last_eval_imu_ok || !ctx->last_eval_att_ok ||
        (ctx->failsafe_flags & (VP_FS_WATCHDOG | VP_FS_IMU_FAULT |
                                VP_FS_ATTITUDE_FAULT | VP_FS_ATTITUDE_LIMIT)) != 0U) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        clear_land_timers(ctx);
        return;
    }

    if (!caps_valid_and_fresh(ctx, now_us)) {
        /* Fail-closed: revoke auth immediately, but DO NOT reset land/grace timers */
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        return;
    }

    const vp_recovery_caps_t *c = &ctx->last_caps;

    /* Confirmed insufficient energy or propulsion deficit: immediate fault, NO grace window */
    if (!c->propulsion_capable || c->batt_land_status == VP_BATT_ENERGY_INSUFFICIENT) {
        ctx->failsafe_flags |= VP_FS_PROPULSION_FAULT;
        ctx->latched_failsafes |= VP_FS_PROPULSION_FAULT;
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        clear_land_timers(ctx);
        return;
    }

    /* AUD-05: Never climb back into RTL once LAND phase has been latched */
    if (!ctx->land_phase_latched && ctx->recovery_auth != VP_REC_AUTH_LAND &&
        rtl_gate_holds(ctx, now_us) &&
        (ctx->failsafe_flags & VP_FS_LOW_BATT_CRIT) == 0U) {
        ctx->recovery_auth = VP_REC_AUTH_RTL;
        ctx->flight_mode = VP_MODE_RTL;
        clear_land_timers(ctx);
        return;
    }

    /* Check LAND eligibility (including bounded battery telemetry grace window) */
    if (land_gate_holds_ignoring_batt_grace(ctx, now_us)) {
        ctx->land_phase_latched = true;
        if (c->batt_land_status == VP_BATT_ENERGY_UNKNOWN || !c->batt_telem_valid) {
            ctx->failsafe_flags |= VP_FS_BATT_FAULT;
            ctx->latched_failsafes |= VP_FS_BATT_FAULT;
            if (!ctx->batt_unmon_land_active) {
                ctx->batt_unmon_land_active = true;
                ctx->batt_unmon_land_start_us = now_us;
            } else if (elapsed_ge_ms(now_us, ctx->batt_unmon_land_start_us, VP_BATT_UNMON_LAND_GRACE_MS)) {
                /* Grace expired -> revoke authorization (never authorize LAND indefinitely) */
                ctx->recovery_auth = VP_REC_AUTH_NONE;
                return;
            }
        } else {
            ctx->batt_unmon_land_active = false;
            ctx->batt_unmon_land_start_us = 0U;
        }

        ctx->recovery_auth = VP_REC_AUTH_LAND;
        ctx->flight_mode = VP_MODE_LAND;

        if (!ctx->land_timing_active) {
            ctx->land_timing_active = true;
            ctx->land_elapsed_start_us = now_us;
        } else if (elapsed_ge_ms(now_us, ctx->land_elapsed_start_us, VP_LAND_MAX_DURATION_MS)) {
            /*
             * VP_FS_LAND_TIMEOUT is a timeout fault flag ONLY — NOT an auth revocation
             * and NOT a touchdown. Do NOT auto-disarm or cut motors.
             */
            ctx->failsafe_flags |= VP_FS_LAND_TIMEOUT;
            ctx->latched_failsafes |= VP_FS_LAND_TIMEOUT;
        }
        return;
    }

    ctx->recovery_auth = VP_REC_AUTH_NONE;
    clear_land_timers(ctx);
}

void vp_safety_init(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->arm_state = VP_ARM_BOOT_INIT;
    ctx->flight_mode = VP_MODE_MANUAL_STABILIZE;
    ctx->recovery_auth = VP_REC_AUTH_NONE;
    /* Rev 4: Boot flight_state defaults strictly to UNKNOWN (never assumes LANDED) */
    ctx->flight_state = VP_FLIGHT_UNKNOWN;
    ctx->landed = false;
}

vp_status_t vp_safety_register_evidence_producer(
    vp_safety_ctx_t *ctx,
    vp_evidence_role_t role,
    vp_evidence_handle_t *out_handle
) {
    if (ctx == NULL || out_handle == NULL || (uint32_t)role >= (uint32_t)VP_EVID_ROLE_COUNT) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->producers_locked || ctx->producer_bound[role]) {
        vp_hal_critical_exit(key);
        return VP_ERR_STATE;
    }
    uint32_t tok = VP_TOKEN_SEED + ((uint32_t)role * 0x10203U) + 1U;
    ctx->producer_tokens[role] = tok;
    ctx->producer_bound[role] = true;
    out_handle->token = tok;
    out_handle->role = (uint8_t)role;
    out_handle->registered = true;
    vp_hal_critical_exit(key);
    return VP_OK;
}

vp_status_t vp_safety_lock_producers(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    bool all_bound = true;
    for (uint32_t i = 0U; i < (uint32_t)VP_EVID_ROLE_COUNT; ++i) {
        if (!ctx->producer_bound[i]) {
            all_bound = false;
            break;
        }
    }
    ctx->producers_locked = true;
    ctx->producers_healthy = all_bound;
    if (!all_bound) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
    }
    vp_hal_critical_exit(key);
    return all_bound ? VP_OK : VP_ERR_STATE;
}

void vp_safety_submit_recovery_caps(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_recovery_caps_t *caps
) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    /* AUD-08: Validate lock/health/role/token inside critical section */
    if (!ctx->producers_locked || !ctx->producers_healthy ||
        !handle_valid_for_role(ctx, handle, VP_EVID_ROLE_CAPS)) {
        vp_hal_critical_exit(key);
        return;
    }
    if (caps == NULL || !caps->valid ||
        !vp_safety_timestamp_fresh(now_us, caps->timestamp_us, VP_CAPS_MAX_AGE_MS)) {
        /* SH1-D1: Revoke auth immediately WITHOUT resetting land/grace timers */
        ctx->has_caps = false;
        memset(&ctx->last_caps, 0, sizeof(ctx->last_caps));
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        vp_hal_critical_exit(key);
        return;
    }
    ctx->last_caps = *caps;
    ctx->has_caps = true;
    evaluate_recovery_auth_locked(ctx, now_us);
    vp_hal_critical_exit(key);
}

void vp_safety_submit_liftoff_evidence(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_liftoff_evidence_t *ev
) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    /* AUD-08: Validate lock/health/role/token inside critical section */
    if (!ctx->producers_locked || !ctx->producers_healthy ||
        !handle_valid_for_role(ctx, handle, VP_EVID_ROLE_LIFTOFF)) {
        vp_hal_critical_exit(key);
        return;
    }
    if (ev == NULL || !ev->valid ||
        !vp_safety_timestamp_fresh(now_us, ev->timestamp_us, VP_LIFTOFF_EVIDENCE_MAX_AGE_MS)) {
        ctx->liftoff_timing_active = false;
        ctx->liftoff_debounce_start_us = 0U;
        vp_hal_critical_exit(key);
        return;
    }

    bool cond = (ctx->arm_state == VP_ARM_ARMED) &&
                (ev->alt_above_liftoff || ev->vvel_above_liftoff);
    if (!cond) {
        ctx->liftoff_timing_active = false;
        ctx->liftoff_debounce_start_us = 0U;
    } else if (!ctx->liftoff_timing_active) {
        ctx->liftoff_timing_active = true;
        ctx->liftoff_debounce_start_us = now_us;
    } else if (elapsed_ge_ms(now_us, ctx->liftoff_debounce_start_us, VP_LIFTOFF_CONFIRM_MS)) {
        /* Policy B: latch AIRBORNE until independently validated touchdown */
        ctx->flight_state = VP_FLIGHT_AIRBORNE;
        ctx->landed = false;
        ctx->td_timing_active = false;
        ctx->td_debounce_start_us = 0U;
    }
    vp_hal_critical_exit(key);
}

bool vp_safety_submit_touchdown_evidence(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_touchdown_evidence_t *ev
) {
    if (ctx == NULL) {
        return false;
    }
    uint32_t key = vp_hal_critical_enter();
    /* AUD-08: Validate lock/health/role/token inside critical section */
    if (!ctx->producers_locked || !ctx->producers_healthy ||
        !handle_valid_for_role(ctx, handle, VP_EVID_ROLE_LAND)) {
        vp_hal_critical_exit(key);
        return false;
    }
    ctx->td_contact_warning = false;
    /* SH1-D2: Do NOT clear td_contradiction_latched on every call — it remains latched */

    if (ev == NULL || !ev->valid ||
        !vp_safety_timestamp_fresh(now_us, ev->timestamp_us, VP_TD_EVIDENCE_MAX_AGE_MS)) {
        ctx->td_timing_active = false;
        ctx->td_debounce_start_us = 0U;
        vp_hal_critical_exit(key);
        return false;
    }

    /* Rev 4 9-row AGL touchdown truth table (identical for UNKNOWN->LANDED and AIRBORNE->LANDED) */
    bool agl_ok = ev->agl_valid &&
                  isfinite(ev->agl_m) && (ev->agl_m >= 0.0f) &&
                  isfinite(ev->agl_quality) && (ev->agl_quality >= VP_AGL_MIN_QUALITY) &&
                  vp_safety_timestamp_fresh(now_us, ev->agl_timestamp_us, VP_TD_EVIDENCE_MAX_AGE_MS);
    bool agl_td_met = agl_ok && (ev->agl_m <= VP_AGL_TD_MAX_M);
    bool baro_td_met = ev->baro_channel_ok && ev->baro_td_met;
    bool quiet_thrust = ev->imu_quiet_ok && ev->thrust_floor_ok;

    bool contradiction = ev->producer_contradiction ||
                         (baro_td_met && agl_ok && !agl_td_met) ||
                         (baro_td_met && quiet_thrust && agl_td_met && ev->contact_state == VP_CONTACT_VALID_OPEN) ||
                         (!baro_td_met && ev->contact_state == VP_CONTACT_VALID_CLOSED);

    if (ev->contact_state == VP_CONTACT_INVALID) {
        ctx->td_contact_warning = true;
    }

    if (contradiction) {
        ctx->td_contradiction_latched = true;
        ctx->td_timing_active = false;
        ctx->td_debounce_start_us = 0U;
        vp_hal_critical_exit(key);
        return false;
    }

    bool candidate_accepted = baro_td_met && quiet_thrust && agl_td_met &&
                              (ev->contact_state == VP_CONTACT_ABSENT ||
                               ev->contact_state == VP_CONTACT_VALID_CLOSED ||
                               ev->contact_state == VP_CONTACT_INVALID);

    if (!candidate_accepted) {
        ctx->td_timing_active = false;
        ctx->td_debounce_start_us = 0U;
        vp_hal_critical_exit(key);
        return false;
    }

    if (!ctx->td_timing_active) {
        ctx->td_timing_active = true;
        ctx->td_debounce_start_us = now_us;
        vp_hal_critical_exit(key);
        return false;
    }

    bool confirmed = elapsed_ge_ms(now_us, ctx->td_debounce_start_us, VP_TD_CONFIRM_MS);
    if (confirmed) {
        ctx->flight_state = VP_FLIGHT_LANDED;
        ctx->landed = true;
        ctx->td_contradiction_latched = false;
        ctx->liftoff_timing_active = false;
        ctx->liftoff_debounce_start_us = 0U;
        ctx->td_timing_active = false;
        ctx->td_debounce_start_us = 0U;
        clear_land_timers(ctx);
        if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
            ctx->recovery_auth = VP_REC_AUTH_NONE;
            ctx->arm_state = (ctx->prearm_mask == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
        }
    }
    vp_hal_critical_exit(key);
    return confirmed;
}

void vp_safety_fast_check(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_rc_input_t *rc,
    const vp_attitude_t *att,
    bool watchdog_tripped
) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    ctx->has_eval_time = true;
    ctx->last_eval_us = now_us;
    ctx->last_eval_imu_ok = imu_sample_healthy(now_us, imu);
    ctx->last_eval_rc_ok = rc_sample_healthy(now_us, rc);
    ctx->last_eval_att_ok = attitude_sample_healthy(now_us, att);
    ctx->last_eval_wdt_tripped = watchdog_tripped;

    if (ctx->arm_state != VP_ARM_ARMED && ctx->arm_state != VP_ARM_FAILSAFE_ACTIVE) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        vp_hal_critical_exit(key);
        return;
    }

    uint32_t fast_fs = VP_FS_NONE;
    if (!ctx->last_eval_imu_ok) {
        fast_fs |= VP_FS_IMU_FAULT;
    }
    if (!ctx->last_eval_att_ok) {
        fast_fs |= VP_FS_ATTITUDE_FAULT;
    } else if (fabsf(att->roll_deg) > VP_MAX_SAFE_TILT_DEG ||
               fabsf(att->pitch_deg) > VP_MAX_SAFE_TILT_DEG) {
        fast_fs |= VP_FS_ATTITUDE_LIMIT;
    }
    if (!ctx->last_eval_rc_ok) {
        fast_fs |= VP_FS_RC_LOSS;
    }
    if (watchdog_tripped) {
        fast_fs |= VP_FS_WATCHDOG;
    }

    if (fast_fs != VP_FS_NONE) {
        ctx->failsafe_flags |= fast_fs;
        ctx->latched_failsafes |= fast_fs;

        if ((fast_fs & (VP_FS_WATCHDOG | VP_FS_ATTITUDE_LIMIT | VP_FS_IMU_FAULT | VP_FS_ATTITUDE_FAULT)) != 0U) {
            ctx->arm_state = VP_ARM_EMERGENCY_STOP;
            ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
            ctx->recovery_auth = VP_REC_AUTH_NONE;
            clear_land_timers(ctx);
            vp_hal_critical_exit(key);
            return;
        }

        if ((fast_fs & VP_FS_RC_LOSS) != 0U && ctx->arm_state == VP_ARM_ARMED) {
            ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
            ctx->flight_mode = VP_MODE_LAND;
            evaluate_recovery_auth_locked(ctx, now_us);
            vp_hal_critical_exit(key);
            return;
        }
    }

    if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
        evaluate_recovery_auth_locked(ctx, now_us);
    }
    vp_hal_critical_exit(key);
}

void vp_safety_update(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_battery_sample_t *batt,
    const vp_rc_input_t *rc,
    const vp_gnss_sample_t *gnss,
    const vp_attitude_t *att,
    bool watchdog_tripped
) {
    if (ctx == NULL) {
        return;
    }

    uint32_t key = vp_hal_critical_enter();
    uint32_t fs = VP_FS_NONE;
    uint32_t prearm = 0U;

    bool imu_ok = imu_sample_healthy(now_us, imu);
    if (imu_ok) {
        prearm |= VP_PREARM_IMU_OK;
    } else {
        fs |= VP_FS_IMU_FAULT;
    }

    bool batt_ok = battery_sample_healthy(now_us, batt);
    if (batt_ok) {
        if (batt->voltage_v >= VP_BATT_ARM_MIN_V) {
            prearm |= VP_PREARM_BATT_OK;
        }
        if (batt->voltage_v < VP_BATT_CRIT_V) {
            fs |= (VP_FS_LOW_BATT_WARN | VP_FS_LOW_BATT_CRIT);
        } else if (batt->voltage_v < VP_BATT_WARN_V) {
            fs |= VP_FS_LOW_BATT_WARN;
        }
    } else {
        fs |= VP_FS_BATT_FAULT;
    }

    bool rc_ok = rc_sample_healthy(now_us, rc);
    if (rc_ok) {
        prearm |= VP_PREARM_RC_OK;
        if (rc->throttle <= VP_THROTTLE_ARM_MAX) {
            prearm |= VP_PREARM_THROTTLE_OK;
        }
    } else {
        fs |= VP_FS_RC_LOSS;
    }

    bool gcs_ok = !ctx->gcs_link_seen ||
                  vp_safety_timestamp_fresh(now_us, ctx->last_gcs_heartbeat_us, VP_GCS_TIMEOUT_MS);
    if (!gcs_ok) {
        fs |= VP_FS_GCS_LOSS;
    }

    bool gnss_ok = gnss_sample_healthy(now_us, gnss);
    if (!gnss_ok) {
        fs |= VP_FS_GNSS_LOSS;
    }

    bool att_ok = attitude_sample_healthy(now_us, att);
    if (att_ok) {
        prearm |= VP_PREARM_ATT_OK;
        if (fabsf(att->roll_deg) > VP_MAX_SAFE_TILT_DEG ||
            fabsf(att->pitch_deg) > VP_MAX_SAFE_TILT_DEG) {
            fs |= VP_FS_ATTITUDE_LIMIT;
        }
    } else {
        fs |= VP_FS_ATTITUDE_FAULT;
    }

    if (!watchdog_tripped) {
        prearm |= VP_PREARM_WDT_OK;
    } else {
        fs |= VP_FS_WATCHDOG;
    }

    /* Preserve sticky critical flags when SH1 producers are locked or while airborne/recovering */
    uint32_t sticky = (ctx->producers_locked ||
                       ctx->arm_state == VP_ARM_ARMED ||
                       ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE)
                          ? (ctx->failsafe_flags &
                             (VP_FS_LOW_BATT_CRIT | VP_FS_PROPULSION_FAULT | VP_FS_LAND_TIMEOUT))
                          : 0U;
    fs |= sticky;

    uint32_t blocking_fs = fs & (VP_FS_LOW_BATT_CRIT | VP_FS_BATT_FAULT | VP_FS_RC_LOSS |
                                 VP_FS_IMU_FAULT | VP_FS_ATTITUDE_FAULT |
                                 VP_FS_ATTITUDE_LIMIT | VP_FS_WATCHDOG |
                                 VP_FS_MISSION_ABORT | VP_FS_PROPULSION_FAULT);
    if (blocking_fs == 0U) {
        prearm |= VP_PREARM_NO_FS_OK;
    }

    /* Update evaluation snapshot & F-02 recoverable fault-clear debounce timers */
    ctx->has_eval_time = true;
    ctx->last_eval_us = now_us;
    ctx->last_eval_imu_ok = imu_ok;
    ctx->last_eval_att_ok = att_ok;
    ctx->last_eval_batt_ok = batt_ok && (fs & VP_FS_LOW_BATT_CRIT) == 0U;
    ctx->last_eval_rc_ok = rc_ok;
    ctx->last_eval_gnss_ok = gnss_ok;
    ctx->last_eval_wdt_tripped = watchdog_tripped;

    update_debounce_timer(rc_ok, now_us, &ctx->rc_ok_timing_active, &ctx->rc_ok_start_us);
    update_debounce_timer(batt_ok && (fs & VP_FS_LOW_BATT_CRIT) == 0U, now_us, &ctx->batt_ok_timing_active, &ctx->batt_ok_start_us);
    update_debounce_timer(gnss_ok, now_us, &ctx->gnss_ok_timing_active, &ctx->gnss_ok_start_us);
    update_debounce_timer(gcs_ok, now_us, &ctx->gcs_ok_timing_active, &ctx->gcs_ok_start_us);

    ctx->prearm_mask = prearm;
    ctx->failsafe_flags = fs;
    ctx->latched_failsafes |= fs;

    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        clear_land_timers(ctx);
        vp_hal_critical_exit(key);
        return;
    }

    if (ctx->arm_state == VP_ARM_BOOT_INIT || ctx->arm_state == VP_ARM_PREARM_FAIL ||
        ctx->arm_state == VP_ARM_DISARMED) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        clear_land_timers(ctx);
        ctx->arm_state = (prearm == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
        vp_hal_critical_exit(key);
        return;
    }

    if (ctx->arm_state == VP_ARM_ARMED || ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
        if ((fs & (VP_FS_WATCHDOG | VP_FS_ATTITUDE_LIMIT | VP_FS_IMU_FAULT | VP_FS_ATTITUDE_FAULT)) != 0U) {
            ctx->arm_state = VP_ARM_EMERGENCY_STOP;
            ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
            ctx->recovery_auth = VP_REC_AUTH_NONE;
            clear_land_timers(ctx);
            vp_hal_critical_exit(key);
            return;
        }

        if ((fs & (VP_FS_LOW_BATT_CRIT | VP_FS_BATT_FAULT | VP_FS_RC_LOSS | VP_FS_GCS_LOSS)) != 0U) {
            ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
            ctx->flight_mode = gnss_ok ? VP_MODE_RTL : VP_MODE_LAND;
        }

        if (!gnss_ok && mode_requires_gnss(ctx->flight_mode)) {
            ctx->arm_state = VP_ARM_FAILSAFE_ACTIVE;
            ctx->flight_mode = VP_MODE_LAND;
        }

        if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
            /* Never auto-disarm when flight_state is UNKNOWN or AIRBORNE */
            if (ctx->flight_state == VP_FLIGHT_LANDED && ctx->landed &&
                (ctx->flight_mode == VP_MODE_LAND || ctx->flight_mode == VP_MODE_RTL)) {
                ctx->recovery_auth = VP_REC_AUTH_NONE;
                clear_land_timers(ctx);
                ctx->failsafe_flags &= ~(uint32_t)(VP_FS_LOW_BATT_CRIT | VP_FS_PROPULSION_FAULT | VP_FS_LAND_TIMEOUT);
                ctx->arm_state = (prearm == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
            } else {
                evaluate_recovery_auth_locked(ctx, now_us);
            }
        }
    }
    vp_hal_critical_exit(key);
}

vp_status_t vp_safety_request_arm(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->arm_state != VP_ARM_DISARMED || ctx->prearm_mask != VP_PREARM_ALL_OK) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    /* When SH1 producers are locked, require validated LANDED state before arming */
    if (ctx->producers_locked && ctx->flight_state != VP_FLIGHT_LANDED) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    if (mode_requires_gnss(ctx->flight_mode) && (ctx->failsafe_flags & VP_FS_GNSS_LOSS) != 0U) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->arm_state = VP_ARM_ARMED;
    ctx->recovery_auth = VP_REC_AUTH_NONE;
    vp_hal_critical_exit(key);
    return VP_OK;
}

vp_status_t vp_safety_request_disarm(vp_safety_ctx_t *ctx, bool force_emergency) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
        vp_hal_critical_exit(key);
        return VP_OK;
    }
    bool grounded = ctx->producers_locked
                        ? (ctx->flight_state == VP_FLIGHT_LANDED)
                        : (ctx->landed || ctx->flight_state == VP_FLIGHT_UNKNOWN);
    if (!grounded && !force_emergency) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    /* Policy B: emergency disarm forces 1000 us / NONE but PRESERVES flight_state */
    ctx->recovery_auth = VP_REC_AUTH_NONE;
    clear_land_timers(ctx);
    if (grounded) {
        ctx->failsafe_flags &= ~(uint32_t)(VP_FS_LOW_BATT_CRIT | VP_FS_PROPULSION_FAULT | VP_FS_LAND_TIMEOUT);
    }
    ctx->arm_state = (ctx->prearm_mask == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
    vp_hal_critical_exit(key);
    return VP_OK;
}

bool vp_safety_can_exit_failsafe_to_armed_at(
    const vp_safety_ctx_t *ctx,
    uint32_t now_us,
    vp_flight_mode_t requested_mode
) {
    if (ctx == NULL || ctx->arm_state != VP_ARM_FAILSAFE_ACTIVE || !ctx->has_eval_time) {
        return false;
    }
    /* Verify evaluation time is fresh (wraparound-safe) */
    if (!vp_safety_timestamp_fresh(now_us, ctx->last_eval_us, VP_CAPS_MAX_AGE_MS)) {
        return false;
    }
    /* Never exit on latched critical or E-STOP faults */
    if (ctx->last_eval_wdt_tripped || !ctx->last_eval_imu_ok || !ctx->last_eval_att_ok ||
        (ctx->failsafe_flags & (VP_FS_IMU_FAULT | VP_FS_ATTITUDE_FAULT | VP_FS_ATTITUDE_LIMIT |
                                VP_FS_WATCHDOG | VP_FS_MISSION_ABORT | VP_FS_LOW_BATT_CRIT |
                                VP_FS_PROPULSION_FAULT)) != 0U) {
        return false;
    }
    /* Require continuous healthy debounce on battery & RC */
    if (!ctx->batt_ok_timing_active ||
        !elapsed_ge_ms(now_us, ctx->batt_ok_start_us, VP_FAULT_CLEAR_CONFIRM_MS)) {
        return false;
    }
    if (requested_mode == VP_MODE_MANUAL_STABILIZE || requested_mode == VP_MODE_ALT_HOLD) {
        if (!ctx->rc_ok_timing_active ||
            !elapsed_ge_ms(now_us, ctx->rc_ok_start_us, VP_FAULT_CLEAR_CONFIRM_MS)) {
            return false;
        }
        return true;
    }
    if (mode_requires_gnss(requested_mode)) {
        if (!ctx->rc_ok_timing_active ||
            !elapsed_ge_ms(now_us, ctx->rc_ok_start_us, VP_FAULT_CLEAR_CONFIRM_MS)) {
            return false;
        }
        if (!ctx->gnss_ok_timing_active ||
            !elapsed_ge_ms(now_us, ctx->gnss_ok_start_us, VP_FAULT_CLEAR_CONFIRM_MS)) {
            return false;
        }
        return true;
    }
    /* Requesting LAND in FAILSAFE_ACTIVE never exits FAILSAFE_ACTIVE */
    return false;
}

vp_status_t vp_safety_request_recovery_land_handoff(vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->arm_state != VP_ARM_FAILSAFE_ACTIVE ||
        (ctx->recovery_auth != VP_REC_AUTH_RTL && ctx->recovery_auth != VP_REC_AUTH_LAND)) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    /* AUD-01 & AUD-05: Atomically latch LAND phase and re-evaluate strictly under LAND gate */
    ctx->land_phase_latched = true;
    ctx->flight_mode = VP_MODE_LAND;
    if (ctx->recovery_auth == VP_REC_AUTH_RTL) {
        ctx->recovery_auth = VP_REC_AUTH_NONE;
    }
    evaluate_recovery_auth_locked(ctx, now_us);
    vp_status_t st = (ctx->recovery_auth == VP_REC_AUTH_LAND) ? VP_OK : VP_ERR_SAFETY_LOCK;
    vp_hal_critical_exit(key);
    return st;
}

vp_status_t vp_safety_request_mode_at(vp_safety_ctx_t *ctx, uint32_t now_us, vp_flight_mode_t requested_mode) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->arm_state == VP_ARM_EMERGENCY_STOP) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    if (requested_mode == VP_MODE_EMERGENCY_STOP) {
        vp_hal_critical_exit(key);
        vp_safety_trigger_emergency_stop(ctx, VP_FS_MISSION_ABORT);
        return VP_OK;
    }
    if (mode_requires_gnss(requested_mode) && (ctx->failsafe_flags & VP_FS_GNSS_LOSS) != 0U) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }

    if (ctx->arm_state == VP_ARM_FAILSAFE_ACTIVE) {
        if (ctx->producers_locked) {
            /* AUD-06: Use explicit caller now_us (never stale ctx->last_eval_us) */
            if (!vp_safety_can_exit_failsafe_to_armed_at(ctx, now_us, requested_mode)) {
                vp_hal_critical_exit(key);
                return VP_ERR_SAFETY_LOCK;
            }
            ctx->flight_mode = requested_mode;
            ctx->arm_state = VP_ARM_ARMED;
            ctx->recovery_auth = VP_REC_AUTH_NONE;
            clear_land_timers(ctx);
            vp_hal_critical_exit(key);
            return VP_OK;
        }

        /* Legacy M1 behavior (when SH1 producers are NOT locked) */
        ctx->flight_mode = requested_mode;
        if (requested_mode == VP_MODE_MANUAL_STABILIZE || requested_mode == VP_MODE_ALT_HOLD ||
            requested_mode == VP_MODE_LAND) {
            ctx->arm_state = VP_ARM_ARMED;
        }
        vp_hal_critical_exit(key);
        return VP_OK;
    }

    ctx->flight_mode = requested_mode;
    vp_hal_critical_exit(key);
    return VP_OK;
}

vp_status_t vp_safety_request_mode(vp_safety_ctx_t *ctx, vp_flight_mode_t requested_mode) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    /* AUD-06: Use real monotonic clock (vp_hal_micros()) when available, avoiding stale last_eval_us */
    uint32_t now_us = ctx->producers_locked ? vp_hal_micros() : ctx->last_eval_us;
    return vp_safety_request_mode_at(ctx, now_us, requested_mode);
}

void vp_safety_trigger_emergency_stop(vp_safety_ctx_t *ctx, uint32_t reason_flag) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    ctx->failsafe_flags |= reason_flag;
    ctx->latched_failsafes |= reason_flag;
    ctx->arm_state = VP_ARM_EMERGENCY_STOP;
    ctx->flight_mode = VP_MODE_EMERGENCY_STOP;
    ctx->recovery_auth = VP_REC_AUTH_NONE;
    clear_land_timers(ctx);
    vp_hal_critical_exit(key);
}

vp_status_t vp_safety_clear_emergency_stop(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (ctx->arm_state != VP_ARM_EMERGENCY_STOP) {
        vp_hal_critical_exit(key);
        return VP_ERR_STATE;
    }
    bool grounded = ctx->producers_locked ? (ctx->flight_state == VP_FLIGHT_LANDED) : ctx->landed;
    if (!grounded) {
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    ctx->latched_failsafes = VP_FS_NONE;
    ctx->failsafe_flags &= ~(uint32_t)(VP_FS_LOW_BATT_CRIT | VP_FS_PROPULSION_FAULT | VP_FS_LAND_TIMEOUT);
    ctx->flight_mode = VP_MODE_MANUAL_STABILIZE;
    ctx->recovery_auth = VP_REC_AUTH_NONE;
    clear_land_timers(ctx);
    ctx->arm_state = (ctx->prearm_mask == VP_PREARM_ALL_OK) ? VP_ARM_DISARMED : VP_ARM_PREARM_FAIL;
    vp_hal_critical_exit(key);
    return VP_OK;
}

void vp_safety_notify_gcs_heartbeat(vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    ctx->gcs_link_seen = true;
    ctx->last_gcs_heartbeat_us = now_us;
    vp_hal_critical_exit(key);
}

bool vp_safety_normal_motors_allowed(const vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return false;
    }
    /* Recovery authorization NEVER grants normal authorization */
    return (ctx->arm_state == VP_ARM_ARMED);
}

bool vp_safety_recovery_motors_allowed_at(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (ctx == NULL || !ctx->has_eval_time || !ctx->producers_locked || !ctx->producers_healthy) {
        return false;
    }
    if (ctx->arm_state != VP_ARM_FAILSAFE_ACTIVE ||
        ctx->flight_state != VP_FLIGHT_AIRBORNE ||
        ctx->recovery_auth == VP_REC_AUTH_NONE) {
        return false;
    }
    if (ctx->last_eval_wdt_tripped || !ctx->last_eval_imu_ok || !ctx->last_eval_att_ok) {
        return false;
    }
    if (!caps_valid_and_fresh(ctx, now_us)) {
        return false;
    }
    if (ctx->recovery_auth == VP_REC_AUTH_RTL) {
        return rtl_gate_holds(ctx, now_us) && (ctx->failsafe_flags & VP_FS_LOW_BATT_CRIT) == 0U;
    }
    if (ctx->recovery_auth == VP_REC_AUTH_LAND) {
        if (!land_gate_holds_ignoring_batt_grace(ctx, now_us)) {
            return false;
        }
        if (ctx->batt_unmon_land_active &&
            elapsed_ge_ms(now_us, ctx->batt_unmon_land_start_us, VP_BATT_UNMON_LAND_GRACE_MS)) {
            return false;
        }
        return true;
    }
    return false;
}

bool vp_safety_recovery_motors_allowed(const vp_safety_ctx_t *ctx) {
    if (ctx == NULL || !ctx->has_eval_time) {
        return false;
    }
    /* P62-SA-02: Evaluate freshness & battery grace against live monotonic clock, not stale last_eval_us. */
    return vp_safety_recovery_motors_allowed_at(ctx, vp_hal_micros());
}

bool vp_safety_rtl_authorized_at(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (ctx == NULL) {
        return false;
    }
    if (vp_safety_normal_motors_allowed(ctx)) {
        return true;
    }
    return (ctx->recovery_auth == VP_REC_AUTH_RTL) &&
           vp_safety_recovery_motors_allowed_at(ctx, now_us);
}

bool vp_safety_land_authorized_at(const vp_safety_ctx_t *ctx, uint32_t now_us) {
    if (ctx == NULL) {
        return false;
    }
    if (vp_safety_normal_motors_allowed(ctx)) {
        return true;
    }
    return (ctx->recovery_auth == VP_REC_AUTH_LAND) &&
           vp_safety_recovery_motors_allowed_at(ctx, now_us);
}

void vp_safety_clear_td_contradiction(vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    ctx->td_contradiction_latched = false;
    vp_hal_critical_exit(key);
}

bool vp_safety_motors_allowed(const vp_safety_ctx_t *ctx) {
    if (ctx == NULL) {
        return false;
    }
    return vp_safety_normal_motors_allowed(ctx) || vp_safety_recovery_motors_allowed(ctx);
}

#ifdef VEGAPILOT_DESKTOP_SIL
void vp_safety_set_landed(vp_safety_ctx_t *ctx, bool landed) {
    if (ctx == NULL) {
        return;
    }
    uint32_t key = vp_hal_critical_enter();
    ctx->landed = landed;
    ctx->flight_state = landed ? VP_FLIGHT_LANDED : VP_FLIGHT_AIRBORNE;
    vp_hal_critical_exit(key);
}
#endif
