#ifndef VP_LAND_H
#define VP_LAND_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_alt_ctl.h"
#include "vp_arming.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_types.h"

typedef enum {
    VP_LAND_IDLE = 0,
    VP_LAND_ALIGN_HOLD = 1,
    VP_LAND_FAST_DESCENT = 2,
    VP_LAND_FINAL_APPROACH = 3,
    VP_LAND_TOUCHDOWN_CONFIRM = 4,
    VP_LAND_COMPLETE = 5,
    VP_LAND_ABORTED = 6
} vp_land_state_t;

typedef enum {
    VP_LAND_ERR_NONE = 0,
    VP_LAND_ERR_NULL_ARG = 1,
    VP_LAND_ERR_UNINIT = 2,
    VP_LAND_ERR_BAD_CONFIG = 3,
    VP_LAND_ERR_SAFETY_LOCK = 4,
    VP_LAND_ERR_NAV_TIMEOUT = 5,
    VP_LAND_ERR_IMU_FAULT = 6,
    VP_LAND_ERR_ATTITUDE_FAULT = 7,
    VP_LAND_ERR_ALT_INVALID = 8,
    VP_LAND_ERR_NAN = 9,
    VP_LAND_ERR_ABORTED_BY_USER = 10,
    VP_LAND_ERR_DT_JUMP = 11
} vp_land_err_t;

typedef struct {
    float slow_down_alt_m;          /* Transition height from fast to flare descent (+Up, m) */
    float fast_descent_mps;         /* Descent speed magnitude above slow_down_alt_m (>0, m/s) */
    float final_descent_mps;        /* Descent speed magnitude below slow_down_alt_m (>0, m/s) */
    float min_alt_pushdown_m;       /* Lower clamp for cmd_alt_m to tolerate baro drift (<=0, m) */
    float align_max_horiz_vel_mps;  /* Max XY speed to clear ALIGN_HOLD early (m/s) */
    uint32_t align_hold_ms;         /* Nominal alignment settle duration (ms) */
    uint32_t nav_timeout_ms;        /* Max nav_state age (ms) */
    uint32_t max_step_dt_ms;        /* Max dt guard for trajectory integration (ms) */

    /* Sensor-agnostic touchdown confirmation criteria (no rangefinder/sonar assumed) */
    float td_max_vvel_mps;          /* |vertical_vel_mps| <= this during ground contact (m/s) */
    float td_max_hvel_mps;          /* XY speed bound when vel_valid (m/s) */
    float td_min_cmd_descent_mps;   /* alt_ctl.desired_climb_mps <= -this (m/s) */
    float td_min_alt_lag_m;         /* nav->altitude_m - cmd_alt_m >= this (m) */
    float td_max_thrust_norm;       /* alt_ctl.thrust.norm <= this (norm) */
    float td_max_alt_m;             /* Upper altitude sanity ceiling for touchdown (m) */
    uint32_t td_confirm_ms;         /* Continuous debounce duration required (ms) */
    bool require_baro_fresh;        /* Optional strict baro freshness requirement */
} vp_land_config_t;

typedef struct {
    vp_land_state_t state;
    vp_land_err_t last_error;
    float cmd_alt_m;                /* Current vertical trajectory setpoint (+Up, m) */
    float target_descent_mps;       /* Active commanded descent speed magnitude (m/s) */
    float target_pos_ned_m[2];      /* Frozen XY hold position [N, E] when GNSS valid */
    uint32_t state_elapsed_ms;
    uint32_t td_debounce_ms;
    bool horiz_hold_active;         /* true = POS_HOLD, false = leveled ALT_HOLD */
    bool landed_confirmed;          /* true only in VP_LAND_COMPLETE */
    bool aborted;
    bool setpoint_valid;
    vp_outer_setpoint_t outer_sp;   /* Output setpoint for flight_loop / mode_mgr */
} vp_land_report_t;

typedef struct {
    vp_land_config_t config;
    vp_land_state_t state;
    vp_land_err_t last_error;
    float cmd_alt_m;
    float target_pos_ned_m[2];
    bool has_target_pos;
    bool has_last_step;
    uint32_t last_step_us;
    uint32_t state_enter_us;
    uint32_t td_start_us;
    bool td_timing_active;
    /* AUD-03: SH1 touchdown evidence producer handle & latest AGL/contact sample */
    vp_evidence_handle_t land_handle;
    bool has_land_handle;
    bool agl_valid;
    uint32_t agl_timestamp_us;
    float agl_m;
    float agl_quality;
    vp_contact_state_t contact_state;
    vp_land_report_t report;
    bool initialized;
} vp_land_ctx_t;

vp_land_config_t vp_land_default_config(void);
vp_status_t vp_land_init(vp_land_ctx_t *ctx, const vp_land_config_t *cfg);
void vp_land_reset(vp_land_ctx_t *ctx);
void vp_land_set_evidence_producer(vp_land_ctx_t *ctx, const vp_evidence_handle_t *h_land);
void vp_land_set_agl_sample(
    vp_land_ctx_t *ctx,
    uint32_t timestamp_us,
    float agl_m,
    float agl_quality,
    vp_contact_state_t contact_state,
    bool valid
);

/*
 * Arms/starts a controlled landing cycle from current nav state.
 * Bumplessly seeds cmd_alt_m = nav->altitude_m and XY hold target if pos_valid.
 * Requires M1 vp_safety_motors_allowed(safety) == true.
 */
vp_status_t vp_land_start(
    vp_land_ctx_t *ctx,
    uint32_t now_us,
    const vp_safety_ctx_t *safety,
    const vp_nav_state_t *nav
);

/* Explicit operator/supervisory abort (e.g. mode change or RC stick takeover). */
vp_status_t vp_land_abort(vp_land_ctx_t *ctx, vp_land_err_t reason);

/*
 * Non-blocking periodic landing step:
 *   - Enforces M1 vp_safety_motors_allowed(safety) == true.
 *   - Advances descent trajectory and lateral hold vs leveled fallback.
 *   - Evaluates touchdown debounce using nav + alt_ctl_out (thrust & desired_climb).
 *   - Outputs vp_outer_setpoint_t and vp_land_report_t.
 *   - Calls vp_safety_set_landed(safety, true) upon VP_LAND_COMPLETE
 *     (never force-disarms or bypasses vp_safety_motors_allowed()).
 */
vp_status_t vp_land_step(
    vp_land_ctx_t *ctx,
    uint32_t now_us,
    vp_safety_ctx_t *safety,
    const vp_nav_state_t *nav,
    const vp_alt_ctl_out_t *alt_ctl_out,
    vp_land_report_t *out_report
);

#endif /* VP_LAND_H */
