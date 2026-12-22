#ifndef VP_ARMING_H
#define VP_ARMING_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

/* M2-SH1 Recovery authorization sub-state (separate from normal ARMED auth) */
typedef enum {
    VP_REC_AUTH_NONE = 0,  /* Fail-closed (1000 us) */
    VP_REC_AUTH_RTL  = 1,  /* Automatic failsafe RTL only */
    VP_REC_AUTH_LAND = 2   /* Automatic failsafe controlled LAND only */
} vp_recovery_auth_t;

/* Policy B authoritative flight state owned exclusively by vp_safety_ctx_t */
typedef enum {
    VP_FLIGHT_UNKNOWN  = 0, /* Boot default; fail-closed for recovery, auto-disarm, E-STOP clear */
    VP_FLIGHT_LANDED   = 1, /* Confirmed grounded via validated evidence */
    VP_FLIGHT_AIRBORNE = 2  /* Policy B: latched once confirmed until validated touchdown */
} vp_flight_state_t;

/* Tri-state battery energy feasibility (never conflates invalid telemetry with confirmed deficit) */
typedef enum {
    VP_BATT_ENERGY_UNKNOWN      = 0,
    VP_BATT_ENERGY_SUFFICIENT   = 1,
    VP_BATT_ENERGY_INSUFFICIENT = 2
} vp_batt_energy_status_t;

/* Explicit 4-state optional contact switch model */
typedef enum {
    VP_CONTACT_ABSENT       = 0,
    VP_CONTACT_VALID_OPEN   = 1,
    VP_CONTACT_VALID_CLOSED = 2,
    VP_CONTACT_INVALID      = 3
} vp_contact_state_t;

/* Mandatory init-only evidence producer roles */
typedef enum {
    VP_EVID_ROLE_CAPS    = 0,
    VP_EVID_ROLE_LAND    = 1,
    VP_EVID_ROLE_LIFTOFF = 2,
    VP_EVID_ROLE_COUNT   = 3
} vp_evidence_role_t;

/* Software provenance handle (NOT cryptographic security) */
typedef struct {
    uint32_t token;
    uint8_t  role;
    bool     registered;
} vp_evidence_handle_t;

typedef struct {
    uint32_t timestamp_us;
    bool     valid;
    bool     rtl_capable;
    bool     home_valid;
    bool     land_capable;
    bool     alt_ok;
    bool     baro_fresh;
    bool     vvel_ok;
    bool     pos_vel_ok;
    bool     gnss_fresh;
    bool     gnss_discont_exceeded;
    bool     batt_telem_valid;
    bool     batt_crit;
    vp_batt_energy_status_t batt_rtl_status;
    vp_batt_energy_status_t batt_land_status;
    bool     propulsion_capable;
} vp_recovery_caps_t;

typedef struct {
    uint32_t           timestamp_us;
    bool               valid;
    bool               baro_channel_ok;
    bool               baro_td_met;
    bool               imu_quiet_ok;
    bool               thrust_floor_ok;
    bool               agl_valid;
    uint32_t           agl_timestamp_us;
    float              agl_m;
    float              agl_quality;
    vp_contact_state_t contact_state;
    bool               producer_contradiction;
} vp_touchdown_evidence_t;

typedef struct {
    uint32_t timestamp_us;
    bool     valid;
    bool     alt_above_liftoff;
    bool     vvel_above_liftoff;
} vp_liftoff_evidence_t;

typedef struct {
    vp_arm_state_t     arm_state;
    vp_flight_mode_t   flight_mode;
    uint32_t           prearm_mask;
    uint32_t           failsafe_flags;
    uint32_t           latched_failsafes;
    uint32_t           last_gcs_heartbeat_us;
    bool               gcs_link_seen;
    bool               landed; /* Legacy mirror kept in sync with flight_state == VP_FLIGHT_LANDED */

    /* M2-SH1 safety core state */
    vp_recovery_auth_t recovery_auth;
    vp_flight_state_t  flight_state;
    bool               has_eval_time;
    uint32_t           last_eval_us;
    bool               last_eval_imu_ok;
    bool               last_eval_att_ok;
    bool               last_eval_batt_ok;
    bool               last_eval_rc_ok;
    bool               last_eval_gnss_ok;
    bool               last_eval_wdt_tripped;

    /* Evidence producer registration (init-only, non-cryptographic software token) */
    uint32_t           producer_tokens[VP_EVID_ROLE_COUNT];
    bool               producer_bound[VP_EVID_ROLE_COUNT];
    bool               producers_locked;
    bool               producers_healthy;

    /* Latest validated capability snapshot */
    vp_recovery_caps_t last_caps;
    bool               has_caps;

    /* Timers & debounce tracking */
    bool               liftoff_timing_active;
    uint32_t           liftoff_debounce_start_us;
    bool               td_timing_active;
    uint32_t           td_debounce_start_us;
    bool               batt_unmon_land_active;
    uint32_t           batt_unmon_land_start_us;
    bool               land_timing_active;
    uint32_t           land_elapsed_start_us;
    bool               land_phase_latched; /* AUD-05: Sticky LAND latch preventing LAND->NONE->RTL */
    bool               td_contact_warning;
    bool               td_contradiction_latched;

    /* F-02 recoverable fault-clear debounce tracking */
    bool               rc_ok_timing_active;
    uint32_t           rc_ok_start_us;
    bool               batt_ok_timing_active;
    uint32_t           batt_ok_start_us;
    bool               gnss_ok_timing_active;
    uint32_t           gnss_ok_start_us;
    bool               gcs_ok_timing_active;
    uint32_t           gcs_ok_start_us;
} vp_safety_ctx_t;

void vp_safety_init(vp_safety_ctx_t *ctx);

/* Two-stage init-only producer binding */
vp_status_t vp_safety_register_evidence_producer(
    vp_safety_ctx_t *ctx,
    vp_evidence_role_t role,
    vp_evidence_handle_t *out_handle
);
vp_status_t vp_safety_lock_producers(vp_safety_ctx_t *ctx);

/* Read-only evidence submission (never directly grants authorization) */
void vp_safety_submit_recovery_caps(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_recovery_caps_t *caps
);
void vp_safety_submit_liftoff_evidence(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_liftoff_evidence_t *ev
);
bool vp_safety_submit_touchdown_evidence(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_evidence_handle_t *handle,
    const vp_touchdown_evidence_t *ev
);

/* Fast-path critical safety check (250 Hz prior to PWM write) */
void vp_safety_fast_check(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_rc_input_t *rc,
    const vp_attitude_t *att,
    bool watchdog_tripped
);

/* Full 50 Hz safety supervisor */
void vp_safety_update(
    vp_safety_ctx_t *ctx,
    uint32_t now_us,
    const vp_imu_sample_t *imu,
    const vp_battery_sample_t *batt,
    const vp_rc_input_t *rc,
    const vp_gnss_sample_t *gnss,
    const vp_attitude_t *att,
    bool watchdog_tripped
);

/* Wraparound-safe timestamp freshness check (exposed for direct unit testing) */
bool vp_safety_timestamp_fresh(uint32_t now_us, uint32_t sample_us, uint32_t max_age_ms);

/* Explicit operator/GCS commands */
vp_status_t vp_safety_request_arm(vp_safety_ctx_t *ctx);
vp_status_t vp_safety_request_disarm(vp_safety_ctx_t *ctx, bool force_emergency);
vp_status_t vp_safety_request_mode(vp_safety_ctx_t *ctx, vp_flight_mode_t requested_mode);
vp_status_t vp_safety_request_mode_at(vp_safety_ctx_t *ctx, uint32_t now_us, vp_flight_mode_t requested_mode);
/* AUD-01: Explicit recovery RTL -> LAND handoff strictly within VP_ARM_FAILSAFE_ACTIVE */
vp_status_t vp_safety_request_recovery_land_handoff(vp_safety_ctx_t *ctx, uint32_t now_us);
void vp_safety_trigger_emergency_stop(vp_safety_ctx_t *ctx, uint32_t reason_flag);
vp_status_t vp_safety_clear_emergency_stop(vp_safety_ctx_t *ctx);
void vp_safety_notify_gcs_heartbeat(vp_safety_ctx_t *ctx, uint32_t now_us);

/* Separate normal vs. recovery motor authorization predicates */
bool vp_safety_normal_motors_allowed(const vp_safety_ctx_t *ctx);
bool vp_safety_recovery_motors_allowed_at(const vp_safety_ctx_t *ctx, uint32_t now_us);
bool vp_safety_recovery_motors_allowed(const vp_safety_ctx_t *ctx);
/* Mode-specific authorization checks (RTL cannot run under LAND auth and vice versa) */
bool vp_safety_rtl_authorized_at(const vp_safety_ctx_t *ctx, uint32_t now_us);
bool vp_safety_land_authorized_at(const vp_safety_ctx_t *ctx, uint32_t now_us);
/* Explicit reset of latched touchdown contradiction flag (e.g. operator reset or new takeoff) */
void vp_safety_clear_td_contradiction(vp_safety_ctx_t *ctx);
bool vp_safety_can_exit_failsafe_to_armed_at(
    const vp_safety_ctx_t *ctx,
    uint32_t now_us,
    vp_flight_mode_t requested_mode
);
bool vp_safety_motors_allowed(const vp_safety_ctx_t *ctx);

#ifdef VEGAPILOT_DESKTOP_SIL
/* Desktop SIL / legacy test hook ONLY — never compiled in production firmware */
void vp_safety_set_landed(vp_safety_ctx_t *ctx, bool landed);
#endif

#endif /* VP_ARMING_H */
