#ifndef VP_RTL_H
#define VP_RTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_gnss_proc.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_types.h"

typedef enum {
    VP_RTL_IDLE = 0,
    VP_RTL_CLIMB_TO_SAFE_ALT = 1,
    VP_RTL_CRUISE_HOME = 2,
    VP_RTL_FINAL_HOVER = 3,
    VP_RTL_HANDOFF_TO_LAND = 4,
    VP_RTL_ABORTED = 5
} vp_rtl_state_t;

typedef enum {
    VP_RTL_ERR_NONE = 0,
    VP_RTL_ERR_NULL_ARG = 1,
    VP_RTL_ERR_UNINIT = 2,
    VP_RTL_ERR_NO_HOME = 3,
    VP_RTL_ERR_INVALID_HOME = 4,
    VP_RTL_ERR_NAV_FAULT = 5,
    VP_RTL_ERR_GNSS_LOSS = 6,
    VP_RTL_ERR_SAFETY_LOCK = 7,
    VP_RTL_ERR_TIMEOUT = 8,
    VP_RTL_ERR_LAND_UNAVAIL = 9,
    VP_RTL_ERR_STATE = 10
} vp_rtl_err_t;

typedef struct {
    double lat_deg;
    double lon_deg;
    double alt_msl_m;
    float ned_m[3];     /* Local NED relative to vp_gnss_proc origin [N, E, D] */
    float rel_alt_m;    /* Home altitude (+Up, m) relative to local origin */
    bool valid;
} vp_rtl_home_t;

typedef struct {
    float min_rtl_alt_m;         /* Safe minimum return altitude (+Up, m) */
    float max_rtl_alt_m;         /* Hard ceiling (+Up, m) */
    float climb_speed_mps;       /* Vertical climb setpoint rate (m/s) */
    float cruise_speed_mps;      /* Max horizontal return speed (m/s) */
    float acceptance_radius_m;   /* Horizontal home arrival radius (m) */
    float vert_accept_tol_m;     /* Vertical altitude tolerance (m) */
    float max_handoff_speed_mps; /* Max horizontal speed to allow land handoff (m/s) */
    float max_home_radius_m;     /* Max allowed home offset from GNSS origin (m) */
    float max_carrot_lag_s;      /* Carrot lead clamp = cruise_speed_mps * max_carrot_lag_s */
    uint32_t hover_settle_ms;    /* Dwell at home before HANDOFF_TO_LAND (ms) */
    uint32_t rtl_timeout_ms;     /* Max total RTL duration before timeout abort (ms) */
    uint32_t max_step_dt_ms;     /* dt clamp for deterministic step integration (ms) */
    uint32_t max_gnss_discont_ms;/* [UNVALIDATED] Max continuous GNSS discontinuity before RTL abort (ms) */
} vp_rtl_config_t;

typedef struct {
    vp_rtl_state_t state;
    vp_rtl_err_t last_error;
    float target_alt_m;
    float dist_to_home_horiz_m;
    float bearing_to_home_rad;   /* World NED heading [-pi, +pi] from craft to home */
    uint32_t elapsed_ms;
    uint32_t hover_elapsed_ms;
    bool home_valid;
    bool setpoint_valid;
    bool handoff_to_land;
    bool aborted;
    vp_outer_setpoint_t outer_sp;
} vp_rtl_report_t;

typedef struct {
    vp_rtl_config_t config;
    vp_rtl_home_t home;
    float climb_hold_ned_m[2];
    float ref_pos_ned_m[2];
    float ref_alt_m;
    bool has_ref;
    bool has_last_step;
    uint32_t last_step_us;
    uint32_t sub_ms_us;
    bool gnss_discont_active;
    uint32_t gnss_discont_start_us;
    vp_rtl_report_t report;
    bool initialized;
} vp_rtl_mgr_t;

vp_rtl_config_t vp_rtl_default_config(void);
vp_status_t vp_rtl_init(vp_rtl_mgr_t *mgr, const vp_rtl_config_t *cfg);
void vp_rtl_reset(vp_rtl_mgr_t *mgr, vp_mode_mission_status_t *out_mode_mission);

/*
 * Captures and validates the local home position directly from an initialized
 * vp_gnss_proc_t origin. Updates out_mode_mission->home_valid and rtl_capable.
 */
vp_status_t vp_rtl_capture_home_from_gnss(
    vp_rtl_mgr_t *mgr,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *out_mode_mission
);

/*
 * Validates and captures an explicit GNSS sample as the RTL home position.
 */
vp_status_t vp_rtl_set_home(
    vp_rtl_mgr_t *mgr,
    const vp_gnss_proc_t *gnss_proc,
    const vp_gnss_sample_t *sample,
    vp_mode_mission_status_t *out_mode_mission
);

/*
 * Validates safety (M1 ARMED), navigation health, and home validity before
 * requesting VP_FM_RETURN_TO_HOME and initializing safe-altitude climb.
 */
vp_status_t vp_rtl_start(
    vp_rtl_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
);

void vp_rtl_abort(
    vp_rtl_mgr_t *mgr,
    vp_rtl_err_t reason,
    vp_mode_mission_status_t *out_mode_mission
);

/*
 * Advances the RTL state machine, enforces M1 ARMED lockout and GNSS/attitude/timeout
 * guards, updates outer setpoint during VP_FM_RETURN_TO_HOME, hands off cleanly to
 * VP_FM_LAND without duplicating landing trajectories, and executes vp_mode_mgr_step().
 */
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
);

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
);

#endif /* VP_RTL_H */
