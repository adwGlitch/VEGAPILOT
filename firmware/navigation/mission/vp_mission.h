#ifndef VP_MISSION_H
#define VP_MISSION_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_ahrs.h"
#include "vp_gnss_proc.h"
#include "vp_mode_manager.h"
#include "vp_nav_est.h"
#include "vp_pos_ctl.h"
#include "vp_types.h"

#define VP_MISSION_MAX_WAYPOINTS 5U

typedef enum {
    VP_MISSION_EMPTY = 0,
    VP_MISSION_VALIDATED = 1,
    VP_MISSION_RUNNING = 2,
    VP_MISSION_DWELLING = 3,
    VP_MISSION_PAUSED = 4,
    VP_MISSION_COMPLETED = 5,
    VP_MISSION_ABORTED = 6,
    VP_MISSION_INVALID = 7
} vp_mission_state_t;

typedef enum {
    VP_MERR_NONE = 0,
    VP_MERR_NULL_ARG = 1,
    VP_MERR_UNINIT = 2,
    VP_MERR_COUNT = 3,
    VP_MERR_COORD = 4,
    VP_MERR_ALTITUDE = 5,
    VP_MERR_RADIUS = 6,
    VP_MERR_SPEED = 7,
    VP_MERR_DWELL = 8,
    VP_MERR_DUPLICATE = 9,
    VP_MERR_NO_HOME = 10,
    VP_MERR_BOUNDARY = 11,
    VP_MERR_NAV_CAPABILITY = 12,
    VP_MERR_STATE = 13
} vp_mission_err_t;

/*
 * Waypoint Definition (WGS-84 + Relative Altitude Up):
 *   lat_deg / lon_deg   : Geodetic degrees [-89.5, 89.5] / [-180, 180]
 *   rel_alt_m           : Altitude above local home origin (+Up, meters)
 *   acceptance_radius_m : Horizontal acceptance radius (meters, > 0)
 *   max_speed_mps       : Maximum horizontal approach speed (m/s, > 0)
 *   dwell_ms            : Continuous hover duration inside acceptance zone (ms)
 */
typedef struct {
    double lat_deg;
    double lon_deg;
    float rel_alt_m;
    float acceptance_radius_m;
    float max_speed_mps;
    uint32_t dwell_ms;
    bool valid;
} vp_waypoint_t;

typedef struct {
    uint32_t mission_id;
    uint8_t waypoint_count;
    vp_waypoint_t waypoints[VP_MISSION_MAX_WAYPOINTS];
    bool validated;
} vp_mission_t;

typedef struct {
    float min_alt_m;
    float max_alt_m;
    float min_accept_radius_m;
    float max_accept_radius_m;
    float max_speed_limit_mps;
    uint32_t max_dwell_ms;
    float min_wp_spacing_m;
    float max_geofence_radius_m;
    float vert_accept_tol_m;
    uint32_t max_step_dt_ms;
    bool check_3d_acceptance;
} vp_mission_config_t;

typedef struct {
    uint32_t mission_id;
    vp_mission_state_t state;
    vp_mission_err_t last_error;
    uint8_t waypoint_count;
    uint8_t current_index;
    uint8_t completed_count;
    float progress_pct;
    float dist_to_wp_horiz_m;
    float dist_to_wp_vert_m;
    uint32_t dwell_elapsed_ms;
    bool completed;
    bool paused;
    bool aborted;
    bool setpoint_valid;
    vp_outer_setpoint_t outer_sp;
} vp_mission_report_t;

typedef struct {
    vp_mission_config_t config;
    vp_mission_t mission;
    float wp_ned_m[VP_MISSION_MAX_WAYPOINTS][3];
    float ref_pos_ned_m[2];
    float pause_pos_ned_m[3];
    bool has_ref_pos;
    bool has_last_step;
    uint32_t last_step_us;
    vp_mission_report_t report;
    bool initialized;
} vp_mission_mgr_t;

vp_mission_config_t vp_mission_default_config(void);
vp_status_t vp_mission_init(vp_mission_mgr_t *mgr, const vp_mission_config_t *cfg);

/*
 * Validates the complete mission upfront against limits, boundaries, home origin,
 * and duplicate constraints. Rejects invalid missions explicitly without altering
 * coordinates or parameters.
 */
vp_status_t vp_mission_load_and_validate(
    vp_mission_mgr_t *mgr,
    vp_mission_t *mission,
    const vp_gnss_proc_t *gnss_proc,
    vp_mode_mission_status_t *out_mode_mission
);

vp_status_t vp_mission_start(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
);

vp_status_t vp_mission_pause(vp_mission_mgr_t *mgr, uint32_t now_us, const vp_nav_state_t *nav);
vp_status_t vp_mission_resume(vp_mission_mgr_t *mgr, uint32_t now_us, const vp_nav_state_t *nav);
vp_status_t vp_mission_restart(
    vp_mission_mgr_t *mgr,
    uint32_t now_us,
    const vp_nav_state_t *nav,
    vp_mode_mgr_t *mode_mgr,
    const vp_mode_inputs_t *mode_in
);
void vp_mission_abort(vp_mission_mgr_t *mgr, vp_mission_err_t reason, vp_mode_mission_status_t *out_mode_mission);

/*
 * Advances autonomous 5-waypoint progression, dwell timer, setpoint generation,
 * GNSS/discontinuity/safety monitoring, and executes vp_mode_mgr_step().
 * Never bypasses M1 safety supervisor or directly authorizes motor PWM.
 */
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
);

#endif /* VP_MISSION_H */
