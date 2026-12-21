#ifndef VP_ALT_CTL_H
#define VP_ALT_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_arming.h"
#include "vp_nav_est.h"
#include "vp_pid.h"
#include "vp_thrust_alloc.h"
#include "vp_types.h"

/*
 * Cascaded Vertical Altitude & Climb-Rate Controller:
 *   Desired altitude (+Up, m) -> alt_pid -> desired climb rate (+Up, m/s)
 *     -> vvel_pid -> normalized collective thrust offset + hover_thrust_norm
 *     -> vp_thrust_allocate() -> vp_thrust_cmd_t
 *
 * Uses M2-B3 vp_nav_state_t (altitude_m and vertical_vel_mps are positive Up).
 */
typedef struct {
    vp_pid_config_t alt_pid_cfg;
    vp_pid_config_t vvel_pid_cfg;
    vp_thrust_config_t thrust_cfg;
    float max_climb_mps;
    float max_descent_mps;
    uint32_t nav_timeout_ms;
    bool require_baro_fresh; /* true faults immediately on stale baro instead of GNSS-alt degrade */
} vp_alt_ctl_config_t;

typedef struct {
    float desired_climb_mps;
    vp_thrust_cmd_t thrust;
    bool degraded;
    bool valid;
} vp_alt_ctl_out_t;

typedef struct {
    vp_alt_ctl_config_t config;
    vp_pid_t alt_pid;
    vp_pid_t vvel_pid;
    vp_alt_ctl_out_t last_out;
    vp_status_t last_error;
    bool initialized;
} vp_alt_ctl_t;

vp_alt_ctl_config_t vp_alt_ctl_default_config(void);
vp_status_t vp_alt_ctl_init(vp_alt_ctl_t *ctl, const vp_alt_ctl_config_t *cfg);
void vp_alt_ctl_reset(vp_alt_ctl_t *ctl);

vp_status_t vp_alt_ctl_step(
    vp_alt_ctl_t *ctl,
    const vp_safety_ctx_t *safety,
    uint32_t now_us,
    float desired_alt_m,
    const vp_nav_state_t *nav,
    vp_alt_ctl_out_t *out
);

#endif /* VP_ALT_CTL_H */
