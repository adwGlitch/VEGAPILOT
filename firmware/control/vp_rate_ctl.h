#ifndef VP_RATE_CTL_H
#define VP_RATE_CTL_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_pid.h"
#include "vp_types.h"

/*
 * Inner Angular-Rate Controller (3 independent axes in Body FRD, rad/s):
 *   Axis 0 (Roll,  +X Forward): +cmd -> +omega_x (right wing down)
 *   Axis 1 (Pitch, +Y Right):   +cmd -> +omega_y (nose up)
 *   Axis 2 (Yaw,   +Z Down):    +cmd -> +omega_z (nose clockwise from above)
 *
 * Outputs normalized control demands in [-1.0, +1.0] compatible with vp_mixer_quad_x().
 * Distinct from physical PWM microseconds.
 */
typedef struct {
    vp_pid_config_t axis_cfg[3];
    float max_rate_rps[3];
    uint32_t imu_timeout_ms;
} vp_rate_ctl_config_t;

typedef struct {
    vp_rate_ctl_config_t config;
    vp_pid_t axis_pid[3];
    float last_cmd[3];
    bool saturated;
    uint32_t fault_count;
    vp_status_t last_error;
    bool initialized;
} vp_rate_ctl_t;

vp_rate_ctl_config_t vp_rate_ctl_default_config(void);
vp_status_t vp_rate_ctl_init(vp_rate_ctl_t *ctl, const vp_rate_ctl_config_t *cfg);
void vp_rate_ctl_reset(vp_rate_ctl_t *ctl);

vp_status_t vp_rate_ctl_step(
    vp_rate_ctl_t *ctl,
    uint32_t now_us,
    const float desired_rate_rps[3],
    const vp_imu_sample_t *imu,
    float out_norm_cmd[3]
);

#endif /* VP_RATE_CTL_H */
