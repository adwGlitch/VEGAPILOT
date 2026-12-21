#ifndef VP_THRUST_ALLOC_H
#define VP_THRUST_ALLOC_H

#include <stdbool.h>
#include "vp_arming.h"
#include "vp_types.h"

/*
 * Normalized Vertical Thrust Allocation Interface:
 * - Produces a strictly normalized command norm in [min_thrust_norm, max_thrust_norm]
 *   only when armed & authorized by M1 vp_safety_motors_allowed().
 * - Separate from physical ESC PWM microseconds and mixer channels.
 * - Does not model physical Newtons or ESC thrust curves.
 */
typedef struct {
    float min_thrust_norm;   /* Minimum normalized collective thrust when armed (e.g. 0.08) */
    float max_thrust_norm;   /* Maximum collective thrust leaving headroom for mixer (e.g. 0.90) */
    float hover_thrust_norm; /* Baseline normalized hover feed-forward inside [min, max] (e.g. 0.50) */
} vp_thrust_config_t;

typedef struct {
    float norm;
    bool saturated;
    bool valid;
    bool authorized;
} vp_thrust_cmd_t;

vp_thrust_config_t vp_thrust_default_config(void);
bool vp_thrust_config_valid(const vp_thrust_config_t *cfg);

vp_status_t vp_thrust_allocate(
    const vp_thrust_config_t *cfg,
    const vp_safety_ctx_t *safety,
    float requested_norm,
    vp_thrust_cmd_t *out
);

void vp_thrust_cmd_disarmed(vp_thrust_cmd_t *out);

#endif /* VP_THRUST_ALLOC_H */
