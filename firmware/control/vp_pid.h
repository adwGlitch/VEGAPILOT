#ifndef VP_PID_H
#define VP_PID_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_lpf.h"
#include "vp_types.h"

typedef struct {
    float kp;
    float ki;
    float kd;
    float output_min;
    float output_max;
    float integral_min;
    float integral_max;
    float d_lpf_cutoff_hz;          /* 0.0f disables D-term filtering */
    uint32_t max_dt_us;
    bool derivative_on_measurement; /* true avoids setpoint-step derivative kick */
} vp_pid_config_t;

typedef struct {
    vp_pid_config_t config;
    vp_lpf_t d_lpf;
    float integral;
    float prev_error;
    float prev_measurement;
    float last_p;
    float last_i;
    float last_d;
    float last_output;
    bool last_saturated;
    uint32_t last_update_us;
    bool has_prev_step;
    bool has_timestamp;
    bool initialized;
} vp_pid_t;

vp_status_t vp_pid_init(vp_pid_t *pid, const vp_pid_config_t *cfg);
void vp_pid_reset(vp_pid_t *pid);

/*
 * Computes one PID step with explicit positive dt_s > 0.
 * Anti-windup combines integral bounds clamping with conditional integration freeze
 * when the output is saturated and error pushes further into saturation.
 */
vp_status_t vp_pid_update_dt(
    vp_pid_t *pid,
    float setpoint,
    float measurement,
    float dt_s,
    float *out
);

/*
 * Timestamp-aware PID update supporting uint32_t wraparound.
 * On the very first call after init/reset, computes proportional output only (I=0, D=0)
 * and seeds timestamp/history cleanly without derivative kick.
 */
vp_status_t vp_pid_update_ts(
    vp_pid_t *pid,
    uint32_t timestamp_us,
    float setpoint,
    float measurement,
    float *out
);

#endif /* VP_PID_H */
