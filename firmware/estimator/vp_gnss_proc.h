#ifndef VP_GNSS_PROC_H
#define VP_GNSS_PROC_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_gnss_driver.h"
#include "vp_types.h"

typedef struct {
    uint32_t min_origin_samples;
    uint32_t timeout_ms;
    uint8_t min_fix_type;
    uint8_t min_satellites;
    float max_hdop;
    float max_local_radius_m;
    float max_speed_mps;
    float max_pos_jump_m;
} vp_gnss_proc_config_t;

typedef struct {
    uint32_t timestamp_us;
    float pos_ned_m[3];
    float vel_ned_mps[3];
    bool pos_valid;
    bool vel_valid;
    bool outage;
    bool discontinuity_detected;
} vp_gnss_proc_out_t;

typedef struct {
    vp_gnss_proc_config_t config;
    double origin_lat_deg;
    double origin_lon_deg;
    double origin_alt_m;
    double rn_m;
    double rm_cos_lat_m;
    double origin_sum_lat;
    double origin_sum_lon;
    double origin_sum_alt;
    uint32_t origin_samples;
    bool origin_set;
    bool has_last_pos;
    uint32_t last_pos_us;
    float last_pos_ned_m[3];
    uint32_t valid_count;
    uint32_t rejected_count;
    uint32_t jump_rejected_count;
    vp_status_t last_error;
    bool initialized;
} vp_gnss_proc_t;

vp_gnss_proc_config_t vp_gnss_proc_default_config(void);
vp_status_t vp_gnss_proc_init(vp_gnss_proc_t *proc, const vp_gnss_proc_config_t *cfg);
void vp_gnss_proc_reset(vp_gnss_proc_t *proc);
vp_status_t vp_gnss_proc_set_origin(vp_gnss_proc_t *proc, double lat_deg, double lon_deg, double alt_m);

/* WGS-84 tangent-plane geodetic (deg, deg, m Up) -> local NED (m) relative to initialized origin */
vp_status_t vp_gnss_geodetic_to_ned(
    const vp_gnss_proc_t *proc,
    double lat_deg,
    double lon_deg,
    double alt_m,
    float out_ned_m[3]
);

vp_status_t vp_gnss_proc_step(
    vp_gnss_proc_t *proc,
    uint32_t now_us,
    const vp_gnss_nav_sample_t *sample,
    vp_gnss_proc_out_t *out
);

#endif /* VP_GNSS_PROC_H */
