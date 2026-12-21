#ifndef VP_MAG_DRIVER_H
#define VP_MAG_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_sensor_driver.h"

typedef struct {
    uint32_t timestamp_us;
    float field_ut[3];
    bool valid;
} vp_mag_sample_t;

typedef struct {
    float hard_iron_ut[3];
    float soft_iron_scale[3];
    bool valid;
} vp_mag_calib_t;

typedef struct {
    uint16_t sample_rate_hz;
    float min_field_ut;
    float max_field_ut;
} vp_mag_config_t;

typedef struct vp_mag_driver vp_mag_driver_t;

typedef struct {
    vp_status_t (*init)(vp_mag_driver_t *drv, const vp_mag_config_t *cfg);
    vp_status_t (*configure)(vp_mag_driver_t *drv, const vp_mag_config_t *cfg);
    vp_status_t (*read)(vp_mag_driver_t *drv, uint32_t now_us, vp_mag_sample_t *out);
} vp_mag_ops_t;

struct vp_mag_driver {
    vp_driver_meta_t meta;
    vp_mag_config_t config;
    vp_mag_calib_t calib;
    const vp_mag_ops_t *ops;
    void *backend_ctx;
};

vp_status_t vp_mag_init(vp_mag_driver_t *drv, const vp_mag_config_t *cfg);
vp_status_t vp_mag_configure(vp_mag_driver_t *drv, const vp_mag_config_t *cfg);
vp_status_t vp_mag_set_calibration(vp_mag_driver_t *drv, const vp_mag_calib_t *calib);
vp_status_t vp_mag_read(vp_mag_driver_t *drv, uint32_t now_us, vp_mag_sample_t *out);
bool vp_mag_is_healthy(const vp_mag_driver_t *drv, uint32_t now_us);

typedef struct {
    vp_mag_sample_t next_sample;
    bool fail_init;
    vp_driver_err_t inject_err;
} vp_mag_sim_ctx_t;

void vp_mag_sim_bind(vp_mag_driver_t *drv, vp_mag_sim_ctx_t *sim_ctx);

#endif /* VP_MAG_DRIVER_H */
