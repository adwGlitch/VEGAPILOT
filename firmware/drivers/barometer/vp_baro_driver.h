#ifndef VP_BARO_DRIVER_H
#define VP_BARO_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_sensor_driver.h"

typedef struct {
    uint32_t timestamp_us;
    float pressure_pa;
    float temperature_c;
    float altitude_m;
    bool valid;
} vp_baro_sample_t;

typedef struct {
    uint16_t sample_rate_hz;
    float sea_level_pa;
    float pressure_offset_pa;
} vp_baro_config_t;

typedef struct vp_baro_driver vp_baro_driver_t;

typedef struct {
    vp_status_t (*init)(vp_baro_driver_t *drv, const vp_baro_config_t *cfg);
    vp_status_t (*configure)(vp_baro_driver_t *drv, const vp_baro_config_t *cfg);
    vp_status_t (*read)(vp_baro_driver_t *drv, uint32_t now_us, vp_baro_sample_t *out);
} vp_baro_ops_t;

struct vp_baro_driver {
    vp_driver_meta_t meta;
    vp_baro_config_t config;
    const vp_baro_ops_t *ops;
    void *backend_ctx;
};

vp_status_t vp_baro_init(vp_baro_driver_t *drv, const vp_baro_config_t *cfg);
vp_status_t vp_baro_configure(vp_baro_driver_t *drv, const vp_baro_config_t *cfg);
vp_status_t vp_baro_read(vp_baro_driver_t *drv, uint32_t now_us, vp_baro_sample_t *out);
bool vp_baro_is_healthy(const vp_baro_driver_t *drv, uint32_t now_us);

typedef struct {
    vp_baro_sample_t next_sample;
    bool fail_init;
    vp_driver_err_t inject_err;
} vp_baro_sim_ctx_t;

void vp_baro_sim_bind(vp_baro_driver_t *drv, vp_baro_sim_ctx_t *sim_ctx);

#endif /* VP_BARO_DRIVER_H */
