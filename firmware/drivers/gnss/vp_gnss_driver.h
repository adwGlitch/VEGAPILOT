#ifndef VP_GNSS_DRIVER_H
#define VP_GNSS_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_sensor_driver.h"

typedef struct {
    uint32_t baud_rate;
    uint8_t update_rate_hz;
} vp_gnss_config_t;

typedef struct {
    vp_gnss_sample_t base;
    float vel_ned_mps[3];
    bool vel_valid;
} vp_gnss_nav_sample_t;

typedef struct vp_gnss_driver vp_gnss_driver_t;

typedef struct {
    vp_status_t (*init)(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg);
    vp_status_t (*configure)(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg);
    vp_status_t (*read)(vp_gnss_driver_t *drv, uint32_t now_us, vp_gnss_nav_sample_t *out);
} vp_gnss_ops_t;

struct vp_gnss_driver {
    vp_driver_meta_t meta;
    vp_gnss_config_t config;
    const vp_gnss_ops_t *ops;
    void *backend_ctx;
};

vp_status_t vp_gnss_init(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg);
vp_status_t vp_gnss_configure(vp_gnss_driver_t *drv, const vp_gnss_config_t *cfg);
vp_status_t vp_gnss_read(vp_gnss_driver_t *drv, uint32_t now_us, vp_gnss_nav_sample_t *out);
bool vp_gnss_is_healthy(const vp_gnss_driver_t *drv, uint32_t now_us);

typedef struct {
    vp_gnss_nav_sample_t next_sample;
    bool fail_init;
    vp_driver_err_t inject_err;
} vp_gnss_sim_ctx_t;

void vp_gnss_sim_bind(vp_gnss_driver_t *drv, vp_gnss_sim_ctx_t *sim_ctx);

#endif /* VP_GNSS_DRIVER_H */
