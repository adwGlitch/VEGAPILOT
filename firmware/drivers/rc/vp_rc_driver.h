#ifndef VP_RC_DRIVER_H
#define VP_RC_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_sensor_driver.h"

#define VP_RC_MAX_CHANNELS 8U

typedef enum {
    VP_RC_PROTO_SIM = 0,
    VP_RC_PROTO_SBUS = 1,
    VP_RC_PROTO_PPM = 2,
    VP_RC_PROTO_MAVLINK = 3
} vp_rc_protocol_t;

typedef struct {
    vp_rc_protocol_t protocol;
    uint32_t baud_rate;
} vp_rc_config_t;

typedef struct {
    vp_rc_input_t base;
    uint16_t raw_channels_us[VP_RC_MAX_CHANNELS];
    uint8_t channel_count;
    bool failsafe_active;
} vp_rc_frame_t;

typedef struct vp_rc_driver vp_rc_driver_t;

typedef struct {
    vp_status_t (*init)(vp_rc_driver_t *drv, const vp_rc_config_t *cfg);
    vp_status_t (*configure)(vp_rc_driver_t *drv, const vp_rc_config_t *cfg);
    vp_status_t (*read)(vp_rc_driver_t *drv, uint32_t now_us, vp_rc_frame_t *out);
} vp_rc_ops_t;

struct vp_rc_driver {
    vp_driver_meta_t meta;
    vp_rc_config_t config;
    const vp_rc_ops_t *ops;
    void *backend_ctx;
};

vp_status_t vp_rc_init(vp_rc_driver_t *drv, const vp_rc_config_t *cfg);
vp_status_t vp_rc_configure(vp_rc_driver_t *drv, const vp_rc_config_t *cfg);
vp_status_t vp_rc_read(vp_rc_driver_t *drv, uint32_t now_us, vp_rc_frame_t *out);
bool vp_rc_is_healthy(const vp_rc_driver_t *drv, uint32_t now_us);

typedef struct {
    vp_rc_frame_t next_frame;
    bool fail_init;
    vp_driver_err_t inject_err;
} vp_rc_sim_ctx_t;

void vp_rc_sim_bind(vp_rc_driver_t *drv, vp_rc_sim_ctx_t *sim_ctx);

#endif /* VP_RC_DRIVER_H */
