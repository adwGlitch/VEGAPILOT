#ifndef VP_SENSOR_DRIVER_H
#define VP_SENSOR_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

typedef enum {
    VP_BUS_NONE = 0,
    VP_BUS_SIM = 1,
    VP_BUS_SPI = 2,
    VP_BUS_I2C = 3,
    VP_BUS_UART = 4,
    VP_BUS_GPIO_IRQ = 5
} vp_bus_type_t;

typedef enum {
    VP_DRV_STATE_UNINIT = 0,
    VP_DRV_STATE_READY = 1,
    VP_DRV_STATE_FAULT = 2,
    VP_DRV_STATE_DISCONNECTED = 3
} vp_driver_state_t;

typedef enum {
    VP_DRV_ERR_NONE = 0,
    VP_DRV_ERR_NOT_INIT = 1,
    VP_DRV_ERR_INVALID_ARG = 2,
    VP_DRV_ERR_INIT_FAIL = 3,
    VP_DRV_ERR_COMM = 4,
    VP_DRV_ERR_TIMEOUT = 5,
    VP_DRV_ERR_NAN_INF = 6,
    VP_DRV_ERR_RANGE = 7,
    VP_DRV_ERR_DISCONNECTED = 8,
    VP_DRV_ERR_CALIB = 9
} vp_driver_err_t;

typedef struct {
    const char *name;
    vp_bus_type_t bus;
    uint32_t timeout_ms;
    uint32_t max_consecutive_errors;
    vp_driver_state_t state;
    vp_driver_err_t last_error;
    uint32_t consecutive_errors;
    uint32_t last_sample_us;
    uint32_t sample_count;
    uint32_t error_count;
    bool initialized;
    bool has_sample;
} vp_driver_meta_t;

/* Shared lifecycle, validation, and health helpers (implemented in vp_driver_common.c) */
void vp_driver_meta_init(
    vp_driver_meta_t *meta,
    const char *name,
    vp_bus_type_t bus,
    uint32_t timeout_ms,
    uint32_t max_consecutive_errors
);

vp_status_t vp_driver_record_error(vp_driver_meta_t *meta, vp_driver_err_t err);
void vp_driver_record_success(vp_driver_meta_t *meta, uint32_t timestamp_us);
bool vp_driver_is_healthy(const vp_driver_meta_t *meta, uint32_t now_us);
bool vp_driver_vec3_finite(const float v[3]);

#endif /* VP_SENSOR_DRIVER_H */
