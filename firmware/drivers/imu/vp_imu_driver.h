#ifndef VP_IMU_DRIVER_H
#define VP_IMU_DRIVER_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_sensor_driver.h"

typedef struct {
    float accel_bias_mps2[3];
    float accel_scale[3];
    float gyro_bias_rps[3];
    bool valid;
} vp_imu_calib_t;

typedef struct {
    uint16_t sample_rate_hz;
    float accel_range_mps2;
    float gyro_range_rps;
} vp_imu_config_t;

typedef struct vp_imu_driver vp_imu_driver_t;

typedef struct {
    vp_status_t (*init)(vp_imu_driver_t *drv, const vp_imu_config_t *cfg);
    vp_status_t (*configure)(vp_imu_driver_t *drv, const vp_imu_config_t *cfg);
    vp_status_t (*read)(vp_imu_driver_t *drv, uint32_t now_us, vp_imu_sample_t *out);
} vp_imu_ops_t;

struct vp_imu_driver {
    vp_driver_meta_t meta;
    vp_imu_config_t config;
    vp_imu_calib_t calib;
    const vp_imu_ops_t *ops;
    void *backend_ctx;
};

vp_status_t vp_imu_init(vp_imu_driver_t *drv, const vp_imu_config_t *cfg);
vp_status_t vp_imu_configure(vp_imu_driver_t *drv, const vp_imu_config_t *cfg);
vp_status_t vp_imu_set_calibration(vp_imu_driver_t *drv, const vp_imu_calib_t *calib);
vp_status_t vp_imu_read(vp_imu_driver_t *drv, uint32_t now_us, vp_imu_sample_t *out);
bool vp_imu_is_healthy(const vp_imu_driver_t *drv, uint32_t now_us);

/* Simulation / mock IMU backend (host SIL only) */
typedef struct {
    vp_imu_sample_t next_sample;
    bool fail_init;
    vp_driver_err_t inject_err;
} vp_imu_sim_ctx_t;

void vp_imu_sim_bind(vp_imu_driver_t *drv, vp_imu_sim_ctx_t *sim_ctx);

#endif /* VP_IMU_DRIVER_H */
