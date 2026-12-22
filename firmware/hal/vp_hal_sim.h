#ifndef VP_HAL_SIM_H
#define VP_HAL_SIM_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_types.h"

/* Simulation-only injection & inspection APIs (never compiled on ARIES v3 target) */
void vp_hal_sim_reset(void);
void vp_hal_sim_advance_time_us(uint32_t dt_us);
void vp_hal_sim_set_imu(const vp_imu_sample_t *sample);
void vp_hal_sim_set_battery(const vp_battery_sample_t *sample);
void vp_hal_sim_set_rc(const vp_rc_input_t *rc);
void vp_hal_sim_set_gnss(const vp_gnss_sample_t *gnss);
void vp_hal_sim_force_watchdog_trip(bool tripped);

void vp_hal_sim_get_motors_us(uint16_t out_pwm_us[VP_MOTOR_COUNT]);
uint32_t vp_hal_sim_get_pwm_write_count(void);
uint32_t vp_hal_sim_get_pwm_rejected_count(void);
uint32_t vp_hal_sim_get_disarm_call_count(void);
uint32_t vp_hal_sim_get_watchdog_kicks(void);
uint32_t vp_hal_sim_get_crit_depth(void);
uint32_t vp_hal_sim_get_sim_mie(void);
void vp_hal_sim_set_sim_mie(uint32_t mie);

#endif /* VP_HAL_SIM_H */
