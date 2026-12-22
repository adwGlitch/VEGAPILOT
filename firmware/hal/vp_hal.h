#ifndef VP_HAL_H
#define VP_HAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "vp_types.h"

/* Authorization predicate evaluated by HAL before permitting non-disarmed PWM */
typedef bool (*vp_hal_motor_auth_fn_t)(const void *ctx);

/* Initialize HAL backend. Must be called once at startup before scheduler. */
vp_status_t vp_hal_init(void);

/* Monotonic time queries */
uint32_t vp_hal_micros(void);
uint32_t vp_hal_millis(void);

/*
 * Single-core critical section contract:
 * - Saves previous maskable-IRQ enable state (mstatus.MIE on RV32IM) and masks IRQs.
 * - Restores previous state ONLY if it was enabled prior to entry (nesting-safe).
 * - Does NOT mask NMI, synchronous traps, or protect against CPU lockup.
 * - Desktop SIL provides logical nesting-counter stubs.
 */
uint32_t vp_hal_critical_enter(void);
void vp_hal_critical_exit(uint32_t saved_mie);

/* Watchdog control */
void vp_hal_watchdog_kick(void);
bool vp_hal_watchdog_tripped(void);

/*
 * Motor PWM outputs (fail-closed authorization contract):
 * - No authorization callback registered OR callback returns false ->
 *   vp_hal_pwm_write_us() MUST force all channels to VP_PWM_DISARMED_US (1000 us)
 *   and return VP_ERR_SAFETY_LOCK.
 * - Desktop SIL builds NEVER actuate physical motor hardware.
 */
vp_status_t vp_hal_pwm_init(void);
void vp_hal_pwm_set_auth_callback(vp_hal_motor_auth_fn_t fn, const void *ctx);
bool vp_hal_pwm_is_authorized(void);
vp_status_t vp_hal_pwm_write_us(const uint16_t pwm_us[VP_MOTOR_COUNT]);
/*
 * Disarm all motor PWM channels immediately to VP_PWM_DISARMED_US (1000 us).
 * - Signature preserved for M1 compatibility (void return).
 * - Executes inside vp_hal_critical_enter/exit(), idempotent, zero heap, zero blocking.
 * - Software-only: does NOT protect against CPU lockup, NMI, bus fault, or ESC short.
 */
void vp_hal_pwm_disarm_all(void);

/* Sensor & RC acquisition */
vp_status_t vp_hal_read_imu(vp_imu_sample_t *out);
vp_status_t vp_hal_read_battery(vp_battery_sample_t *out);
vp_status_t vp_hal_read_rc(vp_rc_input_t *out);
vp_status_t vp_hal_read_gnss(vp_gnss_sample_t *out);

/* Transport-independent telemetry stream */
size_t vp_hal_telem_write(const uint8_t *data, size_t len);
size_t vp_hal_telem_read(uint8_t *buf, size_t max_len);

/* Diagnostic log output */
void vp_hal_log(const char *msg);

#endif /* VP_HAL_H */
