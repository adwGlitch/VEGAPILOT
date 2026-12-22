#include "vp_hal.h"
#include "vp_hal_sim.h"
#include <string.h>

typedef struct {
    uint32_t sim_time_us;
    vp_imu_sample_t imu;
    vp_battery_sample_t battery;
    vp_rc_input_t rc;
    vp_gnss_sample_t gnss;
    uint16_t motors_us[VP_MOTOR_COUNT];
    uint32_t pwm_write_count;
    uint32_t pwm_rejected_count;
    uint32_t disarm_call_count;
    uint32_t watchdog_kicks;
    uint32_t crit_depth;
    uint32_t crit_sim_mie;
    bool watchdog_tripped;
    vp_hal_motor_auth_fn_t motor_auth_fn;
    const void *motor_auth_ctx;
    uint8_t telem_tx_ring[VP_TELEM_RING_BYTES];
    size_t telem_tx_head;
    size_t telem_tx_tail;
    uint8_t telem_rx_ring[VP_TELEM_RING_BYTES];
    size_t telem_rx_head;
    size_t telem_rx_tail;
    bool initialized;
} vp_sim_hal_state_t;

static vp_sim_hal_state_t g_sim;

void vp_hal_sim_reset(void) {
    memset(&g_sim, 0, sizeof(g_sim));
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        g_sim.motors_us[i] = VP_PWM_DISARMED_US;
    }
    g_sim.crit_sim_mie = 1U;
}

uint32_t vp_hal_critical_enter(void) {
    uint32_t prev = g_sim.crit_sim_mie;
    g_sim.crit_sim_mie = 0U;
    g_sim.crit_depth++;
    return prev;
}

void vp_hal_critical_exit(uint32_t saved_mie) {
    if (g_sim.crit_depth > 0U) {
        g_sim.crit_depth--;
    }
    if (saved_mie != 0U) {
        g_sim.crit_sim_mie = 1U;
    }
}

uint32_t vp_hal_sim_get_crit_depth(void) {
    return g_sim.crit_depth;
}

uint32_t vp_hal_sim_get_sim_mie(void) {
    return g_sim.crit_sim_mie;
}

void vp_hal_sim_set_sim_mie(uint32_t mie) {
    g_sim.crit_sim_mie = (mie != 0U) ? 1U : 0U;
}

vp_status_t vp_hal_init(void) {
    vp_hal_sim_reset();
    g_sim.initialized = true;
    return VP_OK;
}

uint32_t vp_hal_micros(void) {
    return g_sim.sim_time_us;
}

uint32_t vp_hal_millis(void) {
    return g_sim.sim_time_us / 1000U;
}

void vp_hal_watchdog_kick(void) {
    g_sim.watchdog_kicks++;
}

bool vp_hal_watchdog_tripped(void) {
    return g_sim.watchdog_tripped;
}

vp_status_t vp_hal_pwm_init(void) {
    vp_hal_pwm_disarm_all();
    return VP_OK;
}

void vp_hal_pwm_set_auth_callback(vp_hal_motor_auth_fn_t fn, const void *ctx) {
    uint32_t key = vp_hal_critical_enter();
    g_sim.motor_auth_fn = fn;
    g_sim.motor_auth_ctx = ctx;
    vp_hal_critical_exit(key);
}

bool vp_hal_pwm_is_authorized(void) {
    if (g_sim.motor_auth_fn == NULL) {
        return false;
    }
    return g_sim.motor_auth_fn(g_sim.motor_auth_ctx);
}

vp_status_t vp_hal_pwm_write_us(const uint16_t pwm_us[VP_MOTOR_COUNT]) {
    if (pwm_us == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    uint32_t key = vp_hal_critical_enter();
    if (!vp_hal_pwm_is_authorized()) {
        for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
            g_sim.motors_us[i] = VP_PWM_DISARMED_US;
        }
        g_sim.pwm_rejected_count++;
        vp_hal_critical_exit(key);
        return VP_ERR_SAFETY_LOCK;
    }
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        uint16_t val = pwm_us[i];
        if (val < VP_PWM_MIN_US) {
            val = VP_PWM_MIN_US;
        } else if (val > VP_PWM_MAX_US) {
            val = VP_PWM_MAX_US;
        }
        g_sim.motors_us[i] = val;
    }
    g_sim.pwm_write_count++;
    vp_hal_critical_exit(key);
    return VP_OK;
}

void vp_hal_pwm_disarm_all(void) {
    uint32_t key = vp_hal_critical_enter();
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        g_sim.motors_us[i] = VP_PWM_DISARMED_US;
    }
    g_sim.disarm_call_count++;
    vp_hal_critical_exit(key);
}

vp_status_t vp_hal_read_imu(vp_imu_sample_t *out) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *out = g_sim.imu;
    return VP_OK;
}

vp_status_t vp_hal_read_battery(vp_battery_sample_t *out) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *out = g_sim.battery;
    return VP_OK;
}

vp_status_t vp_hal_read_rc(vp_rc_input_t *out) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *out = g_sim.rc;
    return VP_OK;
}

vp_status_t vp_hal_read_gnss(vp_gnss_sample_t *out) {
    if (out == NULL) {
        return VP_ERR_INVALID_ARG;
    }
    *out = g_sim.gnss;
    return VP_OK;
}

size_t vp_hal_telem_write(const uint8_t *data, size_t len) {
    if (data == NULL || len == 0U) {
        return 0U;
    }
    size_t written = 0U;
    for (size_t i = 0U; i < len; ++i) {
        size_t next = (g_sim.telem_tx_head + 1U) % VP_TELEM_RING_BYTES;
        if (next == g_sim.telem_tx_tail) {
            break;
        }
        g_sim.telem_tx_ring[g_sim.telem_tx_head] = data[i];
        g_sim.telem_tx_head = next;
        written++;
    }
    return written;
}

size_t vp_hal_telem_read(uint8_t *buf, size_t max_len) {
    if (buf == NULL || max_len == 0U) {
        return 0U;
    }
    size_t count = 0U;
    while (count < max_len && g_sim.telem_rx_tail != g_sim.telem_rx_head) {
        buf[count] = g_sim.telem_rx_ring[g_sim.telem_rx_tail];
        g_sim.telem_rx_tail = (g_sim.telem_rx_tail + 1U) % VP_TELEM_RING_BYTES;
        count++;
    }
    return count;
}

void vp_hal_log(const char *msg) {
    (void)msg;
}

void vp_hal_sim_advance_time_us(uint32_t dt_us) {
    g_sim.sim_time_us += dt_us;
}

void vp_hal_sim_set_imu(const vp_imu_sample_t *sample) {
    if (sample != NULL) {
        g_sim.imu = *sample;
    }
}

void vp_hal_sim_set_battery(const vp_battery_sample_t *sample) {
    if (sample != NULL) {
        g_sim.battery = *sample;
    }
}

void vp_hal_sim_set_rc(const vp_rc_input_t *rc) {
    if (rc != NULL) {
        g_sim.rc = *rc;
    }
}

void vp_hal_sim_set_gnss(const vp_gnss_sample_t *gnss) {
    if (gnss != NULL) {
        g_sim.gnss = *gnss;
    }
}

void vp_hal_sim_force_watchdog_trip(bool tripped) {
    g_sim.watchdog_tripped = tripped;
}

void vp_hal_sim_get_motors_us(uint16_t out_pwm_us[VP_MOTOR_COUNT]) {
    if (out_pwm_us == NULL) {
        return;
    }
    for (uint32_t i = 0U; i < VP_MOTOR_COUNT; ++i) {
        out_pwm_us[i] = g_sim.motors_us[i];
    }
}

uint32_t vp_hal_sim_get_pwm_write_count(void) {
    return g_sim.pwm_write_count;
}

uint32_t vp_hal_sim_get_pwm_rejected_count(void) {
    return g_sim.pwm_rejected_count;
}

uint32_t vp_hal_sim_get_disarm_call_count(void) {
    return g_sim.disarm_call_count;
}

uint32_t vp_hal_sim_get_watchdog_kicks(void) {
    return g_sim.watchdog_kicks;
}
