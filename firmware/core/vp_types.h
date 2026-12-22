#ifndef VP_TYPES_H
#define VP_TYPES_H

#include <stdbool.h>
#include <stdint.h>
#include "vp_config.h"

typedef enum {
    VP_OK = 0,
    VP_ERR_INVALID_ARG = -1,
    VP_ERR_STATE = -2,
    VP_ERR_FULL = -3,
    VP_ERR_TIMEOUT = -4,
    VP_ERR_SAFETY_LOCK = -5,
    VP_ERR_NAN = -6
} vp_status_t;

typedef enum {
    VP_ARM_BOOT_INIT = 0,
    VP_ARM_PREARM_FAIL = 1,
    VP_ARM_DISARMED = 2,
    VP_ARM_ARMED = 3,
    VP_ARM_FAILSAFE_ACTIVE = 4,
    VP_ARM_EMERGENCY_STOP = 5
} vp_arm_state_t;

typedef enum {
    VP_MODE_MANUAL_STABILIZE = 0,
    VP_MODE_ALT_HOLD = 1,
    VP_MODE_POS_HOLD = 2,
    VP_MODE_AUTO_MISSION = 3,
    VP_MODE_RTL = 4,
    VP_MODE_LAND = 5,
    VP_MODE_EMERGENCY_STOP = 6
} vp_flight_mode_t;

/* Failsafe condition bitmask (Rule 8.44) */
enum {
    VP_FS_NONE           = 0U,
    VP_FS_LOW_BATT_WARN  = (1U << 0),
    VP_FS_LOW_BATT_CRIT  = (1U << 1),
    VP_FS_RC_LOSS        = (1U << 2),
    VP_FS_GCS_LOSS       = (1U << 3),
    VP_FS_GNSS_LOSS      = (1U << 4),
    VP_FS_IMU_FAULT      = (1U << 5),
    VP_FS_ATTITUDE_LIMIT = (1U << 6),
    VP_FS_WATCHDOG       = (1U << 7),
    VP_FS_MISSION_ABORT  = (1U << 8),
    VP_FS_BATT_FAULT       = (1U << 9),
    VP_FS_ATTITUDE_FAULT   = (1U << 10),
    VP_FS_LAND_TIMEOUT     = (1U << 11),
    VP_FS_PROPULSION_FAULT = (1U << 12)
};

/* Pre-arm check bitmask (1 = passing) */
enum {
    VP_PREARM_IMU_OK      = (1U << 0),
    VP_PREARM_BATT_OK     = (1U << 1),
    VP_PREARM_RC_OK       = (1U << 2),
    VP_PREARM_THROTTLE_OK = (1U << 3),
    VP_PREARM_NO_FS_OK    = (1U << 4),
    VP_PREARM_WDT_OK      = (1U << 5),
    VP_PREARM_ATT_OK      = (1U << 6),
    VP_PREARM_ALL_OK      = 0x7FU
};

typedef struct {
    uint32_t timestamp_us;
    float accel_mps2[3];
    float gyro_rps[3];
    bool valid;
} vp_imu_sample_t;

typedef struct {
    uint32_t timestamp_us;
    float voltage_v;
    float current_a;
    float remaining_pct;
    bool valid;
} vp_battery_sample_t;

typedef struct {
    uint32_t timestamp_us;
    float roll;       /* [-1, 1] */
    float pitch;      /* [-1, 1] */
    float yaw;        /* [-1, 1] */
    float throttle;   /* [0, 1]  */
    bool link_ok;
} vp_rc_input_t;

typedef struct {
    uint32_t timestamp_us;
    double lat_deg;
    double lon_deg;
    float alt_m;
    uint8_t fix_type;   /* 0=none, 2=2D, 3=3D */
    uint8_t satellites;
    float hdop;
    bool valid;
} vp_gnss_sample_t;

typedef struct {
    float norm[VP_MOTOR_COUNT];
    uint16_t pwm_us[VP_MOTOR_COUNT];
    bool saturated;
} vp_motor_output_t;

typedef struct {
    uint32_t timestamp_us;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    bool valid;
} vp_attitude_t;

#endif /* VP_TYPES_H */
