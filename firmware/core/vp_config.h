#ifndef VP_CONFIG_H
#define VP_CONFIG_H

/* Firmware identity */
#define VP_FIRMWARE_VERSION_MAJOR 0U
#define VP_FIRMWARE_VERSION_MINOR 2U
#define VP_FIRMWARE_VERSION_PATCH 0U

/* Quad-X motor configuration */
#define VP_MOTOR_COUNT            4U
#define VP_PWM_DISARMED_US        1000U
#define VP_PWM_MIN_US             1000U
#define VP_PWM_IDLE_ARMED_US      1050U
#define VP_PWM_MAX_US             2000U
#define VP_ARMED_IDLE_NORM        0.05f

/*
 * Scheduler configuration (M1 cooperative polled scheduler via vp_core_step).
 * Implemented & tested in M1: 250 Hz fast_ctl, 50 Hz safety_sup, 10 Hz heartbeat.
 * Target 400 Hz control loop / 1 kHz hardware timer tick is deferred pending
 * M2 controller implementation and Phase 7 RV32IM timing validation.
 */
#define VP_SCHEDULER_MAX_TASKS    16U
#define VP_FAST_LOOP_HZ           250U
#define VP_FAST_LOOP_PERIOD_US    (1000000U / VP_FAST_LOOP_HZ)
#define VP_SUPERVISOR_LOOP_HZ     50U
#define VP_SUPERVISOR_PERIOD_US   (1000000U / VP_SUPERVISOR_LOOP_HZ)
#define VP_HEARTBEAT_LOOP_HZ      10U
#define VP_HEARTBEAT_PERIOD_US    (1000000U / VP_HEARTBEAT_LOOP_HZ)

/* Safety & failsafe thresholds */
#define VP_WATCHDOG_TIMEOUT_MS     50U
#define VP_RC_TIMEOUT_MS           1000U
#define VP_GCS_TIMEOUT_MS          3000U
#define VP_GNSS_TIMEOUT_MS         2000U
#define VP_BATTERY_TIMEOUT_MS      2000U
#define VP_ATTITUDE_TIMEOUT_MS     50U
#define VP_IMU_TIMEOUT_MS          20U
#define VP_MAX_FUTURE_TIMESTAMP_US 4000U   /* Bounded 1-fast-tick skew tolerance */
#define VP_THROTTLE_ARM_MAX        0.05f
#define VP_BATT_ARM_MIN_V         14.0f   /* 4S LiPo safe pre-arm minimum */
#define VP_BATT_WARN_V            14.2f   /* ~3.55 V/cell */
#define VP_BATT_CRIT_V            13.4f   /* ~3.35 V/cell */
#define VP_GNSS_MIN_SATS          6U
#define VP_GNSS_MAX_HDOP          3.0f
#define VP_MAX_SAFE_TILT_DEG      65.0f

/* M2-SH1 Recovery authorization & evidence limits ([UNVALIDATED] pending bench/flight characterization) */
#define VP_CAPS_MAX_AGE_MS             50U
#define VP_TD_EVIDENCE_MAX_AGE_MS      50U
#define VP_LIFTOFF_EVIDENCE_MAX_AGE_MS 50U
#define VP_LIFTOFF_CONFIRM_MS          200U
#define VP_TD_CONFIRM_MS               600U
#define VP_FAULT_CLEAR_CONFIRM_MS      500U
#define VP_BATT_UNMON_LAND_GRACE_MS    5000U
#define VP_LAND_MAX_DURATION_MS        60000U
#define VP_AGL_TD_MAX_M                0.25f
#define VP_AGL_MIN_QUALITY             0.60f

/* Telemetry ring buffer sizing (static SRAM budget friendly) */
#define VP_TELEM_RING_BYTES       1024U

#endif /* VP_CONFIG_H */
