#ifndef VP_AUTOPILOT_SIL_API_H
#define VP_AUTOPILOT_SIL_API_H

#include <stdbool.h>
#include <stdint.h>

#ifdef _WIN32
  #ifdef VEGAPILOT_AP_SIL_BUILD_DLL
    #define VP_AP_SIL_API __declspec(dllexport)
  #else
    #define VP_AP_SIL_API __declspec(dllimport)
  #endif
#else
  #define VP_AP_SIL_API
#endif

typedef struct {
    uint32_t now_us;
    uint8_t arm_state;
    uint8_t active_mode;
    uint8_t setpoint_owner;
    uint8_t motors_allowed;
    uint8_t saturated;
    uint8_t rtl_state;
    uint8_t land_state;
    uint8_t nav_state;
    uint8_t nav_healthy;
    uint8_t att_valid;
    uint8_t landed_confirmed;
    uint32_t failsafe_flags;
    uint32_t latched_failsafes;
    uint16_t pwm_us[4];
    float motor_norm[4];
    float att_roll_deg;
    float att_pitch_deg;
    float att_yaw_deg;
    float est_pos_ned_m[3];
    float est_vel_ned_mps[3];
    float est_alt_m;
    float est_vvel_mps;
} vp_ap_sil_status_t;

VP_AP_SIL_API int32_t vp_ap_sil_init(
    double lat0_deg,
    double lon0_deg,
    double alt0_m,
    float sea_level_pa
);
VP_AP_SIL_API int32_t vp_ap_sil_step(uint32_t dt_us);

VP_AP_SIL_API void vp_ap_sil_set_imu(
    uint32_t ts_us,
    float ax_mps2,
    float ay_mps2,
    float az_mps2,
    float gx_rps,
    float gy_rps,
    float gz_rps,
    bool valid
);
VP_AP_SIL_API void vp_ap_sil_set_mag(
    uint32_t ts_us,
    float mx_ut,
    float my_ut,
    float mz_ut,
    bool valid
);
VP_AP_SIL_API void vp_ap_sil_set_baro(
    uint32_t ts_us,
    float pressure_pa,
    float temperature_c,
    bool valid
);
VP_AP_SIL_API void vp_ap_sil_set_gnss(
    uint32_t ts_us,
    double lat_deg,
    double lon_deg,
    float alt_m,
    float vn_mps,
    float ve_mps,
    float vd_mps,
    bool vel_valid,
    uint8_t fix_type,
    uint8_t satellites,
    float hdop,
    bool valid
);
VP_AP_SIL_API void vp_ap_sil_set_battery(
    uint32_t ts_us,
    float voltage_v,
    float current_a,
    float remaining_pct,
    bool valid
);
VP_AP_SIL_API void vp_ap_sil_set_rc(
    uint32_t ts_us,
    float roll,
    float pitch,
    float yaw,
    float throttle,
    bool link_ok
);
VP_AP_SIL_API void vp_ap_sil_set_landed(bool landed);
VP_AP_SIL_API void vp_ap_sil_force_watchdog_trip(bool tripped);

VP_AP_SIL_API int32_t vp_ap_sil_command_arm(void);
VP_AP_SIL_API int32_t vp_ap_sil_command_disarm(bool force_emergency);
VP_AP_SIL_API int32_t vp_ap_sil_command_mode(uint8_t vp_fm_id);
VP_AP_SIL_API int32_t vp_ap_sil_set_home_current(void);
VP_AP_SIL_API int32_t vp_ap_sil_command_rtl(void);
VP_AP_SIL_API int32_t vp_ap_sil_command_land(void);
VP_AP_SIL_API int32_t vp_ap_sil_set_setpoint_ned(
    float north_m,
    float east_m,
    float alt_m,
    float yaw_deg
);
VP_AP_SIL_API void vp_ap_sil_command_emergency_stop(void);
VP_AP_SIL_API int32_t vp_ap_sil_clear_emergency_stop(void);

VP_AP_SIL_API void vp_ap_sil_get_status(vp_ap_sil_status_t *out);

#endif /* VP_AUTOPILOT_SIL_API_H */
