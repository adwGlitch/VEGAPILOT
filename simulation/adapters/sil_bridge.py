"""ctypes adapter binding to the M2 C99 vegapilot_autopilot_sil shared library."""

from __future__ import annotations

import ctypes
import platform
from pathlib import Path
from typing import Optional

from simulation.models.sensors import SynthesizedSensors


class ApSilStatus(ctypes.Structure):
    """Exact mirror of C struct vp_ap_sil_status_t."""

    _fields_ = [
        ("now_us", ctypes.c_uint32),
        ("arm_state", ctypes.c_uint8),
        ("active_mode", ctypes.c_uint8),
        ("setpoint_owner", ctypes.c_uint8),
        ("motors_allowed", ctypes.c_uint8),
        ("saturated", ctypes.c_uint8),
        ("rtl_state", ctypes.c_uint8),
        ("land_state", ctypes.c_uint8),
        ("nav_state", ctypes.c_uint8),
        ("nav_healthy", ctypes.c_uint8),
        ("att_valid", ctypes.c_uint8),
        ("landed_confirmed", ctypes.c_uint8),
        ("failsafe_flags", ctypes.c_uint32),
        ("latched_failsafes", ctypes.c_uint32),
        ("pwm_us", ctypes.c_uint16 * 4),
        ("motor_norm", ctypes.c_float * 4),
        ("att_roll_deg", ctypes.c_float),
        ("att_pitch_deg", ctypes.c_float),
        ("att_yaw_deg", ctypes.c_float),
        ("est_pos_ned_m", ctypes.c_float * 3),
        ("est_vel_ned_mps", ctypes.c_float * 3),
        ("est_alt_m", ctypes.c_float),
        ("est_vvel_mps", ctypes.c_float),
    ]


# Mirror of C vp_fm_id_t
FM_DISARMED = 0
FM_MANUAL = 1
FM_ALTITUDE_HOLD = 2
FM_POSITION_HOLD = 3
FM_AUTONOMOUS = 4
FM_RETURN_TO_HOME = 5
FM_LAND = 6
FM_DEGRADED = 7
FM_EMERGENCY_STOP = 8

# Mirror of C vp_arm_state_t
ARM_BOOT_INIT = 0
ARM_PREARM_FAIL = 1
ARM_DISARMED = 2
ARM_ARMED = 3
ARM_FAILSAFE_ACTIVE = 4
ARM_EMERGENCY_STOP = 5

# Mirror of C vp_rtl_state_t
RTL_IDLE = 0
RTL_CLIMB_TO_SAFE_ALT = 1
RTL_CRUISE_HOME = 2
RTL_FINAL_HOVER = 3
RTL_HANDOFF_TO_LAND = 4
RTL_ABORTED = 5

# Mirror of C vp_land_state_t
LAND_IDLE = 0
LAND_ALIGN_HOLD = 1
LAND_FAST_DESCENT = 2
LAND_FINAL_APPROACH = 3
LAND_TOUCHDOWN_CONFIRM = 4
LAND_COMPLETE = 5
LAND_ABORTED = 6


def default_autopilot_dll_path() -> Path:
    repo_root = Path(__file__).resolve().parents[2]
    ext = ".dll" if platform.system() == "Windows" else ".so"
    return repo_root / "build-sim" / f"vegapilot_autopilot_sil{ext}"


class AutopilotSILBridge:
    """Thin ctypes wrapper around the compiled C99 vegapilot_autopilot_sil library."""

    def __init__(self, dll_path: Optional[Path] = None) -> None:
        path = dll_path if dll_path is not None else default_autopilot_dll_path()
        if not path.exists():
            raise FileNotFoundError(
                f"Autopilot SIL library not found at {path}. Run scripts/build_sim.ps1 first."
            )
        self._lib = ctypes.CDLL(str(path))
        self._configure_signatures()

    def _configure_signatures(self) -> None:
        lib = self._lib
        lib.vp_ap_sil_init.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_float]
        lib.vp_ap_sil_init.restype = ctypes.c_int32

        lib.vp_ap_sil_step.argtypes = [ctypes.c_uint32]
        lib.vp_ap_sil_step.restype = ctypes.c_int32

        lib.vp_ap_sil_set_imu.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_imu.restype = None

        lib.vp_ap_sil_set_mag.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_mag.restype = None

        lib.vp_ap_sil_set_baro.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_baro.restype = None

        lib.vp_ap_sil_set_gnss.argtypes = [
            ctypes.c_uint32, ctypes.c_double, ctypes.c_double, ctypes.c_float,
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
            ctypes.c_uint8, ctypes.c_uint8, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_gnss.restype = None

        lib.vp_ap_sil_set_battery.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_battery.restype = None

        lib.vp_ap_sil_set_rc.argtypes = [
            ctypes.c_uint32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_bool,
        ]
        lib.vp_ap_sil_set_rc.restype = None

        lib.vp_ap_sil_set_landed.argtypes = [ctypes.c_bool]
        lib.vp_ap_sil_set_landed.restype = None

        lib.vp_ap_sil_force_watchdog_trip.argtypes = [ctypes.c_bool]
        lib.vp_ap_sil_force_watchdog_trip.restype = None

        lib.vp_ap_sil_command_arm.argtypes = []
        lib.vp_ap_sil_command_arm.restype = ctypes.c_int32

        lib.vp_ap_sil_command_disarm.argtypes = [ctypes.c_bool]
        lib.vp_ap_sil_command_disarm.restype = ctypes.c_int32

        lib.vp_ap_sil_command_mode.argtypes = [ctypes.c_uint8]
        lib.vp_ap_sil_command_mode.restype = ctypes.c_int32

        lib.vp_ap_sil_set_home_current.argtypes = []
        lib.vp_ap_sil_set_home_current.restype = ctypes.c_int32

        lib.vp_ap_sil_command_rtl.argtypes = []
        lib.vp_ap_sil_command_rtl.restype = ctypes.c_int32

        lib.vp_ap_sil_command_land.argtypes = []
        lib.vp_ap_sil_command_land.restype = ctypes.c_int32

        lib.vp_ap_sil_set_setpoint_ned.argtypes = [
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
        ]
        lib.vp_ap_sil_set_setpoint_ned.restype = ctypes.c_int32

        lib.vp_ap_sil_command_emergency_stop.argtypes = []
        lib.vp_ap_sil_command_emergency_stop.restype = None

        lib.vp_ap_sil_clear_emergency_stop.argtypes = []
        lib.vp_ap_sil_clear_emergency_stop.restype = ctypes.c_int32

        lib.vp_ap_sil_get_status.argtypes = [ctypes.POINTER(ApSilStatus)]
        lib.vp_ap_sil_get_status.restype = None

    def init(self, lat0_deg: float, lon0_deg: float, alt0_m: float, sea_level_pa: float = 101325.0) -> int:
        return int(self._lib.vp_ap_sil_init(lat0_deg, lon0_deg, alt0_m, sea_level_pa))

    def step(self, dt_us: int) -> int:
        return int(self._lib.vp_ap_sil_step(dt_us))

    def push_sensors(self, s: SynthesizedSensors) -> None:
        ts = s.ts_us & 0xFFFFFFFF
        if s.imu_ready:
            self._lib.vp_ap_sil_set_imu(
                ts, s.ax_mps2, s.ay_mps2, s.az_mps2, s.gx_rps, s.gy_rps, s.gz_rps, s.imu_valid
            )
        if s.mag_ready:
            self._lib.vp_ap_sil_set_mag(ts, s.mx_ut, s.my_ut, s.mz_ut, s.mag_valid)
        if s.baro_ready:
            self._lib.vp_ap_sil_set_baro(ts, s.pressure_pa, s.temperature_c, s.baro_valid)
        if s.gnss_ready:
            self._lib.vp_ap_sil_set_gnss(
                ts, s.lat_deg, s.lon_deg, s.alt_msl_m,
                s.vn_mps, s.ve_mps, s.vd_mps, s.gnss_vel_valid,
                s.gnss_fix_type, s.gnss_satellites, s.gnss_hdop, s.gnss_valid,
            )
        if s.batt_ready:
            self._lib.vp_ap_sil_set_battery(ts, s.voltage_v, s.current_a, s.remaining_pct, s.batt_valid)
        if s.rc_ready:
            self._lib.vp_ap_sil_set_rc(ts, s.rc_roll, s.rc_pitch, s.rc_yaw, s.rc_throttle, s.rc_link_ok)

    def set_landed(self, landed: bool) -> None:
        self._lib.vp_ap_sil_set_landed(landed)

    def force_watchdog_trip(self, tripped: bool) -> None:
        self._lib.vp_ap_sil_force_watchdog_trip(tripped)

    def command_arm(self) -> int:
        return int(self._lib.vp_ap_sil_command_arm())

    def command_disarm(self, force_emergency: bool = False) -> int:
        return int(self._lib.vp_ap_sil_command_disarm(force_emergency))

    def command_mode(self, vp_fm_id: int) -> int:
        return int(self._lib.vp_ap_sil_command_mode(vp_fm_id))

    def set_home_current(self) -> int:
        return int(self._lib.vp_ap_sil_set_home_current())

    def command_rtl(self) -> int:
        return int(self._lib.vp_ap_sil_command_rtl())

    def command_land(self) -> int:
        return int(self._lib.vp_ap_sil_command_land())

    def set_setpoint_ned(self, north_m: float, east_m: float, alt_m: float, yaw_deg: float = 0.0) -> int:
        return int(self._lib.vp_ap_sil_set_setpoint_ned(north_m, east_m, alt_m, yaw_deg))

    def command_emergency_stop(self) -> None:
        self._lib.vp_ap_sil_command_emergency_stop()

    def clear_emergency_stop(self) -> int:
        return int(self._lib.vp_ap_sil_clear_emergency_stop())

    def get_status(self) -> ApSilStatus:
        st = ApSilStatus()
        self._lib.vp_ap_sil_get_status(ctypes.byref(st))
        return st
