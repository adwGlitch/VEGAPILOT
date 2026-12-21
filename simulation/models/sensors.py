"""Multi-rate physical sensor suite synthesis (IMU, Mag, Baro, GNSS, Battery, RC)."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Optional, Tuple

from simulation.configuration.vehicle_params import VehicleParams
from simulation.models.actuators_battery import ActuatorBatteryState
from simulation.models.rigid_body_6dof import RigidBodyState, quat_rotate_vec_inv

# WGS-84 ellipsoid constants matching firmware/estimator/vp_gnss_proc.c
_WGS84_A_M = 6378137.0
_WGS84_E2 = 0.00669437999014


@dataclass
class SensorFaultConfig:
    """Explicit fault, bias, jump, and link-loss controls for SIL scenarios."""

    imu_valid: bool = True
    mag_valid: bool = True
    baro_valid: bool = True
    baro_bias_m: float = 0.0
    gnss_valid: bool = True
    gnss_vel_valid: bool = True
    gnss_fix_type: int = 3
    gnss_satellites: int = 10
    gnss_hdop: float = 0.9
    gnss_jump_ned_m: Tuple[float, float] = (0.0, 0.0)
    rc_link_ok: bool = True
    batt_valid: bool = True
    batt_override_v: Optional[float] = None
    noise_enabled: bool = True


@dataclass(frozen=True)
class SynthesizedSensors:
    """Latest synthesized sensor batch with per-sensor fire flags for this tick."""

    ts_us: int
    imu_ready: bool
    ax_mps2: float
    ay_mps2: float
    az_mps2: float
    gx_rps: float
    gy_rps: float
    gz_rps: float
    imu_valid: bool

    mag_ready: bool
    mx_ut: float
    my_ut: float
    mz_ut: float
    mag_valid: bool

    baro_ready: bool
    pressure_pa: float
    temperature_c: float
    baro_valid: bool

    gnss_ready: bool
    lat_deg: float
    lon_deg: float
    alt_msl_m: float
    vn_mps: float
    ve_mps: float
    vd_mps: float
    gnss_vel_valid: bool
    gnss_fix_type: int
    gnss_satellites: int
    gnss_hdop: float
    gnss_valid: bool

    batt_ready: bool
    voltage_v: float
    current_a: float
    remaining_pct: float
    batt_valid: bool

    rc_ready: bool
    rc_roll: float
    rc_pitch: float
    rc_yaw: float
    rc_throttle: float
    rc_link_ok: bool


class SensorSuite:
    """Deterministic multi-rate sensor synthesizer driven from 6-DOF truth state."""

    def __init__(self, params: VehicleParams, seed: int = 42) -> None:
        self._params = params
        self._rng = random.Random(seed)
        lat0_rad = math.radians(params.sensors.origin_lat_deg)
        sin_lat = math.sin(lat0_rad)
        cos_lat = max(1e-6, math.cos(lat0_rad))
        w = math.sqrt(max(1e-9, 1.0 - _WGS84_E2 * sin_lat * sin_lat))
        self._rn_m = (_WGS84_A_M * (1.0 - _WGS84_E2)) / (w * w * w)
        self._rm_cos_lat_m = (_WGS84_A_M / w) * cos_lat

        self._last_imu_us: Optional[int] = None
        self._last_baro_us: Optional[int] = None
        self._last_gnss_us: Optional[int] = None
        self._last_batt_us: Optional[int] = None
        self._last_rc_us: Optional[int] = None

        self._imu_period_us = max(1000, int(round(1_000_000 / params.sensors.imu_rate_hz)))
        self._baro_period_us = max(1000, int(round(1_000_000 / params.sensors.baro_rate_hz)))
        self._gnss_period_us = max(1000, int(round(1_000_000 / params.sensors.gnss_rate_hz)))
        self._batt_period_us = max(1000, int(round(1_000_000 / params.sensors.batt_rate_hz)))
        self._rc_period_us = max(1000, int(round(1_000_000 / params.sensors.rc_rate_hz)))

    def _gauss(self, std: float, faults: SensorFaultConfig) -> float:
        if not faults.noise_enabled or std <= 0.0:
            return 0.0
        return self._rng.gauss(0.0, std)

    @staticmethod
    def _due(now_us: int, last_us: Optional[int], period_us: int) -> bool:
        if last_us is None:
            return True
        return ((now_us - last_us) & 0xFFFFFFFF) >= period_us

    def sample(
        self,
        now_us: int,
        rb: RigidBodyState,
        act: ActuatorBatteryState,
        faults: SensorFaultConfig,
    ) -> SynthesizedSensors:
        s = self._params.sensors
        alt_agl_m = -rb.pos_ned_m[2]

        imu_due = self._due(now_us, self._last_imu_us, self._imu_period_us)
        if imu_due:
            self._last_imu_us = now_us

        baro_due = self._due(now_us, self._last_baro_us, self._baro_period_us)
        if baro_due:
            self._last_baro_us = now_us

        gnss_due = self._due(now_us, self._last_gnss_us, self._gnss_period_us)
        if gnss_due:
            self._last_gnss_us = now_us

        batt_due = self._due(now_us, self._last_batt_us, self._batt_period_us)
        if batt_due:
            self._last_batt_us = now_us

        rc_due = self._due(now_us, self._last_rc_us, self._rc_period_us)
        if rc_due:
            self._last_rc_us = now_us

        ax = rb.specific_force_body_mps2[0] + self._gauss(s.accel_noise_std_mps2, faults)
        ay = rb.specific_force_body_mps2[1] + self._gauss(s.accel_noise_std_mps2, faults)
        az = rb.specific_force_body_mps2[2] + self._gauss(s.accel_noise_std_mps2, faults)
        gx = rb.omega_body_rps[0] + self._gauss(s.gyro_noise_std_rps, faults)
        gy = rb.omega_body_rps[1] + self._gauss(s.gyro_noise_std_rps, faults)
        gz = rb.omega_body_rps[2] + self._gauss(s.gyro_noise_std_rps, faults)

        mag_body = quat_rotate_vec_inv(rb.q_body_to_ned, s.mag_ned_ut)
        mx = mag_body[0] + self._gauss(s.mag_noise_std_ut, faults)
        my = mag_body[1] + self._gauss(s.mag_noise_std_ut, faults)
        mz = mag_body[2] + self._gauss(s.mag_noise_std_ut, faults)

        alt_baro_abs = s.origin_alt_m + alt_agl_m + faults.baro_bias_m + self._gauss(s.baro_noise_std_m, faults)
        isa_ratio = max(0.1, 1.0 - (alt_baro_abs / 44330.0))
        pressure_pa = s.sea_level_pa * (isa_ratio ** (1.0 / 0.19029495))

        north_meas = rb.pos_ned_m[0] + faults.gnss_jump_ned_m[0] + self._gauss(s.gnss_pos_noise_std_m, faults)
        east_meas = rb.pos_ned_m[1] + faults.gnss_jump_ned_m[1] + self._gauss(s.gnss_pos_noise_std_m, faults)
        alt_msl_meas = s.origin_alt_m + alt_agl_m + self._gauss(s.gnss_pos_noise_std_m * 1.5, faults)
        lat_deg = s.origin_lat_deg + math.degrees(north_meas / self._rn_m)
        lon_deg = s.origin_lon_deg + math.degrees(east_meas / self._rm_cos_lat_m)
        vn = rb.vel_ned_mps[0] + self._gauss(s.gnss_vel_noise_std_mps, faults)
        ve = rb.vel_ned_mps[1] + self._gauss(s.gnss_vel_noise_std_mps, faults)
        vd = rb.vel_ned_mps[2] + self._gauss(s.gnss_vel_noise_std_mps, faults)

        voltage_v = faults.batt_override_v if faults.batt_override_v is not None else act.voltage_v

        return SynthesizedSensors(
            ts_us=now_us,
            imu_ready=imu_due,
            ax_mps2=ax,
            ay_mps2=ay,
            az_mps2=az,
            gx_rps=gx,
            gy_rps=gy,
            gz_rps=gz,
            imu_valid=faults.imu_valid,
            mag_ready=imu_due,
            mx_ut=mx,
            my_ut=my,
            mz_ut=mz,
            mag_valid=faults.mag_valid,
            baro_ready=baro_due,
            pressure_pa=pressure_pa,
            temperature_c=s.temp_c,
            baro_valid=faults.baro_valid,
            gnss_ready=gnss_due,
            lat_deg=lat_deg,
            lon_deg=lon_deg,
            alt_msl_m=alt_msl_meas,
            vn_mps=vn,
            ve_mps=ve,
            vd_mps=vd,
            gnss_vel_valid=faults.gnss_vel_valid,
            gnss_fix_type=faults.gnss_fix_type,
            gnss_satellites=faults.gnss_satellites,
            gnss_hdop=faults.gnss_hdop,
            gnss_valid=faults.gnss_valid,
            batt_ready=batt_due,
            voltage_v=voltage_v,
            current_a=act.current_a,
            remaining_pct=act.soc * 100.0,
            batt_valid=faults.batt_valid,
            rc_ready=rc_due,
            rc_roll=0.0,
            rc_pitch=0.0,
            rc_yaw=0.0,
            rc_throttle=0.0,
            rc_link_ok=faults.rc_link_ok,
        )
