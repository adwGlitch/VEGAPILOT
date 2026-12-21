"""Vehicle, actuator, aerodynamic, battery, ground-contact, and sensor parameters."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Tuple


@dataclass(frozen=True)
class MotorActuatorParams:
    """First-order ESC/rotor lag and per-motor efficiency parameters."""

    tau_m_s: float = 0.04
    eff_scale: Tuple[float, float, float, float] = (1.0, 1.0, 1.0, 1.0)
    pwm_min_us: int = 1000
    pwm_max_us: int = 2000
    pwm_idle_armed_us: int = 1050


@dataclass(frozen=True)
class BatteryParams:
    """4S LiPo open-circuit voltage curve and internal resistance sag model."""

    v_full: float = 16.8
    v_nom: float = 14.8
    v_empty: float = 13.5
    r_internal_ohm: float = 0.020
    capacity_mah: float = 4500.0
    idle_current_a: float = 1.2
    full_throttle_motor_current_a: float = 14.0
    thrust_voltage_exponent: float = 1.0
    initial_soc: float = 0.92
    min_terminal_v: float = 10.5


@dataclass(frozen=True)
class AeroDragParams:
    """Linear and quadratic parasitic aerodynamic drag + angular damping."""

    lin_drag_horiz_per_s: float = 0.25
    quad_drag_horiz_per_m: float = 0.04
    lin_drag_vert_per_s: float = 0.35
    quad_drag_vert_per_m: float = 0.06
    ang_damp_per_s: Tuple[float, float, float] = (1.2, 1.2, 1.0)


@dataclass(frozen=True)
class GroundContactParams:
    """Penalty spring-damper ground contact plane at altitude <= ground_alt_m."""

    ground_alt_m: float = 0.0
    stiffness_per_s2: float = 900.0
    damping_per_s: float = 60.0
    friction_coeff: float = 0.65
    restitution: float = 0.05
    ang_friction_per_s: float = 12.0
    contact_vel_thresh_mps: float = 0.05
    grounded_alt_tol_m: float = 0.03


@dataclass(frozen=True)
class SensorParams:
    """Multi-rate sensor synthesis rates, origin, and noise standard deviations."""

    imu_rate_hz: int = 250
    baro_rate_hz: int = 50
    gnss_rate_hz: int = 10
    batt_rate_hz: int = 50
    rc_rate_hz: int = 50
    sea_level_pa: float = 101325.0
    temp_c: float = 20.0
    mag_ned_ut: Tuple[float, float, float] = (24.0, 0.0, 40.0)
    origin_lat_deg: float = 13.0
    origin_lon_deg: float = 77.5
    origin_alt_m: float = 900.0
    accel_noise_std_mps2: float = 0.02
    gyro_noise_std_rps: float = 0.002
    mag_noise_std_ut: float = 0.1
    baro_noise_std_m: float = 0.08
    gnss_pos_noise_std_m: float = 0.25
    gnss_vel_noise_std_mps: float = 0.05


@dataclass(frozen=True)
class VehicleParams:
    """Complete Quad-X 6-DOF vehicle physical configuration."""

    mass_kg: float = 1.5
    gravity_mps2: float = 9.80665
    twr_nominal: float = 2.0
    arm_length_m: float = 0.225
    inertia_kgm2: Tuple[float, float, float] = (0.075, 0.075, 0.085)
    yaw_torque_arm_m: float = 0.08
    motors: MotorActuatorParams = field(default_factory=MotorActuatorParams)
    battery: BatteryParams = field(default_factory=BatteryParams)
    aero: AeroDragParams = field(default_factory=AeroDragParams)
    ground: GroundContactParams = field(default_factory=GroundContactParams)
    sensors: SensorParams = field(default_factory=SensorParams)

    @property
    def max_thrust_per_motor_n(self) -> float:
        """Maximum nominal thrust (N) per motor at v_nom."""
        return (self.twr_nominal * self.mass_kg * self.gravity_mps2) / 4.0

    @property
    def moment_arm_xy_m(self) -> float:
        """Quad-X roll/pitch lever arm L / sqrt(2)."""
        return self.arm_length_m * 0.7071067811865475
