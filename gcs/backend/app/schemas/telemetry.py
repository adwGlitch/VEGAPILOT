"""Telemetry, sensor health, vehicle status, and WebSocket envelope Pydantic models."""

from __future__ import annotations

from typing import Any, Literal, Optional
from pydantic import BaseModel, Field


class PositionTelemetry(BaseModel):
    lat_deg: Optional[float] = None
    lon_deg: Optional[float] = None
    relative_altitude_m: Optional[float] = None
    north_m: Optional[float] = None
    east_m: Optional[float] = None
    down_m: Optional[float] = None


class VelocityTelemetry(BaseModel):
    ground_speed_mps: Optional[float] = None
    vertical_speed_mps: Optional[float] = None
    north_mps: Optional[float] = None
    east_mps: Optional[float] = None
    down_mps: Optional[float] = None


class AttitudeTelemetry(BaseModel):
    roll_deg: Optional[float] = None
    pitch_deg: Optional[float] = None
    yaw_deg: Optional[float] = None
    valid: Optional[bool] = None


class BatteryTelemetry(BaseModel):
    voltage_v: Optional[float] = None
    current_a: Optional[float] = None
    percentage: Optional[float] = None
    source: Literal["SIMULATED_PLANT", "UNAVAILABLE"] = "UNAVAILABLE"


class GnssTelemetry(BaseModel):
    fix_type: Optional[int] = None
    satellites: Optional[int] = None
    hdop: Optional[float] = None
    nav_state: Optional[str] = None
    nav_healthy: Optional[bool] = None
    source: Literal["SIMULATED_PLANT", "UNAVAILABLE"] = "UNAVAILABLE"


class ActuatorsTelemetry(BaseModel):
    pwm_us: Optional[list[int]] = None
    motor_norm: Optional[list[float]] = None
    saturated: Optional[bool] = None


class SensorChannelHealth(BaseModel):
    state: Literal["HEALTHY", "FAULT", "STALE", "UNAVAILABLE"]
    valid: Optional[bool] = None
    last_sample_us: Optional[int] = None
    detail: Optional[str] = None


class SensorHealthMatrix(BaseModel):
    imu: SensorChannelHealth
    barometer: SensorChannelHealth
    gnss: SensorChannelHealth
    magnetometer: SensorChannelHealth
    rc: SensorChannelHealth


class CapabilitiesStatus(BaseModel):
    arm_supported: bool
    mode_supported: bool
    guided_setpoint_supported: bool
    rtl_supported: bool
    land_supported: bool
    mission_upload_supported: bool


class FailsafeTelemetry(BaseModel):
    flags_bitmask: int = 0
    latched_bitmask: int = 0
    active_labels: list[str] = Field(default_factory=list)
    latched_labels: list[str] = Field(default_factory=list)
    emergency_stop: bool = False
    capabilities: CapabilitiesStatus


class MissionTelemetry(BaseModel):
    active_mission_id: Optional[str] = None
    state: Literal["EMPTY", "STAGED_GCS_PREVIEW", "UNAVAILABLE_IN_SIL_ABI"] = "EMPTY"
    current_waypoint: Optional[int] = None
    waypoint_count: Optional[int] = None
    firmware_accepted: bool = False
    note: str = "No autonomous mission uploaded to firmware."


class SimulationSummary(BaseModel):
    status: Literal["STOPPED", "RUNNING", "PAUSED", "ERROR"]
    scenario_name: Optional[str] = None
    elapsed_sim_s: float = 0.0
    speed_multiplier: float = 1.0
    dll_loaded: bool = False
    wind_ned_mps: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class TelemetryPayload(BaseModel):
    schema_version: str = "1.0.0"
    timestamp_ms: int
    sim_time_us: Optional[int] = None
    sequence: int
    connection_state: Literal["CONNECTED", "STALE", "DISCONNECTED"]
    stale_threshold_ms: int = 1500
    data_source: Literal["SIM_SIL", "UNAVAILABLE"]
    armed_state: Optional[str] = None
    motors_allowed: Optional[bool] = None
    flight_mode: Optional[str] = None
    setpoint_owner: Optional[str] = None
    rtl_state: Optional[str] = None
    land_state: Optional[str] = None
    landed_confirmed: Optional[bool] = None
    home_position: Optional[PositionTelemetry] = None
    position: PositionTelemetry
    velocity: VelocityTelemetry
    attitude: AttitudeTelemetry
    battery: BatteryTelemetry
    gnss: GnssTelemetry
    actuators: ActuatorsTelemetry
    sensor_health: SensorHealthMatrix
    failsafe: FailsafeTelemetry
    mission: MissionTelemetry
    simulation: SimulationSummary


WsMessageType = Literal[
    "telemetry",
    "vehicle_status",
    "mission_status",
    "alert",
    "simulation_status",
    "connection_status",
    "system_event",
]


class WsEnvelope(BaseModel):
    schema_version: str = "1.0.0"
    type: WsMessageType
    timestamp_ms: int
    sequence: int
    data: dict[str, Any]
