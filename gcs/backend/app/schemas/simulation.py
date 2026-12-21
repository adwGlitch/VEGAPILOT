"""Simulation lifecycle, preset selection, command routing, and fault injection schemas."""

from __future__ import annotations

import math
from typing import Literal, Optional
from pydantic import BaseModel, ConfigDict, Field, field_validator


class SimulationStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    preset: Literal[
        "free_flight",
        "hover_and_step",
        "rtl_full",
        "rtl_headwind_gust",
        "rtl_gnss_outage",
        "landing_baro_sag",
        "estop_cut",
        "motor_degradation",
    ] = "free_flight"
    speed_multiplier: float = Field(default=1.0, ge=0.25, le=5.0)
    wind_ned_mps: Optional[list[float]] = Field(default=None, min_length=3, max_length=3)
    noise_enabled: bool = True

    @field_validator("wind_ned_mps")
    @classmethod
    def validate_wind(cls, v: Optional[list[float]]) -> Optional[list[float]]:
        if v is None:
            return None
        for val in v:
            if not math.isfinite(val) or val < -50.0 or val > 50.0:
                raise ValueError("wind_ned_mps components must be finite within [-50.0, 50.0] m/s")
        return v


class SimulationCommandRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    command: Literal[
        "arm",
        "disarm",
        "mode",
        "setpoint_ned",
        "set_home",
        "rtl",
        "land",
        "emergency_stop",
        "clear_emergency_stop",
    ]
    mode_name: Optional[Literal["MANUAL", "ALTITUDE_HOLD", "POSITION_HOLD"]] = None
    force_emergency_disarm: bool = False
    north_m: Optional[float] = Field(default=None, ge=-1000.0, le=1000.0)
    east_m: Optional[float] = Field(default=None, ge=-1000.0, le=1000.0)
    alt_m: Optional[float] = Field(default=None, ge=0.0, le=120.0)
    yaw_deg: float = Field(default=0.0, ge=-180.0, le=180.0)


class SimulationCommandResponse(BaseModel):
    command: str
    accepted: bool
    fw_status_code: int
    message: str


class SimulationFaultRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    wind_ned_mps: Optional[list[float]] = Field(default=None, min_length=3, max_length=3)
    imu_valid: Optional[bool] = None
    mag_valid: Optional[bool] = None
    baro_valid: Optional[bool] = None
    baro_bias_m: Optional[float] = Field(default=None, ge=-15.0, le=15.0)
    gnss_valid: Optional[bool] = None
    gnss_jump_ned_m: Optional[list[float]] = Field(default=None, min_length=2, max_length=2)
    rc_link_ok: Optional[bool] = None
    batt_valid: Optional[bool] = None
    batt_soc: Optional[float] = Field(default=None, ge=0.05, le=1.0)
    batt_override_v: Optional[float] = Field(default=None, ge=0.0, le=20.0)
    clear_batt_override: bool = False
    motor_index: Optional[int] = Field(default=None, ge=0, le=3)
    motor_eff_scale: Optional[float] = Field(default=None, ge=0.0, le=1.5)
    watchdog_tripped: Optional[bool] = None

    @field_validator("wind_ned_mps")
    @classmethod
    def validate_wind(cls, v: Optional[list[float]]) -> Optional[list[float]]:
        if v is None:
            return None
        for val in v:
            if not math.isfinite(val) or val < -50.0 or val > 50.0:
                raise ValueError("wind_ned_mps components must be finite within [-50.0, 50.0] m/s")
        return v

    @field_validator("gnss_jump_ned_m")
    @classmethod
    def validate_gnss_jump(cls, v: Optional[list[float]]) -> Optional[list[float]]:
        if v is None:
            return None
        for val in v:
            if not math.isfinite(val) or val < -5000.0 or val > 5000.0:
                raise ValueError("gnss_jump_ned_m components must be finite within [-5000.0, 5000.0] m")
        return v


class SimulationPresetInfo(BaseModel):
    id: str
    name: str
    description: str
    duration_s: float
    events_count: int


class SimulationStatusResponse(BaseModel):
    status: Literal["STOPPED", "RUNNING", "PAUSED", "ERROR"]
    preset: Optional[str] = None
    elapsed_sim_s: float
    speed_multiplier: float
    dll_loaded: bool
    dll_path: str
    wind_ned_mps: list[float]
    faults: dict[str, object]
    capabilities: dict[str, bool]
    last_error: Optional[str] = None
