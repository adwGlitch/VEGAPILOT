"""Common envelopes, health, events, diagnostics, and read-only vehicle config schemas."""

from __future__ import annotations

from typing import Any, Literal, Optional
from pydantic import BaseModel, ConfigDict, Field


class StrictModel(BaseModel):
    model_config = ConfigDict(extra="forbid")


class ApiErrorResponse(StrictModel):
    code: str
    detail: str
    supported: bool = True


class EventRecord(BaseModel):
    id: Optional[int] = None
    timestamp_ms: int
    severity: Literal["INFO", "WARN", "ERROR", "CRITICAL"]
    category: Literal["SYSTEM", "SAFETY", "SIMULATION", "MISSION", "COMMAND", "WEBSOCKET"]
    message: str
    details: Optional[dict[str, Any]] = None


class HealthResponse(BaseModel):
    status: Literal["OK", "DEGRADED"]
    app_name: str
    app_version: str
    schema_version: str
    db_ok: bool
    autopilot_dll_available: bool
    m1_sil_dll_available: bool
    simulation_status: str
    timestamp_ms: int


class DiagnosticsResponse(BaseModel):
    app_version: str
    schema_version: str
    uptime_s: float
    db_ok: bool
    db_path: str
    autopilot_dll_available: bool
    autopilot_dll_path: str
    m1_sil_dll_available: bool
    websocket_clients: int
    telemetry_sequence: int
    observed_telemetry_hz: float
    history_buffer_count: int
    history_buffer_capacity: int
    simulation_status: str
    stale_threshold_ms: int
    hardware_mode: str = "DESKTOP_SIL_ONLY"


class VehicleConfigResponse(BaseModel):
    vehicle_identity: dict[str, Any]
    mission_limits: dict[str, Any]
    safety_thresholds: dict[str, Any]
    sim_plant_params: dict[str, Any]
    unsupported_fields: list[str]
