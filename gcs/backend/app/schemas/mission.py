"""Mission planning and validation schemas matching firmware vp_mission.c bounds."""

from __future__ import annotations

from typing import Literal, Optional
from pydantic import BaseModel, ConfigDict, Field, field_validator


class WaypointInput(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    seq: int = Field(ge=0, le=15)
    lat_deg: float
    lon_deg: float
    rel_alt_m: float
    acceptance_radius_m: float = 2.0
    max_speed_mps: float = 3.0
    dwell_ms: int = 5000


class MissionCreateRequest(BaseModel):
    model_config = ConfigDict(extra="forbid", allow_inf_nan=False)

    name: str = Field(min_length=1, max_length=64)
    home_lat_deg: Optional[float] = None
    home_lon_deg: Optional[float] = None
    waypoints: list[WaypointInput] = Field(min_length=1, max_length=16)

    @field_validator("name")
    @classmethod
    def validate_non_blank_name(cls, v: str) -> str:
        stripped = v.strip()
        if not stripped:
            raise ValueError("Mission name must not be blank.")
        return stripped


class MissionValidationIssue(BaseModel):
    waypoint_index: Optional[int] = None
    code: str
    severity: Literal["ERROR", "WARNING"]
    message: str


class MissionValidationReport(BaseModel):
    mission_id: str
    valid: bool
    firmware_upload_supported: bool = False
    geofence_radius_m: float
    total_distance_m: float
    issues: list[MissionValidationIssue] = Field(default_factory=list)


class MissionRecord(BaseModel):
    mission_id: str
    name: str
    home_lat_deg: float
    home_lon_deg: float
    waypoint_count: int
    waypoints: list[WaypointInput]
    validation: MissionValidationReport
    staged_for_preview: bool = False
    created_at_ms: int
    updated_at_ms: int


class MissionUploadResponse(BaseModel):
    supported: bool = False
    code: str = "UNSUPPORTED_FIRMWARE_CAPABILITY"
    detail: str
    mission_id: str
    gcs_validation_passed: bool
    staged_for_preview: bool
