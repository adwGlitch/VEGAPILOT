"""Vehicle status and read-only vehicle configuration endpoints."""

from __future__ import annotations

from fastapi import APIRouter, Depends

from ..schemas.common import VehicleConfigResponse
from ..schemas.telemetry import TelemetryPayload
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(tags=["vehicle"])


@router.get("/vehicle/status", response_model=TelemetryPayload)
async def get_vehicle_status(
    service: GcsService = Depends(get_gcs_service),
) -> TelemetryPayload:
    """Return latest decoded C99 autopilot status or honest DISCONNECTED state."""
    return await service.get_vehicle_status()


@router.get("/config/vehicle", response_model=VehicleConfigResponse)
async def get_vehicle_config(
    service: GcsService = Depends(get_gcs_service),
) -> VehicleConfigResponse:
    """Return read-only vehicle identity, C99 mission/safety bounds, and VehicleParams."""
    return service.get_vehicle_config()
