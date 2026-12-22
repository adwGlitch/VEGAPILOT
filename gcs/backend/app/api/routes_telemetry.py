"""Telemetry snapshot and bounded ring-buffer history endpoints."""

from __future__ import annotations

from fastapi import APIRouter, Depends, Query

from ..schemas.telemetry import TelemetryPayload
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(prefix="/telemetry", tags=["telemetry"])


@router.get("/latest", response_model=TelemetryPayload)
async def get_latest_telemetry(
    service: GcsService = Depends(get_gcs_service),
) -> TelemetryPayload:
    """Return latest versioned TelemetryPayload (schema_version 1.0.0)."""
    return await service.get_latest_telemetry()


@router.get("/history", response_model=list[TelemetryPayload])
async def get_telemetry_history(
    limit: int = Query(default=200),
    service: GcsService = Depends(get_gcs_service),
) -> list[TelemetryPayload]:
    """Return bounded recent telemetry samples from the in-memory ring (clamped [1, 1200])."""
    return service.get_telemetry_history(limit=limit)
