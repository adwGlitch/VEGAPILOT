"""Health endpoint (/api/v1/health)."""

from __future__ import annotations

from fastapi import APIRouter, Depends

from ..schemas.common import HealthResponse
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(tags=["health"])


@router.get("/health", response_model=HealthResponse)
async def get_health(
    service: GcsService = Depends(get_gcs_service),
) -> HealthResponse:
    """Return backend liveness, SQLite connectivity, and DLL availability."""
    return await service.get_health()
