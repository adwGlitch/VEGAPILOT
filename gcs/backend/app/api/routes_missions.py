"""Mission CRUD, vp_mission.c validation, and honest HTTP 501 upload staging endpoints."""

from __future__ import annotations

from fastapi import APIRouter, Depends, status
from fastapi.responses import JSONResponse

from ..schemas.mission import (
    MissionCreateRequest,
    MissionRecord,
    MissionUploadResponse,
    MissionValidationReport,
)
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(prefix="/missions", tags=["missions"])


@router.get("", response_model=list[MissionRecord])
async def list_missions(
    service: GcsService = Depends(get_gcs_service),
) -> list[MissionRecord]:
    """List persisted missions in SQLite ordered most-recent first."""
    return service.list_missions()


@router.post("", response_model=MissionRecord, status_code=status.HTTP_201_CREATED)
async def create_mission(
    payload: MissionCreateRequest,
    service: GcsService = Depends(get_gcs_service),
) -> MissionRecord:
    """Create a mission, validate against vp_mission.c rules, and persist to SQLite."""
    return await service.create_mission(payload)


@router.get("/{mission_id}", response_model=MissionRecord)
async def get_mission(
    mission_id: str,
    service: GcsService = Depends(get_gcs_service),
) -> MissionRecord:
    """Fetch a persisted mission with waypoints and validation report."""
    return service.get_mission(mission_id)


@router.post("/{mission_id}/validate", response_model=MissionValidationReport)
async def validate_mission_endpoint(
    mission_id: str,
    service: GcsService = Depends(get_gcs_service),
) -> MissionValidationReport:
    """Validate mission against exact C99 vp_mission.c WGS-84 geometric & safety limits."""
    return await service.validate_mission_by_id(mission_id)


@router.post(
    "/{mission_id}/upload",
    response_model=MissionUploadResponse,
    status_code=status.HTTP_501_NOT_IMPLEMENTED,
)
async def upload_mission_endpoint(
    mission_id: str,
    service: GcsService = Depends(get_gcs_service),
) -> JSONResponse:
    """Stage valid GCS preview locally and return HTTP 501 UNSUPPORTED_FIRMWARE_CAPABILITY."""
    result = await service.upload_mission_by_id(mission_id)
    return JSONResponse(
        status_code=status.HTTP_501_NOT_IMPLEMENTED,
        content=result.model_dump(),
    )
