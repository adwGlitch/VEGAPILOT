"""Events log and backend diagnostics endpoints."""

from __future__ import annotations

from typing import Optional

from fastapi import APIRouter, Depends, Query

from ..schemas.common import DiagnosticsResponse, EventRecord
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(tags=["diagnostics"])


@router.get("/events", response_model=list[EventRecord])
async def list_events(
    limit: int = Query(default=100),
    severity: Optional[str] = Query(default=None),
    category: Optional[str] = Query(default=None),
    service: GcsService = Depends(get_gcs_service),
) -> list[EventRecord]:
    """Query persistent timestamped SQLite alert/event log."""
    return service.list_events(limit=limit, severity=severity, category=category)


@router.get("/diagnostics", response_model=DiagnosticsResponse)
async def get_diagnostics(
    service: GcsService = Depends(get_gcs_service),
) -> DiagnosticsResponse:
    """Return backend uptime, WebSocket client count, observed Hz, DLL & DB paths."""
    return await service.get_diagnostics()
