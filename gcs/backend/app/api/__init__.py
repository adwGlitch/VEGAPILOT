"""FastAPI /api/v1 router aggregation and dependency accessors."""

from __future__ import annotations

from fastapi import APIRouter, Request

from ..services.gcs_service import GcsService


def get_gcs_service(request: Request) -> GcsService:
    """Retrieve the application-scoped GcsService from FastAPI state."""
    return request.app.state.gcs_service


from .routes_diagnostics import router as diagnostics_router  # noqa: E402
from .routes_health import router as health_router  # noqa: E402
from .routes_mavlink import router as mavlink_router  # noqa: E402
from .routes_missions import router as missions_router  # noqa: E402
from .routes_simulation import router as simulation_router  # noqa: E402
from .routes_telemetry import router as telemetry_router  # noqa: E402
from .routes_vehicle import router as vehicle_router  # noqa: E402

api_router = APIRouter(prefix="/api/v1")
api_router.include_router(health_router)
api_router.include_router(vehicle_router)
api_router.include_router(telemetry_router)
api_router.include_router(missions_router)
api_router.include_router(simulation_router)
api_router.include_router(diagnostics_router)
api_router.include_router(mavlink_router)

__all__ = ["api_router", "get_gcs_service"]
