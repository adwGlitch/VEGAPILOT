"""Simulation lifecycle, preset catalog, command routing, and fault injection endpoints."""

from __future__ import annotations

from fastapi import APIRouter, Body, Depends

from ..schemas.simulation import (
    SimulationCommandRequest,
    SimulationCommandResponse,
    SimulationFaultRequest,
    SimulationPresetInfo,
    SimulationStartRequest,
    SimulationStatusResponse,
)
from ..services.gcs_service import GcsService
from . import get_gcs_service

router = APIRouter(prefix="/simulation", tags=["simulation"])


@router.get("/status", response_model=SimulationStatusResponse)
async def get_simulation_status(
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Return current SIL runtime status, wind, faults, and C ABI capabilities."""
    return await service.get_simulation_status()


@router.get("/presets", response_model=list[SimulationPresetInfo])
async def list_simulation_presets(
    service: GcsService = Depends(get_gcs_service),
) -> list[SimulationPresetInfo]:
    """List verified deterministic 6-DOF SIL scenario presets."""
    return await service.list_presets()


@router.post("/start", response_model=SimulationStatusResponse)
async def start_simulation(
    payload: SimulationStartRequest,
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Initialize and start a closed-loop 6-DOF C99 SIL run."""
    return await service.start_simulation(payload)


@router.post("/pause", response_model=SimulationStatusResponse)
async def pause_simulation(
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Freeze 6-DOF + C99 simulation stepping."""
    return await service.pause_simulation()


@router.post("/resume", response_model=SimulationStatusResponse)
async def resume_simulation(
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Resume paused simulation stepping."""
    return await service.resume_simulation()


@router.post("/reset", response_model=SimulationStatusResponse)
async def reset_simulation(
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Re-initialize 6-DOF plant and C99 DLL (vp_ap_sil_init) to pad state."""
    return await service.reset_simulation()


@router.post("/stop", response_model=SimulationStatusResponse)
async def stop_simulation(
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Cleanly halt simulation loop and clear live vehicle authorization."""
    return await service.stop_simulation()


@router.post("/command", response_model=SimulationCommandResponse)
async def execute_simulation_command(
    payload: SimulationCommandRequest,
    service: GcsService = Depends(get_gcs_service),
) -> SimulationCommandResponse:
    """Dispatch validated simulation-only command through C ABI."""
    return await service.execute_command(payload)


@router.post("/faults", response_model=SimulationStatusResponse)
async def apply_simulation_faults(
    payload: SimulationFaultRequest,
    service: GcsService = Depends(get_gcs_service),
) -> SimulationStatusResponse:
    """Inject or clear simulation wind, battery, actuator, watchdog, or sensor faults."""
    return await service.apply_faults(payload)
