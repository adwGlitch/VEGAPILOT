"""Central coordinator service for VEGAPILOT GCS backend."""

from __future__ import annotations

import asyncio
import inspect
import logging
import sys
import threading
import time
from collections import deque
from dataclasses import asdict
from typing import Any, Optional, Protocol, runtime_checkable
from uuid import uuid4

from fastapi import WebSocket

from ..core.config import SETTINGS, Settings
from ..database.db import Database
from ..database.repositories import EventRepository, MissionRepository, TelemetryRepository
from ..schemas.common import (
    DiagnosticsResponse,
    EventRecord,
    HealthResponse,
    VehicleConfigResponse,
)
from ..schemas.mission import (
    MissionCreateRequest,
    MissionRecord,
    MissionUploadResponse,
    MissionValidationReport,
)
from ..schemas.simulation import (
    SimulationCommandRequest,
    SimulationCommandResponse,
    SimulationFaultRequest,
    SimulationPresetInfo,
    SimulationStartRequest,
    SimulationStatusResponse,
)
from ..schemas.telemetry import (
    ActuatorsTelemetry,
    AttitudeTelemetry,
    BatteryTelemetry,
    CapabilitiesStatus,
    FailsafeTelemetry,
    GnssTelemetry,
    MissionTelemetry,
    PositionTelemetry,
    SensorChannelHealth,
    SensorHealthMatrix,
    SimulationSummary,
    TelemetryPayload,
    VelocityTelemetry,
    WsEnvelope,
    WsMessageType,
)
from ..websocket.manager import ConnectionManager
from .mission_validator import validate_mission

logger = logging.getLogger("vegapilot.gcs.service")


def _ensure_repo_on_sys_path(settings: Settings) -> None:
    root_str = str(settings.repo_root)
    if root_str not in sys.path:
        sys.path.insert(0, root_str)


_ensure_repo_on_sys_path(SETTINGS)

from simulation.configuration.vehicle_params import VehicleParams  # noqa: E402
from simulation.scenarios.presets import (  # noqa: E402
    emergency_stop_mid_flight_scenario,
    hover_and_step_response_scenario,
    landing_baro_drift_and_sag_scenario,
    motor_degradation_pos_hold_scenario,
    rtl_climb_cruise_hover_land_scenario,
    rtl_gnss_outage_fallback_scenario,
    rtl_headwind_and_gust_scenario,
)

try:
    from .sil_runtime import SilRuntime as _ImportedSilRuntime  # type: ignore[import-not-found]
except ImportError:
    _ImportedSilRuntime = None


class GcsApiError(Exception):
    """Domain error mapped cleanly to ApiErrorResponse JSON."""

    def __init__(
        self,
        status_code: int,
        code: str,
        detail: str,
        *,
        supported: bool = True,
    ) -> None:
        super().__init__(detail)
        self.status_code = status_code
        self.code = code
        self.detail = detail
        self.supported = supported


@runtime_checkable
class SilRuntimeProtocol(Protocol):
    """Structural contract matching Agent 4's SilRuntime."""

    def start(self, req: SimulationStartRequest) -> SimulationStatusResponse | dict[str, Any]: ...
    def pause(self) -> SimulationStatusResponse | dict[str, Any]: ...
    def resume(self) -> SimulationStatusResponse | dict[str, Any]: ...
    def reset(self) -> SimulationStatusResponse | dict[str, Any]: ...
    def stop(self) -> SimulationStatusResponse | dict[str, Any]: ...
    def list_presets(self) -> list[SimulationPresetInfo | dict[str, Any]]: ...
    def get_status(self) -> SimulationStatusResponse | dict[str, Any]: ...
    def execute_command(
        self, req: SimulationCommandRequest
    ) -> SimulationCommandResponse | dict[str, Any]: ...
    def apply_faults(
        self, req: SimulationFaultRequest
    ) -> SimulationStatusResponse | dict[str, Any]: ...
    def build_telemetry_payload(
        self,
        sequence: int,
        timestamp_ms: int,
        staged_mission: Optional[MissionRecord] = None,
    ) -> TelemetryPayload | dict[str, Any]: ...
    def drain_alerts(self) -> list[EventRecord | dict[str, Any]]: ...


def default_capabilities(*, runtime_available: bool) -> CapabilitiesStatus:
    """Return honest C ABI capabilities (never fabricating mission upload)."""
    return CapabilitiesStatus(
        arm_supported=runtime_available,
        mode_supported=runtime_available,
        guided_setpoint_supported=runtime_available,
        rtl_supported=runtime_available,
        land_supported=runtime_available,
        mission_upload_supported=False,
    )


def build_disconnected_telemetry(
    *,
    sequence: int,
    timestamp_ms: int,
    sim_status: SimulationStatusResponse,
    mission_telemetry: MissionTelemetry,
    settings: Settings = SETTINGS,
) -> TelemetryPayload:
    """Construct an honest DISCONNECTED/UNAVAILABLE payload with null live fields."""
    unavail_ch = SensorChannelHealth(
        state="UNAVAILABLE",
        valid=None,
        last_sample_us=None,
        detail="Simulation stopped or SIL runtime unavailable.",
    )
    return TelemetryPayload(
        schema_version=settings.schema_version,
        timestamp_ms=timestamp_ms,
        sim_time_us=None,
        sequence=sequence,
        connection_state="DISCONNECTED",
        stale_threshold_ms=settings.stale_threshold_ms,
        data_source="UNAVAILABLE",
        armed_state=None,
        motors_allowed=None,
        flight_mode=None,
        setpoint_owner=None,
        rtl_state=None,
        land_state=None,
        landed_confirmed=None,
        home_position=None,
        position=PositionTelemetry(),
        velocity=VelocityTelemetry(),
        attitude=AttitudeTelemetry(),
        battery=BatteryTelemetry(source="UNAVAILABLE"),
        gnss=GnssTelemetry(source="UNAVAILABLE"),
        actuators=ActuatorsTelemetry(),
        sensor_health=SensorHealthMatrix(
            imu=unavail_ch,
            barometer=unavail_ch,
            gnss=unavail_ch,
            magnetometer=unavail_ch,
            rc=unavail_ch,
        ),
        failsafe=FailsafeTelemetry(
            flags_bitmask=0,
            latched_bitmask=0,
            active_labels=[],
            latched_labels=[],
            emergency_stop=False,
            capabilities=default_capabilities(runtime_available=sim_status.dll_loaded),
        ),
        mission=mission_telemetry,
        simulation=SimulationSummary(
            status=sim_status.status,
            scenario_name=sim_status.preset,
            elapsed_sim_s=sim_status.elapsed_sim_s,
            speed_multiplier=sim_status.speed_multiplier,
            dll_loaded=sim_status.dll_loaded,
            wind_ned_mps=list(sim_status.wind_ned_mps),
        ),
    )


class FallbackSilRuntime:
    """Honest fallback used only when app.services.sil_runtime is absent."""

    def __init__(self, settings: Settings = SETTINGS) -> None:
        self._settings = settings
        self._status = "STOPPED"

    def _capabilities_dict(self) -> dict[str, bool]:
        return {
            "arm_supported": False,
            "mode_supported": False,
            "guided_setpoint_supported": False,
            "rtl_supported": False,
            "land_supported": False,
            "mission_upload_supported": False,
        }

    def list_presets(self) -> list[SimulationPresetInfo]:
        specs = [
            ("hover_and_step", "Hover & Step Response", hover_and_step_response_scenario()),
            ("rtl_full", "RTL Full Mission Loop", rtl_climb_cruise_hover_land_scenario()),
            ("rtl_headwind_gust", "RTL Headwind & Gust", rtl_headwind_and_gust_scenario()),
            ("rtl_gnss_outage", "RTL GNSS Outage Fallback", rtl_gnss_outage_fallback_scenario()),
            ("landing_baro_sag", "Landing Baro Drift & Battery Sag", landing_baro_drift_and_sag_scenario()),
            ("estop_cut", "Mid-Flight E-STOP Cut", emergency_stop_mid_flight_scenario()),
            ("motor_degradation", "Motor Degradation Hold", motor_degradation_pos_hold_scenario()),
        ]
        presets = [
            SimulationPresetInfo(
                id="free_flight",
                name="Free Flight (Interactive)",
                description="Interactive ground-pad closed-loop C99 SIL session awaiting GCS commands.",
                duration_s=0.0,
                events_count=0,
            )
        ]
        for preset_id, label, spec in specs:
            presets.append(
                SimulationPresetInfo(
                    id=preset_id,
                    name=label,
                    description=f"Verified M2 6-DOF deterministic preset: {spec.name}.",
                    duration_s=float(spec.duration_s),
                    events_count=len(spec.events),
                )
            )
        return presets

    def get_status(self) -> SimulationStatusResponse:
        return SimulationStatusResponse(
            status="STOPPED",
            preset=None,
            elapsed_sim_s=0.0,
            speed_multiplier=1.0,
            dll_loaded=False,
            dll_path=str(self._settings.autopilot_dll_path),
            wind_ned_mps=[0.0, 0.0, 0.0],
            faults={},
            capabilities=self._capabilities_dict(),
            last_error=None,
        )

    def start(self, req: SimulationStartRequest) -> SimulationStatusResponse:
        raise GcsApiError(
            status_code=503,
            code="SIL_RUNTIME_UNAVAILABLE",
            detail="SIL runtime service (app.services.sil_runtime) is not present in this environment.",
            supported=False,
        )

    def pause(self) -> SimulationStatusResponse:
        raise GcsApiError(
            status_code=409,
            code="SIMULATION_NOT_RUNNING",
            detail="Simulation is STOPPED.",
        )

    def resume(self) -> SimulationStatusResponse:
        raise GcsApiError(
            status_code=409,
            code="SIMULATION_NOT_PAUSED",
            detail="Simulation is STOPPED.",
        )

    def reset(self) -> SimulationStatusResponse:
        return self.get_status()

    def stop(self) -> SimulationStatusResponse:
        return self.get_status()

    def execute_command(self, req: SimulationCommandRequest) -> SimulationCommandResponse:
        raise GcsApiError(
            status_code=409,
            code="SIMULATION_STOPPED",
            detail="Simulation is STOPPED; start a SIL session before issuing commands.",
        )

    def apply_faults(self, req: SimulationFaultRequest) -> SimulationStatusResponse:
        raise GcsApiError(
            status_code=409,
            code="SIMULATION_STOPPED",
            detail="Simulation is STOPPED; start a SIL session before injecting faults.",
        )

    def build_telemetry_payload(
        self,
        sequence: int,
        timestamp_ms: int,
        staged_mission: Optional[MissionRecord] = None,
    ) -> TelemetryPayload:
        mission_telem = MissionTelemetry(
            active_mission_id=staged_mission.mission_id if staged_mission else None,
            state="STAGED_GCS_PREVIEW" if staged_mission else "EMPTY",
            current_waypoint=None,
            waypoint_count=staged_mission.waypoint_count if staged_mission else None,
            firmware_accepted=False,
        )
        return build_disconnected_telemetry(
            sequence=sequence,
            timestamp_ms=timestamp_ms,
            sim_status=self.get_status(),
            mission_telemetry=mission_telem,
            settings=self._settings,
        )

    def drain_alerts(self) -> list[EventRecord]:
        return []


class GcsService:
    """Coordinates SQLite repositories, SilRuntime, WebSocket manager, and 10 Hz streaming."""

    def __init__(
        self,
        *,
        db: Database,
        settings: Settings = SETTINGS,
        ws_manager: Optional[ConnectionManager] = None,
        sil_runtime: Optional[SilRuntimeProtocol] = None,
    ) -> None:
        self.settings = settings
        self.db = db
        self.mission_repo = MissionRepository(db)
        self.event_repo = EventRepository(db)
        self.telemetry_repo = TelemetryRepository(
            db, max_rows=settings.telemetry_history_limit
        )
        self.ws_manager = ws_manager or ConnectionManager(
            stale_threshold_ms=settings.stale_threshold_ms,
            schema_version=settings.schema_version,
        )
        if sil_runtime is not None:
            self.sil_runtime: SilRuntimeProtocol = sil_runtime
        elif _ImportedSilRuntime is not None:
            self.sil_runtime = _ImportedSilRuntime()
        else:
            self.sil_runtime = FallbackSilRuntime(settings=settings)

        self._telemetry_history: deque[TelemetryPayload] = deque(
            maxlen=settings.telemetry_history_limit
        )
        self._emit_timestamps: deque[float] = deque(maxlen=30)
        self._live_telemetry: Optional[TelemetryPayload] = None
        self._staged_mission: Optional[MissionRecord] = None
        self._sequence = 0
        self._seq_lock = threading.Lock()
        self._sim_lock = asyncio.Lock()
        self._start_monotonic = time.monotonic()
        self._shutdown_event = asyncio.Event()
        self._wake_event = asyncio.Event()
        self._broadcast_task: Optional[asyncio.Task[None]] = None
        self._vehicle_params = VehicleParams()

    @staticmethod
    def _now_ms() -> int:
        return int(time.time() * 1000)

    def next_sequence(self) -> int:
        with self._seq_lock:
            self._sequence += 1
            return self._sequence

    async def _call_runtime(self, fn: Any, *args: Any, **kwargs: Any) -> Any:
        result = fn(*args, **kwargs)
        if inspect.isawaitable(result):
            return await result
        return result

    async def start_background_tasks(self) -> None:
        """Initialize service caches and start the 10 Hz broadcast loop."""
        self.db.initialize_schema()
        self._staged_mission = self.mission_repo.get_staged_mission()
        self._shutdown_event.clear()
        if self._broadcast_task is None or self._broadcast_task.done():
            self._broadcast_task = asyncio.create_task(
                self._broadcast_loop(),
                name="vegapilot-gcs-10hz-broadcast",
            )
        start_loop_fn = getattr(self.sil_runtime, "start_loop", None)
        if callable(start_loop_fn):
            await self._call_runtime(start_loop_fn, tick_hz=25.0)
        await self.record_and_broadcast_event(
            severity="INFO",
            category="SYSTEM",
            message="VEGAPILOT GCS backend started.",
            details={"hardware_mode": "DESKTOP_SIL_ONLY"},
            broadcast=False,
        )

    async def shutdown(self) -> None:
        """Cleanly stop simulation, background tasks, WebSockets, and SQLite."""
        self._shutdown_event.set()
        self._wake_event.set()
        if self._broadcast_task is not None:
            try:
                await asyncio.wait_for(self._broadcast_task, timeout=2.0)
            except asyncio.TimeoutError:
                self._broadcast_task.cancel()
                try:
                    await self._broadcast_task
                except asyncio.CancelledError:
                    pass
            self._broadcast_task = None

        stop_loop_fn = getattr(self.sil_runtime, "stop_loop", None)
        if callable(stop_loop_fn):
            try:
                await self._call_runtime(stop_loop_fn)
            except Exception as exc:
                logger.warning("Error stopping SIL runner loop during shutdown: %s", exc)

        try:
            async with self._sim_lock:
                status = await self._get_sim_status_normalized()
                if status.status in ("RUNNING", "PAUSED"):
                    await self._call_runtime(self.sil_runtime.stop)
                    self._live_telemetry = None
        except Exception as exc:
            logger.warning("Error stopping simulation during shutdown: %s", exc)

        await self.ws_manager.close_all()
        try:
            self.event_repo.add_event(
                EventRecord(
                    timestamp_ms=self._now_ms(),
                    severity="INFO",
                    category="SYSTEM",
                    message="VEGAPILOT GCS backend stopped.",
                )
            )
        except Exception:
            pass
        self.db.close()

    def _build_mission_telemetry(self) -> MissionTelemetry:
        staged = self._staged_mission
        if staged is None:
            return MissionTelemetry(
                active_mission_id=None,
                state="EMPTY",
                current_waypoint=None,
                waypoint_count=None,
                firmware_accepted=False,
                note="No autonomous mission uploaded to firmware.",
            )
        return MissionTelemetry(
            active_mission_id=staged.mission_id,
            state="STAGED_GCS_PREVIEW",
            current_waypoint=None,
            waypoint_count=staged.waypoint_count,
            firmware_accepted=False,
            note=(
                "Staged locally for GCS preview only; C ABI vegapilot_autopilot_sil.dll "
                "does not support autonomous mission upload."
            ),
        )

    async def _get_sim_status_normalized(self) -> SimulationStatusResponse:
        raw = await self._call_runtime(self.sil_runtime.get_status)
        if isinstance(raw, SimulationStatusResponse):
            return raw
        return SimulationStatusResponse.model_validate(raw)

    @staticmethod
    def _normalize_sim_status(raw: Any) -> SimulationStatusResponse:
        if isinstance(raw, SimulationStatusResponse):
            return raw
        return SimulationStatusResponse.model_validate(raw)

    def _make_envelope(
        self,
        msg_type: WsMessageType,
        data: dict[str, Any],
        *,
        timestamp_ms: Optional[int] = None,
        sequence: Optional[int] = None,
    ) -> WsEnvelope:
        return WsEnvelope(
            schema_version=self.settings.schema_version,
            type=msg_type,
            timestamp_ms=timestamp_ms if timestamp_ms is not None else self._now_ms(),
            sequence=sequence if sequence is not None else self.next_sequence(),
            data=data,
        )

    async def record_and_broadcast_event(
        self,
        *,
        severity: str,
        category: str,
        message: str,
        details: Optional[dict[str, Any]] = None,
        msg_type: WsMessageType = "system_event",
        broadcast: bool = True,
    ) -> EventRecord:
        event = EventRecord(
            timestamp_ms=self._now_ms(),
            severity=severity,  # type: ignore[arg-type]
            category=category,  # type: ignore[arg-type]
            message=message,
            details=details,
        )
        persisted = self.event_repo.add_event(event)
        if broadcast and self.ws_manager.client_count > 0:
            env = self._make_envelope(
                msg_type,
                persisted.model_dump(),
                timestamp_ms=persisted.timestamp_ms,
            )
            await self.ws_manager.broadcast(env)
        return persisted

    async def _invoke_build_telemetry(
        self,
        seq: int,
        ts_ms: int,
    ) -> TelemetryPayload:
        fn = getattr(self.sil_runtime, "build_telemetry_payload", None) or getattr(
            self.sil_runtime, "get_telemetry"
        )
        sig = inspect.signature(fn)
        params = sig.parameters
        kwargs: dict[str, Any] = {}
        if "sequence" in params:
            kwargs["sequence"] = seq
        if "timestamp_ms" in params:
            kwargs["timestamp_ms"] = ts_ms
        if "staged_mission" in params:
            kwargs["staged_mission"] = self._staged_mission
        elif "mission" in params:
            kwargs["mission"] = self._build_mission_telemetry()
        elif "mission_telemetry" in params:
            kwargs["mission_telemetry"] = self._build_mission_telemetry()

        if kwargs or len(params) == 0:
            raw = await self._call_runtime(fn, **kwargs)
        else:
            pos_args = (seq, ts_ms, self._staged_mission)
            has_varargs = any(
                p.kind == inspect.Parameter.VAR_POSITIONAL for p in params.values()
            )
            if has_varargs:
                raw = await self._call_runtime(fn, *pos_args)
            else:
                raw = await self._call_runtime(fn, *pos_args[: len(params)])

        payload = (
            raw if isinstance(raw, TelemetryPayload) else TelemetryPayload.model_validate(raw)
        )
        mission_telem = self._build_mission_telemetry()
        return payload.model_copy(
            update={
                "schema_version": self.settings.schema_version,
                "sequence": seq,
                "timestamp_ms": ts_ms,
                "stale_threshold_ms": self.settings.stale_threshold_ms,
                "mission": mission_telem,
            }
        )

    async def _drain_and_publish_alerts(self) -> None:
        raw_alerts = await self._call_runtime(self.sil_runtime.drain_alerts)
        if not raw_alerts:
            return
        for item in raw_alerts:
            if isinstance(item, EventRecord):
                ev = item
            elif isinstance(item, dict):
                ev = EventRecord(
                    timestamp_ms=int(item.get("timestamp_ms") or self._now_ms()),
                    severity=item.get("severity", "WARN"),
                    category=item.get("category", "SAFETY"),
                    message=str(item.get("message", "SIL runtime alert")),
                    details=item.get("details"),
                )
            else:
                ev = EventRecord(
                    timestamp_ms=self._now_ms(),
                    severity="WARN",
                    category="SAFETY",
                    message=str(item),
                )
            persisted = self.event_repo.add_event(ev)
            if self.ws_manager.client_count > 0:
                env = self._make_envelope(
                    "alert",
                    persisted.model_dump(),
                    timestamp_ms=persisted.timestamp_ms,
                )
                await self.ws_manager.broadcast(env)

    @staticmethod
    def _vehicle_status_data(payload: TelemetryPayload) -> dict[str, Any]:
        return {
            "connection_state": payload.connection_state,
            "data_source": payload.data_source,
            "armed_state": payload.armed_state,
            "motors_allowed": payload.motors_allowed,
            "flight_mode": payload.flight_mode,
            "setpoint_owner": payload.setpoint_owner,
            "rtl_state": payload.rtl_state,
            "land_state": payload.land_state,
            "landed_confirmed": payload.landed_confirmed,
            "failsafe": payload.failsafe.model_dump(),
        }

    async def _capture_and_broadcast_telemetry(
        self,
        *,
        include_vehicle_status: bool = False,
        drop_if_busy: bool = False,
    ) -> TelemetryPayload:
        seq = self.next_sequence()
        ts_ms = self._now_ms()
        payload = await self._invoke_build_telemetry(seq, ts_ms)
        self._live_telemetry = payload
        self._telemetry_history.append(payload)
        self._emit_timestamps.append(time.monotonic())
        self.telemetry_repo.save_sample(payload)

        await self._drain_and_publish_alerts()

        if self.ws_manager.client_count > 0:
            await self.ws_manager.broadcast(
                self._make_envelope(
                    "telemetry",
                    payload.model_dump(),
                    timestamp_ms=ts_ms,
                    sequence=seq,
                ),
                drop_if_busy=drop_if_busy,
            )
            if include_vehicle_status:
                await self.ws_manager.broadcast(
                    self._make_envelope(
                        "vehicle_status",
                        self._vehicle_status_data(payload),
                        timestamp_ms=ts_ms,
                    )
                )
        return payload

    async def _broadcast_loop(self) -> None:
        period_s = 1.0 / max(1.0, self.settings.telemetry_emit_hz)
        next_tick = time.monotonic() + period_s
        while not self._shutdown_event.is_set():
            self._wake_event.clear()
            try:
                status = await self._get_sim_status_normalized()
                running = status.status == "RUNNING"
            except Exception as exc:
                logger.exception("Error polling simulation status in broadcast loop: %s", exc)
                running = False

            if not running:
                try:
                    await asyncio.wait_for(self._wake_event.wait(), timeout=0.5)
                except asyncio.TimeoutError:
                    pass
                next_tick = time.monotonic() + period_s
                continue

            now_mono = time.monotonic()
            delay = next_tick - now_mono
            if delay > 0.0:
                try:
                    await asyncio.wait_for(self._wake_event.wait(), timeout=delay)
                    continue
                except asyncio.TimeoutError:
                    pass
            elif delay < -period_s * 2.0:
                next_tick = now_mono

            next_tick += period_s
            try:
                async with self._sim_lock:
                    cur_status = await self._get_sim_status_normalized()
                    if cur_status.status == "RUNNING":
                        await self._capture_and_broadcast_telemetry(drop_if_busy=True)
            except asyncio.CancelledError:
                raise
            except Exception as exc:
                logger.exception("Telemetry 10 Hz tick failed: %s", exc)
                await self.record_and_broadcast_event(
                    severity="ERROR",
                    category="SIMULATION",
                    message=f"Telemetry tick failed: {exc}",
                    msg_type="alert",
                )
                try:
                    async with self._sim_lock:
                        await self._call_runtime(self.sil_runtime.stop)
                except Exception:
                    pass

    # --- Health & Diagnostics ---

    async def get_health(self) -> HealthResponse:
        db_ok = self.db.check_health()
        ap_dll_ok = self.settings.autopilot_dll_path.is_file()
        m1_dll_ok = self.settings.m1_sil_dll_path.is_file()
        sim_status = await self.get_simulation_status()
        status = (
            "OK"
            if (db_ok and ap_dll_ok and sim_status.status != "ERROR")
            else "DEGRADED"
        )
        return HealthResponse(
            status=status,
            app_name=self.settings.app_name,
            app_version=self.settings.app_version,
            schema_version=self.settings.schema_version,
            db_ok=db_ok,
            autopilot_dll_available=ap_dll_ok,
            m1_sil_dll_available=m1_dll_ok,
            simulation_status=sim_status.status,
            timestamp_ms=self._now_ms(),
        )

    def _observed_hz(self, sim_status: str) -> float:
        if sim_status != "RUNNING" or len(self._emit_timestamps) < 2:
            return 0.0
        now_mono = time.monotonic()
        if (now_mono - self._emit_timestamps[-1]) > 1.0:
            return 0.0
        span = self._emit_timestamps[-1] - self._emit_timestamps[0]
        if span <= 0.0:
            return 0.0
        return round((len(self._emit_timestamps) - 1) / span, 2)

    async def get_diagnostics(self) -> DiagnosticsResponse:
        sim_status = await self.get_simulation_status()
        return DiagnosticsResponse(
            app_version=self.settings.app_version,
            schema_version=self.settings.schema_version,
            uptime_s=round(time.monotonic() - self._start_monotonic, 3),
            db_ok=self.db.check_health(),
            db_path=self.db.raw_path,
            autopilot_dll_available=self.settings.autopilot_dll_path.is_file(),
            autopilot_dll_path=str(self.settings.autopilot_dll_path),
            m1_sil_dll_available=self.settings.m1_sil_dll_path.is_file(),
            websocket_clients=self.ws_manager.client_count,
            telemetry_sequence=self._sequence,
            observed_telemetry_hz=self._observed_hz(sim_status.status),
            history_buffer_count=len(self._telemetry_history),
            history_buffer_capacity=self.settings.telemetry_history_limit,
            simulation_status=sim_status.status,
            stale_threshold_ms=self.settings.stale_threshold_ms,
            hardware_mode="DESKTOP_SIL_ONLY",
        )

    def get_vehicle_config(self) -> VehicleConfigResponse:
        p = self._vehicle_params
        return VehicleConfigResponse(
            vehicle_identity={
                "project": "VEGAPILOT",
                "frame_type": "QUAD_X",
                "motor_count": 4,
                "firmware_version": "0.2.0",
                "hardware_mode": "DESKTOP_SIL_ONLY",
                "autopilot_library": self.settings.autopilot_dll_path.name,
                "serial_number": None,
                "mcu_part_number": None,
            },
            mission_limits={
                "max_waypoints": self.settings.mission_max_waypoints,
                "min_alt_m": self.settings.mission_min_alt_m,
                "max_alt_m": self.settings.mission_max_alt_m,
                "min_accept_radius_m": self.settings.mission_min_accept_radius_m,
                "max_accept_radius_m": self.settings.mission_max_accept_radius_m,
                "max_speed_mps": self.settings.mission_max_speed_mps,
                "max_dwell_ms": self.settings.mission_max_dwell_ms,
                "nidar_recommended_dwell_ms": 5000,
                "min_wp_spacing_m": self.settings.mission_min_spacing_m,
                "max_geofence_radius_m": self.settings.mission_max_geofence_radius_m,
                "vert_accept_tol_m": 1.5,
            },
            safety_thresholds={
                "pwm_disarmed_us": 1000,
                "pwm_min_us": 1000,
                "pwm_idle_armed_us": 1050,
                "pwm_max_us": 2000,
                "throttle_arm_max": 0.05,
                "batt_arm_min_v": 14.0,
                "batt_warn_v": 14.2,
                "batt_crit_v": 13.4,
                "gnss_min_sats": 6,
                "gnss_max_hdop": 3.0,
                "max_safe_tilt_deg": 65.0,
                "watchdog_timeout_ms": 50,
                "rc_timeout_ms": 1000,
                "gcs_timeout_ms": 3000,
                "gnss_timeout_ms": 2000,
                "battery_timeout_ms": 2000,
                "attitude_timeout_ms": 50,
                "imu_timeout_ms": 20,
            },
            sim_plant_params={
                "mass_kg": p.mass_kg,
                "gravity_mps2": p.gravity_mps2,
                "twr_nominal": p.twr_nominal,
                "arm_length_m": p.arm_length_m,
                "inertia_kgm2": list(p.inertia_kgm2),
                "yaw_torque_arm_m": p.yaw_torque_arm_m,
                "max_thrust_per_motor_n": p.max_thrust_per_motor_n,
                "motors": asdict(p.motors),
                "battery": asdict(p.battery),
                "aero": asdict(p.aero),
                "ground": asdict(p.ground),
                "sensors": asdict(p.sensors),
            },
            unsupported_fields=[
                "hardware_serial_number",
                "aries_v3_mcu_temperature",
                "flash_parameter_write",
                "autonomous_mission_upload_via_sil_abi",
            ],
        )

    # --- Vehicle & Telemetry ---

    async def get_vehicle_status(self) -> TelemetryPayload:
        return await self.get_latest_telemetry()

    async def get_latest_telemetry(self) -> TelemetryPayload:
        sim_status = await self.get_simulation_status()
        now_ms = self._now_ms()
        if sim_status.status == "STOPPED" or self._live_telemetry is None:
            return build_disconnected_telemetry(
                sequence=self._sequence,
                timestamp_ms=now_ms,
                sim_status=sim_status,
                mission_telemetry=self._build_mission_telemetry(),
                settings=self.settings,
            )

        age_ms = now_ms - self._live_telemetry.timestamp_ms
        if sim_status.status == "RUNNING" and age_ms > self.settings.stale_threshold_ms:
            return self._live_telemetry.model_copy(update={"connection_state": "STALE"})
        return self._live_telemetry

    def get_telemetry_history(self, limit: int = 200) -> list[TelemetryPayload]:
        clamped = max(1, min(int(limit), self.settings.telemetry_history_limit))
        items = list(self._telemetry_history)
        return items[-clamped:]

    # --- Missions ---

    def _resolve_default_home(self) -> tuple[float, float]:
        live = self._live_telemetry
        if (
            live is not None
            and live.home_position is not None
            and live.home_position.lat_deg is not None
            and live.home_position.lon_deg is not None
        ):
            return float(live.home_position.lat_deg), float(live.home_position.lon_deg)
        return (
            float(self._vehicle_params.sensors.origin_lat_deg),
            float(self._vehicle_params.sensors.origin_lon_deg),
        )

    def list_missions(self) -> list[MissionRecord]:
        return self.mission_repo.list_missions()

    def get_mission(self, mission_id: str) -> MissionRecord:
        record = self.mission_repo.get_mission(mission_id)
        if record is None:
            raise GcsApiError(
                status_code=404,
                code="MISSION_NOT_FOUND",
                detail=f"Mission '{mission_id}' was not found.",
            )
        return record

    async def create_mission(self, req: MissionCreateRequest) -> MissionRecord:
        default_lat, default_lon = self._resolve_default_home()
        home_lat = req.home_lat_deg if req.home_lat_deg is not None else default_lat
        home_lon = req.home_lon_deg if req.home_lon_deg is not None else default_lon
        mission_id = f"msn-{uuid4().hex[:12]}"
        now_ms = self._now_ms()
        validation = validate_mission(
            mission_id=mission_id,
            home_lat_deg=home_lat,
            home_lon_deg=home_lon,
            waypoints=req.waypoints,
            settings=self.settings,
        )
        record = MissionRecord(
            mission_id=mission_id,
            name=req.name,
            home_lat_deg=home_lat,
            home_lon_deg=home_lon,
            waypoint_count=len(req.waypoints),
            waypoints=list(req.waypoints),
            validation=validation,
            staged_for_preview=False,
            created_at_ms=now_ms,
            updated_at_ms=now_ms,
        )
        self.mission_repo.create_mission(record)
        await self.record_and_broadcast_event(
            severity="INFO" if validation.valid else "WARN",
            category="MISSION",
            message=(
                f"Mission '{record.name}' ({mission_id}) created "
                f"({'VALID' if validation.valid else 'INVALID'})."
            ),
            details={"mission_id": mission_id, "waypoint_count": record.waypoint_count},
        )
        return record

    async def validate_mission_by_id(self, mission_id: str) -> MissionValidationReport:
        record = self.get_mission(mission_id)
        report = validate_mission(
            mission_id=mission_id,
            home_lat_deg=record.home_lat_deg,
            home_lon_deg=record.home_lon_deg,
            waypoints=record.waypoints,
            settings=self.settings,
        )
        self.mission_repo.update_validation(mission_id, report, self._now_ms())
        if self._staged_mission is not None and self._staged_mission.mission_id == mission_id:
            self._staged_mission = self.mission_repo.get_mission(mission_id)

        await self.record_and_broadcast_event(
            severity="INFO" if report.valid else "WARN",
            category="MISSION",
            message=(
                f"Mission '{record.name}' ({mission_id}) validated against vp_mission.c rules: "
                f"{'PASS' if report.valid else 'FAIL'}."
            ),
            details={"mission_id": mission_id, "issue_count": len(report.issues)},
        )
        return report

    async def upload_mission_by_id(self, mission_id: str) -> MissionUploadResponse:
        record = self.get_mission(mission_id)
        report = validate_mission(
            mission_id=mission_id,
            home_lat_deg=record.home_lat_deg,
            home_lon_deg=record.home_lon_deg,
            waypoints=record.waypoints,
            settings=self.settings,
        )
        staged = bool(report.valid)
        updated = self.mission_repo.stage_mission_preview(
            mission_id=mission_id,
            validation=report,
            staged=staged,
            updated_at_ms=self._now_ms(),
        )
        if staged and updated is not None:
            self._staged_mission = updated
        elif self._staged_mission is not None and self._staged_mission.mission_id == mission_id:
            self._staged_mission = None

        detail = (
            "vegapilot_autopilot_sil.dll does not export vp_mission_load_and_validate or "
            "vp_mission_start; mission validated and staged locally for GCS preview only."
            if staged
            else "vegapilot_autopilot_sil.dll does not export vp_mission_load_and_validate or "
            "vp_mission_start, and mission failed vp_mission.c validation so preview was not staged."
        )

        await self.record_and_broadcast_event(
            severity="WARN",
            category="MISSION",
            message=f"Firmware upload requested for '{record.name}' ({mission_id}): HTTP 501 (staged={staged}).",
            details={"mission_id": mission_id, "staged_for_preview": staged, "valid": report.valid},
        )
        if self.ws_manager.client_count > 0:
            await self.ws_manager.broadcast(
                self._make_envelope(
                    "mission_status",
                    {
                        "mission": self._build_mission_telemetry().model_dump(),
                        "mission_record": updated.model_dump() if updated else None,
                    },
                )
            )
        return MissionUploadResponse(
            supported=False,
            code="UNSUPPORTED_FIRMWARE_CAPABILITY",
            detail=detail,
            mission_id=mission_id,
            gcs_validation_passed=report.valid,
            staged_for_preview=staged,
        )

    # --- Simulation ---

    async def list_presets(self) -> list[SimulationPresetInfo]:
        raw = await self._call_runtime(self.sil_runtime.list_presets)
        return [
            p if isinstance(p, SimulationPresetInfo) else SimulationPresetInfo.model_validate(p)
            for p in raw
        ]

    async def get_simulation_status(self) -> SimulationStatusResponse:
        return await self._get_sim_status_normalized()

    async def _broadcast_simulation_status(self, status: SimulationStatusResponse) -> None:
        if self.ws_manager.client_count > 0:
            await self.ws_manager.broadcast(
                self._make_envelope("simulation_status", status.model_dump())
            )

    async def start_simulation(
        self, req: SimulationStartRequest
    ) -> SimulationStatusResponse:
        async with self._sim_lock:
            self._telemetry_history.clear()
            self._emit_timestamps.clear()
            self._live_telemetry = None
            try:
                start_fn = self.sil_runtime.start
                sig = inspect.signature(start_fn)
                if "preset" in sig.parameters:
                    raw = await self._call_runtime(
                        start_fn,
                        preset=req.preset,
                        speed_multiplier=req.speed_multiplier,
                        wind_ned_mps=req.wind_ned_mps,
                        noise_enabled=req.noise_enabled,
                    )
                else:
                    raw = await self._call_runtime(start_fn, req)
            except ValueError as exc:
                raise GcsApiError(422, "INVALID_SIMULATION_REQUEST", str(exc)) from exc
            except RuntimeError as exc:
                raise GcsApiError(409, "SIMULATION_STATE_ERROR", str(exc)) from exc
            status = self._normalize_sim_status(raw)
            await self._broadcast_simulation_status(status)
            if status.status in ("RUNNING", "PAUSED"):
                await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            await self.record_and_broadcast_event(
                severity="INFO",
                category="SIMULATION",
                message=f"SIL simulation started (preset={req.preset}, speed={req.speed_multiplier}x).",
                details={"preset": req.preset, "speed_multiplier": req.speed_multiplier},
            )
            self._wake_event.set()
            return status

    async def pause_simulation(self) -> SimulationStatusResponse:
        async with self._sim_lock:
            cur = await self._get_sim_status_normalized()
            if cur.status != "RUNNING":
                raise GcsApiError(
                    status_code=409,
                    code="SIMULATION_NOT_RUNNING",
                    detail=f"Cannot pause simulation while status is {cur.status}.",
                )
            try:
                raw = await self._call_runtime(self.sil_runtime.pause)
            except RuntimeError as exc:
                raise GcsApiError(409, "SIMULATION_NOT_RUNNING", str(exc)) from exc
            status = self._normalize_sim_status(raw)
            await self._broadcast_simulation_status(status)
            await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            await self.record_and_broadcast_event(
                severity="INFO",
                category="SIMULATION",
                message="SIL simulation paused.",
            )
            self._wake_event.set()
            return status

    async def resume_simulation(self) -> SimulationStatusResponse:
        async with self._sim_lock:
            cur = await self._get_sim_status_normalized()
            if cur.status != "PAUSED":
                raise GcsApiError(
                    status_code=409,
                    code="SIMULATION_NOT_PAUSED",
                    detail=f"Cannot resume simulation while status is {cur.status}.",
                )
            try:
                raw = await self._call_runtime(self.sil_runtime.resume)
            except RuntimeError as exc:
                raise GcsApiError(409, "SIMULATION_NOT_PAUSED", str(exc)) from exc
            status = self._normalize_sim_status(raw)
            await self._broadcast_simulation_status(status)
            await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            await self.record_and_broadcast_event(
                severity="INFO",
                category="SIMULATION",
                message="SIL simulation resumed.",
            )
            self._wake_event.set()
            return status

    async def reset_simulation(self) -> SimulationStatusResponse:
        async with self._sim_lock:
            self._telemetry_history.clear()
            self._emit_timestamps.clear()
            self._live_telemetry = None
            raw = await self._call_runtime(self.sil_runtime.reset)
            status = self._normalize_sim_status(raw)
            await self._broadcast_simulation_status(status)
            if status.status in ("RUNNING", "PAUSED"):
                await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            elif self.ws_manager.client_count > 0:
                disconnected = build_disconnected_telemetry(
                    sequence=self.next_sequence(),
                    timestamp_ms=self._now_ms(),
                    sim_status=status,
                    mission_telemetry=self._build_mission_telemetry(),
                    settings=self.settings,
                )
                await self.ws_manager.broadcast(
                    self._make_envelope(
                        "vehicle_status",
                        self._vehicle_status_data(disconnected),
                    )
                )
            await self.record_and_broadcast_event(
                severity="INFO",
                category="SIMULATION",
                message="SIL simulation reset to initial pad state.",
            )
            self._wake_event.set()
            return status

    async def stop_simulation(self) -> SimulationStatusResponse:
        async with self._sim_lock:
            raw = await self._call_runtime(self.sil_runtime.stop)
            status = self._normalize_sim_status(raw)
            self._live_telemetry = None
            self._emit_timestamps.clear()
            await self._broadcast_simulation_status(status)
            if self.ws_manager.client_count > 0:
                disconnected = build_disconnected_telemetry(
                    sequence=self.next_sequence(),
                    timestamp_ms=self._now_ms(),
                    sim_status=status,
                    mission_telemetry=self._build_mission_telemetry(),
                    settings=self.settings,
                )
                await self.ws_manager.broadcast(
                    self._make_envelope(
                        "vehicle_status",
                        self._vehicle_status_data(disconnected),
                    )
                )
            await self.record_and_broadcast_event(
                severity="INFO",
                category="SIMULATION",
                message="SIL simulation stopped and live vehicle authorization cleared.",
            )
            self._wake_event.set()
            return status

    async def execute_command(
        self, req: SimulationCommandRequest
    ) -> SimulationCommandResponse:
        if req.command == "mode" and req.mode_name is None:
            raise GcsApiError(
                status_code=422,
                code="MISSING_MODE_NAME",
                detail="mode_name is required when command='mode'.",
            )
        if req.command == "setpoint_ned" and (
            req.north_m is None or req.east_m is None or req.alt_m is None
        ):
            raise GcsApiError(
                status_code=422,
                code="MISSING_SETPOINT_COORDS",
                detail="north_m, east_m, and alt_m are required when command='setpoint_ned'.",
            )

        async with self._sim_lock:
            cur = await self._get_sim_status_normalized()
            if cur.status not in ("RUNNING", "PAUSED"):
                raise GcsApiError(
                    status_code=409,
                    code="SIMULATION_STOPPED",
                    detail=f"Cannot execute command '{req.command}' while simulation is {cur.status}.",
                )
            raw = await self._call_runtime(self.sil_runtime.execute_command, req)
            resp = (
                raw
                if isinstance(raw, SimulationCommandResponse)
                else SimulationCommandResponse.model_validate(raw)
            )
            await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            await self.record_and_broadcast_event(
                severity="INFO" if resp.accepted else "WARN",
                category="COMMAND",
                message=f"Command '{req.command}' -> accepted={resp.accepted}: {resp.message}",
                details={
                    "command": req.command,
                    "accepted": resp.accepted,
                    "fw_status_code": resp.fw_status_code,
                },
            )
            return resp

    async def apply_faults(
        self, req: SimulationFaultRequest
    ) -> SimulationStatusResponse:
        async with self._sim_lock:
            cur = await self._get_sim_status_normalized()
            if cur.status not in ("RUNNING", "PAUSED"):
                raise GcsApiError(
                    status_code=409,
                    code="SIMULATION_STOPPED",
                    detail=f"Cannot apply faults while simulation is {cur.status}.",
                )
            fault_fn = getattr(self.sil_runtime, "apply_faults", None) or getattr(
                self.sil_runtime, "inject_faults"
            )
            try:
                raw = await self._call_runtime(fault_fn, req)
            except ValueError as exc:
                raise GcsApiError(422, "INVALID_FAULT_REQUEST", str(exc)) from exc
            except RuntimeError as exc:
                raise GcsApiError(409, "SIMULATION_STOPPED", str(exc)) from exc
            status = self._normalize_sim_status(raw)
            await self._broadcast_simulation_status(status)
            await self._capture_and_broadcast_telemetry(include_vehicle_status=True)
            await self.record_and_broadcast_event(
                severity="WARN",
                category="SAFETY",
                message="Simulation fault/environment configuration updated.",
                details=req.model_dump(exclude_none=True),
            )
            return status

    # --- Events & WebSocket Helpers ---

    def list_events(
        self,
        *,
        limit: int = 100,
        severity: Optional[str] = None,
        category: Optional[str] = None,
    ) -> list[EventRecord]:
        norm_severity: Optional[str] = None
        if severity is not None:
            upper = severity.upper()
            if upper not in {"INFO", "WARN", "ERROR", "CRITICAL"}:
                raise GcsApiError(
                    status_code=422,
                    code="INVALID_SEVERITY",
                    detail=f"Invalid severity '{severity}'. Must be INFO, WARN, ERROR, or CRITICAL.",
                )
            norm_severity = upper
        norm_category: Optional[str] = None
        if category is not None:
            upper_cat = category.upper()
            if upper_cat not in {"SYSTEM", "SAFETY", "SIMULATION", "MISSION", "COMMAND", "WEBSOCKET"}:
                raise GcsApiError(
                    status_code=422,
                    code="INVALID_CATEGORY",
                    detail=f"Invalid category '{category}'.",
                )
            norm_category = upper_cat
        return self.event_repo.list_events(
            limit=limit,
            severity=norm_severity,
            category=norm_category,
        )

    async def handle_ws_ping(
        self,
        websocket: WebSocket,
        client_timestamp_ms: Optional[int],
    ) -> None:
        pong = self.ws_manager.build_pong_envelope(
            sequence=self.next_sequence(),
            client_timestamp_ms=client_timestamp_ms,
            timestamp_ms=self._now_ms(),
        )
        await self.ws_manager.send_personal(websocket, pong)

    async def handle_ws_invalid_frame(
        self,
        websocket: WebSocket,
        reason: str,
    ) -> None:
        logger.warning("WebSocket frame validation warning: %s", reason)
        warning_env = self.ws_manager.build_validation_warning_envelope(
            sequence=self.next_sequence(),
            reason=reason,
            timestamp_ms=self._now_ms(),
        )
        await self.ws_manager.send_personal(websocket, warning_env)
