"""Shared pytest fixtures for VEGAPILOT GCS backend tests."""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Any, Optional

import pytest
from fastapi.testclient import TestClient

BACKEND_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(BACKEND_DIR), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from app.core.config import SETTINGS  # noqa: E402
from app.main import create_app  # noqa: E402
from app.schemas.common import EventRecord  # noqa: E402
from app.schemas.mission import MissionRecord  # noqa: E402
from app.schemas.simulation import (  # noqa: E402
    SimulationCommandRequest,
    SimulationCommandResponse,
    SimulationFaultRequest,
    SimulationPresetInfo,
    SimulationStartRequest,
    SimulationStatusResponse,
)
from app.schemas.telemetry import (  # noqa: E402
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
)
from app.services.gcs_service import FallbackSilRuntime  # noqa: E402


class FakeSilRuntime:
    """Deterministic in-memory SIL runtime double preserving M1 safety semantics."""

    def __init__(self) -> None:
        self._fallback = FallbackSilRuntime(SETTINGS)
        self.status = "STOPPED"
        self.preset: Optional[str] = None
        self.speed_multiplier = 1.0
        self.wind_ned_mps = [0.0, 0.0, 0.0]
        self.faults: dict[str, Any] = {}
        self.sim_time_us = 0
        self.armed_state = "DISARMED"
        self.motors_allowed = False
        self.flight_mode = "DISARMED"
        self.emergency_stop = False
        self.failsafe_flags = 0
        self.pwm_us = [1000, 1000, 1000, 1000]
        self.motor_norm = [0.0, 0.0, 0.0, 0.0]
        self.pos_ned = [0.0, 0.0, 0.0]
        self._alerts: list[EventRecord] = []

    def list_presets(self) -> list[SimulationPresetInfo]:
        return self._fallback.list_presets()

    def get_status(self) -> SimulationStatusResponse:
        return SimulationStatusResponse(
            status=self.status,  # type: ignore[arg-type]
            preset=self.preset,
            elapsed_sim_s=round(self.sim_time_us / 1_000_000.0, 3),
            speed_multiplier=self.speed_multiplier,
            dll_loaded=self.status != "STOPPED",
            dll_path=str(SETTINGS.autopilot_dll_path),
            wind_ned_mps=list(self.wind_ned_mps),
            faults=dict(self.faults),
            capabilities={
                "arm_supported": True,
                "mode_supported": True,
                "guided_setpoint_supported": True,
                "rtl_supported": True,
                "land_supported": True,
                "mission_upload_supported": False,
            },
            last_error=None,
        )

    def start(self, req: SimulationStartRequest) -> SimulationStatusResponse:
        self.status = "RUNNING"
        self.preset = req.preset
        self.speed_multiplier = req.speed_multiplier
        self.wind_ned_mps = list(req.wind_ned_mps) if req.wind_ned_mps else [0.0, 0.0, 0.0]
        self.faults = {}
        self.sim_time_us = 200_000
        self.armed_state = "DISARMED"
        self.motors_allowed = False
        self.flight_mode = "DISARMED"
        self.emergency_stop = False
        self.failsafe_flags = 0
        self.pwm_us = [1000, 1000, 1000, 1000]
        self.motor_norm = [0.0, 0.0, 0.0, 0.0]
        return self.get_status()

    def pause(self) -> SimulationStatusResponse:
        self.status = "PAUSED"
        return self.get_status()

    def resume(self) -> SimulationStatusResponse:
        self.status = "RUNNING"
        return self.get_status()

    def reset(self) -> SimulationStatusResponse:
        self.sim_time_us = 0
        self.armed_state = "DISARMED"
        self.motors_allowed = False
        self.flight_mode = "DISARMED"
        self.emergency_stop = False
        self.failsafe_flags = 0
        self.pwm_us = [1000, 1000, 1000, 1000]
        self.motor_norm = [0.0, 0.0, 0.0, 0.0]
        self.pos_ned = [0.0, 0.0, 0.0]
        self.faults = {}
        return self.get_status()

    def stop(self) -> SimulationStatusResponse:
        self.reset()
        self.status = "STOPPED"
        self.preset = None
        return self.get_status()

    def execute_command(
        self, req: SimulationCommandRequest
    ) -> SimulationCommandResponse:
        if req.command == "arm":
            if self.emergency_stop:
                return SimulationCommandResponse(
                    command="arm",
                    accepted=False,
                    fw_status_code=-5,
                    message="Arming blocked by M1 EMERGENCY_STOP lock.",
                )
            self.armed_state = "ARMED"
            self.motors_allowed = True
            self.flight_mode = "MANUAL"
            self.pwm_us = [1050, 1050, 1050, 1050]
            self.motor_norm = [0.05, 0.05, 0.05, 0.05]
            return SimulationCommandResponse(
                command="arm", accepted=True, fw_status_code=0, message="Armed via C99 M1."
            )
        if req.command == "disarm":
            self.armed_state = "DISARMED"
            self.motors_allowed = False
            self.flight_mode = "DISARMED"
            self.pwm_us = [1000, 1000, 1000, 1000]
            self.motor_norm = [0.0, 0.0, 0.0, 0.0]
            return SimulationCommandResponse(
                command="disarm", accepted=True, fw_status_code=0, message="Disarmed."
            )
        if req.command == "mode":
            self.flight_mode = req.mode_name or "MANUAL"
            return SimulationCommandResponse(
                command="mode",
                accepted=True,
                fw_status_code=0,
                message=f"Mode switched to {self.flight_mode}.",
            )
        if req.command == "setpoint_ned":
            self.pos_ned = [req.north_m or 0.0, req.east_m or 0.0, -(req.alt_m or 0.0)]
            return SimulationCommandResponse(
                command="setpoint_ned",
                accepted=True,
                fw_status_code=0,
                message="Setpoint updated.",
            )
        if req.command == "emergency_stop":
            self.emergency_stop = True
            self.armed_state = "EMERGENCY_STOP"
            self.motors_allowed = False
            self.flight_mode = "EMERGENCY_STOP"
            self.pwm_us = [1000, 1000, 1000, 1000]
            self.motor_norm = [0.0, 0.0, 0.0, 0.0]
            self._alerts.append(
                EventRecord(
                    timestamp_ms=int(time.time() * 1000),
                    severity="CRITICAL",
                    category="SAFETY",
                    message="M1 EMERGENCY_STOP activated: motors locked to 1000 us.",
                )
            )
            return SimulationCommandResponse(
                command="emergency_stop",
                accepted=True,
                fw_status_code=0,
                message="Emergency stop triggered.",
            )
        if req.command == "clear_emergency_stop":
            self.emergency_stop = False
            self.armed_state = "DISARMED"
            self.flight_mode = "DISARMED"
            return SimulationCommandResponse(
                command="clear_emergency_stop",
                accepted=True,
                fw_status_code=0,
                message="Emergency stop cleared (remains DISARMED).",
            )
        return SimulationCommandResponse(
            command=req.command,
            accepted=True,
            fw_status_code=0,
            message=f"Executed {req.command}.",
        )

    def apply_faults(self, req: SimulationFaultRequest) -> SimulationStatusResponse:
        if req.wind_ned_mps is not None:
            self.wind_ned_mps = list(req.wind_ned_mps)
        patch = req.model_dump(exclude_none=True)
        self.faults.update(patch)
        if req.gnss_valid is False:
            self.failsafe_flags |= 1 << 4
            self._alerts.append(
                EventRecord(
                    timestamp_ms=int(time.time() * 1000),
                    severity="WARN",
                    category="SAFETY",
                    message="GNSS fault injected in SIL environment.",
                )
            )
        return self.get_status()

    def build_telemetry_payload(
        self,
        sequence: int,
        timestamp_ms: int,
        staged_mission: Optional[MissionRecord] = None,
    ) -> TelemetryPayload:
        if self.status == "RUNNING":
            self.sim_time_us += 100_000
        healthy_ch = SensorChannelHealth(
            state="HEALTHY",
            valid=True,
            last_sample_us=self.sim_time_us,
            detail="OK",
        )
        gnss_ok = self.faults.get("gnss_valid", True)
        gnss_ch = (
            healthy_ch
            if gnss_ok
            else SensorChannelHealth(
                state="FAULT",
                valid=False,
                last_sample_us=self.sim_time_us,
                detail="Injected GNSS outage",
            )
        )
        return TelemetryPayload(
            schema_version=SETTINGS.schema_version,
            timestamp_ms=timestamp_ms,
            sim_time_us=self.sim_time_us,
            sequence=sequence,
            connection_state="CONNECTED",
            stale_threshold_ms=SETTINGS.stale_threshold_ms,
            data_source="SIM_SIL",
            armed_state=self.armed_state,
            motors_allowed=self.motors_allowed,
            flight_mode=self.flight_mode,
            setpoint_owner="POS_CTL" if self.motors_allowed else "NONE",
            rtl_state="IDLE",
            land_state="IDLE",
            landed_confirmed=not self.motors_allowed,
            home_position=PositionTelemetry(
                lat_deg=13.0,
                lon_deg=77.5,
                relative_altitude_m=0.0,
                north_m=0.0,
                east_m=0.0,
                down_m=0.0,
            ),
            position=PositionTelemetry(
                lat_deg=13.0,
                lon_deg=77.5,
                relative_altitude_m=-self.pos_ned[2],
                north_m=self.pos_ned[0],
                east_m=self.pos_ned[1],
                down_m=self.pos_ned[2],
            ),
            velocity=VelocityTelemetry(
                ground_speed_mps=0.0,
                vertical_speed_mps=0.0,
                north_mps=0.0,
                east_mps=0.0,
                down_mps=0.0,
            ),
            attitude=AttitudeTelemetry(roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, valid=True),
            battery=BatteryTelemetry(
                voltage_v=15.6,
                current_a=2.1,
                percentage=88.0,
                source="SIMULATED_PLANT",
            ),
            gnss=GnssTelemetry(
                fix_type=3 if gnss_ok else 0,
                satellites=10 if gnss_ok else 0,
                hdop=1.0 if gnss_ok else 99.9,
                nav_state="HEALTHY" if gnss_ok else "DEGRADED_NO_GNSS",
                nav_healthy=bool(gnss_ok),
                source="SIMULATED_PLANT",
            ),
            actuators=ActuatorsTelemetry(
                pwm_us=list(self.pwm_us),
                motor_norm=list(self.motor_norm),
                saturated=False,
            ),
            sensor_health=SensorHealthMatrix(
                imu=healthy_ch,
                barometer=healthy_ch,
                gnss=gnss_ch,
                magnetometer=healthy_ch,
                rc=healthy_ch,
            ),
            failsafe=FailsafeTelemetry(
                flags_bitmask=self.failsafe_flags,
                latched_bitmask=self.failsafe_flags,
                active_labels=["GNSS_LOSS"] if not gnss_ok else [],
                latched_labels=["GNSS_LOSS"] if not gnss_ok else [],
                emergency_stop=self.emergency_stop,
                capabilities=CapabilitiesStatus(
                    arm_supported=True,
                    mode_supported=True,
                    guided_setpoint_supported=True,
                    rtl_supported=True,
                    land_supported=True,
                    mission_upload_supported=False,
                ),
            ),
            mission=MissionTelemetry(
                active_mission_id=staged_mission.mission_id if staged_mission else None,
                state="STAGED_GCS_PREVIEW" if staged_mission else "EMPTY",
                current_waypoint=None,
                waypoint_count=staged_mission.waypoint_count if staged_mission else None,
                firmware_accepted=False,
            ),
            simulation=SimulationSummary(
                status=self.status,  # type: ignore[arg-type]
                scenario_name=self.preset,
                elapsed_sim_s=round(self.sim_time_us / 1_000_000.0, 3),
                speed_multiplier=self.speed_multiplier,
                dll_loaded=True,
                wind_ned_mps=list(self.wind_ned_mps),
            ),
        )

    def drain_alerts(self) -> list[EventRecord]:
        drained = list(self._alerts)
        self._alerts.clear()
        return drained


@pytest.fixture
def temp_db_path(tmp_path: Path) -> Path:
    return tmp_path / "test_vegapilot.sqlite3"


@pytest.fixture
def fake_runtime() -> FakeSilRuntime:
    return FakeSilRuntime()


@pytest.fixture
def client(temp_db_path: Path, fake_runtime: FakeSilRuntime):
    app = create_app(db_path=temp_db_path, sil_runtime=fake_runtime)
    with TestClient(app) as tc:
        yield tc


@pytest.fixture
def default_client(temp_db_path: Path):
    app = create_app(db_path=temp_db_path)
    with TestClient(app) as tc:
        yield tc
