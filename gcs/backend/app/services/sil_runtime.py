"""Closed-loop 6-DOF C99 SIL runtime adapter for VEGAPILOT GCS.

Couples the compiled C99 autopilot shared library (``vegapilot_autopilot_sil.dll``
via ``AutopilotSILBridge``) with the Python 6-DOF physics plant (``simulation/``),
scheduled preset timelines, fault injection, geodetic WGS-84 projection, and
honest ``TelemetryPayload`` / alert emission.
"""

from __future__ import annotations

import asyncio
import inspect
import math
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Literal, Optional, Sequence

_REPO_ROOT = Path(__file__).resolve().parents[4]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from simulation.adapters.sil_bridge import (  # noqa: E402
    ARM_DISARMED,
    ARM_EMERGENCY_STOP,
    ARM_FAILSAFE_ACTIVE,
    ARM_PREARM_FAIL,
    ApSilStatus,
    AutopilotSILBridge,
    FM_EMERGENCY_STOP,
    LAND_ABORTED,
    RTL_ABORTED,
)
from simulation.configuration.vehicle_params import VehicleParams  # noqa: E402
from simulation.models.actuators_battery import ActuatorBatteryModel  # noqa: E402
from simulation.models.rigid_body_6dof import RigidBody6DOF  # noqa: E402
from simulation.models.sensors import (  # noqa: E402
    SensorFaultConfig,
    SensorSuite,
    SynthesizedSensors,
)
from simulation.models.wind_field import WindField, WindProfile  # noqa: E402
from simulation.scenarios.presets import (  # noqa: E402
    emergency_stop_mid_flight_scenario,
    hover_and_step_response_scenario,
    landing_baro_drift_and_sag_scenario,
    motor_degradation_pos_hold_scenario,
    rtl_climb_cruise_hover_land_scenario,
    rtl_gnss_outage_fallback_scenario,
    rtl_headwind_and_gust_scenario,
)
from simulation.scenarios.runner import ScenarioSpec, ScheduledEvent  # noqa: E402

from ..core.config import SETTINGS  # noqa: E402
from ..core.constants import (  # noqa: E402
    ARM_STATES,
    FLIGHT_MODES,
    LAND_STATES,
    MODE_NAME_TO_ID,
    NAV_STATES,
    RTL_STATES,
    SETPOINT_OWNERS,
    decode_failsafe_flags,
)
from ..schemas.simulation import (  # noqa: E402
    SimulationCommandRequest,
    SimulationCommandResponse,
    SimulationFaultRequest,
    SimulationPresetInfo,
    SimulationStatusResponse,
)
from ..schemas.telemetry import (  # noqa: E402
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

# WGS-84 constants matching firmware/estimator/vp_gnss_proc.c
_WGS84_A_M = 6378137.0
_WGS84_E2 = 0.00669437999014

# Failsafe bits considered CRITICAL vs WARN
_CRITICAL_FAILSAFE_MASK = (
    (1 << 1)   # LOW_BATT_CRIT
    | (1 << 5)   # IMU_FAULT
    | (1 << 6)   # ATTITUDE_LIMIT
    | (1 << 7)   # WATCHDOG
    | (1 << 9)   # BATT_FAULT
    | (1 << 10)  # ATTITUDE_FAULT
)

_VP_STATUS_LABELS: dict[int, str] = {
    0: "VP_OK",
    -1: "VP_ERR_INVALID_ARG",
    -2: "VP_ERR_STATE",
    -3: "VP_ERR_FULL",
    -4: "VP_ERR_TIMEOUT",
    -5: "VP_ERR_SAFETY_LOCK",
    -6: "VP_ERR_NAN",
}

_SENSOR_TIMEOUT_US: dict[str, int] = {
    "imu": 100_000,
    "barometer": 250_000,
    "gnss": 1_500_000,
    "magnetometer": 250_000,
    "rc": 500_000,
}

SimState = Literal["STOPPED", "RUNNING", "PAUSED", "ERROR"]


class SilRuntimeStateError(RuntimeError):
    """Raised when a lifecycle or fault action is invalid in the current runtime state."""


@dataclass(frozen=True)
class _PresetEntry:
    id: str
    display_name: str
    description: str
    builder: Callable[[], ScenarioSpec]


def _free_flight_scenario() -> ScenarioSpec:
    return ScenarioSpec(
        name="free_flight",
        duration_s=0.0,
        events=(),
    )


_PRESET_REGISTRY: dict[str, _PresetEntry] = {
    "free_flight": _PresetEntry(
        id="free_flight",
        display_name="Free Flight (Pad Ready)",
        description="Starts disarmed on ground pad with no scripted events for manual GCS control.",
        builder=_free_flight_scenario,
    ),
    "hover_and_step": _PresetEntry(
        id="hover_and_step",
        display_name="Hover & Step Response",
        description="Takeoff to 6 m AGL, step to (8 m N, -4 m E, 8 m AGL), and hold.",
        builder=hover_and_step_response_scenario,
    ),
    "rtl_full": _PresetEntry(
        id="rtl_full",
        display_name="RTL Full Climb-Cruise-Hover-Land",
        description="Fly out to (22 m N, 8 m E, 5 m AGL), execute full RTL, land, and disarm.",
        builder=rtl_climb_cruise_hover_land_scenario,
    ),
    "rtl_headwind_gust": _PresetEntry(
        id="rtl_headwind_gust",
        display_name="RTL Under Headwind & Gust",
        description="RTL from (20 m N, -10 m E) under 3.5 m/s steady headwind and 3.0 m/s gust.",
        builder=rtl_headwind_and_gust_scenario,
    ),
    "rtl_gnss_outage": _PresetEntry(
        id="rtl_gnss_outage",
        display_name="RTL GNSS Outage Fallback",
        description="GNSS outage mid-RTL triggers fallback transition to leveled controlled landing.",
        builder=rtl_gnss_outage_fallback_scenario,
    ),
    "landing_baro_sag": _PresetEntry(
        id="landing_baro_sag",
        display_name="Controlled Landing (Baro Bias & Sag)",
        description="Controlled landing under +0.8 m barometer bias and 28% SoC battery voltage sag.",
        builder=landing_baro_drift_and_sag_scenario,
    ),
    "estop_cut": _PresetEntry(
        id="estop_cut",
        display_name="Emergency Stop Mid-Flight",
        description="Mid-flight E-STOP immediately cuts PWM to 1000 us and locks M1 authorization.",
        builder=emergency_stop_mid_flight_scenario,
    ),
    "motor_degradation": _PresetEntry(
        id="motor_degradation",
        display_name="Motor Degradation Position Hold",
        description="15% thrust loss on Motor 1 in flight stabilized by M2 attitude and position loops.",
        builder=motor_degradation_pos_hold_scenario,
    ),
}


def _finite_or_none(value: float) -> Optional[float]:
    return float(value) if math.isfinite(value) else None


def _status_name(code: int) -> str:
    return _VP_STATUS_LABELS.get(code, f"VP_ERR({code})")


class SilRuntime:
    """Thread-safe closed-loop C99 SIL + 6-DOF physics runtime for VEGAPILOT GCS."""

    def __init__(
        self,
        dll_path: Optional[Path | str] = None,
        params: Optional[VehicleParams] = None,
        dt_us: int = SETTINGS.sim_dt_us,
        seed: int = 42,
        stale_threshold_ms: int = SETTINGS.stale_threshold_ms,
        schema_version: str = SETTINGS.schema_version,
        time_ms_fn: Optional[Callable[[], int]] = None,
    ) -> None:
        if dt_us <= 0:
            raise ValueError("dt_us must be positive")
        self._lock = threading.RLock()
        self._dll_path = Path(dll_path) if dll_path is not None else SETTINGS.autopilot_dll_path
        self._base_params = params if params is not None else VehicleParams()
        self._active_params = self._base_params
        self._dt_us = int(dt_us)
        self._dt_s = float(self._dt_us) * 1e-6
        self._seed = int(seed)
        self._stale_threshold_ms = int(stale_threshold_ms)
        self._schema_version = schema_version
        self._time_ms_fn = time_ms_fn if time_ms_fn is not None else (lambda: int(time.time() * 1000))

        self._rn_m, self._rm_cos_lat_m = self._compute_wgs84_radii(
            self._base_params.sensors.origin_lat_deg
        )

        self._bridge: Optional[AutopilotSILBridge] = None
        self._dll_loaded = False
        self._last_error: Optional[str] = None
        self._status: SimState = "STOPPED"

        self._preset: Optional[str] = None
        self._spec: Optional[ScenarioSpec] = None
        self._speed_multiplier: float = 1.0
        self._start_wind_override: Optional[tuple[float, float, float]] = None
        self._wind_override: Optional[tuple[float, float, float]] = None
        self._noise_enabled: bool = True

        self._rb: Optional[RigidBody6DOF] = None
        self._act: Optional[ActuatorBatteryModel] = None
        self._wind: WindField = WindField()
        self._sensors: Optional[SensorSuite] = None
        self._faults: SensorFaultConfig = SensorFaultConfig()

        self._events: tuple[ScheduledEvent, ...] = ()
        self._ev_idx: int = 0
        self._now_us: int = 0
        self._sim_step_count: int = 0
        self._elapsed_sim_s: float = 0.0
        self._airborne_cleared: bool = False
        self._watchdog_tripped: bool = False

        self._last_fw: Optional[ApSilStatus] = None
        self._last_sensors: Optional[SynthesizedSensors] = None
        self._last_sample_us: dict[str, Optional[int]] = self._empty_sample_us()
        self._home_position: Optional[PositionTelemetry] = None
        self._last_step_wall_ms: int = self._time_ms_fn()
        self._sequence: int = 0

        self._prev_arm_state: Optional[int] = None
        self._prev_mode: Optional[int] = None
        self._prev_failsafe_flags: int = 0
        self._prev_rtl_state: Optional[int] = None
        self._prev_land_state: Optional[int] = None
        self._prev_landed_confirmed: bool = False
        self._alerts: deque[dict[str, Any]] = deque(maxlen=500)

        self._loop_task: Optional[asyncio.Task[None]] = None
        self._loop_stop_event: Optional[asyncio.Event] = None

        self._try_load_bridge()

    @staticmethod
    def _empty_sample_us() -> dict[str, Optional[int]]:
        return {
            "imu": None,
            "barometer": None,
            "gnss": None,
            "magnetometer": None,
            "rc": None,
        }

    @staticmethod
    def _compute_wgs84_radii(lat_deg: float) -> tuple[float, float]:
        lat0_rad = math.radians(lat_deg)
        sin_lat = math.sin(lat0_rad)
        cos_lat = max(1e-6, math.cos(lat0_rad))
        denom = max(1e-9, 1.0 - _WGS84_E2 * sin_lat * sin_lat)
        sqrt_denom = math.sqrt(denom)
        rn_m = (_WGS84_A_M * (1.0 - _WGS84_E2)) / (denom * sqrt_denom)
        rm_cos_lat_m = (_WGS84_A_M / sqrt_denom) * cos_lat
        return rn_m, rm_cos_lat_m

    def _ned_to_geodetic(
        self,
        north_m: Optional[float],
        east_m: Optional[float],
    ) -> tuple[Optional[float], Optional[float]]:
        if north_m is None or east_m is None:
            return None, None
        sp = self._active_params.sensors
        lat_deg = sp.origin_lat_deg + math.degrees(north_m / self._rn_m)
        lon_deg = sp.origin_lon_deg + math.degrees(east_m / self._rm_cos_lat_m)
        return _finite_or_none(lat_deg), _finite_or_none(lon_deg)

    def _try_load_bridge(self) -> bool:
        if self._bridge is not None and self._dll_loaded:
            return True
        try:
            self._bridge = AutopilotSILBridge(dll_path=self._dll_path)
            self._dll_loaded = True
            self._last_error = None
            return True
        except (FileNotFoundError, OSError) as exc:
            self._bridge = None
            self._dll_loaded = False
            self._last_error = str(exc)
            return False

    @property
    def dll_loaded(self) -> bool:
        with self._lock:
            return self._dll_loaded

    @property
    def dll_path(self) -> Path:
        return self._dll_path

    @property
    def status(self) -> SimState:
        with self._lock:
            return self._status

    @property
    def last_error(self) -> Optional[str]:
        with self._lock:
            return self._last_error

    @property
    def sequence(self) -> int:
        with self._lock:
            return self._sequence

    def list_presets(self) -> list[SimulationPresetInfo]:
        """Return metadata for all supported SIL presets including free_flight."""
        presets: list[SimulationPresetInfo] = []
        for entry in _PRESET_REGISTRY.values():
            spec = entry.builder()
            presets.append(
                SimulationPresetInfo(
                    id=entry.id,
                    name=entry.display_name,
                    description=entry.description,
                    duration_s=float(spec.duration_s),
                    events_count=len(spec.events),
                )
            )
        return presets

    def get_capabilities(self) -> CapabilitiesStatus:
        with self._lock:
            loaded = self._dll_loaded
        return CapabilitiesStatus(
            arm_supported=loaded,
            mode_supported=loaded,
            guided_setpoint_supported=loaded,
            rtl_supported=loaded,
            land_supported=loaded,
            mission_upload_supported=False,
        )

    def _push_alert(
        self,
        severity: Literal["INFO", "WARN", "ERROR", "CRITICAL"],
        category: Literal["SYSTEM", "SAFETY", "SIMULATION", "MISSION", "COMMAND", "WEBSOCKET"],
        message: str,
        details: Optional[dict[str, Any]] = None,
    ) -> None:
        self._alerts.append(
            {
                "timestamp_ms": int(self._time_ms_fn()),
                "severity": severity,
                "category": category,
                "message": message,
                "details": details or {},
            }
        )

    def drain_alerts(self) -> list[dict[str, Any]]:
        """Atomically drain queued state-transition and fault alerts."""
        with self._lock:
            if not self._alerts:
                return []
            drained = list(self._alerts)
            self._alerts.clear()
            return drained

    def _current_wind_list(self) -> list[float]:
        profile = self._wind.profile
        wn, we, wd = profile.steady_ned_mps
        for gust in profile.gusts:
            gn, ge, gd = gust.sample(self._elapsed_sim_s)
            wn += gn
            we += ge
            wd += gd
        return [round(float(wn), 4), round(float(we), 4), round(float(wd), 4)]

    def _fault_snapshot(self) -> dict[str, object]:
        motor_eff = list(self._act.state.motor_eff_scale) if self._act is not None else [1.0, 1.0, 1.0, 1.0]
        soc = round(float(self._act.state.soc), 4) if self._act is not None else self._active_params.battery.initial_soc
        return {
            "imu_valid": self._faults.imu_valid,
            "mag_valid": self._faults.mag_valid,
            "baro_valid": self._faults.baro_valid,
            "baro_bias_m": self._faults.baro_bias_m,
            "gnss_valid": self._faults.gnss_valid,
            "gnss_jump_ned_m": [float(self._faults.gnss_jump_ned_m[0]), float(self._faults.gnss_jump_ned_m[1])],
            "rc_link_ok": self._faults.rc_link_ok,
            "batt_valid": self._faults.batt_valid,
            "batt_override_v": self._faults.batt_override_v,
            "batt_soc": soc,
            "motor_eff_scale": [float(v) for v in motor_eff],
            "watchdog_tripped": self._watchdog_tripped,
            "noise_enabled": self._faults.noise_enabled,
        }

    def get_status(self) -> SimulationStatusResponse:
        with self._lock:
            return SimulationStatusResponse(
                status=self._status,
                preset=self._preset,
                elapsed_sim_s=round(self._elapsed_sim_s, 6),
                speed_multiplier=self._speed_multiplier,
                dll_loaded=self._dll_loaded,
                dll_path=str(self._dll_path),
                wind_ned_mps=self._current_wind_list(),
                faults=self._fault_snapshot(),
                capabilities=self.get_capabilities().model_dump(),
                last_error=self._last_error,
            )

    def _initialize_run_locked(
        self,
        preset: str,
        speed_multiplier: float,
        wind_ned_mps: Optional[Sequence[float]],
        noise_enabled: bool,
        target_status: SimState,
    ) -> SimulationStatusResponse:
        if preset not in _PRESET_REGISTRY:
            raise ValueError(f"Unknown simulation preset '{preset}'")
        if not math.isfinite(speed_multiplier) or speed_multiplier < 0.25 or speed_multiplier > 5.0:
            raise ValueError("speed_multiplier must be in [0.25, 5.0]")

        wind_override: Optional[tuple[float, float, float]] = None
        if wind_ned_mps is not None:
            if len(wind_ned_mps) != 3 or not all(math.isfinite(float(w)) for w in wind_ned_mps):
                raise ValueError("wind_ned_mps must contain 3 finite floats")
            wind_override = (float(wind_ned_mps[0]), float(wind_ned_mps[1]), float(wind_ned_mps[2]))

        if not self._try_load_bridge() or self._bridge is None:
            self._status = "ERROR"
            self._preset = preset
            self._speed_multiplier = float(speed_multiplier)
            self._wind_override = wind_override
            self._noise_enabled = bool(noise_enabled)
            self._sequence += 1
            self._push_alert(
                "ERROR",
                "SIMULATION",
                f"Cannot start simulation '{preset}': autopilot DLL unavailable",
                {"dll_path": str(self._dll_path), "error": self._last_error},
            )
            return self.get_status()

        spec = _PRESET_REGISTRY[preset].builder()
        self._preset = preset
        self._spec = spec
        self._active_params = self._base_params if spec.params == VehicleParams() else spec.params
        self._rn_m, self._rm_cos_lat_m = self._compute_wgs84_radii(
            self._active_params.sensors.origin_lat_deg
        )
        self._speed_multiplier = float(speed_multiplier)
        self._wind_override = wind_override
        self._noise_enabled = bool(noise_enabled)

        sp = self._active_params.sensors
        rc_init = self._bridge.init(sp.origin_lat_deg, sp.origin_lon_deg, sp.origin_alt_m, sp.sea_level_pa)
        if rc_init != 0:
            self._status = "ERROR"
            self._last_error = f"vp_ap_sil_init failed with {_status_name(rc_init)}"
            self._sequence += 1
            self._push_alert("ERROR", "SIMULATION", self._last_error, {"preset": preset})
            return self.get_status()

        self._rb = RigidBody6DOF(self._active_params)
        self._rb.reset(spec.init_pos_ned_m, spec.init_vel_ned_mps, spec.init_euler_deg)
        self._act = ActuatorBatteryModel(self._active_params)

        base_wind = spec.wind
        if wind_override is not None:
            wind_profile = WindProfile(
                steady_ned_mps=wind_override,
                gusts=base_wind.gusts,
                ground_shear_alt_m=base_wind.ground_shear_alt_m,
            )
        else:
            wind_profile = base_wind
        self._wind = WindField(wind_profile)

        self._sensors = SensorSuite(self._active_params, seed=self._seed)
        self._faults = SensorFaultConfig(noise_enabled=self._noise_enabled)
        self._events = tuple(sorted(spec.events, key=lambda e: e.time_s))
        self._ev_idx = 0
        self._now_us = 0
        self._sim_step_count = 0
        self._elapsed_sim_s = 0.0
        self._watchdog_tripped = False
        self._home_position = None
        self._last_sample_us = self._empty_sample_us()
        self._alerts.clear()

        in_air = (-self._rb.state.pos_ned_m[2]) > 0.20
        self._airborne_cleared = in_air
        self._bridge.set_landed(not in_air)
        self._bridge.force_watchdog_trip(False)

        # Prime multi-rate sensor pipelines and estimators on stationary pad while disarmed
        for _ in range(spec.prime_steps):
            self._now_us = (self._now_us + self._dt_us) & 0xFFFFFFFF
            syn = self._sensors.sample(self._now_us, self._rb.state, self._act.state, self._faults)
            self._update_sensor_timestamps(syn)
            self._bridge.push_sensors(syn)
            self._bridge.step(self._dt_us)
            self._last_sensors = syn

        fw = self._bridge.get_status()
        self._last_fw = fw
        self._sync_transition_baseline(fw)
        self._last_error = None
        self._status = target_status
        self._last_step_wall_ms = int(self._time_ms_fn())
        self._sequence += 1
        return self.get_status()

    def start(
        self,
        preset: str = "free_flight",
        speed_multiplier: float = 1.0,
        wind_ned_mps: Optional[Sequence[float]] = None,
        noise_enabled: bool = True,
    ) -> SimulationStatusResponse:
        """Initialize and start a closed-loop 6-DOF C99 SIL session."""
        with self._lock:
            if wind_ned_mps is not None:
                if len(wind_ned_mps) != 3 or not all(math.isfinite(float(w)) for w in wind_ned_mps):
                    raise ValueError("wind_ned_mps must contain 3 finite floats")
                self._start_wind_override = (
                    float(wind_ned_mps[0]),
                    float(wind_ned_mps[1]),
                    float(wind_ned_mps[2]),
                )
            else:
                self._start_wind_override = None

            status = self._initialize_run_locked(
                preset=preset,
                speed_multiplier=speed_multiplier,
                wind_ned_mps=self._start_wind_override,
                noise_enabled=noise_enabled,
                target_status="RUNNING",
            )
            if self._status == "RUNNING":
                self._push_alert(
                    "INFO",
                    "SIMULATION",
                    f"Simulation started with preset '{preset}' at {self._speed_multiplier:.2f}x",
                    {"preset": preset, "speed_multiplier": self._speed_multiplier},
                )
            return status

    def pause(self) -> SimulationStatusResponse:
        """Freeze physics and C99 stepping while retaining simulation state."""
        with self._lock:
            if self._status in ("STOPPED", "ERROR"):
                raise SilRuntimeStateError(f"Cannot pause simulation while status is {self._status}")
            if self._status == "RUNNING":
                self._status = "PAUSED"
                self._last_step_wall_ms = int(self._time_ms_fn())
                self._sequence += 1
                self._push_alert(
                    "INFO",
                    "SIMULATION",
                    "Simulation paused",
                    {"elapsed_sim_s": round(self._elapsed_sim_s, 3)},
                )
            return self.get_status()

    def resume(self) -> SimulationStatusResponse:
        """Resume a paused simulation session."""
        with self._lock:
            if self._status in ("STOPPED", "ERROR"):
                raise SilRuntimeStateError(f"Cannot resume simulation while status is {self._status}")
            if self._status == "PAUSED":
                self._status = "RUNNING"
                self._last_step_wall_ms = int(self._time_ms_fn())
                self._sequence += 1
                self._push_alert(
                    "INFO",
                    "SIMULATION",
                    "Simulation resumed",
                    {"elapsed_sim_s": round(self._elapsed_sim_s, 3)},
                )
            return self.get_status()

    def reset(self) -> SimulationStatusResponse:
        """Re-initialize 6-DOF plant and C99 autopilot to t=0 pad state."""
        with self._lock:
            preset = self._preset or "free_flight"
            target: SimState = "RUNNING" if self._status == "RUNNING" else "PAUSED"
            status = self._initialize_run_locked(
                preset=preset,
                speed_multiplier=self._speed_multiplier,
                wind_ned_mps=self._start_wind_override,
                noise_enabled=self._noise_enabled,
                target_status=target,
            )
            if self._status in ("RUNNING", "PAUSED"):
                self._push_alert(
                    "INFO",
                    "SIMULATION",
                    f"Simulation reset to initial pad state ('{preset}')",
                    {"preset": preset, "status": self._status},
                )
            return status

    def stop(self) -> SimulationStatusResponse:
        """Cleanly stop simulation and clear live vehicle authorization/telemetry."""
        with self._lock:
            was_active = self._status in ("RUNNING", "PAUSED")
            if self._bridge is not None and self._dll_loaded and was_active:
                try:
                    self._bridge.command_disarm(True)
                    self._bridge.force_watchdog_trip(False)
                except Exception:
                    pass

            self._status = "STOPPED"
            self._preset = None
            self._spec = None
            self._start_wind_override = None
            self._wind_override = None
            self._rb = None
            self._act = None
            self._sensors = None
            self._events = ()
            self._ev_idx = 0
            self._now_us = 0
            self._sim_step_count = 0
            self._elapsed_sim_s = 0.0
            self._airborne_cleared = False
            self._watchdog_tripped = False
            self._faults = SensorFaultConfig(noise_enabled=self._noise_enabled)
            self._wind = WindField()
            self._last_fw = None
            self._last_sensors = None
            self._last_sample_us = self._empty_sample_us()
            self._home_position = None
            self._prev_arm_state = None
            self._prev_mode = None
            self._prev_failsafe_flags = 0
            self._prev_rtl_state = None
            self._prev_land_state = None
            self._prev_landed_confirmed = False
            self._last_step_wall_ms = int(self._time_ms_fn())
            self._sequence += 1
            if was_active:
                self._push_alert("INFO", "SIMULATION", "Simulation stopped")
            return self.get_status()

    def _update_sensor_timestamps(self, syn: SynthesizedSensors) -> None:
        if syn.imu_ready:
            self._last_sample_us["imu"] = int(syn.ts_us)
        if syn.baro_ready:
            self._last_sample_us["barometer"] = int(syn.ts_us)
        if syn.gnss_ready:
            self._last_sample_us["gnss"] = int(syn.ts_us)
        if syn.mag_ready:
            self._last_sample_us["magnetometer"] = int(syn.ts_us)
        if syn.rc_ready:
            self._last_sample_us["rc"] = int(syn.ts_us)

    def _sync_transition_baseline(self, fw: ApSilStatus) -> None:
        self._prev_arm_state = int(fw.arm_state)
        self._prev_mode = int(fw.active_mode)
        self._prev_failsafe_flags = int(fw.failsafe_flags)
        self._prev_rtl_state = int(fw.rtl_state)
        self._prev_land_state = int(fw.land_state)
        self._prev_landed_confirmed = bool(fw.landed_confirmed)

    def _check_fw_transitions(self, fw: ApSilStatus) -> None:
        arm_now = int(fw.arm_state)
        if self._prev_arm_state is not None and arm_now != self._prev_arm_state:
            prev_lbl = ARM_STATES.get(self._prev_arm_state, str(self._prev_arm_state))
            new_lbl = ARM_STATES.get(arm_now, str(arm_now))
            if arm_now == ARM_EMERGENCY_STOP:
                self._push_alert(
                    "CRITICAL",
                    "SAFETY",
                    "EMERGENCY STOP activated: motors locked to 1000 us",
                    {"prev_arm_state": prev_lbl, "arm_state": new_lbl, "sim_time_us": int(fw.now_us)},
                )
            elif arm_now == ARM_FAILSAFE_ACTIVE:
                self._push_alert(
                    "CRITICAL",
                    "SAFETY",
                    f"Safety FAILSAFE_ACTIVE triggered (from {prev_lbl})",
                    {"prev_arm_state": prev_lbl, "arm_state": new_lbl, "sim_time_us": int(fw.now_us)},
                )
            elif arm_now == ARM_PREARM_FAIL:
                self._push_alert(
                    "WARN",
                    "SAFETY",
                    "Pre-arm checks failed",
                    {"prev_arm_state": prev_lbl, "arm_state": new_lbl, "sim_time_us": int(fw.now_us)},
                )
            else:
                self._push_alert(
                    "INFO",
                    "SAFETY",
                    f"Arm state changed: {prev_lbl} -> {new_lbl}",
                    {"prev_arm_state": prev_lbl, "arm_state": new_lbl, "sim_time_us": int(fw.now_us)},
                )
        self._prev_arm_state = arm_now

        mode_now = int(fw.active_mode)
        if self._prev_mode is not None and mode_now != self._prev_mode:
            prev_lbl = FLIGHT_MODES.get(self._prev_mode, str(self._prev_mode))
            new_lbl = FLIGHT_MODES.get(mode_now, str(mode_now))
            if not (mode_now == FM_EMERGENCY_STOP and arm_now == ARM_EMERGENCY_STOP):
                sev: Literal["INFO", "WARN"] = "WARN" if new_lbl == "DEGRADED" else "INFO"
                self._push_alert(
                    sev,
                    "SAFETY",
                    f"Flight mode changed: {prev_lbl} -> {new_lbl}",
                    {"prev_mode": prev_lbl, "flight_mode": new_lbl, "sim_time_us": int(fw.now_us)},
                )
        self._prev_mode = mode_now

        fs_now = int(fw.failsafe_flags)
        added = fs_now & ~self._prev_failsafe_flags
        cleared = self._prev_failsafe_flags & ~fs_now
        if added != 0:
            labels = decode_failsafe_flags(added)
            fs_sev: Literal["WARN", "CRITICAL"] = "CRITICAL" if (added & _CRITICAL_FAILSAFE_MASK) else "WARN"
            self._push_alert(
                fs_sev,
                "SAFETY",
                f"Failsafe triggered: {', '.join(labels)}",
                {"bitmask": added, "labels": labels, "sim_time_us": int(fw.now_us)},
            )
        if cleared != 0:
            labels = decode_failsafe_flags(cleared)
            self._push_alert(
                "INFO",
                "SAFETY",
                f"Failsafe cleared: {', '.join(labels)}",
                {"bitmask": cleared, "labels": labels, "sim_time_us": int(fw.now_us)},
            )
        self._prev_failsafe_flags = fs_now

        rtl_now = int(fw.rtl_state)
        if self._prev_rtl_state is not None and rtl_now != self._prev_rtl_state and (rtl_now != 0 or self._prev_rtl_state != 0):
            prev_lbl = RTL_STATES.get(self._prev_rtl_state, str(self._prev_rtl_state))
            new_lbl = RTL_STATES.get(rtl_now, str(rtl_now))
            rtl_sev: Literal["INFO", "WARN"] = "WARN" if rtl_now == RTL_ABORTED else "INFO"
            self._push_alert(
                rtl_sev,
                "SIMULATION",
                f"RTL state changed: {prev_lbl} -> {new_lbl}",
                {"prev_rtl_state": prev_lbl, "rtl_state": new_lbl, "sim_time_us": int(fw.now_us)},
            )
        self._prev_rtl_state = rtl_now

        land_now = int(fw.land_state)
        if self._prev_land_state is not None and land_now != self._prev_land_state and (land_now != 0 or self._prev_land_state != 0):
            prev_lbl = LAND_STATES.get(self._prev_land_state, str(self._prev_land_state))
            new_lbl = LAND_STATES.get(land_now, str(land_now))
            land_sev: Literal["INFO", "WARN"] = "WARN" if land_now == LAND_ABORTED else "INFO"
            self._push_alert(
                land_sev,
                "SIMULATION",
                f"Landing state changed: {prev_lbl} -> {new_lbl}",
                {"prev_land_state": prev_lbl, "land_state": new_lbl, "sim_time_us": int(fw.now_us)},
            )
        self._prev_land_state = land_now

        landed_now = bool(fw.landed_confirmed)
        if landed_now and not self._prev_landed_confirmed:
            self._push_alert(
                "INFO",
                "SAFETY",
                "Touchdown confirmed by C99 landing detector",
                {"sim_time_us": int(fw.now_us)},
            )
        self._prev_landed_confirmed = landed_now

    def _record_home_from_current(self) -> None:
        sp = self._active_params.sensors
        if self._last_sensors is not None and self._last_sensors.gnss_valid:
            lat = _finite_or_none(float(self._last_sensors.lat_deg))
            lon = _finite_or_none(float(self._last_sensors.lon_deg))
            rel_alt = _finite_or_none(float(self._last_sensors.alt_msl_m - sp.origin_alt_m))
            lat_val = lat if lat is not None else sp.origin_lat_deg
            lon_val = lon if lon is not None else sp.origin_lon_deg
            rel_alt_val = rel_alt if rel_alt is not None else 0.0
            north_m = math.radians(lat_val - sp.origin_lat_deg) * self._rn_m
            east_m = math.radians(lon_val - sp.origin_lon_deg) * self._rm_cos_lat_m
            down_m = -rel_alt_val
            self._home_position = PositionTelemetry(
                lat_deg=lat,
                lon_deg=lon,
                relative_altitude_m=rel_alt,
                north_m=_finite_or_none(north_m),
                east_m=_finite_or_none(east_m),
                down_m=_finite_or_none(down_m),
            )
        elif self._last_fw is not None:
            north_m = _finite_or_none(float(self._last_fw.est_pos_ned_m[0]))
            east_m = _finite_or_none(float(self._last_fw.est_pos_ned_m[1]))
            down_m = _finite_or_none(float(self._last_fw.est_pos_ned_m[2]))
            rel_alt = _finite_or_none(float(self._last_fw.est_alt_m))
            lat, lon = self._ned_to_geodetic(north_m, east_m)
            self._home_position = PositionTelemetry(
                lat_deg=lat,
                lon_deg=lon,
                relative_altitude_m=rel_alt,
                north_m=north_m,
                east_m=east_m,
                down_m=down_m,
            )

    def _apply_scheduled_event(self, ev: ScheduledEvent) -> int:
        assert self._bridge is not None
        assert self._act is not None
        kw = ev.kwargs
        act_name = ev.action

        if act_name == "arm":
            rc = self._bridge.command_arm()
        elif act_name == "disarm":
            rc = self._bridge.command_disarm(bool(kw.get("force_emergency", False)))
        elif act_name == "set_home":
            rc = self._bridge.set_home_current()
            if rc == 0:
                self._record_home_from_current()
        elif act_name == "mode":
            rc = self._bridge.command_mode(int(kw["mode"]))
        elif act_name == "setpoint_ned":
            rc = self._bridge.set_setpoint_ned(
                float(kw["north_m"]),
                float(kw["east_m"]),
                float(kw["alt_m"]),
                float(kw.get("yaw_deg", 0.0)),
            )
        elif act_name == "rtl":
            rc = self._bridge.command_rtl()
        elif act_name == "land":
            rc = self._bridge.command_land()
        elif act_name == "wind":
            self._wind.set_profile(kw["profile"])
            rc = 0
        elif act_name == "motor_eff":
            idx = int(kw["index"])
            scale = float(kw["scale"])
            self._act.set_motor_efficiency(idx, scale)
            self._push_alert(
                "WARN" if scale < 1.0 else "INFO",
                "SIMULATION",
                f"Scenario event: motor {idx} efficiency set to {scale:.2f}",
                {"time_s": ev.time_s, "motor_index": idx, "motor_eff_scale": scale},
            )
            rc = 0
        elif act_name == "battery_soc":
            soc = float(kw["soc"])
            self._act.set_battery_soc(soc)
            self._push_alert(
                "WARN" if soc <= 0.30 else "INFO",
                "SIMULATION",
                f"Scenario event: battery SoC set to {soc * 100.0:.0f}%",
                {"time_s": ev.time_s, "soc": soc},
            )
            rc = 0
        elif act_name == "fault_patch":
            for k, v in kw.items():
                if not hasattr(self._faults, k):
                    raise ValueError(f"Unknown SensorFaultConfig field: {k}")
                setattr(self._faults, k, v)
            self._push_alert(
                "WARN",
                "SIMULATION",
                f"Scenario fault injected: {kw}",
                {"time_s": ev.time_s, "fault_patch": dict(kw)},
            )
            rc = 0
        elif act_name == "estop":
            self._bridge.command_emergency_stop()
            rc = 0
        elif act_name == "watchdog":
            tripped = bool(kw.get("tripped", True))
            self._watchdog_tripped = tripped
            self._bridge.force_watchdog_trip(tripped)
            rc = 0
        else:
            raise ValueError(f"Unknown scheduled scenario action: {act_name}")

        if rc != 0:
            self._push_alert(
                "WARN",
                "SIMULATION",
                f"Scheduled event '{act_name}' at t={ev.time_s:.2f}s rejected ({_status_name(rc)})",
                {"action": act_name, "time_s": ev.time_s, "fw_status_code": rc},
            )
        return rc

    def step_chunk(self, steps: int = 1) -> int:
        """Advance the coupled C99 autopilot + 6-DOF plant deterministically by ``steps`` ticks."""
        if steps < 0:
            raise ValueError("steps must be >= 0")

        with self._lock:
            if (
                self._status != "RUNNING"
                or not self._dll_loaded
                or self._bridge is None
                or self._rb is None
                or self._act is None
                or self._sensors is None
            ):
                return 0

            executed = 0
            for _ in range(steps):
                t_s = float(self._sim_step_count) * self._dt_s
                while self._ev_idx < len(self._events) and t_s >= self._events[self._ev_idx].time_s:
                    ev = self._events[self._ev_idx]
                    self._apply_scheduled_event(ev)
                    self._ev_idx += 1

                rb_cur = self._rb.state
                alt_now = -rb_cur.pos_ned_m[2]
                if not self._airborne_cleared and alt_now > 0.25 and not rb_cur.on_ground:
                    self._airborne_cleared = True
                    self._bridge.set_landed(False)
                elif (
                    self._airborne_cleared
                    and self._last_fw is not None
                    and int(self._last_fw.arm_state) == ARM_DISARMED
                    and rb_cur.on_ground
                    and alt_now < 0.15
                ):
                    self._airborne_cleared = False

                self._now_us = (self._now_us + self._dt_us) & 0xFFFFFFFF
                syn = self._sensors.sample(self._now_us, rb_cur, self._act.state, self._faults)
                self._update_sensor_timestamps(syn)
                self._bridge.push_sensors(syn)
                self._bridge.step(self._dt_us)

                fw = self._bridge.get_status()
                pwm_tuple = (
                    int(fw.pwm_us[0]),
                    int(fw.pwm_us[1]),
                    int(fw.pwm_us[2]),
                    int(fw.pwm_us[3]),
                )
                act_st = self._act.step_pwm(pwm_tuple, self._dt_s)
                wind_ned = self._wind.velocity_ned(t_s, max(0.0, alt_now))
                self._rb.step(act_st.thrust_n, wind_ned, self._dt_s)

                self._sim_step_count += 1
                self._elapsed_sim_s = float(self._sim_step_count) * self._dt_s
                self._last_fw = fw
                self._last_sensors = syn
                self._check_fw_transitions(fw)
                executed += 1

            if executed > 0:
                self._last_step_wall_ms = int(self._time_ms_fn())
                self._sequence += 1
            return executed

    def execute_command(
        self,
        command: SimulationCommandRequest | dict[str, Any],
    ) -> SimulationCommandResponse:
        """Execute a validated GCS simulation command strictly via AutopilotSILBridge."""
        req = (
            command
            if isinstance(command, SimulationCommandRequest)
            else SimulationCommandRequest.model_validate(command)
        )

        with self._lock:
            if not self._dll_loaded or self._bridge is None:
                return SimulationCommandResponse(
                    command=req.command,
                    accepted=False,
                    fw_status_code=-2,
                    message="Autopilot SIL library is not loaded.",
                )
            if self._status not in ("RUNNING", "PAUSED"):
                return SimulationCommandResponse(
                    command=req.command,
                    accepted=False,
                    fw_status_code=-2,
                    message=f"Simulation is {self._status}; start simulation before sending commands.",
                )

            cmd = req.command
            rc = 0
            if cmd == "arm":
                rc = self._bridge.command_arm()
            elif cmd == "disarm":
                rc = self._bridge.command_disarm(bool(req.force_emergency_disarm))
            elif cmd == "mode":
                if req.mode_name is None or req.mode_name not in MODE_NAME_TO_ID:
                    return SimulationCommandResponse(
                        command=cmd,
                        accepted=False,
                        fw_status_code=-1,
                        message="mode_name must be MANUAL, ALTITUDE_HOLD, or POSITION_HOLD.",
                    )
                rc = self._bridge.command_mode(MODE_NAME_TO_ID[req.mode_name])
            elif cmd == "setpoint_ned":
                if req.north_m is None or req.east_m is None or req.alt_m is None:
                    return SimulationCommandResponse(
                        command=cmd,
                        accepted=False,
                        fw_status_code=-1,
                        message="north_m, east_m, and alt_m are required for setpoint_ned.",
                    )
                rc = self._bridge.set_setpoint_ned(
                    float(req.north_m),
                    float(req.east_m),
                    float(req.alt_m),
                    float(req.yaw_deg),
                )
            elif cmd == "set_home":
                rc = self._bridge.set_home_current()
                if rc == 0:
                    self._record_home_from_current()
            elif cmd == "rtl":
                rc = self._bridge.command_rtl()
            elif cmd == "land":
                rc = self._bridge.command_land()
            elif cmd == "emergency_stop":
                self._bridge.command_emergency_stop()
                rc = 0
            elif cmd == "clear_emergency_stop":
                rc = self._bridge.clear_emergency_stop()
            else:
                return SimulationCommandResponse(
                    command=str(cmd),
                    accepted=False,
                    fw_status_code=-1,
                    message=f"Unsupported command '{cmd}'.",
                )

            accepted = rc == 0
            fw = self._bridge.get_status()
            self._last_fw = fw
            self._check_fw_transitions(fw)
            self._sequence += 1

            msg = (
                f"Command '{cmd}' accepted ({_status_name(rc)})"
                if accepted
                else f"Command '{cmd}' rejected by firmware ({_status_name(rc)})"
            )
            if not accepted:
                self._push_alert(
                    "WARN",
                    "COMMAND",
                    msg,
                    {"command": cmd, "fw_status_code": rc},
                )
            return SimulationCommandResponse(
                command=cmd,
                accepted=accepted,
                fw_status_code=int(rc),
                message=msg,
            )

    def inject_faults(
        self,
        faults: SimulationFaultRequest | dict[str, Any],
    ) -> SimulationStatusResponse:
        """Apply or clear simulated environmental, sensor, battery, motor, or watchdog faults."""
        req = (
            faults
            if isinstance(faults, SimulationFaultRequest)
            else SimulationFaultRequest.model_validate(faults)
        )

        with self._lock:
            if self._status not in ("RUNNING", "PAUSED") or self._act is None:
                raise SilRuntimeStateError(
                    f"Cannot inject faults while simulation status is {self._status}"
                )

            if (req.motor_index is None) != (req.motor_eff_scale is None):
                raise ValueError("motor_index and motor_eff_scale must be provided together")

            applied: list[str] = []

            if req.wind_ned_mps is not None:
                if not all(math.isfinite(float(w)) for w in req.wind_ned_mps):
                    raise ValueError("wind_ned_mps must contain finite floats")
                wn, we, wd = (
                    float(req.wind_ned_mps[0]),
                    float(req.wind_ned_mps[1]),
                    float(req.wind_ned_mps[2]),
                )
                self._wind_override = (wn, we, wd)
                cur_prof = self._wind.profile
                self._wind.set_profile(
                    WindProfile(
                        steady_ned_mps=(wn, we, wd),
                        gusts=cur_prof.gusts,
                        ground_shear_alt_m=cur_prof.ground_shear_alt_m,
                    )
                )
                applied.append(f"wind_ned=({wn:.2f}, {we:.2f}, {wd:.2f})")

            if req.imu_valid is not None:
                self._faults.imu_valid = bool(req.imu_valid)
                applied.append(f"imu_valid={self._faults.imu_valid}")

            if req.mag_valid is not None:
                self._faults.mag_valid = bool(req.mag_valid)
                applied.append(f"mag_valid={self._faults.mag_valid}")

            if req.baro_valid is not None:
                self._faults.baro_valid = bool(req.baro_valid)
                applied.append(f"baro_valid={self._faults.baro_valid}")

            if req.baro_bias_m is not None:
                self._faults.baro_bias_m = float(req.baro_bias_m)
                applied.append(f"baro_bias_m={self._faults.baro_bias_m:+.2f}")

            if req.gnss_valid is not None:
                self._faults.gnss_valid = bool(req.gnss_valid)
                applied.append(f"gnss_valid={self._faults.gnss_valid}")

            if req.gnss_jump_ned_m is not None:
                if not all(math.isfinite(float(x)) for x in req.gnss_jump_ned_m):
                    raise ValueError("gnss_jump_ned_m must contain finite floats")
                self._faults.gnss_jump_ned_m = (
                    float(req.gnss_jump_ned_m[0]),
                    float(req.gnss_jump_ned_m[1]),
                )
                applied.append(f"gnss_jump_ned_m={self._faults.gnss_jump_ned_m}")

            if req.rc_link_ok is not None:
                self._faults.rc_link_ok = bool(req.rc_link_ok)
                applied.append(f"rc_link_ok={self._faults.rc_link_ok}")

            if req.batt_valid is not None:
                self._faults.batt_valid = bool(req.batt_valid)
                applied.append(f"batt_valid={self._faults.batt_valid}")

            if req.batt_soc is not None:
                self._act.set_battery_soc(float(req.batt_soc))
                applied.append(f"batt_soc={req.batt_soc:.2f}")

            if req.clear_batt_override:
                self._faults.batt_override_v = None
                applied.append("batt_override_v=cleared")
            elif req.batt_override_v is not None:
                self._faults.batt_override_v = float(req.batt_override_v)
                applied.append(f"batt_override_v={self._faults.batt_override_v:.2f}")

            if req.motor_index is not None and req.motor_eff_scale is not None:
                self._act.set_motor_efficiency(int(req.motor_index), float(req.motor_eff_scale))
                applied.append(f"motor[{req.motor_index}]_eff={req.motor_eff_scale:.2f}")

            if req.watchdog_tripped is not None:
                self._watchdog_tripped = bool(req.watchdog_tripped)
                if self._bridge is not None:
                    self._bridge.force_watchdog_trip(self._watchdog_tripped)
                applied.append(f"watchdog_tripped={self._watchdog_tripped}")

            if applied:
                is_critical = req.watchdog_tripped is True or req.imu_valid is False
                is_warn = any(
                    [
                        req.mag_valid is False,
                        req.baro_valid is False,
                        req.gnss_valid is False,
                        req.rc_link_ok is False,
                        req.batt_valid is False,
                        (req.baro_bias_m is not None and abs(req.baro_bias_m) > 1e-6),
                        (req.gnss_jump_ned_m is not None and any(abs(v) > 1e-6 for v in req.gnss_jump_ned_m)),
                        (req.motor_eff_scale is not None and req.motor_eff_scale < 1.0),
                        (req.batt_soc is not None and req.batt_soc <= 0.30),
                        (req.batt_override_v is not None and req.batt_override_v <= 14.2),
                    ]
                )
                sev: Literal["INFO", "WARN", "CRITICAL"] = (
                    "CRITICAL" if is_critical else ("WARN" if is_warn else "INFO")
                )
                self._push_alert(
                    sev,
                    "SIMULATION",
                    f"Fault settings updated: {', '.join(applied)}",
                    {"faults": self._fault_snapshot()},
                )
                self._sequence += 1

            return self.get_status()

    def _build_sensor_channel(
        self,
        channel: str,
        valid: bool,
        now_us: int,
        extra_detail: Optional[str] = None,
    ) -> SensorChannelHealth:
        last_us = self._last_sample_us.get(channel)
        if not valid:
            return SensorChannelHealth(
                state="FAULT",
                valid=False,
                last_sample_us=last_us,
                detail=f"Simulated {channel} fault injected",
            )
        if last_us is None:
            return SensorChannelHealth(
                state="STALE",
                valid=True,
                last_sample_us=None,
                detail="Awaiting first simulated sample",
            )
        age_us = (now_us - last_us) & 0xFFFFFFFF
        if age_us > _SENSOR_TIMEOUT_US[channel]:
            return SensorChannelHealth(
                state="STALE",
                valid=True,
                last_sample_us=last_us,
                detail=f"Sample age {age_us / 1000.0:.1f} ms exceeded timeout",
            )
        detail = f"SIMULATED_PLANT ({extra_detail})" if extra_detail else "SIMULATED_PLANT"
        return SensorChannelHealth(
            state="HEALTHY",
            valid=True,
            last_sample_us=last_us,
            detail=detail,
        )

    def _build_unavailable_telemetry(self, now_ms: int) -> TelemetryPayload:
        detail = (
            "Autopilot SIL DLL not loaded"
            if not self._dll_loaded
            else f"Simulation {self._status.lower()}"
        )
        unavail = SensorChannelHealth(
            state="UNAVAILABLE",
            valid=None,
            last_sample_us=None,
            detail=detail,
        )
        return TelemetryPayload(
            schema_version=self._schema_version,
            timestamp_ms=now_ms,
            sim_time_us=None,
            sequence=self._sequence,
            connection_state="DISCONNECTED",
            stale_threshold_ms=self._stale_threshold_ms,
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
                imu=unavail,
                barometer=unavail.model_copy(),
                gnss=unavail.model_copy(),
                magnetometer=unavail.model_copy(),
                rc=unavail.model_copy(),
            ),
            failsafe=FailsafeTelemetry(
                flags_bitmask=0,
                latched_bitmask=0,
                active_labels=[],
                latched_labels=[],
                emergency_stop=False,
                capabilities=self.get_capabilities(),
            ),
            mission=MissionTelemetry(
                active_mission_id=None,
                state="EMPTY",
                current_waypoint=None,
                waypoint_count=None,
                firmware_accepted=False,
                note="Autonomous vp_mission execution unsupported in vegapilot_autopilot_sil.dll.",
            ),
            simulation=SimulationSummary(
                status=self._status,
                scenario_name=self._preset,
                elapsed_sim_s=round(self._elapsed_sim_s, 6),
                speed_multiplier=self._speed_multiplier,
                dll_loaded=self._dll_loaded,
                wind_ned_mps=self._current_wind_list(),
            ),
        )

    def get_telemetry(self) -> TelemetryPayload:
        """Build a schema-compliant TelemetryPayload from C99 status and plant sensors."""
        with self._lock:
            now_ms = int(self._time_ms_fn())
            if (
                not self._dll_loaded
                or self._status in ("STOPPED", "ERROR")
                or self._last_fw is None
                or self._act is None
            ):
                return self._build_unavailable_telemetry(now_ms)

            fw = self._last_fw
            syn = self._last_sensors
            sim_us = int(fw.now_us)

            is_stale = (
                self._status == "RUNNING"
                and (now_ms - self._last_step_wall_ms) > self._stale_threshold_ms
            )
            conn_state: Literal["CONNECTED", "STALE", "DISCONNECTED"] = (
                "STALE" if is_stale else "CONNECTED"
            )

            est_n = _finite_or_none(float(fw.est_pos_ned_m[0]))
            est_e = _finite_or_none(float(fw.est_pos_ned_m[1]))
            est_d = _finite_or_none(float(fw.est_pos_ned_m[2]))
            est_alt = _finite_or_none(float(fw.est_alt_m))
            lat_deg, lon_deg = self._ned_to_geodetic(est_n, est_e)

            vn = _finite_or_none(float(fw.est_vel_ned_mps[0]))
            ve = _finite_or_none(float(fw.est_vel_ned_mps[1]))
            vd = _finite_or_none(float(fw.est_vel_ned_mps[2]))
            gs = math.hypot(vn, ve) if (vn is not None and ve is not None) else None
            vvel = _finite_or_none(float(fw.est_vvel_mps))

            roll_deg = _finite_or_none(float(fw.att_roll_deg))
            pitch_deg = _finite_or_none(float(fw.att_pitch_deg))
            yaw_deg = _finite_or_none(float(fw.att_yaw_deg))

            if syn is not None:
                batt_v = _finite_or_none(float(syn.voltage_v))
                batt_a = _finite_or_none(float(syn.current_a))
                batt_pct = _finite_or_none(float(syn.remaining_pct))
                fix_type = int(syn.gnss_fix_type)
                satellites = int(syn.gnss_satellites)
                hdop = _finite_or_none(float(syn.gnss_hdop))
            else:
                act_st = self._act.state
                batt_v = _finite_or_none(
                    float(self._faults.batt_override_v)
                    if self._faults.batt_override_v is not None
                    else float(act_st.voltage_v)
                )
                batt_a = _finite_or_none(float(act_st.current_a))
                batt_pct = _finite_or_none(float(act_st.soc * 100.0))
                fix_type = int(self._faults.gnss_fix_type)
                satellites = int(self._faults.gnss_satellites)
                hdop = _finite_or_none(float(self._faults.gnss_hdop))

            baro_extra = (
                f"bias {self._faults.baro_bias_m:+.2f} m"
                if abs(self._faults.baro_bias_m) > 1e-6
                else None
            )
            jump_n, jump_e = self._faults.gnss_jump_ned_m
            gnss_extra = (
                f"jump ({jump_n:+.1f}, {jump_e:+.1f}) m"
                if (abs(jump_n) > 1e-6 or abs(jump_e) > 1e-6)
                else None
            )

            flags_mask = int(fw.failsafe_flags)
            latched_mask = int(fw.latched_failsafes)

            return TelemetryPayload(
                schema_version=self._schema_version,
                timestamp_ms=now_ms,
                sim_time_us=sim_us,
                sequence=self._sequence,
                connection_state=conn_state,
                stale_threshold_ms=self._stale_threshold_ms,
                data_source="SIM_SIL",
                armed_state=ARM_STATES.get(int(fw.arm_state), f"UNKNOWN_{int(fw.arm_state)}"),
                motors_allowed=bool(fw.motors_allowed),
                flight_mode=FLIGHT_MODES.get(int(fw.active_mode), f"UNKNOWN_{int(fw.active_mode)}"),
                setpoint_owner=SETPOINT_OWNERS.get(
                    int(fw.setpoint_owner), f"UNKNOWN_{int(fw.setpoint_owner)}"
                ),
                rtl_state=RTL_STATES.get(int(fw.rtl_state), f"UNKNOWN_{int(fw.rtl_state)}"),
                land_state=LAND_STATES.get(int(fw.land_state), f"UNKNOWN_{int(fw.land_state)}"),
                landed_confirmed=bool(fw.landed_confirmed),
                home_position=self._home_position,
                position=PositionTelemetry(
                    lat_deg=lat_deg,
                    lon_deg=lon_deg,
                    relative_altitude_m=est_alt,
                    north_m=est_n,
                    east_m=est_e,
                    down_m=est_d,
                ),
                velocity=VelocityTelemetry(
                    ground_speed_mps=gs,
                    vertical_speed_mps=vvel,
                    north_mps=vn,
                    east_mps=ve,
                    down_mps=vd,
                ),
                attitude=AttitudeTelemetry(
                    roll_deg=roll_deg,
                    pitch_deg=pitch_deg,
                    yaw_deg=yaw_deg,
                    valid=bool(fw.att_valid),
                ),
                battery=BatteryTelemetry(
                    voltage_v=batt_v,
                    current_a=batt_a,
                    percentage=batt_pct,
                    source="SIMULATED_PLANT",
                ),
                gnss=GnssTelemetry(
                    fix_type=fix_type,
                    satellites=satellites,
                    hdop=hdop,
                    nav_state=NAV_STATES.get(int(fw.nav_state), f"UNKNOWN_{int(fw.nav_state)}"),
                    nav_healthy=bool(fw.nav_healthy),
                    source="SIMULATED_PLANT",
                ),
                actuators=ActuatorsTelemetry(
                    pwm_us=[int(fw.pwm_us[i]) for i in range(4)],
                    motor_norm=[float(fw.motor_norm[i]) for i in range(4)],
                    saturated=bool(fw.saturated),
                ),
                sensor_health=SensorHealthMatrix(
                    imu=self._build_sensor_channel("imu", self._faults.imu_valid, sim_us),
                    barometer=self._build_sensor_channel(
                        "barometer", self._faults.baro_valid, sim_us, baro_extra
                    ),
                    gnss=self._build_sensor_channel(
                        "gnss", self._faults.gnss_valid, sim_us, gnss_extra
                    ),
                    magnetometer=self._build_sensor_channel(
                        "magnetometer", self._faults.mag_valid, sim_us
                    ),
                    rc=self._build_sensor_channel("rc", self._faults.rc_link_ok, sim_us),
                ),
                failsafe=FailsafeTelemetry(
                    flags_bitmask=flags_mask,
                    latched_bitmask=latched_mask,
                    active_labels=decode_failsafe_flags(flags_mask),
                    latched_labels=decode_failsafe_flags(latched_mask),
                    emergency_stop=(
                        int(fw.arm_state) == ARM_EMERGENCY_STOP
                        or int(fw.active_mode) == FM_EMERGENCY_STOP
                    ),
                    capabilities=self.get_capabilities(),
                ),
                mission=MissionTelemetry(
                    active_mission_id=None,
                    state="EMPTY",
                    current_waypoint=None,
                    waypoint_count=None,
                    firmware_accepted=False,
                    note="Autonomous vp_mission execution unsupported in vegapilot_autopilot_sil.dll.",
                ),
                simulation=SimulationSummary(
                    status=self._status,
                    scenario_name=self._preset,
                    elapsed_sim_s=round(self._elapsed_sim_s, 6),
                    speed_multiplier=self._speed_multiplier,
                    dll_loaded=self._dll_loaded,
                    wind_ned_mps=self._current_wind_list(),
                ),
            )

    @staticmethod
    async def _invoke_callback(cb: Callable[..., Any], *args: Any) -> None:
        res = cb(*args)
        if inspect.isawaitable(res):
            await res

    async def _runner_loop(
        self,
        stop_event: asyncio.Event,
        tick_hz: float,
        on_telemetry: Optional[Callable[[TelemetryPayload], Any]],
        on_alerts: Optional[Callable[[list[dict[str, Any]]], Any]],
    ) -> None:
        tick_period_s = 1.0 / max(1.0, tick_hz)
        emit_period_s = 1.0 / max(1.0, float(SETTINGS.telemetry_emit_hz))
        last_wall = time.monotonic()
        last_emit_wall = 0.0
        accum_sim_s = 0.0

        try:
            while not stop_event.is_set():
                now_wall = time.monotonic()
                dt_wall = min(0.1, max(0.0, now_wall - last_wall))
                last_wall = now_wall

                if self.status == "RUNNING" and self.dll_loaded:
                    with self._lock:
                        speed = self._speed_multiplier
                    accum_sim_s += dt_wall * speed
                    steps = int(accum_sim_s / self._dt_s)
                    if steps > 0:
                        steps = min(steps, 250)
                        accum_sim_s -= float(steps) * self._dt_s
                        self.step_chunk(steps)
                else:
                    accum_sim_s = 0.0

                if on_alerts is not None:
                    alerts = self.drain_alerts()
                    if alerts:
                        await self._invoke_callback(on_alerts, alerts)

                if on_telemetry is not None and (now_wall - last_emit_wall) >= emit_period_s:
                    if self.status in ("RUNNING", "PAUSED"):
                        last_emit_wall = now_wall
                        await self._invoke_callback(on_telemetry, self.get_telemetry())

                try:
                    await asyncio.wait_for(stop_event.wait(), timeout=tick_period_s)
                except asyncio.TimeoutError:
                    pass
        except asyncio.CancelledError:
            raise
        except Exception as exc:
            with self._lock:
                self._status = "ERROR"
                self._last_error = str(exc)
                self._push_alert(
                    "ERROR",
                    "SIMULATION",
                    f"SIL runner loop error: {exc}",
                )

    async def start_loop(
        self,
        tick_hz: float = 25.0,
        on_telemetry: Optional[Callable[[TelemetryPayload], Any]] = None,
        on_alerts: Optional[Callable[[list[dict[str, Any]]], Any]] = None,
    ) -> None:
        """Start the background asyncio loop driving 250 Hz physics & C99 autopilot stepping."""
        if self._loop_task is not None and not self._loop_task.done():
            return
        self._loop_stop_event = asyncio.Event()
        self._loop_task = asyncio.create_task(
            self._runner_loop(self._loop_stop_event, tick_hz, on_telemetry, on_alerts)
        )

    async def stop_loop(self) -> None:
        """Cleanly cancel and await the background asyncio simulation loop."""
        task = self._loop_task
        stop_event = self._loop_stop_event
        self._loop_task = None
        self._loop_stop_event = None
        if stop_event is not None:
            stop_event.set()
        if task is not None:
            if not task.done():
                try:
                    await asyncio.wait_for(task, timeout=1.0)
                except asyncio.TimeoutError:
                    task.cancel()
                    try:
                        await task
                    except asyncio.CancelledError:
                        pass
                except asyncio.CancelledError:
                    pass
            else:
                try:
                    await task
                except asyncio.CancelledError:
                    pass
