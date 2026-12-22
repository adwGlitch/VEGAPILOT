"""Runtime configuration for VEGAPILOT GCS backend (localhost-only defaults)."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


def _repo_root() -> Path:
    return Path(__file__).resolve().parents[4]


@dataclass(frozen=True)
class Settings:
    """Immutable server & SIL settings."""

    app_name: str = "VEGAPILOT GCS Backend"
    app_version: str = "0.5.0-phase5"
    schema_version: str = "1.0.0"
    host: str = "127.0.0.1"
    port: int = 8000
    cors_origins: tuple[str, ...] = (
        "http://127.0.0.1:5173",
        "http://localhost:5173",
        "http://127.0.0.1:4173",
        "http://localhost:4173",
    )
    repo_root: Path = _repo_root()
    db_path: Path = _repo_root() / "gcs" / "backend" / "vegapilot_gcs.sqlite3"
    autopilot_dll_path: Path = _repo_root() / "build-sim" / "vegapilot_autopilot_sil.dll"
    m1_sil_dll_path: Path = _repo_root() / "build-sim" / "vegapilot_sil.dll"
    stale_threshold_ms: int = 1500
    telemetry_history_limit: int = 1200
    telemetry_emit_hz: float = 10.0
    sim_dt_us: int = 4000
    mission_max_waypoints: int = 5
    mission_min_alt_m: float = 1.0
    mission_max_alt_m: float = 120.0
    mission_min_accept_radius_m: float = 0.5
    mission_max_accept_radius_m: float = 20.0
    mission_max_speed_mps: float = 5.0
    mission_max_dwell_ms: int = 60000
    mission_min_spacing_m: float = 1.0
    mission_max_geofence_radius_m: float = 1000.0


SETTINGS = Settings()
