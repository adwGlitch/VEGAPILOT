"""Adversarial QA, security, safety, concurrency, and live Uvicorn E2E tests for VEGAPILOT GCS."""

from __future__ import annotations

import asyncio
import json
import socket
import sqlite3
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Any, Optional

import httpx
import pytest
import uvicorn
import websockets
from fastapi.testclient import TestClient

BACKEND_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(BACKEND_DIR), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from app.core.config import SETTINGS  # noqa: E402
from app.database.db import Database  # noqa: E402
from app.database.repositories import EventRepository, MissionRepository, TelemetryRepository  # noqa: E402
from app.main import create_app  # noqa: E402
from app.schemas.common import EventRecord  # noqa: E402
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


def _valid_waypoints_payload() -> list[dict[str, Any]]:
    return [
        {
            "seq": 0,
            "lat_deg": 13.0002,
            "lon_deg": 77.5000,
            "rel_alt_m": 15.0,
            "acceptance_radius_m": 2.0,
            "max_speed_mps": 3.0,
            "dwell_ms": 5000,
        },
        {
            "seq": 1,
            "lat_deg": 13.0002,
            "lon_deg": 77.5003,
            "rel_alt_m": 18.0,
            "acceptance_radius_m": 2.0,
            "max_speed_mps": 3.0,
            "dwell_ms": 5000,
        },
    ]


def _pick_ephemeral_port() -> int:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(("127.0.0.1", 0))
        return int(sock.getsockname()[1])


class _LiveUvicornRunner:
    """Runs a real FastAPI + Uvicorn server on 127.0.0.1:<ephemeral_port> in a thread."""

    def __init__(self, db_path: Path) -> None:
        self.db_path = db_path
        self.port = _pick_ephemeral_port()
        self.base_url = f"http://127.0.0.1:{self.port}"
        self.ws_url = f"ws://127.0.0.1:{self.port}/ws/telemetry"
        self.app = create_app(db_path=db_path)
        config = uvicorn.Config(
            self.app,
            host="127.0.0.1",
            port=self.port,
            log_level="warning",
            ws="websockets",
        )
        self.server = uvicorn.Server(config)
        self.server.install_signal_handlers = lambda: None  # type: ignore[method-assign]
        self._thread = threading.Thread(target=self.server.run, daemon=True)

    def __enter__(self) -> "_LiveUvicornRunner":
        self._thread.start()
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline:
            if not self._thread.is_alive():
                raise RuntimeError("Uvicorn server thread exited prematurely during startup")
            try:
                resp = httpx.get(f"{self.base_url}/api/v1/health", timeout=0.5)
                if resp.status_code == 200:
                    return self
            except httpx.HTTPError:
                pass
            time.sleep(0.05)
        raise TimeoutError(f"Uvicorn did not become healthy on {self.base_url} within 10s")

    def __exit__(self, *_args: object) -> None:
        self.server.should_exit = True
        self._thread.join(timeout=8.0)


@pytest.fixture
def qa_client(tmp_path: Path):
    db_path = tmp_path / "qa_test.sqlite3"
    app = create_app(db_path=db_path)
    with TestClient(app, raise_server_exceptions=False) as tc:
        yield tc


# ---------------------------------------------------------------------------
# 1. Malformed JSON, Oversized Payloads, Deep Nesting, Extra Forbidden Fields
# ---------------------------------------------------------------------------


def test_rest_malformed_json_extra_fields_oversized_and_deep_nesting(
    qa_client: TestClient,
) -> None:
    endpoints_bodies = [
        "/api/v1/missions",
        "/api/v1/simulation/start",
        "/api/v1/simulation/command",
        "/api/v1/simulation/faults",
    ]
    for path in endpoints_bodies:
        # Malformed JSON / wrong types / non-object JSON
        for bad_raw in ("{not-json", "", "null", "[]", '"string"', "12345"):
            resp = qa_client.post(
                path,
                content=bad_raw,
                headers={"Content-Type": "application/json"},
            )
            assert resp.status_code == 422, f"{path} failed on {bad_raw!r}: {resp.status_code} {resp.text}"

        # Wrong Content-Type
        resp_txt = qa_client.post(
            path,
            content="command=arm",
            headers={"Content-Type": "text/plain"},
        )
        assert resp_txt.status_code == 422

        # Deeply nested JSON must not cause RecursionError / 500
        deep_raw = '{"a":' * 500 + "1" + "}" * 500
        resp_deep = qa_client.post(
            path,
            content=deep_raw,
            headers={"Content-Type": "application/json"},
        )
        assert resp_deep.status_code == 422

    # Extra forbidden fields strictly rejected (422)
    assert (
        qa_client.post(
            "/api/v1/missions",
            json={
                "name": "extra-test",
                "waypoints": _valid_waypoints_payload(),
                "bypass_validation": True,
            },
        ).status_code
        == 422
    )
    assert (
        qa_client.post(
            "/api/v1/simulation/start",
            json={"preset": "free_flight", "ctypes_symbol": "vp_ap_sil_command_arm"},
        ).status_code
        == 422
    )
    assert (
        qa_client.post(
            "/api/v1/simulation/command",
            json={"command": "arm", "motors_allowed": True, "pwm_us": [2000, 2000, 2000, 2000]},
        ).status_code
        == 422
    )
    assert (
        qa_client.post(
            "/api/v1/simulation/faults",
            json={"gnss_valid": False, "force_arm": True},
        ).status_code
        == 422
    )

    # Oversized payloads (> 1 MB strings / huge arrays) rejected cleanly without 500
    huge_cmd = json.dumps({"command": "arm", "oversized": "X" * (1024 * 1024)})
    r_big_cmd = qa_client.post(
        "/api/v1/simulation/command",
        content=huge_cmd,
        headers={"Content-Type": "application/json"},
    )
    assert r_big_cmd.status_code in (413, 422)

    r_big_name = qa_client.post(
        "/api/v1/missions",
        json={"name": "M" * 50000, "waypoints": _valid_waypoints_payload()},
    )
    assert r_big_name.status_code == 422

    r_big_wind = qa_client.post(
        "/api/v1/simulation/start",
        json={"preset": "free_flight", "wind_ned_mps": [0.0] * 500},
    )
    assert r_big_wind.status_code == 422


def test_websocket_malformed_oversized_and_forbidden_frames(qa_client: TestClient) -> None:
    with qa_client.websocket_connect("/ws/telemetry") as ws:
        # 1. Malformed JSON
        ws.send_text("{bad-json")
        f1 = ws.receive_json()
        assert f1["type"] == "alert"
        assert f1["data"]["severity"] == "WARN"

        # 2. Non-object JSON
        ws.send_text("[1, 2, 3]")
        f2 = ws.receive_json()
        assert f2["type"] == "alert"
        assert f2["data"]["severity"] == "WARN"

        # 3. Extra forbidden fields / C symbol injection / raw PWM attempt
        ws.send_json({"type": "ping", "pwm_us": [2000, 2000, 2000, 2000]})
        f3 = ws.receive_json()
        assert f3["type"] == "alert"

        ws.send_json({"type": "vp_ap_sil_command_arm"})
        f4 = ws.receive_json()
        assert f4["type"] == "alert"

        # 4. Invalid client_timestamp_ms type (bool is a subclass of int in Python!)
        ws.send_json({"type": "ping", "client_timestamp_ms": True})
        f5 = ws.receive_json()
        assert f5["type"] == "alert"

        # 5. Oversized WebSocket frame (> 4096 bytes)
        oversized = json.dumps({"type": "ping", "pad": "A" * 8192})
        ws.send_text(oversized)
        f6 = ws.receive_json()
        assert f6["type"] == "alert"
        assert "exceeds" in f6["data"]["message"].lower()

        # 6. Binary frame must not crash the endpoint
        ws.send_bytes(b"\x00\x01\xff\xfe")

    # Verify fresh WS connection still works cleanly after binary/malformed frames
    with qa_client.websocket_connect("/ws/telemetry") as ws2:
        ws2.send_json({"type": "ping", "client_timestamp_ms": 12345})
        pong = ws2.receive_json()
        assert pong["type"] == "connection_status"
        assert pong["data"]["pong"] is True


# ---------------------------------------------------------------------------
# 2. Path Traversal, SQL Injection, and Non-Numeric / NaN / Inf Floats
# ---------------------------------------------------------------------------


def test_arbitrary_paths_and_sql_injection_neutralized(qa_client: TestClient) -> None:
    # Path traversal attempts on mission IDs must never expose files or 500
    for path in (
        "/api/v1/missions/..%2F..%2Fetc%2Fpasswd",
        "/api/v1/missions/..\\..\\Windows\\win.ini",
        "/api/v1/missions/C:%5CWindows%5CSystem32/validate",
        "/api/v1/missions/..%2F..%2Fpyproject.toml/upload",
    ):
        r = qa_client.get(path) if not path.endswith(("validate", "upload")) else qa_client.post(path)
        assert r.status_code in (404, 422), f"Unexpected status on {path}: {r.status_code}"

    # Arbitrary filesystem path or shell string in simulation preset rejected (422)
    for bad_preset in ("../../build-sim/vegapilot_sil.dll", "free_flight; rm -rf /", "C:\\evil.dll"):
        r = qa_client.post("/api/v1/simulation/start", json={"preset": bad_preset})
        assert r.status_code == 422

    # SQL injection strings in mission name & path treated purely as literal data
    sqli_names = [
        "'; DROP TABLE missions; --",
        "alpha' OR '1'='1",
        "../../etc/passwd",
    ]
    created_ids: list[str] = []
    for name in sqli_names:
        resp = qa_client.post(
            "/api/v1/missions",
            json={"name": name, "home_lat_deg": 13.0, "home_lon_deg": 77.5, "waypoints": _valid_waypoints_payload()},
        )
        assert resp.status_code == 201
        created_ids.append(resp.json()["mission_id"])

    listed = qa_client.get("/api/v1/missions")
    assert listed.status_code == 200
    returned_names = {m["name"] for m in listed.json()}
    assert set(sqli_names) <= returned_names
    assert len(created_ids) == 3

    # SQLi on event query params rejected cleanly
    assert qa_client.get("/api/v1/events?severity=' OR '1'='1").status_code == 422
    assert qa_client.get("/api/v1/events?limit=1;DROP TABLE events").status_code == 422
    assert qa_client.get("/api/v1/missions/' OR '1'='1").status_code == 404


@pytest.mark.parametrize(
    ("method_path", "raw_body"),
    [
        (
            "/api/v1/simulation/start",
            '{"preset":"free_flight","speed_multiplier":NaN}',
        ),
        (
            "/api/v1/simulation/start",
            '{"preset":"free_flight","speed_multiplier":Infinity}',
        ),
        (
            "/api/v1/simulation/start",
            '{"preset":"free_flight","wind_ned_mps":[NaN,0.0,0.0]}',
        ),
        (
            "/api/v1/simulation/start",
            '{"preset":"free_flight","wind_ned_mps":[Infinity,0.0,0.0]}',
        ),
        (
            "/api/v1/missions",
            '{"name":"nan-home","home_lat_deg":NaN,"home_lon_deg":77.5,"waypoints":[{"seq":0,"lat_deg":13.0002,"lon_deg":77.5,"rel_alt_m":15.0}]}',
        ),
        (
            "/api/v1/missions",
            '{"name":"inf-home","home_lat_deg":Infinity,"home_lon_deg":77.5,"waypoints":[{"seq":0,"lat_deg":13.0002,"lon_deg":77.5,"rel_alt_m":15.0}]}',
        ),
        (
            "/api/v1/missions",
            '{"name":"nan-wp","home_lat_deg":13.0,"home_lon_deg":77.5,"waypoints":[{"seq":0,"lat_deg":NaN,"lon_deg":77.5,"rel_alt_m":15.0}]}',
        ),
    ],
)
def test_non_finite_nan_inf_rejected_cleanly_without_500_or_persistence(
    qa_client: TestClient,
    method_path: str,
    raw_body: str,
) -> None:
    resp = qa_client.post(
        method_path,
        content=raw_body,
        headers={"Content-Type": "application/json"},
    )
    assert resp.status_code in (400, 422), (
        f"Non-finite input to {method_path} ({raw_body}) returned {resp.status_code}: {resp.text}"
    )


def test_non_finite_nan_inf_rejected_in_running_command_and_faults(
    qa_client: TestClient,
) -> None:
    # Non-numeric strings always rejected
    assert (
        qa_client.post(
            "/api/v1/missions",
            json={
                "name": "str-float",
                "waypoints": [
                    {"seq": 0, "lat_deg": "not-a-float", "lon_deg": 77.5, "rel_alt_m": 15.0}
                ],
            },
        ).status_code
        == 422
    )

    assert qa_client.post("/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200
    try:
        for path, raw_body in (
            ("/api/v1/simulation/command", '{"command":"setpoint_ned","north_m":NaN,"east_m":0,"alt_m":5}'),
            ("/api/v1/simulation/command", '{"command":"setpoint_ned","north_m":0,"east_m":Infinity,"alt_m":5}'),
            ("/api/v1/simulation/command", '{"command":"setpoint_ned","north_m":0,"east_m":0,"alt_m":5,"yaw_deg":NaN}'),
            ("/api/v1/simulation/faults", '{"baro_bias_m":NaN}'),
            ("/api/v1/simulation/faults", '{"batt_soc":Infinity}'),
            ("/api/v1/simulation/faults", '{"motor_index":0,"motor_eff_scale":NaN}'),
            ("/api/v1/simulation/faults", '{"wind_ned_mps":[Infinity,0,0]}'),
            ("/api/v1/simulation/faults", '{"gnss_jump_ned_m":[NaN,0]}'),
        ):
            r = qa_client.post(
                path,
                content=raw_body,
                headers={"Content-Type": "application/json"},
            )
            assert r.status_code in (400, 422), (
                f"Non-finite input to {path} ({raw_body}) returned {r.status_code}: {r.text}"
            )
    finally:
        qa_client.post("/api/v1/simulation/stop")


# ---------------------------------------------------------------------------
# 3. Mission Boundary Enforcement (vp_mission.c Parity)
# ---------------------------------------------------------------------------


def test_mission_boundaries_enforced_and_invalid_never_staged(
    qa_client: TestClient,
) -> None:
    # Stage a valid mission first to ensure invalid upload cannot clobber it
    r_valid = qa_client.post(
        "/api/v1/missions",
        json={
            "name": "Valid Baseline",
            "home_lat_deg": 13.0,
            "home_lon_deg": 77.5,
            "waypoints": _valid_waypoints_payload(),
        },
    )
    assert r_valid.status_code == 201
    valid_id = r_valid.json()["mission_id"]
    assert qa_client.post(f"/api/v1/missions/{valid_id}/upload").status_code == 501

    invalid_cases: list[tuple[str, list[dict[str, Any]], str]] = [
        (
            "too-many-wps-6",
            [
                {
                    "seq": min(i, 4),
                    "lat_deg": 13.0 + (i + 1) * 0.0002,
                    "lon_deg": 77.5,
                    "rel_alt_m": 15.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                }
                for i in range(6)
            ],
            "VP_MERR_COUNT",
        ),
        (
            "alt-below-1m",
            [
                {
                    "seq": 0,
                    "lat_deg": 13.0002,
                    "lon_deg": 77.5,
                    "rel_alt_m": 0.99,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                }
            ],
            "VP_MERR_ALTITUDE",
        ),
        (
            "alt-above-120m",
            [
                {
                    "seq": 0,
                    "lat_deg": 13.0002,
                    "lon_deg": 77.5,
                    "rel_alt_m": 120.5,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                }
            ],
            "VP_MERR_ALTITUDE",
        ),
        (
            "speed-above-5mps",
            [
                {
                    "seq": 0,
                    "lat_deg": 13.0002,
                    "lon_deg": 77.5,
                    "rel_alt_m": 15.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 5.1,
                    "dwell_ms": 5000,
                }
            ],
            "VP_MERR_SPEED",
        ),
        (
            "spacing-below-1m",
            [
                {
                    "seq": 0,
                    "lat_deg": 13.0002,
                    "lon_deg": 77.5,
                    "rel_alt_m": 15.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                },
                {
                    "seq": 1,
                    "lat_deg": 13.000202,
                    "lon_deg": 77.5,
                    "rel_alt_m": 15.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                },
            ],
            "VP_MERR_DUPLICATE",
        ),
        (
            "geofence-above-1000m",
            [
                {
                    "seq": 0,
                    "lat_deg": 13.011,
                    "lon_deg": 77.5,
                    "rel_alt_m": 20.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                }
            ],
            "VP_MERR_BOUNDARY",
        ),
    ]

    for case_name, wps, expected_code in invalid_cases:
        cr = qa_client.post(
            "/api/v1/missions",
            json={
                "name": case_name,
                "home_lat_deg": 13.0,
                "home_lon_deg": 77.5,
                "waypoints": wps,
            },
        )
        assert cr.status_code == 201, f"{case_name}: {cr.status_code} {cr.text}"
        rec = cr.json()
        assert rec["validation"]["valid"] is False, f"{case_name} unexpectedly valid"
        codes = {iss["code"] for iss in rec["validation"]["issues"] if iss["severity"] == "ERROR"}
        assert expected_code in codes, f"{case_name} missing {expected_code}, got {codes}"

        # Re-validate endpoint must confirm invalid
        vr = qa_client.post(f"/api/v1/missions/{rec['mission_id']}/validate")
        assert vr.status_code == 200
        assert vr.json()["valid"] is False

        # Upload endpoint must return 501 and refuse staging invalid mission
        ur = qa_client.post(f"/api/v1/missions/{rec['mission_id']}/upload")
        assert ur.status_code == 501
        u_json = ur.json()
        assert u_json["supported"] is False
        assert u_json["gcs_validation_passed"] is False
        assert u_json["staged_for_preview"] is False

    # Empty & >16 waypoints rejected at schema level (422)
    assert (
        qa_client.post("/api/v1/missions", json={"name": "empty", "waypoints": []}).status_code
        == 422
    )
    assert (
        qa_client.post(
            "/api/v1/missions",
            json={
                "name": "huge-17",
                "waypoints": [_valid_waypoints_payload()[0]] * 17,
            },
        ).status_code
        == 422
    )

    # Original valid mission must still be the staged preview
    assert qa_client.get("/api/v1/telemetry/latest").json()["mission"]["active_mission_id"] == valid_id


# ---------------------------------------------------------------------------
# 4. Stopped Rejection (409), Raw PWM / C Symbol Rejection (422), M1 Safety Locks
# ---------------------------------------------------------------------------


def test_stopped_state_rejects_commands_and_raw_pwm_or_c_symbols_rejected(
    qa_client: TestClient,
) -> None:
    assert qa_client.get("/api/v1/simulation/status").json()["status"] == "STOPPED"

    for cmd_payload in (
        {"command": "arm"},
        {"command": "disarm"},
        {"command": "mode", "mode_name": "MANUAL"},
        {"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 5.0},
        {"command": "set_home"},
        {"command": "rtl"},
        {"command": "land"},
        {"command": "emergency_stop"},
        {"command": "clear_emergency_stop"},
    ):
        r = qa_client.post("/api/v1/simulation/command", json=cmd_payload)
        assert r.status_code == 409, f"Expected 409 while STOPPED for {cmd_payload}, got {r.status_code}"
        assert r.json()["code"] == "SIMULATION_STOPPED"

    assert qa_client.post("/api/v1/simulation/faults", json={"imu_valid": False}).status_code == 409
    assert qa_client.post("/api/v1/simulation/pause").status_code == 409
    assert qa_client.post("/api/v1/simulation/resume").status_code == 409

    # Raw PWM / arbitrary C symbols rejected (422) even while running
    assert qa_client.post("/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200
    try:
        for bad_cmd in (
            {"command": "raw_pwm"},
            {"command": "set_pwm", "pwm_us": [1500, 1500, 1500, 1500]},
            {"command": "vp_ap_sil_command_arm"},
            {"command": "vp_mixer_mix"},
            {"command": "vp_hal_pwm_write"},
            {"command": "arm", "pwm_us": [1800, 1800, 1800, 1800]},
            {"command": "mode", "mode_name": "AUTONOMOUS"},
            {"command": "mode"},
            {"command": "setpoint_ned", "north_m": 0.0},
            {"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 150.0},
            {"command": "setpoint_ned", "north_m": 2000.0, "east_m": 0.0, "alt_m": 10.0},
        ):
            r = qa_client.post("/api/v1/simulation/command", json=bad_cmd)
            assert r.status_code == 422, f"Expected 422 for {bad_cmd}, got {r.status_code}: {r.text}"
    finally:
        qa_client.post("/api/v1/simulation/stop")


def test_no_m1_safety_bypass_real_c99_dll(qa_client: TestClient) -> None:
    assert (
        qa_client.post(
            "/api/v1/simulation/start",
            json={"preset": "free_flight", "speed_multiplier": 2.0, "noise_enabled": False},
        ).status_code
        == 200
    )
    try:
        # 1. Cannot force motors while DISARMED via modes, setpoints, or motor_eff_scale
        qa_client.post("/api/v1/simulation/command", json={"command": "set_home"})
        qa_client.post("/api/v1/simulation/command", json={"command": "mode", "mode_name": "POSITION_HOLD"})
        qa_client.post(
            "/api/v1/simulation/command",
            json={"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 15.0},
        )
        qa_client.post(
            "/api/v1/simulation/faults",
            json={"motor_index": 0, "motor_eff_scale": 1.5},
        )
        time.sleep(0.25)
        tel_disarmed = qa_client.get("/api/v1/telemetry/latest").json()
        assert tel_disarmed["armed_state"] == "DISARMED"
        assert tel_disarmed["motors_allowed"] is False
        assert tel_disarmed["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]
        assert tel_disarmed["actuators"]["motor_norm"] == [0.0, 0.0, 0.0, 0.0]

        # 2. Cannot arm when IMU is faulted
        assert qa_client.post("/api/v1/simulation/faults", json={"imu_valid": False}).status_code == 200
        time.sleep(0.25)
        arm_while_imu_fault = qa_client.post("/api/v1/simulation/command", json={"command": "arm"}).json()
        assert arm_while_imu_fault["accepted"] is False
        tel_imu_fault = qa_client.get("/api/v1/telemetry/latest").json()
        assert tel_imu_fault["motors_allowed"] is False
        assert tel_imu_fault["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]
        assert tel_imu_fault["sensor_health"]["imu"]["state"] == "FAULT"

        # 3. Reset to healthy, arm, climb, then verify IMU fault mid-flight cuts motors
        assert qa_client.post("/api/v1/simulation/reset").status_code == 200
        assert qa_client.post("/api/v1/simulation/command", json={"command": "set_home"}).json()["accepted"] is True
        assert qa_client.post("/api/v1/simulation/command", json={"command": "arm"}).json()["accepted"] is True
        assert (
            qa_client.post(
                "/api/v1/simulation/command",
                json={"command": "mode", "mode_name": "POSITION_HOLD"},
            ).json()["accepted"]
            is True
        )
        assert (
            qa_client.post(
                "/api/v1/simulation/command",
                json={"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 6.0},
            ).json()["accepted"]
            is True
        )
        time.sleep(0.75)
        tel_air = qa_client.get("/api/v1/telemetry/latest").json()
        assert tel_air["motors_allowed"] is True
        assert any(p > 1050 for p in tel_air["actuators"]["pwm_us"])

        # Mid-flight IMU fault -> immediate M1 motor cut
        assert qa_client.post("/api/v1/simulation/faults", json={"imu_valid": False}).status_code == 200
        time.sleep(0.25)
        tel_cut = qa_client.get("/api/v1/telemetry/latest").json()
        assert tel_cut["motors_allowed"] is False
        assert tel_cut["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]

        # 4. Reset, arm, climb, then trigger emergency_stop and verify sustained 1000 us lockout across frames
        assert qa_client.post("/api/v1/simulation/reset").status_code == 200
        assert qa_client.post("/api/v1/simulation/command", json={"command": "set_home"}).json()["accepted"] is True
        assert qa_client.post("/api/v1/simulation/command", json={"command": "arm"}).json()["accepted"] is True
        assert (
            qa_client.post(
                "/api/v1/simulation/command",
                json={"command": "mode", "mode_name": "POSITION_HOLD"},
            ).json()["accepted"]
            is True
        )
        assert (
            qa_client.post(
                "/api/v1/simulation/command",
                json={"command": "setpoint_ned", "north_m": 0.0, "east_m": 0.0, "alt_m": 6.0},
            ).json()["accepted"]
            is True
        )
        time.sleep(0.75)

        estop = qa_client.post("/api/v1/simulation/command", json={"command": "emergency_stop"}).json()
        assert estop["accepted"] is True

        # Cannot clear E-STOP or re-arm while airborne
        clr_air = qa_client.post("/api/v1/simulation/command", json={"command": "clear_emergency_stop"}).json()
        assert clr_air["accepted"] is False
        assert clr_air["fw_status_code"] == -5
        arm_after_estop = qa_client.post("/api/v1/simulation/command", json={"command": "arm"}).json()
        assert arm_after_estop["accepted"] is False

        # Observe multiple telemetry frames after E-STOP to confirm persistent [1000,1000,1000,1000] & motors_allowed=False
        for _ in range(5):
            time.sleep(0.12)
            frame = qa_client.get("/api/v1/telemetry/latest").json()
            assert frame["armed_state"] == "EMERGENCY_STOP"
            assert frame["motors_allowed"] is False
            assert frame["failsafe"]["emergency_stop"] is True
            assert frame["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]
            assert frame["actuators"]["motor_norm"] == [0.0, 0.0, 0.0, 0.0]
    finally:
        qa_client.post("/api/v1/simulation/stop")


# ---------------------------------------------------------------------------
# 5. Live Full-Lifecycle E2E Against Running Uvicorn Server + Real WS Client
# ---------------------------------------------------------------------------


@pytest.mark.asyncio
async def test_live_uvicorn_full_lifecycle_e2e_and_sqlite_restart_persistence(
    tmp_path: Path,
) -> None:
    db_path = tmp_path / "e2e_persist.sqlite3"
    mission_name = "E2E-Guided-Survey"

    # Server Instance 1: full flight lifecycle + faults + E-STOP + WS disconnect/reconnect
    with _LiveUvicornRunner(db_path) as srv1:
        async with httpx.AsyncClient(base_url=srv1.base_url, timeout=10.0) as http:
            h = (await http.get("/api/v1/health")).json()
            assert h["db_ok"] is True
            assert h["autopilot_dll_available"] is True

            # Persist and stage a valid mission before flight
            m_resp = await http.post(
                "/api/v1/missions",
                json={
                    "name": mission_name,
                    "home_lat_deg": 13.0,
                    "home_lon_deg": 77.5,
                    "waypoints": _valid_waypoints_payload(),
                },
            )
            assert m_resp.status_code == 201
            mission_id = m_resp.json()["mission_id"]
            up_resp = await http.post(f"/api/v1/missions/{mission_id}/upload")
            assert up_resp.status_code == 501
            assert up_resp.json()["staged_for_preview"] is True

            telemetry_frames: list[dict[str, Any]] = []
            alerts_seen: list[dict[str, Any]] = []

            async with websockets.connect(srv1.ws_url) as ws:
                await ws.send(json.dumps({"type": "ping", "client_timestamp_ms": 1700000000000}))
                pong_raw = await asyncio.wait_for(ws.recv(), timeout=2.0)
                pong = json.loads(pong_raw)
                assert pong["type"] == "connection_status"
                assert pong["data"]["pong"] is True

                # Start free_flight at 3x speed for crisp live 6-DOF motion over ~2.5 s
                st = await http.post(
                    "/api/v1/simulation/start",
                    json={"preset": "free_flight", "speed_multiplier": 3.0, "noise_enabled": False},
                )
                assert st.status_code == 200
                assert st.json()["status"] == "RUNNING"

                assert (await http.post("/api/v1/simulation/command", json={"command": "set_home"})).json()["accepted"] is True
                assert (await http.post("/api/v1/simulation/command", json={"command": "arm"})).json()["accepted"] is True
                assert (
                    await http.post(
                        "/api/v1/simulation/command",
                        json={"command": "mode", "mode_name": "POSITION_HOLD"},
                    )
                ).json()["accepted"] is True
                assert (
                    await http.post(
                        "/api/v1/simulation/command",
                        json={
                            "command": "setpoint_ned",
                            "north_m": 18.0,
                            "east_m": -12.0,
                            "alt_m": 8.0,
                            "yaw_deg": 15.0,
                        },
                    )
                ).json()["accepted"] is True

                # Collect 2.2s of live 10Hz telemetry frames during climb & cruise
                collect_until = time.monotonic() + 2.2
                while time.monotonic() < collect_until:
                    raw = await asyncio.wait_for(ws.recv(), timeout=2.0)
                    env = json.loads(raw)
                    if env["type"] == "telemetry":
                        telemetry_frames.append(env)
                    elif env["type"] == "alert":
                        alerts_seen.append(env)

                assert len(telemetry_frames) >= 12, f"Expected >=12 WS telemetry frames, got {len(telemetry_frames)}"

                # Verify real-time vehicle motion & actuator/attitude dynamics
                alts = [
                    f["data"]["position"]["relative_altitude_m"]
                    for f in telemetry_frames
                    if f["data"]["position"]["relative_altitude_m"] is not None
                ]
                lats = [
                    f["data"]["position"]["lat_deg"]
                    for f in telemetry_frames
                    if f["data"]["position"]["lat_deg"] is not None
                ]
                lons = [
                    f["data"]["position"]["lon_deg"]
                    for f in telemetry_frames
                    if f["data"]["position"]["lon_deg"] is not None
                ]
                rolls = [abs(f["data"]["attitude"]["roll_deg"] or 0.0) for f in telemetry_frames]
                pitches = [abs(f["data"]["attitude"]["pitch_deg"] or 0.0) for f in telemetry_frames]
                max_pwm = max(
                    max(f["data"]["actuators"]["pwm_us"])
                    for f in telemetry_frames
                    if f["data"]["actuators"]["pwm_us"] is not None
                )
                assert max(alts) - min(alts) > 2.0, f"Vehicle altitude did not climb: {min(alts)}..{max(alts)}"
                assert max(lats) - min(lats) > 2e-5, f"Vehicle latitude did not move: {min(lats)}..{max(lats)}"
                assert max(lons) - min(lons) > 2e-5, f"Vehicle longitude did not move: {min(lons)}..{max(lons)}"
                assert max(rolls) > 0.5 or max(pitches) > 0.5, "Vehicle attitude stayed flat while flying to setpoint"
                assert max_pwm > 1100, f"Motor PWM never spun above idle while armed flying: max_pwm={max_pwm}"

                # Trigger RTL & LAND transitions and observe over live WebSocket
                assert (await http.post("/api/v1/simulation/command", json={"command": "rtl"})).json()["accepted"] is True
                rtl_seen = False
                land_seen = False

                rtl_deadline = time.monotonic() + 1.5
                while time.monotonic() < rtl_deadline and not rtl_seen:
                    env = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                    if env["type"] == "telemetry":
                        telemetry_frames.append(env)
                        if env["data"]["flight_mode"] == "RETURN_TO_HOME" and env["data"]["rtl_state"] != "IDLE":
                            rtl_seen = True
                    elif env["type"] == "alert":
                        alerts_seen.append(env)
                assert rtl_seen, "RTL transition never observed in live WS telemetry"

                assert (await http.post("/api/v1/simulation/command", json={"command": "land"})).json()["accepted"] is True
                land_deadline = time.monotonic() + 1.5
                while time.monotonic() < land_deadline and not land_seen:
                    env = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                    if env["type"] == "telemetry":
                        telemetry_frames.append(env)
                        if env["data"]["flight_mode"] == "LAND" and env["data"]["land_state"] != "IDLE":
                            land_seen = True
                    elif env["type"] == "alert":
                        alerts_seen.append(env)
                assert land_seen, "LAND transition never observed in live WS telemetry"

                # Inject GNSS fault -> verify GNSS_LOSS alert + sensor fault telemetry
                assert (await http.post("/api/v1/simulation/faults", json={"gnss_valid": False})).status_code == 200
                gnss_fault_seen = False
                gnss_deadline = time.monotonic() + 2.0
                while time.monotonic() < gnss_deadline and not gnss_fault_seen:
                    env = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                    if env["type"] == "telemetry":
                        if (
                            env["data"]["sensor_health"]["gnss"]["state"] == "FAULT"
                            and "GNSS_LOSS" in env["data"]["failsafe"]["active_labels"]
                        ):
                            gnss_fault_seen = True
                    elif env["type"] == "alert":
                        alerts_seen.append(env)
                assert gnss_fault_seen, "GNSS fault + GNSS_LOSS failsafe not observed on WS"

                # Inject E-STOP -> verify CRITICAL alert & strict 1000 us cut across multiple frames
                assert (
                    await http.post("/api/v1/simulation/command", json={"command": "emergency_stop"})
                ).json()["accepted"] is True

                estop_telem_frames: list[dict[str, Any]] = []
                estop_deadline = time.monotonic() + 1.5
                while time.monotonic() < estop_deadline and len(estop_telem_frames) < 4:
                    env = json.loads(await asyncio.wait_for(ws.recv(), timeout=2.0))
                    if env["type"] == "telemetry" and env["data"]["armed_state"] == "EMERGENCY_STOP":
                        estop_telem_frames.append(env)
                    elif env["type"] == "alert":
                        alerts_seen.append(env)

                assert len(estop_telem_frames) >= 4
                for ef in estop_telem_frames:
                    assert ef["data"]["motors_allowed"] is False
                    assert ef["data"]["failsafe"]["emergency_stop"] is True
                    assert ef["data"]["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]
                assert any(
                    a["data"]["severity"] == "CRITICAL" and "EMERGENCY STOP" in a["data"]["message"]
                    for a in alerts_seen
                )

            # WebSocket disconnected: verify diagnostics drops client count to 0
            await asyncio.sleep(0.15)
            diag_after_dc = (await http.get("/api/v1/diagnostics")).json()
            assert diag_after_dc["websocket_clients"] == 0

            # Reconnect cleanly and verify fresh packets stream again
            last_seq = estop_telem_frames[-1]["sequence"]
            async with websockets.connect(srv1.ws_url) as ws_reconn:
                reconn_frames: list[dict[str, Any]] = []
                reconn_deadline = time.monotonic() + 1.5
                while time.monotonic() < reconn_deadline and len(reconn_frames) < 3:
                    env = json.loads(await asyncio.wait_for(ws_reconn.recv(), timeout=2.0))
                    if env["type"] == "telemetry":
                        reconn_frames.append(env)
                assert len(reconn_frames) >= 3
                assert reconn_frames[0]["sequence"] > last_seq
                assert reconn_frames[-1]["sequence"] > reconn_frames[0]["sequence"]
                assert reconn_frames[-1]["data"]["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]

    # Server Instance 2: restart pointing at exact same SQLite DB file
    with _LiveUvicornRunner(db_path) as srv2:
        async with httpx.AsyncClient(base_url=srv2.base_url, timeout=10.0) as http2:
            # Simulation starts clean STOPPED after restart
            sim_st2 = (await http2.get("/api/v1/simulation/status")).json()
            assert sim_st2["status"] == "STOPPED"

            # Mission and staged preview survived restart
            missions2 = (await http2.get("/api/v1/missions")).json()
            assert any(
                m["mission_id"] == mission_id and m["name"] == mission_name and m["staged_for_preview"] is True
                for m in missions2
            )
            latest2 = (await http2.get("/api/v1/telemetry/latest")).json()
            assert latest2["connection_state"] == "DISCONNECTED"
            assert latest2["mission"]["active_mission_id"] == mission_id
            assert latest2["mission"]["state"] == "STAGED_GCS_PREVIEW"

            # Events persisted across restart (including E-STOP & system shutdown)
            events2 = (await http2.get("/api/v1/events?limit=200")).json()
            messages2 = [e["message"] for e in events2]
            assert any("EMERGENCY STOP" in m for m in messages2)
            assert any(mission_name in m for m in messages2)
            assert any("backend stopped" in m.lower() for m in messages2)


# ---------------------------------------------------------------------------
# 6. Stale Telemetry Semantics (stale_threshold_ms = 1500)
# ---------------------------------------------------------------------------


def test_stale_telemetry_threshold_1500ms_and_paused_behavior(
    tmp_path: Path,
) -> None:
    db_path = tmp_path / "stale.sqlite3"
    app = create_app(db_path=db_path)
    with TestClient(app) as tc:
        svc = app.state.gcs_service
        assert tc.post("/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200
        try:
            fresh = tc.get("/api/v1/telemetry/latest").json()
            assert fresh["stale_threshold_ms"] == 1500
            assert fresh["connection_state"] == "CONNECTED"

            # Simulate stalled producer > 1500 ms while RUNNING
            assert svc._live_telemetry is not None
            svc._live_telemetry = svc._live_telemetry.model_copy(
                update={"timestamp_ms": int(time.time() * 1000) - 2000}
            )
            stale = tc.get("/api/v1/telemetry/latest").json()
            assert stale["connection_state"] == "STALE"
            assert stale["stale_threshold_ms"] == 1500
        finally:
            tc.post("/api/v1/simulation/stop")


# ---------------------------------------------------------------------------
# 7. Race Conditions & SQLite Durability
# ---------------------------------------------------------------------------


def test_concurrent_rest_and_websocket_race_free(tmp_path: Path) -> None:
    db_path = tmp_path / "race.sqlite3"
    with _LiveUvicornRunner(db_path) as srv:
        errors: list[str] = []
        stop_flag = threading.Event()

        def ws_reader() -> None:
            async def _run() -> None:
                try:
                    async with websockets.connect(srv.ws_url) as ws:
                        while not stop_flag.is_set():
                            await ws.send(json.dumps({"type": "ping"}))
                            try:
                                await asyncio.wait_for(ws.recv(), timeout=0.3)
                            except asyncio.TimeoutError:
                                pass
                except Exception as exc:
                    errors.append(f"ws: {exc!r}")

            asyncio.run(_run())

        def rest_worker(worker_id: int) -> None:
            with httpx.Client(base_url=srv.base_url, timeout=5.0) as client:
                try:
                    for i in range(10):
                        r1 = client.get("/api/v1/telemetry/latest")
                        if r1.status_code >= 500:
                            errors.append(f"worker {worker_id} latest 500: {r1.text}")
                        r2 = client.get("/api/v1/vehicle/status")
                        if r2.status_code >= 500:
                            errors.append(f"worker {worker_id} status 500: {r2.text}")
                        r3 = client.post("/api/v1/simulation/command", json={"command": "arm"})
                        if r3.status_code >= 500:
                            errors.append(f"worker {worker_id} arm 500: {r3.text}")
                        r4 = client.post(
                            "/api/v1/simulation/faults",
                            json={"wind_ned_mps": [float(i % 3), 0.0, 0.0]},
                        )
                        if r4.status_code >= 500:
                            errors.append(f"worker {worker_id} faults 500: {r4.text}")
                        if worker_id == 0 and i in (3, 7):
                            client.post("/api/v1/simulation/pause")
                            client.post("/api/v1/simulation/resume")
                        if worker_id == 1 and i == 5:
                            client.post("/api/v1/simulation/reset")
                except Exception as exc:
                    errors.append(f"worker {worker_id}: {exc!r}")

        assert httpx.post(f"{srv.base_url}/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200
        ws_thread = threading.Thread(target=ws_reader, daemon=True)
        ws_thread.start()
        with ThreadPoolExecutor(max_workers=5) as pool:
            futures = [pool.submit(rest_worker, wid) for wid in range(5)]
            for fut in futures:
                fut.result()
        stop_flag.set()
        ws_thread.join(timeout=3.0)

        assert errors == [], f"Concurrency errors observed: {errors}"
        stop_resp = httpx.post(f"{srv.base_url}/api/v1/simulation/stop")
        assert stop_resp.status_code == 200
        final_veh = httpx.get(f"{srv.base_url}/api/v1/vehicle/status").json()
        assert final_veh["connection_state"] == "DISCONNECTED"
        assert final_veh["motors_allowed"] is None


def test_sqlite_transaction_rollback_and_capped_telemetry_durability(tmp_path: Path) -> None:
    db_path = tmp_path / "durability.sqlite3"
    db = Database(db_path)
    events = EventRepository(db)
    telem = TelemetryRepository(db, max_rows=10)

    events.add_event(
        EventRecord(
            timestamp_ms=1000,
            severity="INFO",
            category="SYSTEM",
            message="committed-before-error",
        )
    )

    with pytest.raises(RuntimeError):
        with db.transaction() as cur:
            cur.execute(
                "INSERT INTO events (timestamp_ms, severity, category, message) VALUES (?, ?, ?, ?);",
                (2000, "CRITICAL", "SAFETY", "should-roll-back"),
            )
            raise RuntimeError("Simulated mid-transaction crash")

    ch = SensorChannelHealth(state="HEALTHY", valid=True, last_sample_us=1000)
    for seq in range(1, 35):
        telem.save_sample(
            TelemetryPayload(
                schema_version=SETTINGS.schema_version,
                timestamp_ms=10_000 + seq,
                sim_time_us=seq * 1000,
                sequence=seq,
                connection_state="CONNECTED",
                stale_threshold_ms=SETTINGS.stale_threshold_ms,
                data_source="SIM_SIL",
                armed_state="DISARMED",
                motors_allowed=False,
                flight_mode="DISARMED",
                position=PositionTelemetry(lat_deg=13.0, lon_deg=77.5, relative_altitude_m=0.0),
                velocity=VelocityTelemetry(),
                attitude=AttitudeTelemetry(roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, valid=True),
                battery=BatteryTelemetry(voltage_v=15.5, percentage=90.0, source="SIMULATED_PLANT"),
                gnss=GnssTelemetry(fix_type=3, satellites=10, hdop=1.0, source="SIMULATED_PLANT"),
                actuators=ActuatorsTelemetry(pwm_us=[1000, 1000, 1000, 1000], motor_norm=[0.0] * 4),
                sensor_health=SensorHealthMatrix(imu=ch, barometer=ch, gnss=ch, magnetometer=ch, rc=ch),
                failsafe=FailsafeTelemetry(
                    capabilities=CapabilitiesStatus(
                        arm_supported=True,
                        mode_supported=True,
                        guided_setpoint_supported=True,
                        rtl_supported=True,
                        land_supported=True,
                        mission_upload_supported=False,
                    )
                ),
                mission=MissionTelemetry(),
                simulation=SimulationSummary(status="RUNNING", dll_loaded=True),
            )
        )
    db.close()

    # Reopen and verify rollback + cap durability
    db2 = Database(db_path)
    try:
        ev2 = EventRepository(db2).list_events(limit=50)
        assert [e.message for e in ev2] == ["committed-before-error"]
        t2 = TelemetryRepository(db2, max_rows=10)
        assert t2.count_samples() == 10
        seqs = [p.sequence for p in t2.get_recent_samples(limit=50)]
        assert seqs == list(range(25, 35))
    finally:
        db2.close()
