"""Integration tests for REST API endpoints, M1 safety boundaries, and /ws/telemetry."""

from __future__ import annotations

import asyncio
import time

import pytest
from fastapi.testclient import TestClient

from app.schemas.telemetry import WsEnvelope
from app.websocket.manager import ConnectionManager


def test_health_config_and_disconnected_semantics(default_client: TestClient) -> None:
    health = default_client.get("/api/v1/health")
    assert health.status_code == 200
    h_json = health.json()
    assert h_json["db_ok"] is True
    assert h_json["schema_version"] == "1.0.0"
    assert h_json["simulation_status"] == "STOPPED"

    cfg = default_client.get("/api/v1/config/vehicle")
    assert cfg.status_code == 200
    c_json = cfg.json()
    assert c_json["mission_limits"]["max_waypoints"] == 5
    assert c_json["mission_limits"]["max_geofence_radius_m"] == 1000.0
    assert c_json["safety_thresholds"]["pwm_disarmed_us"] == 1000
    assert "autonomous_mission_upload_via_sil_abi" in c_json["unsupported_fields"]

    # Honest DISCONNECTED state with null live fields when STOPPED
    for path in ("/api/v1/vehicle/status", "/api/v1/telemetry/latest"):
        resp = default_client.get(path)
        assert resp.status_code == 200
        body = resp.json()
        assert body["connection_state"] == "DISCONNECTED"
        assert body["data_source"] == "UNAVAILABLE"
        assert body["armed_state"] is None
        assert body["motors_allowed"] is None
        assert body["actuators"]["pwm_us"] is None

    presets = default_client.get("/api/v1/simulation/presets")
    assert presets.status_code == 200
    preset_ids = {p["id"] for p in presets.json()}
    assert {
        "free_flight",
        "hover_and_step",
        "rtl_full",
        "rtl_headwind_gust",
        "rtl_gnss_outage",
        "landing_baro_sag",
        "estop_cut",
        "motor_degradation",
    } <= preset_ids

    # Commands and faults rejected with 409 while stopped
    cmd_stopped = default_client.post("/api/v1/simulation/command", json={"command": "arm"})
    assert cmd_stopped.status_code == 409
    fault_stopped = default_client.post(
        "/api/v1/simulation/faults", json={"gnss_valid": False}
    )
    assert fault_stopped.status_code == 409


def test_simulation_lifecycle_m1_boundaries_history_events_and_cors(
    client: TestClient,
) -> None:
    # Localhost CORS allowed; external origin rejected
    cors_ok = client.get(
        "/api/v1/health",
        headers={"Origin": "http://127.0.0.1:5173"},
    )
    assert cors_ok.headers.get("access-control-allow-origin") == "http://127.0.0.1:5173"

    cors_bad = client.get(
        "/api/v1/health",
        headers={"Origin": "https://untrusted.example"},
    )
    assert "access-control-allow-origin" not in cors_bad.headers

    # Start simulation
    start_resp = client.post(
        "/api/v1/simulation/start",
        json={"preset": "hover_and_step", "speed_multiplier": 1.0},
    )
    assert start_resp.status_code == 200
    assert start_resp.json()["status"] == "RUNNING"

    # Vehicle status now CONNECTED with SIM_SIL
    veh = client.get("/api/v1/vehicle/status").json()
    assert veh["connection_state"] == "CONNECTED"
    assert veh["data_source"] == "SIM_SIL"
    assert veh["armed_state"] == "DISARMED"
    assert veh["motors_allowed"] is False

    # Reject raw PWM / unknown fields (422)
    raw_pwm = client.post(
        "/api/v1/simulation/command",
        json={"command": "arm", "pwm_us": [1600, 1600, 1600, 1600]},
    )
    assert raw_pwm.status_code == 422
    bad_cmd = client.post(
        "/api/v1/simulation/command",
        json={"command": "raw_pwm"},
    )
    assert bad_cmd.status_code == 422

    # Valid command routing: arm -> mode -> emergency_stop -> arm blocked
    assert client.post("/api/v1/simulation/command", json={"command": "arm"}).json()["accepted"] is True
    assert (
        client.post(
            "/api/v1/simulation/command",
            json={"command": "mode", "mode_name": "POSITION_HOLD"},
        ).json()["accepted"]
        is True
    )
    assert (
        client.post(
            "/api/v1/simulation/command", json={"command": "emergency_stop"}
        ).json()["accepted"]
        is True
    )
    arm_blocked = client.post("/api/v1/simulation/command", json={"command": "arm"}).json()
    assert arm_blocked["accepted"] is False
    assert client.get("/api/v1/vehicle/status").json()["motors_allowed"] is False

    # Fault injection triggers alert & event log
    f_resp = client.post("/api/v1/simulation/faults", json={"gnss_valid": False})
    assert f_resp.status_code == 200
    assert "GNSS_LOSS" in client.get("/api/v1/telemetry/latest").json()["failsafe"]["active_labels"]

    # Pause & resume lifecycle + invalid transitions
    assert client.post("/api/v1/simulation/pause").json()["status"] == "PAUSED"
    assert client.post("/api/v1/simulation/pause").status_code == 409
    assert client.post("/api/v1/simulation/resume").json()["status"] == "RUNNING"
    assert client.post("/api/v1/simulation/resume").status_code == 409

    # History clamping [1, 1200]
    hist_min = client.get("/api/v1/telemetry/history?limit=0")
    assert hist_min.status_code == 200
    assert len(hist_min.json()) == 1
    hist_max = client.get("/api/v1/telemetry/history?limit=9999")
    assert hist_max.status_code == 200
    assert len(hist_max.json()) >= 2

    # Events query + severity validation
    ev_resp = client.get("/api/v1/events?limit=50&severity=CRITICAL")
    assert ev_resp.status_code == 200
    assert any("EMERGENCY_STOP" in e["message"] for e in ev_resp.json())
    assert client.get("/api/v1/events?severity=BOGUS").status_code == 422

    # Diagnostics
    diag = client.get("/api/v1/diagnostics")
    assert diag.status_code == 200
    d_json = diag.json()
    assert d_json["history_buffer_capacity"] == 1200
    assert d_json["hardware_mode"] == "DESKTOP_SIL_ONLY"
    assert d_json["telemetry_sequence"] >= 1

    # Reset & Stop clear live vehicle authorization
    assert client.post("/api/v1/simulation/reset").json()["status"] == "RUNNING"
    assert client.post("/api/v1/simulation/stop").json()["status"] == "STOPPED"
    after_stop = client.get("/api/v1/vehicle/status").json()
    assert after_stop["connection_state"] == "DISCONNECTED"
    assert after_stop["data_source"] == "UNAVAILABLE"
    assert after_stop["armed_state"] is None


def test_websocket_ping_pong_malformed_handling_and_10hz_stream(
    client: TestClient,
) -> None:
    with client.websocket_connect("/ws/telemetry") as ws:
        # 1. Valid ping -> connection_status pong
        ws.send_json({"type": "ping", "client_timestamp_ms": 1734781200000})
        pong = ws.receive_json()
        assert pong["schema_version"] == "1.0.0"
        assert pong["type"] == "connection_status"
        assert pong["data"]["pong"] is True
        assert pong["data"]["stale_threshold_ms"] == 1500
        assert pong["data"]["client_timestamp_ms"] == 1734781200000

        # 2. Malformed JSON & disallowed command frame -> warning alert without crash
        ws.send_text("{not-valid-json")
        warn1 = ws.receive_json()
        assert warn1["type"] == "alert"
        assert warn1["data"]["severity"] == "WARN"

        ws.send_json({"type": "arm", "pwm_us": [2000, 2000, 2000, 2000]})
        warn2 = ws.receive_json()
        assert warn2["type"] == "alert"

        # Socket still healthy for ping after malformed frames
        ws.send_json({"type": "ping"})
        pong2 = ws.receive_json()
        assert pong2["type"] == "connection_status"
        assert pong2["data"]["pong"] is True

        # 3. Start simulation and verify 10 Hz telemetry frames arrive with increasing sequence
        assert client.post("/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200

        telemetry_seqs: list[int] = []
        deadline = time.monotonic() + 2.0
        while len(telemetry_seqs) < 4 and time.monotonic() < deadline:
            frame = ws.receive_json()
            if frame["type"] == "telemetry":
                telemetry_seqs.append(frame["sequence"])
                assert frame["schema_version"] == "1.0.0"
                assert frame["data"]["data_source"] == "SIM_SIL"

        assert len(telemetry_seqs) >= 4
        assert telemetry_seqs == sorted(telemetry_seqs)
        assert len(set(telemetry_seqs)) == len(telemetry_seqs)

        assert client.post("/api/v1/simulation/stop").status_code == 200

    # After disconnect, client count cleans up to 0
    diag = client.get("/api/v1/diagnostics").json()
    assert diag["websocket_clients"] == 0


@pytest.mark.asyncio
async def test_connection_manager_bounded_send_cleans_stalled_clients() -> None:
    class _HealthyWs:
        def __init__(self) -> None:
            self.sent: list[str] = []

        async def accept(self) -> None:
            pass

        async def send_text(self, data: str) -> None:
            self.sent.append(data)

        async def close(self, code: int = 1000, reason: str = "") -> None:
            pass

    class _StalledWs:
        async def accept(self) -> None:
            pass

        async def send_text(self, _data: str) -> None:
            await asyncio.sleep(2.0)

        async def close(self, code: int = 1000, reason: str = "") -> None:
            pass

    mgr = ConnectionManager(send_timeout_s=0.05)
    healthy = _HealthyWs()
    stalled = _StalledWs()
    assert await mgr.connect(healthy) is True  # type: ignore[arg-type]
    assert await mgr.connect(stalled) is True  # type: ignore[arg-type]
    assert mgr.client_count == 2

    env = WsEnvelope(
        schema_version="1.0.0",
        type="connection_status",
        timestamp_ms=123456,
        sequence=1,
        data={"status": "CONNECTED"},
    )
    delivered = await mgr.broadcast(env)
    assert delivered == 1
    assert len(healthy.sent) == 1
    assert mgr.client_count == 1
    await mgr.close_all()
    assert mgr.client_count == 0


def test_real_sil_runtime_integration_through_rest_and_ws(
    default_client: TestClient,
) -> None:
    health = default_client.get("/api/v1/health").json()
    assert health["autopilot_dll_available"] is True

    start_resp = default_client.post(
        "/api/v1/simulation/start",
        json={"preset": "free_flight", "speed_multiplier": 1.0, "noise_enabled": False},
    )
    assert start_resp.status_code == 200
    assert start_resp.json()["status"] == "RUNNING"
    assert start_resp.json()["dll_loaded"] is True

    assert default_client.post("/api/v1/simulation/command", json={"command": "set_home"}).json()["accepted"] is True
    assert default_client.post("/api/v1/simulation/command", json={"command": "arm"}).json()["accepted"] is True

    time.sleep(0.25)
    veh = default_client.get("/api/v1/vehicle/status").json()
    assert veh["connection_state"] == "CONNECTED"
    assert veh["data_source"] == "SIM_SIL"
    assert veh["armed_state"] == "ARMED"
    assert veh["motors_allowed"] is True
    assert veh["simulation"]["elapsed_sim_s"] > 0.0

    assert default_client.post("/api/v1/simulation/pause").json()["status"] == "PAUSED"
    assert default_client.post("/api/v1/simulation/resume").json()["status"] == "RUNNING"
    assert default_client.post("/api/v1/simulation/reset").json()["status"] == "RUNNING"
    assert default_client.post("/api/v1/simulation/stop").json()["status"] == "STOPPED"

