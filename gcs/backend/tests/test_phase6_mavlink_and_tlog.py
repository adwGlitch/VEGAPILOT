"""Phase 6 MAVLink v2 interoperability, atomic mission upload/readback, .tlog & safety tests."""

from __future__ import annotations

import struct
import sys
import time
from pathlib import Path
from typing import Any

from fastapi.testclient import TestClient

BACKEND_DIR = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (str(BACKEND_DIR), str(REPO_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from app.main import create_app  # noqa: E402
from app.services.logging.tlog import TlogRecorder, TlogReplaySession, parse_tlog_file  # noqa: E402
from gcs.communication.mavlink_codec import MavlinkV2Codec  # noqa: E402


def _make_5wp_payload() -> list[dict[str, Any]]:
    return [
        {
            "seq": i,
            "lat_deg": 13.0 + (i * 0.00012),
            "lon_deg": 77.5 + (0.0001 if (i % 2 == 1) else 0.0),
            "rel_alt_m": 12.0 + float(i) * 2.0,
            "acceptance_radius_m": 2.0,
            "max_speed_mps": 3.0,
            "dwell_ms": 5000,
        }
        for i in range(5)
    ]


def test_mavlink_v2_end_to_end_heartbeat_upload_readback_atomic_and_estop(tmp_path: Path) -> None:
    app = create_app(db_path=tmp_path / "phase6.sqlite3")
    with TestClient(app) as client:
        # 1. Start simulation (real C99 DLL + 6-DOF plant)
        r_start = client.post("/api/v1/simulation/start", json={"preset": "free_flight"})
        assert r_start.status_code == 200

        # 2. Send GCS MAVLink v2 heartbeat -> C99 link transitions to CONNECTED
        r_hb = client.post("/api/v1/mavlink/heartbeat")
        assert r_hb.status_code == 200
        hb_stats = r_hb.json()["stats"]
        assert hb_stats["link_state"] == "CONNECTED"
        assert hb_stats["gcs_heartbeat_seen"] is True
        assert hb_stats["rx_ok"] >= 1

        # 3. Start .tlog recording before upload & readback
        r_log_start = client.post("/api/v1/logs/tlog/start", json={"label": "p6e2e"})
        assert r_log_start.status_code == 200
        tlog_name = r_log_start.json()["filename"]
        assert tlog_name.endswith(".tlog")

        # 4. Create valid 5-WP mission and upload via real MAVLink v2
        r_msn = client.post(
            "/api/v1/missions",
            json={
                "name": "Phase 6 5-WP",
                "home_lat_deg": 13.0,
                "home_lon_deg": 77.5,
                "waypoints": _make_5wp_payload(),
            },
        )
        assert r_msn.status_code == 201
        msn_id = r_msn.json()["mission_id"]

        r_up = client.post(f"/api/v1/mavlink/missions/{msn_id}/upload")
        assert r_up.status_code == 200
        up_body = r_up.json()
        assert up_body["accepted"] is True
        assert up_body["ack_code"] == 0
        assert up_body["ack_name"] == "MAV_MISSION_ACCEPTED"
        assert up_body["uploaded_count"] == 5
        assert up_body["readback_verified"] is True
        assert up_body["firmware_execution_activated"] is False  # Stored != Active!

        # 5. Confirm direct readback matches 5 waypoints
        r_rb = client.get("/api/v1/mavlink/missions/readback")
        assert r_rb.status_code == 200
        assert r_rb.json()["count"] == 5
        assert r_rb.json()["stats"]["has_committed_mission"] is True
        assert r_rb.json()["stats"]["committed_waypoint_count"] == 5
        committed_id_before = r_rb.json()["stats"]["committed_mission_id"]

        # 6. Upload invalid 6-WP mission -> rejected with MAV_MISSION_NO_SPACE, preserves prior 5-WP
        bad_6 = _make_5wp_payload() + [
            {
                "seq": 5,
                "lat_deg": 13.0009,
                "lon_deg": 77.5002,
                "rel_alt_m": 20.0,
                "acceptance_radius_m": 2.0,
                "max_speed_mps": 3.0,
                "dwell_ms": 5000,
            }
        ]
        r_bad = client.post(
            "/api/v1/missions",
            json={"name": "Too Many WPs", "home_lat_deg": 13.0, "home_lon_deg": 77.5, "waypoints": bad_6},
        )
        assert r_bad.status_code == 201
        bad_id = r_bad.json()["mission_id"]

        r_up_bad = client.post(f"/api/v1/mavlink/missions/{bad_id}/upload")
        assert r_up_bad.status_code == 422
        assert r_up_bad.json()["accepted"] is False
        assert r_up_bad.json()["ack_name"] == "MAV_MISSION_NO_SPACE"

        r_st = client.get("/api/v1/mavlink/status").json()
        assert r_st["committed_mission_id"] == committed_id_before
        assert r_st["committed_waypoint_count"] == 5

        # 7. Stop .tlog recording and verify isolated read-only replay
        r_log_stop = client.post("/api/v1/logs/tlog/stop")
        assert r_log_stop.status_code == 200
        assert r_log_stop.json()["meta"]["packet_count"] >= 1

        r_open = client.post("/api/v1/logs/tlog/replay/open", json={"filename": tlog_name})
        assert r_open.status_code == 200
        rep = r_open.json()
        assert rep["read_only"] is True
        assert rep["isolated_from_live_tx"] is True
        assert rep["total_records"] >= 1

        r_play = client.post("/api/v1/logs/tlog/replay/control", json={"action": "play"})
        assert r_play.status_code == 200
        assert r_play.json()["state"] == "PLAYING"
        r_seek = client.post("/api/v1/logs/tlog/replay/control", json={"action": "seek", "index": 0})
        assert r_seek.status_code == 200
        assert r_seek.json()["index"] == 0
        r_stop_rep = client.post("/api/v1/logs/tlog/replay/control", json={"action": "stop"})
        assert r_stop_rep.status_code == 200
        assert r_stop_rep.json()["state"] == "IDLE"

        # 8. Path traversal on .tlog download blocked
        r_trav = client.get("/api/v1/logs/tlog/..%2F..%2Fmain.py/download")
        assert r_trav.status_code in (400, 404)

        # 9. E-STOP cuts PWM strictly to [1000,1000,1000,1000]
        r_estop = client.post("/api/v1/simulation/command", json={"command": "emergency_stop"})
        assert r_estop.status_code == 200
        latest = client.get("/api/v1/telemetry/latest").json()
        assert latest["armed_state"] == "EMERGENCY_STOP"
        assert latest["motors_allowed"] is False
        assert latest["actuators"]["pwm_us"] == [1000, 1000, 1000, 1000]

        assert client.post("/api/v1/simulation/stop").status_code == 200


def test_tlog_empty_truncated_corrupted_and_duplicate_timestamps(tmp_path: Path) -> None:
    codec = MavlinkV2Codec()
    hb = codec.encode_heartbeat()

    # 1. Empty .tlog
    empty = tmp_path / "empty.tlog"
    empty.write_bytes(b"")
    recs, stats = parse_tlog_file(empty)
    assert recs == []
    assert stats["valid_packets"] == 0

    # 2. Truncated header/frame
    trunc = tmp_path / "trunc.tlog"
    trunc.write_bytes(struct.pack(">Q", 1000) + hb[:5])
    recs, stats = parse_tlog_file(trunc)
    assert recs == []
    assert stats["truncated_entries"] >= 1

    # 3. Corrupted garbage before valid packet + duplicate timestamps
    mixed = tmp_path / "mixed.tlog"
    ts = int(time.time() * 1_000_000)
    bad_hb = bytearray(hb)
    bad_hb[-1] ^= 0xFF
    mixed.write_bytes(
        struct.pack(">Q", ts) + bytes(bad_hb)
        + struct.pack(">Q", ts) + hb
        + struct.pack(">Q", ts) + hb
    )
    recs, stats = parse_tlog_file(mixed)
    assert stats["valid_packets"] == 2
    assert stats["corrupted_entries"] >= 1
    assert stats["duplicate_timestamps"] == 1

    # 4. Replay session read-only isolation
    sess = TlogReplaySession()
    st = sess.open(mixed)
    assert st["read_only"] is True
    assert st["isolated_from_live_tx"] is True
    assert st["total_records"] == 2
    st2 = sess.control("step", step_count=1)
    assert st2["index"] == 1
    st3 = sess.control("reset")
    assert st3["index"] == 0

    # 5. Recorder metadata & safe filename validation
    rec = TlogRecorder(tmp_path / "logs")
    fname = rec.start("bench-test")
    assert rec.write_frame(hb, timestamp_us=ts, msg_type="HEARTBEAT") is True
    meta = rec.stop()
    assert meta is not None and meta["packet_count"] == 1 and meta["filename"] == fname
    assert len(rec.list_logs()) == 1
