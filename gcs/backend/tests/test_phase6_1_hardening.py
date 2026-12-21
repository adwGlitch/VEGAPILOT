"""Phase 6.1 mission upload transaction hardening, observability & replay UX tests."""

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
from app.services.logging.tlog import TlogReplaySession  # noqa: E402
from gcs.communication.mavlink_codec import MavlinkV2Codec  # noqa: E402


def _make_3wp_payload() -> list[dict[str, Any]]:
    return [
        {
            "seq": i,
            "lat_deg": 13.0 + (i * 0.00015),
            "lon_deg": 77.5 + (0.0001 * i),
            "rel_alt_m": 15.0 + float(i) * 3.0,
            "acceptance_radius_m": 2.0,
            "max_speed_mps": 3.0,
            "dwell_ms": 5000,
        }
        for i in range(3)
    ]


def test_phase6_1_upload_transaction_idempotency_history_and_restart(tmp_path: Path) -> None:
    db_file = tmp_path / "p61.sqlite3"
    app = create_app(db_path=db_file)
    with TestClient(app) as client:
        assert client.post("/api/v1/simulation/start", json={"preset": "free_flight"}).status_code == 200
        assert client.post("/api/v1/mavlink/heartbeat").status_code == 200

        st = client.get("/api/v1/mavlink/status").json()
        assert st["heartbeat_age_ms"] is not None
        assert st["heartbeat_age_ms"] >= 0
        assert "transfers_ok" in st
        assert "active_upload_transaction_id" in st

        r_msn = client.post(
            "/api/v1/missions",
            json={
                "name": "Phase 6.1 3-WP",
                "home_lat_deg": 13.0,
                "home_lon_deg": 77.5,
                "waypoints": _make_3wp_payload(),
            },
        )
        assert r_msn.status_code == 201
        msn_id = r_msn.json()["mission_id"]

        # First upload with idempotency key
        r_up1 = client.post(
            f"/api/v1/mavlink/missions/{msn_id}/upload",
            json={"idempotency_key": "idem-p61-001", "verify_readback": True},
        )
        assert r_up1.status_code == 200
        b1 = r_up1.json()
        tx_id = b1["transaction_id"]
        assert tx_id.startswith("tx-")
        assert b1["status"] == "READBACK_VERIFIED"
        assert b1["accepted"] is True
        assert b1["readback_verified"] is True
        assert b1["firmware_execution_activated"] is False

        # Duplicate request with same idempotency key returns identical transaction
        r_up2 = client.post(
            f"/api/v1/mavlink/missions/{msn_id}/upload",
            json={"idempotency_key": "idem-p61-001", "verify_readback": True},
        )
        assert r_up2.status_code == 200
        assert r_up2.json()["transaction_id"] == tx_id

        # Fetch transaction by ID and in history
        r_get = client.get(f"/api/v1/mavlink/missions/uploads/{tx_id}")
        assert r_get.status_code == 200
        assert r_get.json()["status"] == "READBACK_VERIFIED"

        r_list = client.get("/api/v1/mavlink/missions/uploads")
        assert r_list.status_code == 200
        assert r_list.json()["count"] == 1
        assert r_list.json()["active_transaction_id"] is None

        # Cancelling terminal transaction returns 409; unknown returns 404
        assert client.post(f"/api/v1/mavlink/missions/uploads/{tx_id}/cancel").status_code == 409
        assert client.post("/api/v1/mavlink/missions/uploads/tx-doesnotexist/cancel").status_code == 404

        assert client.post("/api/v1/simulation/stop").status_code == 200

    # Simulate backend restart: fresh app instance has clean empty transaction store
    app2 = create_app(db_path=db_file)
    with TestClient(app2) as client2:
        assert client2.get(f"/api/v1/mavlink/missions/uploads/{tx_id}").status_code == 404


def test_phase6_1_tlog_replay_speed_duration_progress_and_isolation(tmp_path: Path) -> None:
    codec = MavlinkV2Codec()
    hb = codec.encode_heartbeat()
    t0 = int(time.time() * 1_000_000)
    fpath = tmp_path / "speed_test.tlog"
    fpath.write_bytes(
        struct.pack(">Q", t0) + hb
        + struct.pack(">Q", t0 + 1_000_000) + hb
        + struct.pack(">Q", t0 + 2_500_000) + hb
    )

    sess = TlogReplaySession()
    st = sess.open(fpath)
    assert st["read_only"] is True
    assert st["isolated_from_live_tx"] is True
    assert st["total_records"] == 3
    assert st["duration_ms"] == 2500
    assert st["playback_speed"] == 1.0
    assert st["progress"] == 0.0

    st_spd = sess.control("speed", speed=2.0)
    assert st_spd["playback_speed"] == 2.0

    st_seek = sess.control("seek", index=1)
    assert st_seek["index"] == 1
    assert st_seek["progress"] == 0.5

    st_end = sess.control("seek", index=2)
    assert st_end["progress"] == 1.0

    try:
        sess.control("speed", speed=99.0)
        raise AssertionError("Expected ValueError for speed > 8.0")
    except ValueError:
        pass
