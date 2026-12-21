"""Mission validator (vp_mission.c parity) and /api/v1/missions* integration tests."""

from __future__ import annotations

import math
from pathlib import Path

from fastapi.testclient import TestClient

from app.main import create_app
from app.schemas.mission import WaypointInput
from app.services.mission_validator import (
    WGS84_A_M,
    WGS84_E2,
    compute_radii_of_curvature,
    validate_mission,
)


def _ned_to_geodetic(
    lat0_deg: float, lon0_deg: float, north_m: float, east_m: float
) -> tuple[float, float]:
    rn_m, rm_cos_m = compute_radii_of_curvature(lat0_deg)
    deg_to_rad = math.pi / 180.0
    lat = lat0_deg + (north_m / rn_m) / deg_to_rad
    lon = lon0_deg + (east_m / rm_cos_m) / deg_to_rad
    return lat, lon


def _make_5wp_square(lat0: float = 13.0, lon0: float = 77.5, dwell_ms: int = 5000) -> list[WaypointInput]:
    ned_pts = [
        (8.0, 0.0, 10.0),
        (8.0, 8.0, 12.0),
        (0.0, 8.0, 12.0),
        (-6.0, 4.0, 9.0),
        (0.0, 0.0, 8.0),
    ]
    wps: list[WaypointInput] = []
    for idx, (n, e, alt) in enumerate(ned_pts):
        lat, lon = _ned_to_geodetic(lat0, lon0, n, e)
        wps.append(
            WaypointInput(
                seq=idx,
                lat_deg=lat,
                lon_deg=lon,
                rel_alt_m=alt,
                acceptance_radius_m=1.2,
                max_speed_mps=3.0,
                dwell_ms=dwell_ms,
            )
        )
    return wps


def test_validator_matches_vp_mission_c_rules_and_nidar_advisory() -> None:
    # Sanity check WGS-84 constants match vp_gnss_proc.c
    assert WGS84_A_M == 6378137.0
    assert WGS84_E2 == 6.69437999014e-3

    # 1. Valid 5-waypoint square with NIDAR >= 5000 ms dwell
    wps_valid = _make_5wp_square(dwell_ms=5000)
    rep_ok = validate_mission("msn-ok", 13.0, 77.5, wps_valid)
    assert rep_ok.valid is True
    assert rep_ok.firmware_upload_supported is False
    assert rep_ok.issues == []
    assert 11.0 <= rep_ok.geofence_radius_m <= 12.0
    assert rep_ok.total_distance_m > 25.0

    # 2. Dwell < 5000 ms triggers NIDAR advisory WARNING while staying valid
    wps_short_dwell = _make_5wp_square(dwell_ms=500)
    rep_warn = validate_mission("msn-warn", 13.0, 77.5, wps_short_dwell)
    assert rep_warn.valid is True
    assert len(rep_warn.issues) == 5
    assert all(i.severity == "WARNING" and i.code == "NIDAR_DWELL_ADVISORY" for i in rep_warn.issues)

    # 3. 0 and 6 waypoints rejected with VP_MERR_COUNT
    rep_0 = validate_mission("msn-0", 13.0, 77.5, [])
    assert rep_0.valid is False
    assert any(i.code == "VP_MERR_COUNT" for i in rep_0.issues)

    wps_6 = wps_valid + [
        WaypointInput(seq=4, lat_deg=13.0005, lon_deg=77.5005, rel_alt_m=15.0, dwell_ms=5000)
    ]
    rep_6 = validate_mission("msn-6", 13.0, 77.5, wps_6)
    assert rep_6.valid is False
    assert any(i.code == "VP_MERR_COUNT" for i in rep_6.issues)

    # 4. Out-of-range lat/lon & NaN -> VP_MERR_COORD
    bad_coord = list(wps_valid)
    bad_coord[1] = bad_coord[1].model_copy(update={"lat_deg": 89.6})
    bad_coord[2] = bad_coord[2].model_copy(update={"lon_deg": float("nan")})
    rep_coord = validate_mission("msn-coord", 13.0, 77.5, bad_coord)
    assert rep_coord.valid is False
    assert sum(1 for i in rep_coord.issues if i.code == "VP_MERR_COORD") == 2

    # 5. Altitude, radius, speed, dwell boundaries
    bad_limits = [
        wps_valid[0].model_copy(update={"rel_alt_m": 0.99}),
        wps_valid[1].model_copy(update={"rel_alt_m": 120.01}),
        wps_valid[2].model_copy(update={"acceptance_radius_m": 0.49}),
        wps_valid[3].model_copy(update={"max_speed_mps": 0.0}),
        wps_valid[4].model_copy(update={"dwell_ms": 60001}),
    ]
    rep_limits = validate_mission("msn-limits", 13.0, 77.5, bad_limits)
    assert rep_limits.valid is False
    codes = {i.code for i in rep_limits.issues}
    assert {"VP_MERR_ALTITUDE", "VP_MERR_RADIUS", "VP_MERR_SPEED", "VP_MERR_DWELL"} <= codes

    # Exact valid boundaries
    lat_edge, lon_edge = _ned_to_geodetic(13.0, 77.5, 995.0, 0.0)
    boundary_ok = [
        WaypointInput(
            seq=0,
            lat_deg=lat_edge,
            lon_deg=lon_edge,
            rel_alt_m=1.0,
            acceptance_radius_m=0.5,
            max_speed_mps=5.0,
            dwell_ms=60000,
        ),
        WaypointInput(
            seq=1,
            lat_deg=lat_edge,
            lon_deg=lon_edge,
            rel_alt_m=120.0,
            acceptance_radius_m=20.0,
            max_speed_mps=0.1,
            dwell_ms=5000,
        ),
    ]
    rep_b_ok = validate_mission("msn-edge-ok", 13.0, 77.5, boundary_ok)
    assert rep_b_ok.valid is True

    # 6. Duplicate (< 1.0 m 3D spacing) -> VP_MERR_DUPLICATE
    dup_wps = list(wps_valid)
    dup_wps[3] = dup_wps[2].model_copy(update={"seq": 3})
    rep_dup = validate_mission("msn-dup", 13.0, 77.5, dup_wps)
    assert rep_dup.valid is False
    assert any(i.code == "VP_MERR_DUPLICATE" for i in rep_dup.issues)

    # 7. Geofence (> 1000 m) -> VP_MERR_BOUNDARY
    far_lat, far_lon = _ned_to_geodetic(13.0, 77.5, 1005.0, 0.0)
    far_wps = [
        WaypointInput(
            seq=0,
            lat_deg=far_lat,
            lon_deg=far_lon,
            rel_alt_m=15.0,
            acceptance_radius_m=2.0,
            max_speed_mps=3.0,
            dwell_ms=5000,
        )
    ]
    rep_far = validate_mission("msn-far", 13.0, 77.5, far_wps)
    assert rep_far.valid is False
    assert any(i.code == "VP_MERR_BOUNDARY" for i in rep_far.issues)


def test_missions_rest_lifecycle_and_501_staged_preview_persistence(
    client: TestClient, temp_db_path: Path, fake_runtime
) -> None:
    wps = [wp.model_dump() for wp in _make_5wp_square(dwell_ms=5000)]

    # Reject unknown fields strictly (extra="forbid")
    bad_req = client.post(
        "/api/v1/missions",
        json={"name": "bad", "waypoints": wps, "pwm_override": [1500, 1500, 1500, 1500]},
    )
    assert bad_req.status_code == 422

    # Create valid mission
    resp_create = client.post(
        "/api/v1/missions",
        json={
            "name": "NIDAR 5WP Square",
            "home_lat_deg": 13.0,
            "home_lon_deg": 77.5,
            "waypoints": wps,
        },
    )
    assert resp_create.status_code == 201
    mission = resp_create.json()
    mission_id = mission["mission_id"]
    assert mission["validation"]["valid"] is True
    assert mission["staged_for_preview"] is False

    # Create invalid mission (> 1000 m geofence)
    far_lat, far_lon = _ned_to_geodetic(13.0, 77.5, 1400.0, 0.0)
    resp_invalid = client.post(
        "/api/v1/missions",
        json={
            "name": "Out of Bounds",
            "home_lat_deg": 13.0,
            "home_lon_deg": 77.5,
            "waypoints": [
                {
                    "seq": 0,
                    "lat_deg": far_lat,
                    "lon_deg": far_lon,
                    "rel_alt_m": 20.0,
                    "acceptance_radius_m": 2.0,
                    "max_speed_mps": 3.0,
                    "dwell_ms": 5000,
                }
            ],
        },
    )
    assert resp_invalid.status_code == 201
    invalid_id = resp_invalid.json()["mission_id"]
    assert resp_invalid.json()["validation"]["valid"] is False

    # List missions most recent first
    listed = client.get("/api/v1/missions")
    assert listed.status_code == 200
    assert [m["mission_id"] for m in listed.json()] == [invalid_id, mission_id]

    # Fetch single + validate endpoint + 404 check
    assert client.get(f"/api/v1/missions/{mission_id}").status_code == 200
    assert client.get("/api/v1/missions/nonexistent").status_code == 404
    val_resp = client.post(f"/api/v1/missions/{mission_id}/validate")
    assert val_resp.status_code == 200
    assert val_resp.json()["valid"] is True
    assert val_resp.json()["firmware_upload_supported"] is False

    # Upload valid mission -> HTTP 501 UNSUPPORTED_FIRMWARE_CAPABILITY + staged_for_preview=True
    up_ok = client.post(f"/api/v1/missions/{mission_id}/upload")
    assert up_ok.status_code == 501
    up_body = up_ok.json()
    assert up_body["supported"] is False
    assert up_body["code"] == "UNSUPPORTED_FIRMWARE_CAPABILITY"
    assert up_body["gcs_validation_passed"] is True
    assert up_body["staged_for_preview"] is True

    # Upload invalid mission -> HTTP 501 + staged_for_preview=False
    up_bad = client.post(f"/api/v1/missions/{invalid_id}/upload")
    assert up_bad.status_code == 501
    assert up_bad.json()["gcs_validation_passed"] is False
    assert up_bad.json()["staged_for_preview"] is False

    # Verify staged mission persists across backend restart and reflects in telemetry
    app_restarted = create_app(db_path=temp_db_path, sil_runtime=fake_runtime)
    with TestClient(app_restarted) as tc2:
        fetched = tc2.get(f"/api/v1/missions/{mission_id}").json()
        assert fetched["staged_for_preview"] is True
        latest = tc2.get("/api/v1/telemetry/latest").json()
        assert latest["mission"]["active_mission_id"] == mission_id
        assert latest["mission"]["state"] == "STAGED_GCS_PREVIEW"
        assert latest["mission"]["firmware_accepted"] is False
