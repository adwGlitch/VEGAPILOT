"""SQLite persistence, capping, thread-safety, and schema tests."""

from __future__ import annotations

import threading
from pathlib import Path

from app.database.db import Database
from app.database.repositories import EventRepository, MissionRepository, TelemetryRepository
from app.schemas.common import EventRecord
from app.schemas.mission import MissionRecord, WaypointInput
from app.schemas.telemetry import (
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
from app.services.mission_validator import validate_mission


def _sample_telemetry(sequence: int, timestamp_ms: int) -> TelemetryPayload:
    ch = SensorChannelHealth(state="HEALTHY", valid=True, last_sample_us=sequence * 1000)
    return TelemetryPayload(
        schema_version="1.0.0",
        timestamp_ms=timestamp_ms,
        sim_time_us=sequence * 100000,
        sequence=sequence,
        connection_state="CONNECTED",
        stale_threshold_ms=1500,
        data_source="SIM_SIL",
        armed_state="DISARMED",
        motors_allowed=False,
        flight_mode="DISARMED",
        position=PositionTelemetry(lat_deg=13.0, lon_deg=77.5, relative_altitude_m=0.0),
        velocity=VelocityTelemetry(ground_speed_mps=0.0, vertical_speed_mps=0.0),
        attitude=AttitudeTelemetry(roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0, valid=True),
        battery=BatteryTelemetry(voltage_v=15.6, percentage=90.0, source="SIMULATED_PLANT"),
        gnss=GnssTelemetry(fix_type=3, satellites=10, hdop=1.0, source="SIMULATED_PLANT"),
        actuators=ActuatorsTelemetry(pwm_us=[1000, 1000, 1000, 1000], motor_norm=[0.0] * 4),
        sensor_health=SensorHealthMatrix(
            imu=ch, barometer=ch, gnss=ch, magnetometer=ch, rc=ch
        ),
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


def _sample_mission(mission_id: str, name: str, created_at_ms: int) -> MissionRecord:
    wps = [
        WaypointInput(
            seq=0,
            lat_deg=13.0001,
            lon_deg=77.5001,
            rel_alt_m=10.0,
            acceptance_radius_m=2.0,
            max_speed_mps=3.0,
            dwell_ms=5000,
        )
    ]
    report = validate_mission(mission_id, 13.0, 77.5, wps)
    return MissionRecord(
        mission_id=mission_id,
        name=name,
        home_lat_deg=13.0,
        home_lon_deg=77.5,
        waypoint_count=len(wps),
        waypoints=wps,
        validation=report,
        staged_for_preview=False,
        created_at_ms=created_at_ms,
        updated_at_ms=created_at_ms,
    )


def test_schema_init_and_mission_persistence_across_reopen(temp_db_path: Path) -> None:
    db = Database(temp_db_path)
    assert db.check_health() is True

    repo = MissionRepository(db)
    m1 = _sample_mission("msn-1", "First", 1000)
    m2 = _sample_mission("msn-2", "Second", 2000)
    repo.create_mission(m1)
    repo.create_mission(m2)

    listed = repo.list_missions()
    assert [m.mission_id for m in listed] == ["msn-2", "msn-1"]

    # Stage m1, then stage m2 and verify only m2 remains staged
    repo.stage_mission_preview("msn-1", m1.validation, True, 3000)
    assert repo.get_staged_mission().mission_id == "msn-1"  # type: ignore[union-attr]
    repo.stage_mission_preview("msn-2", m2.validation, True, 4000)
    db.close()

    # Reopen from disk and confirm durability
    db2 = Database(temp_db_path)
    repo2 = MissionRepository(db2)
    staged = repo2.get_staged_mission()
    assert staged is not None
    assert staged.mission_id == "msn-2"
    assert repo2.get_mission("msn-1").staged_for_preview is False  # type: ignore[union-attr]
    assert repo2.get_mission("missing") is None
    db2.close()


def test_events_filtering_and_capped_telemetry_samples(temp_db_path: Path) -> None:
    db = Database(temp_db_path)
    events = EventRepository(db)
    events.add_event(
        EventRecord(
            timestamp_ms=100,
            severity="INFO",
            category="SYSTEM",
            message="Boot",
            details={"step": 1},
        )
    )
    events.add_event(
        EventRecord(
            timestamp_ms=200,
            severity="WARN",
            category="SAFETY",
            message="Low batt",
        )
    )
    events.add_event(
        EventRecord(
            timestamp_ms=300,
            severity="CRITICAL",
            category="SAFETY",
            message="ESTOP",
        )
    )

    all_events = events.list_events(limit=10)
    assert [e.message for e in all_events] == ["ESTOP", "Low batt", "Boot"]
    warn_only = events.list_events(limit=10, severity="WARN")
    assert len(warn_only) == 1
    assert warn_only[0].message == "Low batt"

    telem_repo = TelemetryRepository(db, max_rows=5)
    for seq in range(1, 13):
        telem_repo.save_sample(_sample_telemetry(seq, 1000 + seq))

    assert telem_repo.count_samples() == 5
    recent = telem_repo.get_recent_samples(limit=10)
    assert [p.sequence for p in recent] == [8, 9, 10, 11, 12]
    latest = telem_repo.get_latest_sample()
    assert latest is not None and latest.sequence == 12
    db.close()


def test_sqlite_thread_safety_under_concurrent_writes(temp_db_path: Path) -> None:
    db = Database(temp_db_path)
    events = EventRepository(db)
    telem = TelemetryRepository(db, max_rows=20)
    errors: list[Exception] = []

    def worker(tid: int) -> None:
        try:
            for idx in range(15):
                seq = tid * 100 + idx
                events.add_event(
                    EventRecord(
                        timestamp_ms=10_000 + seq,
                        severity="INFO",
                        category="SYSTEM",
                        message=f"worker-{tid}-{idx}",
                    )
                )
                telem.save_sample(_sample_telemetry(seq, 20_000 + seq))
        except Exception as exc:  # pragma: no cover
            errors.append(exc)

    threads = [threading.Thread(target=worker, args=(i,)) for i in range(6)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    assert errors == []
    assert len(events.list_events(limit=200)) == 90
    assert telem.count_samples() == 20
    db.close()
