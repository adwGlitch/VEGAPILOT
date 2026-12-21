"""SQLite repositories for missions, timestamped events, and capped telemetry samples."""

from __future__ import annotations

import json
import sqlite3
from typing import Optional

from ..schemas.common import EventRecord
from ..schemas.mission import MissionRecord, MissionValidationReport, WaypointInput
from ..schemas.telemetry import TelemetryPayload
from .db import Database


class MissionRepository:
    """Persistent store for GCS missions and validation summaries."""

    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_record(row: sqlite3.Row) -> MissionRecord:
        waypoints_raw = json.loads(row["waypoints_json"])
        waypoints = [WaypointInput.model_validate(item) for item in waypoints_raw]
        validation = MissionValidationReport.model_validate_json(row["validation_json"])
        return MissionRecord(
            mission_id=row["mission_id"],
            name=row["name"],
            home_lat_deg=float(row["home_lat_deg"]),
            home_lon_deg=float(row["home_lon_deg"]),
            waypoint_count=int(row["waypoint_count"]),
            waypoints=waypoints,
            validation=validation,
            staged_for_preview=bool(row["staged_for_preview"]),
            created_at_ms=int(row["created_at_ms"]),
            updated_at_ms=int(row["updated_at_ms"]),
        )

    def create_mission(self, record: MissionRecord) -> MissionRecord:
        waypoints_json = json.dumps([wp.model_dump() for wp in record.waypoints])
        validation_json = record.validation.model_dump_json()
        with self._db.transaction() as cur:
            cur.execute(
                """
                INSERT INTO missions (
                    mission_id, name, home_lat_deg, home_lon_deg, waypoint_count,
                    waypoints_json, validation_json, staged_for_preview,
                    created_at_ms, updated_at_ms
                ) VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?);
                """,
                (
                    record.mission_id,
                    record.name,
                    record.home_lat_deg,
                    record.home_lon_deg,
                    record.waypoint_count,
                    waypoints_json,
                    validation_json,
                    1 if record.staged_for_preview else 0,
                    record.created_at_ms,
                    record.updated_at_ms,
                ),
            )
        return record

    def list_missions(self) -> list[MissionRecord]:
        with self._db.read_cursor() as cur:
            rows = cur.execute(
                "SELECT * FROM missions ORDER BY created_at_ms DESC, rowid DESC;"
            ).fetchall()
        return [self._row_to_record(row) for row in rows]

    def get_mission(self, mission_id: str) -> Optional[MissionRecord]:
        with self._db.read_cursor() as cur:
            row = cur.execute(
                "SELECT * FROM missions WHERE mission_id = ?;",
                (mission_id,),
            ).fetchone()
        return self._row_to_record(row) if row is not None else None

    def update_validation(
        self,
        mission_id: str,
        validation: MissionValidationReport,
        updated_at_ms: int,
    ) -> Optional[MissionRecord]:
        with self._db.transaction() as cur:
            cur.execute(
                """
                UPDATE missions
                SET validation_json = ?, updated_at_ms = ?
                WHERE mission_id = ?;
                """,
                (validation.model_dump_json(), updated_at_ms, mission_id),
            )
            if cur.rowcount == 0:
                return None
        return self.get_mission(mission_id)

    def stage_mission_preview(
        self,
        mission_id: str,
        validation: MissionValidationReport,
        staged: bool,
        updated_at_ms: int,
    ) -> Optional[MissionRecord]:
        with self._db.transaction() as cur:
            exists = cur.execute(
                "SELECT 1 FROM missions WHERE mission_id = ?;",
                (mission_id,),
            ).fetchone()
            if exists is None:
                return None
            if staged:
                cur.execute(
                    "UPDATE missions SET staged_for_preview = 0 WHERE mission_id != ? AND staged_for_preview != 0;",
                    (mission_id,),
                )
            cur.execute(
                """
                UPDATE missions
                SET validation_json = ?, staged_for_preview = ?, updated_at_ms = ?
                WHERE mission_id = ?;
                """,
                (
                    validation.model_dump_json(),
                    1 if staged else 0,
                    updated_at_ms,
                    mission_id,
                ),
            )
        return self.get_mission(mission_id)

    def get_staged_mission(self) -> Optional[MissionRecord]:
        with self._db.read_cursor() as cur:
            row = cur.execute(
                """
                SELECT * FROM missions
                WHERE staged_for_preview = 1
                ORDER BY updated_at_ms DESC, rowid DESC
                LIMIT 1;
                """
            ).fetchone()
        return self._row_to_record(row) if row is not None else None


class EventRepository:
    """Persistent store for timestamped operator, safety, and system events."""

    def __init__(self, db: Database) -> None:
        self._db = db

    @staticmethod
    def _row_to_event(row: sqlite3.Row) -> EventRecord:
        details_raw = row["details_json"]
        return EventRecord(
            id=int(row["id"]),
            timestamp_ms=int(row["timestamp_ms"]),
            severity=row["severity"],
            category=row["category"],
            message=row["message"],
            details=json.loads(details_raw) if details_raw is not None else None,
        )

    def add_event(self, event: EventRecord) -> EventRecord:
        details_json = json.dumps(event.details) if event.details is not None else None
        with self._db.transaction() as cur:
            cur.execute(
                """
                INSERT INTO events (timestamp_ms, severity, category, message, details_json)
                VALUES (?, ?, ?, ?, ?);
                """,
                (
                    event.timestamp_ms,
                    event.severity,
                    event.category,
                    event.message,
                    details_json,
                ),
            )
            inserted_id = cur.lastrowid
        return event.model_copy(update={"id": int(inserted_id) if inserted_id is not None else None})

    def list_events(
        self,
        limit: int = 100,
        severity: Optional[str] = None,
        category: Optional[str] = None,
    ) -> list[EventRecord]:
        bounded_limit = max(1, min(int(limit), 1000))
        clauses: list[str] = []
        params: list[object] = []
        if severity is not None:
            clauses.append("severity = ?")
            params.append(severity)
        if category is not None:
            clauses.append("category = ?")
            params.append(category)
        where_sql = f"WHERE {' AND '.join(clauses)}" if clauses else ""
        params.append(bounded_limit)
        with self._db.read_cursor() as cur:
            rows = cur.execute(
                f"""
                SELECT * FROM events
                {where_sql}
                ORDER BY timestamp_ms DESC, id DESC
                LIMIT ?;
                """,
                tuple(params),
            ).fetchall()
        return [self._row_to_event(row) for row in rows]


class TelemetryRepository:
    """Capped SQLite persistence for telemetry samples."""

    def __init__(self, db: Database, max_rows: int = 1200) -> None:
        if max_rows < 1:
            raise ValueError("max_rows must be >= 1")
        self._db = db
        self._max_rows = max_rows

    def save_sample(self, payload: TelemetryPayload) -> None:
        payload_json = payload.model_dump_json()
        with self._db.transaction() as cur:
            cur.execute(
                """
                INSERT INTO telemetry_samples (
                    sequence, timestamp_ms, sim_time_us, data_source,
                    armed_state, flight_mode, payload_json
                ) VALUES (?, ?, ?, ?, ?, ?, ?);
                """,
                (
                    payload.sequence,
                    payload.timestamp_ms,
                    payload.sim_time_us,
                    payload.data_source,
                    payload.armed_state,
                    payload.flight_mode,
                    payload_json,
                ),
            )
            cur.execute(
                """
                DELETE FROM telemetry_samples
                WHERE id < (
                    SELECT id FROM telemetry_samples
                    ORDER BY id DESC
                    LIMIT 1 OFFSET ?
                );
                """,
                (self._max_rows - 1,),
            )

    def get_recent_samples(self, limit: int = 200) -> list[TelemetryPayload]:
        bounded_limit = max(1, min(int(limit), self._max_rows))
        with self._db.read_cursor() as cur:
            rows = cur.execute(
                """
                SELECT payload_json FROM telemetry_samples
                ORDER BY id DESC
                LIMIT ?;
                """,
                (bounded_limit,),
            ).fetchall()
        # Return chronological order (oldest -> newest) for time-series consumers
        return [TelemetryPayload.model_validate_json(row["payload_json"]) for row in reversed(rows)]

    def get_latest_sample(self) -> Optional[TelemetryPayload]:
        with self._db.read_cursor() as cur:
            row = cur.execute(
                "SELECT payload_json FROM telemetry_samples ORDER BY id DESC LIMIT 1;"
            ).fetchone()
        return TelemetryPayload.model_validate_json(row["payload_json"]) if row is not None else None

    def count_samples(self) -> int:
        with self._db.read_cursor() as cur:
            row = cur.execute("SELECT COUNT(*) AS cnt FROM telemetry_samples;").fetchone()
        return int(row["cnt"]) if row is not None else 0
