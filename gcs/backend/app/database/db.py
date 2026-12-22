"""Thread-safe SQLite database connection and explicit schema initialization."""

from __future__ import annotations

import sqlite3
import threading
from contextlib import contextmanager
from pathlib import Path
from typing import Iterator


class Database:
    """Thread-safe wrapper around stdlib sqlite3 with explicit schema management."""

    def __init__(self, db_path: Path | str) -> None:
        self.raw_path = str(db_path)
        self.is_memory = self.raw_path == ":memory:" or self.raw_path.startswith("file::memory:")
        if not self.is_memory:
            path = Path(self.raw_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self.raw_path = str(path)

        self._lock = threading.RLock()
        self._conn = sqlite3.connect(self.raw_path, check_same_thread=False)
        self._conn.row_factory = sqlite3.Row
        self._closed = False
        self._configure_pragmas()
        self.initialize_schema()

    def _configure_pragmas(self) -> None:
        with self._lock:
            cur = self._conn.cursor()
            cur.execute("PRAGMA foreign_keys = ON;")
            if not self.is_memory:
                cur.execute("PRAGMA journal_mode = WAL;")
                cur.execute("PRAGMA synchronous = NORMAL;")
            self._conn.commit()

    def initialize_schema(self) -> None:
        """Create required tables and indexes idempotently."""
        with self._lock:
            cur = self._conn.cursor()
            cur.executescript(
                """
                CREATE TABLE IF NOT EXISTS missions (
                    mission_id TEXT PRIMARY KEY,
                    name TEXT NOT NULL,
                    home_lat_deg REAL NOT NULL,
                    home_lon_deg REAL NOT NULL,
                    waypoint_count INTEGER NOT NULL,
                    waypoints_json TEXT NOT NULL,
                    validation_json TEXT NOT NULL,
                    staged_for_preview INTEGER NOT NULL DEFAULT 0,
                    created_at_ms INTEGER NOT NULL,
                    updated_at_ms INTEGER NOT NULL
                );

                CREATE INDEX IF NOT EXISTS idx_missions_created
                    ON missions (created_at_ms DESC);

                CREATE INDEX IF NOT EXISTS idx_missions_staged
                    ON missions (staged_for_preview);

                CREATE TABLE IF NOT EXISTS events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    timestamp_ms INTEGER NOT NULL,
                    severity TEXT NOT NULL,
                    category TEXT NOT NULL,
                    message TEXT NOT NULL,
                    details_json TEXT
                );

                CREATE INDEX IF NOT EXISTS idx_events_ts_id
                    ON events (timestamp_ms DESC, id DESC);

                CREATE INDEX IF NOT EXISTS idx_events_severity_id
                    ON events (severity, id DESC);

                CREATE TABLE IF NOT EXISTS telemetry_samples (
                    id INTEGER PRIMARY KEY AUTOINCREMENT,
                    sequence INTEGER NOT NULL,
                    timestamp_ms INTEGER NOT NULL,
                    sim_time_us INTEGER,
                    data_source TEXT NOT NULL,
                    armed_state TEXT,
                    flight_mode TEXT,
                    payload_json TEXT NOT NULL
                );

                CREATE INDEX IF NOT EXISTS idx_telemetry_id_desc
                    ON telemetry_samples (id DESC);
                """
            )
            self._conn.commit()

    @contextmanager
    def transaction(self) -> Iterator[sqlite3.Cursor]:
        """Acquire the database lock and yield a cursor inside an atomic transaction."""
        with self._lock:
            if self._closed:
                raise sqlite3.ProgrammingError("Cannot operate on a closed database.")
            cur = self._conn.cursor()
            try:
                yield cur
                self._conn.commit()
            except Exception:
                self._conn.rollback()
                raise
            finally:
                cur.close()

    @contextmanager
    def read_cursor(self) -> Iterator[sqlite3.Cursor]:
        """Acquire the database lock and yield a read-only cursor."""
        with self._lock:
            if self._closed:
                raise sqlite3.ProgrammingError("Cannot operate on a closed database.")
            cur = self._conn.cursor()
            try:
                yield cur
            finally:
                cur.close()

    def check_health(self) -> bool:
        """Verify SQLite responsiveness cleanly."""
        try:
            with self.read_cursor() as cur:
                row = cur.execute("SELECT 1 AS ok;").fetchone()
                return bool(row is not None and row["ok"] == 1)
        except sqlite3.Error:
            return False

    def close(self) -> None:
        """Close the underlying SQLite connection safely."""
        with self._lock:
            if not self._closed:
                self._conn.close()
                self._closed = True
