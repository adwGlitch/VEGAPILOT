"""Standard binary MAVLink .tlog recorder and strictly isolated read-only replay."""

from __future__ import annotations

import json
import struct
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Optional

from gcs.communication.mavlink_codec import MavlinkV2Codec

_STX_V2 = 0xFD
_TS_FMT = ">Q"  # Big-endian uint64 Unix microseconds (standard QGC/Mission Planner .tlog)
_TS_LEN = 8
_MAX_REPLAY_RECORDS = 10000


@dataclass(frozen=True)
class TlogRecord:
    timestamp_us: int
    msgid: int
    msg_type: str
    raw_frame: bytes
    fields: dict[str, Any]


def _safe_filename(name: str) -> str:
    cleaned = Path(name).name
    if not cleaned.endswith(".tlog") or ".." in cleaned or "/" in cleaned or "\\" in cleaned:
        raise ValueError("Invalid .tlog filename.")
    return cleaned


class TlogRecorder:
    """Thread-safe bounded MAVLink .tlog recorder preserving exact wire bytes."""

    def __init__(self, log_dir: Path, max_bytes: int = 16 * 1024 * 1024) -> None:
        self._log_dir = log_dir
        self._log_dir.mkdir(parents=True, exist_ok=True)
        self._max_bytes = max_bytes
        self._lock = threading.Lock()
        self._fh: Optional[Any] = None
        self._active_path: Optional[Path] = None
        self._start_ms: int = 0
        self._packet_count: int = 0
        self._bytes_written: int = 0
        self._msg_counts: dict[str, int] = {}

    @property
    def is_recording(self) -> bool:
        with self._lock:
            return self._fh is not None

    @property
    def active_filename(self) -> Optional[str]:
        with self._lock:
            return self._active_path.name if self._active_path is not None else None

    def start(self, label: str = "flight") -> str:
        with self._lock:
            if self._fh is not None:
                return self._active_path.name if self._active_path else ""
            safe_label = "".join(c for c in label if c.isalnum() or c in ("-", "_"))[:24] or "flight"
            ts_ms = int(time.time() * 1000)
            fname = f"{safe_label}_{ts_ms}.tlog"
            fpath = self._log_dir / fname
            self._fh = open(fpath, "wb")
            self._active_path = fpath
            self._start_ms = ts_ms
            self._packet_count = 0
            self._bytes_written = 0
            self._msg_counts = {}
            return fname

    def write_frame(self, raw_frame: bytes, timestamp_us: Optional[int] = None, msg_type: str = "RAW") -> bool:
        with self._lock:
            if self._fh is None or not raw_frame:
                return False
            rec_len = _TS_LEN + len(raw_frame)
            if self._bytes_written + rec_len > self._max_bytes:
                return False
            ts_us = timestamp_us if timestamp_us is not None else int(time.time() * 1_000_000)
            self._fh.write(struct.pack(_TS_FMT, max(0, int(ts_us))))
            self._fh.write(raw_frame)
            self._packet_count += 1
            self._bytes_written += rec_len
            self._msg_counts[msg_type] = self._msg_counts.get(msg_type, 0) + 1
            return True

    def stop(self) -> Optional[dict[str, Any]]:
        with self._lock:
            if self._fh is None or self._active_path is None:
                return None
            fpath = self._active_path
            try:
                self._fh.flush()
                self._fh.close()
            finally:
                self._fh = None
                self._active_path = None

            meta = {
                "filename": fpath.name,
                "start_ms": self._start_ms,
                "end_ms": int(time.time() * 1000),
                "packet_count": self._packet_count,
                "bytes_written": self._bytes_written,
                "msg_counts": dict(self._msg_counts),
            }
            meta_path = fpath.with_suffix(".tlog.meta.json")
            meta_path.write_text(json.dumps(meta, indent=2), encoding="utf-8")
            return meta

    def list_logs(self) -> list[dict[str, Any]]:
        items: list[dict[str, Any]] = []
        if not self._log_dir.exists():
            return items
        for fpath in sorted(self._log_dir.glob("*.tlog"), reverse=True):
            meta_path = fpath.with_suffix(".tlog.meta.json")
            if meta_path.is_file():
                try:
                    items.append(json.loads(meta_path.read_text(encoding="utf-8")))
                    continue
                except Exception:
                    pass
            items.append(
                {
                    "filename": fpath.name,
                    "bytes_written": fpath.stat().st_size,
                    "packet_count": None,
                    "msg_counts": {},
                }
            )
        return items

    def get_log_path(self, filename: str) -> Path:
        safe = _safe_filename(filename)
        fpath = (self._log_dir / safe).resolve()
        if fpath.parent != self._log_dir.resolve() or not fpath.is_file():
            raise FileNotFoundError(f"Log '{safe}' not found.")
        return fpath


def parse_tlog_file(path: Path, max_records: int = _MAX_REPLAY_RECORDS) -> tuple[list[TlogRecord], dict[str, int]]:
    """
    Parse a binary .tlog file tolerantly (never crashes on empty, truncated,
    corrupted, missing-timestamp, or duplicate-timestamp entries).
    """
    stats = {
        "valid_packets": 0,
        "truncated_entries": 0,
        "corrupted_entries": 0,
        "duplicate_timestamps": 0,
    }
    records: list[TlogRecord] = []
    if not path.is_file():
        return records, stats

    raw = path.read_bytes()
    n = len(raw)
    pos = 0
    codec = MavlinkV2Codec()
    last_ts: Optional[int] = None

    while pos < n and len(records) < max_records:
        if pos + _TS_LEN >= n:
            stats["truncated_entries"] += 1
            break
        ts_us = struct.unpack_from(_TS_FMT, raw, pos)[0]
        pos += _TS_LEN

        # Locate MAVLink v2 STX byte cleanly (resync if stream corrupted)
        stx_pos = raw.find(bytes([_STX_V2]), pos)
        if stx_pos == -1:
            stats["corrupted_entries"] += 1
            break
        if stx_pos != pos:
            stats["corrupted_entries"] += 1
            pos = stx_pos

        if pos + 12 > n:
            stats["truncated_entries"] += 1
            break
        payload_len = raw[pos + 1]
        incompat = raw[pos + 2]
        sig_len = 13 if (incompat & 0x01) else 0
        frame_len = 10 + payload_len + 2 + sig_len
        if pos + frame_len > n:
            stats["truncated_entries"] += 1
            break

        frame = raw[pos : pos + frame_len]
        pos += frame_len

        codec.reset_parser()
        parsed = codec.parse_bytes(frame)
        if not parsed:
            stats["corrupted_entries"] += 1
            continue
        msg = parsed[0]
        if last_ts is not None and ts_us == last_ts:
            stats["duplicate_timestamps"] += 1
        last_ts = ts_us

        fields = {
            k: (v.decode("utf-8", errors="replace").rstrip("\x00") if isinstance(v, (bytes, bytearray)) else v)
            for k, v in msg.to_dict().items()
            if k != "mavpackettype"
        }
        records.append(
            TlogRecord(
                timestamp_us=int(ts_us),
                msgid=int(msg.get_msgId()),
                msg_type=str(msg.get_type()),
                raw_frame=frame,
                fields=fields,
            )
        )
        stats["valid_packets"] += 1

    return records, stats


class TlogReplaySession:
    """Strictly read-only replay session isolated from live autopilot transport."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._filename: Optional[str] = None
        self._records: list[TlogRecord] = []
        self._parse_stats: dict[str, int] = {}
        self._index: int = 0
        self._state: str = "IDLE"  # IDLE | PLAYING | PAUSED | ENDED
        self._playback_speed: float = 1.0
        self.read_only: bool = True

    def open(self, path: Path) -> dict[str, Any]:
        records, stats = parse_tlog_file(path)
        with self._lock:
            self._filename = path.name
            self._records = records
            self._parse_stats = stats
            self._index = 0
            self._playback_speed = 1.0
            self._state = "PAUSED" if records else "ENDED"
            return self._status_locked()

    def control(
        self,
        action: str,
        index: Optional[int] = None,
        step_count: int = 1,
        speed: Optional[float] = None,
    ) -> dict[str, Any]:
        with self._lock:
            if action == "stop":
                self._filename = None
                self._records = []
                self._parse_stats = {}
                self._index = 0
                self._playback_speed = 1.0
                self._state = "IDLE"
            elif action == "play" or action == "resume":
                if self._records and self._index < len(self._records):
                    self._state = "PLAYING"
                else:
                    self._state = "ENDED"
            elif action == "pause":
                if self._state == "PLAYING":
                    self._state = "PAUSED"
            elif action == "reset":
                self._index = 0
                self._state = "PAUSED" if self._records else "ENDED"
            elif action == "seek":
                if self._records and index is not None:
                    self._index = max(0, min(int(index), len(self._records) - 1))
                    self._state = "PAUSED"
            elif action == "step":
                if self._records:
                    self._index = min(len(self._records) - 1, self._index + max(1, int(step_count)))
                    if self._index >= len(self._records) - 1:
                        self._state = "ENDED"
            elif action == "speed":
                if speed is None or not (0.25 <= float(speed) <= 8.0):
                    raise ValueError("Playback speed must be within [0.25, 8.0].")
                self._playback_speed = float(speed)
            else:
                raise ValueError(f"Unsupported replay action '{action}'")
            return self._status_locked()

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> dict[str, Any]:
        cur = None
        total = len(self._records)
        duration_ms = 0
        progress = 0.0
        if total >= 2:
            duration_ms = max(0, int((self._records[-1].timestamp_us - self._records[0].timestamp_us) // 1000))
        if total > 0 and 0 <= self._index < total:
            rec = self._records[self._index]
            progress = round(self._index / max(1, total - 1), 4) if total > 1 else 1.0
            cur = {
                "timestamp_us": rec.timestamp_us,
                "msgid": rec.msgid,
                "msg_type": rec.msg_type,
                "fields": rec.fields,
            }
        return {
            "read_only": True,
            "isolated_from_live_tx": True,
            "state": self._state,
            "filename": self._filename,
            "index": self._index,
            "total_records": total,
            "duration_ms": duration_ms,
            "progress": progress,
            "playback_speed": self._playback_speed,
            "parse_stats": dict(self._parse_stats),
            "current_record": cur,
        }
