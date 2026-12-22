"""Phase 6/6.1 MAVLink v2 status, atomic mission upload transactions, and .tlog record/replay API."""

from __future__ import annotations

import asyncio
import collections
import threading
import time
import uuid
from typing import Any, Literal, Optional

from fastapi import APIRouter, Depends, Request
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, ConfigDict, Field

from gcs.communication.mavlink_codec import MavlinkV2Codec
from gcs.communication.mission_transfer import (
    readback_mission_via_mavlink,
    upload_mission_via_mavlink,
)
from gcs.communication.transport import SilMavlinkTransport

from ..core.config import SETTINGS
from ..services.gcs_service import GcsApiError, GcsService
from ..services.logging.tlog import TlogRecorder, TlogReplaySession
from . import get_gcs_service

router = APIRouter(tags=["mavlink-phase6"])

_MAX_TX_HISTORY = 50
_TERMINAL_TX_STATES = frozenset(
    {"FIRMWARE_ACCEPTED", "READBACK_VERIFIED", "FIRMWARE_REJECTED", "TIMEOUT", "ABORTED"}
)


class MissionUploadRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    idempotency_key: Optional[str] = Field(default=None, min_length=1, max_length=64)
    verify_readback: bool = True


class TlogStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    label: str = Field(default="flight", min_length=1, max_length=24)


class TlogReplayOpenRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    filename: str = Field(min_length=5, max_length=128)


class TlogReplayControlRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    action: Literal["play", "pause", "resume", "seek", "step", "reset", "stop", "speed"]
    index: Optional[int] = Field(default=None, ge=0)
    step_count: int = Field(default=1, ge=1, le=500)
    speed: Optional[float] = Field(default=None, ge=0.25, le=8.0)


class MissionTransactionStore:
    """Thread-safe bounded in-memory store for MAVLink v2 mission upload transactions."""

    def __init__(self, max_entries: int = _MAX_TX_HISTORY) -> None:
        self._lock = threading.Lock()
        self._max_entries = max_entries
        self._order: collections.deque[str] = collections.deque()
        self._records: dict[str, dict[str, Any]] = {}
        self._idempotency: dict[str, str] = {}
        self._active_tx_id: Optional[str] = None
        self._last_hb_sent_ms: Optional[int] = None

    def mark_hb_sent(self) -> None:
        with self._lock:
            self._last_hb_sent_ms = int(time.time() * 1000)

    def get_hb_age_ms(self) -> Optional[int]:
        with self._lock:
            if self._last_hb_sent_ms is None:
                return None
            return max(0, int(time.time() * 1000) - self._last_hb_sent_ms)

    @property
    def active_tx_id(self) -> Optional[str]:
        with self._lock:
            return self._active_tx_id

    def begin(
        self,
        mission_id: str,
        mission_name: str,
        waypoint_count: int,
        idempotency_key: Optional[str] = None,
    ) -> tuple[dict[str, Any], bool]:
        """Returns (record, is_duplicate)."""
        with self._lock:
            if idempotency_key and idempotency_key in self._idempotency:
                existing_id = self._idempotency[idempotency_key]
                existing = self._records.get(existing_id)
                if existing is not None:
                    return dict(existing), True

            if self._active_tx_id is not None:
                raise GcsApiError(
                    409,
                    "UPLOAD_IN_PROGRESS",
                    f"Another mission upload transaction ({self._active_tx_id}) is currently active.",
                )

            now_ms = int(time.time() * 1000)
            tx_id = f"tx-{uuid.uuid4().hex[:12]}"
            rec: dict[str, Any] = {
                "transaction_id": tx_id,
                "mission_id": mission_id,
                "mission_name": mission_name,
                "idempotency_key": idempotency_key,
                "status": "UPLOAD_REQUESTED",
                "supported": True,
                "accepted": False,
                "ack_code": None,
                "ack_name": "PENDING",
                "uploaded_count": waypoint_count,
                "readback_verified": False,
                "readback_waypoints": [],
                "diff_notes": [],
                "firmware_execution_activated": False,
                "note": "Mission acceptance/storage is strictly separate from execution authorization.",
                "created_ms": now_ms,
                "updated_ms": now_ms,
                "steps": ["UPLOAD_REQUESTED"],
            }
            self._records[tx_id] = rec
            self._order.append(tx_id)
            if idempotency_key:
                self._idempotency[idempotency_key] = tx_id
            self._active_tx_id = tx_id
            while len(self._order) > self._max_entries:
                evicted = self._order.popleft()
                old = self._records.pop(evicted, None)
                if old and old.get("idempotency_key"):
                    self._idempotency.pop(old["idempotency_key"], None)
            return dict(rec), False

    def complete(self, tx_id: str, updates: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            rec = self._records[tx_id]
            rec.update(updates)
            rec["updated_ms"] = int(time.time() * 1000)
            steps = list(rec.get("steps", []))
            for st in ("UPLOADING", rec["status"]):
                if st not in steps:
                    steps.append(st)
            rec["steps"] = steps
            if self._active_tx_id == tx_id:
                self._active_tx_id = None
            return dict(rec)

    def cancel(self, tx_id: str) -> dict[str, Any]:
        with self._lock:
            rec = self._records.get(tx_id)
            if rec is None:
                raise GcsApiError(404, "TRANSACTION_NOT_FOUND", f"Upload transaction '{tx_id}' not found.")
            if rec["status"] in _TERMINAL_TX_STATES:
                raise GcsApiError(
                    409,
                    "TRANSACTION_ALREADY_TERMINAL",
                    f"Transaction '{tx_id}' is already in terminal state '{rec['status']}'.",
                )
            rec["status"] = "ABORTED"
            rec["accepted"] = False
            rec["ack_name"] = "MAV_MISSION_OPERATION_CANCELLED"
            rec["updated_ms"] = int(time.time() * 1000)
            rec["note"] = "Upload transaction cancelled by operator before completion."
            if self._active_tx_id == tx_id:
                self._active_tx_id = None
            return dict(rec)

    def get(self, tx_id: str) -> dict[str, Any]:
        with self._lock:
            rec = self._records.get(tx_id)
            if rec is None:
                raise GcsApiError(
                    404,
                    "TRANSACTION_NOT_FOUND",
                    f"Upload transaction '{tx_id}' not found (may have expired or backend restarted).",
                )
            return dict(rec)

    def list_recent(self) -> list[dict[str, Any]]:
        with self._lock:
            return [dict(self._records[tid]) for tid in reversed(self._order) if tid in self._records]


def _get_tx_store(request: Request) -> MissionTransactionStore:
    store: Optional[MissionTransactionStore] = getattr(request.app.state, "mav_tx_store", None)
    if store is None:
        store = MissionTransactionStore()
        request.app.state.mav_tx_store = store
    return store


def _get_tlog_recorder(request: Request) -> TlogRecorder:
    rec: Optional[TlogRecorder] = getattr(request.app.state, "tlog_recorder", None)
    if rec is None:
        rec = TlogRecorder(SETTINGS.repo_root / "gcs" / "backend" / "tlogs")
        request.app.state.tlog_recorder = rec
    return rec


def _get_tlog_replay(request: Request) -> TlogReplaySession:
    rep: Optional[TlogReplaySession] = getattr(request.app.state, "tlog_replay", None)
    if rep is None:
        rep = TlogReplaySession()
        request.app.state.tlog_replay = rep
    return rep


def _get_sil_mav_transport(service: GcsService) -> Optional[SilMavlinkTransport]:
    bridge = getattr(service.sil_runtime, "_bridge", None)
    if bridge is None:
        return None
    c_lib = getattr(bridge, "_lib", None)
    if c_lib is None or not hasattr(c_lib, "vp_ap_sil_mav_get_stats"):
        return None
    return SilMavlinkTransport(c_lib)


def _require_running_transport(service: GcsService) -> SilMavlinkTransport:
    transport = _get_sil_mav_transport(service)
    if transport is None:
        raise GcsApiError(503, "MAVLINK_UNAVAILABLE", "vegapilot_autopilot_sil.dll MAVLink ABI not loaded.")
    status = getattr(service.sil_runtime, "status", "STOPPED")
    if status == "STOPPED" or status == "ERROR":
        raise GcsApiError(409, "SIMULATION_STOPPED", "Start simulation before executing MAVLink transactions.")
    return transport


def _split_mavlink_v2_frames(raw_chunk: bytes) -> list[bytes]:
    """P62-GCS-02: Split raw byte chunks into individual MAVLink v2 frames.

    Preserves exact frame bytes (including 13-byte signatures when IFLAG_SIGNED
    is set) and drops incomplete trailing fragments so one timestamp prefix is
    always written per complete frame.
    """
    frames: list[bytes] = []
    i = 0
    n = len(raw_chunk)
    while i < n:
        if raw_chunk[i] != 0xFD:
            i += 1
            continue
        if i + 12 > n:
            break
        payload_len = raw_chunk[i + 1]
        incompat_flags = raw_chunk[i + 2]
        sig_len = 13 if (incompat_flags & 0x01) != 0 else 0
        frame_len = 12 + payload_len + sig_len
        if i + frame_len > n:
            break
        frames.append(raw_chunk[i : i + frame_len])
        i += frame_len
    return frames


def _record_raw_frames(recorder: TlogRecorder, frames: list[bytes]) -> None:
    if not recorder.is_recording or not frames:
        return
    now_us = int(time.time() * 1_000_000)
    for raw in frames:
        for single in _split_mavlink_v2_frames(raw):
            recorder.write_frame(single, timestamp_us=now_us, msg_type="MAV2")


@router.get("/mavlink/status")
async def get_mavlink_status(
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    transport = _get_sil_mav_transport(service)
    recorder = _get_tlog_recorder(request)
    store = _get_tx_store(request)
    if transport is None:
        return {
            "available": False,
            "link_state": "UNAVAILABLE",
            "heartbeat_age_ms": None,
            "active_upload_transaction_id": store.active_tx_id,
            "tlog_recording": recorder.is_recording,
            "tlog_filename": recorder.active_filename,
        }
    stats = transport.get_stats()
    return {
        "available": True,
        "protocol_version": 2,
        "dialect": "common (subset, 18 messages, verified pymavlink 2.4.50)",
        "signed_packet_policy": "UNSIGNED_LOCAL_LINK_DROP_SIGNED",
        **stats,
        "heartbeat_age_ms": store.get_hb_age_ms(),
        "active_upload_transaction_id": store.active_tx_id,
        "tlog_recording": recorder.is_recording,
        "tlog_filename": recorder.active_filename,
    }


@router.post("/mavlink/heartbeat")
async def send_mavlink_heartbeat(
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    transport = _require_running_transport(service)
    recorder = _get_tlog_recorder(request)
    store = _get_tx_store(request)
    codec = MavlinkV2Codec()
    hb = codec.encode_heartbeat()
    written = transport.write_bytes(hb)
    handled = transport.poll_firmware(8)
    store.mark_hb_sent()
    _record_raw_frames(recorder, [hb])
    tx_chunk = transport.read_bytes(2048)
    if tx_chunk:
        _record_raw_frames(recorder, [tx_chunk])
    return {
        "sent_bytes": written,
        "frames_handled": handled,
        "heartbeat_age_ms": store.get_hb_age_ms(),
        "stats": transport.get_stats(),
    }


@router.post("/mavlink/missions/{mission_id}/upload")
async def upload_mission_mavlink(
    mission_id: str,
    request: Request,
    payload: Optional[MissionUploadRequest] = None,
    service: GcsService = Depends(get_gcs_service),
) -> Any:
    record = service.get_mission(mission_id)
    transport = _require_running_transport(service)

    # P62-GCS-01: Server-side pre-upload safety gate (defense-in-depth; firmware still enforces).
    sim_status = getattr(service.sil_runtime, "status", "STOPPED")
    if sim_status == "PAUSED":
        raise GcsApiError(409, "SIMULATION_PAUSED", "Cannot upload mission while simulation is PAUSED.")
    if hasattr(service.sil_runtime, "get_telemetry"):
        telem = service.sil_runtime.get_telemetry()
        arm_st = getattr(getattr(telem, "failsafe", None), "arm_state", None)
        if arm_st is None and hasattr(telem, "arm_state"):
            arm_st = getattr(telem, "arm_state", None)
        mode_name = getattr(telem, "flight_mode", None)
        if arm_st in ("ARMED", "FAILSAFE_ACTIVE", "EMERGENCY_STOP"):
            raise GcsApiError(
                409,
                "VEHICLE_STATE_BLOCKED",
                f"Mission upload blocked while vehicle is in {arm_st}.",
            )
        if mode_name in ("RETURN_TO_HOME", "LAND", "EMERGENCY_STOP"):
            raise GcsApiError(
                409,
                "VEHICLE_MODE_BLOCKED",
                f"Mission upload blocked while vehicle is in {mode_name}.",
            )
    if not record.validation.valid:
        raise GcsApiError(
            422,
            "MISSION_INVALID",
            "Mission failed validation and cannot be uploaded.",
        )

    recorder = _get_tlog_recorder(request)
    store = _get_tx_store(request)
    idem_key = payload.idempotency_key if payload is not None else request.headers.get("Idempotency-Key")
    verify_readback = payload.verify_readback if payload is not None else True

    tx_rec, is_dup = store.begin(
        mission_id=mission_id,
        mission_name=record.name,
        waypoint_count=len(record.waypoints),
        idempotency_key=idem_key,
    )
    if is_dup:
        status_code = 200 if tx_rec["accepted"] else 422
        return JSONResponse(status_code=status_code, content=tx_rec)

    tx_id = tx_rec["transaction_id"]
    codec = MavlinkV2Codec()
    raw_frames: list[bytes] = []

    try:
        # P62-GCS-04: Offload blocking SIL MAVLink transfer so FastAPI event loop stays responsive.
        res = await asyncio.to_thread(
            upload_mission_via_mavlink,
            transport,
            codec,
            record.waypoints,
            raw_log=raw_frames,
            verify_readback=verify_readback,
        )
    except Exception as exc:
        body = store.complete(
            tx_id,
            {
                "status": "ABORTED",
                "accepted": False,
                "ack_name": "MAV_MISSION_ERROR",
                "diff_notes": [f"Transfer exception: {exc}"],
            },
        )
        raise GcsApiError(500, "MISSION_TRANSFER_FAILED", str(exc)) from exc

    _record_raw_frames(recorder, raw_frames)

    if res.ack_name == "MAV_MISSION_TIMEOUT":
        tx_status = "TIMEOUT"
    elif not res.accepted:
        tx_status = "FIRMWARE_REJECTED"
    elif res.readback_verified:
        tx_status = "READBACK_VERIFIED"
    else:
        tx_status = "FIRMWARE_ACCEPTED"

    body = store.complete(
        tx_id,
        {
            "status": tx_status,
            "accepted": res.accepted,
            "ack_code": res.ack_code,
            "ack_name": res.ack_name,
            "uploaded_count": res.uploaded_count,
            "readback_verified": res.readback_verified,
            "readback_waypoints": res.readback_waypoints,
            "diff_notes": res.diff_notes,
            "firmware_execution_activated": False,
        },
    )
    await service.record_and_broadcast_event(
        severity="INFO" if res.accepted else "WARN",
        category="MISSION",
        message=(
            f"MAVLink v2 upload [{tx_id}] for '{record.name}' ({mission_id}): "
            f"{res.ack_name} (status={tx_status}, readback_verified={res.readback_verified})."
        ),
        details={
            "transaction_id": tx_id,
            "mission_id": mission_id,
            "status": tx_status,
            "ack_code": res.ack_code,
            "ack_name": res.ack_name,
        },
    )
    # P62-GCS-03: Broadcast authoritative mission upload state (execution never fabricated).
    if hasattr(service, "ws_manager") and hasattr(service.ws_manager, "broadcast_json"):
        await service.ws_manager.broadcast_json(
            {
                "type": "mission_status",
                "payload": {
                    "transaction_id": tx_id,
                    "mission_id": mission_id,
                    "status": tx_status,
                    "accepted": res.accepted,
                    "uploaded_count": res.uploaded_count,
                    "readback_verified": res.readback_verified,
                    "firmware_execution_activated": False,
                },
            }
        )
    if not res.accepted:
        return JSONResponse(status_code=422, content=body)
    return body


@router.get("/mavlink/missions/uploads")
async def list_mission_uploads(request: Request) -> dict[str, Any]:
    store = _get_tx_store(request)
    items = store.list_recent()
    return {
        "active_transaction_id": store.active_tx_id,
        "count": len(items),
        "transactions": items,
    }


@router.get("/mavlink/missions/uploads/{transaction_id}")
async def get_mission_upload_transaction(
    transaction_id: str,
    request: Request,
) -> dict[str, Any]:
    return _get_tx_store(request).get(transaction_id)


@router.post("/mavlink/missions/uploads/{transaction_id}/cancel")
async def cancel_mission_upload_transaction(
    transaction_id: str,
    request: Request,
) -> dict[str, Any]:
    return _get_tx_store(request).cancel(transaction_id)


@router.get("/mavlink/missions/readback")
async def readback_mission_mavlink(
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    transport = _require_running_transport(service)
    recorder = _get_tlog_recorder(request)
    codec = MavlinkV2Codec()
    raw_frames: list[bytes] = []
    wps = readback_mission_via_mavlink(transport, codec, raw_log=raw_frames)
    _record_raw_frames(recorder, raw_frames)
    return {
        "count": len(wps),
        "waypoints": wps,
        "stats": transport.get_stats(),
    }


@router.get("/logs/tlog")
async def list_tlogs(request: Request) -> dict[str, Any]:
    recorder = _get_tlog_recorder(request)
    return {
        "recording": recorder.is_recording,
        "active_filename": recorder.active_filename,
        "logs": recorder.list_logs(),
    }


@router.post("/logs/tlog/start")
async def start_tlog_recording(
    payload: TlogStartRequest,
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    recorder = _get_tlog_recorder(request)
    fname = recorder.start(payload.label)
    await service.record_and_broadcast_event(
        severity="INFO",
        category="SYSTEM",
        message=f"Started .tlog recording: {fname}",
    )
    return {"recording": True, "filename": fname}


@router.post("/logs/tlog/stop")
async def stop_tlog_recording(
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    recorder = _get_tlog_recorder(request)
    meta = recorder.stop()
    if meta is None:
        return {"recording": False, "meta": None}
    await service.record_and_broadcast_event(
        severity="INFO",
        category="SYSTEM",
        message=f"Stopped .tlog recording: {meta['filename']} ({meta['packet_count']} packets)",
    )
    return {"recording": False, "meta": meta}


@router.get("/logs/tlog/{filename}/download")
async def download_tlog(filename: str, request: Request) -> Any:
    recorder = _get_tlog_recorder(request)
    try:
        fpath = recorder.get_log_path(filename)
    except ValueError as exc:
        raise GcsApiError(400, "INVALID_FILENAME", str(exc)) from exc
    except FileNotFoundError as exc:
        raise GcsApiError(404, "TLOG_NOT_FOUND", str(exc)) from exc
    return FileResponse(path=str(fpath), filename=fpath.name, media_type="application/octet-stream")


@router.post("/logs/tlog/replay/open")
async def open_tlog_replay(
    payload: TlogReplayOpenRequest,
    request: Request,
) -> dict[str, Any]:
    recorder = _get_tlog_recorder(request)
    replay = _get_tlog_replay(request)
    try:
        fpath = recorder.get_log_path(payload.filename)
    except ValueError as exc:
        raise GcsApiError(400, "INVALID_FILENAME", str(exc)) from exc
    except FileNotFoundError as exc:
        raise GcsApiError(404, "TLOG_NOT_FOUND", str(exc)) from exc
    return replay.open(fpath)


@router.post("/logs/tlog/replay/control")
async def control_tlog_replay(
    payload: TlogReplayControlRequest,
    request: Request,
) -> dict[str, Any]:
    replay = _get_tlog_replay(request)
    try:
        return replay.control(
            payload.action,
            index=payload.index,
            step_count=payload.step_count,
            speed=payload.speed,
        )
    except ValueError as exc:
        raise GcsApiError(422, "INVALID_REPLAY_ACTION", str(exc)) from exc


@router.get("/logs/tlog/replay/status")
async def get_tlog_replay_status(request: Request) -> dict[str, Any]:
    return _get_tlog_replay(request).get_status()
