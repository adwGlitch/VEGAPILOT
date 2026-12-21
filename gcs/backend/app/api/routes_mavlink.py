"""Phase 6 MAVLink v2 status, atomic mission upload/readback, and .tlog record/replay API."""

from __future__ import annotations

import time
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


class TlogStartRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    label: str = Field(default="flight", min_length=1, max_length=24)


class TlogReplayOpenRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    filename: str = Field(min_length=5, max_length=128)


class TlogReplayControlRequest(BaseModel):
    model_config = ConfigDict(extra="forbid")
    action: Literal["play", "pause", "resume", "seek", "step", "reset", "stop"]
    index: Optional[int] = Field(default=None, ge=0)
    step_count: int = Field(default=1, ge=1, le=500)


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


def _record_raw_frames(recorder: TlogRecorder, frames: list[bytes]) -> None:
    if not recorder.is_recording or not frames:
        return
    now_us = int(time.time() * 1_000_000)
    for raw in frames:
        recorder.write_frame(raw, timestamp_us=now_us, msg_type="MAV2")


@router.get("/mavlink/status")
async def get_mavlink_status(
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> dict[str, Any]:
    transport = _get_sil_mav_transport(service)
    recorder = _get_tlog_recorder(request)
    if transport is None:
        return {
            "available": False,
            "link_state": "UNAVAILABLE",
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
    codec = MavlinkV2Codec()
    hb = codec.encode_heartbeat()
    written = transport.write_bytes(hb)
    handled = transport.poll_firmware(8)
    _record_raw_frames(recorder, [hb])
    tx_chunk = transport.read_bytes(2048)
    if tx_chunk:
        _record_raw_frames(recorder, [tx_chunk])
    return {
        "sent_bytes": written,
        "frames_handled": handled,
        "stats": transport.get_stats(),
    }


@router.post("/mavlink/missions/{mission_id}/upload")
async def upload_mission_mavlink(
    mission_id: str,
    request: Request,
    service: GcsService = Depends(get_gcs_service),
) -> Any:
    record = service.get_mission(mission_id)
    transport = _require_running_transport(service)
    recorder = _get_tlog_recorder(request)
    codec = MavlinkV2Codec()
    raw_frames: list[bytes] = []

    res = upload_mission_via_mavlink(
        transport,
        codec,
        record.waypoints,
        raw_log=raw_frames,
        verify_readback=True,
    )
    _record_raw_frames(recorder, raw_frames)

    body = {
        "mission_id": mission_id,
        "supported": True,
        "accepted": res.accepted,
        "ack_code": res.ack_code,
        "ack_name": res.ack_name,
        "uploaded_count": res.uploaded_count,
        "readback_verified": res.readback_verified,
        "readback_waypoints": res.readback_waypoints,
        "diff_notes": res.diff_notes,
        "firmware_execution_activated": False,
        "note": "Mission acceptance/storage is strictly separate from execution authorization.",
    }
    await service.record_and_broadcast_event(
        severity="INFO" if res.accepted else "WARN",
        category="MISSION",
        message=(
            f"MAVLink v2 upload for '{record.name}' ({mission_id}): "
            f"{res.ack_name} (readback_verified={res.readback_verified})."
        ),
        details={"mission_id": mission_id, "ack_code": res.ack_code, "ack_name": res.ack_name},
    )
    if not res.accepted:
        return JSONResponse(status_code=422, content=body)
    return body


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
        return replay.control(payload.action, index=payload.index, step_count=payload.step_count)
    except ValueError as exc:
        raise GcsApiError(422, "INVALID_REPLAY_ACTION", str(exc)) from exc


@router.get("/logs/tlog/replay/status")
async def get_tlog_replay_status(request: Request) -> dict[str, Any]:
    return _get_tlog_replay(request).get_status()
