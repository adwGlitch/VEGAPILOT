"""GCS-side MAVLink v2 mission upload and readback verification coordinator."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Optional, Sequence

from .mavlink_codec import MavlinkV2Codec
from .transport import MavlinkTransport

MAV_MISSION_ACK_NAMES: dict[int, str] = {
    0: "MAV_MISSION_ACCEPTED",
    1: "MAV_MISSION_ERROR",
    2: "MAV_MISSION_UNSUPPORTED_FRAME",
    3: "MAV_MISSION_UNSUPPORTED",
    4: "MAV_MISSION_NO_SPACE",
    5: "MAV_MISSION_INVALID",
    6: "MAV_MISSION_INVALID_PARAM1",
    7: "MAV_MISSION_INVALID_PARAM2",
    9: "MAV_MISSION_INVALID_PARAM4",
    10: "MAV_MISSION_INVALID_PARAM5_X",
    11: "MAV_MISSION_INVALID_PARAM6_Y",
    12: "MAV_MISSION_INVALID_PARAM7",
    13: "MAV_MISSION_INVALID_SEQUENCE",
    14: "MAV_MISSION_DENIED",
    15: "MAV_MISSION_OPERATION_CANCELLED",
}


@dataclass
class MissionUploadResult:
    accepted: bool
    ack_code: int
    ack_name: str
    uploaded_count: int
    readback_verified: bool
    readback_waypoints: list[dict[str, Any]] = field(default_factory=list)
    diff_notes: list[str] = field(default_factory=list)


def _drain_matching(
    transport: MavlinkTransport,
    codec: MavlinkV2Codec,
    raw_frames: Optional[list[bytes]] = None,
    max_iters: int = 8,
) -> list[Any]:
    msgs: list[Any] = []
    for _ in range(max_iters):
        transport.poll_firmware(16)
        chunk = transport.read_bytes(2048)
        if not chunk:
            break
        if raw_frames is not None:
            raw_frames.append(chunk)
        msgs.extend(codec.parse_bytes(chunk))
    return msgs


def upload_mission_via_mavlink(
    transport: MavlinkTransport,
    codec: MavlinkV2Codec,
    waypoints: Sequence[Any],
    *,
    raw_log: Optional[list[bytes]] = None,
    verify_readback: bool = True,
) -> MissionUploadResult:
    """Execute full MAVLink v2 MISSION_COUNT -> REQUEST_INT -> ITEM_INT -> ACK."""
    # Flush any old queued TX telemetry frames before starting transaction
    _drain_matching(transport, codec, raw_log, max_iters=4)

    count_pkt = codec.encode_mission_count(len(waypoints))
    if raw_log is not None:
        raw_log.append(count_pkt)
    transport.write_bytes(count_pkt)

    ack_code: Optional[int] = None
    sent_seqs: set[int] = set()

    for _ in range(len(waypoints) + 8):
        msgs = _drain_matching(transport, codec, raw_log, max_iters=4)
        for msg in msgs:
            mtype = msg.get_type()
            if mtype == "MISSION_REQUEST_INT":
                seq = int(msg.seq)
                if 0 <= seq < len(waypoints) and seq not in sent_seqs:
                    wp = waypoints[seq]
                    item_pkt = codec.encode_mission_item_int(
                        seq=seq,
                        lat_deg=float(wp.lat_deg),
                        lon_deg=float(wp.lon_deg),
                        rel_alt_m=float(wp.rel_alt_m),
                        acceptance_radius_m=float(wp.acceptance_radius_m),
                        max_speed_mps=float(wp.max_speed_mps),
                        dwell_ms=int(wp.dwell_ms),
                    )
                    if raw_log is not None:
                        raw_log.append(item_pkt)
                    transport.write_bytes(item_pkt)
                    sent_seqs.add(seq)
            elif mtype == "MISSION_ACK":
                ack_code = int(msg.type)
                break
        if ack_code is not None:
            break

    if ack_code is None:
        return MissionUploadResult(
            accepted=False,
            ack_code=1,
            ack_name="MAV_MISSION_TIMEOUT",
            uploaded_count=len(waypoints),
            readback_verified=False,
            diff_notes=["No MISSION_ACK received from firmware within transaction steps."],
        )

    accepted = ack_code == 0
    ack_name = MAV_MISSION_ACK_NAMES.get(ack_code, f"UNKNOWN_{ack_code}")
    if not accepted or not verify_readback:
        return MissionUploadResult(
            accepted=accepted,
            ack_code=ack_code,
            ack_name=ack_name,
            uploaded_count=len(waypoints),
            readback_verified=False,
        )

    rb_wps = readback_mission_via_mavlink(transport, codec, raw_log=raw_log)
    diffs: list[str] = []
    if len(rb_wps) != len(waypoints):
        diffs.append(f"Count mismatch: uploaded={len(waypoints)}, readback={len(rb_wps)}")
    else:
        for i, (orig, rb) in enumerate(zip(waypoints, rb_wps)):
            if abs(float(orig.lat_deg) - rb["lat_deg"]) > 1e-6:
                diffs.append(f"WP{i} lat mismatch")
            if abs(float(orig.lon_deg) - rb["lon_deg"]) > 1e-6:
                diffs.append(f"WP{i} lon mismatch")
            if abs(float(orig.rel_alt_m) - rb["rel_alt_m"]) > 0.05:
                diffs.append(f"WP{i} alt mismatch")
            if abs(float(orig.acceptance_radius_m) - rb["acceptance_radius_m"]) > 0.05:
                diffs.append(f"WP{i} radius mismatch")
            if abs(int(orig.dwell_ms) - rb["dwell_ms"]) > 5:
                diffs.append(f"WP{i} dwell mismatch")

    return MissionUploadResult(
        accepted=True,
        ack_code=ack_code,
        ack_name=ack_name,
        uploaded_count=len(waypoints),
        readback_verified=(len(diffs) == 0),
        readback_waypoints=rb_wps,
        diff_notes=diffs,
    )


def readback_mission_via_mavlink(
    transport: MavlinkTransport,
    codec: MavlinkV2Codec,
    *,
    raw_log: Optional[list[bytes]] = None,
) -> list[dict[str, Any]]:
    """Read back stored mission from C99 firmware via MISSION_REQUEST_LIST."""
    rlist = codec.encode_mission_request_list()
    if raw_log is not None:
        raw_log.append(rlist)
    transport.write_bytes(rlist)

    count: Optional[int] = None
    for _ in range(4):
        msgs = _drain_matching(transport, codec, raw_log, max_iters=3)
        for msg in msgs:
            if msg.get_type() == "MISSION_COUNT":
                count = int(msg.count)
                break
        if count is not None:
            break

    if count is None or count == 0:
        return []

    items: list[dict[str, Any]] = []
    for seq in range(count):
        req = codec.encode_mission_request_int(seq)
        if raw_log is not None:
            raw_log.append(req)
        transport.write_bytes(req)
        got = None
        for _ in range(4):
            msgs = _drain_matching(transport, codec, raw_log, max_iters=3)
            for msg in msgs:
                if msg.get_type() == "MISSION_ITEM_INT" and int(msg.seq) == seq:
                    got = msg
                    break
            if got is not None:
                break
        if got is None:
            break
        items.append(
            {
                "seq": int(got.seq),
                "lat_deg": round(float(got.x) * 1e-7, 7),
                "lon_deg": round(float(got.y) * 1e-7, 7),
                "rel_alt_m": round(float(got.z), 3),
                "acceptance_radius_m": round(float(got.param2), 3),
                "max_speed_mps": round(float(got.param3), 3),
                "dwell_ms": int(round(float(got.param1) * 1000.0)),
            }
        )
    return items
