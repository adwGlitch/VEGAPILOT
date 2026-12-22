"""Transport-independent MAVLink v2 codec built on pymavlink (MIT)."""

from __future__ import annotations

from typing import Any

from pymavlink.dialects.v20 import common as mavlink2


class MavlinkV2Codec:
    """Thin GCS-side MAVLink v2 packet encoder and streaming byte parser."""

    def __init__(self, sysid: int = 255, compid: int = 190) -> None:
        self._sysid = sysid
        self._compid = compid
        self._mav = mavlink2.MAVLink(None, srcSystem=sysid, srcComponent=compid)
        self._mav.robust_parsing = True
        self._parser_mav = mavlink2.MAVLink(None, srcSystem=sysid, srcComponent=compid)
        self._parser_mav.robust_parsing = True
        self.crc_errors = 0
        self.unknown_frames = 0

    def reset_parser(self) -> None:
        self._parser_mav = mavlink2.MAVLink(None, srcSystem=self._sysid, srcComponent=self._compid)
        self._parser_mav.robust_parsing = True

    def parse_bytes(self, data: bytes) -> list[Any]:
        """Parse an arbitrary byte chunk into valid MAVLink v2 messages."""
        msgs: list[Any] = []
        for b in data:
            try:
                msg = self._parser_mav.parse_char(bytes([b]))
            except mavlink2.MAVError:
                self.crc_errors += 1
                continue
            if msg is None:
                continue
            if msg.get_type() == "BAD_DATA":
                self.crc_errors += 1
                continue
            if msg.get_msgId() < 0:
                self.unknown_frames += 1
                continue
            msgs.append(msg)
        return msgs

    def encode_heartbeat(self) -> bytes:
        msg = self._mav.heartbeat_encode(
            type=mavlink2.MAV_TYPE_GCS,
            autopilot=mavlink2.MAV_AUTOPILOT_INVALID,
            base_mode=0,
            custom_mode=0,
            system_status=mavlink2.MAV_STATE_ACTIVE,
        )
        return bytes(msg.pack(self._mav))

    def encode_mission_count(
        self, count: int, target_sys: int = 1, target_comp: int = 1
    ) -> bytes:
        msg = self._mav.mission_count_encode(
            target_system=target_sys,
            target_component=target_comp,
            count=count,
            mission_type=mavlink2.MAV_MISSION_TYPE_MISSION,
        )
        return bytes(msg.pack(self._mav))

    def encode_mission_request_list(
        self, target_sys: int = 1, target_comp: int = 1
    ) -> bytes:
        msg = self._mav.mission_request_list_encode(
            target_system=target_sys,
            target_component=target_comp,
            mission_type=mavlink2.MAV_MISSION_TYPE_MISSION,
        )
        return bytes(msg.pack(self._mav))

    def encode_mission_request_int(
        self, seq: int, target_sys: int = 1, target_comp: int = 1
    ) -> bytes:
        msg = self._mav.mission_request_int_encode(
            target_system=target_sys,
            target_component=target_comp,
            seq=seq,
            mission_type=mavlink2.MAV_MISSION_TYPE_MISSION,
        )
        return bytes(msg.pack(self._mav))

    def encode_mission_item_int(
        self,
        *,
        seq: int,
        lat_deg: float,
        lon_deg: float,
        rel_alt_m: float,
        acceptance_radius_m: float,
        max_speed_mps: float,
        dwell_ms: int,
        target_sys: int = 1,
        target_comp: int = 1,
    ) -> bytes:
        msg = self._mav.mission_item_int_encode(
            target_system=target_sys,
            target_component=target_comp,
            seq=seq,
            frame=mavlink2.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            command=mavlink2.MAV_CMD_NAV_WAYPOINT,
            current=1 if seq == 0 else 0,
            autocontinue=1,
            param1=float(dwell_ms) * 1e-3,
            param2=float(acceptance_radius_m),
            param3=float(max_speed_mps),
            param4=0.0,
            x=int(round(lat_deg * 1e7)),
            y=int(round(lon_deg * 1e7)),
            z=float(rel_alt_m),
            mission_type=mavlink2.MAV_MISSION_TYPE_MISSION,
        )
        return bytes(msg.pack(self._mav))

    def encode_command_long(
        self,
        command: int,
        params: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        target_sys: int = 1,
        target_comp: int = 1,
    ) -> bytes:
        padded = list(params[:7]) + [0.0] * max(0, 7 - len(params))
        msg = self._mav.command_long_encode(
            target_system=target_sys,
            target_component=target_comp,
            command=command,
            confirmation=0,
            param1=padded[0],
            param2=padded[1],
            param3=padded[2],
            param4=padded[3],
            param5=padded[4],
            param6=padded[5],
            param7=padded[6],
        )
        return bytes(msg.pack(self._mav))
