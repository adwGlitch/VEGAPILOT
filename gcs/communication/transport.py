"""Transport abstraction for MAVLink v2 byte streams (SIL DLL & loopback)."""

from __future__ import annotations

import ctypes
from typing import Protocol


class ApSilMavStats(ctypes.Structure):
    """Exact mirror of C struct vp_ap_sil_mav_stats_t."""

    _fields_ = [
        ("link_state", ctypes.c_uint8),
        ("gcs_heartbeat_seen", ctypes.c_uint8),
        ("mission_proto_state", ctypes.c_uint8),
        ("last_mission_ack", ctypes.c_uint8),
        ("has_committed_mission", ctypes.c_uint8),
        ("reserved", ctypes.c_uint8 * 3),
        ("committed_mission_id", ctypes.c_uint32),
        ("committed_waypoint_count", ctypes.c_uint32),
        ("last_gcs_hb_us", ctypes.c_uint32),
        ("rx_ring_used", ctypes.c_uint32),
        ("rx_ring_overflow", ctypes.c_uint32),
        ("tx_ring_used", ctypes.c_uint32),
        ("tx_ring_overflow", ctypes.c_uint32),
        ("rx_ok", ctypes.c_uint32),
        ("rx_crc_err", ctypes.c_uint32),
        ("rx_unknown_id", ctypes.c_uint32),
        ("rx_signed_dropped", ctypes.c_uint32),
        ("rx_seq_gaps", ctypes.c_uint32),
        ("tx_ok", ctypes.c_uint32),
        ("transfers_ok", ctypes.c_uint32),
        ("transfers_failed", ctypes.c_uint32),
        ("transfers_aborted", ctypes.c_uint32),
        ("transfers_timed_out", ctypes.c_uint32),
    ]


class MavlinkTransport(Protocol):
    def write_bytes(self, data: bytes) -> int: ...
    def read_bytes(self, max_len: int = 2048) -> bytes: ...
    def poll_firmware(self, max_frames: int = 16) -> int: ...


class SilMavlinkTransport:
    """MAVLink v2 byte-stream adapter bound to vegapilot_autopilot_sil.dll."""

    def __init__(self, c_lib: ctypes.CDLL) -> None:
        self._lib = c_lib
        self._lib.vp_ap_sil_mav_write_rx.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
        self._lib.vp_ap_sil_mav_write_rx.restype = ctypes.c_uint32

        self._lib.vp_ap_sil_mav_read_tx.argtypes = [ctypes.c_char_p, ctypes.c_uint32]
        self._lib.vp_ap_sil_mav_read_tx.restype = ctypes.c_uint32

        self._lib.vp_ap_sil_mav_poll.argtypes = [ctypes.c_uint32]
        self._lib.vp_ap_sil_mav_poll.restype = ctypes.c_uint32

        self._lib.vp_ap_sil_mav_get_stats.argtypes = [ctypes.POINTER(ApSilMavStats)]
        self._lib.vp_ap_sil_mav_get_stats.restype = None

    def write_bytes(self, data: bytes) -> int:
        if not data:
            return 0
        return int(self._lib.vp_ap_sil_mav_write_rx(data, len(data)))

    def read_bytes(self, max_len: int = 2048) -> bytes:
        if max_len <= 0:
            return b""
        buf = ctypes.create_string_buffer(max_len)
        n = int(self._lib.vp_ap_sil_mav_read_tx(buf, max_len))
        return buf.raw[:n]

    def poll_firmware(self, max_frames: int = 16) -> int:
        return int(self._lib.vp_ap_sil_mav_poll(max_frames))

    def get_stats(self) -> dict[str, int | bool | str]:
        st = ApSilMavStats()
        self._lib.vp_ap_sil_mav_get_stats(ctypes.byref(st))
        link_names = {0: "INIT", 1: "CONNECTED", 2: "TIMEOUT"}
        mproto_names = {
            0: "IDLE",
            1: "RECEIVING_COUNT",
            2: "REQUESTING_ITEMS",
            3: "VALIDATING_ITEMS",
            4: "VALIDATED",
            5: "ACKNOWLEDGED",
            6: "REJECTED",
            7: "TIMEOUT",
            8: "ABORTED",
            9: "PROTOCOL_ERROR",
        }
        return {
            "link_state": link_names.get(int(st.link_state), "UNKNOWN"),
            "gcs_heartbeat_seen": bool(st.gcs_heartbeat_seen),
            "mission_proto_state": mproto_names.get(int(st.mission_proto_state), "UNKNOWN"),
            "last_mission_ack": int(st.last_mission_ack),
            "has_committed_mission": bool(st.has_committed_mission),
            "committed_mission_id": int(st.committed_mission_id),
            "committed_waypoint_count": int(st.committed_waypoint_count),
            "last_gcs_hb_us": int(st.last_gcs_hb_us),
            "rx_ring_used": int(st.rx_ring_used),
            "rx_ring_overflow": int(st.rx_ring_overflow),
            "tx_ring_used": int(st.tx_ring_used),
            "tx_ring_overflow": int(st.tx_ring_overflow),
            "rx_ok": int(st.rx_ok),
            "rx_crc_err": int(st.rx_crc_err),
            "rx_unknown_id": int(st.rx_unknown_id),
            "rx_signed_dropped": int(st.rx_signed_dropped),
            "rx_seq_gaps": int(st.rx_seq_gaps),
            "tx_ok": int(st.tx_ok),
            "transfers_ok": int(st.transfers_ok),
            "transfers_failed": int(st.transfers_failed),
            "transfers_aborted": int(st.transfers_aborted),
            "transfers_timed_out": int(st.transfers_timed_out),
        }
