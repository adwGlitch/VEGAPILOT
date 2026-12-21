"""Async WebSocket ConnectionManager with bounded sends, ping/pong, and clean cleanup."""

from __future__ import annotations

import asyncio
import json
import logging
import time
from typing import Optional

from fastapi import WebSocket, WebSocketDisconnect

from ..core.config import SETTINGS
from ..schemas.telemetry import WsEnvelope

logger = logging.getLogger("vegapilot.gcs.ws")


class ConnectionManager:
    """Manages active /ws/telemetry clients with bounded per-client sends."""

    def __init__(
        self,
        *,
        max_clients: int = 64,
        send_timeout_s: float = 0.5,
        max_rx_bytes: int = 4096,
        stale_threshold_ms: int = SETTINGS.stale_threshold_ms,
        schema_version: str = SETTINGS.schema_version,
    ) -> None:
        self._max_clients = max(1, max_clients)
        self._send_timeout_s = max(0.05, send_timeout_s)
        self._max_rx_bytes = max(128, max_rx_bytes)
        self._stale_threshold_ms = stale_threshold_ms
        self._schema_version = schema_version
        self._clients: dict[WebSocket, asyncio.Lock] = {}
        self._registry_lock = asyncio.Lock()

    @property
    def client_count(self) -> int:
        return len(self._clients)

    async def connect(self, websocket: WebSocket) -> bool:
        """Accept a WebSocket client if below capacity, else reject cleanly."""
        async with self._registry_lock:
            if len(self._clients) >= self._max_clients:
                await websocket.close(code=1013, reason="WebSocket client limit reached")
                return False
            await websocket.accept()
            self._clients[websocket] = asyncio.Lock()
            return True

    async def disconnect(self, websocket: WebSocket) -> None:
        """Remove a WebSocket client cleanly (idempotent)."""
        async with self._registry_lock:
            self._clients.pop(websocket, None)

    async def close_all(self) -> None:
        """Gracefully close all open WebSocket connections on server shutdown."""
        async with self._registry_lock:
            clients = list(self._clients.keys())
            self._clients.clear()

        for ws in clients:
            try:
                await asyncio.wait_for(
                    ws.close(code=1001, reason="Server shutting down"),
                    timeout=self._send_timeout_s,
                )
            except Exception:
                pass

    async def _send_raw_to_client(
        self,
        websocket: WebSocket,
        lock: asyncio.Lock,
        raw_payload: str,
        *,
        drop_if_busy: bool = False,
    ) -> bool:
        if drop_if_busy and lock.locked():
            return True

        try:
            async with lock:
                await asyncio.wait_for(
                    websocket.send_text(raw_payload),
                    timeout=self._send_timeout_s,
                )
            return True
        except (WebSocketDisconnect, asyncio.TimeoutError, RuntimeError, OSError) as exc:
            logger.debug("Disconnecting WebSocket client after send failure: %s", exc)
            await self.disconnect(websocket)
            return False

    async def send_personal(self, websocket: WebSocket, envelope: WsEnvelope) -> bool:
        """Send a WsEnvelope to a single connected client with bounded timeout."""
        async with self._registry_lock:
            lock = self._clients.get(websocket)
        if lock is None:
            return False
        return await self._send_raw_to_client(
            websocket,
            lock,
            envelope.model_dump_json(),
            drop_if_busy=False,
        )

    async def broadcast(
        self,
        envelope: WsEnvelope,
        *,
        drop_if_busy: bool = False,
    ) -> int:
        """Broadcast a serialized WsEnvelope to all clients with bounded send timeouts."""
        async with self._registry_lock:
            targets = list(self._clients.items())
        if not targets:
            return 0

        raw_payload = envelope.model_dump_json()
        results = await asyncio.gather(
            *(
                self._send_raw_to_client(ws, lock, raw_payload, drop_if_busy=drop_if_busy)
                for ws, lock in targets
            ),
            return_exceptions=True,
        )
        return sum(1 for ok in results if ok is True)

    def parse_client_frame(
        self,
        raw_text: str,
    ) -> tuple[bool, Optional[int], Optional[str]]:
        """Validate an inbound WebSocket text frame without raising."""
        if len(raw_text.encode("utf-8", errors="replace")) > self._max_rx_bytes:
            return False, None, f"Inbound WebSocket frame exceeds {self._max_rx_bytes} bytes."

        try:
            parsed = json.loads(raw_text)
        except json.JSONDecodeError as exc:
            return False, None, f"Malformed JSON WebSocket frame: {exc.msg}."

        if not isinstance(parsed, dict):
            return False, None, "WebSocket frame must be a JSON object."

        allowed_keys = {"type", "client_timestamp_ms"}
        extra_keys = set(parsed.keys()) - allowed_keys
        if extra_keys:
            return (
                False,
                None,
                f"Unsupported WebSocket frame fields: {sorted(extra_keys)}.",
            )

        msg_type = parsed.get("type")
        if msg_type != "ping":
            return False, None, f"Unsupported client WebSocket message type: {msg_type!r}."

        client_ts = parsed.get("client_timestamp_ms")
        if client_ts is not None and (isinstance(client_ts, bool) or not isinstance(client_ts, int)):
            return False, None, "client_timestamp_ms must be an integer when provided."

        return True, client_ts, None

    def build_pong_envelope(
        self,
        *,
        sequence: int,
        client_timestamp_ms: Optional[int] = None,
        timestamp_ms: Optional[int] = None,
    ) -> WsEnvelope:
        """Create a connection_status pong response envelope."""
        now_ms = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        return WsEnvelope(
            schema_version=self._schema_version,
            type="connection_status",
            timestamp_ms=now_ms,
            sequence=sequence,
            data={
                "status": "CONNECTED",
                "pong": True,
                "client_timestamp_ms": client_timestamp_ms,
                "server_timestamp_ms": now_ms,
                "stale_threshold_ms": self._stale_threshold_ms,
                "websocket_clients": self.client_count,
            },
        )

    def build_validation_warning_envelope(
        self,
        *,
        sequence: int,
        reason: str,
        timestamp_ms: Optional[int] = None,
    ) -> WsEnvelope:
        """Create a structured warning alert envelope for malformed client frames."""
        now_ms = timestamp_ms if timestamp_ms is not None else int(time.time() * 1000)
        return WsEnvelope(
            schema_version=self._schema_version,
            type="alert",
            timestamp_ms=now_ms,
            sequence=sequence,
            data={
                "timestamp_ms": now_ms,
                "severity": "WARN",
                "category": "WEBSOCKET",
                "message": reason,
                "details": None,
            },
        )
