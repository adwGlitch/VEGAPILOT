"""FastAPI application factory, localhost CORS, lifespan, and /ws/telemetry endpoint."""

from __future__ import annotations

import logging
import math
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, AsyncIterator, Optional

from fastapi import FastAPI, Request, WebSocket, WebSocketDisconnect
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse

_MAX_HTTP_BODY_BYTES = 512 * 1024


def _sanitize_for_json(value: Any, depth: int = 0) -> Any:
    if depth > 16:
        return "[truncated]"
    if isinstance(value, float):
        return value if math.isfinite(value) else str(value)
    if isinstance(value, dict):
        return {str(k): _sanitize_for_json(v, depth + 1) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_sanitize_for_json(v, depth + 1) for v in value]
    if isinstance(value, (bytes, bytearray)):
        return value.decode("utf-8", errors="replace")
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)

from .api import api_router
from .core.config import SETTINGS, Settings
from .core.logging import configure_logging
from .database.db import Database
from .schemas.common import ApiErrorResponse
from .services.gcs_service import GcsApiError, GcsService, SilRuntimeProtocol


def create_app(
    *,
    settings: Settings = SETTINGS,
    db_path: Optional[Path | str] = None,
    sil_runtime: Optional[SilRuntimeProtocol] = None,
) -> FastAPI:
    """Create a configured VEGAPILOT GCS FastAPI application instance."""
    logger = configure_logging()

    @asynccontextmanager
    async def lifespan(application: FastAPI) -> AsyncIterator[None]:
        target_db = db_path if db_path is not None else settings.db_path
        db = Database(target_db)
        service = GcsService(db=db, settings=settings, sil_runtime=sil_runtime)
        application.state.db = db
        application.state.gcs_service = service
        await service.start_background_tasks()
        try:
            yield
        finally:
            await service.shutdown()

    application = FastAPI(
        title=settings.app_name,
        version=settings.app_version,
        lifespan=lifespan,
    )

    application.add_middleware(
        CORSMiddleware,
        allow_origins=list(settings.cors_origins),
        allow_credentials=False,
        allow_methods=["GET", "POST", "OPTIONS"],
        allow_headers=["*"],
    )

    @application.middleware("http")
    async def enforce_body_size_limit(request: Request, call_next: Any) -> Any:
        content_len = request.headers.get("content-length")
        if content_len is not None:
            try:
                if int(content_len) > _MAX_HTTP_BODY_BYTES:
                    return JSONResponse(
                        status_code=413,
                        content=ApiErrorResponse(
                            code="PAYLOAD_TOO_LARGE",
                            detail="Request body exceeds 512 KB safety limit.",
                        ).model_dump(),
                    )
            except ValueError:
                return JSONResponse(
                    status_code=400,
                    content=ApiErrorResponse(
                        code="INVALID_CONTENT_LENGTH",
                        detail="Invalid Content-Length header.",
                    ).model_dump(),
                )
        body = await request.body()
        if len(body) > _MAX_HTTP_BODY_BYTES:
            return JSONResponse(
                status_code=413,
                content=ApiErrorResponse(
                    code="PAYLOAD_TOO_LARGE",
                    detail="Request body exceeds 512 KB safety limit.",
                ).model_dump(),
            )
        try:
            return await call_next(request)
        except RecursionError:
            return JSONResponse(
                status_code=422,
                content=ApiErrorResponse(
                    code="INVALID_NESTING_DEPTH",
                    detail="Request JSON exceeds maximum nesting depth.",
                ).model_dump(),
            )

    @application.exception_handler(RequestValidationError)
    async def handle_validation_error(
        _request: Request, exc: RequestValidationError
    ) -> JSONResponse:
        return JSONResponse(
            status_code=422,
            content={"detail": _sanitize_for_json(exc.errors())},
        )

    @application.exception_handler(GcsApiError)
    async def handle_gcs_api_error(
        _request: Request, exc: GcsApiError
    ) -> JSONResponse:
        body = ApiErrorResponse(
            code=exc.code,
            detail=exc.detail,
            supported=exc.supported,
        )
        return JSONResponse(status_code=exc.status_code, content=body.model_dump())

    application.include_router(api_router)

    @application.websocket("/ws/telemetry")
    async def ws_telemetry(websocket: WebSocket) -> None:
        service: GcsService = application.state.gcs_service
        accepted = await service.ws_manager.connect(websocket)
        if not accepted:
            return
        try:
            while True:
                raw_text = await websocket.receive_text()
                ok, client_ts, err_reason = service.ws_manager.parse_client_frame(raw_text)
                if ok:
                    await service.handle_ws_ping(websocket, client_ts)
                else:
                    await service.handle_ws_invalid_frame(
                        websocket,
                        err_reason or "Malformed client WebSocket frame.",
                    )
        except WebSocketDisconnect:
            pass
        except Exception as exc:
            logger.debug("WebSocket session ended unexpectedly: %s", exc)
        finally:
            await service.ws_manager.disconnect(websocket)

    return application


app = create_app()
