"""Pre-parse body limits, bearer authentication, and request IDs."""

from __future__ import annotations

import hmac
import json
import re
import uuid
from collections.abc import Awaitable, Callable
from typing import Any

from .contract import ServerSettings, is_loopback_host

_REQUEST_ID = re.compile(r"^[A-Za-z0-9._:-]{1,128}$")


class HttpGateway:
    """Small ASGI gateway that runs before FastAPI parses request bodies."""

    def __init__(self, app: Any, settings: ServerSettings) -> None:
        self._app = app
        self._settings = settings

    async def __call__(self, scope: dict[str, Any], receive: Any, send: Any) -> None:
        if scope.get("type") != "http":
            await self._app(scope, receive, send)
            return

        headers = _headers(scope)
        candidate = headers.get("x-request-id", "")
        request_id = candidate if _REQUEST_ID.fullmatch(candidate) else str(uuid.uuid4())
        scope.setdefault("state", {})["request_id"] = request_id

        exposed = not is_loopback_host(self._settings.host) or not _scope_server_is_loopback(scope)
        if exposed and scope.get("scheme") != "https":
            await _send_error(
                send,
                426,
                "tls_required",
                "non-loopback FastSim HTTP access requires HTTPS",
                request_id,
            )
            return
        if exposed and self._settings.bearer_token is None:
            await _send_error(
                send,
                403,
                "unsafe_listener",
                "the ASGI server address is outside the configured loopback boundary",
                request_id,
            )
            return

        if self._settings.bearer_token is not None and not _authorized(
            headers.get("authorization"), self._settings.bearer_token
        ):
            await _send_error(
                send,
                401,
                "unauthorized",
                "valid bearer authentication is required",
                request_id,
                authenticate=True,
            )
            return

        content_length = headers.get("content-length")
        if content_length is not None:
            try:
                declared = int(content_length)
            except ValueError:
                await _send_error(send, 400, "invalid_content_length", "content length is invalid", request_id)
                return
            if declared < 0:
                await _send_error(send, 400, "invalid_content_length", "content length is invalid", request_id)
                return
            if declared > self._settings.max_body_bytes:
                await _send_error(
                    send,
                    413,
                    "request_body_too_large",
                    "request body exceeds the configured limit",
                    request_id,
                )
                return

        body = bytearray()
        more_body = True
        while more_body:
            message = await receive()
            if message.get("type") == "http.disconnect":
                return
            if message.get("type") != "http.request":
                continue
            body.extend(message.get("body", b""))
            if len(body) > self._settings.max_body_bytes:
                await _send_error(
                    send,
                    413,
                    "request_body_too_large",
                    "request body exceeds the configured limit",
                    request_id,
                )
                return
            more_body = bool(message.get("more_body", False))

        replayed = False

        async def replay_receive() -> dict[str, Any]:
            nonlocal replayed
            if replayed:
                return {"type": "http.request", "body": b"", "more_body": False}
            replayed = True
            return {"type": "http.request", "body": bytes(body), "more_body": False}

        async def add_request_id(message: dict[str, Any]) -> None:
            if message.get("type") == "http.response.start":
                response_headers = list(message.get("headers", []))
                response_headers.append((b"x-request-id", request_id.encode("ascii")))
                message = {**message, "headers": response_headers}
            await send(message)

        await self._app(scope, replay_receive, add_request_id)


def _headers(scope: dict[str, Any]) -> dict[str, str]:
    result: dict[str, str] = {}
    for raw_key, raw_value in scope.get("headers", []):
        try:
            key = raw_key.decode("latin-1").lower()
            value = raw_value.decode("latin-1")
        except (AttributeError, UnicodeDecodeError):
            continue
        result[key] = value
    return result


def _authorized(header: str | None, token: str) -> bool:
    if header is None or not header.startswith("Bearer "):
        return False
    supplied = header[7:]
    return hmac.compare_digest(supplied.encode("utf-8"), token.encode("utf-8"))


def _scope_server_is_loopback(scope: dict[str, Any]) -> bool:
    server = scope.get("server")
    if not isinstance(server, (tuple, list)) or not server or type(server[0]) is not str:
        return False
    return is_loopback_host(server[0])


async def _send_error(
    send: Callable[[dict[str, Any]], Awaitable[None]],
    status: int,
    code: str,
    message: str,
    request_id: str,
    *,
    authenticate: bool = False,
) -> None:
    payload = json.dumps(
        {
            "schema": "fastsim-http-error/1",
            "request_id": request_id,
            "error": {
                "code": code,
                "message": message,
                "retryable": status == 429 or status >= 500 and status != 501,
            },
        },
        separators=(",", ":"),
    ).encode("utf-8")
    headers = [
        (b"content-type", b"application/json"),
        (b"content-length", str(len(payload)).encode("ascii")),
        (b"x-request-id", request_id.encode("ascii")),
        (b"cache-control", b"no-store"),
    ]
    if authenticate:
        headers.append((b"www-authenticate", b"Bearer"))
    await send(
        {
            "type": "http.response.start",
            "status": status,
            "headers": headers,
        }
    )
    await send({"type": "http.response.body", "body": payload})


__all__ = ("HttpGateway",)
