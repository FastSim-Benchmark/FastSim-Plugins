"""Pre-parse body limits, bearer authentication, and request IDs."""

from __future__ import annotations

import asyncio
import hmac
import ipaddress
import json
import re
import uuid
from collections.abc import Awaitable, Callable
from typing import Any
from urllib.parse import urlsplit

from .contract import ServerSettings, is_loopback_host

_REQUEST_ID = re.compile(r"^[A-Za-z0-9._:-]{1,128}$")


class HttpGateway:
    """Small ASGI gateway that runs before FastAPI parses request bodies."""

    def __init__(self, app: Any, settings: ServerSettings) -> None:
        self._app = app
        self._settings = settings
        self._capacity_lock = asyncio.Lock()
        self._in_flight = 0
        self._body_bytes_lock = asyncio.Lock()
        self._buffered_body_bytes = 0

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

        if _is_mutation(scope) and not _browser_mutation_is_trusted(scope, self._settings):
            await _send_error(
                send,
                403,
                "browser_origin_forbidden",
                "browser mutation requests must come from the server's own origin",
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

        if not await self._try_enter():
            await _send_error(
                send,
                429,
                "request_capacity_exhausted",
                "the HTTP request concurrency limit is exhausted",
                request_id,
            )
            return
        try:
            await self._dispatch(scope, receive, send, headers, request_id)
        finally:
            await self._leave()

    async def _try_enter(self) -> bool:
        async with self._capacity_lock:
            if self._in_flight >= self._settings.max_in_flight_requests:
                return False
            self._in_flight += 1
            return True

    async def _leave(self) -> None:
        async with self._capacity_lock:
            self._in_flight -= 1

    async def _reserve_body_bytes(self, amount: int) -> bool:
        async with self._body_bytes_lock:
            if self._buffered_body_bytes + amount > self._settings.max_buffered_body_bytes:
                return False
            self._buffered_body_bytes += amount
            return True

    async def _release_body_bytes(self, amount: int) -> None:
        if amount == 0:
            return
        async with self._body_bytes_lock:
            self._buffered_body_bytes -= amount

    async def _dispatch(
        self,
        scope: dict[str, Any],
        receive: Any,
        send: Any,
        headers: dict[str, str],
        request_id: str,
    ) -> None:
        content_length = headers.get("content-length")
        body_forbidden = str(scope.get("method", "")).upper() in {"GET", "DELETE"}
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
            if body_forbidden and declared > 0:
                await _send_error(
                    send,
                    400,
                    "request_body_not_allowed",
                    "GET and DELETE requests must not contain a body",
                    request_id,
                )
                return

        body = bytearray()
        reserved = 0
        try:
            try:
                async with asyncio.timeout(self._settings.body_read_timeout_s):
                    more_body = True
                    while more_body:
                        message = await receive()
                        if message.get("type") == "http.disconnect":
                            return
                        if message.get("type") != "http.request":
                            continue
                        chunk = message.get("body", b"")
                        if type(chunk) is not bytes:
                            await _send_error(
                                send,
                                400,
                                "invalid_request_body",
                                "request body chunks must be bytes",
                                request_id,
                            )
                            return
                        if len(body) + len(chunk) > self._settings.max_body_bytes:
                            await _send_error(
                                send,
                                413,
                                "request_body_too_large",
                                "request body exceeds the configured limit",
                                request_id,
                            )
                            return
                        if chunk and not await self._reserve_body_bytes(len(chunk)):
                            await _send_error(
                                send,
                                429,
                                "request_body_capacity_exhausted",
                                "the global request-body buffer is at capacity",
                                request_id,
                            )
                            return
                        reserved += len(chunk)
                        body.extend(chunk)
                        more_body = bool(message.get("more_body", False))
            except TimeoutError:
                await _send_error(
                    send,
                    408,
                    "request_body_timeout",
                    "request body was not received before the deadline",
                    request_id,
                )
                return

            if body_forbidden and body:
                await _send_error(
                    send,
                    400,
                    "request_body_not_allowed",
                    "GET and DELETE requests must not contain a body",
                    request_id,
                )
                return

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
        finally:
            await self._release_body_bytes(reserved)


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


def _is_mutation(scope: dict[str, Any]) -> bool:
    return str(scope.get("method", "")).upper() in {"POST", "PUT", "PATCH", "DELETE"}


def _browser_mutation_is_trusted(
    scope: dict[str, Any],
    settings: ServerSettings,
) -> bool:
    """Reject cross-origin browser writes while preserving ordinary API clients.

    Browsers attach ``Origin`` and Fetch Metadata to unsafe same-origin requests.
    Command-line and SDK clients normally attach neither, so the absence of both
    remains the explicit non-browser compatibility path.
    """

    origins = _header_values(scope, b"origin")
    fetch_sites = _header_values(scope, b"sec-fetch-site")
    if not origins:
        return not fetch_sites
    if len(origins) != 1 or len(fetch_sites) != 1:
        return False
    if fetch_sites[0].strip().lower() not in {"same-origin", "none"}:
        return False

    hosts = _header_values(scope, b"host")
    if len(hosts) != 1:
        return False
    scheme = str(scope.get("scheme", "")).lower()
    if scheme not in {"http", "https"}:
        return False
    request_authority = _parse_authority(hosts[0], scheme)
    origin = _parse_origin(origins[0])
    if request_authority is None or origin is None:
        return False
    request_host, request_port = request_authority
    origin_scheme, origin_host, origin_port = origin
    if (origin_scheme, origin_host, origin_port) != (scheme, request_host, request_port):
        return False
    if request_port != settings.port:
        return False

    configured_host = _canonical_host(settings.host)
    if configured_host is None:
        return False
    if is_loopback_host(settings.host):
        return is_loopback_host(request_host)
    if configured_host in {"0.0.0.0", "::"}:
        # A wildcard bind is not an origin. Browser control requires an exact
        # configured host rather than trusting attacker-controlled Host data.
        return False
    return request_host == configured_host


def _header_values(scope: dict[str, Any], expected_name: bytes) -> tuple[str, ...]:
    values: list[str] = []
    for raw_name, raw_value in scope.get("headers", []):
        if not isinstance(raw_name, bytes) or not isinstance(raw_value, bytes):
            continue
        if raw_name.lower() != expected_name:
            continue
        try:
            values.append(raw_value.decode("latin-1"))
        except UnicodeDecodeError:
            return ("", "")
    return tuple(values)


def _parse_origin(value: str) -> tuple[str, str, int] | None:
    if value != value.strip() or value == "null" or any(character.isspace() for character in value):
        return None
    try:
        parsed = urlsplit(value)
        port = parsed.port
    except ValueError:
        return None
    scheme = parsed.scheme.lower()
    if (
        scheme not in {"http", "https"}
        or parsed.username is not None
        or parsed.password is not None
        or parsed.hostname is None
        or parsed.path
        or parsed.query
        or parsed.fragment
    ):
        return None
    host = _canonical_host(parsed.hostname)
    if host is None:
        return None
    return scheme, host, port if port is not None else _default_port(scheme)


def _parse_authority(value: str, scheme: str) -> tuple[str, int] | None:
    if value != value.strip() or any(character.isspace() for character in value):
        return None
    try:
        parsed = urlsplit(f"//{value}")
        port = parsed.port
    except ValueError:
        return None
    if (
        parsed.username is not None
        or parsed.password is not None
        or parsed.hostname is None
        or parsed.path
        or parsed.query
        or parsed.fragment
    ):
        return None
    host = _canonical_host(parsed.hostname)
    if host is None:
        return None
    return host, port if port is not None else _default_port(scheme)


def _canonical_host(value: str) -> str | None:
    candidate = value.strip().strip("[]").lower()
    if not candidate or any(character.isspace() for character in candidate):
        return None
    try:
        return ipaddress.ip_address(candidate).compressed
    except ValueError:
        try:
            candidate.encode("ascii")
        except UnicodeEncodeError:
            return None
        if not re.fullmatch(r"[a-z0-9](?:[a-z0-9.-]{0,251}[a-z0-9])?", candidate):
            return None
        return candidate


def _default_port(scheme: str) -> int:
    return 443 if scheme == "https" else 80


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
