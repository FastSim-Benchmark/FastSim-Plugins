"""Pre-parse body limits, bearer authentication, and request IDs."""

from __future__ import annotations

import asyncio
import hashlib
import hmac
import ipaddress
import json
import re
import uuid
from collections.abc import Awaitable, Callable
from typing import Any, cast
from urllib.parse import urlsplit

from starlette.routing import Match

from .contract import ServerSettings, is_loopback_host, is_private_http_host, normalize_browser_origin
from .performance import PerformanceCollector, request_measurements
from .realtime_protocol import WEBSOCKET_SUBPROTOCOL
from .studio_auth import StudioGrantBinding, StudioGrantBindings, StudioGrantError, StudioGrantVerifier

_REQUEST_ID = re.compile(r"^[A-Za-z0-9._:-]{1,128}$")
_HEADER_NAME = re.compile(r"^[!#$%&'*+.^_`|~0-9A-Za-z-]+$")
_CORS_METHODS = frozenset({"GET", "POST", "DELETE"})
_CORS_REQUEST_HEADERS = frozenset(
    {
        "accept",
        "authorization",
        "content-type",
        "idempotency-key",
        "range",
        "x-fastsim-slot-generation",
        "x-fastsim-client-id",
        "x-request-id",
    }
)
_CORS_EXPOSE_HEADERS = (
    "Accept-Ranges, Content-Disposition, Content-Range, Location, Retry-After, WWW-Authenticate, X-Request-Id, "
    "X-FastSim-Artifact-Name, X-FastSim-Attachment-Id, X-FastSim-Byte-Order, X-FastSim-Catalog-Revision, "
    "X-FastSim-Content-SHA256, "
    "X-FastSim-Command-Id, X-FastSim-Drag-Id, X-FastSim-DType, X-FastSim-Encoding, X-FastSim-Entity-Id, "
    "X-FastSim-Generation, X-FastSim-JPEG-Quality, "
    "X-FastSim-Geometry-Format, X-FastSim-Geometry-Id, X-FastSim-Geometry-Revision, "
    "X-FastSim-Height, X-FastSim-Layout, X-FastSim-Node-Count, X-FastSim-Particle-Count, "
    "X-FastSim-Position-Unit, "
    "X-FastSim-Representation, X-FastSim-Resource-Id, X-FastSim-Run-Id, X-FastSim-Scene-Sequence, "
    "X-FastSim-Shape, "
    "X-FastSim-Sim-Time-S, X-FastSim-Slot-Generation, X-FastSim-Tick, X-FastSim-Total-Bytes, "
    "X-FastSim-Velocity-Unit, X-FastSim-Width"
)


class HttpGateway:
    """Small ASGI gateway that runs before FastAPI parses request bodies."""

    def __init__(
        self, app: Any, settings: ServerSettings, realtime: Any | None = None,
        performance: PerformanceCollector | None = None,
    ) -> None:
        self._app = app
        self._settings = settings
        self._realtime = realtime
        self._performance = performance
        self._studio_verifier = (
            StudioGrantVerifier(settings.studio_grant_trust) if settings.studio_grant_trust is not None else None
        )
        self._studio_bindings = StudioGrantBindings()
        self._capacity_lock = asyncio.Lock()
        self._in_flight = 0
        self._body_bytes_lock = asyncio.Lock()
        self._buffered_body_bytes = 0

    async def __call__(self, scope: dict[str, Any], receive: Any, send: Any) -> None:
        if scope.get("type") == "websocket":
            await self._websocket(scope, receive, send)
            return
        if scope.get("type") != "http":
            await self._app(scope, receive, send)
            return

        headers = _headers(scope)
        candidate = headers.get("x-request-id", "")
        request_id = candidate if _REQUEST_ID.fullmatch(candidate) else str(uuid.uuid4())
        scope.setdefault("state", {})["request_id"] = request_id

        cors_origin, cors_error, browser_trusted = _browser_cors_origin(scope, self._settings)
        response_send = _cors_response_sender(send, cors_origin)
        if cors_error is not None:
            await _send_error(
                response_send,
                403,
                "browser_origin_forbidden",
                cors_error,
                request_id,
            )
            return

        exposed = not is_loopback_host(self._settings.host) or not _scope_server_is_loopback(scope)
        if exposed and scope.get("scheme") != "https" and not _private_http_allowed(scope, self._settings):
            await _send_error(
                response_send,
                426,
                "tls_required",
                "non-loopback FastSim HTTP access requires HTTPS",
                request_id,
            )
            return
        if exposed and self._settings.bearer_token is None and self._studio_verifier is None:
            await _send_error(
                response_send,
                403,
                "unsafe_listener",
                "the ASGI server address is outside the configured loopback boundary",
                request_id,
            )
            return

        if str(scope.get("method", "")).upper() == "OPTIONS":
            await self._preflight(scope, response_send, cors_origin, request_id)
            return

        if _is_mutation(scope) and not browser_trusted and _has_browser_fetch_metadata(scope):
            await _send_error(
                response_send,
                403,
                "browser_origin_forbidden",
                "browser mutation requests must provide an allowed Origin",
                request_id,
            )
            return

        binding = None
        principal = "loopback"
        authorized = self._settings.bearer_token is None and self._studio_verifier is None
        if self._settings.bearer_token is not None and _authorized(
            headers.get("authorization"), self._settings.bearer_token
        ):
            authorized = True
            principal = "bearer:" + hashlib.sha256(self._settings.bearer_token.encode("utf-8")).hexdigest()
        elif self._studio_verifier is not None:
            try:
                authorization = _header_values(scope, b"authorization")
                clients = _header_values(scope, b"x-fastsim-client-id")
                origins = _header_values(scope, b"origin")
                if len(authorization) != 1 or not authorization[0].startswith("Bearer "):
                    raise StudioGrantError("one bearer credential is required")
                grant = self._studio_verifier.verify(
                    authorization[0][7:],
                    client_id=clients[0] if len(clients) == 1 else None,
                    origin=origins[0] if len(origins) == 1 else None,
                )
                binding = self._studio_bindings.bind(grant)
                principal = grant.principal
                authorized = True
            except StudioGrantError:
                pass
        if not authorized:
            await _send_error(
                response_send,
                401,
                "unauthorized",
                "valid bearer authentication is required",
                request_id,
                authenticate=True,
            )
            return
        scope.setdefault("state", {})["auth_principal"] = principal
        scope["state"]["studio_grant_binding"] = binding

        if not await self._try_enter():
            await _send_error(
                response_send,
                429,
                "request_capacity_exhausted",
                "the HTTP request concurrency limit is exhausted",
                request_id,
            )
            return
        try:
            if self._performance is not None and self._performance.active:
                with request_measurements(self._performance), self._performance.measure("http_request"):
                    await self._dispatch_authorized(scope, receive, response_send, headers, request_id, binding)
            else:
                await self._dispatch_authorized(scope, receive, response_send, headers, request_id, binding)
        finally:
            await self._leave()

    async def _dispatch_authorized(
        self, scope: dict[str, Any], receive: Any, send: Any, headers: dict[str, str],
        request_id: str, binding: StudioGrantBinding | None,
    ) -> None:
        if binding is None:
            await self._dispatch(scope, receive, send, headers, request_id)
            return
        started = False

        async def bounded_send(message: dict[str, Any]) -> None:
            nonlocal started
            if binding.expired:
                raise asyncio.CancelledError
            if message.get("type") == "http.response.start":
                started = True
            await send(message)

        binding.references += 1
        dispatch = asyncio.create_task(self._dispatch(scope, receive, bounded_send, headers, request_id))
        expiry = asyncio.create_task(binding.wait_expired())
        try:
            done, _ = await asyncio.wait((dispatch, expiry), return_when=asyncio.FIRST_COMPLETED)
            if dispatch in done and not dispatch.cancelled():
                await dispatch
                return
            dispatch.cancel()
            await asyncio.gather(dispatch, return_exceptions=True)
            if not started:
                await _send_error(
                    send, 401, "unauthorized", "Studio authorization expired", request_id, authenticate=True,
                )
            # Once a response has started, returning without further bytes closes
            # its incomplete transport. Never turn an expired download into a
            # successful truncated response or cancel an already accepted Run job.
        finally:
            expiry.cancel()
            dispatch.cancel()
            await asyncio.gather(dispatch, expiry, return_exceptions=True)
            binding.references -= 1

    async def _websocket(self, scope: dict[str, Any], receive: Any, send: Any) -> None:
        if scope.get("path") != "/api/v1/realtime":
            await self._app(scope, receive, send)
            return
        if self._realtime is None:
            await _close_websocket(send, 4408, "realtime_unavailable")
            return
        converted = {
            **scope,
            "scheme": "https" if scope.get("scheme") == "wss" else "http",
        }
        if not _browser_request_host_is_trusted(converted, self._settings):
            await _close_websocket(send, 4403, "forbidden Host authority")
            return
        exposed = not is_loopback_host(self._settings.host) or not _scope_server_is_loopback(scope)
        if exposed and scope.get("scheme") != "wss" and not _private_http_allowed(scope, self._settings):
            await _close_websocket(send, 4403, "non-loopback WebSocket access requires WSS")
            return
        origins = _header_values(scope, b"origin")
        if len(origins) != 1:
            await _close_websocket(send, 4403, "one exact Origin is required")
            return
        try:
            origin = normalize_browser_origin(origins[0])
        except (TypeError, ValueError):
            await _close_websocket(send, 4403, "the WebSocket Origin is invalid")
            return
        if not _origin_matches_request(converted, origin) and origin not in self._settings.browser_origins:
            await _close_websocket(send, 4403, "the WebSocket Origin is not allowed")
            return
        fetch_sites = _header_values(scope, b"sec-fetch-site")
        if fetch_sites:
            self_origin = _origin_matches_request(converted, origin)
            allowed = {"none", "same-origin"} if self_origin else {"cross-site", "same-site"}
            if len(fetch_sites) != 1 or fetch_sites[0].strip().lower() not in allowed:
                await _close_websocket(send, 4403, "inconsistent WebSocket Fetch Metadata")
                return
        fetch_modes = _header_values(scope, b"sec-fetch-mode")
        if fetch_modes and (len(fetch_modes) != 1 or fetch_modes[0].strip().lower() != "websocket"):
            await _close_websocket(send, 4403, "inconsistent WebSocket Fetch Metadata")
            return
        protocols = tuple(scope.get("subprotocols", ()))
        if protocols != (WEBSOCKET_SUBPROTOCOL,):
            await _close_websocket(send, 4400, "the sole subprotocol must be fastsim.realtime.v1")
            return
        if not await self._realtime.has_capacity():
            await _close_websocket(send, 1013, "realtime session capacity exhausted")
            return
        scope.setdefault("state", {})["fastsim_realtime_origin"] = origin
        await self._app(scope, receive, send)

    async def _preflight(
        self,
        scope: dict[str, Any],
        send: Callable[[dict[str, Any]], Awaitable[None]],
        cors_origin: str | None,
        request_id: str,
    ) -> None:
        if cors_origin is None:
            await _send_error(
                send,
                403,
                "cors_preflight_forbidden",
                "CORS preflight requires an allowed Origin",
                request_id,
            )
            return
        methods = _header_values(scope, b"access-control-request-method")
        if len(methods) != 1:
            await _send_error(
                send,
                403,
                "cors_preflight_forbidden",
                "CORS preflight requires exactly one requested method",
                request_id,
            )
            return
        method = methods[0].strip().upper()
        if method not in _CORS_METHODS or not _route_accepts_method(scope.get("app", self._app), scope, method):
            await _send_error(
                send,
                403,
                "cors_preflight_forbidden",
                "the requested CORS method is not available for this route",
                request_id,
            )
            return
        requested_headers = _requested_cors_headers(scope)
        if requested_headers is None or not requested_headers <= _CORS_REQUEST_HEADERS:
            await _send_error(
                send,
                403,
                "cors_preflight_forbidden",
                "the requested CORS headers are not allowed",
                request_id,
            )
            return
        response_headers = [
            (b"access-control-allow-origin", cors_origin.encode("ascii")),
            (b"access-control-allow-methods", method.encode("ascii")),
            (b"access-control-max-age", b"600"),
            (b"cache-control", b"no-store"),
            (b"vary", b"Origin, Access-Control-Request-Method, Access-Control-Request-Headers"),
            (b"x-request-id", request_id.encode("ascii")),
        ]
        if (
            _private_http_allowed(scope, self._settings)
            and _header_values(scope, b"access-control-request-private-network") == ("true",)
        ):
            response_headers.append((b"access-control-allow-private-network", b"true"))
        if requested_headers:
            response_headers.append(
                (b"access-control-allow-headers", ", ".join(sorted(requested_headers)).encode("ascii"))
            )
        await send({"type": "http.response.start", "status": 204, "headers": response_headers})
        await send({"type": "http.response.body", "body": b""})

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
                    # A downstream StreamingResponse listens for disconnect in
                    # parallel with its sender.  The bounded request body has
                    # already been replayed exactly once; further receives are
                    # the original transport's disconnect channel.
                    return cast(dict[str, Any], await receive())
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


def _browser_cors_origin(
    scope: dict[str, Any],
    settings: ServerSettings,
) -> tuple[str | None, str | None, bool]:
    """Return one configured CORS origin or a public rejection reason."""

    origins = _header_values(scope, b"origin")
    if not origins:
        fetch_metadata = _fetch_metadata(scope)
        if not fetch_metadata:
            return None, None, False
        if any(len(values) != 1 for values in fetch_metadata.values()):
            return None, "browser API requests must not duplicate Fetch Metadata headers", False
        fetch_sites = _header_values(scope, b"sec-fetch-site")
        fetch_modes = _header_values(scope, b"sec-fetch-mode")
        if len(fetch_sites) != 1:
            return None, "browser API requests must provide exactly one Sec-Fetch-Site header", False
        if len(fetch_modes) != 1:
            return None, "browser API requests must provide exactly one Sec-Fetch-Mode header", False
        site = fetch_sites[0].strip().lower()
        mode = fetch_modes[0].strip().lower()
        if site in {"cross-site", "same-site"}:
            return None, "cross-origin browser API requests must provide an allowed Origin", False
        if site not in {"none", "same-origin"}:
            return None, "browser API requests provide invalid Sec-Fetch-Site metadata", False
        if mode not in {"cors", "navigate", "same-origin"}:
            return None, "browser API requests provide invalid Sec-Fetch-Mode metadata", False
        if mode == "navigate" and str(scope.get("method", "")).upper() != "GET":
            return None, "browser navigation mode is accepted only for GET requests", False
        if not _fetch_destination_is_valid(scope, mode):
            return None, "browser API requests provide inconsistent Fetch Metadata", False
        if _header_values(scope, b"cookie"):
            return None, "browser cookie credentials are not accepted; use Authorization bearer tokens", False
        if not _browser_request_host_is_trusted(scope, settings):
            return None, "the browser request Host does not match the configured listener", False
        return None, None, False
    if len(origins) != 1:
        return None, "browser API requests must provide exactly one Origin", False
    try:
        origin = normalize_browser_origin(origins[0])
    except (TypeError, ValueError):
        return None, "browser API requests must provide a valid HTTP Origin", False
    self_origin = _origin_matches_request(scope, origin)
    cors_origin = None if self_origin else origin
    if not self_origin and origin not in settings.browser_origins:
        return None, "the browser Origin is not in the configured allowlist", False
    # Chromium's HTTP preflight retains only Sec-Fetch-Mode: cors even when
    # other Fetch Metadata is omitted for a non-trustworthy target. Accept that
    # exact OPTIONS shape on the opted-in LAN listener. Actual API requests,
    # Origin/Host checks and the route/header preflight allowlists stay enforced.
    metadata = _fetch_metadata(scope)
    chromium_http_preflight = (
        str(scope.get("method", "")).upper() == "OPTIONS"
        and metadata == {"sec-fetch-mode": ("cors",)}
    )
    private_http_sparse_metadata = (
        scope.get("scheme") == "http"
        and _private_http_allowed(scope, settings)
        and (not metadata or chromium_http_preflight)
    )
    fetch_sites = _header_values(scope, b"sec-fetch-site")
    allowed_fetch_sites = {"none", "same-origin"} if self_origin else {"cross-site", "same-site"}
    if not private_http_sparse_metadata and (
        len(fetch_sites) != 1 or fetch_sites[0].strip().lower() not in allowed_fetch_sites
    ):
        return cors_origin, "browser API requests provide inconsistent Sec-Fetch-Site metadata", False
    fetch_modes = _header_values(scope, b"sec-fetch-mode")
    allowed_fetch_modes = {"cors", "same-origin"} if self_origin else {"cors"}
    if not private_http_sparse_metadata and (
        len(fetch_modes) != 1 or fetch_modes[0].strip().lower() not in allowed_fetch_modes
    ):
        return cors_origin, "browser API requests must use CORS or same-origin fetch mode", False
    if any(len(values) != 1 for values in _fetch_metadata(scope).values()):
        return cors_origin, "browser API requests must not duplicate Fetch Metadata headers", False
    if not private_http_sparse_metadata and not _fetch_destination_is_valid(scope, fetch_modes[0].strip().lower()):
        return cors_origin, "browser API requests provide inconsistent Fetch Metadata", False
    if _header_values(scope, b"cookie"):
        return cors_origin, "browser cookie credentials are not accepted; use Authorization bearer tokens", False
    if not _browser_request_host_is_trusted(scope, settings):
        return cors_origin, "the browser request Host does not match the configured listener", False
    return cors_origin, None, True


def _origin_matches_request(scope: dict[str, Any], origin: str) -> bool:
    hosts = _header_values(scope, b"host")
    if len(hosts) != 1:
        return False
    scheme = str(scope.get("scheme", "")).lower()
    request_authority = _parse_authority(hosts[0], scheme)
    parsed_origin = _parse_origin(origin)
    if request_authority is None or parsed_origin is None:
        return False
    request_host, request_port = request_authority
    origin_scheme, origin_host, origin_port = parsed_origin
    return (origin_scheme, origin_host, origin_port) == (scheme, request_host, request_port)


def _browser_request_host_is_trusted(scope: dict[str, Any], settings: ServerSettings) -> bool:
    """Validate the API authority independently of the allowed frontend Origin."""

    hosts = _header_values(scope, b"host")
    if len(hosts) != 1:
        return False
    scheme = str(scope.get("scheme", "")).lower()
    if scheme not in {"http", "https"}:
        return False
    request_authority = _parse_authority(hosts[0], scheme)
    if request_authority is None:
        return False
    request_host, request_port = request_authority
    if request_port != settings.port:
        return False

    configured_host = _canonical_host(settings.host)
    if configured_host is None:
        return False
    if request_host in settings.trusted_hosts:
        return True
    if is_loopback_host(settings.host):
        return is_loopback_host(request_host)
    if configured_host in {"0.0.0.0", "::"}:
        # A wildcard bind is not itself a trusted API authority.  Exact public
        # authorities must be supplied independently through trusted_hosts.
        return False
    return request_host == configured_host


def _has_browser_fetch_metadata(scope: dict[str, Any]) -> bool:
    return bool(_fetch_metadata(scope))


def _fetch_metadata(scope: dict[str, Any]) -> dict[str, tuple[str, ...]]:
    names: set[bytes] = set()
    for raw_name, _ in scope.get("headers", []):
        if isinstance(raw_name, bytes) and raw_name.lower().startswith(b"sec-fetch-"):
            names.add(raw_name.lower())
    result: dict[str, tuple[str, ...]] = {}
    for name in names:
        result[name.decode("latin-1")] = _header_values(scope, name)
    return result


def _fetch_destination_is_valid(scope: dict[str, Any], mode: str) -> bool:
    destinations = _header_values(scope, b"sec-fetch-dest")
    users = _header_values(scope, b"sec-fetch-user")
    if len(destinations) > 1 or len(users) > 1:
        return False
    if destinations:
        expected = "document" if mode == "navigate" else "empty"
        if destinations[0].strip().lower() != expected:
            return False
    return not users or (mode == "navigate" and users[0].strip() == "?1")


def _requested_cors_headers(scope: dict[str, Any]) -> frozenset[str] | None:
    values = _header_values(scope, b"access-control-request-headers")
    if not values:
        return frozenset()
    if len(values) != 1 or len(values[0]) > 1024:
        return None
    names = [item.strip().lower() for item in values[0].split(",")]
    if len(names) > 32 or any(not name or _HEADER_NAME.fullmatch(name) is None for name in names):
        return None
    return frozenset(names)


def _route_accepts_method(app: Any, scope: dict[str, Any], method: str) -> bool:
    candidate = {**scope, "method": method}
    current = app
    visited: set[int] = set()
    while current is not None and id(current) not in visited:
        visited.add(id(current))
        routes = getattr(current, "routes", None)
        if routes is None:
            routes = getattr(getattr(current, "router", None), "routes", None)
        if routes is None:
            routes = ()
        for route in routes:
            matches = getattr(route, "matches", None)
            if not callable(matches):
                continue
            match, _ = matches(candidate)
            if match is Match.FULL:
                return True
        current = getattr(current, "app", None)
    return False


def _cors_response_sender(
    send: Callable[[dict[str, Any]], Awaitable[None]],
    origin: str | None,
) -> Callable[[dict[str, Any]], Awaitable[None]]:
    async def send_with_cors(message: dict[str, Any]) -> None:
        if message.get("type") != "http.response.start":
            await send(message)
            return
        headers = list(message.get("headers", []))
        vary_values: list[str] = []
        vary_keys: set[str] = set()
        retained_headers: list[tuple[bytes, bytes]] = []
        for name, value in headers:
            if name.lower() == b"vary":
                for item in value.decode("latin-1").split(","):
                    token = item.strip()
                    key = token.lower()
                    if token and key not in vary_keys:
                        vary_values.append(token)
                        vary_keys.add(key)
            else:
                retained_headers.append((name, value))
        if "origin" not in vary_keys:
            vary_values.append("Origin")
        headers = retained_headers
        headers.append((b"vary", ", ".join(vary_values).encode("latin-1")))
        header_names = {name.lower() for name, _ in headers}
        if origin is not None:
            if b"access-control-allow-origin" not in header_names:
                headers.append((b"access-control-allow-origin", origin.encode("ascii")))
            if b"access-control-expose-headers" not in header_names:
                headers.append((b"access-control-expose-headers", _CORS_EXPOSE_HEADERS.encode("ascii")))
        await send({**message, "headers": headers})

    return send_with_cors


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


def _private_http_allowed(scope: dict[str, Any], settings: ServerSettings) -> bool:
    # Validate the actual socket address too. Host / forwarded headers cannot
    # turn a public ASGI listener into an authorized private HTTP listener.
    server = scope.get("server")
    return bool(
        settings.allow_private_http
        and is_private_http_host(settings.host)
        and isinstance(server, (tuple, list)) and server
        and type(server[0]) is str and is_private_http_host(server[0])
    )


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


async def _close_websocket(send: Callable[[dict[str, Any]], Awaitable[None]], code: int, reason: str) -> None:
    await send({"type": "websocket.close", "code": code, "reason": reason[:123]})


__all__ = ("HttpGateway",)
