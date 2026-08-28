"""Bounded client for the public ``fastsim-http/1`` transport."""

from __future__ import annotations

import asyncio
import json
import math
import re
from dataclasses import dataclass
from typing import Final
from urllib.parse import urlsplit, urlunsplit

import httpx

API_VERSION: Final = "fastsim-http/1"
DEFAULT_JSON_LIMIT_BYTES: Final = 4 * 1024 * 1024
DEFAULT_IMAGE_LIMIT_BYTES: Final = 16 * 1024 * 1024
_TERMINAL_OPERATION_STATES: Final = frozenset({"succeeded", "failed", "cancelled"})
_SAFE_PATH = re.compile(r"^/[A-Za-z0-9._~!$&'()*+,;=:@%/-]*$")


class FastSimClientError(RuntimeError):
    """Sanitized failure safe to return to an MCP caller."""

    def __init__(
        self,
        code: str,
        message: str,
        *,
        status: int | None = None,
        retryable: bool = False,
        request_id: str | None = None,
        details: dict[str, object] | None = None,
    ) -> None:
        self.code = code[:128] if code else "fastsim_error"
        self.message = message[:1024] if message else "the FastSim request failed"
        self.status = status
        self.retryable = retryable
        self.request_id = request_id[:128] if request_id else None
        self.details = dict(details) if details is not None else None
        super().__init__(self.message)
        self.__cause__ = None
        self.__context__ = None

    def as_dict(self) -> dict[str, object]:
        value: dict[str, object] = {
            "code": self.code,
            "message": self.message,
            "retryable": self.retryable,
        }
        if self.status is not None:
            value["http_status"] = self.status
        if self.request_id is not None:
            value["request_id"] = self.request_id
        if self.details is not None:
            value["details"] = self.details
        return value


@dataclass(frozen=True, slots=True)
class HttpClientSettings:
    """Operator-owned connection settings; tools cannot replace these values."""

    base_url: str = "http://127.0.0.1:8000"
    bearer_token: str | None = None
    timeout_s: float = 15.0
    max_json_bytes: int = DEFAULT_JSON_LIMIT_BYTES
    max_image_bytes: int = DEFAULT_IMAGE_LIMIT_BYTES

    def __post_init__(self) -> None:
        object.__setattr__(self, "base_url", _normalize_base_url(self.base_url))
        if self.bearer_token is not None and (
            type(self.bearer_token) is not str
            or not 1 <= len(self.bearer_token) <= 8192
            or any(character in self.bearer_token for character in "\r\n\x00")
        ):
            raise ValueError("bearer_token must be a bounded single-line value")
        if type(self.timeout_s) not in {int, float} or not math.isfinite(self.timeout_s):
            raise ValueError("timeout_s must be finite")
        if not 0.1 <= float(self.timeout_s) <= 120.0:
            raise ValueError("timeout_s must be between 0.1 and 120 seconds")
        object.__setattr__(self, "timeout_s", float(self.timeout_s))
        if type(self.max_json_bytes) is not int or not 1024 <= self.max_json_bytes <= 16 * 1024 * 1024:
            raise ValueError("max_json_bytes must be between 1 KiB and 16 MiB")
        if type(self.max_image_bytes) is not int or not 1024 <= self.max_image_bytes <= 64 * 1024 * 1024:
            raise ValueError("max_image_bytes must be between 1 KiB and 64 MiB")


@dataclass(frozen=True, slots=True)
class BinaryResponse:
    data: bytes
    media_type: str
    metadata: dict[str, object]


class FastSimHttpClient:
    """No-poll, no-callback HTTP client.

    Constructing this object performs no I/O.  Every network request is caused
    by one explicit MCP tool call.
    """

    def __init__(
        self,
        settings: HttpClientSettings | None = None,
        *,
        transport: httpx.AsyncBaseTransport | None = None,
    ) -> None:
        self.settings = settings or HttpClientSettings()
        headers = {
            "Accept": "application/json",
            "User-Agent": "fastsim-plugin-mcp/0.2.3",
        }
        if self.settings.bearer_token is not None:
            headers["Authorization"] = f"Bearer {self.settings.bearer_token}"
        self._client = httpx.AsyncClient(
            base_url=self.settings.base_url,
            headers=headers,
            timeout=httpx.Timeout(self.settings.timeout_s),
            follow_redirects=False,
            trust_env=False,
            transport=transport,
        )
        self._protocol_confirmed = False
        self._protocol_lock = asyncio.Lock()

    async def __aenter__(self) -> FastSimHttpClient:
        return self

    async def __aexit__(self, *_: object) -> None:
        await self.aclose()

    async def aclose(self) -> None:
        await self._client.aclose()

    async def ensure_protocol(self) -> dict[str, object]:
        if self._protocol_confirmed:
            return {"api_version": API_VERSION}
        async with self._protocol_lock:
            if self._protocol_confirmed:
                return {"api_version": API_VERSION}
            discovery = await self.request_json("GET", "/api/v1")
            self.require_api_version(discovery)
            self._protocol_confirmed = True
            return discovery

    @staticmethod
    def require_api_version(payload: dict[str, object]) -> None:
        value = payload.get("api_version")
        if value != API_VERSION:
            raise FastSimClientError(
                "unsupported_api_version",
                f"expected {API_VERSION!r}, received {value!r}",
                retryable=False,
            )

    async def capabilities(self) -> dict[str, object]:
        value = await self.request_json("GET", "/api/v1/capabilities")
        self.require_api_version(value)
        self._protocol_confirmed = True
        return value

    async def request_json(
        self,
        method: str,
        path: str,
        *,
        params: list[tuple[str, str]] | None = None,
        json_body: object | None = None,
        headers: dict[str, str] | None = None,
    ) -> dict[str, object]:
        response = await self._request(
            method,
            path,
            params=params,
            json_body=json_body,
            headers=headers,
            max_bytes=self.settings.max_json_bytes,
        )
        media_type = _media_type(response.headers.get("content-type"))
        payload = _parse_json_object(response.content, media_type=media_type)
        if not 200 <= response.status_code < 300:
            raise _http_error(response.status_code, payload)
        return payload

    async def request_binary(
        self,
        path: str,
        *,
        params: list[tuple[str, str]] | None = None,
        expected_media_type: str,
    ) -> BinaryResponse:
        response = await self._request(
            "GET",
            path,
            params=params,
            headers={"Accept": expected_media_type},
            max_bytes=self.settings.max_image_bytes,
        )
        media_type = _media_type(response.headers.get("content-type"))
        if not 200 <= response.status_code < 300:
            payload = _parse_json_object(response.content, media_type=media_type)
            raise _http_error(response.status_code, payload)
        if media_type != expected_media_type:
            raise FastSimClientError(
                "unexpected_media_type",
                f"expected {expected_media_type!r}, received {media_type or '<missing>'!r}",
            )
        return BinaryResponse(
            data=response.content,
            media_type=media_type,
            metadata=_frame_metadata(response.headers),
        )

    async def wait_operation(self, operation: dict[str, object], timeout_s: float) -> dict[str, object]:
        """Poll only when an MCP caller explicitly requested a bounded wait."""

        if timeout_s <= 0.0:
            return operation
        operation_id = operation.get("operation_id")
        if type(operation_id) is not str or not operation_id:
            raise FastSimClientError("operation_protocol_error", "submission did not return an operation_id")
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout_s
        current = operation
        while current.get("state") not in _TERMINAL_OPERATION_STATES:
            remaining = deadline - loop.time()
            if remaining <= 0.0:
                return {**current, "mcp_wait_timed_out": True, "mcp_wait_timeout_s": timeout_s}
            await asyncio.sleep(min(0.25, remaining))
            current = await self.request_json("GET", f"/api/v1/operations/{operation_id}")
        return current

    async def _request(
        self,
        method: str,
        path: str,
        *,
        params: list[tuple[str, str]] | None = None,
        json_body: object | None = None,
        headers: dict[str, str] | None = None,
        max_bytes: int,
    ) -> httpx.Response:
        _validate_request_path(path)
        canonical_method = method.upper()
        if canonical_method not in {"GET", "POST", "DELETE"}:
            raise ValueError("HTTP method is not part of the FastSim MCP boundary")
        query_items: list[tuple[str, str | int | float | bool | None]] | None = None
        if params is not None:
            query_items = [(key, value) for key, value in params]
        request = self._client.build_request(
            canonical_method,
            path,
            params=query_items,
            json=json_body,
            headers=headers,
        )
        try:
            response = await self._client.send(request, stream=True)
            try:
                content = await _read_limited(response, max_bytes)
            finally:
                await response.aclose()
        except httpx.TimeoutException:
            raise FastSimClientError("fastsim_timeout", "the FastSim HTTP request timed out", retryable=True) from None
        except httpx.NetworkError:
            raise FastSimClientError(
                "fastsim_unavailable",
                "the configured FastSim HTTP server is not reachable",
                retryable=True,
            ) from None
        except httpx.HTTPError:
            raise FastSimClientError(
                "fastsim_transport_error",
                "the FastSim HTTP transport failed",
                retryable=True,
            ) from None
        return httpx.Response(
            status_code=response.status_code,
            headers=response.headers,
            content=content,
            request=request,
        )


async def _read_limited(response: httpx.Response, max_bytes: int) -> bytes:
    declared = response.headers.get("content-length")
    if declared is not None:
        try:
            declared_size = int(declared)
        except ValueError:
            declared_size = -1
        if declared_size > max_bytes:
            raise FastSimClientError(
                "response_too_large",
                f"the FastSim response exceeds the MCP {max_bytes}-byte limit",
            )
    chunks: list[bytes] = []
    size = 0
    async for chunk in response.aiter_bytes():
        size += len(chunk)
        if size > max_bytes:
            raise FastSimClientError(
                "response_too_large",
                f"the FastSim response exceeds the MCP {max_bytes}-byte limit",
            )
        chunks.append(chunk)
    return b"".join(chunks)


def _parse_json_object(data: bytes, *, media_type: str) -> dict[str, object]:
    if media_type not in {"application/json", "application/problem+json"}:
        raise FastSimClientError(
            "unexpected_media_type",
            f"expected a JSON FastSim response, received {media_type or '<missing>'!r}",
        )
    try:
        value = json.loads(data)
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError):
        raise FastSimClientError("invalid_json_response", "the FastSim server returned invalid JSON") from None
    if type(value) is not dict or any(type(key) is not str for key in value):
        raise FastSimClientError("invalid_json_response", "the FastSim server returned a non-object JSON response")
    return value


def _http_error(status: int, payload: dict[str, object]) -> FastSimClientError:
    error = payload.get("error")
    request_id = payload.get("request_id")
    if type(error) is dict:
        code = error.get("code")
        message = error.get("message")
        retryable = error.get("retryable")
        details = error.get("details")
        if type(code) is str and type(message) is str and type(retryable) is bool:
            return FastSimClientError(
                code,
                message,
                status=status,
                retryable=retryable,
                request_id=request_id if type(request_id) is str else None,
                details=details if type(details) is dict else None,
            )
    return FastSimClientError(
        "fastsim_http_error",
        f"the FastSim server rejected the request with HTTP {status}",
        status=status,
        retryable=status == 429 or status >= 500,
    )


def _frame_metadata(headers: httpx.Headers) -> dict[str, object]:
    mappings = {
        "x-fastsim-run-id": ("run_id", str),
        "x-fastsim-entity-id": ("entity_id", str),
        "x-fastsim-generation": ("generation", int),
        "x-fastsim-tick": ("tick", int),
        "x-fastsim-sim-time-s": ("sim_time_s", float),
        "x-fastsim-node-count": ("node_count", int),
    }
    result: dict[str, object] = {}
    for header, (name, converter) in mappings.items():
        value = headers.get(header)
        if value is None:
            continue
        try:
            result[name] = converter(value)
        except ValueError:
            raise FastSimClientError("invalid_frame_metadata", f"FastSim returned an invalid {header} header") from None
    return result


def _media_type(value: str | None) -> str:
    return "" if value is None else value.split(";", 1)[0].strip().lower()


def _normalize_base_url(value: str) -> str:
    if type(value) is not str or not 1 <= len(value) <= 2048 or value != value.strip():
        raise ValueError("base_url must be a bounded exact URL")
    try:
        parsed = urlsplit(value)
        port = parsed.port
    except ValueError as exc:
        raise ValueError("base_url has an invalid authority") from exc
    if parsed.scheme not in {"http", "https"} or not parsed.hostname:
        raise ValueError("base_url must use http or https with an explicit host")
    if parsed.username is not None or parsed.password is not None or parsed.query or parsed.fragment:
        raise ValueError("base_url must not contain credentials, query, or fragment")
    if parsed.path not in {"", "/"}:
        raise ValueError("base_url must be an origin without a path prefix")
    if port is not None and not 1 <= port <= 65535:
        raise ValueError("base_url port is invalid")
    netloc = parsed.netloc
    return urlunsplit((parsed.scheme, netloc, "", "", ""))


def _validate_request_path(path: str) -> None:
    if type(path) is not str or len(path) > 2048 or _SAFE_PATH.fullmatch(path) is None:
        raise ValueError("FastSim request path is invalid")
    if any(segment in {".", ".."} for segment in path.split("/")):
        raise ValueError("FastSim request path must not contain traversal segments")


__all__ = (
    "API_VERSION",
    "BinaryResponse",
    "FastSimClientError",
    "FastSimHttpClient",
    "HttpClientSettings",
)
