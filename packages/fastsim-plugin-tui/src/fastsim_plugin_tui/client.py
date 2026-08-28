"""Bounded asynchronous client for the public ``fastsim-http/1`` contract."""

from __future__ import annotations

import asyncio
import json
import math
import re
from pathlib import Path
from types import TracebackType
from typing import Any, Literal, cast
from urllib.parse import urlsplit, urlunsplit
from uuid import uuid4

import httpx

from .config import ClientConfig
from .errors import ApiFailure, ProtocolFailure, TransportFailure
from .models import (
    CameraFrame,
    EncodedCameraFrame,
    JointPathInput,
    JsonObject,
    PhysicalTracksInput,
    RequestStats,
)

API_VERSION = "fastsim-http/1"
_RETRYABLE_STATUS = frozenset({502, 503, 504})
_CAMERA_ID = re.compile(r"^sensors\.[A-Za-z][A-Za-z0-9_-]{0,127}$")


class FastSimHttpClient:
    """One connection pool with hard response, timeout, and concurrency bounds."""

    def __init__(
        self,
        config: ClientConfig,
        *,
        transport: httpx.AsyncBaseTransport | None = None,
    ) -> None:
        self.config = config
        headers = {"Accept": "application/json", "User-Agent": "fastsim-tui/0.1.2"}
        token = config.token_value()
        if token:
            headers["Authorization"] = f"Bearer {token}"
        timeout = httpx.Timeout(config.request_timeout_s, connect=config.connect_timeout_s)
        self._http = httpx.AsyncClient(
            base_url=config.base_url,
            headers=headers,
            timeout=timeout,
            transport=transport,
            limits=httpx.Limits(max_connections=8, max_keepalive_connections=4),
            follow_redirects=False,
        )
        self._closed = False
        self._started = 0
        self._completed = 0
        self._failed = 0
        self._in_flight = 0
        self._max_in_flight = 0

    async def __aenter__(self) -> FastSimHttpClient:
        return self

    async def __aexit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        del exc_type, exc, traceback
        await self.close()

    @property
    def closed(self) -> bool:
        return self._closed

    @property
    def stats(self) -> RequestStats:
        return RequestStats(
            started=self._started,
            completed=self._completed,
            failed=self._failed,
            in_flight=self._in_flight,
            max_in_flight=self._max_in_flight,
        )

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        await self._http.aclose()

    async def connect(self) -> tuple[JsonObject, JsonObject, JsonObject]:
        """Validate discovery without opening or starting a simulation."""

        discovery, capabilities, launch = await asyncio.gather(
            self.get_json("/api/v1"),
            self.get_json("/api/v1/capabilities"),
            self.get_json("/api/v1/launch"),
        )
        api_version = discovery.get("api_version")
        if api_version != API_VERSION:
            raise ProtocolFailure(f"expected {API_VERSION}, received {api_version!r}")
        return discovery, capabilities, launch

    async def get_json(
        self,
        path: str,
        *,
        params: dict[str, str | int | float | bool] | None = None,
        attempts: int | None = None,
        allow_status: frozenset[int] = frozenset(),
    ) -> JsonObject:
        maximum = self.config.get_retry_attempts if attempts is None else attempts
        delay = self.config.retry_initial_s
        last: BaseException | None = None
        for attempt in range(maximum):
            try:
                status, _, payload = await self._request_bytes("GET", path, params=params)
                if status in allow_status:
                    return _decode_json_object(payload)
                if status >= 400:
                    raise _api_failure(status, payload)
                return _decode_json_object(payload)
            except (httpx.TransportError, TransportFailure) as exc:
                last = exc
            except ApiFailure as exc:
                if exc.status_code not in _RETRYABLE_STATUS:
                    raise
                last = exc
            if attempt + 1 < maximum:
                await asyncio.sleep(delay)
                delay = min(delay * 2.0, 2.0)
        if isinstance(last, ApiFailure):
            raise last
        raise TransportFailure(f"GET {path} failed after {maximum} attempt(s)") from last

    async def post_json(
        self,
        path: str,
        *,
        payload: JsonObject | None = None,
        headers: dict[str, str] | None = None,
    ) -> JsonObject:
        # Mutations are never blindly retried. Their operation identity must remain
        # visible to the operator when a response is ambiguous.
        status, _, body = await self._request_bytes("POST", path, payload=payload, headers=headers)
        if status >= 400:
            raise _api_failure(status, body)
        return _decode_json_object(body)

    async def delete_json(self, path: str) -> JsonObject:
        status, _, body = await self._request_bytes("DELETE", path)
        if status >= 400:
            raise _api_failure(status, body)
        return _decode_json_object(body)

    async def health_live(self) -> JsonObject:
        return await self.get_json("/health/live", attempts=1, allow_status=frozenset({503}))

    async def health_ready(self) -> JsonObject:
        return await self.get_json("/health/ready", attempts=1, allow_status=frozenset({503}))

    async def run_info(self) -> JsonObject:
        return await self.get_json("/api/v1/run", attempts=1)

    async def capabilities(self) -> JsonObject:
        return await self.get_json("/api/v1/capabilities", attempts=1)

    async def launch_status(self) -> JsonObject:
        return await self.get_json("/api/v1/launch", attempts=1)

    async def realtime_ticket(self, *, client_id: str, origin: str) -> JsonObject:
        base = urlsplit(self.config.base_url)
        base_origin = urlunsplit((base.scheme, base.netloc, "", "", ""))
        fetch_site = "same-origin" if origin.rstrip("/") == base_origin.rstrip("/") else "cross-site"
        return await self.post_json(
            "/api/v1/realtime/tickets",
            payload={
                "schema": "fastsim-realtime-ticket/1",
                "client_id": client_id,
                "protocol": "fastsim-realtime/1",
                "future": True,
            },
            headers={
                "Origin": origin,
                "Sec-Fetch-Site": fetch_site,
                "Sec-Fetch-Mode": "cors",
                "Sec-Fetch-Dest": "empty",
            },
        )

    async def process_metrics(self) -> JsonObject:
        value = await self.get_json("/api/v1/metrics/process", attempts=1)
        _validate_consumed_metrics(value)
        return value

    async def logs(self, *, after_sequence: int = 0, limit: int = 200) -> JsonObject:
        return await self.get_json(
            "/api/v1/logs",
            params={"after_sequence": after_sequence, "limit": min(max(limit, 1), 500)},
            attempts=1,
        )

    async def state(self) -> JsonObject:
        return await self.get_json("/api/v1/state", attempts=1)

    async def control_state(self) -> JsonObject:
        return await self.get_json("/api/v1/control/state", attempts=1)

    async def control_targets(self) -> JsonObject:
        return await self.get_json("/api/v1/control/targets", attempts=1)

    async def plugin_status(self) -> JsonObject:
        return await self.get_json("/api/v1/plugins/status", attempts=1)

    async def plugin_events(self, *, after_sequence: int, limit: int = 100) -> JsonObject:
        return await self.get_json(
            "/api/v1/plugins/events",
            params={"after_sequence": after_sequence, "limit": min(max(limit, 1), 200)},
            attempts=1,
        )

    async def operations(self, *, offset: int = 0) -> JsonObject:
        return await self.get_json(
            "/api/v1/operations",
            params={"offset": max(offset, 0), "limit": self.config.operation_limit},
            attempts=1,
        )

    async def operation(self, operation_id: str) -> JsonObject:
        _validate_operation_id(operation_id)
        return await self.get_json(f"/api/v1/operations/{operation_id}", attempts=1)

    async def scene_catalog(self, *, offset: int = 0) -> JsonObject:
        return await self.get_json(
            "/api/v1/scene/catalog",
            params={"offset": max(offset, 0), "limit": self.config.scene_limit},
            attempts=1,
        )

    async def scene_state(self) -> JsonObject:
        return await self.get_json("/api/v1/scene/state", attempts=1)

    async def lifecycle(self, action: str, *, generation: int | None, count: int = 1) -> JsonObject:
        if action not in {"prepare", "start", "pause", "resume", "step", "reset", "stop", "close"}:
            raise ValueError(f"unsupported lifecycle action: {action}")
        headers = _mutation_headers(generation, idempotency=False)
        payload: JsonObject | None = {"count": count} if action == "step" else None
        return await self.post_json(f"/api/v1/run/{action}", payload=payload, headers=headers)

    async def launch_server_path(
        self,
        *,
        root: str,
        config_path: str,
        target_state: Literal["open", "prepared", "running"] = "running",
    ) -> JsonObject:
        payload: JsonObject = {
            "schema": "fastsim-run-launch/1",
            "source": {"kind": "server_path", "root": root, "config": config_path},
            "target_state": target_state,
        }
        return await self.post_json(
            "/api/v1/run/launch", payload=payload, headers=_mutation_headers(None, idempotency=True)
        )

    async def launch_upload(
        self,
        path: Path,
        *,
        target_state: Literal["open", "prepared", "running"] = "running",
    ) -> JsonObject:
        content = await asyncio.to_thread(_read_bounded_utf8, path, self.config.max_json_bytes)
        payload: JsonObject = {
            "schema": "fastsim-run-launch/1",
            "source": {"kind": "upload", "filename": path.name, "content": content},
            "target_state": target_state,
        }
        return await self.post_json(
            "/api/v1/run/launch", payload=payload, headers=_mutation_headers(None, idempotency=True)
        )

    async def submit_joint_path(self, value: JointPathInput, *, generation: int | None) -> JsonObject:
        payload = cast(JsonObject, value.model_dump(mode="json"))
        return await self.post_json(
            "/api/v1/control/joint-paths",
            payload=payload,
            headers=_mutation_headers(generation, idempotency=True),
        )

    async def submit_tracks(self, value: PhysicalTracksInput, *, generation: int | None) -> JsonObject:
        payload = cast(JsonObject, value.model_dump(mode="json"))
        return await self.post_json(
            "/api/v1/control/tracks",
            payload=payload,
            headers=_mutation_headers(generation, idempotency=True),
        )

    async def cancel_operation(self, operation_id: str) -> JsonObject:
        _validate_operation_id(operation_id)
        return await self.delete_json(f"/api/v1/operations/{operation_id}")

    async def camera_encoded(
        self,
        entity_id: str,
        *,
        encoding: Literal["jpeg", "png"] | None = None,
    ) -> EncodedCameraFrame:
        if _CAMERA_ID.fullmatch(entity_id) is None:
            raise ValueError("camera entity id must match sensors.<name>")
        selected = self.config.camera_format if encoding is None else encoding
        status, headers, data = await self._request_bytes("GET", f"/api/v1/cameras/{entity_id}/{selected}", binary=True)
        if status >= 400:
            raise _api_failure(status, data)
        expected_media: Literal["image/jpeg", "image/png"] = "image/jpeg" if selected == "jpeg" else "image/png"
        media_type = headers.get("content-type", "").split(";", 1)[0].lower()
        if media_type != expected_media:
            raise ProtocolFailure(f"camera response expected {expected_media}, received {media_type or 'none'}")
        try:
            width = int(headers["x-fastsim-width"])
            height = int(headers["x-fastsim-height"])
            generation = int(headers["x-fastsim-generation"])
            tick = int(headers["x-fastsim-tick"])
        except (KeyError, ValueError) as exc:
            raise ProtocolFailure("camera response is missing valid FastSim frame headers") from exc
        sim_time_s = _optional_finite_header_float(headers, "x-fastsim-sim-time-s")
        return EncodedCameraFrame(
            entity_id=headers.get("x-fastsim-entity-id", entity_id),
            media_type=expected_media,
            width=width,
            height=height,
            generation=generation,
            tick=tick,
            data=data,
            sim_time_s=sim_time_s,
            run_id=headers.get("x-fastsim-run-id"),
        )

    async def camera_rgb(self, entity_id: str) -> CameraFrame:
        if _CAMERA_ID.fullmatch(entity_id) is None:
            raise ValueError("camera entity id must match sensors.<name>")
        status, headers, data = await self._request_bytes("GET", f"/api/v1/cameras/{entity_id}/rgb", binary=True)
        if status >= 400:
            raise _api_failure(status, data)
        try:
            width = int(headers["x-fastsim-width"])
            height = int(headers["x-fastsim-height"])
            generation = int(headers["x-fastsim-generation"])
            tick = int(headers["x-fastsim-tick"])
        except (KeyError, ValueError) as exc:
            raise ProtocolFailure("camera response is missing valid FastSim frame headers") from exc
        sim_time_s = _optional_finite_header_float(headers, "x-fastsim-sim-time-s")
        return CameraFrame(
            entity_id=headers.get("x-fastsim-entity-id", entity_id),
            width=width,
            height=height,
            generation=generation,
            tick=tick,
            data=data,
            sim_time_s=sim_time_s,
            run_id=headers.get("x-fastsim-run-id"),
        )

    async def _request_bytes(
        self,
        method: str,
        path: str,
        *,
        params: dict[str, str | int | float | bool] | None = None,
        payload: JsonObject | None = None,
        headers: dict[str, str] | None = None,
        binary: bool = False,
    ) -> tuple[int, httpx.Headers, bytes]:
        if self._closed:
            raise TransportFailure("HTTP client is closed")
        self._started += 1
        self._in_flight += 1
        self._max_in_flight = max(self._max_in_flight, self._in_flight)
        maximum = self.config.max_binary_bytes if binary else self.config.max_json_bytes
        try:
            request = self._http.build_request(method, path, params=params, json=payload, headers=headers)
            async with asyncio.timeout(self.config.request_timeout_s):
                response = await self._http.send(request, stream=True)
                try:
                    declared = response.headers.get("content-length")
                    if declared is not None and int(declared) > maximum:
                        raise ProtocolFailure(f"response exceeds the {maximum}-byte client limit")
                    chunks: list[bytes] = []
                    length = 0
                    async for chunk in response.aiter_bytes():
                        length += len(chunk)
                        if length > maximum:
                            raise ProtocolFailure(f"response exceeds the {maximum}-byte client limit")
                        chunks.append(chunk)
                    body = b"".join(chunks)
                finally:
                    await response.aclose()
            self._completed += 1
            return response.status_code, response.headers, body
        except TimeoutError as exc:
            self._failed += 1
            raise TransportFailure(f"{method} {path} exceeded {self.config.request_timeout_s:g}s") from exc
        except httpx.TransportError as exc:
            self._failed += 1
            raise TransportFailure(f"{method} {path} transport failed: {exc}") from exc
        except BaseException:
            self._failed += 1
            raise
        finally:
            self._in_flight -= 1


def _mutation_headers(generation: int | None, *, idempotency: bool) -> dict[str, str]:
    headers: dict[str, str] = {}
    if idempotency:
        headers["Idempotency-Key"] = f"tui-{uuid4()}"
    if generation is not None:
        headers["X-FastSim-Slot-Generation"] = str(generation)
    return headers


def _validate_operation_id(operation_id: str) -> None:
    if len(operation_id) != 36 or any(character not in "0123456789abcdef-" for character in operation_id):
        raise ValueError("operation_id must be a lowercase UUID")


def _read_bounded_utf8(path: Path, maximum: int) -> str:
    if path.suffix.lower() not in {".yaml", ".yml", ".json", ".toml"}:
        raise ValueError("uploaded configuration must be YAML, JSON, or TOML")
    with path.open("rb") as stream:
        payload = stream.read(maximum + 1)
    if len(payload) > maximum:
        raise ValueError(f"configuration exceeds the {maximum}-byte client limit")
    try:
        return payload.decode("utf-8")
    except UnicodeDecodeError as exc:
        raise ValueError("configuration must be UTF-8") from exc


def _decode_json_object(payload: bytes) -> JsonObject:
    try:
        value: Any = json.loads(payload, parse_constant=_reject_json_constant)
    except (UnicodeDecodeError, json.JSONDecodeError, RecursionError, ValueError) as exc:
        raise ProtocolFailure("response is not valid UTF-8 JSON") from exc
    if not isinstance(value, dict):
        raise ProtocolFailure("response JSON root must be an object")
    return cast(JsonObject, value)


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"non-finite JSON constant: {value}")


def _optional_finite_header_float(headers: httpx.Headers, name: str) -> float | None:
    raw = headers.get(name)
    if raw is None:
        return None
    try:
        value = float(raw)
    except ValueError as exc:
        raise ProtocolFailure(f"camera response has an invalid {name} header") from exc
    if not math.isfinite(value):
        raise ProtocolFailure(f"camera response has a non-finite {name} header")
    return value


def _validate_consumed_metrics(value: JsonObject) -> None:
    pid = value.get("pid")
    if pid is not None and (type(pid) is not int or pid < 0):
        raise ProtocolFailure("process metrics pid must be a non-negative integer")
    for key in ("cpu_percent", "rss_bytes", "gpu_memory_bytes"):
        raw = value.get(key)
        if raw is None:
            continue
        if not isinstance(raw, (int, float)) or isinstance(raw, bool) or not math.isfinite(float(raw)):
            raise ProtocolFailure(f"process metrics {key} must be a finite number")
        if key.endswith("_bytes") and float(raw) < 0.0:
            raise ProtocolFailure(f"process metrics {key} cannot be negative")


def _api_failure(status: int, payload: bytes) -> ApiFailure:
    code = f"http_{status}"
    message = "the FastSim Server rejected the request"
    retryable = status in _RETRYABLE_STATUS
    request_id: str | None = None
    try:
        value = _decode_json_object(payload)
        error = value.get("error")
        if isinstance(error, dict):
            raw_code = error.get("code")
            raw_message = error.get("message")
            raw_retryable = error.get("retryable")
            if isinstance(raw_code, str):
                code = raw_code
            if isinstance(raw_message, str):
                message = raw_message
            if type(raw_retryable) is bool:
                retryable = raw_retryable
        raw_request_id = value.get("request_id")
        if isinstance(raw_request_id, str):
            request_id = raw_request_id
    except ProtocolFailure:
        pass
    return ApiFailure(status, code, message, retryable, request_id)


__all__ = ("API_VERSION", "FastSimHttpClient")
