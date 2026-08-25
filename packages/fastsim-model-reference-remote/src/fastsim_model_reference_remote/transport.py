"""Bounded asynchronous TCP transport for the reference remote model."""

from __future__ import annotations

import asyncio
import json
import math
import time
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import replace
from urllib.parse import urlsplit

from fastsim_model_transport_spi import (
    InferenceRequest,
    InferenceResponse,
    ModelTransport,
    ModelTransportDescriptor,
    model_transport_capability_digest,
    validate_response_basis,
)

from ._contract import REFERENCE_CODEC, TRANSPORT_ID, TRANSPORT_VERSION
from .wire import request_to_mapping, response_from_mapping

_DESCRIPTOR = ModelTransportDescriptor(
    component_id=TRANSPORT_ID,
    component_version=TRANSPORT_VERSION,
    request_codecs=(REFERENCE_CODEC,),
    response_codecs=(REFERENCE_CODEC,),
    capabilities=("remote", "tcp", "deadline", "cancel"),
    supports_cancel=True,
    max_inflight=1,
    config_schema={
        "type": "object",
        "required": ("endpoint",),
        "additionalProperties": False,
        "properties": {
            "endpoint": {"type": "string"},
            "connect_timeout_s": {"type": "number", "exclusiveMinimum": 0.0},
            "max_message_bytes": {"type": "integer", "minimum": 1024, "maximum": 16777216},
        },
    },
    distribution="fastsim-model-reference-remote",
    distribution_version=TRANSPORT_VERSION,
    entry_point_name=TRANSPORT_ID,
    entry_point_value="fastsim_model_reference_remote.transport:transport_factory",
)
_DESCRIPTOR = replace(_DESCRIPTOR, capability_digest=model_transport_capability_digest(_DESCRIPTOR))


class ReferenceTcpTransport:
    __slots__ = (
        "_active_request_id",
        "_active_task",
        "_connect_timeout_s",
        "_host",
        "_lock",
        "_max_message_bytes",
        "_opened",
        "_port",
        "_reader",
        "_writer",
    )

    def __init__(self, config: Mapping[str, object]) -> None:
        if set(config) - {"endpoint", "connect_timeout_s", "max_message_bytes"}:
            raise ValueError("reference transport config contains unknown fields")
        endpoint = config.get("endpoint")
        if type(endpoint) is not str:
            raise ValueError("reference transport endpoint is required")
        parsed = urlsplit(endpoint)
        if parsed.scheme != "tcp" or not parsed.hostname or parsed.port is None or parsed.path not in {"", "/"}:
            raise ValueError("reference transport endpoint must be tcp://host:port")
        self._host = parsed.hostname
        self._port = parsed.port
        self._connect_timeout_s = _positive_float(config.get("connect_timeout_s", 2.0), "connect_timeout_s")
        self._max_message_bytes = _bounded_int(
            config.get("max_message_bytes", 1_048_576), "max_message_bytes", 1024, 16_777_216
        )
        self._reader: asyncio.StreamReader | None = None
        self._writer: asyncio.StreamWriter | None = None
        self._opened = False
        self._lock = asyncio.Lock()
        self._active_request_id: str | None = None
        self._active_task: asyncio.Task[object] | None = None
        assert isinstance(self, ModelTransport)

    @property
    def descriptor(self) -> ModelTransportDescriptor:
        return _DESCRIPTOR

    async def open(self) -> None:
        if self._opened:
            return
        self._opened = True
        try:
            await self._connect(self._connect_timeout_s)
        except BaseException:
            self._opened = False
            raise

    async def infer(self, request: InferenceRequest) -> InferenceResponse:
        if not isinstance(request, InferenceRequest):
            raise TypeError("reference transport requires InferenceRequest")
        if request.payload_codec != REFERENCE_CODEC:
            raise ValueError("reference transport received an unsupported request codec")
        if not self._opened:
            raise RuntimeError("reference transport is not open")
        async with self._lock:
            remaining = _remaining_seconds(request.deadline_monotonic_ns)
            self._active_request_id = request.request_id
            current = asyncio.current_task()
            self._active_task = current
            try:
                if self._writer is None or self._reader is None or self._writer.is_closing():
                    await self._connect(min(remaining, self._connect_timeout_s))
                assert self._writer is not None and self._reader is not None
                encoded = (
                    json.dumps(
                        request_to_mapping(request),
                        sort_keys=True,
                        separators=(",", ":"),
                        ensure_ascii=True,
                        allow_nan=False,
                    ).encode("utf-8")
                    + b"\n"
                )
                if len(encoded) > self._max_message_bytes:
                    raise ValueError("reference inference request exceeds max_message_bytes")
                self._writer.write(encoded)
                await asyncio.wait_for(self._writer.drain(), _remaining_seconds(request.deadline_monotonic_ns))
                line = await asyncio.wait_for(
                    self._reader.readline(),
                    _remaining_seconds(request.deadline_monotonic_ns),
                )
                if not line:
                    raise ConnectionError("reference model service closed the connection")
                if len(line) > self._max_message_bytes or not line.endswith(b"\n"):
                    raise ValueError("reference inference response exceeds its bounded frame")
                decoded = json.loads(line)
                if not isinstance(decoded, dict):
                    raise ValueError("reference inference response must be a JSON object")
                response = response_from_mapping(decoded)
                validate_response_basis(request, response)
                if response.payload_codec != REFERENCE_CODEC:
                    raise ValueError("reference inference response codec is incompatible")
                return response
            except BaseException:
                # Once a request is written, every unsuccessful path may leave a
                # delayed response in the stream. Discard the connection so a
                # later request can never consume that stale response.
                with suppress(BaseException):
                    await self._disconnect()
                raise
            finally:
                self._active_request_id = None
                self._active_task = None

    async def cancel(self, request_id: str, timeout_s: float | None = None) -> bool:
        if type(request_id) is not str or not request_id:
            raise ValueError("reference transport cancel requires request_id")
        task = self._active_task
        if self._active_request_id != request_id or task is None or task.done():
            return False
        task.cancel()
        await self._disconnect()
        if timeout_s is not None:
            timeout = _positive_float(timeout_s, "cancel timeout_s")
            with suppress(asyncio.CancelledError, TimeoutError):
                await asyncio.wait_for(asyncio.shield(task), timeout)
        return True

    async def close(self) -> None:
        if not self._opened and self._writer is None:
            return
        self._opened = False
        task = self._active_task
        if task is not None and not task.done() and task is not asyncio.current_task():
            task.cancel()
        await self._disconnect()

    async def _connect(self, timeout_s: float) -> None:
        await self._disconnect()
        reader, writer = await asyncio.wait_for(
            asyncio.open_connection(self._host, self._port, limit=self._max_message_bytes + 1),
            timeout_s,
        )
        self._reader = reader
        self._writer = writer

    async def _disconnect(self) -> None:
        writer = self._writer
        self._reader = None
        self._writer = None
        if writer is None:
            return
        writer.close()
        with suppress(Exception):
            await writer.wait_closed()


class ReferenceTcpTransportFactory:
    @property
    def descriptor(self) -> ModelTransportDescriptor:
        return _DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> ReferenceTcpTransport:
        return ReferenceTcpTransport(config)


def transport_factory() -> ReferenceTcpTransportFactory:
    return ReferenceTcpTransportFactory()


def _remaining_seconds(deadline_monotonic_ns: int) -> float:
    remaining = (deadline_monotonic_ns - time.monotonic_ns()) / 1_000_000_000
    if remaining <= 0.0:
        raise TimeoutError("reference inference deadline expired")
    return remaining


def _positive_float(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{label} must be positive finite numeric")
    result = float(value)
    if not math.isfinite(result) or result <= 0.0:
        raise ValueError(f"{label} must be positive finite numeric")
    return result


def _bounded_int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{label} must be an integer in [{minimum}, {maximum}]")
    return value


__all__ = ("ReferenceTcpTransport", "ReferenceTcpTransportFactory", "transport_factory")
