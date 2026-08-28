"""Independent deterministic reference model process."""

from __future__ import annotations

import argparse
import asyncio
import json
import math
import os
import signal
from collections.abc import Mapping, Sequence
from contextlib import suppress
from pathlib import Path

from fastsim_control_source_spi import PortableValue
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse

from ._contract import REFERENCE_CODEC
from .wire import request_from_mapping, response_to_mapping

_TARGETS = (
    (0.25, -0.50, 0.20, -2.10, 0.15, 2.10, 0.50),
    (-0.20, -0.35, -0.25, -2.40, -0.10, 2.55, 0.85),
    (0.30, -0.65, 0.15, -2.00, 0.25, 2.35, 0.20),
    (0.10, -0.40, 0.00, -2.20, 0.00, 2.50, 0.55),
)


class DeterministicReferenceModelService:
    def __init__(
        self,
        *,
        host: str,
        port: int,
        max_message_bytes: int = 1_048_576,
        delay_first_s: float = 0.0,
        peer_clock_start_ns: int = 1,
    ) -> None:
        self._host = host
        self._port = port
        self._max_message_bytes = max_message_bytes
        self._delay_first_s = _non_negative_float(delay_first_s, "delay_first_s")
        self._peer_clock_ns = _positive_int(peer_clock_start_ns, "peer_clock_start_ns")
        self._server: asyncio.Server | None = None
        self._handlers: set[asyncio.Task[None]] = set()
        self._writers: set[asyncio.StreamWriter] = set()
        self._closing = False
        self._connection_sequence = 0
        self._requests = 0
        self._received_requests = 0

    @property
    def endpoint(self) -> str:
        server = self._server
        if server is None or not server.sockets:
            raise RuntimeError("reference model service is not started")
        address = server.sockets[0].getsockname()
        return f"tcp://{address[0]}:{address[1]}"

    @property
    def request_count(self) -> int:
        return self._requests

    async def start(self) -> None:
        if self._server is not None:
            return
        self._closing = False
        self._server = await asyncio.start_server(
            self._accept,
            self._host,
            self._port,
            limit=self._max_message_bytes + 1,
        )

    async def close(self) -> None:
        server = self._server
        self._server = None
        self._closing = True
        # Let already completed TCP handshakes reach ``_accept`` before the
        # listening socket is closed.  A client can complete ``open_connection``
        # one event-loop turn before the server callback becomes runnable.
        await asyncio.sleep(0)
        if server is not None:
            server.close()
        writers = tuple(self._writers)
        for writer in writers:
            writer.close()
        handlers = tuple(self._handlers)
        for task in handlers:
            if not task.done():
                task.cancel()
        if handlers:
            await asyncio.gather(*handlers, return_exceptions=True)
        self._handlers.difference_update(handlers)
        if writers:
            await asyncio.gather(*(writer.wait_closed() for writer in writers), return_exceptions=True)
        if server is not None:
            await server.wait_closed()

    def _accept(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        if self._closing:
            writer.close()
            return
        self._connection_sequence += 1
        self._writers.add(writer)
        task = asyncio.create_task(
            self._handle(reader, writer),
            name=f"fastsim-reference-model-client-{self._connection_sequence}",
        )
        self._handlers.add(task)
        task.add_done_callback(self._handler_done)

    def _handler_done(self, task: asyncio.Task[None]) -> None:
        self._handlers.discard(task)
        with suppress(asyncio.CancelledError, Exception):
            task.exception()

    async def _handle(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
        try:
            while True:
                line = await reader.readline()
                if not line:
                    return
                if len(line) > self._max_message_bytes or not line.endswith(b"\n"):
                    return
                decoded = json.loads(line)
                if not isinstance(decoded, dict):
                    return
                request = request_from_mapping(decoded)
                self._received_requests += 1
                if self._received_requests == 1 and self._delay_first_s > 0.0:
                    await asyncio.sleep(self._delay_first_s)
                response = self._infer(request)
                encoded = (
                    json.dumps(
                        response_to_mapping(response),
                        sort_keys=True,
                        separators=(",", ":"),
                        ensure_ascii=True,
                        allow_nan=False,
                    ).encode("utf-8")
                    + b"\n"
                )
                if len(encoded) > self._max_message_bytes:
                    return
                writer.write(encoded)
                await writer.drain()
        except (ConnectionError, OSError, ValueError, json.JSONDecodeError):
            return
        finally:
            self._writers.discard(writer)
            writer.close()
            with suppress(Exception):
                await writer.wait_closed()

    def _infer(self, request: InferenceRequest) -> InferenceResponse:
        if request.payload_codec != REFERENCE_CODEC or not isinstance(request.payload, Mapping):
            return self._error(request, "REFERENCE_CODEC_UNSUPPORTED")
        payload = request.payload
        if set(payload) != {
            "request_index",
            "observation_sequence",
            "sim_tick",
            "joint_positions",
            "horizon_frames",
            "frame_dt_s",
        }:
            return self._error(request, "REFERENCE_PAYLOAD_INVALID")
        request_index = _positive_int(payload["request_index"], "request_index")
        horizon = _positive_int(payload["horizon_frames"], "horizon_frames")
        frame_dt_s = _positive_float(payload["frame_dt_s"], "frame_dt_s")
        positions = _vector(payload["joint_positions"])
        target = _TARGETS[(request_index - 1) % len(_TARGETS)]
        if len(positions) != len(target):
            return self._error(request, "REFERENCE_JOINT_COUNT_UNSUPPORTED")
        frames: list[Mapping[str, PortableValue]] = []
        for index in range(horizon):
            fraction = (index + 1) / horizon
            values = tuple(start + (goal - start) * fraction for start, goal in zip(positions, target, strict=True))
            frames.append(
                {
                    "time_from_start_s": index * frame_dt_s,
                    "values": values,
                    "units": ("rad",) * len(values),
                }
            )
        self._requests += 1
        return InferenceResponse(
            response_id=f"response-{request.request_id}",
            request_id=request.request_id,
            trace_id=request.trace_id,
            run_id=request.run_id,
            generation=request.generation,
            observation_id=request.observation_id,
            produced_monotonic_ns=self._next_peer_timestamp(),
            payload_codec=REFERENCE_CODEC,
            payload={"request_index": request_index, "frames": tuple(frames)},
            metadata={"service_request_count": self._requests},
        )

    def _error(self, request: InferenceRequest, code: str) -> InferenceResponse:
        return InferenceResponse(
            response_id=f"response-{request.request_id}",
            request_id=request.request_id,
            trace_id=request.trace_id,
            run_id=request.run_id,
            generation=request.generation,
            observation_id=request.observation_id,
            produced_monotonic_ns=self._next_peer_timestamp(),
            payload_codec=REFERENCE_CODEC,
            payload=None,
            status="error",
            error_code=code,
        )

    def _next_peer_timestamp(self) -> int:
        value = self._peer_clock_ns
        self._peer_clock_ns += 1
        return value


async def _serve(args: argparse.Namespace) -> int:
    service = DeterministicReferenceModelService(
        host=args.host,
        port=args.port,
        max_message_bytes=args.max_message_bytes,
        delay_first_s=args.delay_first_s,
        peer_clock_start_ns=args.peer_clock_start_ns,
    )
    await service.start()
    ready = {"endpoint": service.endpoint, "pid": os.getpid()}
    if args.ready_file is not None:
        ready_path = Path(args.ready_file)
        pending_path = ready_path.with_name(f".{ready_path.name}.{os.getpid()}.tmp")
        pending_path.write_text(json.dumps(ready, sort_keys=True), encoding="utf-8")
        pending_path.replace(ready_path)
    print(json.dumps(ready, sort_keys=True), flush=True)
    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for signum in (signal.SIGINT, signal.SIGTERM):
        with suppress(NotImplementedError):
            loop.add_signal_handler(signum, stop.set)
    await stop.wait()
    await service.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the deterministic FastSim reference model service")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--max-message-bytes", type=int, default=1_048_576)
    parser.add_argument("--delay-first-s", type=float, default=0.0)
    parser.add_argument("--peer-clock-start-ns", type=int, default=1)
    parser.add_argument("--ready-file")
    args = parser.parse_args()
    return asyncio.run(_serve(args))


def _vector(value: object) -> tuple[float, ...]:
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ValueError("joint_positions must be a sequence")
    return tuple(_finite_float(item, "joint position") for item in value)


def _finite_float(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        raise ValueError(f"{label} must be finite numeric")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"{label} must be finite numeric")
    return result


def _positive_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result <= 0.0:
        raise ValueError(f"{label} must be positive")
    return result


def _non_negative_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result < 0.0:
        raise ValueError(f"{label} must be non-negative")
    return result


def _positive_int(value: object, label: str) -> int:
    if type(value) is not int or value <= 0:
        raise ValueError(f"{label} must be a positive integer")
    return value


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ("DeterministicReferenceModelService", "main")
