"""Demand-driven client for the public ``fastsim-realtime/1`` protocol."""

from __future__ import annotations

import asyncio
import copy
import json
from collections import deque
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field, replace
from types import MappingProxyType
from typing import Any, cast
from urllib.parse import urlsplit, urlunsplit
from uuid import uuid4

import websockets
from websockets.typing import Origin, Subprotocol

from .client import FastSimHttpClient
from .config import ClientConfig
from .errors import ClientFailure, ProtocolFailure, TransportFailure
from .models import JsonObject, JsonValue

REALTIME_SCHEMA = "fastsim-realtime/1"
WEBSOCKET_SUBPROTOCOL = "fastsim.realtime.v1"
RUN_SCOPED_CHANNELS = frozenset({"state", "scene", "control_state", "control_applied", "plugin"})
RUN_SCOPED_STREAMS = frozenset(
    {
        "state",
        "scene/scenario",
        "scene/catalog",
        "scene/state",
        "control_state",
        "control_applied",
        "plugin/status",
        "plugin/event",
    }
)
CHANNEL_STREAMS: dict[str, tuple[str, ...]] = {
    "run": ("run",),
    "state": ("state",),
    "scene": ("scene/scenario", "scene/catalog", "scene/state"),
    "control_state": ("control_state",),
    "control_applied": ("control_applied",),
    "plugin": ("plugin/status", "plugin/event"),
    "operation": ("operation",),
    "log": ("log",),
    "metrics": ("metrics",),
}


@dataclass(frozen=True, slots=True)
class RealtimeSnapshot:
    sequence: int = 0
    connection_state: str = "disconnected"
    slot_generation: int = 0
    server_epoch: str | None = None
    streams: Mapping[str, JsonValue] = field(default_factory=dict)
    stream_sequences: Mapping[str, int] = field(default_factory=dict)
    errors: tuple[str, ...] = ()


class FastSimRealtimeClient:
    """One bounded reconnecting session with demand-selected subscriptions."""

    def __init__(
        self,
        client: FastSimHttpClient,
        config: ClientConfig,
        *,
        discovery: JsonObject,
        capabilities: JsonObject,
        slot_generation: int = 0,
    ) -> None:
        self.client = client
        self.config = config
        self._discovery = discovery
        self._capabilities = capabilities
        self._client_id = f"fastsim-tui-{uuid4().hex}"
        self._desired: dict[str, JsonObject] = {"run": {"delta": True, "max_hz": 4.0}}
        self._active: dict[str, str] = {}
        self._pending: set[str] = set()
        self._socket: Any | None = None
        self._task: asyncio.Task[None] | None = None
        self._stop = asyncio.Event()
        self._changed = asyncio.Event()
        self._condition = asyncio.Condition()
        self._snapshot = RealtimeSnapshot(slot_generation=slot_generation)
        self._streams: dict[str, JsonValue] = {}
        self._revisions: dict[str, int] = {}
        self._cursors: dict[str, int] = {}
        self._errors: deque[str] = deque(maxlen=100)
        self._send_lock = asyncio.Lock()
        self._request_channels: dict[str, str] = {}
        self._ended_generation: dict[str, int] = {}

    @property
    def latest(self) -> RealtimeSnapshot:
        return self._snapshot

    @property
    def running(self) -> bool:
        return self._task is not None and not self._task.done()

    @property
    def active_channels(self) -> frozenset[str]:
        return frozenset(self._active)

    @property
    def desired_channels(self) -> frozenset[str]:
        return frozenset(self._desired)

    async def start(self) -> None:
        if self.running:
            return
        feature = self._realtime_feature()
        if feature.get("enabled") is not True or feature.get("protocol") != REALTIME_SCHEMA:
            raise ProtocolFailure("FastSim Server does not advertise fastsim-realtime/1")
        self._stop.clear()
        self._changed.set()
        self._task = asyncio.create_task(self._supervise(), name="fastsim-tui-realtime")
        await self._wait_for_session()

    async def stop(self) -> None:
        task = self._task
        self._task = None
        self._stop.set()
        self._changed.set()
        socket = self._socket
        self._socket = None
        if socket is not None:
            await socket.close()
        if task is not None:
            task.cancel()
            await asyncio.gather(task, return_exceptions=True)
        self._active.clear()
        self._pending.clear()
        self._ended_generation.clear()
        await self._publish(connection_state="disconnected")

    async def set_channels(self, channels: Mapping[str, Mapping[str, object]] | Iterable[str]) -> None:
        desired: dict[str, JsonObject] = {"run": {"delta": True, "max_hz": 4.0}}
        if isinstance(channels, Mapping):
            for channel, options in channels.items():
                desired[channel] = _portable_object(options)
        else:
            for channel in channels:
                desired[channel] = _default_options(channel)
        unsupported = set(desired) - set(CHANNEL_STREAMS)
        if unsupported:
            raise ValueError(f"unsupported realtime channels: {', '.join(sorted(unsupported))}")
        self._desired = desired
        self._changed.set()
        await self._reconcile()

    async def wait_for_update(self, after_sequence: int, timeout: float | None = None) -> RealtimeSnapshot:
        async def wait() -> RealtimeSnapshot:
            async with self._condition:
                await self._condition.wait_for(lambda: self._snapshot.sequence > after_sequence or not self.running)
                return self._snapshot

        if timeout is None:
            return await wait()
        async with asyncio.timeout(timeout):
            return await wait()

    async def _wait_for_session(self) -> None:
        deadline = asyncio.get_running_loop().time() + self.config.realtime_open_timeout_s
        sequence = self._snapshot.sequence
        while asyncio.get_running_loop().time() < deadline:
            try:
                snapshot = await self.wait_for_update(
                    sequence, timeout=max(0.05, deadline - asyncio.get_running_loop().time())
                )
            except TimeoutError:
                break
            sequence = snapshot.sequence
            if snapshot.connection_state == "connected":
                return
            if snapshot.connection_state == "failed":
                break
        await self.stop()
        detail = self._errors[-1] if self._errors else "session handshake timed out"
        raise TransportFailure(f"fastsim-realtime/1 connection failed: {detail}")

    async def _supervise(self) -> None:
        delay = self.config.reconnect_initial_s
        first = True
        try:
            while not self._stop.is_set():
                await self._publish(connection_state="connecting" if first else "reconnecting")
                try:
                    await self._session()
                    delay = self.config.reconnect_initial_s
                except asyncio.CancelledError:
                    raise
                except Exception as exc:
                    self._record_error(f"realtime: {type(exc).__name__}: {exc}")
                    await self._publish(connection_state="degraded")
                finally:
                    self._socket = None
                    self._active.clear()
                    self._pending.clear()
                    self._request_channels.clear()
                if self._stop.is_set():
                    break
                await self._publish(connection_state="reconnecting")
                try:
                    await asyncio.wait_for(self._changed.wait(), timeout=delay)
                    self._changed.clear()
                except TimeoutError:
                    pass
                delay = min(delay * 2.0, self.config.reconnect_max_s)
                first = False
        finally:
            if not self._stop.is_set():
                await self._publish(connection_state="failed")

    async def _session(self) -> None:
        origin = self.config.origin()
        ticket_document = await self.client.realtime_ticket(client_id=self._client_id, origin=origin)
        ticket = ticket_document.get("ticket")
        endpoint = ticket_document.get("websocket_endpoint", self._discovery.get("realtime_websocket"))
        if type(ticket) is not str or type(endpoint) is not str:
            raise ProtocolFailure("realtime ticket response is missing ticket or endpoint")
        url = _websocket_url(self.config.base_url, endpoint)
        async with cast(
            Any,
            websockets.connect(
                url,
                origin=cast(Origin, origin),
                subprotocols=[cast(Subprotocol, WEBSOCKET_SUBPROTOCOL)],
                open_timeout=self.config.realtime_open_timeout_s,
                close_timeout=2.0,
                ping_interval=None,
                max_size=4 * 1024 * 1024,
                max_queue=32,
            ),
        ) as socket:
            self._socket = socket
            request = f"session-{uuid4().hex}"
            opening: JsonObject = {
                "schema": REALTIME_SCHEMA,
                "type": "session.open",
                "request_id": request,
                "ticket": ticket,
                "client": {"id": self._client_id, "name": "FastSim TUI", "version": "0.1.2"},
            }
            if self._snapshot.server_epoch is not None and self._cursors:
                opening["resume"] = {
                    "server_epoch": self._snapshot.server_epoch,
                    "cursors": dict(self._cursors),
                }
            await socket.send(_encode(opening))
            accepted = _decode(await asyncio.wait_for(socket.recv(), timeout=self.config.realtime_open_timeout_s))
            if accepted.get("type") != "session.accepted" or accepted.get("request_id") != request:
                raise ProtocolFailure("realtime session did not return session.accepted")
            server_epoch = accepted.get("server_epoch")
            generation = accepted.get("slot_generation")
            resume = accepted.get("resume")
            if isinstance(resume, dict) and resume.get("status") == "reset":
                self._cursors.clear()
                self._revisions.clear()
                self._streams.clear()
            self._set_generation(generation if type(generation) is int else 0)
            await self._publish(
                connection_state="connected",
                server_epoch=server_epoch if type(server_epoch) is str else None,
            )
            self._changed.clear()
            await self._reconcile()
            while not self._stop.is_set():
                receive = asyncio.create_task(socket.recv())
                changed = asyncio.create_task(self._changed.wait())
                try:
                    done, pending = await asyncio.wait((receive, changed), return_when=asyncio.FIRST_COMPLETED)
                except BaseException:
                    receive.cancel()
                    changed.cancel()
                    await asyncio.gather(receive, changed, return_exceptions=True)
                    raise
                for task in pending:
                    task.cancel()
                await asyncio.gather(*pending, return_exceptions=True)
                if receive in done:
                    await self._handle(_decode(receive.result()))
                if changed in done:
                    self._changed.clear()
                    await self._reconcile()

    async def _handle(self, message: JsonObject) -> None:
        message_type = message.get("type")
        if message.get("schema") != REALTIME_SCHEMA or type(message_type) is not str:
            raise ProtocolFailure("realtime message has an invalid schema or type")
        if message_type == "session.heartbeat":
            nonce = message.get("nonce")
            if type(nonce) is str:
                await self._send(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "session.heartbeat_ack",
                        "nonce": nonce,
                    }
                )
            return
        if message_type == "subscription.accepted":
            request = message.get("request_id")
            subscription = message.get("subscription_id")
            if type(request) is str and type(subscription) is str:
                channel = self._request_channels.pop(request, None)
                if channel is not None:
                    self._pending.discard(channel)
                    self._active[channel] = subscription
            return
        if message_type == "generation.changed":
            payload = message.get("payload")
            generation = payload.get("generation") if isinstance(payload, dict) else None
            if type(generation) is int:
                self._set_generation(generation)
                await self._publish()
            return
        if message_type in {"subscription.closed", "subscription.ended"}:
            subscription = message.get("subscription_id")
            ended = next((channel for channel, value in self._active.items() if value == subscription), None)
            if ended is not None:
                self._active.pop(ended, None)
                if message_type == "subscription.ended":
                    self._ended_generation[ended] = self._snapshot.slot_generation
                    if message.get("reason") == "slot_generation_changed":
                        await self._refresh_generation_once()
                self._changed.set()
            return
        if message_type == "error":
            error = message.get("error")
            code = error.get("code") if isinstance(error, dict) else "realtime_error"
            detail = error.get("message") if isinstance(error, dict) else "realtime request failed"
            self._record_error(f"{code}: {detail}")
            request = message.get("request_id")
            if type(request) is str:
                channel = self._request_channels.pop(request, None)
                if channel is not None:
                    self._pending.discard(channel)
            if code == "stale_slot_generation":
                await self._refresh_generation_once()
            await self._publish()
            return
        if message_type == "stream.reset":
            stream = message.get("stream")
            if type(stream) is str:
                self._streams.pop(stream, None)
                self._revisions.pop(stream, None)
                self._cursors.pop(stream, None)
                await self._send(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "stream.resync",
                        "request_id": f"resync-{uuid4().hex}",
                        "stream": stream,
                    }
                )
            return
        if message_type not in {"stream.snapshot", "stream.delta"}:
            return
        stream = message.get("stream")
        payload = message.get("payload")
        sequence = message.get("sequence")
        if type(stream) is not str or not isinstance(payload, dict) or type(sequence) is not int:
            raise ProtocolFailure("realtime stream message is malformed")
        revision = payload.get("revision")
        if type(revision) is not int:
            raise ProtocolFailure("realtime stream revision is missing")
        if message_type == "stream.snapshot":
            value = payload.get("value")
        else:
            base = payload.get("base_revision")
            patch = payload.get("patch")
            if base != self._revisions.get(stream) or not isinstance(patch, list) or stream not in self._streams:
                await self._send(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "stream.resync",
                        "request_id": f"resync-{uuid4().hex}",
                        "stream": stream,
                    }
                )
                return
            value = _apply_patch(self._streams[stream], patch)
        self._streams[stream] = value
        self._revisions[stream] = revision
        self._cursors[stream] = sequence
        if stream == "run" and isinstance(value, dict):
            run = value.get("run")
            launch = value.get("launch")
            generation = None
            if isinstance(run, dict):
                generation = run.get("slot_generation")
            if type(generation) is not int and isinstance(launch, dict):
                generation = launch.get("generation")
            if type(generation) is int:
                self._set_generation(generation)
        await self._publish()

    async def _refresh_generation_once(self) -> None:
        try:
            run = await self.client.run_info()
            generation = run.get("slot_generation")
            if type(generation) is int:
                self._set_generation(generation)
        except ClientFailure as exc:
            self._record_error(f"generation refresh: {exc}")
        self._changed.set()

    def _set_generation(self, generation: int) -> None:
        if generation < 0 or generation == self._snapshot.slot_generation:
            return
        self._snapshot = replace(self._snapshot, slot_generation=generation)
        self._ended_generation.clear()
        for channel in tuple(self._active):
            if channel in RUN_SCOPED_CHANNELS:
                self._active.pop(channel, None)
        self._pending.difference_update(RUN_SCOPED_CHANNELS)
        for stream in RUN_SCOPED_STREAMS:
            self._streams.pop(stream, None)
            self._revisions.pop(stream, None)
            self._cursors.pop(stream, None)
        self._changed.set()

    async def _reconcile(self) -> None:
        if self._socket is None:
            return
        for channel in tuple(self._active):
            if channel not in self._desired:
                subscription = self._active.pop(channel)
                await self._send(
                    {
                        "schema": REALTIME_SCHEMA,
                        "type": "subscription.close",
                        "request_id": f"close-{uuid4().hex}",
                        "subscription_id": subscription,
                    }
                )
        for channel, options in self._desired.items():
            if channel in self._active or channel in self._pending:
                continue
            if self._ended_generation.get(channel) == self._snapshot.slot_generation:
                continue
            if channel in RUN_SCOPED_CHANNELS and self._snapshot.slot_generation <= 0:
                continue
            request = f"open-{channel}-{uuid4().hex}"
            message: JsonObject = {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.open",
                "request_id": request,
                "channel": channel,
                "options": options,
            }
            if channel in RUN_SCOPED_CHANNELS:
                message["expected_generation"] = self._snapshot.slot_generation
            self._request_channels[request] = channel
            self._pending.add(channel)
            await self._send(message)

    async def _send(self, value: Mapping[str, object]) -> None:
        socket = self._socket
        if socket is None:
            return
        async with self._send_lock:
            await socket.send(_encode(value))

    async def _publish(
        self,
        *,
        connection_state: str | None = None,
        server_epoch: str | None = None,
    ) -> None:
        self._snapshot = RealtimeSnapshot(
            sequence=self._snapshot.sequence + 1,
            connection_state=connection_state or self._snapshot.connection_state,
            slot_generation=self._snapshot.slot_generation,
            server_epoch=server_epoch if server_epoch is not None else self._snapshot.server_epoch,
            # Stream values are replaced atomically; JSON Patch creates a copy before
            # applying edits. A top-level read-only snapshot avoids deep-copying an
            # unchanged scene catalog on every high-rate state message.
            streams=MappingProxyType(dict(self._streams)),
            stream_sequences=MappingProxyType(dict(self._cursors)),
            errors=tuple(self._errors),
        )
        async with self._condition:
            self._condition.notify_all()

    def _record_error(self, message: str) -> None:
        if not self._errors or self._errors[-1] != message:
            self._errors.append(message)

    def _realtime_feature(self) -> JsonObject:
        features = self._capabilities.get("features")
        if not isinstance(features, dict):
            return {}
        realtime = features.get("realtime")
        return realtime if isinstance(realtime, dict) else {}


def _default_options(channel: str) -> JsonObject:
    rates = {
        "run": 4.0,
        "state": 20.0,
        "scene": 10.0,
        "control_state": 20.0,
        "control_applied": 30.0,
        "plugin": 4.0,
        "operation": 4.0,
        "log": 4.0,
        "metrics": 1.0,
    }
    return {"delta": channel not in {"log", "control_applied"}, "max_hz": rates[channel]}


def _websocket_url(base_url: str, endpoint: str) -> str:
    base = urlsplit(base_url)
    scheme = "wss" if base.scheme == "https" else "ws"
    path = endpoint if endpoint.startswith("/") else f"/{endpoint}"
    return urlunsplit((scheme, base.netloc, path, "", ""))


def _portable_object(value: Mapping[str, object]) -> JsonObject:
    encoded = json.dumps(dict(value), ensure_ascii=False, allow_nan=False, separators=(",", ":"))
    decoded = json.loads(encoded)
    if not isinstance(decoded, dict):
        raise ValueError("subscription options must be a JSON object")
    return cast(JsonObject, decoded)


def _encode(value: Mapping[str, object]) -> str:
    return json.dumps(dict(value), ensure_ascii=False, allow_nan=False, separators=(",", ":"), sort_keys=True)


def _decode(value: object) -> JsonObject:
    if type(value) is not str or len(value.encode("utf-8")) > 4 * 1024 * 1024:
        raise ProtocolFailure("realtime message must be bounded JSON text")
    try:
        decoded = json.loads(value, parse_constant=_reject_json_constant)
    except (UnicodeError, json.JSONDecodeError, RecursionError, ValueError) as exc:
        raise ProtocolFailure("realtime message is not valid JSON") from exc
    if not isinstance(decoded, dict):
        raise ProtocolFailure("realtime message root must be an object")
    return cast(JsonObject, decoded)


def _reject_json_constant(value: str) -> None:
    raise ValueError(f"non-finite JSON constant: {value}")


def _apply_patch(value: JsonValue, operations: Sequence[object]) -> JsonValue:
    result = copy.deepcopy(value)
    for raw in operations:
        if not isinstance(raw, dict):
            raise ProtocolFailure("realtime JSON patch contains a non-object operation")
        operation = raw.get("op")
        path = raw.get("path")
        if operation not in {"add", "remove", "replace"} or type(path) is not str:
            raise ProtocolFailure("realtime JSON patch operation is unsupported")
        if path == "":
            result = None if operation == "remove" else cast(JsonValue, copy.deepcopy(raw.get("value")))
            continue
        if not path.startswith("/"):
            raise ProtocolFailure("realtime JSON patch path must be a JSON pointer")
        tokens = [_unescape_pointer(item) for item in path.removeprefix("/").split("/")]
        parent: Any = result
        for token in tokens[:-1]:
            if isinstance(parent, list):
                parent = parent[int(token)]
            elif isinstance(parent, dict):
                parent = parent[token]
            else:
                raise ProtocolFailure("realtime JSON patch path is invalid")
        leaf = tokens[-1]
        if isinstance(parent, list):
            index = len(parent) if leaf == "-" else int(leaf)
            if operation == "add":
                parent.insert(index, copy.deepcopy(raw.get("value")))
            elif operation == "remove":
                parent.pop(index)
            else:
                parent[index] = copy.deepcopy(raw.get("value"))
        elif isinstance(parent, dict):
            if operation == "remove":
                parent.pop(leaf, None)
            else:
                parent[leaf] = copy.deepcopy(raw.get("value"))
        else:
            raise ProtocolFailure("realtime JSON patch parent is invalid")
    return result


def _unescape_pointer(value: str) -> str:
    return value.replace("~1", "/").replace("~0", "~")


__all__ = (
    "CHANNEL_STREAMS",
    "FastSimRealtimeClient",
    "REALTIME_SCHEMA",
    "RealtimeSnapshot",
    "RUN_SCOPED_CHANNELS",
    "WEBSOCKET_SUBPROTOCOL",
)
