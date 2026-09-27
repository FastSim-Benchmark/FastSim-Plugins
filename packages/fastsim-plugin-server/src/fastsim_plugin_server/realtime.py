"""Bounded ``fastsim-realtime/1`` session, subscription, and signaling hub."""

from __future__ import annotations

import asyncio
import json
import secrets
import time
import uuid
from collections import defaultdict, deque
from collections.abc import Awaitable, Callable, Mapping, Sequence
from contextlib import suppress
from dataclasses import dataclass, field
from datetime import UTC, datetime
from typing import Any

from starlette.websockets import WebSocket, WebSocketDisconnect, WebSocketState

from .contract import ServerSettings
from .media import MediaSelection
from .media_broker import CameraBrokerPool
from .performance import PerformanceCollector
from .realtime_protocol import (
    MEDIA_SCHEMA,
    REALTIME_SCHEMA,
    WEBSOCKET_SUBPROTOCOL,
    ProtocolError,
    decode_message,
    encode_message,
    error_message,
    json_patch,
    request_id,
)
from .studio_auth import StudioGrantBinding, reject_relay_candidate, reject_relay_sdp
from .tickets import RealtimeTicketStore, TicketError
from .webrtc_provider import CameraTrackRequest, WebRtcPeer, portable_aiortc_provider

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
RUN_SCOPED_CHANNELS = frozenset({"state", "scene", "control_state", "control_applied", "plugin"})
LATEST_STREAMS = frozenset({"state", "scene/state", "control_state", "plugin/status", "run", "metrics"})
ONCE_STREAMS = frozenset({"scene/scenario", "scene/catalog"})
RELIABLE_STREAMS = frozenset({"control_applied", "plugin/event", "operation", "log"})
HISTORY_FREE_STREAMS = frozenset({"control_applied"})
DEFAULT_HZ = {
    "run": 2.0,
    "state": 10.0,
    "scene/state": 10.0,
    "control_state": 20.0,
    "control_applied": 30.0,
    "plugin/status": 2.0,
    "plugin/event": 4.0,
    "operation": 4.0,
    "log": 4.0,
    "metrics": 1.0,
}
MAX_HZ = {
    "run": 10.0,
    "state": 60.0,
    "scene/state": 30.0,
    "control_state": 60.0,
    "control_applied": 30.0,
    "plugin/status": 10.0,
    "plugin/event": 20.0,
    "operation": 20.0,
    "log": 20.0,
    "metrics": 5.0,
}


@dataclass(frozen=True, slots=True)
class Sample:
    value: object
    generation: int
    run_id: str | None = None
    tick: int | None = None
    sim_time_s: float | None = None


SampleSource = Callable[[str, Mapping[str, object]], Awaitable[Sample | tuple[Sample, ...]]]
GenerationSource = Callable[[], tuple[int, str | None]]
ChannelDemandSource = Callable[[str, int], Awaitable[None]]


@dataclass(slots=True)
class _StreamState:
    revision: int = 0
    sequence: int = 0
    value: object | None = None
    canonical: str | None = None
    sample: Sample | None = None


@dataclass(frozen=True, slots=True)
class _HistoryItem:
    sequence: int
    created: float
    bytes_count: int
    message: dict[str, object]


@dataclass(slots=True)
class _Subscription:
    subscription_id: str
    request_id: str
    channel: str
    streams: tuple[str, ...]
    options: dict[str, object]
    generation: int
    last_values: dict[str, object] = field(default_factory=dict)
    last_revisions: dict[str, int] = field(default_factory=dict)


class _SlowClient(RuntimeError):
    pass


class _SessionQueue:
    def __init__(self, performance: PerformanceCollector | None = None) -> None:
        self.performance = performance
        self._reliable: deque[tuple[str, int]] = deque()
        self._latest: dict[str, tuple[str, int]] = {}
        self._bytes = 0
        self._condition = asyncio.Condition()
        self._closed = False
        self.high_water_messages = 0
        self.high_water_bytes = 0
        self.coalesced = 0

    async def put(self, message: Mapping[str, object], *, reliable: bool, key: str | None = None) -> None:
        if self.performance is not None and self.performance.active:
            with self.performance.measure("realtime_serialize"):
                encoded = encode_message(message)
        else:
            encoded = encode_message(message)
        size = len(encoded.encode("utf-8"))
        async with self._condition:
            if self._closed:
                return
            if reliable:
                if len(self._reliable) >= 256 or self._bytes + size > 2 * 1024 * 1024:
                    raise _SlowClient
                self._reliable.append((encoded, size))
                self._bytes += size
            else:
                assert key is not None
                previous = self._latest.get(key)
                if previous is not None:
                    self._bytes -= previous[1]
                    self.coalesced += 1
                if self._bytes + size > 2 * 1024 * 1024:
                    raise _SlowClient
                self._latest[key] = (encoded, size)
                self._bytes += size
            count = len(self._reliable) + len(self._latest)
            self.high_water_messages = max(self.high_water_messages, count)
            self.high_water_bytes = max(self.high_water_bytes, self._bytes)
            self._condition.notify()

    async def get(self) -> str:
        async with self._condition:
            await self._condition.wait_for(lambda: self._closed or self._reliable or self._latest)
            if self._closed and not self._reliable and not self._latest:
                raise asyncio.CancelledError
            if self._reliable:
                encoded, size = self._reliable.popleft()
            else:
                key = next(iter(self._latest))
                encoded, size = self._latest.pop(key)
            self._bytes -= size
            return encoded

    async def close(self) -> None:
        async with self._condition:
            self._closed = True
            self._reliable.clear()
            self._latest.clear()
            self._bytes = 0
            self._condition.notify_all()


class RealtimeHub:
    """One pay-for-play sampler set and bounded replay ring per Server process."""

    def __init__(
        self,
        *,
        settings: ServerSettings,
        media: MediaSelection,
        sample_source: SampleSource,
        generation_source: GenerationSource,
        broker_pool: CameraBrokerPool,
        channel_activate: ChannelDemandSource | None = None,
        channel_deactivate: ChannelDemandSource | None = None,
        performance: PerformanceCollector | None = None,
    ) -> None:
        self.performance = performance
        self.settings = settings
        self.media = media
        self.tickets = RealtimeTicketStore(capacity=settings.max_realtime_tickets)
        self.server_epoch = uuid.uuid4().hex
        self._sample_source = sample_source
        self._generation_source = generation_source
        self._channel_activate = channel_activate
        self._channel_deactivate = channel_deactivate
        self._brokers = broker_pool
        self._sessions: set[_RealtimeSession] = set()
        self._session_lock = asyncio.Lock()
        self._subscription_lock = asyncio.Lock()
        self._subscribers: dict[str, set[tuple[_RealtimeSession, str]]] = defaultdict(set)
        self._channel_demands: dict[str, int] = defaultdict(int)
        self._samplers: dict[str, asyncio.Task[None]] = {}
        self._sample_locks: dict[str, asyncio.Lock] = defaultdict(asyncio.Lock)
        self._stream_states: dict[str, _StreamState] = defaultdict(_StreamState)
        self._history: dict[str, deque[_HistoryItem]] = defaultdict(deque)
        self._event_cursors: dict[str, tuple[str | None, int]] = {}
        self._history_bytes = 0
        self._closed = False
        self.messages = 0
        self.bytes = 0
        self.resets = 0
        self.reconnects = 0
        self.slow_client_closes = 0

    @property
    def active_sessions(self) -> int:
        return len(self._sessions)

    @property
    def sampler_tasks(self) -> int:
        return sum(not task.done() for task in self._samplers.values())

    async def has_capacity(self) -> bool:
        async with self._session_lock:
            return not self._closed and len(self._sessions) < self.settings.max_realtime_sessions

    async def serve(self, websocket: WebSocket, *, origin: str) -> None:
        async with self._session_lock:
            if self._closed or len(self._sessions) >= self.settings.max_realtime_sessions:
                await websocket.close(code=1013, reason="realtime session capacity exhausted")
                return
            session = _RealtimeSession(self, websocket, origin=origin)
            self._sessions.add(session)
        try:
            await session.run()
        finally:
            await session.close()
            async with self._session_lock:
                self._sessions.discard(session)

    async def close(self) -> None:
        self._closed = True
        async with self._session_lock:
            sessions = tuple(self._sessions)
        await asyncio.gather(*(session.close() for session in sessions), return_exceptions=True)
        samplers = tuple(self._samplers.values())
        self._samplers.clear()
        for task in samplers:
            task.cancel()
        await asyncio.gather(*samplers, return_exceptions=True)
        await self._brokers.close()
        await self.tickets.close()

    async def open_subscription(
        self,
        session: _RealtimeSession,
        message: Mapping[str, object],
    ) -> tuple[_Subscription, dict[str, object]]:
        request = request_id(message)
        channel = message.get("channel")
        if type(channel) is not str or channel not in CHANNEL_STREAMS:
            raise ProtocolError("unsupported_channel", "the subscription channel is unsupported")
        if len(session.subscriptions) >= 32:
            raise ProtocolError("subscription_limit", "the session subscription limit is 32")
        generation, _ = self._generation_source()
        expected = message.get("expected_generation")
        if channel in RUN_SCOPED_CHANNELS and (
            type(expected) is not int or expected <= 0 or expected != generation
        ):
            raise ProtocolError("stale_slot_generation", "Read the current Run and resubscribe.")
        options = _subscription_options(channel, message.get("options"))
        subscription = _Subscription(
            subscription_id=f"sub-{uuid.uuid4()}",
            request_id=request,
            channel=channel,
            streams=CHANNEL_STREAMS[channel],
            options=options,
            generation=generation if channel in RUN_SCOPED_CHANNELS else 0,
        )
        async with self._subscription_lock:
            first_demand = self._channel_demands.get(channel, 0) == 0
            if first_demand and self._channel_activate is not None:
                try:
                    await self._channel_activate(channel, subscription.generation)
                except BaseException:
                    self._channel_demands.pop(channel, None)
                    if self._channel_deactivate is not None:
                        with suppress(BaseException):
                            await self._channel_deactivate(channel, subscription.generation)
                    raise
            try:
                session.subscriptions[subscription.subscription_id] = subscription
                for stream in subscription.streams:
                    self._subscribers[stream].add((session, subscription.subscription_id))
                self._channel_demands[channel] += 1
            except BaseException:
                session.subscriptions.pop(subscription.subscription_id, None)
                for stream in subscription.streams:
                    self._subscribers[stream].discard((session, subscription.subscription_id))
                self._channel_demands.pop(channel, None)
                if first_demand and self._channel_deactivate is not None:
                    await self._channel_deactivate(channel, subscription.generation)
                raise
        accepted: dict[str, object] = {
            "schema": REALTIME_SCHEMA,
            "type": "subscription.accepted",
            "request_id": request,
            "subscription_id": subscription.subscription_id,
            "channel": channel,
            "streams": list(subscription.streams),
            "options": dict(options),
        }
        return subscription, accepted

    async def start_subscription(self, session: _RealtimeSession, subscription: _Subscription) -> None:
        for stream in subscription.streams:
            replayed = await self._replay(session, subscription, stream)
            if not replayed and stream not in HISTORY_FREE_STREAMS:
                await self._send_current(session, subscription, stream)
            if not (replayed and stream in ONCE_STREAMS) and stream not in self._samplers:
                self._samplers[stream] = asyncio.create_task(
                    self._sampler(stream),
                    name=f"fastsim-realtime:sampler:{stream}",
                )

    async def close_subscription(self, session: _RealtimeSession, subscription_id: str) -> None:
        async with self._subscription_lock:
            await self._close_subscription_locked(session, subscription_id)

    async def _close_subscription_locked(self, session: _RealtimeSession, subscription_id: str) -> None:
        subscription = session.subscriptions.pop(subscription_id, None)
        if subscription is None:
            return
        for stream in subscription.streams:
            self._subscribers[stream].discard((session, subscription_id))
            if not self._subscribers[stream]:
                task = self._samplers.pop(stream, None)
                if task is not None and task is not asyncio.current_task():
                    task.cancel()
        self._channel_demands[subscription.channel] -= 1
        if self._channel_demands[subscription.channel] <= 0:
            self._channel_demands.pop(subscription.channel, None)
            if self._channel_deactivate is not None:
                await self._channel_deactivate(subscription.channel, subscription.generation)

    async def end_channel(
        self,
        channel: str,
        *,
        reason: str,
        error_code: str | None = None,
        error_message: str | None = None,
    ) -> None:
        """End every subscriber to one channel and release its demand."""

        targets = [
            (session, subscription)
            for session in tuple(self._sessions)
            for subscription in tuple(session.subscriptions.values())
            if subscription.channel == channel
        ]
        for session, subscription in targets:
            ended: dict[str, object] = {
                "schema": REALTIME_SCHEMA,
                "type": "subscription.ended",
                "subscription_id": subscription.subscription_id,
                "channel": subscription.channel,
                "reason": reason,
            }
            if error_code is not None and error_message is not None:
                ended["error"] = {"code": error_code, "message": error_message}
            await session.enqueue(ended, reliable=True)
            await self.close_subscription(session, subscription.subscription_id)

    async def end_run_scoped(self, *, reason: str) -> None:
        for channel in sorted(RUN_SCOPED_CHANNELS):
            await self.end_channel(channel, reason=reason)

    async def resync(self, session: _RealtimeSession, stream: str) -> None:
        for subscription in session.subscriptions.values():
            if stream in subscription.streams:
                await self._send_current(session, subscription, stream, force=True)
                return
        raise ProtocolError("unknown_stream", "the requested stream is not subscribed")

    async def generation_changed(self, generation: int, run_id: str | None = None) -> None:
        stale: list[tuple[_RealtimeSession, _Subscription]] = []
        for session in tuple(self._sessions):
            await session.close_media()
            for subscription in tuple(session.subscriptions.values()):
                if subscription.channel in RUN_SCOPED_CHANNELS and subscription.generation != generation:
                    stale.append((session, subscription))
        await self._brokers.fence_generation(generation)
        run_state = self._stream_states["run"]
        run_state.sequence += 1
        changed = {
            "schema": REALTIME_SCHEMA,
            "type": "generation.changed",
            "stream": "run",
            "server_epoch": self.server_epoch,
            "sequence": run_state.sequence,
            "generation": 0,
            "produced_at": _produced_at(),
            "payload": {"generation": generation, "run_id": run_id},
        }
        await self._broadcast("run", changed, reliable=True)
        for session, subscription in stale:
            await session.enqueue(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.ended",
                    "subscription_id": subscription.subscription_id,
                    "channel": subscription.channel,
                    "reason": "generation_changed",
                },
                reliable=True,
            )
            await self.close_subscription(session, subscription.subscription_id)

    async def _sampler(self, stream: str) -> None:
        try:
            while self._subscribers[stream]:
                try:
                    await self._sample_once(stream)
                except asyncio.CancelledError:
                    raise
                except Exception as error:
                    code, message, permanent = _sample_error(error)
                    if permanent:
                        await self._end_stream_subscriptions(
                            stream,
                            reason=code,
                            error_code=code,
                            error_message=message,
                        )
                        return
                    await asyncio.sleep(min(1.0, 1.0 / max(1.0, DEFAULT_HZ.get(stream, 1.0))))
                    continue
                if stream in ONCE_STREAMS:
                    return
                await asyncio.sleep(1.0 / self._negotiated_hz(stream))
        except asyncio.CancelledError:
            raise
        finally:
            current = self._samplers.get(stream)
            if current is asyncio.current_task():
                self._samplers.pop(stream, None)

    async def _end_stream_subscriptions(
        self,
        stream: str,
        *,
        reason: str,
        error_code: str,
        error_message: str,
    ) -> None:
        channels = {
            subscription.channel
            for session, subscription_id in tuple(self._subscribers[stream])
            if (subscription := session.subscriptions.get(subscription_id)) is not None
        }
        for channel in channels:
            await self.end_channel(
                channel,
                reason=reason,
                error_code=error_code,
                error_message=error_message,
            )

    def _negotiated_hz(self, stream: str) -> float:
        requested: list[float] = []
        for session, sub_id in self._subscribers[stream]:
            if sub_id not in session.subscriptions:
                continue
            value = session.subscriptions[sub_id].options.get("max_hz", DEFAULT_HZ.get(stream, 1.0))
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                requested.append(float(value))
        return min(MAX_HZ.get(stream, 60.0), max(requested, default=DEFAULT_HZ.get(stream, 1.0)))

    async def _sample_once(self, stream: str) -> bool:
        async with self._sample_locks[stream]:
            return await self._sample_once_locked(stream)

    async def _sample_once_locked(self, stream: str) -> bool:
        options = self._aggregate_options(stream)
        result = await self._sample_source(stream, options)
        samples = result if isinstance(result, tuple) else (result,)
        published = False
        for sample in samples:
            collection_key = "events" if stream == "plugin/event" else "entries" if stream == "log" else None
            if collection_key is not None and isinstance(sample.value, Mapping):
                values = sample.value.get(collection_key)
                if isinstance(values, list):
                    published = await self._publish_ordered_events(stream, sample, values) or published
                    continue
            published = await self._publish_sample_value(stream, sample) or published
            if len(samples) > 1:
                await asyncio.sleep(0)
        return published

    async def _publish_ordered_events(self, stream: str, sample: Sample, values: list[object]) -> bool:
        identity = sample.run_id if stream == "plugin/event" else None
        prior_identity, cursor = self._event_cursors.get(stream, (identity, 0))
        if prior_identity != identity:
            cursor = 0
        published = False
        for item in values:
            if not isinstance(item, Mapping):
                continue
            sequence = item.get("sequence")
            if type(sequence) is not int or sequence <= cursor:
                continue
            value_key = "event" if stream == "plugin/event" else "entry"
            event_run_id = item.get("run_id")
            tick = item.get("tick")
            sim_time_s = item.get("sim_time_s")
            event_sample = Sample(
                value={value_key: dict(item)},
                generation=(
                    sample.generation
                    if stream == "plugin/event"
                    else 0
                ),
                run_id=(event_run_id if type(event_run_id) is str else sample.run_id),
                tick=tick if type(tick) is int and tick >= 0 else None,
                sim_time_s=(
                    sim_time_s
                    if type(sim_time_s) is float and sim_time_s >= 0.0
                    else None
                ),
            )
            published = await self._publish_sample_value(stream, event_sample) or published
            cursor = sequence
        self._event_cursors[stream] = (identity, cursor)
        return published

    async def _publish_sample_value(self, stream: str, sample: Sample) -> bool:
        if self.performance is not None and self.performance.active:
            with self.performance.measure("realtime_serialize"):
                canonical = json.dumps(
                    sample.value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":"),
                )
        else:
            canonical = json.dumps(
                sample.value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":"),
            )
        state = self._stream_states[stream]
        if (
            canonical == state.canonical
            and state.sample is not None
            and sample.generation == state.sample.generation
            and sample.run_id == state.sample.run_id
            and sample.tick == state.sample.tick
            and sample.sim_time_s == state.sample.sim_time_s
        ):
            return False
        state.revision += 1
        state.sequence += 1
        state.value = sample.value
        state.canonical = canonical
        state.sample = sample
        snapshot = self._stream_message(
            stream,
            state,
            "stream.snapshot",
            {"revision": state.revision, "value": sample.value},
        )
        self._retain(stream, snapshot)
        for session, subscription_id in tuple(self._subscribers[stream]):
            subscription = session.subscriptions.get(subscription_id)
            if subscription is None:
                continue
            await self._send_update(session, subscription, stream, state)
        return True

    async def _send_current(
        self,
        session: _RealtimeSession,
        subscription: _Subscription,
        stream: str,
        *,
        force: bool = False,
    ) -> None:
        state = self._stream_states[stream]
        if state.sample is None:
            return
        if subscription.generation and state.sample.generation != subscription.generation:
            return
        if not force and subscription.last_revisions.get(stream) == state.revision:
            return
        message = self._stream_message(
            stream,
            state,
            "stream.snapshot",
            {"revision": state.revision, "value": state.value},
        )
        subscription.last_values[stream] = state.value
        subscription.last_revisions[stream] = state.revision
        await session.enqueue(message, reliable=stream in RELIABLE_STREAMS, key=stream)

    async def _send_update(
        self,
        session: _RealtimeSession,
        subscription: _Subscription,
        stream: str,
        state: _StreamState,
    ) -> None:
        if subscription.generation and state.sample is not None and state.sample.generation != subscription.generation:
            return
        previous = subscription.last_values.get(stream)
        base_revision = subscription.last_revisions.get(stream)
        use_delta = (
            bool(subscription.options.get("delta", False))
            and previous is not None
            and base_revision is not None
        )
        patch = json_patch(previous, state.value) if use_delta else None
        if patch:
            message_type = "stream.delta"
            payload: dict[str, object] = {
                "base_revision": base_revision,
                "revision": state.revision,
                "patch": patch,
            }
        else:
            message_type = "stream.snapshot"
            payload = {"revision": state.revision, "value": state.value}
        subscription.last_values[stream] = state.value
        subscription.last_revisions[stream] = state.revision
        await session.enqueue(
            self._stream_message(stream, state, message_type, payload),
            reliable=stream in RELIABLE_STREAMS,
            key=stream,
        )

    def _stream_message(
        self,
        stream: str,
        state: _StreamState,
        message_type: str,
        payload: Mapping[str, object],
    ) -> dict[str, object]:
        sample = state.sample
        assert sample is not None
        message: dict[str, object] = {
            "schema": REALTIME_SCHEMA,
            "type": message_type,
            "stream": stream,
            "server_epoch": self.server_epoch,
            "sequence": state.sequence,
            "generation": sample.generation,
            "produced_at": _produced_at(),
            "payload": dict(payload),
        }
        if sample.run_id is not None:
            message["run_id"] = sample.run_id
        if sample.tick is not None:
            message["tick"] = sample.tick
        if sample.sim_time_s is not None:
            message["sim_time_s"] = sample.sim_time_s
        return message

    async def _broadcast(self, stream: str, message: Mapping[str, object], *, reliable: bool) -> None:
        for session, subscription_id in tuple(self._subscribers[stream]):
            if subscription_id in session.subscriptions:
                await session.enqueue(message, reliable=reliable, key=None if reliable else stream)

    def _aggregate_options(self, stream: str) -> dict[str, object]:
        options: dict[str, object] = {"max_hz": self._negotiated_hz(stream)}
        entity_ids: set[str] = set()
        for session, subscription_id in self._subscribers[stream]:
            subscription = session.subscriptions.get(subscription_id)
            raw = None if subscription is None else subscription.options.get("entity_ids")
            if isinstance(raw, list):
                entity_ids.update(item for item in raw if type(item) is str)
        if entity_ids:
            options["entity_ids"] = sorted(entity_ids)
        return options

    def _retain(self, stream: str, message: dict[str, object]) -> None:
        if stream in HISTORY_FREE_STREAMS:
            return
        if self.performance is not None and self.performance.active:
            with self.performance.measure("realtime_serialize"):
                encoded = encode_message(message)
        else:
            encoded = encode_message(message)
        size = len(encoded.encode("utf-8"))
        sequence = message["sequence"]
        if type(sequence) is not int:
            raise RuntimeError("retained realtime sequence is invalid")
        item = _HistoryItem(
            sequence=sequence,
            created=time.monotonic(),
            bytes_count=size,
            message=message,
        )
        ring = self._history[stream]
        ring.append(item)
        self._history_bytes += size
        minimum_age = 30.0 if stream in LATEST_STREAMS else 0.0
        now = time.monotonic()
        while len(ring) > 2048 or ring and minimum_age and now - ring[0].created > minimum_age:
            removed = ring.popleft()
            self._history_bytes -= removed.bytes_count
        while self._history_bytes > 16 * 1024 * 1024:
            candidates = [(values[0].created, key) for key, values in self._history.items() if values]
            if not candidates:
                break
            _, oldest_stream = min(candidates)
            removed = self._history[oldest_stream].popleft()
            self._history_bytes -= removed.bytes_count

    async def _replay(self, session: _RealtimeSession, subscription: _Subscription, stream: str) -> bool:
        cursor = session.resume_cursors.get(stream)
        if cursor is None:
            return False
        if stream in HISTORY_FREE_STREAMS:
            self.resets += 1
            state = self._stream_states[stream]
            await session.enqueue(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "stream.reset",
                    "stream": stream,
                    "server_epoch": self.server_epoch,
                    "sequence": state.sequence,
                    "generation": subscription.generation,
                    "produced_at": _produced_at(),
                    "payload": {"reason": "history_unavailable"},
                },
                reliable=True,
            )
            return False
        ring = self._history.get(stream)
        state = self._stream_states[stream]
        if not ring or cursor > state.sequence or cursor < ring[0].sequence - 1:
            self.resets += 1
            await session.enqueue(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "stream.reset",
                    "stream": stream,
                    "server_epoch": self.server_epoch,
                    "sequence": state.sequence,
                    "generation": subscription.generation,
                    "produced_at": _produced_at(),
                    "payload": {"reason": "cursor_evicted"},
                },
                reliable=True,
            )
            return False
        replay = [
            item
            for item in ring
            if item.sequence > cursor
            and (
                not subscription.generation
                or item.message.get("generation") == subscription.generation
            )
        ]
        for item in replay:
            await session.enqueue(item.message, reliable=True)
        if (
            replay
            and state.value is not None
            and state.sample is not None
            and (
                not subscription.generation
                or state.sample.generation == subscription.generation
            )
        ):
            subscription.last_values[stream] = state.value
            subscription.last_revisions[stream] = state.revision
        return bool(replay)


class _RealtimeSession:
    def __init__(self, hub: RealtimeHub, websocket: WebSocket, *, origin: str) -> None:
        self.hub = hub
        self.websocket = websocket
        self.origin = origin
        self.session_id = uuid.uuid4().hex
        self.queue = _SessionQueue(hub.performance)
        self.subscriptions: dict[str, _Subscription] = {}
        self.resume_cursors: dict[str, int] = {}
        self._open_requests: dict[str, tuple[str, dict[str, object]]] = {}
        self._closed = False
        self._tasks: set[asyncio.Task[Any]] = set()
        self._pending_heartbeats: dict[str, float] = {}
        self._heartbeat_misses = 0
        self._media_peer: WebRtcPeer | None = None
        self._media_generation = 0
        self._media_codecs: tuple[str, ...] = ()
        self._studio_binding: StudioGrantBinding | None = None

    async def run(self) -> None:
        await self.websocket.accept(subprotocol=WEBSOCKET_SUBPROTOCOL)
        try:
            async with asyncio.timeout(3.0):
                raw = await self.websocket.receive()
        except TimeoutError:
            await self.websocket.close(code=4408, reason="session.open timeout")
            return
        if raw.get("type") == "websocket.disconnect":
            return
        if raw.get("bytes") is not None:
            await self.websocket.close(code=4400, reason="JSON text required")
            return
        try:
            message = decode_message(raw.get("text"))
            request = request_id(message)
            if message.get("schema") != REALTIME_SCHEMA or message.get("type") != "session.open":
                raise ProtocolError("malformed_message", "the first message must be session.open")
            principal = await self.hub.tickets.consume(
                message.get("ticket"),
                origin=self.origin,
                protocol=REALTIME_SCHEMA,
            )
            client = message.get("client")
            if type(client) is not dict or client.get("id") != principal.client_id:
                raise TicketError("the realtime ticket client binding does not match")
            self._read_resume(message.get("resume"))
        except TicketError:
            await self.websocket.close(code=4401, reason="invalid, expired, or reused ticket")
            return
        except ProtocolError:
            await self.websocket.close(code=4400, reason="malformed session.open")
            return
        self._studio_binding = principal.studio_binding
        if self._studio_binding is not None:
            self._studio_binding.references += 1
        generation, _ = self.hub._generation_source()
        changed_epoch = self._resume_epoch(message.get("resume")) not in {None, self.hub.server_epoch}
        if self.resume_cursors:
            self.hub.reconnects += 1
        await self.websocket.send_text(
            encode_message(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.accepted",
                    "request_id": request,
                    "session_id": self.session_id,
                    "server_epoch": self.hub.server_epoch,
                    "slot_generation": generation,
                    "heartbeat": {
                        "interval_s": self.hub.settings.realtime_heartbeat_interval_s,
                        "ack_timeout_s": self.hub.settings.realtime_heartbeat_ack_timeout_s,
                        "miss_limit": self.hub.settings.realtime_heartbeat_miss_limit,
                    },
                    "limits": {
                        "subscriptions": 32,
                        "cameras": self.hub.settings.max_cameras_per_session,
                        "inbound_bytes": 256 * 1024,
                        "outbound_bytes": 4 * 1024 * 1024,
                    },
                    "resume": {
                        "status": "reset" if changed_epoch else "accepted",
                        "reset_streams": sorted(self.resume_cursors) if changed_epoch else [],
                    },
                }
            )
        )
        if changed_epoch:
            self.resume_cursors.clear()
        sender = asyncio.create_task(self._sender(), name=f"fastsim-realtime:sender:{self.session_id}")
        heartbeat = asyncio.create_task(self._heartbeat(), name=f"fastsim-realtime:heartbeat:{self.session_id}")
        self._tasks.update((sender, heartbeat))
        expiry = None
        if self._studio_binding is not None:
            expiry = asyncio.create_task(self._authorization_expiry(), name=f"fastsim-realtime:auth:{self.session_id}")
            self._tasks.add(expiry)
        try:
            await self._receiver()
        finally:
            sender.cancel()
            heartbeat.cancel()
            if expiry is not None:
                expiry.cancel()

    async def _authorization_expiry(self) -> None:
        binding = self._studio_binding
        if binding is None:
            return
        await binding.wait_expired()
        # Stop video before waiting on a possibly backpressured socket close.
        await self.close_media()
        await self.websocket.close(code=4401, reason="Studio authorization expired")
        await self.close()

    async def enqueue(
        self,
        message: Mapping[str, object],
        *,
        reliable: bool,
        key: str | None = None,
    ) -> None:
        if self._studio_binding is not None and self._studio_binding.expired:
            await self.close()
            return
        try:
            await self.queue.put(message, reliable=reliable, key=key)
        except _SlowClient:
            self.hub.slow_client_closes += 1
            await self.websocket.close(code=1013, reason="bounded realtime send queue exhausted")
            await self.close()

    async def close_media(self) -> None:
        peer = self._media_peer
        self._media_peer = None
        self._media_generation = 0
        if peer is not None:
            await peer.close()

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for subscription_id in tuple(self.subscriptions):
            await self.hub.close_subscription(self, subscription_id)
        await self.close_media()
        if self._studio_binding is not None:
            self._studio_binding.references -= 1
            self._studio_binding = None
        for task in tuple(self._tasks):
            if task is not asyncio.current_task():
                task.cancel()
        await self.queue.close()
        if self.websocket.application_state is not WebSocketState.DISCONNECTED:
            with suppress(Exception):
                await self.websocket.close(code=1000)

    async def _receiver(self) -> None:
        while not self._closed:
            message: dict[str, Any] | None = None
            try:
                raw = await self.websocket.receive()
            except WebSocketDisconnect:
                return
            if raw.get("type") == "websocket.disconnect":
                return
            if raw.get("bytes") is not None:
                await self.websocket.close(code=4400, reason="JSON text required")
                return
            try:
                message = decode_message(raw.get("text"))
                await self._dispatch(message)
            except ProtocolError as exc:
                candidate = message.get("request_id") if message is not None else None
                await self.enqueue(
                    error_message(candidate if type(candidate) is str else None, exc.code, exc.message),
                    reliable=True,
                )

    async def _dispatch(self, message: Mapping[str, object]) -> None:
        if self._studio_binding is not None and self._studio_binding.expired:
            await self.close()
            return
        schema = message.get("schema")
        message_type = message.get("type")
        if schema == MEDIA_SCHEMA:
            try:
                await self._dispatch_media(message)
            except ProtocolError:
                raise
            except Exception:
                # Codec/provider failures are an expected deployment boundary.
                # Keep them inside the signaling protocol so an optional media
                # failure cannot tear down an otherwise healthy control session
                # or expose implementation details to the browser.
                with suppress(Exception):
                    await self.close_media()
                raise ProtocolError(
                    "media_negotiation_failed",
                    "the media provider could not complete negotiation",
                ) from None
            return
        if schema != REALTIME_SCHEMA or type(message_type) is not str:
            raise ProtocolError("malformed_message", "schema and type are required")
        if message_type == "subscription.open":
            await self._open_subscription(message)
        elif message_type == "subscription.close":
            request = request_id(message)
            subscription_id = message.get("subscription_id")
            if type(subscription_id) is not str:
                raise ProtocolError("malformed_message", "subscription_id is required")
            await self.hub.close_subscription(self, subscription_id)
            await self.enqueue(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "subscription.closed",
                    "request_id": request,
                    "subscription_id": subscription_id,
                },
                reliable=True,
            )
        elif message_type == "stream.resync":
            request_id(message)
            stream = message.get("stream")
            if type(stream) is not str:
                raise ProtocolError("malformed_message", "stream is required")
            await self.hub.resync(self, stream)
        elif message_type == "session.heartbeat_ack":
            nonce = message.get("nonce")
            if type(nonce) is str and self._pending_heartbeats.pop(nonce, None) is not None:
                self._heartbeat_misses = 0
        else:
            raise ProtocolError("unsupported_message_type", "the realtime message type is unsupported")

    async def _open_subscription(self, message: Mapping[str, object]) -> None:
        request = request_id(message)
        canonical = json.dumps(
            dict(message),
            ensure_ascii=False,
            allow_nan=False,
            sort_keys=True,
            separators=(",", ":"),
        )
        previous = self._open_requests.get(request)
        if previous is not None:
            if previous[0] != canonical:
                raise ProtocolError("idempotency_conflict", "request_id was already used with another body")
            await self.enqueue(previous[1], reliable=True)
            return
        subscription, accepted = await self.hub.open_subscription(self, message)
        self._open_requests[request] = (canonical, accepted)
        await self.enqueue(accepted, reliable=True)
        await self.hub.start_subscription(self, subscription)

    async def _dispatch_media(self, message: Mapping[str, object]) -> None:
        request = request_id(message)
        message_type = message.get("type")
        if message_type in {"media.open", "media.configure"}:
            generation, _ = self.hub._generation_source()
            expected = message.get("expected_generation")
            if type(expected) is not int or expected != generation or generation <= 0:
                raise ProtocolError("stale_slot_generation", "Read the current Run and renegotiate media.")
            if self.hub.media.active_transport != "webrtc":
                code = (
                    self.hub.media.fallback_reason or {"code": "media_provider_unavailable"}
                ).get("code", "media_provider_unavailable")
                raise ProtocolError(str(code), "WebRTC media is unavailable in the selected Server mode")
            cameras = _camera_requests(message.get("cameras"), maximum=self.hub.settings.max_cameras_per_session)
            if message_type == "media.open" and not cameras:
                raise ProtocolError("camera_not_found", "media.open requires at least one camera")
            preferred = _preferred_codecs(message.get("preferred_codecs"), self.hub.media.codecs)
            peer = self._media_peer
            if message_type == "media.open":
                await self.close_media()
                provider = portable_aiortc_provider()

                async def signal(value: Mapping[str, object]) -> None:
                    await self.enqueue(value, reliable=True)

                peer = provider.create_peer(
                    generation=generation,
                    brokers=self.hub._brokers,
                    signal_sink=signal,
                )
                self._media_peer = peer
                self._media_generation = generation
            elif peer is None or self._media_generation != generation:
                raise ProtocolError("media_negotiation_failed", "there is no active media peer to configure")
            supplied_peer = message.get("peer_id")
            supplied_revision = message.get("revision")
            if supplied_peer is not None and supplied_peer != peer.peer_id:
                raise ProtocolError("media_negotiation_failed", "the media peer is stale")
            if supplied_revision is not None and supplied_revision != peer.revision:
                raise ProtocolError("media_negotiation_failed", "the media revision is stale")
            self._media_codecs = tuple(preferred)
            offer = await peer.offer(request_id=request, cameras=cameras, preferred_codecs=preferred)
            await self.enqueue(offer, reliable=True)
        elif message_type == "media.answer":
            peer = self._require_peer(message)
            sdp = message.get("sdp")
            revision = message.get("revision")
            if type(sdp) is not str:
                raise ProtocolError("media_negotiation_failed", "answer SDP is required")
            if type(revision) is not int:
                raise ProtocolError("media_negotiation_failed", "answer revision is required")
            try:
                if self._studio_binding is not None:
                    reject_relay_sdp(sdp)
                await peer.answer(
                    peer_id=str(message.get("peer_id")),
                    revision=revision,
                    sdp=sdp,
                )
            except (LookupError, ValueError):
                raise ProtocolError("media_negotiation_failed", "the media answer is invalid or stale") from None
        elif message_type == "media.ice":
            peer = self._require_peer(message)
            revision = message.get("revision")
            if type(revision) is not int:
                return
            try:
                candidate = message.get("candidate")
                if self._studio_binding is not None and type(candidate) is dict:
                    raw_candidate = candidate.get("candidate")
                    if type(raw_candidate) is str:
                        reject_relay_candidate(raw_candidate)
                await peer.ice(
                    peer_id=str(message.get("peer_id")),
                    revision=revision,
                    candidate=message.get("candidate"),
                )
            except (LookupError, ValueError):
                # Stale trickle candidates are bounded and ignored.
                return
        elif message_type == "media.close":
            await self.close_media()
            await self.enqueue(
                {"schema": MEDIA_SCHEMA, "type": "media.closed", "request_id": request},
                reliable=True,
            )
        else:
            raise ProtocolError("unsupported_message_type", "the media signaling type is unsupported")

    def _require_peer(self, message: Mapping[str, object]) -> WebRtcPeer:
        peer = self._media_peer
        if peer is None:
            raise ProtocolError("media_negotiation_failed", "there is no active media peer")
        if message.get("peer_id") != peer.peer_id or message.get("revision") != peer.revision:
            raise ProtocolError("media_negotiation_failed", "the media peer or revision is stale")
        return peer

    async def _sender(self) -> None:
        while not self._closed:
            encoded = await self.queue.get()
            if self._closed:
                return
            if self._studio_binding is not None and self._studio_binding.expired:
                await self.close()
                return
            if self.hub.performance is not None and self.hub.performance.active:
                with self.hub.performance.measure("realtime_send"):
                    await self.websocket.send_text(encoded)
            else:
                await self.websocket.send_text(encoded)
            self.hub.messages += 1
            self.hub.bytes += len(encoded.encode("utf-8"))

    async def _heartbeat(self) -> None:
        interval = self.hub.settings.realtime_heartbeat_interval_s
        ack_timeout = self.hub.settings.realtime_heartbeat_ack_timeout_s
        miss_limit = self.hub.settings.realtime_heartbeat_miss_limit
        while not self._closed:
            await asyncio.sleep(interval)
            now = time.monotonic()
            expired = [nonce for nonce, sent in self._pending_heartbeats.items() if now - sent >= ack_timeout]
            for nonce in expired:
                self._pending_heartbeats.pop(nonce, None)
            self._heartbeat_misses += len(expired)
            if self._heartbeat_misses >= miss_limit:
                await self.websocket.close(code=4408, reason="heartbeat acknowledgement timeout")
                return
            nonce = secrets.token_urlsafe(18)
            self._pending_heartbeats[nonce] = now
            await self.enqueue(
                {
                    "schema": REALTIME_SCHEMA,
                    "type": "session.heartbeat",
                    "nonce": nonce,
                    "sent_at": _produced_at(),
                },
                reliable=True,
            )

    def _read_resume(self, value: object) -> None:
        if value is None:
            return
        if type(value) is not dict:
            raise ProtocolError("malformed_message", "resume must be an object")
        cursors = value.get("cursors", {})
        if type(cursors) is not dict or len(cursors) > 64:
            raise ProtocolError("malformed_message", "resume cursors are invalid")
        for stream, cursor in cursors.items():
            if type(stream) is not str or type(cursor) is not int or not 0 <= cursor <= 2**64 - 1:
                raise ProtocolError("malformed_message", "resume cursor is invalid")
            self.resume_cursors[stream] = cursor

    @staticmethod
    def _resume_epoch(value: object) -> str | None:
        if type(value) is not dict:
            return None
        candidate = value.get("server_epoch")
        return candidate if type(candidate) is str else None


def _subscription_options(channel: str, value: object) -> dict[str, object]:
    if value is None:
        raw: dict[str, object] = {}
    elif type(value) is dict:
        raw = dict(value)
    else:
        raise ProtocolError("malformed_message", "subscription options must be an object")
    representative = "scene/state" if channel == "scene" else CHANNEL_STREAMS[channel][0]
    default_hz = DEFAULT_HZ.get(representative)
    maximum = MAX_HZ.get(representative)
    result: dict[str, object] = {}
    if default_hz is not None and maximum is not None:
        max_hz = raw.get("max_hz", default_hz)
        if (
            not isinstance(max_hz, (int, float))
            or isinstance(max_hz, bool)
            or not 0.1 <= float(max_hz) <= maximum
        ):
            raise ProtocolError("malformed_message", f"max_hz must be between 0.1 and {maximum:g}")
        result["max_hz"] = float(max_hz)
    delta = raw.get("delta", False)
    if type(delta) is not bool:
        raise ProtocolError("malformed_message", "delta must be boolean")
    result["delta"] = delta
    entity_ids = raw.get("entity_ids")
    if entity_ids is not None:
        if (
            type(entity_ids) is not list
            or len(entity_ids) > 256
            or any(type(item) is not str or not 1 <= len(item) <= 256 for item in entity_ids)
        ):
            raise ProtocolError("malformed_message", "entity_ids is invalid")
        result["entity_ids"] = sorted(set(entity_ids))
    for key in ("instance", "topic", "kind", "state", "minimum_level", "source"):
        if key in raw:
            item = raw[key]
            if type(item) is not str or not 1 <= len(item) <= 128:
                raise ProtocolError("malformed_message", f"{key} filter is invalid")
            result[key] = item
    return result


def _sample_error(error: Exception) -> tuple[str, str, bool]:
    code = getattr(error, "code", None)
    message = getattr(error, "message", None)
    public_code = code if type(code) is str and 1 <= len(code) <= 128 else "data_plane_unavailable"
    public_message = (
        message
        if type(message) is str and 1 <= len(message) <= 512
        else "the realtime data provider is temporarily unavailable"
    )
    permanent = public_code in {
        "capability_unavailable",
        "control_applied_overflow",
        "portable_codec_unavailable",
    }
    return public_code, public_message, permanent


def _camera_requests(value: object, *, maximum: int) -> tuple[CameraTrackRequest, ...]:
    if type(value) is not list or len(value) > maximum:
        raise ProtocolError("camera_not_found", f"cameras must contain at most {maximum} entries")
    result: list[CameraTrackRequest] = []
    seen: set[str] = set()
    for item in value:
        if type(item) is not dict:
            raise ProtocolError("camera_not_found", "camera descriptors must be objects")
        entity_id = item.get("entity_id")
        max_fps = item.get("max_fps", 30)
        max_width = item.get("max_width", 1280)
        max_height = item.get("max_height", 720)
        bitrate = item.get("target_bitrate_kbps", 4000)
        if (
            type(entity_id) is not str
            or not entity_id.startswith("sensors.")
            or len(entity_id) > 136
            or entity_id in seen
        ):
            raise ProtocolError("camera_not_found", "camera entity IDs must be unique active sensor IDs")
        if type(max_fps) not in {int, float} or isinstance(max_fps, bool) or not 1 <= float(max_fps) <= 60:
            raise ProtocolError("camera_not_found", "camera max_fps must be between 1 and 60")
        if type(max_width) is not int or not 160 <= max_width <= 3840:
            raise ProtocolError("camera_not_found", "camera max_width must be between 160 and 3840")
        if type(max_height) is not int or not 120 <= max_height <= 2160:
            raise ProtocolError("camera_not_found", "camera max_height must be between 120 and 2160")
        if type(bitrate) is not int or not 250 <= bitrate <= 20_000:
            raise ProtocolError("camera_not_found", "camera target bitrate must be between 250 and 20000 kbps")
        seen.add(entity_id)
        result.append(
            CameraTrackRequest(
                entity_id=entity_id,
                max_fps=float(max_fps),
                max_width=max_width,
                max_height=max_height,
                target_bitrate_kbps=bitrate,
            )
        )
    return tuple(result)


def _preferred_codecs(value: object, supported: Sequence[str]) -> tuple[str, ...]:
    if value is None:
        requested = ("video/H264", "video/VP8")
    elif type(value) is list and 1 <= len(value) <= 8 and all(type(item) is str for item in value):
        requested = tuple(value)
    else:
        raise ProtocolError("unsupported_codec", "preferred_codecs is invalid")
    selected = tuple(codec for codec in requested if codec in supported)
    if not selected:
        raise ProtocolError("unsupported_codec", "no requested browser codec is supported")
    return selected


def _produced_at() -> str:
    return datetime.now(UTC).isoformat(timespec="milliseconds").replace("+00:00", "Z")


__all__ = ("CHANNEL_STREAMS", "RealtimeHub", "Sample")
