"""Shared capacity-one RGB broker for WebRTC camera tracks."""

from __future__ import annotations

import asyncio
import inspect
import time
from collections.abc import Awaitable, Callable
from contextlib import suppress
from dataclasses import dataclass
from typing import Any

from fastsim.runtime import SimulationQueryError, SimulationQueryErrorCode

from .contract import RgbFrame
from .performance import PerformanceCollector

FrameNormalizer = Callable[[object], RgbFrame]
ApplicationGetter = Callable[[], object]
OneShotReader = Callable[[str, float | None], Awaitable[RgbFrame]]


class CameraBrokerClosed(RuntimeError):
    pass


@dataclass(frozen=True, slots=True)
class BrokerFrame:
    frame: RgbFrame
    capture_sequence: int
    dropped_since_last: int


@dataclass(frozen=True, slots=True)
class _SourceIdentity:
    run_id: str | None
    generation: int
    entity_id: str

    def matches(self, frame: RgbFrame) -> bool:
        return (
            frame.run_id == self.run_id
            and frame.generation == self.generation
            and frame.entity_id == self.entity_id
        )


class CameraConsumer:
    def __init__(self, broker: _CameraBroker, *, max_fps: float) -> None:
        self._broker = broker
        self._max_fps = max_fps
        self._last_sequence = 0
        self._last_delivery = 0.0
        self._closed = False

    async def receive(self, timeout: float | None = None) -> BrokerFrame:
        if self._closed:
            raise CameraBrokerClosed("camera consumer is closed")
        if self._last_delivery:
            delay = self._last_delivery + 1.0 / self._max_fps - time.monotonic()
            if delay > 0:
                if timeout is None:
                    await asyncio.sleep(delay)
                else:
                    async with asyncio.timeout(timeout):
                        await asyncio.sleep(delay)
        sequence, frame = await self._broker.receive_after(self._last_sequence, timeout)
        dropped = max(0, sequence - self._last_sequence - 1) if self._last_sequence else 0
        self._last_sequence = sequence
        self._last_delivery = time.monotonic()
        return BrokerFrame(frame=frame, capture_sequence=sequence, dropped_since_last=dropped)

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        await self._broker.release(self)

    @property
    def max_fps(self) -> float:
        return self._max_fps


class _CameraBroker:
    def __init__(
        self,
        *,
        entity_id: str,
        generation: int,
        application_getter: ApplicationGetter,
        one_shot_reader: OneShotReader,
        normalizer: FrameNormalizer,
        on_empty: Callable[[_CameraBroker], None],
    ) -> None:
        self.entity_id = entity_id
        # This is the Server Run-slot fence, not the native Runtime generation.
        self.generation = generation
        self._application_getter = application_getter
        self._one_shot_reader = one_shot_reader
        self._normalizer = normalizer
        self._on_empty = on_empty
        self._consumers: set[CameraConsumer] = set()
        self._condition = asyncio.Condition()
        self._latest: RgbFrame | None = None
        self._sequence = 0
        self._task: asyncio.Task[None] | None = None
        self._closed = False
        self._failed = False
        self._source_subscription: object | None = None
        self._source_identity: _SourceIdentity | None = None
        self._source_run_id: str | None = None
        self._rate_changed = asyncio.Event()
        self.capture_source = "pending"
        self.native_reads = 0
        self.overwritten_frames = 0

    @property
    def closed(self) -> bool:
        return self._closed

    async def acquire(self, max_fps: float) -> CameraConsumer:
        consumer = CameraConsumer(self, max_fps=max_fps)
        async with self._condition:
            if self._closed:
                raise CameraBrokerClosed("camera broker is closed")
            prior_maximum = self._maximum_fps()
            self._consumers.add(consumer)
            if self._task is None:
                self._task = asyncio.create_task(
                    self._run(),
                    name=f"fastsim-realtime:camera:{self.generation}:{self.entity_id}",
                )
            elif self._maximum_fps() != prior_maximum:
                self._rate_changed.set()
        return consumer

    async def receive_after(self, sequence: int, timeout: float | None) -> tuple[int, RgbFrame]:
        async def wait() -> tuple[int, RgbFrame]:
            async with self._condition:
                await self._condition.wait_for(
                    lambda: self._closed or self._latest is not None and self._sequence > sequence
                )
                if self._closed:
                    raise CameraBrokerClosed("camera source stopped" if self._failed else "camera broker is closed")
                assert self._latest is not None
                return self._sequence, self._latest

        if timeout is None:
            return await wait()
        async with asyncio.timeout(timeout):
            return await wait()

    async def release(self, consumer: CameraConsumer) -> None:
        task: asyncio.Task[None] | None = None
        async with self._condition:
            prior_maximum = self._maximum_fps()
            self._consumers.discard(consumer)
            if not self._consumers and self._task is not None:
                task = self._task
                self._task = None
                self._closed = True
                task.cancel()
                self._condition.notify_all()
            elif self._consumers and self._maximum_fps() != prior_maximum:
                self._rate_changed.set()
        if task is not None:
            with suppress(BaseException):
                await task
            await self._close_source()
            self._on_empty(self)

    async def close(self) -> None:
        task: asyncio.Task[None] | None
        async with self._condition:
            if self._closed and self._task is None:
                return
            self._closed = True
            task = self._task
            self._task = None
            if task is not None:
                task.cancel()
            self._condition.notify_all()
        if task is not None:
            with suppress(BaseException):
                await task
        await self._close_source()

    async def _run(self) -> None:
        try:
            await self._produce()
        except asyncio.CancelledError:
            raise
        except Exception:
            # Do not leave consumers waiting forever after admission, capture,
            # normalization, or a generation-pinned source fails. The public
            # failure is deliberately generic, without provider internals.
            self._failed = True
        finally:
            async with self._condition:
                self._closed = True
                self._latest = None
                self._condition.notify_all()
            await self._close_source()
            self._on_empty(self)

    async def _produce(self) -> None:
        application = self._application_getter()
        self._source_run_id = getattr(application, "run_id", None)
        subscribe = getattr(application, "subscribe_camera_rgb", None)
        if callable(subscribe):
            self.capture_source = "application.subscribe_camera_rgb"
            advance_generation = False
            while True:
                self._rate_changed.clear()
                maximum = self._maximum_fps()
                subscription = await _maybe_await(
                    subscribe(
                        self.entity_id,
                        max_rate_hz=maximum,
                        capacity=1,
                        timeout=None,
                    )
                )
                self._source_subscription = subscription
                self._bind_subscription(subscription, advance_generation=advance_generation)
                advance_generation = False
                receive = getattr(subscription, "receive", None)
                if not callable(receive):
                    raise CameraBrokerClosed("camera subscription has no receive method")
                try:
                    while True:
                        receive_task = asyncio.create_task(_maybe_await(receive(timeout=None)))
                        rate_task = asyncio.create_task(self._rate_changed.wait())
                        try:
                            done, pending = await asyncio.wait(
                                (receive_task, rate_task),
                                return_when=asyncio.FIRST_COMPLETED,
                            )
                        except BaseException:
                            receive_task.cancel()
                            rate_task.cancel()
                            await asyncio.gather(receive_task, rate_task, return_exceptions=True)
                            raise
                        for task in pending:
                            task.cancel()
                        await asyncio.gather(*pending, return_exceptions=True)
                        if receive_task not in done:
                            break
                        try:
                            value = receive_task.result()
                        except SimulationQueryError as error:
                            if not self._is_native_reset(error):
                                raise
                            # A reset ends the native subscription without
                            # changing the Server slot or WebRTC track. Admit a
                            # new source only for this Run's later generation.
                            advance_generation = True
                            async with self._condition:
                                self._latest = None
                            break
                        if rate_task in done:
                            break
                        await self._publish(self._normalizer(value))
                finally:
                    await self._close_source()
        else:
            # Development-only fallback. It remains one shared, capacity-one
            # broker and never performs encode/network work in the read lease.
            self.capture_source = "application.camera_rgb"
            next_due = time.monotonic()
            while True:
                maximum = self._maximum_fps()
                interval = 1.0 / maximum
                delay = next_due - time.monotonic()
                if delay > 0:
                    await asyncio.sleep(delay)
                frame = await self._one_shot_reader(self.entity_id, None)
                self.native_reads += 1
                await self._publish(frame)
                next_due = max(next_due + interval, time.monotonic())

    async def _publish(self, frame: RgbFrame) -> None:
        async with self._condition:
            if self._closed:
                return
            identity = self._source_identity
            if identity is None:
                # The development-only one-shot source has no subscription
                # descriptor. Pin its first valid native identity; subsequent
                # frames cannot silently cross Run or Runtime generations.
                if frame.entity_id != self.entity_id or (
                    self._source_run_id is not None and frame.run_id != self._source_run_id
                ):
                    return
                identity = _SourceIdentity(frame.run_id, frame.generation, self.entity_id)
                self._source_identity = identity
            if not identity.matches(frame):
                return
            if self._latest is not None:
                self.overwritten_frames += 1
            self._sequence += 1
            self._latest = frame
            self._condition.notify_all()

    def _bind_subscription(self, subscription: object, *, advance_generation: bool = False) -> None:
        run_id = getattr(subscription, "run_id", None)
        generation = getattr(subscription, "generation", None)
        entity_id = getattr(subscription, "entity_id", None)
        if (
            type(run_id) is not str
            or not run_id
            or type(generation) is not int
            or generation <= 0
            or entity_id != self.entity_id
            or self._source_run_id is not None and run_id != self._source_run_id
        ):
            raise CameraBrokerClosed("camera subscription identity is invalid")
        identity = _SourceIdentity(run_id, generation, self.entity_id)
        previous = self._source_identity
        if previous is not None:
            if advance_generation:
                if identity.run_id != previous.run_id or identity.generation <= previous.generation:
                    raise CameraBrokerClosed("camera reset did not advance its native identity")
            elif previous != identity:
                raise CameraBrokerClosed("camera subscription identity changed")
        self._source_identity = identity

    def _is_native_reset(self, error: SimulationQueryError) -> bool:
        identity = self._source_identity
        return (
            error.code is SimulationQueryErrorCode.STALE_GENERATION
            and identity is not None
            and error.run_id == identity.run_id
            and error.generation == identity.generation
            and error.entity_id == identity.entity_id
        )

    def _maximum_fps(self) -> float:
        return max((consumer.max_fps for consumer in self._consumers), default=1.0)

    async def _close_source(self) -> None:
        source = self._source_subscription
        self._source_subscription = None
        close = getattr(source, "close", None)
        if callable(close):
            with suppress(Exception):
                await _maybe_await(close())


class CameraBrokerPool:
    """Own exactly one broker per ``(slot_generation, entity_id)``."""

    def __init__(
        self,
        *,
        application_getter: ApplicationGetter,
        one_shot_reader: OneShotReader,
        normalizer: FrameNormalizer,
        performance: PerformanceCollector | None = None,
    ) -> None:
        self.performance = performance
        self._application_getter = application_getter
        self._one_shot_reader = one_shot_reader
        self._normalizer = normalizer
        self._brokers: dict[tuple[int, str], _CameraBroker] = {}
        self._lock = asyncio.Lock()

    @property
    def active_brokers(self) -> int:
        return len(self._brokers)

    async def acquire(self, entity_id: str, *, generation: int, max_fps: float) -> CameraConsumer:
        key = (generation, entity_id)
        async with self._lock:
            broker = self._brokers.get(key)
            if broker is None or broker.closed:
                # Peer reconfiguration can acquire the same camera while the
                # previous consumer's asynchronous source cleanup is pending.
                # Never hand a new track a broker that already stopped.
                broker = _CameraBroker(
                    entity_id=entity_id,
                    generation=generation,
                    application_getter=self._application_getter,
                    one_shot_reader=self._one_shot_reader,
                    normalizer=self._normalizer,
                    on_empty=self._remove_broker,
                )
                self._brokers[key] = broker
            return await broker.acquire(max_fps)

    def _remove_broker(self, broker: _CameraBroker) -> None:
        key = (broker.generation, broker.entity_id)
        # A late consumer close must not remove a replacement for the same key.
        if self._brokers.get(key) is broker:
            self._brokers.pop(key, None)

    async def fence_generation(self, generation: int) -> None:
        async with self._lock:
            stale = [broker for key, broker in self._brokers.items() if key[0] != generation]
            for broker in stale:
                self._brokers.pop((broker.generation, broker.entity_id), None)
        await asyncio.gather(*(broker.close() for broker in stale), return_exceptions=True)

    async def close(self) -> None:
        async with self._lock:
            brokers = tuple(self._brokers.values())
            self._brokers.clear()
        await asyncio.gather(*(broker.close() for broker in brokers), return_exceptions=True)


async def _maybe_await(value: object) -> Any:
    return await value if inspect.isawaitable(value) else value


__all__ = ("BrokerFrame", "CameraBrokerClosed", "CameraBrokerPool", "CameraConsumer")
