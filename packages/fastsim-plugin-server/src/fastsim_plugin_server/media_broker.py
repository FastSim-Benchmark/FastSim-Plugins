"""Shared capacity-one RGB broker for WebRTC camera tracks."""

from __future__ import annotations

import asyncio
import inspect
import time
from collections.abc import Awaitable, Callable
from contextlib import suppress
from dataclasses import dataclass
from typing import Any

from .contract import RgbFrame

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
        on_empty: Callable[[tuple[int, str]], None],
    ) -> None:
        self.entity_id = entity_id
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
        self._source_subscription: object | None = None
        self._rate_changed = asyncio.Event()
        self.capture_source = "pending"
        self.native_reads = 0
        self.overwritten_frames = 0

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
                await self._condition.wait_for(lambda: self._closed or self._sequence > sequence)
                if self._closed:
                    raise CameraBrokerClosed("camera broker is closed")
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
            self._on_empty((self.generation, self.entity_id))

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
        application = self._application_getter()
        subscribe = getattr(application, "subscribe_camera_rgb", None)
        if callable(subscribe):
            self.capture_source = "application.subscribe_camera_rgb"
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
                        if rate_task in done:
                            with suppress(BaseException):
                                await receive_task
                            break
                        await self._publish(self._normalizer(receive_task.result()))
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
        if frame.generation != self.generation:
            return
        async with self._condition:
            if self._latest is not None:
                self.overwritten_frames += 1
            self._sequence += 1
            self._latest = frame
            self._condition.notify_all()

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
    """Own exactly one broker per ``(generation, entity_id)``."""

    def __init__(
        self,
        *,
        application_getter: ApplicationGetter,
        one_shot_reader: OneShotReader,
        normalizer: FrameNormalizer,
    ) -> None:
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
            if broker is None:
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

    def _remove_broker(self, key: tuple[int, str]) -> None:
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
