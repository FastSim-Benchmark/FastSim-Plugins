from __future__ import annotations

import asyncio
from dataclasses import replace

import pytest
from fastsim.runtime import SimulationQueryError, SimulationQueryErrorCode

from fastsim_plugin_server.contract import RgbFrame
from fastsim_plugin_server.media_broker import CameraBrokerClosed, CameraBrokerPool


def _frame(**changes: object) -> RgbFrame:
    return replace(
        RgbFrame(b"\x00" * 12, 2, 2, generation=1, tick=1, run_id="current-run", entity_id="sensors.front"),
        **changes,
    )


class _Subscription:
    run_id = "current-run"
    generation = 1
    entity_id = "sensors.front"

    def __init__(self) -> None:
        self.items: asyncio.Queue[RgbFrame | Exception] = asyncio.Queue()
        self.closed = False

    async def receive(self, timeout: float | None = None) -> RgbFrame:
        assert timeout is None
        value = await self.items.get()
        if isinstance(value, Exception):
            raise value
        return value

    async def close(self) -> None:
        self.closed = True


class _Application:
    run_id = "current-run"

    def __init__(self, subscription: _Subscription) -> None:
        self.subscription = subscription

    async def subscribe_camera_rgb(self, entity_id: str, **options: object) -> _Subscription:
        assert entity_id == "sensors.front"
        assert options["capacity"] == 1
        return self.subscription


async def _forbidden_one_shot(entity_id: str, timeout: float | None) -> RgbFrame:
    raise AssertionError((entity_id, timeout))


def _pool(application: _Application) -> CameraBrokerPool:
    return CameraBrokerPool(
        application_getter=lambda: application,
        one_shot_reader=_forbidden_one_shot,
        normalizer=lambda value: value,
    )


@pytest.mark.asyncio
@pytest.mark.parametrize("slot_generation", [1, 3, 19])
async def test_native_generation_does_not_have_to_equal_slot_generation(slot_generation: int) -> None:
    source = _Subscription()
    source.items.put_nowait(_frame())
    pool = _pool(_Application(source))
    try:
        consumer = await pool.acquire("sensors.front", generation=slot_generation, max_fps=30)
        received = await consumer.receive(timeout=1)
        assert received.frame.generation == 1
        assert received.capture_sequence == 1
        assert received.frame.run_id == "current-run"
    finally:
        await pool.close()
    assert source.closed


@pytest.mark.asyncio
@pytest.mark.parametrize(
    "changes",
    [{"run_id": "old-run"}, {"generation": 0}, {"generation": 2}, {"entity_id": "sensors.other"}],
)
async def test_native_identity_rejects_stale_or_wrong_frames(changes: dict[str, object]) -> None:
    source = _Subscription()
    source.items.put_nowait(_frame(**changes))
    source.items.put_nowait(_frame(tick=2))
    pool = _pool(_Application(source))
    try:
        consumer = await pool.acquire("sensors.front", generation=3, max_fps=30)
        received = await consumer.receive(timeout=1)
        assert received.frame.tick == 2
        assert received.capture_sequence == 1
    finally:
        await pool.close()


@pytest.mark.asyncio
async def test_slot_fence_closes_consumer_and_rejects_late_frame() -> None:
    source = _Subscription()
    source.items.put_nowait(_frame())
    pool = _pool(_Application(source))
    consumer = await pool.acquire("sensors.front", generation=3, max_fps=30)
    await consumer.receive(timeout=1)
    broker = consumer._broker
    await pool.fence_generation(4)
    await broker._publish(_frame(tick=99))
    assert broker._sequence == 1
    assert broker._latest is None
    assert pool.active_brokers == 0
    assert source.closed
    with pytest.raises(CameraBrokerClosed):
        await consumer.receive(timeout=1)
    await consumer.close()
    await pool.close()


@pytest.mark.asyncio
@pytest.mark.parametrize("failure", ["receive", "admit", "identity", "normalize"])
async def test_producer_failure_wakes_unbounded_consumer_and_closes_source(failure: str) -> None:
    source = _Subscription()
    application = _Application(source)
    if failure == "receive":
        source.items.put_nowait(RuntimeError("private provider error"))
    else:
        source.items.put_nowait(_frame())
    if failure == "identity":
        source.run_id = "old-run"

    async def fail_admission(*args: object, **kwargs: object) -> _Subscription:
        raise RuntimeError("private admission error")

    def normalize(value: object) -> RgbFrame:
        if failure == "normalize":
            raise RuntimeError("private codec error")
        assert isinstance(value, RgbFrame)
        return value

    if failure == "admit":
        application.subscribe_camera_rgb = fail_admission
    pool = CameraBrokerPool(
        application_getter=lambda: application,
        one_shot_reader=_forbidden_one_shot,
        normalizer=normalize,
    )
    try:
        consumer = await pool.acquire("sensors.front", generation=3, max_fps=30)
        with pytest.raises(CameraBrokerClosed, match="^camera source stopped$"):
            await asyncio.wait_for(consumer.receive(timeout=None), timeout=1)
    finally:
        await pool.close()
    if failure != "admit":
        assert source.closed


@pytest.mark.asyncio
async def test_late_old_consumer_close_preserves_same_slot_replacement() -> None:
    source = _Subscription()
    source.items.put_nowait(RuntimeError("source ended"))
    application = _Application(source)
    pool = _pool(application)
    try:
        old = await pool.acquire("sensors.front", generation=3, max_fps=30)
        with pytest.raises(CameraBrokerClosed):
            await old.receive(timeout=1)
        application.subscription = replacement = _Subscription()
        replacement.items.put_nowait(_frame(tick=2))
        current = await pool.acquire("sensors.front", generation=3, max_fps=30)
        assert (await current.receive(timeout=1)).frame.tick == 2
        await old.close()
        assert pool.active_brokers == 1
        replacement.items.put_nowait(_frame(tick=3))
        assert (await current.receive(timeout=1)).frame.tick == 3
    finally:
        await pool.close()


@pytest.mark.asyncio
async def test_reconfigure_can_reacquire_while_old_source_cleanup_is_pending() -> None:
    close_started = asyncio.Event()
    close_allowed = asyncio.Event()

    class SlowClosingSubscription(_Subscription):
        async def close(self) -> None:
            close_started.set()
            await close_allowed.wait()
            await super().close()

    source = SlowClosingSubscription()
    source.items.put_nowait(_frame())
    application = _Application(source)
    pool = _pool(application)
    old = await pool.acquire("sensors.front", generation=3, max_fps=30)
    await old.receive(timeout=1)
    old_close = asyncio.create_task(old.close())
    try:
        await asyncio.wait_for(close_started.wait(), timeout=1)
        application.subscription = replacement = _Subscription()
        replacement.items.put_nowait(_frame(tick=2))
        current = await pool.acquire("sensors.front", generation=3, max_fps=30)
        assert (await current.receive(timeout=1)).frame.tick == 2
        close_allowed.set()
        await asyncio.wait_for(old_close, timeout=1)
        assert pool.active_brokers == 1
        replacement.items.put_nowait(_frame(tick=3))
        assert (await current.receive(timeout=1)).frame.tick == 3
    finally:
        close_allowed.set()
        await asyncio.wait_for(old_close, timeout=1)
        await pool.close()


@pytest.mark.asyncio
async def test_one_shot_source_pins_native_identity_without_slot_comparison() -> None:
    values = asyncio.Queue()
    for value in (_frame(run_id="old-run"), _frame(), _frame(generation=2), _frame(tick=3)):
        values.put_nowait(value)

    class Application:
        run_id = "current-run"

    async def read(entity_id: str, timeout: float | None) -> RgbFrame:
        return await values.get()

    pool = CameraBrokerPool(application_getter=Application, one_shot_reader=read, normalizer=lambda value: value)
    try:
        consumer = await pool.acquire("sensors.front", generation=3, max_fps=60)
        assert (await consumer.receive(timeout=1)).frame.generation == 1
        received = await consumer.receive(timeout=1)
        assert received.frame.tick == 3
        assert received.capture_sequence == 2
    finally:
        await pool.close()


@pytest.mark.asyncio
@pytest.mark.parametrize("replacement_generation", [1, 2])
async def test_runtime_reset_reacquires_only_a_later_native_generation(replacement_generation: int) -> None:
    source = _Subscription()
    source.items.put_nowait(_frame())
    application = _Application(source)
    pool = _pool(application)
    try:
        consumer = await pool.acquire("sensors.front", generation=3, max_fps=60)
        assert (await consumer.receive(timeout=1)).frame.generation == 1
        application.subscription = replacement = _Subscription()
        replacement.generation = replacement_generation
        replacement.items.put_nowait(_frame(generation=1, tick=90))
        replacement.items.put_nowait(_frame(generation=replacement_generation, tick=0))
        source.items.put_nowait(SimulationQueryError(
            SimulationQueryErrorCode.STALE_GENERATION, "runtime reset",
            run_id=source.run_id, generation=1, entity_id=source.entity_id,
        ))
        if replacement_generation == 1:
            with pytest.raises(CameraBrokerClosed):
                await consumer.receive(timeout=1)
        else:
            received = await consumer.receive(timeout=1)
            assert received.frame.generation == 2
            assert received.frame.tick == 0
            assert received.capture_sequence == 2
        assert source.closed
    finally:
        await pool.close()
