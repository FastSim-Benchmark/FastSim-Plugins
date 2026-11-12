"""Delayed admission uses validated simulation evidence and preserves effect ownership."""

import asyncio
from dataclasses import replace

import pytest
from tests.evaluation.test_reactive_conditions import compare, state
from tests.evaluation.test_reactive_execution import Work, event, idle, spin_until
from tests.evaluation.test_reactive_fluid_action import Emitters
from tests.evaluation.test_reactive_fluid_action import adapter as fluid_adapter

from fastsim_plugin_mission.reactive import (
    ActionAdapter,
    Dispatcher,
    ExecutionPolicy,
    Reaction,
    ReactiveRuntime,
    SimulationClock,
    compile_condition,
    delayed_adapter,
)


def test_zero_delay_returns_original_adapter_without_clock_or_wrapper():
    base = ActionAdapter(lambda: Work([]))
    assert delayed_adapter(base, None, 0) is base


@pytest.mark.parametrize("delay", (-1, True, float("nan"), float("inf"), 3601))
def test_invalid_delay_is_rejected(delay):
    with pytest.raises(ValueError):
        delayed_adapter(ActionAdapter(lambda: Work([])), SimulationClock(state(0).evidence), delay)


def test_nonzero_delay_requires_simulation_clock_and_preserves_capabilities():
    base = ActionAdapter(lambda: Work([]), ("outlet",), repeatable=False, concurrent=True, retain_until_close=True)
    with pytest.raises(ValueError, match="host-fed"):
        delayed_adapter(base, None, 3.3)
    wrapped = delayed_adapter(base, SimulationClock(state(0).evidence), 3.3)
    for key in ("resources", "repeatable", "concurrent", "retain_until_close"):
        assert getattr(wrapped, key) == getattr(base, key)


def test_exact_deadline_uses_trigger_time_and_never_wall_clock_or_early_effect_factory():
    async def run():
        log, notices, factories = [], [], []
        clock = SimulationClock(state(0).evidence)

        def factory():
            factories.append(clock.latest.sim_time_s)
            return Work(log)

        action = delayed_adapter(ActionAdapter(factory), clock, 3.3, notify=lambda *e: notices.append(e)).factory()
        trigger = event(60)  # t=1.0; the action's own coroutine starts later, at t=2.
        clock.observe(state(120).evidence)
        task = asyncio.create_task(action.execute(trigger))
        await asyncio.sleep(0.01)  # A paused clock does not consume any simulated delay.
        assert not factories and not task.done()
        clock.observe(state(257, time=4.299999999999).evidence)
        await asyncio.sleep(0)
        assert not factories
        clock.observe(state(258, time=4.3).evidence)
        assert await task == {"ok": True}
        assert factories == [4.3]
        assert notices[0][0] == "action_delay_waiting"
        assert notices[1][0] == "action_delay_elapsed"
        assert notices[1][2]["deadline_sim_time_s"] == 4.3
        await action.close()
        await action.close()
        assert [kind for kind, _ in log] == ["start", "finish", "close"]
        with pytest.raises(ValueError, match="exactly once"):
            await action.execute(trigger)

    asyncio.run(run())


def test_unavailable_clock_requires_new_evidence_and_late_sample_never_backdates_effect():
    async def run():
        clock = SimulationClock(state(0).evidence)
        task = asyncio.create_task(clock.wait_until(state(0).evidence, 3.3))
        clock.observe(state(198).evidence)
        clock.invalidate()  # Deadline sample is unavailable before the task gets CPU.
        await asyncio.sleep(0)
        assert not task.done()
        clock.observe(state(198).evidence)  # Same cached observation cannot restore availability.
        await asyncio.sleep(0)
        assert not task.done()
        clock.observe(state(240).evidence)
        assert (await task).sim_time_s == 4.0

    asyncio.run(run())


@pytest.mark.parametrize(
    "change",
    (
        dict(run_id="other"),
        dict(generation=2),
        dict(sequence=1),
        dict(sim_tick=0),
        dict(sim_time_s=0.0),
        dict(world_revision=1),
        dict(catalog_revision=1),
        dict(attachment_revision=1),
        dict(captured_monotonic_ns=0),
        dict(catalog_sha256="b" * 64),
    ),
)
def test_clock_conflict_fails_waiters_without_constructing_effect(change):
    async def run():
        initial = replace(
            state(60).evidence, world_revision=2, catalog_revision=2, attachment_revision=2, captured_monotonic_ns=10
        )
        clock = SimulationClock(initial)
        log = []
        action = delayed_adapter(ActionAdapter(lambda: Work(log)), clock, 3.3).factory()
        trigger = replace(event(60), snapshot=replace(state(60), evidence=initial))
        task = asyncio.create_task(action.execute(trigger))
        await asyncio.sleep(0)
        with pytest.raises(ValueError):
            clock.observe(replace(initial, **change))
        with pytest.raises(ValueError):
            await task
        assert not log and action.action is None
        await action.close()

    asyncio.run(run())


def test_closed_clock_and_cross_generation_trigger_cannot_start_effect():
    async def run():
        clock = SimulationClock(state(0).evidence)
        with pytest.raises(ValueError, match="another run"):
            await clock.wait_until(replace(state(0).evidence, generation=2), 3.3)
        task = asyncio.create_task(clock.wait_until(state(0).evidence, 3.3))
        await asyncio.sleep(0)
        clock.close()
        with pytest.raises(ValueError, match="closed"):
            await task
        with pytest.raises(ValueError, match="closed"):
            clock.observe(state(1).evidence)

    asyncio.run(run())


def test_stop_during_delay_releases_resources_without_constructing_effect():
    async def run():
        log = []
        clock = SimulationClock(state(0).evidence)
        dispatcher = Dispatcher(lambda *_: None)
        dispatcher.submit(
            event(0), delayed_adapter(ActionAdapter(lambda: Work(log), ("device",)), clock, 3.3), ExecutionPolicy()
        )
        await asyncio.sleep(0)
        assert dispatcher.held == {"device": "r-0"}
        await dispatcher.close()
        clock.observe(state(300).evidence)
        await asyncio.sleep(0)
        assert not log and not dispatcher.held and not dispatcher.active

    asyncio.run(run())


def test_delayed_fluid_busy_rejects_presses_and_release_never_interrupts_fifteen_second_request():
    async def run():
        service, notices = Emitters(), []
        clock = SimulationClock(state(0).evidence)
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "button",
                    compile_condition(compare()),
                    delayed_adapter(fluid_adapter(service), clock, 3.3),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None, busy="reject"),
                ),
            ),
            notify=lambda *e: notices.append(e),
        )

        async def feed(tick, value):
            snapshot = state(tick, value)
            runtime.feed(snapshot)
            clock.observe(snapshot.evidence)
            await asyncio.sleep(0)

        await feed(0, 0)
        await feed(1, 2)
        for tick, value in ((2, 0), (3, 2), (4, 0)):
            await feed(tick, value)
        assert not service.requests and runtime.dispatcher.active
        assert not runtime.dispatcher.pending
        assert runtime.dispatcher.stats["button"]["rejected"] == 1
        # Simulated clock advances while the robot/condition keeps progressing independently.
        for tick in range(5, 200):
            await feed(tick, 0)
        await spin_until(lambda: len(service.requests) == 1)
        request = service.requests[0]
        assert request.duration_s == 15.0
        await feed(200, 2)  # Busy also throughout the native effect.
        await feed(201, 0)  # Release cannot stop it.
        clock.invalidate()  # Measurement outage also cannot stop an already-started effect.
        assert service.status(request.emitter_id).flowing
        assert runtime.dispatcher.stats["button"]["rejected"] == 2
        service.complete(request.emitter_id)
        await asyncio.sleep(0.003)  # Public native status polling interval.
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.stats["button"]["completed"] == 1
        await feed(202, 0)
        await feed(203, 2)
        assert runtime.dispatcher.used["button"] == 2
        assert len(service.requests) == 1  # The new invocation has its own delay.
        await runtime.close()
        assert len(service.requests) == 1 and not runtime.dispatcher.pending

    asyncio.run(run())


def test_failed_delayed_cleanup_preserves_resource_poisoning():
    async def run():
        clock = SimulationClock(state(0).evidence)
        dispatcher = Dispatcher(lambda *_: None)
        wrapped = delayed_adapter(ActionAdapter(lambda: Work([], cleanup_fail=True), ("device",)), clock, 3.3)
        dispatcher.submit(event(0), wrapped, ExecutionPolicy())
        clock.observe(state(198).evidence)
        await idle(dispatcher)
        assert "device" in dispatcher.poisoned and dispatcher.faults
        await dispatcher.close()

    asyncio.run(run())


def test_queued_delay_deadline_remains_bound_to_original_trigger():
    async def run():
        clock, gate, log = SimulationClock(state(0).evidence), asyncio.Event(), []
        dispatcher = Dispatcher(lambda *_: None)
        base = ActionAdapter(lambda: Work(log, release=gate), ("device",))
        dispatcher.submit(event(0, "owner"), base, ExecutionPolicy())
        await asyncio.sleep(0)
        delayed = delayed_adapter(ActionAdapter(lambda: Work(log), ("device",)), clock, 3.3)
        dispatcher.submit(event(60, "queued"), delayed, ExecutionPolicy())
        assert len(dispatcher.pending) == 1
        clock.observe(state(600).evidence)  # Original trigger's deadline passed while queued.
        gate.set()
        await idle(dispatcher)
        assert [value for kind, value in log if kind == "start"] == ["owner-0", "queued-60"]
        assert dispatcher.stats["queued"]["completed"] == 1
        await dispatcher.close()

    asyncio.run(run())


def test_retained_delayed_action_keeps_resource_until_dispatcher_close():
    async def run():
        clock, log = SimulationClock(state(0).evidence), []
        base = ActionAdapter(lambda: Work(log), ("device",), repeatable=False, retain_until_close=True)
        dispatcher = Dispatcher(lambda *_: None)
        dispatcher.submit(event(0), delayed_adapter(base, clock, 3.3), ExecutionPolicy())
        clock.observe(state(198).evidence)
        await idle(dispatcher)
        assert dispatcher.held == {"device": "r-0"}
        assert [kind for kind, _ in log] == ["start", "finish"]
        await dispatcher.close()
        assert not dispatcher.held and log[-1] == ("close", None)

    asyncio.run(run())


def test_explicit_wall_watchdog_can_cancel_paused_simulation_delay_without_effect():
    async def run():
        clock, log = SimulationClock(state(0).evidence), []
        dispatcher = Dispatcher(lambda *_: None)
        dispatcher.submit(
            event(0),
            delayed_adapter(ActionAdapter(lambda: Work(log), ("device",)), clock, 3.3),
            ExecutionPolicy(timeout_s=0.005),
        )
        await asyncio.sleep(0.02)
        await idle(dispatcher)
        assert not log and not dispatcher.held
        assert dispatcher.stats["r"]["failed"] == 1 and "TimeoutError" in dispatcher.faults["r"]
        await dispatcher.close()

    asyncio.run(run())


def test_dispatcher_close_fences_delay_already_woken_by_deadline():
    async def run():
        clock, log = SimulationClock(state(0).evidence), []
        dispatcher = Dispatcher(lambda *_: None)
        dispatcher.submit(event(0), delayed_adapter(ActionAdapter(lambda: Work(log)), clock, 3.3), ExecutionPolicy())
        await asyncio.sleep(0)
        clock.observe(state(198).evidence)
        await dispatcher.close()
        assert not log and not dispatcher.active
        assert dispatcher.stats["r"]["cancelled"] == 1

    asyncio.run(run())
