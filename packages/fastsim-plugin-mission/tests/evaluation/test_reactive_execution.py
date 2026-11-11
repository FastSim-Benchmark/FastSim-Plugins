"""Logical test actions verify quotas, concurrency, ordering and cleanup."""

import asyncio
from dataclasses import replace

import pytest
from tests.evaluation.test_reactive_conditions import compare, state

from fastsim_plugin_mission.reactive import (
    ActionAdapter,
    Dispatcher,
    ExecutionPolicy,
    Reaction,
    ReactiveRuntime,
    TriggerEvent,
    compile_condition,
)


class Work:
    def __init__(self, log, *, release=None, fail=False, cleanup_fail=False):
        self.log, self.release = log, release
        self.fail, self.cleanup_fail = fail, cleanup_fail
        self.started = False
        self.closed = False

    async def execute(self, event):
        self.started = True
        self.log.append(("start", event.event_id))
        if self.fail:
            raise RuntimeError("ambiguous effect")
        if self.release is not None:
            await self.release.wait()
        self.log.append(("finish", event.event_id))
        return {"ok": True}

    async def close(self):
        if self.cleanup_fail:
            raise RuntimeError("cleanup could not confirm release")
        if not self.closed:
            self.closed = True
            self.log.append(("close", None))


def adapter(log, *, resources=(), release=None, concurrent=False, fail=False, cleanup_fail=False):
    return ActionAdapter(
        lambda: Work(log, release=release, fail=fail, cleanup_fail=cleanup_fail), resources, concurrent=concurrent
    )


def event(index, rule="r"):
    return TriggerEvent(f"{rule}-{index}", rule, index, state(index), {})


async def spin_until(predicate):
    for _ in range(200):
        if predicate():
            return
        await asyncio.sleep(0)
    raise AssertionError("asynchronous operation did not settle")


async def idle(dispatcher):
    await spin_until(lambda: not dispatcher.active and not dispatcher.pending)


def test_every_release_press_executes_once_but_held_state_never_repeats():
    async def run():
        log = []
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(compare()),
                    adapter(log),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None),
                ),
            )
        )
        # Initial already-pressed state is not a new operation.
        for tick, a in enumerate((2, 2, 0, 2, 2, 2, 0, 2, 2)):
            runtime.feed(state(tick, a))
            await asyncio.sleep(0)
        await idle(runtime.dispatcher)
        assert len([x for x in log if x[0] == "start"]) == 2
        assert runtime.dispatcher.used["r"] == 2
        await runtime.close()

    asyncio.run(run())


def test_gap_or_unknown_does_not_manufacture_release_press():
    async def run():
        log = []
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(compare()),
                    adapter(log),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None),
                ),
            )
        )
        runtime.feed(state(0, 0))
        runtime.feed(state(2, 2))  # unknown intervening tick disarms
        runtime.feed(state(3, 0))
        runtime.feed(state(4, missing=True))
        runtime.feed(state(5, 2))  # unknown is not release
        await asyncio.sleep(0)
        assert not log
        runtime.feed(state(6, 0))
        runtime.feed(state(7, 2))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        await runtime.close()

    asyncio.run(run())


def test_sampled_edges_survive_regular_tick_stride_but_not_unknown_or_long_gaps():
    async def run():
        log = []
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(compare()),
                    adapter(log),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None),
                ),
            ),
            max_sample_gap_s=0.1,
        )
        for tick, value in ((0, 0), (2, 2), (4, 2)):
            runtime.feed(state(tick, value))
            await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        runtime.feed(state(6, 0))
        runtime.feed(state(8, missing=True))
        runtime.feed(state(10, 2))  # missing data cannot stand in for a release
        runtime.feed(state(12, 0))
        runtime.feed(state(60, 2))  # elapsed simulation time exceeds the budget
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        runtime.feed(state(62, 0))
        runtime.feed(state(64, 2))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 2
        await runtime.close()

    asyncio.run(run())


@pytest.mark.parametrize("hold_condition", (False, True))
def test_sample_gap_budget_never_manufactures_consecutive_physics_ticks(hold_condition):
    async def run():
        log = []
        condition = dict(kind="hold", condition=compare(), ticks=2) if hold_condition else compare()
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(condition),
                    adapter(log),
                    stable_ticks=1 if hold_condition else 2,
                ),
            ),
            max_sample_gap_s=0.1,
        )
        for tick in (0, 2, 4):
            runtime.feed(state(tick, 2))
        await idle(runtime.dispatcher)
        assert not log
        runtime.feed(state(5, 2))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        await runtime.close()

    asyncio.run(run())


@pytest.mark.parametrize("gap", (0, -1, 61, True, float("nan"), float("inf")))
def test_invalid_sample_gap_budget_is_rejected(gap):
    with pytest.raises(ValueError):
        ReactiveRuntime((Reaction("r", compile_condition(compare()), adapter([])),), max_sample_gap_s=gap)


def test_once_quota_cannot_be_restored_by_condition_reset():
    async def run():
        log = []
        runtime = ReactiveRuntime((Reaction("r", compile_condition(compare()), adapter(log)),))
        runtime.feed(state(0, 2))
        await idle(runtime.dispatcher)
        runtime.reset_rule("r")
        runtime.feed(state(1, 2))
        await idle(runtime.dispatcher)
        assert len([x for x in log if x[0] == "start"]) == 1
        assert runtime.dispatcher.stats["r"]["rejected"] == 1
        await runtime.close()

    asyncio.run(run())


def test_explicit_rearm_resets_latched_sequence_but_not_execution_counts():
    async def run():
        log = []
        rule = Reaction(
            "r",
            compile_condition(dict(kind="sequence", children=[compare(), compare(name="b")])),
            adapter(log),
            execution=ExecutionPolicy(trigger="rising", max_executions=2, initial="fire"),
            rearm=compile_condition(compare(operator="lt")),
        )
        runtime = ReactiveRuntime((rule,))
        for tick, a, b in (
            (0, 2, 2),
            (1, 2, 2),
            (2, 2, 2),
            (3, 0, 0),
            (4, 2, 2),
            (5, 2, 2),
            (6, 0, 0),
            (7, 2, 2),
            (8, 2, 2),
        ):
            runtime.feed(state(tick, a, b))
            await asyncio.sleep(0)
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 2
        assert runtime.cycles["r"] == 3
        await runtime.close()

    asyncio.run(run())


def test_queue_preserves_events_in_order_and_robot_does_not_wait():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        a = adapter(log, resources=("device",), release=release)
        policy = ExecutionPolicy(trigger="rising", max_executions=None)
        for i in range(3):
            assert d.submit(event(i), a, policy)
        await spin_until(lambda: len(log) == 1)
        assert len(d.pending) == 2 and len(d.active) == 1
        foreground = []

        async def robot():
            foreground.append("continued")

        await robot()
        assert foreground == ["continued"]
        release.set()
        await idle(d)
        assert [value for kind, value in log if kind == "start"] == ["r-0", "r-1", "r-2"]
        assert d.stats["r"]["completed"] == 3
        await d.close()

    asyncio.run(run())


@pytest.mark.parametrize("busy,accepted,completed", [("reject", 1, 1), ("coalesce", 2, 2), ("queue", 3, 3)])
def test_busy_policy_reject_coalesce_queue(busy, accepted, completed):
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        a = adapter(log, release=release)
        policy = ExecutionPolicy(trigger="rising", max_executions=None, busy=busy)
        for i in range(3):
            d.submit(event(i), a, policy)
        assert d.stats["r"]["accepted"] == accepted
        release.set()
        await idle(d)
        assert d.stats["r"]["completed"] == completed
        await d.close()

    asyncio.run(run())


def test_parallel_requires_adapter_opt_in_and_respects_maximum():
    with pytest.raises(ValueError, match="concurrent"):
        Reaction(
            "r",
            lambda _: True,
            adapter([]),
            execution=ExecutionPolicy(trigger="rising", max_executions=None, busy="parallel", max_parallel=2),
        )

    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        a = adapter(log, concurrent=True, release=release)
        policy = ExecutionPolicy(trigger="rising", max_executions=None, busy="parallel", max_parallel=2)
        for i in range(3):
            d.submit(event(i), a, policy)
        await spin_until(lambda: len(log) == 2)
        assert len(d.active) == 2 and len(d.pending) == 1
        release.set()
        await idle(d)
        await d.close()

    asyncio.run(run())


def test_resource_arbitration_fifo_and_unrelated_resources_can_pass():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        policy = ExecutionPolicy()
        d.submit(event(0, "a"), adapter(log, resources=("x",), release=release), policy)
        d.submit(event(0, "b"), adapter(log, resources=("x", "y")), policy)
        d.submit(event(0, "c"), adapter(log, resources=("y",)), policy)
        d.submit(event(0, "d"), adapter(log, resources=("z",)), policy)
        await spin_until(lambda: any(x == ("finish", "d-0") for x in log))
        assert not any(x == ("start", "b-0") or x == ("start", "c-0") for x in log)
        release.set()
        await idle(d)
        assert [v for k, v in log if k == "start"].index("b-0") < [v for k, v in log if k == "start"].index("c-0")
        await d.close()

    asyncio.run(run())


def test_dedup_capacity_queue_limit_and_reserved_quota():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None, event_limit=4)
        a = adapter(log, release=release)
        policy = ExecutionPolicy(trigger="rising", max_executions=3, queue_limit=1)
        assert d.submit(event(0), a, policy)
        assert not d.submit(event(0), a, policy)
        assert d.submit(event(1), a, policy)
        assert not d.submit(event(2), a, policy)  # queue full
        assert d.stats["r"]["duplicates"] == 1
        release.set()
        await idle(d)
        assert d.submit(event(3), a, policy)
        await idle(d)
        assert not d.submit(event(4), a, policy)  # bounded event history
        assert d.used["r"] == 3
        await d.close()

    asyncio.run(run())


def test_failed_attempt_consumes_quota_and_is_never_retried():
    async def run():
        log = []
        d = Dispatcher(lambda *_: None)
        a = adapter(log, fail=True)
        d.submit(event(0), a, ExecutionPolicy())
        await idle(d)
        assert d.used["r"] == 1 and d.stats["r"]["failed"] == 1
        assert not d.submit(event(1), a, ExecutionPolicy())
        assert len([x for x in log if x[0] == "start"]) == 1
        assert len([x for x in log if x[0] == "close"]) == 1
        await d.close()

    asyncio.run(run())


def test_replace_drains_before_reusing_resources():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        a = adapter(log, resources=("device",), release=release)
        policy = ExecutionPolicy(trigger="rising", max_executions=None, busy="replace")
        d.submit(event(0), a, policy)
        await spin_until(lambda: bool(log))
        d.submit(event(1), a, policy)
        await spin_until(lambda: ("start", "r-1") in log)
        assert log.index(("close", None)) < log.index(("start", "r-1"))
        release.set()
        await idle(d)
        assert d.stats["r"]["cancelled"] == 1 and d.stats["r"]["completed"] == 1
        await d.close()

    asyncio.run(run())


def test_cancellation_before_first_instruction_releases_resources():
    async def run():
        log = []
        d = Dispatcher(lambda *_: None)
        d.submit(event(0), adapter(log, resources=("x",)), ExecutionPolicy())
        d.cancel_rule("r", reason="test")
        await spin_until(lambda: not d.active)
        assert not d.held and not log
        assert d.used["r"] == 1  # conservative reservation cannot create a second chance
        await d.close()

    asyncio.run(run())


def test_guard_false_or_unknown_cancels_active_and_pending():
    async def run():
        log, release = [], asyncio.Event()
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(compare()),
                    adapter(log, release=release),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None),
                    guard=compile_condition(compare(name="b")),
                ),
            )
        )
        runtime.feed(state(0, 0, 2))
        runtime.feed(state(1, 2, 2))
        await spin_until(lambda: bool(log))
        runtime.feed(state(2, 0, 2))
        runtime.feed(state(3, 2, 2))
        assert len(runtime.dispatcher.pending) == 1
        runtime.feed(state(4, 2, 0))
        await spin_until(lambda: not runtime.dispatcher.active)
        assert not runtime.dispatcher.pending and runtime.dispatcher.stats["r"]["cancelled"] == 1
        runtime.feed(state(5, 0, 2))
        runtime.feed(state(6, 2, 2))
        await spin_until(lambda: len([x for x in log if x[0] == "start"]) == 2)
        runtime.invalidate()
        await spin_until(lambda: not runtime.dispatcher.active)
        assert runtime.dispatcher.stats["r"]["cancelled"] == 2
        await runtime.close()

    asyncio.run(run())


def test_wall_clock_execution_timeout_cleans_up():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        d.submit(event(0), adapter(log, release=release), ExecutionPolicy(timeout_s=0.001))
        await asyncio.sleep(0.01)
        await idle(d)
        assert d.stats["r"]["failed"] == 1 and not d.held
        assert ("close", None) in log
        await d.close()

    asyncio.run(run())


def test_stop_is_idempotent_cancels_work_and_rejects_new_events():
    async def run():
        log, release = [], asyncio.Event()
        d = Dispatcher(lambda *_: None)
        policy = ExecutionPolicy(trigger="rising", max_executions=None)
        for i in range(3):
            d.submit(event(i), adapter(log, release=release), policy)
        await spin_until(lambda: bool(log))
        await d.close()
        await d.close()
        assert not d.active and not d.pending and not d.held
        assert not d.submit(event(4), adapter(log), policy)
        assert d.stats["r"]["cancelled_pending"] == 2

    asyncio.run(run())


def test_reset_run_identity_does_not_reuse_quotas():
    async def run():
        runtime = ReactiveRuntime((Reaction("r", compile_condition(compare()), adapter([])),))
        runtime.feed(state(0, 0))
        other = state(1, 2)
        with pytest.raises(ValueError, match="run"):
            runtime.feed(replace(other, evidence=replace(other.evidence, generation=2)))
        assert runtime.dispatcher.used["r"] == 0
        await runtime.close()

    asyncio.run(run())


def test_shared_device_quota_covers_multiple_rules():
    async def run():
        log = []
        policy = ExecutionPolicy(quota_key="physical-operation")
        runtime = ReactiveRuntime(
            (
                Reaction("a", lambda _: True, adapter(log), execution=policy),
                Reaction("b", lambda _: True, adapter(log), execution=policy),
            )
        )
        runtime.feed(state(0))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["physical-operation"] == 1
        assert len([x for x in log if x[0] == "start"]) == 1
        await runtime.close()

    asyncio.run(run())


def test_shared_quota_conflicting_declarations_fail_before_execution():
    with pytest.raises(ValueError, match="shared quota"):
        ReactiveRuntime(
            (
                Reaction("a", lambda _: False, adapter([]), execution=ExecutionPolicy(quota_key="q")),
                Reaction(
                    "b",
                    lambda _: False,
                    adapter([]),
                    execution=ExecutionPolicy(trigger="rising", max_executions=2, quota_key="q"),
                ),
            )
        )


def test_cleanup_failure_poisoned_resource_cannot_be_reused_by_another_rule():
    async def run():
        log = []
        d = Dispatcher(lambda *_: None)
        d.submit(event(0, "a"), adapter(log, resources=("x",), cleanup_fail=True), ExecutionPolicy())
        d.submit(event(0, "b"), adapter(log, resources=("x",)), ExecutionPolicy())
        await spin_until(lambda: not d.active)
        assert "x" in d.poisoned and d.held["x"] == "faulted"
        assert not d.pending and not any(x == ("start", "b-0") for x in log)
        assert not d.submit(event(1, "c"), adapter(log, resources=("x",)), ExecutionPolicy())
        await d.close()

    asyncio.run(run())


def test_condition_timeout_can_be_explicitly_reset_without_restoring_quota():
    async def run():
        c = compile_condition(dict(compare(), timeout_s=0.01))
        runtime = ReactiveRuntime((Reaction("r", c, adapter([])),))
        runtime.feed(state(0, 0))
        runtime.feed(state(1, 0))
        assert "r" in runtime.faults
        runtime.reset_rule("r")
        runtime.feed(state(2, 2))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        await runtime.close()

    asyncio.run(run())


def test_initial_fire_is_explicit_opt_in_for_repeated_rules():
    async def run():
        runtime = ReactiveRuntime(
            (
                Reaction(
                    "r",
                    compile_condition(compare()),
                    adapter([]),
                    execution=ExecutionPolicy(trigger="rising", max_executions=None, initial="fire"),
                ),
            )
        )
        runtime.feed(state(0, 2))
        await idle(runtime.dispatcher)
        assert runtime.dispatcher.used["r"] == 1
        await runtime.close()

    asyncio.run(run())


@pytest.mark.parametrize(
    "kwargs",
    [
        dict(trigger="invalid"),
        dict(initial="invalid"),
        dict(max_executions=True),
        dict(max_executions=0),
        dict(max_parallel=2),
        dict(queue_limit=0),
        dict(busy="invalid"),
        dict(timeout_s=float("inf")),
        dict(timeout_s=0),
        dict(quota_key=""),
    ],
)
def test_invalid_execution_policy_is_rejected(kwargs):
    with pytest.raises(ValueError):
        ExecutionPolicy(**kwargs)


def test_stop_cancellation_still_drains_cleanup():
    async def run():
        cleanup_entered, cleanup_release = asyncio.Event(), asyncio.Event()

        class SlowCleanup(Work):
            async def close(self):
                cleanup_entered.set()
                await cleanup_release.wait()
                await super().close()

        d = Dispatcher(lambda *_: None)
        log = []
        d.submit(event(0), ActionAdapter(lambda: SlowCleanup(log, release=asyncio.Event())), ExecutionPolicy())
        await spin_until(lambda: bool(log))
        stopper = asyncio.create_task(d.close())
        await cleanup_entered.wait()
        stopper.cancel()
        await asyncio.sleep(0)
        stopper.cancel()
        cleanup_release.set()
        with pytest.raises(asyncio.CancelledError):
            await stopper
        assert not d.active and ("close", None) in log

    asyncio.run(run())


def test_trigger_evidence_is_immutable_and_detached():
    details = {"condition": {"value": True}}
    trigger = TriggerEvent("one", "r", 1, state(0), details)
    details["condition"]["value"] = False
    assert trigger.document()["verdict"]["condition"]["value"] is True
    with pytest.raises(TypeError):
        trigger.verdict["condition"]["value"] = False


def test_evidence_failure_is_terminal_even_if_caller_swallows_exception():
    async def run():
        runtime = ReactiveRuntime((Reaction("r", compile_condition(compare()), adapter([])),))
        runtime.feed(state(0, 0))
        bad = state(1, 2)
        with pytest.raises(ValueError):
            runtime.feed(replace(bad, evidence=replace(bad.evidence, generation=2)))
        runtime.feed(state(2, 2))
        assert runtime.closed and not runtime.dispatcher.used
        await runtime.close()

    asyncio.run(run())


def test_condition_instances_cannot_share_mutable_activation_history():
    condition = compile_condition(compare())
    with pytest.raises(ValueError, match="activation scopes"):
        ReactiveRuntime((Reaction("a", condition, adapter([])), Reaction("b", condition, adapter([]))))
