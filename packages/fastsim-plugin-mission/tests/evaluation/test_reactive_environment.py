"""Conditions use physical evidence while robot work remains independent."""

import asyncio

import pytest
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginServices
from tests.evaluation.test_button_fluid_effect import AUTHORED_JOINT, EMITTER, ENTITY, JOINT, Events, Fluid, Scene

from fastsim_plugin_mission._contract import PLUGIN_VERSION
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp
from fastsim_plugin_mission.reactive.plugin import PLUGIN_ID, plugin_factory
from fastsim_plugin_mission.reactive.runtime import Reaction, ReactiveRuntime


def snapshot(tick, *, generation=1):
    stamp = EvidenceStamp("run", generation, tick, tick / 60, tick + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(stamp, (), (), (), (), ())


class Action:
    def __init__(self, *, block=False, fail=False):
        self.calls = 0
        self.closed = 0
        self.block, self.fail = block, fail
        self.entered = asyncio.Event()

    async def execute(self, state):
        self.calls += 1
        self.entered.set()
        if self.fail:
            raise RuntimeError("ambiguous activation")
        if self.block:
            await asyncio.Event().wait()

    async def close(self):
        self.closed += 1


def test_stability_dedup_gap_false_and_latch():
    async def run():
        action = Action()
        matched = False
        runtime = ReactiveRuntime((Reaction("button", lambda _: matched, action, stable_ticks=2),))
        runtime.feed(snapshot(0))
        matched = True
        runtime.feed(snapshot(1))
        runtime.feed(snapshot(1))
        runtime.feed(snapshot(3))  # skipped tick resets stability
        await asyncio.sleep(0)
        assert action.calls == 0
        matched = False
        runtime.feed(snapshot(4))
        matched = True
        runtime.feed(snapshot(5))
        runtime.feed(snapshot(6))
        runtime.feed(snapshot(7))
        await asyncio.sleep(0)
        assert action.calls == 1
        await runtime.close()

    asyncio.run(run())


def test_slow_effect_does_not_block_other_reactions_or_robot_and_stop_drains():
    async def run():
        slow, fast = Action(block=True), Action()
        runtime = ReactiveRuntime((Reaction("slow", lambda _: True, slow), Reaction("fast", lambda _: True, fast)))
        runtime.feed(snapshot(0))
        await slow.entered.wait()
        await fast.entered.wait()
        robot = []

        async def foreground():
            robot.extend(range(3))

        await foreground()
        assert robot == [0, 1, 2] and not runtime.tasks["slow"].done()
        await runtime.close()
        assert all(task.done() for task in runtime.tasks.values())
        assert slow.closed == fast.closed == 1
        runtime.feed(snapshot(1))
        assert slow.calls == fast.calls == 1

    asyncio.run(run())


def test_ambiguous_action_failure_is_not_retried_and_cleans_up():
    async def run():
        action = Action(fail=True)
        runtime = ReactiveRuntime((Reaction("button", lambda _: True, action),))
        runtime.feed(snapshot(0))
        await runtime.tasks["button"]
        runtime.feed(snapshot(1))
        assert action.calls == 1 and action.closed == 1
        assert "button" in runtime.faults
        await runtime.close()

    asyncio.run(run())


@pytest.mark.parametrize("other", [snapshot(1, generation=2), snapshot(0)])
def test_reset_and_regression_fail_closed(other):
    async def run():
        runtime = ReactiveRuntime((Reaction("never", lambda _: False, Action()),))
        runtime.feed(snapshot(1))
        with pytest.raises(ValueError):
            runtime.feed(other)
        await runtime.close()

    asyncio.run(run())


def setup(tmp_path, *, condition=None, rules=None):
    rule = dict(
        name="coffee",
        condition=condition
        or dict(
            kind="joint_position",
            entity_id=ENTITY,
            joint_id=AUTHORED_JOINT,
            unit="m",
            reference="initial",
            direction=1,
            operator="gte",
            threshold=0.0002,
        ),
        action=dict(kind="fluid", emitter_id=EMITTER),
    )
    binding = PluginBinding(
        instance="reactive",
        component=freeze(dict(identity=PLUGIN_ID, version=PLUGIN_VERSION, variant="test", manifest_sha256="d" * 64)),
        role="data_consumer",
        requirements=freeze({}),
        bindings=freeze({}),
        access=freeze(dict(control={}, observe=[], services=[])),
        session=freeze({}),
        config=freeze(dict(rules=rules or [rule], output_directory=str(tmp_path), poll_s=0.001)),
    )
    scene, fluid, events = Scene(), Fluid(), Events()
    context = PluginRuntimeContext(
        "run-effect",
        "a" * 64,
        binding,
        PluginServices({"scene.query": scene, "fluid.emitters": fluid, "event.publish": events}),
    )
    return plugin_factory().create(binding), context, scene, fluid, events


def test_real_scene_adapter_triggers_by_displacement_without_robot_services(tmp_path):
    async def run():
        plugin, context, scene, fluid, events = setup(tmp_path)
        scene.advance(0.013)
        await plugin.prepare(context)
        scene.advance(0.0131)
        await plugin._sample()
        await asyncio.sleep(0)
        assert fluid.calls == []
        scene.advance(0.0133)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]
        assert fluid.calls == [(EMITTER, True)]
        scene.advance(0.02)
        await plugin._sample()
        assert fluid.calls == [(EMITTER, True)]
        await plugin.stop("completed")
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        await plugin.close()
        assert len(fluid.calls) == 2
        assert any(topic.endswith("triggered") for topic, _ in events.calls)

    asyncio.run(run())


def test_close_without_stop_also_stops_owned_effect(tmp_path):
    async def run():
        plugin, context, scene, fluid, _ = setup(tmp_path)
        await plugin.prepare(context)
        scene.advance(0.001)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]
        await plugin.close()
        assert fluid.calls[-1] == (EMITTER, False)

    asyncio.run(run())


def test_background_start_and_stop_without_trigger(tmp_path):
    async def run():
        plugin, context, _scene, fluid, _ = setup(tmp_path)
        await plugin.prepare(context)
        await plugin.start()
        await asyncio.sleep(0.003)
        await plugin.stop("cancelled")
        assert fluid.calls == [] and plugin.task.done()

    asyncio.run(run())


def test_duplicate_emitter_rules_are_rejected(tmp_path):
    rule = dict(
        name="a",
        condition=dict(
            kind="joint_position", entity_id=ENTITY, joint_id=AUTHORED_JOINT, unit="m", operator="gte", threshold=0.1
        ),
        action=dict(kind="fluid", emitter_id=EMITTER),
    )
    with pytest.raises(PluginContractError):
        setup(tmp_path, rules=[rule, dict(rule, name="b")])


def test_condition_failure_cannot_enable_action():
    async def run():
        action = Action()

        def bad_condition(_):
            raise ValueError("missing joint")

        runtime = ReactiveRuntime((Reaction("bad", bad_condition, action),))
        runtime.feed(snapshot(0))
        await asyncio.sleep(0)
        assert action.calls == 0 and runtime.faults == {"bad": "missing joint"}
        await runtime.close()

    asyncio.run(run())


def test_transient_read_failure_breaks_stability_without_rebaselining():
    async def run():
        action = Action()
        runtime = ReactiveRuntime((Reaction("button", lambda _: True, action, stable_ticks=2),))
        runtime.feed(snapshot(0))
        runtime.invalidate()
        runtime.feed(snapshot(1))
        await asyncio.sleep(0)
        assert action.calls == 0
        runtime.feed(snapshot(2))
        await runtime.tasks["button"]
        assert action.calls == 1
        await runtime.close()

    asyncio.run(run())


def test_negative_press_direction(tmp_path):
    async def run():
        condition = dict(
            kind="joint_position",
            entity_id=ENTITY,
            joint_id=AUTHORED_JOINT,
            unit="m",
            reference="initial",
            direction=-1,
            operator="gte",
            threshold=0.0002,
        )
        plugin, context, scene, fluid, _ = setup(tmp_path, condition=condition)
        scene.advance(0.013)
        await plugin.prepare(context)
        scene.advance(0.014)
        await plugin._sample()
        assert fluid.calls == []
        scene.advance(0.0127)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]
        assert fluid.calls == [(EMITTER, True)]
        await plugin.close()

    asyncio.run(run())


def test_metric_condition_reuses_evaluator(tmp_path):
    from fastsim_plugin_mission.reactive.plugin import ReactiveEnvironmentPlugin

    async def run():
        plugin, context, scene, fluid, _ = setup(tmp_path)
        config = dict(plugin.binding.config)
        config["evaluation"] = dict(
            schema="mission-evaluation/2",
            metrics=dict(
                pressed=dict(
                    kind="joint_error", entity_id=ENTITY, joint_id=JOINT, unit="m", target=0.001, tolerance=0.00001
                )
            ),
        )
        config["rules"] = [
            dict(
                name="coffee",
                condition=dict(kind="metric", metric_id="pressed"),
                action=dict(kind="fluid", emitter_id=EMITTER),
            )
        ]
        from dataclasses import replace

        binding = replace(plugin.binding, config=freeze(config))
        plugin = ReactiveEnvironmentPlugin(binding)
        context = replace(context, binding=binding)
        await plugin.prepare(context)
        scene.advance(0.001)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]
        assert fluid.calls == [(EMITTER, True)]
        await plugin.close()

    asyncio.run(run())


def test_active_emitter_cannot_be_adopted(tmp_path):
    from fastsim.runtime import FluidEmitterState

    async def run():
        plugin, context, _, fluid, _ = setup(tmp_path)
        fluid.state = FluidEmitterState.ACTIVE
        with pytest.raises(PluginContractError, match="paused"):
            await plugin.prepare(context)
        await plugin.close()
        assert fluid.calls == []

    asyncio.run(run())


def test_ambiguous_fluid_enable_stops_effect_and_never_retries(tmp_path):
    async def run():
        plugin, context, scene, fluid, _ = setup(tmp_path)
        await plugin.prepare(context)
        fluid.fail_enable = True
        scene.advance(0.001)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        scene.advance(0.002)
        await plugin._sample()
        assert len(fluid.calls) == 2 and "coffee" in plugin.runtime.faults
        await plugin.close()

    asyncio.run(run())


def test_background_recovers_transient_stale_read(tmp_path):
    from fastsim_plugin_mission.evaluation.models import EvaluationError, EvaluationReadError

    async def run():
        plugin, context, scene, fluid, _ = setup(tmp_path)
        await plugin.prepare(context)
        original = plugin.source.snapshot
        count = 0

        async def read():
            nonlocal count
            count += 1
            if count == 1:
                raise EvaluationReadError(EvaluationError("EVIDENCE_STALE", "paused physics"))
            return await original()

        plugin.source.snapshot = read
        await plugin.start()
        await asyncio.sleep(0.005)
        assert not plugin.task.done()
        scene.advance(0.001)
        for _ in range(100):
            if fluid.calls:
                break
            await asyncio.sleep(0.001)
        assert fluid.calls == [(EMITTER, True)]
        await plugin.close()

    asyncio.run(run())


def test_reset_closes_monitor_and_owned_emitter(tmp_path):
    from fastsim_plugin_mission.evaluation.models import EvaluationError, EvaluationReadError

    async def run():
        plugin, context, scene, fluid, _ = setup(tmp_path)
        await plugin.prepare(context)
        scene.advance(0.001)
        await plugin._sample()
        await plugin.runtime.tasks["coffee"]

        async def reset_read():
            raise EvaluationReadError(EvaluationError("GENERATION_CHANGED", "world restored"))

        plugin.source.snapshot = reset_read
        await plugin.start()
        with pytest.raises(EvaluationReadError, match="GENERATION_CHANGED"):
            await plugin.task
        assert plugin.runtime.closed
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        await plugin.close()

    asyncio.run(run())
