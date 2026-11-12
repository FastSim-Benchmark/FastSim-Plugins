"""Generic host integration uses SceneQuery and explicit adapter registration."""

import asyncio
import json
from dataclasses import replace

import pytest
from fastsim.plan import freeze
from fastsim.plan.immutable import PortableValueError
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginServices
from tests.evaluation.test_button_fluid_effect import AUTHORED_JOINT, ENTITY, Events, Scene
from tests.evaluation.test_reactive_execution import Work, idle

from fastsim_plugin_mission._contract import PLUGIN_VERSION
from fastsim_plugin_mission.evaluation.models import EvaluationReadError
from fastsim_plugin_mission.reactive import ActionAdapter
from fastsim_plugin_mission.reactive.plugin import PLUGIN_ID, ReactiveEnvironmentPlugin


def condition(threshold=0.5):
    return dict(
        kind="joint_position", entity_id=ENTITY, joint_id=AUTHORED_JOINT, unit="m", operator="gte", threshold=threshold
    )


def setup(tmp_path, rules, *, builders=None, settings=None):
    binding = PluginBinding(
        instance="logic",
        component=freeze(dict(identity=PLUGIN_ID, version=PLUGIN_VERSION, variant="test", manifest_sha256="d" * 64)),
        role="data_consumer",
        requirements=freeze({}),
        bindings=freeze({}),
        access=freeze(dict(control={}, observe=[], services=[])),
        session=freeze({}),
        config=freeze(dict(rules=rules, output_directory=str(tmp_path), **(settings or {}))),
    )
    scene, events = Scene(), Events()
    context = PluginRuntimeContext(
        "run-effect", "a" * 64, binding, PluginServices({"scene.query": scene, "event.publish": events})
    )
    return ReactiveEnvironmentPlugin(binding, action_adapters=builders), context, scene, events


def rule(**kwargs):
    return dict(name="rule", condition=condition(), action=dict(kind="event", topic="test.logical_action"), **kwargs)


def test_host_repeated_edges_need_no_robot_or_fluid_service(tmp_path):
    async def run():
        plugin, context, scene, events = setup(tmp_path, [rule(execution=dict(trigger="rising"))])
        await plugin.prepare(context)
        for value in (0, 1, 1, 0, 1):
            scene.advance(value)
            await plugin._sample()
            await asyncio.sleep(0)
        await idle(plugin.runtime.dispatcher)
        assert len([topic for topic, _ in events.calls if topic == "test.logical_action"]) == 2
        before_stop = len(events.calls)
        await plugin.stop("completed")
        assert len(events.calls) == before_stop  # no event publication after stop
        status = json.loads((tmp_path / "reactive-status.json").read_text())
        assert status["execution"]["closed"]
        assert status["execution"]["counts"]["rule"]["completed"] == 2
        records = [json.loads(line) for line in (tmp_path / "reactive-events.jsonl").read_text().splitlines()]
        triggers = [r for r in records if r["kind"] == "triggered"]
        assert len({r["details"]["event_id"] for r in triggers}) == 2
        assert all(r["details"]["evidence"]["run_id"] == "run-effect" for r in triggers)

    asyncio.run(run())


def test_host_observes_press_edges_when_scene_publications_skip_physics_ticks(tmp_path):
    async def run():
        plugin, context, scene, events = setup(tmp_path, [rule(execution=dict(trigger="rising", busy="reject"))])
        await plugin.prepare(context)
        # A 30 Hz scene reader over 60 Hz physics must still see release -> press.
        # Publication sequence advances normally; only physics ticks have a stride.
        for index, value in enumerate((0, 1, 1, 0, 1), 1):
            scene.advance(value)
            scene.dynamic = replace(scene.dynamic, sim_tick=index * 2, sim_time_s=index / 30)
            await plugin._sample()
            await idle(plugin.runtime.dispatcher)
        assert len([topic for topic, _ in events.calls if topic == "test.logical_action"]) == 2
        assert plugin.runtime.cycles["rule"] == 2
        await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("gap", (0, -1, 61, True))
def test_host_rejects_invalid_sample_gap_budget(tmp_path, gap):
    with pytest.raises(PluginContractError):
        setup(tmp_path, [rule()], settings=dict(max_sample_gap_s=gap))


def test_custom_adapter_executes_independently_and_cleanup_is_owned(tmp_path):
    async def run():
        log, release = [], asyncio.Event()

        def builder(config, context):
            assert config["kind"] == "test_work" and context.run_id == "run-effect"
            return ActionAdapter(lambda: Work(log, release=release), ("test:resource",))

        r = rule()
        r["action"] = dict(kind="test_work")
        plugin, context, scene, _ = setup(tmp_path, [r], builders={"test_work": builder})
        await plugin.prepare(context)
        scene.advance(1)
        await plugin._sample()
        await asyncio.sleep(0)
        assert log[0][0] == "start"
        assert plugin.runtime.dispatcher.active
        release.set()
        await idle(plugin.runtime.dispatcher)
        await plugin.close()
        assert [kind for kind, _ in log] == ["start", "finish", "close"]

    asyncio.run(run())


def test_completed_action_persists_idle_status_after_task_cleanup(tmp_path):
    async def run():
        release = asyncio.Event()

        def builder(config, context):
            return ActionAdapter(lambda: Work([], release=release), ("test:resource",))

        r = rule()
        r["action"] = dict(kind="test_work")
        plugin, context, scene, _ = setup(tmp_path, [r], builders={"test_work": builder})
        await plugin.prepare(context)
        scene.advance(1)
        await plugin._sample()
        await asyncio.sleep(0)
        release.set()
        await idle(plugin.runtime.dispatcher)
        await asyncio.sleep(0)  # Task done callbacks publish the settled state.
        status = json.loads((tmp_path / "reactive-status.json").read_text())
        assert status["execution"]["counts"]["rule"]["completed"] == 1
        assert status["execution"]["active"] == []
        assert status["execution"]["held_resources"] == {}
        assert status["last_event"]["kind"] == "action_settled"
        await plugin.close()

    asyncio.run(run())


def test_generic_nested_sequence_and_unknown_not_do_not_fire_early(tmp_path):
    async def run():
        r = rule()
        r["condition"] = dict(
            kind="sequence",
            children=[
                condition(0.5),
                dict(
                    kind="and", children=[condition(0.8), dict(kind="not", condition=dict(condition(1), operator="gt"))]
                ),
            ],
        )
        plugin, context, scene, events = setup(tmp_path, [r])
        await plugin.prepare(context)
        scene.advance(0.6)
        await plugin._sample()
        assert not plugin.runtime.dispatcher.used
        scene.advance(0.9)
        await plugin._sample()
        await idle(plugin.runtime.dispatcher)
        assert any(topic == "test.logical_action" for topic, _ in events.calls)
        await plugin.close()

    asyncio.run(run())


def test_unknown_action_and_invalid_nested_condition_fail_before_prepare(tmp_path):
    r = rule()
    r["action"] = dict(kind="unregistered")
    with pytest.raises(PluginContractError):
        setup(tmp_path, [r])
    r = rule()
    r["condition"] = dict(kind="not", condition=dict(kind="invalid"))
    with pytest.raises(PluginContractError):
        setup(tmp_path, [r])


def test_output_directory_reuse_is_rejected(tmp_path):
    async def run():
        first, context, _, _ = setup(tmp_path, [rule()])
        await first.prepare(context)
        second, context2, _, _ = setup(tmp_path, [rule()])
        with pytest.raises(FileExistsError):
            await second.prepare(context2)
        await second.close()
        await first.close()

    asyncio.run(run())


def test_snapshot_clock_conflict_stops_the_host_without_triggering(tmp_path):
    async def run():
        plugin, context, scene, events = setup(tmp_path, [rule()])
        await plugin.prepare(context)
        scene.dynamic = replace(scene.dynamic, generation=2)
        scene.static = replace(scene.static, generation=2)
        await plugin.start()
        with pytest.raises(EvaluationReadError, match="GENERATION_CHANGED"):
            await asyncio.wait_for(plugin.task, timeout=1.0)
        assert plugin.runtime.closed and not plugin.runtime.dispatcher.used
        assert not any(topic == "test.logical_action" for topic, _ in events.calls)
        await plugin.close()

    asyncio.run(run())


def test_slow_render_snapshot_freshness_is_configurable_and_preserves_press(tmp_path):
    import time

    async def run():
        plugin, context, scene, events = setup(
            tmp_path, [rule(execution=dict(trigger="rising"))], settings=dict(max_snapshot_age_s=3.0)
        )
        scene.dynamic = replace(scene.dynamic, captured_monotonic_ns=time.monotonic_ns() - 500_000_000)
        await plugin.prepare(context)
        await plugin._sample()  # Released state arms the rising edge.
        scene.advance(1)
        scene.dynamic = replace(scene.dynamic, captured_monotonic_ns=time.monotonic_ns() - 500_000_000)
        await plugin._sample()  # Published after a slow render step, still within configured age.
        await idle(plugin.runtime.dispatcher)
        assert len([topic for topic, _ in events.calls if topic == "test.logical_action"]) == 1
        await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("age", [0, -1, float("nan"), 61])
def test_snapshot_freshness_configuration_rejects_invalid_values(tmp_path, age):
    with pytest.raises((PluginContractError, PortableValueError)):
        setup(tmp_path, [rule()], settings=dict(max_snapshot_age_s=age))


def test_monitor_fault_is_reported_as_a_failed_task_and_cleanup_is_idempotent(tmp_path):
    async def run():
        plugin, context, _, events = setup(tmp_path, [rule()])
        await plugin.prepare(context)

        async def fail():
            raise RuntimeError("measurement contract broken")

        plugin.source.snapshot = fail
        await plugin.start()
        with pytest.raises(RuntimeError, match="measurement contract broken"):
            await asyncio.wait_for(plugin.task, 0.2)
        assert plugin.runtime.closed
        assert any(topic == "environment.reactive.monitor_failed" for topic, _ in events.calls)
        status = json.loads((tmp_path / "reactive-status.json").read_text())
        assert status["faults"] and all("monitor failed" in message for message in status["faults"].values())
        await plugin.close()
        await plugin.close()

    asyncio.run(run())


def test_host_delays_generic_action_from_trigger_sample_while_monitor_keeps_running(tmp_path):
    async def run():
        r = rule(execution=dict(trigger="rising", busy="reject"))
        r["action"]["delay_simulation_s"] = 3.3
        plugin, context, scene, events = setup(tmp_path, [r])
        await plugin.prepare(context)
        assert plugin.clock is not None
        scene.advance(0)
        await plugin._sample()
        scene.advance(1)
        await plugin._sample()
        trigger_time = scene.dynamic.sim_time_s
        await asyncio.sleep(0)
        assert plugin.runtime.dispatcher.active
        # A second edge during the delay is busy, without any queued event.
        for value in (0, 1, 0):
            scene.advance(value)
            await plugin._sample()
            await asyncio.sleep(0)
        assert plugin.runtime.dispatcher.stats["rule"]["rejected"] == 1
        assert not plugin.runtime.dispatcher.pending
        scene.advance(0)
        scene.dynamic = replace(scene.dynamic, sim_tick=199, sim_time_s=trigger_time + 3.3 - 0.001)
        await plugin._sample()
        await asyncio.sleep(0)
        assert not any(topic == "test.logical_action" for topic, _ in events.calls)
        scene.advance(0)
        scene.dynamic = replace(scene.dynamic, sim_tick=200, sim_time_s=trigger_time + 3.3)
        await plugin._sample()
        await idle(plugin.runtime.dispatcher)
        assert len([topic for topic, _ in events.calls if topic == "test.logical_action"]) == 1
        elapsed = [payload for topic, payload in events.calls if topic.endswith("action_delay_elapsed")]
        assert elapsed[0]["details"]["observed_sim_time_s"] == trigger_time + 3.3
        assert plugin.runtime.dispatcher.stats["rule"]["completed"] == 1
        await plugin.close()

    asyncio.run(run())


def test_host_passes_only_effect_config_to_custom_builder_and_zero_delay_has_no_clock(tmp_path):
    async def run():
        configs = []

        def builder(config, context):
            configs.append(config)
            return ActionAdapter(lambda: Work([]))

        r = rule()
        r["action"] = dict(kind="test_work", delay_simulation_s=0)
        plugin, context, scene, _ = setup(tmp_path, [r], builders={"test_work": builder})
        await plugin.prepare(context)
        assert plugin.clock is None and configs == [dict(kind="test_work")]
        scene.advance(1)
        await plugin._sample()
        await idle(plugin.runtime.dispatcher)
        await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("delay", (-1, True, float("nan"), float("inf"), 3601))
def test_host_invalid_delay_fails_before_prepare(tmp_path, delay):
    r = rule()
    r["action"]["delay_simulation_s"] = delay
    with pytest.raises((PluginContractError, PortableValueError)):
        setup(tmp_path, [r])


def test_host_stop_during_delay_cannot_publish_delayed_effect(tmp_path):
    async def run():
        r = rule()
        r["action"]["delay_simulation_s"] = 3.3
        plugin, context, scene, events = setup(tmp_path, [r])
        await plugin.prepare(context)
        scene.advance(1)
        await plugin._sample()
        await asyncio.sleep(0)
        await plugin.close()
        assert plugin.clock.failure is not None
        assert not any(topic == "test.logical_action" for topic, _ in events.calls)
        assert not plugin.runtime.dispatcher.active

    asyncio.run(run())


@pytest.mark.parametrize("monitor", (False, True))
def test_host_stop_at_deadline_fences_ready_delay_before_effect_submission(tmp_path, monitor):
    async def run():
        r = rule()
        r["action"]["delay_simulation_s"] = 3.3
        plugin, context, scene, events = setup(tmp_path, [r])
        await plugin.prepare(context)
        scene.advance(1)
        await plugin._sample()
        await asyncio.sleep(0)  # Invocation is suspended on the clock.
        scene.advance(0)
        scene.dynamic = replace(scene.dynamic, sim_tick=199, sim_time_s=1 / 60 + 3.3)
        await plugin._sample()  # Wake delay without giving it an event-loop turn yet.
        if monitor:
            await plugin.start()
        await plugin.close()
        assert not any(topic == "test.logical_action" for topic, _ in events.calls)
        assert not plugin.runtime.dispatcher.active and not plugin.runtime.dispatcher.held

    asyncio.run(run())
