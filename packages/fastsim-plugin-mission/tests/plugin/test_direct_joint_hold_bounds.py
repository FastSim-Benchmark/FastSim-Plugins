"""Direct commands distinguish captured holds from authored and free axes."""

import asyncio
import math
from contextlib import asynccontextmanager
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.scenario import ScenarioSection
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext
from fastsim.plugins.easy import PluginControlStatus
from fastsim_plugin_mission_test_support.graphs import serial_task

from fastsim_plugin_mission.task.config import ActionConfig, ActionType
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from tests.plugin.test_public_world_capture import (
    _action,
    _binding,
    _Capture,
    _Client,
    _config,
    _Events,
    _ExecutionSession,
    _planning,
    _Scenario,
    _services,
    mission_module,
    plugin_factory,
)


def _bounded_source(capture_id, raw, *, lower=-1., upper=0., tick=1):
    planning = _planning(capture_id, raw, geometry=False, world_revision=tick)
    articulation = planning.scene_catalog.articulations[0]
    planning.scene_catalog = replace(planning.scene_catalog, articulations=(replace(
        articulation, joints=tuple(replace(joint, lower=lower, upper=upper)
                                   if joint.authored_name == "joint2" else joint
                                   for joint in articulation.joints),
    ),))
    return _Capture(planning, raw)


@asynccontextmanager
async def _prepared(monkeypatch, sources, statuses=None):
    binding = _binding(config=_config(geometry=False))
    locked = _Scenario("run-mission", "a" * 64)
    client, events = _Client(list(sources), statuses=statuses), _Events()
    monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
    plugin = plugin_factory().create(binding)
    try:
        await plugin.prepare(PluginRuntimeContext(
            "run-mission", "a" * 64, binding,
            _services(locked, "run-mission", "a" * 64, events=events),
        ))
        plugin._session = _ExecutionSession()
        yield plugin, next(iter(plugin._targets.values())), client, events
    finally:
        await plugin.close()


@pytest.mark.parametrize("raw_hold,lower,upper,boundary", [
    (1.1301285e-8, -1., 0., 0.), (-1.00000002, -1., 0., -1.),
    (-5e-10, 0., 1., 0.),
])
def test_omitted_hold_is_bounded_only_in_future_command_and_keeps_raw_capture(
    monkeypatch, raw_hold, lower, upper, boundary,
):
    async def run():
        raw = (.4, raw_hold)
        source = _bounded_source("hold", raw, lower=lower, upper=upper)
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, events):
            motion = JointMotion("prepare", MotionKind.JOINTS, "arm", {"joint1": .6})
            outcome = await plugin._submit_captured_motion_bounded(
                client, target=target, motion=motion, ordinal=15,
            )
            assert client.paths == [(raw, (.6, boundary))]
            assert outcome.positions == (.6, boundary)
            assert source.view.target("arm", "arm").positions == raw
            assert source.view.planning.scene_state.articulation_states[0].positions == raw
            timing = [value for topic, value in events.events if topic == "mission.motion.time_parameterized"][-1]
            diagnostic = timing["direct_joint_command"]
            assert diagnostic["capture_id"] == "hold"
            assert diagnostic["generation"] == 1 and diagnostic["sim_tick"] == 1
            assert diagnostic["axes"] == ("joint1", "joint2")
            assert diagnostic["position_units"] == ("rad", "rad")
            assert diagnostic["path"] == client.paths[0]
            assert diagnostic["held_joints"] == ("joint2",)
            assert diagnostic["free_joints"] == ()
            assert diagnostic["corrections"][0]["original_position"] == raw_hold
            assert diagnostic["corrections"][0]["corrected_position"] == boundary
            assert source.closed

    asyncio.run(run())


@pytest.mark.parametrize("invalid", ["unit", "unknown", "duplicate", "missing_bound", "reversed", "infinite"])
def test_command_rejects_inexact_or_invalid_authoritative_catalog(monkeypatch, invalid):
    async def run():
        source = _bounded_source("catalog", (.4, 1e-8))
        articulation = source.view.planning.scene_catalog.articulations[0]
        joints = list(articulation.joints)
        index = next(i for i, joint in enumerate(joints) if joint.authored_name == "joint2")
        joint = joints[index]
        if invalid == "unit":
            joints[index] = replace(joint, position_unit="m")
        elif invalid == "unknown":
            joints[index] = replace(joint, authored_name="another-axis")
        elif invalid == "duplicate":
            joints.append(joint)
        elif invalid == "missing_bound":
            joints[index] = SimpleNamespace(authored_name="joint2", position_unit="rad", lower=-1.)
        elif invalid == "reversed":
            joints[index] = SimpleNamespace(authored_name="joint2", position_unit="rad", lower=1., upper=0.)
        else:
            joints[index] = SimpleNamespace(authored_name="joint2", position_unit="rad", lower=-math.inf, upper=0.)
        source.view.planning.scene_catalog = SimpleNamespace(articulations=(SimpleNamespace(
            entity_id=articulation.entity_id, joints=tuple(joints),
        ),))
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            with pytest.raises(PluginContractError):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert not client.paths and source.closed

    asyncio.run(run())


def test_unbounded_catalog_interval_keeps_public_semantics(monkeypatch):
    async def run():
        source = _bounded_source("unbounded", (.4, 50.), lower=None, upper=None)
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert client.paths == [((.4, 50.), (.6, 50.))]

    asyncio.run(run())


@pytest.mark.parametrize("value,allowed", [(-1., True), (0., True), (-.5, True),
                                          (math.nextafter(-1., -math.inf), False), (5e-10, False)])
def test_prepare_checks_later_stage_literals_before_any_control(monkeypatch, value, allowed):
    async def run():
        binding = _binding(config=_config(geometry=False))
        scenario = _Scenario("run-mission", "a" * 64)
        first, second = _action(), _action()
        first["name"], second["name"] = "first", "later"
        second["motions"]["close"]["joints"]["joint2"] = value
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([first, second])})
        services = _services(scenario, "run-mission", "a" * 64)
        services.require("scene.query").static = _bounded_source("catalog-only", (.4, .5)).view.planning.scene_catalog
        client = _Client([])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        plugin = plugin_factory().create(binding)
        try:
            if allowed:
                await plugin.prepare(PluginRuntimeContext("run-mission", "a" * 64, binding, services))
            else:
                with pytest.raises(PluginContractError, match="direct joint target exceeds physical bounds: joint2"):
                    await plugin.prepare(PluginRuntimeContext("run-mission", "a" * 64, binding, services))
                assert plugin._client is None
            assert not client.capture_arguments and not client.paths and plugin._session is None
        finally:
            await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("declaration", ["target", "equal_target", "free", "all_free", "large_hold"])
def test_invalid_future_coordinate_is_never_clipped_or_submitted(monkeypatch, declaration):
    async def run():
        raw_hold = 1e-4 if declaration == "large_hold" else 1e-8
        source = _bounded_source("invalid", (.4, raw_hold))
        options = {}
        goals = {"joint1": .6}
        if declaration in {"target", "equal_target"}:
            goals["joint2"] = 1e-7 if declaration == "target" else raw_hold
        elif declaration == "free":
            options["free_joints"] = ("joint2",)
        elif declaration == "all_free":
            options["unspecified_joints"] = "free"
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            motion = JointMotion("invalid", MotionKind.JOINTS, "arm", goals, **options)
            message = "numerical correction budget" if declaration == "large_hold" else "exceeds physical bounds"
            with pytest.raises(PluginContractError, match=message):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert not client.paths and source.closed
            assert not plugin._control_references.positions("run-mission", 1, plugin._session.session_id,
                                                            target.entity_id)

    asyncio.run(run())


@pytest.mark.parametrize("hold", [0., -.5, -1., 4 * 2**-23])
def test_existing_hold_roundoff_budget_and_in_range_values_are_preserved(monkeypatch, hold):
    async def run():
        source = _bounded_source("boundary", (.4, hold))
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert client.paths[0] == ((.4, hold), (.6, min(hold, 0.)))

    asyncio.run(run())


def test_next_float_beyond_existing_roundoff_budget_is_rejected(monkeypatch):
    async def run():
        hold = math.nextafter(4 * 2**-23, math.inf)
        source = _bounded_source("outside-budget", (.4, hold))
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, _events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            with pytest.raises(PluginContractError, match="numerical correction budget"):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert not client.paths and source.closed

    asyncio.run(run())


def test_stale_retry_recomputes_future_holds_and_keeps_each_attempt_identity(monkeypatch):
    async def run():
        sources = [_bounded_source("capture-1", (.4, 1e-8)),
                   _bounded_source("capture-2", (.5, 2e-8), tick=2)]
        statuses = [PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED]
        async with _prepared(monkeypatch, sources, statuses) as (plugin, target, client, events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert client.paths == [((.4, 1e-8), (.6, 0.)), ((.5, 2e-8), (.6, 0.))]
            diagnostics = [value["direct_joint_command"] for topic, value in events.events
                           if topic == "mission.motion.time_parameterized"]
            assert [value["capture_id"] for value in diagnostics] == ["capture-1", "capture-2"]
            assert [value["sim_tick"] for value in diagnostics] == [1, 2]
            assert [value["corrections"][0]["original_position"] for value in diagnostics] == [1e-8, 2e-8]
            assert all(source.closed for source in sources)

    asyncio.run(run())


@pytest.mark.parametrize("failure", ["reject", "cancel"])
def test_pre_submission_diagnostic_survives_control_failure_without_new_reference(monkeypatch, failure):
    async def run():
        source = _bounded_source("rejected", (.4, 1e-8))
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, events):
            async def reject(path, **_kwargs):
                assert path == ((.4, 1e-8), (.6, 0.))
                assert any(topic == "mission.motion.time_parameterized" for topic, _ in events.events)
                raise asyncio.CancelledError if failure == "cancel" else PluginContractError("physical rejection")

            client.control.joints = reject
            motion = JointMotion("move", MotionKind.JOINTS, "arm", {"joint1": .6})
            with pytest.raises(asyncio.CancelledError if failure == "cancel" else PluginContractError):
                await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            diagnostic = next(value["direct_joint_command"] for topic, value in events.events
                              if topic == "mission.motion.time_parameterized")
            assert diagnostic["capture_id"] == "rejected"
            assert diagnostic["path"] == ((.4, 1e-8), (.6, 0.))
            assert source.closed and not plugin._world_capture_evidence
            assert not plugin._control_references.positions("run-mission", 1, plugin._session.session_id,
                                                            target.entity_id)

    asyncio.run(run())


@pytest.mark.parametrize("policy", ["target", "free", "all_free", "held"])
def test_in_range_authored_targets_and_free_axes_keep_exact_values(monkeypatch, policy):
    async def run():
        raw = (.4, -.25)
        source = _bounded_source("ordinary", raw)
        goals, options = {"joint1": .6}, {}
        if policy == "target":
            goals["joint2"] = -.125
        elif policy == "free":
            options["free_joints"] = ("joint2",)
        elif policy == "all_free":
            options["unspecified_joints"] = "free"
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, events):
            motion = JointMotion("move", MotionKind.JOINTS, "arm", goals, **options)
            await plugin._submit_captured_motion_bounded(client, target=target, motion=motion, ordinal=1)
            assert client.paths == [(raw, (.6, -.125 if policy == "target" else -.25))]
            diagnostic = next(value["direct_joint_command"] for topic, value in events.events
                              if topic == "mission.motion.time_parameterized")
            assert diagnostic["corrections"] == ()
            assert diagnostic["held_joints"] == (("joint2",) if policy == "held" else ())
            assert diagnostic["free_joints"] == (("joint2",) if "free" in policy else ())

    asyncio.run(run())


def test_direct_session_action_uses_the_same_endpoint_and_records_actual_chunk(monkeypatch):
    async def run():
        source = _bounded_source("unused-capture", (.4, 1e-8))
        async with _prepared(monkeypatch, [source]) as (plugin, target, client, events):
            plugin._client = None
            plugin._blueprint = None
            target.positions = (.4, 1e-8)
            plugin._blueprint_scene_query.static = source.view.planning.scene_catalog
            motion = JointMotion("prepare", MotionKind.JOINTS, "arm", {"joint1": .6})
            action = ActionConfig("prepare", ActionType.CUSTOM, "arm", (motion,), None)
            await plugin._execute_action(None, action, 1)
            assert not client.paths
            frames = plugin._session.chunks[0].tracks[0].frames
            assert tuple(frame.values for frame in frames) == ((.4, 1e-8), (.6, 0.))
            diagnostic = next(value["direct_joint_command"] for topic, value in events.events
                              if topic == "mission.motion.time_parameterized")
            assert diagnostic["capture_id"] is None
            assert diagnostic["generation"] == 1
            assert diagnostic["sim_tick"] == plugin._session.chunks[0].observation.sim_tick
            assert diagnostic["path"] == tuple(frame.values for frame in frames)
            assert diagnostic["corrections"][0]["original_position"] == 1e-8

    asyncio.run(run())
