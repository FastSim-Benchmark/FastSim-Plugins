"""A release pause replaces old jaw drive references at its own fresh capture."""

import asyncio
import threading
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError, PluginRuntimeContext
from fastsim.plugins.easy import PluginControlStatus

from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from tests.plugin.test_public_world_capture import (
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


@pytest.mark.parametrize("holds", [("joint1",), ("joint1", "joint2")])
@pytest.mark.parametrize("stale_first", [False, True])
def test_physical_release_hold_uses_own_capture_and_rebinds_on_stale_retry(monkeypatch, holds, stale_first):
    async def run():
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario("run-mission", "a" * 64)
        captures = [_Capture(_planning("release-1", (.8, .9), geometry=False), (.8, .9))]
        statuses = [PluginControlStatus.SUCCEEDED]
        if stale_first:
            captures.append(_Capture(_planning("release-2", (.82, .93), geometry=False,
                                              world_revision=2), (.82, .93)))
            statuses.insert(0, PluginControlStatus.CAPTURE_STALE)
        retained_captures = tuple(captures)
        client = _Client(captures, statuses=statuses)
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        plugin = plugin_factory().create(binding)
        context = PluginRuntimeContext("run-mission", "a" * 64, binding,
                                       _services(locked, "run-mission", "a" * 64, events=_Events()))
        motion = JointMotion("release-pause", MotionKind.JOINTS, "arm", {"joint1": .1, "joint2": .2})
        try:
            await plugin.prepare(context)
            plugin._session = _ExecutionSession()
            target = next(iter(plugin._targets.values()))
            outcome = await plugin._submit_captured_motion_bounded(
                client, target=target, motion=motion, ordinal=1, physical_duration_s=.1,
                physical_hold_joint_ids=holds,
            )
            expected = (.82, .93) if stale_first else (.8, .9)
            endpoint = (expected[0], expected[1] if "joint2" in holds else .2)
            assert client.paths[-1] == (expected, endpoint)
            assert outcome.positions == endpoint
            if stale_first:
                assert client.paths[0] == ((.8, .9), (.8, .9 if "joint2" in holds else .2))
            assert all(source.closed for source in retained_captures)
            assert motion.joints == {"joint1": .1, "joint2": .2}
            refs = plugin._control_references.positions(
                outcome.control_observation.run_id, outcome.control_observation.generation,
                plugin._session.session_id, target.entity_id,
            )
            assert refs == dict(zip(target.joint_ids, endpoint, strict=True))
        finally:
            await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("failure", ["cancel", "reject"])
def test_failed_release_hold_closes_capture_without_publishing_new_reference(monkeypatch, failure):
    async def run():
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario("run-mission", "a" * 64)
        source = _Capture(_planning("release", (.8, .9), geometry=False), (.8, .9))
        client = _Client([source], statuses=[PluginControlStatus.CONTROL_FAILED])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        plugin = plugin_factory().create(binding)
        context = PluginRuntimeContext("run-mission", "a" * 64, binding,
                                       _services(locked, "run-mission", "a" * 64, events=_Events()))
        if failure == "cancel":
            async def cancel(*_args, **_kwargs):
                raise asyncio.CancelledError

            client.control.joints = cancel
        try:
            await plugin.prepare(context)
            plugin._session = _ExecutionSession()
            target = next(iter(plugin._targets.values()))
            motion = JointMotion("release-pause", MotionKind.JOINTS, "arm", {"joint1": .1})
            with pytest.raises(asyncio.CancelledError if failure == "cancel" else PluginContractError):
                await plugin._submit_captured_motion_bounded(
                    client, target=target, motion=motion, ordinal=1, physical_duration_s=.1,
                    physical_hold_joint_ids=("joint1",),
                )
            assert source.closed
            assert not plugin._control_references.positions("run-mission", 1,
                                                             plugin._session.session_id, target.entity_id)
        finally:
            await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("holds", [("joint1", "joint1"), ("joint2",)])
def test_physical_hold_rejects_duplicate_or_undeclared_axes_before_capture(holds):
    async def run():
        plugin = object.__new__(mission_module.MissionPlugin)
        motion = JointMotion("release-pause", MotionKind.JOINTS, "arm", {"joint1": .1})
        with pytest.raises(PluginContractError, match="unique explicit"):
            await plugin._submit_captured_motion_bounded(
                None, target=None, motion=motion, ordinal=1, physical_hold_joint_ids=holds,
            )

    asyncio.run(run())


@pytest.mark.parametrize("decision", ["requested", "reduce", "hold"])
@pytest.mark.parametrize("stale_first", [False, True])
def test_admission_uses_fresh_geometry_state_actual_timing_and_rechecks_each_capture(
    monkeypatch, decision, stale_first,
):
    async def run():
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario("run-mission", "a" * 64)
        captures = [_Capture(_planning("release-1", (.8, .9), geometry=True), (.8, .9))]
        statuses = [PluginControlStatus.SUCCEEDED]
        if stale_first:
            captures.append(_Capture(_planning("release-2", (.82, .93), geometry=True,
                                              world_revision=2), (.82, .93)))
            statuses.insert(0, PluginControlStatus.CAPTURE_STALE)
        own_views = tuple(source.view.planning for source in captures)
        for view in own_views:
            view.observation_ref = SimpleNamespace(sim_time_s=view.publication.sim_tick * .01)
        client = _Client(captures, statuses=statuses)
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        events = _Events()
        plugin = plugin_factory().create(binding)
        context = PluginRuntimeContext("run-mission", "a" * 64, binding,
                                       _services(locked, "run-mission", "a" * 64, events=events))
        main_thread = threading.get_ident()
        requests = []

        def admission(view, joints, duration_s):
            assert threading.get_ident() != main_thread
            assert view is own_views[len(requests)]
            assert view.profile == "collision-aware" and view.geometry_transforms is not None
            actual = dict(zip(("joint1", "joint2"), view.scene_state.articulation_states[0].positions, strict=True))
            # Explicit captured holds are bound before the candidate is admitted.
            assert joints == {"joint1": actual["joint1"], "joint2": .94}
            # Physical ticks/rates can stretch the authored interval. The
            # callback receives this mapped duration, never the requested dt.
            assert duration_s > .015
            requests.append((view.capture_id, duration_s))
            if decision == "hold":
                return actual
            if decision == "reduce":
                return {**joints, "joint2": (joints["joint2"] + actual["joint2"]) / 2}
            return joints

        motion = JointMotion("release", MotionKind.JOINTS, "arm", {"joint1": .1, "joint2": .94})
        try:
            await plugin.prepare(context)
            plugin._session = _ExecutionSession()
            target = next(iter(plugin._targets.values()))
            outcome = await plugin._submit_captured_motion_bounded(
                client, target=target, motion=motion, ordinal=1, physical_duration_s=.015,
                physical_hold_joint_ids=("joint1",), physical_admission=admission,
                physical_expected_motion_entities=(target.entity_id, "doors.door"),
            )
            current = (.82, .93) if stale_first else (.8, .9)
            final = (current if decision == "hold" else
                     (current[0], (current[1] + .94) / 2 if decision == "reduce" else .94))
            assert outcome.positions == final
            assert client.paths[-1] == (current, final)
            assert len(requests) == (2 if stale_first else 1)
            assert all(row[2] is True for row in client.capture_arguments)
            assert all(row[1] == (target.entity_id, "doors.door") for row in client.control_arguments)
            admitted_events = [payload for topic, payload in events.events
                               if topic == "mission.revolute_door.release.admitted"]
            assert len(admitted_events) == len(requests)
            final_event = admitted_events[-1]
            assert final_event["capture_id"] == requests[-1][0]
            assert final_event["joints"] == dict(zip(target.joint_ids, final, strict=True))
            assert final_event["scheduled_duration_s"] <= final_event["admission_duration_s"]
            assert final_event["sim_time_s"] == own_views[-1].observation_ref.sim_time_s
        finally:
            await plugin.close()

    asyncio.run(run())


@pytest.mark.parametrize("result", [None, {"joint1": .8}, {"joint1": .8, "joint2": float("nan")},
                                     {"joint1": .8, "joint2": .96}, {"joint1": .8, "joint2": .89},
                                     {"joint1": .8, "joint2": .94}])
def test_invalid_admission_never_submits_or_records_reference(monkeypatch, result):
    async def run():
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario("run-mission", "a" * 64)
        source = _Capture(_planning("release", (.8, .9), geometry=True), (.8, .9))
        client = _Client([source])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _: client)
        plugin = plugin_factory().create(binding)
        context = PluginRuntimeContext("run-mission", "a" * 64, binding,
                                       _services(locked, "run-mission", "a" * 64, events=_Events()))
        if result == {"joint1": .8, "joint2": .94}:
            # A future timing policy may stretch an otherwise valid reduced
            # path. Its longer horizon cannot reuse the previous certificate.
            original_timing = mission_module.physical_joint_path_timing
            timing_calls = []

            def expanded_timing(*args, **kwargs):
                timing = original_timing(*args, **kwargs)
                timing_calls.append(timing)
                return replace(timing, scheduled_duration_s=timing.scheduled_duration_s + 1.) if (
                    len(timing_calls) == 2
                ) else timing

            monkeypatch.setattr(mission_module, "physical_joint_path_timing", expanded_timing)
        try:
            await plugin.prepare(context)
            plugin._session = _ExecutionSession()
            target = next(iter(plugin._targets.values()))
            motion = JointMotion("release", MotionKind.JOINTS, "arm", {"joint1": .8, "joint2": .94})
            with pytest.raises(PluginContractError, match="physical admission"):
                await plugin._submit_captured_motion_bounded(
                    client, target=target, motion=motion, ordinal=1,
                    physical_admission=lambda *_args: result,
                )
            assert not client.paths and source.closed
            assert not plugin._control_references.positions("run-mission", 1,
                                                             plugin._session.session_id, target.entity_id)
        finally:
            await plugin.close()

    asyncio.run(run())
