"""Exercise the installed Mission C0/C1 callers for natural held payloads."""

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError, PluginRuntimeContext
from fastsim.plugins.easy import PluginControlStatus
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as module
from fastsim_plugin_mission.navigation_world import (
    NavigationWorldRevalidation,
    NavigationWorldRevalidationCode,
    NavigationWorldRevalidationDisposition,
)
from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboAttachmentSelection,
    RobotAlignmentSource,
)
from tests.plugin.test_fastsim_contract import _binding, _Events, _Lifecycle
from tests.plugin.test_navigation_runtime import (
    _PLAN_DIGEST,
    _ROBOT_ENTITY_ID,
    _RUN_ID,
    _Capture,
    _config,
    _install_runtime,
    _NavigationClient,
    _NavigationScenario,
    _path,
    _planning,
    _pose,
    _PublicRevalidationLease,
    _services,
    _SolverSession,
    _WorldBuilder,
)


@pytest.mark.parametrize("change", (None, "detach", "reattach", "during_geometry", "geometry_rejected",
                                  "scope", "slip", "admission_retry", "angular_policy"))
def test_actual_navigation_freezes_c0_and_revalidates_c1_before_control(monkeypatch, tmp_path, change):
    async def scenario():
        def capture(name, tick):
            planning = _planning(name, (0., 0., 0.), collision_aware=True, sim_tick=tick)
            if change == "angular_policy":
                planning.object_angular_tolerances = (("objects.cup", math.radians(.5)),)
            planning.scene_catalog.links = (SimpleNamespace(
                entity_id=_ROBOT_ENTITY_ID, link_id="robot/tool", authored_name="tool",
            ),)
            planning.scene_state.link_states = (SimpleNamespace(link_id="robot/tool", pose=_pose(.3)),)
            planning.scene_state.entity_states += (SimpleNamespace(entity_id="objects.cup", pose=_pose(.4)),)
            planning.frame_catalog = SimpleNamespace(frames=())
            return _Capture(planning, (0., 0., 0.))

        attempts = module._CAPTURE_STALE_RETRY_LIMIT + 1 if change == "slip" else 1
        originals = [capture(f"c0-{index}", 10 + index * 3) for index in range(attempts)]
        strict = [capture(f"c1-{index}", 11 + index * 3) for index in range(attempts)]
        if change == "admission_retry":
            strict.append(capture("c1-retry", 12))
        all_captures = (*originals, *strict)
        statuses = ([PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED]
                    if change == "admission_retry" else [PluginControlStatus.SUCCEEDED])
        client = _NavigationClient(originals, statuses, strict_revalidation_captures=strict)
        solver = _SolverSession(_path)
        source = RobotAlignmentSource("b" * 64, "c" * 64, "tool", ("joint",), (), attachment_link="tool")
        solver.arm_alignment_source = lambda _profile: Ok(source)
        plugin = None

        class Builder(_WorldBuilder):
            async def build(self, observed, planning, **kwargs):
                logical = kwargs["logical_payloads"]
                assert len(logical) == 1 and logical[0].selection_token is selection
                result = await super().build(observed, planning, **kwargs)
                return replace(result, logical_payloads=logical)

            async def revalidate(self, world, planned, fresh, **kwargs):
                logical = kwargs.pop("logical_payloads")
                assert logical == world.logical_payloads
                result = await super().revalidate(world, planned, fresh, **kwargs)
                if change == "during_geometry":
                    plugin._curobo_attachment_selections["arm"] = CuroboAttachmentSelection("objects.cup")
                elif change == "geometry_rejected":
                    return NavigationWorldRevalidation(
                        NavigationWorldRevalidationDisposition.REJECTED,
                        NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED, "held collider moved",
                    )
                return result

        builder = Builder()
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(module.tempfile, "gettempdir", lambda: str(tmp_path))
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        events = _Events()
        context = PluginRuntimeContext(
            _RUN_ID, _PLAN_DIGEST, binding,
            _services(_NavigationScenario(), events, _Lifecycle()),
        )
        await plugin.prepare(context)
        motion = module._program_units(plugin._task)[0].motion_list[0]
        target = plugin._target_for_motion(motion)
        selection = CuroboAttachmentSelection("objects.cup")
        plugin._curobo_attachment_selections = {"arm": selection}
        plugin._curobo_profile_targets = {("arm", target.actor): target}
        plugin._session = await plugin._control.open_session(30.)

        async def revalidate(lease, *, expected_motion_entities=(), timeout=None):
            assert expected_motion_entities == ("objects.cup", _ROBOT_ENTITY_ID)
            observed = client.strict_revalidation_captures.pop(0)
            client.public_submission_capture = observed
            fresh = _PublicRevalidationLease(observed)
            fresh.result.expected_motion_entities = expected_motion_entities
            if change == "detach":
                plugin._curobo_attachment_selections.clear()
            elif change == "reattach":
                plugin._curobo_attachment_selections["arm"] = CuroboAttachmentSelection("objects.cup")
            elif change == "scope":
                fresh.result.expected_motion_entities = (_ROBOT_ENTITY_ID,)
            elif change == "slip":
                fresh.validated_at.scene_state.entity_states[-1].pose = _pose(.402)
            elif change == "angular_policy":
                state = fresh.validated_at.scene_state.entity_states[-1]
                state.pose = replace(state.pose, quat_xyzw=(0., 0., math.sin(.004), math.cos(.004)))
            return fresh

        monkeypatch.setattr("tests.plugin.test_navigation_runtime._PublicCaptureLease.revalidate", revalidate)
        if change in {None, "admission_retry", "angular_policy"}:
            await plugin._submit_profiled_navigation_bounded(target=target, motion=motion, ordinal=1)
            expected = 2 if change == "admission_retry" else 1
            assert len(builder.calls) == 1
            assert len(builder.revalidation_calls) == expected
            assert len(solver.validation_requests) == expected
            assert len(client.submitted_paths) == 1
            focused = [payload for topic, payload in events.events
                       if topic == "mission.navigation.revalidated" and payload["stage"] == "focused_revalidation"]
            assert focused and all(payload["focused_revalidation_ms"] > 0 for payload in focused)
        else:
            with pytest.raises(PluginContractError):
                await plugin._submit_profiled_navigation_bounded(target=target, motion=motion, ordinal=1)
            assert client.submitted_paths == []
        assert not plugin._logical_payload_fences and not plugin._logical_payload_transitions
        assert all(observed.closed for observed in all_captures)
        await plugin.close()

    asyncio.run(scenario())
