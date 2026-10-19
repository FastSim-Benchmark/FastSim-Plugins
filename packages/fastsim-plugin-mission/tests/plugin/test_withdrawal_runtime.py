"""Withdrawal uses the live collision planner and refuses unplanned control."""
import asyncio
import copy
from dataclasses import replace

import pytest

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.plugin import PluginContractError
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, PoseMotion
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget
from fastsim_plugin_mission.task.unisolver import MotionPlanResult, PlanStatus
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

from .test_curobo_profile_runtime import _configured_plugin


@pytest.mark.parametrize("kind", ["pose", "joints"])
@pytest.mark.parametrize("status", [PlanStatus.SUCCESS, PlanStatus.INFEASIBLE, PlanStatus.TIMEOUT,
                                   PlanStatus.ERROR, PlanStatus.CANCELLED])
def test_withdrawal_requires_complete_collision_plan_before_any_control(monkeypatch, tmp_path, kind, status):
    async def scenario():
        plugin, target, lease, _, solver = await _configured_plugin(monkeypatch, tmp_path)
        candidate = PoseEntry("exit", (1., 2., 3.), (1., 0., 0., 0.))
        if kind == "pose":
            motion = PoseMotion("withdrawal", MotionKind.POSE, "arm", PoseTarget(
                "world_to_exit", PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (candidate,)), ()),
                ee="arm", solver_profile="left_curobo", withdrawal=True)
        else:
            motion = JointMotion("withdrawal", MotionKind.JOINTS, "arm", {"joint1": .6},
                                 solver_profile="left_curobo", withdrawal=True)
        operation = "plan_to_pose" if kind == "pose" else "plan_to_joints"
        original = getattr(solver, operation)
        requests = []

        def solve(profile, request):
            requests.append(request)
            assert plugin._session.submissions == []
            assert request.start_state.position == (.4, .5)
            assert request.allow_boundary_collision == "none"
            assert request.options.check_start_validity
            assert not request.collision_policy.disabled_collision_ids
            assert solver.contexts  # live world applied before planning
            return original(profile, request) if status is PlanStatus.SUCCESS else SolverOk(MotionPlanResult(status))

        monkeypatch.setattr(solver, operation, solve)
        kwargs = {"pose_candidates": (candidate,)} if kind == "pose" else {}
        if status is PlanStatus.SUCCESS:
            result = await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1, **kwargs)
            assert result.positions == (.6, .5)
            assert len(plugin._session.submissions) == 1
            assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        else:
            with pytest.raises((PluginContractError, asyncio.CancelledError)):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1, **kwargs)
            assert not plugin._session.submissions
        assert len(requests) == 1 and lease.closed
        assert not plugin._logical_payload_fences

    asyncio.run(scenario())


def test_changed_actual_start_refuses_withdrawal_after_planning(monkeypatch, tmp_path):
    monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 0)
    async def scenario():
        plugin, target, lease, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        state = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        articulation = state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.joint1")] += .1
        articulation.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = state
        motion = JointMotion("withdrawal", MotionKind.JOINTS, "arm", {"joint1": .6},
                             solver_profile="left_curobo", withdrawal=True)
        with pytest.raises(PluginContractError):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert not plugin._session.submissions
    asyncio.run(scenario())


def test_withdrawal_cannot_route_through_non_collision_backend(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, _, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        original = plugin._motion_solver
        monkeypatch.setattr(plugin, "_motion_solver", lambda m: replace(original(m), backend="lula"))
        motion = JointMotion("withdrawal", MotionKind.JOINTS, "arm", {"joint1": .6},
                             solver_profile="left_curobo", withdrawal=True)
        with pytest.raises(PluginContractError, match="collision-aware curobo"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert not plugin._session.submissions
    asyncio.run(scenario())


@pytest.mark.parametrize("failure", [None, "plan", "measurement", "cancel"])
def test_action_completion_waits_for_withdrawal_and_never_replays_effect(monkeypatch, tmp_path, failure):
    from types import SimpleNamespace

    from fastsim_plugin_mission.task.config import ActionConfig, ActionType

    async def scenario():
        plugin, target, _, _, _ = await _configured_plugin(monkeypatch, tmp_path)
        plugin._client = object()
        plugin._blueprint = None
        first = JointMotion("effect", MotionKind.JOINTS, "arm", {"joint1": .5})
        withdrawal = JointMotion("withdrawal", MotionKind.JOINTS, "arm", {"joint1": .6},
                                 solver_profile="left_curobo", withdrawal=True)
        action = ActionConfig("work", ActionType.CUSTOM, "arm", (first, withdrawal), None)
        calls = []
        monkeypatch.setattr(plugin, "_target_for_motion", lambda motion: target)
        monkeypatch.setattr(plugin, "_commit_target_positions", lambda *args: None)

        async def submit(client, *, motion, **kwargs):
            calls.append(motion.name)
            if motion.withdrawal:
                assert any(topic == "mission.motion.completed" and value["motion"] == "effect"
                           for topic, value in plugin._events.events)
                assert not any(topic == "mission.action.completed" for topic, _ in plugin._events.events)
                if failure == "plan":
                    raise PluginContractError("no collision-free withdrawal")
                if failure == "cancel":
                    raise asyncio.CancelledError
            return SimpleNamespace(positions=(.6, .5), control_observation=object(), postprocess_payload={})

        async def postprocess(client, *, motion_name, **kwargs):
            if motion_name == "withdrawal" and failure == "measurement":
                raise PluginContractError("withdrawal did not reach its measured endpoint")
            return (.6, .5), {"verification_mode": "captured_state"}

        monkeypatch.setattr(plugin, "_submit_captured_motion", submit)
        monkeypatch.setattr(plugin, "_postprocess_captured_motion", postprocess)
        if failure:
            with pytest.raises((PluginContractError, asyncio.CancelledError)):
                await plugin._execute_action(None, action, 1)
        else:
            assert await plugin._execute_action(None, action, 1) == 2
        assert calls == ["effect", "withdrawal"]
        topics = [topic for topic, _ in plugin._events.events]
        assert ("mission.action.completed" in topics) is (failure is None)
        assert ("mission.withdrawal.completed" in topics) is (failure is None)
        if failure is None:
            assert topics.index("mission.withdrawal.completed") < topics.index("mission.action.completed")

    asyncio.run(scenario())
