"""Authored joint alternatives use one fresh capture and one native request."""

import asyncio
from dataclasses import replace

import pytest

from fastsim_plugin_mission.plugin import PluginContractError
from fastsim_plugin_mission.task.goals import JointGoalSet, JointSample
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind
from fastsim_plugin_mission.task.unisolver import JointTrajectory, MotionPlanResult, Ok, PlanStatus
from tests.plugin.test_curobo_profile_runtime import _configured_plugin


def test_live_goalset_uses_capture_not_cached_targets_and_does_not_retry_goals(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, arm_positions=(0.4, 0.5), failure=True,
        )
        target = replace(target, positions=(9.0, 9.0))
        motion = JointMotion("stow", MotionKind.JOINTS, "robot", {}, solver_profile="left_curobo",
                             goalset=JointGoalSet(samples={"joint1": JointSample(-0.2, 0.2, 9)}))
        with pytest.raises(PluginContractError, match="cspace failed"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert len(service.calls) == 1 and len(solver.requests) == 1
        request = solver.requests[0][1]
        assert request.start_state.position == (0.4, 0.5)
        assert len(request.posture.goals) == 9
        assert request.posture.goals[0].position == pytest.approx((0.2, 0.5))
        assert request.posture.goals[-1].position == pytest.approx((0.6, 0.5))
        assert request.posture.held_joints == ("joint2",)
        assert plugin._session.submissions == [] and lease.closed

    asyncio.run(scenario())


@pytest.mark.parametrize("drift,accepted", [(0.004999, True), (0.005001, False)])
def test_physical_hold_check_uses_the_same_tolerance_as_native_goalset(monkeypatch, tmp_path, drift, accepted):
    async def scenario():
        plugin, target, _lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion = JointMotion("stow", MotionKind.JOINTS, "robot", {}, solver_profile="left_curobo",
                             tolerance=0.005, goalset=JointGoalSet(candidates=({"joint1": 0.6},)))

        def plan(_profile, request):
            assert request.posture.tolerance == 0.005
            trajectory = JointTrajectory(request.start_state.frame_id, request.start_state.joint_names,
                                         (request.start_state.position, (0.6, 0.5 + drift)), dt=0.1)
            return Ok(MotionPlanResult(PlanStatus.SUCCESS, trajectory))

        monkeypatch.setattr(solver, "plan_to_joints", plan)
        if accepted:
            outcome = await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert outcome.positions == pytest.approx((0.6, 0.5 + drift))
        else:
            with pytest.raises(PluginContractError, match="hold_current"):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert plugin._session.submissions == []

    asyncio.run(scenario())
