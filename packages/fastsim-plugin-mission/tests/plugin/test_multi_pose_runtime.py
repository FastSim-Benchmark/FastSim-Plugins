from __future__ import annotations

import asyncio
from dataclasses import replace
from threading import Event
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import MotionKind, MultiPoseMotion
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget
from fastsim_plugin_mission.task.unisolver import (
    EndEffectorGoal,
    FrameId,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    Pose,
)
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from tests.plugin.test_curobo_profile_runtime import _configured_plugin, _pose, _projection


def _motion(*, frame=PoseFrame.WORLD):
    entries = {
        "left_ee": (PoseEntry("left-target", (0.7, 0.2, 1.1), (1.0, 0.0, 0.0, 0.0)),),
        "right_ee": (PoseEntry("right-target", (0.7, -0.2, 1.1), (1.0, 0.0, 0.0, 0.0)),),
    }
    motion = MultiPoseMotion(
        "both-hands", MotionKind.MULTI_POSE, "arm",
        {ee: PoseTarget(f"world_to_{ee}", PoseConfig(PoseSource.INLINE, frame, candidates))
         for ee, candidates in entries.items()},
        "left_curobo",
    )
    return motion, entries


def _frames(planning, poses):
    planning.frame_catalog.frames = tuple(
        SimpleNamespace(owner_entity_id="robots.arm", kind=FrameKind.EE, name=ee, frame_id=f"frames.{ee}")
        for ee in poses
    )
    planning.frame_transforms = tuple(
        SimpleNamespace(target_frame="frame.world", source_frame=f"frames.{ee}", target_T_source=_pose(position))
        for ee, position in poses.items()
    )


def test_multi_pose_uses_one_joint_plan_capture_and_sealed_submission(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion()
        plugin._solver_backends = {"left_curobo": "curobo"}
        outcome = await plugin._submit_captured_motion_bounded(
            plugin._client, target=target, motion=motion, ordinal=1, pose_candidates=candidates,
        )
        assert len(solver.requests) == 1
        assert solver.calls.count("plan_to_pose") == 1
        request = solver.requests[0][1]
        assert len(request.goals) == 1
        assert request.goals[0].poses == {
            ee: Pose(FrameId("frame.world"), entries[0].position, entries[0].quaternion)
            for ee, entries in candidates.items()
        }
        assert request.allow_boundary_collision == "none" and request.hold_axis is None
        assert len(plugin._session.submissions) == 1
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        assert lease.closed and lease.revalidation.closed
        assert outcome.ee_goals == request.goals[0]
        assert set(outcome.postprocess_payload["simultaneous_ee_targets"]) == set(candidates)
        assert outcome.postprocess_payload["selected_pose_candidates"] == {
            ee: entries[0].name for ee, entries in candidates.items()
        }

    asyncio.run(scenario())


def test_multi_pose_resolves_each_ee_in_its_own_captured_frame(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion(frame=PoseFrame.EE)
        _frames(lease.view, {"left_ee": (1.0, 2.0, 3.0), "right_ee": (-1.0, -2.0, -3.0)})
        goal = plugin._captured_multi_pose_goal(lease.view, _projection(solver.source), target, motion, candidates)
        assert goal.poses["left_ee"].position == pytest.approx((1.7, 2.2, 4.1))
        assert goal.poses["right_ee"].position == pytest.approx((-0.3, -2.2, -1.9))

    asyncio.run(scenario())


@pytest.mark.parametrize("invalid", ["missing", "extra", "multiple", "empty"])
def test_incomplete_multi_pose_never_plans_or_submits(monkeypatch, tmp_path, invalid):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion()
        if invalid == "missing":
            candidates.pop("right_ee")
        elif invalid == "extra":
            candidates["unknown"] = candidates["left_ee"]
        elif invalid == "multiple":
            candidates["right_ee"] *= 2
        else:
            candidates["right_ee"] = ()
        with pytest.raises(PluginContractError, match=r"exactly|exact"):
            await plugin._submit_profiled_arm_bounded(
                target=target, motion=motion, ordinal=1, pose_candidates=candidates,
            )
        assert not solver.requests and not plugin._session.submissions
        assert lease.closed and not lease.revalidation_calls

    asyncio.run(scenario())


def test_failed_multi_pose_never_submits_partial_motion(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path, failure=True)
        motion, candidates = _motion()
        with pytest.raises(PluginContractError, match="failed"):
            await plugin._submit_profiled_arm_bounded(
                target=target, motion=motion, ordinal=1, pose_candidates=candidates,
            )
        assert len(solver.requests) == 1
        assert not plugin._session.submissions and not lease.revalidation_calls
        assert lease.closed

    asyncio.run(scenario())


def test_multi_pose_capture_aliases_include_every_target_and_transform():
    motion, _ = _motion()
    targets = {
        ee: replace(value, pose=replace(value.pose, frame=PoseFrame.OBJECT, object=f"object_{ee}"))
        for ee, value in motion.targets.items()
    }
    motion = replace(motion, targets=targets)
    task = SimpleNamespace(units=(SimpleNamespace(motion_list=(motion,)),))
    assert MissionPlugin._task_pose_aliases(task) == ("object_left_ee", "object_right_ee")


@pytest.mark.parametrize("missing", [False, True])
def test_multi_pose_completion_requires_both_tools_in_same_capture(monkeypatch, tmp_path, missing):
    async def scenario():
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion()
        goals = EndEffectorGoal({
            ee: Pose(FrameId("frame.world"), entries[0].position, entries[0].quaternion)
            for ee, entries in candidates.items()
        })
        positions = {ee: goal.position for ee, goal in goals.poses.items()}
        _frames(lease.view, positions)
        evidence = plugin._verify_captured_ee_goals(lease.view, target, goals)
        assert set(evidence["targets"]) == set(motion.targets)
        assert evidence["capture_id"] == lease.view.capture_id
        if missing:
            positions.pop("right_ee")
        else:
            positions["right_ee"] = (0.7, -0.2, 1.2)
        _frames(lease.view, positions)
        with pytest.raises(PluginContractError, match="right_ee"):
            plugin._verify_captured_ee_goals(lease.view, target, goals)

    asyncio.run(scenario())


@pytest.mark.parametrize("reached", [False, True])
def test_multi_pose_same_state_checks_every_captured_tool(monkeypatch, tmp_path, reached):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion()
        positions = {ee: entries[0].position for ee, entries in candidates.items()}
        if not reached:
            positions["right_ee"] = (0.0, 0.0, 0.0)
        _frames(lease.view, positions)

        def same_state(_profile, request):
            trajectory = JointTrajectory(request.start_state.frame_id, request.start_state.joint_names,
                                         (request.start_state.position, request.start_state.position), dt=0.1)
            return SolverOk(MotionPlanResult(PlanStatus.SUCCESS, trajectory))

        monkeypatch.setattr(solver, "plan_to_pose", same_state)
        if reached:
            outcome = await plugin._submit_profiled_arm_bounded(
                target=target, motion=motion, ordinal=1, pose_candidates=candidates,
            )
            assert outcome.control_observation is lease.view.observation_ref
            assert set(outcome.postprocess_payload["ee_pose_verification"]["targets"]) == set(candidates)
        else:
            with pytest.raises(PluginContractError, match="right_ee"):
                await plugin._submit_profiled_arm_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=candidates,
                )
        assert not plugin._session.submissions and not lease.revalidation_calls
        assert lease.closed

    asyncio.run(scenario())


def test_cancelled_multi_pose_closes_capture_without_submitting(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion, candidates = _motion()
        loop = asyncio.get_running_loop()
        entered, cancelled = asyncio.Event(), asyncio.Event()
        release = Event()
        original = solver.plan_to_pose

        def blocking(profile, request):
            loop.call_soon_threadsafe(entered.set)
            assert release.wait(5.0)
            return original(profile, request)

        def cancel_active(*, profile):
            assert profile == "left_curobo"
            cancelled.set()
            release.set()
            return SolverOk(None)

        monkeypatch.setattr(solver, "plan_to_pose", blocking)
        monkeypatch.setattr(solver, "cancel_active", cancel_active, raising=False)
        pending = asyncio.create_task(plugin._submit_profiled_arm_bounded(
            target=target, motion=motion, ordinal=1, pose_candidates=candidates,
        ))
        try:
            await asyncio.wait_for(entered.wait(), timeout=2.0)
            pending.cancel()
            await asyncio.wait_for(cancelled.wait(), timeout=2.0)
            with pytest.raises(asyncio.CancelledError):
                await asyncio.wait_for(pending, timeout=2.0)
        finally:
            release.set()
            if not pending.done():
                pending.cancel()
                await asyncio.gather(pending, return_exceptions=True)
        assert not plugin._session.submissions and not lease.revalidation_calls
        assert lease.closed

    asyncio.run(scenario())
