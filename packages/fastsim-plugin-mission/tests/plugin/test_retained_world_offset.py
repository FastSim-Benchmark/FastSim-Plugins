from __future__ import annotations

import asyncio
from types import SimpleNamespace

import pytest
from fastsim_plugin_mission.runtime.async_runtime import AsyncTaskRuntime
from fastsim_plugin_mission.task.config.models import ActionConfig, ActionType, TaskConfig
from fastsim_plugin_mission.task.motions.models import MotionKind, MultiPoseMotion, PoseMotion
from fastsim_plugin_mission.task.pose.models import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget
from fastsim_plugin_mission.task.runtime.engine import TaskExecutionEngine
from fastsim_plugin_mission.task.solver.planner import OwnedUniSolverPlanner


def target(offset=(0.0, 0.0, 0.02)):
    return PoseTarget(
        "world_to_ee",
        PoseConfig(PoseSource.INLINE, PoseFrame.WORLD,
                   (PoseEntry("goal", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),)),
        world_offset_m=offset,
    )


def motion(offset=(0.0, 0.0, 0.02)):
    return PoseMotion("move", MotionKind.POSE, "robot", target(offset), ee="arm")


def test_async_retained_runtime_rejects_world_offset_before_resolving_or_solving():
    runtime = object.__new__(AsyncTaskRuntime)
    capture = SimpleNamespace(observation=SimpleNamespace(basis=SimpleNamespace(world_revision=1)))
    result = asyncio.run(runtime._plan_motion(None, motion(), capture, None, 1, {}))
    assert result.error_code == "POSE_TARGET_WORLD_OFFSET_UNSUPPORTED"


def test_sync_retained_runtime_rejects_world_offset_before_resolving_or_solving():
    runtime = object.__new__(TaskExecutionEngine)
    result = runtime._plan_motion(None, motion(), SimpleNamespace(revision=1), None, 1, {})
    assert result.error_code == "POSE_TARGET_WORLD_OFFSET_UNSUPPORTED"


def test_owned_single_solver_rejects_world_offset_before_accessing_session():
    planner = object.__new__(OwnedUniSolverPlanner)
    result = planner.solve_ee_pose(SimpleNamespace(motion=motion()))
    assert result.error_code == "POSE_TARGET_WORLD_OFFSET_UNSUPPORTED"


@pytest.mark.parametrize("boundary", ["sync", "owned"])
def test_retained_multi_pose_boundaries_reject_world_offset(boundary):
    multi = MultiPoseMotion("dual", MotionKind.MULTI_POSE, "robot",
                            {"left": target(), "right": target((0.0, 0.0, 0.0))}, "default")
    if boundary == "sync":
        result = object.__new__(TaskExecutionEngine)._plan_multi_pose(
            None, multi, SimpleNamespace(revision=1), None,
        )
    else:
        result = object.__new__(OwnedUniSolverPlanner).solve_multi_ee_pose(SimpleNamespace(motion=multi))
    assert result.error_code == "MULTI_EE_CAPTURE_REQUIRED"


def test_materialized_task_preserves_nonzero_world_offset():
    from fastsim_plugin_mission.runtime.plan_codec import _materialized_task

    move = motion()
    task = TaskConfig(1, "offset", (ActionConfig("move", ActionType.CUSTOM, "robot", (move,)),))
    pose_sets = {("move", "move", None): SimpleNamespace(entries=move.target.pose.data)}
    restored = _materialized_task(task, pose_sets)
    assert restored.actions[0].motion_list[0].target.world_offset_m == (0.0, 0.0, 0.02)
    assert restored.actions[0].motion_list[0].target.pose.source is PoseSource.INLINE
