"""Opt-in installed CUDA planner -> Mission coordinates -> timed playback check."""

from __future__ import annotations

import math
import os
from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.navigation_world import WorldSE2
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationBackend,
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.core import FrameId, Ok
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationPlanRequest,
    NavigationPose2D,
)
from fastsim_plugin_mission.trajectory import JointLimits, SE2TrajectoryRequest, parameterize_se2

pytestmark = pytest.mark.skipif(
    os.environ.get("FASTSIM_NAVIGATION_REAL_CURVES") != "1",
    reason="set FASTSIM_NAVIGATION_REAL_CURVES=1 for CUDA integration",
)


@pytest.mark.parametrize(
    "start,goal,reverse",
    [
        ((1.0, 1.0, 0.0), (3.0, 3.0, 1.0), False),
        ((3.0, 1.0, 0.0), (1.0, 1.0, 0.0), True),
        ((2.0, 2.0, 3.12), (2.0, 2.0, -3.12), False),
    ],
)
def test_real_native_primitives_survive_mission_transform_and_collision_envelope(start, goal, reverse):
    import fastsim_navigation as native

    frame = FrameId.world()
    cells = tuple(tuple(0 for _ in range(100)) for _ in range(100))
    backend = FastSimNavigationBackend(FastSimNavigationConfig(allow_reverse=reverse))
    assert backend.build() == Ok(None)
    try:
        assert backend.update_costmap(NavigationCostmap(frame, cells, 0.05, revision=1)) == Ok(None)
        result = backend.plan_path(
            NavigationPlanRequest(
                NavigationPose2D(frame, *start),
                NavigationPose2D(frame, *goal),
                CircleFootprint(0.15),
            )
        )
        assert isinstance(result, Ok), result
        path = result.value
        assert path.segments
        joint_ids = ("base_x", "base_y", "base_yaw")
        target = SimpleNamespace(
            joint_ids=joint_ids,
            spawn_xyz_m=(0.3, -0.2, 0.0),
            spawn_yaw=0.4,
            descriptor=SimpleNamespace(embedded_base_joints=SimpleNamespace(physical_joint_names=joint_ids)),
        )
        initial = MissionPlugin._navigation_joint_positions_for_pose(target, *start)
        initial = (*initial[:2], initial[2] + 4 * math.pi)
        _, points = MissionPlugin._navigation_submission_paths(target, path, initial, WorldSE2(*start))
        request = SE2TrajectoryRequest(
            points,
            tuple(
                JointLimits(joint, unit, 1.0, 2.0, 8.0)
                for joint, unit in zip(joint_ids, ("m", "m", "rad"), strict=True)
            ),
            0.01,
            40.0,
            max_samples=4096,
            segments=MissionPlugin._navigation_trajectory_segments(target, path, initial),
        )
        trajectory = parameterize_se2(request)
        if start == (1.0, 1.0, 0.0):
            assert path.diagnostics["continuity_blends"] > 0
            assert path.diagnostics["continuity_stops"] == 0
            assert len(trajectory.stop_indices) == 2
            assert all(math.hypot(*v[:2]) > 0 for v in trajectory.velocities[1:-1])
        assert len(trajectory.stop_indices) <= len(path.segments) + 1
        assert len(trajectory.stop_indices) <= len(path.poses)
        world = tuple(MissionPlugin._world_navigation_pose(target, point) for point in trajectory.positions)
        assert world[0] == pytest.approx(start)
        assert world[-1] == pytest.approx(goal)
        checker = native.CollisionChecker(native.Costmap(np.asarray(cells, dtype=np.uint8), 0.05, 0.0, 0.0))
        assert not checker.validate_path(
            [native.Pose2D(*point) for point in world], native.CircleFootprint(0.15), 0.002
        ).collision
    finally:
        backend.close()
