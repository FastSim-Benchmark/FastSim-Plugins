from __future__ import annotations

import math
from pathlib import Path

import pytest

from fastsim_plugin_mission.task.actions import DefinitionValidationContext, validate_action
from fastsim_plugin_mission.task.compat import (
    CompatibilityImportError,
    materialize_approach_pose,
    materialize_click_action,
    materialize_joint_action,
    materialize_pull_revolute_action,
    materialize_twist_action,
)
from fastsim_plugin_mission.task.config import ActionType
from fastsim_plugin_mission.task.motions import PoseMotion
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource


def pose() -> PoseConfig:
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=PoseFrame.OBJECT,
        object="handle",
        data=(
            PoseEntry(
                name="candidate_a",
                position=(1.0, 0.0, 0.0),
                quaternion=(1.0, 0.0, 0.0, 0.0),
            ),
            PoseEntry(
                name="candidate_b",
                position=(0.0, 1.0, 0.0),
                quaternion=(1.0, 0.0, 0.0, 0.0),
            ),
        ),
    )


def test_relative_joint_compact_input_becomes_absolute_complete_map() -> None:
    action = materialize_joint_action(
        name="move_joints",
        type=ActionType.MOVE_TO_JOINT_STATE,
        robot="robot",
        arm="arm",
        targets={"j1": 0.25},
        relative=True,
        baseline={"j1": 1.0, "j2": -0.5},
    )
    assert dict(action.motion_list[0].joints) == {"j1": 1.25, "j2": -0.5}
    validate_action(
        action,
        context=DefinitionValidationContext(
            arm_joint_names={("robot", "arm"): frozenset({"j1", "j2"})}
        ),
    )

    with pytest.raises(CompatibilityImportError, match="requires an explicit baseline"):
        materialize_joint_action(
            name="invalid",
            type=ActionType.RESTORE_JOINT_STATE,
            robot="robot",
            arm="arm",
            targets={"j1": 0.1},
            relative=True,
        )


def test_approach_distance_is_materialized_into_pose_positions() -> None:
    expanded = materialize_approach_pose(pose(), 0.2)
    assert expanded.data[0].position == pytest.approx((1.0, 0.0, -0.2))
    assert expanded.data[1].position == pytest.approx((0.0, 1.0, -0.2))


def test_click_vector_expands_to_explicit_recipe() -> None:
    action = materialize_click_action(
        name="click_button",
        robot="robot",
        arm="arm",
        object_name="panel",
        link="button",
        contact_position=(1.0, 0.0, 0.0),
        direction=(1.0, 0.0, 0.0),
        orientation_wxyz=(1.0, 0.0, 0.0, 0.0),
        approach_distance=0.1,
        overtravel_distance=0.02,
        retreat_extra_distance=0.05,
        prepare_joints={"finger": 0.0},
        open_joints={"finger": 0.04},
    )
    validate_action(action)
    assert [motion.name for motion in action.motion_list] == [
        "prepare",
        "approach",
        "press",
        "retreat",
        "open",
    ]
    pose_motions = [
        motion for motion in action.motion_list if isinstance(motion, PoseMotion)
    ]
    assert [
        motion.pose.data[0].position[0] for motion in pose_motions
    ] == pytest.approx(
        [0.9, 1.02, 0.85]
    )


def test_twist_geometry_expands_to_contiguous_bound_waypoints() -> None:
    action = materialize_twist_action(
        name="twist_handle",
        robot="robot",
        arm="arm",
        grasp_pose=pose(),
        attachment_object="handle",
        attachment_link=None,
        close_joints={"finger": 0.0},
        open_joints={"finger": 0.04},
        pivot=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        angle=math.pi / 2.0,
        waypoint_count=2,
        pre_grasp_distance=0.1,
    )
    validate_action(action)
    assert [motion.name for motion in action.motion_list] == [
        "pre_grasp",
        "grasp",
        "close",
        "twist_001",
        "twist_002",
        "open",
    ]
    final = action.motion_list[4]
    assert final.pose.data[0].position == pytest.approx((0.0, 1.0, 0.0), abs=1e-7)
    assert action.special.pose_bindings[0].motions == (
        "pre_grasp",
        "grasp",
        "twist_001",
        "twist_002",
    )


def test_revolute_geometry_expands_without_runtime_action_calls() -> None:
    action = materialize_pull_revolute_action(
        name="pull_door",
        robot="robot",
        arm="arm",
        grasp_pose=pose(),
        retreat_pose=pose(),
        attachment_object="door",
        attachment_link="handle",
        close_joints={"finger": 0.0},
        partial_open_joints={"finger": 0.02},
        open_joints={"finger": 0.04},
        pivot=(0.0, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        angle=math.pi / 4.0,
        waypoint_count=3,
    )
    validate_action(action)
    assert [motion.name for motion in action.motion_list] == [
        "grasp",
        "close",
        "pull_arc_001",
        "pull_arc_002",
        "pull_arc_003",
        "partial_open",
        "retreat",
        "open",
    ]
    engine_source = (
        Path(__file__).resolve().parents[2]
        / "src"
        / "fastsim_plugin_mission"
        / "task"
        / "runtime"
        / "engine.py"
    ).read_text(encoding="utf-8")
    assert "fastsim_plugin_mission.task.compat" not in engine_source
