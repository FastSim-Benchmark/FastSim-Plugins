from __future__ import annotations

from dataclasses import fields

import pytest

import fastsim_plugin_mission.task.unisolver.core as core
from fastsim_plugin_mission.task.unisolver.arm import (
    ArmMpcStartRequest,
    ArmMpcStepRequest,
    IkRequest,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    Cuboid,
    FrameId,
    FrameMismatchError,
    JointState,
    Pose,
    Transform,
)


def state(frame: FrameId) -> JointState:
    return JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
        revision=3,
    )


def test_transform_composition_and_quaternion_normalization() -> None:
    parent = Transform(position=(1.0, 2.0, 3.0), quaternion=(2.0, 0.0, 0.0, 0.0))
    child = Transform(position=(0.5, 0.0, 0.0))
    result = parent.compose(child)
    assert result.position == pytest.approx((1.5, 2.0, 3.0))
    assert result.quaternion == pytest.approx((1.0, 0.0, 0.0, 0.0))


def test_pose_plan_rejects_cross_frame_goal() -> None:
    planning = FrameId.planning("robot", 1, "runtime")
    with pytest.raises(FrameMismatchError):
        PosePlanRequest(
            start_state=state(planning),
            goals=(Pose(FrameId.world(), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        )


def test_successful_motion_plan_result_requires_a_trajectory_at_construction() -> None:
    with pytest.raises(ValueError, match="successful motion result requires a trajectory"):
        MotionPlanResult(PlanStatus.SUCCESS)


def test_collision_world_requires_all_objects_in_its_frame() -> None:
    planning = FrameId.planning("robot", 1, "runtime")
    collision_object = CollisionObject(
        "box",
        Pose(FrameId.world(), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "root",
                (CollisionElement("box/collision", Cuboid((1.0, 1.0, 1.0))),),
            ),
        ),
    )
    with pytest.raises(FrameMismatchError):
        CollisionWorld(planning, 1, (collision_object,))


def test_door_mpc_contract_preserves_collision_exclusion() -> None:
    frame = FrameId.planning("robot", 4, "runtime")
    door = CollisionObject(
        object_id="fridge",
        pose=Pose(frame, (1.0, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
        links=(
            CollisionLink(
                "door",
                (
                    CollisionElement(
                        "fridge/door/collision",
                        Cuboid((0.8, 0.05, 1.0)),
                    ),
                ),
            ),
        ),
    )
    world = CollisionWorld(frame, 9, (door,))
    request = ArmMpcStartRequest(
        waypoints=(Pose(frame, (0.5, 0.0, 0.6), (1.0, 0.0, 0.0, 0.0)),),
        current_state=state(frame),
        collision_policy=CollisionPolicy(
            frozenset({world.objects[0].links[0].collisions[0].collision_id})
        ),
    )
    assert request.collision_policy.disabled_collision_ids == {
        "fridge/door/collision"
    }


def test_flat_scene_api_has_no_compatibility_surface() -> None:
    for name in (
        "PlanningScene",
        "Obstacle",
        "Mesh",
        "AttachedGeometry",
        "WorldObjectState",
    ):
        assert not hasattr(core, name)
    for request_type in (
        IkRequest,
        PosePlanRequest,
        ArmMpcStartRequest,
        ArmMpcStepRequest,
    ):
        assert "scene" not in {field.name for field in fields(request_type)}
    assert not hasattr(CuroboBackend, "update_world")
