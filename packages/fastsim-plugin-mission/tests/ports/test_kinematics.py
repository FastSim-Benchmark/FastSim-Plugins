from __future__ import annotations

import math
from dataclasses import FrozenInstanceError, replace

import pytest

from fastsim_plugin_mission.task.ports import (
    PhysicalJointKind,
    PhysicalJointLimits,
    PhysicalJointModel,
    PhysicalJointPeriodicity,
    PhysicalJointPositionReporting,
    PhysicalJointRange,
    PhysicalJointState,
    PhysicalKinematicsErrorCode,
    PhysicalLinkPose,
    PhysicalModelToken,
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    PhysicalRobotState,
    validate_physical_model_token,
    validate_physical_robot_model,
    validate_physical_robot_snapshot,
    validate_physical_robot_state,
)
from fastsim_plugin_mission.task.result import Err, Ok, Result
from fastsim_plugin_mission.task.unisolver.core import WORLD_FRAME, FrameId, Pose, Transform

TOKEN = PhysicalModelToken("mobile-arm", 4, "a" * 64)
BOUNDED = PhysicalJointPeriodicity(
    range=PhysicalJointRange.BOUNDED,
    period=None,
    reported_as=PhysicalJointPositionReporting.UNBOUNDED,
)
CONTINUOUS_WRAPPED = PhysicalJointPeriodicity(
    range=PhysicalJointRange.CONTINUOUS,
    period=2.0 * math.pi,
    reported_as=PhysicalJointPositionReporting.WRAPPED,
)


def physical_model() -> PhysicalRobotModel:
    return PhysicalRobotModel(
        token=TOKEN,
        native_root_link="world_carrier",
        links=("world_carrier", "x_link", "base_link", "tool_link"),
        joints=(
            PhysicalJointModel(
                joint_id="base_x",
                parent_link="world_carrier",
                child_link="x_link",
                kind=PhysicalJointKind.PRISMATIC,
                axis=(1.0, 0.0, 0.0),
                parent_from_joint=Transform(),
                limits=PhysicalJointLimits(-10.0, 10.0, 2.0, 4.0, 8.0),
                neutral_position=0.0,
                periodicity=BOUNDED,
            ),
            PhysicalJointModel(
                joint_id="base_yaw",
                parent_link="x_link",
                child_link="base_link",
                kind=PhysicalJointKind.REVOLUTE,
                axis=(0.0, 0.0, 1.0),
                parent_from_joint=Transform(),
                limits=PhysicalJointLimits(None, None, 1.5, 3.0, 6.0),
                neutral_position=0.0,
                periodicity=CONTINUOUS_WRAPPED,
            ),
            PhysicalJointModel(
                joint_id="tool_mount",
                parent_link="base_link",
                child_link="tool_link",
                kind=PhysicalJointKind.FIXED,
                axis=None,
                parent_from_joint=Transform(position=(0.0, 0.0, 0.5)),
                limits=None,
                neutral_position=0.0,
                periodicity=BOUNDED,
            ),
        ),
    )


def physical_state(
    *,
    robot_instance_id: str = "robot-1",
    frame_id: FrameId = WORLD_FRAME,
    revision: int | str = "world:7",
) -> PhysicalRobotState:
    return PhysicalRobotState(
        robot_instance_id=robot_instance_id,
        model_token=TOKEN,
        state_revision=revision,
        controller_epoch="controller:2",
        native_root_world_pose=Pose(
            frame_id,
            (1.0, 2.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        ),
        joints=(
            PhysicalJointState("base_x", 0.25, velocity=0.1),
            PhysicalJointState("base_yaw", 3.13, velocity=0.02),
        ),
        link_world_poses=(
            PhysicalLinkPose(
                "base_link",
                Pose(frame_id, (1.25, 2.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            ),
        ),
    )


def physical_snapshot(
    *states: PhysicalRobotState,
    revision: int | str = "world:7",
) -> PhysicalRobotSnapshot:
    return PhysicalRobotSnapshot(
        observation_id="observation:9",
        generation=2,
        world_revision=revision,
        simulation_epoch="simulation:2",
        timestamp_s=12.5,
        robots=states or (physical_state(revision=revision),),
    )


def error_code(
    result: Result[object, object],
) -> PhysicalKinematicsErrorCode:
    match result:
        case Err(error) if hasattr(error, "code"):
            code = error.code
            assert isinstance(code, PhysicalKinematicsErrorCode)
            return code
        case Ok():
            pytest.fail("expected typed validation failure")
        case Err():
            pytest.fail("expected PhysicalKinematicsError")


def test_complete_physical_model_state_and_snapshot_validate_without_rewriting() -> None:
    model = physical_model()
    state = physical_state()
    snapshot = physical_snapshot(state)

    model_result = validate_physical_robot_model(model)
    state_result = validate_physical_robot_state(state, model)
    snapshot_result = validate_physical_robot_snapshot(snapshot, (model,))

    assert model_result == Ok(model)
    assert state_result == Ok(state)
    assert snapshot_result == Ok(snapshot)
    assert state.joints[1].position == 3.13
    assert state.joints[1].velocity == 0.02
    assert state.link_world_poses[0].world_pose.frame_id == WORLD_FRAME


def test_physical_values_are_frozen_slotted_and_deeply_tuple_based() -> None:
    model = physical_model()
    state = physical_state()

    assert not hasattr(model, "__dict__")
    assert isinstance(model.links, tuple)
    assert isinstance(state.joints, tuple)
    with pytest.raises(FrozenInstanceError):
        model.native_root_link = "changed"
    with pytest.raises(FrozenInstanceError):
        state.state_revision = "world:8"


def test_model_token_rejection_is_typed_and_path_aware() -> None:
    invalid = replace(TOKEN, sha256="not-a-digest")
    result = validate_physical_model_token(invalid)

    assert error_code(result) is PhysicalKinematicsErrorCode.INVALID_MODEL_TOKEN
    match result:
        case Err(error):
            assert error.path == "model.token"
            assert error.model_id == TOKEN.model_id
        case Ok():
            pytest.fail("invalid digest was accepted")


@pytest.mark.parametrize(
    ("invalid", "expected"),
    (
        (
            replace(physical_model(), links=("world_carrier", "world_carrier")),
            PhysicalKinematicsErrorCode.INVALID_MODEL,
        ),
        (
            replace(
                physical_model(),
                joints=(
                    replace(physical_model().joints[0], axis=(2.0, 0.0, 0.0)),
                    *physical_model().joints[1:],
                ),
            ),
            PhysicalKinematicsErrorCode.INVALID_JOINT,
        ),
        (
            replace(
                physical_model(),
                joints=(
                    replace(
                        physical_model().joints[0],
                        periodicity=CONTINUOUS_WRAPPED,
                    ),
                    *physical_model().joints[1:],
                ),
            ),
            PhysicalKinematicsErrorCode.INVALID_PERIODICITY,
        ),
        (
            replace(
                physical_model(),
                joints=(
                    physical_model().joints[0],
                    replace(
                        physical_model().joints[1],
                        periodicity=replace(
                            CONTINUOUS_WRAPPED,
                            period=360.0,
                        ),
                    ),
                    *physical_model().joints[2:],
                ),
            ),
            PhysicalKinematicsErrorCode.INVALID_PERIODICITY,
        ),
        (
            replace(
                physical_model(),
                joints=(
                    replace(
                        physical_model().joints[0],
                        limits=PhysicalJointLimits(1.0, -1.0),
                    ),
                    *physical_model().joints[1:],
                ),
            ),
            PhysicalKinematicsErrorCode.INVALID_LIMITS,
        ),
        (
            replace(
                physical_model(),
                joints=(
                    replace(
                        physical_model().joints[0],
                        child_link="base_link",
                    ),
                    *physical_model().joints[1:],
                ),
            ),
            PhysicalKinematicsErrorCode.INVALID_TOPOLOGY,
        ),
    ),
)
def test_physical_model_validation_returns_each_structural_error(
    invalid: PhysicalRobotModel,
    expected: PhysicalKinematicsErrorCode,
) -> None:
    assert error_code(validate_physical_robot_model(invalid)) is expected


def test_state_requires_exact_movable_joint_set_and_known_same_frame_link_poses() -> None:
    model = physical_model()
    missing_joint = replace(physical_state(), joints=(PhysicalJointState("base_x", 0.0),))
    unknown_link = replace(
        physical_state(),
        link_world_poses=(
            PhysicalLinkPose(
                "unknown",
                Pose(WORLD_FRAME, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            ),
        ),
    )

    assert (
        error_code(validate_physical_robot_state(missing_joint, model))
        is PhysicalKinematicsErrorCode.INVALID_STATE
    )
    assert (
        error_code(validate_physical_robot_state(unknown_link, model))
        is PhysicalKinematicsErrorCode.INVALID_STATE
    )


def test_state_model_digest_mismatch_is_never_silently_accepted() -> None:
    mismatched = replace(
        physical_state(),
        model_token=replace(TOKEN, sha256="b" * 64),
    )
    result = validate_physical_robot_state(mismatched, physical_model())

    assert error_code(result) is PhysicalKinematicsErrorCode.MODEL_MISMATCH


def test_snapshot_enforces_atomic_revision_and_valid_publication_basis() -> None:
    stale_state = physical_state(revision="world:6")
    stale = physical_snapshot(stale_state, revision="world:7")
    invalid_basis = replace(physical_snapshot(), generation=-1)

    assert (
        error_code(validate_physical_robot_snapshot(stale, (physical_model(),)))
        is PhysicalKinematicsErrorCode.REVISION_MISMATCH
    )
    assert (
        error_code(validate_physical_robot_snapshot(invalid_basis, (physical_model(),)))
        is PhysicalKinematicsErrorCode.INVALID_SNAPSHOT
    )


def test_snapshot_rejects_unknown_model_duplicate_models_and_mixed_world_frames() -> None:
    model = physical_model()
    unknown_model_state = replace(
        physical_state(),
        model_token=replace(TOKEN, revision=5, sha256="b" * 64),
    )
    mixed_frames = physical_snapshot(
        physical_state(robot_instance_id="robot-1"),
        physical_state(robot_instance_id="robot-2", frame_id=FrameId("other-world")),
    )

    assert (
        error_code(
            validate_physical_robot_snapshot(
                physical_snapshot(unknown_model_state),
                (model,),
            )
        )
        is PhysicalKinematicsErrorCode.MODEL_MISMATCH
    )
    assert (
        error_code(validate_physical_robot_snapshot(physical_snapshot(), (model, model)))
        is PhysicalKinematicsErrorCode.INVALID_MODEL
    )
    assert (
        error_code(validate_physical_robot_snapshot(mixed_frames, (model,)))
        is PhysicalKinematicsErrorCode.INVALID_SNAPSHOT
    )
