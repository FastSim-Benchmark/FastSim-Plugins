from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from fastsim_kinematics_solver_spi import (
    CancellationFlag,
    CollisionMode,
    IKFailureCode,
    IKRequest,
    IKSolution,
    IKSolveResponse,
    JointState,
    JointType,
    KinematicsContractError,
    KinematicsModel,
    KinematicsSolverDescriptor,
    Pose,
    SolveStatus,
)


def test_pose_normalizes_and_canonicalizes_xyzw_quaternion() -> None:
    pose = Pose("base", (1, 2, 3), (0, 0, 0, -2))
    assert pose.xyz_m == (1.0, 2.0, 3.0)
    assert pose.quat_xyzw == (-0.0, -0.0, -0.0, 1.0)
    with pytest.raises(FrozenInstanceError):
        pose.xyz_m = (0.0, 0.0, 0.0)  # type: ignore[misc]


def test_joint_state_rejects_duplicate_ids_and_unit_mismatch() -> None:
    assert JointState((), (), ()) == JointState((), (), ())
    with pytest.raises(KinematicsContractError, match="duplicate"):
        JointState(("j", "j"), (0.0, 1.0), ("rad", "rad"))
    with pytest.raises(KinematicsContractError, match="equal lengths"):
        JointState(("j",), (0.0,), ())
    with pytest.raises(KinematicsContractError, match="'rad' or 'm'"):
        JointState(("j",), (0.0,), ("degree",))


def test_request_is_bounded_and_collision_mode_is_canonical() -> None:
    request = IKRequest(
        request_id="r1",
        run_id="run1",
        generation=1,
        robot_entity_id="robot",
        base_frame_id="base",
        tip_frame_id="tip",
        target=Pose("base", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
        collision_mode="world",  # type: ignore[arg-type]
    )
    assert request.collision_mode is CollisionMode.WORLD
    with pytest.raises(KinematicsContractError, match="max_iterations"):
        IKRequest(
            request_id="r1",
            run_id="run1",
            generation=1,
            robot_entity_id="robot",
            base_frame_id="base",
            tip_frame_id="tip",
            target=request.target,
            max_iterations=0,
        )


def test_model_payload_is_bounded_and_nonempty() -> None:
    model = KinematicsModel("robot", "URDF", "<robot name='r'/>")
    assert model.format == "urdf"
    with pytest.raises(KinematicsContractError, match="non-empty"):
        KinematicsModel("robot", "urdf", " ")


def test_cancellation_flag_is_one_way_and_protocol_compatible() -> None:
    flag = CancellationFlag()
    assert flag.is_cancelled() is False
    flag.cancel()
    flag.cancel()
    assert flag.is_cancelled() is True


def test_descriptor_freezes_schema_and_requires_honest_modes() -> None:
    source = {"properties": {"damping": {"type": "number"}}}
    descriptor = KinematicsSolverDescriptor(
        solver_id="kinematics-solver://fastsim/test",
        solver_version="0.1.0",
        model_formats=("urdf",),
        joint_types=(JointType.FIXED, JointType.REVOLUTE),
        collision_modes=(CollisionMode.NONE,),
        supports_virtual_joints=False,
        supports_multi_arm_chains=False,
        supports_closed_chains=False,
        supports_multiple_solutions=False,
        supports_warm_start=True,
        supports_fk_diagnostics=True,
        cooperative_cancellation=True,
        algorithms=("dls@1",),
        config_schema=source,
    )
    source["properties"] = {}
    assert "damping" in descriptor.config_schema["properties"]  # type: ignore[operator]
    with pytest.raises(TypeError):
        descriptor.config_schema["x"] = 1  # type: ignore[index]
    with pytest.raises(KinematicsContractError, match="include none"):
        KinematicsSolverDescriptor(
            solver_id="kinematics-solver://fastsim/test",
            solver_version="0.1.0",
            model_formats=("urdf",),
            joint_types=(JointType.REVOLUTE,),
            collision_modes=(CollisionMode.WORLD,),
            supports_virtual_joints=False,
            supports_multi_arm_chains=False,
            supports_closed_chains=False,
            supports_multiple_solutions=False,
            supports_warm_start=True,
            supports_fk_diagnostics=True,
            cooperative_cancellation=True,
            algorithms=("dls@1",),
        )


def test_response_enforces_success_and_failure_invariants() -> None:
    common = {
        "request_id": "r",
        "run_id": "run",
        "generation": 1,
        "robot_entity_id": "robot",
        "base_frame_id": "base",
        "tip_frame_id": "tip",
        "solver_id": "kinematics-solver://fastsim/test",
        "solver_version": "0.1.0",
        "solver_distribution": "test-solver",
        "algorithm": "dls@1",
        "model_digest": "model:1",
        "iterations": 0,
        "elapsed_s": 0.0,
        "collision_mode": CollisionMode.NONE,
        "collision_check_performed": False,
    }
    with pytest.raises(KinematicsContractError, match="requires solutions"):
        IKSolveResponse(status=SolveStatus.SUCCESS, solutions=(), **common)  # type: ignore[arg-type]
    response = IKSolveResponse(
        status=SolveStatus.NO_SOLUTION,
        solutions=(),
        failure_code=IKFailureCode.TARGET_UNREACHABLE,
        message="target is outside the conservative reach bound",
        **common,  # type: ignore[arg-type]
    )
    assert response.status is SolveStatus.NO_SOLUTION
    with pytest.raises(KinematicsContractError, match="inconsistent"):
        IKSolveResponse(
            status=SolveStatus.TIMEOUT,
            solutions=(),
            failure_code=IKFailureCode.CANCELLED,
            **common,  # type: ignore[arg-type]
        )
    with pytest.raises(KinematicsContractError, match="collision-aware"):
        IKSolveResponse(
            status=SolveStatus.SUCCESS,
            solutions=(
                IKSolution(
                    JointState(("j",), (0.0,), ("rad",)),
                    Pose("base", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
                    0.0,
                    0.0,
                ),
            ),
            collision_mode=CollisionMode.WORLD,
            **{key: value for key, value in common.items() if key != "collision_mode"},  # type: ignore[arg-type]
        )
