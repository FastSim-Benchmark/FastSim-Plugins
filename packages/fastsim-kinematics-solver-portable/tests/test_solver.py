from __future__ import annotations

import math
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import pytest
from fastsim_kinematics_solver_spi import (
    CollisionMode,
    IKFailureCode,
    IKRequest,
    JointLock,
    JointState,
    KinematicsContractError,
    KinematicsModel,
    KinematicsSolverFactory,
    Pose,
    SolveStatus,
)

from _models import (
    DOUBLE_ARM_URDF,
    LIMITED_ONE_LINK_URDF,
    ROTATED_PRISMATIC_URDF,
    SEVEN_DOF_URDF,
    TWO_LINK_URDF,
    VIRTUAL_PRISMATIC_URDF,
)
from fastsim_kinematics_solver_portable import PortableKinematicsSolver, portable_solver_descriptor, solver_factory


def _request(
    target: Pose,
    *,
    base: str = "base",
    tip: str = "tool",
    start: JointState | None = None,
    **changes: object,
) -> IKRequest:
    values: dict[str, object] = {
        "request_id": "request-1",
        "run_id": "run-1",
        "generation": 1,
        "robot_entity_id": "robot",
        "base_frame_id": base,
        "tip_frame_id": tip,
        "target": target,
        "start": start,
        "position_tolerance_m": 1e-6,
        "orientation_tolerance_rad": 1e-6,
        "max_iterations": 1000,
        "timeout_s": 2.0,
    }
    values.update(changes)
    return IKRequest(**values)  # type: ignore[arg-type]


def test_factory_and_descriptor_are_discoverable_contract_values() -> None:
    factory = solver_factory()
    assert isinstance(factory, KinematicsSolverFactory)
    descriptor = portable_solver_descriptor()
    assert factory.descriptor is descriptor
    assert descriptor.collision_modes == (CollisionMode.NONE,)
    assert descriptor.supports_multiple_solutions is False
    assert descriptor.supports_multi_arm_chains is True


def test_two_link_forward_kinematics_matches_analytic_truth() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    straight = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.0, 0.0), ("rad", "rad")),
    )
    assert straight.xyz_m == pytest.approx((2.0, 0.0, 0.0), abs=1e-12)
    assert straight.quat_xyzw == pytest.approx((0.0, 0.0, 0.0, 1.0), abs=1e-12)

    bent = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (math.pi / 2.0, -math.pi / 2.0), ("rad", "rad")),
    )
    assert bent.xyz_m == pytest.approx((1.0, 1.0, 0.0), abs=1e-12)
    assert bent.quat_xyzw == pytest.approx((0.0, 0.0, 0.0, 1.0), abs=1e-12)


def test_fixed_only_chain_has_valid_zero_dof_fk_and_ik() -> None:
    solver = PortableKinematicsSolver.from_urdf(
        """
        <robot name="fixed_tool">
          <link name="base"/>
          <link name="tool"/>
          <joint name="mount" type="fixed">
            <parent link="base"/>
            <child link="tool"/>
            <origin xyz="0.4 -0.2 0.7" rpy="0 0 0"/>
          </joint>
        </robot>
        """
    )
    joints = JointState((), (), ())
    target = solver.forward(base_frame_id="base", tip_frame_id="tool", joints=joints)
    assert target.xyz_m == pytest.approx((0.4, -0.2, 0.7), abs=1e-12)

    result = solver.solve(_request(target, start=joints))
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].joints == joints


def test_reachable_ik_returns_fk_verified_solution() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.65, -0.9), ("rad", "rad")),
    )
    result = solver.solve(
        _request(
            target,
            start=JointState(("shoulder", "elbow"), (0.4, -0.6), ("rad", "rad")),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    solution = result.solutions[0]
    assert solution.position_residual_m <= 1e-6
    assert solution.orientation_residual_rad <= 1e-6
    achieved = solver.forward(base_frame_id="base", tip_frame_id="tool", joints=solution.joints)
    assert achieved.xyz_m == pytest.approx(target.xyz_m, abs=1e-6)
    assert achieved.quat_xyzw == pytest.approx(target.quat_xyzw, abs=1e-6)


def test_seven_dof_spatial_chain_reaches_pose_from_warm_start() -> None:
    solver = PortableKinematicsSolver.from_urdf(SEVEN_DOF_URDF)
    joint_ids = tuple(f"joint{index}" for index in range(7))
    units = ("rad",) * 7
    target = solver.forward(
        base_frame_id="link0",
        tip_frame_id="tool",
        joints=JointState(joint_ids, (0.2, -0.3, 0.4, 0.1, -0.2, 0.15, 0.25), units),
    )
    result = solver.solve(
        _request(
            target,
            base="link0",
            start=JointState(joint_ids, (0.1, -0.2, 0.3, 0.05, -0.1, 0.1, 0.2), units),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].position_residual_m <= 1e-6
    assert result.solutions[0].orientation_residual_rad <= 1e-6


def test_obviously_unreachable_target_has_stable_no_solution_status() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    result = solver.solve(_request(Pose("base", (3.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))))
    assert result.status is SolveStatus.NO_SOLUTION
    assert result.failure_code is IKFailureCode.TARGET_UNREACHABLE
    assert result.solutions == ()


def test_geometrically_reachable_but_limit_infeasible_target_is_distinguished() -> None:
    solver = PortableKinematicsSolver.from_urdf(LIMITED_ONE_LINK_URDF)
    angle = 0.8
    target = Pose(
        "base",
        (math.cos(angle), math.sin(angle), 0.0),
        (0.0, 0.0, math.sin(angle / 2.0), math.cos(angle / 2.0)),
    )
    result = solver.solve(
        _request(
            target,
            start=JointState(("joint",), (0.0,), ("rad",)),
            max_iterations=100,
        )
    )
    assert result.status is SolveStatus.NO_SOLUTION
    assert result.failure_code is IKFailureCode.JOINT_LIMITS_INFEASIBLE


def test_virtual_prismatic_joint_fk_and_ik_use_meters() -> None:
    solver = PortableKinematicsSolver.from_urdf(VIRTUAL_PRISMATIC_URDF)
    target = Pose("world", (0.75, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    result = solver.solve(
        _request(
            target,
            base="world",
            start=JointState(("virtual_x",), (0.0,), ("m",)),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].joints.units == ("m",)
    assert result.solutions[0].joints.positions == pytest.approx((0.55,), abs=1e-6)


def test_urdf_origin_rpy_rotates_axis_and_fixed_tip_offset() -> None:
    solver = PortableKinematicsSolver.from_urdf(ROTATED_PRISMATIC_URDF)
    pose = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("slide",), (0.3,), ("m",)),
    )
    assert pose.xyz_m == pytest.approx((1.0, 0.5, 0.0), abs=1e-12)
    assert pose.quat_xyzw == pytest.approx(
        (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0)), abs=1e-12
    )


def test_double_arm_solver_uses_only_selected_chain() -> None:
    solver = PortableKinematicsSolver.from_urdf(DOUBLE_ARM_URDF)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="right_tool",
        joints=JointState(("right_joint",), (0.35,), ("rad",)),
    )
    result = solver.solve(
        _request(
            target,
            tip="right_tool",
            start=JointState(("right_joint",), (0.0,), ("rad",)),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].joints.joint_ids == ("right_joint",)


def test_wrong_joint_order_and_invalid_lock_are_structured_invalid_requests() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = Pose("base", (2.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    wrong_order = solver.solve(
        _request(target, start=JointState(("elbow", "shoulder"), (0.0, 0.0), ("rad", "rad")))
    )
    assert wrong_order.status is SolveStatus.INVALID_REQUEST
    assert wrong_order.failure_code is IKFailureCode.JOINT_STATE_MISMATCH
    bad_lock = solver.solve(_request(target, locked_joints=(JointLock("missing", 0.0, "rad"),)))
    assert bad_lock.status is SolveStatus.INVALID_REQUEST
    assert bad_lock.failure_code is IKFailureCode.INVALID_LOCK


def test_valid_joint_lock_is_held_exactly_during_solve() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.5, -0.7), ("rad", "rad")),
    )
    result = solver.solve(
        _request(
            target,
            start=JointState(("shoulder", "elbow"), (0.5, -0.2), ("rad", "rad")),
            locked_joints=(JointLock("shoulder", 0.5, "rad"),),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].joints.positions[0] == 0.5


def test_continuous_joint_lock_preserves_the_exact_requested_branch() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    locked_elbow = 2.0 * math.pi + 0.2
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.45, locked_elbow), ("rad", "rad")),
    )
    result = solver.solve(
        _request(
            target,
            start=JointState(("shoulder", "elbow"), (0.0, locked_elbow), ("rad", "rad")),
            locked_joints=(JointLock("elbow", locked_elbow, "rad"),),
        )
    )
    assert result.status is SolveStatus.SUCCESS, result
    assert result.solutions[0].joints.positions[1] == locked_elbow


def test_iteration_budget_is_never_exceeded() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (1.0, -0.6), ("rad", "rad")),
    )
    result = solver.solve(
        _request(
            target,
            start=JointState(("shoulder", "elbow"), (0.0, 0.0), ("rad", "rad")),
            max_iterations=1,
        )
    )
    assert result.status is SolveStatus.NO_SOLUTION
    assert result.iterations == 1


def test_collision_and_multiple_solution_requests_never_silently_downgrade() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = Pose("base", (2.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    collision = solver.solve(_request(target, collision_mode=CollisionMode.WORLD))
    assert collision.status is SolveStatus.UNSUPPORTED
    assert collision.failure_code is IKFailureCode.COLLISION_MODE_UNSUPPORTED
    assert collision.collision_check_performed is False
    multiple = solver.solve(_request(target, max_solutions=2))
    assert multiple.status is SolveStatus.UNSUPPORTED
    assert multiple.failure_code is IKFailureCode.MULTIPLE_SOLUTIONS_UNSUPPORTED


@dataclass
class _Cancelled:
    def is_cancelled(self) -> bool:
        return True


class _AdvancingClock:
    def __init__(self) -> None:
        self.value = 0.0

    def __call__(self) -> float:
        value = self.value
        self.value += 0.01
        return value


def test_cancel_and_timeout_are_stable_and_cooperative() -> None:
    model = KinematicsModel("robot", "urdf", TWO_LINK_URDF)
    target = Pose("base", (1.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))
    cancelled = PortableKinematicsSolver(model).solve(_request(target), _Cancelled())
    assert cancelled.status is SolveStatus.CANCELLED
    assert cancelled.failure_code is IKFailureCode.CANCELLED

    timed = PortableKinematicsSolver(model, _clock=_AdvancingClock()).solve(_request(target, timeout_s=0.005))
    assert timed.status is SolveStatus.TIMEOUT
    assert timed.failure_code is IKFailureCode.TIMEOUT


def test_seeded_solves_are_deterministic_and_model_hash_is_not_per_solve(monkeypatch: pytest.MonkeyPatch) -> None:
    model = KinematicsModel("robot", "urdf", TWO_LINK_URDF)
    solver = PortableKinematicsSolver(model)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.7, -0.4), ("rad", "rad")),
    )

    def forbidden_hash(*_args: object, **_kwargs: object) -> None:
        raise AssertionError("solve hot path must not hash the model")

    monkeypatch.setattr("hashlib.sha256", forbidden_hash)
    first = solver.solve(_request(target, seed=42))
    second = solver.solve(_request(target, seed=42))
    assert first.status is SolveStatus.SUCCESS
    assert second.status is SolveStatus.SUCCESS
    assert first.solutions[0].joints.positions == second.solutions[0].joints.positions


def test_concurrent_solves_share_only_immutable_model_and_chain_data() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    target = solver.forward(
        base_frame_id="base",
        tip_frame_id="tool",
        joints=JointState(("shoulder", "elbow"), (0.7, -0.4), ("rad", "rad")),
    )
    request = _request(
        target,
        start=JointState(("shoulder", "elbow"), (0.4, -0.2), ("rad", "rad")),
    )
    with ThreadPoolExecutor(max_workers=8) as executor:
        results = tuple(executor.map(solver.solve, (request,) * 32))
    assert all(result.status is SolveStatus.SUCCESS for result in results)
    assert len({result.solutions[0].joints.positions for result in results}) == 1


def test_forward_rejects_wrong_order_units_and_limits() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    with pytest.raises(KinematicsContractError, match="order"):
        solver.forward(
            base_frame_id="base",
            tip_frame_id="tool",
            joints=JointState(("elbow", "shoulder"), (0.0, 0.0), ("rad", "rad")),
        )
    with pytest.raises(KinematicsContractError, match="units"):
        solver.forward(
            base_frame_id="base",
            tip_frame_id="tool",
            joints=JointState(("shoulder", "elbow"), (0.0, 0.0), ("m", "rad")),
        )
    with pytest.raises(KinematicsContractError, match="outside"):
        solver.forward(
            base_frame_id="base",
            tip_frame_id="tool",
            joints=JointState(("shoulder", "elbow"), (4.0, 0.0), ("rad", "rad")),
        )


def test_close_is_idempotent_and_prevents_reuse() -> None:
    solver = PortableKinematicsSolver.from_urdf(TWO_LINK_URDF)
    solver.close()
    solver.close()
    with pytest.raises(RuntimeError, match="closed"):
        solver.forward(
            base_frame_id="base",
            tip_frame_id="tool",
            joints=JointState(("shoulder", "elbow"), (0.0, 0.0), ("rad", "rad")),
        )
