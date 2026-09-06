from __future__ import annotations

import math

import numpy as np
import pytest
from fastsim_kinematics_solver_spi import IKFailureCode, IKRequest, JointState, Pose, SolveStatus

from fastsim_kinematics_solver_portable import PortableKinematicsSolver
from fastsim_kinematics_solver_portable.math3d import orientation_residual_xyzw


def _quaternion(axis, angle):
    return (*(component * math.sin(angle / 2.0) for component in axis), math.cos(angle / 2.0))


@pytest.mark.parametrize("angle", [0.0, -1e-200, 1e-200, -1e-14, 1e-14, 1.9e-14, 2.1e-14, 1e-12])
@pytest.mark.parametrize("axis", [(1.0, 0.0, 0.0), (0.0, 0.6, 0.8), (-2 / 3, 1 / 3, 2 / 3)])
@pytest.mark.parametrize("sign", [-1.0, 1.0])
def test_nonzero_small_rotation_is_not_replaced_by_zero(angle, axis, sign):
    target = tuple(sign * value for value in _quaternion(axis, angle))
    residual = orientation_residual_xyzw(target, (0.0, 0.0, 0.0, 1.0))
    assert tuple(residual) == pytest.approx(tuple(angle * value for value in axis), rel=2e-15, abs=0.0)
    assert math.hypot(*residual) == pytest.approx(abs(angle), rel=2e-15, abs=0.0)


@pytest.mark.parametrize("angle", [-math.pi, math.pi, math.pi - 1e-12, math.pi + 1e-12])
@pytest.mark.parametrize("axis", [(1.0, 0.0, 0.0), (0.0, 0.6, 0.8)])
def test_half_turn_and_quaternion_sign_keep_shortest_rotation(angle, axis):
    target = _quaternion(axis, angle)
    direct = orientation_residual_xyzw(target, (0.0, 0.0, 0.0, 1.0))
    negated = orientation_residual_xyzw(tuple(-value for value in target), (0.0, 0.0, 0.0, -1.0))
    expected = math.remainder(angle, 2 * math.pi)
    assert direct == pytest.approx(np.asarray(axis) * expected, abs=1e-14)
    assert negated == pytest.approx(direct, abs=1e-14)
    assert math.hypot(*direct) <= math.pi + math.ulp(math.pi)


def _solver(axis, limited):
    joint_type = "revolute" if limited else "continuous"
    limits = '<limit lower="-0.1" upper="0.1" effort="1" velocity="1"/>' if limited else ""
    return PortableKinematicsSolver.from_urdf(f"""<robot name="wrist"><link name="base"/><link name="tool"/>
      <joint name="wrist" type="{joint_type}"><parent link="base"/><child link="tool"/>
      <axis xyz="{" ".join(str(value) for value in axis)}"/>{limits}</joint></robot>""")


@pytest.mark.parametrize(
    "angle,tolerance",
    [
        (0.0, 1e-16),
        (-1e-14, 1e-16),
        (1e-14, 1e-16),
        (1.9e-14, 1e-16),
        (2.1e-14, 1e-16),
        (1e-12, 1e-16),
        (1e-200, 1e-202),
        (-1e-200, 1e-202),
    ],
)
@pytest.mark.parametrize("axis", [(0.0, 0.0, 1.0), (0.0, 0.6, 0.8)])
def test_public_solve_success_respects_small_requested_orientation_bound(angle, tolerance, axis):
    solver = _solver(axis, False)
    try:
        target = Pose("base", (0.0, 0.0, 0.0), _quaternion(axis, angle))
        request = IKRequest(
            "small",
            "run-1",
            1,
            "robot",
            "base",
            "tool",
            target,
            start=JointState(("wrist",), (0.0,), ("rad",)),
            orientation_tolerance_rad=tolerance,
        )
        result = solver.solve(request)
        assert result.status is SolveStatus.SUCCESS, result
        solution = result.solutions[0]
        # This single-axis chain's true orientation error is independent of the
        # production residual helper and of squaring tiny vector components.
        actual = abs(angle - solution.joints.positions[0])
        assert actual <= tolerance
        assert solution.orientation_residual_rad == pytest.approx(actual, rel=1e-10, abs=tolerance * 1e-6)
        assert solution.achieved_pose == solver.forward(
            base_frame_id="base", tip_frame_id="tool", joints=solution.joints
        )
    finally:
        solver.close()


@pytest.mark.parametrize("position", [-1e-200, 1e-200, -1e-14, 1e-14, 0.0])
def test_public_prismatic_solve_preserves_small_position_error(position):
    solver = _prismatic_solver()
    tolerance = 1e-202 if abs(position) < 1e-100 else 1e-16
    try:
        request = _prismatic_request((position, 0.0, 0.0), tolerance)
        result = solver.solve(request)
        assert result.status is SolveStatus.SUCCESS, result
        solution = result.solutions[0]
        # Independent one-axis prismatic oracle: no squared-vector norm or
        # production residual helper participates in the expected error.
        actual = abs(position - solution.joints.positions[0])
        assert actual <= tolerance
        assert solution.position_residual_m == pytest.approx(actual, rel=1e-10, abs=tolerance * 1e-6)
        assert solution.achieved_pose == solver.forward(
            base_frame_id="base", tip_frame_id="tool", joints=solution.joints
        )
    finally:
        solver.close()


@pytest.mark.parametrize("direction", [-1.0, 1.0])
@pytest.mark.parametrize("mode", ["tiny_transverse", "outside_reach", "ordinary_precision"])
def test_prismatic_position_failure_and_ordinary_precision_controls(direction, mode):
    solver = _prismatic_solver()
    try:
        if mode == "tiny_transverse":
            target, tolerance = (0.0, direction * 1e-200, 0.0), 1e-202
        else:
            target, tolerance = (direction * (0.2 if mode == "outside_reach" else 0.05), 0.0, 0.0), 1e-6
        result = solver.solve(_prismatic_request(target, tolerance))
        if mode == "ordinary_precision":
            assert result.status is SolveStatus.SUCCESS
            assert abs(target[0] - result.solutions[0].joints.positions[0]) <= tolerance
        else:
            assert result.status is SolveStatus.NO_SOLUTION
            assert not result.solutions
            assert result.failure_code is (
                IKFailureCode.TARGET_UNREACHABLE if mode == "outside_reach" else IKFailureCode.CONVERGENCE_FAILED
            )
    finally:
        solver.close()


def _prismatic_solver():
    return PortableKinematicsSolver.from_urdf("""<robot name="slider"><link name="base"/><link name="tool"/>
      <joint name="slider" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-0.1" upper="0.1" effort="1" velocity="1"/>
      </joint></robot>""")


def _prismatic_request(target, tolerance):
    return IKRequest(
        "position",
        "run-1",
        1,
        "robot",
        "base",
        "tool",
        Pose("base", target, (0.0, 0.0, 0.0, 1.0)),
        start=JointState(("slider",), (0.0,), ("m",)),
        position_tolerance_m=tolerance,
        max_iterations=100,
    )


@pytest.mark.parametrize("mode", ["unreachable_position", "joint_limit", "ordinary_precision"])
def test_existing_failure_and_ordinary_precision_contracts_are_not_relaxed(mode):
    solver = _solver((0.0, 0.0, 1.0), mode == "joint_limit")
    try:
        angle = 0.4 if mode == "joint_limit" else 0.05
        target = Pose(
            "base", (1.0 if mode == "unreachable_position" else 0.0, 0.0, 0.0), _quaternion((0.0, 0.0, 1.0), angle)
        )
        request = IKRequest(
            "control",
            "run-1",
            1,
            "robot",
            "base",
            "tool",
            target,
            start=JointState(("wrist",), (0.0,), ("rad",)),
            max_iterations=100,
        )
        result = solver.solve(request)
        if mode == "ordinary_precision":
            assert result.status is SolveStatus.SUCCESS
            assert abs(angle - result.solutions[0].joints.positions[0]) <= request.orientation_tolerance_rad
        else:
            assert result.status is SolveStatus.NO_SOLUTION
            assert result.failure_code is (
                IKFailureCode.TARGET_UNREACHABLE
                if mode == "unreachable_position"
                else IKFailureCode.JOINT_LIMITS_INFEASIBLE
            )
            assert not result.solutions
    finally:
        solver.close()
