from __future__ import annotations

import math

import numpy as np
import pytest

from fastsim_kinematics_solver_portable.math3d import (
    matrix_to_quat_xyzw,
    orientation_residual_xyzw,
    quat_xyzw_to_matrix,
)


def test_xyzw_round_trip_and_sign_equivalence() -> None:
    quaternion = (0.0, 0.0, math.sin(0.65), math.cos(0.65))
    recovered = matrix_to_quat_xyzw(quat_xyzw_to_matrix(quaternion))
    assert recovered == pytest.approx(quaternion, abs=1e-12)
    assert orientation_residual_xyzw(quaternion, tuple(-value for value in quaternion)) == pytest.approx(
        np.zeros(3), abs=1e-12
    )


def test_orientation_residual_is_shortest_target_times_current_inverse() -> None:
    target = (0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    residual = orientation_residual_xyzw(target, (0.0, 0.0, 0.0, 1.0))
    assert residual == pytest.approx((0.0, 0.0, math.pi / 2.0), abs=1e-12)
    reverse = orientation_residual_xyzw((0.0, 0.0, 0.0, 1.0), target)
    assert reverse == pytest.approx((0.0, 0.0, -math.pi / 2.0), abs=1e-12)
