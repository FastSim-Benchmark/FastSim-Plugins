"""Measured boundary starts must not become out-of-range command holds."""
import os

import numpy as np
import pytest

from fastsim_plugin_mission.task.unisolver.arm import EndEffectorGoal, PlanStatus, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState, MotionConfiguration

from .test_fixed_model import dual as dual
from .test_fixed_model import pose

pytestmark = pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_FIXED_MODEL_NATIVE"), reason="requires native Lula")


def backend_for(path, jerk=60.):
    names = ("base", "left", "right")
    backend = LulaBackend.from_model(LulaConfig(
        None, path, "right_ee", robot_root_frame="world",
        robot_description={"api_version": 1.0, "cspace": list(names), "default_q": [0., 0., 0.],
                           "acceleration_limits": [4.] * 3, "jerk_limits": [jerk] * 3,
                           "cspace_to_urdf_rules": [], "collision_spheres": []},
        joint_weights=dict.fromkeys(names, 1.), cspace_velocity_limits=(.5,) * 3,
        cspace_acceleration_limits=(4.,) * 3, cspace_jerk_limits=(jerk,) * 3,
    ))
    backend.configure_motion(MotionConfiguration(held_positions={"base": 0., "left": 0.},
                                                position_bounds={"right": (-.2, .2)}))
    return backend


@pytest.mark.parametrize("direction", [-1., 1.])
def test_native_recovery_preserves_measured_start_and_all_later_bounds(dual, direction):
    backend = backend_for(dual)
    start = (0., 0., direction * (.2 + 1.5e-6))
    request = PosePlanRequest(JointState("robot", FrameId.world(), ("base", "left", "right"), start),
                              (EndEffectorGoal({"right_ee": pose(direction * .18, -1.)}),))
    try:
        result = backend.plan_to_pose(request)
        assert result.status is PlanStatus.SUCCESS
        trajectory = result.trajectory
        assert trajectory.position[0] == start
        assert trajectory.dt == pytest.approx(1 / 60)
        assert all(-.2 <= q[2] <= .2 for q in trajectory.position[1:])
        np.testing.assert_allclose(np.asarray(trajectory.position)[:, :2], 0., atol=1e-12)
        assert result.diagnostics["captured_start_recovery_intervals"] == 1
        assert trajectory.position[-1][2] == pytest.approx(direction * .18, abs=1e-5)
    finally:
        backend.close()


def test_larger_start_violation_is_not_recovered(dual):
    backend = backend_for(dual)
    try:
        request = PosePlanRequest(JointState("robot", FrameId.world(), ("base", "left", "right"), (0., 0., .20002)),
                                  (EndEffectorGoal({"right_ee": pose(.18, -1.)}),))
        with pytest.raises(ValueError, match="captured start"):
            backend.plan_to_pose(request)
    finally:
        backend.close()


def test_recovery_that_exceeds_one_command_interval_is_infeasible(dual):
    backend = backend_for(dual, jerk=.0001)
    try:
        request = PosePlanRequest(JointState("robot", FrameId.world(), ("base", "left", "right"), (0., 0., .2000015)),
                                  (EndEffectorGoal({"right_ee": pose(.18, -1.)}),))
        assert backend.plan_to_pose(request).status is PlanStatus.INFEASIBLE
    finally:
        backend.close()
