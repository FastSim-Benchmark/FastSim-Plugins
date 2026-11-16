"""A saturated axis must not stop the remaining Cartesian motion."""

import os
from dataclasses import replace

import numpy as np
import pytest

from fastsim_plugin_mission.task.unisolver.backends.lula.continuous_trajectory import (
    ContinuousLulaTrajectory,
    validate_cartesian_reference,
)
from fastsim_plugin_mission.task.unisolver.core import FrameId, Pose
from fastsim_plugin_mission.trajectory.model import TrajectoryError

from .test_fixed_model import dual as dual


def curve(points, *, velocity=1., acceleration=1., jerk=4., samples=4096, bound=1.):
    names = tuple(f"q{i}" for i in range(len(points[0])))
    return ContinuousLulaTrajectory(
        points, names, dict.fromkeys(names, (-bound, bound)),
        (velocity,) * len(names), (acceleration,) * len(names), (jerk,) * len(names),
        1 / 60, .05, samples, np,
    )


@pytest.mark.parametrize("sign", [-1., 1.])
def test_bound_arrival_keeps_other_coordinate_moving_without_overshoot(sign):
    q = np.array([[.995, 0], [1, .005], [1, .010], [1, .015], [1, .020]]) * sign
    timed = curve(q)
    assert timed.end_time / timed.period == pytest.approx(timed.sample_intervals)
    times = np.linspace(0, timed.end_time, 1001)
    for t in times:
        position, velocity = timed.get_joint_targets(t)
        acceleration = timed.get_joint_accelerations(t)
        jerk = timed.reference.jerk_at(t)
        assert np.all(position >= -1) and np.all(position <= 1)
        assert np.max(np.abs(velocity)) <= 1
        assert np.max(np.abs(acceleration)) <= 1
        assert np.max(np.abs(jerk)) <= 4
        if 0 < t < timed.end_time:
            assert sign * velocity[1] > 0
    for time, point in [(0., q[0]), (timed.end_time, q[-1])]:
        p, v = timed.get_joint_targets(time)
        np.testing.assert_array_equal(p, point)
        np.testing.assert_array_equal(v, 0.)
        np.testing.assert_array_equal(timed.get_joint_accelerations(time), 0.)
    for join in timed.reference.knots_s[1:-1]:
        left = timed._sample(join - 1e-8)
        right = timed._sample(join + 1e-8)
        for a, b in zip(left, right, strict=True):
            np.testing.assert_allclose(a, b, atol=1e-6)


def test_constant_axes_and_measurement_bits_are_retained():
    q = [[.123456789012345, 0., -1.], [.123456789012345, .1, -1.]]
    timed = curve(q)
    for time in np.linspace(0, timed.end_time, 41):
        p, v = timed.get_joint_targets(time)
        assert p[0] == q[0][0] and p[2] == -1.
        assert v[0] == v[2] == 0.


@pytest.mark.parametrize("points", [ [[0., 0.], [1.001, .1]], [[0., 0.], [float('nan'), .1]] ])
def test_invalid_or_out_of_bound_points_are_rejected(points):
    with pytest.raises(TrajectoryError):
        curve(points)


def test_timing_budget_is_not_replaced_with_stationary_short_sections():
    with pytest.raises(TrajectoryError, match="BUDGET_EXCEEDED"):
        curve([[0., 0.], [.9, .9]], jerk=1e-6, samples=4)


def test_multi_ee_cartesian_recertification_uses_the_real_root_and_rejects_deviation(dual):
    CapturedKinematics = pytest.importorskip("fastsim_kinematics").CapturedKinematics
    names = ("base", "left", "right")
    solver = CapturedKinematics(dual, names, {}, np)
    quaternion = (np.cos(.3), 0., 0., np.sin(.3))
    solver.set_robot_base_pose(np.array([3., -4., 5.]), np.array(quaternion))
    points = np.array([[0., 0., 0.], [.1, 0., .1]])
    timed = curve(points)
    starts, goals = {}, {}
    for frame in ("left_ee", "right_ee"):
        first, _ = solver.compute_forward_kinematics(frame, points[0])
        last, _ = solver.compute_forward_kinematics(frame, points[-1])
        starts[frame] = Pose(FrameId.world(), tuple(first), quaternion)
        goals[frame] = Pose(FrameId.world(), tuple(last), quaternion)
    assert validate_cartesian_reference(timed, solver, names, names, starts, goals, 1e-4, 1e-3, np)
    bad = dict(goals)
    pose = bad["left_ee"]
    bad["left_ee"] = replace(pose, position=(*pose.position[:2], pose.position[2] + .01))
    assert not validate_cartesian_reference(timed, solver, names, names, starts, bad, 1e-4, 1e-3, np)


@pytest.mark.parametrize("angle", [.9, -.9, np.pi, -np.pi])
def test_pure_rotation_recertification_checks_orientation(tmp_path, angle):
    CapturedKinematics = pytest.importorskip("fastsim_kinematics").CapturedKinematics
    path = tmp_path / "rotation.urdf"
    path.write_text('''<robot name="rotation"><link name="world"/><link name="tool"/>
     <joint name="r" type="revolute"><parent link="world"/><child link="tool"/>
      <axis xyz="0 0 1"/><limit lower="-3.2" upper="3.2" velocity="1" effort="1"/>
     </joint></robot>''')
    solver = CapturedKinematics(path, ("r",), {}, np)
    timed = curve([[0.], [angle]], bound=3.2)
    first = {"tool": Pose(FrameId.world(), (0., 0., 0.), (1., 0., 0., 0.))}
    goal = {"tool": Pose(FrameId.world(), (0., 0., 0.), (np.cos(angle / 2), 0., 0., np.sin(angle / 2)))}
    assert validate_cartesian_reference(timed, solver, ("r",), ("r",), first, goal, 1e-4, 1e-3, np)
    bad = {"tool": replace(goal["tool"], quaternion=(np.cos(angle * .4), 0., 0., np.sin(angle * .4)))}
    assert not validate_cartesian_reference(timed, solver, ("r",), ("r",), first, bad, 1e-4, 1e-3, np)


@pytest.mark.skipif(not os.environ.get("FASTSIM_TEST_NATIVE_LULA"), reason="requires native Lula")
def test_native_redundant_captured_path_is_continuous_at_an_active_bound(tmp_path):
    from fastsim_plugin_mission.task.unisolver.arm import EndEffectorGoal, PlanStatus, PosePlanRequest
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig
    from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState, Pose

    path = tmp_path / "redundant.urdf"
    path.write_text('''<robot name="sliders"><link name="world"/><link name="a"/>
      <link name="b"/><link name="tool"/>
      <joint name="x" type="prismatic"><parent link="world"/><child link="a"/>
       <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint>
      <joint name="base" type="prismatic"><parent link="a"/><child link="b"/>
       <axis xyz="1 0 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint>
      <joint name="y" type="prismatic"><parent link="b"/><child link="tool"/>
       <axis xyz="0 1 0"/><limit lower="-1" upper="1" velocity="1" effort="10"/></joint></robot>''')
    names = ("x", "base", "y")
    backend = LulaBackend.from_model(LulaConfig(
        None, path, "tool", robot_root_frame="world",
        robot_description={"api_version": 1.0, "cspace": list(names), "default_q": [0.] * 3,
                           "acceleration_limits": [1.] * 3, "jerk_limits": [4.] * 3,
                           "cspace_to_urdf_rules": [], "collision_spheres": []},
        joint_weights={"x": .01, "base": 1., "y": 1.}, cspace_velocity_limits=(1.,) * 3,
        cspace_acceleration_limits=(1.,) * 3, cspace_jerk_limits=(4.,) * 3,
    ))
    try:
        result = backend.plan_to_pose(PosePlanRequest(
            JointState("robot", FrameId.world(), names, (.995, 0., 0.)),
            (EndEffectorGoal({"tool": Pose(FrameId.world(), (1.02, .025, 0.), (1., 0., 0., 0.))}),),
        ))
        assert result.status is PlanStatus.SUCCESS, result.diagnostics
        assert result.diagnostics["generator"] == "CapturedKinematics+BoundedQuintic"
        assert result.diagnostics["cartesian_curve_revalidated"] is True
        assert result.diagnostics["boundary_stop_count"] == 0
        q = np.asarray(result.trajectory.position)
        v = np.asarray(result.trajectory.velocity)
        assert np.all(q <= 1) and np.all(q >= -1)
        assert np.all(np.linalg.norm(v[1:-1], axis=1) > 1e-10)
        # The redundantly shared x translation must follow the same Cartesian
        # progress as y, including the point where x itself reaches its bound.
        np.testing.assert_allclose(q[:, 0] + q[:, 1] - .995, q[:, 2], atol=1e-4)
        np.testing.assert_allclose(q[-1, 0] + q[-1, 1], 1.02, atol=1e-5)
    finally:
        backend.close()
