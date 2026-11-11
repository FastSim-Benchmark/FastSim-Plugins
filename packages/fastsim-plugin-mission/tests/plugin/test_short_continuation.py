import numpy as np
import pytest

from fastsim_plugin_mission._continuation_geometry import separated, validate_samples
from fastsim_plugin_mission._single_door_continuation import velocity_profile
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


def test_velocity_profile_preserves_incoming_velocity_and_brakes_to_zero():
    old = np.array([0.1, -0.2])
    new = np.array([0.2, -0.1])
    v = velocity_profile(old, new, 3, 3)
    assert len(v) == 9
    np.testing.assert_array_equal(v[0], old)
    np.testing.assert_array_equal(v[-1], np.zeros(2))
    np.testing.assert_allclose(v[-2], 0.5 * new)
    assert all(np.max(np.abs(x)) <= 0.2 for x in v)


@pytest.mark.parametrize("value", [-0.01, 0.11, True, float("nan")])
def test_continuation_horizon_is_bounded(value):
    with pytest.raises(ValueError, match="continuation_horizon"):
        WholeBodyQPConfig("robot.urdf", "tool", pipelined_execution=True, continuation_horizon_s=value)


def test_vectorized_broad_phase_matches_existing_conservative_test():
    from fastsim_plugin_mission.task.motions.bounded_frame_plan import _aabb_separated

    rng = np.random.default_rng(5)
    a = rng.normal(size=(30, 3))
    b = rng.normal(size=(15, 3))
    aw = rng.uniform(0, 0.5, (30, 3))
    bw = rng.uniform(0, 0.5, (15, 3))
    actual = separated(a[:, None], (a + aw)[:, None], b[None], (b + bw)[None], 0.002)
    first = []
    second = []
    for i in range(len(a)):
        for j in range(len(b)):
            first.append((a[i], a[i] + aw[i], max(1.0, float(np.max(np.abs([a[i], a[i] + aw[i]]))))))
            second.append((b[j], b[j] + bw[j], max(1.0, float(np.max(np.abs([b[j], b[j] + bw[j]]))))))
    expected = _aabb_separated(first, second, 0.002).reshape(actual.shape)
    np.testing.assert_array_equal(actual, expected)
    assert not separated(np.array([-np.inf] * 3), np.array([np.inf] * 3), np.zeros(3), np.ones(3), 0.002)


@pytest.mark.parametrize("offset,allowed", [(0.4, False), (0.05, False), (0.05, True)])
def test_native_samples_match_existing_collision_checker(tmp_path, offset, allowed):
    from types import SimpleNamespace as NS

    import coal
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle, RobotModel

    from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

    urdf = tmp_path / "test.urdf"
    urdf.write_text(
        """<robot name="test"><link name="base"/><link name="tool"><collision><geometry><sphere radius="0.05"/></geometry></collision></link><joint name="slide" type="prismatic"><parent link="base"/><child link="tool"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    )
    robot = RobotModel(str(urdf), "tool")
    cfg = WholeBodyQPConfig(str(urdf), "tool")
    planner = BoundedFramePlanner(robot, NS(), cfg)
    o = Obstacle(
        "box",
        coal.Box(0.1, 0.1, 0.1),
        pin.SE3(np.eye(3), np.array([offset, 0.0, 0.0])),
        allowed_frames={"tool"} if allowed else (),
    )
    qs = [robot.configuration({"slide": x}) for x in [0.0, 0.01, 0.02]]
    expected = None
    for q in qs:
        expected = planner._state_status(q, (o,), {}, {})
        if expected:
            break
    actual, _ = validate_samples(planner, [(q, 0.0) for q in qs], (o,), {})
    assert actual == expected


def test_far_moving_obstacle_and_changed_static_pose_are_not_culled(tmp_path):
    from types import SimpleNamespace as NS

    import coal
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle, RobotModel

    from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner

    urdf = tmp_path / "moving.urdf"
    urdf.write_text(
        """<robot name="test"><link name="base"/><link name="tool"><collision><geometry><sphere radius="0.05"/></geometry></collision></link><joint name="slide" type="prismatic"><parent link="base"/><child link="tool"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    )
    robot = RobotModel(str(urdf), "tool")
    planner = BoundedFramePlanner(robot, NS(), WholeBodyQPConfig(str(urdf), "tool"))
    q = robot.configuration({"slide": 0.0})
    shape = coal.Box(0.1, 0.1, 0.1)
    obstacle = Obstacle("box", shape, pin.SE3(np.eye(3), np.array([1.0, 0.0, 0.0])))
    assert validate_samples(planner, [(q, 0.0)], (obstacle,), {})[0] is None
    moving = Obstacle("box", shape, obstacle.pose, linear_velocity=np.array([-1.0, 0.0, 0.0]))
    assert validate_samples(planner, [(q, 0.0), (q, 1.0)], (moving,), {})[0] == "scene_collision"
    moved = Obstacle("box", shape, pin.SE3(np.eye(3), np.array([0.05, 0.0, 0.0])))
    assert validate_samples(planner, [(q, 0.0)], (moved,), {})[0] == "scene_collision"


def test_path_samples_preserve_corners_resolution_and_actual_time(tmp_path):
    import pinocchio as pin
    from fastsim_wholebody_qp import RobotModel

    from fastsim_plugin_mission._continuation_geometry import path_samples

    urdf = tmp_path / "two.urdf"
    urdf.write_text(
        """<robot name="test"><link name="base"/><link name="x"/><link name="tool"/><joint name="a" type="prismatic"><parent link="base"/><child link="x"/><axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint><joint name="b" type="prismatic"><parent link="x"/><child link="tool"/><axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/></joint></robot>"""
    )
    robot = RobotModel(str(urdf), "tool")
    h = 0.1
    velocities = [
        np.array(x) for x in [(0.0, 0.0), (0.1, 0.0), (0.2, 0.0), (0.1, 0.1), (0.1, 0.1), (0.05, 0.05), (0.0, 0.0)]
    ]
    knots = [robot.configuration({"a": 0.0, "b": 0.0})]
    for v in velocities:
        knots.append(pin.integrate(robot.model, knots[-1], v * h))
    samples = path_samples(robot, knots, velocities, h, 0.2, 0.01)
    for q, t in samples:
        rel = (t - 0.2) / h
        i = min(len(velocities) - 1, max(0, int(rel + 1e-10)))
        fraction = min(1.0, max(0.0, rel - i))
        expected = pin.integrate(robot.model, knots[i], velocities[i] * fraction * h)
        np.testing.assert_allclose(q, expected, atol=1e-12)
    for a, b in zip(samples, samples[1:]):
        assert np.max(np.abs(pin.difference(robot.model, a[0], b[0]))) <= 0.01 + 1e-12
    for index in [1, 3, 6, 7]:
        assert any(np.allclose(q, knots[index]) and abs(t - (0.2 + index * h)) < 1e-12 for q, t in samples)
