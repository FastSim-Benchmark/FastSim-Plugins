"""Prepared capture data must preserve every native sampled rejection gate."""
from dataclasses import replace
from types import SimpleNamespace

import coal
import numpy as np
import pinocchio as pin
import pytest
from fastsim_wholebody_qp import Obstacle, RobotModel

from fastsim_plugin_mission._continuation_geometry import SampleValidationContext, validate_samples
from fastsim_plugin_mission.task.motions.bounded_frame_plan import BoundedFramePlanner
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


@pytest.fixture
def planner(tmp_path):
    path = tmp_path / "slide.urdf"
    path.write_text('''<robot name="slide"><link name="base"/><link name="tool">
      <collision><geometry><sphere radius="0.05"/></geometry></collision></link>
      <joint name="slide" type="prismatic"><parent link="base"/><child link="tool"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="1" velocity="1"/>
      </joint></robot>''')
    robot = RobotModel(str(path), "tool")
    return BoundedFramePlanner(robot, SimpleNamespace(), WholeBodyQPConfig(str(path), "tool"))


def pose(x):
    return pin.SE3(np.eye(3), np.array([x, 0., 0.]))


@pytest.mark.parametrize("allowed", [False, True])
def test_pose_overrides_match_rebuilt_obstacles_and_do_not_leak(planner, allowed):
    door = Obstacle("door", coal.Box(.1, .1, .1), pose(2.),
                    allowed_frames={"tool"} if allowed else ())
    static = Obstacle("wall", coal.Box(.1, .1, .1), pose(3.))
    context = SampleValidationContext(planner, (door, static))
    q = planner.robot.configuration({"slide": 0.})
    for x in [2., .05, .4, .05, 2.]:
        rebuilt = (replace(door, pose=pose(x)), static)
        expected = validate_samples(planner, [(q, 0.)], rebuilt, {})
        actual = context.validate([(q, 0.)], {}, pose_updates={0: pose(x)})
        assert actual == expected
        assert actual[0] == (None if allowed or x >= .4 else "scene_collision")
    assert context.validate([(q, 0.)], {})[0] is None
    np.testing.assert_array_equal(door.pose.translation, [2., 0., 0.])


def test_velocity_and_new_capture_are_respected(planner):
    q = planner.robot.configuration({"slide": 0.})
    moving = Obstacle("moving", coal.Box(.1, .1, .1), pose(1.),
                      linear_velocity=np.array([-1., 0., 0.]))
    context = SampleValidationContext(planner, (moving,))
    assert context.validate([(q, 0.), (q, 1.)], {})[0] == "scene_collision"
    new = SampleValidationContext(planner, (replace(moving, pose=pose(3.)),))
    assert new.validate([(q, 1.)], {})[0] is None


def test_invalid_pose_hold_and_joint_limit_are_rejected(planner):
    obstacle = Obstacle("door", coal.Box(.1, .1, .1), pose(2.))
    context = SampleValidationContext(planner, (obstacle,))
    q = planner.robot.configuration({"slide": 0.})
    invalid = pose(2.)
    invalid.rotation = np.eye(3) * 2
    with pytest.raises(ValueError, match="rigid transform"):
        context.validate([(q, 0.)], {}, pose_updates={0: invalid})
    assert context.validate([(q, 0.)], {"slide": .1})[0] == "held_position_mismatch"
    q_bad = planner.robot.configuration({"slide": 2.})
    assert context.validate([(q_bad, 0.)], {})[0] is not None


def test_every_intermediate_robot_sample_is_checked(planner):
    obstacle = Obstacle("middle", coal.Box(.1, .1, .1), pose(0.))
    context = SampleValidationContext(planner, (obstacle,))
    samples = [(planner.robot.configuration({"slide": x}), 0.) for x in [-.5, 0., .5]]
    assert context.validate([samples[0], samples[-1]], {})[0] is None
    assert context.validate(samples, {})[0] == "scene_collision"
