"""Native QP exit refuses inward motion, blocked paths and incomplete separation."""
from dataclasses import replace

import numpy as np
import pytest
from tests.task.test_bounded_frame_plan import factory as _factory
from tests.task.test_bounded_frame_plan import pose

from fastsim_plugin_mission.task.motions.contact_exit_plan import build_contact_exit_plan

coal = pytest.importorskip('coal')
Obstacle = pytest.importorskip('fastsim_wholebody_qp').Obstacle
factory = _factory


def context(factory):
    backend, numerical = factory()
    button = Obstacle('button', coal.Sphere(.01), pose(.019), allowed_frames=frozenset({'tool_a'}))
    robot = backend._robot
    limits = {q: {n: .5 for n in robot.independent} for q in ['velocity', 'acceleration', 'jerk']}
    return backend, numerical, robot, button, limits


def test_complete_outward_qp_plan_and_timing(factory):
    backend, numerical, robot, button, limits = context(factory)
    result = build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', pose(-.02),
                                     (button,), ('button',), ('tool_a',), {}, limits)
    assert result.rollout.success and result.rollout.completed_segments == 10
    assert result.timed.sample_count > 0 and not result.timed.complete
    robot.update(result.timed.configurations[-1])
    error = np.linalg.norm(robot.pose('tool_a').translation-np.array([-.02,0.,0.]))
    assert error <= backend.config.alignment_tolerance_m
    robot.update(robot.q0)
    np.testing.assert_allclose(robot.pose('tool_a').translation, [0.,0.,0.])


@pytest.mark.parametrize('goal', [pose(0.), pose(-.101), pose(-.02, z=.2)])
def test_invalid_distance_refused(factory, goal):
    backend, numerical, robot, button, limits = context(factory)
    with pytest.raises(ValueError, match='translation'):
        build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', goal,
                                (button,), ('button',), ('tool_a',), {}, limits)


def test_inward_qp_motion_rejected_without_executable_prefix(factory):
    backend, numerical, robot, button, limits = context(factory)
    with pytest.raises(ValueError, match='QP path rejected'):
        build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', pose(.01),
                                (button,), ('button',), ('tool_a',), {}, limits)
    np.testing.assert_allclose(robot.pose('tool_a').translation, [0.,0.,0.])


def test_too_short_exit_cannot_pass_on_pose_tolerance_alone(factory):
    backend, numerical, robot, button, limits = context(factory)
    with pytest.raises(ValueError, match='did not clear'):
        build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', pose(-.001),
                                (button,), ('button',), ('tool_a',), {}, limits)


def test_unrelated_collision_is_not_hidden_by_contact_permission(factory):
    backend, numerical, robot, button, limits = context(factory)
    blocked = replace(button, name='unrelated', allowed_frames=frozenset())
    with pytest.raises(ValueError, match='undeclared'):
        build_contact_exit_plan(robot, numerical, backend.config, robot.q0, 'tool_a', pose(-.02),
                                (button,blocked), ('button',), ('tool_a',), {}, limits)


def test_complete_native_plan_separates_two_explicit_geometries(factory):
    backend, numerical, robot, button, limits = context(factory)
    body = replace(button, name='body')
    result = build_contact_exit_plan(
        robot,numerical,backend.config,robot.q0,'tool_a',pose(-.02),
        (button,body),('button','body'),('tool_a',),{},limits,
        contact_bindings=(('button',('tool_a',)),('body',('tool_a',))))
    assert result.rollout.success and len(result.geometry.contacts)==2
    assert result.geometry.start_guard(robot.q0).all_contacts_clear is False


def test_declaring_two_geometries_does_not_exempt_a_third(factory):
    backend, numerical, robot, button, limits = context(factory)
    body, other = replace(button,name='body'), replace(button,name='undeclared',allowed_frames=frozenset())
    with pytest.raises(ValueError,match='undeclared'):
        build_contact_exit_plan(
            robot,numerical,backend.config,robot.q0,'tool_a',pose(-.02),
            (button,body,other),('button','body'),('tool_a',),{},limits,
            contact_bindings=(('button',('tool_a',)),('body',('tool_a',))))
