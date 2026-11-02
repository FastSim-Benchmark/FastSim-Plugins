"""Translation-only mobile Lula preserves physical bounds and captured yaw."""
import math
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.captured_limits import captured_lula_limits
from fastsim_plugin_mission.plugin import MissionPlugin, PluginContractError
from fastsim_plugin_mission.task.unisolver import FrameId, JointState, JointTrajectory
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration


def test_nonzero_base_translation_and_yaw_round_trip():
    state = JointState('robot', FrameId.world(), ('x', 'y', 'yaw', 'arm'),
                       (8., -7., 1.3, .4), velocity=(.2, -.3, 0., .1))
    local, anchor = MissionPlugin._translate_lula_carrier_state(state, ('x', 'y', 'yaw'), ('yaw',))
    assert local.position == (0., 0., 1.3, .4)
    assert local.velocity == state.velocity
    path = JointTrajectory(FrameId.world(), state.joint_names,
                           (local.position, (.2, -.1, 1.3, .5)), dt=.1)
    physical = MissionPlugin._restore_planar_base_trajectory(path, anchor)
    assert physical.position[0] == state.position
    assert physical.position[1] == pytest.approx((8.2, -7.1, 1.3, .5))
    assert state.position == (8., -7., 1.3, .4)


def test_translated_limits_intersect_physical_box_without_rotating_it():
    target = SimpleNamespace(joint_ids=('x', 'y', 'yaw', 'arm'), positions=(9.8, -9.7, 1.3, .4),
                             position_units=('m', 'm', 'rad', 'rad'),
                             lower_limits=(-10., -10., -3.14, -1.), upper_limits=(10., 10., 3.14, 1.))
    motion = MotionConfiguration(held_positions={'yaw': 1.3}, position_bounds={'arm': (-.9, .9)})
    result = captured_lula_limits(motion, target, dict(zip(target.joint_ids, target.position_units, strict=True)),
                                  ('x', 'y', 'yaw'), translation_anchor=(9.8, -9.7, 0.))
    effective = result.intersect_position_bounds({'x': (-1.5, 1.5), 'y': (-1.5, 1.5),
                                                   'yaw': (-3.14, 3.14), 'arm': (-1., 1.)})
    assert effective['x'] == pytest.approx((-1.5, .2))
    assert effective['y'] == pytest.approx((-.3, 1.5))
    assert effective['arm'] == (-.9, .9)
    assert result.held_positions == {'yaw': 1.3}


@pytest.mark.parametrize('locks', [(), ('x', 'yaw'), ('x', 'y'), ('x', 'y', 'yaw')])
def test_mobile_lula_rejects_free_yaw_or_partial_xy(locks):
    state = JointState('robot', FrameId.world(), ('x', 'y', 'yaw'), (8., -7., 1.3))
    with pytest.raises(PluginContractError, match='XY active and yaw held'):
        MissionPlugin._translate_lula_carrier_state(state, state.joint_names, locks)


def test_rotated_origin_cannot_silently_drop_coupled_limits():
    target = SimpleNamespace(joint_ids=('x', 'y', 'yaw'))
    with pytest.raises(ValueError, match='finite XY origin'):
        captured_lula_limits(MotionConfiguration(held_positions={'yaw': 1.3}), target, {},
                             ('x', 'y', 'yaw'), translation_anchor=(8., -7., 1.3))


@pytest.mark.parametrize('yaw', [-5.295729160308838, 5.295729160308838, -math.pi, math.pi])
def test_held_yaw_winding_preserves_physical_pose_and_bounds(yaw):
    state = JointState('robot', FrameId.world(), ('x', 'y', 'yaw', 'arm'),
                       (8., -7., yaw, .4), velocity=(.2, -.3, 0., .1))
    local, anchor = MissionPlugin._translate_lula_carrier_state(state, ('x', 'y', 'yaw'), ('yaw',))
    assert -math.pi <= local.position[2] <= math.pi
    assert local.velocity == state.velocity
    target = SimpleNamespace(joint_ids=state.joint_names, positions=state.position,
                             position_units=('m', 'm', 'rad', 'rad'),
                             lower_limits=(-10., -10., -math.tau, -1.),
                             upper_limits=(10., 10., math.tau, 1.))
    motion = MotionConfiguration(held_positions={'yaw': local.position[2]})
    configured = captured_lula_limits(motion, target, dict(zip(target.joint_ids, target.position_units, strict=True)),
                                      ('x', 'y', 'yaw'), translation_anchor=anchor)
    assert configured.position_bounds['yaw'] == pytest.approx((-math.tau-anchor[2], math.tau-anchor[2]))
    path = JointTrajectory(FrameId.world(), state.joint_names,
                           (local.position, (.2, -.1, local.position[2], .5)), dt=.1)
    physical = MissionPlugin._restore_planar_base_trajectory(path, anchor)
    assert physical.position[0] == pytest.approx(state.position, abs=1e-12)
    assert physical.position[1] == pytest.approx((8.2, -7.1, yaw, .5), abs=1e-12)
    target.positions = (8., -7., -math.tau-.1, .4)
    with pytest.raises(ValueError, match='exceeds physical position bounds'):
        captured_lula_limits(motion, target, dict(zip(target.joint_ids, target.position_units, strict=True)),
                             ('x', 'y', 'yaw'), translation_anchor=anchor)
