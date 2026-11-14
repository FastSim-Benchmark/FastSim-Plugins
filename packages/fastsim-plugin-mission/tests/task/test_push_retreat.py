"""Push completion waits for measured contact exit without relaxing collision checks."""
from dataclasses import replace

import pytest
from tests.task.test_push_terminal_contact import closing_push as _closing_push
from tests.task.test_revolute_door_motion import document, secondary_document

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.door_execution_mode import door_execution_config
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

closing_push = _closing_push


def motion(distance=0.02, mode="push"):
    data = document()
    data['contact']['mode'] = mode
    data['push_retreat_distance_m'] = distance
    return decode_motion(data, '$')


@pytest.mark.parametrize('distance', [0., .02, .1])
def test_distance_roundtrip(distance):
    value = motion(distance)
    encoded = encode_motion(value)
    assert ('push_retreat_distance_m' in encoded) == bool(distance)
    assert decode_motion(encoded, '$') == value


@pytest.mark.parametrize('distance', [True, None, '0.02', -.001, .101, float('inf'), float('nan')])
def test_bad_distance_rejected(distance):
    with pytest.raises(ConfigurationError):
        motion(distance)


def test_grasp_rejected():
    with pytest.raises(ConfigurationError, match='single push'):
        motion(mode='grasp')


@pytest.mark.parametrize('handoff', [False, True])
def test_secondary_and_handoff_rejected(handoff):
    data = encode_motion(motion())
    data['secondary_ee'] = secondary_document()
    if handoff:
        data['handoff'] = {
            'pull_effector': 'right_tip', 'push_effector': 'left_tip', 'push_geometry': 'panel',
        }
    with pytest.raises(ConfigurationError, match='single push'):
        decode_motion(data, '$')


@pytest.mark.parametrize('settings', [
    {'full_trajectory_duration_s': 20.}, {'pipelined_execution': True},
])
def test_nonincremental_solver_refused(settings):
    config = WholeBodyQPConfig('robot.urdf', 'right', **settings)
    with pytest.raises(ValueError, match='incremental'):
        door_execution_config(config, motion())


def test_explicit_incremental_and_external_release():
    config = WholeBodyQPConfig('robot.urdf', 'right', full_trajectory_duration_s=20.)
    value = replace(motion(), execution_mode='incremental')
    assert door_execution_config(config, value).full_trajectory_duration_s == 0
    with pytest.raises(ValueError, match='external release'):
        door_execution_config(config, value, external_release=True)


def test_goal_angle_requires_measured_retreat(closing_push):
    execution, observed = closing_push
    execution.motion = replace(execution.motion, push_retreat_distance_m=.02)
    terminal = replace(observed, timestamp=.1, measured_angle=0.)
    command = execution.step(terminal)
    assert not command.done
    assert command.positions['x'] < 0
    assert execution.diagnostics['push_retreat']['position_error_m'] == pytest.approx(.02)
    assert not execution.step(replace(terminal, timestamp=.2)).done
    measured = replace(terminal, timestamp=.3, positions={'x': -.02, 'y': 0.})
    assert execution.step(measured).done
    assert execution.diagnostics['push_retreat']['complete']


def test_retreat_rejects_reopened_door(closing_push):
    execution, observed = closing_push
    execution.motion = replace(execution.motion, push_retreat_distance_m=.02)
    assert not execution.step(replace(observed, timestamp=.1, measured_angle=0.)).done
    with pytest.raises(RuntimeError, match='door moved outside'):
        execution.step(replace(observed, timestamp=.2, measured_angle=-.02))


def test_retreat_preserves_penetration_guard(closing_push):
    execution, observed = closing_push
    execution.motion = replace(execution.motion, push_retreat_distance_m=.02)
    assert not execution.step(replace(observed, timestamp=.1, measured_angle=0.)).done
    with pytest.raises(RuntimeError, match='penetration tolerance'):
        execution.step(replace(observed, timestamp=.2, measured_angle=0., positions={'x': .01, 'y': 0.}))


def test_retreat_rejects_stale_observation(closing_push):
    execution, observed = closing_push
    execution.motion = replace(execution.motion, push_retreat_distance_m=.02)
    terminal = replace(observed, timestamp=.1, measured_angle=0.)
    assert not execution.step(terminal).done
    with pytest.raises(ValueError, match=r'fresh|timestamp|increasing'):
        execution.step(terminal)


def test_retreat_world_target_is_frozen_and_requires_orientation():
    import numpy as np
    import pinocchio as pin

    from fastsim_plugin_mission.task.motions.push_retreat import PushRetreat

    original = pin.SE3(pin.AngleAxis(.5, np.array([0., 0., 1.])).matrix(), np.array([1., 2., 3.]))
    retreat = PushRetreat(original, np.array([0., 1., 0.]), .02)
    assert np.allclose(retreat.world_goal.translation, [1., 1.98, 3.])
    assert np.allclose(original.translation, [1., 2., 3.])
    measured = retreat.world_goal.copy()
    measured.rotation = np.eye(3)
    assert not retreat.reached(measured, position_tolerance=.002, rotation_tolerance=.01)
    assert retreat.reached(retreat.world_goal.copy(), position_tolerance=.002, rotation_tolerance=.01)
    original.translation[:] = 0.
    assert np.allclose(retreat.world_goal.translation, [1., 1.98, 3.])
