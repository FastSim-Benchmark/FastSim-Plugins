"""Per-motion position bounds select envelopes without replacing robot models."""
from copy import deepcopy

import pytest
from tests.solver.test_direct_robot_models import config, decode  # noqa: F401
from tests.solver.test_explicit_joint_profiles import assets, explicit  # noqa: F401

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints
from fastsim_plugin_mission.task.solver.constraints import resolve_solver_constraints


@pytest.mark.parametrize('backend', ['curobo', 'lula'])
@pytest.mark.parametrize('override', [{}, {'lock_joints': {'except': ['elbow']}},
                                     {'limits': {'velocity': {'elbow': .1}}}])
def test_numeric_overrides_preserve_authored_position_bounds(config, backend, override):  # noqa: F811
    spec = config['solvers']['carry']
    if backend == 'lula':
        spec['solver'] = {'schema': 'fastsim-solver/1', 'backend': backend}
    else:
        assert spec['solver']['backend'] == backend
    spec['motion']['position_bounds'] = {'elbow': [-.85, .85]}
    original = decode(config).solvers[0]
    changed = resolve_solver_constraints(original, MotionConstraints(override))
    assert changed.motion.position_bounds == original.motion.position_bounds == {'elbow': (-.85, .85)}
    assert changed.config is original.config
    positions = {'x': .3, 'y': -.2, 'yaw': .6, 'wrist_joint': 0.}
    captured = changed.motion.capture(positions)
    defaults = {name: (-10., 10.) for name in original.robot_model.joint_names}
    assert captured.intersect_position_bounds(defaults)['elbow'] == (-.85, .85)
    with pytest.raises(TypeError):
        changed.motion.position_bounds['elbow'] = (-1., 1.)


def test_position_modes_share_model_and_restore_bounds(config):  # noqa: F811
    ordinary = config['solvers']['carry']
    ordinary['motion']['position_bounds'] = {'elbow': [-.85, .85]}
    config['solvers']['recovery'] = deepcopy(ordinary)
    config['solvers']['recovery']['motion']['position_bounds'] = {'elbow': [-.9, .9]}
    config['solvers']['default'] = deepcopy(ordinary)
    del config['solvers']['default']['motion']['position_bounds']
    normal, recovery, default = decode(config).solvers
    assert normal.config == recovery.config == default.config
    assert normal.robot_key == recovery.robot_key == default.robot_key
    positions = {'x': .3, 'y': -.2, 'yaw': .6}
    a, b, c = [spec.motion.capture(positions) for spec in (normal, recovery, default)]
    assert a.position_bounds == {'elbow': (-.85, .85)}
    assert b.position_bounds == {'elbow': (-.9, .9)}
    assert c.position_bounds == {}
    assert a.held_positions == b.held_positions == positions
    assert a.velocity_limits == b.velocity_limits


@pytest.mark.parametrize('interval', [[1., -1.], [float('nan'), 1.], [0., float('inf')],
                                     [True, 1.], [0.], '90%', [-100., 100.]])
def test_invalid_position_bounds_fail_before_creation(config, interval):  # noqa: F811
    config['solvers']['carry']['motion']['position_bounds'] = {'elbow': interval}
    with pytest.raises(ConfigurationError):
        decode(config)


def test_unknown_position_joint_and_qp_rejected(config):  # noqa: F811
    motion = config['solvers']['carry']['motion']
    motion['position_bounds'] = {'unknown': [-.5, .5]}
    with pytest.raises(ConfigurationError, match='unknown robot joint'):
        decode(config)
    motion['position_bounds'] = {'elbow': [-.5, .5]}
    config['solvers']['carry']['solver'] = {'schema': 'fastsim-solver/1', 'backend': 'wholebody_qp'}
    with pytest.raises(ConfigurationError, match='requires curobo or lula'):
        decode(config)
