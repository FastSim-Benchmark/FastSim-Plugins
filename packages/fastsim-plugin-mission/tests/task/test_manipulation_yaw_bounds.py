import math

import pytest

from fastsim_plugin_mission.task.planar import PlanarMapping
from fastsim_plugin_mission.task.planar_bounds import local_yaw_bounds, validate_yaw_path
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration


@pytest.mark.parametrize('anchor', [-5.8, 0.0, 5.8])
def test_rebased_interval_restores_physical_limits(anchor):
    physical = (-2 * math.pi, 2 * math.pi)
    local = local_yaw_bounds(*physical, anchor)
    mapped = [PlanarMapping((0, 0, anchor)).to_parent((0, 0, v))[2] for v in local]
    assert mapped == pytest.approx(physical)
    validate_yaw_path(mapped, physical)


def test_rejects_recorded_overshoot_and_interior_overshoot():
    with pytest.raises(ValueError, match='exceeds bounds'):
        validate_yaw_path([5.8, 7.166199803, 6.0], (-2 * math.pi, 2 * math.pi))


def test_bounds_intersect_and_empty_configuration_restores_defaults():
    defaults = {'yaw': (-6.0, 6.0), 'arm': (-1.0, 1.0)}
    config = MotionConfiguration(position_bounds={'yaw': (-11.0, 1.0)})
    assert config.intersect_position_bounds(defaults) == {'yaw': (-6.0, 1.0), 'arm': (-1.0, 1.0)}
    assert MotionConfiguration().intersect_position_bounds(defaults) == defaults
    assert defaults['yaw'] == (-6.0, 6.0)


@pytest.mark.parametrize('bounds', [(2, 1), (float('nan'), 1), (0, float('inf')), (False, 1), (0,)])
def test_invalid_bounds_rejected(bounds):
    with pytest.raises(ValueError):
        MotionConfiguration(position_bounds={'yaw': bounds})


def test_empty_intersection_unknown_joint_and_invalid_hold_rejected():
    defaults = {'yaw': (-6.0, 6.0)}
    for config in [MotionConfiguration(position_bounds={'yaw': (7, 8)}),
                   MotionConfiguration(position_bounds={'missing': (0, 1)}),
                   MotionConfiguration(position_bounds={'yaw': (0, 1)}, held_positions={'yaw': 2})]:
        with pytest.raises(ValueError):
            config.intersect_position_bounds(defaults)


def test_bounds_are_immutable_and_allow_closed_singleton():
    supplied = {'yaw': [0, 0]}
    config = MotionConfiguration(position_bounds=supplied, held_positions={'yaw': 0})
    supplied['yaw'][0] = -1
    assert config.intersect_position_bounds({'yaw': (-1, 1)}) == {'yaw': (0, 0)}
    with pytest.raises(TypeError):
        config.position_bounds['yaw'] = (-1, 1)


def test_native_precision_never_expands_requested_interval():
    torch = pytest.importorskip('torch')
    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import _set_inward_position_bounds

    bounds = {'yaw': (-2*math.pi, 2*math.pi), 'arm': (0.1, 0.2)}
    position = torch.zeros((2, 2), dtype=torch.float32)
    _set_inward_position_bounds(position, tuple(bounds), bounds)
    for i, (lower, upper) in enumerate(bounds.values()):
        assert lower <= float(position[0, i]) <= float(position[1, i]) <= upper
    with pytest.raises(ValueError, match='no representable interval'):
        _set_inward_position_bounds(position[:, :1], ('yaw',), {'yaw': (0.1, 0.1)})


def test_measured_hold_tolerance_preserves_state_and_active_bounds():
    defaults = {'slider': (-0.02, 0.0), 'yaw': (-6.0, 6.0)}
    measured = 9.294326446251944e-6
    config = MotionConfiguration(held_positions={'slider': measured},
                                 held_position_tolerances={'slider': 1e-5})
    assert config.intersect_position_bounds(defaults) == defaults
    assert config.held_positions['slider'] == measured
    assert MotionConfiguration().intersect_position_bounds(defaults) == defaults
    with pytest.raises(ValueError, match='held position exceeds'):
        MotionConfiguration(held_positions={'slider': measured}).intersect_position_bounds(defaults)
    with pytest.raises(ValueError, match='held position exceeds'):
        MotionConfiguration(held_positions={'slider': 2e-5},
                            held_position_tolerances={'slider': 1e-5}).intersect_position_bounds(defaults)
    with pytest.raises(ValueError, match='held position exceeds'):
        MotionConfiguration(held_positions={'slider': measured}, position_bounds={'slider': (-0.01, 0)},
                            held_position_tolerances={'slider': 1e-5}).intersect_position_bounds(defaults)


@pytest.mark.parametrize('value', [-1, float('nan'), float('inf'), True])
def test_invalid_measurement_tolerance_rejected(value):
    with pytest.raises(ValueError, match='held_position_tolerances'):
        MotionConfiguration(held_positions={'slider': 0}, held_position_tolerances={'slider': value})


def test_active_joint_cannot_receive_measurement_tolerance():
    with pytest.raises(ValueError, match='held_position_tolerances'):
        MotionConfiguration(held_position_tolerances={'yaw': 0.001})
