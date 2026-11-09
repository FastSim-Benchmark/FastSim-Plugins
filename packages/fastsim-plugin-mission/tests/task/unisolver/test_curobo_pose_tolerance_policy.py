from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import FakeV2MotionConfig, motion_bindings, robot_config, v2_motion_bindings
from .test_curobo_finetune_policy import _ensure


@pytest.mark.parametrize('field', ['position_tolerance', 'orientation_tolerance'])
@pytest.mark.parametrize('value', [0, -1, float('nan'), float('inf'), True, '0.001'])
def test_invalid_pose_tolerance_is_rejected(field, value):
    with pytest.raises((TypeError, ValueError), match=field):
        CuroboConfig(robot_config=robot_config(), **{field: value})


def test_default_pose_tolerances_preserve_native_defaults():
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(CuroboConfig(robot_config=robot_config(), device='cpu'),
                            motion_bindings_loader=v2_motion_bindings)
    try:
        _ensure(backend)
        assert not {'position_tolerance', 'orientation_tolerance'} & FakeV2MotionConfig.calls[-1].keys()
    finally:
        backend.close()


def test_explicit_pose_tolerances_reach_resident_planner_unchanged():
    calls = []

    class Config:
        @staticmethod
        def create(*, position_tolerance=None, orientation_tolerance=None, **kwargs):
            calls.append((position_tolerance, orientation_tolerance))
            return SimpleNamespace(**kwargs)

    bindings = replace(v2_motion_bindings(), motion_planner_config_cls=Config)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device='cpu',
                     position_tolerance=.0005, orientation_tolerance=.005),
        motion_bindings_loader=lambda: bindings,
    )
    try:
        first = _ensure(backend)
        assert _ensure(backend) is first
        assert calls == [(.0005, .005)]
    finally:
        backend.close()


@pytest.mark.parametrize('loader', [v2_motion_bindings, motion_bindings])
@pytest.mark.parametrize('field', ['position_tolerance', 'orientation_tolerance'])
def test_explicit_tolerance_cannot_be_silently_ignored(loader, field):
    backend = CuroboBackend(CuroboConfig(robot_config=robot_config(), device='cpu', **{field: .001}),
                            motion_bindings_loader=loader)
    try:
        with pytest.raises(ConfigurationError, match=field):
            _ensure(backend)
        assert backend._motion is None
    finally:
        backend.close()
