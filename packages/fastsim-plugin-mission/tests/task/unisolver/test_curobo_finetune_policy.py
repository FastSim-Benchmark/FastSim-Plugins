from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, FrameId, RobotRootState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import FakeV2MotionConfig, motion_bindings, robot_config, v2_motion_bindings


@pytest.mark.parametrize("attempts", [None, 0, 1, 8])
def test_finetune_policy_accepts_none_or_nonnegative_integers(attempts):
    config = CuroboConfig(robot_config=robot_config(), trajopt_finetune_attempts=attempts)
    assert config.trajopt_finetune_attempts == attempts


@pytest.mark.parametrize("value", [True, False, 0.0, 1.5, "0", []])
def test_finetune_policy_rejects_coercion(value):
    with pytest.raises(TypeError, match="trajopt_finetune_attempts"):
        CuroboConfig(robot_config=robot_config(), trajopt_finetune_attempts=value)


def test_finetune_policy_rejects_negative_values():
    with pytest.raises(ValueError, match="non-negative"):
        CuroboConfig(robot_config=robot_config(), trajopt_finetune_attempts=-1)


def _ensure(backend):
    return backend._ensure_motion(
        None, RobotRootState.identity("robot", FrameId.world()), CollisionPolicy(),
    )[1]


def test_default_policy_omits_argument_for_existing_v2_api():
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"), motion_bindings_loader=v2_motion_bindings,
    )
    try:
        _ensure(backend)
        assert "trajopt_finetune_attempts" not in FakeV2MotionConfig.calls[-1]
    finally:
        backend.close()


@pytest.mark.parametrize("attempts", [0, 1, 8])
def test_explicit_policy_is_passed_once_to_resident_v2_planner(attempts):
    calls = []

    class Config:
        @staticmethod
        def create(*, trajopt_finetune_attempts=None, **kwargs):
            calls.append(trajopt_finetune_attempts)
            return SimpleNamespace(**kwargs, trajopt_finetune_attempts=trajopt_finetune_attempts)

    bindings = replace(v2_motion_bindings(), motion_planner_config_cls=Config)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_finetune_attempts=attempts),
        motion_bindings_loader=lambda: bindings,
    )
    try:
        first = _ensure(backend)
        assert _ensure(backend) is first
        assert calls == [attempts]
    finally:
        backend.close()


def test_explicit_policy_requires_declared_native_support_even_with_kwargs():
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_finetune_attempts=0),
        motion_bindings_loader=v2_motion_bindings,
    )
    try:
        with pytest.raises(ConfigurationError, match=r"MotionPlannerCfg\.create support"):
            _ensure(backend)
        assert FakeV2MotionConfig.calls == []
        assert backend._motion is None
    finally:
        backend.close()


@pytest.mark.parametrize("attempts", [0, 1])
def test_explicit_policy_is_rejected_for_legacy_motion_gen(attempts):
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_finetune_attempts=attempts),
        motion_bindings_loader=motion_bindings,
    )
    try:
        with pytest.raises(ConfigurationError, match="unsupported by legacy cuRobo MotionGen"):
            _ensure(backend)
        assert backend._motion is None
    finally:
        backend.close()
