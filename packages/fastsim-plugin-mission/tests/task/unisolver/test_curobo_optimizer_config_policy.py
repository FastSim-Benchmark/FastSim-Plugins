from __future__ import annotations

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import FakeV2MotionConfig, motion_bindings, robot_config, v2_motion_bindings
from .test_curobo_finetune_policy import _ensure


@pytest.mark.parametrize("sources", [None, ("trajopt/default.yml",), ["/tmp/custom.yaml", "trajopt/second.yml"]])
def test_optimizer_configs_accept_yaml_sequence_and_freeze_its_container(sources):
    config = CuroboConfig(robot_config=robot_config(), trajopt_optimizer_configs=sources)
    assert config.trajopt_optimizer_configs == (None if sources is None else tuple(sources))
    if isinstance(sources, list):
        sources.clear()
        assert config.trajopt_optimizer_configs == ("/tmp/custom.yaml", "trajopt/second.yml")


@pytest.mark.parametrize("sources", ["one.yml", True, 2, {}, {"one.yml"}, [1], [False], [Path("one.yml")]])
def test_optimizer_configs_reject_coercion_and_non_sequence_values(sources):
    with pytest.raises(TypeError, match="trajopt_optimizer_configs"):
        CuroboConfig(robot_config=robot_config(), trajopt_optimizer_configs=sources)


@pytest.mark.parametrize("sources", [[], (), [""], [" one.yml"], ["one.yml "], ["one.json"], ["bad\x00.yml"]])
def test_optimizer_configs_require_nonempty_unpadded_yaml_names(sources):
    with pytest.raises(ValueError, match="trajopt_optimizer_configs"):
        CuroboConfig(robot_config=robot_config(), trajopt_optimizer_configs=sources)


def test_default_optimizer_configs_omit_the_native_argument():
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"), motion_bindings_loader=v2_motion_bindings,
    )
    try:
        _ensure(backend)
        assert "trajopt_optimizer_configs" not in FakeV2MotionConfig.calls[-1]
    finally:
        backend.close()


def test_explicit_optimizer_configs_forward_once_without_changing_the_config():
    calls = []

    class Config:
        @staticmethod
        def create(*, trajopt_optimizer_configs=None, **kwargs):
            calls.append(tuple(trajopt_optimizer_configs))
            # Native may own or mutate its list; it must not mutate Mission's config.
            trajopt_optimizer_configs.clear()
            return SimpleNamespace(**kwargs)

    bindings = replace(v2_motion_bindings(), motion_planner_config_cls=Config)
    config = CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_optimizer_configs=("custom.yml",))
    backend = CuroboBackend(config, motion_bindings_loader=lambda: bindings)
    try:
        first = _ensure(backend)
        assert _ensure(backend) is first
        assert calls == [("custom.yml",)]
        assert config.trajopt_optimizer_configs == ("custom.yml",)
    finally:
        backend.close()


@pytest.mark.parametrize("legacy", [False, True])
def test_explicit_optimizer_configs_require_supported_native_factory(legacy):
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_optimizer_configs=("custom.yml",)),
        motion_bindings_loader=motion_bindings if legacy else v2_motion_bindings,
    )
    try:
        with pytest.raises(ConfigurationError, match="trajopt_optimizer_configs"):
            _ensure(backend)
        assert backend._motion is None
        assert FakeV2MotionConfig.calls == []
    finally:
        backend.close()


def test_native_optimizer_config_failure_is_not_retried_or_replaced_with_defaults():
    calls = []

    class Config:
        @staticmethod
        def create(*, trajopt_optimizer_configs=None, **kwargs):
            calls.append(trajopt_optimizer_configs)
            raise ValueError("optimizer configuration is invalid")

    bindings = replace(v2_motion_bindings(), motion_planner_config_cls=Config)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", trajopt_optimizer_configs=("custom.yml",)),
        motion_bindings_loader=lambda: bindings,
    )
    try:
        with pytest.raises(ValueError, match="optimizer configuration is invalid"):
            _ensure(backend)
        assert calls == [["custom.yml"]]
        assert backend._motion is None
    finally:
        backend.close()
