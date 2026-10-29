from __future__ import annotations

import ast
import importlib.util
from dataclasses import dataclass, replace
from pathlib import Path
from types import SimpleNamespace
from typing import ClassVar

import pytest
import torch
from tests.solver.test_direct_robot_models import assets, config, explicit  # noqa: F401

from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.profiles import resident_config
from fastsim_plugin_mission.task.unisolver.backends.curobo.trajectory_time import trajectory_time_config
from fastsim_plugin_mission.task.unisolver.core import CollisionPolicy, FrameId, RobotRootState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

from .test_curobo_backend import FakeV2MotionConfig, motion_bindings, robot_config, v2_motion_bindings


@dataclass(frozen=True)
class TrajOpt:
    minimum_trajectory_dt: float = 0.002
    maximum_trajectory_dt: float = 0.2
    interpolation_dt: float = 0.0167
    interpolation_buffer_size: int = 1000
    core_cfg: object = None


@dataclass(frozen=True)
class Planner:
    trajopt_solver_config: object
    other: object = None
    calls: ClassVar[list[object]] = []

    @staticmethod
    def create(**kwargs):
        result = Planner(native_trajopt(), kwargs)
        Planner.calls.append(result)
        return result


def native_trajopt(**kwargs):
    core = SimpleNamespace(metrics_rollout_config=SimpleNamespace(
        transition_model_cfg=SimpleNamespace(horizon=81)))
    return replace(TrajOpt(core_cfg=core), **kwargs)


def ensure(backend):
    return backend._ensure_motion(
        None, RobotRootState.identity("robot", FrameId.world()), CollisionPolicy(),
    )[1]


@pytest.mark.parametrize("value", [None, 0.002, 0.2, 0.4, 1])
def test_configuration_accepts_optional_finite_positive_number(value):
    value_config = CuroboConfig(robot_config=robot_config(), maximum_trajectory_dt=value)
    assert value_config.maximum_trajectory_dt == value


def test_new_optional_field_preserves_existing_positional_constructor_arguments():
    value_config = CuroboConfig(robot_config(), "cpu", 0.02, 0.03)
    assert value_config.interpolation_dt == 0.02
    assert value_config.collision_activation_distance == 0.03
    assert value_config.maximum_trajectory_dt is None


def test_public_solver_asset_codec_and_real_plugin_factory_preserve_the_setting(config):  # noqa: F811
    from tests.plugin.test_fastsim_contract import _binding

    from fastsim_plugin_mission.factory import plugin_factory

    config["solvers"]["carry"]["solver"]["config"]["maximum_trajectory_dt"] = 0.4
    plugin = plugin_factory().create(_binding(config=config))
    assert plugin.solver_configuration.solvers[0].config.maximum_trajectory_dt == 0.4


def test_shipped_catalog_schema_admits_new_solver_asset_field_in_a_public_run(tmp_path, config):  # noqa: F811
    from fastsim.config import load_project
    from fastsim.plan import thaw
    from tests.plugin.test_evaluation_manifest_admission import _project

    config["solvers"]["carry"]["solver"]["config"]["maximum_trajectory_dt"] = 0.4
    path, _ = _project(tmp_path, manifest_name="mission.yaml",
                       config={"blueprint": {"control_enabled": False}, **config})
    compiled = load_project(path).compiler().compile_file(path)
    plugin = thaw(compiled.execution_plan.plugins)["mission"]
    assert plugin["config"]["solvers"]["carry"]["solver"]["config"]["maximum_trajectory_dt"] == 0.4


@pytest.mark.parametrize("value", [True, False, "0.4", [], {}, object()])
def test_configuration_rejects_type_coercion(value):
    with pytest.raises(TypeError, match="maximum_trajectory_dt"):
        CuroboConfig(robot_config=robot_config(), maximum_trajectory_dt=value)


@pytest.mark.parametrize("value", [0, -0.2, float("inf"), float("-inf"), float("nan"), 10 ** 1000])
def test_configuration_rejects_nonpositive_or_nonfinite_number(value):
    with pytest.raises(ValueError, match="maximum_trajectory_dt"):
        CuroboConfig(robot_config=robot_config(), maximum_trajectory_dt=value)


def test_default_is_identity_even_for_unsupported_native_configuration():
    sentinel = object()
    assert trajectory_time_config(sentinel, None) is sentinel
    FakeV2MotionConfig.calls.clear()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"), motion_bindings_loader=v2_motion_bindings,
    )
    try:
        ensure(backend)
        assert "maximum_trajectory_dt" not in FakeV2MotionConfig.calls[-1]
    finally:
        backend.close()


def test_explicit_setting_is_applied_before_one_resident_solver_construction():
    Planner.calls.clear()
    bindings = replace(v2_motion_bindings(), motion_planner_config_cls=Planner)
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", maximum_trajectory_dt=0.4),
        motion_bindings_loader=lambda: bindings,
    )
    try:
        first = ensure(backend)
        assert ensure(backend) is first
        assert len(Planner.calls) == 1
        original = Planner.calls[0]
        applied = first.config
        assert applied is not original
        assert original.trajopt_solver_config.maximum_trajectory_dt == 0.2
        assert original.trajopt_solver_config.interpolation_buffer_size == 1000
        assert applied.trajopt_solver_config.maximum_trajectory_dt == 0.4
        assert applied.trajopt_solver_config.interpolation_buffer_size == 1999
        assert applied.trajopt_solver_config.core_cfg is original.trajopt_solver_config.core_cfg
        assert applied.other is original.other
    finally:
        backend.close()


@pytest.mark.parametrize("legacy", [False, True])
def test_unsupported_native_api_rejects_explicit_setting_without_a_solver(legacy):
    bindings = motion_bindings() if legacy else v2_motion_bindings()
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu", maximum_trajectory_dt=0.4),
        motion_bindings_loader=lambda: bindings,
    )
    try:
        with pytest.raises(ConfigurationError, match="maximum_trajectory_dt"):
            ensure(backend)
        assert backend._motion is None
    finally:
        backend.close()


def test_native_minimum_equality_is_allowed_but_lower_ceiling_is_rejected():
    native = Planner(native_trajopt())
    assert trajectory_time_config(native, 0.002).trajopt_solver_config.maximum_trajectory_dt == 0.002
    with pytest.raises(ConfigurationError, match="at least native minimum"):
        trajectory_time_config(native, 0.0019)


def test_capacity_uses_the_actual_native_interpolation_interval():
    native = Planner(native_trajopt(interpolation_dt=1 / 60))
    changed = trajectory_time_config(native, 0.4)
    assert changed.trajopt_solver_config.interpolation_buffer_size == 2002
    assert changed.trajopt_solver_config.interpolation_dt == 1 / 60


def test_one_resident_planner_cannot_mix_different_time_step_ceilings():
    first = CuroboConfig(robot_config=robot_config(), device="cpu")
    with pytest.raises(ValueError, match="profiles cannot change maximum_trajectory_dt"):
        resident_config((first, replace(first, maximum_trajectory_dt=0.4)))


def test_exact_10000_waypoint_capacity_boundary_is_accepted_and_excess_is_rejected():
    trajopt = native_trajopt(interpolation_dt=1.0)
    trajopt.core_cfg.metrics_rollout_config.transition_model_cfg.horizon = 2
    result = trajectory_time_config(Planner(trajopt), 9997.0)
    assert result.trajopt_solver_config.interpolation_buffer_size == 10000
    with pytest.raises(ConfigurationError, match="10000-waypoint"):
        trajectory_time_config(Planner(trajopt), 9997.01)


@pytest.mark.parametrize("value", [0, -1, float("inf"), float("nan"), True, "0.002"])
def test_actual_native_minimum_and_interpolation_interval_are_checked(value):
    for field in ("minimum_trajectory_dt", "interpolation_dt"):
        with pytest.raises(ConfigurationError, match=field):
            trajectory_time_config(Planner(native_trajopt(**{field: value})), 0.4)


@pytest.mark.parametrize("horizon", [None, True, 0, 1, 81.0])
def test_actual_native_rollout_horizon_must_support_a_trajectory(horizon):
    trajopt = native_trajopt()
    trajopt.core_cfg.metrics_rollout_config.transition_model_cfg.horizon = horizon
    with pytest.raises(ConfigurationError, match="horizon"):
        trajectory_time_config(Planner(trajopt), 0.4)


@pytest.mark.parametrize("capacity", [None, True, 0, -1, 10001, 1000.0])
def test_existing_native_capacity_is_checked(capacity):
    with pytest.raises(ConfigurationError, match="interpolation_buffer_size"):
        trajectory_time_config(Planner(native_trajopt(interpolation_buffer_size=capacity)), 0.4)


def test_capacity_never_shrinks_and_excessive_requirements_fail_before_construction():
    preserved = trajectory_time_config(Planner(native_trajopt(interpolation_buffer_size=4000)), 0.4)
    assert preserved.trajopt_solver_config.interpolation_buffer_size == 4000
    for maximum in (3.0, 1e308):
        with pytest.raises(ConfigurationError, match="10000-waypoint"):
            trajectory_time_config(Planner(native_trajopt()), maximum)


def test_new_config_preserves_all_other_fields_and_object_identity():
    original = Planner(native_trajopt(), {"position_limits": object(), "derivative_limits": object()})
    changed = trajectory_time_config(original, 0.4)
    assert changed.other is original.other
    assert changed.trajopt_solver_config.core_cfg is original.trajopt_solver_config.core_cfg
    assert changed.trajopt_solver_config.minimum_trajectory_dt == original.trajopt_solver_config.minimum_trajectory_dt
    assert changed.trajopt_solver_config.interpolation_dt == original.trajopt_solver_config.interpolation_dt


def test_capacity_covers_actual_native_float32_interpolator_for_linear_and_spline():
    # Execute only the installed source's pure CPU tensor sizing function, without
    # importing a solver, loading robot assets or allocating any CUDA resources.
    spec = importlib.util.find_spec("curobo")
    assert spec is not None and spec.submodule_search_locations
    path = Path(next(iter(spec.submodule_search_locations))) / "_src/util/trajectory.py"
    tree = ast.parse(path.read_text())
    function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                    and node.name == "calculate_traj_steps")
    function.decorator_list = []
    module = ast.Module(body=[ast.ImportFrom(module="__future__", names=[ast.alias(name="annotations")], level=0),
                              function], type_ignores=[])
    namespace = {"torch": torch}
    exec(compile(ast.fix_missing_locations(module), str(path), "exec"), namespace)
    sizing = namespace["calculate_traj_steps"]
    for ceiling in (0.002, 0.2, 0.4, 1.0):
        configuration = trajectory_time_config(Planner(native_trajopt()), ceiling)
        capacity = configuration.trajopt_solver_config.interpolation_buffer_size
        dense_dt = torch.tensor([0.0167], dtype=torch.float32, device="cpu")
        values = torch.linspace(0.002, ceiling, steps=65, dtype=torch.float32, device="cpu")
        for nearest, raw_dt, horizon in ((False, values, 81), (True, values * 4, 21)):
            _, actual_required = sizing(raw_dt, dense_dt, horizon, nearest_int=nearest)
            assert int(actual_required) <= capacity
