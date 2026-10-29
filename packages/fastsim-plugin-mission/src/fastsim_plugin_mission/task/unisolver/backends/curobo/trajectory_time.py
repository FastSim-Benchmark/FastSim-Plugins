"""Apply an explicit time-step ceiling before constructing the native planner."""

from __future__ import annotations

import math
from dataclasses import fields, is_dataclass, replace
from typing import Any, cast

from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


def _number(value: object, name: str) -> float:
    if type(value) not in (int, float):
        raise ConfigurationError(f"maximum_trajectory_dt requires a finite positive native {name}")
    try:
        result = float(cast("float | int", value))
    except OverflowError as error:
        raise ConfigurationError(f"maximum_trajectory_dt requires a finite positive native {name}") from error
    if not math.isfinite(result) or result <= 0.0:
        raise ConfigurationError(f"maximum_trajectory_dt requires a finite positive native {name}")
    return result


def trajectory_time_config(planner_config: Any, maximum_dt: float | None) -> Any:
    """Replace only public construction data; never mutate a resident solver."""
    if maximum_dt is None:
        return planner_config
    maximum_dt = _number(maximum_dt, "maximum_trajectory_dt")
    if not is_dataclass(planner_config) or isinstance(planner_config, type):
        raise ConfigurationError("maximum_trajectory_dt requires a dataclass MotionPlannerCfg")
    if "trajopt_solver_config" not in {field.name for field in fields(planner_config)}:
        raise ConfigurationError("maximum_trajectory_dt requires MotionPlannerCfg.trajopt_solver_config")
    trajopt = cast(Any, planner_config).trajopt_solver_config
    required = {"minimum_trajectory_dt", "maximum_trajectory_dt", "interpolation_dt",
                "interpolation_buffer_size", "core_cfg"}
    if (not is_dataclass(trajopt) or isinstance(trajopt, type)
            or not required <= {field.name for field in fields(trajopt)}):
        raise ConfigurationError("maximum_trajectory_dt requires the public TrajOptSolverCfg fields")
    native_config = cast(Any, trajopt)
    minimum_dt = _number(native_config.minimum_trajectory_dt, "minimum_trajectory_dt")
    if maximum_dt < minimum_dt:
        raise ConfigurationError("maximum_trajectory_dt must be at least native minimum_trajectory_dt")
    interpolation_dt = _number(native_config.interpolation_dt, "interpolation_dt")
    rollout = getattr(native_config.core_cfg, "metrics_rollout_config", None)
    transition = getattr(rollout, "transition_model_cfg", None)
    horizon = getattr(transition, "horizon", None)
    if type(horizon) is not int or horizon < 2:
        raise ConfigurationError("maximum_trajectory_dt requires a native metrics rollout horizon >= 2")
    capacity = native_config.interpolation_buffer_size
    if type(capacity) is not int or not 1 <= capacity <= 10000:
        raise ConfigurationError("maximum_trajectory_dt requires native interpolation_buffer_size in [1, 10000]")
    # The native interpolator can add one dense step per original interval.
    # Bound both linear and spline interpolation from the actual rollout horizon.
    # One further step covers endpoint inclusion; another covers float32 rounding.
    bound = (horizon - 1) * (maximum_dt / interpolation_dt + 1.0)
    if not math.isfinite(bound) or bound + 2 > 10000:
        raise ConfigurationError("maximum_trajectory_dt needs more than the native 10000-waypoint bound")
    required_capacity = math.ceil(bound) + 2
    changed = replace(trajopt, maximum_trajectory_dt=maximum_dt,
                      interpolation_buffer_size=max(capacity, required_capacity))
    return replace(planner_config, trajopt_solver_config=changed)
