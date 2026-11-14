"""Resolve per-call numeric settings without changing a resident solver model."""

from dataclasses import replace
from typing import Any

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints, merge_constraints
from fastsim_plugin_mission.task.solver.models import TaskSolverBackend
from fastsim_plugin_mission.task.solver.robot_models import decode_numeric_profile, navigation_limits


def resolve_solver_constraints(
    solver: TaskSolverBackend, constraints: MotionConstraints | None,
) -> TaskSolverBackend:
    if constraints is None:
        return solver
    if solver.motion is None or solver.robot_model is None:
        raise ConfigurationError("constraints", "requires a complete robot model and numeric defaults")
    defaults = solver.motion
    raw: dict[str, Any] = {"lock_joints": list(defaults.lock_joints),
           "limits": {key: dict(value) for key, value in defaults.limits.items()}}
    if solver.backend == "fastsim_navigation":
        raw["stationary_tolerance"] = defaults.stationary_tolerance
    if defaults.held_position_tolerances:
        raw["held_position_tolerances"] = dict(defaults.held_position_tolerances)
    if defaults.position_bounds:
        raw["position_bounds"] = dict(defaults.position_bounds)
    motion = decode_numeric_profile(merge_constraints(raw, constraints.to_dict()), solver.robot_model, solver.backend)
    return replace(solver, motion=motion, trajectory_limits=(
        navigation_limits(solver.robot_model, motion) if solver.backend == "fastsim_navigation"
        else solver.trajectory_limits
    ))
