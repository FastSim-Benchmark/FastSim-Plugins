"""Strict decoding for solver declarations embedded in Mission plugin config."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import fields

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver.models import (
    TaskSolverBackend,
    TaskSolverConfiguration,
    TaskSolverRole,
)
from fastsim_plugin_mission.task.solver.robot_models import (
    compile_fixed_model,
    decode_numeric_profile,
    decode_robot_models,
    navigation_limits,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation.config import (
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.backends.lula.config import LulaConfig
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


def _mapping(value: object, path: str) -> dict[str, object]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(path, "expected an object")
    result: dict[str, object] = {}
    for key, item in value.items():
        if not isinstance(key, str) or not key.strip():
            raise ConfigurationError(path, "object keys must be non-empty strings")
        result[key] = item
    return result


def _closed_mapping(
    value: object,
    path: str,
    *,
    allowed: frozenset[str],
    required: frozenset[str] = frozenset(),
) -> dict[str, object]:
    mapping = _mapping(value, path)
    unknown = tuple(sorted(set(mapping) - allowed))
    if unknown:
        raise ConfigurationError(f"{path}.{unknown[0]}", "unknown field")
    missing = tuple(sorted(required - set(mapping)))
    if missing:
        raise ConfigurationError(f"{path}.{missing[0]}", "field is required")
    return mapping


def _string(value: object, path: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(path, "expected a non-empty string")
    return value.strip()


def _backend_config(backend: str, value: object, path: str) -> object:
    config_types = {
        "curobo": CuroboConfig,
        "fastsim_navigation": FastSimNavigationConfig,
        "lula": LulaConfig,
        "wholebody_qp": WholeBodyQPConfig,
    }
    if backend == "humanlike":
        try:
            from fastsim_humanlike.model import PlannerConfig
        except ImportError as error:
            raise ConfigurationError(path, "humanlike requires fastsim-humanlike installed") from error
        config_types["humanlike"] = PlannerConfig
    config_type = config_types.get(backend)
    if config_type is None:
        supported = ", ".join(sorted(config_types))
        raise ConfigurationError(path, f"unsupported backend {backend!r}; expected one of: {supported}")
    allowed = frozenset(field.name for field in fields(config_type))
    required = {
        "humanlike": frozenset({"urdf", "collision_config", "prior"}),
        "wholebody_qp": frozenset({"urdf_path", "tool_frame"}),
        "curobo": frozenset({"robot_config"}),
        "fastsim_navigation": frozenset(),
        "lula": frozenset(
            {"robot_description_path", "urdf_path", "end_effector_frame"}
        ),
    }[backend]
    mapping = _closed_mapping(value, path, allowed=allowed, required=required)
    try:
        return config_type(**mapping)
    except (TypeError, ValueError) as error:
        raise ConfigurationError(path, str(error)) from error


def decode_solver_configuration(value: object, *, robots: object = None) -> TaskSolverConfiguration:
    """Bind solver selections to one complete robot model and numeric profiles."""
    models = decode_robot_models({} if robots is None else robots)
    solvers = []
    shared: dict[tuple[str, str], object] = {}
    for key, raw in _mapping(value, "solvers").items():
        path = f"solvers.{key}"
        legacy = _mapping(raw, path)
        if set(legacy) == {"backend", "role", "config"}:
            backend = _string(legacy["backend"], f"{path}.backend").lower()
            role = _string(legacy["role"], f"{path}.role").lower()
            if backend != "humanlike" or role != "arm":
                raise ConfigurationError(
                    path,
                    "legacy solver declarations are supported only for the humanlike arm backend",
                )
            solvers.append(TaskSolverBackend(
                key=key,
                backend=backend,
                role=TaskSolverRole.ARM,
                config=_backend_config(backend, legacy["config"], f"{path}.config"),
            ))
            continue
        fields = _closed_mapping(raw, path, allowed=frozenset({"robot", "solver", "motion"}),
                                 required=frozenset({"robot", "solver", "motion"}))
        robot_name = _string(fields["robot"], f"{path}.robot")
        if robot_name not in models:
            raise ConfigurationError(f"{path}.robot", "select a robot declared in Mission config.robots")
        model = models[robot_name]
        compiled = compile_fixed_model(model, fields["solver"])
        config = _backend_config(compiled.backend, compiled.config, f"{path}.solver")
        model_key = (robot_name, compiled.backend)
        previous = shared.setdefault(model_key, config)
        if previous != config:
            raise ConfigurationError(
                path, "one robot/backend requires one construction config; motion settings belong in motion"
            )
        motion = decode_numeric_profile(fields["motion"], model, compiled.backend)
        solvers.append(TaskSolverBackend(
            key=key, backend=compiled.backend, role=TaskSolverRole(compiled.role), config=previous,
            robot_key=compiled.robot_key, robot_reference_link=compiled.robot_reference_link,
            trajectory_limits=navigation_limits(model, motion) if compiled.backend == "fastsim_navigation" else None,
            robot_model=model, motion=motion,
        ))
    return TaskSolverConfiguration(solvers=tuple(solvers), profiles=(), robots=models)


__all__ = ["decode_solver_configuration"]
