"""Strict decoding for solver declarations embedded in Mission plugin config."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import fields

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.solver.models import (
    TaskSolverBackend,
    TaskSolverConfiguration,
    TaskSolverRole,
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
    config_type = config_types.get(backend)
    if config_type is None:
        supported = ", ".join(sorted(config_types))
        raise ConfigurationError(path, f"unsupported backend {backend!r}; expected one of: {supported}")
    allowed = frozenset(field.name for field in fields(config_type))
    required = {
        "wholebody_qp": frozenset({"urdf_path", "tool_frame", "reference_link"}),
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


def decode_solver_configuration(value: object) -> TaskSolverConfiguration:
    """Decode ``plugins.<instance>.config.solvers`` into Task-owned values."""

    mapping = _mapping(value, "solvers")
    solvers: list[TaskSolverBackend] = []
    for key, raw_solver in mapping.items():
        path = f"solvers.{key}"
        compiled = None
        if isinstance(raw_solver, Mapping) and set(raw_solver) & {"robot", "solver", "profile"}:
            compiled = compile_solver_assets(raw_solver)
            raw_solver = {"backend": compiled.backend, "role": compiled.role, "config": compiled.config}
        solver = _closed_mapping(
            raw_solver,
            path,
            allowed=frozenset({"backend", "role", "config"}),
            required=frozenset({"backend", "role", "config"}),
        )
        backend = _string(solver["backend"], f"{path}.backend").lower()
        role_text = _string(solver["role"], f"{path}.role").lower()
        try:
            role = TaskSolverRole(role_text)
        except ValueError as error:
            raise ConfigurationError(
                f"{path}.role", "expected 'arm', 'wholebody' or 'navigation'"
            ) from error
        if backend == "fastsim_navigation" and role is not TaskSolverRole.NAVIGATION:
            raise ConfigurationError(
                f"{path}.role", "fastsim_navigation requires role 'navigation'"
            )
        if backend in {"curobo", "lula"} and role is not TaskSolverRole.ARM:
            raise ConfigurationError(
                f"{path}.role", f"{backend} requires role 'arm'"
            )
        if (backend == "wholebody_qp") != (role is TaskSolverRole.WHOLEBODY):
            raise ConfigurationError(f"{path}.role", "wholebody_qp requires role 'wholebody'")
        solvers.append(
            TaskSolverBackend(
                key=key,
                backend=backend,
                role=role,
                config=_backend_config(backend, solver["config"], f"{path}.config"),
                robot_key=None if compiled is None else compiled.robot_key,
                trajectory_limits=None if compiled is None else compiled.trajectory_limits,
            )
        )
    return TaskSolverConfiguration(solvers=tuple(solvers), profiles=())


__all__ = ["decode_solver_configuration"]
