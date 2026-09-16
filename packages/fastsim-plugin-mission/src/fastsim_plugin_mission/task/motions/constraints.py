"""Immutable per-Motion numeric overrides of solver defaults."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any

from fastsim_plugin_mission.task.config._validation import (
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    reject_unknown_fields,
)
from fastsim_plugin_mission.task.errors import ConfigurationError


def merge_constraints(base: Mapping[str, Any], override: Mapping[str, Any]) -> dict[str, Any]:
    """Merge quantities and per-joint bounds; replace lock selections."""
    result = dict(base)
    for key, value in override.items():
        if key == "limits":
            limits = dict(result.get(key, {}))
            for quantity, bounds in value.items():
                previous = limits.get(quantity)
                limits[quantity] = ({**previous, **bounds}
                                    if isinstance(previous, Mapping) and isinstance(bounds, Mapping) else bounds)
            result[key] = limits
        else:
            result[key] = value
    return result


@dataclass(frozen=True)
class MotionConstraints:
    values: Mapping[str, Any]

    def __post_init__(self) -> None:
        path = "constraints"
        raw = as_mapping(self.values, path)
        reject_unknown_fields(raw, {"lock_joints", "limits",
                                    "stationary_tolerance"}, path)
        result: dict[str, Any] = {}
        for key, value in raw.items():
            label = f"{path}.{key}"
            if key == "lock_joints":
                complement = key == "lock_joints" and isinstance(value, Mapping)
                if isinstance(value, Mapping) and complement:
                    reject_unknown_fields(value, {"except"}, label)
                    value = value.get("except")
                names = tuple(as_non_empty_string(item, label) for item in as_sequence(value, label))
                if len(set(names)) != len(names):
                    raise ConfigurationError(label, "duplicate names")
                result[key] = MappingProxyType({"except": names}) if complement else names
            elif key == "limits":
                quantities = as_mapping(value, label)
                reject_unknown_fields(quantities, {"velocity", "acceleration", "jerk"}, label)
                limits = {}
                for quantity, bounds in quantities.items():
                    def positive(item: object, path: str = f"{label}.{quantity}") -> float:
                        number = as_finite_float(item, path)
                        if number <= 0:
                            raise ConfigurationError(path, "limits must be positive")
                        return number
                    limits[quantity] = (MappingProxyType({as_non_empty_string(name, label): positive(bound)
                                                         for name, bound in bounds.items()})
                                        if isinstance(bounds, Mapping) else positive(bounds))
                result[key] = MappingProxyType(limits)
            else:
                number = as_finite_float(value, label)
                if number < 0:
                    raise ConfigurationError(label, "tolerance must be nonnegative")
                result[key] = number
        object.__setattr__(self, "values", MappingProxyType(result))

    def to_dict(self) -> dict[str, Any]:
        def thaw(value: Any) -> Any:
            if isinstance(value, Mapping):
                return {key: thaw(item) for key, item in value.items()}
            if isinstance(value, tuple):
                return [thaw(item) for item in value]
            return value
        return {key: thaw(value) for key, value in self.values.items()}


def validate_constraints(value: MotionConstraints | None, solver: str | None) -> None:
    if value is not None:
        if not isinstance(value, MotionConstraints):
            raise TypeError("constraints must be MotionConstraints")
        if solver is None:
            raise ValueError("constraints require a solver_profile")
