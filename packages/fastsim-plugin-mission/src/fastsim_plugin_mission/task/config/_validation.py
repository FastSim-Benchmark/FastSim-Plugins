"""Small strict-decoding primitives with stable error paths."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from enum import Enum
from typing import TypeVar

from fastsim_plugin_mission.task.errors import ConfigurationError

E = TypeVar("E", bound=Enum)


def child_path(path: str, key: str | int) -> str:
    if isinstance(key, int):
        return f"{path}[{key}]"
    return f"{path}.{key}"


def as_mapping(value: object, path: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(path, "expected an object")
    for key in value:
        if not isinstance(key, str):
            raise ConfigurationError(path, "object keys must be strings")
    return value


def as_sequence(value: object, path: str) -> Sequence[object]:
    if isinstance(value, (str, bytes, bytearray)) or not isinstance(value, Sequence):
        raise ConfigurationError(path, "expected an array")
    return value


def as_non_empty_string(value: object, path: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ConfigurationError(path, "expected a non-empty string")
    return value


def as_bool(value: object, path: str) -> bool:
    if not isinstance(value, bool):
        raise ConfigurationError(path, "expected a boolean")
    return value


def as_int(value: object, path: str, *, minimum: int | None = None) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ConfigurationError(path, "expected an integer")
    if minimum is not None and value < minimum:
        raise ConfigurationError(path, f"must be >= {minimum}")
    return value


def as_finite_float(
    value: object,
    path: str,
    *,
    minimum: float | None = None,
) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ConfigurationError(path, "expected a number")
    result = float(value)
    if not math.isfinite(result):
        raise ConfigurationError(path, "must be finite")
    if minimum is not None and result < minimum:
        raise ConfigurationError(path, f"must be >= {minimum}")
    return result


def as_enum(value: object, enum_type: type[E], path: str) -> E:
    text = as_non_empty_string(value, path)
    try:
        return enum_type(text)
    except ValueError as error:
        allowed = ", ".join(repr(member.value) for member in enum_type)
        raise ConfigurationError(path, f"expected one of: {allowed}") from error


def reject_unknown_fields(
    value: Mapping[str, object],
    allowed: set[str] | frozenset[str],
    path: str,
) -> None:
    unknown = sorted(set(value) - set(allowed))
    if unknown:
        joined = ", ".join(repr(item) for item in unknown)
        raise ConfigurationError(path, f"unknown field(s): {joined}")


def require_fields(
    value: Mapping[str, object],
    required: set[str] | frozenset[str],
    path: str,
) -> None:
    missing = sorted(set(required) - set(value))
    if missing:
        joined = ", ".join(repr(item) for item in missing)
        raise ConfigurationError(path, f"missing required field(s): {joined}")


def require_first_field(value: Mapping[str, object], expected: str, path: str) -> None:
    first = next(iter(value), None)
    if first != expected:
        raise ConfigurationError(path, f"{expected!r} must be the first field")

