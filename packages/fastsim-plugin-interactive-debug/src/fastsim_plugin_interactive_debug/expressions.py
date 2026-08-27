"""Bounded data projection and non-executable watch evaluation."""

from __future__ import annotations

import dataclasses
import math
from collections.abc import Mapping, Sequence
from enum import Enum
from types import MappingProxyType
from typing import cast

from .errors import DebugExpressionError
from .model import BreakpointDefinition, BreakpointOperator, WatchDefinition, WatchResult

_MAX_DEPTH = 24
_MAX_NODES = 32_768
_MAX_TEXT_BYTES = 1_048_576
_MISSING = object()


def freeze_debug_value(value: object) -> object:
    """Detach a public FastSim value into exact immutable Python containers."""

    budget = [0, 0]
    return _freeze(value, depth=0, budget=budget)


def _freeze(value: object, *, depth: int, budget: list[int]) -> object:
    budget[0] += 1
    if depth > _MAX_DEPTH or budget[0] > _MAX_NODES:
        raise DebugExpressionError("VALUE_TOO_LARGE", "debug value exceeds the bounded portable-value budget")
    if value is None or type(value) in {bool, int, float, str}:
        if type(value) is float and not math.isfinite(value):
            raise DebugExpressionError("VALUE_NOT_PORTABLE", "debug values cannot contain non-finite numbers")
        if type(value) is str:
            budget[1] += len(value.encode("utf-8", errors="strict"))
            if budget[1] > _MAX_TEXT_BYTES:
                raise DebugExpressionError("VALUE_TOO_LARGE", "debug value exceeds the bounded text budget")
        return value
    if isinstance(value, Enum):
        return _freeze(value.value, depth=depth + 1, budget=budget)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        dataclass_result = {
            field.name: _freeze(getattr(value, field.name), depth=depth + 1, budget=budget)
            for field in dataclasses.fields(value)
        }
        return MappingProxyType(dataclass_result)
    if isinstance(value, Mapping):
        mapping_result: dict[str, object] = {}
        for key, item in value.items():
            if type(key) is not str:
                raise DebugExpressionError("VALUE_NOT_PORTABLE", "debug mapping keys must be exact strings")
            budget[1] += len(key.encode("utf-8", errors="strict"))
            if budget[1] > _MAX_TEXT_BYTES:
                raise DebugExpressionError("VALUE_TOO_LARGE", "debug value exceeds the bounded text budget")
            mapping_result[key] = _freeze(item, depth=depth + 1, budget=budget)
        return MappingProxyType(dict(sorted(mapping_result.items(), key=lambda item: item[0].encode())))
    if type(value) in {tuple, list}:
        values = cast(Sequence[object], value)
        return tuple(_freeze(item, depth=depth + 1, budget=budget) for item in values)
    raise DebugExpressionError(
        "VALUE_NOT_PORTABLE",
        f"debug value type {type(value).__name__!r} is not part of the portable inspection contract",
    )


def evaluate_watches(
    definitions: tuple[WatchDefinition, ...],
    document: object,
) -> tuple[WatchResult, ...]:
    results: list[WatchResult] = []
    for definition in definitions:
        try:
            value = resolve_pointer(document, definition.path)
        except DebugExpressionError as error:
            results.append(
                WatchResult(
                    name=definition.name,
                    path=definition.path,
                    available=False,
                    error=error.message,
                )
            )
        else:
            results.append(
                WatchResult(
                    name=definition.name,
                    path=definition.path,
                    available=True,
                    value=value,
                )
            )
    return tuple(results)


def resolve_pointer(document: object, pointer: str) -> object:
    segments = pointer_segments(pointer)
    if not segments:
        return document
    current = document
    for segment in segments:
        if isinstance(current, Mapping):
            if segment not in current:
                raise DebugExpressionError("WATCH_VALUE_UNAVAILABLE", f"watch path {pointer!r} is not available")
            current = current[segment]
            continue
        if type(current) is tuple:
            if not segment.isascii() or not segment.isdecimal():
                raise DebugExpressionError("WATCH_VALUE_UNAVAILABLE", f"watch path {pointer!r} is not available")
            index = int(segment)
            if index >= len(current):
                raise DebugExpressionError("WATCH_VALUE_UNAVAILABLE", f"watch path {pointer!r} is not available")
            current = current[index]
            continue
        raise DebugExpressionError("WATCH_VALUE_UNAVAILABLE", f"watch path {pointer!r} is not available")
    return current


def pointer_segments(pointer: str) -> tuple[str, ...]:
    """Decode one bounded RFC 6901 pointer without evaluating data access."""

    if type(pointer) is not str or len(pointer) > 2048 or (pointer and not pointer.startswith("/")):
        raise DebugExpressionError("INVALID_POINTER", "watch path must be an RFC 6901 JSON Pointer")
    if pointer == "":
        return ()
    result: list[str] = []
    for raw_segment in pointer[1:].split("/"):
        segment = raw_segment.replace("~1", "/").replace("~0", "~")
        if "~" in raw_segment.replace("~0", "").replace("~1", ""):
            raise DebugExpressionError("INVALID_POINTER", f"watch path {pointer!r} contains an invalid escape")
        result.append(segment)
    return tuple(result)


def breakpoint_matches(
    definition: BreakpointDefinition,
    result: WatchResult,
    previous_value: object = _MISSING,
) -> bool:
    operator = definition.operator
    if operator is BreakpointOperator.EXISTS:
        expected = definition.expected
        if type(expected) is not bool:
            raise DebugExpressionError("INVALID_EXPECTED", "the exists operator requires a boolean expected value")
        return result.available is expected
    if not result.available:
        return False
    actual = result.value
    expected = definition.expected
    if operator is BreakpointOperator.CHANGED:
        return previous_value is not _MISSING and actual != previous_value
    if operator is BreakpointOperator.EQ:
        return actual == expected
    if operator is BreakpointOperator.NE:
        return actual != expected
    if operator is BreakpointOperator.CONTAINS:
        if type(actual) is str and type(expected) is str:
            return expected in actual
        if type(actual) is tuple:
            return expected in actual
        if isinstance(actual, Mapping):
            return expected in actual
        raise DebugExpressionError("OPERATOR_TYPE_MISMATCH", "contains requires text, tuple, or mapping")
    if operator in {
        BreakpointOperator.GT,
        BreakpointOperator.GE,
        BreakpointOperator.LT,
        BreakpointOperator.LE,
    }:
        if type(actual) not in {int, float} or type(expected) not in {int, float}:
            raise DebugExpressionError("OPERATOR_TYPE_MISMATCH", f"{operator.value} requires numeric values")
        actual_number = cast(int | float, actual)
        expected_number = cast(int | float, expected)
        if not math.isfinite(float(actual_number)) or not math.isfinite(float(expected_number)):
            raise DebugExpressionError("OPERATOR_TYPE_MISMATCH", f"{operator.value} requires finite values")
        if operator is BreakpointOperator.GT:
            return actual_number > expected_number
        if operator is BreakpointOperator.GE:
            return actual_number >= expected_number
        if operator is BreakpointOperator.LT:
            return actual_number < expected_number
        return actual_number <= expected_number
    raise DebugExpressionError("INVALID_OPERATOR", "breakpoint operator is not supported")


def missing_sentinel() -> object:
    return _MISSING


__all__ = (
    "breakpoint_matches",
    "evaluate_watches",
    "freeze_debug_value",
    "missing_sentinel",
    "pointer_segments",
    "resolve_pointer",
)
