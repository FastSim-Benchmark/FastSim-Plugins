"""Bounded cold-path diagnostics for Record capture and finalization failures."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Any

_DIAGNOSTIC_MESSAGE_LIMIT = 1024


@dataclass(frozen=True, slots=True)
class FailureDiagnostic:
    """The first locally observed Record failure with its causal boundary."""

    stage: str
    source: str | None
    lane: str | None
    error_type: str
    message: str
    monotonic_ns: int

    @classmethod
    def from_error(
        cls,
        error: BaseException,
        *,
        stage: str,
        source: str | None = None,
        lane: str | None = None,
    ) -> FailureDiagnostic:
        return cls(
            stage=stage,
            source=source,
            lane=lane,
            error_type=type(error).__name__,
            message=_bounded_message(error),
            monotonic_ns=time.monotonic_ns(),
        )

    def to_mapping(self) -> dict[str, object]:
        return {
            "schema": "fastsim-record-failure-diagnostic/1",
            "stage": self.stage,
            "source": self.source,
            "lane": self.lane,
            "exception": {
                "type": self.error_type,
                "message": self.message,
            },
            "monotonic_ns": self.monotonic_ns,
        }


def exception_mapping(error: BaseException) -> dict[str, str]:
    return {
        "type": type(error).__name__,
        "message": _bounded_message(error),
    }


def worker_failure_mapping(value: object) -> dict[str, str] | None:
    if value is None:
        return None
    code = getattr(value, "code", None)
    message = getattr(value, "message", None)
    if type(code) is not str or type(message) is not str:
        return {
            "code": type(value).__name__.upper(),
            "message": str(value)[:_DIAGNOSTIC_MESSAGE_LIMIT],
        }
    return {
        "code": code,
        "message": message[:_DIAGNOSTIC_MESSAGE_LIMIT],
    }


def portable_diagnostic(value: object) -> Any:
    """Project known immutable Core diagnostics without retaining service objects."""

    if value is None or type(value) in {bool, int, float, str}:
        return value
    enum_value = getattr(value, "value", None)
    if type(enum_value) in {bool, int, float, str}:
        return enum_value
    if isinstance(value, dict):
        return {str(key): portable_diagnostic(item) for key, item in value.items()}
    items = getattr(value, "items", None)
    if callable(items):
        return {str(key): portable_diagnostic(item) for key, item in items()}
    if isinstance(value, tuple | list):
        return [portable_diagnostic(item) for item in value]
    fields = getattr(value, "__dataclass_fields__", None)
    if isinstance(fields, dict):
        return {name: portable_diagnostic(getattr(value, name)) for name in fields}
    return str(value)[:_DIAGNOSTIC_MESSAGE_LIMIT]


def _bounded_message(error: BaseException) -> str:
    return (str(error).strip() or type(error).__name__)[:_DIAGNOSTIC_MESSAGE_LIMIT]


__all__ = (
    "FailureDiagnostic",
    "exception_mapping",
    "portable_diagnostic",
    "worker_failure_mapping",
)
