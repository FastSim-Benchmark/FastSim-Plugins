"""Stable, bounded failures returned by the interactive debugger."""

from __future__ import annotations

from collections.abc import Sequence


class InteractiveDebugError(RuntimeError):
    """Base error whose public fields are safe to present to an operator."""

    __slots__ = ("capability", "choices", "code", "message")

    def __init__(
        self,
        code: str,
        message: str,
        *,
        capability: str | None = None,
        choices: Sequence[str] = (),
    ) -> None:
        if type(code) is not str or not code or len(code) > 128:
            raise TypeError("debug error code must be a bounded non-empty string")
        if type(message) is not str or not message:
            raise TypeError("debug error message must be a non-empty string")
        if capability is not None and (type(capability) is not str or not capability):
            raise TypeError("debug error capability must be a non-empty string or None")
        canonical_choices = tuple(sorted(set(choices), key=str.encode))
        if len(canonical_choices) > 128 or any(type(choice) is not str for choice in canonical_choices):
            raise TypeError("debug error choices must be bounded exact strings")
        self.code = code
        self.message = message[:4096]
        self.capability = capability
        self.choices = canonical_choices
        super().__init__(self.message)
        self.__cause__ = None
        self.__context__ = None


class DebugCapabilityUnavailableError(InteractiveDebugError):
    """The current public FastSim surface does not expose a requested capability."""

    def __init__(self, capability: str, message: str | None = None) -> None:
        super().__init__(
            "CAPABILITY_UNAVAILABLE",
            message or f"debug capability {capability!r} is unavailable on this public FastSim surface",
            capability=capability,
        )


class DebugActionRejectedError(InteractiveDebugError):
    """A potentially disruptive action did not pass an explicit safety gate."""


class DebugExpressionError(InteractiveDebugError):
    """A watch or breakpoint expression is malformed or cannot be evaluated."""


__all__ = (
    "DebugActionRejectedError",
    "DebugCapabilityUnavailableError",
    "DebugExpressionError",
    "InteractiveDebugError",
)
