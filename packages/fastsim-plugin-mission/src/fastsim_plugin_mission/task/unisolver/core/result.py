from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Generic, TypeAlias, TypeVar

T = TypeVar("T")
U = TypeVar("U")
E = TypeVar("E")
F = TypeVar("F")


@dataclass(frozen=True, slots=True)
class Ok(Generic[T]):
    """Successful result variant."""

    value: T

    def map(self, function: Callable[[T], U]) -> Result[U, E]:
        return Ok(function(self.value))

    def map_err(self, function: Callable[[E], F]) -> Result[T, F]:
        return self

    def and_then(self, function: Callable[[T], Result[U, E]]) -> Result[U, E]:
        return function(self.value)


@dataclass(frozen=True, slots=True)
class Err(Generic[E]):
    """Failed result variant."""

    error: E

    def map(self, function: Callable[[T], U]) -> Result[U, E]:
        return self

    def map_err(self, function: Callable[[E], F]) -> Result[T, F]:
        return Err(function(self.error))

    def and_then(self, function: Callable[[T], Result[U, E]]) -> Result[U, E]:
        return self


Result: TypeAlias = Ok[T] | Err[E]


__all__ = ["Err", "Ok", "Result"]
