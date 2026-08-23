"""Typed success and failure values used across the public API."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Generic, TypeAlias, TypeVar


T = TypeVar("T", covariant=True)
E = TypeVar("E", covariant=True)


@dataclass(frozen=True, slots=True)
class Ok(Generic[T]):
    """A successful computation."""

    value: T


@dataclass(frozen=True, slots=True)
class Err(Generic[E]):
    """A failed computation whose error remains explicit."""

    error: E


Result: TypeAlias = Ok[T] | Err[E]


__all__ = ["Err", "Ok", "Result"]
