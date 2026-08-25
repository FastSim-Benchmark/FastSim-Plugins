"""Portable requests/results for the pending additive Core finalizer seam."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from types import MappingProxyType
from typing import Any


@dataclass(frozen=True, slots=True)
class FinalizerRegistrationRequest:
    idempotency_key: str
    required: bool
    requested_timeout_s: float
    schema: str = field(default="fastsim-plugin-finalizer-registration/1", init=False)


@dataclass(frozen=True, slots=True)
class FinalizerResult:
    finalizer_id: str
    status: str
    reason_code: str
    summary: Mapping[str, Any]
    output_commit_receipts: tuple[object, ...]
    schema: str = field(default="fastsim-plugin-finalizer-result/1", init=False)

    def __post_init__(self) -> None:
        if self.status not in {"succeeded", "degraded", "failed", "cancelled"}:
            raise ValueError("finalizer status is invalid")
        object.__setattr__(self, "summary", MappingProxyType(dict(self.summary)))


__all__ = ("FinalizerRegistrationRequest", "FinalizerResult")
