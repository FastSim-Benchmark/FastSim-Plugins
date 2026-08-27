"""Stable errors presented by the client boundary."""

from __future__ import annotations

from dataclasses import dataclass


class ClientFailure(RuntimeError):
    """Base class for bounded, user-presentable client failures."""


@dataclass(slots=True)
class ApiFailure(ClientFailure):
    status_code: int
    code: str
    message: str
    retryable: bool = False
    request_id: str | None = None

    def __str__(self) -> str:
        suffix = f" (request {self.request_id})" if self.request_id else ""
        return f"{self.code}: {self.message}{suffix}"


class ProtocolFailure(ClientFailure):
    """The peer did not satisfy fastsim-http/1."""


class TransportFailure(ClientFailure):
    """The HTTP request could not be completed within the client boundary."""


__all__ = ("ApiFailure", "ClientFailure", "ProtocolFailure", "TransportFailure")
