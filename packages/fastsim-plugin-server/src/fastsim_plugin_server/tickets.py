"""Short-lived, digest-only browser tickets for ``fastsim-realtime/1``."""

from __future__ import annotations

import asyncio
import hashlib
import secrets
import time
from dataclasses import dataclass

from .studio_auth import StudioGrantBinding


class TicketError(RuntimeError):
    """A ticket is malformed, expired, reused, or bound to another session."""


@dataclass(frozen=True, slots=True)
class TicketPrincipal:
    client_id: str
    origin: str
    protocol: str
    principal: str
    studio_binding: StudioGrantBinding | None = None


@dataclass(frozen=True, slots=True)
class _TicketRecord:
    value: TicketPrincipal
    expires_at: float


class RealtimeTicketStore:
    """Store only SHA-256 ticket digests and consume each record exactly once."""

    def __init__(self, *, capacity: int, ttl_s: float = 30.0) -> None:
        if type(capacity) is not int or not 16 <= capacity <= 100_000:
            raise ValueError("ticket capacity must be between 16 and 100000")
        if not 1.0 <= ttl_s <= 30.0:
            raise ValueError("ticket TTL must be between 1 and 30 seconds")
        self._capacity = capacity
        self._ttl_s = ttl_s
        self._records: dict[bytes, _TicketRecord] = {}
        self._lock = asyncio.Lock()

    @property
    def ttl_s(self) -> float:
        return self._ttl_s

    @property
    def retained(self) -> int:
        return len(self._records)

    async def mint(self, value: TicketPrincipal) -> str:
        if not value.client_id or len(value.client_id.encode("utf-8")) > 256:
            raise ValueError("client_id must contain 1 to 256 UTF-8 bytes")
        token = secrets.token_urlsafe(32)
        digest = _digest(token)
        now = time.monotonic()
        async with self._lock:
            self._purge_locked(now)
            if len(self._records) >= self._capacity:
                oldest = min(self._records, key=lambda item: self._records[item].expires_at)
                self._records.pop(oldest, None)
            deadline = now + self._ttl_s
            if value.studio_binding is not None:
                deadline = min(deadline, value.studio_binding.deadline)
            self._records[digest] = _TicketRecord(value=value, expires_at=deadline)
        return token

    async def consume(self, token: object, *, origin: str, protocol: str) -> TicketPrincipal:
        if type(token) is not str or not 40 <= len(token) <= 128:
            raise TicketError("the realtime ticket is invalid")
        digest = _digest(token)
        now = time.monotonic()
        async with self._lock:
            self._purge_locked(now)
            record = self._records.pop(digest, None)
        if record is None or record.expires_at < now:
            raise TicketError("the realtime ticket is invalid, expired, or already used")
        if record.value.studio_binding is not None and record.value.studio_binding.expired:
            raise TicketError("Studio authorization has expired")
        if not secrets.compare_digest(record.value.origin, origin):
            raise TicketError("the realtime ticket Origin binding does not match")
        if not secrets.compare_digest(record.value.protocol, protocol):
            raise TicketError("the realtime ticket protocol binding does not match")
        return record.value

    async def close(self) -> None:
        async with self._lock:
            self._records.clear()

    def _purge_locked(self, now: float) -> None:
        expired = [digest for digest, record in self._records.items() if record.expires_at <= now]
        for digest in expired:
            self._records.pop(digest, None)


def _digest(token: str) -> bytes:
    return hashlib.sha256(token.encode("ascii", errors="strict")).digest()


__all__ = ("RealtimeTicketStore", "TicketError", "TicketPrincipal")
