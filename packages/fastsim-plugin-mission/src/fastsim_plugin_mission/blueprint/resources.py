"""Atomic, cancellation-safe Mission resource reservations above Core authority."""

from __future__ import annotations

import asyncio
from collections import deque
from collections.abc import AsyncIterator, Callable, Iterable
from contextlib import asynccontextmanager
from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class ResourceWait:
    owner: str
    resources: tuple[str, ...]
    blocked_by: tuple[str, ...]


class ResourceReservations:
    """Acquire each request as a whole, with FIFO fairness for overlapping sets.

    Independent requests can pass an older blocked request. No waiter owns a
    partial resource set. These reservations coordinate one Mission; Core remains
    the final authority for every physical control submission.
    """

    def __init__(self) -> None:
        self._condition = asyncio.Condition()
        self._held: dict[str, str] = {}
        self._waiting: deque[tuple[str, tuple[str, ...]]] = deque()
        self._owners: set[str] = set()

    def snapshot(self) -> dict[str, object]:
        return {
            "held": dict(sorted(self._held.items())),
            "waiting": [
                {"owner": owner, "resources": list(resources), "blocked_by": list(self._blockers(owner, resources))}
                for owner, resources in self._waiting
            ],
        }

    def _blockers(self, owner: str, resources: tuple[str, ...]) -> tuple[str, ...]:
        selected = frozenset(resources)
        blockers = {self._held[key] for key in resources if key in self._held}
        for waiting_owner, waiting_resources in self._waiting:
            if waiting_owner == owner:
                break
            if not selected.isdisjoint(waiting_resources):
                blockers.add(waiting_owner)
        return tuple(sorted(blockers))

    @asynccontextmanager
    async def reserve(
        self,
        owner: str,
        resources: Iterable[str],
        *,
        on_wait: Callable[[ResourceWait], None] | None = None,
    ) -> AsyncIterator[None]:
        raw_keys = tuple(resources)
        if type(owner) is not str or not owner or any(type(key) is not str or not key for key in raw_keys):
            raise ValueError("resource reservations require non-empty identities")
        keys = tuple(sorted(set(raw_keys)))
        acquired = False
        request = (owner, keys)
        async with self._condition:
            if owner in self._owners or any(item[0] == owner for item in self._waiting):
                raise ValueError("one activation cannot acquire resources twice")
            self._waiting.append(request)
            try:
                while blockers := self._blockers(owner, keys):
                    if on_wait is not None:
                        on_wait(ResourceWait(owner, keys, blockers))
                    await self._condition.wait()
                self._waiting.remove(request)
                self._held.update(dict.fromkeys(keys, owner))
                self._owners.add(owner)
                acquired = True
            finally:
                if not acquired:
                    self._waiting.remove(request)
                    self._condition.notify_all()
        try:
            yield
        finally:
            async with self._condition:
                for key in keys:
                    if self._held.get(key) != owner:
                        raise RuntimeError("Mission resource reservation ownership was lost")
                    del self._held[key]
                self._owners.remove(owner)
                self._condition.notify_all()


__all__ = ("ResourceReservations", "ResourceWait")
