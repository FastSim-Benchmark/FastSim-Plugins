"""Strict, source-neutral lifecycle state for one producer instance."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class ProducerState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPING = "stopping"
    STOPPED = "stopped"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class LifecycleSnapshot:
    state: ProducerState
    transition_count: int


class ProducerLifecycle:
    """Fail-closed state transitions shared by producer implementations."""

    __slots__ = ("_state", "_transition_count")

    def __init__(self) -> None:
        self._state = ProducerState.CREATED
        self._transition_count = 0

    @property
    def snapshot(self) -> LifecycleSnapshot:
        return LifecycleSnapshot(self._state, self._transition_count)

    def prepared(self) -> None:
        self._transition(ProducerState.CREATED, ProducerState.PREPARED)

    def started(self) -> None:
        self._transition(ProducerState.PREPARED, ProducerState.STARTED)

    def stopped(self) -> None:
        if self._state is ProducerState.STOPPED:
            return
        if self._state not in {ProducerState.STARTED, ProducerState.STOPPING}:
            raise RuntimeError(f"producer cannot transition from {self._state.value} to stopped")
        self._state = ProducerState.STOPPED
        self._transition_count += 1

    def stopping(self) -> None:
        if self._state is ProducerState.STOPPING:
            return
        self._transition(ProducerState.STARTED, ProducerState.STOPPING)

    def start_cleanup_pending(self) -> None:
        """Retain resources from a failed start under the normal stop path."""

        if self._state is ProducerState.STOPPING:
            return
        self._transition(ProducerState.PREPARED, ProducerState.STOPPING)

    def closed(self) -> None:
        if self._state is ProducerState.CLOSED:
            return
        if self._state not in {ProducerState.CREATED, ProducerState.PREPARED, ProducerState.STOPPED}:
            raise RuntimeError(f"producer cannot close from {self._state.value}")
        self._state = ProducerState.CLOSED
        self._transition_count += 1

    def require(self, state: ProducerState) -> None:
        if self._state is not state:
            raise RuntimeError(f"producer must be {state.value}; current state is {self._state.value}")

    def _transition(self, expected: ProducerState, target: ProducerState) -> None:
        if self._state is not expected:
            raise RuntimeError(f"producer cannot transition from {self._state.value} to {target.value}")
        self._state = target
        self._transition_count += 1


__all__ = ("LifecycleSnapshot", "ProducerLifecycle", "ProducerState")
