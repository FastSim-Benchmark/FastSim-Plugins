"""Bounded, redacted operator log history for the HTTP Server."""

from __future__ import annotations

import asyncio
import time
from collections import deque
from contextlib import suppress
from typing import NotRequired, TypedDict

from .operations import _redact_operation_error_text

_LEVELS = frozenset({"debug", "info", "warning", "error"})


class _LogEntry(TypedDict):
    timestamp: float
    level: str
    source: str
    event: str
    message: str
    sequence: int
    run_id: NotRequired[str]
    generation: NotRequired[int]


class ServerLogBuffer:
    """Keep a small cursor-addressable history; never retain native exceptions."""

    def __init__(self, *, capacity: int) -> None:
        if type(capacity) is not int or not 16 <= capacity <= 100_000:
            raise ValueError("log capacity must be between 16 and 100000")
        self._entries: deque[_LogEntry] = deque(maxlen=capacity)
        self._sequence = 0
        self._condition = asyncio.Condition()
        self._closed = False

    @property
    def capacity(self) -> int:
        return self._entries.maxlen or 0

    async def publish(
        self,
        *,
        level: str,
        source: str,
        event: str,
        message: str,
        run_id: str | None = None,
        generation: int | None = None,
    ) -> None:
        if level not in _LEVELS:
            raise ValueError("log level is invalid")
        if not _stable_name(source, 128) or not _stable_name(event, 128):
            raise ValueError("log source or event is invalid")
        if run_id is not None and (type(run_id) is not str or not 1 <= len(run_id) <= 256):
            run_id = None
        if generation is not None and (type(generation) is not int or generation <= 0):
            generation = None
        entry: _LogEntry = {
            "timestamp": time.time(),
            "level": level,
            "source": source,
            "event": event,
            "message": _redact_operation_error_text(message, maximum=1024),
            "sequence": 0,
        }
        if run_id is not None:
            entry["run_id"] = _redact_operation_error_text(run_id, maximum=256)
        if generation is not None:
            entry["generation"] = generation
        async with self._condition:
            if self._closed:
                return
            self._sequence += 1
            entry["sequence"] = self._sequence
            self._entries.append(entry)
            self._condition.notify_all()

    async def page(self, *, after_sequence: int, limit: int, wait_s: float) -> dict[str, object]:
        if type(after_sequence) is not int or not 0 <= after_sequence <= 2**63 - 1:
            raise ValueError("log cursor is invalid")
        if type(limit) is not int or not 1 <= limit <= 500:
            raise ValueError("log page limit is invalid")
        if type(wait_s) is not float or not 0.0 <= wait_s <= 30.0:
            raise ValueError("log wait is invalid")
        async with self._condition:
            if wait_s > 0.0 and not self._has_after(after_sequence) and not self._closed:
                with suppress(TimeoutError):
                    await asyncio.wait_for(
                        self._condition.wait_for(lambda: self._has_after(after_sequence) or self._closed),
                        timeout=wait_s,
                    )
            entries = tuple(self._entries)
            oldest = entries[0]["sequence"] if entries else self._sequence + 1
            latest = entries[-1]["sequence"] if entries else self._sequence
            dropped_before = bool(entries and after_sequence < oldest - 1)
            available = [entry for entry in entries if entry["sequence"] > after_sequence]
            selected_entries = available[:limit]
            selected = [dict(entry) for entry in selected_entries]
            next_sequence = selected_entries[-1]["sequence"] if selected_entries else max(after_sequence, oldest - 1)
            return {
                "schema": "fastsim-log-page/1",
                "entries": selected,
                "after_sequence": after_sequence,
                "next_after_sequence": next_sequence,
                "oldest_sequence": oldest,
                "latest_sequence": latest,
                "dropped_before": dropped_before,
                "has_more": len(available) > len(selected),
                "capacity": self.capacity,
            }

    async def close(self) -> None:
        async with self._condition:
            self._closed = True
            self._condition.notify_all()

    def _has_after(self, sequence: int) -> bool:
        return bool(self._entries and self._entries[-1]["sequence"] > sequence)


def _stable_name(value: object, maximum: int) -> bool:
    return (
        type(value) is str
        and 1 <= len(value) <= maximum
        and value[0].isalnum()
        and all(character.isalnum() or character in "_.:-" for character in value)
    )


__all__ = ("ServerLogBuffer",)
