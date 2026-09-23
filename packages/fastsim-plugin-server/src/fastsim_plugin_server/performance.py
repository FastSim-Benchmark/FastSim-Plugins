"""Demand-leased, bounded performance counters; never a simulation profiler."""

from __future__ import annotations

import asyncio
import math
import re
import threading
import time
import uuid
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from contextvars import ContextVar
from datetime import UTC, datetime
from typing import Any

PERFORMANCE_SCHEMA = "fastsim-performance/1"
COUNTER_NAMES = frozenset(
    {
        "video_frame_prepare",
        "webrtc_encode",
        "webrtc_reformat",
        "camera_metadata_serialize",
        "camera_metadata_send",
        "realtime_serialize",
        "realtime_send",
        "http_serialize",
        "http_request",
    }
)
_CURRENT: ContextVar[PerformanceCollector | None] = ContextVar("fastsim_server_performance", default=None)
_NAME = re.compile(r"[a-z][a-z0-9_]{0,63}\Z")
TimingToken = tuple[str, int]


class PerformanceCollector:
    """One Server's counters, active only while performance HTTP reads renew demand.

    Synchronous timers exclude waits unless their explicitly named API boundary
    contains an await. Counters are non-destructive; late work cannot cross epochs.
    """

    def __init__(
        self,
        *,
        clock_ns: Callable[[], int] = time.perf_counter_ns,
        process_clock: Callable[[], float] = time.process_time,
        monotonic: Callable[[], float] = time.monotonic,
        lease_s: float = 5.0,
        observer_factory: Callable[[PerformanceCollector], Any] | None = None,
        on_expire: Callable[[], None] | None = None,
    ) -> None:
        self._clock_ns = clock_ns
        self._process_clock = process_clock
        self._monotonic = monotonic
        self._lease_s = lease_s
        self._observer_factory = observer_factory
        self.on_expire = on_expire
        self._lock = threading.RLock()
        self._active = False
        self._closed = False
        self._epoch = uuid.uuid4().hex
        self._identity: tuple[object, ...] | None = None
        self._counters: dict[str, tuple[int, int]] = {}
        self._errors: dict[str, int] = {}
        self._expiry: asyncio.TimerHandle | None = None
        self._lease_serial = 0
        self._observer: Any = None
        self._encoder: dict[str, object] = {"available": False, "reason": "no_performance_demand"}

    @property
    def active(self) -> bool:
        return self._active

    def demand(self, *, encoder_enabled: bool) -> None:
        """Renew a bounded observation lease on the owning ASGI event loop."""
        with self._lock:
            if self._closed:
                return
            starting = not self._active
            if starting:
                self._epoch = uuid.uuid4().hex
                self._counters.clear()
                self._errors.clear()
                self._identity = None
                self._active = True
            epoch = self._epoch
            self._lease_serial += 1
            serial = self._lease_serial
            if self._expiry is not None:
                self._expiry.cancel()
            self._expiry = asyncio.get_running_loop().call_later(self._lease_s, self._expire, serial)
        if starting:
            self._start_encoder(epoch, enabled=encoder_enabled)

    def _start_encoder(self, epoch: str, *, enabled: bool) -> None:
        # Observer callbacks acquire the collector lock. Never install/uninstall
        # an observer while holding that lock (an encoder may be running).
        observer = None
        status: dict[str, object] = {"available": False, "reason": "webrtc_not_selected"}
        if enabled:
            factory: Callable[[PerformanceCollector], Any]
            if self._observer_factory is None:
                from .encode_observer import EncodeObserver

                factory = EncodeObserver
            else:
                factory = self._observer_factory
            try:
                observer = factory(self)
                status = observer.start()
            except Exception:
                if observer is not None:
                    observer.close()
                observer = None
                status = {"available": False, "reason": "encoder_observer_unavailable"}
        with self._lock:
            keep = self._active and not self._closed and epoch == self._epoch
            if keep:
                self._observer = observer
                self._encoder = status
        if not keep and observer is not None:
            observer.close()

    def _expire(self, serial: int) -> None:
        if serial == self._lease_serial:
            self._deactivate()
            if self.on_expire is not None:
                self.on_expire()

    def _deactivate(self) -> None:
        if not self._active and self._expiry is None and self._observer is None:
            return
        with self._lock:
            self._active = False
            self._lease_serial += 1
            if self._expiry is not None:
                self._expiry.cancel()
                self._expiry = None
            observer, self._observer = self._observer, None
            self._encoder = {"available": False, "reason": "no_performance_demand"}
        # Do not hold the collector lock while detaching executor callbacks.
        if observer is not None:
            observer.close()

    def close(self) -> None:
        self._closed = True
        self._deactivate()

    def fence(self, identity: tuple[object, ...]) -> None:
        """Do not mix stage samples across an observed public Run/reset boundary."""
        if not self._active:
            return
        with self._lock:
            if self._identity is not None and self._identity != identity:
                self._epoch = uuid.uuid4().hex
                self._counters.clear()
                self._errors.clear()
            self._identity = identity

    def begin(self, name: str) -> TimingToken | None:
        # The overwhelmingly common cold path must not acquire a timing lock
        # or read a clock. The guarded check below fences concurrent shutdown.
        if not self._active:
            return None
        with self._lock:
            if not self._active:
                return None
            if name not in COUNTER_NAMES:
                raise ValueError("unknown Server performance counter")
            return self._epoch, self._clock_ns()

    def finish(self, name: str, token: TimingToken | None, *, failed: bool = False) -> None:
        if token is None:
            return
        end = self._clock_ns()
        with self._lock:
            if not self._active or token[0] != self._epoch:
                return
            if failed:
                self._errors[name] = self._errors.get(name, 0) + 1
            elif end >= token[1]:
                count, total = self._counters.get(name, (0, 0))
                self._counters[name] = count + 1, total + end - token[1]

    @contextmanager
    def measure(self, name: str) -> Iterator[None]:
        token = self.begin(name)
        try:
            yield
        except BaseException:
            self.finish(name, token, failed=True)
            raise
        else:
            self.finish(name, token)

    def snapshot(self) -> dict[str, object]:
        if not self._active:
            return {
                "enabled": False,
                "epoch": self._epoch,
                "scope": "all_server_clients",
                "process_cpu_ms_total": None,
                "sampled_monotonic_ms": None,
                "counters": [],
                "errors": [],
                "encoder": dict(self._encoder),
            }
        with self._lock:
            return {
                "enabled": True,
                "epoch": self._epoch,
                "scope": "all_server_clients",
                "process_cpu_ms_total": self._process_clock() * 1000.0 if self._active else None,
                "sampled_monotonic_ms": self._monotonic() * 1000.0 if self._active else None,
                "counters": [
                    {"name": name, "count": count, "total_ms": total / 1_000_000.0}
                    for name, (count, total) in sorted(self._counters.items())
                ],
                "errors": [{"name": name, "count": count} for name, count in sorted(self._errors.items())],
                "encoder": dict(self._encoder),
            }


@contextmanager
def request_measurements(collector: PerformanceCollector | None) -> Iterator[None]:
    token = _CURRENT.set(collector)
    try:
        yield
    finally:
        _CURRENT.reset(token)


def current_collector() -> PerformanceCollector | None:
    return _CURRENT.get()


def unavailable_simulation(reason: str, *, enabled: bool | None = None) -> dict[str, object]:
    return {"available": False, "enabled": enabled, "reason": reason, "counters": []}


def simulation_document(value: object, *, run_id: str | None) -> dict[str, object]:
    """Project only the optional public snapshot; accept no native/backend object."""
    if getattr(value, "enabled", None) is False:
        return unavailable_simulation("performance_observation_inactive", enabled=False)
    if getattr(value, "enabled", None) is not True:
        return unavailable_simulation("invalid_performance_snapshot")
    actual_run = getattr(value, "run_id", None)
    generation = getattr(value, "generation", None)
    epoch = getattr(value, "epoch", None)
    tick = getattr(value, "sim_tick", None)
    sim_time = getattr(value, "sim_time_s", None)
    supported = getattr(value, "provider_supported", None)
    reason = getattr(value, "unavailable_reason", None)
    counters = getattr(value, "counters", None)
    if (
        type(actual_run) is not str
        or not 1 <= len(actual_run) <= 256
        or "\x00" in actual_run
        or actual_run != run_id
        or type(generation) is not int
        or generation < 1
        or type(epoch) is not str
        or not 1 <= len(epoch) <= 256
        or "\x00" in epoch
        or type(tick) is not int
        or tick < 0
        or not isinstance(sim_time, (int, float))
        or isinstance(sim_time, bool)
        or not math.isfinite(sim_time)
        or sim_time < 0
        or type(supported) is not bool
        or reason is not None
        and (type(reason) is not str or not 1 <= len(reason) <= 1024 or "\x00" in reason)
        or supported
        and reason is not None
        or supported is False
        and reason is None
        or not isinstance(counters, (tuple, list))
        or len(counters) > 64
    ):
        return unavailable_simulation("invalid_performance_snapshot")
    result: list[dict[str, object]] = []
    names: set[str] = set()
    for counter in counters:
        name = getattr(counter, "name", None)
        count = getattr(counter, "count", None)
        total = getattr(counter, "total_ns", None)
        if (
            type(name) is not str
            or not _NAME.fullmatch(name)
            or name in names
            or type(count) is not int
            or not 0 <= count <= 2**53 - 1
            or type(total) is not int
            or not 0 <= total <= 2**63 - 1
            or count == 0
            and total != 0
        ):
            return unavailable_simulation("invalid_performance_snapshot")
        names.add(name)
        result.append({"name": name, "count": count, "total_ms": total / 1_000_000.0})
    return {
        "available": True,
        "enabled": True,
        "reason": reason,
        "run_id": actual_run,
        "generation": generation,
        "epoch": epoch,
        "sim_tick": tick,
        "sim_time_s": sim_time,
        "provider_supported": supported,
        "counters": result,
    }


def sampled_at() -> str:
    return datetime.now(UTC).isoformat().replace("+00:00", "Z")
