"""Demand-driven metrics for the current FastSim Server process."""

from __future__ import annotations

import asyncio
import importlib
import os
import threading
import time
from collections.abc import Callable, Sequence
from contextlib import suppress
from dataclasses import dataclass
from datetime import UTC, datetime
from types import ModuleType
from typing import TypeGuard, cast

PROCESS_METRICS_SCHEMA = "fastsim-process-metrics/1"

_Clock = Callable[[], float]
_ModuleLoader = Callable[[str], ModuleType]
_RssReader = Callable[[int], int]
_TimestampSource = Callable[[], str]


@dataclass(frozen=True, slots=True)
class _GpuMemorySample:
    available: bool
    memory_bytes: int | None
    device_count: int | None
    unavailable_reason: str | None


class ProcessMetricsSampler:
    """Sample only when an HTTP read or realtime subscription requests it."""

    def __init__(
        self,
        *,
        pid: int | None = None,
        monotonic: _Clock = time.monotonic,
        process_time: _Clock = time.process_time,
        rss_reader: _RssReader | None = None,
        module_loader: _ModuleLoader = importlib.import_module,
        timestamp_source: _TimestampSource | None = None,
    ) -> None:
        self._pid = os.getpid() if pid is None else pid
        self._monotonic = monotonic
        self._process_time = process_time
        self._rss_reader = _read_rss_bytes if rss_reader is None else rss_reader
        self._timestamp_source = _utc_timestamp if timestamp_source is None else timestamp_source
        self._nvml = _NvmlProcessMemory(module_loader)
        self._lock = threading.Lock()
        self._previous_wall_time: float | None = None
        self._previous_process_time: float | None = None
        self._sample_count = 0

    @property
    def sample_count(self) -> int:
        return self._sample_count

    @property
    def nvml_initialization_attempted(self) -> bool:
        return self._nvml.initialization_attempted

    async def sample(self) -> dict[str, object]:
        """Return one portable process document without blocking the ASGI loop."""

        return await asyncio.to_thread(self._sample_sync)

    async def close(self) -> None:
        """Release NVML only when demand caused it to be initialized."""

        await asyncio.to_thread(self._close_sync)

    def _sample_sync(self) -> dict[str, object]:
        with self._lock:
            wall_time = self._monotonic()
            process_time = self._process_time()
            cpu_percent = self._cpu_percent(wall_time, process_time)
            rss_bytes = self._rss_reader(self._pid)
            gpu = self._nvml.sample(self._pid)
            self._sample_count += 1
            return {
                "schema": PROCESS_METRICS_SCHEMA,
                "sampled_at": self._timestamp_source(),
                "pid": self._pid,
                "cpu_percent": cpu_percent,
                "rss_bytes": rss_bytes,
                "gpu_memory_bytes": gpu.memory_bytes,
                "gpu_memory_available": gpu.available,
                "gpu_memory_unavailable_reason": gpu.unavailable_reason,
                "gpu_device_count": gpu.device_count,
            }

    def _cpu_percent(self, wall_time: float, process_time: float) -> float:
        previous_wall = self._previous_wall_time
        previous_process = self._previous_process_time
        self._previous_wall_time = wall_time
        self._previous_process_time = process_time
        if previous_wall is None or previous_process is None:
            return 0.0
        elapsed = wall_time - previous_wall
        consumed = process_time - previous_process
        if elapsed <= 0.0 or consumed <= 0.0:
            return 0.0
        return max(0.0, consumed / elapsed * 100.0)

    def _close_sync(self) -> None:
        with self._lock:
            self._nvml.close()


class _NvmlProcessMemory:
    """A lazy, optional NVML reader with no subprocess fallback."""

    _COMPUTE_QUERIES = (
        "nvmlDeviceGetComputeRunningProcesses_v3",
        "nvmlDeviceGetComputeRunningProcesses_v2",
        "nvmlDeviceGetComputeRunningProcesses",
    )
    _GRAPHICS_QUERIES = (
        "nvmlDeviceGetGraphicsRunningProcesses_v3",
        "nvmlDeviceGetGraphicsRunningProcesses_v2",
        "nvmlDeviceGetGraphicsRunningProcesses",
    )

    def __init__(self, module_loader: _ModuleLoader) -> None:
        self._module_loader = module_loader
        self._module: ModuleType | None = None
        self._initialization_attempted = False
        self._initialized = False
        self._unavailable_reason: str | None = None

    @property
    def initialization_attempted(self) -> bool:
        return self._initialization_attempted

    def sample(self, pid: int) -> _GpuMemorySample:
        module = self._ensure_initialized()
        if module is None:
            return self._unavailable(self._unavailable_reason or "nvml_unavailable")
        count_function = _first_callable(module, ("nvmlDeviceGetCount_v2", "nvmlDeviceGetCount"))
        handle_function = _first_callable(module, ("nvmlDeviceGetHandleByIndex_v2", "nvmlDeviceGetHandleByIndex"))
        compute_query = _first_callable(module, self._COMPUTE_QUERIES)
        graphics_query = _first_callable(module, self._GRAPHICS_QUERIES)
        if count_function is None or handle_function is None or compute_query is None and graphics_query is None:
            return self._unavailable("nvml_api_unavailable")
        try:
            raw_device_count = count_function()
            if not _is_nonnegative_int(raw_device_count):
                raise ValueError("NVML returned an invalid device count")
            device_count = raw_device_count
        except Exception:
            return self._unavailable("nvml_query_failed")
        if device_count == 0:
            return _GpuMemorySample(True, 0, 0, None)

        sentinel = getattr(module, "NVML_VALUE_NOT_AVAILABLE", None)
        total = 0
        successful_queries = 0
        matching_value_unavailable = False
        for index in range(device_count):
            try:
                handle = handle_function(index)
            except Exception:
                continue
            device_values: list[int] = []
            for query in (compute_query, graphics_query):
                if query is None:
                    continue
                try:
                    records = query(handle)
                except Exception:
                    continue
                if not isinstance(records, Sequence) or isinstance(records, (str, bytes, bytearray)):
                    continue
                successful_queries += 1
                for record in records:
                    record_pid = getattr(record, "pid", None)
                    if record_pid != pid:
                        continue
                    used = getattr(record, "usedGpuMemory", None)
                    if used == sentinel or not _is_nonnegative_int(used):
                        matching_value_unavailable = True
                        continue
                    device_values.append(used)
            if device_values:
                # Compute and graphics queries can report the same allocation.
                total += max(device_values)
        if successful_queries == 0:
            return _GpuMemorySample(False, None, device_count, "nvml_query_failed")
        if matching_value_unavailable and total == 0:
            return _GpuMemorySample(False, None, device_count, "nvml_process_memory_unavailable")
        return _GpuMemorySample(True, total, device_count, None)

    def close(self) -> None:
        module = self._module
        if module is None or not self._initialized:
            return
        shutdown = _first_callable(module, ("nvmlShutdown",))
        if shutdown is not None:
            with suppress(Exception):
                shutdown()
        self._initialized = False

    def _ensure_initialized(self) -> ModuleType | None:
        if self._initialization_attempted:
            return self._module if self._initialized else None
        self._initialization_attempted = True
        try:
            module = self._module_loader("pynvml")
        except ModuleNotFoundError:
            self._unavailable_reason = "pynvml_not_installed"
            return None
        except Exception:
            self._unavailable_reason = "pynvml_import_failed"
            return None
        initialize = _first_callable(module, ("nvmlInit",))
        if initialize is None:
            self._unavailable_reason = "nvml_api_unavailable"
            return None
        try:
            initialize()
        except Exception:
            self._unavailable_reason = "nvml_initialization_failed"
            return None
        self._module = module
        self._initialized = True
        return module

    @staticmethod
    def _unavailable(reason: str) -> _GpuMemorySample:
        return _GpuMemorySample(False, None, None, reason)


def _first_callable(value: object, names: Sequence[str]) -> Callable[..., object] | None:
    for name in names:
        candidate = getattr(value, name, None)
        if callable(candidate):
            return cast(Callable[..., object], candidate)
    return None


def _is_nonnegative_int(value: object) -> TypeGuard[int]:
    return type(value) is int and value >= 0


def _read_rss_bytes(pid: int) -> int:
    """Read the current Linux resident set without an optional dependency."""

    with open(f"/proc/{pid}/statm", encoding="ascii") as stream:
        fields = stream.read(256).split()
    if len(fields) < 2 or not fields[1].isdigit():
        raise RuntimeError("the process resident-set counter is unavailable")
    page_size = os.sysconf("SC_PAGE_SIZE")
    if type(page_size) is not int or page_size <= 0:
        raise RuntimeError("the process memory page size is unavailable")
    return int(fields[1]) * page_size


def _utc_timestamp() -> str:
    return datetime.now(UTC).isoformat().replace("+00:00", "Z")


__all__ = ("PROCESS_METRICS_SCHEMA", "ProcessMetricsSampler")
