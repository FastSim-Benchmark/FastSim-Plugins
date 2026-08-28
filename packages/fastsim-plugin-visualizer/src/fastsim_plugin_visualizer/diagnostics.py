"""Pay-for-play process-tree diagnostics for the Visualizer workstation."""

from __future__ import annotations

import importlib
import os
import time
from contextlib import suppress
from dataclasses import dataclass
from pathlib import Path
from types import ModuleType


@dataclass(frozen=True, slots=True)
class ProcessSample:
    captured_monotonic_s: float
    cpu_percent: float
    rss_bytes: int
    gpu_memory_bytes: int | None
    gpu_memory_available: bool
    process_count: int


class ProcessTreeSampler:
    """Sample only while Visualizer telemetry is enabled.

    Isaac rendering commonly lives in a worker process, so sampling only the FastSim
    parent would under-report both memory and GPU use.  Linux ``/proc`` supplies the
    process tree without introducing a mandatory psutil dependency; NVML remains an
    optional, lazily imported enhancement.
    """

    def __init__(self, *, gpu_interval_s: float = 1.0, process_tree_interval_s: float = 1.0) -> None:
        self._root_pid = os.getpid()
        self._clock_ticks = int(os.sysconf("SC_CLK_TCK"))
        self._page_size = int(os.sysconf("SC_PAGE_SIZE"))
        self._previous_wall: float | None = None
        self._previous_cpu_s: float | None = None
        self._gpu_interval_s = gpu_interval_s
        self._gpu_last_time = float("-inf")
        self._gpu_last_value: int | None = None
        self._nvml: ModuleType | None = None
        self._nvml_attempted = False
        self._process_tree_interval_s = process_tree_interval_s
        self._process_tree_last_time = float("-inf")
        self._cached_pids: tuple[int, ...] = (self._root_pid,)

    def sample(self) -> ProcessSample:
        now = time.monotonic()
        if now - self._process_tree_last_time >= self._process_tree_interval_s:
            self._process_tree_last_time = now
            self._cached_pids = _process_tree(self._root_pid)
        pids = self._cached_pids
        cpu_s = 0.0
        rss_bytes = 0
        live_pids: set[int] = set()
        for pid in pids:
            value = _process_usage(pid, self._clock_ticks, self._page_size)
            if value is None:
                continue
            process_cpu_s, process_rss_bytes = value
            cpu_s += process_cpu_s
            rss_bytes += process_rss_bytes
            live_pids.add(pid)
        cpu_percent = 0.0
        if self._previous_wall is not None and self._previous_cpu_s is not None:
            elapsed = now - self._previous_wall
            if elapsed > 0.0:
                cpu_percent = max(0.0, 100.0 * (cpu_s - self._previous_cpu_s) / elapsed)
        self._previous_wall = now
        self._previous_cpu_s = cpu_s
        if now - self._gpu_last_time >= self._gpu_interval_s:
            self._gpu_last_time = now
            self._gpu_last_value = self._gpu_memory(live_pids)
        return ProcessSample(
            captured_monotonic_s=now,
            cpu_percent=cpu_percent,
            rss_bytes=rss_bytes,
            gpu_memory_bytes=self._gpu_last_value,
            gpu_memory_available=self._nvml is not None,
            process_count=len(live_pids),
        )

    def close(self) -> None:
        module, self._nvml = self._nvml, None
        if module is not None:
            shutdown = getattr(module, "nvmlShutdown", None)
            if callable(shutdown):
                with suppress(Exception):
                    shutdown()

    def _gpu_memory(self, pids: set[int]) -> int | None:
        module = self._nvml_module()
        if module is None:
            return None
        try:
            count = int(module.nvmlDeviceGetCount())
            total = 0
            matched = False
            for index in range(count):
                handle = module.nvmlDeviceGetHandleByIndex(index)
                seen: set[int] = set()
                for getter_names in (
                    (
                        "nvmlDeviceGetComputeRunningProcesses_v3",
                        "nvmlDeviceGetComputeRunningProcesses_v2",
                        "nvmlDeviceGetComputeRunningProcesses",
                    ),
                    (
                        "nvmlDeviceGetGraphicsRunningProcesses_v3",
                        "nvmlDeviceGetGraphicsRunningProcesses_v2",
                        "nvmlDeviceGetGraphicsRunningProcesses",
                    ),
                ):
                    records = None
                    for getter_name in getter_names:
                        getter = getattr(module, getter_name, None)
                        if not callable(getter):
                            continue
                        try:
                            records = getter(handle)
                        except Exception:
                            continue
                        break
                    for record in records or ():
                        pid = getattr(record, "pid", None)
                        if pid in pids and pid not in seen:
                            memory = getattr(record, "usedGpuMemory", None)
                            if type(memory) is int and memory >= 0:
                                total += memory
                                matched = True
                                seen.add(pid)
            return total if matched else 0
        except Exception:
            return None

    def _nvml_module(self) -> ModuleType | None:
        if self._nvml_attempted:
            return self._nvml
        self._nvml_attempted = True
        try:
            module = importlib.import_module("pynvml")
            module.nvmlInit()
        except Exception:
            return None
        self._nvml = module
        return module


def _process_tree(root_pid: int) -> tuple[int, ...]:
    pending = [root_pid]
    visited: set[int] = set()
    while pending and len(visited) < 4_096:
        pid = pending.pop()
        if pid in visited:
            continue
        visited.add(pid)
        # A subprocess belongs to the Linux thread that created it. Isaac's worker
        # is started from a FastSim background thread, so reading only
        # ``task/<pid>/children`` silently misses the renderer process.
        try:
            task_directories = tuple(Path(f"/proc/{pid}/task").iterdir())
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        for task_directory in task_directories:
            try:
                text = (task_directory / "children").read_text(encoding="ascii")
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            for value in text.split():
                try:
                    child = int(value)
                except ValueError:
                    continue
                if child > 0 and child not in visited:
                    pending.append(child)
    return tuple(sorted(visited))


def _process_usage(pid: int, clock_ticks: int, page_size: int) -> tuple[float, int] | None:
    try:
        stat = Path(f"/proc/{pid}/stat").read_text(encoding="ascii")
        statm = Path(f"/proc/{pid}/statm").read_text(encoding="ascii")
    except (FileNotFoundError, PermissionError, ProcessLookupError):
        return None
    # The command name may contain spaces or parentheses, so fields begin only
    # after the final ') '.  Linux stat fields 14 and 15 are then offsets 11/12.
    closing = stat.rfind(") ")
    if closing < 0:
        return None
    fields = stat[closing + 2 :].split()
    pages = statm.split()
    if len(fields) <= 12 or len(pages) <= 1:
        return None
    try:
        cpu_s = (int(fields[11]) + int(fields[12])) / clock_ticks
        rss_bytes = int(pages[1]) * page_size
    except ValueError:
        return None
    return cpu_s, max(0, rss_bytes)


__all__ = ("ProcessSample", "ProcessTreeSampler")
