"""Demand-only OS-visible machine telemetry, independent of simulation stepping."""

from __future__ import annotations

import asyncio
import csv
import io
import shutil
import time
from contextlib import suppress
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

HOST_METRICS_SCHEMA = "fastsim-host-metrics/1"
_GPU_OUTPUT_LIMIT = 64 * 1024


def _read_cpu_counters() -> tuple[int, int]:
    with Path("/proc/stat").open(encoding="ascii") as source:
        fields = source.readline(4096).split()
    if not fields or fields[0] != "cpu" or len(fields) < 5:
        raise ValueError("aggregate CPU counters unavailable")
    counters = [int(value) for value in fields[1:9]]
    # guest/guest_nice are already included in user/nice and must not be added.
    total = sum(counters)
    idle = counters[3] + (counters[4] if len(counters) > 4 else 0)
    return total, idle


def _cpu_model() -> str | None:
    with Path("/proc/cpuinfo").open(encoding="utf-8") as source:
        text = source.read(256 * 1024)
    for line in text.splitlines():
        key, separator, value = line.partition(":")
        if separator and key.strip().lower() in {"model name", "hardware"} and value.strip():
            return value.strip()[:256]
    return None


def _read_machine() -> tuple[dict[str, object], dict[str, object]]:
    cpu: dict[str, object] = {"model": None, "utilization_percent": None}
    memory: dict[str, object] = {"used_bytes": None, "total_bytes": None}
    with suppress(OSError, UnicodeError, ValueError):
        cpu["model"] = _cpu_model()
    try:
        before_total, before_idle = _read_cpu_counters()
        time.sleep(0.1)
        after_total, after_idle = _read_cpu_counters()
        total, idle = after_total - before_total, after_idle - before_idle
        if total <= 0 or not 0 <= idle <= total:
            raise ValueError("CPU counters have no usable interval")
        cpu["utilization_percent"] = round(100.0 * (total - idle) / total, 2)
    except (OSError, UnicodeError, ValueError):
        pass
    try:
        with Path("/proc/meminfo").open(encoding="ascii") as source:
            text = source.read(32 * 1024)
        values = {line.split(":", 1)[0]: line.split(":", 1)[1].split() for line in text.splitlines() if ":" in line}
        total_value, available_value = values["MemTotal"], values["MemAvailable"]
        if total_value[1:] != ["kB"] or available_value[1:] != ["kB"]:
            raise ValueError("unexpected memory counter unit")
        total, available = int(total_value[0]) * 1024, int(available_value[0]) * 1024
        if total <= 0 or not 0 <= available <= total:
            raise ValueError("invalid memory counters")
        memory.update(used_bytes=total - available, total_bytes=total)
    except (OSError, UnicodeError, ValueError, KeyError, IndexError):
        pass
    return cpu, memory


def _gpu_rows(raw: bytes) -> list[dict[str, object]]:
    text = raw.decode("utf-8", errors="strict")
    result: list[dict[str, object]] = []
    for row in csv.reader(io.StringIO(text)):
        if not row:
            continue
        if len(row) != 4 or len(result) >= 128:
            raise ValueError("invalid GPU inventory")
        identity, model, used, total = (value.strip() for value in row)
        if not identity or not model or len(identity) > 256 or len(model) > 256:
            raise ValueError("invalid GPU identity")
        used_bytes: int | None = None
        total_bytes: int | None = None
        try:
            used_bytes, total_bytes = int(used) * 1024 * 1024, int(total) * 1024 * 1024
            if not 0 <= used_bytes <= total_bytes or total_bytes <= 0:
                raise ValueError("invalid GPU memory")
        except ValueError:
            used_bytes, total_bytes = None, None
        result.append(
            {
                "id": identity,
                "model": model,
                "memory_used_bytes": used_bytes,
                "memory_total_bytes": total_bytes,
            }
        )
    return result


async def _read_gpus() -> tuple[list[dict[str, object]], str | None]:
    executable = shutil.which("nvidia-smi")
    if executable is None:
        return [], "NVIDIA telemetry unavailable: nvidia-smi is not installed; other GPU vendors are not enumerated."
    process = None
    try:
        async with asyncio.timeout(1.0):
            process = await asyncio.create_subprocess_exec(
                executable,
                "--query-gpu=uuid,name,memory.used,memory.total",
                "--format=csv,noheader,nounits",
                stdout=asyncio.subprocess.PIPE,
                stderr=asyncio.subprocess.DEVNULL,
            )
            assert process.stdout is not None
            try:
                raw = await process.stdout.readexactly(_GPU_OUTPUT_LIMIT + 1)
            except asyncio.IncompleteReadError as exc:
                raw = exc.partial
            if len(raw) > _GPU_OUTPUT_LIMIT:
                raise ValueError("GPU telemetry exceeds its output limit")
            if await process.wait() != 0:
                raise ValueError("GPU telemetry command failed")
            return _gpu_rows(raw), None
    except (OSError, ValueError, UnicodeError, TimeoutError):
        return [], "NVIDIA telemetry unavailable: driver query failed, exceeded its bounds, or timed out."
    finally:
        if process is not None and process.returncode is None:
            with suppress(ProcessLookupError):
                process.kill()
            await asyncio.shield(process.wait())


class HostMetricsSampler:
    """One second cache with serialized demand sampling and no background worker."""

    def __init__(self) -> None:
        self._lock = asyncio.Lock()
        self._cached: dict[str, Any] | None = None
        self._sampled_at = 0.0

    async def sample(self) -> dict[str, Any]:
        async with self._lock:
            if self._cached is not None and time.monotonic() - self._sampled_at < 1.0:
                return self._cached
            machine, (gpus, gpu_reason) = await asyncio.gather(asyncio.to_thread(_read_machine), _read_gpus())
            cpu, memory = machine
            limitations = [
                "OS-visible aggregate CPU and RAM from Linux /proc; these may describe the host in a container, "
                "not its cgroup quota or this Server process.",
                "GPU values cover NVIDIA devices visible to the service; visibility, MIG and driver permissions "
                "can differ from the physical machine. GPU utilization is not sampled.",
            ]
            if cpu["utilization_percent"] is None:
                limitations.append(
                    "CPU utilization unavailable: aggregate counters or a valid sampling interval are absent."
                )
            if cpu["model"] is None:
                limitations.append("CPU model unavailable: the OS did not publish a supported processor model field.")
            if memory["total_bytes"] is None:
                limitations.append(
                    "RAM telemetry unavailable: Linux MemTotal/MemAvailable counters are absent or invalid."
                )
            if gpu_reason is not None:
                limitations.append(gpu_reason)
            if any(gpu["memory_total_bytes"] is None for gpu in gpus):
                limitations.append("One or more visible GPUs did not report usable memory counters.")
            document = {
                "schema": HOST_METRICS_SCHEMA,
                "sampled_at": datetime.now(UTC).isoformat().replace("+00:00", "Z"),
                "scope": "os_visible",
                "cpu": cpu,
                "memory": memory,
                "gpus": gpus,
                "availability": {
                    "cpu": "available" if cpu["utilization_percent"] is not None else "unavailable",
                    "memory": "available" if memory["total_bytes"] is not None else "unavailable",
                    "gpu": "available" if gpu_reason is None else "unavailable",
                },
                "limitations": limitations,
            }
            self._cached = document
            self._sampled_at = time.monotonic()
            return document
