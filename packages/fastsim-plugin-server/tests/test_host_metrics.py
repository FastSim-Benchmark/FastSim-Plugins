from __future__ import annotations

import asyncio
import sys
import threading
from typing import Any

import httpx
import pytest
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app, host_metrics


async def test_sampler_is_demand_only_single_flight_cached_and_off_loop(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[int] = []
    loop_thread = threading.get_ident()

    def machine() -> Any:
        calls.append(threading.get_ident())
        return {"model": "Synthetic CPU", "utilization_percent": 12.5}, {"used_bytes": 20, "total_bytes": 100}

    async def gpus() -> Any:
        await asyncio.sleep(0.01)
        return [{"id": "gpu-1", "model": "Synthetic GPU", "memory_used_bytes": 5, "memory_total_bytes": 10}], None

    monkeypatch.setattr(host_metrics, "_read_machine", machine)
    monkeypatch.setattr(host_metrics, "_read_gpus", gpus)
    sampler = host_metrics.HostMetricsSampler()
    assert calls == []
    first, second = await asyncio.gather(sampler.sample(), sampler.sample())
    assert first is second
    assert calls and calls[0] != loop_thread
    assert len(calls) == 1
    assert first["scope"] == "os_visible"
    assert first["schema"] == "fastsim-host-metrics/1"
    assert first["availability"] == {"cpu": "available", "memory": "available", "gpu": "available"}
    assert first["memory"] == {"used_bytes": 20, "total_bytes": 100}
    await asyncio.sleep(0.02)
    assert len(calls) == 1
    sampler._sampled_at -= 2
    await sampler.sample()
    assert len(calls) == 2


async def test_unavailable_telemetry_has_nulls_and_reasons_not_fake_zero(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        host_metrics,
        "_read_machine",
        lambda: (
            {"model": None, "utilization_percent": None},
            {"used_bytes": None, "total_bytes": None},
        ),
    )
    monkeypatch.setattr(host_metrics.shutil, "which", lambda _: None)
    value = await host_metrics.HostMetricsSampler().sample()
    assert value["availability"] == {"cpu": "unavailable", "memory": "unavailable", "gpu": "unavailable"}
    assert value["cpu"]["utilization_percent"] is None
    assert value["memory"]["used_bytes"] is None
    assert value["gpus"] == []
    assert len(value["limitations"]) >= 5


def test_gpu_inventory_models_mib_to_bytes_and_missing_counters() -> None:
    rows = host_metrics._gpu_rows(b"GPU-1, NVIDIA Test GPU, 123, 4096\nGPU-2, Other GPU, [N/A], 4096\n")
    assert rows[0] == {
        "id": "GPU-1",
        "model": "NVIDIA Test GPU",
        "memory_used_bytes": 123 * 1024**2,
        "memory_total_bytes": 4096 * 1024**2,
    }
    assert rows[1]["memory_used_bytes"] is None
    assert rows[1]["memory_total_bytes"] is None


@pytest.mark.parametrize("mode", ["timeout", "cancel", "oversized"])
async def test_gpu_subprocess_is_killed_and_reaped_on_timeout_cancel_or_oversize(
    monkeypatch: pytest.MonkeyPatch,
    mode: str,
) -> None:
    original = asyncio.create_subprocess_exec
    processes: list[Any] = []
    started = asyncio.Event()

    async def launch(*args: Any, **kwargs: Any) -> Any:
        source = "import time; time.sleep(10)"
        if mode == "oversized":
            source = "import sys,time; sys.stdout.write('x'*70000); sys.stdout.flush(); time.sleep(10)"
        process = await original(sys.executable, "-c", source, **kwargs)
        processes.append(process)
        started.set()
        return process

    monkeypatch.setattr(host_metrics.shutil, "which", lambda _: sys.executable)
    monkeypatch.setattr(host_metrics.asyncio, "create_subprocess_exec", launch)
    task = asyncio.create_task(host_metrics._read_gpus())
    await started.wait()
    if mode == "cancel":
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
    else:
        rows, reason = await asyncio.wait_for(task, timeout=2)
        assert rows == [] and reason is not None
    assert processes[0].returncode is not None


async def test_host_endpoint_is_authenticated_direct_and_has_no_run_requirement(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    token = "private-host-metrics-personal-token-32-chars"
    document = {"schema": "fastsim-host-metrics/1", "scope": "os_visible", "cpu": {"utilization_percent": None}}
    calls = []

    async def sample(self: Any) -> Any:
        calls.append(True)
        return document

    monkeypatch.setattr(host_metrics.HostMetricsSampler, "sample", sample)
    api = create_http_app(FakeApplication(), settings=ServerSettings(bearer_token=token, media_mode="snapshot"))
    async with httpx.AsyncClient(transport=httpx.ASGITransport(app=api), base_url="http://127.0.0.1:8000") as client:
        assert (await client.get("/api/v1/host/metrics")).status_code == 401
        assert calls == []
        response = await client.get("/api/v1/host/metrics", headers={"Authorization": f"Bearer {token}"})
        assert response.status_code == 200
        assert response.json() == document
        assert response.headers["cache-control"] == "no-store"
        assert calls == [True]
