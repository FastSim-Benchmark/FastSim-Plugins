from __future__ import annotations

import os
from types import ModuleType, SimpleNamespace

import pytest
from fastapi.testclient import TestClient

from fastsim_plugin_server import create_http_app
from fastsim_plugin_server.metrics import PROCESS_METRICS_SCHEMA, ProcessMetricsSampler


@pytest.mark.asyncio
async def test_sampler_is_cold_until_requested_and_reports_stable_nvml_absence() -> None:
    wall_times = iter((10.0, 12.0))
    process_times = iter((4.0, 4.5))
    rss_calls: list[int] = []
    import_calls: list[str] = []

    def read_rss(pid: int) -> int:
        rss_calls.append(pid)
        return 4096

    def missing_module(name: str) -> ModuleType:
        import_calls.append(name)
        raise ModuleNotFoundError(name)

    sampler = ProcessMetricsSampler(
        pid=42,
        monotonic=lambda: next(wall_times),
        process_time=lambda: next(process_times),
        rss_reader=read_rss,
        module_loader=missing_module,
        timestamp_source=lambda: "2026-08-27T00:00:00Z",
    )

    assert sampler.sample_count == 0
    assert sampler.nvml_initialization_attempted is False
    assert rss_calls == []
    assert import_calls == []

    first = await sampler.sample()
    assert first == {
        "schema": PROCESS_METRICS_SCHEMA,
        "sampled_at": "2026-08-27T00:00:00Z",
        "pid": 42,
        "cpu_percent": 0.0,
        "rss_bytes": 4096,
        "gpu_memory_bytes": None,
        "gpu_memory_available": False,
        "gpu_memory_unavailable_reason": "pynvml_not_installed",
        "gpu_device_count": None,
    }
    second = await sampler.sample()
    assert second["cpu_percent"] == pytest.approx(25.0)
    assert rss_calls == [42, 42]
    assert import_calls == ["pynvml"]
    assert sampler.sample_count == 2


@pytest.mark.asyncio
async def test_nvml_aggregates_current_pid_without_double_counting_graphics_view() -> None:
    calls: list[object] = []
    module = ModuleType("pynvml")
    module.NVML_VALUE_NOT_AVAILABLE = 2**64 - 1
    module.nvmlInit = lambda: calls.append("init")
    module.nvmlShutdown = lambda: calls.append("shutdown")
    module.nvmlDeviceGetCount = lambda: 2
    module.nvmlDeviceGetHandleByIndex = lambda index: index

    def compute(handle: int) -> list[SimpleNamespace]:
        calls.append(("compute", handle))
        memory = 100 if handle == 0 else 300
        return [SimpleNamespace(pid=42, usedGpuMemory=memory), SimpleNamespace(pid=7, usedGpuMemory=999)]

    def graphics(handle: int) -> list[SimpleNamespace]:
        calls.append(("graphics", handle))
        memory = 100 if handle == 0 else 250
        return [SimpleNamespace(pid=42, usedGpuMemory=memory)]

    module.nvmlDeviceGetComputeRunningProcesses = compute
    module.nvmlDeviceGetGraphicsRunningProcesses = graphics
    loader_calls: list[str] = []

    def load(name: str) -> ModuleType:
        loader_calls.append(name)
        return module

    sampler = ProcessMetricsSampler(
        pid=42,
        monotonic=lambda: 1.0,
        process_time=lambda: 1.0,
        rss_reader=lambda _: 8192,
        module_loader=load,
        timestamp_source=lambda: "2026-08-27T00:00:00Z",
    )
    document = await sampler.sample()

    assert document["gpu_memory_available"] is True
    assert document["gpu_memory_bytes"] == 400
    assert document["gpu_device_count"] == 2
    assert document["gpu_memory_unavailable_reason"] is None
    assert loader_calls == ["pynvml"]
    assert calls.count("init") == 1

    await sampler.close()
    assert calls.count("shutdown") == 1


def test_process_metrics_http_surface_is_server_scoped_and_idle_readable() -> None:
    api = create_http_app()
    controller = api.state.fastsim_controller
    def missing_nvml(_name):
        raise ModuleNotFoundError("NVML absent in this fixture")
    controller.process_metrics._nvml._module_loader = missing_nvml
    assert controller.process_metrics.sample_count == 0
    assert controller.process_metrics.nvml_initialization_attempted is False

    with TestClient(api, base_url="http://127.0.0.1:8000") as client:
        discovery = client.get("/api/v1").json()
        capabilities = client.get("/api/v1/capabilities").json()
        assert discovery["process_metrics"] == "/api/v1/metrics/process"
        assert capabilities["reads"]["process_metrics"] is True
        assert capabilities["features"]["metrics"] == {
            "enabled": True,
            "schema": PROCESS_METRICS_SCHEMA,
            "scope": "server_process",
            "endpoint": "/api/v1/metrics/process",
            "realtime_channel": "metrics",
            "default_hz": 1.0,
            "max_hz": 5.0,
            "demand_driven": True,
            "gpu_memory_provider": "optional_nvml",
        }
        assert controller.process_metrics.sample_count == 0
        assert controller.process_metrics.nvml_initialization_attempted is False
        assert client.get("/api/v1/launch").json()["slot_state"] == "idle"

        response = client.get("/api/v1/metrics/process")
        assert response.status_code == 200
        assert response.headers["cache-control"] == "no-store"
        document = response.json()
        assert document["schema"] == PROCESS_METRICS_SCHEMA
        assert document["pid"] == os.getpid()
        assert isinstance(document["cpu_percent"], float)
        assert document["cpu_percent"] >= 0.0
        assert isinstance(document["rss_bytes"], int)
        assert document["rss_bytes"] > 0
        assert document["gpu_memory_bytes"] is None
        assert document["gpu_memory_available"] is False
        assert document["gpu_memory_unavailable_reason"] == "pynvml_not_installed"
        assert document["gpu_device_count"] is None
        assert controller.process_metrics.sample_count == 1

        openapi = client.get("/api/v1/openapi.json").json()
        assert "/api/v1/metrics/process" in openapi["paths"]
