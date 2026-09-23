from __future__ import annotations

import asyncio
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient
from test_realtime import _ORIGIN, _prepare
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.performance import PerformanceCollector, simulation_document


def snapshot(**changes):
    values = dict(
        run_id="demo",
        generation=1,
        epoch="world:1",
        sim_tick=10,
        sim_time_s=0.5,
        provider_supported=True,
        enabled=True,
        unavailable_reason=None,
        counters=(SimpleNamespace(name="frame", count=10, total_ns=12_500_000),),
    )
    return SimpleNamespace(**(values | changes))


def add_observation_api(fake):
    calls = []
    fake.performance_enabled = False

    async def observe(observer_id, lease_seconds=5.0, timeout=None):
        calls.append(("observe", observer_id, lease_seconds))
        fake.performance_enabled = True

    async def stop(observer_id, timeout=None):
        calls.append(("stop", observer_id))
        fake.performance_enabled = False

    fake.observe_performance = observe
    fake.stop_performance_observation = stop
    return calls


@pytest.mark.asyncio
async def test_exact_clock_success_error_and_late_epoch_fence():
    clock = iter((10, 35, 40, 50, 60, 80, 100, 120))
    collector = PerformanceCollector(clock_ns=lambda: next(clock), process_clock=lambda: 2.5, monotonic=lambda: 10)
    assert collector.begin("video_frame_prepare") is None
    assert collector._expiry is None and collector._observer is None
    collector.demand(encoder_enabled=False)
    old_epoch = collector.snapshot()["epoch"]
    with collector.measure("video_frame_prepare"):
        pass
    with pytest.raises(ValueError), collector.measure("http_serialize"):
        raise ValueError("test error")
    late = collector.begin("video_frame_prepare")
    view = collector.snapshot()
    assert view["counters"] == [{"name": "video_frame_prepare", "count": 1, "total_ms": 25 / 1e6}]
    assert view["errors"] == [{"name": "http_serialize", "count": 1}]
    assert view["process_cpu_ms_total"] == 2500
    assert view["sampled_monotonic_ms"] == 10000
    collector._expire(collector._lease_serial)
    collector.demand(encoder_enabled=False)
    assert collector.snapshot()["epoch"] != old_epoch
    collector.finish("video_frame_prepare", late)
    assert collector.snapshot()["counters"] == []
    collector.close()
    collector.demand(encoder_enabled=False)
    assert not collector.active and collector._expiry is None


@pytest.mark.asyncio
async def test_lease_is_single_flight_and_stale_expiry_cannot_disable_new_demand():
    trace = []

    class Observer:
        def __init__(self, collector):
            trace.append("create")

        def start(self):
            trace.append("start")
            return {"available": True, "reason": None}

        def close(self):
            trace.append("close")

    collector = PerformanceCollector(observer_factory=Observer, lease_s=0.015)
    collector.demand(encoder_enabled=True)
    serial = collector._lease_serial
    collector.demand(encoder_enabled=True)
    collector._expire(serial)
    assert collector.active and trace == ["create", "start"]
    await asyncio.sleep(0.04)
    assert not collector.active and trace == ["create", "start", "close"]
    collector.demand(encoder_enabled=True)
    assert trace == ["create", "start", "close", "create", "start"]
    collector.close()
    collector.close()
    assert trace.count("close") == 2


@pytest.mark.asyncio
async def test_public_run_reset_fence_discards_late_stage_work_not_process_totals():
    collector = PerformanceCollector(process_clock=lambda: 4.0)
    collector.demand(encoder_enabled=False)
    collector.fence((2, "run", 1, "provider:1"))
    with collector.measure("video_frame_prepare"):
        pass
    late = collector.begin("webrtc_encode")
    old = collector.snapshot()["epoch"]
    collector.fence((2, "run", 2, "provider:2"))
    collector.finish("webrtc_encode", late)
    view = collector.snapshot()
    assert view["epoch"] != old and view["counters"] == []
    assert view["process_cpu_ms_total"] == 4000
    collector.fence((2, "run", 2, "provider:2"))
    assert collector.snapshot()["epoch"] == view["epoch"]
    collector.close()


def test_projection_retains_core_counters_when_optional_provider_is_unsupported():
    result = simulation_document(
        snapshot(
            provider_supported=False,
            unavailable_reason="provider World does not expose world.performance@1",
        ),
        run_id="demo",
    )
    assert result["available"] is True
    assert result["provider_supported"] is False
    assert result["counters"] == [{"name": "frame", "count": 10, "total_ms": 12.5}]


def test_projection_preserves_supported_zero_counters_distinct_from_missing():
    result = simulation_document(
        snapshot(counters=(SimpleNamespace(name="camera_render", count=0, total_ns=0),)),
        run_id="demo",
    )
    assert result["counters"] == [{"name": "camera_render", "count": 0, "total_ms": 0}]


@pytest.mark.parametrize(
    "changes",
    [
        {"run_id": "old-run"},
        {"generation": True},
        {"sim_time_s": float("nan")},
        {"counters": (SimpleNamespace(name="frame", count=-1, total_ns=10),)},
        {"counters": (SimpleNamespace(name="frame", count=0, total_ns=10),)},
        {"counters": (SimpleNamespace(name="frame", count=1, total_ns=10),) * 2},
        {"counters": (SimpleNamespace(name="bad/path", count=1, total_ns=10),)},
    ],
)
def test_invalid_or_stale_public_projection_is_unavailable(changes):
    assert simulation_document(snapshot(**changes), run_id="demo") == {
        "available": False,
        "enabled": None,
        "reason": "invalid_performance_snapshot",
        "counters": [],
    }


def test_idle_endpoint_is_authenticated_cold_and_never_opens_simulation():
    api = create_http_app(settings=ServerSettings(bearer_token="t" * 32, media_mode="snapshot"))
    collector = api.state.fastsim_controller.performance
    with TestClient(api, base_url=_ORIGIN) as client:
        assert client.get("/api/v1/metrics/performance").status_code == 401
        assert not collector.active and collector._observer is None
        client.headers["Authorization"] = "Bearer " + "t" * 32
        assert client.get("/api/v1").json()["performance_metrics"] == "/api/v1/metrics/performance"
        assert client.get("/api/v1/capabilities").json()["features"]["performance_metrics"] is True
        assert not collector.active
        assert "/api/v1/metrics/performance" in client.get("/api/v1/openapi.json").json()["paths"]
        response = client.get("/api/v1/metrics/performance")
        assert response.status_code == 200
        assert response.headers["cache-control"] == "no-store"
        view = response.json()
        assert view["simulation"] == {
            "available": False,
            "enabled": False,
            "reason": "run_not_configured",
            "counters": [],
        }
        assert view["server"]["scope"] == "all_server_clients"
        assert view["server"]["counters"] == []
        assert view["server"]["encoder"] == {"available": False, "reason": "no_performance_demand"}
        assert view["server"]["process_cpu_ms_total"] is None
        assert view["server"]["sampled_monotonic_ms"] is None
        client.get("/api/v1/launch")
        view = client.get("/api/v1/metrics/performance").json()
        assert view["server"]["counters"] == [] and not collector.active
        assert api.state.fastsim_controller.application_opened is False
    assert not collector.active and collector._expiry is None


def test_performance_uses_optional_public_method_and_never_captures_camera():
    fake = FakeApplication()
    fake.run_id = "demo"
    observation = add_observation_api(fake)
    calls = []

    async def performance(timeout=None):
        calls.append(timeout)
        return snapshot()

    async def camera(*args, **kwargs):
        pytest.fail("performance reads must not capture cameras")

    fake.performance = performance
    fake.camera_rgb = camera
    api = create_http_app(fake, settings=ServerSettings(media_mode="snapshot"))
    with TestClient(api, base_url=_ORIGIN) as client:
        cold = client.get("/api/v1/metrics/performance").json()
        assert cold["simulation"]["available"] is False and calls == []
        _prepare(client)
        result = client.get("/api/v1/metrics/performance?observe=true").json()
        assert result["simulation"]["available"] is True
        assert result["simulation"]["counters"][0]["total_ms"] == 12.5
        assert len(calls) == 1
        del fake.performance
        result = client.get("/api/v1/metrics/performance?observe=true").json()
        assert result["simulation"]["reason"] == "performance_observation_unsupported"
        assert observation[-1][0] == "stop"


def test_actual_core_public_snapshot_roundtrip_and_reset_identity():
    simulation_api = pytest.importorskip("fastsim.api.simulation")
    if not hasattr(simulation_api, "SimulationPerformanceSnapshot"):
        pytest.skip("older Core remains supported without the optional performance API")
    fake = FakeApplication()
    fake.run_id = "demo"
    add_observation_api(fake)
    generation = [1]

    async def performance(timeout=None):
        return simulation_api.SimulationPerformanceSnapshot(
            run_id="demo",
            generation=generation[0],
            epoch=f"native:{generation[0]}",
            sim_tick=10,
            sim_time_s=0.5,
            captured_monotonic_ns=1_000_000,
            counters=(simulation_api.SimulationTimingCounter("frame", 10, 12_500_000),),
            provider_supported=False,
            enabled=True,
            unavailable_reason="provider World does not expose world.performance@1",
        )

    fake.performance = performance
    api = create_http_app(fake, settings=ServerSettings(media_mode="snapshot"))
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        first = client.get("/api/v1/metrics/performance?observe=true").json()
        assert first["simulation"]["available"] is True
        assert first["simulation"]["counters"] == [{"name": "frame", "count": 10, "total_ms": 12.5}]
        generation[0] = 2
        reset = client.get("/api/v1/metrics/performance?observe=true").json()
        assert reset["simulation"]["generation"] == 2
        assert reset["server"]["epoch"] != first["server"]["epoch"]
        assert reset["server"]["counters"] == []


@pytest.mark.asyncio
async def test_frame_prepare_does_not_count_consumer_wait(monkeypatch):
    pytest.importorskip("aiortc")
    from fastsim_plugin_server.media_broker import BrokerFrame
    from fastsim_plugin_server.webrtc_aiortc import _CameraVideoTrack
    from fastsim_plugin_server.webrtc_provider import CameraTrackRequest

    now = [0]
    collector = PerformanceCollector(clock_ns=lambda: now[0])
    collector.demand(encoder_enabled=False)

    class Consumer:
        async def receive(self, timeout=None):
            now[0] += 100_000_000
            return BrokerFrame(frame=SimpleNamespace(), capture_sequence=1, dropped_since_last=0)

    def prepare(received, request):
        now[0] += 2_000_000
        return SimpleNamespace(width=2, height=2)

    monkeypatch.setattr("fastsim_plugin_server.webrtc_aiortc._video_frame", prepare)
    track = _CameraVideoTrack(
        request=CameraTrackRequest("camera", 30, 2, 2, 100),
        consumer=Consumer(),
        generation=1,
        metadata_channel=SimpleNamespace(readyState="closed"),
        performance=collector,
    )
    await track.recv()
    assert collector.snapshot()["counters"] == [{"name": "video_frame_prepare", "count": 1, "total_ms": 2.0}]
    collector.close()


@pytest.mark.asyncio
async def test_realtime_serialization_and_transport_handoff_are_distinct_counters():
    from itertools import count

    from fastsim_plugin_server.realtime import _RealtimeSession

    clock = count(0, 1_000_000)
    collector = PerformanceCollector(clock_ns=lambda: next(clock))
    collector.demand(encoder_enabled=False)
    sent = asyncio.Event()

    async def send_text(encoded):
        assert '"type":"test"' in encoded
        sent.set()

    hub = SimpleNamespace(performance=collector, messages=0, bytes=0)
    session = _RealtimeSession(hub, SimpleNamespace(send_text=send_text), origin=_ORIGIN)
    await session.queue.put({"type": "test"}, reliable=True)
    sender = asyncio.create_task(session._sender())
    await asyncio.wait_for(sent.wait(), 1)
    sender.cancel()
    with pytest.raises(asyncio.CancelledError):
        await sender
    counters = {item["name"]: item for item in collector.snapshot()["counters"]}
    assert counters == {
        "realtime_serialize": {"name": "realtime_serialize", "count": 1, "total_ms": 1},
        "realtime_send": {"name": "realtime_send", "count": 1, "total_ms": 1},
    }
    collector.close()


@pytest.mark.asyncio
async def test_camera_metadata_counts_serialize_and_send_errors_without_breaking_track():
    pytest.importorskip("aiortc")
    from fastsim_plugin_server.media_broker import BrokerFrame
    from fastsim_plugin_server.webrtc_aiortc import _CameraVideoTrack
    from fastsim_plugin_server.webrtc_provider import CameraTrackRequest

    collector = PerformanceCollector()
    collector.demand(encoder_enabled=False)

    def send(encoded):
        raise RuntimeError("metadata backpressure")

    track = _CameraVideoTrack(
        request=CameraTrackRequest("camera", 30, 2, 2, 100),
        consumer=SimpleNamespace(),
        generation=7,
        metadata_channel=SimpleNamespace(readyState="open", bufferedAmount=0, send=send),
        performance=collector,
    )
    received = BrokerFrame(
        frame=SimpleNamespace(tick=10, sim_time_s=1),
        capture_sequence=1,
        dropped_since_last=0,
    )
    track._send_metadata(received, 2, 2)
    assert collector.snapshot()["counters"][0]["name"] == "camera_metadata_serialize"
    assert collector.snapshot()["errors"] == [{"name": "camera_metadata_send", "count": 1}]
    collector.close()
