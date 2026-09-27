from __future__ import annotations

import asyncio
from types import SimpleNamespace

import pytest
from fastapi.testclient import TestClient
from test_performance import add_observation_api, snapshot
from test_realtime import _ORIGIN, _prepare
from test_server import FakeApplication

from fastsim_plugin_server import ServerSettings, create_http_app
from fastsim_plugin_server.performance import PerformanceCollector
from fastsim_plugin_server.performance_observation import PerformanceObservation, PerformanceObservationUnsupported


def no_call(*args, **kwargs):
    pytest.fail("inactive performance must not call this clock/lock/context")


def test_cold_collector_has_no_clock_lock_token_or_timer():
    collector = PerformanceCollector(clock_ns=no_call, process_clock=no_call, monotonic=no_call)
    collector._lock = SimpleNamespace(__enter__=no_call)  # Any lock use fails special-method lookup.
    assert collector.begin("video_frame_prepare") is None
    collector.fence((1, "run"))
    assert collector.snapshot()["process_cpu_ms_total"] is None
    assert collector.snapshot()["sampled_monotonic_ms"] is None
    assert collector._expiry is None and collector._observer is None


def test_normal_http_and_idle_performance_read_do_not_activate_instrumentation(monkeypatch):
    api = create_http_app(settings=ServerSettings(media_mode="snapshot"))
    collector = api.state.fastsim_controller.performance
    collector._clock_ns = no_call
    collector._process_clock = no_call
    collector._monotonic = no_call
    monkeypatch.setattr(collector, "measure", no_call)
    monkeypatch.setattr("fastsim_plugin_server.gateway.request_measurements", no_call)
    with TestClient(api, base_url=_ORIGIN) as client:
        for path in ("/api/v1", "/api/v1/capabilities", "/health/live", "/api/v1/metrics/performance"):
            assert client.get(path).status_code == 200
        assert not collector.active and collector._expiry is None


def application():
    value = SimpleNamespace(performance=lambda: None)
    value.calls = add_observation_api(value)
    return value


@pytest.mark.asyncio
async def test_same_id_renewal_expiry_and_close_release_core_without_resident_tasks():
    collector = PerformanceCollector()
    lease = PerformanceObservation(collector, timeout_s=1)
    app = application()
    assert lease._tasks == set()
    await lease.renew(app, encoder_enabled=False)
    await lease.renew(app, encoder_enabled=False)
    assert [item[0] for item in app.calls] == ["observe", "observe"]
    assert len({item[1] for item in app.calls}) == 1
    assert all(item[2] == 5 for item in app.calls)
    collector._expire(collector._lease_serial)
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    assert app.calls[-1][0] == "stop"
    assert not collector.active and collector._expiry is None and lease._tasks == set()
    await lease.renew(app, encoder_enabled=False)
    await lease.close()
    assert app.calls[-1][0] == "stop" and not collector.active


@pytest.mark.asyncio
async def test_late_expiry_task_cannot_revoke_a_newer_renewal():
    collector = PerformanceCollector()
    lease = PerformanceObservation(collector, timeout_s=1)
    app = application()
    await lease.renew(app, encoder_enabled=False)
    collector._expire(collector._lease_serial)
    await lease.renew(app, encoder_enabled=False)
    await asyncio.sleep(0)
    assert collector.active
    assert [item[0] for item in app.calls] == ["observe", "observe"]
    await lease.close()


@pytest.mark.asyncio
async def test_replacement_failed_admission_and_old_core_leave_no_leases():
    collector = PerformanceCollector()
    lease = PerformanceObservation(collector, timeout_s=1)
    old, replacement = application(), application()
    await lease.renew(old, encoder_enabled=False)

    async def broken(observer_id, **kwargs):
        replacement.calls.append(("observe", observer_id))
        raise RuntimeError("registration failed after admission")

    replacement.observe_performance = broken
    with pytest.raises(RuntimeError):
        await lease.renew(replacement, encoder_enabled=False)
    assert old.calls[-1][0] == "stop" and replacement.calls[-1][0] == "stop"
    assert lease._application is None and not collector.active and collector._expiry is None
    with pytest.raises(PerformanceObservationUnsupported):
        await lease.renew(SimpleNamespace(performance=no_call), encoder_enabled=False)
    await lease.close()


def test_http_observe_read_renew_stop_on_lifecycle_and_unsupported_core():
    fake = FakeApplication()
    fake.run_id = "demo"
    trace = add_observation_api(fake)

    async def performance(timeout=None):
        trace.append(("read",))
        return snapshot()

    fake.performance = performance
    api = create_http_app(fake, settings=ServerSettings(media_mode="snapshot"))
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        for _ in range(2):
            assert client.get("/api/v1/metrics/performance?observe=true").json()["simulation"]["available"]
        assert [item[0] for item in trace] == ["observe", "read", "observe", "read"]
        assert trace[0][1] == trace[2][1]
        response = client.post("/api/v1/run/close", json={})
        assert response.status_code == 202
        for _ in range(100):
            operation = client.get(response.headers["location"]).json()
            if operation["state"] in {"succeeded", "failed"}:
                break
        assert trace[-1][0] == "stop"
        assert not api.state.fastsim_controller.performance.active


def test_http_performance_old_core_never_calls_snapshot_or_collects_server_clocks():
    fake = FakeApplication()
    fake.performance = no_call
    api = create_http_app(fake, settings=ServerSettings(media_mode="snapshot"))
    collector = api.state.fastsim_controller.performance
    collector._process_clock = no_call
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        for suffix in ("", "?observe=true"):
            result = client.get("/api/v1/metrics/performance" + suffix).json()
            assert result["simulation"]["reason"] == "performance_observation_unsupported"
            assert result["simulation"]["enabled"] is None
            assert result["server"]["counters"] == [] and not collector.active


def test_default_http_read_never_enables_renews_or_revokes_and_proves_expiry():
    fake = FakeApplication()
    fake.run_id = "demo"
    trace = add_observation_api(fake)

    async def performance(timeout=None):
        trace.append(("read",))
        return snapshot(enabled=fake.performance_enabled)

    fake.performance = performance
    api = create_http_app(fake, settings=ServerSettings(media_mode="snapshot"))
    collector = api.state.fastsim_controller.performance
    with TestClient(api, base_url=_ORIGIN) as client:
        _prepare(client)
        cold = client.get("/api/v1/metrics/performance").json()
        assert cold["simulation"]["enabled"] is False
        assert cold["server"]["enabled"] is False
        assert [item[0] for item in trace] == ["read"]
        active = client.get("/api/v1/metrics/performance?observe=true").json()
        serial = collector._lease_serial
        read = client.get("/api/v1/metrics/performance").json()
        assert read["simulation"]["enabled"] is True
        assert read["server"]["epoch"] == active["server"]["epoch"]
        assert collector._lease_serial == serial
        assert [item[0] for item in trace] == ["read", "observe", "read", "read"]

        async def expire():
            collector._expire(serial)
            await asyncio.sleep(0)
            await asyncio.sleep(0)

        client.portal.call(expire)
        expired = client.get("/api/v1/metrics/performance").json()
        assert expired["simulation"] == {
            "available": False,
            "enabled": False,
            "reason": "performance_observation_inactive",
            "counters": [],
        }
        assert expired["server"]["enabled"] is False
        assert expired["server"]["counters"] == []
        assert expired["server"]["process_cpu_ms_total"] is None
        assert [item[0] for item in trace] == ["read", "observe", "read", "read", "stop", "read"]
        assert collector._expiry is None and collector._observer is None


@pytest.mark.asyncio
async def test_inactive_realtime_and_video_branches_never_construct_timing_context(monkeypatch):
    from fastsim_plugin_server import RgbFrame
    from fastsim_plugin_server.media_broker import BrokerFrame
    from fastsim_plugin_server.realtime import _SessionQueue

    pytest.importorskip("aiortc")
    from fastsim_plugin_server.webrtc_aiortc import _CameraVideoTrack
    from fastsim_plugin_server.webrtc_provider import CameraTrackRequest

    collector = PerformanceCollector(clock_ns=no_call, process_clock=no_call, monotonic=no_call)
    monkeypatch.setattr(collector, "measure", no_call)
    queue = _SessionQueue(collector)
    await queue.put({"type": "test"}, reliable=True)
    assert await queue.get() == '{"type":"test"}'

    async def receive(timeout=None):
        return BrokerFrame(
            frame=RgbFrame(bytes(12), 2, 2, generation=1, tick=1, entity_id="camera", run_id="run"),
            capture_sequence=1,
            dropped_since_last=0,
        )

    sent = []
    track = _CameraVideoTrack(
        request=CameraTrackRequest("camera", 30, 2, 2, 100),
        consumer=SimpleNamespace(receive=receive),
        generation=1,
        metadata_channel=SimpleNamespace(readyState="open", bufferedAmount=0, send=sent.append),
        performance=collector,
    )
    frame = await track.recv()
    assert frame.width == 2 and len(sent) == 1
    assert collector._observer is None and collector._expiry is None


@pytest.mark.asyncio
async def test_failed_old_reader_cannot_release_newer_reader_observation():
    collector = PerformanceCollector()
    lease = PerformanceObservation(collector, timeout_s=1)
    app = application()
    old = await lease.renew(app, encoder_enabled=False)
    await lease.renew(app, encoder_enabled=False)
    await lease.release(expected_serial=old)
    assert collector.active and [item[0] for item in app.calls] == ["observe", "observe"]
    await lease.close()
