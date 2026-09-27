from __future__ import annotations

import asyncio
import sys
import threading
from fractions import Fraction
from types import SimpleNamespace

import pytest

from fastsim_plugin_server.encode_observer import EncodeObserver
from fastsim_plugin_server.performance import PerformanceCollector


class FakeMonitor:
    events = SimpleNamespace(CALL=1, C_RETURN=2, C_RAISE=4)

    def __init__(self, *, busy=False, fail_install=False):
        self.owners = {i: "existing-tool" for i in range(6)} if busy else {}
        self.callbacks = {}
        self.local = {}
        self.fail_install = fail_install

    def get_tool(self, tool):
        return self.owners.get(tool)

    def use_tool_id(self, tool, name):
        assert tool not in self.owners
        self.owners[tool] = name

    def register_callback(self, tool, event, callback):
        self.callbacks[tool, event] = callback

    def set_local_events(self, tool, code, events):
        if events and self.fail_install:
            self.fail_install = False
            raise RuntimeError("unsupported instrumentation")
        self.local[tool, code] = events

    def free_tool_id(self, tool):
        assert all(not event for (owner, _), event in self.local.items() if owner == tool)
        assert all(callback is None for (owner, _), callback in self.callbacks.items() if owner == tool)
        del self.owners[tool]


def fake_loader(name):
    def encode():
        pass

    return SimpleNamespace(
        H264Encoder=SimpleNamespace(_encode_frame=encode),
        Vp8Encoder=SimpleNamespace(encode=encode),
        VideoCodecContext=SimpleNamespace(encode=encode),
        VideoFrame=SimpleNamespace(reformat=encode),
    )


def test_missing_python_or_dependencies_and_occupied_tools_do_not_modify_existing_tools(monkeypatch):
    import fastsim_plugin_server.encode_observer as module

    collector = PerformanceCollector()
    monkeypatch.setattr(module, "sys", SimpleNamespace())
    assert EncodeObserver(collector).start()["reason"] == "python_monitoring_unavailable"

    def unavailable(name):
        raise ImportError("test path must never be published")

    monitor = FakeMonitor()
    assert EncodeObserver(collector, monitoring=monitor, loader=unavailable).start()["reason"] == (
        "encoder_observer_import_unavailable"
    )
    assert monitor.owners == {} and monitor.callbacks == {}
    busy = FakeMonitor(busy=True)
    assert EncodeObserver(collector, monitoring=busy, loader=fake_loader).start()["reason"] == (
        "monitoring_tool_ids_busy"
    )
    assert busy.owners == {i: "existing-tool" for i in range(6)}
    assert busy.callbacks == {} and busy.local == {}


def test_partial_setup_failure_cleans_all_callbacks_and_tool_id():
    monitor = FakeMonitor(fail_install=True)
    observer = EncodeObserver(PerformanceCollector(), monitoring=monitor, loader=fake_loader)
    assert observer.start()["available"] is False
    assert monitor.owners == {}
    assert all(value is None for value in monitor.callbacks.values())
    observer.close()


@pytest.mark.asyncio
async def test_callback_error_and_close_fences_late_native_return_and_restart():
    collector = PerformanceCollector()
    collector.demand(encoder_enabled=False)
    monitor = FakeMonitor()
    observer = EncodeObserver(collector, monitoring=monitor, loader=fake_loader)
    assert observer.start()["available"]
    owners = dict(monitor.owners)
    assert observer.start()["available"] and monitor.owners == owners
    target = next(target for target, name in observer._targets.items() if name == "webrtc_encode")
    code = observer._codes[0]
    observer._call(code, 10, target, None)
    observer._raised(code, 10, target, None)
    assert collector.snapshot()["errors"] == [{"name": "webrtc_encode", "count": 1}]
    observer._call(code, 10, target, None)
    observer.close()
    observer._returned(code, 10, target, None)
    assert collector.snapshot()["counters"] == [] and observer._pending == {}
    assert observer.start()["available"]
    observer.close()
    assert monitor.owners == {}
    collector.close()


@pytest.mark.asyncio
async def test_real_installed_pyav_h264_vp8_executor_calls_errors_and_cleanup():
    if not hasattr(sys, "monitoring"):
        pytest.skip("CPython 3.12 monitoring is optional")
    av = pytest.importorskip("av")
    from aiortc.codecs.h264 import H264Encoder
    from aiortc.codecs.vpx import Vp8Encoder

    collector = PerformanceCollector()
    collector.demand(encoder_enabled=True)
    assert collector.snapshot()["encoder"] == {"available": True, "reason": None}
    observer = collector._observer
    tool = observer._tool
    threads = set()

    def worker(cls):
        threads.add(threading.get_ident())
        encoder = cls()
        frame = av.VideoFrame(320, 240, "rgb24")
        frame.planes[0].update(bytes(frame.planes[0].buffer_size))
        frame.time_base = Fraction(1, 90_000)
        for i in range(10):
            frame.pts = i * 3000
            assert encoder.encode(frame)[0]
        encoder.codec.encode(None)
        with pytest.raises(av.EOFError):
            encoder.encode(frame)

    loop = asyncio.get_running_loop()
    await asyncio.gather(*(loop.run_in_executor(None, worker, cls) for cls in (H264Encoder, Vp8Encoder)))
    counters = {item["name"]: item for item in collector.snapshot()["counters"]}
    assert counters["webrtc_encode"]["count"] == 20
    assert counters["webrtc_encode"]["total_ms"] > 0
    assert counters["webrtc_reformat"]["count"] == 11  # includes successful conversion preceding failed encode
    assert collector.snapshot()["errors"] == [{"name": "webrtc_encode", "count": 2}]
    assert observer._pending == {} and len(threads) == 2
    collector.close()
    assert sys.monitoring.get_tool(tool) is None
    assert all(sys.monitoring.get_local_events(tool, code) == 0 for code in observer._codes)


@pytest.mark.asyncio
async def test_real_close_during_executor_encoding_never_breaks_worker():
    if not hasattr(sys, "monitoring"):
        pytest.skip("CPython 3.12 monitoring is optional")
    av = pytest.importorskip("av")
    from aiortc.codecs.h264 import H264Encoder

    collector = PerformanceCollector()
    collector.demand(encoder_enabled=True)
    observer = collector._observer
    tool = observer._tool
    started = threading.Event()

    def worker():
        encoder = H264Encoder()
        frame = av.VideoFrame(640, 480, "rgb24")
        frame.planes[0].update(bytes(frame.planes[0].buffer_size))
        frame.time_base = Fraction(1, 90_000)
        started.set()
        for i in range(30):
            frame.pts = i * 3000
            assert encoder.encode(frame)[0]

    future = asyncio.get_running_loop().run_in_executor(None, worker)
    await asyncio.to_thread(started.wait, 2)
    collector.close()
    await asyncio.wait_for(future, 5)
    assert observer._pending == {}
    assert sys.monitoring.get_tool(tool) is None
