"""Optional CPython-local observation of actual PyAV calls, not a codec patch."""

from __future__ import annotations

import importlib
import sys
import threading
from collections.abc import Callable
from types import CodeType
from typing import Any

from .performance import PerformanceCollector, TimingToken


class EncodeObserver:
    """Observe only native encode/reformat call sites in two aiortc functions.

    No global events, executor replacement, private sender state or frame polling.
    Codec/API elapsed time includes its internal conversion/init, not pacing or
    queue waits. Native codec worker CPU is NOT inferred from this wall timer.
    """

    def __init__(
        self,
        collector: PerformanceCollector,
        *,
        monitoring: Any = None,
        loader: Callable[[str], Any] = importlib.import_module,
    ) -> None:
        self._collector = collector
        self._monitor = getattr(sys, "monitoring", None) if monitoring is None else monitoring
        self._loader = loader
        self._tool: int | None = None
        self._codes: tuple[CodeType, ...] = ()
        self._targets: dict[object, str] = {}
        self._pending: dict[tuple[int, CodeType, int], tuple[str, TimingToken | None]] = {}
        self._lock = threading.RLock()
        self._active = False

    def start(self) -> dict[str, object]:
        if self._active:
            return {"available": True, "reason": None}
        monitor = self._monitor
        if monitor is None:
            return {"available": False, "reason": "python_monitoring_unavailable"}
        try:
            h264 = self._loader("aiortc.codecs.h264")
            vpx = self._loader("aiortc.codecs.vpx")
            video = self._loader("av.video.codeccontext")
            frame = self._loader("av.video.frame")
            self._codes = (h264.H264Encoder._encode_frame.__code__, vpx.Vp8Encoder.encode.__code__)
            if not all(isinstance(code, CodeType) for code in self._codes):
                raise TypeError("unsupported code objects")
            self._targets = {
                video.VideoCodecContext.encode: "webrtc_encode",
                frame.VideoFrame.reformat: "webrtc_reformat",
            }
        except Exception:
            return {"available": False, "reason": "encoder_observer_import_unavailable"}
        try:
            for tool in (3, 4, 2, 5, 0, 1):
                if monitor.get_tool(tool) is None:
                    try:
                        monitor.use_tool_id(tool, "fastsim-server-encode")
                    except ValueError:
                        continue
                    self._tool = tool
                    break
            if self._tool is None:
                return {"available": False, "reason": "monitoring_tool_ids_busy"}
            monitor.register_callback(self._tool, monitor.events.CALL, self._call)
            monitor.register_callback(self._tool, monitor.events.C_RETURN, self._returned)
            monitor.register_callback(self._tool, monitor.events.C_RAISE, self._raised)
            self._active = True
            for code in self._codes:
                monitor.set_local_events(self._tool, code, monitor.events.CALL)
        except Exception:
            self.close()
            return {"available": False, "reason": "encoder_monitoring_unavailable"}
        return {"available": True, "reason": None}

    def close(self) -> None:
        # Mark inactive before unregistering: callbacks already in an executor
        # either finish before this fence or discard their result after it.
        with self._lock:
            self._active = False
            tool, self._tool = self._tool, None
            self._pending.clear()
        if tool is None:
            return
        monitor = self._monitor
        assert monitor is not None
        try:
            for code in self._codes:
                monitor.set_local_events(tool, code, 0)
        finally:
            try:
                for event in (monitor.events.CALL, monitor.events.C_RETURN, monitor.events.C_RAISE):
                    monitor.register_callback(tool, event, None)
            finally:
                monitor.free_tool_id(tool)

    def _call(self, code: CodeType, offset: int, function: object, arg0: object) -> None:
        del arg0
        try:
            name = self._targets.get(function)
            if name is None:
                return
            with self._lock:
                if self._active:
                    self._pending[(threading.get_ident(), code, offset)] = (name, self._collector.begin(name))
        except Exception:
            # Monitoring must never turn a working media call into a failure.
            return

    def _returned(self, code: CodeType, offset: int, function: object, arg0: object) -> None:
        self._finish(code, offset, function, failed=False)

    def _raised(self, code: CodeType, offset: int, function: object, arg0: object) -> None:
        self._finish(code, offset, function, failed=True)

    def _finish(self, code: CodeType, offset: int, function: object, *, failed: bool) -> None:
        try:
            if function not in self._targets:
                return
            with self._lock:
                if not self._active:
                    return
                value = self._pending.pop((threading.get_ident(), code, offset), None)
                if value is not None:
                    name, token = value
                    self._collector.finish(name, token, failed=failed)
        except Exception:
            return
