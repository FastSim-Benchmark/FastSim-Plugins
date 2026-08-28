from __future__ import annotations

import os
import subprocess
import sys
import threading
from types import SimpleNamespace

from fastsim_plugin_visualizer.diagnostics import ProcessTreeSampler, _process_tree


class FakeNvml:
    def nvmlDeviceGetCount(self) -> int:
        return 1

    def nvmlDeviceGetHandleByIndex(self, index: int) -> int:
        return index

    def nvmlDeviceGetComputeRunningProcesses_v3(self, handle: int) -> list[object]:
        assert handle == 0
        return [SimpleNamespace(pid=10, usedGpuMemory=100)]

    def nvmlDeviceGetGraphicsRunningProcesses_v3(self, handle: int) -> list[object]:
        assert handle == 0
        return [
            SimpleNamespace(pid=10, usedGpuMemory=100),
            SimpleNamespace(pid=11, usedGpuMemory=250),
            SimpleNamespace(pid=99, usedGpuMemory=400),
        ]


def test_gpu_memory_combines_compute_and_graphics_without_double_counting() -> None:
    sampler = ProcessTreeSampler()
    sampler._nvml = FakeNvml()  # type: ignore[assignment]
    sampler._nvml_attempted = True

    assert sampler._gpu_memory({10, 11}) == 350


def test_process_tree_discovers_child_started_by_non_main_thread() -> None:
    started = threading.Event()
    release = threading.Event()
    child: list[subprocess.Popen[bytes]] = []

    def launch() -> None:
        process = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(30)"])
        child.append(process)
        started.set()
        release.wait(timeout=10.0)
        process.terminate()
        process.wait(timeout=5.0)

    thread = threading.Thread(target=launch)
    thread.start()
    assert started.wait(timeout=5.0)
    try:
        assert child[0].pid in _process_tree(os.getpid())
    finally:
        release.set()
        thread.join(timeout=10.0)
        assert not thread.is_alive()
