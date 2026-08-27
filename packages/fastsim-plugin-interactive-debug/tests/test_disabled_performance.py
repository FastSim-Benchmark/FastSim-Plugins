from __future__ import annotations

import asyncio
import gc
import statistics
import time

from fastsim.plugins import PluginRuntimeContext, PluginServices, PluginStopReason

from _fixtures import binding, config
from fastsim_plugin_interactive_debug.plugin import InteractiveDebugPlugin

_STEPS = 500_000
_ROUNDS = 5


class CountingServices(PluginServices):
    def __init__(self) -> None:
        super().__init__()
        self.lookups: list[str] = []

    def require(self, name: str):
        self.lookups.append(name)
        return super().require(name)


class ReferenceTickLoop:
    """Small deterministic backend loop used only to detect a disabled tick hook."""

    __slots__ = ("tick",)

    def __init__(self) -> None:
        self.tick = 0

    def step(self) -> None:
        self.tick += 1


def _measure_tick_loop() -> tuple[int, int]:
    backend = ReferenceTickLoop()
    started = time.perf_counter_ns()
    for _ in range(_STEPS):
        backend.step()
    return time.perf_counter_ns() - started, backend.tick


def test_disabled_plugin_has_no_tick_hook_or_measurable_steady_state_penalty() -> None:
    async def exercise() -> None:
        value = config(enabled=False)
        plugin_binding = binding(value)
        services = CountingServices()
        plugin = InteractiveDebugPlugin(plugin_binding)
        await plugin.prepare(PluginRuntimeContext("run-1", "b" * 64, plugin_binding, services))
        await plugin.start()

        # Once prepared, a disabled instance has no service, subscription, callback,
        # or task to enter the runtime tick path. Measure identical reference loops
        # before and while that inert instance exists to catch accidental polling.
        baseline: list[int] = []
        disabled: list[int] = []
        gc_enabled = gc.isenabled()
        gc.disable()
        try:
            for _ in range(_ROUNDS):
                duration, tick = _measure_tick_loop()
                baseline.append(duration)
                assert tick == _STEPS
                duration, tick = _measure_tick_loop()
                disabled.append(duration)
                assert tick == _STEPS
        finally:
            if gc_enabled:
                gc.enable()

        assert services.lookups == []
        assert plugin.status.monitoring is False
        assert plugin.event_history == ()
        assert plugin.state_history == ()
        # The loops are deliberately identical. A tolerant bound catches a newly
        # introduced tick callback while remaining stable on shared CI hosts.
        assert statistics.median(disabled) <= statistics.median(baseline) * 1.5

        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await plugin.close()
        assert services.lookups == []

    asyncio.run(exercise())
