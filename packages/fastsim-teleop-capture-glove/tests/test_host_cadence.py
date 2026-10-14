"""Full-rate POSIX input with a deliberately slower public control session."""

from __future__ import annotations

import asyncio
import os
from contextlib import suppress
from dataclasses import replace
from pathlib import Path

import pytest
from fastsim.plan import freeze, thaw
from fastsim.plugins import PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim_plugin_teleop.plugin import TeleopPlugin, TeleopSafetyState

from fastsim_teleop_capture_glove import mapping_factory

from .test_host_integration import (
    _ENCODER_ZEROES,
    _RUN_ID,
    _Control,
    _expected_positions,
    _Harness,
    _Session,
    _Targets,
)

pytestmark = [pytest.mark.asyncio, pytest.mark.skipif(os.name != "posix", reason="requires POSIX PTYs")]


async def _cadence_timer(seconds: float) -> None:
    event = asyncio.Event()
    handle = asyncio.get_running_loop().call_later(seconds, event.set)
    try:
        await event.wait()
    finally:
        handle.cancel()


class _SlowSession(_Session):
    latency_s = 0.0

    async def observe(self, timeout: float | None = None):
        if self.latency_s:
            await _cadence_timer(self.latency_s)
        return await super().observe(timeout)


@pytest.mark.parametrize("max_output_hz", (1000.0, 20.0))
async def test_full_rate_input_with_slow_observations_respects_delivery_cadence(
    tmp_path: Path, max_output_hz: float
) -> None:
    h = _Harness(tmp_path)
    await h.plugin.close()
    config = thaw(h.context.binding.config)
    config["device"]["config"]["max_output_hz"] = max_output_hz
    config["mapping"]["config"]["hold_s"] = 0.05
    config["deadman"]["watchdog_ms"] = 150.0
    binding = replace(h.context.binding, config=freeze(config))
    session = _SlowSession(h.session.root, h.activity)
    h.session = session
    h.plugin = TeleopPlugin(
        binding,
        driver_loader=lambda _: h.driver_probe,
        mapping_loader=lambda _: mapping_factory(),
    )
    h.context = PluginRuntimeContext(
        _RUN_ID,
        "b" * 64,
        binding,
        PluginServices({"control": _Control(session), "control.targets": _Targets(), "event.publish": h.events}),
    )
    pump: asyncio.Task[None] | None = None
    try:
        await h.plugin.prepare(h.context)
        await h.plugin.start()
        # State-based handshake proves that later failure is consumption
        # overload, rather than an unobserved initial neutral/release phase.
        await h.arm()
        session.latency_s = 0.02

        async def advance_authority() -> None:
            while True:
                await asyncio.to_thread(h.runtime.single_step, timeout=1.0)
                await _cadence_timer(0.001)

        pump = asyncio.create_task(advance_authority())
        loop = asyncio.get_running_loop()
        started = loop.time()
        deltas = (8.0,) * 28
        angles = tuple((zero + delta) % 360 for zero, delta in zip(_ENCODER_ZEROES, deltas, strict=True))
        async with asyncio.timeout(5.0):
            for index in range(100):
                remaining = started + index / 100.0 - loop.time()
                if remaining > 0:
                    await _cadence_timer(remaining)
                h.sequence += 1
                line = f"MAG,{h.sequence / 100.0:.6f}," + ",".join(f"{value:.6f}" for value in angles) + "\r\n"
                assert os.write(h.master, line.encode("ascii")) == len(line)
            while h.driver.health.last_sequence != h.sequence:
                await _cadence_timer(0.001)
        assert h.driver.diagnostics["parsed_frames"] == 103
        assert h.driver.diagnostics["invalid_lines"] == 0
        if max_output_hz == 20.0:
            assert h.plugin.status.safety is TeleopSafetyState.ARMED
            assert h.plugin.status.dropped_frames == 0
            assert h.plugin.status.rejected_frames == 0
            assert h.plugin.status.cancelled_chunks == 0
            assert h.driver.diagnostics["coalesced_frames"] > 0
            assert h.plugin.status.replaced_chunks > 0
            assert h.backend.joints == pytest.approx(_expected_positions(deltas))
        else:
            assert h.plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
            assert h.plugin.status.last_error_code == "queue_overflow"
            assert h.plugin.status.dropped_frames > 0
            assert h.plugin.status.cancelled_chunks == 1
    finally:
        if pump is not None:
            pump.cancel()
            with suppress(asyncio.CancelledError):
                await pump
        await h.plugin.stop(PluginStopReason.RUNTIME_STOPPED)
        await h.plugin.close()
        await asyncio.to_thread(h.runtime.close, timeout=1.0)
        await asyncio.to_thread(h.executor.request_close().result, 1.0)
        if h.master != -1:
            h.disconnect()
