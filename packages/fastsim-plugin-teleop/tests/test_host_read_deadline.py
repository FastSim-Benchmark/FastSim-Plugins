"""Driver deadlines under the real Core PluginHost task supervisor."""

from __future__ import annotations

import asyncio
import time

import pytest
from fastsim.plugins import (
    PluginBinding,
    PluginFactoryDescriptor,
    PluginFactoryProvenance,
    PluginHostState,
    PluginServices,
)
from fastsim.plugins.host import PluginHost, PluginHostRegistration
from fastsim_teleop_driver_spi import DeviceFrame, DevicePose, DriverHealth
from fastsim_teleop_virtual_reference import driver_factory, mapping_factory

from fastsim_plugin_teleop import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_teleop.plugin import TeleopPlugin, TeleopSafetyState

from .test_host_vertical import _binding, _CanonicalKernel, _config, _EventPublisher, _frame


class _ControlledDriver:
    def __init__(self) -> None:
        self.actions: asyncio.Queue[DeviceFrame | Exception] = asyncio.Queue()
        self.read_started = asyncio.Event()
        self.cancelled_reads = 0
        self.closed = False

    @property
    def descriptor(self):
        return driver_factory().descriptor

    @property
    def health(self) -> DriverHealth:
        return DriverHealth("virtual.1", True, 1, None, self.actions.qsize(), 0)

    async def open(self) -> None:
        pass

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        self.read_started.set()
        try:
            async with asyncio.timeout(timeout_s):
                action = await self.actions.get()
        except asyncio.CancelledError:
            self.cancelled_reads += 1
            raise
        if isinstance(action, Exception):
            raise action
        return action

    async def close(self) -> None:
        self.closed = True


class _DriverFactory:
    def __init__(self, driver: _ControlledDriver) -> None:
        self.driver = driver

    @property
    def descriptor(self):
        return self.driver.descriptor

    def create(self, config):
        del config
        return self.driver


class _SignalledPlugin(TeleopPlugin):
    """Observe completed production handlers without time-based polling."""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.handled: asyncio.Queue[int] = asyncio.Queue()
        self.watchdog_handled = asyncio.Event()

    async def _handle_frame(self, frame: DeviceFrame, host_received_monotonic_ns: int) -> None:
        await super()._handle_frame(frame, host_received_monotonic_ns)
        self.handled.put_nowait(frame.sequence)

    async def _handle_fault(self, fault) -> None:
        await super()._handle_fault(fault)
        if fault.code == "watchdog_expired":
            self.watchdog_handled.set()


class _PluginFactory:
    descriptor = PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION)

    def __init__(self, plugin: TeleopPlugin) -> None:
        self.plugin = plugin

    def create(self, binding: PluginBinding) -> TeleopPlugin:
        del binding
        return self.plugin


def _host(driver: _ControlledDriver, *, fault_sink=None):
    config = _config([_frame(1)])
    config["deadman"] = {"signal": "button.deadman", "watchdog_ms": 150.0, "neutral_epsilon": 0.001}
    binding = _binding(config)
    kernel = _CanonicalKernel()
    plugin = _SignalledPlugin(
        binding,
        kernel=kernel,
        driver_loader=lambda _selection: _DriverFactory(driver),
        mapping_loader=lambda _selection: mapping_factory(),
    )
    registration = PluginHostRegistration(
        binding=binding,
        services=PluginServices({"event.publish": _EventPublisher()}),
        factory=_PluginFactory(plugin),
        provenance=PluginFactoryProvenance(
            distribution="fastsim-plugin-teleop",
            distribution_version=PLUGIN_VERSION,
            entry_point="fastsim.teleop",
            entry_point_value="fastsim_plugin_teleop.factory:plugin_factory",
        ),
    )
    return PluginHost((registration,), run_id="run-teleop", plan_digest="b" * 64, fault_sink=fault_sink), plugin, kernel


async def _feed(driver: _ControlledDriver, plugin: _SignalledPlugin, sequence: int, *, pressed: bool = False) -> None:
    driver.actions.put_nowait(
        DeviceFrame(
            device_id="virtual.1",
            connection_epoch=1,
            sequence=sequence,
            captured_monotonic_ns=time.monotonic_ns(),
            connected=True,
            connection_quality=1.0,
            axes={"axis.joint1": 0.2 if pressed else 0.0},
            buttons={"button.deadman": pressed},
            poses={"pose.hand": DevicePose((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0), "world")},
        )
    )
    assert await asyncio.wait_for(plugin.handled.get(), 1.0) == sequence


@pytest.mark.parametrize("error", [TimeoutError(), TimeoutError("source read deadline")])
def test_expected_driver_timeout_is_watchdog_fault_without_plugin_task_failure(error: TimeoutError) -> None:
    async def scenario() -> None:
        driver = _ControlledDriver()
        host, plugin, kernel = _host(driver)
        try:
            await host.create()
            await host.prepare()
            await host.start()
            await _feed(driver, plugin, 1)
            await _feed(driver, plugin, 2)
            assert plugin.status.safety is TeleopSafetyState.DISARMED
            await _feed(driver, plugin, 3, pressed=True)
            assert plugin.status.safety is TeleopSafetyState.ARMED
            assert len(kernel.chunks) == 1

            driver.actions.put_nowait(error)
            await asyncio.wait_for(plugin.watchdog_handled.wait(), 1.0)
            assert plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
            assert plugin.status.last_error_code == "watchdog_expired"
            assert len(kernel.cancelled) == 1
            assert host.snapshot.state is PluginHostState.STARTED
            assert host.snapshot.failures == ()

            await _feed(driver, plugin, 4, pressed=True)
            await _feed(driver, plugin, 5, pressed=True)
            assert plugin.status.safety is TeleopSafetyState.WAIT_NEUTRAL
            assert len(kernel.chunks) == 1
            await _feed(driver, plugin, 6)
            assert plugin.status.safety is TeleopSafetyState.DISARMED
            await _feed(driver, plugin, 7, pressed=True)
            assert plugin.status.safety is TeleopSafetyState.ARMED
            assert len(kernel.chunks) == 2
            assert host.snapshot.failures == ()
        finally:
            await host.close()
        assert driver.closed
        assert host.snapshot.active_task_count == 0
        assert host.snapshot.failures == ()

    asyncio.run(scenario())


def test_driver_runtime_error_remains_a_fatal_plugin_task_failure() -> None:
    async def scenario() -> None:
        failed = asyncio.Event()
        driver = _ControlledDriver()
        host, _plugin, _kernel = _host(driver, fault_sink=lambda _event: failed.set())
        try:
            await host.create()
            await host.prepare()
            await host.start()
            driver.actions.put_nowait(RuntimeError("injected Driver failure"))
            await asyncio.wait_for(failed.wait(), 1.0)
            assert host.snapshot.state is PluginHostState.FAILED
            failure = host.snapshot.failures[0]
            assert failure.error_type == "RuntimeError"
            assert failure.message == "injected Driver failure"
            assert failure.fatal
        finally:
            await host.close()
        assert driver.closed
        assert host.snapshot.active_task_count == 0

    asyncio.run(scenario())


def test_close_cancels_pending_driver_read_without_a_task_failure() -> None:
    async def scenario() -> None:
        driver = _ControlledDriver()
        host, _plugin, _kernel = _host(driver)
        try:
            await host.create()
            await host.prepare()
            await host.start()
            await asyncio.wait_for(driver.read_started.wait(), 1.0)
        finally:
            await host.close()
        assert driver.cancelled_reads == 1
        assert driver.closed
        assert host.snapshot.active_task_count == 0
        assert host.snapshot.failures == ()

    asyncio.run(scenario())
