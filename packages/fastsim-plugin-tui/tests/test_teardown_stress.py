from __future__ import annotations

from conftest import FakeFastSimServer

from fastsim_plugin_tui.app import FastSimTui
from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig


async def test_textual_mount_and_teardown_100_cycles_without_timer_race(
    fake_server: FakeFastSimServer,
) -> None:
    sizes = ((80, 24), (120, 36), (180, 55))
    for index in range(100):
        config = ClientConfig(
            base_url="http://server.test",
            poll_interval_s=0.1,
            transport_mode="compatibility_poll",
        )
        app = FastSimTui(
            config,
            auto_connect=index % 2 == 0,
            client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
        )
        async with app.run_test(size=sizes[index % len(sizes)]) as pilot:
            await pilot.pause(0.015)
        assert app._telemetry is None
        assert app._render_timer is None
