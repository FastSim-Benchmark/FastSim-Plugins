from __future__ import annotations

from conftest import FakeFastSimServer
from textual.widgets import Input, Static, TabbedContent, TextArea

from fastsim_plugin_tui.app import ConfirmScreen, FastSimTui
from fastsim_plugin_tui.client import FastSimHttpClient
from fastsim_plugin_tui.config import ClientConfig


async def test_textual_mount_is_idle_until_explicit_connect(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    app = FastSimTui(
        config,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=(150, 50)) as pilot:
        await pilot.pause()
        assert fake_server.requests == []
        assert "OFFLINE" in str(app.query_one("#connection-status", Static).render())


async def test_compact_layout_reflows_and_numeric_navigation_is_available(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll")
    app = FastSimTui(config, client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport))
    async with app.run_test(size=(88, 32)) as pilot:
        await pilot.pause()
        assert app.screen.has_class("-compact")
        app.action_switch_view("camera")
        await pilot.pause()
        assert app.query_one(TabbedContent).active == "camera"
        app.action_switch_view("dashboard")
        assert app.query_one(TabbedContent).active == "dashboard"


async def test_textual_connect_dashboard_scene_and_lifecycle(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=(150, 50)) as pilot:
        await pilot.pause(0.5)
        dashboard = str(app.query_one("#dashboard-metrics", Static).render())
        assert "lifecycle: running" in dashboard
        assert app._camera_ids == ()
        app.query_one(TabbedContent).active = "scene"
        await pilot.pause(0.3)
        assert "sensors.front" in app._camera_ids
        app.action_pause_resume()
        await pilot.pause(0.3)
        assert fake_server.counts[("POST", "/api/v1/run/pause")] == 1
        app.action_reset()
        await pilot.pause()
        assert isinstance(app.screen, ConfirmScreen)
        await pilot.click("#confirm-yes")
        await pilot.pause(0.3)
        assert fake_server.counts[("POST", "/api/v1/run/reset")] == 1


async def test_keyboard_lifecycle_action_cannot_bypass_server_admission(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=(150, 50)) as pilot:
        await pilot.pause(0.4)
        app.action_single_step()
        await pilot.pause()
        assert fake_server.counts[("POST", "/api/v1/run/step")] == 0
        assert "not available" in str(app.query_one("#activity-message", Static).render())

        app.action_pause_resume()
        await pilot.pause(0.3)
        assert fake_server.counts[("POST", "/api/v1/run/pause")] == 1
        app.action_single_step()
        await pilot.pause(0.3)
        assert fake_server.counts[("POST", "/api/v1/run/step")] == 1


async def test_camera_preview_uses_server_frame(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(
        base_url="http://server.test",
        poll_interval_s=0.1,
        camera_interval_s=0.05,
        transport_mode="compatibility_poll",
    )
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=(150, 50)) as pilot:
        await pilot.pause(0.4)
        app.query_one(TabbedContent).active = "camera"
        app.query_one("#camera-id", Input).value = "sensors.front"
        await pilot.pause()
        app.camera_start_pressed()
        await pilot.pause(0.2)
        meta = str(app.query_one("#camera-meta", Static).render())
        assert "2x2" in meta
        assert fake_server.counts[("GET", "/api/v1/cameras/sensors.front/jpeg")] >= 1
        app.camera_stop_pressed()


async def test_launch_control_and_cancel_each_require_confirmation(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=(150, 50)) as pilot:
        await pilot.pause(0.4)

        app.query_one("#launch-root", Input).value = "demos"
        app.query_one("#launch-config", Input).value = "fundamental/01/run.yaml"
        app.launch_server_pressed()
        await pilot.pause()
        assert isinstance(app.screen, ConfirmScreen)
        await pilot.click("#confirm-yes")
        await pilot.pause(0.1)
        assert fake_server.counts[("POST", "/api/v1/run/launch")] == 1

        app.query_one("#control-actor", Input).value = "robots.droid"
        app.query_one("#control-group", Input).value = "arm"
        app.query_one("#joint-path", TextArea).load_text("[[0.1, -0.2]]")
        app.submit_control_pressed()
        await pilot.pause()
        assert isinstance(app.screen, ConfirmScreen)
        await pilot.click("#confirm-yes")
        await pilot.pause(0.1)
        assert fake_server.counts[("POST", "/api/v1/control/joint-paths")] == 1

        app.query_one("#cancel-operation-id", Input).value = "00000000-0000-0000-0000-000000000001"
        app.cancel_operation_pressed()
        await pilot.pause()
        assert isinstance(app.screen, ConfirmScreen)
        await pilot.click("#confirm-yes")
        await pilot.pause(0.1)
        assert fake_server.counts[("DELETE", "/api/v1/operations/00000000-0000-0000-0000-000000000001")] == 1
