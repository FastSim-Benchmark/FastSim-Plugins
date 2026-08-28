from __future__ import annotations

import httpx
import pytest
from conftest import FakeFastSimServer
from pydantic import SecretStr
from textual.geometry import Region
from textual.widgets import Button, Input, OptionList, Select, Static, Tab, TabbedContent, Tabs, TextArea

from fastsim_plugin_tui.app import (
    CompactNavigationScreen,
    ConfirmScreen,
    FastSimTui,
    HelpScreen,
    _connection_presentation,
)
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


@pytest.mark.parametrize(
    ("width", "compact"),
    [(112, True), (120, True), (123, True), (124, False)],
)
async def test_navigation_breakpoint_never_hides_or_clips_the_last_view(
    width: int, compact: bool, fake_server: FakeFastSimServer
) -> None:
    config = ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll")
    app = FastSimTui(config, client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport))
    async with app.run_test(size=(width, 32)) as pilot:
        await pilot.pause()
        menu = app.query_one("#compact-view-menu", Button)
        tabs = app.query_one(Tabs)
        assert app.screen.has_class("-compact") is compact
        assert menu.display is compact
        assert tabs.display is not compact

        if compact:
            app.compact_view_menu_pressed()
            await pilot.pause()
            options = app.screen.query_one("#compact-nav-options", OptionList)
            options.highlighted = 8
            options.action_select()
        else:
            last_tab = list(tabs.query(Tab))[-1]
            assert last_tab.region.right <= width
            app.action_switch_view("metrics")
        await pilot.pause()
        assert app.query_one(TabbedContent).active == "metrics"


@pytest.mark.parametrize("size", [(80, 24), (88, 32)])
async def test_compact_navigation_keeps_every_view_discoverable_and_content_visible(
    size: tuple[int, int], fake_server: FakeFastSimServer
) -> None:
    config = ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll")
    app = FastSimTui(config, client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport))
    async with app.run_test(size=size) as pilot:
        await pilot.pause()
        menu = app.query_one("#compact-view-menu", Button)
        assert menu.display is True
        assert "Overview" in str(menu.label)
        app.compact_view_menu_pressed()
        await pilot.pause()
        assert isinstance(app.screen, CompactNavigationScreen)
        options = app.screen.query_one("#compact-nav-options", OptionList)
        assert options.region.height >= 11
        assert [option.id for option in options._options] == [
            "dashboard",
            "launch",
            "scene",
            "camera",
            "control",
            "plugins",
            "operations",
            "logs",
            "metrics",
        ]
        options.highlighted = 8
        options.action_select()
        await pilot.pause()
        content = app.query_one(TabbedContent)
        assert content.active == "metrics"
        assert "Metrics" in str(menu.label)
        assert content.region.y <= 9
        assert content.region.height >= size[1] - 10
        for view in ("dashboard", "launch", "scene", "camera", "control", "plugins", "operations", "logs", "metrics"):
            app.action_switch_view(view)
            await pilot.pause()
            assert content.active == view
            assert (
                str(menu.label).split("·", 1)[0].strip().endswith(view.title() if view != "dashboard" else "Overview")
            )


async def test_help_and_confirmation_fit_an_80_by_24_terminal(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll")
    app = FastSimTui(config, client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport))
    async with app.run_test(size=(80, 24)) as pilot:
        app.push_screen(HelpScreen())
        await pilot.pause()
        help_box = app.screen.query_one("#help-box")
        assert _inside(help_box.region, width=80, height=24)
        app.pop_screen()
        await pilot.pause()

        app.push_screen(ConfirmScreen("Reset a long-running simulation and release all pending work?"))
        await pilot.pause()
        confirm_box = app.screen.query_one("#confirm-box")
        assert _inside(confirm_box.region, width=80, height=24)


@pytest.mark.parametrize("message_length", [1_000, 3_000])
async def test_long_confirmation_keeps_both_actions_inside_an_80_by_24_terminal(message_length: int) -> None:
    config = ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll")
    app = FastSimTui(config)
    message = ("/workspace/long-operation/path/" * ((message_length // 31) + 1))[:message_length]
    async with app.run_test(size=(80, 24)) as pilot:
        app.push_screen(ConfirmScreen(message))
        await pilot.pause()
        for selector in ("#confirm-box", "#confirm-message-scroll", "#confirm-actions", "#confirm-no", "#confirm-yes"):
            assert _inside(app.screen.query_one(selector).region, width=80, height=24)
        assert app.screen.query_one("#confirm-message-scroll").region.height > 0
        assert app.screen.query_one("#confirm-no", Button).display
        assert app.screen.query_one("#confirm-yes", Button).display


@pytest.mark.parametrize(
    ("state", "connected", "expected"),
    [
        ("connected", True, ("REALTIME", "online")),
        ("compatibility_poll", True, ("POLL", "online")),
        ("connecting", False, ("CONNECTING", "attention")),
        ("reconnecting", True, ("RECONNECTING", "attention")),
        ("degraded", True, ("DEGRADED", "attention")),
        ("failed", False, ("FAILED", "error")),
        ("disconnected", False, ("OFFLINE", "offline")),
    ],
)
def test_connection_presentation_uses_semantic_state_colors(
    state: str, connected: bool, expected: tuple[str, str]
) -> None:
    assert _connection_presentation(state, connected) == expected


async def test_initial_connect_failure_leaves_an_explicit_failed_state() -> None:
    async def unreachable(request: httpx.Request) -> httpx.Response:
        raise httpx.ConnectError("unreachable", request=request)

    config = ClientConfig(
        base_url="http://server.test",
        get_retry_attempts=1,
        retry_initial_s=0.01,
        transport_mode="compatibility_poll",
    )
    app = FastSimTui(
        config,
        client_factory=lambda value: FastSimHttpClient(value, transport=httpx.MockTransport(unreachable)),
    )
    async with app.run_test(size=(120, 30)) as pilot:
        app.action_toggle_connection()
        await pilot.pause(0.2)
        status = app.query_one("#connection-status", Static)
        assert "FAILED" in str(status.render())
        assert status.has_class("-error")
        assert str(app.query_one("#connect", Button).label) == "Connect"
        assert "TransportFailure" in str(app.query_one("#activity-message", Static).render())


@pytest.mark.parametrize("size", [(160, 50), (80, 24)])
async def test_auto_connect_preserves_configured_bearer_token_on_every_request(
    size: tuple[int, int], fake_server: FakeFastSimServer
) -> None:
    config = ClientConfig(
        base_url="http://server.test",
        token=SecretStr("base-secret"),
        poll_interval_s=0.1,
        transport_mode="compatibility_poll",
    )
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=size) as pilot:
        await pilot.pause(0.4)
        assert fake_server.requests
        assert all(request.headers.get("Authorization") == "Bearer base-secret" for request in fake_server.requests)


async def test_explicit_token_input_overrides_configured_bearer_token(fake_server: FakeFastSimServer) -> None:
    config = ClientConfig(
        base_url="http://server.test",
        token=SecretStr("base-secret"),
        poll_interval_s=0.1,
        transport_mode="compatibility_poll",
    )
    app = FastSimTui(config, client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport))
    async with app.run_test(size=(160, 50)) as pilot:
        app.query_one("#token", Input).value = "explicit-secret"
        app.action_toggle_connection()
        await pilot.pause(0.4)
        assert fake_server.requests
        assert all(request.headers.get("Authorization") == "Bearer explicit-secret" for request in fake_server.requests)


async def test_compatibility_poll_visibly_degrades_and_recovers(fake_server: FakeFastSimServer) -> None:
    available = True

    async def switchable(request: httpx.Request) -> httpx.Response:
        if not available:
            raise httpx.ConnectError("server dropped", request=request)
        return await fake_server.handle(request)

    config = ClientConfig(
        base_url="http://server.test",
        poll_interval_s=0.1,
        get_retry_attempts=1,
        retry_initial_s=0.01,
        transport_mode="compatibility_poll",
    )
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=httpx.MockTransport(switchable)),
    )
    async with app.run_test(size=(124, 32)) as pilot:
        await pilot.pause(0.3)
        status = app.query_one("#connection-status", Static)
        assert "POLL" in str(status.render())
        assert status.has_class("-online")

        available = False
        await pilot.pause(0.4)
        assert "DEGRADED" in str(status.render())
        assert status.has_class("-attention")

        available = True
        await pilot.pause(0.3)
        assert "POLL" in str(status.render())
        assert status.has_class("-online")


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


@pytest.mark.parametrize("size", [(160, 50), (80, 24)])
async def test_camera_view_directly_discovers_and_selects_the_only_camera(
    size: tuple[int, int], fake_server: FakeFastSimServer
) -> None:
    config = ClientConfig(base_url="http://server.test", poll_interval_s=0.1, transport_mode="compatibility_poll")
    app = FastSimTui(
        config,
        auto_connect=True,
        client_factory=lambda value: FastSimHttpClient(value, transport=fake_server.transport),
    )
    async with app.run_test(size=size) as pilot:
        await pilot.pause(0.3)
        assert fake_server.counts[("GET", "/api/v1/scene/catalog")] == 0
        app.action_switch_view("camera")
        await pilot.pause(0.3)
        assert fake_server.counts[("GET", "/api/v1/scene/catalog")] == 1
        assert app._camera_ids == ("sensors.front",)
        assert app.query_one("#camera-select", Select).value == "sensors.front"
        assert app.query_one("#camera-id", Input).value == "sensors.front"


@pytest.mark.parametrize(
    "size",
    [(80, 24), (88, 32), (112, 32), (120, 32), (123, 32), (124, 32), (150, 40), (160, 50)],
)
async def test_actionable_controls_never_overflow_horizontally(size: tuple[int, int]) -> None:
    app = FastSimTui(ClientConfig(base_url="http://server.test", transport_mode="compatibility_poll"))
    selectors = {
        "dashboard": [],
        "launch": [],
        "scene": [],
        "camera": ["#camera-select", "#camera-start", "#camera-stop"],
        "control": ["#control-dt", "#control-preempt", "#control-timeout"],
        "plugins": [],
        "operations": ["#cancel-operation-id", "#inspect-operation", "#cancel-operation"],
        "logs": [],
        "metrics": [],
    }
    async with app.run_test(size=size) as pilot:
        await pilot.pause()
        for view, controls in selectors.items():
            app.action_switch_view(view)
            await pilot.pause()
            visible_controls = [*controls]
            if view == "camera" and not app.screen.has_class("-compact"):
                visible_controls.append("#camera-id")
            for selector in visible_controls:
                region = app.query_one(selector).region
                assert region.width > 0, (size, view, selector, region)
                assert region.x >= 0 and region.right <= size[0], (size, view, selector, region)
            pane = app.query_one(f"#{view}")
            for control in pane.query("Button, Input, Select"):
                if control.display and control.region.width > 0:
                    assert control.region.x >= 0 and control.region.right <= size[0], (
                        size,
                        view,
                        control.id,
                        control.region,
                    )
            if view == "camera":
                assert app.query_one("#camera-select").region.bottom <= app.query_one("#camera-meta").region.y
            if view == "control":
                assert app.query_one("#control-preempt").region.bottom <= app.query_one("#joint-path").region.y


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


def _inside(region: Region, *, width: int, height: int) -> bool:
    return region.x >= 0 and region.y >= 0 and region.right <= width and region.bottom <= height
