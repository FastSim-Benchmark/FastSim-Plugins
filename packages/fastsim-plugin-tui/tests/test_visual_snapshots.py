from __future__ import annotations

from collections.abc import Callable
from typing import Any

import pytest

from fastsim_plugin_tui.app import ConfirmScreen, FastSimTui
from fastsim_plugin_tui.config import ClientConfig


@pytest.mark.parametrize("terminal_size", [(80, 24), (88, 32), (160, 50)])
def test_offline_workstation_visual_contract(snap_compare: Callable[..., bool], terminal_size: tuple[int, int]) -> None:
    async def settle(pilot: Any) -> None:
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=terminal_size, run_before=settle)


def test_compact_help_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def open_help(pilot: Any) -> None:
        pilot.app.action_help()
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(80, 24), run_before=open_help)


def test_compact_navigation_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def open_navigation(pilot: Any) -> None:
        pilot.app.compact_view_menu_pressed()
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(80, 24), run_before=open_navigation)


def test_connected_status_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def show_connected(pilot: Any) -> None:
        pilot.app._set_connection_status("REALTIME", level="online")
        pilot.app._set_activity("Realtime session established.", level="success")
        pilot.app.query_one("#connect").label = "Disconnect"
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(124, 32), run_before=show_connected)


def test_error_status_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def show_error(pilot: Any) -> None:
        pilot.app._set_connection_status("FAILED", level="error")
        pilot.app._set_activity("TransportFailure: server refused the connection.", level="error")
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(80, 24), run_before=show_error)


def test_short_confirmation_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def show_confirmation(pilot: Any) -> None:
        pilot.app.push_screen(ConfirmScreen("Reset the current simulation?"))
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(160, 50), run_before=show_confirmation)


def test_long_confirmation_visual_contract(snap_compare: Callable[..., bool]) -> None:
    async def show_confirmation(pilot: Any) -> None:
        pilot.app.push_screen(ConfirmScreen("Confirm operation for " + "/workspace/scene/entity/" * 60))
        await pilot.pause()

    assert snap_compare(_app(), terminal_size=(80, 24), run_before=show_confirmation)


def _app() -> FastSimTui:
    return FastSimTui(
        ClientConfig(
            base_url="http://127.0.0.1:8000",
            transport_mode="compatibility_poll",
        )
    )
