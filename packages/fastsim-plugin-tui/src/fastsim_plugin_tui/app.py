"""Textual operator workstation for one remote FastSim Server."""

from __future__ import annotations

import asyncio
import json
import math
import os
from collections.abc import Callable, Coroutine, Iterable, Mapping
from contextlib import suppress
from functools import partial
from pathlib import Path
from typing import Any, cast

from pydantic import SecretStr, ValidationError
from rich.json import JSON
from rich.text import Text
from textual import on
from textual.app import App, ComposeResult, SystemCommand
from textual.binding import Binding
from textual.containers import Horizontal, Vertical, VerticalScroll
from textual.css.query import NoMatches
from textual.screen import ModalScreen, Screen
from textual.timer import Timer
from textual.widgets import (
    Button,
    DataTable,
    Footer,
    Input,
    Label,
    OptionList,
    RichLog,
    Select,
    Static,
    TabbedContent,
    TabPane,
    TextArea,
    Tree,
)
from textual.widgets.option_list import Option

from .client import FastSimHttpClient
from .config import ClientConfig
from .errors import ClientFailure
from .models import ConsoleSnapshot, JointPathInput, JsonObject, JsonValue, PhysicalTracksInput
from .preview import render_encoded
from .telemetry import TelemetryService

ClientFactory = Callable[[ClientConfig], FastSimHttpClient]
AsyncAction = Callable[[], Coroutine[Any, Any, None]]

_MUTATION_BUTTONS = (
    "prepare",
    "start",
    "pause-resume",
    "step",
    "reset",
    "stop",
    "close-run",
    "launch-server",
    "launch-upload",
    "submit-control",
    "submit-tracks",
    "cancel-operation",
)

_VIEWS = (
    ("Overview", "dashboard"),
    ("Launch", "launch"),
    ("Scene", "scene"),
    ("Camera", "camera"),
    ("Control", "control"),
    ("Plugins", "plugins"),
    ("Operations", "operations"),
    ("Logs", "logs"),
    ("Metrics", "metrics"),
)
_VIEW_IDS = frozenset(view for _, view in _VIEWS)
_VIEW_PRESENTATION = {view: (index, label) for index, (label, view) in enumerate(_VIEWS, start=1)}


class ConfirmScreen(ModalScreen[bool]):
    """Explicit gate for destructive or authority-changing operations."""

    def __init__(self, message: str) -> None:
        super().__init__()
        self._message = message

    def compose(self) -> ComposeResult:
        with Vertical(id="confirm-box"):
            with VerticalScroll(id="confirm-message-scroll"):
                yield Label(self._message, id="confirm-message", markup=False)
            with Horizontal(id="confirm-actions"):
                yield Button("Cancel", id="confirm-no")
                yield Button("Confirm", variant="warning", id="confirm-yes")

    @on(Button.Pressed)
    def answer(self, event: Button.Pressed) -> None:
        self.dismiss(event.button.id == "confirm-yes")


class HelpScreen(ModalScreen[None]):
    def compose(self) -> ComposeResult:
        with Vertical(id="help-box"):
            with VerticalScroll(id="help-content"):
                yield Static(
                    "[b]FastSim Terminal Workstation[/b]\n\n"
                    "[b]Navigate[/b]   1–9 views      Ctrl+P commands      Tab next field\n"
                    "[b]Operate[/b]    C connect      Space pause/resume   N step\n"
                    "[b]Run[/b]        R reset        S stop               F5 refresh\n"
                    "[b]General[/b]    ? help         Q quit\n\n"
                    "Lifecycle shortcuts obey the same Server admission gates as the visible buttons.\n"
                    "Only the active view requests its realtime channels; leaving Camera stops preview work."
                )
            yield Button("Close", id="help-close", variant="primary")

    @on(Button.Pressed, "#help-close")
    def close_help(self) -> None:
        self.dismiss(None)


class CompactNavigationScreen(ModalScreen[str | None]):
    """Keyboard and mouse discoverable view switcher for narrow terminals."""

    def __init__(self, active_view: str) -> None:
        super().__init__()
        self._active_view = active_view

    def compose(self) -> ComposeResult:
        with Vertical(id="compact-nav-box"):
            yield Static("WORKSTATION VIEWS", id="compact-nav-title")
            yield OptionList(
                *(Option(f"{index}  {label}", id=view) for index, (label, view) in enumerate(_VIEWS, start=1)),
                id="compact-nav-options",
            )
            yield Button("Close", id="compact-nav-close")

    def on_mount(self) -> None:
        options = self.query_one("#compact-nav-options", OptionList)
        options.highlighted = next(
            (index for index, (_, view) in enumerate(_VIEWS) if view == self._active_view),
            0,
        )
        options.focus()

    @on(OptionList.OptionSelected, "#compact-nav-options")
    def view_selected(self, event: OptionList.OptionSelected) -> None:
        self.dismiss(event.option_id)

    @on(Button.Pressed, "#compact-nav-close")
    def close_navigation(self) -> None:
        self.dismiss(None)


class FastSimTui(App[None]):
    """Backend-neutral terminal workstation outside the simulation process."""

    TITLE = "FastSim Workstation"
    SUB_TITLE = "fastsim-http/1 + fastsim-realtime/1"
    CSS_PATH = "workstation.tcss"
    HORIZONTAL_BREAKPOINTS = [(0, "-compact"), (124, "-standard"), (156, "-wide")]
    PAUSE_GC_ON_SCROLL = True
    TOOLTIP_DELAY = 0.35
    BINDINGS = [
        Binding("c", "toggle_connection", "Connect", show=True),
        Binding("space", "pause_resume", "Pause/Resume", show=True),
        Binding("n", "single_step", "Step", show=True),
        Binding("r", "reset", "Reset", show=False),
        Binding("s", "stop_run", "Stop", show=False),
        Binding("f5", "refresh", "Refresh", show=True),
        Binding("1", "switch_view('dashboard')", "Overview", show=False),
        Binding("2", "switch_view('launch')", "Launch", show=False),
        Binding("3", "switch_view('scene')", "Scene", show=False),
        Binding("4", "switch_view('camera')", "Camera", show=False),
        Binding("5", "switch_view('control')", "Control", show=False),
        Binding("6", "switch_view('plugins')", "Plugins", show=False),
        Binding("7", "switch_view('operations')", "Operations", show=False),
        Binding("8", "switch_view('logs')", "Logs", show=False),
        Binding("9", "switch_view('metrics')", "Metrics", show=False),
        Binding("question_mark", "help", "Help", key_display="?", show=True),
        Binding("q", "quit", "Quit", show=True),
    ]

    def __init__(
        self,
        config: ClientConfig,
        *,
        auto_connect: bool = False,
        client_factory: ClientFactory | None = None,
    ) -> None:
        super().__init__()
        self._base_config = config
        self._auto_connect = auto_connect
        self._client_factory = client_factory or FastSimHttpClient
        self._telemetry: TelemetryService | None = None
        self._render_timer: Timer | None = None
        self._rendered_sequence = -1
        self._rendered_event_sequence = 0
        self._rendered_errors: tuple[str, ...] = ()
        self._rendered_log_keys: set[str] = set()
        self._rendered_applied_keys: set[str] = set()
        self._camera_ids: tuple[str, ...] = ()
        self._active_view = "dashboard"
        self._catalog_signature: tuple[int | None, object] | None = None
        self._camera_catalog_signature: tuple[int | None, object] | None = None
        self._scene_entities: list[JsonObject] = []
        self._scene_total = 0
        self._selected_entity: str | None = None
        self._targets: dict[str, JsonObject] = {}
        self._mutation_lock = asyncio.Lock()
        self._mutation_busy = False
        self._unmounting = False

    def compose(self) -> ComposeResult:
        with Horizontal(id="title-bar"):
            yield Static("FASTSIM", id="brand")
            yield Static("Terminal Workstation", id="product-name")
            yield Static("OFFLINE", id="connection-status", classes="-offline")
        with Horizontal(id="connection"):
            yield Input(
                value=self._base_config.base_url,
                placeholder="FastSim Server URL",
                id="url",
                tooltip="HTTP or HTTPS address of the FastSim Server control plane",
            )
            yield Input(
                placeholder="Bearer token (optional)",
                password=True,
                id="token",
                tooltip="Authentication token; leave empty for a local unauthenticated Server",
            )
            yield Button(
                "Connect",
                id="connect",
                variant="success",
                tooltip="Open or close the Server session (C)",
            )
        yield Static(
            "Enter a Server address, then connect. No telemetry is requested while offline.",
            id="activity-message",
        )
        yield Button(
            _compact_navigation_label("dashboard"),
            id="compact-view-menu",
            tooltip="Current workstation view; open to discover every view",
        )
        with TabbedContent(initial="dashboard"):
            with TabPane("1  Overview", id="dashboard"):
                with Horizontal(id="lifecycle-toolbar", classes="toolbar"):
                    yield Button("Prepare", id="prepare", tooltip="Prepare the current Run")
                    yield Button("Start", id="start", variant="success", tooltip="Start the prepared Run")
                    yield Button("Pause", id="pause-resume", tooltip="Pause or resume simulation (Space)")
                    yield Input(value="1", placeholder="ticks", id="step-count", tooltip="Ticks advanced by Step")
                    yield Button("Step", id="step", tooltip="Advance the paused Run (N)")
                    yield Button("Reset", id="reset", variant="warning", tooltip="Reset the current Run (R)")
                    yield Button("Stop", id="stop", variant="error", tooltip="Stop the current Run (S)")
                    yield Button("Close", id="close-run", variant="error", tooltip="Close and release the Run slot")
                with Horizontal(id="dashboard-layout"):
                    with Vertical(id="dashboard-main"):
                        with Horizontal(id="metric-strip"):
                            yield Static("LIFECYCLE\n—", id="metric-lifecycle", classes="metric-card")
                            yield Static("SIM TIME\n—", id="metric-sim-time", classes="metric-card")
                            yield Static("TICK\n—", id="metric-tick", classes="metric-card")
                            yield Static("FPS\n—", id="metric-fps", classes="metric-card")
                            yield Static("TICK RATE\n—", id="metric-rate", classes="metric-card")
                            yield Static("GENERATION\n—", id="metric-generation", classes="metric-card")
                        yield Static("No connection", id="dashboard-metrics", classes="panel")
                        yield Static("Connect to inspect the current Run.", id="dashboard-state", classes="panel")
                    with Vertical(id="dashboard-side"):
                        yield Static("RUN CONTEXT", classes="section-title")
                        yield Static("No active session", id="dashboard-summary", classes="panel")
                        yield Static("REALTIME DEMAND", classes="section-title")
                        yield Static("run", id="dashboard-subscriptions", classes="panel")
            with TabPane("2  Launch", id="launch"), VerticalScroll(id="launch-fields"):
                yield Select(
                    [("Open", "open"), ("Prepared", "prepared"), ("Running", "running")],
                    value="running",
                    allow_blank=False,
                    id="launch-target-state",
                    tooltip="Lifecycle state requested after the configuration opens",
                )
                yield Input(placeholder="Server root alias, for example demos", id="launch-root")
                yield Input(placeholder="Server configuration path, for example 01/run.yaml", id="launch-config")
                yield Button(
                    "Launch server path",
                    id="launch-server",
                    variant="success",
                    tooltip="Launch a configuration already available under an allowed Server root",
                )
                yield Input(placeholder="Local YAML, JSON or TOML path", id="upload-path")
                yield Button(
                    "Upload and launch",
                    id="launch-upload",
                    variant="success",
                    tooltip="Upload a local configuration and launch it on the Server",
                )
                yield Static(
                    "Launching replaces the occupied Run slot only after confirmation. The operation ID remains "
                    "available in Operations for progress and failure details.",
                    id="launch-note",
                    classes="panel",
                )
            with TabPane("3  Scene", id="scene"):
                with Horizontal(classes="toolbar"):
                    yield Button("Load more", id="scene-load-more", tooltip="Read the next bounded catalog page")
                    yield Static("No catalog", id="scene-page-status")
                with Horizontal(id="scene-layout"):
                    yield Tree("Scene", id="scene-tree")
                    yield Static("Select an entity", id="scene-detail")
            with TabPane("4  Camera", id="camera"):
                with Horizontal(id="camera-toolbar", classes="toolbar"):
                    yield Select([], prompt="Discovered cameras", id="camera-select")
                    yield Input(placeholder="Camera entity id", id="camera-id")
                    yield Button(
                        "Live preview",
                        id="camera-start",
                        variant="success",
                        tooltip="Fetch latest encoded frames while this view remains visible",
                    )
                    yield Button("Stop preview", id="camera-stop", tooltip="Stop the camera worker immediately")
                yield Static("No camera selected", id="camera-meta", classes="panel")
                yield Static("Choose a scene camera to begin demand-driven preview.", id="camera-preview")
            with TabPane("5  Control", id="control"), VerticalScroll(id="control-fields"):
                yield Select([], prompt="Control target", id="control-target")
                yield Static("Open this tab to discover control targets.", id="control-target-detail", classes="panel")
                yield Input(placeholder="Actor, for example robots.droid", id="control-actor")
                yield Input(placeholder="Resource group, for example arm", id="control-group")
                with Horizontal(id="control-trajectory-options", classes="toolbar"):
                    yield Input(value="0.0166666667", placeholder="dt seconds", id="control-dt")
                    yield Select(
                        [("Queue", False), ("Preempt", True)], value=False, allow_blank=False, id="control-preempt"
                    )
                    yield Input(placeholder="Timeout seconds, optional", id="control-timeout")
                yield TextArea("[[0.0, 0.0]]", language="json", id="joint-path")
                yield Button(
                    "Submit joint path",
                    id="submit-control",
                    variant="warning",
                    tooltip="Validate and submit the JSON joint path after confirmation",
                )
                yield Static("Physical tracks", classes="section-title")
                yield TextArea(_track_template(), language="json", id="physical-tracks")
                yield Button(
                    "Submit physical tracks",
                    id="submit-tracks",
                    variant="warning",
                    tooltip="Validate and submit multi-resource physical tracks after confirmation",
                )
                yield Static("Applied control", classes="section-title")
                yield RichLog(id="applied-log", wrap=True, highlight=True, markup=True)
            with TabPane("6  Plugins", id="plugins"):
                yield DataTable(id="plugin-table", zebra_stripes=True)
                yield RichLog(id="plugin-events", wrap=True, highlight=True, markup=True)
            with TabPane("7  Operations", id="operations"):
                with Horizontal(id="operation-toolbar", classes="toolbar"):
                    yield Input(placeholder="Operation UUID", id="cancel-operation-id")
                    yield Button("Inspect", id="inspect-operation", tooltip="Read exact operation progress and detail")
                    yield Button(
                        "Cancel",
                        id="cancel-operation",
                        variant="warning",
                        tooltip="Request cancellation after confirmation",
                    )
                yield DataTable(id="operation-table", zebra_stripes=True)
                yield Static("Select an operation", id="operation-detail", classes="panel")
            with TabPane("8  Logs", id="logs"):
                yield RichLog(id="logs-log", wrap=False, highlight=True, markup=True)
            with TabPane("9  Metrics", id="metrics"):
                yield Static(
                    "Metrics are demand-subscribed while this tab is visible.", id="metrics-detail", classes="panel"
                )
        yield Footer(compact=True)

    def on_mount(self) -> None:
        plugin_table = self.query_one("#plugin-table", DataTable)
        plugin_table.add_columns("Instance", "Use", "State", "Details")
        operation_table = self.query_one("#operation-table", DataTable)
        operation_table.add_columns("Operation", "Kind", "State", "Progress", "Result")
        self._render_timer = self.set_interval(0.1, self._render_latest)
        self._apply_control_gates(ConsoleSnapshot())
        if self._auto_connect:
            self.run_worker(self._connect(), name="auto-connect", group="connection", exclusive=True)

    def get_system_commands(self, screen: Screen[Any]) -> Iterable[SystemCommand]:
        """Expose important navigation without making operators memorize shortcuts."""

        yield from super().get_system_commands(screen)
        for label, view in _VIEWS:
            yield SystemCommand(f"Open {label}", f"Switch to the {label} view", partial(self.action_switch_view, view))
        yield SystemCommand("Connect or disconnect", "Toggle the FastSim Server session", self.action_toggle_connection)
        yield SystemCommand("Refresh", "Request an explicit telemetry refresh", self.action_refresh)

    async def on_unmount(self) -> None:
        self._unmounting = True
        timer = self._render_timer
        self._render_timer = None
        if timer is not None:
            timer.stop()
        self.workers.cancel_group(self, "camera")
        self.workers.cancel_group(self, "view")
        if self._telemetry is not None:
            await self._telemetry.stop()
        self._telemetry = None

    @on(TabbedContent.TabActivated)
    def tab_activated(self, event: TabbedContent.TabActivated) -> None:
        view = event.pane.id or "dashboard"
        self._active_view = view
        self.query_one("#compact-view-menu", Button).label = _compact_navigation_label(view)
        self._rendered_sequence = -1
        if view != "camera":
            self.workers.cancel_group(self, "camera")
        if self._telemetry is not None and self._telemetry.running:
            self.run_worker(
                self._worker_guarded(lambda: self._activate_view(view)),
                name=f"view-{view}",
                group="view",
                exclusive=True,
            )

    def action_switch_view(self, view: str) -> None:
        if view not in _VIEW_IDS:
            return
        self.query_one(TabbedContent).active = view

    @on(Button.Pressed, "#compact-view-menu")
    def compact_view_menu_pressed(self) -> None:
        def selected(view: str | None) -> None:
            if view is not None:
                self.action_switch_view(view)

        self.push_screen(CompactNavigationScreen(self._active_view), selected)

    async def _activate_view(self, view: str) -> None:
        telemetry = self._require_telemetry()
        await telemetry.set_view(view)
        if view == "control":
            await self._load_control_targets()

    @on(Button.Pressed, "#connect")
    def connect_pressed(self) -> None:
        self.action_toggle_connection()

    def action_toggle_connection(self) -> None:
        if self._telemetry is not None and self._telemetry.running:
            self.run_worker(self._disconnect(), name="disconnect", group="connection", exclusive=True)
        else:
            self.run_worker(self._connect(), name="connect", group="connection", exclusive=True)

    async def _connect(self) -> None:
        telemetry: TelemetryService | None = None
        try:
            self._set_connection_status("CONNECTING", level="attention")
            self._set_activity("Opening FastSim Server session…")
            token_value = self.query_one("#token", Input).value
            updates: dict[str, object] = {"base_url": self.query_one("#url", Input).value}
            if token_value:
                updates["token"] = SecretStr(token_value)
            config = self._base_config.model_copy(update=updates)
            config = ClientConfig.model_validate(config.model_dump())
            telemetry = TelemetryService(self._client_factory(config))
            await telemetry.start()
            await telemetry.set_view(self._active_view)
            previous = self._telemetry
            self._telemetry = telemetry
            if previous is not None:
                await previous.stop()
            self._reset_render_state()
            self.query_one("#connect", Button).label = "Disconnect"
            if config.transport_mode == "compatibility_poll":
                self._set_activity("Connected with explicit compatibility polling.", level="success")
                self.notify("Connected in explicit compatibility polling mode", severity="warning")
            else:
                self._set_activity(
                    "Realtime session established. Only this view's channels are active.", level="success"
                )
                self.notify("Connected with fastsim-realtime/1", severity="information")
            if self._active_view == "control":
                await self._worker_guarded(self._load_control_targets)
        except (ClientFailure, ValidationError, ValueError) as exc:
            if telemetry is not None:
                await telemetry.stop()
            self._telemetry = None
            self.query_one("#connect", Button).label = "Connect"
            self._set_connection_status("FAILED", level="error")
            self._report_error(exc)

    async def _disconnect(self) -> None:
        telemetry = self._telemetry
        self._telemetry = None
        self.workers.cancel_group(self, "camera")
        if telemetry is not None:
            await telemetry.stop()
        if self._unmounting:
            return
        self.query_one("#connect", Button).label = "Connect"
        self._set_connection_status("OFFLINE", level="offline")
        self._set_activity("Disconnected. Realtime demand and camera work are stopped.")
        self._apply_control_gates(ConsoleSnapshot())

    def _reset_render_state(self) -> None:
        self._rendered_sequence = -1
        self._rendered_event_sequence = 0
        self._rendered_errors = ()
        self._rendered_log_keys.clear()
        self._rendered_applied_keys.clear()
        self._catalog_signature = None
        self._camera_catalog_signature = None
        self._scene_entities = []
        self._scene_total = 0
        self._selected_entity = None
        self.query_one("#plugin-events", RichLog).clear()
        self.query_one("#logs-log", RichLog).clear()
        self.query_one("#applied-log", RichLog).clear()

    def action_refresh(self) -> None:
        if self._telemetry is not None:
            self._telemetry.refresh_now()
            self._set_activity("Refresh requested for the active view.")

    def _render_latest(self) -> None:
        if self._unmounting:
            return
        telemetry = self._telemetry
        if telemetry is None:
            return
        snapshot = telemetry.latest
        if snapshot.sequence == self._rendered_sequence:
            return
        self._rendered_sequence = snapshot.sequence
        try:
            self._render_connection_status(snapshot)
            render_active = {
                "dashboard": self._render_dashboard,
                "scene": self._render_scene,
                "camera": self._render_camera_catalog,
                "plugins": self._render_plugins,
                "operations": self._render_operations,
                "logs": self._render_logs,
                "metrics": self._render_metrics,
                "control": self._render_applied,
            }.get(self._active_view)
            if render_active is not None:
                render_active(snapshot)
            self._apply_control_gates(snapshot)
        except NoMatches:
            self._unmounting = True
            timer = self._render_timer
            self._render_timer = None
            if timer is not None:
                timer.stop()

    def _render_connection_status(self, snapshot: ConsoleSnapshot) -> None:
        label, level = _connection_presentation(snapshot.connection_state, snapshot.connected)
        lifecycle = snapshot.lifecycle_state.upper()
        suffix = f" / {lifecycle}" if lifecycle != "UNKNOWN" else ""
        self._set_connection_status(f"{label}{suffix}", level=level)

    def _render_dashboard(self, snapshot: ConsoleSnapshot) -> None:
        state = snapshot.lifecycle_state
        tick = snapshot.tick
        generation = snapshot.generation
        sim_time = snapshot.sim_time_s
        reported_fps = snapshot.fps
        measured = snapshot.measured_tick_hz
        self._render_metric(
            "#metric-lifecycle",
            "LIFECYCLE",
            state.upper(),
            "ready" if snapshot.run.get("ready") is True else "not ready",
            level="good" if state in {"running", "paused", "prepared"} else "warn",
        )
        self._render_metric(
            "#metric-sim-time",
            "SIM TIME",
            f"{sim_time:.3f} s" if sim_time is not None else "—",
            "simulation clock",
        )
        self._render_metric("#metric-tick", "TICK", str(tick) if tick is not None else "—", "physics steps")
        self._render_metric(
            "#metric-fps",
            "FPS",
            f"{reported_fps:.1f}" if reported_fps is not None else "—",
            "Server reported",
        )
        self._render_metric(
            "#metric-rate",
            "TICK RATE",
            f"{measured:.1f} Hz" if measured is not None else "—",
            "client measured",
        )
        self._render_metric(
            "#metric-generation",
            "GENERATION",
            str(snapshot.slot_generation or "—"),
            f"world {generation or '—'}",
        )
        active_channels = tuple(sorted(self._require_telemetry().active_channels))
        lines = [
            f"transport: {snapshot.connection_state}    lifecycle: {state}",
            f"slot generation: {snapshot.slot_generation or '-'}    world generation: {generation or '-'}",
            f"tick: {tick if tick is not None else '-'}    sim time: {sim_time if sim_time is not None else '-'} s",
            f"reported FPS: {reported_fps:.1f}" if reported_fps is not None else "reported FPS: -",
            f"measured tick rate: {measured:.1f} tick/s" if measured is not None else "measured tick rate: -",
            f"subscriptions: {', '.join(active_channels) or 'run only'}",
        ]
        self.query_one("#dashboard-metrics", Static).update("\n".join(lines))
        run_id = _string_field(snapshot.run, "run_id") or "—"
        backend = _string_field(snapshot.run, "backend", "backend_id") or _nested_string(
            snapshot.run, "runtime", "backend"
        )
        summary = Text()
        summary.append("RUN\n", style="#8493a3")
        summary.append(f"{run_id}\n\n", style="bold #f2f6fa")
        summary.append("BACKEND\n", style="#8493a3")
        summary.append(f"{backend or '—'}\n\n", style="bold #dce5ed")
        summary.append("SLOT\n", style="#8493a3")
        summary.append(str(snapshot.slot_generation or "—"), style="bold #dce5ed")
        self.query_one("#dashboard-summary", Static).update(summary)
        demand = Text()
        demand.append("Active now\n", style="#8493a3")
        demand.append("\n".join(active_channels) or "run", style="bold #79d6b2")
        demand.append("\n\nHidden views: no subscriptions", style="#738292")
        self.query_one("#dashboard-subscriptions", Static).update(demand)
        self.query_one("#dashboard-state", Static).update(
            JSON.from_data(
                {
                    "run": snapshot.run,
                    "state": snapshot.state,
                    "control_state": snapshot.control_state,
                    "capabilities": snapshot.capabilities,
                },
                indent=2,
            )
        )

    def _render_metric(self, selector: str, label: str, value: str, detail: str, *, level: str = "") -> None:
        card = self.query_one(selector, Static)
        card.set_class(level == "good", "-good")
        card.set_class(level == "warn", "-warn")
        content = Text()
        content.append(f"{label}\n", style="#8292a2")
        content.append(value, style="bold #edf3f8")
        if not self.screen.has_class("-compact"):
            content.append(f"\n{detail}", style="#718090")
        card.update(content)

    def _apply_control_gates(self, snapshot: ConsoleSnapshot) -> None:
        allowed_value = snapshot.run.get("allowed_lifecycle_actions")
        allowed = (
            {item for item in allowed_value if isinstance(item, str)} if isinstance(allowed_value, list) else set()
        )
        lifecycle = snapshot.capabilities.get("lifecycle")
        lifecycle_caps = lifecycle if isinstance(lifecycle, dict) else {}
        for action in ("prepare", "start", "step", "reset", "stop", "close"):
            button_id = "close-run" if action == "close" else action
            self.query_one(f"#{button_id}", Button).disabled = not (
                snapshot.connected and action in allowed and lifecycle_caps.get(action) is True
            )
        pause_action = "resume" if snapshot.lifecycle_state == "paused" else "pause"
        pause = self.query_one("#pause-resume", Button)
        pause.label = "Resume" if pause_action == "resume" else "Pause"
        pause.disabled = not (
            snapshot.connected and pause_action in allowed and lifecycle_caps.get(pause_action) is True
        )
        writes = snapshot.capabilities.get("writes")
        writable = writes if isinstance(writes, dict) else {}
        configuration = snapshot.connected and writable.get("configuration") is True
        self.query_one("#launch-server", Button).disabled = not configuration
        self.query_one("#launch-upload", Button).disabled = not configuration
        control = snapshot.connected and writable.get("control") is True and snapshot.run.get("accepting_work") is True
        self.query_one("#submit-control", Button).disabled = not control
        self.query_one("#submit-tracks", Button).disabled = not control
        self.query_one("#cancel-operation", Button).disabled = not snapshot.connected
        reads = snapshot.capabilities.get("reads")
        readable = reads if isinstance(reads, dict) else {}
        camera_key = f"camera_{self._base_config.camera_format}"
        self.query_one("#camera-start", Button).disabled = not (snapshot.connected and readable.get(camera_key) is True)
        if self._mutation_busy:
            self._set_mutations_disabled(True)

    def _render_scene(self, snapshot: ConsoleSnapshot) -> None:
        catalog = snapshot.scene_catalog
        signature = _catalog_identity(snapshot)
        if signature == self._catalog_signature:
            if self._selected_entity is not None:
                self._show_entity_detail(snapshot, self._selected_entity)
            return
        self._catalog_signature = signature
        self._scene_entities = _entity_rows(catalog)
        total = catalog.get("total")
        self._scene_total = total if type(total) is int else len(self._scene_entities)
        self._rebuild_scene_tree(snapshot)

    def _render_camera_catalog(self, snapshot: ConsoleSnapshot) -> None:
        signature = _catalog_identity(snapshot)
        if signature == self._camera_catalog_signature:
            return
        self._camera_catalog_signature = signature
        entities = (
            self._scene_entities if signature == self._catalog_signature else _entity_rows(snapshot.scene_catalog)
        )
        self._update_camera_options(entities)

    def _rebuild_scene_tree(self, snapshot: ConsoleSnapshot) -> None:
        tree = self.query_one("#scene-tree", Tree)
        tree.clear()
        root = tree.root
        root.expand()
        groups: dict[str, Any] = {}
        for entity in self._scene_entities:
            entity_id = _string_field(entity, "entity_id", "id") or "unknown"
            kind = _string_field(entity, "kind", "entity_kind") or "entity"
            group = groups.get(kind)
            if group is None:
                group = root.add(kind)
                groups[kind] = group
            group.add_leaf(entity_id.rsplit(".", 1)[-1], data=entity_id)
        self._update_camera_options(self._scene_entities)
        self._camera_catalog_signature = _catalog_identity(snapshot)
        remaining = max(self._scene_total - len(self._scene_entities), 0)
        self.query_one("#scene-load-more", Button).disabled = remaining == 0
        self.query_one("#scene-page-status", Static).update(
            f"{len(self._scene_entities)} / {self._scene_total} entities"
        )
        if self._selected_entity is not None:
            self._show_entity_detail(snapshot, self._selected_entity)

    def _update_camera_options(self, entities: list[JsonObject]) -> None:
        cameras = {
            entity_id
            for entity in entities
            if (entity_id := _string_field(entity, "entity_id", "id")) is not None
            and ("camera" in (_string_field(entity, "kind", "entity_kind") or "").lower() or _looks_like_camera(entity))
        }
        self._camera_ids = tuple(sorted(cameras))
        select = self.query_one("#camera-select", Select)
        camera_id = self.query_one("#camera-id", Input)
        current = camera_id.value
        select.set_options((value, value) for value in self._camera_ids)
        if current in self._camera_ids:
            select.value = current
        elif len(self._camera_ids) == 1:
            select.value = self._camera_ids[0]
            camera_id.value = self._camera_ids[0]
        camera_id.tooltip = (
            f"Discovered cameras: {', '.join(self._camera_ids)}" if self._camera_ids else "No camera in catalog"
        )

    @on(Button.Pressed, "#scene-load-more")
    def scene_load_more_pressed(self) -> None:
        self.run_worker(
            self._worker_guarded(self._load_more_scene),
            name="scene-page",
            group="scene-page",
            exclusive=True,
        )

    async def _load_more_scene(self) -> None:
        telemetry = self._require_telemetry()
        page = await telemetry.client.scene_catalog(offset=len(self._scene_entities))
        existing = {_string_field(row, "entity_id", "id") for row in self._scene_entities}
        self._scene_entities.extend(
            row for row in _entity_rows(page) if _string_field(row, "entity_id", "id") not in existing
        )
        total = page.get("total")
        if type(total) is int:
            self._scene_total = total
        self._rebuild_scene_tree(telemetry.latest)

    @on(Select.Changed, "#camera-select")
    def camera_selected(self, event: Select.Changed) -> None:
        if isinstance(event.value, str):
            self.query_one("#camera-id", Input).value = event.value

    @on(Tree.NodeSelected, "#scene-tree")
    def entity_selected(self, event: Tree.NodeSelected[str]) -> None:
        entity_id = event.node.data
        if isinstance(entity_id, str):
            self._selected_entity = entity_id
            snapshot = self._telemetry.latest if self._telemetry is not None else ConsoleSnapshot()
            self._show_entity_detail(snapshot, entity_id)

    def _show_entity_detail(self, snapshot: ConsoleSnapshot, entity_id: str) -> None:
        detail: JsonObject = {"entity_id": entity_id}
        for row in self._scene_entities:
            if _string_field(row, "entity_id", "id") == entity_id:
                detail["catalog"] = row
                break
        detail["state"] = _entity_state(snapshot, entity_id)
        self.query_one("#scene-detail", Static).update(JSON.from_data(detail, indent=2))

    def _render_plugins(self, snapshot: ConsoleSnapshot) -> None:
        table = self.query_one("#plugin-table", DataTable)
        table.clear()
        status = snapshot.plugins.get("status")
        source = status if isinstance(status, dict) else snapshot.plugins
        rows = source.get("instances") if isinstance(source, dict) else None
        if isinstance(rows, list):
            for raw in rows:
                if isinstance(raw, dict):
                    table.add_row(
                        _string_field(raw, "instance", "id", "name") or "-",
                        _string_field(raw, "use", "plugin") or "-",
                        _string_field(raw, "state", "status") or "-",
                        _compact_json(raw.get("detail", raw.get("details"))),
                    )
        event_log = self.query_one("#plugin-events", RichLog)
        for event in snapshot.events:
            sequence = event.get("sequence")
            if type(sequence) is int and sequence > self._rendered_event_sequence:
                event_log.write(JSON.from_data(event))
                self._rendered_event_sequence = sequence

    def _render_operations(self, snapshot: ConsoleSnapshot) -> None:
        table = self.query_one("#operation-table", DataTable)
        table.clear()
        rows = snapshot.operations.get("operations")
        if not isinstance(rows, list):
            return
        for raw in rows:
            if not isinstance(raw, dict):
                continue
            operation_id = _string_field(raw, "operation_id", "id") or "-"
            table.add_row(
                operation_id,
                _string_field(raw, "kind") or "-",
                _string_field(raw, "state", "status") or "-",
                _progress(raw),
                _compact_json(raw.get("result", raw.get("error"))),
                key=operation_id,
            )

    @on(DataTable.RowSelected, "#operation-table")
    def operation_selected(self, event: DataTable.RowSelected) -> None:
        operation_id = str(event.row_key.value)
        self.query_one("#cancel-operation-id", Input).value = operation_id
        self._start_operation_inspection(operation_id)

    @on(Button.Pressed, "#inspect-operation")
    def inspect_operation_pressed(self) -> None:
        operation_id = self.query_one("#cancel-operation-id", Input).value
        self._start_operation_inspection(operation_id)

    def _start_operation_inspection(self, operation_id: str) -> None:
        self.run_worker(
            self._worker_guarded(lambda: self._inspect_operation(operation_id)),
            name="operation-detail",
            group="detail",
            exclusive=True,
        )

    async def _inspect_operation(self, operation_id: str) -> None:
        if not operation_id:
            raise ValueError("operation UUID is required")
        value = await self._require_telemetry().read_operation(operation_id)
        self.query_one("#operation-detail", Static).update(JSON.from_data(value, indent=2))

    def _render_logs(self, snapshot: ConsoleSnapshot) -> None:
        log = self.query_one("#logs-log", RichLog)
        for entry in snapshot.logs:
            key = _item_identity(entry)
            if key not in self._rendered_log_keys:
                log.write(JSON.from_data(entry))
                self._rendered_log_keys.add(key)
        for error in snapshot.errors[-5:]:
            if error not in self._rendered_errors:
                log.write(Text(error, style="bold red"))
        self._rendered_errors = snapshot.errors[-5:]

    def _render_metrics(self, snapshot: ConsoleSnapshot) -> None:
        value = snapshot.metrics
        gpu = value.get("gpu_memory_bytes")
        lines = [
            f"PID            {value.get('pid', '-')}",
            f"CPU            {_finite_display(value.get('cpu_percent'))} %",
            f"Resident RAM   {_bytes(value.get('rss_bytes'))}",
            f"GPU memory     {_bytes(gpu)}",
            f"Sampled at     {value.get('sampled_at', '-')}",
        ]
        if gpu is None and value.get("gpu_memory_unavailable_reason"):
            lines.append(f"GPU status     {value['gpu_memory_unavailable_reason']}")
        self.query_one("#metrics-detail", Static).update("\n".join(lines))

    def _render_applied(self, snapshot: ConsoleSnapshot) -> None:
        log = self.query_one("#applied-log", RichLog)
        for item in snapshot.applied_control:
            key = _item_identity(item)
            if key not in self._rendered_applied_keys:
                log.write(JSON.from_data(item))
                self._rendered_applied_keys.add(key)

    async def _load_control_targets(self) -> None:
        value = await self._require_telemetry().read_control_targets()
        rows = value.get("targets")
        targets: dict[str, JsonObject] = {}
        options: list[tuple[str, str]] = []
        if isinstance(rows, list):
            for raw in rows:
                if not isinstance(raw, dict):
                    continue
                entity = _string_field(raw, "entity_id") or "unknown"
                group = _string_field(raw, "resource_group") or "default"
                key = f"{entity}|{group}"
                targets[key] = raw
                options.append((f"{entity} / {group}", key))
        self._targets = targets
        select = self.query_one("#control-target", Select)
        select.set_options(options)
        if len(options) == 1:
            select.value = options[0][1]
        self.query_one("#control-target-detail", Static).update(
            "No control targets advertised." if not options else f"{len(options)} control target(s) available."
        )

    @on(Select.Changed, "#control-target")
    def control_target_selected(self, event: Select.Changed) -> None:
        if not isinstance(event.value, str):
            return
        target = self._targets.get(event.value)
        if target is None:
            return
        entity = _string_field(target, "entity_id") or ""
        group = _string_field(target, "resource_group") or ""
        self.query_one("#control-actor", Input).value = entity
        self.query_one("#control-group", Input).value = group
        self.query_one("#control-target-detail", Static).update(JSON.from_data(target, indent=2))

    @on(Button.Pressed, "#prepare")
    def prepare_pressed(self) -> None:
        self._request_lifecycle("prepare", "prepare the current Run", confirm=False)

    @on(Button.Pressed, "#start")
    def start_pressed(self) -> None:
        self._request_lifecycle("start", "start the current Run", confirm=False)

    @on(Button.Pressed, "#pause-resume")
    def pause_resume_pressed(self) -> None:
        self.action_pause_resume()

    def action_pause_resume(self) -> None:
        snapshot = self._telemetry.latest if self._telemetry is not None else ConsoleSnapshot()
        action = "resume" if snapshot.lifecycle_state == "paused" else "pause"
        self._request_lifecycle(action, action, confirm=False)

    @on(Button.Pressed, "#step")
    def step_pressed(self) -> None:
        self.action_single_step()

    def action_single_step(self) -> None:
        self._request_lifecycle("step", "step the current Run", confirm=False)

    @on(Button.Pressed, "#reset")
    def reset_pressed(self) -> None:
        self.action_reset()

    def action_reset(self) -> None:
        self._request_lifecycle("reset", "reset the current Run", confirm=True)

    @on(Button.Pressed, "#stop")
    def stop_pressed(self) -> None:
        self.action_stop_run()

    def action_stop_run(self) -> None:
        self._request_lifecycle("stop", "stop the current Run", confirm=True)

    @on(Button.Pressed, "#close-run")
    def close_pressed(self) -> None:
        self._request_lifecycle("close", "close and release the current Run", confirm=True)

    def _request_lifecycle(self, action: str, description: str, *, confirm: bool) -> None:
        snapshot = self._telemetry.latest if self._telemetry is not None else ConsoleSnapshot()
        if not _lifecycle_admitted(snapshot, action):
            self._report_error(ValueError(f"{action} is not available while the Run is {snapshot.lifecycle_state}"))
            return
        self._run_mutation(description, lambda: self._lifecycle(action), confirm=confirm)

    async def _lifecycle(self, action: str) -> None:
        telemetry = self._require_telemetry()
        count = _positive_integer(self.query_one("#step-count", Input).value, "step count") if action == "step" else 1
        result = await telemetry.client.lifecycle(action, generation=telemetry.latest.slot_generation, count=count)
        self._store_operation(result)
        telemetry.refresh_now()
        self._set_activity(f"{action.capitalize()} accepted; tracking the resulting operation.", level="success")
        self.notify(f"{action} accepted")

    @on(Button.Pressed, "#launch-server")
    def launch_server_pressed(self) -> None:
        root = self.query_one("#launch-root", Input).value
        config_path = self.query_one("#launch-config", Input).value
        self._run_mutation(
            f"launch server configuration {root}:{config_path}",
            lambda: self._launch_server(root, config_path),
            confirm=True,
        )

    def _launch_target_state(self) -> str:
        value = self.query_one("#launch-target-state", Select).value
        if value not in {"open", "prepared", "running"}:
            raise ValueError("select one launch target state")
        return cast(str, value)

    async def _launch_server(self, root: str, config_path: str) -> None:
        if not root or not config_path:
            raise ValueError("server root and configuration path are required")
        telemetry = self._require_telemetry()
        target = cast(Any, self._launch_target_state())
        result = await telemetry.client.launch_server_path(root=root, config_path=config_path, target_state=target)
        self._store_operation(result)
        self.notify("Run launch accepted")

    @on(Button.Pressed, "#launch-upload")
    def launch_upload_pressed(self) -> None:
        path = Path(self.query_one("#upload-path", Input).value)
        self._run_mutation(
            f"upload and launch local configuration {path}",
            lambda: self._launch_upload(path),
            confirm=True,
        )

    async def _launch_upload(self, path: Path) -> None:
        telemetry = self._require_telemetry()
        target = cast(Any, self._launch_target_state())
        result = await telemetry.client.launch_upload(path, target_state=target)
        self._store_operation(result)
        self.notify("Uploaded Run launch accepted")

    @on(Button.Pressed, "#submit-control")
    def submit_control_pressed(self) -> None:
        self._run_mutation("submit this joint path", self._submit_control, confirm=True)

    async def _submit_control(self) -> None:
        path_value = json.loads(self.query_one("#joint-path", TextArea).text)
        value = JointPathInput.model_validate(
            {
                "actor": self.query_one("#control-actor", Input).value,
                "group": self.query_one("#control-group", Input).value,
                "path": path_value,
                "dt": float(self.query_one("#control-dt", Input).value),
                "preempt": self.query_one("#control-preempt", Select).value is True,
                "timeout_s": _optional_float(self.query_one("#control-timeout", Input).value),
            }
        )
        telemetry = self._require_telemetry()
        result = await telemetry.client.submit_joint_path(value, generation=telemetry.latest.slot_generation)
        self._store_operation(result)
        self.notify("Joint-path operation accepted")

    @on(Button.Pressed, "#submit-tracks")
    def submit_tracks_pressed(self) -> None:
        self._run_mutation("submit these physical tracks", self._submit_tracks, confirm=True)

    async def _submit_tracks(self) -> None:
        raw = json.loads(self.query_one("#physical-tracks", TextArea).text)
        if isinstance(raw, list):
            raw = {"tracks": raw}
        if not isinstance(raw, dict):
            raise ValueError("physical tracks must be a JSON object or array")
        raw["preempt"] = self.query_one("#control-preempt", Select).value is True
        raw["timeout_s"] = _optional_float(self.query_one("#control-timeout", Input).value)
        value = PhysicalTracksInput.model_validate(raw)
        telemetry = self._require_telemetry()
        result = await telemetry.client.submit_tracks(value, generation=telemetry.latest.slot_generation)
        self._store_operation(result)
        self.notify("Physical-track operation accepted")

    @on(Button.Pressed, "#cancel-operation")
    def cancel_operation_pressed(self) -> None:
        operation_id = self.query_one("#cancel-operation-id", Input).value
        self._run_mutation(
            f"cancel operation {operation_id}", lambda: self._cancel_operation(operation_id), confirm=True
        )

    async def _cancel_operation(self, operation_id: str) -> None:
        result = await self._require_telemetry().client.cancel_operation(operation_id)
        self._store_operation(result)
        self.notify("Cancellation requested")

    def _store_operation(self, value: JsonObject) -> None:
        operation_id = _string_field(value, "operation_id", "id")
        if operation_id is not None:
            self.query_one("#cancel-operation-id", Input).value = operation_id
        self.query_one("#operation-detail", Static).update(JSON.from_data(value, indent=2))

    @on(Button.Pressed, "#camera-start")
    def camera_start_pressed(self) -> None:
        if self._active_view != "camera":
            self._report_error(ValueError("open the Camera tab before starting a preview"))
            return
        self.run_worker(self._camera_guarded(), name="camera-preview", group="camera", exclusive=True)

    @on(Button.Pressed, "#camera-stop")
    def camera_stop_pressed(self) -> None:
        self.workers.cancel_group(self, "camera")
        self.query_one("#camera-meta", Static).update("Preview stopped")

    async def _camera_guarded(self) -> None:
        try:
            await self._camera_loop()
        except (ClientFailure, ValidationError, ValueError) as exc:
            if not self._unmounting:
                self._report_error(exc)

    async def _camera_loop(self) -> None:
        telemetry = self._require_telemetry()
        entity_id = self.query_one("#camera-id", Input).value
        if not entity_id:
            raise ValueError(f"camera entity id is required; discovered: {', '.join(self._camera_ids) or 'none'}")
        while telemetry.running and self._active_view == "camera" and not self._unmounting:
            frame = await telemetry.client.camera_encoded(entity_id)
            meta = (
                f"{frame.entity_id} | {frame.width}x{frame.height} | {frame.media_type} | "
                f"generation {frame.generation} | tick {frame.tick}"
            )
            self.query_one("#camera-meta", Static).update(meta)
            if os.environ.get("NO_COLOR") is not None:
                self.query_one("#camera-preview", Static).update(
                    "A real encoded frame was received. NO_COLOR disables terminal color preview."
                )
            else:
                self.query_one("#camera-preview", Static).update(render_encoded(frame))
            await asyncio.sleep(telemetry.client.config.camera_interval_s)

    def _run_mutation(self, description: str, action: AsyncAction, *, confirm: bool) -> None:
        if self._telemetry is None or not self._telemetry.running:
            self._report_error(ValueError("connect to a FastSim Server first"))
            return

        def run(accepted: bool | None = True) -> None:
            if accepted:
                self._set_activity(f"Submitting: {description}")
                self.run_worker(self._guarded(action), name=description, group="mutation", exclusive=False)

        if confirm:
            self.push_screen(ConfirmScreen(f"Confirm: {description}?"), run)
        else:
            run()

    async def _guarded(self, action: AsyncAction) -> None:
        async with self._mutation_lock:
            self._mutation_busy = True
            self._set_mutations_disabled(True)
            try:
                await action()
            except (ClientFailure, ValidationError, ValueError, json.JSONDecodeError) as exc:
                self._report_error(exc)
            finally:
                self._mutation_busy = False
                self._set_mutations_disabled(False)
                telemetry = self._telemetry
                if telemetry is not None:
                    self._apply_control_gates(telemetry.latest)

    async def _worker_guarded(self, action: AsyncAction) -> None:
        """Keep recoverable read-side failures inside the workstation UI."""

        try:
            await action()
        except asyncio.CancelledError:
            raise
        except (ClientFailure, ValidationError, ValueError, json.JSONDecodeError) as exc:
            self._report_error(exc)

    def _set_mutations_disabled(self, disabled: bool) -> None:
        if self._unmounting:
            return
        for button_id in _MUTATION_BUTTONS:
            self.query_one(f"#{button_id}", Button).disabled = disabled

    def _require_telemetry(self) -> TelemetryService:
        if self._telemetry is None or not self._telemetry.running:
            raise ValueError("connect to a FastSim Server first")
        return self._telemetry

    def _report_error(self, error: BaseException) -> None:
        if self._unmounting:
            return
        message = f"{type(error).__name__}: {error}"
        self._set_activity(message, level="error")
        self.notify(message, title="FastSim TUI", severity="error", timeout=8)
        with self.app.batch_update(), suppress(NoMatches):
            self.query_one("#logs-log", RichLog).write(Text(message, style="bold red"))

    def action_help(self) -> None:
        self.push_screen(HelpScreen())

    def _set_connection_status(self, message: str, *, level: str) -> None:
        if self._unmounting:
            return
        status = self.query_one("#connection-status", Static)
        status.remove_class("-online", "-attention", "-error", "-offline")
        status.add_class(f"-{level}")
        status.update(message)

    def _set_activity(self, message: str, *, level: str = "") -> None:
        if self._unmounting:
            return
        activity = self.query_one("#activity-message", Static)
        activity.remove_class("-error", "-success")
        if level:
            activity.add_class(f"-{level}")
        activity.update(message)


def _entity_rows(catalog: JsonObject) -> list[JsonObject]:
    for key in ("entities", "items", "results"):
        value = catalog.get(key)
        if isinstance(value, list):
            return [row for row in value if isinstance(row, dict)]
    return []


def _catalog_identity(snapshot: ConsoleSnapshot) -> tuple[int | None, object]:
    catalog = snapshot.scene_catalog
    catalog_sequence = snapshot.stream_sequences.get("scene/catalog")
    fingerprint: object = _string_field(catalog, "content_sha256") or (
        catalog_sequence if type(catalog_sequence) is int else id(catalog)
    )
    return snapshot.slot_generation, fingerprint


def _string_field(value: Mapping[str, object], *keys: str) -> str | None:
    for key in keys:
        item = value.get(key)
        if isinstance(item, str):
            return item
    return None


def _nested_string(value: Mapping[str, object], container: str, key: str) -> str | None:
    nested = value.get(container)
    return _string_field(nested, key) if isinstance(nested, dict) else None


def _lifecycle_admitted(snapshot: ConsoleSnapshot, action: str) -> bool:
    if not snapshot.connected:
        return False
    allowed_value = snapshot.run.get("allowed_lifecycle_actions")
    allowed = {item for item in allowed_value if isinstance(item, str)} if isinstance(allowed_value, list) else set()
    lifecycle = snapshot.capabilities.get("lifecycle")
    capabilities = lifecycle if isinstance(lifecycle, dict) else {}
    return action in allowed and capabilities.get(action) is True


def _looks_like_camera(entity: JsonObject) -> bool:
    capabilities = entity.get("capabilities")
    if isinstance(capabilities, list):
        return any(isinstance(value, str) and "camera" in value.lower() for value in capabilities)
    return False


def _entity_state(snapshot: ConsoleSnapshot, entity_id: str) -> JsonValue:
    source = snapshot.scene_state.get("state")
    if not isinstance(source, dict):
        source = snapshot.state.get("state")
    if not isinstance(source, dict):
        return {}
    direct = source.get(entity_id)
    if direct is not None:
        return cast(JsonValue, direct)
    values = source.get("values")
    if isinstance(values, dict):
        return cast(JsonValue, {key: value for key, value in values.items() if key.startswith(f"{entity_id}.")})
    return cast(JsonValue, {key: value for key, value in source.items() if key.startswith(f"{entity_id}.")})


def _compact_json(value: object) -> str:
    if value is None:
        return "-"
    encoded = json.dumps(value, ensure_ascii=False, separators=(",", ":"), default=str)
    return encoded if len(encoded) <= 120 else f"{encoded[:117]}..."


def _item_identity(value: JsonObject) -> str:
    sequence = value.get("sequence")
    run_id = value.get("run_id")
    if type(sequence) is int:
        return f"{run_id}:{sequence}"
    return json.dumps(value, ensure_ascii=False, sort_keys=True, default=str)


def _progress(value: JsonObject) -> str:
    raw = value.get("progress")
    if isinstance(raw, (int, float)) and not isinstance(raw, bool) and math.isfinite(float(raw)):
        return f"{float(raw) * 100:.0f}%" if 0.0 <= float(raw) <= 1.0 else str(raw)
    detail = value.get("detail")
    return _compact_json(detail)


def _bytes(value: object) -> str:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return "unavailable"
    size = float(value)
    if not math.isfinite(size) or size < 0.0:
        return "unavailable"
    for unit in ("B", "KiB", "MiB", "GiB", "TiB"):
        if abs(size) < 1024.0 or unit == "TiB":
            return f"{size:.1f} {unit}"
        size /= 1024.0
    return "unavailable"


def _finite_display(value: object) -> str:
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return "unavailable"
    result = float(value)
    return str(value) if math.isfinite(result) else "unavailable"


def _connection_presentation(connection_state: str, connected: bool) -> tuple[str, str]:
    """Return an operator-facing label and semantic color class."""

    if connection_state == "compatibility_poll" and connected:
        return "POLL", "online"
    if connection_state == "connected" and connected:
        return "REALTIME", "online"
    if connection_state == "connecting":
        return "CONNECTING", "attention"
    if connection_state == "reconnecting":
        return "RECONNECTING", "attention"
    if connection_state == "degraded":
        return "DEGRADED", "attention"
    if connection_state == "failed":
        return "FAILED", "error"
    if connection_state == "disconnected":
        return "OFFLINE", "offline"
    return (connection_state.upper() or "OFFLINE", "attention" if connected else "offline")


def _compact_navigation_label(view: str) -> str:
    index, label = _VIEW_PRESENTATION.get(view, (0, view.title()))
    return f"{index}  {label}  ·  All views"


def _positive_integer(value: str, label: str) -> int:
    try:
        result = int(value)
    except ValueError as exc:
        raise ValueError(f"{label} must be an integer") from exc
    if not 1 <= result <= 10_000:
        raise ValueError(f"{label} must be between 1 and 10000")
    return result


def _optional_float(value: str) -> float | None:
    if not value.strip():
        return None
    return float(value)


def _track_template() -> str:
    return json.dumps(
        {
            "tracks": [
                {
                    "entity_id": "robots.droid",
                    "resource_group": "arm",
                    "controller": "joint.passthrough@1",
                    "command_space": "joint.position@1",
                    "interpolation": "linear",
                    "frames": [
                        {
                            "time_from_start_s": 0.0,
                            "axes": ["joint1", "joint2"],
                            "values": [0.0, 0.0],
                            "units": ["rad", "rad"],
                        },
                        {
                            "time_from_start_s": 1.0,
                            "axes": ["joint1", "joint2"],
                            "values": [0.2, -0.2],
                            "units": ["rad", "rad"],
                        },
                    ],
                }
            ]
        },
        indent=2,
    )


__all__ = ("CompactNavigationScreen", "ConfirmScreen", "FastSimTui", "HelpScreen")
