"""Strict configuration for the managed interactive-debug observer."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass

from .expressions import freeze_debug_value
from .model import (
    BreakpointAction,
    BreakpointDefinition,
    BreakpointOperator,
    WatchDefinition,
)


@dataclass(frozen=True, slots=True)
class HistoryConfig:
    events: int
    states: int
    breakpoint_hits: int


@dataclass(frozen=True, slots=True)
class StreamConfig:
    lifecycle: bool
    plugin_events: bool
    scene: bool
    queue_capacity: int
    max_item_bytes: int


@dataclass(frozen=True, slots=True)
class InteractiveDebugConfig:
    enabled: bool
    history: HistoryConfig
    streams: StreamConfig
    watches: tuple[WatchDefinition, ...]
    breakpoints: tuple[BreakpointDefinition, ...]


def parse_config(value: Mapping[str, object]) -> InteractiveDebugConfig:
    root = _mapping(value, "interactive-debug config")
    _exact_fields(root, {"breakpoints", "enabled", "history", "streams", "watches"}, "interactive-debug config")
    enabled = _boolean(root["enabled"], "enabled")

    history = _mapping(root["history"], "history")
    _exact_fields(history, {"breakpoint_hits", "events", "states"}, "history")
    history_config = HistoryConfig(
        events=_bounded_int(history["events"], "history.events", 1, 65_536),
        states=_bounded_int(history["states"], "history.states", 1, 16_384),
        breakpoint_hits=_bounded_int(history["breakpoint_hits"], "history.breakpoint_hits", 1, 16_384),
    )

    streams = _mapping(root["streams"], "streams")
    _exact_fields(
        streams,
        {"lifecycle", "max_item_bytes", "plugin_events", "queue_capacity", "scene"},
        "streams",
    )
    stream_config = StreamConfig(
        lifecycle=_boolean(streams["lifecycle"], "streams.lifecycle"),
        plugin_events=_boolean(streams["plugin_events"], "streams.plugin_events"),
        scene=_boolean(streams["scene"], "streams.scene"),
        queue_capacity=_bounded_int(streams["queue_capacity"], "streams.queue_capacity", 1, 4096),
        max_item_bytes=_bounded_int(
            streams["max_item_bytes"],
            "streams.max_item_bytes",
            1024,
            16 * 1024 * 1024,
        ),
    )

    watches_mapping = _mapping(root["watches"], "watches")
    watches: list[WatchDefinition] = []
    for name, raw_watch in sorted(watches_mapping.items(), key=lambda item: item[0].encode()):
        watch = _mapping(raw_watch, f"watches.{name}")
        _exact_fields(watch, {"path"}, f"watches.{name}")
        watches.append(WatchDefinition(name=name, path=_string(watch["path"], f"watches.{name}.path")))
    if watches and not stream_config.scene:
        raise ValueError("streams.scene must be true when watches are configured")

    watch_names = {watch.name for watch in watches}
    breakpoints_mapping = _mapping(root["breakpoints"], "breakpoints")
    breakpoints: list[BreakpointDefinition] = []
    for name, raw_breakpoint in sorted(breakpoints_mapping.items(), key=lambda item: item[0].encode()):
        label = f"breakpoints.{name}"
        breakpoint = _mapping(raw_breakpoint, label)
        _exact_fields(breakpoint, {"action", "enabled", "expected", "operator", "watch"}, label)
        watch_name = _string(breakpoint["watch"], f"{label}.watch")
        if watch_name not in watch_names:
            raise ValueError(f"{label}.watch references unknown watch {watch_name!r}")
        try:
            operator = BreakpointOperator(_string(breakpoint["operator"], f"{label}.operator"))
        except ValueError:
            choices = ", ".join(operator.value for operator in BreakpointOperator)
            raise ValueError(f"{label}.operator must be one of: {choices}") from None
        try:
            action = BreakpointAction(_string(breakpoint["action"], f"{label}.action"))
        except ValueError:
            choices = ", ".join(action.value for action in BreakpointAction)
            raise ValueError(f"{label}.action must be one of: {choices}") from None
        expected = freeze_debug_value(breakpoint["expected"])
        if operator is BreakpointOperator.EXISTS and type(expected) is not bool:
            raise ValueError(f"{label}.expected must be boolean for the exists operator")
        breakpoints.append(
            BreakpointDefinition(
                name=name,
                watch=watch_name,
                operator=operator,
                expected=expected,
                action=action,
                enabled=_boolean(breakpoint["enabled"], f"{label}.enabled"),
            )
        )
    return InteractiveDebugConfig(
        enabled=enabled,
        history=history_config,
        streams=stream_config,
        watches=tuple(watches),
        breakpoints=tuple(breakpoints),
    )


def _mapping(value: object, label: str) -> dict[str, object]:
    if not isinstance(value, Mapping):
        raise TypeError(f"{label} must be a mapping")
    result: dict[str, object] = {}
    for key, item in value.items():
        if type(key) is not str:
            raise TypeError(f"{label} keys must be exact strings")
        result[key] = item
    return result


def _exact_fields(value: Mapping[str, object], expected: set[str], label: str) -> None:
    actual = set(value)
    if actual != expected:
        missing = ", ".join(sorted(expected - actual)) or "<none>"
        extra = ", ".join(sorted(actual - expected)) or "<none>"
        raise ValueError(f"{label} fields differ; missing={missing}; extra={extra}")


def _bounded_int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{label} must be an integer in [{minimum},{maximum}]")
    return value


def _boolean(value: object, label: str) -> bool:
    if type(value) is not bool:
        raise TypeError(f"{label} must be boolean")
    return value


def _string(value: object, label: str) -> str:
    if type(value) is not str or not value or len(value) > 2048:
        raise ValueError(f"{label} must be a bounded non-empty string")
    return value


__all__ = ("HistoryConfig", "InteractiveDebugConfig", "StreamConfig", "parse_config")
