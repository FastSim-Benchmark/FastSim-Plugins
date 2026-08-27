from __future__ import annotations

from types import MappingProxyType

import pytest

from _fixtures import config
from fastsim_plugin_interactive_debug.config import parse_config
from fastsim_plugin_interactive_debug.errors import DebugExpressionError
from fastsim_plugin_interactive_debug.expressions import (
    breakpoint_matches,
    evaluate_watches,
    freeze_debug_value,
    resolve_pointer,
)
from fastsim_plugin_interactive_debug.model import (
    BreakpointAction,
    BreakpointDefinition,
    BreakpointOperator,
    WatchDefinition,
)


def test_minimal_defaults_are_disabled_and_bounded() -> None:
    parsed = parse_config(config())
    assert parsed.enabled is False
    assert parsed.history.events == 8
    assert parsed.streams.queue_capacity == 8
    assert parsed.watches == ()
    assert parsed.breakpoints == ()


def test_config_parses_sorted_watches_and_notify_breakpoints() -> None:
    parsed = parse_config(
        config(
            enabled=True,
            watches={"z": {"path": "/scene/tick"}, "a": {"path": "/scene/generation"}},
            breakpoints={
                "at_tick": {
                    "watch": "z",
                    "operator": "ge",
                    "expected": 3,
                    "action": "notify",
                    "enabled": True,
                }
            },
        )
    )
    assert tuple(item.name for item in parsed.watches) == ("a", "z")
    assert parsed.breakpoints[0].operator is BreakpointOperator.GE


@pytest.mark.parametrize(
    "mutation,error",
    [
        (lambda value: value.update(extra=True), "fields differ"),
        (lambda value: value["history"].update(events=0), "history.events"),
        (lambda value: value.update(enabled=1), "enabled must be boolean"),
        (
            lambda value: value["breakpoints"].update(
                b={"watch": "missing", "operator": "eq", "expected": 1, "action": "notify", "enabled": True}
            ),
            "unknown watch",
        ),
    ],
)
def test_config_rejects_noncanonical_values(mutation, error: str) -> None:
    value = config()
    mutation(value)
    with pytest.raises((TypeError, ValueError), match=error):
        parse_config(value)


def test_watch_configuration_activates_its_own_selective_scene_demand() -> None:
    parsed = parse_config(config(scene=False, watches={"tick": {"path": "/scene/tick"}}))
    assert parsed.streams.scene is False
    assert parsed.watches[0].path == "/scene/tick"


def test_json_pointer_is_non_executable_and_supports_escaping_and_indexes() -> None:
    document = MappingProxyType({"a/b": (MappingProxyType({"~key": 7}),)})
    assert resolve_pointer(document, "/a~1b/0/~0key") == 7
    with pytest.raises(DebugExpressionError) as caught:
        resolve_pointer(document, "/__class__")
    assert caught.value.code == "WATCH_VALUE_UNAVAILABLE"


def test_watch_results_and_breakpoint_operators_are_typed() -> None:
    watch = WatchDefinition("tick", "/tick")
    result = evaluate_watches((watch,), MappingProxyType({"tick": 4}))[0]
    assert result.available and result.value == 4
    definition = BreakpointDefinition(
        "stop",
        "tick",
        BreakpointOperator.GE,
        4,
        BreakpointAction.NOTIFY,
    )
    assert breakpoint_matches(definition, result)
    mismatch = BreakpointDefinition("bad", "tick", BreakpointOperator.CONTAINS, "4")
    with pytest.raises(DebugExpressionError, match="contains requires"):
        breakpoint_matches(mismatch, result)


def test_freeze_debug_value_rejects_binary_and_unbounded_object_protocols() -> None:
    with pytest.raises(DebugExpressionError) as caught:
        freeze_debug_value(b"not inspection metadata")
    assert caught.value.code == "VALUE_NOT_PORTABLE"
