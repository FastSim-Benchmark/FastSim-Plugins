from __future__ import annotations

import pytest

from fastsim_plugin_mission.runtime import (
    AnnotationSelection,
    PluginConfigurationErrorCode,
    decode_plugin_config,
)
from fastsim_plugin_mission.task import Err, Ok


def scenario(**branches: object) -> dict[str, object]:
    return {
        "scenario": {
            "format_version": 1,
            "scene": " asset://scenes/tabletop ",
            **branches,
        }
    }


def behaviour(**overrides: object) -> dict[str, object]:
    value: dict[str, object] = {
        "program": " ./tasks/task.yaml ",
        "bindings": {"zeta": " scene-z ", "alpha": "scene-a"},
    }
    value.update(overrides)
    return value


def test_decode_behaviour_config_freezes_sorted_values_and_defaults() -> None:
    result = decode_plugin_config(
        scenario(
            behaviour=behaviour(
                planner={"manipulation": "planner://arm"},
            )
        )
    )

    assert isinstance(result, Ok)
    assert result.value.scene == "asset://scenes/tabletop"
    assert result.value.behaviour is not None
    branch = result.value.behaviour
    assert branch.program == "./tasks/task.yaml"
    assert [binding.logical_name for binding in branch.bindings] == [
        "alpha",
        "zeta",
    ]
    assert branch.bindings[1].scene_reference == "scene-z"
    assert branch.planner.manipulation == "planner://arm"
    assert branch.planner.navigation is None
    assert (
        branch.annotations.grasp_selection
        is AnnotationSelection.BEST_FEASIBLE
    )


@pytest.mark.parametrize(
    "value",
    [
        scenario(behaviour=behaviour()),
        scenario(evaluation={"format_version": 1, "spec": "benchmark://pick"}),
        scenario(
            behaviour=behaviour(),
            evaluation={"format_version": 1, "spec": "benchmark://pick"},
        ),
    ],
)
def test_decode_scenario_accepts_either_or_both_branches(value: object) -> None:
    assert isinstance(decode_plugin_config(value), Ok)


@pytest.mark.parametrize(
    ("value", "code", "path"),
    [
        (None, PluginConfigurationErrorCode.INVALID_TYPE, "$"),
        ({}, PluginConfigurationErrorCode.MISSING_FIELD, "$.scenario"),
        (
            {"scenario": {"format_version": 1, "scene": "asset://x"}},
            PluginConfigurationErrorCode.INVALID_VALUE,
            "$.scenario",
        ),
        (
            {
                "scenario": {
                    "format_version": True,
                    "scene": "asset://x",
                    "evaluation": {
                        "format_version": 1,
                        "spec": "benchmark://x",
                    },
                }
            },
            PluginConfigurationErrorCode.INVALID_VALUE,
            "$.scenario.format_version",
        ),
        (
            {
                "scenario": {
                    "format_version": 2,
                    "scene": "asset://x",
                    "evaluation": {
                        "format_version": 1,
                        "spec": "benchmark://x",
                    },
                }
            },
            PluginConfigurationErrorCode.INVALID_VALUE,
            "$.scenario.format_version",
        ),
        (
            scenario(behaviour=behaviour(extra=True)),
            PluginConfigurationErrorCode.UNKNOWN_FIELD,
            "$.scenario.behaviour.extra",
        ),
        (
            scenario(behaviour=behaviour(bindings={})),
            PluginConfigurationErrorCode.INVALID_VALUE,
            "$.scenario.behaviour.bindings",
        ),
        (
            scenario(evaluation={"format_version": 1}),
            PluginConfigurationErrorCode.MISSING_FIELD,
            "$.scenario.evaluation.spec",
        ),
        (
            scenario(
                evaluation={
                    "format_version": 1,
                    "spec": "benchmark://x",
                    "extra": True,
                }
            ),
            PluginConfigurationErrorCode.UNKNOWN_FIELD,
            "$.scenario.evaluation.extra",
        ),
    ],
)
def test_decode_plugin_config_rejects_invalid_values(
    value: object,
    code: PluginConfigurationErrorCode,
    path: str,
) -> None:
    result = decode_plugin_config(value)

    assert isinstance(result, Err)
    assert result.error.code is code
    assert result.error.path == path
