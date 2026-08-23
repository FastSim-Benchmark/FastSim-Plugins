from __future__ import annotations

import importlib
from pathlib import Path
import json

import yaml


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_plugin_schema_and_default_preset_are_strict_artifacts() -> None:
    schema = json.loads(
        (PROJECT_ROOT / "schemas" / "config.schema.json").read_text(encoding="utf-8")
    )
    preset = yaml.safe_load(
        (PROJECT_ROOT / "presets" / "default.yaml").read_text(encoding="utf-8")
    )

    assert schema["required"] == ["scenario"]
    assert schema["additionalProperties"] is False
    assert schema["properties"]["scenario"]["additionalProperties"] is False
    behaviour = schema["$defs"]["behaviour"]
    assert behaviour["properties"]["planner"]["additionalProperties"] is False
    assert behaviour["properties"]["annotations"]["additionalProperties"] is False
    annotations = preset["scenario"]["behaviour"]["annotations"]
    assert annotations["grasp_selection"] == "best_feasible"


def test_plugin_manifest_declares_the_deployment_boundary() -> None:
    manifest = yaml.safe_load(
        (PROJECT_ROOT / "fastsim-plugin.yaml").read_text(encoding="utf-8")
    )

    assert manifest["schema"] == "fastsim-plugin/1"
    assert manifest["id"] == "plugin://fastsim/mission"
    assert manifest["version"] == "0.1.0"
    assert manifest["kind"] == "control_producer"
    assert manifest["entrypoint"] == "scenario.plugin:ScenarioPlugin"
    assert manifest["session_defaults"]["command_groups"]["required"] == [
        "arm",
        "gripper",
    ]
    assert manifest["config_schema"] == "./schemas/config.schema.json"
    assert manifest["defaults"] == "./presets/default.yaml"
    module_name, symbol_name = manifest["entrypoint"].split(":", 1)
    module = importlib.import_module(module_name)
    assert getattr(module, symbol_name).__name__ == "ScenarioPlugin"
