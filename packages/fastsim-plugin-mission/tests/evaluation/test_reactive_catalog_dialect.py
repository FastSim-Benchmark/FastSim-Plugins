"""The published catalog must compile with FastSim's supported schema dialect."""

from pathlib import Path

import yaml
from fastsim.config.compiler import _validate_config_schema


def test_reactive_example_uses_supported_core_schema():
    root = Path(__file__).resolve().parents[2]
    manifest = yaml.safe_load((root / "src/fastsim_plugin_mission/catalog/reactive-environment.yaml").read_text())
    config = yaml.safe_load((root / "examples/reactive/coffee-machine.yaml").read_text())["plugins"][
        "coffee_environment"
    ]["config"]
    diagnostics = []
    _validate_config_schema(
        config, manifest["config_schema"], "plugins.coffee_environment.config", diagnostics, component=manifest["id"]
    )
    assert not diagnostics, diagnostics
