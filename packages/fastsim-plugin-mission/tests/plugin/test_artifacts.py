from __future__ import annotations

from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[2]


def test_plugin_manifest_declares_the_deployment_boundary() -> None:
    manifest = yaml.safe_load(
        (
            PROJECT_ROOT
            / "src"
            / "fastsim_plugin_mission"
            / "catalog"
            / "mission.yaml"
        ).read_text(encoding="utf-8")
    )

    assert manifest["schema"] == "fastsim-component/2"
    assert manifest["id"] == "plugin://fastsim/mission"
    assert manifest["version"] == "0.1.0"
    assert manifest["semantics"]["plugin"]["role"] == "control_producer"
    runtime = manifest["semantics"]["plugin"]["runtime"]
    assert runtime["distribution"] == "fastsim-plugin-mission"
    assert runtime["entry_point"] == "fastsim.mission"
    assert runtime["value"] == "fastsim_plugin_mission.factory:plugin_factory"


def test_legacy_distribution_artifacts_are_absent() -> None:
    for relative_path in (
        "fastsim-plugin.yaml",
        "schemas/config.schema.json",
        "presets/default.yaml",
        "MANIFEST.in",
    ):
        assert not (PROJECT_ROOT / relative_path).exists()
