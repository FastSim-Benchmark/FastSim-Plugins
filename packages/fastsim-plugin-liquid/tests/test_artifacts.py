from __future__ import annotations

import hashlib
import tomllib
from pathlib import Path

import yaml

PROJECT_ROOT = Path(__file__).resolve().parents[1]
CATALOG = PROJECT_ROOT / "src" / "fastsim_plugin_liquid" / "catalog"


def test_distribution_and_manifest_publish_liquid_0_1_1() -> None:
    project = tomllib.loads((PROJECT_ROOT / "pyproject.toml").read_text(encoding="utf-8"))["project"]
    manifest = yaml.safe_load((CATALOG / "liquid.yaml").read_text(encoding="utf-8"))
    runtime = manifest["semantics"]["plugin"]["runtime"]

    assert project["version"] == "0.1.1"
    assert project["dependencies"] == ["fastsim>=0.1.0a20,<0.2"]
    assert (manifest["id"], manifest["version"], manifest["kind"]) == (
        "plugin://fastsim/liquid",
        "0.1.1",
        "plugin",
    )
    assert runtime == {
        "api_version": "fastsim-plugin-runtime/1",
        "distribution": "fastsim-plugin-liquid",
        "distribution_version": "0.1.1",
        "entry_point": "fastsim.liquid",
        "value": "fastsim_plugin_liquid.factory:plugin_factory",
    }
    assert manifest["semantics"]["plugin"]["services"] == {
        "required": ["fluid.emitters"],
        "optional": [],
    }


def test_catalog_preserves_0_1_0_and_pins_current_hashes() -> None:
    archived_path = CATALOG / "liquid-0.1.0.yaml"
    current_path = CATALOG / "liquid.yaml"
    archived_digest = hashlib.sha256(archived_path.read_bytes()).hexdigest()
    current_digest = hashlib.sha256(current_path.read_bytes()).hexdigest()
    index = yaml.safe_load((CATALOG / "index.yaml").read_text(encoding="utf-8"))
    component = index["components"]["plugin://fastsim/liquid"]

    assert archived_digest == "8b062ad4e0e9a7a490e5585396ba43dd97184aeac42cfdc1f9f0d299bf6601bc"
    assert current_digest == "3acfdf9efaeb0c058c0d654dadd3d211129b5e6a39da69d2437f67dad71b4c08"
    assert component == {
        "stable": "0.1.1",
        "releases": {
            "0.1.0": {
                "manifest": "liquid-0.1.0.yaml",
                "sha256": archived_digest,
            },
            "0.1.1": {
                "manifest": "liquid.yaml",
                "sha256": current_digest,
            },
        },
    }
    archived = yaml.safe_load(archived_path.read_text(encoding="utf-8"))
    assert archived["version"] == "0.1.0"
    assert archived["semantics"]["plugin"]["runtime"]["distribution_version"] == "0.1.0"
