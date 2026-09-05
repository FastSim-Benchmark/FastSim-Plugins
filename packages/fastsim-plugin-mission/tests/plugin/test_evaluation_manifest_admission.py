"""Compile a real public Run with the shipped read-only Mission manifest."""

from __future__ import annotations

import hashlib
from importlib.metadata import distribution
from pathlib import Path

import pytest
import yaml
from fastsim.config import ComponentManifest, load_project, write_config_file
from fastsim.diagnostics import ConfigCompileError
from fastsim.plan import thaw

from fastsim_plugin_mission import EVALUATION_PLUGIN_ID, PLUGIN_VERSION

from .test_evaluation_entry import _graph, _program
from .test_fastsim_contract import ROOT


def _project(tmp_path: Path, *, access=None):
    catalog = tmp_path / "catalog"
    catalog.mkdir()
    source = ROOT / "src/fastsim_plugin_mission/catalog/mission-evaluation.yaml"
    manifest_bytes = source.read_bytes()
    (catalog / "mission-evaluation.yaml").write_bytes(manifest_bytes)
    manifest = yaml.safe_load(manifest_bytes)
    # A complete tiny USD asset keeps the fixture independent of installed scene
    # libraries, credentials and robot models. Compilation needs no simulator.
    cube = b'#usda 1.0\n(defaultPrim = "Cup")\ndef Cube "Cup" {\n    double size = 0.1\n}\n'
    (catalog / "cup.usda").write_bytes(cube)
    object_path = write_config_file(catalog / "cup.yaml", {
        "schema": "fastsim-component/1", "id": "object://test/mission-cup", "version": "1.0.0",
        "kind": "object", "variants": {"*": {"resources": {"model": {
            "uri": "cup.usda", "format": "usd", "role": "simulation", "sha256": hashlib.sha256(cube).hexdigest(),
        }}}},
    })
    write_config_file(catalog / "index.yaml", {
        "schema": "fastsim-registry-index/1", "components": {
            EVALUATION_PLUGIN_ID: {"stable": manifest["version"], "releases": {manifest["version"]: {
                "manifest": "mission-evaluation.yaml", "sha256": hashlib.sha256(manifest_bytes).hexdigest(),
            }}},
            "object://test/mission-cup": {"stable": "1.0.0", "releases": {"1.0.0": {
                "manifest": "cup.yaml", "sha256": hashlib.sha256(object_path.read_bytes()).hexdigest(),
            }}},
        },
    })
    settings = tmp_path / ".fastsim"
    settings.mkdir()
    write_config_file(settings / "project.yaml", {
        "schema": "fastsim-project/1", "installed_packages": False, "offline": True,
        "registries": [{"name": "fixture", "path": "catalog/index.yaml"}], "cache_dir": ".fastsim/cache",
    })
    program = _program()
    program["metrics"]["placement"]["entity_id"] = "objects.cup"
    plugin = {"use": EVALUATION_PLUGIN_ID, "config": {"blueprint": {"control_enabled": False}}}
    if access is not None:
        plugin["access"] = access
    document = {
        "schema": "fastsim/2", "name": "readonly-manifest-admission", "backend": "isaaclab",
        "scenario": {
            "scene": {"objects": {"cup": {"use": "object://test/mission-cup"}}},
            "behavior": {"task": _graph()}, "evaluation": program,
        },
        "plugins": {"mission": plugin},
    }
    path = write_config_file(tmp_path / "run.yaml", document)
    return path, manifest


@pytest.mark.parametrize("explicit_access", [False, True])
def test_public_run_compilation_preserves_read_only_authority_and_runtime_identity(tmp_path, explicit_access):
    services = ["event.publish", "run.lifecycle", "scenario.read", "scene.query"]
    path, manifest = _project(tmp_path, access={"control": {}, "observe": [], "services": services}
                             if explicit_access else None)
    context = load_project(path)
    compiled = context.compiler().compile_file(path)
    plugin = thaw(compiled.execution_plan.plugins)["mission"]
    assert plugin["role"] == "data_consumer"
    assert plugin["bindings"] == {}
    assert plugin["access"]["control"] == {}
    assert plugin["access"]["observe"] == []
    assert set(plugin["access"]["services"]) == set(services)
    assert not set(plugin["access"]["services"]) & {"control", "control.targets"}
    assert plugin["requirements"]["bindings"] == {}
    assert plugin["requirements"]["control_groups"] == {}
    assert set(plugin["requirements"]["services"]) == set(services)
    assert thaw(compiled.execution_plan.control) == {"default_robot": None, "precedence": []}
    assert not compiled.execution_plan.scenario.scene["robots"]
    assert not compiled.execution_plan.scenario.scene["articulations"]
    runtime = manifest["semantics"]["plugin"]["runtime"]
    selected = [component for component in compiled.execution_plan.components
                if component.identity == EVALUATION_PLUGIN_ID]
    assert len(selected) == 1
    assert thaw(selected[0].semantics)["plugin"]["runtime"] == runtime
    assert plugin["component"]["manifest_sha256"] == selected[0].manifest_sha256
    declared = ComponentManifest.from_mapping(manifest, source="mission-evaluation.yaml", provider="fixture")
    assert selected[0].manifest_sha256 == declared.digest
    assert runtime["distribution"] == "fastsim-plugin-mission"
    assert runtime["distribution_version"] == manifest["version"] == PLUGIN_VERSION
    installed = distribution(runtime["distribution"])
    assert installed.version == runtime["distribution_version"]
    entries = [entry for entry in installed.entry_points
               if entry.group == "fastsim.plugins" and entry.name == runtime["entry_point"]]
    assert len(entries) == 1
    assert entries[0].value == runtime["value"]
    assert entries[0].load()().descriptor.plugin_id == EVALUATION_PLUGIN_ID
    assert context.compiler().compile_file(path).execution_plan.digest == compiled.execution_plan.digest


@pytest.mark.parametrize("service", ["control", "control.targets"])
def test_read_only_manifest_rejects_authoring_that_requests_control_services(tmp_path, service):
    path, _ = _project(tmp_path, access={
        "control": {}, "observe": [],
        "services": ["event.publish", "run.lifecycle", "scenario.read", "scene.query", service],
    })
    with pytest.raises(ConfigCompileError) as caught:
        load_project(path).compiler().compile_file(path)
    assert [(item.code, item.path) for item in caught.value.diagnostics] == [
        ("PLUGIN_ACCESS_EXCEEDS_AVAILABLE_UNIVERSE", "plugins.mission.access.services"),
    ]
