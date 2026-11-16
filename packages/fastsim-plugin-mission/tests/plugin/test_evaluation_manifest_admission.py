"""Compile real public Runs with the shipped Mission manifests."""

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


def _project(tmp_path: Path, *, access=None, manifest_name="mission-evaluation.yaml", config=None, task=None):
    catalog = tmp_path / "catalog"
    catalog.mkdir()
    source = ROOT / "src/fastsim_plugin_mission/catalog" / manifest_name
    manifest_bytes = source.read_bytes()
    (catalog / manifest_name).write_bytes(manifest_bytes)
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
    robot_path = write_config_file(catalog / "arm.yaml", {
        "schema": "fastsim-component/1", "id": "robot://test/mission-arm", "version": "1.0.0",
        "kind": "robot", "semantics": {"joints": ["joint1"], "groups": {"arm": ["joint1"]}},
        "variants": {"*": {}},
    })
    write_config_file(catalog / "index.yaml", {
        "schema": "fastsim-registry-index/1", "components": {
            manifest["id"]: {"stable": manifest["version"], "releases": {manifest["version"]: {
                "manifest": manifest_name, "sha256": hashlib.sha256(manifest_bytes).hexdigest(),
            }}},
            "object://test/mission-cup": {"stable": "1.0.0", "releases": {"1.0.0": {
                "manifest": "cup.yaml", "sha256": hashlib.sha256(object_path.read_bytes()).hexdigest(),
            }}},
            "robot://test/mission-arm": {"stable": "1.0.0", "releases": {"1.0.0": {
                "manifest": "arm.yaml", "sha256": hashlib.sha256(robot_path.read_bytes()).hexdigest(),
            }}},
        },
    })
    settings = tmp_path / ".fastsim"
    settings.mkdir()
    write_config_file(settings / "project.yaml", {
        "schema": "fastsim-project/1", "installed_packages": False, "offline": True,
        "registries": [{"name": "fixture", "path": "catalog/index.yaml"}], "cache_dir": ".fastsim/cache",
        "backend_capabilities": {"isaaclab": ["scene.command.attachment@1"]},
    })
    program = _program()
    program["metrics"]["placement"]["entity_id"] = "objects.cup"
    plugin = {"use": manifest["id"], "config": {"blueprint": {"control_enabled": False}}
              if config is None else config}
    if access is not None:
        plugin["access"] = access
    document = {
        "schema": "fastsim/2", "name": "readonly-manifest-admission", "backend": "isaaclab",
        "scenario": {
            "scene": {"objects": {"cup": {"use": "object://test/mission-cup"}}},
            "behavior": {"task": _graph() if task is None else task}, "evaluation": program,
        },
        "plugins": {"mission": plugin},
    }
    if manifest["semantics"]["plugin"]["role"] == "control_producer":
        document["scenario"]["scene"]["robots"] = {"arm": {"use": "robot://test/mission-arm"}}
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


@pytest.mark.parametrize("config", [{}, {"checkpoint": {}}, {"checkpoint": {"enabled": False}}])
@pytest.mark.parametrize("entry", ["blueprint", "actions"])
def test_mission_disk_checkpoint_defaults_off_but_graph_checkpoint_service_is_available(tmp_path, config, entry):
    task = None if entry == "blueprint" else [{
        "name": "place", "type": "grasp", "robot": "arm", "motions": {
            "move": {"kind": "joints", "robot": "robot", "joints": {"joint1": 0.0}},
        },
    }]
    path, _ = _project(tmp_path, manifest_name="mission.yaml", config=config, task=task)
    compiled = load_project(path).compiler().compile_file(path)
    plugin = thaw(compiled.execution_plan.plugins)["mission"]
    assert plugin["config"]["checkpoint"] == {"enabled": False}
    assert "checkpoint" in plugin["access"]["services"]
    assert "checkpoint" in plugin["requirements"]["services"]


def test_mission_explicit_disk_checkpoint_retains_service_access(tmp_path):
    config = {"checkpoint": {"enabled": True, "before_node": "place", "path": "before-place.fsc"}}
    path, _ = _project(tmp_path, manifest_name="mission.yaml", config=config)
    compiled = load_project(path).compiler().compile_file(path)
    plugin = thaw(compiled.execution_plan.plugins)["mission"]
    assert plugin["config"]["checkpoint"] == config["checkpoint"]
    assert "checkpoint" in plugin["access"]["services"]
    assert "checkpoint" in plugin["requirements"]["services"]


@pytest.mark.parametrize("enabled", [None, "false", 0])
def test_mission_checkpoint_default_does_not_mask_invalid_explicit_value(tmp_path, enabled):
    path, _ = _project(tmp_path, manifest_name="mission.yaml", config={"checkpoint": {"enabled": enabled}})
    with pytest.raises(ConfigCompileError) as caught:
        load_project(path).compiler().compile_file(path)
    assert any("checkpoint.enabled" in item.path for item in caught.value.diagnostics)


def test_grasp_assist_opt_in_requests_scene_command_without_robot_control(tmp_path):
    config = {
        "blueprint": {"control_enabled": False},
        "physical_grasp_assist": {
            "enabled": True,
            "object_entity_id": "objects.mug",
            "robot_entity_id": "robots.g2",
            "gripper_link_name": "right_gripper_center",
            "gripper_joint_name": "idx71_gripper_r_inner_joint1",
            "grasp_radius_m": 0.085,
            "closed_position_rad": -0.68,
            "release_position_rad": -0.64,
            "consecutive_samples": 3,
        },
    }
    path, _ = _project(tmp_path, config=config)
    compiled = load_project(path).compiler().compile_file(path)
    plugin = thaw(compiled.execution_plan.plugins)["mission"]
    assert plugin["role"] == "data_consumer"
    assert plugin["access"]["control"] == {}
    assert "scene.command" in plugin["access"]["services"]
    assert "control" not in plugin["access"]["services"]


@pytest.mark.parametrize("opt_in", [False, True])
def test_static_wait_checkpoint_opt_in_survives_public_compilation(tmp_path, opt_in):
    checkpoint = {"enabled": True, "before_node": "place", "path": "before-place.fsc",
                  "allow_simulation_wait": opt_in}
    path, _ = _project(tmp_path, manifest_name="mission.yaml", config={"checkpoint": checkpoint})
    compiled = load_project(path).compiler().compile_file(path)
    assert thaw(compiled.execution_plan.plugins)["mission"]["config"]["checkpoint"] == checkpoint
