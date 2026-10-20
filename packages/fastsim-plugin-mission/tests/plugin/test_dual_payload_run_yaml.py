"""Exercise the public Run compiler and installed Mission factory without native mocks."""

from copy import deepcopy
from pathlib import Path

import pytest
import yaml
from fastsim.assets import ResourceResolver
from fastsim.config import ComponentRegistry, ConfigCompiler
from fastsim.plugins import PluginBinding, PluginContractError
from fastsim_plugin_mission_test_support.graphs import serial_task

from fastsim_plugin_mission.factory import plugin_factory
from tests.solver.test_dual_payload_yaml import dual_assets, explicit_slots  # noqa: F401

ROOT = Path(__file__).resolve().parents[2]


def run_yaml(assets, *, mode="attachments"):
    model = deepcopy(assets["robot"])
    model.update(schema="fastsim-robot/2", fixed_joints=["left_finger_joint", "right_finger_joint"], mimic_joints={})
    model.pop("chains")
    solver = deepcopy(assets["solver"])
    if mode == "extra_links":
        solver.pop("attachments")
        solver["kinematics"]["extra_links"] = explicit_slots()
        solver["kinematics"]["extra_collision_spheres"] = {
            "attached_object_left": 16, "attached_object_right": 16,
        }
        solver["kinematics"]["self_collision_ignore"].update({
            "attached_object_left": ["left_finger"], "attached_object_right": ["right_finger"],
        })
    motions = {}
    for side, name in (("left", "phone"), ("right", "charger")):
        motions["register_" + name] = {
            "kind": "curobo_attachment", "robot": "g2", "solver_profile": side,
            "operation": "attach", "object": name, "link": side + "_hand",
        }
    return {
        "schema": "fastsim/2", "name": "phone-cable-dual-payload", "backend": "pybullet",
        "scenario": {
            "scene": {"robots": {"g2": {"use": "robot://dual-payload-test"}},
                      "objects": {name: {"use": "object://dual-payload-test"} for name in ("phone", "charger")}},
            "behavior": serial_task([{
                "name": "register_gripped_objects", "type": "custom", "robot": "g2", "motions": motions,
            }]),
        },
        "control": {"precedence": ["mission"]},
        "plugins": {"mission": {"use": "plugin://fastsim/mission", "config": {
            "robots": {"g2": {"model": model, "tool_frames": ["left_hand", "right_hand"],
                               "limits": {"acceleration": 1., "jerk": 4.}}},
            "solvers": {side: {"robot": "g2", "solver": deepcopy(solver),
                               "motion": {"lock_joints": [("right" if side == "left" else "left") + "_joint"],
                                          "limits": {"velocity": .3}}} for side in ("left", "right")},
        }}},
    }


def compile_run(document, tmp_path):
    catalog = ROOT / "src/fastsim_plugin_mission/catalog"
    resolver = ResourceResolver(trusted_roots=[catalog.parent, tmp_path], cache_dir=tmp_path / "cache", offline=True)
    registry = ComponentRegistry()
    registry.load_index(catalog / "index.yaml", resolver=resolver, provider="fastsim-plugin-mission")
    registry.register({
        "schema": "fastsim-component/1", "id": "robot://dual-payload-test", "version": "1.0.0", "kind": "robot",
        "semantics": {"groups": {"arms": ["left_joint", "right_joint"]},
                      "joints": ["left_joint", "right_joint"],
                      "joint_units": {"left_joint": "m", "right_joint": "m"},
                      "links": ["base", "left_hand", "left_finger", "right_hand", "right_finger"]},
        "variants": {"*": {}},
    }, stable=True)
    registry.register({
        "schema": "fastsim-component/1", "id": "object://dual-payload-test", "version": "1.0.0", "kind": "object",
        "semantics": {}, "variants": {"*": {}},
    }, stable=True)
    source = tmp_path / "run.yaml"
    source.write_text(yaml.safe_dump(document, sort_keys=False))
    return ConfigCompiler(registry, resolver).compile_file(source)


@pytest.mark.parametrize("mode", ["attachments", "extra_links"])
@pytest.mark.parametrize("listed_links", [["left_hand", "right_hand"], ["left_hand"]])
def test_full_run_yaml_creates_mission_with_both_payload_slots(dual_assets, tmp_path, mode, listed_links):  # noqa: F811
    document = run_yaml(dual_assets, mode=mode)
    for selection in document["plugins"]["mission"]["config"]["solvers"].values():
        selection["solver"]["kinematics"]["collision_link_names"] = listed_links.copy()
    compiled = compile_run(document, tmp_path)
    binding = PluginBinding.from_plan(compiled.execution_plan, "mission")
    plugin = plugin_factory().create(binding)
    left, right = plugin._solver_configuration.solvers
    assert left.config is right.config
    kin = left.config.robot_config["robot_cfg"]["kinematics"]
    slots = {slot["parent_link_name"]: name for name, slot in kin["extra_links"].items()}
    assert set(slots) == {"left_hand", "right_hand"}
    assert kin["cspace"]["joint_names"] == ["left_joint", "right_joint"]
    for side in ("left", "right"):
        hand = side + "_hand"
        assert slots[hand] in kin["collision_link_names"]
        assert kin["extra_collision_spheres"][slots[hand]] == 16
        assert kin["self_collision_ignore"][slots[hand]] == [side + "_finger"]
        assert kin["collision_spheres"][hand] == document["plugins"]["mission"]["config"]["solvers"][side][
            "solver"]["kinematics"]["collision_spheres"][hand]
    assert left.motion.lock_joints == ("right_joint",)
    assert right.motion.lock_joints == ("left_joint",)


def test_full_run_rejects_invalid_opposite_payload_anchor_at_factory(dual_assets, tmp_path):  # noqa: F811
    document = run_yaml(dual_assets)
    for selection in document["plugins"]["mission"]["config"]["solvers"].values():
        selection["solver"]["attachments"]["missing_hand"] = []
    compiled = compile_run(document, tmp_path)
    with pytest.raises(PluginContractError, match="payload anchor must be a URDF link"):
        plugin_factory().create(PluginBinding.from_plan(compiled.execution_plan, "mission"))
