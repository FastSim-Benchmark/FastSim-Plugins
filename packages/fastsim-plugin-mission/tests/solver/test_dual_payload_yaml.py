"""Public robot/solver YAML compiles robot-wide payload slots for either arm."""

from copy import deepcopy
from hashlib import sha256

import pytest

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError


@pytest.fixture
def dual_assets(tmp_path):
    urdf = tmp_path / "dual.urdf"
    xml = '<robot name="dual"><link name="base"/>'
    for side in ("left", "right"):
        xml += f'''<link name="{side}_hand"/><link name="{side}_finger"/>
        <joint name="{side}_joint" type="prismatic">
          <parent link="base"/><child link="{side}_hand"/><axis xyz="1 0 0"/>
          <limit lower="-1" upper="1" velocity="1" effort="1"/>
        </joint><joint name="{side}_finger_joint" type="fixed">
          <parent link="{side}_hand"/><child link="{side}_finger"/>
        </joint>'''
    urdf.write_text(xml + '</robot>')
    return {
        "robot": {"schema": "fastsim-robot/1", "id": "dual", "urdf": str(urdf),
                  "urdf_sha256": sha256(urdf.read_bytes()).hexdigest(),
                  "joints": {side + "_joint": {"default": 0., "weight": 1.} for side in ("left", "right")},
                  "chains": {side: [side + "_joint"] for side in ("left", "right")}},
        "solver": {"schema": "fastsim-solver/1", "backend": "curobo", "config": {},
                   "attachments": {side + "_hand": [side + "_finger"] for side in ("left", "right")},
                   "kinematics": {"collision_link_names": ["left_hand", "right_hand"],
                                  "collision_spheres": {side + "_hand": [{"center": [0, 0, 0], "radius": .04}]
                                                        for side in ("left", "right")},
                                  "self_collision_ignore": {"left_hand": ["left_finger"]}}},
        "profile": {"schema": "fastsim-solve-profile/1", "chain": "left", "base_link": "base",
                    "ee": "left_hand", "limits": {q: {"left": .3} for q in ("velocity", "acceleration", "jerk")}},
    }


def explicit_slots():
    return {"attached_object_" + side: {
        "link_name": "attached_object_" + side, "parent_link_name": side + "_hand",
        "joint_name": side + "_payload_joint", "joint_type": "FIXED", "fixed_transform": [0, 0, 0, 1, 0, 0, 0],
    } for side in ("left", "right")}


@pytest.mark.parametrize("side", ["left", "right"])
def test_all_attachment_anchors_survive_current_ee_selection(dual_assets, side):
    assets = dual_assets
    original_spheres = deepcopy(assets["solver"]["kinematics"]["collision_spheres"])
    assets["profile"].update(chain=side, ee=side + "_hand",
                             limits={q: {side: .3} for q in ("velocity", "acceleration", "jerk")})
    # Also test a non-current hand without another reason to retain its native path.
    assets["solver"]["kinematics"]["collision_link_names"] = [side + "_hand"]
    original = deepcopy(assets)
    result = compile_solver_assets(assets)
    kin = result.config["robot_config"]["robot_cfg"]["kinematics"]
    assert assets == original
    assert {name: slot["parent_link_name"] for name, slot in kin["extra_links"].items()} == {
        "attached_object_left_hand": "left_hand", "attached_object_right_hand": "right_hand",
    }
    assert kin["lock_joints"] == {("right" if side == "left" else "left") + "_joint": 0.}
    for hand in ("left", "right"):
        slot = "attached_object_" + hand + "_hand"
        assert kin["extra_collision_spheres"][slot] == 16
        assert slot in kin["collision_link_names"]
        assert kin["self_collision_ignore"][slot] == [hand + "_finger"]
        assert kin["collision_spheres"][hand + "_hand"] == original_spheres[hand + "_hand"]
    assert kin["self_collision_ignore"]["left_hand"] == ["left_finger"]


def test_explicit_fixed_slots_merge_with_attachment_contacts_without_overwriting(dual_assets):
    kin = dual_assets["solver"]["kinematics"]
    kin["extra_links"] = explicit_slots()
    kin["extra_collision_spheres"] = {"attached_object_left": 16, "attached_object_right": 16}
    result = compile_solver_assets(dual_assets).config["robot_config"]["robot_cfg"]["kinematics"]
    assert result["extra_links"] == explicit_slots()
    assert result["self_collision_ignore"]["attached_object_right"] == ["right_finger"]


def test_one_non_current_attachment_keeps_legacy_slot_name(dual_assets):
    dual_assets["solver"]["attachments"] = {"right_hand": ["right_finger"]}
    kin = compile_solver_assets(dual_assets).config["robot_config"]["robot_cfg"]["kinematics"]
    assert kin["extra_links"]["attached_object"]["parent_link_name"] == "right_hand"
    assert kin["lock_joints"] == {"right_joint": 0.}


@pytest.mark.parametrize("invalid", ["unknown_anchor", "unknown_contact", "duplicate_contact", "outside_root",
                                     "nonidentity", "movable", "duplicate_anchor", "foreign_slot", "capacity"])
def test_bad_payload_yaml_fails_before_backend_creation(dual_assets, invalid):
    assets = dual_assets
    kin = assets["solver"]["kinematics"]
    kin["extra_links"] = explicit_slots()
    if invalid == "unknown_anchor":
        assets["solver"]["attachments"]["missing"] = []
    elif invalid == "unknown_contact":
        assets["solver"]["attachments"]["right_hand"] = ["missing"]
    elif invalid == "duplicate_contact":
        assets["solver"]["attachments"]["right_hand"] = ["right_finger", "right_finger"]
    elif invalid == "outside_root":
        assets["profile"]["base_link"] = "left_hand"
        assets["profile"]["chain"] = "right"
    elif invalid == "nonidentity":
        kin["extra_links"]["attached_object_right"]["fixed_transform"][0] = .1
    elif invalid == "movable":
        kin["extra_links"]["attached_object_right"]["joint_type"] = "REVOLUTE"
    elif invalid == "duplicate_anchor":
        kin["extra_links"]["attached_object_right"]["parent_link_name"] = "left_hand"
    elif invalid == "foreign_slot":
        kin["extra_links"]["unrelated"] = kin["extra_links"].pop("attached_object_right")
    else:
        kin["extra_collision_spheres"] = {"attached_object_right": 2}
    with pytest.raises(ConfigurationError):
        compile_solver_assets(assets)


def test_per_anchor_capacity_keeps_both_payloads_without_equal_large_slots(dual_assets):
    dual_assets["solver"]["config"].update(
        attached_object_sphere_budget=24576,
        attached_object_sphere_capacity_overrides={"left_hand": 3072},
    )
    result = compile_solver_assets(dual_assets).config["robot_config"]["robot_cfg"]["kinematics"]
    assert result["extra_collision_spheres"] == {
        "attached_object_left_hand": 3072, "attached_object_right_hand": 24576,
    }


@pytest.mark.parametrize("override", [{"missing": 8}, {"left_hand": 0},
                                      {"left_hand": 17}, {"left_hand": True}])
def test_invalid_anchor_capacity_rejected(dual_assets, override):
    dual_assets["solver"]["config"]["attached_object_sphere_capacity_overrides"] = override
    with pytest.raises(ConfigurationError):
        compile_solver_assets(dual_assets)
