from __future__ import annotations

import copy
from dataclasses import replace

import pytest
import yaml
from tests.solver.test_explicit_joint_profiles import explicit  # noqa: F401
from tests.solver.test_robot_configuration import assets  # noqa: F401

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.profiles import resident_config
from fastsim_plugin_mission.task.unisolver.backends.lula import LulaConfig
from fastsim_plugin_mission.task.unisolver.backends.lula.profiles import trajectory_config


def library(explicit):  # noqa: F811
    layout = {key: copy.deepcopy(value) for key, value in explicit["profile"].items()
              if key not in {"schema", "limits"}}
    limits = copy.deepcopy(explicit["profile"]["limits"])
    return {
        "schema": "fastsim-solve-profiles/3",
        "layouts": {"arm": layout},
        "speed_modes": {"steady": limits, "fast": {
            quantity: {joint: value * 2 for joint, value in values.items()}
            for quantity, values in limits.items()
        }},
        "profiles": {
            "arm_steady": {"layout": "arm", "speed_mode": "steady"},
            "arm_fast": {"layout": "arm", "speed_mode": "fast"},
        },
    }


def compile_library(explicit, tmp_path, document, name="arm_steady"):  # noqa: F811
    path = tmp_path / "profiles.yaml"
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    declaration = copy.deepcopy(explicit)
    declaration["solver"] = {"schema": "fastsim-solver/1", "backend": "lula"}
    declaration["profile"] = f"{path}#{name}"
    return compile_solver_assets(declaration)


def test_composed_speeds_reuse_layout(explicit, tmp_path):  # noqa: F811
    document = library(explicit)
    before = copy.deepcopy(document)
    steady = compile_library(explicit, tmp_path, document)
    fast = compile_library(explicit, tmp_path, document, "arm_fast")
    assert steady.config["robot_description"]["cspace"] == fast.config["robot_description"]["cspace"]
    assert steady.config["capture_lock_joints"] == fast.config["capture_lock_joints"]
    assert steady.config["cspace_velocity_limits"] == (0.4, 0.4)
    assert fast.config["cspace_velocity_limits"] == (0.8, 0.8)
    assert steady.config["joint_weights"] == fast.config["joint_weights"]
    assert document == before


@pytest.mark.parametrize("case", ["layout", "speed", "missing", "unknown_joint", "override"])
def test_composed_profile_rejects_invalid_combinations(explicit, tmp_path, case):  # noqa: F811
    document = library(explicit)
    if case in {"layout", "speed"}:
        document["profiles"]["arm_steady"]["layout" if case == "layout" else "speed_mode"] = "missing"
    elif case == "missing":
        del document["speed_modes"]["steady"]["velocity"]["elbow"]
    elif case == "unknown_joint":
        document["speed_modes"]["steady"]["velocity"]["typo"] = 0.1
    else:
        document["profiles"]["arm_steady"]["joints"] = ["elbow"]
    with pytest.raises(ConfigurationError):
        compile_library(explicit, tmp_path, document)


def test_shared_speed_maps_may_cover_other_known_layout_joints(explicit, tmp_path):  # noqa: F811
    document = library(explicit)
    for values in document["speed_modes"]["steady"].values():
        values["x"] = 0.1
    result = compile_library(explicit, tmp_path, document)
    assert result.config["cspace_velocity_limits"] == (0.4, 0.4)


def test_curobo_admits_maximum_capacity_once(explicit):  # noqa: F811
    first = CuroboConfig(**dict(compile_solver_assets(explicit).config))
    first = replace(first, collision_cache={"obb": 4, "mesh": 16})
    second = replace(first, collision_cache={"obb": 16, "mesh": 4},
                     joint_velocity_limits={name: 0.2 for name in first.joint_velocity_limits})
    common = resident_config((first, second))
    assert common.collision_cache == {"obb": 16, "mesh": 16}
    assert common.joint_velocity_limits == first.joint_velocity_limits


def test_legacy_lula_cannot_silently_ignore_different_fixed_coordinates(explicit):  # noqa: F811
    explicit["solver"] = {"schema": "fastsim-solver/1", "backend": "lula"}
    first = LulaConfig(**dict(compile_solver_assets(explicit).config))
    first = replace(first, capture_lock_joints=(), joint_weights=None)
    changed = copy.deepcopy(first.robot_description)
    changed["cspace_to_urdf_rules"][0]["value"] += 0.1
    second = replace(first, robot_description=changed)
    with pytest.raises(ValueError, match="kinematics rules"):
        trajectory_config((first, second))


@pytest.mark.parametrize("case", ["device", "geometry", "weight", "unknown_cspace"])
def test_curobo_rejects_incompatible_profiles_before_native_allocation(explicit, case):  # noqa: F811
    first = CuroboConfig(**dict(compile_solver_assets(explicit).config))
    second = replace(first, robot_config=copy.deepcopy(first.robot_config))
    kinematics = second.robot_config["robot_cfg"]["kinematics"]
    if case == "device":
        second = replace(second, device="cpu")
    elif case == "geometry":
        kinematics["collision_sphere_buffer"] = 0.02
    elif case == "weight":
        kinematics["cspace"]["null_space_weight"][0] *= 2
    else:
        kinematics["cspace"]["position_limit_clip"] = 0.1
    with pytest.raises(ValueError):
        resident_config((first, second))
