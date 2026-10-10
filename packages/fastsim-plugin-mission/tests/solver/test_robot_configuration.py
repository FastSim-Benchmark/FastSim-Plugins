from __future__ import annotations

import copy
import hashlib
from types import MappingProxyType

import pytest
import yaml
from fastsim_plugin_mission_test_support.solvers import numeric_configuration as decode_solver_configuration

from fastsim_plugin_mission.robot_configuration import compile_solver_assets, load_solver_assets
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig


@pytest.fixture
def assets(tmp_path):
    urdf = tmp_path / "robot.urdf"
    links = ("root", "x_link", "y_link", "base", "wrist", "tool", "finger")
    xml = '<robot name="fixture">' + ''.join(f'<link name="{n}"/>' for n in links)
    names = ("x", "y", "yaw", "elbow", "wrist_joint", "finger_joint")
    for i, name in enumerate(names):
        kind = "prismatic" if i < 2 else "revolute"
        axis = "1 0 0" if i == 0 else "0 1 0" if i == 1 else "0 0 1"
        mimic = '<mimic joint="wrist_joint"/>' if i == 5 else ""
        xml += (f'<joint name="{name}" type="{kind}"><parent link="{links[i]}"/>'
                f'<child link="{links[i+1]}"/><axis xyz="{axis}"/>'
                f'<limit lower="-2" upper="2" velocity="2" effort="1"/>{mimic}</joint>')
    urdf.write_text(xml + '</robot>')
    return {
        "robot": {
            "schema": "fastsim-robot/1", "id": "fixture", "urdf": str(urdf),
            "urdf_sha256": hashlib.sha256(urdf.read_bytes()).hexdigest(),
            "joints": {n: {"default": 0.1, "weight": i + 1} for i, n in enumerate(names[:-1])},
            "chains": {"arm": ["wrist_joint", "elbow"], "base": ["x", "y", "yaw"]},
        },
        "solver": {"schema": "fastsim-solver/1", "backend": "curobo", "config": {},
                   "kinematics": {"collision_spheres": {}, "collision_link_names": []},
                   "attachments": {"tool": ["finger"]}},
        "profile": {"schema": "fastsim-solve-profile/1", "chain": "arm", "ee": "tool", "base_link": "base",
                    "lock_joints": {"x": 0.2},
                    "limits": {"velocity": {"wrist_joint": 0.4, "elbow": 0.2},
                               "acceleration": {"arm": 0.8}, "jerk": {"arm": 3.2}}},
    }


def test_curobo_uses_named_order_limits_weights_and_ee_attachment(assets):
    original = copy.deepcopy(assets)
    result = compile_solver_assets(assets)
    assert assets == original
    kin = result.config["robot_config"]["robot_cfg"]["kinematics"]
    assert kin["cspace"]["joint_names"] == ["wrist_joint", "elbow"]
    assert kin["cspace"]["velocity_scale"] == [1.0, 1.0]
    assert result.config["joint_velocity_limits"] == {"wrist_joint": 0.4, "elbow": 0.2}
    assert kin["cspace"]["null_space_weight"] == [5, 4]
    assert kin["cspace"]["cspace_distance_weight"] == [5, 4]
    assert kin["cspace"]["max_acceleration"] == [0.8, 0.8]
    assert kin["lock_joints"] == {}  # These locks lie above the selected root.
    assert result.config["physical_hold_positions"] == {"x": 0.2, "y": 0.1, "yaw": 0.1}
    assert kin["extra_links"]["attached_object"]["parent_link_name"] == "tool"
    assert kin["self_collision_ignore"]["attached_object"] == ["finger"]


def test_curobo_public_asset_config_preserves_exact_object_fit_overrides(assets):
    authored = {"objects.plate": "rim", "objects.cup": "fast"}
    assets["solver"]["config"].update(
        attached_object_sphere_budget=50,
        attached_object_sphere_fit_overrides=authored,
    )
    compiled = compile_solver_assets(assets)
    config = CuroboConfig(**compiled.config)
    assert dict(config.attached_object_sphere_fit_overrides) == authored
    assert config.attached_object_sphere_budget == 50
    assert config.attached_object_sphere_fit_type == "fast"
    authored["objects.plate"] = "fast"
    assert config.attached_object_sphere_fit_overrides["objects.plate"] == "rim"


def test_runtime_frozen_assets_compile_without_mutating_the_plan(assets):
    def freeze(value):
        if isinstance(value, dict):
            return MappingProxyType({key: freeze(item) for key, item in value.items()})
        if isinstance(value, list):
            return tuple(freeze(item) for item in value)
        return value

    frozen = freeze(assets)
    expected = compile_solver_assets(assets)
    actual = compile_solver_assets(frozen)
    assert actual == expected
    snapshot = load_solver_assets(frozen)
    snapshot["robot"]["chains"]["arm"].append("changed")
    assert frozen["robot"]["chains"]["arm"] == ("wrist_joint", "elbow")
    invalid = copy.deepcopy(assets)
    invalid["profile"]["ee"] = "missing"
    with pytest.raises(ConfigurationError, match="must be URDF links"):
        compile_solver_assets(freeze(invalid))


def test_lula_generates_description_and_bounds_from_the_same_profile(assets):
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "lula"}
    solver = decode_solver_configuration({"arm": assets}).solvers[0]
    assert solver.robot_key.endswith(assets["robot"]["urdf_sha256"])
    assert solver.config.robot_description_path is None
    assert solver.config.robot_description["cspace"] == ["wrist_joint", "elbow"]
    assert solver.config.robot_description["cspace_to_urdf_rules"][0] == {"name": "x", "rule": "fixed", "value": 0.2}
    assert solver.config.cspace_velocity_limits == (0.4, 0.2)
    assert solver.config.cspace_acceleration_limits == (0.8, 0.8)


def test_qp_uses_weights_speed_and_explicit_held_targets(assets):
    assets["robot"]["reference_link"] = assets["profile"]["base_link"]
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    with pytest.raises(ConfigurationError, match="no hard acceleration/jerk"):
        compile_solver_assets(assets)
    assets["profile"]["limits"] = {"velocity": {"arm": 0.3}}
    solver = decode_solver_configuration({"arm": assets}).solvers[0]
    assert solver.config.joint_motion["elbow"] == {"speed_limit": 0.3, "weight": 4}
    assert solver.config.held_joint_targets == {"x": 0.2, "y": 0.1, "yaw": 0.1}
    assert solver.config.tool_frame == "tool"


def test_navigation_gets_mission_time_parameterization_limits(assets):
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "fastsim_navigation"}
    assets["profile"].update(chain="base", base_link="root", ee="base", lock_joints={}, limits={
        "velocity": {"base": 0.2}, "acceleration": {"base": 0.4}, "jerk": {"base": 1.6},
    })
    solver = decode_solver_configuration({"navigation": assets}).solvers[0]
    assert solver.trajectory_limits["joints"]["x"]["max_velocity"] == 0.2
    assert solver.trajectory_limits["joints"]["yaw"]["position_unit"] == "rad"
    assert solver.config.allow_reverse is True
    from fastsim_plugin_mission.trajectory.config import decode_trajectory_profiles
    from fastsim_plugin_mission.trajectory.model import TrajectoryRequest

    profile = decode_trajectory_profiles({"navigation": solver.trajectory_limits})["navigation"]
    bounds = profile.ordered_limits(("x", "y", "yaw"), ("m", "m", "rad"))
    assert all(limit.min_position is None and limit.max_position is None for limit in bounds)
    # A room-scale route may exceed the arm model's +/-2 m search window.
    TrajectoryRequest(((0., 0., 0.), (0., -6., 0.)), bounds, 1 / 60, 600.)
    assets["profile"]["ee"] = "tool"
    with pytest.raises(ConfigurationError, match="navigation EE"):
        compile_solver_assets(assets)


@pytest.mark.parametrize(("path", "value", "message"), [
    (("robot", "joints", "elbow", "weight"), -1, "positive"),
    (("robot", "joints", "elbow", "default"), 3, "exceeds URDF"),
    (("robot", "urdf_sha256"), "0" * 64, "digest mismatch"),
    (("robot", "chains", "arm"), ["elbow", "elbow"], "unique known"),
    (("profile", "ee"), "missing", "must be URDF links"),
    (("profile", "base_link"), "tool", "must descend"),
    (("profile", "lock_joints"), {"finger_joint": 0}, "unknown or mimic"),
    (("profile", "lock_joints"), {"elbow": 3}, "exceeds URDF"),
    (("profile", "limits", "velocity"), {"arm": 3}, "URDF velocity limit"),
    (("profile", "limits", "acceleration"), {}, "requires every active"),
    (("profile", "limits", "jerk"), {"arm": float("nan")}, "finite"),
    (("profile", "limits", "jerk"), {"arm": True}, "finite"),
    (("profile", "limits", "jerk"), {"arm": 3, "elbow": 2}, "overlapping"),
    (("solver", "config", "locked_joints"), {}, "their own layers"),
    (("solver", "kinematics", "base_link"), "base", "unknown fields"),
    (("profile", "typo"), 1, "unknown fields"),
])
def test_rejects_invalid_or_ambiguous_parameters(assets, path, value, message):
    node = assets
    for field in path[:-1]:
        node = node[field]
    node[path[-1]] = value
    with pytest.raises(ConfigurationError, match=message):
        compile_solver_assets(assets)


def test_three_files_are_snapshotted_with_relative_model_and_named_profile(assets, tmp_path):
    assets["robot"]["urdf"] = "robot.urdf"
    references = {}
    for layer, document in assets.items():
        if layer == "profile":
            document = {"schema": "fastsim-solve-profiles/1", "profiles": {"slow": {
                k: v for k, v in document.items() if k != "schema"
            }}}
        path = tmp_path / f"{layer}.yaml"
        path.write_text(yaml.safe_dump(document))
        references[layer] = str(path) + ("#slow" if layer == "profile" else "")
    snapshot = load_solver_assets(references)
    (tmp_path / "profile.yaml").write_text("changed: true")
    assert compile_solver_assets(snapshot).backend == "curobo"
    with pytest.raises(ConfigurationError, match="unknown fields"):
        load_solver_assets(references)


def test_three_layers_cannot_be_mixed_with_legacy_config(assets):
    with pytest.raises(ConfigurationError, match="unknown fields"):
        decode_solver_configuration({"arm": {**assets, "config": {}}})


def test_mission_decodes_local_files_without_launcher_preprocessing(assets, tmp_path, monkeypatch):
    assets["robot"]["urdf"] = "robot.urdf"
    assets["solver"]["variants"] = {"many_seeds": {"ik_num_seeds": 64}}
    profile = {k: v for k, v in assets["profile"].items() if k != "schema"}
    assets["profile"] = {"schema": "fastsim-solve-profiles/1", "profiles": {"slow": profile}}
    references = {}
    for layer, document in assets.items():
        path = tmp_path / f"{layer}.yaml"
        path.write_text(yaml.safe_dump(document))
        references[layer] = str(path)
    references["solver"] += "#many_seeds"
    references["profile"] += "#slow"
    # Loading must be independent of the CLI caller's current directory.
    elsewhere = tmp_path / "elsewhere"
    elsewhere.mkdir()
    monkeypatch.chdir(elsewhere)
    result = decode_solver_configuration({"arm": references}).solvers[0]
    assert result.backend == "curobo"
    assert result.config.ik_num_seeds == 64
    assert result.config.joint_velocity_limits == {"wrist_joint": 0.4, "elbow": 0.2}
    # A decoded selection remains detached from later file edits.
    (tmp_path / "solver.yaml").write_text("schema: invalid\n")
    assert result.config.ik_num_seeds == 64
    with pytest.raises(ConfigurationError):
        decode_solver_configuration({"arm": references})


@pytest.mark.parametrize("reference", ["missing.yaml", "svn://server/robot.yaml"])
def test_mission_rejects_unresolved_top_level_files(assets, reference):
    with pytest.raises(ConfigurationError):
        decode_solver_configuration({"arm": {**assets, "robot": reference}})


def test_solver_variant_only_changes_solver_tuning(assets, tmp_path):
    assets["solver"]["variants"] = {"many_seeds": {"ik_num_seeds": 64}}
    path = tmp_path / "solver.yaml"
    path.write_text(yaml.safe_dump(assets["solver"]))
    assets["solver"] = str(path) + "#many_seeds"
    assert compile_solver_assets(assets).config["ik_num_seeds"] == 64


def test_native_curobo_absolute_velocity_bounds_survive_repeated_config_clones(assets):
    torch = pytest.importorskip("torch")
    if not torch.cuda.is_available():
        pytest.skip("native cuRobo model configuration requires CUDA")
    pytest.importorskip("curobo.kinematics")
    from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend
    from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import load_model_bindings

    assets["solver"]["kinematics"].update(
        collision_link_names=["base", "tool"],
        collision_spheres={n: [{"center": [0, 0, 0], "radius": 0.01}] for n in ("base", "tool")},
    )
    assets["solver"]["config"]["publish_model_descriptor"] = True
    declaration = decode_solver_configuration({"arm": assets}).solvers[0]
    backend = CuroboBackend(declaration.config)
    try:
        native = backend._native_robot_input(load_model_bindings())["robot_cfg"]["kinematics"].kinematics_config
        assert backend.joint_names == tuple(native.joint_names)
        for _ in range(3):
            by_name = dict(zip(native.joint_names, native.joint_limits.velocity[1].tolist(), strict=True))
            assert by_name == pytest.approx({"wrist_joint": 0.4, "elbow": 0.2})
            native = native.clone()
    finally:
        backend.close()


def test_lula_fixes_mimic_followers_when_the_leader_is_locked(assets):
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "lula"}
    assets["profile"]["lock_joints"] = {"wrist_joint": -0.2}
    assets["profile"]["limits"] = {q: {"elbow": v} for q, v in
                                    (("velocity", 0.4), ("acceleration", 0.8), ("jerk", 3.2))}
    config = compile_solver_assets(assets).config
    fixed = {r["name"]: r["value"] for r in config["robot_description"]["cspace_to_urdf_rules"]}
    assert fixed["finger_joint"] == fixed["wrist_joint"] == -0.2


def test_native_qp_accepts_a_locked_continuous_coordinate(assets):
    pytest.importorskip("fastsim_wholebody_qp")
    from pathlib import Path

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend

    path = Path(assets["robot"]["urdf"])
    path.write_text(path.read_text().replace('</robot>', '''<link name="wheel"/>
      <joint name="wheel_joint" type="continuous"><parent link="root"/><child link="wheel"/>
      <axis xyz="0 0 1"/><limit velocity="1" effort="1"/></joint></robot>'''))
    assets["robot"]["urdf_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    assets["robot"]["joints"]["wheel_joint"] = {"default": 0.2}
    assets["robot"]["reference_link"] = assets["profile"]["base_link"]
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    assets["profile"]["limits"] = {"velocity": {"arm": 0.3}}
    declaration = decode_solver_configuration({"arm": assets}).solvers[0]
    backend = WholeBodyQPBackend(declaration.config)
    assert "wheel_joint" in backend.config.held_joints
    backend.close()


@pytest.mark.parametrize("reference", [None, "", "unknown", " base"])
def test_qp_requires_robot_owned_reference(assets, reference):
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    assets["profile"]["limits"] = {"velocity": {"arm": 0.3}}
    if reference is not None:
        assets["robot"]["reference_link"] = reference
    with pytest.raises(ConfigurationError, match=r"robot\.reference_link"):
        compile_solver_assets(assets)


def test_robot_reference_stays_in_mission_and_can_differ_from_profile_base(assets):
    assets["robot"]["reference_link"] = "x_link"
    assets["solver"] = {"schema": "fastsim-solver/1", "backend": "wholebody_qp"}
    assets["profile"]["limits"] = {"velocity": {"arm": 0.3}}
    compiled = compile_solver_assets(assets)
    assert compiled.robot_reference_link == "x_link"
    assert "reference_link" not in compiled.config
    declaration = decode_solver_configuration({"qp": assets}).solvers[0]
    assert declaration.robot_reference_link == "x_link"
    spec = declaration.to_unisolver_spec()
    assert not hasattr(spec, "robot_reference_link")
    assert not hasattr(spec.config, "reference_link")
    assets["solver"]["config"] = {"reference_link": "base"}
    with pytest.raises(ConfigurationError, match="own layers"):
        compile_solver_assets(assets)


def test_curobo_reference_is_mission_metadata_only(assets):
    assets["robot"]["reference_link"] = "base"
    declaration = decode_solver_configuration({"arm": assets}).solvers[0]
    assert declaration.robot_reference_link == "base"
    assert not hasattr(declaration.config, "world_filter_link")
    assert not hasattr(declaration.to_unisolver_spec(), "robot_reference_link")
    assets["solver"]["config"]["world_filter_link"] = "base"
    with pytest.raises(ConfigurationError, match="own layers"):
        compile_solver_assets(assets)
