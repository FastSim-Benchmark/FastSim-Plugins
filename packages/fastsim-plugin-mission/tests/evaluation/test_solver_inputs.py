import hashlib
import json
import os
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.evaluation.model_backends.solver_inputs import prepare_kinematics_only_solver_inputs


def _inputs(tmp_path):
    source = tmp_path / "oss-worker-cache"
    (source / "solvers").mkdir(parents=True)
    (source / "robot.yaml").write_bytes(b"urdf: ../assets/robot.urdf\n")
    (source / "profiles.yaml").write_bytes(b"profiles: {right: {ee: right_tcp}}\n")
    (source / "solvers/curobo.yaml").write_text(yaml.safe_dump({
        "backend": "curobo", "config": {"warmup": True},
        "kinematics": {"collision_link_names": ["left_tcp", "right_tcp"],
                       "collision_spheres": {"left_tcp": [{"radius": 0.1}]},
                       "use_global_cumul": True},
        "attachments": {"left_tcp": ["left_finger"], "right_tcp": ["right_finger"]},
    }))
    return source


def test_kinematics_projection_preserves_source_and_declares_removed_branches(tmp_path):
    source = _inputs(tmp_path)
    before = {str(p.relative_to(source)): p.read_bytes() for p in source.rglob("*") if p.is_file()}
    result = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False)
    assert before == {str(p.relative_to(source)): p.read_bytes() for p in source.rglob("*") if p.is_file()}
    for name in ("robot.yaml", "profiles.yaml"):
        assert (result / name).read_bytes() == before[name]
    solver = yaml.safe_load((result / "solvers/curobo.yaml").read_text())
    assert "attachments" not in solver
    assert solver["kinematics"]["collision_link_names"] == []
    assert solver["kinematics"]["collision_spheres"] == {}
    assert solver["kinematics"]["extra_links"] == {}
    assert solver["kinematics"]["use_global_cumul"] is True
    assert solver["config"] == {"warmup": True}
    audit = json.loads((result / "projection-audit.json").read_text())
    assert audit["urdf_modified"] is False
    assert audit["collision_check"] is False
    assert len(audit["source_files"]) == len(audit["derived_files"]) == 3
    assert {row["path"] for row in audit["transformations"]} >= {
        "attachments", "kinematics.collision_link_names", "kinematics.collision_spheres"
    }
    with pytest.raises(ValueError, match="collision_check=False"):
        prepare_kinematics_only_solver_inputs(source, tmp_path / "other", collision_check=True)


def test_kinematics_projection_reuses_verified_inputs_and_rejects_cache_corruption(tmp_path):
    source = _inputs(tmp_path)
    output = tmp_path / "run"
    first = prepare_kinematics_only_solver_inputs(source, output, collision_check=False)
    before = {p.name: p.stat().st_mtime_ns for p in first.rglob("*") if p.is_file()}
    second = prepare_kinematics_only_solver_inputs(source, output, collision_check=False)
    assert second == first
    assert before == {p.name: p.stat().st_mtime_ns for p in second.rglob("*") if p.is_file()}
    (second / "solvers/curobo.yaml").write_text("backend: altered\n")
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        prepare_kinematics_only_solver_inputs(source, output, collision_check=False)


def _bilateral_inputs(tmp_path):
    source = _inputs(tmp_path)
    urdf = tmp_path / "bilateral.urdf"
    urdf.write_text("<robot name='test'><link name='base'/><link name='left_mid'/><link name='left_tcp'/>"
                    "<link name='right_mid'/><link name='right_tcp'/>"
                    "<joint name='left_a' type='revolute'><parent link='base'/><child link='left_mid'/>"
                    "<limit lower='-2' upper='2' velocity='2'/></joint>"
                    "<joint name='left_b' type='revolute'><parent link='left_mid'/><child link='left_tcp'/>"
                    "<limit lower='-2' upper='2' velocity='2'/></joint>"
                    "<joint name='right_a' type='revolute'><parent link='base'/><child link='right_mid'/>"
                    "<limit lower='-2' upper='2' velocity='2'/></joint>"
                    "<joint name='right_b' type='revolute'><parent link='right_mid'/><child link='right_tcp'/>"
                    "<limit lower='-2' upper='2' velocity='2'/></joint></robot>")
    known = ["left_a", "left_b", "right_a", "right_b"]
    (source / "robot.yaml").write_text(yaml.safe_dump(dict(
        urdf=str(urdf), urdf_sha256=hashlib.sha256(urdf.read_bytes()).hexdigest(),
        joints={name: dict(default=0., weight=1.) for name in known})))
    right = dict(joints=known[2:], base_link="base", ee="right_tcp", lock_joints=known[:2],
                 limits={quantity: dict(zip(known[2:], values, strict=True))
                         for quantity, values in (
                             ("velocity", [.4, .6]), ("acceleration", [.8, 1.2]), ("jerk", [3.2, 4.8]))})
    (source / "profiles.yaml").write_text(
        yaml.safe_dump(dict(schema="fastsim-solve-profiles/2", profiles=dict(right_arm=right))))
    required = dict(left_arm=dict(base_link="base", ee="left_tcp", active_joints=known[:2],
                                  limits_from_profile="right_arm"))
    return source, urdf, required


def test_missing_arm_profile_is_derived_from_explicit_chain_and_audited_limit_mapping(tmp_path):
    source, urdf, required = _bilateral_inputs(tmp_path)
    originals = {name: (source / name).read_bytes() for name in ("robot.yaml", "profiles.yaml", "solvers/curobo.yaml")}
    result = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                                   required_profiles=required, urdf=urdf)
    profiles = yaml.safe_load((result / "profiles.yaml").read_text())["profiles"]
    assert profiles["right_arm"] == yaml.safe_load(originals["profiles.yaml"])["profiles"]["right_arm"]
    assert profiles["left_arm"]["joints"] == ["left_a", "left_b"]
    assert profiles["left_arm"]["lock_joints"] == ["right_a", "right_b"]
    assert profiles["left_arm"]["limits"]["velocity"] == dict(left_a=.4, left_b=.6)
    assert profiles["left_arm"]["limits"]["acceleration"] == dict(left_a=.8, left_b=1.2)
    assert all((source / name).read_bytes() == content for name, content in originals.items())
    audit = json.loads((result / "projection-audit.json").read_text())
    transform = next(item for item in audit["transformations"] if item["path"] == "profiles.left_arm")
    assert transform["authority"] == "derived_runtime_projection_not_official_asset"
    assert transform["ordered_limit_mapping"] == [
        dict(source="right_a", derived="left_a"), dict(source="right_b", derived="left_b")]
    assert (audit["required_profiles"] == required
            and audit["urdf_sha256"] == hashlib.sha256(urdf.read_bytes()).hexdigest())


def test_existing_arm_profile_is_never_replaced_even_with_an_inapplicable_template(tmp_path):
    source, urdf, required = _bilateral_inputs(tmp_path)
    profiles = yaml.safe_load((source / "profiles.yaml").read_text())
    profiles["profiles"]["left_arm"] = dict(joints=["left_a"], custom_value="authoritative-existing")
    (source / "profiles.yaml").write_text(yaml.safe_dump(profiles) + "# Preserve complete original bytes.\n")
    before = (source / "profiles.yaml").read_bytes()
    required["left_arm"]["limits_from_profile"] = "not-present"
    result = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                                   required_profiles=required, urdf=urdf)
    assert (result / "profiles.yaml").read_bytes() == before


@pytest.mark.parametrize("bad", ["reversed", "off_chain", "velocity"])
def test_profile_derivation_refuses_guessed_joint_order_or_relaxed_urdf_limits(tmp_path, bad):
    source, urdf, required = _bilateral_inputs(tmp_path)
    if bad == "reversed":
        required["left_arm"]["active_joints"].reverse()
    elif bad == "off_chain":
        required["left_arm"]["active_joints"][0] = "right_a"
    else:
        profiles = yaml.safe_load((source / "profiles.yaml").read_text())
        profiles["profiles"]["right_arm"]["limits"]["velocity"]["right_a"] = 3.
        (source / "profiles.yaml").write_text(yaml.safe_dump(profiles))
    with pytest.raises(ValueError, match=r"URDF chain|URDF limit"):
        prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                               required_profiles=required, urdf=urdf)


def test_projection_cache_identity_covers_required_profiles_and_urdf(tmp_path):
    source, urdf, required = _bilateral_inputs(tmp_path)
    old = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False)
    new = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                                required_profiles=required, urdf=urdf)
    assert old != new
    urdf.write_text(urdf.read_text().replace("name='test'", "name='same_topology_new_identity'"))
    with pytest.raises(ValueError, match="URDF SHA256 conflicts"):
        prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                               required_profiles=required, urdf=urdf)


def test_real_official_bilateral_bundle_compiles_exactly_seven_dof_per_arm(tmp_path):
    value = os.environ.get("FASTSIM_TEST_RPL_IK_CONFIG_DIRECTORY")
    if not value:
        pytest.skip("set FASTSIM_TEST_RPL_IK_CONFIG_DIRECTORY to test the official bundle")
    from fastsim_plugin_mission.robot_configuration import compile_solver_assets, load_solver_assets
    source = Path(value)
    robot = yaml.safe_load((source / "robot.yaml").read_text())
    urdf = (source / robot["urdf"]).resolve()
    declared = {side: [f"idx{offset+i}_arm_{short}_joint{i}" for i in range(1, 8)]
                for side, short, offset in (("left", "l", 20), ("right", "r", 60))}
    required = {side+"_arm": dict(base_link="mobile_base_link", ee=side+"_gripper_center",
                                  active_joints=names, limits_from_profile="right_arm")
                for side, names in declared.items()}
    originals = {name: (source / name).read_bytes() for name in ("robot.yaml", "profiles.yaml", "solvers/curobo.yaml")}
    result = prepare_kinematics_only_solver_inputs(source, tmp_path / "run", collision_check=False,
                                                   required_profiles=required, urdf=urdf)
    for side, names in declared.items():
        assets = load_solver_assets(dict(robot=str(result / "robot.yaml"), solver=str(result / "solvers/curobo.yaml"),
                                         profile=str(result / "profiles.yaml")+"#"+side+"_arm"), resolve_urdf=False)
        assets["robot"].pop("reference_link", None)
        assets["robot"]["urdf"] = str(urdf)
        compiled = compile_solver_assets(assets).config["robot_config"]["robot_cfg"]["kinematics"]
        assert compiled["cspace"]["joint_names"] == names and len(names) == 7
        assert compiled["base_link"] == "mobile_base_link" and compiled["tool_frames"] == [side+"_gripper_center"]
        assert compiled["collision_link_names"] == [] and compiled["extra_links"] == {}
        assert not set(compiled["cspace"]["joint_names"]) & set(compiled["lock_joints"])
    assert all((source / name).read_bytes() == content for name, content in originals.items())
