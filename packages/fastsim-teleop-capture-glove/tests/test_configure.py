from __future__ import annotations

import copy
import hashlib
import json
import math
from pathlib import Path
from typing import Any

import pytest
from fastsim.config import load_project
from fastsim.control import ControlPolicyFactory
from fastsim_control_source_spi import ObservationView
from fastsim_plugin_teleop.catalog import component_index as teleop_component_index
from fastsim_teleop_driver_spi import DeviceFrame
from pxr import Sdf, Usd, UsdGeom, UsdPhysics

from fastsim_teleop_capture_glove.catalog import component_index
from fastsim_teleop_capture_glove.configure import calibration_template, main, prepare
from fastsim_teleop_capture_glove.driver import CHANNELS
from fastsim_teleop_capture_glove.mapping import mapping_factory


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


@pytest.fixture
def source_usd(tmp_path: Path) -> Path:
    path = tmp_path / "source.usdc"
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/capture_glove")
    stage.SetDefaultPrim(root.GetPrim())
    names = [
        f"{group}_j{number}"
        for group, count in (("wrist", 4), ("thumb", 5), ("index", 5), ("middle", 5), ("ring", 5), ("little", 5))
        for number in range(1, count + 1)
    ]
    bodies = []
    for name in ("base_link", *(f"{name}_link" for name in names)):
        body = UsdGeom.Xform.Define(stage, f"/capture_glove/Geometry/{name}").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(body)
        body.CreateAttribute("physxRigidBody:disableGravity", Sdf.ValueTypeNames.Bool).Set(False)
        cube = UsdGeom.Cube.Define(stage, body.GetPath().AppendChild("collision"))
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim()).CreateCollisionEnabledAttr(True)
        bodies.append(body)
    anchor = UsdPhysics.FixedJoint.Define(stage, "/capture_glove/Physics/world_anchor")
    anchor.CreateBody0Rel().SetTargets([root.GetPath()])
    anchor.CreateBody1Rel().SetTargets([bodies[0].GetPath()])
    UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
    for index, name in enumerate(names):
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"/capture_glove/Physics/{name}")
        joint.CreateBody0Rel().SetTargets([bodies[index].GetPath()])
        joint.CreateBody1Rel().SetTargets([bodies[index + 1].GetPath()])
        joint.CreateLowerLimitAttr(-30.0)
        joint.CreateUpperLimitAttr(30.0)
        joint.GetPrim().CreateAttribute("physxJoint:maxJointVelocity", Sdf.ValueTypeNames.Float).Set(math.degrees(2.0))
        joint.GetPrim().CreateAttribute("calibration:limitsStatus", Sdf.ValueTypeNames.String).Set(
            "provisional_plus_minus_30_degrees"
        )
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.0)
    stage.GetRootLayer().Save()
    return path


def _confirmed_calibration(source_usd: Path, tmp_path: Path) -> tuple[Path, dict[str, Any]]:
    path = tmp_path / "calibration.json"
    calibration_template(source_usd, path)
    raw = json.loads(path.read_text(encoding="utf-8"))
    raw["confirmed"] = True
    raw["sensor_zero_degrees"] = [10.0] * 28
    for index, channel in enumerate(raw["mapping"]["channels"].values()):
        channel["sign"] = -1 if index % 2 else 1
        channel["model_zero_rad"] = 0.1
    raw["mapping"]["unobserved"]["position_rad"] = 0.2
    raw["mapping"]["limits_rad"] = {name: [-1.0, 1.0] for name in raw["mapping"]["joint_names"]}
    path.write_text(json.dumps(raw), encoding="utf-8")
    return path, raw


def test_template_is_unconfirmed_with_explicit_missing_values(source_usd: Path, tmp_path: Path) -> None:
    path = tmp_path / "template.json"
    before = _sha256(source_usd)
    assert calibration_template(source_usd, path) == path
    raw = json.loads(path.read_text(encoding="utf-8"))
    assert raw["confirmed"] is False
    assert raw["source_sha256"] == before
    assert raw["sensor_zero_degrees"] == [None] * 28
    mapping = raw["mapping"]
    assert len(mapping["joint_names"]) == len(mapping["limits_rad"]) == 29
    assert len(mapping["channels"]) == 28
    assert all(value is None for value in mapping["limits_rad"].values())
    assert all(channel["sign"] is channel["model_zero_rad"] is None for channel in mapping["channels"].values())
    assert mapping["channels"]["axis.pinky4"]["joint_name"] == "little_j2"
    assert mapping["unobserved"] == {"joint_name": "little_j1", "position_rad": None}
    assert "not hardware calibration" in " ".join(raw["notes"])
    assert "user-confirmed tip-to-palm numbering" in " ".join(raw["notes"])
    assert "physical reference pose is completely straight/unbent" in " ".join(raw["notes"])
    assert "Encoder baselines and model assembly zeros still require calibration" in " ".join(raw["notes"])
    assert "do not assume raw sensor zero is 0" in " ".join(raw["notes"])
    assert "Driver.CHANNELS protocol order, not sorted GLOVE_AXES" in " ".join(raw["notes"])
    assert _sha256(source_usd) == before


def test_tip_first_finger_channels_preserve_usd_joint_output_order(source_usd: Path, tmp_path: Path) -> None:
    _, raw = _confirmed_calibration(source_usd, tmp_path)
    config = raw["mapping"]
    for channel in config["channels"].values():
        channel["sign"] = 1
        channel["model_zero_rad"] = 0.0
    config["unobserved"]["position_rad"] = 0.25
    source = Usd.Stage.Open(str(source_usd))
    joint_names = [prim.GetName() for prim in source.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint)]
    assert config["joint_names"] == joint_names
    for finger in ("thumb", "index", "middle", "ring"):
        assert [config["channels"][f"axis.{finger}{number}"]["joint_name"] for number in range(1, 6)] == [
            f"{finger}_j5", f"{finger}_j4", f"{finger}_j3", f"{finger}_j2", f"{finger}_j1"
        ]
    assert [config["channels"][f"axis.pinky{number}"]["joint_name"] for number in range(1, 5)] == [
        "little_j5", "little_j4", "little_j3", "little_j2"
    ]
    assert [config["channels"][f"axis.wrist{number}"]["joint_name"] for number in range(1, 5)] == [
        "wrist_j1", "wrist_j2", "wrist_j3", "wrist_j4"
    ]
    mapping = mapping_factory().create(config)
    try:
        axes = {axis: float(index) for index, axis in enumerate(CHANNELS, start=1)}
        frame = DeviceFrame("capture.glove", 1, 1, 1, True, 1.0, axes)
        observation = ObservationView("run.tip-order", 1, 0, 0.0, 1, 1, "obs.tip-order", {})
        batch = mapping.map_frame(frame, observation)
        assert batch is not None
        # USD retains wrist, thumb, index, middle, ring, little in palm-to-tip order.
        observed_degrees = (25, 26, 27, 28, 5, 4, 3, 2, 1, 10, 9, 8, 7, 6, 15, 14, 13, 12, 11, 20, 19, 18, 17, 16)
        expected = (*map(math.radians, observed_degrees), 0.25, *map(math.radians, (24, 23, 22, 21)))
        assert batch.intents[0].frames[0].values == pytest.approx(expected)
        assert batch.intents[0].frames[1].values == pytest.approx(expected)
        assert config["joint_names"] == joint_names
    finally:
        mapping.close()


def test_prepare_rejects_unconfirmed_template_without_output(source_usd: Path, tmp_path: Path) -> None:
    calibration = calibration_template(source_usd, tmp_path / "template.json")
    output = tmp_path / "display"
    with pytest.raises(ValueError, match="confirmed=true"):
        prepare(source_usd, calibration, "/dev/ttySynthetic", 115_200, output)
    assert not output.exists()


@pytest.mark.parametrize("bad_field", ("zero", "sign", "model_zero", "limit", "source", "confirmed", "joint_order"))
def test_prepare_rejects_invalid_calibration_before_writing(source_usd: Path, tmp_path: Path, bad_field: str) -> None:
    calibration, valid = _confirmed_calibration(source_usd, tmp_path)
    raw = copy.deepcopy(valid)
    first_axis = next(iter(raw["mapping"]["channels"]))
    if bad_field == "zero":
        raw["sensor_zero_degrees"][0] = None
    elif bad_field == "sign":
        raw["mapping"]["channels"][first_axis]["sign"] = 0
    elif bad_field == "model_zero":
        raw["mapping"]["channels"][first_axis]["model_zero_rad"] = 2.0
    elif bad_field == "limit":
        del raw["mapping"]["limits_rad"][raw["mapping"]["joint_names"][0]]
    elif bad_field == "source":
        raw["source_sha256"] = "0" * 64
    elif bad_field == "confirmed":
        raw["confirmed"] = 1
    else:
        raw["mapping"]["joint_names"].reverse()
    calibration.write_text(json.dumps(raw), encoding="utf-8")
    output = tmp_path / "display"
    with pytest.raises(ValueError):
        prepare(source_usd, calibration, "/dev/ttySynthetic", 115_200, output)
    assert not output.exists()


def test_prepare_retains_structure_and_source_and_authors_display_estimates(source_usd: Path, tmp_path: Path) -> None:
    calibration, raw = _confirmed_calibration(source_usd, tmp_path)
    before = _sha256(source_usd)
    output = prepare(source_usd, calibration, "/dev/ttySynthetic", 115_200, tmp_path / "display")
    model_path = output / "assets" / "capture_glove_visual.usdc"
    stage = Usd.Stage.Open(str(model_path))
    joints = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.RevoluteJoint)]
    bodies = [prim for prim in stage.Traverse() if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
    assert len(joints) == 29
    assert len(bodies) == 30
    assert not stage.GetRootLayer().GetExternalReferences()
    anchor = UsdPhysics.FixedJoint(stage.GetPrimAtPath("/capture_glove/Physics/world_anchor"))
    assert anchor.GetPrim().HasAPI(UsdPhysics.ArticulationRootAPI)
    assert tuple(map(str, anchor.GetBody0Rel().GetTargets())) == ("/capture_glove",)
    assert tuple(map(str, anchor.GetBody1Rel().GetTargets())) == ("/capture_glove/Geometry/base_link",)
    for prim in bodies:
        assert prim.GetAttribute("physxRigidBody:disableGravity").Get() is True
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            assert UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False
    for prim in joints:
        joint = UsdPhysics.RevoluteJoint(prim)
        assert not prim.HasAttribute("physxJoint:maxJointVelocity")
        assert prim.GetAttribute("calibration:limitsStatus").Get() == "configured_visualization_range"
        assert joint.GetLowerLimitAttr().Get() == pytest.approx(-math.degrees(1.0))
        assert joint.GetUpperLimitAttr().Get() == pytest.approx(math.degrees(1.0))
        drive = UsdPhysics.DriveAPI(prim, "angular")
        assert drive.GetTypeAttr().Get() == "acceleration"
        assert drive.GetStiffnessAttr().Get() == 400.0
        assert drive.GetDampingAttr().Get() == 40.0
        assert drive.GetMaxForceAttr().Get() == 1_000_000.0
        initial = 0.2 if prim.GetName() == "little_j1" else 0.1
        assert drive.GetTargetPositionAttr().Get() == pytest.approx(math.degrees(initial))
    data = stage.GetRootLayer().customLayerData["captureGloveDisplay"]
    assert data["visualOnly"] is True
    assert data["nativeTrackingValidated"] is False
    assert data["sourceSha256"] == before
    robot_path = output / "components" / "glove.yaml"
    robot = json.loads(robot_path.read_text(encoding="utf-8"))
    assert robot["semantics"]["joints"] == raw["mapping"]["joint_names"]
    assert robot["semantics"]["groups"]["glove"] == raw["mapping"]["joint_names"]
    assert set(robot["semantics"]["joint_units"].values()) == {"rad"}
    resource = robot["variants"]["isaaclab"]["resources"]["model"]
    assert resource["uri"] == "../assets/capture_glove_visual.usdc"
    assert resource["sha256"] == _sha256(model_path)
    index = json.loads((output / "components" / "index.yaml").read_text(encoding="utf-8"))
    assert index["components"][robot["id"]]["releases"][robot["version"]]["sha256"] == _sha256(robot_path)
    project = json.loads((output / ".fastsim" / "project.yaml").read_text(encoding="utf-8"))
    assert project["installed_packages"] is False
    assert project["registries"][0]["path"] == "components/index.yaml"
    assert len(project["registries"]) == 3
    assert {(output / entry["path"]).resolve() for entry in project["registries"][1:]} == {
        component_index().resolve(),
        teleop_component_index().resolve(),
    }
    assert {(output / path).resolve() for path in project["trusted_roots"]} == {
        component_index().resolve().parent,
        teleop_component_index().resolve().parent,
    }
    assert all(not Path(entry["path"]).is_absolute() for entry in project["registries"])
    run = json.loads((output / "run.yaml").read_text(encoding="utf-8"))
    assert run["backend"] == "isaaclab"
    assert run["runtime"] == {"launch_profile": "visible", "physics_hz": 120, "control_hz": 60}
    assert run["scenario"]["scene"]["robots"]["glove"]["pose"] == {
        "xyz_m": [0.0, 0.0, 0.3],
        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
    }
    operator = run["plugins"]["operator"]
    assert operator["bindings"] == {"robot": "glove"}
    assert operator["config"]["deadman"]["neutral_epsilon"] == 0.5
    assert operator["config"]["observations"]["channels"] == {"joints": "robot.joint_position"}
    assert operator["config"]["device"]["config"]["enable_file"] == str(output / "enable")
    assert operator["config"]["device"]["config"]["max_output_hz"] == 20.0
    assert (output / "enable").read_text(encoding="ascii") == "released\n"
    assert all(str(source_usd) not in path.read_text() for path in output.rglob("*.yaml"))
    assert _sha256(source_usd) == before
    source = Usd.Stage.Open(str(source_usd))
    source_joint = source.GetPrimAtPath("/capture_glove/Physics/wrist_j1")
    assert source_joint.GetAttribute("physxJoint:maxJointVelocity").Get() == pytest.approx(math.degrees(2.0))
    assert source_joint.GetAttribute("calibration:limitsStatus").Get() == "provisional_plus_minus_30_degrees"
    assert (
        source.GetPrimAtPath("/capture_glove/Geometry/base_link").GetAttribute("physxRigidBody:disableGravity").Get()
        is False
    )


def test_prepared_run_compiles_into_grantable_teleop_control_scope(source_usd: Path, tmp_path: Path) -> None:
    calibration, _ = _confirmed_calibration(source_usd, tmp_path)
    output = prepare(source_usd, calibration, "/dev/ttySynthetic", 115_200, tmp_path / "display")
    run_path = output / "run.yaml"
    plan = load_project(run_path).compiler().compile_file(run_path).execution_plan
    policy = ControlPolicyFactory(plan).for_plugin("operator")
    assert policy.principal_id == "plugin:operator"
    assert tuple(str(resource) for resource in policy.allowed_resources) == ("robots.glove:glove",)
    assert policy.observation_channels == ("robot.joint_position",)


def test_prepare_refuses_existing_output_without_changing_it(source_usd: Path, tmp_path: Path) -> None:
    calibration, _ = _confirmed_calibration(source_usd, tmp_path)
    output = tmp_path / "existing"
    output.mkdir()
    marker = output / "keep.txt"
    marker.write_text("keep", encoding="ascii")
    with pytest.raises(FileExistsError, match="overwriting"):
        prepare(source_usd, calibration, "/dev/ttySynthetic", 115_200, output)
    assert marker.read_text(encoding="ascii") == "keep"
    assert tuple(output.iterdir()) == (marker,)


def test_template_refuses_existing_file(source_usd: Path, tmp_path: Path) -> None:
    output = tmp_path / "keep.json"
    output.write_text("keep", encoding="ascii")
    with pytest.raises(FileExistsError):
        calibration_template(source_usd, output)
    assert output.read_text(encoding="ascii") == "keep"


def test_external_asset_reference_is_not_misrepresented_as_self_contained(source_usd: Path, tmp_path: Path) -> None:
    stage = Usd.Stage.Open(str(source_usd))
    stage.GetDefaultPrim().CreateAttribute("test:texture", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("external.png"))
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError, match="external asset reference"):
        calibration_template(source_usd, tmp_path / "template.json")


@pytest.mark.parametrize("invalid", ("animation", "disabled_body", "disabled_joint", "disabled_anchor", "unit", "axis"))
def test_static_source_contract_rejects_animation_disabled_physics_and_wrong_units(
    source_usd: Path, tmp_path: Path, invalid: str
) -> None:
    stage = Usd.Stage.Open(str(source_usd))
    if invalid == "animation":
        body = UsdGeom.Xform(stage.GetPrimAtPath("/capture_glove/Geometry/base_link"))
        body.AddTranslateOp().Set((0.0, 0.0, 0.0), 1.0)
    elif invalid == "disabled_body":
        UsdPhysics.RigidBodyAPI(stage.GetPrimAtPath("/capture_glove/Geometry/base_link")).CreateRigidBodyEnabledAttr(
            False
        )
    elif invalid == "disabled_joint":
        UsdPhysics.Joint(stage.GetPrimAtPath("/capture_glove/Physics/wrist_j1")).CreateJointEnabledAttr(False)
    elif invalid == "disabled_anchor":
        UsdPhysics.Joint(stage.GetPrimAtPath("/capture_glove/Physics/world_anchor")).CreateJointEnabledAttr(False)
    elif invalid == "unit":
        UsdGeom.SetStageMetersPerUnit(stage, 0.01)
    else:
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.y)
    stage.GetRootLayer().Save()
    with pytest.raises(ValueError):
        calibration_template(source_usd, tmp_path / "template.json")


def test_cli_template_and_prepare_use_explicit_arguments(source_usd: Path, tmp_path: Path) -> None:
    calibration = tmp_path / "template.json"
    assert main(["template", "--usd", str(source_usd), "--output", str(calibration)]) == 0
    with pytest.raises(ValueError, match="confirmed=true"):
        main(
            [
                "prepare",
                "--usd",
                str(source_usd),
                "--calibration",
                str(calibration),
                "--port",
                "/dev/ttySynthetic",
                "--baud-rate",
                "115200",
                "--output",
                str(tmp_path / "display"),
            ]
        )
