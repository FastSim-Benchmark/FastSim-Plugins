"""Native source semantics resolve a real static link, its scale and byte trail."""

import hashlib
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation.native_binding import semantic_inputs


def fixture(tmp_path, monkeypatch, *, scale=(1.2, 1.2, 1.2), animated=False):
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics

    path = tmp_path/"model.usda"
    stage = Usd.Stage.CreateNew(str(path))
    root = UsdGeom.Xform.Define(stage, "/Asset")
    stage.SetDefaultPrim(root.GetPrim())
    body = UsdGeom.Xform.Define(stage, "/Asset/Body")
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    translation = body.AddTranslateOp()
    translation.Set((.2, .3, .4))
    if animated:
        translation.Set((.3, .3, .4), 1)
    moving = UsdGeom.Xform.Define(stage, "/Asset/Moving")
    UsdPhysics.RigidBodyAPI.Apply(moving.GetPrim())
    joint = UsdPhysics.PrismaticJoint.Define(stage, "/Asset/Moving/Joint")
    joint.CreateBody0Rel().SetTargets([Sdf.Path("/Asset/Body")])
    joint.CreateBody1Rel().SetTargets([Sdf.Path("/Asset/Moving")])
    stage.GetRootLayer().Save()
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    selected = SimpleNamespace(
        variant_name="isaaclab", resource_source=str(tmp_path/"component.yaml"),
        manifest=SimpleNamespace(semantics=dict(links=["Body", "Moving"]), digest="a"*64,
            variants=dict(isaaclab=dict(resources=dict(model=dict(uri="model.usda", sha256=digest))))),
    )

    def resolve(uri, *, base_dir, expected_sha256):
        assert uri == "model.usda" and base_dir == tmp_path and expected_sha256 == digest
        return SimpleNamespace(local_path=path)

    context = SimpleNamespace(registry=SimpleNamespace(resolve=lambda *_: selected),
                              resolver=SimpleNamespace(resolve=resolve))
    monkeypatch.setattr("fastsim.config.load_project", lambda *args, **kwargs: context)
    raw = dict(backend="isaaclab", scenario=dict(scene=dict(articulations=dict(machine=dict(
        use="articulation://arbitrary/machine@1.0.0", scale=list(scale),
        pose=dict(xyz_m=[10, 20, 30], quat_xyzw=[0, 0, 2**-.5, 2**-.5]),
    )))))
    _, read_goal, _ = semantic_inputs(raw, tmp_path/"project.yaml", {}, source_path=tmp_path/"run.yaml")
    return read_goal, digest


def test_real_usd_static_body_offset_is_scaled_once_then_rotated_by_source_entity(tmp_path, monkeypatch):
    read_goal, digest = fixture(tmp_path, monkeypatch)
    result = read_goal.read_static_frame("articulations.machine", "Body")
    assert result["pose_world"]["xyz_m"] == pytest.approx([9.64, 20.24, 30.48])
    assert result["pose_world"]["quat_xyzw"] == pytest.approx([0, 0, 2**-.5, 2**-.5])
    assert result["source_entity_scale"] == [1.2]*3 and result["model_sha256"] == digest
    assert result["composed_layers"] == [dict(uri=str(tmp_path/"model.usda"), sha256=digest)]
    assert result["live_physical_evidence"] is False
    assert read_goal.read_static_frame("articulations.machine", "Body") == result


def test_movable_joint_child_is_not_reported_as_static_default_pose(tmp_path, monkeypatch):
    read_goal, _ = fixture(tmp_path, monkeypatch)
    with pytest.raises(ValueError, match="movable articulation link"):
        read_goal.read_static_frame("articulations.machine", "Moving")


def test_source_frame_rejects_animated_body_transform(tmp_path, monkeypatch):
    read_goal, _ = fixture(tmp_path, monkeypatch, animated=True)
    with pytest.raises(ValueError, match="time-varying"):
        read_goal.read_static_frame("articulations.machine", "Body")


def test_source_frame_rejects_nonuniform_entity_scale(tmp_path, monkeypatch):
    read_goal, _ = fixture(tmp_path, monkeypatch, scale=(1, 2, 1))
    with pytest.raises(ValueError, match="uniform entity scale"):
        read_goal.read_static_frame("articulations.machine", "Body")


def test_source_frame_rejects_undeclared_link_without_root_fallback(tmp_path, monkeypatch):
    read_goal, _ = fixture(tmp_path, monkeypatch)
    with pytest.raises(ValueError, match="declared component link"):
        read_goal.read_static_frame("articulations.machine", "Missing")
