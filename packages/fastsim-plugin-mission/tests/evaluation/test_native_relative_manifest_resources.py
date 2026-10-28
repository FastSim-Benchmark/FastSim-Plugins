"""Core's relative registry locator is distinct from the resolved manifest owner."""
from pathlib import Path

import numpy as np
import yaml

from fastsim.config import load_project
from fastsim_plugin_mission.evaluation.artifacts import sha256
from fastsim_plugin_mission.evaluation.fruit_geometry import compile_geometry_inputs
from fastsim_plugin_mission.evaluation.native_binding import semantic_inputs
from test_fruit_geometry import cube_mesh, walls


def fixture(tmp_path):
    from pxr import Usd, UsdGeom, UsdPhysics

    components = tmp_path / "production/components"
    components.mkdir(parents=True)
    def stage(name):
        value = Usd.Stage.CreateNew(str(components / (name + ".usda")))
        root = UsdGeom.Xform.Define(value, "/Asset")
        value.SetDefaultPrim(root.GetPrim())
        return value
    plate = stage("plate")
    inner = np.array([[-.045, -.045], [.045, -.045], [.045, .045], [-.045, .045]])
    triangles = walls(inner, .005, .1) + walls(inner/.9, 0, .1) + [
        [[-.05, -.05, .005], [.05, -.05, .005], [.05, .05, .005]],
        [[-.05, -.05, .005], [.05, .05, .005], [-.05, .05, .005]]]
    mesh = UsdGeom.Mesh.Define(plate, "/Asset/Collision")
    mesh.CreatePointsAttr(np.asarray(triangles).reshape(-1, 3).tolist())
    mesh.CreateFaceVertexCountsAttr([3]*len(triangles))
    mesh.CreateFaceVertexIndicesAttr(list(range(len(triangles)*3)))
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
    plate.GetRootLayer().Save()
    fruit = stage("fruit")
    cube_mesh(fruit, "/Asset/Collision", [-.01]*3, [.01]*3, "convexHull")
    fruit.GetRootLayer().Save()
    machine = stage("machine")
    body = UsdGeom.Xform.Define(machine, "/Asset/Body")
    body.AddTranslateOp().Set((.1, .2, .3))
    UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
    machine.GetRootLayer().Save()
    entries = {}
    for name, scheme in (("plate", "object"), ("fruit", "object"), ("machine", "articulation")):
        model = components / (name + ".usda")
        manifest = components / (name + ".yaml")
        identity = scheme + "://relative/" + name
        manifest.write_text(yaml.safe_dump(dict(schema="fastsim-component/1", id=identity, version="1.0.0",
            kind=scheme, semantics=dict(links=["Body"] if name == "machine" else []),
            variants={"isaaclab": {"resources": {"model": dict(uri=model.name, sha256=sha256(model))}}})))
        entries[identity] = dict(stable="1.0.0", releases={"1.0.0": dict(
            manifest="../production/components/" + manifest.name, sha256=sha256(manifest))})
    config = tmp_path / ".fastsim"
    config.mkdir()
    index = config / "source-assets.index.yaml"
    index.write_text(yaml.safe_dump(dict(schema="fastsim-registry-index/1", components=entries)))
    project = config / "project.yaml"
    project.write_text(yaml.safe_dump(dict(schema="fastsim-project/1", installed_packages=False,
        offline=True, registries=[dict(path=".fastsim/source-assets.index.yaml")], trusted_roots=[str(tmp_path)])))
    scene = dict(objects={n: dict(use="object://relative/" + n + "@1.0.0", scale=[1, 1, 1])
                          for n in ("plate", "fruit")}, articulations={"machine": dict(
        use="articulation://relative/machine@1.0.0", scale=[1, 1, 1],
        pose=dict(xyz_m=[1, 2, 3], quat_xyzw=[0, 0, 0, 1]))})
    source = dict(schema="fastsim/2", backend="isaaclab", scenario=dict(scene=scene))
    path = tmp_path / "isolated-input/sources/001.yaml"
    path.parent.mkdir(parents=True)
    path.write_text(yaml.safe_dump(source))
    return source, path, project, components


def test_real_core_relative_index_resolves_collision_models_at_their_manifest_directory(tmp_path):
    source, path, project, components = fixture(tmp_path)
    selected = load_project(path, project_file=project).registry.resolve("object://relative/plate@1.0.0", "isaaclab")
    assert not Path(selected.resource_source).is_absolute()
    assert Path(selected.manifest.source) == components / "plate.yaml"
    result = compile_geometry_inputs(source, project=project, source_path=path)
    assert result["plate"]["provenance"]["model_sha256"] == sha256(components / "plate.usda")
    assert result["fruits"]["objects.fruit"]["provenance"]["model_sha256"] == sha256(components / "fruit.usda")
    assert not (path.parent / "assets").exists()


def test_real_core_relative_index_static_link_uses_same_pinned_manifest_owner(tmp_path):
    source, path, project, components = fixture(tmp_path)
    _, read_goal, _ = semantic_inputs(source, project, {}, source_path=path)
    result = read_goal.read_static_frame("articulations.machine", "Body")
    assert result["pose_world"]["xyz_m"] == [1.1, 2.2, 3.3]
    assert result["model_sha256"] == sha256(components / "machine.usda")
