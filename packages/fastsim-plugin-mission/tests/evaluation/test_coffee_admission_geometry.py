"""Coffee admission derives geometry through the source Core registry and USD."""
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
import yaml

from fastsim_plugin_mission.evaluation import batch_config, coffee, native_binding
from fastsim_plugin_mission.evaluation.artifacts import sha256
from test_coffee_physical import atom
from test_fruit_geometry import walls


def setup_source(tmp_path, monkeypatch, *, explicit=False):
    from pxr import Usd, UsdGeom, UsdPhysics

    model = tmp_path / "open-vessel.usda"
    stage = Usd.Stage.CreateNew(str(model))
    root = UsdGeom.Xform.Define(stage, "/Vessel")
    stage.SetDefaultPrim(root.GetPrim())
    inner = np.array([[-.045, -.045], [.045, -.045], [.045, .045], [-.045, .045]])
    outer = inner / .9
    triangles = walls(inner, .005, .1) + walls(outer, 0, .1) + [
        [[-.05, -.05, .005], [.05, -.05, .005], [.05, .05, .005]],
        [[-.05, -.05, .005], [.05, .05, .005], [-.05, .05, .005]]]
    mesh = UsdGeom.Mesh.Define(stage, "/Vessel/Collision")
    mesh.CreatePointsAttr(np.asarray(triangles).reshape(-1, 3).tolist())
    mesh.CreateFaceVertexCountsAttr([3] * len(triangles))
    mesh.CreateFaceVertexIndicesAttr(list(range(3 * len(triangles))))
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("none")
    stage.GetRootLayer().Save()
    component = tmp_path / "vessel.yaml"
    component.write_text(yaml.safe_dump(dict(schema="fastsim-component/1", id="object://test/vessel",
        version="1.0.0", kind="object", semantics={}, variants=dict(isaaclab=dict(
            resources=dict(model=dict(uri=model.name, sha256=sha256(model))))))))
    index = tmp_path / "index.yaml"
    index.write_text(yaml.safe_dump(dict(schema="fastsim-registry-index/1", components={
        "object://test/vessel": dict(stable="1.0.0", releases={"1.0.0": dict(
            manifest=component.name, sha256=sha256(component))})})))
    project = tmp_path / "project.yaml"
    project.write_text(yaml.safe_dump(dict(schema="fastsim-project/1", installed_packages=False,
        offline=True, cache_dir=str(tmp_path / "compiler-cache"), trusted_roots=[str(tmp_path)],
        registries=[dict(name="fixture", path=str(index))])))
    a = atom()
    if not explicit:
        a.pop("cup_region")
    document = dict(schema="fastsim/2", name="source-derived-cup", backend="isaaclab", scenario=dict(
        scene=dict(objects=dict(cup=dict(use="object://test/vessel@1.0.0", scale=[1, 1, 1],
            pose=dict(xyz_m=[0, 0, 1], quat_xyzw=[0, 0, 0, 1])))),
        behavior=dict(task=dict(entry="source-action"))), evaluation=dict(semantic_tasks=[a]))
    source = tmp_path / "source.yaml"
    source.write_text(yaml.safe_dump(document))
    cfg = dict(project=str(project), config_path=str(tmp_path / "batch.yaml"), config_sha256="a" * 64,
        output_directory=str(tmp_path / "result"), model_plugin=dict(use="plugin://fastsim/model-paused"))
    captured = []

    def compile_spec(raw, **kwargs):
        prepared = deepcopy(raw["evaluation"]["semantic_tasks"])
        for value in prepared:
            coffee.validate_atom(value)
        captured.extend(prepared)
        return dict(atoms=prepared)

    monkeypatch.setattr(batch_config, "compile_spec", compile_spec)
    monkeypatch.setattr(native_binding, "bind_source", lambda run, config: (run, str(project), None))
    return source, cfg, captured, model


def test_missing_cup_region_reads_real_source_collision_and_keeps_source_bytes(tmp_path, monkeypatch):
    source, cfg, captured, model = setup_source(tmp_path, monkeypatch)
    before = source.read_bytes()
    result = batch_config.admit(dict(id="coffee", source_yaml=str(source), duration_s=60), cfg)
    value = captured[0]["cup_region"]
    assert value["entity_id"] == "objects.cup"
    assert value["provenance"]["component_reference"] == "object://test/vessel@1.0.0"
    assert value["provenance"]["model_sha256"] == sha256(model)
    assert len(value["provenance"]["collision_meshes"]) == 1
    assert value["rim_height_m"] == pytest.approx(.0975)
    assert result["specification"]["provenance"]["compiled_coffee_regions"] == [dict(
        atomic_id="coffee", object_entity_id="objects.cup", geometry_sha256=value["geometry_sha256"],
        source="core_bound_source_collision_geometry")]
    assert source.read_bytes() == before


def test_explicit_region_is_preserved_without_reading_or_replacing_geometry(tmp_path, monkeypatch):
    source, cfg, captured, _ = setup_source(tmp_path, monkeypatch, explicit=True)
    original = yaml.safe_load(source.read_text())["evaluation"]["semantic_tasks"][0]["cup_region"]
    monkeypatch.setattr(coffee, "compile_cup_region", lambda *a, **k: pytest.fail("explicit region was replaced"))
    result = batch_config.admit(dict(id="coffee", source_yaml=str(source), duration_s=60), cfg)
    assert captured[0]["cup_region"] == original
    assert "compiled_coffee_regions" not in result["specification"]["provenance"]


def test_absent_cup_identity_is_never_inferred_from_entity_names(tmp_path, monkeypatch):
    source, cfg, _, _ = setup_source(tmp_path, monkeypatch)
    document = yaml.safe_load(source.read_text())
    document["evaluation"]["semantic_tasks"][0].pop("object_entity_id")
    source.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError, match="explicit object_entity_id"):
        batch_config.admit(dict(id="coffee", source_yaml=str(source), duration_s=60), cfg)


def test_native_entry_compiles_real_cup_geometry_before_atomic_validation(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation import native_prepare
    source,cfg,_,_=setup_source(tmp_path,monkeypatch)
    before=source.read_bytes();captured=[]
    monkeypatch.setattr(native_prepare,'semantic_inputs',lambda *a,**k:({},None,[]))
    def compile_spec(raw,**kwargs):
        atoms=deepcopy(raw['evaluation']['semantic_tasks'])
        for a in atoms:coffee.validate_atom(a)
        captured.extend(atoms);return dict(atoms=atoms)
    monkeypatch.setattr(native_prepare,'compile_spec',compile_spec)
    output=tmp_path/'native.specification.json'
    native_prepare.prepare_specification(source,cfg['project'],output,sample_id='coffee',source_uri='s3://test/coffee.yaml',duration_s=60)
    assert captured[0]['cup_region']['provenance']['component_reference']=='object://test/vessel@1.0.0'
    assert source.read_bytes()==before


def test_slightly_tilted_source_cup_uses_closed_collision_section(tmp_path, monkeypatch):
    import math
    source,cfg,_,_=setup_source(tmp_path,monkeypatch)
    raw=yaml.safe_load(source.read_text());raw['scenario']['scene']['objects']['cup']['pose']['quat_xyzw']=[math.sin(.05),0,0,math.cos(.05)]
    source.write_text(yaml.safe_dump(raw))
    region=coffee.compile_cup_region(raw,project=cfg['project'],source_path=source,cup_entity_id='objects.cup')
    coffee.validate_cup_region(region)
    assert region['section_below_rim_m']>.0025
    assert region['provenance']['rim_section_search']=='highest_closed_gravity_aligned_collision_section'
