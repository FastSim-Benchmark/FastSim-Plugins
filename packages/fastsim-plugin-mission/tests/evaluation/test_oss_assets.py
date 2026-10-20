import copy
import hashlib
import io
import json
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.evaluation.asset_catalog import AssetCatalog
from fastsim_plugin_mission.evaluation.asset_dependencies import Dependencies
from fastsim_plugin_mission.evaluation.asset_prepare import discover, prepare_assets
from fastsim_plugin_mission.evaluation.batch_config import load_config, resolve_artifact
from fastsim_plugin_mission.evaluation.oss import OSSAccessError, download
from fastsim_plugin_mission.evaluation.production import model_run
from fastsim_plugin_mission.evaluation.project import create_project
from fastsim_plugin_mission.evaluation.runtime_requirements import check_model_runtime


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Store:
    def __init__(self):
        self.objects = {}
        self.reads = []

    def add(self, path, data, namespace="release"):
        key = "store/.objects/" + namespace + "/" + digest(data) + "/" + path
        self.objects[key] = data
        return key

    def get_paginator(self, name):
        assert name == "list_objects_v2"
        return self

    def paginate(self, *, Bucket, Prefix):
        assert Bucket == "bucket"
        yield dict(Contents=[dict(Key=k, Size=len(v), ETag='"' + digest(v) + '"')
                             for k, v in sorted(self.objects.items()) if k.startswith(Prefix)])

    def get_object(self, *, Bucket, Key, IfMatch=None):
        assert Bucket == "bucket"
        data = self.objects[Key]
        assert IfMatch is None or IfMatch == '"' + digest(data) + '"'
        self.reads.append(Key)
        return dict(Body=io.BytesIO(data), ContentLength=len(data), ETag='"' + digest(data) + '"')


def settings(tmp_path, **extra):
    return dict(root_uri="s3://bucket/store/", cache_directory=str(tmp_path / "cache"),
                require_sha256=True, **extra)


def catalog(tmp_path, store, **extra):
    return AssetCatalog(settings(tmp_path, **extra), source_uri="s3://bucket/store/.objects/release/" +
                        "a" * 64 + "/run.yaml", base=tmp_path, client=store)


def test_pinned_hash_wins_and_unpinned_conflicts_are_rejected(tmp_path):
    store = Store()
    store.add("mesh.bin", b"old")
    store.add("mesh.bin", b"new")
    assets = catalog(tmp_path, store)
    with pytest.raises(ValueError, match="Ambiguous"):
        assets.stage("mesh.bin", tmp_path / "assets")
    path = assets.stage("mesh.bin", tmp_path / "assets", digest=digest(b"new"))
    assert path.read_bytes() == b"new"


def test_asset_transfers_verify_hash_before_replacing_existing_file(tmp_path):
    store = Store()
    key = store.add("mesh.bin", b"wrong")
    path = tmp_path / "existing.bin"
    path.write_bytes(b"preserve")
    with pytest.raises(ValueError, match="SHA256"):
        download(store, "s3://bucket/" + key, path, expected_sha256=digest(b"expected"))
    assert path.read_bytes() == b"preserve"
    assert not list(tmp_path.glob("*.part"))


def test_content_addressed_source_cache_must_match_uri_hash(tmp_path):
    path = tmp_path / "source.yaml"
    path.write_bytes(b"actual source")
    uri = "s3://bucket/store/.objects/release/" + "a" * 64 + "/run.yaml"
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        resolve_artifact(dict(uri=uri, local=str(path)), tmp_path, tmp_path / "cache")


def test_offline_cache_rechecks_bytes_and_never_calls_store(tmp_path):
    store = Store()
    store.add("model.bin", b"verified")
    assets = catalog(tmp_path, store)
    assets.stage("model.bin", tmp_path / "first")
    reads = list(store.reads)
    offline = catalog(tmp_path, store, offline=True)
    assert offline.stage("model.bin", tmp_path / "second").read_bytes() == b"verified"
    assert store.reads == reads
    (assets.cache / "blobs" / digest(b"verified")).write_bytes(b"corrupted")
    with pytest.raises(ValueError, match="missing or corrupt"):
        offline.stage("model.bin", tmp_path / "third")


def test_asset_manifest_prevents_out_of_root_fetch(tmp_path):
    store = Store()
    manifest = json.dumps(dict(schema="fastsim-asset-manifest/1", files=[dict(
        path="a.usda", uri="s3://other-bucket/private", sha256="a" * 64)])).encode()
    key = store.add("release.json", manifest)
    with pytest.raises(ValueError, match="outside"):
        catalog(tmp_path, store, manifest=dict(uri="s3://bucket/" + key, sha256=digest(manifest)))


def test_asset_manifest_pins_plain_directory_without_listing(tmp_path):
    store = Store()
    store.objects["store/models/plain.bin"] = b"plain"
    manifest = json.dumps(dict(schema="fastsim-asset-manifest/1", files=[dict(
        path="models/plain.bin", uri="s3://bucket/store/models/plain.bin", sha256=digest(b"plain"), bytes=5)])).encode()
    store.objects["store/manifest.json"] = manifest
    store.get_paginator = lambda _: pytest.fail("Manifest mode must not require ListBucket")
    assets = catalog(tmp_path, store, manifest=dict(uri="s3://bucket/store/manifest.json", sha256=digest(manifest)))
    assert assets.stage("models/plain.bin", tmp_path / "assets").read_bytes() == b"plain"


def test_explicit_plain_registry_manifest_pin_is_used_without_mutating_inventory(tmp_path):
    store = Store()
    data = b"schema: fastsim-component/1\nid: sensor://example/head\nversion: 1.0.0\n"
    store.objects["store/cameras/head.yaml"] = data
    assets = catalog(tmp_path, store, registry_indexes=[dict(path="cameras/head.yaml", sha256=digest(data))])
    assert assets.records[0]["sha256"] is None
    found = discover(assets, {"sensor://example/head@1.0.0"})
    row, pin = found[("sensor://example/head", "1.0.0")]
    assert pin == digest(data) and row["sha256"] == digest(data)
    assert row is not assets.records[0] and assets.records[0]["sha256"] is None
    assert store.reads == ["store/cameras/head.yaml"]


def test_wrong_explicit_plain_registry_pin_is_rejected_during_read(tmp_path):
    store = Store()
    store.objects["store/components/camera.yaml"] = b"schema: fastsim-component/1\nid: sensor://example/head\nversion: 1.0.0\n"
    assets = catalog(tmp_path, store, registry_indexes=[dict(path="components/camera.yaml", sha256="0" * 64)])
    with pytest.raises(ValueError, match="SHA256 mismatch"):
        discover(assets, {"sensor://example/head@1.0.0"})
    assert assets.records[0]["sha256"] is None


def test_explicit_plain_index_pin_survives_through_component_discovery(tmp_path):
    store = Store()
    component = b"schema: fastsim-component/1\nid: sensor://example/head\nversion: 1.0.0\n"
    index = yaml.safe_dump(dict(schema="fastsim-registry-index/1", components={
        "sensor://example/head": dict(releases={"1.0.0": dict(manifest="head.yaml", sha256=digest(component))})
    })).encode()
    store.objects.update({"store/cameras/index.yaml": index, "store/cameras/head.yaml": component})
    assets = catalog(tmp_path, store, registry_indexes=[dict(path="cameras/index.yaml", sha256=digest(index))])
    found = discover(assets, {"sensor://example/head@1.0.0"})
    assert found[("sensor://example/head", "1.0.0")][1] == digest(component)
    assert all(row["sha256"] is None for row in assets.records)


@pytest.mark.parametrize("path", ["../escape", "/absolute", "a/../../escape", "a\\escape"])
def test_logical_paths_cannot_escape_worker_cache(tmp_path, path):
    assets = catalog(tmp_path, Store())
    with pytest.raises(ValueError, match="path"):
        assets.stage(path, tmp_path / "assets")


def test_recursive_usd_dependencies_include_binary_layers_and_textures(tmp_path):
    sdf = pytest.importorskip("pxr.Sdf")
    layer = sdf.Layer.CreateNew(str(tmp_path / "child.usdc"))
    layer.ImportFromString('#usda 1.0\ndef Xform "Child" {}\n')
    layer.Save()
    store = Store()
    store.add("models/root.usda", b'#usda 1.0\n(subLayers = [@child.usdc@])\ndef Scope "M" {\n asset tex = @../textures/albedo.png@\n}\n')
    store.add("models/child.usdc", (tmp_path / "child.usdc").read_bytes())
    store.add("textures/albedo.png", b"texture")
    assets = catalog(tmp_path, store)
    root = tmp_path / "assets"
    path = assets.stage("models/root.usda", root)
    Dependencies(assets, root).walk(path)
    assert (root / "models/child.usdc").read_bytes().startswith(b"PXR-USDC")
    assert (root / "textures/albedo.png").read_bytes() == b"texture"
    assert {r["path"] for r in assets.receipts.values()} == {
        "models/root.usda", "models/child.usdc", "textures/albedo.png"}


def test_usd_children_follow_the_pinned_parent_release_namespace(tmp_path):
    pytest.importorskip("pxr.Sdf")
    store = Store()
    model = b'#usda 1.0\ndef Scope "M" {\n asset tex = @tex.png@\n}\n'
    store.add("models/root.usda", model, namespace="shared-release")
    store.add("models/tex.png", b"correct-parent-release", namespace="shared-release")
    store.add("models/tex.png", b"wrong-source-release", namespace="release")
    assets = catalog(tmp_path, store)
    root = tmp_path / "assets"
    path = assets.stage("models/root.usda", root, digest=digest(model))
    Dependencies(assets, root).walk(path)
    assert (root / "models/tex.png").read_bytes() == b"correct-parent-release"


def semantic_source():
    actions = [
        dict(type="navigate", robot="unit", solver_profile="nav", position=[1, 2], yaw=0),
        dict(type="pick", robot="unit", ee="tool", pose=dict(pose=dict(
            object="payload", data="asset://expert/not-required.json"))),
        dict(type="navigate", robot="unit", solver_profile="nav", position=[4, 5], yaw=0),
        dict(type="move", robot="unit", ee="tool", pose=dict(name="target",
            trans=[dict(from_object="payload", to_link="tool")],
            pose=dict(frame="world", data="asset://goals/place.json"))),
        dict(type="custom", robot="unit", motions=[dict(kind="physical_attachment", operation="detach", object="payload"),
                                                  dict(kind="joints", joints={"finger": 0})]),
    ]
    task = dict(entry="n0")
    for n, action in enumerate(actions):
        task["n" + str(n)] = dict(kind="action", action=action)
        if n < len(actions) - 1:
            task["n" + str(n)]["next"] = dict(success=["n" + str(n + 1)])
    return dict(schema="fastsim/2", backend="isaaclab", scenario=dict(scene=dict(
        environment=dict(use="scene://fixture/room@1.0.0"), robots=dict(unit=dict(use="robot://fixture/unit@1.0.0")),
        objects=dict(payload=dict(use="object://fixture/item@1.0.0"))), behavior=dict(task=task)),
        plugins=dict(mission=dict(use="plugin://fastsim/mission", config=dict(
            planner="asset://expert/unused-solver.yaml"))))


def fixture_store():
    store = Store()
    model = b'#usda 1.0\ndef Xform "Model" {}\n'
    store.add("models/model.usda", model)
    semantics = dict(planning_frames=dict(entries={"tool": dict(owner_link="physical_tool")}),
                     groups={"travel": ["one", "two", "heading"]}, embedded_base_joints=dict(group="travel"),
                     joint_units={"one": "m", "two": "m", "heading": "rad"})
    components = {}
    for kind, name in [("scene", "room"), ("robot", "unit"), ("object", "item")]:
        doc = dict(schema="fastsim-component/1", id=kind + "://fixture/" + name, version="1.0.0", kind=kind,
                   variants=dict(isaaclab=dict(resources=dict(model=dict(uri="../../models/model.usda", sha256=digest(model))))))
        if kind == "robot":
            doc["semantics"] = semantics
        data = yaml.safe_dump(doc).encode()
        path = "components/" + kind + "/" + name + ".yaml"
        store.add(path, data)
        components[doc["id"]] = dict(stable="1.0.0", releases={"1.0.0": dict(manifest=path, sha256=digest(data))})
    store.add("index.yaml", yaml.safe_dump(dict(schema="fastsim-registry-index/1", components=components)).encode())
    store.add("goals/place.json", json.dumps([dict(position=[4, 5, 1], quaternion=[1, 0, 0, 0])]).encode())
    return store


def test_prepare_builds_exact_registry_semantics_and_runtime_without_expert_assets(tmp_path):
    store = fixture_store()
    source = semantic_source()
    source["scenario"]["scene"]["environment"]["params"] = dict(config_uri="asset://shared/runtime.json")
    store.add("shared/runtime.json", b"{}")
    original = copy.deepcopy(source)
    config = dict(config_path=str(tmp_path / "batch.yaml"), asset_source=settings(tmp_path),
                  scoring=dict(grasp_overrides=dict(position_tolerance_m=.003)))
    reference = dict(uri="s3://bucket/store/.objects/release/" + "a" * 64 + "/run.yaml", sha256="a" * 64)
    result = prepare_assets(source, reference, config, dict(id="one", duration_s=300), client=store)
    receipt = json.loads(Path(result["asset_preparation"]).read_text())
    assert receipt["status"] == "ready" and len(receipt["components"]) == 3
    assert set(result["robot_manifests"]) == {"robots.unit"}
    assert Path(result["project"]).is_file()
    assert (Path(result["asset_root"]) / "goals/place.json").is_file()
    assert (Path(result["asset_root"]) / "shared/runtime.json").read_bytes() == b"{}"
    assert not any("expert" in uri for uri in store.reads)
    run = model_run(source, dict(asset_root=result["asset_root"], model_plugin=dict(use="plugin://fastsim/model")), tmp_path / "run.yaml")
    actual = yaml.safe_load(run.read_text())
    assert actual["scenario"]["behavior"] == {} and "mission" not in actual["plugins"]
    assert source == original
    receipt_bytes = Path(result["asset_preparation"]).read_bytes()
    prepare_assets(source, reference, config, dict(id="one", duration_s=300), client=store)
    assert Path(result["asset_preparation"]).read_bytes() == receipt_bytes


def test_missing_component_definition_is_not_invented(tmp_path):
    store = fixture_store()
    source = semantic_source()
    source["scenario"]["scene"]["objects"]["payload"]["use"] = "object://fixture/missing@1.0.0"
    config = dict(config_path=str(tmp_path / "batch.yaml"), asset_source=settings(tmp_path))
    with pytest.raises(ValueError, match="no exact component"):
        prepare_assets(source, dict(uri="s3://bucket/run.yaml", sha256="a" * 64), config,
                       dict(id="one", duration_s=300), client=store)


def test_same_source_with_different_runtime_assets_keeps_independent_projects(tmp_path):
    store = fixture_store()
    store.add("extra/a.json", b"{}")
    store.add("extra/b.json", b'{"extra": true}')
    source = semantic_source()
    reference = dict(uri="s3://bucket/run.yaml", sha256="a" * 64)
    cfg = dict(config_path=str(tmp_path / "batch.yaml"), asset_source=settings(tmp_path),
               model_plugin=dict(config=dict(metadata="asset://extra/a.json")))
    first = prepare_assets(source, reference, cfg, dict(id="one", duration_s=300), client=store)
    project_bytes = Path(first["project"]).read_bytes()
    cfg["model_plugin"]["config"]["metadata"] = "asset://extra/b.json"
    second = prepare_assets(source, reference, cfg, dict(id="one", duration_s=300), client=store)
    assert first["asset_root"] != second["asset_root"]
    assert Path(first["project"]).read_bytes() == project_bytes
    assert (Path(first["asset_root"]) / "extra/a.json").is_file()
    assert (Path(second["asset_root"]) / "extra/b.json").is_file()


def test_oss_auth_failure_is_sanitized_and_does_not_create_a_fake_asset(tmp_path):
    class Denied:
        def get_object(self, **kwargs):
            error = RuntimeError("DO-NOT-LEAK-CREDENTIAL")
            error.response = dict(Error=dict(Code="AccessDenied"), ResponseMetadata=dict(HTTPStatusCode=403))
            raise error

    with pytest.raises(OSSAccessError, match="GetObject/ListBucket") as error:
        download(Denied(), "s3://bucket/store/a", tmp_path / "a")
    assert "DO-NOT-LEAK" not in str(error.value)
    assert not (tmp_path / "a").exists()


def test_batch_can_use_oss_assets_without_machine_local_project(tmp_path):
    path = tmp_path / "batch.yaml"
    path.write_text(yaml.safe_dump(dict(schema="fastsim-evaluation-batch/1", output_directory="results",
                                      asset_source=settings(tmp_path), episodes=[dict(id="one", source_yaml="source.yaml")])) )
    cfg = load_config(path)
    assert "project" not in cfg and cfg["episodes"][0]["duration_s"] == 300
    assert cfg["scoring"]["grasp_overrides"]["position_tolerance_m"] == .003


def test_model_deployment_is_staged_and_fingerprinted_without_hidden_overrides(tmp_path):
    model = tmp_path / "model.yaml"
    model.write_text(yaml.safe_dump(dict(schema="fastsim-model-evaluation-deployment/1",
                                        model_plugin=dict(use="plugin://fastsim/model@0.2.11"),
                                        cameras=dict(front="sensors.front.camera.rgb"))))
    batch = dict(schema="fastsim-evaluation-batch/1", output_directory="results", asset_source=settings(tmp_path),
                 model_deployment=dict(uri="model.yaml", sha256=digest(model.read_bytes())),
                 episodes=[dict(id="one", source_yaml="source.yaml")])
    path = tmp_path / "batch.yaml"
    path.write_text(yaml.safe_dump(batch))
    loaded = load_config(path)
    assert loaded["model_plugin"]["use"] == "plugin://fastsim/model@0.2.11"
    assert loaded["model_provenance"]["deployment"]["sha256"] == digest(model.read_bytes())
    batch["model_plugin"] = dict(use="plugin://different/model")
    path.write_text(yaml.safe_dump(batch))
    with pytest.raises(ValueError, match="Conflicting"):
        load_config(path)


def test_model_runtime_does_not_silently_downgrade_stock_host(monkeypatch):
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.runtime_requirements.metadata.version", lambda _: "0.2.9")
    config = dict(plugins=dict(model=dict(use="plugin://fastsim/model@0.2.9", config=dict(
        policy=dict(use="model-adapter://fastsim/configured-sdk@0.1.0")))))
    with pytest.raises(ValueError, match="Stock 0.2.9"):
        check_model_runtime(config)
    config["plugins"]["model"]["config"]["policy"]["use"] = "model-adapter://provider/static-contract@1.0.0"
    check_model_runtime(config)


def test_prepare_project_supports_explicit_providers_without_mandatory_bridge(tmp_path, monkeypatch):
    package = tmp_path / "mission"
    (package / "catalog").mkdir(parents=True)
    (package / "catalog/index.yaml").write_text("schema: fastsim-registry-index/1\ncomponents: {}\n")
    assets = tmp_path / "assets"
    assets.mkdir()
    index = assets / "index.yaml"
    index.write_text("schema: fastsim-registry-index/1\ncomponents: {}\n")
    def files(module):
        if module in {"fastsim_plugin_mission", "provider_model"}:
            return package
        raise ModuleNotFoundError(module)
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.project.resources.files", files)
    project = create_project(tmp_path / "project.yaml", assets, [index], component_modules=["provider_model"])
    doc = yaml.safe_load(project.read_text())
    assert doc["installed_packages"] is False
    assert [row["name"] for row in doc["registries"]] == ["assets-0", "fastsim-plugin-mission", "provider-model"]


def test_freeze_requires_core_capability_not_only_package_version(monkeypatch):
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.runtime_requirements.metadata.version", lambda _: "0.2.11")
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.runtime_requirements.util.find_spec", lambda _: None)
    with pytest.raises(ValueError, match="physics.hold"):
        check_model_runtime(dict(plugins=dict(model=dict(use="plugin://fastsim/model", config=dict(
            scheduling=dict(pause_simulation_during_inference=True))))))
