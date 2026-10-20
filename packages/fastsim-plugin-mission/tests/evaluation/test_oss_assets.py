"""Task/model artifact integrity, separate from FastSim simulation asset binding."""
import hashlib
import io

import pytest
import yaml

from fastsim_plugin_mission.evaluation.batch_config import load_config, resolve_artifact
from fastsim_plugin_mission.evaluation.oss import OSSAccessError, download
from fastsim_plugin_mission.evaluation.runtime_requirements import check_model_runtime


class Store:
    def get_object(self, **kwargs):
        return dict(Body=io.BytesIO(b"wrong"), ContentLength=5)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def test_asset_transfers_verify_hash_before_replacing_existing_file(tmp_path):
    store = Store()
    key = "store/model.bin"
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


def test_model_deployment_is_staged_and_fingerprinted_without_hidden_overrides(tmp_path):
    model = tmp_path / "model.yaml"
    model.write_text(yaml.safe_dump(dict(schema="fastsim-model-evaluation-deployment/1",
                                        model_plugin=dict(use="plugin://fastsim/model@0.2.11"),
                                        cameras=dict(front="sensors.front.camera.rgb"))))
    batch = dict(schema="fastsim-evaluation-batch/1", output_directory="results", project="native.project.yaml",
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


def test_freeze_requires_core_capability_not_only_package_version(monkeypatch):
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.runtime_requirements.metadata.version", lambda _: "0.2.11")
    monkeypatch.setattr("fastsim_plugin_mission.evaluation.runtime_requirements.util.find_spec", lambda _: None)
    with pytest.raises(ValueError, match="physics.hold"):
        check_model_runtime(dict(plugins=dict(model=dict(use="plugin://fastsim/model", config=dict(
            scheduling=dict(pause_simulation_during_inference=True))))))
