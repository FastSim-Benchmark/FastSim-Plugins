"""Cloud preparation freezes operator inputs without an implicit task/model choice."""
import hashlib
import io
import json
from datetime import datetime, timezone
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.evaluation import cloud_batch


class Client:
    def __init__(self, data):
        self.data = data
        self.reads = []

    def head_object(self, **kwargs):
        return dict(ContentLength=len(self.data), ETag='"v1"', LastModified=datetime.now(timezone.utc))

    def get_object(self, **kwargs):
        assert kwargs["IfMatch"] == '"v1"'
        self.reads.append(kwargs)
        return dict(Body=io.BytesIO(self.data), ETag='"v1"')


@pytest.fixture
def setup(tmp_path):
    repository = tmp_path / "rpl"
    repository.mkdir()
    entry = repository / "model.yaml"
    entry.write_text("schema: rpl-infer/1\npolicy: {checkpoint: 's3://models/operator-choice'}\n")
    source_list = tmp_path / "sources.txt"
    source_list.write_text("s3://source/operator-choice.yaml\n")
    checkpoint = tmp_path / "checkpoint"
    checkpoint.mkdir()
    urdf = tmp_path / "robot.urdf"
    urdf.write_text("<robot/>")
    ik = tmp_path / "ik"
    ik.mkdir()
    args = cloud_batch.parser().parse_args([
        "--task", "operator-family", "--rpl-entry", "model.yaml", "--export-manifest-sha256", "b"*64,
        "--source-list", str(source_list), "--repository-root", str(repository),
        "--model-python", __import__("sys").executable, "--sdk-python", __import__("sys").executable,
        "--checkpoint-cache", str(checkpoint), "--urdf", str(urdf), "--ik-config-directory", str(ik),
        "--data-service", "https://assets.example.test", "--asset-library", "operator-library",
        "--bundle-directory", str(tmp_path / "bundle"), "--output-directory", str(tmp_path / "results/run"),
    ])
    data = b"schema: fastsim/2\nscenario: {scene: {}, behavior: {}}\n"
    return args, Client(data)


def test_generic_cloud_bundle_has_no_task_model_or_asset_preparation(setup):
    args, client = setup
    batch = yaml.safe_load(cloud_batch.generate(args, client=client).read_text())
    assert batch["task_family"] == "operator-family"
    assert batch["evaluation_mode"] == "model_inference"
    assert batch["episodes"][0]["duration_s"] == 300
    assert batch["episodes"][0]["source_yaml"]["uri"] == "s3://source/operator-choice.yaml"
    assert batch["rpl_inference"]["uri"].endswith("rpl/model.yaml")
    assert len(client.reads) == 1
    frozen = args.bundle_directory / "sources/001.yaml"
    assert frozen.read_bytes() == client.data
    assert batch["episodes"][0]["source_yaml"]["sha256"] == hashlib.sha256(client.data).hexdigest()
    receipt = json.loads((args.bundle_directory / "preparation.json").read_text())
    assert receipt["asset_preparation_performed"] is False
    assert receipt["model_or_simulator_started"] is False
    with pytest.raises(ValueError, match="already exists"):
        cloud_batch.generate(args, client=client)


def test_prepared_selection_and_semantic_bindings_are_frozen(setup, tmp_path):
    args, client = setup
    receipt = tmp_path / "receipt.json"
    receipt.write_text("{}")
    prepared = tmp_path / "selection.json"
    prepared.write_text(json.dumps(dict(schema="fastsim-rpl-prepared-selection/1",
        rpl_inference=dict(uri=str(args.repository_root / "model.yaml"), sha256="a"*64),
        checkpoint_directory=dict(local=str(args.checkpoint_cache)),
        preparation_receipt=dict(uri=str(receipt),sha256=hashlib.sha256(receipt.read_bytes()).hexdigest()))))
    args.prepared_model, args.rpl_entry, args.export_manifest_sha256 = prepared, None, None
    rules = tmp_path / "evaluation.yaml"
    rules.write_text("evaluation: {semantic_tasks: []}\n")
    args.evaluation_yaml = rules
    batch = yaml.safe_load(cloud_batch.generate(args,client=client).read_text())
    ref = batch["episodes"][0]["evaluation_yaml"]
    assert ref["uri"] == "evaluation.yaml"
    assert (args.bundle_directory / ref["uri"]).read_bytes() == rules.read_bytes()
    receipt.write_text('{"changed":true}')
    with pytest.raises(ValueError, match="receipt SHA256"):
        cloud_batch.model_selection(args,args.repository_root)


def test_worker_settings_cannot_override_inference_timing(setup, tmp_path):
    args, client = setup
    settings = tmp_path / "settings.yaml"
    settings.write_text("rpl_runtime: {ticks_per_row: 1}\n")
    args.runtime_settings = settings
    with pytest.raises(ValueError, match="environment bindings"):
        cloud_batch.generate(args,client=client)


def test_no_single_yaml_is_accepted_as_a_prefix():
    with pytest.raises(ValueError, match="end with"):
        cloud_batch.inventory(None,"s3://bucket/single.yaml")


@pytest.mark.parametrize("endpoint", ["https://key:secret@oss.example.test", "https://oss.example.test?token=secret"])
def test_endpoint_cannot_persist_credentials(setup,endpoint):
    args, client = setup
    args.oss_endpoint = endpoint
    with pytest.raises(ValueError, match="credential-free"):
        cloud_batch.generate(args,client=client)


def test_credentials_are_inherited_not_written_into_batch(setup,tmp_path):
    args, client = setup
    settings = tmp_path / "worker.yaml"
    settings.write_text("rpl_runtime: {model_environment: {HF_TOKEN: secret}}\n")
    args.runtime_settings = settings
    with pytest.raises(ValueError,match="provider chain"):
        cloud_batch.generate(args,client=client)


def test_export_manifest_pin_and_case_are_preserved(setup):
    args, client = setup
    entry = args.repository_root / "model.yaml"
    doc = yaml.safe_load(entry.read_text())
    doc["cases"] = [dict(name="one",seed=42),dict(name="two",seed=43)]
    entry.write_text(yaml.safe_dump(doc))
    args.case = "two"
    batch = yaml.safe_load(cloud_batch.generate(args,client=client).read_text())
    assert batch["rpl_runtime"]["checkpoint_directory"]["export_manifest_sha256"] == "b"*64
    worker = yaml.safe_load(Path(batch["rpl_inference"]["uri"]).read_text())
    assert worker["cases"] == [dict(name="two",seed=43)]
    assert len(yaml.safe_load(entry.read_text())["cases"]) == 2
