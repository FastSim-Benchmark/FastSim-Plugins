import json

import pytest

from fastsim_plugin_mission.evaluation.artifacts import sha256
from fastsim_plugin_mission.evaluation.model_inputs import serving_checkpoint_view


def test_serving_view_preserves_original_weights_and_normalization(tmp_path):
    source = tmp_path / "original"
    source.mkdir()
    config = {
        "policy": {"type": "pi05"},
        "dataset_mixture": {
            "datasets": [{"repo_id": "training-route", "control_mode": "hybrid", "dataset_class": "training.loader"}]
        },
        "normalization": {"state": [0.1, 0.2]},
    }
    (source / "train_config.json").write_text(json.dumps(config))
    (source / "model.safetensors").write_bytes(b"immutable weights")
    (source / ".model-incomplete.part.random").write_bytes(b"incomplete transfer")
    before = sha256(source / "train_config.json")
    audit = serving_checkpoint_view(source, tmp_path / "serving")
    projected = json.loads((tmp_path / "serving/train_config.json").read_text())
    expected = json.loads(json.dumps(config))
    del expected["dataset_mixture"]["datasets"][0]["dataset_class"]
    assert projected == expected
    assert sha256(source / "train_config.json") == before
    assert sha256(tmp_path / "serving/model.safetensors") == sha256(source / "model.safetensors")
    assert audit["removed_training_fields"] == [
        {"path": "dataset_mixture.datasets.0.dataset_class", "value": "training.loader"}
    ]
    assert (tmp_path / "serving/serving-view-audit.json").is_file()
    assert not (tmp_path / "serving/.model-incomplete.part.random").exists()
    with pytest.raises(ValueError, match="already exists"):
        serving_checkpoint_view(source, tmp_path / "serving")


def test_serving_view_rejects_escape_from_checkpoint(tmp_path):
    source = tmp_path / "original"
    source.mkdir()
    (source / "train_config.json").write_text("{}")
    external = tmp_path / "external"
    external.write_bytes(b"not a checkpoint resource")
    (source / "escape").symlink_to(external)
    with pytest.raises(ValueError, match="outside"):
        serving_checkpoint_view(source, tmp_path / "serving")
