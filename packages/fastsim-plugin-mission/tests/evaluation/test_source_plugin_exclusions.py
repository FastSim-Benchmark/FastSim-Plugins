from copy import deepcopy
import hashlib
import json

import pytest
import yaml

from fastsim_plugin_mission.evaluation import batch_config, native_binding
from fastsim_plugin_mission.evaluation.production import model_run, source_plugin_exclusions


def fixture():
    source = dict(schema="fastsim/2", name="generic-source", scenario=dict(scene={},
        behavior=dict(task=dict(entry="authored-action"))), plugins=dict(
            observer=dict(use="plugin://vendor/production-debug@1.0.0", config=dict(watch="source-only")),
            another=dict(use="plugin://vendor/retained@1.0.0")))
    cfg = dict(model_plugin=dict(use="plugin://fastsim/model-paused"),
        source_plugin_excludes=["observer"], environment_plugins=dict(
            effect=dict(use="plugin://vendor/environment", config=dict(enabled=True))))
    return source, cfg


def test_only_explicit_source_instances_are_excluded_and_source_is_preserved(tmp_path):
    source, cfg = fixture()
    before = deepcopy(source)
    path = model_run(source, cfg, tmp_path / "run.yaml")
    plugins = yaml.safe_load(path.read_text())["plugins"]
    assert "observer" not in plugins and plugins["another"] == source["plugins"]["another"]
    assert plugins["effect"] == cfg["environment_plugins"]["effect"]
    assert plugins["model"] == cfg["model_plugin"] and plugins["record"]["use"] == "plugin://fastsim/record"
    receipt = source_plugin_exclusions(source, cfg)
    assert receipt["excluded"][0]["use"] == source["plugins"]["observer"]["use"]
    raw = json.dumps(source["plugins"]["observer"], sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
    assert receipt["excluded"][0]["sha256"] == hashlib.sha256(raw).hexdigest()
    assert source == before


@pytest.mark.parametrize("bad", [None, "observer", [""], [" "], [0], ["observer", "observer"]])
def test_invalid_exclusion_lists_do_not_silently_pass(tmp_path, bad):
    source, cfg = fixture()
    cfg["source_plugin_excludes"] = bad
    with pytest.raises(ValueError, match="distinct nonempty"):
        model_run(source, cfg, tmp_path / "run.yaml")


@pytest.mark.parametrize("name", ["model", "record", "mission_evaluation", "effect"])
def test_injected_runtime_plugins_cannot_be_excluded(tmp_path, name):
    source, cfg = fixture()
    cfg["source_plugin_excludes"] = [name]
    with pytest.raises(ValueError, match="injected"):
        model_run(source, cfg, tmp_path / "run.yaml")


def test_admission_records_exclusion_receipt_without_changing_source(tmp_path, monkeypatch):
    source, cfg = fixture()
    path = tmp_path / "source.yaml"
    path.write_text(yaml.safe_dump(source))
    before = path.read_bytes()
    cfg.update(config_path=str(tmp_path / "batch.yaml"), config_sha256="a" * 64,
        output_directory=str(tmp_path / "output"), project=str(tmp_path / "project.yaml"))
    monkeypatch.setattr(native_binding, "bind_source", lambda run, c: (run, c["project"], None))
    monkeypatch.setattr(native_binding, "semantic_inputs", lambda *a, **k: ({}, None, {}))
    monkeypatch.setattr(batch_config, "compile_spec", lambda *a, **k: dict(atoms=[]))
    result = batch_config.admit(dict(id="generic", source_yaml=str(path), duration_s=30), cfg)
    assert result["specification"]["provenance"]["source_plugin_exclusions"] == source_plugin_exclusions(source, cfg)
    assert "observer" not in yaml.safe_load(open(result["run_yaml"]))["plugins"]
    assert path.read_bytes() == before
