"""Final artifact receipts include the runtime's last cleanup writes."""

from contextlib import redirect_stdout
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation import batch, result_store, rpl_runtime
from fastsim_plugin_mission.evaluation.artifacts import read_json, sha256, write_json


@pytest.mark.parametrize("failure", [None, "startup", "cleanup"])
def test_artifact_manifest_is_sealed_after_service_cleanup_and_success_marker(tmp_path, monkeypatch, failure):
    output = tmp_path / "batch"
    output.mkdir()
    source = tmp_path / "source.yaml"
    source.write_text("immutable: source\n")
    cfg = dict(output_directory=str(output), config_path=str(tmp_path / "batch.yaml"),
        config_sha256="f" * 64, project="project.yaml", cameras={}, export_video=False,
        dashboard=dict(enabled=False, export_image=False), episodes=[dict(id="one")])
    monkeypatch.setattr(batch, "load_config", lambda path: cfg)
    monkeypatch.setattr(batch, "admit", lambda episode, config: dict(
        id="one", source_yaml=str(source), specification=dict(atoms=[], sample_id="one")))
    summary = dict(mean_score=0., success_rate=0., completed_count=1)
    monkeypatch.setattr(batch, "publish", lambda *args: summary)
    events = []

    class Runtime:
        def __init__(self, configuration):
            self.folder = output / "generated-rpl"
            self.folder.mkdir()

        def start(self):
            write_json(self.folder / "processes.json", dict(status="ready"))
            (self.folder / "native.log").write_text("ready\n")
            if failure == "startup":
                raise RuntimeError("startup failed")

        def close(self):
            events.append("close")
            with (self.folder / "native.log").open("a") as stream:
                stream.write("native exited\n")
            write_json(self.folder / "processes.json", dict(status="stopped"))
            if failure == "cleanup":
                raise RuntimeError("cleanup failed")

    monkeypatch.setattr(rpl_runtime, "ManagedRPLRuntime", Runtime)

    def native(*args, **kwargs):
        write_json(output / "episode-001/scoring-final.json",
                   dict(validity="valid", total_score=0., success=False, actions={}))
        return SimpleNamespace(returncode=0)

    monkeypatch.setattr(batch.subprocess, "run", native)
    original_manifest = result_store.artifact_manifest

    def sealed_manifest(folder):
        events.append("manifest")
        assert read_json(output / "generated-rpl/processes.json")["status"] == "stopped"
        assert (output / "generated-rpl/native.log").read_text().endswith("native exited\n")
        return original_manifest(folder)

    monkeypatch.setattr(result_store, "artifact_manifest", sealed_manifest)
    with (output / "launcher.log").open("w") as stream, redirect_stdout(stream):
        if failure:
            with pytest.raises(RuntimeError, match=failure + " failed"):
                batch.run_batch(tmp_path / "batch.yaml")
        else:
            assert batch.run_batch(tmp_path / "batch.yaml") == summary
    assert events == ["close", "manifest"]
    manifest = read_json(output / "artifact-manifest.json")
    for item in manifest["files"]:
        assert sha256(output / item["path"]) == item["sha256"], item["path"]
    success = "BATCH_COMPLETE" in (output / "launcher.log").read_text()
    assert success is (failure is None)
    assert read_json(output / "runner-status.json")["status"] == (
        "complete" if failure is None else "stopped_for_diagnosis")
