import json
from pathlib import Path

import pytest
import yaml

from fastsim_plugin_mission.evaluation.task_groups import run_groups, split_groups


def config(tmp_path):
    document = dict(
        schema="fastsim-evaluation-batch/1",
        project="project.yaml",
        output_directory="mixed",
        asset_library="assets",
        episodes=[],
    )
    for index, group in enumerate(["arbitrary_A", "arbitrary_B", "arbitrary_A"]):
        document["episodes"].append(
            dict(
                id="sample" + str(index),
                task_family=group,
                duration_s=1,
                source_yaml=dict(local="input/source.yaml", uri="s3://bucket/source.yaml", sha256="a" * 64),
                run_yaml="input/run.yaml",
                initial_snapshot="input/snapshot.json",
                robot_manifests={"robots.unit": "input/robot.yaml"},
            )
        )
    path = tmp_path / "batch.yaml"
    path.write_text(yaml.safe_dump(document, sort_keys=False))
    return path


def test_groups_keep_every_episode_and_independent_counts_and_paths(tmp_path):
    source = config(tmp_path)
    root = tmp_path / "groups"
    result = split_groups(source, root)
    assert result["pooled_scoring"] is False
    assert [(g["task"], g["planned_count"]) for g in result["groups"]] == [("arbitrary_A", 2), ("arbitrary_B", 1)]
    a, b = [yaml.safe_load(Path(g["config"]).read_text()) for g in result["groups"]]
    assert [e["id"] for e in a["episodes"]] == ["sample0", "sample2"]
    assert a["output_directory"] != b["output_directory"]
    assert a["asset_library"] == str(tmp_path / "assets")
    assert a["episodes"][0]["source_yaml"]["local"] == str(tmp_path / "input/source.yaml")
    assert a["episodes"][0]["source_yaml"]["uri"] == "s3://bucket/source.yaml"
    assert split_groups(source, root) == result
    before = Path(result["groups"][0]["config"]).read_bytes()
    source.write_text(source.read_text().replace("duration_s: 1", "duration_s: 2"))
    with pytest.raises(ValueError, match="different configuration"):
        split_groups(source, root)
    assert Path(result["groups"][0]["config"]).read_bytes() == before


def test_runner_does_not_pool_group_scores_and_supports_selection(tmp_path, monkeypatch):
    calls = []

    def run(path, *, resume):
        cfg = yaml.safe_load(Path(path).read_text())
        calls.append((cfg, resume))
        n = len(cfg["episodes"])
        return dict(
            planned_count=n, completed_count=n, mean_score=25 if n == 2 else 100, success_rate=0 if n == 2 else 1
        )

    monkeypatch.setattr("fastsim_plugin_mission.evaluation.task_groups.run_batch", run)
    source = config(tmp_path)
    result = run_groups(source, tmp_path / "groups")
    assert len(calls) == 2 and result["status"] == "complete"
    assert result["groups"]["arbitrary_A"]["mean_score"] == 25
    assert result["groups"]["arbitrary_B"]["mean_score"] == 100
    assert "mean_score" not in result and "success_rate" not in result
    selected = run_groups(source, tmp_path / "selected", only=["arbitrary_B"])
    assert len(calls) == 3 and list(selected["groups"]) == ["arbitrary_B"]
    with pytest.raises(ValueError, match="absent"):
        run_groups(source, tmp_path / "selected", only=["missing"])
    assert len(calls) == 3


def test_group_keys_cannot_escape_output_directory(tmp_path):
    path = config(tmp_path)
    doc = yaml.safe_load(path.read_text())
    doc["episodes"][0]["task_family"] = "../../outside"
    path.write_text(yaml.safe_dump(doc))
    root = tmp_path / "groups"
    result = split_groups(path, root)
    assert all(Path(g["output"]).parent == root for g in result["groups"])
    assert not (tmp_path / "outside").exists()
    assert json.loads((root / "groups-manifest.json").read_text())["group_by"] == "task_family"
