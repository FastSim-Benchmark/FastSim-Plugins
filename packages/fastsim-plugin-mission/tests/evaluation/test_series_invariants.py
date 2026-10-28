"""A joined inference series preserves child evidence and canonical statistics."""

import hashlib
import json
from copy import deepcopy

import pytest
import yaml
from test_fruit_cardinality import evaluator, observation, settle, specification

from fastsim_plugin_mission.evaluation import report as report_module
from fastsim_plugin_mission.evaluation.artifacts import atomic_bytes, read_json, write_json
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate


def real_settled_report(sample_id, *, passed=3, controller_failure=False, unknown=False):
    """Exercise physical scoring on CPU fixtures rather than author success rows."""
    spec = specification(sample_id=sample_id)
    engine = evaluator(spec)
    if unknown:
        engine.update(observation(spec, 0, 0))
        row = engine.report(dict(status="error", sim_duration_s=0, error="backend unavailable"))
    elif controller_failure:
        for time_s in (0, 0.25, 0.5, 0.75, 1):
            engine.update(observation(spec, time_s, passed))
        row = engine.report(dict(
            status="failed", sim_duration_s=1,
            controller_failure=dict(kind="controller_failure"),
        ))
    else:
        row = settle(engine, spec, passed)
    return spec, row


def test_ten_member_series_uses_valid_completed_denominator_without_hiding_unknowns():
    samples = [dict(sample_id=f"seed{seed}", episode_id=seed-41) for seed in range(42, 52)]
    specs = {sample["sample_id"]: specification(sample_id=sample["sample_id"]) for sample in samples}
    records = []
    for episode_id, sample_id, options in (
        (1, "seed42", {}),
        (2, "seed43", dict(passed=2, controller_failure=True)),
        (3, "seed44", dict(unknown=True)),
    ):
        spec, row = real_settled_report(sample_id, **options)
        assert spec == specs[sample_id]
        records.append(dict(row, episode_id=episode_id))
    before = deepcopy(records)
    summary = aggregate(samples, specs, records)
    assert records == before
    assert summary["planned_count"] == 10
    assert summary["completed_count"] == 3
    assert summary["valid_completed_count"] == 2
    assert summary["invalid_count"] == 1 and summary["pending_count"] == 7
    assert summary["success_count"] == 1 and summary["failure_count"] == 1
    assert summary["success_rate"] == 0.5
    assert summary["mean_score"] == pytest.approx((100 + 200/3) / 2)
    assert summary["final_success_rate"] is None and not summary["execution_complete"]
    for index, item in enumerate(summary["atomic_tasks"].values()):
        assert item["planned_count"] == 10
        assert item["valid_completed_count"] == 2
        assert item["unknown_count"] == 1 and item["pending_count"] == 7
        assert item["success_rate"] == (1 if index < 2 else 0.5)


@pytest.fixture
def joined_members(tmp_path, monkeypatch):
    """Existing CPU-scored batches stand in for completed native execution units."""
    from fastsim_plugin_mission.evaluation import series

    monkeypatch.setattr(report_module, "export_image", lambda *args: None)
    members = []
    outputs = []
    for seed in (42, 43):
        sample_id = f"seed{seed}"
        child = tmp_path / f"child-{seed}"
        source = child / "episode-001"
        admission = source / "admission"
        admission.mkdir(parents=True)
        config = tmp_path / f"seed{seed}.yaml"
        config.write_text(yaml.safe_dump(dict(
            schema="fastsim-evaluation-batch/1", output_directory=str(child),
            episodes=[dict(id=sample_id)],
        )))
        spec, row = real_settled_report(sample_id)
        (admission / "source.yaml").write_text("scenario: {name: fruit-test}\n")
        (admission / "evaluation-spec.yaml").write_text(yaml.safe_dump(spec))
        episode = dict(
            id=sample_id, episode_id=1, output=str(source), specification=spec,
            source_yaml=str(admission / "source.yaml"),
        )
        write_json(admission / "episode.json", episode)
        write_json(child / "manifest.json", dict(
            configuration_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
            episodes=[episode], specs={sample_id: spec}, cameras={"head": "sensors.head.rgb"},
            evaluation_mode="model_inference",
        ))
        write_json(child / "runner-status.json", dict(status="complete", episode_id=1, sample_id=sample_id))
        row = dict(row, episode_id=1, run_id="dynamic-fruit", scoring_directory=str(source), run_directory=str(source))
        write_json(source / "scoring-live.json", row)
        write_json(source / "scoring-final.json", row)
        write_json(child / "official/001.json", row)
        members.append(dict(config=str(config)))
        outputs.append(child)
    config = tmp_path / "series.yaml"
    config.write_text(yaml.safe_dump(dict(
        schema=series.SCHEMA, output_directory=str(tmp_path / "joined"),
        results_root=str(tmp_path), members=members,
        dashboard=dict(enabled=False, export_image=False), export_video=False,
    )))
    manifest = series.prepare_series(config)
    return series, tmp_path / "joined", manifest, outputs


def test_joined_series_remaps_only_collection_metadata_and_preserves_canonical_admission(joined_members):
    series, output, manifest, children = joined_members
    originals = [(child / "official/001.json").read_bytes() for child in children]
    summary, active = series.sync_series(output, manifest)
    assert active is None
    assert summary["completed_count"] == 2 and summary["success_rate"] == 1
    for index, child in enumerate(children, 1):
        parent = output / f"episode-{index:03d}"
        row = read_json(output / f"official/{index:03d}.json")
        assert row["episode_id"] == index and row["member_episode_id"] == 1
        assert row["run_directory"] == str(parent) and row["scoring_directory"] == str(parent)
        assert row["source_report"]["path"] == str(child / "official/001.json")
        assert row["source_report"]["sha256"] == hashlib.sha256(originals[index-1]).hexdigest()
        assert read_json(parent / "admission/episode.json")["episode_id"] == index
        assert read_json(parent / "admission/episode.json")["output"] == str(parent)
        assert (child / "official/001.json").read_bytes() == originals[index-1]
    again, _ = series.sync_series(output, manifest)
    assert again["completed_count"] == 2
    assert len(list((output / "official").glob("*.json"))) == 2


def test_series_refreshes_atomic_live_replacement_without_modifying_child(joined_members):
    series, output, manifest, children = joined_members
    series.sync_series(output, manifest)
    source = children[1] / "episode-001/scoring-live.json"
    original = read_json(source)
    updated = dict(original, runtime_status="later physical observation", sim_time_s=1.25)
    atomic_bytes(source, json.dumps(updated).encode())
    series.sync_series(output, manifest)
    target = output / "episode-002/scoring-live.json"
    assert read_json(target) == updated
    assert source.stat().st_ino == target.stat().st_ino
    assert read_json(source) == updated


def test_imported_official_report_cannot_silently_change(joined_members):
    series, output, manifest, children = joined_members
    series.sync_series(output, manifest)
    official = children[1] / "official/001.json"
    changed = dict(read_json(official), added="changed after canonical import")
    write_json(official, changed)
    with pytest.raises(ValueError, match="official result changed"):
        series.sync_series(output, manifest)


def test_member_symlink_evidence_is_rejected(joined_members, tmp_path):
    series, output, manifest, children = joined_members
    outside = tmp_path / "outside.txt"
    outside.write_text("not member evidence")
    (children[0] / "episode-001/external.txt").symlink_to(outside)
    with pytest.raises(ValueError, match="symlink"):
        series.sync_series(output, manifest)


def test_parent_nested_symlink_cannot_receive_member_files(joined_members, tmp_path):
    series, output, manifest, children = joined_members
    source = children[0] / "episode-001/rgb/head"
    source.mkdir(parents=True)
    (source / "00000001.jpg").write_bytes(b"jpeg fixture")
    outside = tmp_path / "external-rgb"
    outside.mkdir()
    (output / "episode-001/rgb").symlink_to(outside, target_is_directory=True)
    with pytest.raises(ValueError, match=r"symlink|escape"):
        series.sync_series(output, manifest)
    assert not (outside / "head/00000001.jpg").exists()


def test_active_member_uses_parent_episode_for_live_status_then_settles_once(joined_members):
    from fastsim_plugin_mission.evaluation.dashboard import read_status

    series, output, manifest, children = joined_members
    child = children[1]
    official = child / "official/001.json"
    final_bytes = official.read_bytes()
    official.unlink()
    source = child / "episode-001"
    write_json(child / "runner-status.json", dict(
        status="running", episode_id=1, sample_id="seed43",
        run_directory=str(source), scoring_directory=str(source),
    ))
    live = dict(read_json(source / "scoring-live.json"), final=False, sim_time_s=0.5)
    write_json(source / "scoring-live.json", live)
    write_json(source / "run-live.json", dict(run_id=live["run_id"], status="running", sim_duration_s=0.5))
    summary, active = series.sync_series(output, manifest)
    assert summary["completed_count"] == 1 and summary["planned_count"] == 2
    assert active["episode_id"] == 2 and active["sample_id"] == "seed43"
    assert active["run_directory"] == str(output / "episode-002")
    status = read_status(output)
    assert status["episode_id"] == 2 and status["sample_id"] == "seed43"
    assert status["batch"]["completed_count"] == 1
    assert status["live_progress"]["sim_time_s"] == 0.5
    atomic_bytes(official, final_bytes)
    write_json(child / "runner-status.json", dict(status="complete", episode_id=1, sample_id="seed43"))
    summary, active = series.sync_series(output, manifest)
    assert active is None and summary["completed_count"] == 2
    assert [row["episode_id"] for row in summary["episodes"]] == [1, 2]


def test_admitted_member_spec_cannot_change_before_import(joined_members):
    series, output, manifest, children = joined_members
    path = children[1] / "manifest.json"
    member = read_json(path)
    member["specs"]["seed43"]["duration_s"] = 42
    write_json(path, member)
    with pytest.raises(ValueError, match="specification changed"):
        series.sync_series(output, manifest)
    assert not (output / "official/002.json").exists()


def test_completed_members_are_never_reexecuted(joined_members, monkeypatch):
    series, output, manifest, _ = joined_members

    def forbidden(*args, **kwargs):
        raise AssertionError("completed child batches must not start a process")

    monkeypatch.setattr(series.subprocess, "Popen", forbidden)
    summary = series.run_series(manifest["configuration"], resume=True)
    assert summary["completed_count"] == 2 and summary["success_rate"] == 1
    assert read_json(output / "runner-status.json")["status"] == "complete"


def test_mock_replay_member_cannot_be_claimed_as_trained_model_inference(joined_members):
    series, output, manifest, children = joined_members
    path = children[1] / "manifest.json"
    member = read_json(path)
    member.update(evaluation_mode="fsr_mock_inference", trained_model_inference=False)
    write_json(path, member)
    (output / "manifest.json").unlink()
    with pytest.raises(ValueError, match=r"model_inference|model inference|trained model"):
        series.prepare_series(manifest["configuration"])


def test_child_one_of_one_snapshot_never_overwrites_collection_progress(joined_members):
    series, output, manifest, children = joined_members
    source = children[1] / "episode-001/batch-summary-after-episode.json"
    write_json(source, dict(completed_count=1, planned_count=1))
    series.sync_series(output, manifest)
    parent = output / "episode-002"
    snapshot = read_json(parent / "batch-summary-after-episode.json")
    assert snapshot["completed_count"] == 2 and snapshot["planned_count"] == 2
    mirror = parent / "source-artifacts/batch-summary-after-episode.json"
    assert mirror.read_bytes() == source.read_bytes()
    series.sync_series(output, manifest)
    assert read_json(parent / "batch-summary-after-episode.json") == snapshot


def test_all_pending_members_admit_before_any_execution_or_dashboard_takeover(joined_members, monkeypatch):
    series, output, manifest, children = joined_members
    (output / "manifest.json").unlink()
    for child in children:
        (child / "manifest.json").unlink()
    calls = []

    def load(path):
        value = yaml.safe_load(path.read_text())
        return dict(value, config_path=str(path), cameras={})

    def admit(episode, cfg):
        calls.append(episode["id"])
        if episode["id"] == "seed43":
            raise ValueError("second pending source cannot be admitted")
        return dict(episode, specification=specification(sample_id=episode["id"]))

    def forbidden(*args, **kwargs):
        raise AssertionError("execution and dashboard takeover require all admissions")

    monkeypatch.setattr(series, "load_config", load)
    monkeypatch.setattr(series, "admit", admit)
    monkeypatch.setattr(series.subprocess, "Popen", forbidden)
    monkeypatch.setattr(series, "ensure_dashboard", forbidden)
    with pytest.raises(ValueError, match="second pending source"):
        series.run_series(manifest["configuration"])
    assert calls == ["seed42", "seed43"]
    assert not (output / "manifest.json").exists()
