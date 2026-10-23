"""Expose observed progress without declaring visual stillness a model fault."""
import json
import os
from pathlib import Path

import pytest

from fastsim_plugin_mission.evaluation import dashboard
from fastsim_plugin_mission.evaluation.artifacts import write_json


def setup_batch(tmp_path, *, runner_status="running"):
    episode = tmp_path / "episode-001"
    write_json(tmp_path / "manifest.json", dict(cameras={"head": "sensors.head.camera.rgb"}))
    write_json(tmp_path / "runner-status.json", dict(status=runner_status, scoring_directory=str(episode),
                                                   run_directory=str(episode), stop_reason="requested"))
    write_json(episode / "scoring-live.json", dict(run_id="current", sim_time_s=42., final=False,
                                                  runtime_status="running", actions={}))
    write_json(episode / "run-live.json", dict(run_id="current", status="running", sim_duration_s=42.))
    return episode


def frame(episode, *, run_id="current", tick=2520):
    path = episode / "rgb/head" / f"{tick:08d}.jpg"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"image contents are not opened by liveness")
    return dict(run_id=run_id, camera="head", tick=tick, sim_time_s=tick / 60, generation=1, path=str(path))


def test_reports_score_and_actual_frame_age_without_guessing_fault(tmp_path, monkeypatch):
    episode = setup_batch(tmp_path)
    row = frame(episode)
    (episode / "rgb-timestamps.jsonl").write_text(json.dumps(row) + "\n")
    os.utime(episode / "scoring-live.json", (970, 970))
    os.utime(row["path"], (985, 985))
    monkeypatch.setattr(dashboard.time, "time", lambda: 1000.)
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["sim_time_s"] == progress["latest_frame_sim_time_s"] == 42.
    assert progress["latest_frame_tick"] == 2520
    assert progress["score_updated_age_s"] == 30
    assert progress["rgb_updated_age_s"] == 15
    assert progress["frames"]["head"]["run_id"] == "current"
    assert "deadlocked" not in progress and "model_fault" not in progress


def test_rejects_different_run_frames_and_incomplete_last_line(tmp_path):
    episode = setup_batch(tmp_path)
    good = frame(episode, tick=2400)
    wrong = frame(episode, run_id="previous", tick=2520)
    incomplete = json.dumps(frame(episode, tick=2580))[:60]
    (episode / "rgb-timestamps.jsonl").write_text(json.dumps(good) + "\n" + json.dumps(wrong) + "\n" + incomplete)
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["latest_frame_tick"] == 2400
    assert progress["frames"]["head"]["run_id"] == "current"


def test_different_run_only_has_no_current_rgb_progress(tmp_path):
    episode = setup_batch(tmp_path)
    (episode / "rgb-timestamps.jsonl").write_text(json.dumps(frame(episode, run_id="old")) + "\n")
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["latest_frame_tick"] is None and progress["rgb_updated_age_s"] is None
    assert progress["frames"] == {}


def test_invalid_complete_metadata_does_not_break_live_status(tmp_path):
    episode = setup_batch(tmp_path)
    bad = [dict(run_id="current", camera=[], tick=2, sim_time_s=0.1),
           dict(run_id="current", camera="head", tick=True, sim_time_s=0.1),
           dict(run_id="current", camera="head", tick=2, sim_time_s=float("nan"))]
    (episode / "rgb-timestamps.jsonl").write_text("not json\n" + "".join(json.dumps(row) + "\n" for row in bad))
    assert dashboard.read_status(tmp_path)["live_progress"]["frames"] == {}


@pytest.mark.parametrize("status", ["stopped_by_user", "failed", "complete", "running"])
def test_runner_stop_status_is_exact_even_if_run_live_is_stale(tmp_path, status):
    setup_batch(tmp_path, runner_status=status)
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["runner_status"] == status
    assert progress["run_status"] == "running"
    assert progress["runtime_status"] == "running"
    assert progress["stop_reason"] == "requested"


def test_reads_only_bounded_rgb_tail_and_never_reads_state_or_model_logs(tmp_path, monkeypatch):
    episode = setup_batch(tmp_path)
    row = frame(episode)
    timestamps = episode / "rgb-timestamps.jsonl"
    timestamps.write_bytes(b"x" * (dashboard._RGB_TAIL_BYTES * 4) + b"\n" + json.dumps(row).encode() + b"\n")
    original_open = Path.open
    reads = []

    class Tracked:
        def __init__(self, stream):
            self.stream = stream

        def __enter__(self):
            return self

        def __exit__(self, *args):
            self.stream.close()

        def seek(self, *args):
            return self.stream.seek(*args)

        def read(self, size=-1):
            reads.append(size)
            assert 0 < size <= dashboard._RGB_TAIL_BYTES
            return self.stream.read(size)

    def guarded_open(path, *args, **kwargs):
        assert path.name not in {"state-snapshots.jsonl", "requests.jsonl"}
        stream = original_open(path, *args, **kwargs)
        return Tracked(stream) if path == timestamps else stream

    monkeypatch.setattr(Path, "open", guarded_open)
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["latest_frame_tick"] == 2520
    assert reads == [dashboard._RGB_TAIL_BYTES]


def test_preparing_missing_artifacts_is_unknown_not_stopped(tmp_path):
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["score_updated_age_s"] is None
    assert progress["rgb_updated_age_s"] is None
    assert progress["runner_status"] is None and progress["run_status"] is None


def test_frame_metadata_cannot_stat_an_external_path(tmp_path, monkeypatch):
    episode = setup_batch(tmp_path)
    external = tmp_path.parent / "external.jpg"
    row = dict(run_id="current", camera="head", tick=42, sim_time_s=0.7, path=str(external))
    (episode / "rgb-timestamps.jsonl").write_text(json.dumps(row) + "\n")
    original_stat = Path.stat

    def guarded_stat(path, *args, **kwargs):
        assert path != external
        return original_stat(path, *args, **kwargs)

    monkeypatch.setattr(Path, "stat", guarded_stat)
    progress = dashboard.read_status(tmp_path)["live_progress"]
    assert progress["latest_frame_tick"] == 42
    assert progress["rgb_updated_age_s"] is None
