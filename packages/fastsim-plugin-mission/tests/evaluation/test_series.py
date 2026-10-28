"""Scheduling/configuration tests: no inference, simulator or browser is started."""

import hashlib
import json
from pathlib import Path

import pytest
import yaml
from test_series_invariants import real_settled_report

from fastsim_plugin_mission.evaluation import dashboard_service, series
from fastsim_plugin_mission.evaluation.artifacts import write_json


def fixture(tmp_path, monkeypatch, count=2):
    configs, members, data = [], [], {}
    source = tmp_path / "source.yaml"
    source.write_text("name: fruit-test\n")
    for index in range(count):
        sample = "seed" + str(index + 42)
        config = tmp_path / f"{sample}.yaml"
        child = tmp_path / sample
        config.write_text(
            yaml.safe_dump(
                dict(schema="fastsim-evaluation-batch/1", output_directory=str(child), episodes=[dict(id=sample)])
            )
        )
        spec, _report = real_settled_report(sample)
        item = dict(id=sample, specification=spec, source_yaml=str(source))
        data[str(config)] = (dict(cameras={}, evaluation_mode="model_inference"), child, [item])
        configs.append(config)
        members.append(dict(config=str(config)))
    monkeypatch.setattr(series, "_member_admission", lambda path: data[str(path)])
    path = tmp_path / "series.yaml"
    path.write_text(
        yaml.safe_dump(
            dict(
                schema=series.SCHEMA,
                output_directory=str(tmp_path / "joined"),
                members=members,
                export_video=False,
                dashboard=dict(enabled=False, export_image=False),
            )
        )
    )
    return path, configs, data


def finish(config, data):
    _, child, episodes = data[str(config)]
    item = episodes[0]
    sample = item["id"]
    spec, report = real_settled_report(sample)
    folder = child / "episode-001"
    (folder / "admission").mkdir(parents=True, exist_ok=True)
    (folder / "admission/evaluation-spec.yaml").write_text(yaml.safe_dump(spec))
    (folder / "admission/source.yaml").write_text("name: fruit-test\n")
    write_json(folder / "admission/episode.json", dict(item, episode_id=1, output=str(folder)))
    report.update(episode_id=1, run_id="run-" + sample)
    write_json(folder / "scoring-live.json", report)
    write_json(folder / "scoring-final.json", report)
    write_json(child / "official/001.json", report)
    write_json(
        child / "manifest.json",
        dict(
            configuration_sha256=hashlib.sha256(Path(config).read_bytes()).hexdigest(),
            specs={sample: spec},
            episodes=[dict(item, episode_id=1, output=str(folder))],
        ),
    )
    write_json(child / "runner-status.json", dict(status="complete", episode_id=1))


def test_series_admits_all_members_before_launching_and_reuses_completed_without_inference(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch, count=10)
    finish(configs[0], data)
    launches = []

    class Process:
        pid = 987654

        def __init__(self, command, **kwargs):
            launches.append(command)
            finish(command[-2], data)

        def poll(self):
            return 0

    monkeypatch.setattr(series.subprocess, "Popen", Process)
    result = series.run_series(path)
    assert result["planned_count"] == result["completed_count"] == 10
    assert len(launches) == 9
    assert all(command[-1] == "--no-dashboard" and command[-2] != str(configs[0]) for command in launches)
    assert result["success_rate"] == 1
    manifest = json.loads((tmp_path / "joined/manifest.json").read_text())
    assert [sample["episode_id"] for sample in manifest["samples"]] == list(range(1, 11))
    assert len(manifest["specs"]) == 10
    with pytest.raises(ValueError, match="--resume"):
        series.run_series(path)
    launches.clear()
    assert series.run_series(path, resume=True)["completed_count"] == 10
    assert launches == []


def test_active_member_is_followed_until_completion_without_starting_another_owner(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch, count=1)
    active = [True]
    monkeypatch.setattr(series, "_member_running", lambda output: active[0])
    monkeypatch.setattr(series.subprocess, "Popen", lambda *args, **kwargs: pytest.fail("active member was restarted"))

    def advance(seconds):
        finish(configs[0], data)
        active[0] = False

    monkeypatch.setattr(series.time, "sleep", advance)
    assert series.run_series(path)["completed_count"] == 1


def test_loading_model_runtime_selects_next_pending_sample_and_hides_last_run(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation.dashboard import read_status

    path, configs, data = fixture(tmp_path, monkeypatch)
    finish(configs[0], data)
    manifest = series.prepare_series(path)
    monkeypatch.setattr(series, "_member_running", lambda output: Path(output).name == "seed43")
    summary, active = series.sync_series(tmp_path / "joined", manifest)
    assert summary["completed_count"] == 1 and active["episode_id"] == 2
    assert active["child_runner"]["phase"] == "loading_model_runtime"
    status = read_status(tmp_path / "joined")
    assert status["sample_id"] == "seed43" and status["run_id"] is None
    assert status["runtime_status"] == "preparing" and status["batch"]["completed_count"] == 1


def test_mirror_ignores_unpublished_atomic_temporary_files_and_vanished_source(tmp_path, monkeypatch):
    source, target = tmp_path / "source", tmp_path / "target"
    source.mkdir()
    for name in ("scoring-live.json.abcdefgh", "record.fsr.part", "video.mp4.partial", "runner.lock"):
        (source / name).write_text("unpublished")
    (source / "scoring-live.json").write_text('{"final":false}')
    series._mirror_tree(source, target)
    assert [path.name for path in target.iterdir()] == ["scoring-live.json"]
    original = series.os.link

    def vanished(src, dst):
        raise FileNotFoundError(str(src))

    monkeypatch.setattr(series.os, "link", vanished)
    series._mirror_file(source / "scoring-live.json", target / "next.json")
    assert not (target / "next.json").exists()

    def denied(src, dst):
        raise PermissionError(str(src))

    monkeypatch.setattr(series.os, "link", denied)
    with pytest.raises(PermissionError):
        series._mirror_file(source / "scoring-live.json", target / "denied.json")
    monkeypatch.setattr(series.os, "link", original)


def test_parent_video_export_uses_cumulative_ten_snapshot_without_truncating_child(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation import atomic_video

    path, configs, data = fixture(tmp_path, monkeypatch, count=2)
    for config in configs:
        finish(config, data)
        folder = data[str(config)][1] / "episode-001"
        (folder / "evaluation.mp4").write_bytes(b"immutable child 1/1 video")
        write_json(folder / "evaluation.json", dict(source="child audit"))
    manifest = series.prepare_series(path)
    output = tmp_path / "joined"
    series.sync_series(output, manifest)
    calls = []
    for index in (1, 2):
        folder = output / f"episode-{index:03d}"
        cumulative = json.loads((folder / "batch-summary-after-episode.json").read_text())
        cumulative["planned_count"] = 10
        write_json(folder / "batch-summary-after-episode.json", cumulative)
        # Reproduce an old parent projection that hardlinked the child video.
        series.os.link(data[str(configs[index - 1])][1] / "episode-001/evaluation.mp4", folder / "evaluation.mp4")

    def render(run, scoring, destination, **kwargs):
        assert run == scoring
        batch = json.loads((scoring / "batch-summary-after-episode.json").read_text())
        calls.append((batch["completed_count"], batch["planned_count"]))
        destination.write_bytes(f"parent {batch['completed_count']}/10 video".encode())
        return dict(sha256=hashlib.sha256(destination.read_bytes()).hexdigest())

    def combine(output, videos):
        assert calls == [(1, 10), (2, 10)]
        assert [p.read_bytes() for p in videos] == [b"parent 1/10 video", b"parent 2/10 video"]
        return output / "all-episodes.mp4"

    monkeypatch.setattr(atomic_video, "export", render)
    monkeypatch.setattr(atomic_video, "combine", combine)
    series._finish_mirror(output, manifest)
    series._export_series_videos(output, manifest)
    for index, config in enumerate(configs, 1):
        folder = output / f"episode-{index:03d}"
        assert (data[str(config)][1] / "episode-001/evaluation.mp4").read_bytes() == b"immutable child 1/1 video"
        assert (folder / "source-artifacts/evaluation.mp4").read_bytes() == b"immutable child 1/1 video"
        audit = json.loads((folder / "evaluation.json").read_text())
        assert audit["planned_count"] == 10 and audit["completed_count"] == index
        receipt = json.loads((folder / "series-mirror-receipt.json").read_text())
        assert "evaluation.mp4" not in {row["path"] for row in receipt["files"]}
        assert "source-artifacts/evaluation.mp4" in {row["path"] for row in receipt["files"]}


@pytest.mark.parametrize("interrupted", [False, True])
def test_display_error_preserves_owned_inference_but_explicit_interrupt_cancels_it(tmp_path, monkeypatch, interrupted):
    path, _, _ = fixture(tmp_path, monkeypatch, count=1)
    calls, signals = [], []
    original_sync = series.sync_series
    failure = KeyboardInterrupt() if interrupted else RuntimeError("display mirror failed")
    def synchronize(output, manifest):
        calls.append(True)
        if len(calls) == 2:
            raise failure
        return original_sync(output, manifest)
    class Process:
        pid = 123456
        def poll(self):
            return None
        def wait(self, timeout):
            return 0
    monkeypatch.setattr(series, "sync_series", synchronize)
    monkeypatch.setattr(series.subprocess, "Popen", lambda *args, **kwargs: Process())
    monkeypatch.setattr(series.os, "killpg", lambda pid, kind: signals.append((pid, kind)))
    with pytest.raises(type(failure)):
        series.run_series(path)
    assert bool(signals) is interrupted


def test_record_staging_is_never_linked_and_final_fsr_is_copied_only_after_run_result(tmp_path):
    source, target = tmp_path / "source", tmp_path / "target"
    recordings = source / "recordings"
    recordings.mkdir(parents=True)
    staging = recordings / ".episode.fsr.transaction.part"
    incomplete = recordings / ".episode.fsr.transaction.incomplete"
    staging.write_bytes(b"private staging")
    incomplete.write_bytes(b"aborted diagnostic")
    final = recordings / "episode.fsr"
    final.write_bytes(b"published but not yet committed")
    series._mirror_tree(source, target, episode=True)
    assert staging.stat().st_nlink == incomplete.stat().st_nlink == final.stat().st_nlink == 1
    assert not (target / "recordings").exists()
    write_json(source / "run-result.json", dict(status="completed"))
    series._mirror_tree(source, target, episode=True)
    mirrored = target / "recordings/episode.fsr"
    assert mirrored.read_bytes() == final.read_bytes()
    assert mirrored.stat().st_ino != final.stat().st_ino and final.stat().st_nlink == 1
    assert not (target / "recordings" / staging.name).exists()
    assert not (target / "recordings" / incomplete.name).exists()


def test_resume_waits_for_later_active_member_before_launching_earlier_retries(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch, count=3)
    running = [True]
    monkeypatch.setattr(series, "_member_running", lambda output: running[0] and Path(output).name == "seed44")
    def advance(seconds):
        finish(configs[2], data)
        running[0] = False
    monkeypatch.setattr(series.time, "sleep", advance)
    launched = []
    class Process:
        pid = 999999
        def __init__(self, command, **kwargs):
            assert not running[0], "a second GPU model service was started beside the adopted later member"
            launched.append(command[-2])
            finish(command[-2], data)
        def poll(self):
            return 0
    monkeypatch.setattr(series.subprocess, "Popen", Process)
    assert series.run_series(path)["completed_count"] == 3
    assert launched == [str(configs[0]), str(configs[1])]
    root = tmp_path / "joined"
    for index in (1, 2, 3):
        snapshot = json.loads((root / f"episode-{index:03d}/batch-summary-after-episode.json").read_text())
        assert snapshot["planned_count"] == 3 and snapshot["completed_count"] == index


def test_ready_completed_video_exports_before_other_active_members_finish_and_is_cached(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch, count=2)
    finish(configs[0], data)
    (data[str(configs[0])][1] / "episode-001/evaluation.mp4").write_bytes(b"completed raw video")
    manifest = series.prepare_series(path)
    output = tmp_path / "joined"
    series.sync_series(output, manifest)
    monkeypatch.setattr(series, "_member_running", lambda path: Path(path).name == "seed43")
    calls = []
    monkeypatch.setattr(series, "_export_series_episode", lambda *args: calls.append(args[-1]["parent_episode_id"]))
    queue = series._ReadyVideos(output, manifest)
    queue.tick()
    queue.finish()
    assert calls == [1]


def test_series_configuration_rejects_duplicates_and_nested_outputs(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch)
    cfg = yaml.safe_load(path.read_text())
    cfg["members"].append(cfg["members"][0])
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="Duplicate"):
        series.load_series(path)
    cfg["members"].pop()
    cfg["output_directory"] = str(data[str(configs[0])][1] / "unsafe-child")
    path.write_text(yaml.safe_dump(cfg))
    with pytest.raises(ValueError, match="non-nested"):
        series.prepare_series(path)


def test_dashboard_can_adopt_only_a_member_with_matching_configuration(tmp_path, monkeypatch):
    parent, child, other = [tmp_path / name for name in ("parent", "child", "other")]
    for folder in (parent, child, other):
        folder.mkdir()
    digest = "a" * 64
    write_json(
        parent / "manifest.json",
        dict(series_schema=series.SCHEMA, series_members=[dict(output=str(child), config_sha256=digest)]),
    )
    write_json(child / "manifest.json", dict(configuration_sha256=digest))
    write_json(child / "runner-status.json", dict(status="running"))
    write_json(other / "runner-status.json", dict(status="running"))
    monkeypatch.setattr(dashboard_service.tempfile, "gettempdir", lambda: str(tmp_path))
    state = tmp_path / f"fastsim-mission-dashboard-{dashboard_service.os.getuid()}/port-8766.json"
    current = [child]
    monkeypatch.setattr(
        dashboard_service,
        "_health",
        lambda url: dict(
            service=dashboard_service.DASHBOARD_SERVICE, state_file=str(state), batch_directory=str(current[0]), pid=123
        ),
    )
    with pytest.raises(RuntimeError, match="active evaluation"):
        dashboard_service.ensure_dashboard(parent, dashboard_service.settings())
    assert (
        dashboard_service.ensure_dashboard(parent, dashboard_service.settings(), adopt_member_outputs=[child])["pid"]
        == 123
    )
    current[0] = other
    with pytest.raises(RuntimeError, match="active evaluation"):
        dashboard_service.ensure_dashboard(parent, dashboard_service.settings(), adopt_member_outputs=[child])
    with pytest.raises(ValueError, match="configured members"):
        dashboard_service.ensure_dashboard(parent, dashboard_service.settings(), adopt_member_outputs=[other])


def operator_stop_fixture(config, data):
    """Synthetic transport receipt around a real evaluator result, no simulator."""
    finish(config, data)
    _, output, _ = data[str(config)]
    folder = output / 'episode-001'
    row = json.loads((output / 'official/001.json').read_text())
    run_id, digest = row['run_id'], 'a' * 64
    raw = dict(interrupted=True, ok=False, terminal_state='closed', plan_digest=digest)
    terminal = dict(run_id=run_id, sim_duration_s=2., cli_return_code=130, cli_result=raw,
                    plugin_failures=[], status='error', error='CLI execution interrupted')
    write_json(folder / 'operator-stop-request.json', dict(schema='mission-operator-stop/1',
        reason='Explicit test user stop', run_id=run_id, plan_digest=digest, requested_at_sim_time_s=2.))
    write_json(folder / 'run-result.json', terminal)
    write_json(folder / 'run-result.raw.json', raw)
    write_json(folder / 'cli-input.json', dict(schema='mission-evaluation-cli-input/1', plan_digest=digest))
    write_json(folder / 'cli-invocation.json', dict(schema='mission-evaluation-cli-invocation/1',
                                                 return_code=130, forced=False))
    point = dict(row, final=False, sim_time_s=2., validity='valid', evidence_errors=[],
                 provisional_score=66.66666666666667, controller_failure=False)
    (folder / 'scoring-timeline.jsonl').write_text(json.dumps(point) + '\n')
    row.update(validity='invalid', total_score=None, success=None, provisional_score=None,
               controller_failure=False, evidence_errors=['execution_did_not_complete_admitted_window'],
               terminal=terminal)
    write_json(output / 'official/001.json', row)
    write_json(folder / 'scoring-final.json', row)
    return folder, row


def test_operator_stop_preserves_raw_unknown_and_adopts_prior_parent_result(tmp_path, monkeypatch):
    path, configs, data = fixture(tmp_path, monkeypatch, count=1)
    folder, row = operator_stop_fixture(configs[0], data)
    monkeypatch.setattr(series, '_operator_record', lambda *args: dict(finalized=True, gap_count=0))
    manifest = series.prepare_series(path)
    member, mapping = manifest['series_members'][0], manifest['series_members'][0]['episode_mappings'][0]
    request = folder / 'operator-stop-request.json'
    encoded = request.read_bytes()
    request.unlink()
    series.sync_series(tmp_path / 'joined', manifest)
    request.write_bytes(encoded)
    original = (Path(member['output']) / 'official/001.json').read_bytes()
    summary, _ = series.sync_series(tmp_path / 'joined', manifest)
    canonical = json.loads((tmp_path / 'joined/official/001.json').read_text())
    assert canonical['operator_stop']['physical_prefix']['provisional_score'] == pytest.approx(200 / 3)
    assert canonical['validity'] == 'invalid' and canonical['total_score'] is canonical['success'] is None
    assert (Path(member['output']) / 'official/001.json').read_bytes() == original
    assert summary['valid_completed_count'] == 0 and summary['invalid_count'] == 1
    monkeypatch.setattr(series.subprocess, 'Popen', lambda *args, **kwargs: pytest.fail('cancelled member replayed'))
    assert series.run_series(path, resume=True)['completed_count'] == 1
    assert series.classify_operator_stop(member, mapping, row)['counts_as_model_failure'] is False


@pytest.mark.parametrize('failure', ['wrong_plan', 'forced', 'fatal', 'not_closed', 'stale_prefix'])
def test_operator_stop_requires_clean_matching_native_and_current_prefix(tmp_path, monkeypatch, failure):
    path, configs, data = fixture(tmp_path, monkeypatch, count=1)
    folder, row = operator_stop_fixture(configs[0], data)
    manifest = series.prepare_series(path)
    member = manifest['series_members'][0]
    mapping = member['episode_mappings'][0]
    monkeypatch.setattr(series, '_operator_record', lambda *args: pytest.fail('bad stop reached Record admission'))
    if failure == 'wrong_plan':
        file, key, value = 'cli-input.json', 'plan_digest', 'b' * 64
    elif failure == 'forced':
        file, key, value = 'cli-invocation.json', 'forced', True
    elif failure == 'fatal':
        file, key, value = 'run-result.json', 'plugin_failures', [{'fatal': True, 'error': 'CUDA failed'}]
    elif failure == 'not_closed':
        file, key, value = 'run-result.raw.json', 'terminal_state', 'failed'
    else:
        point = json.loads((folder / 'scoring-timeline.jsonl').read_text())
        point['sim_time_s'] = 1.
        (folder / 'scoring-timeline.jsonl').write_text(json.dumps(point) + '\n')
        file = None
    if file:
        content = json.loads((folder / file).read_text())
        content[key] = value
        write_json(folder / file, content)
    with pytest.raises(ValueError, match='Operator stop'):
        series.classify_operator_stop(member, mapping, row)


@pytest.mark.parametrize('mismatch', ['run_id', 'plan_digest', 'gap_count'])
def test_operator_stop_record_requires_finalized_identity_and_zero_gaps(tmp_path, monkeypatch, mismatch):
    import sys
    from types import SimpleNamespace

    folder = tmp_path / 'episode'
    (folder / 'recordings').mkdir(parents=True)
    (folder / 'recordings/result.fsr').write_bytes(b'unit test transport artifact')
    manifest = dict(run_id='run', plan_digest='a' * 64)
    gap = 1 if mismatch == 'gap_count' else 0
    if mismatch in manifest:
        manifest[mismatch] = 'wrong'
    def reader(stream, *, validation):
        assert validation == 'finalized'
        return SimpleNamespace(manifest=manifest, footer=SimpleNamespace(gap_count=gap))
    monkeypatch.setitem(sys.modules, 'fastsim_recording_format', SimpleNamespace(FSRReader=reader))
    with pytest.raises(ValueError, match='identity or gap'):
        series._operator_record(folder, 'run', 'a' * 64)
