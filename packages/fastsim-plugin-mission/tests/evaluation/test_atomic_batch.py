import json
import math
from dataclasses import dataclass, replace
from types import SimpleNamespace

import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_observer import AtomicEvaluationObserver
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.camera_capture import CameraCapture, camera_map
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from fastsim_plugin_mission.evaluation.time_budget import evaluation_deadline_s, simulation_terminal_status


@pytest.mark.asyncio
async def test_close_after_consumer_finalization_does_not_sample(tmp_path):
    observer = AtomicEvaluationObserver({"output_directory": str(tmp_path)})
    calls = []

    async def sample(*, force=False):
        calls.append(force)

    observer.source = object()
    observer._sample = sample
    await observer.stop(None)
    await observer.stop(None)
    await observer.close()
    await observer.close()
    assert calls == [True]


@pytest.mark.asyncio
async def test_close_after_failed_prepare_never_reads_services(tmp_path):
    observer = AtomicEvaluationObserver({"output_directory": str(tmp_path)})
    observer.source = object()

    async def revoked_sample(*, force=False):
        raise RuntimeError("Service revoked")

    observer._sample = revoked_sample
    await observer.close()


def snapshot(t, positions, *, q=(0, 0, 0, 1), open_position=0):
    entities = (*tuple(positions), "robots.arm")
    poses = tuple(PoseFact(k, None, "world", (x, 0, 0), q, (0, 0, 0)) for k, x in positions.items())
    stamp = EvidenceStamp("run", 1, round(t * 60), t, round(t * 60) + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(stamp, entities, (), poses, (JointFact("robots.arm", "grip", open_position, "m"),), ())


def spec(n=7, duration_s=0.3):
    return compile_spec(
        {
            "evaluation": {
                "atomic_tasks": [
                    dict(
                        id=f"a{i}",
                        kind="metrics",
                        label=f"Atom {i}",
                        metrics={
                            "at_goal": dict(
                                kind="position_error", entity_id=f"box{i}", target=[1, 0, 0], tolerance=0.05
                            )
                        },
                    )
                    for i in range(n)
                ]
            }
        },
        sample_id="sample",
        duration_s=duration_s,
    )


def test_variable_task_count_and_completed_atom_latch():
    engine = AtomicEvaluator(spec(), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {f"box{i}": 1 if i < 6 else 0 for i in range(7)}))
    engine.update(snapshot(0.1, {f"box{i}": 0 for i in range(7)}))
    engine.update(snapshot(0.3, {f"box{i}": 0 for i in range(7)}))
    result = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.3))
    assert result["total_score"] == pytest.approx(600 / 7) and result["atomic_task_count"] == 7
    assert sum(a["success"] for a in result["actions"].values()) == 6
    assert result["actions"]["a0"]["current_conditions_passed"] is False


def test_controller_failure_keeps_finished_atoms_and_fails_unfinished():
    engine = AtomicEvaluator(spec(4), SimpleNamespace(links=(), articulations=()))
    for t in [0, 0.1, 0.2]:
        engine.update(snapshot(t, {f"box{i}": 1 if i < 3 else 0 for i in range(4)}))
    result = engine.report(dict(status="failed", sim_duration_s=0.2, controller_failure={"kind": "controller_failure"}))
    assert [a["score"] for a in result["actions"].values()] == [100, 100, 100, 0]
    assert result["total_score"] == 75 and result["success"] is False
    assert result["validity"] == "valid" and result["terminal_failure_settled"]


def test_placement_never_regresses_after_verified_surface_completion():
    source = {
        "evaluation": {
            "atomic_tasks": [
                dict(
                    id="place",
                    kind="place",
                    object_entity_id="box",
                    robot_entity_id="robots.arm",
                    gripper_owner_link="tcp",
                    goal_xyz_m=[0, 0, 0],
                    goal_quat_xyzw=[0, 0, 0, 1],
                    support_surface=dict(support_entity_id="table", binding_source="explicit_evaluation_binding"),
                    position_only=False,
                    release_joint="finger",
                    release_position_m=0,
                )
            ]
        }
    }
    contract = compile_spec(source, sample_id="sample", duration_s=0.3)
    catalog = SimpleNamespace(
        links=(),
        articulations=[
            SimpleNamespace(
                entity_id="robots.arm",
                joints=[SimpleNamespace(authored_name="finger", joint_id="grip", position_unit="m")],
            )
        ],
    )
    engine = AtomicEvaluator(contract, catalog)
    for t, x in ((0, 1), (.1, .013), (.2, .013), (.3, .04)):
        point = snapshot(t, {"box": x, "table": 0}, q=(0, 0, math.sin(.5), math.cos(.5)))
        point = replace(point, surface_evidence=(surface_fact(
            point.evidence, "place", "box", "table", gap_m=.003 if t == .2 else .02),))
        engine.update(point)
    result = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.3))
    a = result["actions"]["place"]
    assert a["status"] == "completed" and a["score"] == 100 and a["success"] is True
    assert a["completed_at_sim_time_s"] == .2
    assert a["metrics"]["surface_proximity"]["passed"] is True
    assert a["current_metrics"]["surface_proximity"]["passed"] is False


@pytest.mark.asyncio
async def test_observer_accepts_recovered_surface_proof_on_the_same_paused_physical_cut(tmp_path):
    from test_place_surface_atomic import engine
    from test_place_surface_atomic import snapshot as surface_snapshot

    first, recovered = surface_snapshot(proof=False), surface_snapshot()
    reads = iter((first, recovered, recovered))

    async def read():
        return next(reads)

    observer = AtomicEvaluationObserver({"output_directory": str(tmp_path)})
    observer.source = SimpleNamespace(snapshot=read)
    observer.engine = engine()
    await observer._sample()
    assert observer.engine.report()["actions"]["put"]["status"] == "unknown"
    await observer._sample()
    assert observer.engine.report()["actions"]["put"]["status"] == "completed"
    await observer._sample()
    assert observer.engine.count == 2
    lines = (tmp_path / "state-snapshots.jsonl").read_text().splitlines()
    assert len(lines) == 2


def test_system_failure_does_not_become_model_zero():
    engine = AtomicEvaluator(spec(1), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {"box0": 0}))
    result = engine.report(dict(status="error", sim_duration_s=0, error="backend unavailable"))
    assert result["total_score"] is None and result["success"] is None


def test_gap_and_cross_run_evidence_rejected():
    engine = AtomicEvaluator(spec(1), SimpleNamespace(links=(), articulations=()))
    first = snapshot(0, {"box0": 0})
    engine.update(first)
    with pytest.raises(ValueError, match="Run/generation"):
        engine.update(replace(first, evidence=replace(first.evidence, run_id="another")))
    engine.update(snapshot(0.3, {"box0": 1}))
    result = engine.report(dict(status="failed", sim_duration_s=0.3, controller_failure={"kind": "controller_failure"}))
    assert result["total_score"] is None


def test_per_atom_and_whole_rate_have_fixed_correct_denominators():
    contract = spec(4)
    engine = AtomicEvaluator(contract, SimpleNamespace(links=(), articulations=()))
    for t in [0, 0.1, 0.2]:
        engine.update(snapshot(t, {f"box{i}": 1 if i < 3 else 0 for i in range(4)}))
    row = engine.report(dict(status="failed", sim_duration_s=0.2, controller_failure={"kind": "controller_failure"}))
    result = aggregate([{"sample_id": "sample"}], {"sample": contract}, [row])
    assert result["final_mean_score"] == 75 and result["final_success_rate"] == 0
    assert result["atomic_tasks"]["a0"]["success_rate"] == 1 and result["atomic_tasks"]["a3"]["success_rate"] == 0


def test_metric_dependency_validation_is_not_skipped():
    raw = {
        "evaluation": {
            "atomic_tasks": [
                dict(
                    id="x",
                    kind="metrics",
                    after=["unknown"],
                    metrics={"p": dict(kind="position_error", entity_id="box", target=[0, 0, 0], tolerance=0.1)},
                )
            ]
        }
    }
    with pytest.raises(ValueError, match="earlier"):
        compile_spec(raw, sample_id="s", duration_s=1)


def test_camera_capture_is_configurable_deduplicated_and_stamped(tmp_path):
    import numpy as np

    sample = SimpleNamespace(
        run_id="r",
        generation=1,
        sim_tick=0,
        sim_time_s=0.0,
        shape=(4, 5, 3),
        dtype="uint8",
        value=np.zeros((4, 5, 3), dtype=np.uint8),
    )
    service = SimpleNamespace(latest=lambda *a, **kw: sample)
    capture = CameraCapture(
        tmp_path, {"front": "sensors.front.camera.rgb", "overhead": "sensors.top.camera.rgb"}, physics_hz=60
    )
    capture.update(service)
    capture.update(service)
    sample.sim_tick = 2
    sample.sim_time_s = 2 / 60
    capture.update(service)
    records = [json.loads(line) for line in (tmp_path / "rgb-timestamps.jsonl").read_text().splitlines()]
    assert len(records) == 4 and {r["camera"] for r in records} == {"front", "overhead"}
    assert all(r["run_id"] == "r" and r["generation"] == 1 for r in records)
    assert (tmp_path / "rgb/front/00000002.jpg").read_bytes().endswith(b"\xff\xd9")
    sample.generation = 2
    with pytest.raises(ValueError, match="generation"):
        capture.update(service)
    with pytest.raises(ValueError, match="Unsafe"):
        camera_map({"../escape": "sensors.x.camera.rgb"})


def test_simulation_deadline_is_a_hard_300_seconds_and_keeps_shorter_budgets():
    contract = spec(duration_s=600)
    contract["max_sim_duration_s"] = 900  # Authored metadata cannot relax the hard limit.
    assert evaluation_deadline_s(contract) == 300
    assert simulation_terminal_status(contract, 299.99) is None
    assert simulation_terminal_status(contract, 300) == "simulation_time_limit"
    assert simulation_terminal_status(spec(duration_s=20), 20) == "simulation_budget_exhausted"


@pytest.mark.parametrize("finish_on_boundary", [False, True])
def test_timeout_preserves_completed_scores_and_rejects_post_deadline_completion(finish_on_boundary, tmp_path):
    from fastsim_plugin_mission.evaluation.artifacts import write_json
    from fastsim_plugin_mission.evaluation.batch import publish

    contract = spec(4, duration_s=600)
    engine = AtomicEvaluator(contract, SimpleNamespace(links=(), articulations=()))
    for step in range(1502):
        t = step / 5
        last_finished = t >= (300 if finish_on_boundary else 300.2)
        engine.update(snapshot(t, {f"box{i}": 1 if i < 3 or last_finished else 0 for i in range(4)}))
    result = engine.report(dict(status="simulation_time_limit", sim_duration_s=300.2))
    assert result["validity"] == "valid"
    assert result["time_limit_exceeded"] is (not finish_on_boundary)
    assert result["success"] is finish_on_boundary
    assert result["total_score"] == (100 if finish_on_boundary else 75)
    assert [a["score"] for a in result["actions"].values()] == [100, 100, 100, 100 if finish_on_boundary else 0]
    if not finish_on_boundary:
        assert result["actions"]["a0"]["completion_locked"]
        assert result["actions"]["a3"]["settlement_reason"] == "simulation_time_limit_terminal_result"
        assert result["actions"]["a3"]["success"] is False
    else:
        assert result["actions"]["a3"]["completed_at_sim_time_s"] == 300
    result.update(episode_id=1, scoring_directory=str(tmp_path), run_id="run")
    write_json(tmp_path / "official/001.json", result)
    summary = publish(tmp_path, dict(samples=[{"sample_id": "sample"}], specs={"sample": contract}, cameras={}))
    assert summary["time_limit_failure_count"] == (0 if finish_on_boundary else 1)
    assert summary["mean_score"] == (100 if finish_on_boundary else 75)
    assert summary["success_rate"] == (1 if finish_on_boundary else 0)
    assert summary["atomic_tasks"]["a0"]["success_rate"] == 1
    assert "time_limit_exceeded" in (tmp_path / "episodes.csv").read_text()
    if not finish_on_boundary:
        assert "超时失败" in (tmp_path / "report.md").read_text()


def test_timeout_with_missing_evidence_stays_unknown():
    engine = AtomicEvaluator(spec(1, duration_s=600), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {"box0": 0}))
    engine.update(snapshot(300, {"box0": 0}))
    result = engine.report(dict(status="simulation_time_limit", sim_duration_s=300))
    assert result["validity"] == "invalid" and result["total_score"] is None
    assert result["success"] is None


@pytest.mark.asyncio
async def test_episode_runner_pauses_at_simulation_cap_without_waiting_for_600_seconds(monkeypatch, tmp_path):
    from contextlib import nullcontext

    import fastsim.api
    import fastsim.config

    from fastsim_plugin_mission.evaluation import episode_runner
    from fastsim_plugin_mission.evaluation.artifacts import write_json

    @dataclass
    class Health:
        run_id: str = "run"
        state: str = "running"

    class Application:
        def __init__(self, *args, **kwargs):
            self.scene = self
            self.paused = False

        async def __aenter__(self):
            return self

        async def __aexit__(self, *args):
            pass

        async def start(self):
            pass

        async def snapshot(self):
            return Health()

        async def state(self):
            return SimpleNamespace(sim_time_s=300)

        async def plugin_events(self):
            return []

        async def pause(self):
            self.paused = True

        async def close(self):
            pass

    application = Application()
    monkeypatch.setattr(fastsim.api, "FastSimApplication", lambda *a, **kw: application)
    project = SimpleNamespace(
        compiler=lambda: SimpleNamespace(compile_file=lambda p: SimpleNamespace(execution_plan=None))
    )
    monkeypatch.setattr(fastsim.config, "load_project", lambda *a, **kw: project)
    monkeypatch.setattr(episode_runner, "initialize_backend", lambda *a, **kw: nullcontext())
    monkeypatch.setattr(episode_runner, "finalize", lambda *a: dict(validity="valid", total_score=0, success=False))
    run_yaml = tmp_path / "run.yaml"
    run_yaml.write_text("runtime: {physics_hz: 60}\nplugins: {}\n")
    episode = dict(
        output=str(tmp_path),
        specification=spec(1, duration_s=600),
        run_yaml=str(run_yaml),
        project="project.yaml",
        cameras={},
    )
    write_json(tmp_path / "episode.json", episode)
    assert await episode_runner.run(tmp_path / "episode.json") == 0
    terminal = json.loads((tmp_path / "run-result.json").read_text())
    assert terminal["status"] == "simulation_time_limit" and terminal["sim_duration_s"] == 300
    assert application.paused


def test_explicit_operator_confirmed_physical_failure_preserves_scores_without_claiming_ik_or_timeout():
    engine=AtomicEvaluator(spec(2,duration_s=80),SimpleNamespace(links=(),articulations=()))
    for t in [0,.1,.2]:
        engine.update(snapshot(t,{'box0':1,'box1':0}))
    report=engine.report(dict(status='task_failed',sim_duration_s=.2,
        task_failure=dict(kind='operator_confirmed_physical_failure',reason='object_dropped')))
    assert report['validity']=='valid' and report['success'] is False
    assert report['total_score']==50 and [a['score'] for a in report['actions'].values()]==[100,0]
    assert report['operator_confirmed_failure'] is True
    assert report['controller_failure'] is False and report['time_limit_exceeded'] is False
    assert report['window_complete'] is False and report['physical_prefix_complete'] is True


def test_unconfirmed_operator_stop_keeps_unknown_instead_of_fabricating_model_failure():
    engine=AtomicEvaluator(spec(2,duration_s=80),SimpleNamespace(links=(),articulations=()))
    engine.update(snapshot(0,{'box0':1,'box1':0}))
    report=engine.report(dict(status='task_failed',sim_duration_s=0))
    assert report['validity']=='invalid' and report['total_score'] is None
