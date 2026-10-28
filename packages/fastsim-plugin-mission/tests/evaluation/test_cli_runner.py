"""Public CLI identity, terminal attribution and simulation deadline contracts."""

import json
from dataclasses import dataclass
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation.atomic_observer import AtomicEvaluationObserver
from fastsim_plugin_mission.evaluation.cli_runner import (
    cli_document,
    command_for,
    normalize_terminal,
    prepare_episode_run,
)
from fastsim_plugin_mission.evaluation.failure_classification import LEGACY_IK_MESSAGE
from fastsim_plugin_mission.evaluation.observer_instance import OBSERVER_INSTANCE


def fixtures(tmp_path, *, completed=False, duration=300):
    episode = dict(output=str(tmp_path), specification=dict(sample_id="one", expected_duration_s=duration))
    identity = dict(
        plan_digest="a" * 64,
        plugins={
            "policy": dict(role="control_producer", component={"identity": "plugin://fastsim/model-paused"}),
            "record": dict(role="data_consumer"),
        },
    )
    lifecycle = dict(
        run_id="same-run",
        plan_digest="a" * 64,
        completion_request=dict(
            request_id="mission-evaluation:simulation-deadline",
            outcome="succeeded" if completed else "failed",
            summary=dict(status="simulation_time_limit"),
        ),
        completion_receipt=dict(won=True),
    )
    (tmp_path / "state-snapshots.jsonl").write_text(
        json.dumps(dict(evidence=dict(run_id="same-run", sim_time_s=300.0))) + "\n"
    )
    raw = dict(ok=completed, plan_digest="a" * 64, state="stopped", terminal_state="closed", interrupted=False)
    return episode, identity, lifecycle, raw


def test_cli_command_uses_public_entry_and_not_wall_duration(tmp_path):
    command = command_for(tmp_path / "run.yaml", dict(output=str(tmp_path), project=str(tmp_path / "project.yaml")))
    assert command[1:5] == ["-m", "fastsim", "run", str(tmp_path / "run.yaml")]
    assert "--duration" not in command and "--json" in command
    assert command[command.index("--output-root") + 1] == str(tmp_path / "recordings")


def test_cli_native_output_is_preserved_and_final_json_selected(tmp_path):
    path = tmp_path / "stdout"
    path.write_text('native startup\n{"ok": true, "state": "closed"}\n')
    assert cli_document(path)["ok"] is True
    assert path.read_text().startswith("native startup")
    path.write_text("no result\n")
    with pytest.raises(ValueError, match="JSON result"):
        cli_document(path)


@pytest.mark.parametrize("completed,code", [(False, 3), (True, 0)])
def test_own_deadline_completion_is_valid_terminal_even_when_cli_nonzero(tmp_path, completed, code):
    episode, identity, lifecycle, raw = fixtures(tmp_path, completed=completed)
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=code)
    assert terminal["status"] == "simulation_time_limit" and "error" not in terminal
    assert terminal["run_id"] == "same-run" and terminal["sim_duration_s"] == 300


def test_late_physical_stop_is_not_rewritten_as_exact_deadline(tmp_path):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    lifecycle["terminal_snapshot"] = dict(committed=dict(run_id="same-run", sim_time_s=300.05))
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=3)
    assert terminal["sim_duration_s"] == 300.05 and terminal["scoring_cutoff_s"] == 300
    assert terminal["physical_overshoot_s"] == pytest.approx(0.05)


@pytest.mark.parametrize("conflict", ["plan", "run", "evidence"])
def test_cli_and_physical_identity_conflicts_are_rejected(tmp_path, conflict):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    if conflict == "plan":
        raw["plan_digest"] = "b" * 64
    elif conflict == "run":
        raw["run_id"] = "other"
    else:
        (tmp_path / "state-snapshots.jsonl").write_text(
            json.dumps(dict(evidence=dict(run_id="other", sim_time_s=300))) + "\n"
        )
    with pytest.raises(ValueError):
        normalize_terminal(episode, raw, identity, lifecycle, return_code=3)


def test_explicit_model_ik_error_is_attributed_through_locked_role(tmp_path):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    error = dict(error_type="ModelServiceError", message=LEGACY_IK_MESSAGE, fatal=True)
    raw["failures"] = [
        dict(source="application", operation="plugin.task", **error),
        dict(source="plugin", instance="policy", phase="task", **error),
    ]
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=3)
    assert terminal["status"] == "failed" and terminal["controller_failure"]["kind"] == "controller_failure"
    # An unrelated cleanup exception may not disappear behind the IK failure.
    raw["failures"].append(
        dict(
            source="application",
            operation="terminal.stop",
            error_type="TimeoutError",
            message="cleanup timed out",
            fatal=True,
        )
    )
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=3)
    assert terminal["status"] == "error" and "controller_failure" not in terminal


def test_generic_model_and_record_errors_are_unknown_not_controller_failure(tmp_path):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    for instance, message in [
        ("policy", "Model callback raised ValueError; inspect model service logs"),
        ("record", LEGACY_IK_MESSAGE),
    ]:
        raw["failures"] = [
            dict(
                source="plugin",
                instance=instance,
                phase="task",
                error_type="ModelServiceError",
                message=message,
                fatal=True,
            )
        ]
        terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=3)
        assert terminal["status"] == "error" and "controller_failure" not in terminal


def test_same_task_revocation_after_proven_ik_error_is_controller_failure(tmp_path):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    raw["failures"] = [
        dict(source="plugin", instance="policy", phase="task", fatal=True,
             error_type="ModelServiceError", message=LEGACY_IK_MESSAGE),
        dict(source="plugin", instance="policy", phase="task", fatal=True,
             error_type="PluginServiceRevokedError",
             message="plugin service 'fastsim.event.publish@1' denied instance 'policy': plugin background task failed"),
    ]
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=3)
    assert terminal["status"] == "failed"
    assert terminal["controller_failure"]["kind"] == "controller_failure"


def test_external_signal_or_lost_completion_cannot_be_a_model_zero(tmp_path):
    episode, identity, lifecycle, raw = fixtures(tmp_path)
    assert "error" in normalize_terminal(episode, raw, identity, lifecycle, return_code=-9)
    lifecycle["completion_receipt"]["won"] = False
    assert "error" in normalize_terminal(episode, raw, identity, lifecycle, return_code=3)


def test_cli_refuses_unsupported_fsr_initial_state_before_compiling(tmp_path):
    with pytest.raises(ValueError, match="initial_snapshot"):
        prepare_episode_run(dict(initial_snapshot="frame.json"))


def test_cli_yaml_expands_shared_provenance_without_forbidden_aliases(tmp_path, monkeypatch):
    import fastsim.config
    from fastsim.config.yaml_loader import load_yaml_strict

    shared = dict(uri="s3://bucket/source.yaml", sha256="a" * 64)
    spec = dict(sample_id="one", expected_duration_s=300, provenance=dict(source=shared, derived_from=shared))
    run = tmp_path / "source.yaml"
    run.write_text("runtime: {physics_hz: 60}\nplugins: {record: {use: 'plugin://fastsim/record'}}\n")
    plan = SimpleNamespace(
        digest="b" * 64,
        plugins={"record": dict(role="data_consumer", component=dict(identity="plugin://fastsim/record"))},
    )

    def compile_file(path):
        load_yaml_strict(path.read_text(), source=str(path))
        return SimpleNamespace(execution_plan=plan)

    project = SimpleNamespace(compiler=lambda: SimpleNamespace(compile_file=compile_file))
    monkeypatch.setattr(fastsim.config, "load_project", lambda *args, **kwargs: project)
    path, _identity = prepare_episode_run(
        dict(run_yaml=str(run), output=str(tmp_path / "episode"), specification=spec, cameras={})
    )
    document = load_yaml_strict(path.read_text(), source=str(path))
    assert document is not None
    assert "&id" not in path.read_text() and "*id" not in path.read_text()


@pytest.mark.parametrize("kind", ["place", "coffee"])
@pytest.mark.parametrize("with_cameras", [False, True])
def test_special_observer_compiles_exact_camera_channel_grants_in_real_core(tmp_path, kind, with_cameras):
    import hashlib
    from pathlib import Path

    import yaml
    from fastsim.config import load_project
    from fastsim_plugin_mission import PLUGIN_VERSION

    package = Path(__file__).resolve().parents[2]
    record_package = package.parent / "fastsim-plugin-record/src/fastsim_plugin_record"
    mission_catalog = package / "src/fastsim_plugin_mission/catalog/index.yaml"
    camera = tmp_path / "camera.yaml"
    camera.write_text(yaml.safe_dump(dict(
        schema="fastsim-component/1", id="sensor://tests/grant-camera", version="1.0.0", kind="sensor",
        semantics=dict(channels={"camera.rgb": dict(dtype="uint8", shape=[4, 4, 3], frame="sensor", unit="pixel")}),
        variants={"*": {}},
    )))
    robot = tmp_path / "robot.yaml"
    robot.write_text(yaml.safe_dump(dict(
        schema="fastsim-component/1", id="robot://tests/grant-robot", version="1.0.0", kind="robot",
        semantics=dict(groups={}, joints=[], links=[]), variants={"*": {}},
    )))
    index = tmp_path / "camera.index.yaml"
    index.write_text(yaml.safe_dump(dict(schema="fastsim-registry-index/1", components={
        "sensor://tests/grant-camera": dict(stable="1.0.0", releases={"1.0.0": dict(
            manifest=camera.name, sha256=hashlib.sha256(camera.read_bytes()).hexdigest())}),
        "robot://tests/grant-robot": dict(stable="1.0.0", releases={"1.0.0": dict(
            manifest=robot.name, sha256=hashlib.sha256(robot.read_bytes()).hexdigest())}),
    })))
    project = tmp_path / "project.yaml"
    project.write_text(yaml.safe_dump(dict(
        schema="fastsim-project/1", installed_packages=False, offline=True,
        cache_dir=str(tmp_path / "cache"),
        trusted_roots=[str(tmp_path), str(package / "src"), str(record_package)],
        registries=[dict(name="mission", path=str(mission_catalog)),
                    dict(name="record", path=str(record_package / "catalog/index.yaml")),
                    dict(name="camera", path=str(index))],
    )))
    names = ("head", "left_hand", "right_hand") if with_cameras else ()
    cameras = {name: "sensors."+name+".camera.rgb" for name in names}
    source = tmp_path / "source.yaml"
    source.write_text(yaml.safe_dump(dict(
        schema="fastsim/2", name="observer-camera-grant", backend="isaaclab",
        runtime=dict(physics_hz=60, control_hz=60),
        scenario=dict(scene=dict(robots=dict(actor=dict(use="robot://tests/grant-robot@1.0.0")),
                                 sensors={name: dict(use="sensor://tests/grant-camera@1.0.0")
                                          for name in names}), behavior={}),
        plugins=dict(record=dict(use="plugin://fastsim/record",
            config=dict(streams=dict(observations=dict(mode="none", include={}))))),
    )))
    path, _identity = prepare_episode_run(dict(
        run_yaml=str(source), output=str(tmp_path / "episode"), project=str(project),
        specification=dict(atoms=[dict(id="task", kind=kind)], sample_id="grant", expected_duration_s=1),
        cameras=cameras,
    ))
    plan = load_project(path, project_file=project).compiler().compile_file(path).execution_plan
    binding = plan.plugins[OBSERVER_INSTANCE]
    assert binding["component"]["version"] == PLUGIN_VERSION
    assert binding["role"] == "data_consumer"
    assert not binding["bindings"]
    assert not binding["access"]["control"]
    access = binding["access"]
    assert set(access["observe"]) == set(cameras.values())
    assert set(binding["requirements"]["observation_channels"]) == set(cameras.values())
    assert ("observations" in access["services"]) is with_cameras
    assert "scene.query" in access["services"]
    if kind == "place":
        assert {"frame.query", "scene.geometry"}.issubset(access["services"])
    else:
        assert "render.state.capture" in access["services"]


def test_observer_requests_deadline_once_and_latches_boundary_stamp(tmp_path):
    @dataclass
    class Stamp:
        sim_time_s: float
        sim_tick: int

    calls = []
    observer = AtomicEvaluationObserver(
        dict(
            output_directory=str(tmp_path),
            complete_run_at_deadline=True,
            specification=dict(sample_id="one", expected_duration_s=600),
        )
    )
    observer.lifecycle = SimpleNamespace(request_completion=lambda request: calls.append(request) or dict(won=True))
    observer.lifecycle_document = dict(run_id="same-run")
    observer.publishing = True
    point = dict(actions={"first": dict(status="completed"), "last": dict(status="pending")})
    observer._complete_at_deadline(Stamp(299.99, 17999), point)
    assert not calls
    observer._complete_at_deadline(Stamp(300, 18000), point)
    observer._complete_at_deadline(Stamp(300.02, 18001), point)
    assert len(calls) == 1 and calls[0].outcome == "failed" and observer.publishing is False
    result = json.loads((tmp_path / "evaluation-lifecycle.json").read_text())
    assert result["completion_request"]["summary"]["observed_sim_tick"] == 18000


def test_shorter_scoring_deadline_also_excludes_late_completion():
    from test_atomic_batch import snapshot, spec

    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator

    engine = AtomicEvaluator(spec(1, duration_s=0.2), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {"box0": 0}))
    engine.update(snapshot(0.2, {"box0": 0}))
    engine.update(snapshot(0.21, {"box0": 1}))
    result = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.21))
    assert result["success"] is False and result["total_score"] == 0


def test_configured_adapter_manifest_matches_installed_distribution_and_loader():
    import hashlib
    from importlib import metadata, resources

    import yaml
    from fastsim_plugin_model.config import LockedComponentReference
    from fastsim_plugin_model.discovery import InstalledModelComponentLoader

    from fastsim_plugin_mission._contract import PLUGIN_VERSION
    from fastsim_plugin_mission.evaluation.sdk_adapter import ADAPTER_VERSION

    package = resources.files("fastsim_plugin_mission")
    manifest = package / "evaluation/catalog/configured-sdk.yaml"
    document = yaml.safe_load(manifest.read_text())
    semantic = document["semantics"]["config_component"]
    reference = LockedComponentReference(
        schema="fastsim-config-component-lock/1",
        identity=document["id"],
        version=document["version"],
        variant="*",
        manifest_sha256=hashlib.sha256(manifest.read_bytes()).hexdigest(),
        api_version=semantic["api_version"],
        capability_digest=semantic["capability_digest"],
        config={},
        **semantic["runtime"],
    )
    factory = InstalledModelComponentLoader().load_adapter(reference)
    assert factory.descriptor.distribution_version == metadata.version("fastsim-plugin-mission") == PLUGIN_VERSION
    assert factory.descriptor.component_version == ADAPTER_VERSION == document["version"]
    index = yaml.safe_load((package / "catalog/index.yaml").read_text())
    releases = index["components"][document["id"]]["releases"]
    old = package / "evaluation/catalog/configured-sdk-0.1.0.yaml"
    assert releases["0.1.0"]["sha256"] == hashlib.sha256(old.read_bytes()).hexdigest()
    assert (
        yaml.safe_load(old.read_text())["semantics"]["config_component"]["runtime"]["distribution_version"] == "0.1.26"
    )
    assert releases[ADAPTER_VERSION]["sha256"] == reference.manifest_sha256


def test_engine_accepts_early_terminal_only_after_all_physical_completions():
    from test_atomic_batch import snapshot, spec

    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator

    engine = AtomicEvaluator(spec(2, duration_s=300), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {"box0": 0, "box1": 0}))
    engine.update(snapshot(0.1, {"box0": 1, "box1": 1}))
    result = engine.report(dict(status="mission.completed", sim_duration_s=0.1))
    assert result["validity"] == "valid" and result["success"] is True and result["total_score"] == 100
    assert [a["completed_at_sim_time_s"] for a in result["actions"].values()] == [0.1, 0.1]


def test_engine_rejects_forged_early_terminal_with_unfinished_or_late_atoms():
    from test_atomic_batch import snapshot, spec

    from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator

    engine = AtomicEvaluator(spec(2, duration_s=0.2), SimpleNamespace(links=(), articulations=()))
    engine.update(snapshot(0, {"box0": 0, "box1": 0}))
    engine.update(snapshot(0.1, {"box0": 1, "box1": 0}))
    result = engine.report(dict(status="mission.completed", sim_duration_s=0.1))
    assert result["validity"] == "invalid" and result["success"] is None and result["total_score"] is None
    engine.update(snapshot(0.21, {"box0": 1, "box1": 1}))
    result = engine.report(dict(status="mission.completed", sim_duration_s=0.21))
    assert result["validity"] == "invalid" and result["success"] is None


def test_observer_early_success_requests_once_before_deadline(tmp_path):
    @dataclass
    class Stamp:
        sim_time_s: float
        sim_tick: int

    calls = []
    observer = AtomicEvaluationObserver(
        dict(
            output_directory=str(tmp_path),
            complete_run_at_deadline=True,
            specification=dict(sample_id="one", expected_duration_s=300),
        )
    )
    observer.lifecycle = SimpleNamespace(request_completion=lambda request: calls.append(request) or dict(won=True))
    observer.lifecycle_document = dict(run_id="same-run")
    point = dict(actions={"one": dict(status="completed"), "two": dict(status="completed")})
    observer._complete_at_deadline(Stamp(0.1, 6), point)
    observer._complete_at_deadline(Stamp(300, 18000), point)
    assert len(calls) == 1 and calls[0].outcome == "succeeded"
    assert calls[0].request_id == "mission-evaluation:tasks-completed"
    assert calls[0].summary["status"] == "mission.completed"


@pytest.mark.parametrize(
    "request_id,outcome,status,valid",
    [
        ("mission-evaluation:tasks-completed", "succeeded", "mission.completed", True),
        ("mission-evaluation:tasks-completed", "failed", "mission.completed", False),
        ("mission-evaluation:tasks-completed", "succeeded", "simulation_time_limit", False),
        ("unknown:completion", "succeeded", "mission.completed", False),
    ],
)
def test_cli_accepts_only_known_completion_id_outcome_status_pairs(tmp_path, request_id, outcome, status, valid):
    episode, identity, lifecycle, raw = fixtures(tmp_path, completed=outcome == "succeeded")
    lifecycle["completion_request"].update(request_id=request_id, outcome=outcome, summary=dict(status=status))
    terminal = normalize_terminal(episode, raw, identity, lifecycle, return_code=0 if raw["ok"] else 3)
    assert ("error" not in terminal) is valid
