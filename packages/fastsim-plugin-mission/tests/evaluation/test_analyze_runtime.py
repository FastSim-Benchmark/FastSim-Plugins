"""Preflight must compile the same Mission/Record input as real CLI execution."""

import json
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation import analyze


def admitted_fixture(tmp_path, monkeypatch, spec):
    source = tmp_path / "model.yaml"
    source.write_text(yaml.safe_dump(dict(
        runtime=dict(physics_hz=60),
        plugins={
            "model": dict(use="plugin://fastsim/model"),
            "record": dict(use="plugin://fastsim/record"),
        },
    )))
    cfg = dict(
        project=str(tmp_path / "project.yaml"),
        cameras={"head": "sensors.head"}, capture_hz=10,
        episodes=[dict(id="sample")],
    )
    monkeypatch.setattr(analyze, "load_config", lambda _path: cfg)
    monkeypatch.setattr(analyze, "admit", lambda _episode, _cfg: dict(
        run_yaml=str(source), source_yaml=str(source), specification=spec,
        provenance={"source_yaml": {"uri": "s3://example/source.yaml"}},
    ))
    return cfg


def native_compiler(monkeypatch, compile_file):
    import fastsim.config

    from fastsim_plugin_mission.evaluation import model_config

    context = SimpleNamespace(compiler=lambda: SimpleNamespace(compile_file=compile_file))
    monkeypatch.setattr(fastsim.config, "load_project", lambda *_args, **_kwargs: context)
    monkeypatch.setattr(model_config, "resolve_model_selectors", lambda configuration, _context: configuration)


def plan():
    return SimpleNamespace(execution_plan=SimpleNamespace(
        digest="b" * 64,
        plugins={
            "model": dict(role="control_producer", component=dict(identity="plugin://fastsim/model")),
            "record": dict(role="data_consumer", component=dict(identity="plugin://fastsim/record")),
            "mission_evaluation": dict(role="data_consumer", component=dict(identity="plugin://fastsim/mission-evaluation")),
        },
    ))


def test_runtime_preflight_compiles_final_observer_and_reports_exact_cli_identity(tmp_path, monkeypatch):
    spec = dict(parser="test/1", sample_id="sample", atoms=[])
    cfg = admitted_fixture(tmp_path, monkeypatch, spec)
    compiled = []

    def compile_file(path):
        document = yaml.safe_load(path.read_text())
        observer = document["plugins"]["recorded_mission_evaluation"]["config"]
        assert observer["blueprint"] == {"control_enabled": False}
        atomic = observer["atomic_evaluation"]
        assert atomic["specification"] == spec
        assert atomic["cameras"] == cfg["cameras"]
        assert atomic["capture_hz"] == 10 and atomic["physics_hz"] == 60
        assert atomic["complete_run_at_deadline"] is True
        compiled.append(path)
        return plan()

    native_compiler(monkeypatch, compile_file)
    report = analyze.analyze_batch(tmp_path / "batch.yaml", tmp_path / "analysis", compile_runtime=True)
    row = report["episodes"][0]
    assert compiled == [tmp_path / "analysis/001-runtime/model-evaluation.yaml"]
    assert row["runtime_compile_scope"] == "final_mission_cli_input"
    assert row["runtime_plan_digest"] == "b" * 64
    assert row["runtime_run_yaml"] == str(compiled[0])
    receipt = json.loads((tmp_path / "analysis/001-runtime/cli-input.json").read_text())
    assert row["runtime_identity"] == receipt
    assert receipt["plugins"]["record"]["component"]["identity"] == "plugin://fastsim/record"


def test_runtime_preflight_rejects_geometry_over_native_portable_budget(tmp_path, monkeypatch):
    from fastsim.plan.immutable import PortableValueError, validate_portable_value

    # Model-only YAML is small.  The actual observer's large collision geometry
    # crosses Core's unchanged 100k portable-node boundary after injection.
    spec = dict(parser="fruit/1", sample_id="sample", atoms=[dict(
        kind="fruit_in_plate", geometry=dict(plate=dict(
            support_grid=dict(values_z_m=[[0.] * 1000 for _ in range(101)]),
        )),
    )])
    admitted_fixture(tmp_path, monkeypatch, spec)

    def compile_file(path):
        validate_portable_value(yaml.safe_load(path.read_text()), allow_tuples=False, allow_dataclasses=False)
        return plan()

    native_compiler(monkeypatch, compile_file)
    with pytest.raises(PortableValueError, match="100000 nodes"):
        analyze.analyze_batch(tmp_path / "batch.yaml", tmp_path / "analysis", compile_runtime=True)
    assert not (tmp_path / "analysis/analysis.json").exists()
    assert not (tmp_path / "analysis/001-runtime/cli-input.json").exists()


def test_semantic_analysis_does_not_compile_or_start_an_application(tmp_path, monkeypatch):
    from fastsim_plugin_mission.evaluation import cli_runner

    admitted_fixture(tmp_path, monkeypatch, dict(parser="test/1", sample_id="sample", atoms=[]))

    def forbidden(_episode):
        pytest.fail("semantic analysis must not prepare or execute a runtime")

    monkeypatch.setattr(cli_runner, "prepare_episode_run", forbidden)
    report = analyze.analyze_batch(tmp_path / "batch.yaml", tmp_path / "analysis")
    assert report["episodes"][0]["runtime_compiled"] is False
    assert "runtime_identity" not in report["episodes"][0]
