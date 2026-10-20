"""FastSim alone owns native library binding and simulation resource checks."""

import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from fastsim_plugin_mission.evaluation.batch_config import admit, load_config
from fastsim_plugin_mission.evaluation.cli_runner import command_for
from fastsim_plugin_mission.evaluation.native_binding import bind_source, semantic_inputs


def source():
    return dict(
        schema="fastsim/2", backend="isaaclab",
        scenario=dict(scene={}, behavior=dict(task=dict(entry="done", done=dict(kind="success")))),
        evaluation=dict(atomic_tasks=[dict(
            id="effect", kind="metrics", metrics=dict(position=dict(
                kind="position_error", entity_id="objects.payload", target=[0, 0, 0], tolerance=.05)))]),
    )


def batch(tmp_path, **extra):
    path = tmp_path / "batch.yaml"
    (tmp_path / "source.yaml").write_text(yaml.safe_dump(source()))
    path.write_text(yaml.safe_dump(dict(
        schema="fastsim-evaluation-batch/1", output_directory="results", project="normal.project.yaml",
        model_plugin=dict(use="plugin://fastsim/model-paused@0.1.0"),
        episodes=[dict(id="one", source_yaml="source.yaml")], **extra,
    )))
    return path


def test_ordinary_project_has_no_mission_asset_preflight_or_generated_registry(tmp_path, monkeypatch):
    def forbidden(*args, **kwargs):
        pytest.fail("A plain project must go directly to the normal Core compiler/runtime")
    monkeypatch.setattr("fastsim.config.load_project", forbidden)
    cfg = load_config(batch(tmp_path))
    admitted = admit(cfg["episodes"][0], cfg)
    assert admitted["project"] == str(tmp_path / "normal.project.yaml")
    assert not Path(admitted["project"]).exists()  # Core will report this when it compiles.
    assert admitted["native_binding"] is None
    assert admitted["specification"]["atomic_task_count"] == 1
    assert not list(tmp_path.rglob("*registry*"))
    assert not list(tmp_path.rglob("*asset-preparation*"))


@pytest.mark.parametrize("legacy", ["asset_source", "asset_root"])
def test_removed_mission_asset_preparation_is_explicitly_rejected(tmp_path, legacy):
    with pytest.raises(ValueError, match="no longer prepares simulation assets"):
        load_config(batch(tmp_path, **{legacy: {"root_uri": "s3://unused/"}}))


def test_local_library_paths_are_relative_to_batch_and_core_owns_missing_assets(tmp_path):
    from fastsim.integrations.data_service.client import AssetsError

    cfg = load_config(batch(tmp_path, asset_library="native-library"))
    assert cfg["asset_library"] == str(tmp_path / "native-library")
    path = tmp_path / "source.yaml"
    raw = source(); raw["resource"] = "asset://missing.usd"
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(FileNotFoundError):
        bind_source(path, cfg)
    raw["resource"] = "asset://../escape.usd"; path.write_text(yaml.safe_dump(raw))
    with pytest.raises(AssetsError, match="escapes its library"):
        bind_source(path, cfg)


def test_remote_core_binding_pins_one_snapshot_and_never_leaks_tokens_or_rebinds_latest(tmp_path, monkeypatch):
    calls = []
    snapshot = tmp_path / "immutable" / "version-1"; snapshot.mkdir(parents=True)
    project = snapshot / "project.yaml"; project.write_text("schema: fastsim-project/1\n")
    bound = tmp_path / "bound.yaml"; bound.write_text(yaml.safe_dump(source()))
    token = "PRIVATE-CORE-JOB-TOKEN"
    def create(service, *, asset_library):
        calls.append(("job", service, asset_library))
        return dict(service_url=service, asset_library=asset_library, job_token=token, job_id="job-1",
                    result_library="default-recording-destination")
    def bind(path, *, service_url, asset_library, project_file, token=None):
        calls.append(("bind", service_url, asset_library, token))
        return bound, project, dict(library_id=asset_library, version="version-1", cached_files=10)
    monkeypatch.setattr("fastsim.integrations.data_service.client.create_run_binding", create)
    monkeypatch.setattr("fastsim.integrations.data_service.client.bind_assets", bind)
    cfg = dict(data_service="http://data-service:8080", asset_library="scene-assets")
    path, native_project, receipt = bind_source(bound, cfg)
    assert path == bound and native_project == str(project)
    assert calls == [("job", cfg["data_service"], "scene-assets"),
                     ("bind", cfg["data_service"], "scene-assets", token)]
    assert token not in json.dumps(receipt) and "default-recording-destination" not in json.dumps(receipt)
    assert receipt["version"] == "version-1" and receipt["asset_library_id"] == "scene-assets"
    command = command_for(path, dict(output=str(tmp_path / "episode"), project=native_project, native_binding=receipt))
    assert "--asset-library" not in command
    assert receipt["asset_library"] == str(snapshot)
    assert command[command.index("--project") + 1] == str(project)
    assert "--data-service" not in command and "--result-library" not in command


def test_semantics_and_external_goals_use_the_normal_core_context(tmp_path, monkeypatch):
    requested = []
    goal = tmp_path / "goal.json"; goal.write_text('[{"position": [1,2,3], "quaternion": [1,0,0,0]}]')
    semantic = {"planning_frames": {"entries": {"tool": {"owner_link": "tool-link"}}}}
    def resolve(selector, backend):
        requested.append((selector, backend))
        return SimpleNamespace(manifest=SimpleNamespace(semantics=semantic, identity="robot://test/robot",
                                                        version="1.0.0", digest="a" * 64))
    def resource(uri, *, base_dir):
        requested.append((uri, base_dir))
        return SimpleNamespace(local_path=goal)
    context = SimpleNamespace(registry=SimpleNamespace(resolve=resolve), resolver=SimpleNamespace(resolve=resource))
    monkeypatch.setattr("fastsim.config.load_project", lambda *args, **kw: context)
    raw = source(); raw["scenario"]["scene"]["robots"] = {"arm": {"use": "robot://test/robot@1.0.0"}}
    robots, read_goal, audit = semantic_inputs(raw, "native.project.yaml", {}, source_path=tmp_path / "bound.yaml")
    assert robots["robots.arm"]["semantics"] == semantic
    assert read_goal(str(goal))[0]["position"] == [1, 2, 3]
    assert requested == [("robot://test/robot@1.0.0", "isaaclab"), (str(goal), tmp_path)]
    assert audit["robots.arm"]["owner"] == "fastsim"


def test_core_binds_only_model_run_and_does_not_require_discarded_expert_inputs(tmp_path, monkeypatch):
    monkeypatch.setenv("FASTSIM_ASSETS_CACHE", str(tmp_path / "core-cache"))
    library = tmp_path / "native-library"; library.mkdir()
    (library / "model.usda").write_text("#usda 1.0\n")
    (tmp_path / "normal.project.yaml").write_text("schema: fastsim-project/1\n")
    path = batch(tmp_path, asset_library="native-library")
    raw = source()
    raw["plugins"] = dict(mission=dict(use="plugin://fastsim/mission", config=dict(
        solvers="asset://expert/not-installed.yaml")))
    raw["scenario"]["behavior"]["expert_config"] = "asset://expert/not-installed.json"
    raw["active_resource"] = "asset://model.usda"
    (tmp_path / "source.yaml").write_text(yaml.safe_dump(raw))
    cfg = load_config(path)
    admitted = admit(cfg["episodes"][0], cfg)
    runtime = yaml.safe_load(Path(admitted["run_yaml"]).read_text())
    assert runtime["scenario"]["behavior"] == {} and "mission" not in runtime["plugins"]
    assert runtime["active_resource"] == str(library / "model.usda")
    assert not (library / "expert").exists()
    assert admitted["source_yaml"] == str(tmp_path / "source.yaml")
    assert yaml.safe_load(Path(admitted["source_yaml"]).read_text()) == raw
    assert admitted["native_binding"]["owner"] == "fastsim"
    assert admitted["specification"]["atomic_task_count"] == 1


def test_real_core_cli_compiles_the_same_bound_document_without_random_rebinding(tmp_path, monkeypatch):
    from fastsim.cli import _compile_for_command, _parser
    from fastsim.config import load_project
    from fastsim.integrations.data_service.client import bind_assets

    monkeypatch.setenv("FASTSIM_ASSETS_CACHE", str(tmp_path / "core-cache"))
    project = tmp_path / "project.yaml"
    project.write_text(yaml.safe_dump(dict(
        schema="fastsim-project/1", installed_packages=False, trusted_roots=[str(tmp_path)],
    )))
    fixed = tmp_path / "model-evaluation.yaml"
    fixed.write_text(yaml.safe_dump(dict(
        schema="fastsim/2", name="fixed-native-plan", backend="isaaclab",
        scenario=dict(scene={}, behavior={}), plugins={},
    )))
    expected = load_project(fixed, project_file=project).compiler().compile_file(fixed).execution_plan.digest
    rebound, _, _ = bind_assets(
        fixed, service_url=None, asset_library=str(tmp_path), project_file=project,
    )
    changed = load_project(rebound, project_file=project).compiler().compile_file(rebound).execution_plan.digest
    assert changed != expected  # A random source-copy path changes native provenance.
    episode = dict(output=str(tmp_path), project=str(project), native_binding=dict(asset_library=str(tmp_path)))
    command = command_for(fixed, episode)
    assert "asset://" not in fixed.read_text()
    assert not {"--asset-library", "--data-service", "--result-library"} & set(command)
    args = _parser().parse_args(command[3:])
    assert _compile_for_command(args).digest == expected
