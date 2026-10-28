"""Independent Runs keep separate environment journals and immutable source bytes."""

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path

import pytest
import yaml

from fastsim.plugins import PluginRuntimeContext, PluginStopReason
from fastsim_plugin_mission.evaluation import batch_config, native_binding
from fastsim_plugin_mission.evaluation.production import bind_environment_outputs, model_run
from test_button_fluid_effect import AUTHORED_JOINT, EMITTER, ENTITY, Scene, setup


def authored_run(tmp_path):
    source = dict(schema="fastsim/2", name="anonymous-task", scenario=dict(
        scene={}, behavior=dict(task=dict(entry="source-action"))))
    config = dict(model_plugin=dict(use="plugin://fastsim/model-paused"), environment_plugins=dict(
        liquid=dict(use="plugin://fastsim/button-fluid-environment", config=dict(
            entity_id=ENTITY, joint_id=AUTHORED_JOINT, emitter_id=EMITTER,
            press_threshold_m=.0002, output_directory="coffee-journals", poll_s=.001))))
    path = model_run(source, config, tmp_path / "unscoped.yaml")
    return path, source, config


@pytest.mark.asyncio
async def test_two_episodes_prepare_real_environment_plugins_without_reusing_event_files(tmp_path):
    run, source, config = authored_run(tmp_path)
    original, before = run.read_bytes(), deepcopy(config)
    targets = []
    for index in (1, 2):
        scoped, receipt = bind_environment_outputs(
            run, episode_id=f"scene-{index}", output_directory=tmp_path / "batch",
            config_base=tmp_path, cache_directory=tmp_path / "derived")
        definition = yaml.safe_load(scoped.read_text())["plugins"]["liquid"]
        output = Path(definition["config"]["output_directory"])
        assert output.is_relative_to(tmp_path / "coffee-journals")
        assert receipt["plugins"][0]["configured_output_directory"] == "coffee-journals"
        assert receipt["plugins"][0]["output_directory"] == str(output)
        scene = Scene()
        scene.static = replace(scene.static, run_id=f"run-{index}")
        scene.dynamic = replace(scene.dynamic, run_id=f"run-{index}")
        plugin, context, _, fluid, _ = setup(tmp_path, config=definition["config"], scene=scene)
        context = PluginRuntimeContext(f"run-{index}", context.plan_digest, context.binding, context.services)
        await plugin.prepare(context)
        scene.advance(.001)
        await plugin._sample()
        await plugin.stop(PluginStopReason.COMPLETED)
        await plugin.close()
        assert fluid.calls == [(EMITTER, True), (EMITTER, False)]
        events = [json.loads(line) for line in (output / "button-fluid-events.jsonl").read_text().splitlines()]
        assert events and {event["run_id"] for event in events} == {f"run-{index}"}
        targets.append((scoped, output))
    assert targets[0][0] != targets[1][0] and targets[0][1] != targets[1][1]
    assert run.read_bytes() == original and config == before
    assert source["scenario"]["behavior"]["task"] == dict(entry="source-action")


def test_scope_is_deterministic_and_distinguishes_batches_and_effects(tmp_path):
    run, _, _ = authored_run(tmp_path)
    document = yaml.safe_load(run.read_text())
    document["plugins"]["second"] = deepcopy(document["plugins"]["liquid"])
    run.write_text(yaml.safe_dump(document))
    kwargs = dict(episode_id="../same/sample", config_base=tmp_path, cache_directory=tmp_path / "derived")
    first, a = bind_environment_outputs(run, output_directory=tmp_path / "batch-a", **kwargs)
    repeated, b = bind_environment_outputs(run, output_directory=tmp_path / "batch-a", **kwargs)
    other, c = bind_environment_outputs(run, output_directory=tmp_path / "batch-b", **kwargs)
    assert first == repeated and a == b and first != other
    assert len({item["output_directory"] for item in a["plugins"] + c["plugins"]}) == 4
    assert all(Path(item["output_directory"]).is_relative_to(tmp_path / "coffee-journals")
               for item in a["plugins"] + c["plugins"])


@pytest.mark.parametrize("explicit_run", [False, True])
def test_batch_admission_keeps_source_and_runtime_output_provenance_per_episode(tmp_path, monkeypatch, explicit_run):
    run, source, config = authored_run(tmp_path)
    source_path = tmp_path / "source.yaml"
    source_path.write_text(yaml.safe_dump(source))
    source_bytes, runtime_bytes = source_path.read_bytes(), run.read_bytes()
    config.update(config_path=str(tmp_path / "batch.yaml"), config_sha256="f" * 64,
                  output_directory=str(tmp_path / "batch"), project=str(tmp_path / "project.yaml"))
    monkeypatch.setattr(native_binding, "bind_source", lambda path, cfg: (path, cfg["project"], None))
    monkeypatch.setattr(native_binding, "semantic_inputs", lambda *args, **kwargs: ({}, None, {}))
    monkeypatch.setattr(batch_config, "compile_spec", lambda *args, **kwargs: dict(atoms=[]))
    admitted = []
    for index in (1, 2):
        episode = dict(id=f"episode-{index}", duration_s=10, source_yaml=str(source_path))
        if explicit_run:
            episode["run_yaml"] = str(run)
        admitted.append(batch_config.admit(episode, config))
    assert admitted[0]["run_yaml"] != admitted[1]["run_yaml"]
    for item in admitted:
        binding = item["environment_output_bindings"]
        assert binding["episode_id"] == item["id"]
        assert item["specification"]["provenance"]["environment_outputs"] == binding
        assert "derived_from" in item["provenance"]["run_yaml"]
    assert source_path.read_bytes() == source_bytes and run.read_bytes() == runtime_bytes


def test_other_environment_plugins_and_runs_without_effects_are_unchanged(tmp_path):
    path = tmp_path / "run.yaml"
    path.write_text(yaml.safe_dump(dict(plugins=dict(other=dict(use="plugin://vendor/effect",
        config=dict(output_directory="keep-this-value"))))))
    original = path.read_bytes()
    result, receipt = bind_environment_outputs(path, episode_id="one", output_directory=tmp_path / "batch",
        config_base=tmp_path, cache_directory=tmp_path / "derived")
    assert result == path and receipt is None and path.read_bytes() == original


@pytest.mark.parametrize("directory", [None, "", "s3://bucket/environment"])
def test_effect_output_must_be_a_local_directory(tmp_path, directory):
    run, _, _ = authored_run(tmp_path)
    document = yaml.safe_load(run.read_text())
    document["plugins"]["liquid"]["config"]["output_directory"] = directory
    run.write_text(yaml.safe_dump(document))
    with pytest.raises(ValueError, match="local directory"):
        bind_environment_outputs(run, episode_id="one", output_directory=tmp_path / "batch",
            config_base=tmp_path, cache_directory=tmp_path / "derived")
