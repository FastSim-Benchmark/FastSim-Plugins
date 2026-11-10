from __future__ import annotations

import asyncio
import hashlib
import json
import tomllib
from dataclasses import replace

import pytest
import yaml
from fastsim.api.scenario import ScenarioSection
from fastsim.config.registry import ComponentManifest
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices, PluginServiceUnavailableError
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission import EVALUATION_PLUGIN_ID
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.factory import evaluation_plugin_factory, plugin_factory
from fastsim_plugin_mission.plugin import MissionExecutionState

from .test_blueprint_plugin import _EvaluationScene, _motion
from .test_fastsim_contract import ROOT, _binding, _Events, _Lifecycle, _Scenario


def _evaluation_binding(config):
    path = ROOT / "src/fastsim_plugin_mission/catalog/mission-evaluation.yaml"
    original = _binding(config=config)
    return replace(
        original, role="data_consumer", bindings=freeze({}),
        component=freeze({
            **dict(original.component), "identity": EVALUATION_PLUGIN_ID,
            "manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
        }),
        access=freeze({"control": {}, "observe": [], "services": []}),
    )


def _program():
    return {"schema": "mission-evaluation/2", "metrics": {
        "placement": {
            "kind": "position_error", "entity_id": "cup", "target": [0, 0, 0], "tolerance": 0.1,
            "score": {"kind": "linear", "full_at": 0, "zero_at": 1},
        },
    }}


def _graph():
    return task_graph(name="read-only", entry="a", nodes={
            "a": {"kind": "evaluation", "metric_id": "placement", "mode": "check"},
            "b": {"kind": "evaluation", "metric_id": "placement", "mode": "check"},
            "c": {"kind": "evaluation", "metric_id": "placement", "mode": "check"},
            "join": {"kind": "join", "mode": "and", "fork": {"node": "a", "port": "success"},
                     "inputs": ["b", "c"]},
            "done": {"kind": "success"},
        }, edges=[
            {"id": "a_b", "from": {"node": "a", "port": "success"}, "to": {"node": "b"}},
            {"id": "a_c", "from": {"node": "a", "port": "success"}, "to": {"node": "c"}},
            {"id": "b_j", "from": {"node": "b", "port": "success"}, "to": {"node": "join", "input": "b"}},
            {"id": "c_j", "from": {"node": "c", "port": "success"}, "to": {"node": "join", "input": "c"}},
            {"id": "j_d", "from": {"node": "join", "port": "success"}, "to": {"node": "done"}},
        ])


def _context(tmp_path, graph, *, program=None, require_report=False):
    binding = _evaluation_binding({"blueprint": {
        "artifact_directory": str(tmp_path), "control_enabled": False, "require_evaluation_pass": require_report,
    }})
    scenario = _Scenario("run-mission", "a" * 64)
    scenario._values[ScenarioSection.SCENE] = freeze({})
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": graph})
    scenario._values[ScenarioSection.EVALUATION] = freeze(_program() if program is None else program)
    scene, events, lifecycle = _EvaluationScene(), _Events(), _Lifecycle()
    # Deliberately no control service, control targets, robot bindings or grants.
    services = PluginServices({
        "scenario.read": scenario, "scene.query": scene, "event.publish": events, "run.lifecycle": lifecycle,
    })
    context = PluginRuntimeContext("run-mission", "a" * 64, binding, services)
    return evaluation_plugin_factory().create(binding), context, scene, lifecycle


@pytest.mark.parametrize("report", [False, True])
def test_read_only_entry_executes_evaluation_fanout_without_control_authority(tmp_path, report):
    async def scenario():
        program = _program()
        if report:
            program["report"] = {
                "boundary": "execution_end", "metrics": ["placement"],
                "aggregate": {"weights": {"placement": 1}, "require_pass": ["placement"], "missing": "error"},
            }
        plugin, context, scene, lifecycle = _context(tmp_path, _graph(), program=program, require_report=report)
        try:
            await plugin.prepare(context)
            assert plugin._control is None
            assert not plugin._task.units
            await plugin.start()
            await asyncio.wait_for(plugin._worker, timeout=2)
            assert plugin.execution_state is MissionExecutionState.SUCCEEDED
            assert scene.reads == 3 + int(report)
            assert len(lifecycle.requests) == 1
            assert lifecycle.requests[0].outcome.value == "succeeded"
            assert (plugin._blueprint.evaluation_report is not None) is report
            journal = json.loads((plugin._blueprint_directory / "execution.json").read_text())
            assert journal["blueprint_definition"]["schema"] == "mission-blueprint/3"
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("graph", [
    task_graph(name="physical", entry="move", nodes={"move": _motion()}, edges=[]),
    [],
])
def test_read_only_entry_rejects_physical_or_legacy_behavior_before_execution(tmp_path, graph):
    async def scenario():
        plugin, context, scene, lifecycle = _context(tmp_path, graph)
        try:
            with pytest.raises((PluginContractError, BlueprintCompileError)):
                await plugin.prepare(context)
            assert scene.reads == 0
            assert lifecycle.requests == []
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_read_only_entry_requires_explicit_report_when_final_pass_is_required(tmp_path):
    async def scenario():
        plugin, context, scene, _ = _context(tmp_path, _graph(), require_report=True)
        try:
            with pytest.raises(PluginContractError, match="evaluation"):
                await plugin.prepare(context)
            assert scene.reads == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("subgraph", [False, True])
def test_maintain_requires_tick_authority_even_with_default_one_sample(tmp_path, subgraph):
    async def scenario():
        graph = _graph()
        graph["b"].update({
            "mode": "maintain", "timeout_s": 1,
            "stop_when": {"node": "c", "event": "settled", "boundary": "logical_completion"},
        })
        graph["c"]["ready_after"] = ["b"]
        if subgraph:
            inner = {key: value for key, value in graph.items() if key not in {"schema", "name"}}
            graph = {"schema": "mission-blueprint/3", "name": "outer", "entry": "call",
                     "call": {"kind": "subgraph", "graph": "inner"}, "subgraphs": {"inner": inner}}
        plugin, context, scene, _ = _context(tmp_path, graph)
        try:
            with pytest.raises(PluginServiceUnavailableError, match="observations"):
                await plugin.prepare(context)
            assert scene.reads == 0
        finally:
            await plugin.close()

    asyncio.run(scenario())


def test_read_only_entry_rejects_motion_configuration_and_factory_identity_swap():
    with pytest.raises(PluginContractError):
        evaluation_plugin_factory().create(_evaluation_binding({"motion_duration_s": 1}))
    with pytest.raises(PluginContractError):
        evaluation_plugin_factory().create(_binding())
    with pytest.raises(PluginContractError):
        plugin_factory().create(_evaluation_binding({"blueprint": {}}))


def test_read_only_manifest_public_validation_and_distribution_identity():
    catalog = ROOT / "src/fastsim_plugin_mission/catalog"
    path = catalog / "mission-evaluation.yaml"
    manifest = yaml.safe_load(path.read_text())
    ComponentManifest.from_mapping(manifest, source=path.name, provider="fastsim-plugin-mission")
    semantics = manifest["semantics"]["plugin"]
    assert semantics["role"] == "data_consumer"
    assert "control" not in semantics
    assert semantics["services"]["required"] == [
        "event.publish", "run.lifecycle", "scenario.read", "scene.query",
        {"service": "scene.command", "when": {"path": "physical_grasp_assist.enabled", "equals": True}},
    ]
    assert semantics["services"]["optional"] == [
        "observations", "render.state.capture", "frame.query", "scene.geometry",
    ]
    assert manifest["defaults"]["physical_grasp_assist"]["enabled"] is False
    index = yaml.safe_load((catalog / "index.yaml").read_text())
    assert index["components"][EVALUATION_PLUGIN_ID]["stable"] == "0.1.48"
    release = index["components"][EVALUATION_PLUGIN_ID]["releases"]["0.1.48"]
    assert release == {"manifest": path.name, "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
    project = tomllib.loads((ROOT / "pyproject.toml").read_text())
    runtime = semantics["runtime"]
    assert manifest["version"] == runtime["distribution_version"] == project["project"]["version"] == "0.1.48"
    assert project["project"]["entry-points"]["fastsim.plugins"][runtime["entry_point"]] == runtime["value"]
    assert evaluation_plugin_factory().descriptor.plugin_id == manifest["id"]
