"""Explicit conversion and stateless checkpoint boundaries, without runtime aliases."""

import asyncio
from types import SimpleNamespace

import pytest
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint
from tools.migrate_actions import convert_actions
from tools.migrate_actions import main as migrate_actions_main
from tools.migrate_blueprint import convert_document, convert_task, main

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime
from fastsim_plugin_mission.plugin import MissionPlugin, _CheckpointBoundary


def action(name):
    return {
        "name": name,
        "type": "move_to_joint_state",
        "robot": "arm",
        "motions": {"move": {"kind": "joints", "robot": "robot", "joints": {"joint1": 0.1}}},
    }


def test_conversion_preserves_action_payloads_order_and_checkpoint_node_ids():
    actions = [action("first"), action("last")]
    before = {
        "scenario": {"behavior": {"task": actions}},
        "plugins": {
            "mission": {
                "config": {"checkpoint": {"enabled": True, "before_action": "last", "path": "/tmp/example.fsc"}}
            }
        },
    }
    result = convert_document(before)
    graph = result["scenario"]["behavior"]["task"]
    order = compile_blueprint(graph).linear_action_nodes()
    assert order == ("first", "last")
    assert [graph[node]["action"] for node in order] == actions
    assert before["scenario"]["behavior"]["task"] == actions
    assert result["plugins"]["mission"]["config"]["checkpoint"]["before_node"] == "last"
    assert "before_action" not in result["plugins"]["mission"]["config"]["checkpoint"]


@pytest.mark.parametrize("document", [[], [action("same"), action("same")], None, {"schema": "mission-blueprint/999"}])
def test_converter_rejects_ambiguous_or_unknown_inputs(document):
    with pytest.raises(ValueError):
        convert_task(document)


@pytest.mark.parametrize("name", ["entry", "actors"])
def test_reserved_action_name_gets_a_node_id_without_rewriting_the_recipe(name):
    original = action(name)
    graph = convert_task([original, action("finish")])
    assert graph["entry"] == f"node_{name}"
    assert graph[f"node_{name}"]["action"] == original
    assert compile_blueprint(graph).linear_action_nodes() == (f"node_{name}", "finish")


def test_checkpoint_conversion_resolves_reserved_action_names_to_node_ids():
    result = convert_document(
        {
            "scenario": {"behavior": {"task": [action("entry")]}},
            "plugins": {"mission": {"config": {"checkpoint": {"before_action": "entry"}}}},
        }
    )
    assert result["plugins"]["mission"]["config"]["checkpoint"] == {"before_node": "node_entry"}


def test_converter_cli_does_not_overwrite_a_reviewed_destination(tmp_path, monkeypatch):
    source, destination = tmp_path / "old.yaml", tmp_path / "new.yaml"
    source.write_text("- {name: example}\n")
    destination.write_text("reviewed content\n")
    monkeypatch.setattr("sys.argv", ["migrate_blueprint", str(source), str(destination)])
    with pytest.raises(FileExistsError):
        main()
    assert destination.read_text() == "reviewed content\n"


def test_converter_cli_rejects_duplicate_yaml_keys_before_writing(tmp_path, monkeypatch):
    source, destination = tmp_path / "old.yaml", tmp_path / "new.yaml"
    source.write_text("schema: mission-blueprint/1\nschema: mission-blueprint/2\n")
    monkeypatch.setattr("sys.argv", ["migrate_blueprint", str(source), str(destination)])
    with pytest.raises(BlueprintCompileError) as error:
        main()
    assert error.value.code == "DUPLICATE_KEY"
    assert not destination.exists()


def test_action_converter_rewrites_core_binding_without_mutating_source():
    from fastsim_plugin_mission.blueprint.compiler import compile_blueprint as compile_native

    original = convert_task([action("run")])
    original["run"]["bindings"] = [{"path": ["motions", "move", "joints", "joint1"],
                                      "type": "number", "value": 0.3}]
    converted = convert_actions(original)
    assert converted["run"]["action"] == {"type": "move_to_joint_state", "robot": "arm", "joints": {"joint1": 0.1}}
    assert converted["run"]["bindings"][0]["path"] == ["joints", "joint1"]
    assert original["run"]["bindings"][0]["path"] == ["motions", "move", "joints", "joint1"]
    assert admit_blueprint(compile_native(converted)).entries[0].unit.motion_list[0].joints == {"joint1": 0.1}


def test_action_converter_cli_rejects_duplicate_keys_before_writing(tmp_path, monkeypatch):
    source, destination = tmp_path / "old.yaml", tmp_path / "new.yaml"
    source.write_text("schema: mission-blueprint/3\nschema: mission-blueprint/3\n")
    monkeypatch.setattr("sys.argv", ["migrate_actions", str(source), str(destination)])
    with pytest.raises(BlueprintCompileError) as error:
        migrate_actions_main()
    assert error.value.code == "DUPLICATE_KEY"
    assert not destination.exists()


def test_action_converter_cli_does_not_overwrite_destination(tmp_path, monkeypatch):
    source, destination = tmp_path / "old.yaml", tmp_path / "new.yaml"
    source.write_text("schema: mission-blueprint/3\nname: example\nentry: done\ndone: {kind: success}\n")
    destination.write_text("reviewed content\n")
    monkeypatch.setattr("sys.argv", ["migrate_actions", str(source), str(destination)])
    with pytest.raises(FileExistsError):
        migrate_actions_main()
    assert destination.read_text() == "reviewed content\n"


class Driver:
    def __init__(self):
        self.executed = []

    def resources(self, node, config):
        return ()

    async def execute(self, node, config, invocation_id):
        self.executed.append(node.id)
        return {}


def test_resume_uses_node_id_and_only_dispatches_the_proven_suffix():
    compiled = compile_blueprint(convert_task([action("first"), action("last")]))
    driver = Driver()
    runtime = BlueprintRuntime(
        compiled, driver, ControlIdentity("run", "mission", "a" * 64, compiled.digest, "execution")
    )
    runtime.resume_before_node("last")
    assert asyncio.run(runtime.run()).status == "succeeded"
    assert driver.executed == ["last"]
    with pytest.raises(BlueprintExecutionError, match="ready stateless serial"):
        runtime.resume_before_node("last")


@pytest.mark.parametrize("extra", [{"inputs": {"target": {"type": "number", "default": 1}}}, {"outputs": {"value": 1}}])
def test_resume_rejects_graph_state_that_the_physical_checkpoint_does_not_restore(extra):
    compiled = compile_blueprint({**convert_task([action("first")]), **extra})
    runtime = BlueprintRuntime(
        compiled, Driver(), ControlIdentity("run", "mission", "a" * 64, compiled.digest, "execution")
    )
    with pytest.raises(BlueprintExecutionError, match="ready stateless serial"):
        runtime.resume_before_node("first")


def test_checkpoint_event_names_authored_node_instead_of_internal_execution_unit(tmp_path):
    async def scenario():
        from tests.plugin.test_fastsim_contract import _binding, _Events

        admitted = admit_blueprint(compile_blueprint(convert_task([action("last")])))
        plugin = MissionPlugin(_binding())
        plugin._events = events = _Events()
        boundary = _CheckpointBoundary("last", tmp_path / "boundary.fsc")
        handle = SimpleNamespace(
            checkpoint_id="cp", source_generation=1, source_tick=2, source_sim_time_s=0.02, capture_record_sequence=3
        )

        async def create():
            return handle

        async def save(actual, path):
            assert actual is handle and path == boundary.path
            return path

        plugin._checkpoint = SimpleNamespace(create=create, save=save)
        await plugin._save_checkpoint_before_node(admitted.units[0], 1, boundary)
        assert events.events[0][1]["before_node"] == "last"

    asyncio.run(scenario())
