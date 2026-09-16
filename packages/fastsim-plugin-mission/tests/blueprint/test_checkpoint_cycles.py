"""Explicit recovery nodes, bounded restore attempts, and fresh cycle activations."""

import asyncio
from collections import Counter

import pytest
from fastsim_plugin_mission_test_support.graphs import action_node
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint

from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime


def motion(**extra):
    return action_node({
            "kind": "joints",
            "robot": "robot",
            "joints": {"joint1": 0.0},
        }, robot="arm", **extra)


def recovery_graph(limit=3):
    return {
        "schema": "mission-blueprint/3",
        "name": "recovery",
        "entry": "save",
        "save": {"kind": "checkpoint", "operation": "save", "checkpoint": "before_move", "next": {"success": ["move"]}},
        "move": motion(next={"success": ["done"], "failure": ["restore"]}),
        "restore": {
            "kind": "checkpoint",
            "operation": "restore",
            "checkpoint": "before_move",
            "max_restores": limit,
            "next": {
                "success": ["move"],
                "failure": ["failed"],
                "exhausted": ["failed"],
            },
        },
        "done": {"kind": "success"},
        "failed": {"kind": "fail", "code": "RECOVERY_EXHAUSTED"},
    }


class Driver:
    def __init__(self, failures=100):
        self.calls = Counter()
        self.failures = failures
        self.generation = 1

    def resources(self, node, config):
        return ()

    async def execute(self, node, config, invocation_id):
        self.calls[node.id] += 1
        if node.kind == "checkpoint":
            if config["operation"] == "restore":
                self.generation += 1
            return {"checkpoint_id": "saved-world", "generation": self.generation}
        if self.calls[node.id] <= self.failures:
            raise BlueprintExecutionError("TARGET_NOT_REACHED", "physical motion changed the scene")
        return {}


def execute(document, driver=None):
    compiled = compile_blueprint(document)
    driver = driver or Driver()
    runtime = BlueprintRuntime(
        compiled,
        driver,
        ControlIdentity("run", "mission", "a" * 64, compiled.digest, "execution"),
    )
    return asyncio.run(runtime.run()), runtime, driver


def test_three_restores_allow_four_action_executions_without_overwriting_checkpoint():
    result, runtime, driver = execute(recovery_graph())
    assert result.error_code == "RECOVERY_EXHAUSTED"
    assert driver.calls == {"save": 1, "move": 4, "restore": 3}
    assert runtime._restore_counts == {("root", runtime.blueprint.digest, "restore"): 3}
    assert runtime._evidence_generation == 4
    moves = [node for node in runtime.snapshot()["nodes"] if node["node_id"] == "move"]
    assert len({node["invocation_id"] for node in moves}) == 4
    assert len({node["domain_id"] for node in moves}) == 4


def test_success_exits_before_using_the_full_restore_budget():
    result, _, driver = execute(recovery_graph(), Driver(failures=1))
    assert result.status == "succeeded"
    assert driver.calls == {"save": 1, "move": 2, "restore": 1}


def test_a_direct_self_edge_reexecutes_the_node_with_fresh_lifecycle_state():
    document = {
        "schema": "mission-blueprint/3",
        "name": "self",
        "entry": "move",
        "move": motion(next={"failure": ["move"]}),
    }
    result, _, driver = execute(document, Driver(failures=2))
    assert result.status == "succeeded"
    assert driver.calls == {"move": 3}


def test_cycles_remain_bounded_by_the_mission_activation_budget():
    document = {
        "schema": "mission-blueprint/3",
        "name": "self",
        "entry": "move",
        "limits": {"max_activations": 4},
        "move": motion(next={"failure": ["move"]}),
    }
    result, _, driver = execute(document)
    assert result.error_code == "ACTIVATION_BUDGET"
    assert driver.calls == {"move": 4}


@pytest.mark.parametrize("value", [0, -1, True, 1.5, "3", None])
def test_restore_budget_requires_a_positive_integer(value):
    with pytest.raises(BlueprintCompileError):
        compile_blueprint(recovery_graph(value))


def test_restore_requires_a_saved_checkpoint_on_every_path():
    document = recovery_graph()
    document["save"]["next"]["failure"] = ["restore"]
    document["restore"]["next"]["success"] = ["done"]
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "CHECKPOINT_NOT_AVAILABLE"


@pytest.mark.parametrize("kind", ["retry", "loop"])
def test_removed_repeat_containers_are_rejected(kind):
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint({"schema": "mission-blueprint/3", "name": "removed", "entry": "old", "old": {"kind": kind}})
    assert error.value.code == "NODE_KIND_REMOVED"


def test_save_nodes_cannot_declare_a_restore_budget():
    document = recovery_graph()
    document["save"]["max_restores"] = 3
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "UNKNOWN_FIELD"


def test_parallel_branches_must_join_before_restoring_the_world():
    document = recovery_graph()
    document["save"]["next"]["success"] = ["move", "other"]
    document["other"] = motion()
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "CHECKPOINT_SCOPE_INVALID"


def test_failed_restore_attempts_consume_the_restore_nodes_own_budget():
    class FailingRestore(Driver):
        async def execute(self, node, config, invocation_id):
            if config.get("operation") == "restore":
                self.calls[node.id] += 1
                raise BlueprintExecutionError("RESTORE_REJECTED", "no physical change")
            return await super().execute(node, config, invocation_id)

    document = recovery_graph(2)
    document["restore"]["next"] = {"failure": ["restore"], "exhausted": ["failed"]}
    result, runtime, driver = execute(document, FailingRestore())
    assert result.error_code == "RECOVERY_EXHAUSTED"
    assert driver.calls == {"save": 1, "move": 1, "restore": 2}
    assert runtime._restore_counts[("root", runtime.blueprint.digest, "restore")] == 2


def test_save_reentry_never_overwrites_the_original_checkpoint():
    document = {
        "schema": "mission-blueprint/3",
        "name": "save-once",
        "entry": "save",
        "save": {"kind": "checkpoint", "operation": "save", "checkpoint": "origin", "next": {"success": ["save"]}},
    }
    result, _, driver = execute(document)
    assert result.error_code == "CHECKPOINT_EXISTS"
    assert driver.calls == {"save": 1}


@pytest.mark.parametrize("identity", [{"generation": 1}, {"checkpoint_id": "another-world"}])
def test_restore_requires_a_new_generation_of_the_same_checkpoint(identity):
    class WrongIdentity(Driver):
        async def execute(self, node, config, invocation_id):
            result = await super().execute(node, config, invocation_id)
            return {**result, **identity} if config.get("operation") == "restore" else result

    result, _, driver = execute(recovery_graph(), WrongIdentity())
    assert result.error_code == "GENERATION_CHANGED"
    assert driver.calls == {"save": 1, "move": 1, "restore": 1}


def test_checkpoint_inside_a_parallel_container_is_rejected():
    document = recovery_graph()
    document["entry"] = "fork"
    document["fork"] = {"kind": "success", "next": {"success": ["container", "other"]}}
    document["container"] = {"kind": "sequence", "children": ["save"]}
    document["other"] = motion()
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "CHECKPOINT_SCOPE_INVALID"


def test_all_match_switch_cannot_hide_parallel_checkpoint_operations():
    document = recovery_graph()
    document["entry"] = "fork"
    document["fork"] = {
        "kind": "switch",
        "match": "all",
        "cases": [
            {"port": "recover", "when": True},
            {"port": "work", "when": True},
        ],
        "default": "empty",
        "next": {"recover": ["save"], "work": ["other"]},
    }
    document["other"] = motion()
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "CHECKPOINT_SCOPE_INVALID"


def test_successful_restore_discards_post_checkpoint_output_bindings():
    document = recovery_graph()
    document["move"]["next"] = {"success": ["restore"]}
    document["restore"]["next"] = {"success": ["done"], "exhausted": ["failed"]}
    document["outputs"] = {"obsolete_motion": {"from": {"node": "move", "output": "result"}}}
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "OUTPUT_NOT_AVAILABLE"


def test_restore_failure_keeps_current_path_output_bindings():
    document = recovery_graph()
    document["move"]["next"] = {"success": ["restore"]}
    document["restore"]["next"] = {"success": ["failed"], "failure": ["done"], "exhausted": ["failed"]}
    document["outputs"] = {"current_motion": {"from": {"node": "move", "output": "result"}}}
    compile_blueprint(document)


def test_restoration_does_not_reset_the_global_activation_or_time_budget():
    document = recovery_graph(100)
    document["limits"] = {"max_activations": 6, "timeout_s": 100}
    driver = Driver()
    compiled = compile_blueprint(document)
    runtime = BlueprintRuntime(
        compiled,
        driver,
        ControlIdentity("run", "mission", "a" * 64, compiled.digest, "execution"),
    )
    deadlines = []
    original = driver.execute

    async def execute_with_deadline(node, config, invocation_id):
        deadlines.append(runtime._deadline)
        return await original(node, config, invocation_id)

    driver.execute = execute_with_deadline
    result = asyncio.run(runtime.run())
    assert result.error_code == "ACTIVATION_BUDGET"
    assert len(set(deadlines)) == 1
    assert driver.calls == {"save": 1, "move": 3, "restore": 2}


def test_identical_subgraph_definitions_keep_distinct_checkpoint_and_restore_budgets():
    subgraph = {
        "entry": "save",
        "save": {"kind": "checkpoint", "operation": "save", "checkpoint": "origin",
                 "next": {"success": ["restore"]}},
        "restore": {"kind": "checkpoint", "operation": "restore", "checkpoint": "origin", "max_restores": 1},
    }
    document = {"schema": "mission-blueprint/3", "name": "calls", "entry": "calls",
                "calls": {"kind": "sequence", "children": ["a", "b"]},
                "a": {"kind": "subgraph", "graph": "first"}, "b": {"kind": "subgraph", "graph": "second"},
                "subgraphs": {"first": subgraph, "second": subgraph}}
    result, runtime, driver = execute(document, Driver(failures=0))
    assert result.status == "succeeded"
    assert driver.calls == {"save": 2, "restore": 2}
    assert len(runtime._restore_counts) == 2
    assert len(runtime._checkpoint_outputs) == 2


def test_restore_back_edge_rejects_external_bindings_that_do_not_survive_restore():
    document = recovery_graph()
    document["save"]["next"] = {"success": ["prepare"]}
    document["prepare"] = {"kind": "success", "next": {"success": ["move"]}}
    document["move"] = {"kind": "subgraph", "graph": "work",
                        "inputs": {"status": {"from": {"node": "prepare", "output": "status"}}},
                        "next": {"success": ["done"], "failure": ["restore"]}}
    document["subgraphs"] = {"work": {"entry": "done", "inputs": {"status": {"type": "string"}},
                                       "done": {"kind": "success"}}}
    with pytest.raises(BlueprintCompileError) as error:
        compile_blueprint(document)
    assert error.value.code == "OUTPUT_NOT_AVAILABLE"
    assert "next round" in error.value.message
