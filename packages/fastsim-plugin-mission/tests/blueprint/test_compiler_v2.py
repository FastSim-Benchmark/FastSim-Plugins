"""The edge graph contract is independent from version-1 container execution."""

from __future__ import annotations

import copy
from dataclasses import FrozenInstanceError

import pytest

from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict, compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError

METRICS = {"distance": {"value_type": "number", "has_score": True, "has_pass": True}}


def graph(nodes, edges=(), *, entry="a", **other):
    return {"schema": "mission-blueprint/2", "name": "uniform", "entry": entry,
            "nodes": nodes, "edges": list(edges), **other}


def edge(start, end, port="success", slot=None, name=None):
    return {"id": name or f"{start}_{port}_{end}", "from": {"node": start, "port": port},
            "to": {"node": end, **({"input": slot} if slot is not None else {})}}


def evaluation(mode="check", **fields):
    return {"kind": "evaluation", "metric_id": "distance", "mode": mode, **fields}


def joint(**fields):
    return {"kind": "motion", "robot": "robot_a",
            "motion": {"kind": "joints", "arm": "left", "joints": {"j1": 0.1}}, **fields}


def fork(mode="and"):
    return graph({"a": {"kind": "success"}, "b": evaluation(), "c": evaluation(),
                  "j": {"kind": "join", "mode": mode, "fork": {"node": "a", "port": "success"},
                        "inputs": ["left", "right"]}, "d": {"kind": "success"}},
                 [edge("a", "b"), edge("a", "c"), edge("b", "j", slot="left"),
                  edge("c", "j", slot="right"), edge("j", "d")])


def compile_(document):
    return compile_blueprint(document, metric_descriptors=METRICS)


def reject(document, code):
    with pytest.raises(BlueprintCompileError) as caught:
        compile_(document)
    assert caught.value.code == code
    assert caught.value.path.startswith("$")
    return caught.value


@pytest.mark.parametrize("mode", ["and", "or"])
def test_fork_join_preserves_control_edges_and_immutable_branch_ownership(mode):
    document = fork(mode)
    result = compile_(document)
    assert result.schema == "mission-blueprint/2"
    assert len(result.edges) == 5
    assert dict(result.joins["j"].branches) == {"left": "b", "right": "c"}
    assert dict(result.joins["j"].owned_nodes) == {"left": ("b",), "right": ("c",)}
    assert result.joins["j"].mode == mode
    assert compile_(blueprint_to_dict(result)).digest == result.digest
    document["edges"][0]["to"]["node"] = "d"
    assert result.edges[0].to_node == "b"
    with pytest.raises(TypeError):
        result.joins["j"].branches["left"] = "d"
    with pytest.raises(FrozenInstanceError):
        result.edges[0].to_node = "d"


def test_evaluation_is_an_independent_leaf_with_no_control_admission_inventory():
    result = compile_(graph({"a": evaluation("await", timeout_s=5), "b": evaluation(), "c": evaluation()},
                            [edge("a", "b"), edge("a", "c")]))
    assert result.leaves == ()
    assert result.joins == {}
    assert result.nodes["a"].kind == "evaluation"
    assert result.nodes["a"].config["stable_ticks"] == 1
    assert result.nodes["a"].outputs["passed"] == "boolean"


def test_action_and_motion_keep_existing_codec_and_success_failure_continuations():
    action = {"kind": "action", "action": {"name": "move", "type": "move_to_joint_state", "robot": "robot_a",
              "motions": {"move": joint()["motion"]}}}
    result = compile_(graph({"a": action, "e": evaluation(), "r": joint(), "done": {"kind": "success"}},
                            [edge("a", "e"), edge("a", "r", "failure"), edge("r", "e"), edge("e", "done")]))
    assert {leaf.kind for leaf in result.leaves} == {"action", "motion"}
    assert result.nodes["a"].action.motion_list[0].joints == {"j1": 0.1}
    assert result.nodes["r"].motion.joints == {"j1": 0.1}


def test_recovery_alternative_shares_one_input_without_becoming_a_third_parallel_branch():
    document = fork()
    document["nodes"]["recover"] = joint()
    document["edges"] += [edge("b", "recover", "failure"), edge("recover", "j", slot="left")]
    result = compile_(document)
    assert set(result.joins["j"].owned_nodes["left"]) == {"b", "recover"}
    assert len(result.joins["j"].branches) == 2


def test_nested_forks_rejoin_before_outer_join():
    document = fork()
    document["nodes"].update({"p": evaluation(), "q": evaluation(),
        "inner": {"kind": "join", "mode": "or", "fork": {"node": "b", "port": "success"},
                  "inputs": ["p", "q"]}})
    document["edges"] = [item for item in document["edges"] if item["id"] != "b_success_j"]
    document["edges"] += [edge("b", "p"), edge("b", "q"), edge("p", "inner", slot="p"),
                          edge("q", "inner", slot="q"), edge("inner", "j", slot="left")]
    result = compile_(document)
    assert set(result.joins["j"].owned_nodes["left"]) == {"b", "p", "q", "inner"}
    assert set(result.joins["inner"].branches.values()) == {"p", "q"}


@pytest.mark.parametrize("kind,fields", [
    ("retry", {"body": "body", "recover": "recover", "max_attempts": 2, "retry_on": ["EVALUATION_FAILED"]}),
    ("loop", {"body": "body", "condition": False, "max_iterations": 3}),
    ("foreach", {"body": "body", "items": [1, 2], "item_type": "number", "max_items": 2}),
])
def test_bounded_container_body_has_independent_edge_flow_and_scope(kind, fields):
    document = fork()
    inner = document["nodes"]
    inner["body"] = inner.pop("a")
    inner["j"]["fork"]["node"] = "body"
    for item in document["edges"]:
        if item["from"]["node"] == "a":
            item["from"]["node"] = "body"
    inner["a"] = {"kind": kind, **fields}
    if kind == "retry":
        inner["recover"] = {"kind": "success"}
    result = compile_(document)
    assert result.nodes["body"].scope == ("root", "a", "body")
    assert result.nodes["d"].scope == result.nodes["body"].scope
    assert result.nodes["a"].scope == ("root",)


def test_subgraphs_inherit_v2_and_keep_invocation_data_exports_scoped():
    child = fork()
    child["outputs"] = {"value": {"from": {"node": "b", "output": "value"}}}
    definition = {key: value for key, value in child.items() if key in {"entry", "nodes", "edges", "outputs"}}
    document = graph({"a": {"kind": "subgraph", "graph": "child"}}, subgraphs={"child": definition},
                     outputs={"value": {"from": {"node": "a", "output": "value"}}})
    result = compile_(document)
    assert result.subgraphs["child"].schema == "mission-blueprint/2"
    assert result.output_types == {"value": "number"}
    assert compile_(blueprint_to_dict(result)).digest == result.digest


def test_and_exports_all_branches_but_or_cannot_promise_losing_branch_data():
    document = fork()
    document["outputs"] = {"value": {"from": {"node": "b", "output": "value"}}}
    assert compile_(document).output_types == {"value": "number"}
    document["nodes"]["j"]["mode"] = "or"
    reject(document, "OUTPUT_NOT_AVAILABLE")


def test_recovery_path_does_not_promise_failed_measurement_output():
    document = fork()
    document["nodes"]["recover"] = {"kind": "success"}
    document["edges"] += [edge("b", "recover", "failure"), edge("recover", "j", slot="left")]
    document["outputs"] = {"value": {"from": {"node": "b", "output": "value"}}}
    reject(document, "OUTPUT_NOT_AVAILABLE")


def test_sibling_bindings_cannot_read_outputs_before_join():
    document = fork()
    document["nodes"]["c"] = joint(bindings=[{"path": ["joints", "j1"], "type": "number",
                                              "value": {"from": {"node": "b", "output": "value"}}}])
    reject(document, "OUTPUT_NOT_AVAILABLE")


def test_data_after_join_can_bind_to_motion_without_changing_resource_identity():
    document = fork()
    document["nodes"]["d"] = joint(bindings=[{"path": ["joints", "j1"], "type": "number",
                                              "value": {"from": {"node": "b", "output": "value"}}}])
    result = compile_(document)
    assert result.nodes["d"].motion.arm == "left"
    document["nodes"]["d"]["bindings"][0]["path"] = ["arm"]
    reject(document, "BINDING_AUTHORITY_CHANGE")


def test_unjoined_parallel_paths_cannot_merge_at_an_ordinary_node():
    reject(graph({key: {"kind": "success"} for key in ("a", "b", "c", "d")},
                 [edge("a", "b"), edge("a", "c"), edge("b", "d"), edge("c", "d")]),
           "PARALLEL_MERGE_REQUIRED")


def test_parallel_branch_cannot_skip_its_inner_join_or_enter_another_fork():
    document = fork()
    document["nodes"].update({"p": evaluation(), "q": evaluation()})
    document["edges"] += [edge("b", "p", "failure"), edge("b", "q", "failure"),
                          edge("p", "j", slot="left"), edge("q", "j", slot="left")]
    reject(document, "JOIN_SCOPE_INVALID")


@pytest.mark.parametrize("mutation,code", [
    (lambda doc: doc["edges"].append(copy.deepcopy(doc["edges"][0])), "EDGE_ID_DUPLICATE"),
    (lambda doc: doc["edges"].append({**copy.deepcopy(doc["edges"][0]), "id": "duplicate"}), "EDGE_DUPLICATE"),
    (lambda doc: doc["edges"][0]["from"].update(port="done"), "CONTROL_PORT_INVALID"),
    (lambda doc: doc["edges"][0]["to"].update(node="missing"), "NODE_NOT_FOUND"),
    (lambda doc: doc["edges"][0]["to"].update(input="bad"), "JOIN_INPUT_INVALID"),
    (lambda doc: doc["edges"][2]["to"].pop("input"), "JOIN_INPUT_INVALID"),
    (lambda doc: doc["edges"][3]["to"].update(input="left"), "JOIN_INPUT_AMBIGUOUS"),
    (lambda doc: doc["nodes"]["j"].update(inputs=["left", "left"]), "JOIN_INPUT_DUPLICATE"),
    (lambda doc: doc["nodes"]["j"].update(inputs=["left", "right", "unused"]), "JOIN_INPUT_COUNT"),
    (lambda doc: doc["nodes"]["j"]["fork"].update(node="b"), "JOIN_FORK_INVALID"),
    (lambda doc: doc["nodes"]["j"].update(mode="all"), "JOIN_INVALID"),
    (lambda doc: doc["nodes"]["b"].update(on_success="d"), "V2_EDGE_REQUIRED"),
    (lambda doc: doc["nodes"].update(unreachable={"kind": "success"}), "NODE_UNREACHABLE"),
    (lambda doc: doc["edges"].append(edge("d", "a")), "CONTROL_CYCLE"),
])
def test_invalid_edges_and_join_ownership_are_rejected(mutation, code):
    document = fork()
    mutation(document)
    reject(document, code)


@pytest.mark.parametrize("node,code", [
    (evaluation("unknown"), "EVALUATION_MODE_INVALID"),
    (evaluation("await"), "FIELD_REQUIRED"),
    (evaluation("maintain", timeout_s=1), "FIELD_REQUIRED"),
    (evaluation("check", stable_ticks=2), "UNKNOWN_FIELD"),
    (evaluation("await", timeout_s=1, stable_ticks=0), "BUDGET_INVALID"),
    (evaluation("check", metric_id="missing"), "METRIC_NOT_FOUND"),
])
def test_evaluation_modes_preserve_explicit_pass_and_bounded_wait(node, code):
    reject(graph({"a": node}), code)


def test_score_only_metric_cannot_be_used_as_pass_fail_evaluation():
    with pytest.raises(BlueprintCompileError) as caught:
        compile_blueprint(graph({"a": evaluation()}),
                          metric_descriptors={"distance": {"value_type": "number", "has_pass": False}})
    assert caught.value.code == "METRIC_PASS_REQUIRED"


def lifecycle_graph():
    document = fork()
    document["nodes"]["b"] = joint(ready_after=["c"])
    document["nodes"]["c"] = evaluation("maintain", stop_when={"node": "b", "event": "settled",
                                                                 "boundary": "logical_completion"})
    return document


def test_readiness_and_logical_deadline_are_separate_from_control_edges():
    result = compile_(lifecycle_graph())
    assert result.nodes["b"].config["ready_after"] == ("c",)
    assert result.nodes["c"].config["stop_when"]["boundary"] == "logical_completion"
    assert len(result.edges) == 5


@pytest.mark.parametrize("mutation,code", [
    (lambda doc: doc["nodes"]["c"]["stop_when"].update(boundary="strict_physical"), "CAPABILITY_UNAVAILABLE"),
    (lambda doc: doc["nodes"]["c"]["stop_when"].update(event="started"), "LIFECYCLE_EVENT_INVALID"),
    (lambda doc: doc["nodes"]["c"]["stop_when"].update(node="c"), "LIFECYCLE_SCOPE_INVALID"),
    (lambda doc: doc["nodes"]["c"]["stop_when"].update(node="d"), "LIFECYCLE_SCOPE_INVALID"),
    (lambda doc: doc["nodes"]["c"]["stop_when"].update(node="missing"), "NODE_NOT_FOUND"),
    (lambda doc: doc["nodes"]["b"].update(ready_after=["c", "c"]), "NODE_REFERENCE_DUPLICATE"),
    (lambda doc: doc["nodes"]["c"].update(ready_after=["b"]), "READY_TARGET_INVALID"),
])
def test_lifecycle_requires_same_fork_evidence_and_supported_boundary(mutation, code):
    document = lifecycle_graph()
    mutation(document)
    reject(document, code)


def test_version_one_does_not_reinterpret_evaluate_or_grow_edge_semantics():
    document = {"schema": "mission-blueprint/1", "name": "old", "entry": "a",
                "nodes": {"a": {"kind": "evaluate", "metric_id": "distance"}}}
    result = compile_(document)
    assert result.nodes["a"].kind == "evaluate"
    assert result.edges == ()
    assert result.joins == {}
    document["edges"] = []
    reject(document, "UNKNOWN_FIELD")


def test_logical_fanout_can_queue_with_one_slot_per_motion_and_evaluation_pool():
    document = fork()
    document["nodes"]["b"] = joint()
    document["limits"] = {"max_parallel": 1}
    assert len(compile_(document).edges) == 5
    document["nodes"]["c"] = joint()
    assert len(compile_(document).leaves) == 2


def test_successful_dead_end_is_closed_failure_for_an_explicit_join():
    document = fork()
    document["nodes"].update({"p": {"kind": "success"}, "q": {"kind": "success"}})
    document["edges"] = [item for item in document["edges"] if item["id"] != "b_success_j"]
    document["edges"] += [edge("b", "p"), edge("b", "q"), edge("b", "j", "failure", "left")]
    # The only actual left-slot arrival is failure; successful inner fan-out
    # completion cannot fabricate a successful arrival at the outer join.
    document["outputs"] = {"value": {"from": {"node": "c", "output": "value"}}}
    reject(document, "OUTPUT_NOT_AVAILABLE")


def test_two_mutually_exclusive_forks_can_continue_at_the_same_ordinary_node():
    document = graph({"a": evaluation(), **{key: {"kind": "success"} for key in ["p", "q", "r", "s", "d"]},
                      "j1": {"kind": "join", "mode": "and", "fork": {"node": "a", "port": "success"},
                             "inputs": ["p", "q"]},
                      "j2": {"kind": "join", "mode": "or", "fork": {"node": "a", "port": "failure"},
                             "inputs": ["r", "s"]}},
                     [edge("a", "p"), edge("a", "q"), edge("a", "r", "failure"), edge("a", "s", "failure"),
                      edge("p", "j1", slot="p"), edge("q", "j1", slot="q"),
                      edge("r", "j2", slot="r"), edge("s", "j2", slot="s"), edge("j1", "d"), edge("j2", "d")])
    assert set(compile_(document).joins) == {"j1", "j2"}


def test_same_branch_cannot_claim_two_distinct_join_input_slots():
    document = fork()
    document["edges"] = [item for item in document["edges"] if item["id"] != "c_success_j"]
    document["edges"] += [edge("b", "j", "failure", "right")]
    reject(document, "JOIN_INPUT_UNREACHABLE")


def test_control_edges_cannot_enter_or_leave_retry_body_scope():
    document = graph({"a": {"kind": "retry", "body": "inside", "max_attempts": 2, "retry_on": ["FAILED"]},
                      "inside": evaluation(), "done": {"kind": "success"}},
                     [edge("a", "done"), edge("inside", "done")])
    reject(document, "SCOPE_CROSSING")


def test_lifecycle_targets_cannot_be_conditional_descendants_that_might_never_start():
    document = lifecycle_graph()
    document["nodes"]["later"] = joint()
    document["edges"] += [edge("b", "later", "failure")]
    document["nodes"]["c"]["stop_when"]["node"] = "later"
    reject(document, "LIFECYCLE_SCOPE_INVALID")


def test_readiness_dependency_cycle_is_rejected_before_dispatch():
    document = fork()
    document["nodes"]["b"] = evaluation("await", timeout_s=1, ready_after=["c"])
    document["nodes"]["c"] = evaluation("await", timeout_s=1, ready_after=["b"])
    reject(document, "LIFECYCLE_CYCLE")


def test_subgraph_recursion_and_unbounded_back_edges_remain_rejected():
    recursive = {"entry": "call", "nodes": {"call": {"kind": "subgraph", "graph": "recursive"}}, "edges": []}
    reject(graph({"a": {"kind": "subgraph", "graph": "recursive"}}, subgraphs={"recursive": recursive}),
           "SUBGRAPH_RECURSION")


def test_v2_legacy_evaluate_still_exposes_false_as_data_instead_of_a_failure_branch():
    document = graph({"a": {"kind": "evaluate", "metric_id": "distance"}, "b": joint(bindings=[
        {"path": ["joints", "j1"], "type": "number", "value": {"from": {"node": "a", "output": "value"}}}])},
        [edge("a", "b")])
    assert compile_(document).nodes["a"].kind == "evaluate"
