from __future__ import annotations

import copy

import pytest
from fastsim_plugin_mission_test_support.graphs import action_node, task_graph
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint

from fastsim_plugin_mission.blueprint.codec import dumps_blueprint, loads_blueprint
from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError


def blueprint(nodes, *, entry="node_entry", **fields):
    return task_graph(name="inspection", entry=entry, nodes=nodes, **fields)


def joint(robot="robot_a", arm="left"):
    return action_node({"kind": "joints", "robot": "robot", "joints": {"joint_1": 0.1}}, robot=robot)


def source(node, output="passed"):
    return {"from": {"node": node, "output": output}}


METRICS = {"distance": {"value_type": "number", "has_score": True, "has_pass": True}}


@pytest.mark.parametrize("name", ["status", "error", "result"])
@pytest.mark.parametrize("scope", ["root", "subgraph"])
def test_graph_exports_cannot_replace_execution_outcome_ports(name, scope):
    nodes = {"node_entry": {"kind": "success"}}
    if scope == "root":
        document = blueprint(nodes, outputs={name: {"literal": "forged"}})
        expected_path = f"$.outputs.{name}"
    else:
        document = blueprint(
            {"node_entry": {"kind": "subgraph", "graph": "inspect"}},
            subgraphs={"inspect": {"entry": "node_entry", "nodes": nodes, "outputs": {name: {"literal": "forged"}}}},
        )
        expected_path = f"$.subgraphs.inspect.outputs.{name}"
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "OUTPUT_NAME_RESERVED"
    assert captured.value.path == expected_path


def test_custom_root_and_subgraph_exports_preserve_execution_outcome_port_types():
    document = blueprint(
        {"node_entry": {"kind": "subgraph", "graph": "inspect"}},
        subgraphs={"inspect": {
            "entry": "done", "nodes": {"done": {"kind": "success"}}, "outputs": {"measurement": 0.25},
        }},
        outputs={"measurement": source("node_entry", "measurement")},
    )
    result = compile_blueprint(document)
    assert dict(result.output_types) == {"measurement": "number"}
    assert dict(result.subgraphs["inspect"].output_types) == {"measurement": "number"}
    assert dict(result.nodes["node_entry"].outputs) == {
        "status": "string", "error": "object", "result": "object", "measurement": "number",
    }


def test_evaluator_branch_and_fixed_action_compile_as_structured_graph():
    document = blueprint(
        {
            "node_entry": {"kind": "sequence", "children": ["read", "choose"]},
            "read": {"kind": "evaluate", "metric_id": "distance"},
            "choose": {"kind": "branch", "condition": source("read"), "if_true": "move", "if_false": "bad"},
            "move": {
                "kind": "action",
                "action": {
                    "name": "move",
                    "type": "move_to_joint_state",
                    "robot": "robot_a",
                    "motions": {
                        "move": {"kind": "joints", "robot": "robot", "joints": {"joint_1": 0.5}},
                    },
                },
            },
            "bad": {"kind": "fail", "code": "TARGET_REJECTED"},
        }
    )
    result = compile_blueprint(document, metric_descriptors=METRICS)
    assert result.nodes["node_entry"].kind == "sequence"
    assert result.nodes["move"].action.motion_list[0].name == "move"
    assert len(result.leaves) == 1
    assert result.leaves[0].node_id == "move"
    assert result.nodes["move"].scope != result.nodes["read"].scope


def test_scalar_binding_uses_typed_input_and_preserves_authority():
    motion = joint()
    motion["bindings"] = [{"path": ["motions", "move", "joints", "joint_1"],
        "type": "number", "value": {"input": "target"}}]
    result = compile_blueprint(blueprint({"entry": motion}, inputs={"target": {"type": "number", "default": 0.4}}))
    assert result.nodes["node_entry"].action.motion_list[0].joints["joint_1"] == 0.1
    for path in (["robot"], ["motions", "move", "joints"]):
        broken = copy.deepcopy(motion)
        broken["bindings"][0]["path"] = path
        broken["bindings"][0]["type"] = "string" if path[-1] == "robot" else "object"
        with pytest.raises(BlueprintCompileError) as captured:
            compile_blueprint(blueprint({"entry": broken}, inputs={"target": {"type": "number"}}))
        assert captured.value.code in {"BINDING_AUTHORITY_CHANGE", "BINDING_CONTAINER_FORBIDDEN"}


@pytest.mark.parametrize("join", ["all", "all_settled", "any_success"])
def test_parallel_keeps_independent_branches(join):
    result = compile_blueprint(
        blueprint(
            {
                "node_entry": {"kind": "parallel", "branches": ["left", "right", "other"], "join": join},
                "left": joint(),
                "right": joint(arm="right"),
                "other": joint(robot="robot_b"),
            }
        )
    )
    assert (
        result.joins["node_entry_join"].mode == {"all": "and", "any_success": "or", "all_settled": "all_settled"}[join]
    )
    assert len(result.leaves) == 3


def test_recovery_loop_foreach_subgraph_and_wait_have_bounded_contracts():
    document = blueprint(
        {
            "node_entry": {"kind": "sequence", "children": ["retry", "loop", "each", "call", "wait"]},
            "retry": {"kind": "sequence", "children": ["attempt"], "on_failure": "recover"},
            "attempt": joint(),
            "recover": {**joint(arm="gripper"), "on_success": "retry"},
            "loop": {"kind": "sequence", "children": ["observe"], "on_success": "loop_condition"},
            "observe": {"kind": "evaluate", "metric_id": "distance"},
            "each": {"kind": "foreach", "body": "sample", "items": [0.1, 0.3], "max_items": 4, "item_type": "number"},
            "sample": {
                **joint(),
                "bindings": [{"path": ["motions", "move", "joints", "joint_1"],
                    "type": "number", "value": {"local": "item"}}],
            },
            "call": {"kind": "subgraph", "graph": "inspect"},
            "wait": {"kind": "wait", "metric_id": "distance", "timeout_s": 4, "stable_ticks": 2},
            "loop_condition": {
                "kind": "branch",
                "condition": source("observe"),
                "if_true": "loop",
                "if_false": "loop_finished",
            },
            "loop_finished": {"kind": "success"},
        },
        subgraphs={
            "inspect": {
                "entry": "inside",
                "nodes": {"inside": {"kind": "evaluate", "metric_id": "distance"}},
                "outputs": {"passed": source("inside")},
            }
        },
    )
    result = compile_blueprint(document, metric_descriptors=METRICS)
    assert result.nodes["call"].outputs["passed"] == "boolean"
    assert result.nodes["each"].config["max_items"] == 4
    assert result.subgraphs["inspect"].output_types["passed"] == "boolean"
    assert compile_blueprint(blueprint_to_dict(result), metric_descriptors=METRICS).digest == result.digest


def test_empty_foreach_and_initial_false_loop_remain_valid():
    document = blueprint(
        {
            "node_entry": {"kind": "sequence", "children": ["each", "loop"]},
            "each": {"kind": "foreach", "body": "item", "items": [], "max_items": 1},
            "item": joint(),
            "loop": {"kind": "branch", "condition": False, "if_true": 'body', "if_false": 'loop_finished'},
            "body": {**joint(), "on_success": 'loop'},

            'loop_finished': {"kind": "success"},
        }
    )
    result = compile_blueprint(document)
    assert result.nodes["each"].config["items"] == ()
    assert result.nodes["loop"].kind == "switch"


@pytest.mark.parametrize("count", [0, 1, 2, 16, 17])
def test_coordinated_motion_is_rejected_regardless_of_member_count(count):
    document = blueprint({"node_entry": {
        "kind": "coordinated_motion", "timeout_s": 1,
        "motions": [{"id": f"member_{index}", "robot": f"robot_{index}",
                     "motion": joint()["action"]["motions"]["move"]} for index in range(count)],
    }})
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "ACTION_REQUIRED"
    assert captured.value.path == "$.node_entry.kind"


@pytest.mark.parametrize("kind", ["motion", "coordinated_motion"])
@pytest.mark.parametrize("scope", ["root", "subgraph", "unused_subgraph", "sequence", "foreach", "unreachable"])
def test_physical_nodes_cannot_bypass_actions_in_any_graph_scope(kind, scope):
    forbidden = {"kind": kind}
    if scope in {"subgraph", "unused_subgraph"}:
        document = {"schema": "mission-blueprint/3", "name": "boundary", "entry": "start",
                    "start": {"kind": "subgraph", "graph": "inner"} if scope == "subgraph" else {"kind": "success"},
                    "subgraphs": {"inner": {"entry": "move", "move": forbidden}}}
        path = "$.subgraphs.inner.move.kind"
    else:
        document = {"schema": "mission-blueprint/3", "name": "boundary", "entry": "move", "move": forbidden}
        path = "$.move.kind"
        if scope in {"sequence", "foreach", "unreachable"}:
            document["entry"] = "start"
            document["start"] = {"sequence": {"kind": "sequence", "children": ["move"]},
                                 "foreach": {"kind": "foreach", "body": "move", "items": [], "max_items": 1},
                                 "unreachable": {"kind": "success"}}[scope]
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "ACTION_REQUIRED"
    assert captured.value.path == path


@pytest.mark.parametrize(
    ("nodes", "code"),
    [
        ({"node_entry": {"kind": "success", "unrecognized": True}}, "UNKNOWN_FIELD"),
        ({"node_entry": {"kind": "sequence", "children": ["missing"]}}, "NODE_NOT_FOUND"),
        ({"node_entry": joint(), "unused": joint()}, "NODE_UNREACHABLE"),

        (
            {
                "node_entry": {"kind": "parallel", "branches": ["a", "b"], "join": "all"},
                "a": {**joint(), "on_success": "b"},
                "b": joint(),
            },
            "PARALLEL_MERGE_REQUIRED",
        ),
        (
            {
                "node_entry": {"kind": "branch", "condition": "yes", "if_true": "a", "if_false": "b"},
                "a": joint(),
                "b": joint(),
            },
            "TYPE_MISMATCH",
        ),
        (
            {"node_entry": {"kind": "retry", "body": "a", "max_attempts": 0, "retry_on": ["FAILED"]}, "a": joint()},
            "NODE_KIND_REMOVED",
        ),
        ({"node_entry": {"kind": "wait", "metric_id": "distance"}}, "FIELD_REQUIRED"),
        ({"node_entry": {"kind": "loop", "body": "a", "condition": True}, "a": joint()}, "NODE_KIND_REMOVED"),
    ],
)
def test_invalid_graphs_report_editor_diagnostics(nodes, code):
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint(nodes))
    assert captured.value.code == code
    assert captured.value.path.startswith("$")


def test_parallel_sibling_metric_data_is_unavailable():
    nodes = {
        "node_entry": {"kind": "parallel", "branches": ["read", "choose"], "join": "all"},
        "read": {"kind": "evaluate", "metric_id": "distance"},
        "choose": {"kind": "branch", "condition": source("read"), "if_true": "a", "if_false": "b"},
        "a": joint(),
        "b": joint(),
    }
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint(nodes), metric_descriptors=METRICS)
    assert captured.value.code == "OUTPUT_NOT_AVAILABLE"


def test_optional_evaluator_ports_are_not_claimed_when_they_return_none():
    document = blueprint(
        {
            "node_entry": {"kind": "evaluate", "metric_id": "distance", "on_success": "choose"},
            "choose": {"kind": "branch", "condition": source("node_entry"), "if_true": "a", "if_false": "b"},
            "a": joint(),
            "b": joint(),
        }
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors={"distance": {"value_type": "number", "has_pass": False}})
    assert captured.value.code == "OUTPUT_NOT_FOUND"


def test_recursive_subgraph_is_rejected():
    document = blueprint(
        {"node_entry": {"kind": "subgraph", "graph": "again"}},
        subgraphs={"again": {"entry": "nested", "nodes": {"nested": {"kind": "subgraph", "graph": "again"}}}},
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "SUBGRAPH_RECURSION"


def test_unused_subgraph_leaves_do_not_request_unrelated_robot_permissions():
    document = blueprint(
        {"node_entry": joint()},
        subgraphs={
            "unused": {"entry": "remote", "nodes": {"remote": joint(robot="other_robot")}},
        },
    )
    result = compile_blueprint(document)
    assert [leaf.robot for leaf in result.leaves] == ["robot_a"]
    assert "unused" in result.subgraphs


def test_failed_source_outputs_cannot_be_used_by_error_handler():
    document = blueprint(
        {
            "node_entry": {"kind": "evaluate", "metric_id": "distance", "on_failure": "choose"},
            "choose": {"kind": "branch", "condition": source("node_entry"), "if_true": "a", "if_false": "b"},
            "a": joint(),
            "b": joint(),
        }
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors=METRICS)
    assert captured.value.code == "OUTPUT_NOT_AVAILABLE"


def test_branch_outputs_require_all_successful_paths_to_produce_the_value():
    document = blueprint(
        {
            "node_entry": {
                "kind": "branch",
                "condition": True,
                "if_true": "read",
                "if_false": "skip",
                "on_success": "choose",
            },
            "read": {"kind": "evaluate", "metric_id": "distance"},
            "skip": {"kind": "success"},
            "choose": {"kind": "branch", "condition": source("read"), "if_true": "a", "if_false": "b"},
            "a": joint(),
            "b": joint(),
        }
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors=METRICS)
    assert captured.value.code == "OUTPUT_NOT_AVAILABLE"


def test_literal_escape_preserves_selector_named_object_data():
    document = blueprint(
        {"node_entry": {"kind": "success"}},
        outputs={
            "metadata": {"literal": {"input": "not_a_reference", "from": "a_person"}},
        },
    )
    result = compile_blueprint(document)
    assert result.output_types["metadata"] == "object"


def test_wait_without_pass_criterion_fails_at_compile_time():
    document = blueprint({"node_entry": {"kind": "wait", "metric_id": "distance", "timeout_s": 1}})
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors={"distance": {"value_type": "number", "has_pass": False}})
    assert captured.value.code == "METRIC_PASS_REQUIRED"


def test_graph_activation_and_parallel_budgets_can_only_be_tightened():
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"node_entry": joint()}, limits={"max_activations": 100_001}))
    assert captured.value.code == "BUDGET_INVALID"
    result = compile_blueprint(blueprint({
        "node_entry": {"kind": "success", "next": {"success": ["a", "b"]}},
        "a": joint(), "b": joint(),
    }, limits={"max_parallel": 1}))
    assert result.limits["max_parallel"] == 1


@pytest.mark.parametrize("seconds", [3600.001, 7200.0, 86_400.0])
def test_explicit_mission_deadline_supports_long_sequential_tasks(seconds):
    result = compile_blueprint(blueprint({"node_entry": joint()}, limits={"timeout_s": seconds}))
    assert result.limits["timeout_s"] == seconds
    assert loads_blueprint(dumps_blueprint(result)).limits["timeout_s"] == seconds


@pytest.mark.parametrize("seconds", [0, -1, 86_400.001, True])
def test_mission_deadline_remains_bounded(seconds):
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"node_entry": joint()}, limits={"timeout_s": seconds}))
    assert captured.value.code == "BUDGET_INVALID"


def test_mission_default_and_node_deadline_within_total_budget():
    assert compile_blueprint(blueprint({"node_entry": joint()})).limits["timeout_s"] == 3600.0
    node = joint()
    node["timeout_s"] = 600.0
    result = compile_blueprint(blueprint({"node_entry": node}, limits={"timeout_s": 7200.0}))
    assert result.nodes["node_entry"].config["timeout_s"] == 600.0
    node["timeout_s"] = 7200.001
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"node_entry": node}, limits={"timeout_s": 7200.0}))
    assert captured.value.code == "BUDGET_INVALID"



def test_python_document_cycles_are_bounded_business_errors():
    document = blueprint({"node_entry": joint()})
    document["cycle"] = document
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "DOCUMENT_BUDGET_EXCEEDED"


def test_digest_is_mapping_order_independent_and_models_are_deeply_immutable():
    document = blueprint({"node_entry": joint()})
    compiled = compile_blueprint(document)
    document["node_entry"]["action"]["motions"]["move"]["joints"]["joint_1"] = 99
    assert compiled.nodes["node_entry"].action.motion_list[0].joints["joint_1"] == 0.1
    with pytest.raises(TypeError):
        compiled.nodes["node_entry"].config["action"]["joints"]["joint_1"] = 99
    normalized = blueprint_to_dict(compiled)
    reversed_document = dict(reversed(list(normalized.items())))
    assert compile_blueprint(reversed_document).digest == compiled.digest
    for format in ("yaml", "json"):
        assert loads_blueprint(dumps_blueprint(compiled, format), format).digest == compiled.digest


@pytest.mark.parametrize(
    ("text", "format", "code"),
    [
        ("schema: one\nschema: two\n", "yaml", "DUPLICATE_KEY"),
        ("value: &shared [1]\nother: *shared\n", "yaml", "YAML_ANCHOR_FORBIDDEN"),
        ("value: !!str hello\n", "yaml", "YAML_TAG_FORBIDDEN"),
        ('{"schema":1,"schema":2}', "json", "DUPLICATE_KEY"),
        ('{"value":NaN}', "json", "VALUE_INVALID"),
    ],
)
def test_ambiguous_or_nonportable_documents_are_rejected(text, format, code):
    with pytest.raises(BlueprintCompileError) as captured:
        loads_blueprint(text, format)
    assert captured.value.code == code
