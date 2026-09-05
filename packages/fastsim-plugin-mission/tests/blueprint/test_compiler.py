from __future__ import annotations

import copy

import pytest

from fastsim_plugin_mission.blueprint.codec import dumps_blueprint, loads_blueprint
from fastsim_plugin_mission.blueprint.compiler import blueprint_to_dict, compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError


def blueprint(nodes, *, entry="entry", **fields):
    return {"schema": "mission-blueprint/1", "name": "inspection", "entry": entry, "nodes": nodes, **fields}


def joint(robot="robot_a", arm="left"):
    return {"kind": "motion", "robot": robot, "motion": {"kind": "joints", "arm": arm, "joints": {"joint_1": 0.1}}}


def source(node, output="passed"):
    return {"from": {"node": node, "output": output}}


METRICS = {"distance": {"value_type": "number", "has_score": True, "has_pass": True}}


@pytest.mark.parametrize("name", ["status", "error", "result"])
@pytest.mark.parametrize("scope", ["root", "subgraph"])
def test_graph_exports_cannot_replace_execution_outcome_ports(name, scope):
    nodes = {"entry": {"kind": "success"}}
    if scope == "root":
        document = blueprint(nodes, outputs={name: {"literal": "forged"}})
        expected_path = f"$.outputs.{name}"
    else:
        document = blueprint(
            {"entry": {"kind": "subgraph", "graph": "inspect"}},
            subgraphs={"inspect": {"entry": "entry", "nodes": nodes, "outputs": {name: {"literal": "forged"}}}},
        )
        expected_path = f"$.subgraphs.inspect.outputs.{name}"
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "OUTPUT_NAME_RESERVED"
    assert captured.value.path == expected_path


def test_custom_root_and_subgraph_exports_preserve_execution_outcome_port_types():
    document = blueprint(
        {"entry": {"kind": "subgraph", "graph": "inspect"}},
        subgraphs={"inspect": {
            "entry": "done", "nodes": {"done": {"kind": "success"}}, "outputs": {"measurement": 0.25},
        }},
        outputs={"measurement": source("entry", "measurement")},
    )
    result = compile_blueprint(document)
    assert dict(result.output_types) == {"measurement": "number"}
    assert dict(result.subgraphs["inspect"].output_types) == {"measurement": "number"}
    assert dict(result.nodes["entry"].outputs) == {
        "status": "string", "error": "object", "result": "object", "measurement": "number",
    }


def test_evaluator_branch_and_fixed_action_compile_as_structured_graph():
    document = blueprint(
        {
            "entry": {"kind": "sequence", "children": ["read", "choose"]},
            "read": {"kind": "evaluate", "metric_id": "distance"},
            "choose": {"kind": "branch", "condition": source("read"), "if_true": "move", "if_false": "bad"},
            "move": {
                "kind": "action",
                "action": {
                    "name": "move",
                    "type": "move_to_joint_state",
                    "robot": "robot_a",
                    "motions": {
                        "move": {"kind": "joints", "arm": "left", "joints": {"joint_1": 0.5}},
                    },
                },
            },
            "bad": {"kind": "fail", "code": "TARGET_REJECTED"},
        }
    )
    result = compile_blueprint(document, metric_descriptors=METRICS)
    assert result.nodes["entry"].kind == "sequence"
    assert result.nodes["move"].action.motion_list[0].name == "move"
    assert len(result.leaves) == 1
    assert result.leaves[0].node_id == "move"
    assert result.nodes["move"].scope != result.nodes["read"].scope


def test_scalar_binding_uses_typed_input_and_preserves_authority():
    motion = joint()
    motion["bindings"] = [{"path": ["joints", "joint_1"], "type": "number", "value": {"input": "target"}}]
    result = compile_blueprint(blueprint({"entry": motion}, inputs={"target": {"type": "number", "default": 0.4}}))
    assert result.nodes["entry"].motion.joints["joint_1"] == 0.1
    for path in (["arm"], ["joints"]):
        broken = copy.deepcopy(motion)
        broken["bindings"][0]["path"] = path
        broken["bindings"][0]["type"] = "string" if path == ["arm"] else "object"
        with pytest.raises(BlueprintCompileError) as captured:
            compile_blueprint(blueprint({"entry": broken}, inputs={"target": {"type": "number"}}))
        assert captured.value.code in {"BINDING_AUTHORITY_CHANGE", "BINDING_CONTAINER_FORBIDDEN"}


@pytest.mark.parametrize("join", ["all", "all_settled", "any_success"])
def test_parallel_keeps_independent_branches(join):
    result = compile_blueprint(
        blueprint(
            {
                "entry": {"kind": "parallel", "branches": ["left", "right", "other"], "join": join},
                "left": joint(),
                "right": joint(arm="right"),
                "other": joint(robot="robot_b"),
            }
        )
    )
    assert result.nodes["entry"].config["join"] == join
    assert len(result.leaves) == 3


def test_recovery_loop_foreach_subgraph_and_wait_have_bounded_contracts():
    document = blueprint(
        {
            "entry": {"kind": "sequence", "children": ["retry", "loop", "each", "call", "wait"]},
            "retry": {
                "kind": "retry",
                "body": "attempt",
                "recover": "recover",
                "max_attempts": 3,
                "retry_on": ["CONTACT_LOST"],
            },
            "attempt": joint(),
            "recover": joint(arm="gripper"),
            "loop": {
                "kind": "loop",
                "body": "observe",
                "condition": source("observe"),
                "check": "after",
                "max_iterations": 5,
            },
            "observe": {"kind": "evaluate", "metric_id": "distance"},
            "each": {"kind": "foreach", "body": "sample", "items": [0.1, 0.3], "max_items": 4, "item_type": "number"},
            "sample": {
                **joint(),
                "bindings": [{"path": ["joints", "joint_1"], "type": "number", "value": {"local": "item"}}],
            },
            "call": {"kind": "subgraph", "graph": "inspect"},
            "wait": {"kind": "wait", "metric_id": "distance", "timeout_s": 4, "stable_ticks": 2},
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
            "entry": {"kind": "sequence", "children": ["each", "loop"]},
            "each": {"kind": "foreach", "body": "item", "items": [], "max_items": 1},
            "item": joint(),
            "loop": {"kind": "loop", "condition": False, "max_iterations": 1, "body": "body"},
            "body": joint(),
        }
    )
    result = compile_blueprint(document)
    assert result.nodes["each"].config["items"] == ()
    assert result.nodes["loop"].config["check"] == "before"


def test_coordinated_motion_rejects_a_single_member_before_runtime():
    document = blueprint({"entry": {
        "kind": "coordinated_motion", "timeout_s": 1,
        "motions": [{"id": "one", "robot": "robot_a", "motion": joint()["motion"]}],
    }})
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "COORDINATED_MEMBER_COUNT"
    assert captured.value.path == "$.nodes.entry.motions"


def test_coordinated_motion_accepts_only_direct_disjoint_joint_groups():
    members = [
        {"id": "a", "robot": "robot_a", "motion": joint()["motion"]},
        {"id": "b", "robot": "robot_b", "motion": joint()["motion"]},
    ]
    document = blueprint({"entry": {"kind": "coordinated_motion", "motions": members, "timeout_s": 8}})
    result = compile_blueprint(document)
    assert [leaf.member_id for leaf in result.leaves] == ["a", "b"]
    members[1]["motion"] = {**joint()["motion"], "solver_profile": "planner"}
    with pytest.raises(BlueprintCompileError, match="direct JointMotion") as captured:
        compile_blueprint(document)
    assert captured.value.code == "CAPABILITY_UNAVAILABLE"


@pytest.mark.parametrize(
    ("nodes", "code"),
    [
        ({"entry": {"kind": "success", "unrecognized": True}}, "UNKNOWN_FIELD"),
        ({"entry": {"kind": "sequence", "children": ["missing"]}}, "NODE_NOT_FOUND"),
        ({"entry": joint(), "unused": joint()}, "NODE_UNREACHABLE"),
        ({"entry": {**joint(), "on_success": "entry"}}, "CONTROL_CYCLE"),
        (
            {
                "entry": {"kind": "parallel", "branches": ["a", "b"], "join": "all"},
                "a": {**joint(), "on_success": "b"},
                "b": joint(),
            },
            "SCOPE_CROSSING",
        ),
        (
            {
                "entry": {"kind": "branch", "condition": "yes", "if_true": "a", "if_false": "b"},
                "a": joint(),
                "b": joint(),
            },
            "TYPE_MISMATCH",
        ),
        (
            {"entry": {"kind": "retry", "body": "a", "max_attempts": 0, "retry_on": ["FAILED"]}, "a": joint()},
            "BUDGET_INVALID",
        ),
        ({"entry": {"kind": "wait", "metric_id": "distance"}}, "FIELD_REQUIRED"),
        ({"entry": {"kind": "loop", "body": "a", "condition": True}, "a": joint()}, "FIELD_REQUIRED"),
        ({"entry": {"kind": "parallel", "branches": ["a"], "join": []}, "a": joint()}, "JOIN_INVALID"),
    ],
)
def test_invalid_graphs_report_editor_diagnostics(nodes, code):
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint(nodes))
    assert captured.value.code == code
    assert captured.value.path.startswith("$")


def test_parallel_sibling_metric_data_is_unavailable():
    nodes = {
        "entry": {"kind": "parallel", "branches": ["read", "choose"], "join": "all"},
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
            "entry": {"kind": "evaluate", "metric_id": "distance", "on_success": "choose"},
            "choose": {"kind": "branch", "condition": source("entry"), "if_true": "a", "if_false": "b"},
            "a": joint(),
            "b": joint(),
        }
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors={"distance": {"value_type": "number", "has_pass": False}})
    assert captured.value.code == "OUTPUT_NOT_FOUND"


def test_recursive_subgraph_is_rejected():
    document = blueprint(
        {"entry": {"kind": "subgraph", "graph": "again"}},
        subgraphs={"again": {"entry": "nested", "nodes": {"nested": {"kind": "subgraph", "graph": "again"}}}},
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "SUBGRAPH_RECURSION"


def test_unused_subgraph_leaves_do_not_request_unrelated_robot_permissions():
    document = blueprint(
        {"entry": joint()},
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
            "entry": {"kind": "evaluate", "metric_id": "distance", "on_failure": "choose"},
            "choose": {"kind": "branch", "condition": source("entry"), "if_true": "a", "if_false": "b"},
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
            "entry": {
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
        {"entry": {"kind": "success"}},
        outputs={
            "metadata": {"literal": {"input": "not_a_reference", "from": "a_person"}},
        },
    )
    result = compile_blueprint(document)
    assert result.output_types["metadata"] == "object"


def test_wait_without_pass_criterion_fails_at_compile_time():
    document = blueprint({"entry": {"kind": "wait", "metric_id": "distance", "timeout_s": 1}})
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document, metric_descriptors={"distance": {"value_type": "number", "has_pass": False}})
    assert captured.value.code == "METRIC_PASS_REQUIRED"


def test_graph_and_runtime_budgets_can_only_be_tightened():
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"entry": joint()}, limits={"max_activations": 100_001}))
    assert captured.value.code == "BUDGET_INVALID"
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(
            blueprint(
                {
                    "entry": {"kind": "parallel", "branches": ["a", "b"], "join": "all"},
                    "a": joint(),
                    "b": joint(),
                },
                limits={"max_parallel": 1},
            )
        )
    assert captured.value.code == "PARALLEL_BUDGET_EXCEEDED"


def test_python_document_cycles_are_bounded_business_errors():
    document = blueprint({"entry": joint()})
    document["cycle"] = document
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(document)
    assert captured.value.code == "DOCUMENT_BUDGET_EXCEEDED"


def test_digest_is_mapping_order_independent_and_models_are_deeply_immutable():
    document = blueprint({"entry": joint()})
    compiled = compile_blueprint(document)
    document["nodes"]["entry"]["motion"]["joints"]["joint_1"] = 99
    assert compiled.nodes["entry"].motion.joints["joint_1"] == 0.1
    with pytest.raises(TypeError):
        compiled.nodes["entry"].config["motion"]["joints"]["joint_1"] = 99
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
