from __future__ import annotations

import json
from dataclasses import FrozenInstanceError, replace

import pytest
from fastsim_plugin_mission_test_support.graphs import action_node, task_graph

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.result import Ok


def blueprint(nodes, *, entry="node_entry", **fields):
    return task_graph(name="admission", entry=entry, nodes=nodes, **fields)


def pose_motion(*, source="inline", data=None):
    entries = [{"name": "goal", "position": [0.1, 0.2, 0.3], "quaternion": [1.0, 0.0, 0.0, 0.0]}]
    return {
        "kind": "pose",
        "arm": "arm",
        "solver_profile": "planner",
        "target": {
            "name": "world_to_ee",
            "pose": {"source": source, "frame": "world", "data": entries if data is None else data},
            "trans": [],
        },
    }


def joint_motion():
    return {"kind": "joints", "arm": "arm", "joints": {"j1": 0.1}}


def action():
    return {
        "kind": "action",
        "action": {
            "name": "same_label",
            "type": "move_to_joint_state",
            "robot": "robot",
            "motions": {"move": joint_motion()},
        },
    }


def test_action_recipes_keep_stable_distinct_inventory():
    document = blueprint(
        {
            "node_entry": {"kind": "parallel", "join": "all", "branches": ["first", "second", "direct"]},
            "first": action(),
            "second": action(),
            "direct": action_node(joint_motion(), robot="robot", action_type="move_to_joint_state"),
        }
    )
    admitted = admit_blueprint(compile_blueprint(document))
    assert len(admitted.units) == 3
    assert len({unit.name for unit in admitted.units}) == 3
    assert [entry.ordinal for entry in admitted.entries] == [1, 2, 3]
    first = admitted.for_node(("root",), "first")[0]
    direct = admitted.for_node((), "direct")[0]
    assert isinstance(first.unit, ActionConfig)
    assert isinstance(direct.unit, ActionConfig)
    assert direct.unit.type.value == "move_to_joint_state"
    assert direct.unit.motion_list[0].name == "move"
    repeated = admit_blueprint(compile_blueprint(document))
    assert [unit.name for unit in admitted.units] == [unit.name for unit in repeated.units]
    assert admitted.for_unit(direct.unit.name) is direct
    with pytest.raises(FrozenInstanceError):
        direct.ordinal = 22


def test_action_pose_freezes_local_source_before_runtime_and_never_reopens_it(tmp_path):
    path = tmp_path / "candidates.json"
    path.write_text(json.dumps(pose_motion()["target"]["pose"]["data"]), encoding="utf-8")
    document = blueprint(
        {
            "node_entry": action_node(
                pose_motion(source="local", data="candidates.json"), robot="robot", action_type="move"
            )
        }
    )
    admitted = admit_blueprint(compile_blueprint(document), base_path=tmp_path)
    path.unlink()
    entry = admitted.for_node((), "node_entry")[0]
    candidates = admitted.candidates_for(entry.unit.name, "move")
    assert isinstance(candidates, Ok)
    assert candidates.value[0].name == "goal"
    rematerialized = admitted.for_node((), "node_entry", thaw_value(admitted.blueprint.nodes["node_entry"].config))[0]
    assert rematerialized.pose_sets == entry.pose_sets


def test_actions_share_remote_source_freezing():
    calls = []

    def load(url):
        calls.append(url)
        return json.dumps(pose_motion()["target"]["pose"]["data"])

    motion = pose_motion(source="remote", data="https://poses.test/one")
    document = blueprint(
        {
            "node_entry": {"kind": "sequence", "children": ["action", "standalone"]},
            "action": {
                "kind": "action",
                "action": {"name": "move", "type": "move", "robot": "robot", "motions": {"move": motion}},
            },
            "standalone": action_node(motion, robot="robot", action_type="move"),
        }
    )
    admitted = admit_blueprint(compile_blueprint(document), remote_loader=load)
    assert calls == ["https://poses.test/one", "https://poses.test/one"]
    assert all(len(entry.pose_sets) == 1 for entry in admitted.entries)
    for node_id in ("action", "standalone"):
        admitted.for_node((), node_id, thaw_value(admitted.blueprint.nodes[node_id].config))
    assert len(calls) == 2


def test_dynamic_inline_coordinates_are_redecoded_and_keep_frozen_candidate_identity():
    node = action_node(pose_motion(), robot="robot", action_type="move", bindings=[
            {"path": ["motions", "move", "target", "pose", "data", 0, "position", 0],
                "type": "number", "value": {"input": "x"}},
        ])
    compiled = compile_blueprint(blueprint({"entry": node}, inputs={"x": {"type": "number"}}))
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    config["action"]["motions"]["move"]["target"]["pose"]["data"][0]["position"][0] = 2.0
    dynamic = admitted.for_node((), "node_entry", config)[0]
    candidates = dynamic.candidates_for(dynamic.unit.name, "move")
    assert isinstance(candidates, Ok)
    assert candidates.value[0].position[0] == 2.0
    assert admitted.entries[0].pose_sets[0].entries[0].position[0] == 0.1
    assert dynamic.ordinal == admitted.entries[0].ordinal
    assert dynamic.unit.name == admitted.entries[0].unit.name


@pytest.mark.parametrize("mutation", ["robot", "arm", "joint_key", "unbound_value"])
def test_unannounced_runtime_changes_are_rejected(mutation):
    compiled = compile_blueprint(
        blueprint({"node_entry": action_node(joint_motion(), robot="robot", action_type="move_to_joint_state")})
    )
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    if mutation == "robot":
        config["action"]["robot"] = "another"
    elif mutation == "arm":
        config["action"]["motions"]["move"]["arm"] = "another"
    elif mutation == "joint_key":
        config["action"]["motions"]["move"]["joints"] = {"other": 0.1}
    else:
        config["action"]["motions"]["move"]["joints"]["j1"] = 0.5
    with pytest.raises(BlueprintCompileError) as captured:
        admitted.for_node((), "node_entry", config)
    assert captured.value.code == "BINDING_AUTHORITY_CHANGE"


def test_external_pose_source_cannot_be_a_dynamic_binding():
    node = action_node(
        pose_motion(source="local", data="first.json"), robot="robot", action_type="move",
        bindings=[{"path": ["motions", "move", "target", "pose", "data"],
                   "type": "string", "value": {"input": "path"}}],
    )
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"entry": node}, inputs={"path": {"type": "string"}}))
    assert captured.value.code == "BINDING_AUTHORITY_CHANGE"


def test_bad_bound_joint_target_is_rejected_by_existing_motion_codec():
    node = action_node(joint_motion(), robot="robot", action_type="move_to_joint_state", bindings=[
            {"path": ["motions", "move", "joints", "j1"], "type": "number", "value": {"input": "target"}},
        ])
    compiled = compile_blueprint(blueprint({"entry": node}, inputs={"target": {"type": "number"}}))
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    config["action"]["motions"]["move"]["joints"]["j1"] = float("nan")
    with pytest.raises(BlueprintCompileError) as captured:
        admitted.for_node((), "node_entry", config)
    assert captured.value.code == "EXECUTION_UNIT_ADMISSION_FAILED"


def test_coordinated_members_cannot_create_an_admission_inventory():
    document = blueprint({"node_entry": {"kind": "coordinated_motion", "timeout_s": 5, "motions": [
        {"id": "first", "robot": "a", "motion": joint_motion()},
        {"id": "second", "robot": "b", "motion": joint_motion()},
    ]}})
    with pytest.raises(BlueprintCompileError) as caught:
        admit_blueprint(compile_blueprint(document))
    assert caught.value.code == "ACTION_REQUIRED"


def test_subgraph_execution_uses_definition_identity_not_call_stack():
    document = blueprint(
        {"node_entry": {"kind": "subgraph", "graph": "prepare"}},
        subgraphs={
            "prepare": {
                "entry": "inside",
                "nodes": {"inside": action_node(joint_motion(), robot="robot", action_type="move_to_joint_state")},
            },
        },
    )
    admitted = admit_blueprint(compile_blueprint(document))
    assert len(admitted.entries) == 1
    assert admitted.for_node(("prepare",), "inside")[0].graph_path == ("prepare",)


@pytest.mark.parametrize("capture_group", [None, "arm"])
def test_standalone_fluid_is_rejected_even_with_capture_context(capture_group):
    node = {"kind": "motion", "robot": "robot", "motion": {
        "kind": "fluid", "verification": "visual_only", "renderer": "particle_emitter",
        "fluid": "fluids.water", "emitter": "pour",
    }}
    if capture_group is not None:
        node["capture_group"] = capture_group
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"entry": node}))
    assert captured.value.code == "ACTION_REQUIRED"


def test_no_physical_leaves_need_no_synthetic_task_or_control_unit():
    admitted = admit_blueprint(compile_blueprint(blueprint({"node_entry": {"kind": "success"}})))
    assert admitted.units == ()
    assert admitted.entries == ()


@pytest.mark.parametrize("mutation", ["node_kind", "leaf_kind", "missing_action"])
def test_admission_rejects_forged_non_action_inventory_before_pose_io(mutation):
    first = action_node(pose_motion(source="remote", data="https://poses.test/one"),
                        robot="robot", action_type="move")
    compiled = compile_blueprint(blueprint({
        "node_entry": {"kind": "sequence", "children": ["first", "second"]},
        "first": first, "second": action(),
    }))
    if mutation == "node_kind":
        nodes = {**compiled.nodes, "second": replace(compiled.nodes["second"], kind="motion")}
        compiled = replace(compiled, nodes=nodes)
    else:
        changes = {"kind": "coordinated_motion"} if mutation == "leaf_kind" else {"action": None}
        leaves = tuple(
            replace(leaf, **changes) if leaf.node_id == "second" else leaf for leaf in compiled.leaves
        )
        compiled = replace(compiled, leaves=leaves)

    def forbidden_load(url):
        raise AssertionError("Action inventory must be checked before external pose I/O")

    with pytest.raises(BlueprintCompileError) as caught:
        admit_blueprint(compiled, remote_loader=forbidden_load)
    assert caught.value.code == "ACTION_REQUIRED"
    assert caught.value.path == "$.second.kind"
