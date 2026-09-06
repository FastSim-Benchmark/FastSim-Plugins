from __future__ import annotations

import json
from dataclasses import FrozenInstanceError

import pytest
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission.blueprint.admission import StandaloneMotionUnit, admit_blueprint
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


def test_action_and_standalone_motion_keep_distinct_models_and_stable_inventory():
    document = blueprint(
        {
            "node_entry": {"kind": "parallel", "join": "all", "branches": ["first", "second", "direct"]},
            "first": action(),
            "second": action(),
            "direct": {"kind": "motion", "robot": "robot", "motion": joint_motion()},
        }
    )
    admitted = admit_blueprint(compile_blueprint(document))
    assert len(admitted.units) == 3
    assert len({unit.name for unit in admitted.units}) == 3
    assert [entry.ordinal for entry in admitted.entries] == [1, 2, 3]
    first = admitted.for_node(("root",), "first")[0]
    direct = admitted.for_node((), "direct")[0]
    assert isinstance(first.unit, ActionConfig)
    assert isinstance(direct.unit, StandaloneMotionUnit)
    assert not hasattr(direct.unit, "type")
    assert direct.unit.motion_list[0].name == "direct"
    repeated = admit_blueprint(compile_blueprint(document))
    assert [unit.name for unit in admitted.units] == [unit.name for unit in repeated.units]
    assert admitted.for_unit(direct.unit.name) is direct
    with pytest.raises(FrozenInstanceError):
        direct.ordinal = 22


def test_standalone_pose_freezes_local_source_before_runtime_and_never_reopens_it(tmp_path):
    path = tmp_path / "candidates.json"
    path.write_text(json.dumps(pose_motion()["target"]["pose"]["data"]), encoding="utf-8")
    document = blueprint(
        {
            "node_entry": {
                "kind": "motion",
                "robot": "robot",
                "motion": pose_motion(source="local", data="candidates.json"),
            }
        }
    )
    admitted = admit_blueprint(compile_blueprint(document), base_path=tmp_path)
    path.unlink()
    entry = admitted.for_node((), "node_entry")[0]
    candidates = admitted.candidates_for(entry.unit.name, "node_entry")
    assert isinstance(candidates, Ok)
    assert candidates.value[0].name == "goal"
    rematerialized = admitted.for_node((), "node_entry", thaw_value(admitted.blueprint.nodes["node_entry"].config))[0]
    assert rematerialized.pose_sets == entry.pose_sets


def test_actions_and_standalone_pose_share_remote_source_freezing():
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
            "standalone": {"kind": "motion", "robot": "robot", "motion": motion},
        }
    )
    admitted = admit_blueprint(compile_blueprint(document), remote_loader=load)
    assert calls == ["https://poses.test/one", "https://poses.test/one"]
    assert all(len(entry.pose_sets) == 1 for entry in admitted.entries)
    for node_id in ("action", "standalone"):
        admitted.for_node((), node_id, thaw_value(admitted.blueprint.nodes[node_id].config))
    assert len(calls) == 2


def test_dynamic_inline_coordinates_are_redecoded_and_keep_frozen_candidate_identity():
    node = {
        "kind": "motion",
        "robot": "robot",
        "motion": pose_motion(),
        "bindings": [
            {"path": ["target", "pose", "data", 0, "position", 0], "type": "number", "value": {"input": "x"}},
        ],
    }
    compiled = compile_blueprint(blueprint({"entry": node}, inputs={"x": {"type": "number"}}))
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    config["motion"]["target"]["pose"]["data"][0]["position"][0] = 2.0
    dynamic = admitted.for_node((), "node_entry", config)[0]
    candidates = dynamic.candidates_for(dynamic.unit.name, "node_entry")
    assert isinstance(candidates, Ok)
    assert candidates.value[0].position[0] == 2.0
    assert admitted.entries[0].pose_sets[0].entries[0].position[0] == 0.1
    assert dynamic.ordinal == admitted.entries[0].ordinal
    assert dynamic.unit.name == admitted.entries[0].unit.name


@pytest.mark.parametrize("mutation", ["robot", "arm", "joint_key", "unbound_value"])
def test_unannounced_runtime_changes_are_rejected(mutation):
    compiled = compile_blueprint(
        blueprint({"node_entry": {"kind": "motion", "robot": "robot", "motion": joint_motion()}})
    )
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    if mutation == "robot":
        config["robot"] = "another"
    elif mutation == "arm":
        config["motion"]["arm"] = "another"
    elif mutation == "joint_key":
        config["motion"]["joints"] = {"other": 0.1}
    else:
        config["motion"]["joints"]["j1"] = 0.5
    with pytest.raises(BlueprintCompileError) as captured:
        admitted.for_node((), "node_entry", config)
    assert captured.value.code == "BINDING_AUTHORITY_CHANGE"


def test_external_pose_source_cannot_be_a_dynamic_binding():
    node = {
        "kind": "motion",
        "robot": "robot",
        "motion": pose_motion(source="local", data="first.json"),
        "bindings": [{"path": ["target", "pose", "data"], "type": "string", "value": {"input": "path"}}],
    }
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"entry": node}, inputs={"path": {"type": "string"}}))
    assert captured.value.code == "BINDING_AUTHORITY_CHANGE"


def test_bad_bound_joint_target_is_rejected_by_existing_motion_codec():
    node = {
        "kind": "motion",
        "robot": "robot",
        "motion": joint_motion(),
        "bindings": [
            {"path": ["joints", "j1"], "type": "number", "value": {"input": "target"}},
        ],
    }
    compiled = compile_blueprint(blueprint({"entry": node}, inputs={"target": {"type": "number"}}))
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["node_entry"].config)
    config["motion"]["joints"]["j1"] = float("nan")
    with pytest.raises(BlueprintCompileError) as captured:
        admitted.for_node((), "node_entry", config)
    assert captured.value.code == "EXECUTION_UNIT_ADMISSION_FAILED"


def test_coordinated_members_are_standalone_units_with_distinct_static_keys():
    document = blueprint(
        {
            "node_entry": {
                "kind": "coordinated_motion",
                "timeout_s": 5,
                "motions": [
                    {"id": "first", "robot": "a", "motion": joint_motion()},
                    {"id": "second", "robot": "b", "motion": joint_motion()},
                ],
            }
        }
    )
    admitted = admit_blueprint(compile_blueprint(document))
    entries = admitted.for_node((), "node_entry")
    assert [entry.member_id for entry in entries] == ["first", "second"]
    assert all(isinstance(entry.unit, StandaloneMotionUnit) for entry in entries)
    assert len({entry.unit.name for entry in entries}) == 2


def test_subgraph_execution_uses_definition_identity_not_call_stack():
    document = blueprint(
        {"node_entry": {"kind": "subgraph", "graph": "prepare"}},
        subgraphs={
            "prepare": {
                "entry": "inside",
                "nodes": {"inside": {"kind": "motion", "robot": "robot", "motion": joint_motion()}},
            },
        },
    )
    admitted = admit_blueprint(compile_blueprint(document))
    assert len(admitted.entries) == 1
    assert admitted.for_node(("prepare",), "inside")[0].graph_path == ("prepare",)


def test_standalone_fluid_requires_explicit_capture_group():
    node = {
        "kind": "motion",
        "robot": "robot",
        "motion": {
            "kind": "fluid",
            "verification": "visual_only",
            "renderer": "particle_emitter",
            "fluid": "fluids.water",
            "emitter": "pour",
        },
    }
    with pytest.raises(BlueprintCompileError) as captured:
        compile_blueprint(blueprint({"entry": node}))
    assert captured.value.code == "CAPTURE_GROUP_REQUIRED"
    node["capture_group"] = "arm"
    entry = admit_blueprint(compile_blueprint(blueprint({"entry": node}))).entries[0]
    assert isinstance(entry.unit, StandaloneMotionUnit)
    assert entry.unit.capture_group == "arm"


def test_no_physical_leaves_need_no_synthetic_task_or_control_unit():
    admitted = admit_blueprint(compile_blueprint(blueprint({"node_entry": {"kind": "success"}})))
    assert admitted.units == ()
    assert admitted.entries == ()
