"""Native multi-EE authoring preserves one explicit target per end effector."""

import json
from dataclasses import replace
from pathlib import Path

import pytest

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.codec import loads_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import thaw_value
from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.config.admission import admit_motion_pose_sets, admit_task
from fastsim_plugin_mission.task.config.codec import task_from_dict, task_to_dict
from fastsim_plugin_mission.task.config.models import TaskConfig
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import MultiPoseMotion, PoseMotion, decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.models import motion_pose_targets
from fastsim_plugin_mission.task.result import Err, Ok


def target(x=0.0):
    return {"name": "world_to_tool", "pose": {
        "source": "inline", "frame": "world", "data": [
            {"name": "goal", "position": [x, 0, 0.2], "quaternion": [1, 0, 0, 0]},
        ],
    }, "trans": []}


def document():
    return {"name": "move", "kind": "multi_pose", "robot": "g2", "solver_profile": "dual",
            "targets": {"left": target(0.1), "right": target(0.2)}}


def action():
    return {"type": "move", **{key: value for key, value in document().items() if key not in {"name", "kind"}}}


def test_dual_ee_blueprint_example_compiles_and_admits_through_native_entry_points():
    path = Path(__file__).resolve().parents[2] / "examples" / "blueprint" / "dual-ee-move.yaml"
    compiled = loads_blueprint(path.read_text(encoding="utf-8"))
    admitted = admit_blueprint(compiled, base_path=path.parent)
    entry = admitted.for_node((), "move_both")[0]
    assert len(entry.unit.motion_list) == 1
    motion = entry.unit.motion_list[0]
    assert isinstance(motion, MultiPoseMotion)
    assert set(motion.targets) == {"left_gripper_center", "right_gripper_center"}
    assert {item.ee for item in entry.pose_sets} == set(motion.targets)
    for ee, x in (("left_gripper_center", 0.25), ("right_gripper_center", -0.25)):
        frozen = entry.candidates_for(entry.unit.name, motion.name, ee=ee)
        assert isinstance(frozen, Ok) and frozen.value[0].position == (0.55, x, 1.0)


def test_multi_pose_model_is_immutable_and_round_trips_without_single_ee_defaults():
    raw = document()
    motion = decode_motion(raw, "$.motion")
    assert isinstance(motion, MultiPoseMotion)
    assert motion_pose_targets(motion) == motion.targets
    raw["targets"].clear()
    assert set(motion.targets) == {"left", "right"}
    with pytest.raises(TypeError):
        motion.targets["other"] = motion.targets["left"]
    assert encode_motion(motion) == document()
    for field, value in (("name", ""), ("robot", ""), ("solver_profile", None), ("targets", {})):
        with pytest.raises((TypeError, ValueError)):
            replace(motion, **{field: value})


@pytest.mark.parametrize("targets", [{}, {"left": target()}, {" left": target(), "right": target()},
                                     {"": target(), "right": target()}, {1: target(), "right": target()}])
def test_targets_require_two_exact_end_effector_names(targets):
    with pytest.raises(ConfigurationError):
        decode_motion({**document(), "targets": targets}, "$.motion")


@pytest.mark.parametrize("field,value", [("ee", "left"), ("target", target()), ("hold_axis", {}),
                                         ("grasp_object", "cup"), ("allow_boundary_collision", "none"),
                                         ("withdrawal", False)])
def test_multi_pose_motion_rejects_single_ee_options(field, value):
    with pytest.raises(ConfigurationError, match="unknown field"):
        decode_motion({**document(), field: value}, "$.motion")


@pytest.mark.parametrize("field,value", [("ee", "left"), ("pose", target()), ("trans", []),
                                         ("allow_boundary_collision", "none"), ("withdrawal", {}),
                                         ("hold_axis", {})])
def test_standard_multi_move_rejects_ambiguous_or_unsupported_options(field, value):
    with pytest.raises(ConfigurationError, match="unknown field"):
        compile_action({**action(), field: value}, name="move", path="$.action")


def test_standard_move_and_canonical_task_keep_a_single_simultaneous_motion():
    compiled = compile_action(action(), name="both", path="$.action")
    assert len(compiled.motion_list) == 1
    assert isinstance(compiled.motion_list[0], MultiPoseMotion)
    task = TaskConfig(1, "dual", (compiled,))
    encoded = task_to_dict(task)
    assert isinstance(encoded, Ok)
    decoded = task_from_dict(encoded.value)
    assert isinstance(decoded, Ok) and decoded.value == task
    admitted = admit_task(task)
    assert isinstance(admitted, Ok)
    assert {item.ee for item in admitted.value.pose_sets} == {"left", "right"}
    for ee, x in (("left", 0.1), ("right", 0.2)):
        candidates = admitted.value.candidates_for("both", "move", ee=ee)
        assert isinstance(candidates, Ok) and candidates.value[0].position[0] == x
    assert isinstance(admitted.value.candidates_for("both", "move"), Err)


def test_single_pose_move_remains_a_pose_motion():
    motion = compile_action({"type": "move", "robot": "g2", "ee": "left", "pose": target(),
                             "solver_profile": "left"}, name="one", path="$.action").motion_list[0]
    assert isinstance(motion, PoseMotion)
    assert motion_pose_targets(motion) == {"left": motion.target}


def test_canonical_task_cannot_append_withdrawal_to_a_multi_pose_action():
    compiled = compile_action(action(), name="both", path="$.action")
    task = task_to_dict(TaskConfig(1, "dual", (compiled,)))
    assert isinstance(task, Ok)
    task.value["actions"][0]["motions"]["withdrawal"] = {
        "kind": "joints", "robot": "g2", "solver_profile": "dual", "joints": {"joint": 0},
        "withdrawal": True,
    }
    result = task_from_dict(task.value)
    assert isinstance(result, Err) and "does not support Action withdrawal" in result.error.message


def test_multi_pose_preserves_each_frame_transform_and_motion_constraints():
    raw = action()
    left = raw["targets"]["left"]
    left["name"] = "world_to_phone"
    left["pose"].update(frame="object_link", object="phone", link="shell")
    left["trans"] = [{"name": "phone_to_left", "from_object": "phone", "to_link": "left"}]
    raw["targets"]["right"]["pose"]["frame"] = "ee"
    raw["constraints"] = {"lock_joints": ["neck"], "limits": {"velocity": 0.3}}
    compiled = compile_action(raw, name="both", path="$.action").motion_list[0]
    assert isinstance(compiled, MultiPoseMotion)
    encoded = encode_motion(compiled)
    assert encoded["targets"] == raw["targets"]
    assert encoded["constraints"] == raw["constraints"]


def test_multi_pose_requires_a_solver_profile_and_rejects_candidate_expansion():
    raw = document()
    del raw["solver_profile"]
    with pytest.raises(ConfigurationError, match="solver_profile"):
        decode_motion(raw, "$.motion")
    raw = document()
    raw["targets"]["left"]["pose"]["data"].append(
        {"name": "other", "position": [0, 0, 0], "quaternion": [1, 0, 0, 0]})
    with pytest.raises(ConfigurationError, match="exactly one final pose candidate"):
        decode_motion(raw, "$.motion")


@pytest.mark.parametrize("samples", [1, 2])
def test_multi_pose_rejects_all_sampled_transforms(samples):
    raw = document()
    raw["targets"]["left"]["trans"] = [
        {"name": "tool_to_sample", "position": [0, 0, 0], "rotation_axis": "z", "samples": samples}]
    with pytest.raises(ConfigurationError, match="does not support sampled pose transforms"):
        decode_motion(raw, "$.motion")


def test_external_sources_freeze_per_end_effector_and_multiple_entries_fail(tmp_path):
    raw = document()
    entries = target()["pose"]["data"]
    (tmp_path / "left.json").write_text(json.dumps(entries), encoding="utf-8")
    raw["targets"]["left"]["pose"].update(source="local", data="left.json")
    raw["targets"]["right"]["pose"].update(source="remote", data="https://poses.test/right")
    motion = decode_motion(raw, "$.motion")
    frozen = admit_motion_pose_sets(motion, action_name="both", base_path=tmp_path,
                                    remote_loader=lambda _: json.dumps(entries))
    assert isinstance(frozen, Ok)
    assert [item.ee for item in frozen.value] == ["left", "right"]
    assert frozen.value[0].origin == str(tmp_path / "left.json")
    assert frozen.value[1].origin == "https://poses.test/right"
    assert all(len(item.sha256) == 64 for item in frozen.value)
    multiple = [*entries, {**entries[0], "name": "second"}]
    rejected = admit_motion_pose_sets(motion, action_name="both", base_path=tmp_path,
                                      remote_loader=lambda _: json.dumps(multiple))
    assert isinstance(rejected, Err) and "exactly one final pose candidate" in rejected.error.message


def test_blueprint_rebinds_only_the_selected_inline_end_effector():
    graph = {"schema": "mission-blueprint/3", "name": "dual", "entry": "run",
             "inputs": {"x": {"type": "number"}}, "run": {"kind": "action", "action": action(),
                 "bindings": [{"path": ["targets", "left", "pose", "data", 0, "position", 0],
                               "type": "number", "value": {"input": "x"}}]}}
    compiled = compile_blueprint(graph)
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["run"].config)
    config["action"]["targets"]["left"]["pose"]["data"][0]["position"][0] = 0.7
    rebound = admitted.for_node((), "run", config)[0]
    left = rebound.candidates_for(rebound.unit.name, "move", ee="left")
    right = rebound.candidates_for(rebound.unit.name, "move", ee="right")
    assert isinstance(left, Ok) and left.value[0].position[0] == 0.7
    assert isinstance(right, Ok) and right.value[0].position[0] == 0.2
    assert admitted.entries[0].pose_sets[0].entries[0].position[0] == 0.1


def test_blueprint_rebinding_keeps_external_targets_frozen():
    calls = []
    body = action()
    body["targets"]["right"]["pose"].update(source="remote", data="https://poses.test/right")
    graph = {"schema": "mission-blueprint/3", "name": "dual", "entry": "run",
             "run": {"kind": "action", "action": body}}

    def load(url):
        calls.append(url)
        return json.dumps(target(0.2)["pose"]["data"])

    compiled = compile_blueprint(graph)
    admitted = admit_blueprint(compiled, remote_loader=load)
    rebound = admitted.for_node((), "run", thaw_value(compiled.nodes["run"].config))[0]
    assert calls == ["https://poses.test/right"]
    assert rebound.pose_sets == admitted.entries[0].pose_sets
