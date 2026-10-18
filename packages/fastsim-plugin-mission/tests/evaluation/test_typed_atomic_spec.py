from copy import deepcopy

import pytest

from fastsim_plugin_mission.evaluation.atomic_spec import lower_typed


def document():
    actions = {
        "pick": {
            "type": "pick",
            "robot": "robot",
            "ee": "tcp",
            "pose": {"pose": {"frame": "object", "object": "cup"}},
            "gripper": {"open": {"finger": -0.001}, "close": {"finger": -0.02}},
        },
        "lift": {
            "type": "move",
            "robot": "robot",
            "ee": "tcp",
            "pose": {"name": "world_to_cup", "pose": {"frame": "object", "object": "cup", "data": []}},
        },
        "place": {
            "type": "move",
            "robot": "robot",
            "ee": "tcp",
            "pose": {
                "name": "world_to_cup",
                "pose": {"frame": "world", "data": [{"position": [1, 2, 3], "quaternion": [0, 1, 0, 0]}]},
            },
        },
        "release": {
            "type": "custom",
            "robot": "robot",
            "motions": [{"kind": "joints", "name": "arbitrary-label", "joints": {"finger": -0.001}}],
        },
    }
    task = {"entry": "pick"}
    names = list(actions)
    for i, (name, action) in enumerate(actions.items()):
        task[name] = {"kind": "action", "action": action, "next": {"success": names[i + 1 : i + 2]}}
    return {
        "scenario": {"scene": {"robots": {"r": {}}, "objects": {"cup": {}}}, "behavior": {"task": task}},
        "plugins": {"mission": {"bindings": {"robot": "r"}}},
    }


def test_typed_pick_release_uses_declared_joint_and_goal_not_motion_label():
    raw = document()
    original = deepcopy(raw)
    atoms, mode, count = lower_typed(raw)
    assert raw == original
    assert mode == "typed_pick_move_structural_lowering" and count == 4
    assert [a["kind"] for a in atoms] == ["grasp", "place"]
    assert atoms[0]["object_entity_id"] == "objects.cup"
    assert atoms[1]["goal_xyz_m"] == [1, 2, 3]
    assert atoms[1]["goal_quat_xyzw"] == [1, 0, 0, 0]
    assert atoms[1]["release_position_m"] == -0.001
    assert atoms[1]["robot_entity_id"] == "robots.r"


@pytest.mark.parametrize("case", ["branch", "cycle", "frame", "ee", "object", "joint"])
def test_ambiguous_typed_tasks_fail_closed(case):
    raw = document()
    task = raw["scenario"]["behavior"]["task"]
    if case == "branch":
        task["pick"]["next"]["success"].append("place")
    if case == "cycle":
        task["release"]["next"]["success"] = ["pick"]
    if case == "frame":
        task["place"]["action"]["pose"]["pose"]["frame"] = "object"
    if case == "ee":
        task["place"]["action"]["ee"] = "another-tcp"
    if case == "object":
        task["pick"]["action"]["pose"]["pose"]["object"] = "unknown"
    if case == "joint":
        task["pick"]["action"]["gripper"]["close"] = {"other": -0.02}
    with pytest.raises(ValueError):
        lower_typed(raw)
