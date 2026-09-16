"""Task joint constraints must use the dedicated constraints block."""

import pytest

from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion

PROFILE_FIELDS = {
    "lock_joints": ["waist"],
    "capture_lock_joints": ["waist"],
    "held_joints": ["waist"],
    "held_joint_targets": {"waist": 0.0},
    "joint_velocity_limits": {"wrist": 0.4},
    "velocity_limits": {"wrist": 0.4},
    "limits": {"velocity": {"wrist": 0.4}},
}

MOTIONS = [
    {"name": "move", "kind": "joints", "robot": "robot", "joints": {"shoulder": 0.5}},
    {"name": "candidates", "kind": "joints", "robot": "robot", "goalset": {"candidates": [{"shoulder": 0.5}]}},
    {"robot": "robot", "name": "navigate", "kind": "navigation", "pose": {"x": 1.0, "y": 0.0, "yaw": 0.0}},
    {"robot": "robot",
        "name": "open", "kind": "revolute_door", "ee": "arm",
        "door": {"object": "door", "joint": "hinge", "target_angle_rad": 0.8},
        "contact": {"geometry": "handle", "robot_frames": ["finger"]},
    },
]


@pytest.mark.parametrize("document", MOTIONS, ids=lambda value: value["kind"])
def test_task_freedom_and_profile_reference_roundtrip(document):
    motion = decode_motion({
        **document, "solver_profile": "configured", "free_joints": ["wrist"],
        "unspecified_joints": "free",
    }, "$.motion")
    assert motion.solver_profile == "configured"
    assert motion.free_joints == ("wrist",)
    assert motion.unspecified_joints == "free"
    assert decode_motion(encode_motion(motion), "$.motion") == motion


@pytest.mark.parametrize("field,value", PROFILE_FIELDS.items())
@pytest.mark.parametrize("document", MOTIONS, ids=lambda value: value["kind"])
def test_motion_and_custom_action_reject_profile_overrides(document, field, value):
    raw = {**document, "solver_profile": "configured", field: value}
    with pytest.raises(ConfigurationError, match=field):
        decode_motion(raw, "$.motion")
    with pytest.raises(ConfigurationError, match=field):
        compile_action({"type": "custom", "motions": [raw]}, name="custom", path="$.action")


@pytest.mark.parametrize("field,value", PROFILE_FIELDS.items())
def test_standard_action_and_actor_reject_profile_overrides(field, value):
    with pytest.raises(ConfigurationError, match=field):
        compile_action(
            {
                "type": "move_to_joint_state",
                "robot": "robot",
                "solver_profile": "configured",
                "joints": {"shoulder": 0.5},
                field: value,
            },
            name="move",
            path="$.action",
        )



@pytest.mark.parametrize("field,value", PROFILE_FIELDS.items())
def test_goalset_cannot_hide_profile_overrides(field, value):
    with pytest.raises(ConfigurationError, match="unknown joint goalset fields"):
        decode_motion({"name": "candidates", "kind": "joints", "robot": "robot",
                       "solver_profile": "configured", "goalset": {field: value}}, "$.motion")
