"""An action can select execution while retaining one shared constructor."""

from dataclasses import fields, replace

import pytest

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.door_execution_mode import door_execution_config
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


def motion(mode="solver_default", contact="grasp"):
    return decode_motion({
        "name": "door", "kind": "revolute_door", "robot": "g2", "ee": "left",
        "solver_profile": "qp", "execution_mode": mode,
        "door": {"object": "microwave", "joint": "hinge", "target_angle_rad": 0.0},
        "contact": {"geometry": "handle", "robot_frames": ["left"], "mode": contact},
    }, "$")


@pytest.mark.parametrize("mode", ["solver_default", "full_trajectory", "incremental"])
def test_modes_roundtrip(mode):
    value = motion(mode)
    encoded = encode_motion(value)
    assert ("execution_mode" in encoded) == (mode != "solver_default")
    assert decode_motion(encoded, "$") == value


@pytest.mark.parametrize("mode", [None, True, 1, [], "full", " incremental", ""])
def test_invalid_mode_rejected(mode):
    with pytest.raises(ConfigurationError):
        motion(mode)


def test_shared_constructor_opening_full_closing_incremental_only_changes_dispatch():
    shared = WholeBodyQPConfig("robot.urdf", "left", full_trajectory_duration_s=20.)
    assert door_execution_config(shared, motion()) is shared
    assert door_execution_config(shared, motion("full_trajectory")) is shared
    closing = door_execution_config(shared, motion("incremental", "push"))
    assert closing.full_trajectory_duration_s == 0.
    for field in fields(shared):
        if field.name != "full_trajectory_duration_s":
            assert getattr(shared, field.name) == getattr(closing, field.name)
    assert shared.full_trajectory_duration_s == 20.
    assert door_execution_config(closing, motion("incremental", "push")) == closing


def test_full_rejects_push_and_external_release_and_missing_duration():
    with pytest.raises(ConfigurationError, match="retained grasp"):
        motion("full_trajectory", "push")
    config = WholeBodyQPConfig("robot.urdf", "left")
    with pytest.raises(ValueError, match="positive"):
        door_execution_config(config, motion("full_trajectory"))
    with pytest.raises(ValueError, match="external release"):
        door_execution_config(replace(config, full_trajectory_duration_s=20.),
                              motion("full_trajectory"), external_release=True)


@pytest.mark.parametrize("handoff", [False, True])
def test_full_rejects_secondary_and_handoff(handoff):
    value = encode_motion(motion())
    value.update(execution_mode="full_trajectory", secondary_ee={
        "ee": "right", "target": {
            "name": "world_to_right", "trans": [], "pose": {
                "source": "inline", "frame": "world", "data": [
                    {"name": "goal", "position": [0.3, 1, 0], "quaternion": [1, 0, 0, 0]},
                ],
            },
        },
    })
    if handoff:
        value["handoff"] = {
            "pull_effector": "right_tip", "push_effector": "left_tip", "push_geometry": "panel",
        }
    with pytest.raises(ConfigurationError, match="retained grasp"):
        decode_motion(value, "$")


@pytest.mark.parametrize("mode", ["incremental", "full_trajectory"])
@pytest.mark.parametrize("extra", [
    {"pipelined_execution": True},
    {"pipelined_execution": True, "continuation_horizon_s": .05},
])
def test_explicit_modes_reject_conflicting_execution(mode, extra):
    config = WholeBodyQPConfig("robot.urdf", "left", **extra)
    with pytest.raises(ValueError, match="pipeline or continuation"):
        door_execution_config(config, motion(mode))
    assert door_execution_config(config, motion()) is config
