"""Joint goalset declarations do not silently free unmentioned coordinates."""

from copy import deepcopy

import pytest

from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.joint_policy import resolve_joint_motion


def document():
    return {
        "name": "stow",
        "kind": "joints",
        "robot": "robot",
        "solver_profile": "curobo",
        "joints": {"shoulder": -1.0},
        "goalset": {
            "samples": {"x": {"minimum": -0.2, "maximum": 0.2, "count": 3}},
        },
        "free_joints": ["wrist"],
        "tolerance": 0.005,
        "hold_axis": {"ee": "arm", "frame": "object", "object": "cup", "axis": [0, 0, 1]},
        "allow_boundary_collision": "start",
    }


def test_goalset_roundtrip_sampling_and_unmentioned_yaw_is_held():
    motion = decode_motion(document(), "motion")
    assert decode_motion(encode_motion(motion), "motion") == motion
    rows, policy = resolve_joint_motion(motion, ("x", "yaw", "shoulder", "wrist"), (1, 0.7, 0, 0.3))
    for actual, expected in zip(rows, ((0.8, 0.7, -1, 0.3), (1, 0.7, -1, 0.3), (1.2, 0.7, -1, 0.3)), strict=True):
        assert actual == pytest.approx(expected)
    assert tuple(policy.held_positions) == ("yaw",)


@pytest.mark.parametrize("mutation", ["overlap", "unknown", "unbounded", "nan", "duplicate", "reference"])
def test_invalid_joint_goalset_rejected(mutation):
    raw = deepcopy(document())
    if mutation == "overlap":
        raw["free_joints"] = ["shoulder"]
    elif mutation == "unknown":
        raw["free_joints"] = ["missing"]
    elif mutation == "unbounded":
        raw["goalset"]["samples"]["x"]["count"] = 257
    elif mutation == "nan":
        raw["goalset"]["samples"]["x"]["minimum"] = float("nan")
    elif mutation == "duplicate":
        raw["free_joints"] = ["wrist", "wrist"]
    else:
        raw["goalset"]["samples"]["x"]["reference"] = "unknown"
    with pytest.raises(ValueError):
        motion = decode_motion(raw, "motion")
        resolve_joint_motion(motion, ("x", "yaw", "shoulder", "wrist"), (0, 0, 0, 0))


def test_sampling_only_holds_every_other_joint_and_validates_contact_configuration():
    raw = document()
    del raw["joints"]
    raw.update(contact_scope="attached_object", max_initial_penetration=0.025)
    motion = decode_motion(raw, "motion")
    assert decode_motion(encode_motion(motion), "motion") == motion
    _, policy = resolve_joint_motion(motion, ("x", "yaw", "shoulder", "wrist"), (0, 0.7, -1, 0.3))
    assert tuple(policy.held_positions) == ("yaw", "shoulder")
    raw["contact_scope"] = "unknown"
    with pytest.raises(ValueError, match="contact_scope"):
        decode_motion(raw, "motion")
