"""Authored direction constraints and captured-frame conversion."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task import AxisHold
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion
from fastsim_plugin_mission.task.pose import PoseFrame
from fastsim_plugin_mission.task.unisolver import FrameId


def motion_document(kind="joints"):
    document = {
        "kind": kind,
        "name": "carry",
        "robot": "arm",
        "solver_profile": "curobo",
        "hold_axis": {"ee": "arm", "frame": "object", "object": "cup", "axis": [0, 0, 1]},
    }
    if kind == "joints":
        document["joints"] = {"joint": 0.5}
    else:
        document["ee"] = "arm"
        document["target"] = {
            "name": "world_to_ee",
            "trans": [],
            "pose": {
                "source": "inline",
                "frame": "world",
                "data": [
                    {
                        "name": "goal",
                        "position": [0, 0, 0],
                        "quaternion": [1, 0, 0, 0],
                    }
                ],
            },
        }
    return document


@pytest.mark.parametrize("kind", ["pose", "joints"])
def test_parameter_round_trip_and_omission(kind):
    document = motion_document(kind)
    motion = decode_motion(document, "motion")
    assert motion.hold_axis == AxisHold(PoseFrame.OBJECT, (0, 0, 1), object="cup", ee="arm")
    assert decode_motion(encode_motion(motion), "motion") == motion
    del document["hold_axis"]
    assert "hold_axis" not in encode_motion(decode_motion(document, "motion"))


@pytest.mark.parametrize(
    "changes",
    [
        {"axis": [0, 0, 0]},
        {"axis": [0, 1]},
        {"axis": [True, 0, 1]},
        {"axis": [math.nan, 0, 1]},
        {"tolerance_rad": 0},
        {"tolerance_rad": math.pi},
        {"tolerance_rad": math.inf},
        {"tolerance_rad": True},
        {"unknown": 0},
        {"frame": "ee"},
        {"frame": "object_link"},
    ],
)
def test_invalid_declarations_fail_closed(changes):
    document = motion_document()
    document["hold_axis"].update(changes)
    with pytest.raises(ConfigurationError):
        decode_motion(document, "motion")


def test_parameter_requires_planner():
    document = motion_document()
    del document["solver_profile"]
    with pytest.raises(ConfigurationError, match="solver_profile"):
        decode_motion(document, "motion")


def captured_pose(quaternion):
    w, x, y, z = quaternion
    return SimpleNamespace(frame_id="world", xyz_m=(0, 0, 0), quat_xyzw=(x, y, z, w))


@pytest.mark.parametrize("kind", ["pose", "joints"])
@pytest.mark.parametrize(
    ("quaternion", "expected_axis"),
    [
        ((1, 0, 0, 0), (0, 0, 1)),
        ((math.sqrt(0.5), math.sqrt(0.5), 0, 0), (0, 1, 0)),
        ((math.sqrt(0.5), 0, math.sqrt(0.5), 0), (-1, 0, 0)),
        ((0, 1, 0, 0), (0, 0, -1)),
        ((0.5, 0.5, 0.5, 0.5), (0, 1, 0)),
    ],
)
def test_upright_cup_axis_is_resolved_for_arbitrary_ee_orientation(kind, quaternion, expected_axis):
    plugin = MissionPlugin.__new__(MissionPlugin)
    plugin._pose_entity_ids = {"cup": "objects.cup"}
    planning = SimpleNamespace(
        frame_catalog=SimpleNamespace(
            frames=(
                SimpleNamespace(
                    owner_entity_id="robot",
                    kind=FrameKind.EE,
                    name="arm",
                    frame_id="ee",
                ),
            )
        ),
        frame_transforms=(
            SimpleNamespace(
                target_frame="world",
                source_frame="ee",
                target_T_source=captured_pose(quaternion),
            ),
        ),
        scene_state=SimpleNamespace(
            entity_states=(
                SimpleNamespace(
                    entity_id="objects.cup",
                    pose=captured_pose((1, 0, 0, 0)),
                ),
            )
        ),
    )
    projection = SimpleNamespace(robot_root=SimpleNamespace(frame_id=FrameId("world")))
    target = SimpleNamespace(entity_id="robot", group="arm")
    motion = decode_motion(motion_document(kind), "motion")
    resolved = plugin._captured_axis_hold(planning, projection, target, motion)
    assert resolved.axis == pytest.approx(expected_axis, abs=1e-12)
    assert resolved.tolerance_rad == 0.01
    ee = plugin._captured_axis_hold(
        planning,
        projection,
        target,
        replace(motion, hold_axis=AxisHold(PoseFrame.EE, (0, 0, 1), ee="arm")),
    )
    assert ee.axis == pytest.approx((0, 0, 1), abs=1e-12)
    assert plugin._captured_axis_hold(planning, projection, target, replace(motion, hold_axis=None)) is None
    # A captured axis is data; changing later scene state cannot rotate it.
    planning.scene_state.entity_states[0].pose = captured_pose((0, 1, 0, 0))
    assert resolved.axis == pytest.approx(expected_axis, abs=1e-12)


def test_object_alias_is_bound_even_for_joint_only_constraint():
    motion = decode_motion(motion_document(), "motion")
    program = SimpleNamespace(units=(SimpleNamespace(motion_list=(motion,)),))
    assert MissionPlugin._task_pose_aliases(program) == ("cup",)
