import math
from copy import deepcopy

import pytest

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.config import dumps_task, loads_task, task_from_dict, task_to_dict
from fastsim_plugin_mission.task.motions import (
    CuroboAttachmentMotion,
    JointMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
)


def complete_document() -> dict[str, object]:
    return {
        "format_version": 1,
        "name": "three_kind_task",
        "actions": [
            {
                "name": "pose_action",
                "type": "move",
                "robot": "robot",
                "motions": {
                    "move": {
                        "kind": "pose",
                        "arm": "left_arm",
                        "solver_profile": "default",
                        "pose": {
                            "source": "inline",
                            "frame": "object_link",
                            "data": [
                                {
                                    "name": "candidate_a",
                                    "position": [0.1, 0.2, 0.3],
                                    "quaternion": [1.0, 0.0, 0.0, 0.0],
                                },
                                {
                                    "name": "candidate_b",
                                    "position": [0.2, 0.2, 0.3],
                                    "quaternion": [0.0, 0.0, 0.0, 1.0],
                                },
                            ],
                            "object": "cabinet",
                            "link": "handle",
                        },
                    }
                },
            },
            {
                "name": "joint_action",
                "type": "restore_joint_state",
                "robot": "robot",
                "motions": {
                    "restore": {
                        "kind": "joints",
                        "arm": "left_arm",
                        "solver_profile": "default",
                        "joints": {"joint_1": 0.5, "joint_2": -0.25},
                    }
                },
            },
            {
                "name": "navigate_action",
                "type": "navigate",
                "robot": "robot",
                "motions": {
                    "navigate": {
                        "kind": "navigation",
                        "solver_profile": "default",
                        "pose": {"x": 1.0, "y": -2.0, "yaw": 1.57},
                    }
                },
            },
            {
                "name": "joints_action",
                "type": "release",
                "robot": "robot",
                "motions": {
                    "open": {
                        "kind": "joints",
                        "arm": "left_arm",
                        "joints": {"finger_left": 0.04, "finger_right": 0.04},
                    }
                },
            },
            {
                "name": "physical_attach",
                "type": "physical_attachment",
                "robot": "robot",
                "motions": {
                    "change": {
                        "kind": "physical_attachment",
                        "arm": "left_arm",
                        "operation": "attach",
                        "object": "cup",
                        "link": "ee",
                    }
                },
            },
            {
                "name": "curobo_attach",
                "type": "curobo_attachment",
                "robot": "robot",
                "motions": {
                    "change": {
                        "kind": "curobo_attachment",
                        "solver_profile": "default",
                        "operation": "attach",
                        "object": "cup",
                    }
                },
            },
        ],
        "policy": {
            "retry": {"max_attempts": 3},
            "snapshot": {"enabled": True},
        },
    }


def test_three_motion_kinds_decode_to_independent_dtos() -> None:
    task = task_from_dict(complete_document())
    assert isinstance(task, Ok)
    task = task.value
    motions = [action.motion_list[0] for action in task.actions]
    assert [type(motion) for motion in motions] == [
        PoseMotion,
        JointMotion,
        NavigationMotion,
        JointMotion,
        PhysicalAttachmentMotion,
        CuroboAttachmentMotion,
    ]
    assert [motion.name for motion in motions] == [
        "move",
        "restore",
        "navigate",
        "open",
        "change",
        "change",
    ]
    assert all(
        cls.__bases__ == (object,)
        for cls in (
            PoseMotion,
            JointMotion,
            NavigationMotion,
            PhysicalAttachmentMotion,
            CuroboAttachmentMotion,
        )
    )
    assert all(not hasattr(motion, "attachment") for motion in motions)


@pytest.mark.parametrize("format", ["json", "yaml"])
def test_task_codec_round_trips_every_motion(format: str) -> None:
    task = task_from_dict(complete_document())
    assert isinstance(task, Ok)
    task = task.value
    encoded = dumps_task(task, format)
    assert isinstance(encoded, Ok)
    decoded = loads_task(encoded.value, format)
    assert decoded == Ok(task)
    encoded_mapping = task_to_dict(task)
    assert isinstance(encoded_mapping, Ok)
    encoded_action = encoded_mapping.value["actions"][0]
    assert encoded_action["name"] == "pose_action"
    assert list(encoded_action) == ["name", "type", "robot", "motions"]
    assert "name" not in encoded_action["motions"]["move"]
    assert encoded_action["motions"]["move"]["solver_profile"] == "default"
    assert "solver_profile" not in encoded_mapping.value["actions"][3]["motions"]["open"]


@pytest.mark.parametrize("field", ["arm", "link", "collision"])
def test_curobo_attachment_rejects_non_solver_fields(field: str) -> None:
    value = complete_document()
    motion = value["actions"][5]["motions"]["change"]
    motion[field] = "left_arm"

    invalid = task_from_dict(value)

    assert isinstance(invalid, Err)
    assert "unknown field" in str(invalid.error)
    assert field in str(invalid.error)


def test_kinematic_motion_rejects_legacy_attachment_tail() -> None:
    value = complete_document()
    value["actions"][3]["motions"]["open"]["attachment"] = {
        "operation": "detach",
        "object": "cup",
    }

    invalid = task_from_dict(value)

    assert isinstance(invalid, Err)
    assert "unknown field" in str(invalid.error)
    assert "attachment" in str(invalid.error)


def test_legacy_motion_type_discriminator_is_rejected() -> None:
    value = complete_document()
    motion = value["actions"][0]["motions"]["move"]
    motion["type"] = motion.pop("kind")

    invalid = task_from_dict(value)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].motions.move"
    assert "missing required field(s): 'kind'" in invalid.error.detail


def test_solver_profile_must_be_a_non_empty_optional_string() -> None:
    value = complete_document()
    value["actions"][0]["motions"]["move"]["solver_profile"] = ""

    invalid = task_from_dict(value)

    assert isinstance(invalid, Err)
    assert invalid.error.path.endswith(".solver_profile")


def test_joint_maps_are_absolute_read_only_and_finite() -> None:
    decoded = task_from_dict(complete_document())
    assert isinstance(decoded, Ok)
    action = decoded.value.actions[1]
    joint = action.motion_list[0]
    assert dict(joint.joints) == {"joint_1": 0.5, "joint_2": -0.25}
    with pytest.raises(TypeError):
        joint.joints["joint_1"] = 3.0

    value = complete_document()
    value["actions"][1]["motions"]["restore"]["joints"]["joint_1"] = math.inf
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "must be finite" in str(invalid.error)


@pytest.mark.parametrize("field", ["relative", "target", "speed", "collision"])
def test_arm_joint_and_pose_removed_fields_are_rejected(field: str) -> None:
    value = complete_document()
    if field == "relative":
        motion = value["actions"][1]["motions"]["restore"]
    else:
        motion = value["actions"][0]["motions"]["move"]
    motion[field] = True
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "unknown field" in str(invalid.error)
    assert field in str(invalid.error)


@pytest.mark.parametrize("field", ["preserve", "arm"])
def test_navigate_has_only_explicit_planar_pose(field: str) -> None:
    value = complete_document()
    value["actions"][2]["motions"]["navigate"][field] = True
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "unknown field" in str(invalid.error)


def test_navigate_yaw_is_required() -> None:
    value = complete_document()
    del value["actions"][2]["motions"]["navigate"]["pose"]["yaw"]
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "missing required field" in str(invalid.error)
    assert "yaw" in str(invalid.error)


@pytest.mark.parametrize("field", ["ratio", "width", "delta"])
def test_joints_v1_accepts_only_absolute_joints(field: str) -> None:
    value = complete_document()
    value["actions"][3]["motions"]["open"][field] = 0.5
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert field in str(invalid.error)


@pytest.mark.parametrize(
    ("frame", "object_name", "link", "message"),
    [
        ("object", None, None, "object frame requires pose.object"),
        ("object_link", "cabinet", None, "requires pose.object and pose.link"),
        ("world", "cabinet", None, "does not allow pose.object or pose.link"),
        ("robot", None, "handle", "does not allow pose.object or pose.link"),
        ("ee", "cabinet", None, "does not allow pose.object or pose.link"),
    ],
)
def test_pose_frame_requirements(
    frame: str,
    object_name: str | None,
    link: str | None,
    message: str,
) -> None:
    value = complete_document()
    pose = value["actions"][0]["motions"]["move"]["pose"]
    pose["frame"] = frame
    pose.pop("object", None)
    pose.pop("link", None)
    if object_name is not None:
        pose["object"] = object_name
    if link is not None:
        pose["link"] = link
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert message in str(invalid.error)


@pytest.mark.parametrize("source", ["local", "remote"])
def test_external_pose_sources_require_string_data(source: str) -> None:
    value = complete_document()
    pose = value["actions"][0]["motions"]["move"]["pose"]
    pose["source"] = source
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "expected a non-empty string" in str(invalid.error)


def test_inline_pose_rejects_duplicate_candidates_and_non_unit_quaternion() -> None:
    duplicate = complete_document()
    entries = duplicate["actions"][0]["motions"]["move"]["pose"]["data"]
    entries[1]["name"] = entries[0]["name"]
    invalid = task_from_dict(duplicate)
    assert isinstance(invalid, Err)
    assert "PoseEntry names must be unique" in str(invalid.error)

    non_unit = complete_document()
    non_unit["actions"][0]["motions"]["move"]["pose"]["data"][0]["quaternion"] = [2.0, 0.0, 0.0, 0.0]
    invalid = task_from_dict(non_unit)
    assert isinstance(invalid, Err)
    assert "unit length" in str(invalid.error)


def test_pose_cannot_appear_on_non_pose_motion() -> None:
    value = complete_document()
    value["actions"][1]["motions"]["restore"]["pose"] = deepcopy(value["actions"][0]["motions"]["move"]["pose"])
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "unknown field" in str(invalid.error)
    assert "pose" in str(invalid.error)


def test_motion_name_comes_only_from_the_mapping_key() -> None:
    value = complete_document()
    value["actions"][0]["motions"]["move"]["name"] = "duplicate_name"
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "enclosing motions key" in str(invalid.error)


@pytest.mark.parametrize(
    "field",
    [
        "header",
        "actor",
        "action_id",
        "end_effector_id",
        "controlled_frame",
        "motion_list",
        "goal_config",
        "visualization_config",
        "extra_parameters",
        "retry",
    ],
)
def test_action_schema_rejects_noncanonical_fields(field: str) -> None:
    value = complete_document()
    value["actions"][0][field] = {}
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert field in str(invalid.error)


def test_special_is_closed_and_typed() -> None:
    value = complete_document()
    value["actions"][0]["special"] = {
        "pose_bindings": [{"motions": ["move", "other"]}],
        "planner": "hidden",
    }
    invalid = task_from_dict(value)
    assert isinstance(invalid, Err)
    assert "planner" in str(invalid.error)

    duplicate = complete_document()
    duplicate["actions"][0]["special"] = {
        "pose_bindings": [
            {"motions": ["move", "other"]},
            {"motions": ["move", "third"]},
        ]
    }
    invalid = task_from_dict(duplicate)
    assert isinstance(invalid, Err)
    assert "at most one pose binding" in str(invalid.error)
