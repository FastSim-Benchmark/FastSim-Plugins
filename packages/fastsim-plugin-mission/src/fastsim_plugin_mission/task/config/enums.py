"""Closed configuration enumerations."""

from enum import StrEnum


class ActionType(StrEnum):
    """All Action types supported by serialization format version 1."""

    MOVE = "move"
    NAVIGATE = "navigate"
    MOVE_TO_JOINT_STATE = "move_to_joint_state"
    RESTORE_JOINT_STATE = "restore_joint_state"
    RETREAT = "retreat"
    GRASP = "grasp"
    RELEASE = "release"
    SAFE_RELEASE = "safe_release"
    ACQUIRE = "acquire"
    PICK = "pick"
    PLACE = "place"
    INSERT = "insert"
    PULL = "pull"
    PUSH = "push"
    CLICK = "click"
    TWIST = "twist"
    POUR = "pour"
    FILL = "fill"
    PULL_REVOLUTE = "pull_revolute"
    PUSH_REVOLUTE = "push_revolute"
    PULL_AND_PUSH_REVOLUTE = "pull_and_push_revolute"
    PICK_AND_PLACE = "pick_and_place"
    PHYSICAL_ATTACHMENT = "physical_attachment"
    CUROBO_ATTACHMENT = "curobo_attachment"
    REVOLUTE = "revolute"
    CUSTOM = "custom"
