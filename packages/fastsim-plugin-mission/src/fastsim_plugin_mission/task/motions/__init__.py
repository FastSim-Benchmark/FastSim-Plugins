"""Canonical Motion DTOs and strict codecs."""

from fastsim_plugin_mission.task.motions.axis_hold import AxisHold
from fastsim_plugin_mission.task.motions.codec import (
    decode_motion,
    decode_motion_slot,
    encode_motion,
    encode_motion_slot,
)
from fastsim_plugin_mission.task.motions.constraints import MotionConstraints
from fastsim_plugin_mission.task.motions.contact_exit_config import ContactExit, ContactExitContact
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    DoorContact,
    DoorHandoff,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    MultiPoseMotion,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
    RevoluteDoorMotion,
    RevoluteDoorTarget,
)

__all__ = [
    "AttachmentOperation",
    "AxisHold",
    "ContactExit",
    "ContactExitContact",
    "CuroboAttachmentMotion",
    "DoorContact",
    "DoorHandoff",
    "FluidMotion",
    "JointMotion",
    "MotionConfig",
    "MotionConstraints",
    "MotionKind",
    "MultiPoseMotion",
    "NavigationMotion",
    "NavigationPose",
    "PhysicalAttachmentMotion",
    "PoseMotion",
    "RevoluteDoorMotion",
    "RevoluteDoorTarget",
    "decode_motion",
    "decode_motion_slot",
    "encode_motion",
    "encode_motion_slot",
]
