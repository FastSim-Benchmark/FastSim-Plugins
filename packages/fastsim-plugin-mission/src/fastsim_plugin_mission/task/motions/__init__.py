"""Canonical Motion DTOs and strict codecs."""

from fastsim_plugin_mission.task.motions.axis_hold import AxisHold
from fastsim_plugin_mission.task.motions.codec import (
    decode_motion,
    decode_motion_slot,
    encode_motion,
    encode_motion_slot,
)
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    DoorContact,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
    PosePathMotion,
    RevoluteDoorMotion,
    RevoluteDoorTarget,
)

__all__ = [
    "AttachmentOperation",
    "AxisHold",
    "CuroboAttachmentMotion",
    "DoorContact",
    "FluidMotion",
    "JointMotion",
    "MotionConfig",
    "MotionKind",
    "NavigationMotion",
    "NavigationPose",
    "PhysicalAttachmentMotion",
    "PoseMotion",
    "PosePathMotion",
    "RevoluteDoorMotion",
    "RevoluteDoorTarget",
    "decode_motion",
    "decode_motion_slot",
    "encode_motion",
    "encode_motion_slot",
]
