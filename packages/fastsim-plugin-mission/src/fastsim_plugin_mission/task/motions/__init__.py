"""Canonical Motion DTOs and strict codecs."""

from fastsim_plugin_mission.task.motions.codec import (
    decode_motion,
    decode_motion_slot,
    encode_motion,
    encode_motion_slot,
)
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
    PosePathMotion,
)

__all__ = [
    "AttachmentOperation",
    "CuroboAttachmentMotion",
    "FluidMotion",
    "JointMotion",
    "MotionConfig",
    "MotionKind",
    "NavigationMotion",
    "NavigationPose",
    "PhysicalAttachmentMotion",
    "PoseMotion",
    "PosePathMotion",
    "decode_motion",
    "decode_motion_slot",
    "encode_motion",
    "encode_motion_slot",
]
