"""Canonical Motion DTOs and strict codecs."""

from fastsim_plugin_mission.task.motions.codec import (
    decode_motion,
    decode_motion_slot,
    encode_motion,
    encode_motion_slot,
)
from fastsim_plugin_mission.task.motions.models import (
    AttachmentConfig,
    AttachmentOperation,
    FluidMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseMotion,
)

__all__ = [
    "AttachmentConfig",
    "AttachmentOperation",
    "FluidMotion",
    "JointMotion",
    "MotionConfig",
    "MotionKind",
    "NavigationMotion",
    "NavigationPose",
    "PoseMotion",
    "decode_motion",
    "decode_motion_slot",
    "encode_motion",
    "encode_motion_slot",
]
