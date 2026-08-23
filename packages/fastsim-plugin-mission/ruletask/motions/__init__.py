"""Canonical Motion DTOs and strict codecs."""

from ruletask.motions.codec import (
    decode_motion,
    decode_motion_slot,
    encode_motion,
    encode_motion_slot,
)
from ruletask.motions.models import (
    AttachmentConfig,
    AttachmentOperation,
    PoseMotion,
    JointMotion,
    MotionConfig,
    MotionKind,
    NavigationMotion,
    NavigationPose,
)

__all__ = [
    "AttachmentConfig",
    "AttachmentOperation",
    "PoseMotion",
    "JointMotion",
    "MotionConfig",
    "MotionKind",
    "NavigationMotion",
    "NavigationPose",
    "decode_motion",
    "decode_motion_slot",
    "encode_motion",
    "encode_motion_slot",
]
