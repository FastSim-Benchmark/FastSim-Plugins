from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class Capability(StrEnum):
    WHOLE_BODY_VELOCITY_QP = "wholebody.velocity_qp"
    ARM_IK = "arm.ik"
    ARM_MULTI_EE_IK = "arm.multi_ee_ik"
    ARM_MULTI_EE_MOTION_PLANNING = "arm.multi_ee_motion_planning"
    MOTION_CONFIGURATION = "model.motion_configuration"
    ARM_FK = "arm.fk"
    ARM_MOTION_PLANNING = "arm.motion_planning"
    ARM_REALTIME_MPC = "arm.realtime_mpc"
    WORLD_COLLISION_CONTROL = "world.collision_control"
    WORLD_ATTACHMENT_CONTROL = "world.attachment_control"
    WORLD_QUERY = "world.query"
    NAVIGATION_PATH_PLANNING = "navigation.path_planning"
    NAVIGATION_PATH_VALIDATION = "navigation.path_validation"
    NAVIGATION_REALTIME_MPC = "navigation.realtime_mpc"


@dataclass(frozen=True, slots=True)
class SolverDescriptor:
    backend_id: str
    backend_version: str
    capabilities: frozenset[Capability]
    thread_safe: bool = False

    def __post_init__(self) -> None:
        if not self.backend_id or not self.backend_version:
            raise ValueError("backend id and version must be non-empty")
        object.__setattr__(self, "capabilities", frozenset(self.capabilities))
