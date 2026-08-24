"""Authoritative arm-solver model identity exposed by a backend instance."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.models import Transform


@dataclass(frozen=True, slots=True)
class ArmSolverReferenceLink:
    """One solver-root-to-reference transform at the solver neutral state."""

    link_id: str
    solver_root_to_link_neutral: Transform


@dataclass(frozen=True, slots=True)
class ArmSolverModelDescriptor:
    """Backend-authoritative arm model identity and ordered joint contract."""

    model_id: str
    model_sha256: str
    root_link: str
    joint_names: tuple[str, ...]
    reference_links: tuple[ArmSolverReferenceLink, ...]
    multi_robot_isolation: bool = False


@runtime_checkable
class ArmSolverModelDescriptorProvider(Protocol):
    """Optional backend capability for publishing its loaded arm model."""

    @property
    def arm_model_descriptor(self) -> ArmSolverModelDescriptor: ...


__all__ = [
    "ArmSolverModelDescriptor",
    "ArmSolverModelDescriptorProvider",
    "ArmSolverReferenceLink",
]
