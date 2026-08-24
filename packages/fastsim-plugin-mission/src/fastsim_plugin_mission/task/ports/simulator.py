"""Simulator process boundary used by the synchronous execution engine."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.ports.models import (
    MotionExecutionCommand,
    MotionHandle,
    MotionResult,
    PoseResolutionRequest,
    SimulatorState,
    SnapshotHandle,
)
from fastsim_plugin_mission.task.pose.models import PoseEntry
from fastsim_plugin_mission.task.result import Result


class ProjectedMotionAdmissionErrorCode(StrEnum):
    INVALID_PROVENANCE = "invalid_provenance"
    STALE_BASIS = "stale_basis"
    MODEL_CHANGED = "model_changed"
    WORLD_CHANGED = "world_changed"
    ATTACHMENTS_CHANGED = "attachments_changed"
    CONTROLLER_CHANGED = "controller_changed"
    HOLD_UNAVAILABLE = "hold_unavailable"
    AUTHORITY_REVOKED = "authority_revoked"


@dataclass(frozen=True, slots=True)
class ProjectedMotionAdmissionError:
    """Atomic current-basis or carrier-hold rejection before submission."""

    code: ProjectedMotionAdmissionErrorCode
    message: str


@runtime_checkable
class SimulatorPort(Protocol):
    def read_state(self) -> SimulatorState:
        """Read state and capabilities atomically."""
        ...

    def resolve_pose(self, request: PoseResolutionRequest) -> PoseEntry:
        """Resolve an authored frame against the current simulator state."""
        ...

    def submit_motion(self, command: MotionExecutionCommand) -> MotionHandle:
        """Submit a command without waiting for completion."""
        ...

    def wait_motion(
        self,
        handle: MotionHandle,
        timeout: float | None = None,
    ) -> MotionResult:
        """Wait for completion; raise TimeoutError when a finite wait expires."""
        ...

    def cancel_motion(self, handle: MotionHandle) -> None:
        """Request cancellation of a submitted Motion."""
        ...

    def create_snapshot(self) -> SnapshotHandle:
        """Create a snapshot of the current simulator state."""
        ...

    def restore_snapshot(self, snapshot: SnapshotHandle) -> SimulatorState:
        """Restore and wait until the restored state is readable."""
        ...


@runtime_checkable
class ProjectedMotionAdmissionPort(Protocol):
    """Atomically revalidate provenance, hold the carrier, and submit motion.

    The gate compares the current publication/model/controller/environment and
    named carrier coordinates with the provenance. A successful implementation
    owns the carrier hold until the returned Motion reaches a terminal result
    or is cancelled.
    """

    def submit_projected_motion(
        self,
        command: MotionExecutionCommand,
    ) -> Result[MotionHandle, ProjectedMotionAdmissionError]: ...


__all__ = [
    "ProjectedMotionAdmissionError",
    "ProjectedMotionAdmissionErrorCode",
    "ProjectedMotionAdmissionPort",
    "SimulatorPort",
]
