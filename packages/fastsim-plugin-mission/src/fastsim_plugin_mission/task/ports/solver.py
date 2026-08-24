"""Solver port with exactly the two frozen planning operations."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    SolveResult,
)


@runtime_checkable
class SolverPort(Protocol):
    def solve_joint(self, request: JointSolveRequest) -> SolveResult:
        """Route one profiled absolute joint or virtual-base target."""
        ...

    def solve_ee_pose(self, request: EEPoseSolveRequest) -> SolveResult:
        """Route one profiled, resolved end-effector pose candidate."""
        ...
