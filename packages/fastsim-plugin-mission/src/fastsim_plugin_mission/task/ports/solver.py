"""Solver ports for single-target and simultaneous named-EE planning."""

from __future__ import annotations

from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.ports.models import (
    EEPoseSolveRequest,
    JointSolveRequest,
    MultiEEPoseSolveRequest,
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


@runtime_checkable
class MultiEEPoseSolverPort(Protocol):
    def solve_multi_ee_pose(self, request: MultiEEPoseSolveRequest) -> SolveResult:
        """Plan all named end-effector targets in one robot trajectory."""
        ...
