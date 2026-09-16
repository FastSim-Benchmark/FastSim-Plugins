"""Simulator-free protocol for one measured-state whole-body command."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.models import Transform


@dataclass(frozen=True, slots=True)
class WholeBodyState:
    positions: Mapping[str, float]
    timestamp: float
    measured_angle: float
    # Native SE3 / Coal values only cross this optional native-library boundary.
    world_from_model: Any
    hinge_pose: Any
    hinge_axis: Any
    door_pose: Any  # The selected hinge's child link; no authored grasp frame.
    obstacles: tuple[Any, ...]
    secondary_pose: Any | None = None
    secondary_goals: tuple[Transform, ...] = ()
    # Measured physical base origin, in the solver model frame; never a USD root.
    world_filter_center: Any | None = None


@dataclass(frozen=True, slots=True)
class WholeBodyCommand:
    positions: Mapping[str, float]
    done: bool
    measured_angle: float
    minimum_distance: float
    grasp_error_m: float
    secondary_error_m: float | None
    secondary_goal_index: int | None = None
    phase: str = "pull"


@dataclass(frozen=True, slots=True)
class WholeBodyProblem:
    """Numerical values in the solver model frame; no Motion or scene names.

    Native SE3, geometry and objective values stay inside this optional native
    library boundary. Mission owns their construction and identity validation.
    """
    q: Any
    target: Any = None
    obstacles: tuple[Any, ...] = ()
    point_tasks: tuple[Any, ...] = ()
    joint_targets: Mapping[str, float | None] | None = None
    frame_targets: Mapping[str, Any] | None = None
    held_positions: Mapping[str, float] | None = None


@runtime_checkable
class WholeBodyExecution(Protocol):
    def reset(self, *, posture: Any) -> None: ...

    def step(self, problem: WholeBodyProblem) -> Any: ...

    def close(self) -> None: ...


@runtime_checkable
class WholeBodyBackend(Protocol):
    descriptor: SolverDescriptor

    @property
    def joint_names(self) -> tuple[str, ...]: ...

    def supports(self, capability: Capability) -> bool: ...

    def start(self) -> WholeBodyExecution: ...

    def close(self) -> None: ...
