"""Simulator-free whole-body proposals based on one real measured state."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any, Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from fastsim_plugin_mission.task.unisolver.core.models import Transform


def _reference_window_scalar(value: float, label: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"reference window {label} must be a finite nonnegative number")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError(f"reference window {label} is not representable") from error
    if not math.isfinite(result) or result < 0:
        raise ValueError(f"reference window {label} must be a finite nonnegative number")
    return result


@dataclass(frozen=True, slots=True)
class WholeBodyReferenceFrame:
    """A future model-coordinate proposal, never a future measurement.

    Joint identifiers and SI coordinates follow ``WholeBodyCommand.positions``.
    The physical Host owns units, actuator selection and legal tick admission.
    """

    time_from_start_s: float
    positions: Mapping[str, float]

    def __post_init__(self) -> None:
        offset = _reference_window_scalar(self.time_from_start_s, "frame offset")
        if not isinstance(self.positions, Mapping) or not self.positions:
            raise ValueError("reference window frame positions must be a nonempty mapping")
        copied = {}
        for name, value in self.positions.items():
            if not isinstance(name, str) or not name.strip():
                raise ValueError("reference window joint identifiers must be nonempty strings")
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError("reference window joint positions must be finite numbers")
            try:
                coordinate = float(value)
            except OverflowError as error:
                raise ValueError("reference window joint position is not representable") from error
            if not math.isfinite(coordinate):
                raise ValueError("reference window joint positions must be finite numbers")
            copied[name] = coordinate
        object.__setattr__(self, "time_from_start_s", offset)
        object.__setattr__(self, "positions", MappingProxyType(copied))


@dataclass(frozen=True, slots=True)
class WholeBodyReferenceWindow:
    """A bounded immutable proposal certified from one real capture.

    The first frame at zero is the acknowledged drive baseline. Future frames
    require complete C0/C1 admission; constructing this value is no certificate.
    A window has at most 16 frames and lasts at most 0.1 s. The Host additionally
    enforces its controller-period and physical clock/rate limits.
    """

    basis_timestamp_s: float
    frames: tuple[WholeBodyReferenceFrame, ...]

    def __post_init__(self) -> None:
        basis = _reference_window_scalar(self.basis_timestamp_s, "basis timestamp")
        if type(self.frames) is not tuple or not 2 <= len(self.frames) <= 16:
            raise ValueError("reference window requires 2..16 immutable frames")
        if any(type(frame) is not WholeBodyReferenceFrame for frame in self.frames):
            raise ValueError("reference window requires WholeBodyReferenceFrame values")
        if self.frames[0].time_from_start_s != 0.:
            raise ValueError("reference window must start at offset zero")
        if any(first.time_from_start_s >= second.time_from_start_s
               for first, second in zip(self.frames, self.frames[1:], strict=False)):
            raise ValueError("reference window frame offsets must strictly increase")
        if self.frames[-1].time_from_start_s > .1:
            raise ValueError("reference window exceeds the 0.1 second duration budget")
        names = set(self.frames[0].positions)
        if any(set(frame.positions) != names for frame in self.frames[1:]):
            raise ValueError("reference window frame joint identifiers must match")
        object.__setattr__(self, "basis_timestamp_s", basis)

    @property
    def duration_s(self) -> float:
        return self.frames[-1].time_from_start_s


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
    reference_window: WholeBodyReferenceWindow | None = None

    def __post_init__(self) -> None:
        if self.reference_window is None:
            return
        if type(self.reference_window) is not WholeBodyReferenceWindow:
            raise ValueError("whole-body reference_window must be a WholeBodyReferenceWindow")
        if self.done is not False:
            raise ValueError("a future reference window cannot assert measured completion")
        if self.positions != self.reference_window.frames[-1].positions:
            raise ValueError("whole-body command positions must equal the final reference frame")
        object.__setattr__(self, "positions", self.reference_window.frames[-1].positions)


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
