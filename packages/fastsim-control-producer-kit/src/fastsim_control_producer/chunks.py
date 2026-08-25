"""Deterministic lowering from source candidates to FastSim ControlChunk."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, field

from fastsim.api import (
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
    ScopedControlTargetService,
)
from fastsim.control import (
    ActuatorResource,
    ChunkExecutionPolicy,
    ChunkTiming,
    CommandSpaceId,
    CompletionPolicy,
    ControlChunk,
    ControlContext,
    ControlFrame,
    ControllerId,
    ControlProvenance,
    ControlTrack,
    InterpolationMode,
    ResourceGroupId,
)
from fastsim.plan import FrozenDict, freeze
from fastsim.runtime import EntityId


@dataclass(frozen=True, slots=True)
class CandidateFrame:
    time_from_start_s: float
    values: tuple[float, ...]
    units: tuple[str, ...] | None = None
    frame: str | None = None

    def __post_init__(self) -> None:
        object.__setattr__(self, "values", tuple(self.values))
        if self.units is not None:
            object.__setattr__(self, "units", tuple(self.units))


@dataclass(frozen=True, slots=True)
class TrackCandidate:
    track_id: str
    binding_role: str
    resource_group: str
    controller_id: str
    command_space_id: str
    frames: tuple[CandidateFrame, ...]
    interpolation: str = InterpolationMode.ZERO_ORDER_HOLD.value
    semantics: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "frames", tuple(self.frames))
        frozen = freeze(dict(self.semantics))
        if not isinstance(frozen, FrozenDict):
            raise TypeError("candidate semantics must freeze to an immutable mapping")
        object.__setattr__(self, "semantics", frozen)


@dataclass(frozen=True, slots=True)
class ControlCandidate:
    candidate_id: str
    basis: ControlContext
    tracks: tuple[TrackCandidate, ...]
    producer: str
    producer_version: str
    produced_at_monotonic_ns: int
    timing: ChunkTiming = field(default_factory=ChunkTiming)
    execution: ChunkExecutionPolicy = field(default_factory=ChunkExecutionPolicy)
    details: Mapping[str, object] = field(default_factory=dict)

    def __post_init__(self) -> None:
        object.__setattr__(self, "tracks", tuple(self.tracks))
        frozen = freeze(dict(self.details))
        if not isinstance(frozen, FrozenDict):
            raise TypeError("candidate details must freeze to an immutable mapping")
        object.__setattr__(self, "details", frozen)


class ControlChunkBuilder:
    """Lower candidates using only granted immutable target descriptors."""

    __slots__ = ("_targets",)

    def __init__(self, targets: ScopedControlTargetService) -> None:
        if not isinstance(targets, ScopedControlTargetService):
            raise TypeError("chunk builder requires ScopedControlTargetService")
        self._targets = targets

    def build(self, candidate: ControlCandidate, *, session_id: str) -> ControlChunk:
        if not isinstance(candidate, ControlCandidate):
            raise TypeError("chunk builder requires ControlCandidate")
        if not isinstance(session_id, str) or not session_id:
            raise ValueError("chunk builder requires a non-empty session ID")
        if not isinstance(candidate.basis, ControlContext):
            raise TypeError("candidate basis must be ControlContext")
        if not candidate.tracks:
            raise ValueError("candidate must contain at least one track")
        if not isinstance(candidate.produced_at_monotonic_ns, int) or candidate.produced_at_monotonic_ns <= 0:
            raise ValueError("candidate produced timestamp must be a positive integer")
        tracks = tuple(self._build_track(track, candidate.execution) for track in candidate.tracks)
        return ControlChunk(
            run_id=candidate.basis.run_id,
            chunk_id=candidate.candidate_id,
            session_id=session_id,
            generation=candidate.basis.generation,
            dependency=candidate.basis.dependency,
            observation=candidate.basis.observation_ref,
            tracks=tracks,
            timing=candidate.timing,
            execution=candidate.execution,
            provenance=ControlProvenance(
                producer=candidate.producer,
                producer_version=candidate.producer_version,
                trace_id=candidate.candidate_id,
                details=candidate.details,
            ),
            produced_at_monotonic_ns=candidate.produced_at_monotonic_ns,
        )

    def _build_track(self, candidate: TrackCandidate, execution: ChunkExecutionPolicy) -> ControlTrack:
        if not isinstance(candidate, TrackCandidate):
            raise TypeError("candidate tracks must be TrackCandidate")
        target = self._targets.get(candidate.binding_role, candidate.resource_group)
        if not isinstance(target, ControlTargetDescriptor):
            raise TypeError("control target service returned a non-canonical descriptor")
        command_space = _command_space(target, candidate.command_space_id)
        if candidate.controller_id not in command_space.controller_ids:
            raise ValueError("candidate controller is not allowed for the selected command space")
        _validate_execution(candidate.controller_id, execution, target)
        try:
            interpolation = InterpolationMode(candidate.interpolation)
        except (TypeError, ValueError) as error:
            raise ValueError("candidate interpolation is invalid") from error
        if interpolation is InterpolationMode.LINEAR and not command_space.supports_linear:
            raise ValueError("candidate requests unsupported linear interpolation")
        _validate_semantics(candidate.semantics, command_space)
        axes = tuple(axis.name for axis in command_space.axes)
        frames = tuple(_build_frame(frame, axes, command_space) for frame in candidate.frames)
        return ControlTrack(
            track_id=candidate.track_id,
            resource=ActuatorResource(EntityId(target.entity_id), ResourceGroupId(target.resource_group)),
            controller=ControllerId(candidate.controller_id),
            command_space=CommandSpaceId(candidate.command_space_id),
            frames=frames,
            interpolation=interpolation,
            semantics=candidate.semantics,
        )


def _command_space(target: ControlTargetDescriptor, command_space_id: str) -> ControlCommandSpaceDescriptor:
    matches = tuple(item for item in target.command_spaces if item.command_space_id == command_space_id)
    if len(matches) != 1:
        raise ValueError("candidate command space is absent from the granted target")
    return matches[0]


def _build_frame(
    candidate: CandidateFrame,
    axes: tuple[str, ...],
    command_space: ControlCommandSpaceDescriptor,
) -> ControlFrame:
    if not isinstance(candidate, CandidateFrame):
        raise TypeError("candidate frames must be CandidateFrame")
    if len(candidate.values) != len(axes):
        raise ValueError("candidate frame value count differs from target axes")
    invalid_values = (
        not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(float(value))
        for value in candidate.values
    )
    if any(invalid_values):
        raise ValueError("candidate frame values must be finite numbers")
    units = candidate.units
    if units is None:
        if any(len(axis.units) != 1 for axis in command_space.axes):
            raise ValueError("candidate must select units when a target axis permits alternatives")
        units = tuple(axis.units[0] for axis in command_space.axes)
    if len(units) != len(axes):
        raise ValueError("candidate unit count differs from target axes")
    if any(unit not in axis.units for unit, axis in zip(units, command_space.axes, strict=True)):
        raise ValueError("candidate frame unit is not allowed for its target axis")
    if command_space.unit_rule == "uniform" and len(set(units)) != 1:
        raise ValueError("candidate units violate the target uniform-unit rule")
    frame = candidate.frame if candidate.frame is not None else command_space.default_frame
    if command_space.frame_requirement == "required" and frame is None:
        raise ValueError("candidate frame is required by the command space")
    if command_space.frame_requirement == "forbidden" and frame is not None:
        raise ValueError("candidate frame is forbidden by the command space")
    if frame is not None and (command_space.allowed_frames is None or frame not in command_space.allowed_frames):
        raise ValueError("candidate frame is outside the target allowed frames")
    return ControlFrame(
        time_from_start_s=candidate.time_from_start_s,
        axes=axes,
        values=tuple(float(value) for value in candidate.values),
        units=units,
        frame=frame,
    )


def _validate_semantics(values: Mapping[str, object], command_space: ControlCommandSpaceDescriptor) -> None:
    if not isinstance(values, Mapping):
        raise TypeError("candidate semantics must be a mapping")
    required = command_space.required_semantics
    if set(values) != set(required):
        raise ValueError("candidate semantics must exactly match required semantic keys")
    for key, choices in required.items():
        if values[key] not in choices:
            raise ValueError(f"candidate semantic {key!r} is not an allowed value")


def _validate_execution(
    controller_id: str,
    execution: ChunkExecutionPolicy,
    target: ControlTargetDescriptor,
) -> None:
    matches = tuple(item for item in target.controller_executions if item.controller_id == controller_id)
    if len(matches) != 1 or not isinstance(matches[0], ControlControllerExecutionDescriptor):
        raise ValueError("candidate controller has no exact execution descriptor")
    descriptor = matches[0]
    if execution.terminal.value not in descriptor.terminal_policies:
        raise ValueError("candidate terminal policy is not supported by its controller")
    if execution.completion is CompletionPolicy.CONTROLLER_DONE and not descriptor.supports_convergence:
        raise ValueError("candidate controller does not support convergence completion")


__all__ = ("CandidateFrame", "ControlCandidate", "ControlChunkBuilder", "TrackCandidate")
