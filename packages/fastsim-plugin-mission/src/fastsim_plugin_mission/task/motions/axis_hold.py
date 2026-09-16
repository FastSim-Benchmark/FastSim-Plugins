"""Authored direction preservation using the same frame conventions as poses."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import cast

from fastsim_plugin_mission.task.config._validation import (
    as_enum,
    as_finite_float,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
    reject_unknown_fields,
    require_fields,
)
from fastsim_plugin_mission.task.pose.models import PoseConfig, PoseEntry, PoseFrame, PoseSource


@dataclass(frozen=True, slots=True)
class AxisHold:
    """Freeze a declared frame's axis at motion start and attach it to the EE.

    Object references assume a rigid grasp. Preserving an already upright cup
    permits arbitrary EE orientation and free twist around the cup's axis.
    """

    frame: PoseFrame
    axis: tuple[float, float, float]
    ee: str = field(kw_only=True)
    object: str | None = None
    link: str | None = None
    tolerance_rad: float = 0.01

    def __post_init__(self) -> None:
        if not isinstance(self.ee, str) or not self.ee or self.ee != self.ee.strip():
            raise ValueError("hold_axis.ee must name the constrained tool frame")
        # Share pose frame/operand validation instead of defining another frame DSL.
        self.pose_reference()
        values = tuple(self.axis)
        if len(values) != 3 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values
        ):
            raise ValueError("hold_axis.axis must contain three finite numbers")
        norm = math.hypot(*values)
        if norm == 0.0 or not math.isfinite(norm):
            raise ValueError("hold_axis.axis must have finite non-zero length")
        if (
            isinstance(self.tolerance_rad, bool)
            or not isinstance(self.tolerance_rad, (int, float))
            or not 0.0 < self.tolerance_rad < math.pi
        ):
            raise ValueError("hold_axis.tolerance_rad must be between zero and pi")
        object.__setattr__(self, "axis", tuple(v / norm for v in values))

    def pose_reference(self) -> PoseConfig:
        """The identity pose in the authored reference frame, resolved at C0."""
        return PoseConfig(
            source=PoseSource.INLINE,
            frame=self.frame,
            object=self.object,
            link=self.link,
            data=(PoseEntry("axis_reference", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        )


def decode_axis_hold(value: object, path: str) -> AxisHold:
    mapping = as_mapping(value, path)
    reject_unknown_fields(mapping, {"ee", "frame", "axis", "object", "link", "tolerance_rad"}, path)
    require_fields(mapping, {"ee", "frame", "axis"}, path)
    axis_path = child_path(path, "axis")
    axis = tuple(as_finite_float(item, axis_path) for item in as_sequence(mapping["axis"], axis_path))
    return AxisHold(
        ee=as_non_empty_string(mapping["ee"], child_path(path, "ee")),
        frame=as_enum(mapping["frame"], PoseFrame, child_path(path, "frame")),
        axis=cast(tuple[float, float, float], axis),
        object=(as_non_empty_string(mapping["object"], child_path(path, "object")) if "object" in mapping else None),
        link=(as_non_empty_string(mapping["link"], child_path(path, "link")) if "link" in mapping else None),
        tolerance_rad=as_finite_float(mapping.get("tolerance_rad", 0.01), child_path(path, "tolerance_rad")),
    )


def encode_axis_hold(value: AxisHold) -> dict[str, object]:
    result: dict[str, object] = {
        "ee": value.ee,
        "frame": value.frame.value,
        "axis": list(value.axis),
        "tolerance_rad": value.tolerance_rad,
    }
    if value.object is not None:
        result["object"] = value.object
    if value.link is not None:
        result["link"] = value.link
    return result
