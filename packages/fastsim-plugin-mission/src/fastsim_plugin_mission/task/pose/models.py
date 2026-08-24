"""Canonical authored pose DTOs."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from enum import StrEnum
from typing import cast


class PoseSource(StrEnum):
    INLINE = "inline"
    LOCAL = "local"
    REMOTE = "remote"


class PoseFrame(StrEnum):
    WORLD = "world"
    ROBOT = "robot"
    OBJECT = "object"
    OBJECT_LINK = "object_link"
    EE = "ee"


def _finite_tuple(value: object, size: int, label: str) -> tuple[float, ...]:
    if isinstance(value, (str, bytes)) or not isinstance(value, Sequence):
        raise TypeError(f"{label} must be a sequence of {size} numbers")
    try:
        values = tuple(float(item) for item in value)
    except (TypeError, ValueError) as error:
        raise TypeError(f"{label} must be a sequence of {size} numbers") from error
    if len(values) != size:
        raise ValueError(f"{label} must contain exactly {size} numbers")
    if not all(math.isfinite(item) for item in values):
        raise ValueError(f"{label} must contain only finite numbers")
    return values


@dataclass(frozen=True, slots=True)
class PoseEntry:
    """One named pose candidate in meters with a WXYZ quaternion."""

    name: str
    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        if not isinstance(self.name, str) or not self.name.strip():
            raise ValueError("PoseEntry name must be a non-empty string")
        position = cast(
            tuple[float, float, float],
            _finite_tuple(self.position, 3, "position"),
        )
        quaternion = cast(
            tuple[float, float, float, float],
            _finite_tuple(self.quaternion, 4, "quaternion"),
        )
        norm = math.sqrt(sum(component * component for component in quaternion))
        if norm == 0.0:
            raise ValueError("quaternion must be non-zero")
        if abs(norm - 1.0) > 1e-3:
            raise ValueError("quaternion must be unit length within 1e-3")
        object.__setattr__(self, "position", position)
        object.__setattr__(self, "quaternion", quaternion)


@dataclass(frozen=True, slots=True)
class PoseConfig:
    """An authored candidate source embedded in a Cartesian Motion."""

    source: PoseSource
    frame: PoseFrame
    data: tuple[PoseEntry, ...] | str
    object: str | None = None
    link: str | None = None

    def __post_init__(self) -> None:
        if not isinstance(self.source, PoseSource):
            raise TypeError("source must be a PoseSource")
        if not isinstance(self.frame, PoseFrame):
            raise TypeError("frame must be a PoseFrame")
        if self.source is PoseSource.INLINE:
            if not isinstance(self.data, tuple) or not self.data:
                raise ValueError("inline pose data must be a non-empty tuple of PoseEntry")
            if any(not isinstance(entry, PoseEntry) for entry in self.data):
                raise TypeError("inline pose data must contain only PoseEntry values")
            names = [entry.name for entry in self.data]
            if len(names) != len(set(names)):
                raise ValueError("PoseEntry names must be unique within a pose source")
        else:
            if not isinstance(self.data, str) or not self.data.strip():
                raise ValueError("local/remote pose data must be a non-empty string")

        if self.object is not None and (
            not isinstance(self.object, str) or not self.object.strip()
        ):
            raise ValueError("pose object must be a non-empty string when provided")
        if self.link is not None and (
            not isinstance(self.link, str) or not self.link.strip()
        ):
            raise ValueError("pose link must be a non-empty string when provided")

        if self.frame is PoseFrame.OBJECT:
            if self.object is None:
                raise ValueError("object frame requires pose.object")
            if self.link is not None:
                raise ValueError("object frame does not allow pose.link")
        elif self.frame is PoseFrame.OBJECT_LINK:
            if self.object is None or self.link is None:
                raise ValueError("object_link frame requires pose.object and pose.link")
        elif self.object is not None or self.link is not None:
            raise ValueError(
                f"{self.frame.value} frame does not allow pose.object or pose.link"
            )
