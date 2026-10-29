"""Canonical authored pose-target calculation DTOs."""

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


@dataclass(frozen=True, slots=True)
class PoseTrans:
    """One named forward relative transform in a pose-target chain."""

    name: str
    position: tuple[float, float, float] | None = None
    quaternion: tuple[float, float, float, float] | None = None
    from_object: str | None = None
    to_link: str | None = None
    rotation_axis: str | None = None
    samples: int | None = None

    def __post_init__(self) -> None:
        _relation_frames(self.name, "PoseTrans name")
        inline = self.quaternion is not None
        lookup = self.from_object is not None or self.to_link is not None
        sampled = self.rotation_axis is not None or self.samples is not None
        if sum((inline, lookup, sampled)) != 1:
            raise ValueError("PoseTrans requires exactly one constant, lookup, or sampled relation")
        if inline or sampled:
            if self.position is None:
                raise ValueError("constant and sampled PoseTrans require position")
            position = cast(
                tuple[float, float, float],
                _finite_tuple(self.position, 3, "PoseTrans position"),
            )
            object.__setattr__(self, "position", position)
        elif self.position is not None:
            raise ValueError("lookup PoseTrans does not allow position")
        if inline:
            if self.position is None or self.quaternion is None:
                raise ValueError("inline PoseTrans requires both position and quaternion")
            quaternion = cast(
                tuple[float, float, float, float],
                _finite_tuple(self.quaternion, 4, "PoseTrans quaternion"),
            )
            norm = math.sqrt(sum(component * component for component in quaternion))
            if norm == 0.0:
                raise ValueError("PoseTrans quaternion must be non-zero")
            if abs(norm - 1.0) > 1e-3:
                raise ValueError("PoseTrans quaternion must be unit length within 1e-3")
            object.__setattr__(self, "quaternion", quaternion)
            return
        if lookup:
            for label, value in (
                ("PoseTrans from_object", self.from_object),
                ("PoseTrans to_link", self.to_link),
            ):
                if not isinstance(value, str) or not value.strip():
                    raise ValueError(f"{label} must be a non-empty string")
            if self.name != f"{self.from_object}_to_{self.to_link}":
                raise ValueError(
                    "lookup PoseTrans name must match '<from_object>_to_<to_link>'"
                )
            return
        if self.rotation_axis != "z":
            raise ValueError("sampled PoseTrans currently supports only rotation_axis 'z'")
        if type(self.samples) is not int or not 1 <= self.samples <= 360:
            raise ValueError("sampled PoseTrans samples must be an integer from 1 to 360")

    @property
    def variant_count(self) -> int:
        return self.samples or 1


@dataclass(frozen=True, slots=True)
class PoseTarget:
    """One named root pose followed by an arbitrary finite transform chain."""

    name: str
    pose: PoseConfig
    trans: tuple[PoseTrans, ...] = ()
    world_offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        if (isinstance(self.world_offset_m, (str, bytes))
                or not isinstance(self.world_offset_m, Sequence)
                or len(self.world_offset_m) != 3
                or any(isinstance(value, bool) or not isinstance(value, (int, float))
                       or not math.isfinite(value) for value in self.world_offset_m)):
            raise ValueError("PoseTarget world_offset_m must contain exactly three finite numbers")
        object.__setattr__(self, "world_offset_m", tuple(float(value) for value in self.world_offset_m))
        root_from, current = _relation_frames(self.name, "PoseTarget name")
        if root_from != "world":
            raise ValueError("PoseTarget name must describe a world_to_* root relation")
        if not isinstance(self.pose, PoseConfig):
            raise TypeError("PoseTarget pose must be a PoseConfig")
        if not isinstance(self.trans, tuple):
            raise TypeError("PoseTarget trans must be a tuple")
        if any(not isinstance(item, PoseTrans) for item in self.trans):
            raise TypeError("PoseTarget trans must contain only PoseTrans values")
        names = [self.name, *(item.name for item in self.trans)]
        if len(names) != len(set(names)):
            raise ValueError("PoseTarget calculation names must be unique")
        for item in self.trans:
            trans_from, trans_to = _relation_frames(item.name, "PoseTrans name")
            if trans_from != current:
                raise ValueError(
                    f"PoseTrans {item.name!r} must start from preceding frame {current!r}"
                )
            current = trans_to

    @property
    def result(self) -> str:
        _, result_frame = _relation_frames(
            self.trans[-1].name if self.trans else self.name,
            "target relation name",
        )
        return f"world_to_{result_frame}"

    @property
    def variants_per_root(self) -> int:
        return math.prod(item.variant_count for item in self.trans)


def _relation_frames(value: object, label: str) -> tuple[str, str]:
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f"{label} must be a non-empty string")
    frames = value.split("_to_")
    if len(frames) != 2 or not all(frame.strip() for frame in frames):
        raise ValueError(f"{label} must use the '<from>_to_<to>' form")
    return frames[0], frames[1]
