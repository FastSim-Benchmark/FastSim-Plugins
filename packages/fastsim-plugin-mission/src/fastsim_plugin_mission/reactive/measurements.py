"""Typed measurements over the same immutable facts used by Mission evaluation."""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from ..evaluation.models import EvaluationSnapshot


class MeasurementUnavailable(ValueError):
    """Absent evidence is unknown, never a zero or a negative predicate."""


def fields(value: object, required: set[str], optional: set[str] = frozenset()) -> dict[str, Any]:
    if not isinstance(value, Mapping) or any(type(k) is not str for k in value):
        raise ValueError("expected a string-keyed mapping")
    if not required <= value.keys() or value.keys() - required - optional:
        raise ValueError(f"missing/unsupported fields; required={sorted(required)}, optional={sorted(optional)}")
    return dict(value)


def number(value: object, *, minimum: float | None = None) -> float:
    if type(value) not in (float, int):
        raise ValueError("expected a finite number")
    try:
        result = float(value)
    except OverflowError as error:
        raise ValueError("expected a finite number") from error
    if not math.isfinite(result) or (minimum is not None and result < minimum):
        raise ValueError("number is nonfinite or outside its range")
    return result


def text(value: object) -> str:
    if type(value) is not str or not value.strip():
        raise ValueError("expected nonempty text")
    return value


def vector(value: object, size: int) -> tuple[float, ...]:
    if not isinstance(value, (list, tuple)) or len(value) != size:
        raise ValueError(f"expected a vector of size {size}")
    return tuple(number(v) for v in value)


def multiply(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, ...]:
    x, y, z, w = a
    bx, by, bz, bw = b
    return (
        w * bx + x * bw + y * bz - z * by,
        w * by - x * bz + y * bw + z * bx,
        w * bz + x * by - y * bx + z * bw,
        w * bw - x * bx - y * by - z * bz,
    )


def inverse(q: tuple[float, ...]) -> tuple[float, ...]:
    return (-q[0], -q[1], -q[2], q[3])


def rotate(q: tuple[float, ...], v: tuple[float, ...]) -> tuple[float, ...]:
    return multiply(multiply(q, (*v, 0.0)), inverse(q))[:3]


def angle(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return 2 * math.acos(min(1.0, abs(sum(x * y for x, y in zip(a, b, strict=True)))))


def pose(snapshot: EvaluationSnapshot, entity: str, link: str | None):
    matches = [p for p in snapshot.poses if p.entity_id == entity and p.link_id == link]
    if entity not in snapshot.entities or len(matches) != 1:
        raise MeasurementUnavailable("entity/link pose unavailable")
    p = matches[0]
    if (
        p.frame_id not in ("world", "frame.world")
        or not all(math.isfinite(v) for v in (*p.xyz_m, *p.quat_xyzw))
        or abs(math.hypot(*p.quat_xyzw) - 1.0) > 1e-4
    ):
        raise MeasurementUnavailable("invalid world-framed pose")
    return p


@dataclass(frozen=True, slots=True)
class Reading:
    value: float | tuple[float, ...]
    unit: str

    def document(self) -> dict[str, object]:
        return {"value": self.value, "unit": self.unit}


class Measurement:
    """One bound measurement; initial baseline survives condition reset/gaps."""

    def __init__(self, document: object, *, catalog: Any = None, initial: EvaluationSnapshot | None = None) -> None:
        self.spec = fields(
            document,
            {"kind", "entity_id"},
            {
                "link_id",
                "joint_id",
                "unit",
                "reference_entity_id",
                "reference_link_id",
                "reference",
                "direction",
                "axis",
            },
        )
        s = self.spec
        text(s["entity_id"])
        kind = s["kind"]
        if kind not in ("joint", "position", "orientation", "linear_speed"):
            raise ValueError("unsupported measurement kind")
        self.unit = s.get("unit", "rad" if kind == "orientation" else "m/s" if kind == "linear_speed" else "m")
        if kind == "joint":
            text(s.get("joint_id"))
            if self.unit not in ("m", "rad"):
                raise ValueError("joint requires m/rad")
            if set(s) & {"link_id", "reference_entity_id", "reference_link_id", "axis"}:
                raise ValueError("joint measurement cannot reference a pose frame")
        else:
            if "joint_id" in s:
                raise ValueError("pose measurement cannot reference a joint")
            expected = "rad" if kind == "orientation" else "m/s" if kind == "linear_speed" else "m"
            if self.unit != expected:
                raise ValueError("measurement unit mismatch")
        for key in ("link_id", "reference_entity_id", "reference_link_id"):
            if key in s:
                text(s[key])
        if "reference_link_id" in s and "reference_entity_id" not in s:
            raise ValueError("reference link requires reference entity")
        if kind == "linear_speed" and ("reference_entity_id" in s or s.get("reference", "absolute") != "absolute"):
            raise ValueError("linear_speed measures world speed only")
        self.reference = s.get("reference", "absolute")
        if self.reference not in ("absolute", "initial", "activation"):
            raise ValueError("reference must be absolute/initial/activation")
        if type(s.get("direction", 1)) is not int or s.get("direction", 1) not in (-1, 1):
            raise ValueError("direction must be -1/+1")
        if kind != "joint" and "direction" in s:
            raise ValueError("direction is only supported for scalar joints")
        if "axis" in s and (kind != "position" or s["axis"] not in ("x", "y", "z", "norm")):
            raise ValueError("axis is only supported for position: x/y/z/norm")
        if catalog is not None:
            entities = {e.entity_id for e in catalog.entities}
            if s["entity_id"] not in entities or s.get("reference_entity_id", s["entity_id"]) not in entities:
                raise ValueError("measurement entity not found")
            if kind == "joint":
                matches = [
                    j
                    for a in catalog.articulations
                    if a.entity_id == s["entity_id"]
                    for j in a.joints
                    if s["joint_id"] in (j.joint_id, j.authored_name)
                ]
                if len(matches) != 1 or matches[0].position_unit != self.unit:
                    raise ValueError("joint must resolve uniquely with the declared unit")
                s["joint_id"] = matches[0].joint_id
            for key, owner in (("link_id", "entity_id"), ("reference_link_id", "reference_entity_id")):
                if key in s:
                    matches = [
                        link
                        for link in catalog.links
                        if link.entity_id == s[owner] and s[key] in (link.link_id, link.authored_name)
                    ]
                    if len(matches) != 1:
                        raise ValueError("link must resolve uniquely")
                    s[key] = matches[0].link_id
        self.initial = self._raw(initial) if initial is not None and self.reference == "initial" else None
        self.baseline = None

    def _raw(self, snapshot: EvaluationSnapshot) -> float | tuple[float, ...]:
        s = self.spec
        if s["kind"] == "joint":
            matches = [
                j.position
                for j in snapshot.joints
                if (j.entity_id, j.joint_id, j.unit) == (s["entity_id"], s["joint_id"], self.unit)
            ]
            if s["entity_id"] not in snapshot.entities or len(matches) != 1 or not math.isfinite(matches[0]):
                raise MeasurementUnavailable("joint position unavailable")
            return matches[0]
        p = pose(snapshot, s["entity_id"], s.get("link_id"))
        if s["kind"] == "linear_speed":
            if not all(math.isfinite(v) for v in p.linear_m_s):
                raise MeasurementUnavailable("linear speed unavailable")
            return math.hypot(*p.linear_m_s)
        xyz, quat = p.xyz_m, p.quat_xyzw
        if "reference_entity_id" in s:
            ref = pose(snapshot, s["reference_entity_id"], s.get("reference_link_id"))
            inv = inverse(ref.quat_xyzw)
            xyz = rotate(inv, tuple(a - b for a, b in zip(xyz, ref.xyz_m, strict=True)))
            quat = multiply(inv, quat)
        return quat if s["kind"] == "orientation" else xyz

    def activate(self, snapshot: EvaluationSnapshot) -> None:
        if self.reference == "initial" and self.initial is None:
            self.initial = self._raw(snapshot)
        if self.reference == "activation":
            self.baseline = self._raw(snapshot)

    def reset(self) -> None:
        self.baseline = None

    def read(self, snapshot: EvaluationSnapshot) -> Reading:
        value = self._raw(snapshot)
        baseline = self.initial if self.reference == "initial" else self.baseline
        if self.reference != "absolute":
            if baseline is None:
                raise MeasurementUnavailable("measurement activation baseline unavailable")
            if self.spec["kind"] == "orientation":
                value = multiply(inverse(baseline), value)
            elif isinstance(value, tuple):
                value = tuple(a - b for a, b in zip(value, baseline, strict=True))
            else:
                value -= baseline
        if isinstance(value, tuple) and "axis" in self.spec:
            axis = self.spec["axis"]
            value = math.hypot(*value) if axis == "norm" else value[("x", "y", "z").index(axis)]
        if not isinstance(value, tuple):
            value *= self.spec.get("direction", 1)
        finite = all(math.isfinite(v) for v in value) if isinstance(value, tuple) else math.isfinite(value)
        if not finite:
            raise MeasurementUnavailable("derived measurement overflowed")
        return Reading(value, self.unit)
