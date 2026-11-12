"""Three-valued predicates and bounded simulation-time condition state machines."""

from __future__ import annotations

import math
import operator
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any, cast

from ..blueprint.model import freeze_value, thaw_value
from ..evaluation.config import EvaluationProgram
from ..evaluation.engine import evaluate_metric
from ..evaluation.models import EvaluationSnapshot
from .measurements import Measurement, MeasurementUnavailable, angle, fields, number, vector

_OPERATORS = {"gt": operator.gt, "gte": operator.ge, "lt": operator.lt, "lte": operator.le}


@dataclass(frozen=True, slots=True)
class Verdict:
    value: bool | None
    status: str = "active"
    details: Mapping[str, object] | None = None

    def __post_init__(self) -> None:
        if self.value is not None and type(self.value) is not bool:
            raise ValueError("verdict must be true/false/unknown")
        object.__setattr__(self, "details", freeze_value(self.details or {}))

    def document(self) -> dict[str, object]:
        return {
            "value": self.value,
            "status": self.status,
            "details": cast(dict[str, object], thaw_value(self.details)),
        }


class Condition:
    """One owned activation; children are never shared between rule instances."""

    def __init__(self, children: tuple[Condition, ...] = (), timeout_s: float | None = None) -> None:
        self.children = children
        self.timeout_s = timeout_s
        self.activated_at: float | None = None
        self.last_stamp = None
        self.last = Verdict(None)
        self.timed_out = False

    def activate(self, snapshot: EvaluationSnapshot) -> None:
        if self.activated_at is None:
            self.activated_at = snapshot.evidence.sim_time_s
            self._activate(snapshot)

    def _activate(self, snapshot: EvaluationSnapshot) -> None:
        for child in self.children:
            child.activate(snapshot)

    def evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        if self.last_stamp == snapshot.evidence or self.last.status == "completed":
            return self.last
        try:
            self.activate(snapshot)
            if self.timed_out or (
                self.timeout_s is not None
                and (snapshot.evidence.sim_time_s - self.activated_at > self.timeout_s + 1e-12)
            ):
                self.timed_out = True
                result = Verdict(False, "timed_out")
            else:
                result = self._evaluate(snapshot)
        except MeasurementUnavailable as error:
            self.invalidate()
            result = Verdict(None, details={"reason": str(error)})
        self.last_stamp, self.last = snapshot.evidence, result
        return result

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        raise NotImplementedError

    def invalidate(self) -> None:
        self.last_stamp = None
        for child in self.children:
            child.invalidate()

    def reset(self) -> None:
        self.activated_at = self.last_stamp = None
        self.last = Verdict(None)
        self.timed_out = False
        for child in self.children:
            child.reset()
        self._reset()

    def _reset(self) -> None:
        pass


class Predicate(Condition):
    def __init__(
        self,
        read: Callable[[EvaluationSnapshot], Verdict],
        *,
        measurement: Measurement | None = None,
        timeout_s: float | None = None,
    ) -> None:
        super().__init__(timeout_s=timeout_s)
        self.read, self.measurement = read, measurement

    def _activate(self, snapshot: EvaluationSnapshot) -> None:
        if self.measurement is not None:
            self.measurement.activate(snapshot)

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        return self.read(snapshot)

    def _reset(self) -> None:
        if self.measurement is not None:
            self.measurement.reset()


class Boolean(Condition):
    def __init__(self, kind: str, children: tuple[Condition, ...], **kwargs: Any) -> None:
        super().__init__(children, **kwargs)
        self.kind = kind

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        readings = [c.evaluate(snapshot) for c in self.children]  # no short-circuiting stateful children
        values = [r.value for r in readings]
        if self.kind == "not":
            value = None if values[0] is None else not values[0]
        elif self.kind == "and":
            value = False if False in values else None if None in values else True
        else:
            value = True if True in values else None if None in values else False
        return Verdict(value, details={"children": [r.document() for r in readings]})


class Edge(Condition):
    def __init__(self, child: Condition, direction: str, **kwargs: Any) -> None:
        super().__init__((child,), **kwargs)
        self.direction = direction
        self.previous: bool | None = None

    def _activate(self, snapshot: EvaluationSnapshot) -> None:
        self.previous = self.children[0].evaluate(snapshot).value

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        result = self.children[0].evaluate(snapshot)
        wanted = self.direction == "rising"
        fired = result.value is wanted and self.previous is (not wanted)
        self.previous = result.value
        return Verdict(None if result.value is None else fired, details={"child": result.document()})

    def invalidate(self) -> None:
        super().invalidate()
        self.previous = None

    def _reset(self) -> None:
        self.previous = None


class Hold(Condition):
    def __init__(self, child: Condition, ticks: int, duration_s: float, max_gap_s: float, **kwargs: Any) -> None:
        super().__init__((child,), **kwargs)
        self.ticks, self.duration_s, self.max_gap_s = ticks, duration_s, max_gap_s
        self.count = 0
        self.since = self.previous = None

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        child = self.children[0].evaluate(snapshot)
        now, tick = snapshot.evidence.sim_time_s, snapshot.evidence.sim_tick
        if self.previous is not None and (tick != self.previous[0] + 1 or now - self.previous[1] > self.max_gap_s):
            self.count, self.since = 0, None
        self.previous = (tick, now)
        if child.value is not True:
            self.count, self.since = 0, None
            return Verdict(child.value, details={"child": child.document(), "ticks": 0})
        if self.since is None:
            self.since = now
        self.count += 1
        return Verdict(
            self.count >= self.ticks and now - self.since + 1e-12 >= self.duration_s,
            details={"ticks": self.count, "duration_s": now - self.since, "child": child.document()},
        )

    def invalidate(self) -> None:
        super().invalidate()
        self._reset()

    def _reset(self) -> None:
        self.count, self.since, self.previous = 0, None, None


class Latch(Condition):
    def __init__(self, child: Condition, **kwargs: Any) -> None:
        super().__init__((child,), **kwargs)
        self.completed = False

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        if self.completed:
            return Verdict(True, "completed")
        result = self.children[0].evaluate(snapshot)
        self.completed = result.value is True
        return Verdict(result.value, "completed" if self.completed else result.status, result.details)

    def _reset(self) -> None:
        self.completed = False


class Sequence(Condition):
    def __init__(self, children: tuple[Condition, ...], **kwargs: Any) -> None:
        super().__init__(children, **kwargs)
        self.index = 0
        self.history: list[dict[str, object]] = []

    def _activate(self, snapshot: EvaluationSnapshot) -> None:
        self.children[0].activate(snapshot)

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        if self.index == len(self.children):
            return Verdict(True, "completed", {"history": list(self.history)})
        result = self.children[self.index].evaluate(snapshot)
        if result.value is True:
            self.history.append(
                {
                    "stage": self.index,
                    "sim_tick": snapshot.evidence.sim_tick,
                    "sequence": snapshot.evidence.sequence,
                    "verdict": result.document(),
                }
            )
            self.index += 1
            if self.index < len(self.children):
                # Capture activation baselines now, but never judge two stages on one tick.
                self.children[self.index].activate(snapshot)
        done = self.index == len(self.children)
        return Verdict(
            True if done else None if result.value is None else False,
            "completed" if done else result.status,
            {"stage": self.index, "history": list(self.history), "current": result.document()},
        )

    def _reset(self) -> None:
        self.index, self.history = 0, []


class Guard(Condition):
    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        guard = self.children[0].evaluate(snapshot)
        if guard.value is not True:
            self.children[1].reset()
            return Verdict(guard.value, details={"guard": guard.document()})
        result = self.children[1].evaluate(snapshot)
        return Verdict(result.value, result.status, {"guard": guard.document(), "condition": result.document()})

    def _activate(self, snapshot: EvaluationSnapshot) -> None:
        self.children[0].activate(snapshot)


class Hysteresis(Condition):
    def __init__(self, enter: Condition, leave: Condition, **kwargs: Any) -> None:
        super().__init__((enter, leave), **kwargs)
        self.active = False

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        # Both predicates sample every tick so their own temporal state remains coherent.
        enter, leave = (c.evaluate(snapshot) for c in self.children)
        if enter.value is True and leave.value is True:
            return Verdict(None, details={"reason": "overlapping hysteresis enter/leave conditions"})
        selected = leave if self.active else enter
        if selected.value is None:
            return Verdict(None)
        if selected.value:
            self.active = not self.active
        return Verdict(self.active, details={"enter": enter.document(), "leave": leave.document()})

    def _reset(self) -> None:
        self.active = False


class Count(Condition):
    def __init__(self, child: Condition, count: int, window_s: float, **kwargs: Any) -> None:
        super().__init__((child,), **kwargs)
        self.required, self.window = count, window_s
        self.times: list[float] = []
        self.previous = None

    def _evaluate(self, snapshot: EvaluationSnapshot) -> Verdict:
        result = self.children[0].evaluate(snapshot)
        now = snapshot.evidence.sim_time_s
        self.times = [t for t in self.times if now - t <= self.window]
        if result.value is True and self.previous is False:
            self.times.append(now)
            self.times = self.times[-self.required :]
        self.previous = result.value
        return Verdict(
            None if result.value is None else len(self.times) >= self.required, details={"count": len(self.times)}
        )

    def invalidate(self) -> None:
        super().invalidate()
        self.previous = None

    def _reset(self) -> None:
        self.times, self.previous = [], None


def compile_condition(
    document: object,
    *,
    catalog: Any = None,
    initial: EvaluationSnapshot | None = None,
    program: EvaluationProgram | None = None,
) -> Condition:
    """Strict, bounded compilation; no dynamic Python imports or eval expressions."""
    budget = [0]

    def build(raw: object, depth: int) -> Condition:
        budget[0] += 1
        if depth > 16 or budget[0] > 512:
            raise ValueError("condition depth/node budget exceeded")
        if not isinstance(raw, Mapping) or "kind" not in raw:
            raise ValueError("condition requires a kind")
        d = dict(raw)
        timeout = number(d.pop("timeout_s"), minimum=0.0) if "timeout_s" in d else None
        kwargs = {"timeout_s": timeout}
        kind = d["kind"]

        def child(value: object) -> Condition:
            return build(value, depth + 1)

        if kind in ("and", "or", "sequence"):
            fields(d, {"kind", "children"})
            if not isinstance(d["children"], (list, tuple)) or not 1 <= len(d["children"]) <= 128:
                raise ValueError("children requires 1 to 128 conditions")
            children = tuple(child(c) for c in d["children"])
            return Sequence(children, **kwargs) if kind == "sequence" else Boolean(kind, children, **kwargs)
        if kind in ("not", "latch"):
            fields(d, {"kind", "condition"})
            c = child(d["condition"])
            return Boolean("not", (c,), **kwargs) if kind == "not" else Latch(c, **kwargs)
        if kind == "edge":
            fields(d, {"kind", "condition", "direction"})
            if d["direction"] not in ("rising", "falling"):
                raise ValueError("edge direction must be rising/falling")
            return Edge(child(d["condition"]), d["direction"], **kwargs)
        if kind == "hold":
            fields(d, {"kind", "condition"}, {"ticks", "duration_s", "max_gap_s"})
            ticks = d.get("ticks", 1)
            if type(ticks) is not int or not 1 <= ticks <= 100000:
                raise ValueError("ticks must be in [1, 100000]")
            return Hold(
                child(d["condition"]),
                ticks,
                number(d.get("duration_s", 0.0), minimum=0.0),
                number(d.get("max_gap_s", 0.25), minimum=0.0),
                **kwargs,
            )
        if kind == "guard":
            fields(d, {"kind", "guard", "condition"})
            return Guard((child(d["guard"]), child(d["condition"])), **kwargs)
        if kind == "hysteresis":
            fields(d, {"kind", "enter", "leave"})
            return Hysteresis(child(d["enter"]), child(d["leave"]), **kwargs)
        if kind == "count":
            fields(d, {"kind", "condition", "count", "window_s"})
            count = d["count"]
            if type(count) is not int or not 1 <= count <= 100000:
                raise ValueError("count must be in [1, 100000]")
            return Count(child(d["condition"]), count, number(d["window_s"], minimum=0.0), **kwargs)
        if kind == "metric":
            fields(d, {"kind", "metric_id"})
            if program is None or d["metric_id"] not in program.metrics:
                raise ValueError("metric is absent from the evaluation program")
            spec = program.metrics[d["metric_id"]]
            if spec.kind != "attachment" and spec.tolerance is None:
                raise ValueError("metric requires a pass criterion")

            def metric(snapshot: EvaluationSnapshot) -> Verdict:
                result = evaluate_metric(program, d["metric_id"], snapshot)
                return Verdict(
                    result.passed if result.validity == "valid" else None,
                    details={
                        "metric_id": result.metric_id,
                        "value": result.value,
                        "unit": result.unit,
                        "validity": result.validity,
                    },
                )

            return Predicate(metric, **kwargs)
        if kind == "joint_position":  # existing shorthand, backed by the common measurement interface
            fields(d, {"kind", "entity_id", "joint_id", "unit", "operator", "threshold"}, {"reference", "direction"})
            measurement = {k: v for k, v in d.items() if k not in ("operator", "threshold")}
            measurement["kind"] = "joint"
            d = {"kind": "compare", "measurement": measurement, "operator": d["operator"], "threshold": d["threshold"]}
            kind = "compare"
        if kind not in ("compare", "range", "region", "near", "orientation_near", "rebound", "stable"):
            raise ValueError("unsupported condition kind: " + str(kind))
        contracts = {
            "compare": ({"operator", "threshold"}, set()),
            "range": ({"bounds"}, set()),
            "region": ({"bounds"}, set()),
            "near": ({"target", "tolerance"}, set()),
            "orientation_near": ({"target", "tolerance"}, set()),
            "rebound": ({"peak_threshold", "rebound_threshold"}, set()),
            "stable": ({"tolerance", "duration_s"}, {"max_gap_s"}),
        }
        required, optional = contracts[kind]
        fields(d, {"kind", "measurement"} | required, optional)
        m = Measurement(d["measurement"], catalog=catalog, initial=initial)
        scalar = m.spec["kind"] in ("joint", "linear_speed") or "axis" in m.spec
        if kind in ("compare", "range", "rebound") and not scalar:
            raise ValueError("scalar predicate requires a scalar measurement")
        if kind == "region" and (m.spec["kind"] != "position" or scalar):
            raise ValueError("region requires a position vector")
        if kind == "orientation_near" and m.spec["kind"] != "orientation":
            raise ValueError("orientation_near requires an orientation measurement")
        if kind == "near" and (m.spec["kind"] == "orientation" or scalar == isinstance(d["target"], (list, tuple))):
            raise ValueError("near target shape must match its scalar/position measurement")
        if kind == "compare":
            if d["operator"] not in _OPERATORS:
                raise ValueError("unsupported comparison operator")
            threshold = number(d["threshold"])
        if kind in ("range", "region"):
            bounds = vector(d["bounds"], 2 if kind == "range" else 6)
            n = len(bounds) // 2
            if any(bounds[i] > bounds[i + n] for i in range(n)):
                raise ValueError("reversed bounds")
        if kind in ("near", "orientation_near"):
            target = (
                vector(d["target"], 4)
                if kind == "orientation_near"
                else vector(d["target"], 3)
                if isinstance(d["target"], (list, tuple))
                else number(d["target"])
            )
            tolerance = number(d["tolerance"], minimum=0.0)
            if kind == "orientation_near" and abs(math.hypot(*target) - 1.0) > 1e-4:
                raise ValueError("orientation target requires a unit XYZW quaternion")
        if kind == "rebound":
            peak_threshold = number(d["peak_threshold"], minimum=0.0)
            rebound_threshold = number(d["rebound_threshold"], minimum=0.0)
        if kind == "stable":
            tolerance = number(d["tolerance"], minimum=0.0)
            duration = number(d["duration_s"], minimum=0.0)
            max_gap = number(d.get("max_gap_s", 0.25), minimum=0.0)
        state: dict[str, Any] = {}

        def read(snapshot: EvaluationSnapshot) -> Verdict:
            reading = m.read(snapshot)
            value = reading.value
            details = reading.document()
            if kind in ("compare", "range", "rebound") and isinstance(value, tuple):
                raise ValueError("scalar predicate requires a scalar measurement")
            if kind == "compare":
                matched = _OPERATORS[d["operator"]](value, threshold)
            elif kind == "range":
                matched = bounds[0] <= value <= bounds[1]
            elif kind == "region":
                if not isinstance(value, tuple) or len(value) != 3:
                    raise ValueError("region requires a position vector")
                matched = all(bounds[i] <= value[i] <= bounds[i + 3] for i in range(3))
            elif kind in ("near", "orientation_near"):
                error = (
                    angle(value, target)
                    if kind == "orientation_near"
                    else math.dist(value, target)
                    if isinstance(value, tuple) and isinstance(target, tuple)
                    else abs(value - target)
                )
                if not math.isfinite(error):
                    raise MeasurementUnavailable("derived error overflowed")
                details["error"] = error
                matched = error <= tolerance
            elif kind == "rebound":
                state["peak"] = max(state.get("peak", value), value)
                rebound = state["peak"] - value
                details.update(peak=state["peak"], rebound=rebound)
                matched = state["peak"] >= peak_threshold and rebound >= rebound_threshold
            else:
                now = snapshot.evidence.sim_time_s
                previous = state.get("previous")
                if previous is not None and now - previous > max_gap:
                    state.clear()
                reference = state.setdefault("reference", value)
                error = (
                    angle(value, reference)
                    if m.spec["kind"] == "orientation"
                    else math.dist(value, reference)
                    if isinstance(value, tuple)
                    else abs(value - reference)
                )
                if not math.isfinite(error):
                    raise MeasurementUnavailable("stability error overflowed")
                if error > tolerance:
                    state["reference"], state["since"] = value, now
                state.setdefault("since", now)
                state["previous"] = now
                matched = now - state["since"] + 1e-12 >= duration
                details.update(error=error, duration_s=now - state["since"])
            return Verdict(bool(matched), details=details)

        class MeasuredPredicate(Predicate):
            def _reset(self) -> None:
                super()._reset()
                state.clear()

            def invalidate(self) -> None:
                super().invalidate()
                if kind == "stable":
                    state.clear()

        return MeasuredPredicate(read, measurement=m, **kwargs)

    return build(document, 0)
