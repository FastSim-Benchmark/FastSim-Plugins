"""Online stage boundaries from scene evidence, never from controller completion.

One tracker belongs to one run/generation. Dependencies activate candidates;
start predicates commit exclusive choices. Completion predicates are sampled
with bounded gaps, so missing evidence cannot silently accrue hold duration.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass

from .config import EvaluationProgram, _fields, _mapping, _number, _text
from .engine import evaluate_metric
from .models import EvaluationSnapshot, EvidenceStamp
from .state_observations import StateObservations


@dataclass(frozen=True)
class StageSpec:
    key: str
    after: tuple[str, ...]
    join: str
    start: tuple[str, ...]
    finish: tuple[str, ...]
    hold_s: float
    choice: str | None
    transition: bool


def _names(value: object, path: str) -> tuple[str, ...]:
    if not isinstance(value, (list, tuple)) or any(type(x) is not str or not x for x in value):
        raise ValueError(f"{path}: expected a list of nonempty names")
    if len(set(value)) != len(value):
        raise ValueError(f"{path}: duplicate names")
    return tuple(value)


class StageTracker:
    def __init__(self, program: EvaluationProgram, document: object, *, links=()):
        raw = _mapping(document, "stage_recognition")
        _fields(raw, {"stages"}, {"max_gap_s", "poll_s", "observations", "task_scoring"}, "stage_recognition")
        self.max_gap_s = _number(raw.get("max_gap_s", 0.25), "max_gap_s", nonnegative=True)
        self.poll_s = _number(raw.get("poll_s", 0.02), "poll_s", nonnegative=True)
        if not 0 < self.poll_s <= self.max_gap_s:
            raise ValueError("require 0 < poll_s <= max_gap_s")
        self.observations = StateObservations(program, raw.get("observations", {}), links=links)
        stages = _mapping(raw["stages"], "stages")
        if not stages:
            raise ValueError("stages must not be empty")
        specs = []
        for key, value in stages.items():
            _text(key, "stage id")
            v = _mapping(value, key)
            _fields(v, {"finish"}, {"after", "join", "start", "hold_s", "choice", "transition"}, key)
            after = _names(v.get("after", []), key + ".after")
            start = _names(v.get("start", []), key + ".start")
            finish = _names(v["finish"], key + ".finish")
            if not finish:
                raise ValueError(f"{key}: finish must contain at least one metric")
            if set(after) - stages.keys() or key in after:
                raise ValueError(f"{key}: unknown or self dependency")
            if set(start + finish) - (program.metrics.keys() | self.observations.specs.keys()):
                raise ValueError(f"{key}: unknown metric")
            for name in start + finish:
                if name in self.observations.specs:
                    continue
                m = program.metrics[name]
                if m.kind != "attachment" and m.tolerance is None:
                    raise ValueError(f"{name}: stage predicates require a tolerance")
            join = v.get("join", "all")
            if join not in ("all", "any"):
                raise ValueError(f"{key}: join must be all or any")
            choice = _text(v["choice"], key + ".choice") if "choice" in v else None
            if choice and not start:
                raise ValueError(f"{key}: exclusive candidates require start evidence")
            transition = v.get("transition", True)
            if type(transition) is not bool:
                raise ValueError(f"{key}: transition must be boolean")
            specs.append(
                StageSpec(
                    key,
                    after,
                    join,
                    start,
                    finish,
                    _number(v.get("hold_s", 0.1), key + ".hold_s", nonnegative=True),
                    choice,
                    transition,
                )
            )
        # Reject cycles before starting a model run.
        pending = {s.key: set(s.after) for s in specs}
        while pending:
            ready = {key for key, deps in pending.items() if not deps}
            if not ready:
                raise ValueError("stage dependencies contain a cycle")
            pending = {key: deps - ready for key, deps in pending.items() if key not in ready}
        self.program = program
        self.specs = tuple(specs)
        self.state = {s.key: "blocked" for s in specs}
        self.completed: dict[str, EvidenceStamp] = {}
        self.boundaries: dict[str, EvidenceStamp] = {}
        self.started: dict[str, EvidenceStamp] = {}
        self.holding: dict[str, EvidenceStamp] = {}
        self.seen_false: set[str] = set()
        self.choices: dict[str, str] = {}
        self.previous: EvidenceStamp | None = None
        self.origin: EvidenceStamp | None = None
        self.latest: dict[str, bool | None] = {}
        self.read_error: str | None = None

    def unavailable(self, reason: str) -> dict:
        self.read_error = reason
        self.latest = dict.fromkeys(self.latest)
        self.holding.clear()
        self.seen_false.clear()
        return {"event": "evidence_unavailable", "reason": reason, "stages": dict(self.state), "evidence": None}

    def update(self, snapshot: EvaluationSnapshot) -> list[dict]:
        stamp = snapshot.evidence
        previous = self.previous
        if previous is not None:
            if (stamp.run_id, stamp.generation) != (previous.run_id, previous.generation):
                raise ValueError("run/generation changed: create a new stage tracker")
            if stamp.sequence == previous.sequence:
                if stamp != previous:
                    raise ValueError("conflicting evidence sequence")
                return []
            if (
                stamp.sequence < previous.sequence
                or stamp.sim_tick < previous.sim_tick
                or stamp.sim_time_s < previous.sim_time_s
            ):
                raise ValueError("stage evidence regressed")
            if stamp.sim_tick == previous.sim_tick:
                return []
        self.previous = stamp
        self.origin = self.origin or stamp
        events = []
        if previous and stamp.sim_time_s - previous.sim_time_s > self.max_gap_s:
            events.append(self.unavailable("sample_gap"))
        wanted = {m for s in self.specs for m in s.start + s.finish}
        values = {m: evaluate_metric(self.program, m, snapshot).passed for m in wanted if m in self.program.metrics}
        values.update(self.observations.update(snapshot))
        self.latest = values
        self.read_error = None

        def conjunction(names):
            facts = [values[m] for m in names]
            return False if False in facts else (None if None in facts else True)

        # Track false completion predicates even before dependency activation.
        # Thus the first post-predecessor true sample is a real observed change.
        for s in self.specs:
            end = conjunction(s.finish)
            if end is False:
                self.seen_false.add(s.key)
            elif end is None:
                self.holding.pop(s.key, None)
                self.seen_false.discard(s.key)

        # Propagate exclusion through the unselected branch; an OR merge stays
        # available while any alternative can still complete.
        changed = True
        while changed:
            changed = False
            for s in self.specs:
                if self.state[s.key] != "blocked" or not s.after:
                    continue
                excluded = [self.state[d] == "skipped" for d in s.after]
                impossible = any(excluded) if s.join == "all" else all(excluded)
                if impossible:
                    self.state[s.key] = "skipped"
                    events.append(self._event("skipped", s.key, stamp))
                    changed = True
        # Only predecessor completions from earlier snapshots can activate a node.
        done = dict(self.completed)
        candidates = []
        for s in self.specs:
            if self.state[s.key] in ("completed", "skipped"):
                continue
            if s.choice in self.choices and self.choices[s.choice] != s.key:
                self.state[s.key] = "skipped"
                continue
            deps = [d for d in s.after if d in done]
            eligible = not s.after or (len(deps) == len(s.after) if s.join == "all" else bool(deps))
            if not eligible:
                continue
            if self.state[s.key] == "blocked":
                boundary = max((done[d] for d in deps), key=lambda e: e.sim_tick) if deps else self.origin
                self.boundaries[s.key] = boundary
                self.state[s.key] = "candidate"
                events.append(self._event("candidate", s.key, stamp))
            if self.state[s.key] == "candidate" and conjunction(s.start) is True:
                candidates.append(s)
        groups: dict[str, list[str]] = {}
        for s in candidates:
            if s.choice:
                groups.setdefault(s.choice, []).append(s.key)
        for s in candidates:
            if s.choice and len(groups[s.choice]) > 1:
                events.append(self._event("ambiguous_choice", s.key, stamp))
                continue
            if s.choice:
                self.choices[s.choice] = s.key
            self.state[s.key] = "active"
            self.started[s.key] = stamp
            events.append(self._event("started", s.key, stamp))
        for s in self.specs:
            if s.choice in self.choices and self.choices[s.choice] != s.key:
                if self.state[s.key] not in ("completed", "skipped"):
                    self.state[s.key] = "skipped"
                    events.append(self._event("skipped", s.key, stamp))
                continue
            if self.state[s.key] != "active":
                continue
            finish = conjunction(s.finish)
            if finish is not True or (s.transition and s.key not in self.seen_false):
                self.holding.pop(s.key, None)
                continue
            first = self.holding.setdefault(s.key, stamp)
            if stamp.sim_time_s - first.sim_time_s + 1e-9 >= s.hold_s:
                self.state[s.key] = "completed"
                self.completed[s.key] = stamp
                events.append(self._event("completed", s.key, stamp))
        return events

    def _event(self, event: str, stage: str, stamp: EvidenceStamp) -> dict:
        boundary = self.boundaries.get(stage)
        return {
            "event": event,
            "stage": stage,
            "evidence": asdict(stamp),
            "interval_start": None if boundary is None else asdict(boundary),
            "observed_start": None if stage not in self.started else asdict(self.started[stage]),
            "interval_end": asdict(stamp) if event == "completed" else None,
            "duration_s": (
                stamp.sim_time_s - boundary.sim_time_s if event == "completed" and boundary is not None else None
            ),
            "state_observations": dict(self.observations.details),
            "predicates": {m: self.latest[m] for s in self.specs if s.key == stage for m in s.start + s.finish},
        }

    def report(self) -> dict:
        return {
            "stages": dict(self.state),
            "choices": dict(self.choices),
            "predicates": dict(self.latest),
            "read_error": self.read_error,
            "complete": len(self.completed) + list(self.state.values()).count("skipped") == len(self.specs),
            "evidence": None if self.previous is None else asdict(self.previous),
        }


def bind_stage_joints(program: EvaluationProgram, articulations) -> EvaluationProgram:
    """Resolve authored joint names once against the live catalog, by entity."""
    from dataclasses import replace
    from types import MappingProxyType

    metrics = dict(program.metrics)
    for key, spec in metrics.items():
        if spec.kind != "joint_error":
            continue
        joints = [
            joint
            for articulation in articulations
            if articulation.entity_id == spec.entity_id
            for joint in articulation.joints
        ]
        if any(joint.joint_id == spec.joint_id for joint in joints):
            continue
        matches = [joint for joint in joints if joint.authored_name == spec.joint_id]
        if len(matches) == 1:
            metrics[key] = replace(spec, joint_id=matches[0].joint_id)
        # Unresolved evidence stays unavailable; never substitute another joint.
    return replace(program, metrics=MappingProxyType(metrics))


def bind_stage_links(program: EvaluationProgram, links) -> EvaluationProgram:
    """Resolve authored link names by owner; absent/ambiguous links remain unknown."""
    from dataclasses import replace
    from types import MappingProxyType

    metrics = dict(program.metrics)
    for key, spec in metrics.items():
        if spec.link_id is None:
            continue
        owned = [link for link in links if link.entity_id == spec.entity_id]
        if any(link.link_id == spec.link_id for link in owned):
            continue
        matches = [link for link in owned if link.authored_name == spec.link_id]
        if len(matches) == 1:
            metrics[key] = replace(spec, link_id=matches[0].link_id)
    return replace(program, metrics=MappingProxyType(metrics))
