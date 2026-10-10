"""Measured planar-carrier rest evidence, independent of reported velocity.

This reducer alone grants no planning permission. Its caller must bind samples
to committed scene observations and the exact planning capture being admitted.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import asdict, dataclass


@dataclass(frozen=True, slots=True)
class CarrierSample:
    run_id: str
    generation: int
    entity_id: str
    joint_ids: tuple[str, str, str]
    tick: int
    time_s: float
    positions: tuple[float, float, float]


@dataclass(frozen=True, slots=True)
class CarrierRestEvidence:
    sample_count: int
    elapsed_s: float
    maximum_gap_s: float
    position_spans: tuple[float, float, float]
    maximum_secant_speeds: tuple[float, float, float]
    stationary: bool
    samples_sha256: str


def measured_rest(
    samples: tuple[CarrierSample, ...],
    *,
    window_s: float = 0.2,
    maximum_gap_s: float = 1 / 30,
    position_tolerances: tuple[float, float, float] = (0.0001, 0.0001, 0.0002),
    speed_tolerance: float = 0.02,
) -> CarrierRestEvidence:
    """Check every observed increment and full-window excursion, in m/m/rad.

    Samples must end at the caller's authoritative capture. Missing coverage,
    generation changes, backward clocks and malformed samples are errors, not
    stationary evidence. An out-and-back movement cannot cancel its excursion.
    """
    if len(position_tolerances) != 3 or any(
        not math.isfinite(v) or v <= 0
        for v in (window_s, maximum_gap_s, speed_tolerance, *position_tolerances)
    ):
        raise ValueError("Carrier rest limits must be finite and positive")
    if len(samples) < 3:
        raise ValueError("Carrier rest requires at least three distinct observations")
    first = samples[0]
    identity = (first.run_id, first.generation, first.entity_id, first.joint_ids)
    if (not first.run_id or not first.entity_id or len(first.joint_ids) != 3
            or len(set(first.joint_ids)) != 3 or not all(first.joint_ids)):
        raise ValueError("Carrier rest requires an exact ordered three-axis identity")
    speeds = [0.0, 0.0, 0.0]
    gaps = []
    for index, sample in enumerate(samples):
        if (sample.run_id, sample.generation, sample.entity_id, sample.joint_ids) != identity:
            raise ValueError("Carrier observation identity changed")
        if (len(sample.positions) != 3 or sample.tick < 0 or sample.time_s < 0
                or not all(math.isfinite(v) for v in (sample.time_s, *sample.positions))):
            raise ValueError("Invalid carrier position or clock evidence")
        if index:
            previous = samples[index - 1]
            gap = sample.time_s - previous.time_s
            if sample.tick <= previous.tick or gap <= 0:
                raise ValueError("Carrier observations must advance both tick and time")
            if gap > maximum_gap_s + 1e-12:
                raise ValueError("Carrier observation window has a coverage gap")
            gaps.append(gap)
            for axis, (before, after) in enumerate(zip(previous.positions, sample.positions, strict=True)):
                speeds[axis] = max(speeds[axis], abs(after - before) / gap)
    elapsed = samples[-1].time_s - first.time_s
    if elapsed < window_s - 1e-12:
        raise ValueError("Carrier observation window is incomplete")
    spans = tuple(max(s.positions[i] for s in samples) - min(s.positions[i] for s in samples)
                  for i in range(3))
    return CarrierRestEvidence(
        sample_count=len(samples), elapsed_s=elapsed, maximum_gap_s=max(gaps),
        position_spans=(spans[0], spans[1], spans[2]),
        maximum_secant_speeds=(speeds[0], speeds[1], speeds[2]),
        stationary=all(span <= limit for span, limit in zip(spans, position_tolerances, strict=True))
        and max(speeds) <= speed_tolerance,
        samples_sha256=hashlib.sha256(json.dumps([asdict(s) for s in samples],
                                               sort_keys=True, allow_nan=False).encode()).hexdigest(),
    )
