"""Audit bounded RGB gaps before timestamp-aligned video sample-and-hold."""

import math
from itertools import pairwise


def capture_gap_audit(ticks, *, physics_hz, capture_hz, max_gap_s=0.25):
    if any(not math.isfinite(v) or v <= 0 for v in (physics_hz, capture_hz, max_gap_s)):
        raise ValueError("Video rates and gap limit must be finite and positive")
    interval = physics_hz / capture_hz
    nominal_ticks = math.ceil(interval)
    allowed_ticks = max(nominal_ticks, math.floor(max_gap_s * physics_hz + 1e-9))
    gaps, held = {}, {}
    for camera, values in ticks.items():
        pairs = list(pairwise(values))
        if not values or any(b <= a for a, b in pairs):
            raise ValueError("Missing or unordered RGB timestamps")
        gaps[camera] = max((b - a for a, b in pairs), default=0)
        if gaps[camera] > allowed_ticks:
            raise ValueError("RGB capture exceeds bounded video gap: " + camera)
        held[camera] = [
            dict(
                from_tick=a,
                to_tick=b,
                gap_s=(b - a) / physics_hz,
                estimated_missing_frames=max(0, round((b - a) / interval) - 1),
            )
            for a, b in pairs
            if b - a > nominal_ticks
        ]
    return dict(
        policy="timestamp_aligned_previous_frame_hold",
        nominal_interval_ticks=interval,
        maximum_allowed_gap_ticks=allowed_ticks,
        max_capture_gap_ticks=gaps,
        held_frame_intervals=held,
        fabricated_frames=False,
    )
