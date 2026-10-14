"""Bounded timing and measured-state playback of a certified joint polyline.

The timing backend assumes rest at the endpoints and every retained corner.
Its continuous reference obeys velocity, acceleration and jerk limits. Position
commands sampled linearly, delayed captures and tracking pauses do not inherit
that continuous jerk guarantee. Collision certification and physical tracking
remain separate checks on every command; this class does not infer contact or
torque feasibility from a kinematic timing result.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from ...trajectory import JointLimits, TrajectoryRequest, parameterize_polyline
from .bounded_frame_plan import FramePlanResult


@dataclass(frozen=True, slots=True)
class _TimedCommandCheckpoint:
    owner: Any
    index: int
    current_q: Any
    complete: bool
    last_advance: float | None


class TimedJointPath:
    """Time a successful complete plan, then advance at most once per capture.

    Timing is bounded by ``max_duration_s`` and 4096 configurations. Failed
    prefixes, unsupported joint coordinates and exhausted budgets are rejected,
    never shortened or relaxed. Continuous URDF joints are unwrapped in scalar
    angle space before timing and encoded back onto their configuration manifold.

    A sample advances only after the measured joints satisfy their hard limits
    and all collision geometry follows the current
    reference within twice the planner's position tolerance: one tolerance for
    planning and one for measured tracking. Tracking can wait for at most
    ``max(5 s, 100 * dt)`` per reference. Capture timestamps are simulation times;
    a delayed capture never causes multiple samples to be skipped. Completion
    requires a later capture that has actually followed the final reference.
    """

    def __init__(
        self,
        robot: Any,
        plan: FramePlanResult,
        limits: Mapping[str, Mapping[str, float]],
        config: Any,
        *,
        max_duration_s: float = 300.,
    ) -> None:
        import numpy as np

        if (not isinstance(plan, FramePlanResult) or not plan.success or plan.status != "succeeded"
                or type(plan.steps) is not int or plan.steps < 0
                or len(plan.configurations) != plan.steps + 1):
            raise ValueError("timed joint paths require a successful complete FramePlanResult")
        dt, tolerance = float(config.dt), float(config.alignment_tolerance_m)
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError("joint path timing requires finite positive dt and alignment tolerance")
        names = tuple(robot.independent)
        if not names or len(set(names)) != len(names):
            raise ValueError("joint path timing requires unique independent robot joints")
        if set(limits) != {"velocity", "acceleration", "jerk"}:
            raise ValueError("joint path limits require velocity, acceleration and jerk maps")
        if any(not isinstance(values, Mapping) or set(names) - set(values) for values in limits.values()):
            raise ValueError("joint path limit maps must cover every independent robot joint")
        joints = tuple(robot.model.joints[robot.model.getJointId(name)] for name in names)
        if any(joint.nv != 1 or joint.nq not in (1, 2)
               or not joint.shortname().startswith(("JointModelP", "JointModelR")) for joint in joints):
            raise ValueError("joint path timing supports only scalar and continuous URDF joints")
        positions = tuple(robot.positions(robot.validate_configuration(q)) for q in plan.configurations)
        points = np.asarray([[values[name] for name in names] for values in positions], dtype=float)
        for column, joint in enumerate(joints):
            if joint.nq == 2:
                # The local planner connects adjacent configurations along the
                # joint manifold's shortest arc, including across +/- pi.
                points[:, column] = np.unwrap(points[:, column])
        ordered_limits = []
        for name, joint in zip(names, joints, strict=True):
            low = float(robot.model.lowerPositionLimit[joint.idx_q]) if joint.nq == 1 else -math.inf
            high = float(robot.model.upperPositionLimit[joint.idx_q]) if joint.nq == 1 else math.inf
            ordered_limits.append(JointLimits(
                name, "m" if joint.shortname().startswith("JointModelP") else "rad",
                limits["velocity"][name], limits["acceleration"][name], limits["jerk"][name],
                low if math.isfinite(low) else None, high if math.isfinite(high) else None,
            ))
        timed = parameterize_polyline(TrajectoryRequest(
            tuple(tuple(float(value) for value in point) for point in points),
            tuple(ordered_limits), dt, max_duration_s, max_samples=4096,
        ))
        configurations = []
        for point in timed.positions:
            q = robot.configuration(dict(zip(names, point, strict=True)))
            q.setflags(write=False)
            configurations.append(q)
        self.robot = robot
        self.configurations = tuple(configurations)
        self.sample_count = len(self.configurations) - 1
        self.index = 0
        self.complete = False
        self.last_tracking_error_m: float | None = None
        self._current_q = self.configurations[0]
        self._dt, self._tracking_tolerance = dt, 2. * tolerance
        self._tracking_timeout = max(5., 100. * dt)
        self._last_timestamp: float | None = None
        self._last_advance: float | None = None
        self._waiting_since: float | None = None
        self._unapplied_checkpoint: _TimedCommandCheckpoint | None = None

    @property
    def current_q(self) -> Any:
        return self._current_q

    def _command_checkpoint(self) -> _TimedCommandCheckpoint:
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("timed command transaction awaits application or discard")
        current = self._current_q.copy()
        current.setflags(write=False)
        checkpoint = _TimedCommandCheckpoint(self, self.index, current, self.complete, self._last_advance)
        self._unapplied_checkpoint = checkpoint
        return checkpoint

    def _restore_unapplied_command(self, checkpoint: _TimedCommandCheckpoint) -> None:
        if (not isinstance(checkpoint, _TimedCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("timed command checkpoint is not the current path transaction")
        current = self.robot.validate_configuration(checkpoint.current_q).copy()
        current.setflags(write=False)
        self.index, self._current_q = checkpoint.index, current
        self.complete, self._last_advance = checkpoint.complete, checkpoint.last_advance
        self._unapplied_checkpoint = None

    def _acknowledge_command_checkpoint(self, checkpoint: _TimedCommandCheckpoint) -> None:
        if (not isinstance(checkpoint, _TimedCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("timed command checkpoint is not the current path transaction")
        self._unapplied_checkpoint = None

    def _discard_command_checkpoint(self, checkpoint: _TimedCommandCheckpoint) -> None:
        """Release an unused observed-completion token without implying application."""
        if (not isinstance(checkpoint, _TimedCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("timed command checkpoint is not the current path transaction")
        self._unapplied_checkpoint = None

    def advance(
        self,
        actual_q: Any,
        obstacles: tuple[Any, ...],
        held_positions: Mapping[str, float],
        planner: Any,
        timestamp: float,
        *,
        allow_advance: bool = True,
    ) -> Any:
        """Return one checked reference without chasing elapsed wall time.

        Held coordinates use this capture's actual positions in both reference
        endpoints. Their changed geometry is still collision checked. Both the
        reference segment and the measured-state segment must pass the planner's
        full-robot validation. Rejection raises without advancing the sample.
        A task may prohibit advancement while retaining this same checked
        reference; the fresh observation and tracking deadlines still apply.
        A measured limit excursion within the model alignment tolerance can
        only hold the previous legal reference; it cannot advance or complete
        the path. Its raw geometry and return segment remain collision checked.
        Repeated timestamps may revalidate a hold but cannot advance twice.
        All exit paths restore the robot's measured FK state.
        """
        if not math.isfinite(timestamp):
            raise ValueError("joint path capture timestamp must be finite")
        if type(allow_advance) is not bool:
            raise ValueError("joint path advance permission must be a bool")
        if self._last_timestamp is not None and timestamp < self._last_timestamp:
            raise ValueError("joint path capture timestamps must not go backwards")
        actual = self.robot.validate_configuration(actual_q).copy()
        if set(held_positions) - set(self.robot.independent):
            raise ValueError("held positions require independent robot joints")
        if any(not math.isfinite(value) for value in held_positions.values()):
            raise ValueError("held positions must be finite")
        actual_positions = self.robot.positions(actual)
        held = {name: actual_positions[name] for name in held_positions}

        def projected(q: Any) -> Any:
            positions = self.robot.positions(q)
            positions.update(held)
            result = self.robot.configuration(positions)
            result.setflags(write=False)
            return result

        try:
            current = projected(self._current_q)
            error = float(planner.geometry_deviation(actual, current))
            self.last_tracking_error_m = error
            if not math.isfinite(error) or error < 0:
                raise RuntimeError("joint path received invalid whole-robot tracking error")
            following = error <= self._tracking_tolerance and planner.joint_limit_status(actual) is None
            if following:
                self._waiting_since = None
            elif self._waiting_since is None:
                self._waiting_since = timestamp
            elif timestamp - self._waiting_since >= self._tracking_timeout:
                raise RuntimeError("joint path tracking timeout")
            fresh = self._last_timestamp is None or timestamp > self._last_timestamp
            ready = self._last_advance is None or timestamp - self._last_advance >= self._dt - 1e-12
            next_index = self.index + int(allow_advance and following and fresh and ready
                                         and self.index < self.sample_count)
            candidate = projected(self.configurations[next_index]) if next_index != self.index else current
            # Even if measured geometry follows, changed obstacles or held
            # joints can invalidate either segment. Never skip a failed sample.
            for start, measured_start in ((current, False), (actual, True)):
                status = planner.validate_segment(start, candidate, obstacles, held, measured_start=measured_start)
                if status is not None:
                    raise RuntimeError(f"joint path segment rejected: {status}")
            self.complete = following and self.index == self.sample_count and (fresh or self.complete)
            if next_index != self.index:
                self._last_advance = timestamp
            self.index, self._current_q = next_index, candidate
            self._last_timestamp = timestamp
            return candidate
        finally:
            self.robot.update(actual)
