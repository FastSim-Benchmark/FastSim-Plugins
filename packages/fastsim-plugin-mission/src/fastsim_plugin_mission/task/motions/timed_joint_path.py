"""Bounded timing and measured-state playback of a certified joint polyline.

The default timing backend rests at the endpoints and every retained corner.
Private serial curves use a separately certified continuous reference instead.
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
from fractions import Fraction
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
    full_reference_q: Any = None


@dataclass(frozen=True, slots=True)
class _TimedReferencePreview:
    owner: Any
    basis_timestamp_s: float
    duration_s: float
    start_q: Any
    target_q: Any
    full_reference_q: Any
    index_before: int
    index_after: int
    complete_after: bool
    _before: _TimedCommandCheckpoint
    _last_advance_after: float | None
    _configurations: Any
    _activation_time_s: float | None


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
        self._initialize(robot, plan, limits, config, max_duration_s=max_duration_s)

    @classmethod
    def _with_reference_period(
        cls, robot: Any, plan: FramePlanResult, limits: Mapping[str, Mapping[str, float]], config: Any,
        *, reference_period_s: float, max_duration_s: float = 300.,
    ) -> TimedJointPath:
        """Select a task-owned cadence before timing a new entry path."""
        result = cls.__new__(cls)
        result._initialize(robot, plan, limits, config, max_duration_s=max_duration_s,
                           reference_period_s=reference_period_s)
        return result

    @classmethod
    def _with_continuous_reference(
        cls, robot: Any, plan: FramePlanResult, limits: Mapping[str, Mapping[str, float]], config: Any,
        *, reference_period_s: float | None = None, max_duration_s: float = 300.,
        legacy_reference_period_s: float | None = None,
    ) -> TimedJointPath:
        """Build a new task-owned curve; the caller must certify its complete path."""
        result = cls.__new__(cls)
        result._initialize(robot, plan, limits, config, max_duration_s=max_duration_s,
                           reference_period_s=reference_period_s, _continuous=True,
                           legacy_reference_period_s=legacy_reference_period_s)
        return result

    def _initialize(
        self, robot: Any, plan: FramePlanResult, limits: Mapping[str, Mapping[str, float]], config: Any,
        *, max_duration_s: float, reference_period_s: float | None = None, _continuous: bool = False,
        legacy_reference_period_s: float | None = None,
    ) -> None:
        import numpy as np

        if (not isinstance(plan, FramePlanResult) or not plan.success or plan.status != "succeeded"
                or type(plan.steps) is not int or plan.steps < 0
                or len(plan.configurations) != plan.steps + 1):
            raise ValueError("timed joint paths require a successful complete FramePlanResult")
        dt, tolerance = float(config.dt), float(config.alignment_tolerance_m)
        if not math.isfinite(dt) or dt <= 0 or not math.isfinite(tolerance) or tolerance <= 0:
            raise ValueError("joint path timing requires finite positive dt and alignment tolerance")
        period = dt if reference_period_s is None else reference_period_s
        if (isinstance(period, bool) or not isinstance(period, (int, float)) or not math.isfinite(period)
                or period < dt or period > 2*dt):
            raise ValueError("entry reference period must be finite and between dt and twice dt")
        legacy_period = period if legacy_reference_period_s is None else legacy_reference_period_s
        if (isinstance(legacy_period, bool) or not isinstance(legacy_period, (int, float))
                or not math.isfinite(legacy_period) or legacy_period < period or legacy_period > 2*dt):
            raise ValueError("legacy reference period must be finite and between playback and twice dt")
        if legacy_reference_period_s is not None and not _continuous:
            raise ValueError("a separate legacy reference period requires continuous timing")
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
        request = TrajectoryRequest(
            tuple(tuple(float(value) for value in point) for point in points),
            tuple(ordered_limits), period, max_duration_s, max_samples=4096,
        )
        legacy_certificate_steps = 0
        if _continuous:
            from dataclasses import replace

            from ...trajectory._continuous import _parameterize_continuous

            # Keep the old unsupported-door prediction horizon independently of
            # the new curve's actual playback duration. A legacy budget failure
            # rejects this candidate; the old path is never a playback fallback.
            legacy_grid = parameterize_polyline(replace(request, sample_period_s=dt))
            legacy_certificate_steps = len(legacy_grid.positions)-1
            if reference_period_s is not None or legacy_reference_period_s is not None:
                legacy_timed = (legacy_grid if legacy_period == dt else parameterize_polyline(
                    replace(request, sample_period_s=legacy_period),
                ))
                ratio = Fraction(str(legacy_period))/Fraction(str(dt))
                legacy_certificate_steps = max(legacy_certificate_steps, sum(
                    ((last-first)*ratio).__ceil__() for first, last in zip(
                        legacy_timed.stop_indices, legacy_timed.stop_indices[1:], strict=False,
                    )
                ))
            timed = _parameterize_continuous(request)
        else:
            timed = parameterize_polyline(request)
        configurations = []
        for point in timed.positions:
            q = robot.configuration(dict(zip(names, point, strict=True)))
            q.setflags(write=False)
            configurations.append(q)
        self.robot = robot
        self.configurations = tuple(configurations)
        self.sample_count = len(self.configurations) - 1
        self._timing_backend = "quintic-continuous/1" if _continuous else "ruckig-scalar-polyline/1"
        self._reference_period_s = float(period)
        self._legacy_reference_period_s = float(legacy_period)
        self._requires_activation = reference_period_s is not None
        self._activation_time_s: float | None = None
        if self._requires_activation:
            self._reference_duration_s = float(timed.times_s[-1])
            ratio = Fraction(str(period))/Fraction(str(dt))
            self._certificate_motion_steps = sum(
                ((last-first)*ratio).__ceil__() for first, last in zip(
                    timed.stop_indices, timed.stop_indices[1:], strict=False,
                )
            )
        else:
            self._reference_duration_s = self.sample_count*dt
            self._certificate_motion_steps = self.sample_count
        if _continuous:
            self._reference_duration_s = float(timed.times_s[-1])
            duration_steps = (Fraction(str(self._reference_duration_s))/Fraction(str(dt))).__ceil__()
            self._certificate_motion_steps = max(self._certificate_motion_steps,
                                                 legacy_certificate_steps, duration_steps)
        self.index = 0
        self.complete = False
        self.last_tracking_error_m: float | None = None
        self._current_q = self.configurations[0]
        self._dt, self._tracking_tolerance = float(period), 2. * tolerance
        self._tracking_timeout = max(5., 100. * dt)
        self._last_timestamp: float | None = None
        self._last_advance: float | None = None
        self._waiting_since: float | None = None
        self._unapplied_checkpoint: _TimedCommandCheckpoint | None = None
        self._geometry_step_m: float | None = None
        self._geometry_step_limit_m = self._tracking_tolerance
        self._full_reference_q: Any = None
        self._reference_window_limit_s = min(.1, dt)
        self._reference_window_pending: _TimedReferencePreview | None = None
        self._reference_window_poisoned = False

    def _activate(self, timestamp: float) -> None:
        """Start a new entry reference clock once, independently of planning."""
        if not self._requires_activation:
            raise RuntimeError("only a task-timed entry path has an activation clock")
        if (isinstance(timestamp, bool) or not isinstance(timestamp, (int, float))
                or not math.isfinite(timestamp)):
            raise ValueError("entry path activation timestamp must be finite")
        if (self._activation_time_s is not None or self._last_timestamp is not None
                or self._unapplied_checkpoint is not None):
            raise RuntimeError("entry path activation cannot be reset")
        self._activation_time_s = timestamp

    @property
    def current_q(self) -> Any:
        return self._current_q

    @property
    def full_reference_q(self) -> Any:
        return self._full_reference_q

    def _enable_geometry_reference_steps(self) -> None:
        """Task-owned entry pacing preserves the original complete timed target."""
        self._geometry_step_m = self._geometry_step_limit_m

    def _command_checkpoint(self) -> _TimedCommandCheckpoint:
        self._require_no_reference_window()
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("timed command transaction awaits application or discard")
        current = self._current_q.copy()
        current.setflags(write=False)
        full = None if self._full_reference_q is None else self._full_reference_q.copy()
        if full is not None:
            full.setflags(write=False)
        checkpoint = _TimedCommandCheckpoint(self, self.index, current, self.complete, self._last_advance, full)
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
        self._full_reference_q = checkpoint.full_reference_q
        self._unapplied_checkpoint = None

    def _require_no_reference_window(self) -> None:
        if getattr(self, "_reference_window_poisoned", False):
            raise RuntimeError("timed reference window has partial or unknown application")
        if getattr(self, "_reference_window_pending", None) is not None:
            raise RuntimeError("timed reference window awaits application or zero discard")

    def _preview_reference_window(
        self, actual_q: Any, obstacles: tuple[Any, ...], held_positions: Mapping[str, float],
        planner: Any, timestamp: float, *, duration_s: float, allow_advance: bool = True,
        _segment_check: Any = None,
    ) -> _TimedReferencePreview:
        """Stage one original-capture reference; never observe a future q or t.

        Only observational fields are retained before ACK. The reference cursor,
        current/full targets and reference-advance clock remain unchanged until
        commit. A window must cover this reference's complete time interval;
        shorter windows are unsupported rather than repeatedly chasing a prefix.
        """
        import copy

        import numpy as np
        import pinocchio as pin

        self._require_no_reference_window()
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("reference windows cannot overlap a legacy command checkpoint")
        if (getattr(self.advance, "__func__", None) is not _BASIC_TIMED_FUNCTIONS[0]
                or getattr(self._advance, "__func__", None) is not _BASIC_TIMED_FUNCTIONS[1]):
            raise RuntimeError("reference windows require the original timed playback methods")
        if (isinstance(duration_s, bool) or not isinstance(duration_s, (int, float))
                or not math.isfinite(duration_s) or not 0 < duration_s <= self._reference_window_limit_s):
            raise ValueError("reference window duration must be positive and at most min(.1, controller dt)")
        if duration_s < self._dt:
            raise ValueError("reference window duration cannot be shorter than its reference period")
        if (isinstance(timestamp, bool) or not isinstance(timestamp, (int, float))
                or not math.isfinite(timestamp)):
            raise ValueError("reference window basis timestamp must be finite")
        if self._last_timestamp is not None and timestamp < self._last_timestamp:
            raise ValueError("joint path capture timestamps must not go backwards")
        actual = self.robot.validate_configuration(actual_q).copy()
        actual_positions = self.robot.positions(actual)
        if set(held_positions) - set(actual_positions):
            raise ValueError("held positions require independent robot joints")
        if any(not math.isfinite(value) for value in held_positions.values()):
            raise ValueError("held positions must be finite")
        held = {name: actual_positions[name] for name in held_positions}

        def frozen(q: Any) -> Any:
            result = self.robot.validate_configuration(q).copy()
            result.setflags(write=False)
            return result

        def projected(q: Any) -> Any:
            positions = self.robot.positions(q)
            positions.update(held)
            return frozen(self.robot.configuration(positions))

        before = _TimedCommandCheckpoint(
            self, self.index, frozen(self._current_q), self.complete, self._last_advance,
            None if self._full_reference_q is None else frozen(self._full_reference_q),
        )
        start = projected(self._current_q)
        staged = copy.copy(self)
        staged._reference_window_pending = None
        try:
            target = staged._advance(actual, obstacles, held_positions, planner, timestamp,
                                     allow_advance=allow_advance, _segment_check=_segment_check)
            full = projected(self.configurations[min(before.index + 1, self.sample_count)])
            check = planner.validate_segment if _segment_check is None else _segment_check
            for first, measured in ((start, False), (actual, True)):
                status = check(first, full, obstacles, held, measured_start=measured)
                if status is not None:
                    raise RuntimeError(f"joint path full reference rejected: {status}")
            delta = pin.difference(self.robot.model, start, target)
            if not np.isfinite(delta).all():
                raise RuntimeError("reference window has a nonfinite increment")
            token = _TimedReferencePreview(
                self, float(timestamp), float(duration_s), start, frozen(target), full,
                before.index, staged.index, staged.complete, before, staged._last_advance,
                self.configurations, self._activation_time_s,
            )
        finally:
            # These are facts about this real capture. Zero application must
            # never roll them back or renew the original reference deadline.
            self.last_tracking_error_m = staged.last_tracking_error_m
            self._waiting_since = staged._waiting_since
            self._last_timestamp = timestamp
            self.robot.update(actual)
        self._reference_window_pending = token
        return token

    def _validate_reference_window(self, token: _TimedReferencePreview) -> None:
        """Pure ownership/history validation; prepare all owners before commit."""
        import numpy as np

        if (not isinstance(token, _TimedReferencePreview) or token.owner is not self
                or self._reference_window_pending is not token or self._reference_window_poisoned):
            raise ValueError("reference preview is not the current path transaction")
        before = token._before
        same_full = ((self._full_reference_q is None and before.full_reference_q is None)
                     or (self._full_reference_q is not None and before.full_reference_q is not None
                         and np.array_equal(self._full_reference_q, before.full_reference_q)))
        if (self.configurations is not token._configurations or self._activation_time_s != token._activation_time_s
                or self.index != before.index or self.complete != before.complete
                or self._last_advance != before.last_advance
                or not np.array_equal(self._current_q, before.current_q) or not same_full
                or self._last_timestamp != token.basis_timestamp_s):
            raise RuntimeError("reference preview owner state changed before settlement")

    def _commit_reference_window(self, token: _TimedReferencePreview) -> None:
        """Caller has attested actual complete application of the whole window."""
        self._validate_reference_window(token)
        self.index, self._current_q = token.index_after, token.target_q
        self.complete, self._last_advance = token.complete_after, token._last_advance_after
        self._full_reference_q = token.full_reference_q
        self._reference_window_pending = None

    def _restore_reference_window(self, token: _TimedReferencePreview, *, zero_applied: bool = True) -> None:
        """Discard only a positively known zero-application staged reference."""
        if zero_applied is not True:
            raise ValueError("only zero application may discard a reference window")
        self._validate_reference_window(token)
        self._reference_window_pending = None

    def _invalidate_reference_window(self, token: _TimedReferencePreview) -> None:
        """Partial/unknown execution is terminal; do not pretend to roll it back."""
        self._validate_reference_window(token)
        self._reference_window_poisoned = True
        self._reference_window_pending = None

    def _commit_observed_reference_completion(self, token: _TimedReferencePreview) -> None:
        """Confirm a real final capture with no new reference motion to execute."""
        import numpy as np

        self._validate_reference_window(token)
        if (not token.complete_after or token.index_after != token.index_before
                or token._last_advance_after != token._before.last_advance
                or not np.array_equal(token.start_q, token.target_q)):
            raise RuntimeError("observed completion cannot commit an unexecuted reference increment")
        self._commit_reference_window(token)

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
        return self._advance(actual_q, obstacles, held_positions, planner, timestamp, allow_advance=allow_advance)

    def _advance(
        self, actual_q: Any, obstacles: tuple[Any, ...], held_positions: Mapping[str, float],
        planner: Any, timestamp: float, *, allow_advance: bool = True, _segment_check: Any = None,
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
        self._require_no_reference_window()
        if not math.isfinite(timestamp):
            raise ValueError("joint path capture timestamp must be finite")
        if self._requires_activation and (self._activation_time_s is None or timestamp < self._activation_time_s):
            raise ValueError("entry path requires its original activation timestamp before playback")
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
            import numpy as np
            import pinocchio as pin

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
            origin = self._last_advance if self._last_advance is not None else self._activation_time_s
            ready = origin is None or (timestamp >= origin+self._dt if self._requires_activation
                                       else timestamp-origin >= self._dt-1e-12)
            next_index = self.index + int(allow_advance and following and fresh and ready
                                         and self.index < self.sample_count)
            candidate = projected(self.configurations[next_index]) if next_index != self.index else current
            full = None
            if self._geometry_step_m is not None:
                full = projected(self.configurations[min(self.index+1, self.sample_count)])
                # The complete original target remains admitted on this fresh
                # capture even when only a smaller reference is dispatched.
                for start, measured_start in ((current, False), (actual, True)):
                    status = (planner.validate_segment if _segment_check is None else _segment_check)(
                        start, full, obstacles, held, measured_start=measured_start)
                    if status is not None:
                        raise RuntimeError(f"joint path full reference rejected: {status}")
                if next_index != self.index:
                    delta = pin.difference(self.robot.model, current, full)
                    active = [self.robot.model.joints[self.robot.model.getJointId(name)].idx_v
                              for name in self.robot.independent if name not in held]
                    if not np.isfinite(delta).all():
                        raise RuntimeError("joint path received a nonfinite reference increment")
                    candidate = full
                    step = float(planner.geometry_deviation(current, candidate))
                    if not math.isfinite(step) or step < 0:
                        raise RuntimeError("joint path received an invalid geometry reference step")
                    if step > self._geometry_step_m:
                        for exponent in range(1, 9):
                            shortened = pin.integrate(self.robot.model, current, delta*(2.**-exponent))
                            difference = pin.difference(self.robot.model, current, shortened)
                            if float(np.max(np.abs(difference[active]), initial=0.)) <= 1e-12:
                                raise RuntimeError("joint path geometry reference step is below active precision")
                            step = float(planner.geometry_deviation(current, shortened))
                            if not math.isfinite(step) or step < 0:
                                raise RuntimeError("joint path received an invalid geometry reference step")
                            if step <= self._geometry_step_m:
                                candidate = self.robot.validate_configuration(shortened).copy()
                                candidate.setflags(write=False)
                                next_index = self.index
                                break
                        else:
                            raise RuntimeError("joint path geometry reference subdivision budget exhausted")
            # Even if measured geometry follows, changed obstacles or held
            # joints can invalidate either segment. Never skip a failed sample.
            if full is None or not np.array_equal(full, candidate):
                for start, measured_start in ((current, False), (actual, True)):
                    status = (planner.validate_segment if _segment_check is None else _segment_check)(
                        start, candidate, obstacles, held, measured_start=measured_start)
                    if status is not None:
                        raise RuntimeError(f"joint path segment rejected: {status}")
            self.complete = following and self.index == self.sample_count and (fresh or self.complete)
            reference_advanced = (next_index != self.index or (self._geometry_step_m is not None
                                  and np.max(np.abs(pin.difference(self.robot.model, current, candidate)), initial=0.)
                                  > 1e-12))
            if reference_advanced:
                self._last_advance = timestamp
            self.index, self._current_q = next_index, candidate
            self._full_reference_q = full
            self._last_timestamp = timestamp
            return candidate
        finally:
            self.robot.update(actual)


_BASIC_TIMED_FUNCTIONS = (TimedJointPath.advance, TimedJointPath._advance)
