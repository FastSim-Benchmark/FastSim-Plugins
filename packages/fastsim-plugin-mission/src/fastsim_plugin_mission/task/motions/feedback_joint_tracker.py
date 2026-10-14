"""Bounded joint-reference tracking that retains an existing servo preload.

Nominal paths and actuator commands are distinct. The former may be timed by
Ruckig; feed-forward plus integral position feedback does not inherit its
continuous acceleration or jerk guarantees. Every resulting command is checked
against measured geometry and the preceding command before it becomes state.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True, slots=True)
class _FeedbackCommandCheckpoint:
    owner: Any
    command_q: Any
    reference_q: Any
    metrics: tuple[float | None, float | None, float | None, float | None]


class FeedbackJointTracker:
    """Track a nominal joint path without discarding the previous drive offset.

    The caller supplies a successful path's initial configuration separately
    from the previous actuator command, then calls ``step`` at most once per
    fresh control capture. Integration uses ``config.dt`` rather than catching
    up after planning pauses. Feedback uses the existing QP's 4/s position
    bandwidth, with a per-step gain capped at one. A single scale enforces all
    active joint velocity, command-to-measurement and command-increment bounds; scalar command
    limits prevent integrator windup. A shortened command retains the requested
    reference so subsequent feedback can finish it. This is position feedback,
    not force or torque control.
    """

    def __init__(
        self,
        robot: Any,
        config: Any,
        velocity_limits: Mapping[str, float],
        initial_command_q: Any,
        initial_reference_q: Any,
    ) -> None:
        import numpy as np

        self.robot = robot
        self._dt = float(config.dt)
        self._max_tracking_error = float(config.max_tracking_error_si)
        if (not math.isfinite(self._dt) or self._dt <= 0
                or not math.isfinite(self._max_tracking_error) or self._max_tracking_error <= 0):
            raise ValueError("joint feedback requires positive finite dt and tracking bound")
        names = tuple(robot.independent)
        if not names or set(names) - set(velocity_limits):
            raise ValueError("joint feedback velocity limits must cover every independent joint")
        self._joints = {name: robot.model.joints[robot.model.getJointId(name)] for name in names}
        if any(joint.nv != 1 or joint.nq not in (1, 2) for joint in self._joints.values()):
            raise ValueError("joint feedback supports only scalar and continuous URDF joints")
        self._max_delta = np.zeros(robot.model.nv)
        for name, joint in self._joints.items():
            speed = float(velocity_limits[name])
            if not math.isfinite(speed) or speed <= 0:
                raise ValueError("joint feedback velocity limits must be finite and positive")
            self._max_delta[joint.idx_v] = speed*self._dt
        self._command_q = self._reference(initial_command_q, "initial command")
        self._reference_q = self._reference(initial_reference_q, "initial reference")
        self.last_tracking_error_m: float | None = None
        self.last_command_error_si: float | None = None
        self.last_velocity_scale: float | None = None
        self.last_tracking_scale: float | None = None
        self._unapplied_checkpoint: _FeedbackCommandCheckpoint | None = None

    @property
    def command_q(self) -> Any:
        return self._command_q

    @property
    def reference_q(self) -> Any:
        return self._reference_q

    def _command_checkpoint(self) -> _FeedbackCommandCheckpoint:
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("feedback command transaction awaits application or discard")
        checkpoint = _FeedbackCommandCheckpoint(
            self, self._reference(self._command_q, "checkpoint command"),
            self._reference(self._reference_q, "checkpoint reference"),
            (self.last_tracking_error_m, self.last_command_error_si,
             self.last_velocity_scale, self.last_tracking_scale),
        )
        self._unapplied_checkpoint = checkpoint
        return checkpoint

    def _restore_unapplied_command(self, checkpoint: _FeedbackCommandCheckpoint) -> None:
        if (not isinstance(checkpoint, _FeedbackCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("feedback checkpoint is not the current tracker transaction")
        command = self._reference(checkpoint.command_q, "checkpoint command")
        reference = self._reference(checkpoint.reference_q, "checkpoint reference")
        self._command_q, self._reference_q = command, reference
        (self.last_tracking_error_m, self.last_command_error_si,
         self.last_velocity_scale, self.last_tracking_scale) = checkpoint.metrics
        self._unapplied_checkpoint = None

    def _acknowledge_command_checkpoint(self, checkpoint: _FeedbackCommandCheckpoint) -> None:
        if (not isinstance(checkpoint, _FeedbackCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("feedback checkpoint is not the current tracker transaction")
        self._unapplied_checkpoint = None

    def _reference(self, q: Any, label: str) -> Any:
        result = self.robot.validate_configuration(q).copy()
        for name, joint in self._joints.items():
            if joint.nq == 1 and not (self.robot.model.lowerPositionLimit[joint.idx_q]
                                     <= result[joint.idx_q]
                                     <= self.robot.model.upperPositionLimit[joint.idx_q]):
                raise ValueError(f"joint feedback {label} exceeds {name!r} model limits")
        result.setflags(write=False)
        return result

    def step(
        self,
        reference_q: Any,
        actual_q: Any,
        held_positions: Mapping[str, float],
        planner: Any,
        obstacles: tuple[Any, ...],
        *,
        command_guard: Callable[[Any], str | None] | None = None,
    ) -> Any:
        """Return one checked actuator command, preserving history on rejection.

        Held coordinates are synchronized to this raw measurement in both
        references and the previous command. They contribute neither feedback
        nor feed-forward. Their geometry still participates in strict command
        validation; an illegal held target cannot receive a limit exemption.
        The measured return segment may use the planner's bounded measured-start
        policy. Every exit restores raw measured FK, including a failed check.
        """
        import numpy as np
        import pinocchio as pin

        actual = self.robot.validate_configuration(actual_q).copy()
        try:
            reference = self._reference(reference_q, "reference")
            if set(held_positions) - set(self._joints):
                raise ValueError("joint feedback holds require independent joints")
            if any(not math.isfinite(value) for value in held_positions.values()):
                raise ValueError("joint feedback held positions must be finite")
            positions = self.robot.positions(actual)
            held = {name: positions[name] for name in held_positions}

            def synchronize(q: Any) -> Any:
                result = q.copy()
                for name in held:
                    joint = self._joints[name]
                    section = slice(joint.idx_q, joint.idx_q+joint.nq)
                    result[section] = actual[section]
                return result

            previous = synchronize(self._command_q)
            previous_reference = synchronize(self._reference_q)
            reference = synchronize(reference)
            delta = (pin.difference(self.robot.model, previous_reference, reference)
                     + min(1., 4.*self._dt)*pin.difference(self.robot.model, actual, previous_reference))
            for name in held:
                delta[self._joints[name].idx_v] = 0.
            if not np.all(np.isfinite(delta)):
                raise RuntimeError("joint feedback produced a nonfinite increment")
            previous_error = pin.difference(self.robot.model, actual, previous)
            active = {name: joint for name, joint in self._joints.items() if name not in held}

            def check_tracking(error: Any, label: str) -> None:
                name = max(active, key=lambda name: abs(float(error[active[name].idx_v])), default=None)
                value = 0. if name is None else float(error[active[name].idx_v])
                self.last_command_error_si = abs(value)
                if not math.isfinite(value) or abs(value) > self._max_tracking_error:
                    raise RuntimeError(
                        f"joint feedback {label} tracking error exceeds its configured bound: "
                        f"joint={name!r}, error_si={value:.17g}, bound_si={self._max_tracking_error:.17g}")

            # An already separated command is not repaired by accepting a new
            # nominal sample. Keep the original strict tracking admission.
            check_tracking(previous_error, "previous command")
            ratio = max((abs(float(delta[joint.idx_v]))/self._max_delta[joint.idx_v]
                         for joint in self._joints.values()), default=0.)
            velocity_scale = 1./max(1., ratio)
            tracking_scale = 1.
            previous_positions = self.robot.positions(previous)
            for name, joint in active.items():
                increment = float(delta[joint.idx_v])
                if increment == 0.:
                    continue
                error = float(previous_error[joint.idx_v])
                # The admissible alpha interval contains zero because the old
                # command passed admission. Round inward to leave representable
                # room for subtraction and manifold integration, not to relax B.
                roundoff = 4.*math.ulp(max(1., abs(positions[name]), abs(previous_positions[name]),
                                          self._max_tracking_error))
                margin = max(0., self._max_tracking_error-math.copysign(1., increment)*error-roundoff)
                # Retain the same budget from the old issued endpoint as well.
                # If actual returns toward that endpoint before application,
                # scalar/short-arc states between them remain inside both bounds;
                # fresh admission still enforces the original bound on each
                # new measurement.
                increment_margin = max(0., self._max_tracking_error-roundoff)
                tracking_scale = min(tracking_scale, margin/abs(increment), increment_margin/abs(increment))
            scale = min(velocity_scale, tracking_scale)
            candidate = pin.integrate(self.robot.model, previous, delta*scale)
            # The command is the integrator state: retaining only this clipped
            # value prevents an unavailable position from accumulating windup.
            for joint in self._joints.values():
                if joint.nq == 1:
                    index = joint.idx_q
                    candidate[index] = np.clip(candidate[index], self.robot.model.lowerPositionLimit[index],
                                               self.robot.model.upperPositionLimit[index])
            tracking = pin.difference(self.robot.model, actual, candidate)
            for name in held:
                tracking[self._joints[name].idx_v] = 0.
            self.last_velocity_scale = velocity_scale
            self.last_tracking_scale = tracking_scale
            geometry_error = float(planner.geometry_deviation(actual, reference))
            self.last_tracking_error_m = geometry_error
            if not math.isfinite(geometry_error) or geometry_error < 0:
                raise RuntimeError("joint feedback received an invalid geometry tracking error")
            check_tracking(tracking, "candidate command")
            def admit(proposed: Any) -> str | None:
                check_tracking(pin.difference(self.robot.model, actual, proposed), "candidate command")
                for start, measured_start in ((previous, False), (actual, True)):
                    failed = planner.validate_segment(start, proposed, obstacles, held, measured_start=measured_start)
                    if failed is not None:
                        return f"joint feedback segment rejected: {failed}"
                if command_guard is None:
                    return None
                reason = command_guard(proposed.copy())
                if reason is not None and (not isinstance(reason, str) or not reason):
                    raise ValueError("joint feedback command guard must return None or a nonempty reason")
                return reason

            failure = admit(candidate)
            if failure is not None:
                if command_guard is None:
                    raise RuntimeError(failure)
                previous_failure = admit(previous)
                if previous_failure is not None:
                    raise RuntimeError(f"joint feedback previous command admission rejected: {previous_failure}")
                # Preserve the established drive offset, nominal reference and
                # inactive geometry. Compute feedback once; only shorten its
                # bounded active increment before committing either history.
                increment = pin.difference(self.robot.model, previous, candidate)
                for exponent in range(1, 9):
                    proposed = pin.integrate(self.robot.model, previous, increment*(2.**-exponent))
                    failure = admit(proposed)
                    if failure is None:
                        candidate = proposed
                        break
                else:
                    raise RuntimeError(f"joint feedback command admission budget exhausted: {failure}")
            candidate.setflags(write=False)
            reference.setflags(write=False)
            self._command_q, self._reference_q = candidate, reference
            return candidate
        finally:
            self.robot.update(actual)
