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
from types import MappingProxyType
from typing import Any


@dataclass(frozen=True, slots=True)
class _FeedbackCommandCheckpoint:
    owner: Any
    command_q: Any
    reference_q: Any
    consumed_reference_q: Any
    reference_remainder_enabled: bool
    metrics: tuple[float | None, float | None, float | None, float | None]


@dataclass(frozen=True, slots=True)
class _FeedbackWindowProposal:
    owner: Any
    checkpoint: _FeedbackCommandCheckpoint
    command_q: Any
    reference_q: Any
    consumed_reference_q: Any
    metrics: tuple[float | None, float | None, float | None, float | None]


class _FeedbackAdmissionBudgetExhausted(RuntimeError):
    """The unchanged full, previous and eight shortened checks all finished."""

    def __init__(self, reason: str) -> None:
        self.reason = reason
        self.admission_attempts = 10
        super().__init__(f"joint feedback command admission budget exhausted: {reason}")


class FeedbackJointTracker:
    """Track a nominal joint path without discarding the previous drive offset.

    The caller supplies a successful path's initial configuration separately
    from the previous actuator command, then calls ``step`` at most once per
    fresh control capture. Integration uses ``config.dt`` rather than catching
    up after planning pauses. Feedback uses the existing QP's 4/s position
    bandwidth, with a per-step gain capped at one. A single scale enforces all
    active joint velocity, command-to-measurement and command-increment bounds.
    Certified entry first projects each scalar axis onto its available limit
    room and consumes only that axis's projected feed-forward. Other stages
    retain their existing scalar command clipping. A shortened command retains the requested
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
        self._consumed_reference_q = self._reference_q
        self._reference_remainder_enabled = False
        self._geometry_proposal_limit: float | None = None
        self.last_tracking_error_m: float | None = None
        self.last_command_error_si: float | None = None
        self.last_velocity_scale: float | None = None
        self.last_tracking_scale: float | None = None
        self._unapplied_checkpoint: _FeedbackCommandCheckpoint | None = None
        self._window_proposal: _FeedbackWindowProposal | None = None
        self._window_poisoned = False
        self._owned_joint_ids: tuple[str, ...] | None = None
        self._owned_captured_hold_positions: Mapping[str, float] = MappingProxyType({})
        self._owned_hold_canonicalizer: Callable[[Mapping[str, float]], dict[str, float]] | None = None
        self._commands_started = False

    def _bind_owned_captured_holds(
        self, *, owned_joint_ids: tuple[str, ...], captured_hold_positions: Mapping[str, float],
        canonicalize_positions: Callable[[Mapping[str, float]], dict[str, float]] | None = None,
    ) -> None:
        """Retain a physical owner's immutable holds before the first proposal."""
        if self._owned_joint_ids is not None or self._commands_started or self._unapplied_checkpoint is not None:
            raise RuntimeError("feedback owned captured holds require one idle initial binding")
        if (type(owned_joint_ids) is not tuple or not owned_joint_ids
                or len(set(owned_joint_ids)) != len(owned_joint_ids)
                or any(type(name) is not str or name not in self._joints for name in owned_joint_ids)
                or set(captured_hold_positions)-self._joints.keys()
                or any(isinstance(value, bool) or not isinstance(value, (float, int))
                       or not math.isfinite(value) for value in captured_hold_positions.values())
                or (canonicalize_positions is not None and not callable(canonicalize_positions))):
            raise ValueError("feedback captured holds require exact owned joints and finite capture values")
        selected = {name: value for name, value in captured_hold_positions.items() if name in owned_joint_ids}
        for name, value in selected.items():
            joint = self._joints[name]
            if joint.nq == 1 and not (self.robot.model.lowerPositionLimit[joint.idx_q]
                                     <= value <= self.robot.model.upperPositionLimit[joint.idx_q]):
                raise ValueError(f"feedback captured hold exceeds {name!r} model limits")
        self._owned_joint_ids = owned_joint_ids
        self._owned_captured_hold_positions = MappingProxyType(selected)
        self._owned_hold_canonicalizer = canonicalize_positions

    @property
    def command_q(self) -> Any:
        return self._command_q

    @property
    def reference_q(self) -> Any:
        return self._reference_q

    def _enable_reference_remainder(self) -> None:
        """Retain unconsumed feed-forward for the certified entry owner."""
        if self._reference_remainder_enabled:
            return
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("cannot enable reference remainder during a feedback transaction")
        self._consumed_reference_q = self._reference(self._reference_q, "consumed reference")
        self._reference_remainder_enabled = True

    def _enable_geometry_proposal(self, maximum_m: float) -> None:
        """Size entry proposals without replacing their complete admission."""
        maximum = float(maximum_m)
        if not math.isfinite(maximum) or maximum <= 0.:
            raise ValueError("joint feedback geometry proposal requires a positive finite limit")
        if not self._reference_remainder_enabled or self._unapplied_checkpoint is not None:
            raise RuntimeError("geometry proposal requires an enabled, idle reference remainder")
        if self._geometry_proposal_limit is not None and self._geometry_proposal_limit != maximum:
            raise RuntimeError("joint feedback geometry proposal limit is already fixed")
        self._geometry_proposal_limit = maximum

    def _command_checkpoint(self) -> _FeedbackCommandCheckpoint:
        if self._window_poisoned:
            raise RuntimeError("reference window application is unknown; this tracker cannot continue")
        if self._unapplied_checkpoint is not None:
            raise RuntimeError("feedback command transaction awaits application or discard")
        checkpoint = _FeedbackCommandCheckpoint(
            self, self._reference(self._command_q, "checkpoint command"),
            self._reference(self._reference_q, "checkpoint reference"),
            self._reference(self._consumed_reference_q, "checkpoint consumed reference"),
            self._reference_remainder_enabled,
            (self.last_tracking_error_m, self.last_command_error_si,
             self.last_velocity_scale, self.last_tracking_scale),
        )
        self._unapplied_checkpoint = checkpoint
        return checkpoint

    def _restore_unapplied_command(self, checkpoint: _FeedbackCommandCheckpoint) -> None:
        if self._window_proposal is not None:
            raise RuntimeError("staged reference window requires its window owner restoration")
        if (not isinstance(checkpoint, _FeedbackCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("feedback checkpoint is not the current tracker transaction")
        command = self._reference(checkpoint.command_q, "checkpoint command")
        reference = self._reference(checkpoint.reference_q, "checkpoint reference")
        consumed = self._reference(checkpoint.consumed_reference_q, "checkpoint consumed reference")
        self._command_q, self._reference_q = command, reference
        self._consumed_reference_q = consumed
        self._reference_remainder_enabled = checkpoint.reference_remainder_enabled
        (self.last_tracking_error_m, self.last_command_error_si,
         self.last_velocity_scale, self.last_tracking_scale) = checkpoint.metrics
        self._unapplied_checkpoint = None

    def _acknowledge_command_checkpoint(self, checkpoint: _FeedbackCommandCheckpoint) -> None:
        if self._window_proposal is not None:
            raise RuntimeError("staged reference window requires its window owner acknowledgment")
        if (not isinstance(checkpoint, _FeedbackCommandCheckpoint) or checkpoint.owner is not self
                or self._unapplied_checkpoint is not checkpoint):
            raise ValueError("feedback checkpoint is not the current tracker transaction")
        self._unapplied_checkpoint = None

    def _stage_reference_window(self, checkpoint: _FeedbackCommandCheckpoint) -> _FeedbackWindowProposal:
        """Retain a checked proposal without consuming its unapplied feedback."""
        if self._unapplied_checkpoint is not checkpoint or self._window_proposal is not None:
            raise ValueError("reference window requires the current feedback transaction")
        proposal = _FeedbackWindowProposal(
            self, checkpoint, self._command_q, self._reference_q, self._consumed_reference_q,
            (self.last_tracking_error_m, self.last_command_error_si,
             self.last_velocity_scale, self.last_tracking_scale),
        )
        self._command_q, self._reference_q = checkpoint.command_q, checkpoint.reference_q
        self._consumed_reference_q = checkpoint.consumed_reference_q
        (self.last_tracking_error_m, self.last_command_error_si,
         self.last_velocity_scale, self.last_tracking_scale) = checkpoint.metrics
        self._window_proposal = proposal
        return proposal

    def _commit_reference_window(self, proposal: _FeedbackWindowProposal) -> None:
        self._validate_reference_window(proposal)
        self._window_proposal = None
        self._acknowledge_command_checkpoint(proposal.checkpoint)
        self._command_q, self._reference_q = proposal.command_q, proposal.reference_q
        self._consumed_reference_q = proposal.consumed_reference_q
        (self.last_tracking_error_m, self.last_command_error_si,
         self.last_velocity_scale, self.last_tracking_scale) = proposal.metrics

    def _restore_reference_window(self, proposal: _FeedbackWindowProposal) -> None:
        self._validate_reference_window(proposal)
        self._window_proposal = None
        self._restore_unapplied_command(proposal.checkpoint)

    def _validate_reference_window(self, proposal: _FeedbackWindowProposal) -> None:
        if (not isinstance(proposal, _FeedbackWindowProposal) or proposal.owner is not self
                or self._window_proposal is not proposal or self._unapplied_checkpoint is not proposal.checkpoint):
            raise ValueError("reference window is not this tracker's pending proposal")

    def _invalidate_reference_window(self, proposal: _FeedbackWindowProposal) -> None:
        """Unknown/partial application ends this owner without fabricating rollback."""
        self._validate_reference_window(proposal)
        self._window_poisoned = True
        self._window_proposal = None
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
        return self._step(reference_q, actual_q, held_positions, planner, obstacles, command_guard=command_guard)

    def _step(
        self, reference_q: Any, actual_q: Any, held_positions: Mapping[str, float], planner: Any,
        obstacles: tuple[Any, ...], *, command_guard: Callable[[Any], str | None] | None = None,
        _segment_check: Any = None,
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
        self._commands_started = True
        try:
            if self._window_poisoned:
                raise RuntimeError("reference window application is unknown; this tracker cannot continue")
            if self._window_proposal is not None:
                raise RuntimeError("reference window awaits its actual application result")
            reference = self._reference(reference_q, "reference")
            if set(held_positions) - set(self._joints):
                raise ValueError("joint feedback holds require independent joints")
            if any(not math.isfinite(value) for value in held_positions.values()):
                raise ValueError("joint feedback held positions must be finite")
            positions = self.robot.positions(actual)
            owned_holds = self._owned_captured_hold_positions

            def canonicalize(q: Any) -> Any:
                if not owned_holds:
                    return q
                values = self.robot.positions(q)
                if self._owned_hold_canonicalizer is None:
                    values.update(owned_holds)
                else:
                    values = self._owned_hold_canonicalizer(values)
                return self.robot.configuration(values)

            canonical_positions = self.robot.positions(canonicalize(actual))
            held_names = (set(held_positions) if self._owned_joint_ids is None else
                          set(held_positions) | (self._joints.keys()-set(self._owned_joint_ids)))
            held = {name: canonical_positions[name] if name in owned_holds else positions[name]
                    for name in held_names}
            if set(owned_holds)-held.keys():
                raise ValueError("feedback proposal lost an owned captured hold")

            def synchronize(q: Any) -> Any:
                result = q.copy()
                for name in held:
                    if name in owned_holds:
                        continue
                    joint = self._joints[name]
                    section = slice(joint.idx_q, joint.idx_q+joint.nq)
                    result[section] = actual[section]
                return result

            previous = synchronize(self._command_q)
            previous_reference = canonicalize(synchronize(
                self._consumed_reference_q if self._reference_remainder_enabled else self._reference_q,
            ))
            reference = canonicalize(synchronize(reference))
            feed_forward = pin.difference(self.robot.model, previous_reference, reference)
            delta = (feed_forward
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
            if self._reference_remainder_enabled:
                # An outward saturated axis cannot wind up or stop the other
                # active axes. Apply its available fraction to both terms so
                # the consumed reference records only admitted feed-forward.
                projection = np.ones(self.robot.model.nv)
                for joint in active.values():
                    if joint.nq != 1:
                        continue
                    index = joint.idx_q
                    lower, upper = (float(self.robot.model.lowerPositionLimit[index]),
                                    float(self.robot.model.upperPositionLimit[index]))
                    measured = float(actual[index])
                    # Unconsumed outward reference must not pin a legal drive
                    # at its bound while the measurement remains outside it.
                    # Recovery is feedback only; keep that feed-forward debt.
                    if math.isfinite(lower) and measured < lower:
                        delta[joint.idx_v] = lower-measured
                        feed_forward[joint.idx_v] = 0.
                    elif math.isfinite(upper) and measured > upper:
                        delta[joint.idx_v] = upper-measured
                        feed_forward[joint.idx_v] = 0.
                    increment = float(delta[joint.idx_v])
                    if increment == 0.:
                        continue
                    bound = float(self.robot.model.upperPositionLimit[index] if increment > 0.
                                  else self.robot.model.lowerPositionLimit[index])
                    if math.isfinite(bound):
                        margin = math.copysign(1., increment)*(bound-float(previous[index]))
                        roundoff = 4.*math.ulp(max(1., abs(bound), abs(float(previous[index]))))
                        projection[joint.idx_v] = min(1., max(0., margin-roundoff)/abs(increment))
                delta *= projection
                feed_forward *= projection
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
            candidate = canonicalize(pin.integrate(self.robot.model, previous, delta*scale))
            # The command is the integrator state: retaining only this clipped
            # value prevents an unavailable position from accumulating windup.
            def clip_scalar(proposed: Any) -> None:
                for name, joint in self._joints.items():
                    if joint.nq == 1:
                        index = joint.idx_q
                        clipped = np.clip(proposed[index], self.robot.model.lowerPositionLimit[index],
                                          self.robot.model.upperPositionLimit[index])
                        if self._reference_remainder_enabled:
                            if name in held:
                                continue
                            roundoff = 4.*math.ulp(max(1., abs(float(proposed[index])), abs(float(clipped))))
                            if abs(float(proposed[index])-float(clipped)) > roundoff:
                                raise RuntimeError("joint feedback common position scale exceeded model limits")
                        proposed[index] = clipped

            clip_scalar(candidate)

            def check_common_increment(proposed: Any, fraction: float) -> None:
                if not self._reference_remainder_enabled:
                    return
                observed = pin.difference(self.robot.model, previous, proposed)
                for name, joint in active.items():
                    expected = float(delta[joint.idx_v])*fraction
                    value = float(observed[joint.idx_v])
                    roundoff = 4.*math.ulp(max(1., abs(positions[name]), abs(previous_positions[name]),
                                              abs(expected), abs(value)))
                    if not math.isfinite(value) or abs(value-expected) > roundoff:
                        raise RuntimeError("joint feedback common increment changed direction on its manifold")

            # A continuous joint must retain the same local tangent after
            # integration; otherwise halving its short arc cannot account for
            # the original feed-forward consumption.
            check_common_increment(candidate, scale)
            if self._geometry_proposal_limit is not None:
                for iteration in range(2):
                    deviation = float(planner.geometry_deviation(previous, candidate))
                    if not math.isfinite(deviation) or deviation < 0.:
                        raise RuntimeError("joint feedback received an invalid geometry proposal deviation")
                    if deviation <= self._geometry_proposal_limit:
                        break
                    ratio = self._geometry_proposal_limit/deviation
                    # The second measured correction leaves room for curved
                    # FK, but neither ratio certifies a collision or step bound.
                    if iteration == 1:
                        ratio *= ratio
                    scale *= math.nextafter(ratio, 0.)
                    candidate = canonicalize(pin.integrate(self.robot.model, previous, delta*scale))
                    clip_scalar(candidate)
                    check_common_increment(candidate, scale)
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
                increment = pin.difference(self.robot.model, previous, proposed)
                if any(abs(float(increment[self._joints[name].idx_v]))
                       > self._max_delta[self._joints[name].idx_v]+1e-12 for name in owned_holds):
                    return "joint feedback owned hold velocity limit"
                for start, measured_start in ((previous, False), (actual, True)):
                    failed = (planner.validate_segment if _segment_check is None else _segment_check)(
                        start, proposed, obstacles, held, measured_start=measured_start)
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
                    proposed = canonicalize(pin.integrate(self.robot.model, previous, increment*(2.**-exponent)))
                    check_common_increment(proposed, scale*(2.**-exponent))
                    failure = admit(proposed)
                    if failure is None:
                        candidate = proposed
                        scale *= 2.**-exponent
                        break
                else:
                    assert failure is not None
                    raise _FeedbackAdmissionBudgetExhausted(failure)
            consumed = (self._reference(pin.integrate(self.robot.model, previous_reference, feed_forward*scale),
                                        "consumed reference") if self._reference_remainder_enabled else reference)
            consumed = self._reference(canonicalize(consumed), "consumed reference")
            candidate.setflags(write=False)
            reference.setflags(write=False)
            self._command_q, self._reference_q = candidate, reference
            self._consumed_reference_q = consumed
            return candidate
        finally:
            self.robot.update(actual)


_BASIC_FEEDBACK_FUNCTIONS = (FeedbackJointTracker.step, FeedbackJointTracker._step)
