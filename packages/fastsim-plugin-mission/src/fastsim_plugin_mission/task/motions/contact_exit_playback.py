"""Measured-state playback separates observed contact history from future proposals."""
from __future__ import annotations

from collections.abc import Mapping
from typing import Any

from .bounded_frame_plan import BoundedFramePlanner
from .contact_exit_guard import ContactSeparationRegression, UnilateralContactGuard
from .contact_exit_plan import ContactExitPlan


class MeasuredReplanRequired(RuntimeError):
    """Measured history passed, but its unsent future segment regressed."""


class ContactExitPlayback:
    def __init__(self, plan: ContactExitPlan, config: Any, held_positions: Mapping[str, float], *,
                 allow_measured_replan: bool = False) -> None:
        self.plan, self.config, self.held = plan, config, dict(held_positions)
        self.robot = plan.timed.robot
        self.planner = BoundedFramePlanner(self.robot, None, config)
        self.measured_guard = plan.geometry.start_guard(plan.timed.configurations[0])
        self._measured_started = False
        self._pending: Any = None
        self._final_wait_since: float | None = None
        self.position_error_m: float | None = None
        self.rotation_error_rad: float | None = None
        self.acknowledged_commands = 0
        self.allow_measured_replan = allow_measured_replan

    def _segment(self, start: Any, end: Any, obstacles: tuple[Any, ...], held: Mapping[str, float], *,
                 measured_start: bool = False) -> str | None:
        branch = (self.measured_guard.fork() if measured_start else
                  self.measured_guard._reference_branch(self.plan.geometry._sample(start, obstacles)))

        def collision(q: Any, current: tuple[Any, ...], bounds: dict[int, Any]) -> str | None:
            # This computes the complete current scene/self inventory at every
            # original segment sample. Only the duplicate generic geometry pass
            # is replaced; the planner retains its limits, holds and raw FK.
            try:
                branch.validate(self.plan.geometry._sample(q, current))
            except ContactSeparationRegression as error:
                if measured_start and self.allow_measured_replan and self.acknowledged_commands:
                    raise MeasuredReplanRequired(str(error)) from error
                raise
            return None

        return self.planner._validate_segment(
            start, end, obstacles, held, measured_start=measured_start, _collision_check=collision,
        )

    def propose(self, state: Any) -> Any | None:
        """None means measured completion; a q is an unacknowledged future reference."""
        import numpy as np
        import pinocchio as pin

        if self._pending is not None:
            raise RuntimeError('contact exit reference still awaits physical acknowledgement')
        actual = self.robot.validate_configuration(state.q).copy()
        distances = self.plan.geometry._sample(actual, state.obstacles)
        if not self._measured_started:
            # Planning checked a frozen world before any control submission.
            # Start measured history at the fresh execution capture, retaining
            # the same penetration ceiling and complete collision inventory.
            self.measured_guard = UnilateralContactGuard(
                distances, self.plan.geometry.contacts,
                minimum_clearance_m=self.plan.geometry.clearance,
            )
            self._measured_started = True
        else:
            self.measured_guard.validate(distances)
        checkpoint = self.plan.timed._command_checkpoint()
        try:
            candidate = self.plan.timed._advance(
                actual, state.obstacles, self.held, self.planner, state.sim_time_s,
                _segment_check=self._segment,
            )
            self.robot.update(actual)
            measured = self.robot.pose(self.plan.ee)
            self.position_error_m = float(np.linalg.norm(measured.translation-self.plan.target.translation))
            self.rotation_error_rad = float(np.linalg.norm(pin.log3(measured.rotation.T@self.plan.target.rotation)))
            reached = (self.position_error_m <= self.config.alignment_tolerance_m
                       and self.rotation_error_rad <= self.config.alignment_tolerance_rad)
            if self.plan.timed.complete and self.measured_guard.all_contacts_clear and reached:
                self.plan.timed._discard_command_checkpoint(checkpoint)
                return None
            if self.plan.timed.complete:
                if self._final_wait_since is None:
                    self._final_wait_since = state.sim_time_s
                elif state.sim_time_s-self._final_wait_since >= max(5.,100*self.config.dt):
                    raise RuntimeError('contact exit measured target or separation did not complete')
            self._pending = checkpoint
            return candidate.copy()
        except BaseException:
            self.plan.timed._restore_unapplied_command(checkpoint)
            raise
        finally:
            self.robot.update(actual)

    def acknowledge(self) -> None:
        if self._pending is None:
            raise RuntimeError('contact exit has no proposed reference to acknowledge')
        self.plan.timed._acknowledge_command_checkpoint(self._pending)
        self._pending = None
        self.acknowledged_commands += 1

    def replace_measured_plan(self, plan: ContactExitPlan) -> None:
        """Install only a fully validated replacement, retaining physical history."""
        import numpy as np

        if self._pending is not None or self.acknowledged_commands == 0:
            raise RuntimeError('contact exit replan requires complete prior acknowledgements')
        if (plan.timed.robot is not self.robot or plan.ee != self.plan.ee
                or not np.array_equal(plan.target.homogeneous, self.plan.target.homogeneous)
                or plan.geometry.contacts != self.plan.geometry.contacts):
            raise ValueError('contact exit replan changed robot, target or contact identities')
        # Validates the full inventory against the original measured history.
        # Planning may retire contacts in its own forks, never in this history.
        sample = plan.geometry._sample(plan.timed.configurations[0])
        branch = self.measured_guard.fork()
        branch._rebind_equivalent_inventory(sample)
        branch.validate(sample)
        self.measured_guard._rebind_equivalent_inventory(sample)
        self.plan = plan
        self._final_wait_since = None

    def discard_unapplied(self) -> None:
        """Caller must have proved that the Host applied zero frames."""
        if self._pending is None:
            raise RuntimeError('contact exit has no unapplied reference to discard')
        self.plan.timed._restore_unapplied_command(self._pending)
        self._pending = None
