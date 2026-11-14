"""Measured-state playback separates observed contact history from future proposals."""
from __future__ import annotations

import math
from collections.abc import Mapping
from typing import Any

from .bounded_frame_plan import BoundedFramePlanner
from .contact_exit_guard import UnilateralContactGuard
from .contact_exit_plan import ContactExitPlan


class ContactExitPlayback:
    def __init__(self, plan: ContactExitPlan, config: Any, held_positions: Mapping[str, float]) -> None:
        self.plan, self.config, self.held = plan, config, dict(held_positions)
        self.robot = plan.timed.robot
        self.planner = BoundedFramePlanner(self.robot, None, config)
        self.measured_guard = plan.geometry.start_guard(plan.timed.configurations[0])
        self._measured_started = False
        self._pending: Any = None
        self._final_wait_since: float | None = None
        self.position_error_m: float | None = None
        self.rotation_error_rad: float | None = None

    def _segment(self, start: Any, end: Any, obstacles: tuple[Any, ...], held: Mapping[str, float], *,
                 measured_start: bool = False) -> str | None:
        import numpy as np
        import pinocchio as pin

        failed = self.planner.validate_segment(start, end, obstacles, held, measured_start=measured_start)
        if failed:
            return failed
        branch = (self.measured_guard.fork() if measured_start else
                  self.measured_guard._reference_branch(self.plan.geometry.distances(start, obstacles)))
        delta = pin.difference(self.robot.model, start, end)
        subdivisions = max(1, math.ceil(float(np.max(np.abs(delta), initial=0.))/.01))
        if subdivisions+1 > self.planner.max_collision_samples:
            return 'contact_exit_collision_sample_budget'
        try:
            for sample in range(subdivisions+1):
                q = pin.integrate(self.robot.model, start, delta*(sample/subdivisions))
                branch.validate(self.plan.geometry.distances(q, obstacles))
            return None
        finally:
            self.robot.update(start)

    def propose(self, state: Any) -> Any | None:
        """None means measured completion; a q is an unacknowledged future reference."""
        import numpy as np
        import pinocchio as pin

        if self._pending is not None:
            raise RuntimeError('contact exit reference still awaits physical acknowledgement')
        actual = self.robot.validate_configuration(state.q).copy()
        distances = self.plan.geometry.distances(actual, state.obstacles)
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

    def discard_unapplied(self) -> None:
        """Caller must have proved that the Host applied zero frames."""
        if self._pending is None:
            raise RuntimeError('contact exit has no unapplied reference to discard')
        self.plan.timed._restore_unapplied_command(self._pending)
        self._pending = None
