"""Retain measured and acknowledged finite-difference entry evidence across replans.

These sampled checks supplement full path timing and both geometric entry
segments. They are not a continuous physical derivative certificate. Unknown
entry derivatives reject a replacement instead of assuming a resting robot.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Any


class ContactExitEntryHistory:
    def __init__(self, robot: Any, dt: float, limits: Any, held: Any) -> None:
        self.robot, self.dt, self.limits = robot, dt, limits
        self.names = tuple(name for name in robot.independent if name not in held)
        self.indices = [robot.model.joints[robot.model.getJointId(name)].idx_v for name in self.names]
        self.measured: deque[Any] = deque(maxlen=4)
        self.reference_q: Any = None
        self.velocity: Any = None
        self.acceleration: Any = None

    def _difference(self, start: Any, end: Any) -> Any:
        import numpy as np
        import pinocchio as pin

        result = pin.difference(self.robot.model, start, end)[self.indices]
        if not np.isfinite(result).all():
            raise ValueError('contact exit entry has nonfinite joint differences')
        return result

    def observe(self, q: Any, timestamp: float) -> None:
        if not math.isfinite(timestamp) or (self.measured and timestamp < self.measured[-1][0]):
            raise ValueError('contact exit entry measured timestamps must be finite and ordered')
        if self.measured and timestamp == self.measured[-1][0]:
            if any(abs(self._difference(self.measured[-1][1], q)) > 1e-12):
                raise ValueError('contact exit entry changed at a repeated timestamp')
            return
        self.measured.append((timestamp, self.robot.validate_configuration(q).copy()))

    def acknowledge(self, start: Any, end: Any) -> None:
        velocity = self._difference(start, end)/self.dt
        self.acceleration = None if self.velocity is None else (velocity-self.velocity)/self.dt
        self.velocity, self.reference_q = velocity, end.copy()

    def _check(self, kind: str, values: Any) -> None:
        import numpy as np

        maxima = np.asarray([self.limits[kind][name] for name in self.names])
        if (not np.isfinite(values).all() or not np.isfinite(maxima).all()
                or np.any(maxima <= 0.) or np.any(np.abs(values) > maxima+1e-10)):
            raise ValueError(f'contact exit replan entry exceeds its admitted {kind}')

    def validate(self, timed: Any) -> None:
        if self.acceleration is None or len(self.measured) != 4:
            raise ValueError('contact exit replan lacks measured/acknowledged entry derivative history')
        # Unequally spaced observed captures: derivatives of adjacent secants.
        times = [row[0] for row in self.measured]
        velocity = [self._difference(a[1], b[1])/(b[0]-a[0])
                    for a, b in zip(self.measured, list(self.measured)[1:], strict=False)]
        acceleration = [(velocity[i+1]-velocity[i])/((times[i+2]-times[i])/2.) for i in range(2)]
        jerk = (acceleration[1]-acceleration[0])/((times[3]-times[0])/3.)
        self._check('velocity', velocity[-1])
        self._check('acceleration', acceleration[-1])
        self._check('jerk', jerk)
        for start, prior_v, prior_a in ((self.reference_q, self.velocity, self.acceleration),
                                        (self.measured[-1][1], velocity[-1], acceleration[-1])):
            previous = start
            # Check all three boundary-crossing discrete derivative windows.
            for q in timed.configurations[1:4]:
                v = self._difference(previous, q)/self.dt
                a = (v-prior_v)/self.dt
                self._check('velocity', v)
                self._check('acceleration', a)
                self._check('jerk', (a-prior_a)/self.dt)
                previous, prior_v, prior_a = q, v, a
