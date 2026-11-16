"""Plan and time a complete short QP exit before permitting physical playback."""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass
from typing import Any

from .bounded_frame_plan import BoundedFramePlanner, FramePlanResult
from .contact_exit_config import MAX_EXIT_DISTANCE_M
from .contact_exit_geometry import ContactExitGeometry
from .contact_exit_guard import UnilateralContactGuard
from .timed_joint_path import TimedJointPath


@dataclass(frozen=True)
class ContactExitPlan:
    rollout: FramePlanResult
    timed: TimedJointPath
    geometry: ContactExitGeometry
    target: Any
    ee: str


def build_contact_exit_plan(
    robot: Any, numerical: Any, config: Any, start_q: Any, ee: str, target: Any,
    obstacles: tuple[Any, ...], contact_obstacle_names: tuple[str, ...], contact_frames: tuple[str, ...],
    held_positions: Mapping[str, float], limits: Mapping[str, Mapping[str, float]], *,
    max_duration_s: float = 300.,
    contact_bindings: tuple[tuple[str, tuple[str, ...]], ...] | None = None,
    measured_guard: UnilateralContactGuard | None = None,
) -> ContactExitPlan:
    """Frozen-world sampled validation is necessary; fresh measured checks remain required.

    A failure prefix is never time-parameterized. Timing preserves the certified
    polyline and is independently checked again, including its subdivisions.
    Neither planned clearance nor exhausting the reference proves physical exit.
    """
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp.model import valid_pose

    start = robot.validate_configuration(start_q).copy()
    if ee not in robot.tool_frames or not valid_pose(target):
        raise ValueError('contact exit target requires a declared tool and finite rigid pose')
    robot.update(start)
    source = robot.pose(ee).copy()
    displacement = target.translation-source.translation
    distance = float(np.linalg.norm(displacement))
    rotation = float(np.linalg.norm(pin.log3(source.rotation.T@target.rotation)))
    if not 0. < distance <= MAX_EXIT_DISTANCE_M or rotation > config.alignment_tolerance_rad:
        raise ValueError('contact exit requires a nonzero translation of at most 100 mm with preserved orientation')
    geometry = ContactExitGeometry(robot, obstacles, contact_obstacle_names, contact_frames, config,
                                   contact_bindings=contact_bindings)
    def start_guard() -> UnilateralContactGuard:
        if measured_guard is None:
            return geometry.start_guard(start)
        guard = measured_guard.fork()
        sample = geometry._sample(start)
        guard._rebind_equivalent_inventory(sample)
        guard.validate(sample)
        return guard

    guard = start_guard()
    planner = BoundedFramePlanner(robot, numerical, config)
    segments = max(1, math.ceil(distance/.002))
    goals = tuple({ee: pin.SE3(target.rotation.copy(), source.translation+displacement*(i/segments))}
                  for i in range(1, segments+1))

    def check(q: Any) -> str | None:
        try:
            guard.validate(geometry._sample(q))
        except ValueError as error:
            return 'contact_exit:'+str(error)
        return None

    try:
        rollout = planner.plan(start, goals, obstacles, held_positions, state_guard=check)
        if not rollout.success:
            raise ValueError('contact exit QP path rejected: '+rollout.status)
        if not guard.all_contacts_clear:
            raise ValueError('contact exit planned endpoint did not clear every declared contact')
        timed = TimedJointPath(robot, rollout, limits, config, max_duration_s=max_duration_s)
        # Resting at retained corners changes time, never joint-path geometry.
        # Check the actual playback samples too, with fresh ordered history.
        timed_guard = start_guard()
        previous = start
        sample_count = 0
        for q in timed.configurations:
            delta = pin.difference(robot.model, previous, q)
            subdivisions = max(1, math.ceil(float(np.max(np.abs(delta), initial=0.))/.01))
            sample_count += subdivisions
            if sample_count > planner.max_collision_samples:
                raise ValueError('contact exit timed collision sample budget exhausted')
            failed = planner.validate_segment(previous, q, obstacles, held_positions)
            if failed:
                raise ValueError('contact exit timed trajectory rejected: '+failed)
            for i in range(1, subdivisions+1):
                timed_guard.validate(geometry._sample(pin.integrate(robot.model, previous, delta*(i/subdivisions))))
            previous = q
        if not timed_guard.all_contacts_clear:
            raise ValueError('contact exit timed endpoint did not clear every declared contact')
        return ContactExitPlan(rollout, timed, geometry, target.copy(), ee)
    finally:
        robot.update(start)
