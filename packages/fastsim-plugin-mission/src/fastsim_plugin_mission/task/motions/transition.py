"""Bounded, capture-local joint bridges. This module never submits control."""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
from itertools import pairwise
from types import MappingProxyType

from ..unisolver.arm.types import JointPlanRequest, JointTrajectory, MotionPlanResult, PlanStatus, PosturePlan


@dataclass(frozen=True, slots=True)
class JointTransition:
    """Ordered alternative intermediate postures, in physical joint coordinates."""

    via: tuple[Mapping[str, float], ...]
    timeout_s: float = 30.0
    try_direct: bool = True

    def __post_init__(self) -> None:
        if not 1 <= len(self.via) <= 16:
            raise ValueError("transition.via requires 1..16 alternative joint maps")
        frozen = []
        for candidate in self.via:
            if not isinstance(candidate, Mapping) or not candidate:
                raise ValueError("transition via candidate requires a nonempty joint map")
            if any(type(n) is not str or not n or n != n.strip() or isinstance(v, bool)
                   or not isinstance(v, (int, float)) or not math.isfinite(v) for n, v in candidate.items()):
                raise ValueError("transition via requires exact joint names and finite SI positions")
            frozen.append(MappingProxyType({n: float(v) for n, v in candidate.items()}))
        if (isinstance(self.timeout_s, bool) or not isinstance(self.timeout_s, (int, float))
                or not math.isfinite(self.timeout_s) or not 0 < self.timeout_s <= 300):
            raise ValueError("transition.timeout_s must be finite and in (0, 300]")
        if type(self.try_direct) is not bool:
            raise ValueError("transition.try_direct must be boolean")
        object.__setattr__(self, "via", tuple(frozen))

    def to_dict(self) -> dict[str, object]:
        return {"via": [dict(candidate) for candidate in self.via],
                "timeout_s": self.timeout_s, "try_direct": self.try_direct}


def intermediate_request(
    final: JointPlanRequest, values: Mapping[str, float],
    *, to_solver: Callable[[tuple[float, ...]], tuple[float, ...]],
    physical_positions: tuple[float, ...], held_joints: frozenset[str],
) -> JointPlanRequest:
    """Resolve holds before rotating planar coordinates; never normalize winding."""
    names = final.start_state.joint_names
    if set(values) - set(names) or set(values) & held_joints:
        raise ValueError("transition via references an unknown or hold_current/configured-lock joint")
    current = dict(zip(names, physical_positions, strict=True))
    current.update(values)
    goal = replace(final.start_state, position=to_solver(tuple(current[n] for n in names)),
                   velocity=None, acceleration=None)
    # The first leg explicitly targets the complete intermediate state. Free axes
    # become targets for this leg; captured holds remain held for both legs.
    posture = PosturePlan(
        goals=(goal,), free_joints=(),
        held_joints=final.posture.held_joints if final.posture is not None else (),
        tolerance=final.posture.tolerance if final.posture is not None else 1e-5,
        max_initial_penetration=final.posture.max_initial_penetration if final.posture is not None else 0.002,
        contact_scope=final.posture.contact_scope if final.posture is not None else "robot",
    )
    return replace(final, goal_state=goal, posture=posture)


def _validate_result(request: JointPlanRequest, result: MotionPlanResult) -> None:
    """Check each edge before it can seed another solve or become control."""
    trajectory = result.trajectory
    if trajectory is None or trajectory.dt is None:
        raise ValueError("transition requires a timed successful trajectory")
    start = request.start_state
    if trajectory.joint_names != start.joint_names or trajectory.frame_id != start.frame_id:
        raise ValueError("transition solver changed the joint layout or frame")
    tolerance = request.posture.tolerance if request.posture is not None else 1e-5
    if any(abs(a - b) > tolerance for a, b in zip(trajectory.position[0], start.position, strict=True)):
        raise ValueError("transition trajectory does not start at its requested state")
    posture = request.posture
    held = () if posture is None else posture.held_joints
    for name in held:
        index = start.joint_names.index(name)
        if any(abs(row[index] - start.position[index]) > tolerance for row in trajectory.position):
            raise ValueError("transition trajectory moved a held joint")
    free = () if posture is None else posture.free_joints
    goals = (request.goal_state,) if posture is None else posture.goals
    if not any(all(abs(a - b) <= tolerance for n, a, b in zip(
        start.joint_names, trajectory.position[-1], goal.position, strict=True,
    ) if n not in free) for goal in goals):
        raise ValueError("transition trajectory missed every requested endpoint")


def retime_transition(
    trajectory: JointTrajectory, limits: Mapping[str, Mapping[str, float]], minimum_dt: float,
) -> JointTrajectory:
    """Slow a command grid to respect finite-difference derivative limits.

    Preserve positions and edges, including the intermediate dwell. Padding
    represents rest outside the commanded route, not observed controller state.
    """
    if trajectory.dt is None or not math.isfinite(minimum_dt) or minimum_dt <= 0:
        raise ValueError("transition retiming requires positive timesteps")
    if any(q not in limits or set(trajectory.joint_names) - set(limits[q])
           for q in ("velocity", "acceleration", "jerk")):
        raise ValueError("transition requires velocity, acceleration and jerk bounds for every solver joint")
    dt = max(trajectory.dt, minimum_dt)
    rows = (trajectory.position[0],) * 3 + trajectory.position + (trajectory.position[-1],) * 3
    for order, quantity in enumerate(("velocity", "acceleration", "jerk"), start=1):
        rows = tuple(tuple(b - a for a, b in zip(left, right, strict=True))
                     for left, right in pairwise(rows))
        bounds = limits[quantity]
        for index, name in enumerate(trajectory.joint_names):
            bound = bounds[name]
            if not math.isfinite(bound) or bound <= 0:
                raise ValueError("transition derivative limits must be positive and finite")
            difference = max((abs(row[index]) for row in rows), default=0.0)
            dt = max(dt, (difference / bound) ** (1.0 / order))
    ratio = trajectory.dt / dt

    def rescaled(
        rows: tuple[tuple[float, ...], ...] | None, order: int,
    ) -> tuple[tuple[float, ...], ...] | None:
        # Uniform time dilation preserves an existing returned derivative by
        # the chain rule. Missing native arrays remain missing, never estimated.
        if rows is None:
            return None
        factor = ratio ** order
        return tuple(tuple(value * factor for value in row) for row in rows)

    return replace(trajectory, dt=dt, velocity=rescaled(trajectory.velocity, 1),
                   acceleration=rescaled(trajectory.acceleration, 2),
                   jerk=rescaled(trajectory.jerk, 3))


def plan_joint_transition(
    final: JointPlanRequest, intermediates: tuple[JointPlanRequest, ...], settings: JointTransition,
    *, solve: Callable[[JointPlanRequest], MotionPlanResult], cancelled: Callable[[], bool],
    clock: Callable[[], float] = time.monotonic,
) -> MotionPlanResult:
    """Require both edges before returning the approach, in one solver context.

    No cross-capture cache, retries of effects, or shared-planner concurrency. A
    native timeout is advisory: a late result is rejected before it can execute.
    The departure is prediction only. The runtime must recapture and replan it
    after approach completion, rather than concatenate numerical trajectories.
    """
    started = clock()
    deadline = started + settings.timeout_s
    attempts: list[dict[str, object]] = []
    if len(intermediates) != len(settings.via):
        raise ValueError("transition requires one resolved request per candidate")
    if final.hold_axis is not None or final.allow_boundary_collision not in {"none", "start"}:
        raise ValueError("transition supports none/start boundary contact and no hold_axis")

    def finish(result: MotionPlanResult, selected: int | None = None) -> MotionPlanResult:
        return replace(result, planning_time_s=clock() - started, diagnostics={
            **result.diagnostics, "transition": {"selected_via": selected,
                "attempts": tuple(attempts), "elapsed_s": clock() - started,
                "timeout_s": settings.timeout_s, "authority": "prediction_only"},
        })

    def run(request: JointPlanRequest, candidate: int | None, stage: str) -> MotionPlanResult:
        if cancelled():
            return MotionPlanResult(PlanStatus.CANCELLED)
        remaining = deadline - clock()
        if remaining <= 0:
            return MotionPlanResult(PlanStatus.TIMEOUT)
        result = solve(replace(request, options=replace(
            request.options, timeout_s=min(request.options.timeout_s, remaining),
        )))
        if cancelled():
            result = MotionPlanResult(PlanStatus.CANCELLED)
        elif clock() >= deadline:
            result = MotionPlanResult(PlanStatus.TIMEOUT, diagnostics={"reason": "transition_budget_exhausted"})
        attempts.append({"candidate": candidate, "stage": stage, "status": result.status.value})
        if result.success:
            _validate_result(request, result)
        return result

    saw_timeout = False
    if settings.try_direct:
        direct = run(final, None, "direct")
        if direct.status not in {PlanStatus.INFEASIBLE, PlanStatus.TIMEOUT}:
            return finish(direct)
        saw_timeout = direct.status is PlanStatus.TIMEOUT
    for index, intermediate in enumerate(intermediates):
        if intermediate.start_state != final.start_state:
            raise ValueError("transition candidates must share the captured start")
        first = run(intermediate, index, "approach")
        if first.status in {PlanStatus.ERROR, PlanStatus.CANCELLED}:
            return finish(first)
        if not first.success:
            saw_timeout |= first.status is PlanStatus.TIMEOUT
            continue
        assert first.trajectory is not None
        endpoint = replace(final.start_state, position=first.trajectory.position[-1],
                           velocity=None, acceleration=None)
        # Start-contact permission belongs only to the physical initial boundary.
        onward = replace(final, start_state=endpoint, allow_boundary_collision="none")
        second = run(onward, index, "departure")
        if second.status in {PlanStatus.ERROR, PlanStatus.CANCELLED}:
            return finish(second)
        if not second.success:
            saw_timeout |= second.status is PlanStatus.TIMEOUT
            continue
        assert second.trajectory is not None
        return finish(first, index)
    return finish(MotionPlanResult(PlanStatus.TIMEOUT if saw_timeout else PlanStatus.INFEASIBLE))
