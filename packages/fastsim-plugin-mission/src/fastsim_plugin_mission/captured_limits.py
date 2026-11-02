"""Project public physical target limits into a Lula motion configuration."""
import math
from collections.abc import Mapping
from dataclasses import replace

from fastsim.plugins.easy import PluginTargetView

from .task.unisolver.arm.types import JointTrajectory
from .task.unisolver.core.motion import MotionConfiguration


def admit_lula_start_recovery(
    trajectory: JointTrajectory, target: PluginTargetView, *, solver_dt: float,
    physics_hz: float | None, rate_policy: str | None,
) -> JointTrajectory:
    """Keep the exact physical start and require legal commands from the next tick."""
    if (rate_policy != "exact" or trajectory.dt is None or physics_hz is None or not math.isfinite(physics_hz)
            or physics_hz <= 0 or not math.isfinite(solver_dt)
            or not math.isclose(solver_dt * physics_hz, 1., rel_tol=0., abs_tol=1e-12)
            or not math.isclose(trajectory.dt * physics_hz, 1., rel_tol=0., abs_tol=1e-12)):
        raise ValueError("captured start recovery requires one exact physics tick per command")
    if trajectory.joint_names != target.joint_ids or len(trajectory.position) < 2:
        raise ValueError("captured start recovery differs from the physical target")
    if any(abs(q - observed) > 1e-5 for q, observed in
           zip(trajectory.position[0], target.positions, strict=True)):
        raise ValueError("captured start recovery differs from the actual start")
    for index, row in enumerate((target.positions, *trajectory.position[1:])):
        for value, unit, lower, upper in zip(row, target.position_units, target.lower_limits,
                                             target.upper_limits, strict=True):
            if unit not in {"rad", "m"} or not math.isfinite(value):
                raise ValueError("captured start recovery requires finite SI coordinates")
            if lower is not None:
                assert upper is not None
                tolerance = 1e-5 if index == 0 else 0.
                if not lower - tolerance <= value <= upper + tolerance:
                    raise ValueError("captured start recovery exceeds physical command bounds")
    # The first command is the measured state, never a projected/clipped state.
    return replace(trajectory, position=(target.positions, *trajectory.position[1:]))


def captured_lula_limits(
    motion: MotionConfiguration, target: PluginTargetView,
    model_units: Mapping[str, str], carrier: tuple[str, ...],
    *, translation_anchor: tuple[float, float, float] | None = None,
) -> MotionConfiguration:
    """Use physical limits directly on shared SI axes and validate held carriers.

    A rebased planar carrier rotates x/y bounds into coupled inequalities. Lula
    supports either a held rebased carrier or a translation-only XY origin.
    The latter retains physical axis directions and captured yaw modulo whole turns, allowing exact
    interval intersections without a rotated-box approximation.
    """
    if translation_anchor is not None and (
        len(carrier) != 3 or len(translation_anchor) != 3
        or any(not math.isfinite(v) for v in translation_anchor)
        or abs(math.remainder(translation_anchor[2], math.tau)) > 1e-12
        or any(n in motion.held_positions for n in carrier[:2])
        or carrier[2] not in motion.held_positions
        or not set(carrier) <= set(target.joint_ids)
    ):
        raise ValueError("translated Lula carrier requires finite XY origin, active XY and held yaw")
    bounds = dict(motion.position_bounds)
    for name, value, unit, lower, upper in zip(
        target.joint_ids, target.positions, target.position_units,
        target.lower_limits, target.upper_limits, strict=True,
    ):
        if name not in model_units or model_units[name] != unit:
            raise ValueError(f"captured physical axis differs from Lula model: {name}")
        if name in carrier and translation_anchor is not None:
            index = carrier.index(name)
            if lower is not None:
                assert upper is not None
                if not lower <= value <= upper:
                    raise ValueError(f"translated carrier exceeds physical position bounds: {name}")
                lower -= translation_anchor[index]
                upper -= translation_anchor[index]
            if index == 2 and motion.held_positions[name] != value - translation_anchor[2]:
                raise ValueError("translated Lula carrier must retain captured physical yaw")
        elif name in carrier:
            if motion.held_positions.get(name) != 0.0:
                raise ValueError("physical limits for a moving rebased Lula carrier require coupled constraints")
            if lower is not None:
                assert upper is not None  # Public captures guarantee paired bounds.
                if not lower <= value <= upper:
                    raise ValueError(f"held carrier exceeds physical position bounds: {name}")
            continue
        if lower is None:
            continue
        assert upper is not None  # Public captures guarantee paired bounds.
        if name in bounds:
            lower, upper = max(lower, bounds[name][0]), min(upper, bounds[name][1])
        if lower > upper:
            raise ValueError(f"empty captured position bounds intersection: {name}")
        bounds[name] = (lower, upper)
    return replace(motion, position_bounds=bounds)
