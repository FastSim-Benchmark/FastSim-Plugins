"""One motion-start joint policy, independent of solver and actuator type."""
from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from types import MappingProxyType
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..planar import PlanarMapping
    from .models import JointMotion


@dataclass(frozen=True, slots=True)
class ResolvedJointPolicy:
    targets: Mapping[str, float]
    held_positions: Mapping[str, float]
    free_joints: tuple[str, ...]


def validate_joint_policy(free_joints: tuple[str, ...], unspecified_joints: str) -> None:
    if (type(free_joints) is not tuple or len(set(free_joints)) != len(free_joints)
            or any(type(n) is not str or not n or n != n.strip() for n in free_joints)):
        raise ValueError("free_joints requires unique exact joint names")
    if unspecified_joints not in {"hold_current", "free"}:
        raise ValueError("unspecified_joints must be hold_current or free")


def resolve_joint_policy(
    current: Mapping[str, float], *, configured_locks: tuple[str, ...] = (),
    targets: Mapping[str, float] | None = None, free_joints: tuple[str, ...] = (),
    unspecified_joints: str = "hold_current",
) -> ResolvedJointPolicy:
    """Resolve once from one capture; Pose callers release unmentioned axes.

    Explicit targets/free declarations conflicting with configured locks fail.
    The omission policy never overrides locks. Limits, collisions and joint
    coupling are separate model constraints and are not released by ``free``.
    """
    validate_joint_policy(free_joints, unspecified_joints)
    values, goals = dict(current), dict(targets or {})
    for mapping in (values, goals):
        if any(type(n) is not str or not n or n != n.strip() or isinstance(v, bool)
               or not isinstance(v, (int, float)) or not math.isfinite(v) for n, v in mapping.items()):
            raise ValueError("joint policy requires named finite SI positions")
    locked, explicit_free = set(configured_locks), set(free_joints)
    if len(locked) != len(configured_locks):
        raise ValueError("configured locks must be unique")
    unknown = (locked | set(goals) | explicit_free) - set(values)
    if unknown:
        raise ValueError(f"joint policy references unavailable joints: {sorted(unknown)}")
    conflict = (locked & (set(goals) | explicit_free)) | (set(goals) & explicit_free)
    if conflict:
        raise ValueError(f"joint policy lock/target/free conflict: {sorted(conflict)}")
    free = explicit_free - locked - set(goals)
    if unspecified_joints == "free":
        free |= set(values) - locked - set(goals)
    held = {n: v for n, v in values.items() if n not in goals and n not in free}
    return ResolvedJointPolicy(targets=MappingProxyType(goals), held_positions=MappingProxyType(held),
                               free_joints=tuple(n for n in values if n in free))


def resolve_joint_motion(
    motion: JointMotion, names: tuple[str, ...], positions: tuple[float, ...],
    *, base_mapping: PlanarMapping | None = None, base_joints: tuple[str, ...] = (),
    configured_locks: tuple[str, ...] = (),
) -> tuple[tuple[tuple[float, ...], ...], ResolvedJointPolicy]:
    """Resolve every candidate from one capture, in physical joint coordinates."""
    current = dict(zip(names, positions, strict=True))
    candidates = (motion.goalset.resolve(current, base_mapping=base_mapping, base_joints=base_joints)
                  if motion.goalset is not None else ({},))
    candidate_names = set(candidates[0])
    if candidate_names & set(motion.joints):
        raise ValueError("common targets and goalset joints must be disjoint")
    policy = resolve_joint_policy(
        current, targets={**motion.joints, **candidates[0]}, configured_locks=configured_locks,
        free_joints=motion.free_joints, unspecified_joints=motion.unspecified_joints,
    )
    rows = tuple(tuple({**current, **motion.joints, **candidate}[name] for name in names)
                 for candidate in candidates)
    return rows, policy


def validate_held_path(
    policy: ResolvedJointPolicy, names: tuple[str, ...], rows: Sequence[Sequence[float]],
    tolerance: float = 1e-5,
) -> None:
    """Reject a proposed path before control if any captured hold would move."""
    for row in rows:
        values = dict(zip(names, row, strict=True))
        if any(n not in values or not math.isfinite(values[n]) or abs(values[n] - v) > tolerance
               for n, v in policy.held_positions.items()):
            raise ValueError("planned trajectory moved a hold_current joint; declare it free to permit motion")


def solver_joint_masks(
    policy: ResolvedJointPolicy, *, base_joints: tuple[str, ...] = (), base_yaw: float = 0.0,
) -> tuple[tuple[str, ...], tuple[str, ...]]:
    """Convert physical axis roles to a planner's rotated planar coordinates.

    A diagonal hold/free mask cannot represent an oblique physical-axis hold.
    Refuse that case; never silently constrain a different physical direction.
    """
    free, held = policy.free_joints, tuple(policy.held_positions)
    if not base_joints:
        return free, held
    if len(base_joints) != 3 or not math.isfinite(base_yaw):
        raise ValueError("solver masks require an ordered planar triple and finite yaw")
    x, y, _ = base_joints

    def role(name: str) -> str:
        return "free" if name in free else "held" if name in held else "target"

    if role(x) == role(y) or abs(math.sin(base_yaw)) <= 1e-8:
        return free, held
    if abs(math.cos(base_yaw)) > 1e-8:
        raise ValueError("rotated planar XY axes require the same target/free/hold policy; "
                         "the native joint mask cannot represent an oblique physical-axis constraint")
    swapped = {x: y, y: x}
    return tuple(swapped.get(n, n) for n in free), tuple(swapped.get(n, n) for n in held)
