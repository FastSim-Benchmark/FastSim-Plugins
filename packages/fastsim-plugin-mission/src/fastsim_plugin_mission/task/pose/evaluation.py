"""Solver-independent evaluation of named pose-target transform chains."""

from __future__ import annotations

from collections.abc import Callable
from typing import Protocol, Self, TypeVar

from fastsim_plugin_mission.task.pose.models import PoseTarget, PoseTrans


class ChainTransform(Protocol):
    """Minimum rigid-transform algebra required by target-chain evaluation."""

    def compose(self, child: Self) -> Self: ...


TransformT = TypeVar("TransformT", bound=ChainTransform)


def evaluate_target_chain(
    target: PoseTarget,
    roots: tuple[TransformT, ...],
    relations_for: Callable[[PoseTrans], tuple[TransformT, ...]],
    *,
    world_offset_transform: Callable[[tuple[float, float, float]], TransformT] | None = None,
) -> tuple[TransformT, ...]:
    """Compose every named forward relation with the resolved world roots.

    The caller owns data lookup and concrete transform types.  This function
    only defines the calculation:

    ``world_T_next = world_T_current * current_T_next``.
    """

    results = roots
    if any(target.world_offset_m):
        if world_offset_transform is None:
            raise ValueError("nonzero PoseTarget world_offset_m requires a world transform factory")
        offset = world_offset_transform(target.world_offset_m)
        results = tuple(offset.compose(value) for value in roots)
    for item in target.trans:
        relations = relations_for(item)
        results = tuple(value.compose(relation) for value in results for relation in relations)
    return results
