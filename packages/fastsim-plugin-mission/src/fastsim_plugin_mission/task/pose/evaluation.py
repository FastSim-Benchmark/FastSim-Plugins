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
) -> tuple[TransformT, ...]:
    """Compose every named forward relation with the resolved world roots.

    The caller owns data lookup and concrete transform types.  This function
    only defines the calculation:

    ``world_T_next = world_T_current * current_T_next``.
    """

    results = roots
    for item in target.trans:
        relations = relations_for(item)
        results = tuple(value.compose(relation) for value in results for relation in relations)
    return results
