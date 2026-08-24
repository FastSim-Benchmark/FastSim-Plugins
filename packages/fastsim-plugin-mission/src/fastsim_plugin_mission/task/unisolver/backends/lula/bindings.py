from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import Any


@dataclass(frozen=True, slots=True)
class LulaBindings:
    numpy: Any
    kinematics_solver_cls: Any
    rot_matrices_to_quats: Callable[[Any], Any]


def load_lula_bindings() -> LulaBindings:
    """Load APIs from an already initialized Isaac Sim application."""

    import numpy as np
    from isaacsim.core.utils.numpy.rotations import rot_matrices_to_quats
    from isaacsim.robot_motion.motion_generation import LulaKinematicsSolver

    return LulaBindings(
        numpy=np,
        kinematics_solver_cls=LulaKinematicsSolver,
        rot_matrices_to_quats=rot_matrices_to_quats,
    )


__all__ = ["LulaBindings", "load_lula_bindings"]
