from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path


@dataclass(frozen=True, slots=True)
class LulaConfig:
    """Static robot-model inputs for the Isaac Sim Lula kinematics adapter."""

    robot_description_path: str | Path
    urdf_path: str | Path
    end_effector_frame: str
    meters_per_stage_unit: float = 1.0
    position_tolerance: float | None = None
    orientation_tolerance: float | None = None


__all__ = ["LulaConfig"]
