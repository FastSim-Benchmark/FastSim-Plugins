"""FastSim-owned launch information for one Scenario Plugin instance."""

from __future__ import annotations

from dataclasses import dataclass
from enum import StrEnum


class ScenarioMode(StrEnum):
    BEHAVIOUR = "behaviour"
    EVALUATION = "evaluation"


@dataclass(frozen=True, slots=True)
class ScenarioLaunch:
    """Mode and scene identity selected by FastSim before Plugin preparation."""

    mode: ScenarioMode
    scene: str


__all__ = ["ScenarioLaunch", "ScenarioMode"]
