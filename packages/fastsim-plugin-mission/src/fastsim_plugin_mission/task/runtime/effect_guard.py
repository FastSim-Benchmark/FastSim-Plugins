"""Fail-closed admission for effects unsupported by legacy Task runtimes."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass

from fastsim_plugin_mission.task.config.models import ActionConfig
from fastsim_plugin_mission.task.motions import FluidMotion

EFFECT_ADAPTER_UNAVAILABLE = "EFFECT_ADAPTER_UNAVAILABLE"


@dataclass(frozen=True, slots=True)
class UnsupportedEffect:
    """Deterministic preflight failure for an unsupported FluidMotion."""

    action_name: str
    error_code: str
    message: str


def find_unsupported_effect(actions: Iterable[ActionConfig]) -> UnsupportedEffect | None:
    """Return the first effect that the legacy runtimes cannot execute.

    Liquid effects are executed by Mission's public FastSim adapter.  The older
    synchronous and asynchronous Task runtimes have no effect port, so allowing
    them to execute only the Action's motions would produce a false success.
    """

    for action in actions:
        for motion in action.motion_list:
            if not isinstance(motion, FluidMotion):
                continue
            return UnsupportedEffect(
                action_name=action.name,
                error_code=EFFECT_ADAPTER_UNAVAILABLE,
                message=(
                    f"Action {action.name!r} declares fluid Motion {motion.name!r}, "
                    "but this runtime has no fluid Motion adapter"
                ),
            )
    return None


__all__ = [
    "EFFECT_ADAPTER_UNAVAILABLE",
    "UnsupportedEffect",
    "find_unsupported_effect",
]
