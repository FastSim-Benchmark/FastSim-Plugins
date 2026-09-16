"""Select a captured control group without exposing it in Motion authoring."""
from collections.abc import Iterable

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.ports.models import SimulatorState


def state_control_group(state: SimulatorState, robot: str, joints: Iterable[str] | None = None) -> str:
    layouts = {group: frozenset(names) for (owner, group), names in state.arm_joint_names.items() if owner == robot}
    required = frozenset(joints) if joints is not None else frozenset().union(*layouts.values())
    candidates = [(len(names), group) for group, names in layouts.items() if required <= names]
    if not candidates:
        raise ConfigurationError(
            "motion.robot", f"{robot!r} has no captured control group covering {sorted(required)!r}"
        )
    return min(candidates)[1]
