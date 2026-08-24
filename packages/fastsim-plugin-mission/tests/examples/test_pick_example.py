from __future__ import annotations

from pathlib import Path

import yaml
from fastsim.plan import freeze

from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.task.motions import JointMotion
from fastsim_plugin_mission.task.result import Ok

PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = PROJECT_ROOT / "examples" / "scenario.yaml"


def test_scenario_example_uses_task_as_the_action_list() -> None:
    document = yaml.safe_load(EXAMPLE.read_text(encoding="utf-8"))
    behavior = document["scenario"]["behavior"]

    assert tuple(behavior) == ("task",)
    assert "actions" not in behavior
    assert type(behavior["task"]) is list

    admitted = admit_behavior_task(freeze(behavior), task_name="mission")
    assert isinstance(admitted, Ok)
    task = admitted.value.task
    assert task.name == "mission"
    assert len(task.actions) == 1
    assert all(
        isinstance(motion, JointMotion)
        for action in task.actions
        for motion in action.motion_list
    )
