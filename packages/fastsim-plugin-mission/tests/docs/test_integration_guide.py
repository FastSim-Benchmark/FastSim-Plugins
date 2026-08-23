from pathlib import Path
import json
import re

import yaml

from ruletask import Ok

from ruletask import (
    ACTION_DEFINITIONS,
    ActionType,
    MotionKind,
    admit_task,
    loads_task,
    task_to_dict,
)
from ruletask.ports import (
    MotionStatus,
    RetryHint,
    SimulatorPort,
    SolveStatus,
    SolverPort,
)
from ruletask.runtime import (
    EngineState,
    ExecutionStatus,
    FailureOrigin,
    HostState,
    TraceEventKind,
)


PROJECT_ROOT = Path(__file__).resolve().parents[2]
GUIDE = PROJECT_ROOT / "docs" / "interfaces" / "integration-guide.md"


def guide_text() -> str:
    return GUIDE.read_text(encoding="utf-8")


def test_complete_documented_task_parses_admits_and_is_canonical() -> None:
    text = guide_text()
    match = re.search(
        r"<!-- contract-example:task:start -->\s*```yaml\n(.*?)\n```\s*"
        r"<!-- contract-example:task:end -->",
        text,
        flags=re.DOTALL,
    )
    assert match is not None
    task = loads_task(match.group(1), "yaml")
    assert isinstance(task, Ok)
    task = task.value
    admitted = admit_task(task)
    assert isinstance(admitted, Ok)
    admitted = admitted.value

    assert task.name == "pick_cup_task"
    assert [motion.name for motion in task.actions[0].motion_list] == [
        "pre_grasp",
        "grasp",
        "close",
        "lift",
    ]
    assert admitted.pose_bindings[0].candidate_names == (
        "top_grasp",
        "side_grasp",
    )

    encoded = task_to_dict(task)
    assert isinstance(encoded, Ok)
    encoded_action = encoded.value["actions"][0]
    assert list(encoded_action) == ["name", "type", "robot", "motions", "special"]
    assert encoded_action["motions"]["orient"] is None
    assert all(
        body is None or "name" not in body
        for body in encoded_action["motions"].values()
    )


def test_guide_inventory_matches_closed_runtime_contract() -> None:
    text = guide_text()

    assert set(ACTION_DEFINITIONS) == set(ActionType)
    enum_types = (
        ActionType,
        MotionKind,
        SolveStatus,
        MotionStatus,
        RetryHint,
        EngineState,
        HostState,
        ExecutionStatus,
        FailureOrigin,
        TraceEventKind,
    )
    for enum_type in enum_types:
        for member in enum_type:
            assert f"`{member.value}`" in text

    for protocol in (SolverPort, SimulatorPort):
        method_names = {
            name
            for name, value in protocol.__dict__.items()
            if callable(value) and not name.startswith("_")
        }
        for method_name in method_names:
            assert f"`{method_name}`" in text

    for public_api in (
        "load_task",
        "loads_task",
        "task_from_dict",
        "task_to_dict",
        "dumps_task",
        "validate_task",
        "admit_task",
        "load_and_admit_task",
        "TaskExecution",
        "TaskSolverConfiguration",
        "TaskPlanningSnapshot",
        "planning_snapshot",
        "TaskExecutionEngine",
        "TaskExecutionHost",
        "execution_result_to_dict",
    ):
        assert f"`{public_api}`" in text


def test_all_relative_file_links_in_guide_exist() -> None:
    text = guide_text()
    relative_targets = re.findall(r"\]\((\.\./[^)#]+)(?:#[^)]+)?\)", text)
    assert relative_targets
    for target in relative_targets:
        assert (GUIDE.parent / target).resolve().exists(), target


def test_all_python_yaml_and_json_examples_are_syntactically_valid() -> None:
    text = guide_text()
    blocks = re.findall(
        r"^```([^\n]*)\n(.*?)^```$",
        text,
        flags=re.MULTILINE | re.DOTALL,
    )
    assert blocks
    for index, (language, body) in enumerate(blocks, start=1):
        if language == "python":
            compile(body, f"integration-guide-python-block-{index}", "exec")
        elif language == "yaml":
            yaml.safe_load(body)
        elif language == "json":
            json.loads(body)
