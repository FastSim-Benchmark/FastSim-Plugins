from __future__ import annotations

import json
from pathlib import Path

from ruletask import Ok

from ruletask.actions import validate_task
from ruletask.config import load_and_admit_task, task_to_dict
from ruletask.ports import (
    MotionResult,
    MotionStatus,
    RetryHint,
    SimulatorState,
)
from ruletask.runtime import (
    ExecutionStatus,
    TaskExecutionEngine,
    TraceEventKind,
    execution_result_to_dict,
)
from tests.support.fakes import FakeSimulator, FakeSolver


PROJECT_ROOT = Path(__file__).resolve().parents[2]
EXAMPLE = PROJECT_ROOT / "examples" / "pick_task.yaml"


def simulator_state() -> SimulatorState:
    return SimulatorState(
        revision=0,
        arm_joint_names={
            ("mobile_manipulator", "left_arm"): (
                "shoulder",
                "elbow",
                "wrist",
            )
        },
        joint_positions={
            ("mobile_manipulator", "left_arm"): {
                "shoulder": 0.0,
                "elbow": 0.0,
                "wrist": 0.0,
            }
        },
    )


def test_pick_example_parses_admits_and_validates() -> None:
    admitted = load_and_admit_task(EXAMPLE)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    validate_task(admitted.task)
    assert admitted.task.name == "pick_cube_with_recovery"
    assert [motion.name for motion in admitted.task.actions[0].motion_list] == [
        "pre_grasp",
        "grasp",
        "close",
        "lift",
    ]
    assert admitted.task.policy.retry.max_attempts == 2
    assert admitted.task.policy.snapshot.enabled is True
    assert len(admitted.pose_sets) == 3
    candidates = admitted.candidates_for("pick_cube", "grasp")
    assert isinstance(candidates, Ok)
    assert [item.name for item in candidates.value] == ["top_grasp", "side_grasp"]

    encoded = task_to_dict(admitted.task)
    assert isinstance(encoded, Ok)
    encoded = encoded.value
    action = encoded["actions"][0]
    assert list(action) == ["name", "type", "robot", "motions"]
    assert list(action["motions"]) == [
        "pre_grasp",
        "grasp",
        "close",
        "lift",
        "orient",
    ]
    assert action["motions"]["orient"] is None
    assert all(
        body is None or "name" not in body for body in action["motions"].values()
    )
    assert "goal_config" not in json.dumps(encoded)
    assert "extra_parameters" not in json.dumps(encoded)
    assert "motion_list" not in json.dumps(encoded)


def test_pick_example_executes_retry_snapshot_and_parseable_trace() -> None:
    admitted = load_and_admit_task(EXAMPLE)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    resolved = []

    def resolver(request):
        resolved.append((request.motion if hasattr(request, "motion") else None, request))
        return request.candidate

    simulator = FakeSimulator(
        state=simulator_state(),
        resolver=resolver,
        results=(
            MotionResult.succeeded(1),
            MotionResult(
                status=MotionStatus.FAILED,
                error_code="TRANSIENT_CONTACT",
                message="grasp approach contact changed",
                retry_hint=RetryHint.RETRY,
                state_revision=2,
            ),
            MotionResult.succeeded(4),
            MotionResult.succeeded(5),
            MotionResult.succeeded(6),
            MotionResult.succeeded(7),
        ),
    )
    result = TaskExecutionEngine(admitted, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.SUCCEEDED
    assert result.actions[0].attempts == 2
    assert [command.motion.name for command in simulator.commands] == [
        "pre_grasp",
        "grasp",
        "pre_grasp",
        "grasp",
        "close",
        "lift",
    ]
    assert len(simulator.created_snapshots) == 1
    assert len(simulator.restored) == 1
    assert any(event.kind is TraceEventKind.RETRY_STARTED for event in result.trace)
    assert any(event.kind is TraceEventKind.SNAPSHOT_RESTORED for event in result.trace)

    trace_json = json.dumps(execution_result_to_dict(result), ensure_ascii=False)
    parsed = json.loads(trace_json)
    assert parsed["status"] == "succeeded"
    assert parsed["actions"][0]["attempts"] == 2
    assert parsed["trace"][-1]["kind"] == "task_succeeded"
