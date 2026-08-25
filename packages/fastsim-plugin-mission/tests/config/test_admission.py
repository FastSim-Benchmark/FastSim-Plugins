from __future__ import annotations

import json

import pytest
from fastsim_plugin_mission_test_support.fakes import FakeSimulator, FakeSolver

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.actions import ActionSpecial, PoseBinding
from fastsim_plugin_mission.task.config import (
    ActionConfig,
    ActionType,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskPolicy,
    admit_task,
    load_and_admit_task,
)
from fastsim_plugin_mission.task.motions import (
    AttachmentConfig,
    AttachmentOperation,
    JointMotion,
    MotionKind,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports import (
    MotionResult,
    MotionStatus,
    RetryHint,
    SolveResult,
)
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource
from fastsim_plugin_mission.task.runtime import ExecutionStatus, TaskExecutionEngine


def entry(name: str, x: float = 0.0) -> PoseEntry:
    return PoseEntry(
        name=name,
        position=(x, 0.0, 0.0),
        quaternion=(1.0, 0.0, 0.0, 0.0),
    )


def inline_pose(
    *names: str,
    frame: PoseFrame = PoseFrame.WORLD,
    object_name: str | None = None,
    link: str | None = None,
) -> PoseConfig:
    return PoseConfig(
        source=PoseSource.INLINE,
        frame=frame,
        data=tuple(entry(name, float(index)) for index, name in enumerate(names)),
        object=object_name,
        link=link,
    )


def pose_motion(name: str, pose_config: PoseConfig) -> PoseMotion:
    return PoseMotion(
        name=name,
        kind=MotionKind.POSE,
        arm="arm",
        pose=pose_config,
        solver_profile="default",
    )


def move_task(pose_config: PoseConfig, *, name: str = "move_task") -> TaskConfig:
    return TaskConfig(
        format_version=1,
        name=name,
        actions=(
            ActionConfig(
                name="move_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(pose_motion("move", pose_config),),
            ),
        ),
    )


def external_payload(*names: str) -> str:
    return json.dumps(
        [
            {
                "name": name,
                "position": [float(index), 0.0, 0.0],
                "quaternion": [1.0, 0.0, 0.0, 0.0],
            }
            for index, name in enumerate(names)
        ]
    )


def test_local_pose_data_is_loaded_once_and_survives_source_deletion(tmp_path) -> None:
    pose_path = tmp_path / "poses.json"
    pose_path.write_text(external_payload("local_a", "local_b"), encoding="utf-8")
    task = move_task(
        PoseConfig(
            source=PoseSource.LOCAL,
            frame=PoseFrame.WORLD,
            data="poses.json",
        )
    )
    admitted = admit_task(task, base_path=tmp_path)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    frozen = admitted.candidates_for("move_action", "move")
    assert isinstance(frozen, Ok)
    frozen = frozen.value
    assert [item.name for item in frozen] == ["local_a", "local_b"]
    assert admitted.pose_sets[0].origin == str(pose_path.resolve())
    assert len(admitted.pose_sets[0].sha256) == 64

    pose_path.unlink()
    solver = FakeSolver()
    result = TaskExecutionEngine(admitted, solver, FakeSimulator()).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert solver.ee_requests[0].target.name == "local_a"


def test_remote_pose_loader_runs_only_during_admission_even_across_retry() -> None:
    calls: list[str] = []

    def loader(url: str) -> bytes:
        calls.append(url)
        return external_payload("remote_a").encode()

    task = move_task(
        PoseConfig(
            source=PoseSource.REMOTE,
            frame=PoseFrame.WORLD,
            data="https://poses.example/task.json",
        )
    )
    task = TaskConfig(
        format_version=task.format_version,
        name=task.name,
        actions=task.actions,
        policy=TaskPolicy(
            retry=RetryPolicy(max_attempts=2),
            snapshot=SnapshotPolicy(enabled=True),
        ),
    )
    admitted = admit_task(task, remote_loader=loader)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    simulator = FakeSimulator(
        results=(
            MotionResult(
                status=MotionStatus.FAILED,
                error_code="TRANSIENT",
                message="retry",
                retry_hint=RetryHint.RETRY,
                state_revision=1,
            ),
            MotionResult.succeeded(3),
        )
    )
    result = TaskExecutionEngine(admitted, FakeSolver(), simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert calls == ["https://poses.example/task.json"]


def test_relative_local_path_requires_explicit_base() -> None:
    task = move_task(
        PoseConfig(
            source=PoseSource.LOCAL,
            frame=PoseFrame.WORLD,
            data="relative.json",
        )
    )
    admitted = admit_task(task)
    assert isinstance(admitted, Err)
    assert "requires base_path" in str(admitted.error)


@pytest.mark.parametrize(
    ("payload", "message"),
    [
        (json.dumps({"name": "not-an-array"}), "PoseEntry array"),
        ("[]", "must not be empty"),
        (external_payload("same", "same"), "duplicate PoseEntry names"),
        ("not: [valid", "cannot parse pose source"),
    ],
)
def test_external_pose_payload_is_strict(payload: str, message: str) -> None:
    task = move_task(
        PoseConfig(
            source=PoseSource.REMOTE,
            frame=PoseFrame.WORLD,
            data="https://poses.example/invalid",
        )
    )
    admitted = admit_task(task, remote_loader=lambda _: payload)
    assert isinstance(admitted, Err)
    assert message in str(admitted.error)


def test_dynamic_object_frame_is_resolved_again_after_snapshot_restore() -> None:
    task = move_task(
        inline_pose("candidate", frame=PoseFrame.OBJECT, object_name="drawer")
    )
    task = TaskConfig(
        format_version=1,
        name=task.name,
        actions=task.actions,
        policy=TaskPolicy(
            retry=RetryPolicy(max_attempts=2),
            snapshot=SnapshotPolicy(enabled=True),
        ),
    )
    admitted = admit_task(task)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    requests = []

    def resolver(request):
        requests.append(request)
        return entry(request.candidate.name, float(request.state_revision))

    simulator = FakeSimulator(
        resolver=resolver,
        results=(
            MotionResult(
                status=MotionStatus.FAILED,
                error_code="CONTACT_LOST",
                message="retry",
                retry_hint=RetryHint.RETRY,
                state_revision=1,
            ),
            MotionResult.succeeded(3),
        ),
    )
    solver = FakeSolver()
    result = TaskExecutionEngine(admitted, solver, simulator).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert [request.state_revision for request in requests] == [0, 2]
    assert all(request.pose.frame is PoseFrame.OBJECT for request in requests)
    assert all(request.pose.object == "drawer" for request in requests)
    assert all(request.arm == "arm" for request in requests)
    assert [request.target.position[0] for request in solver.ee_requests] == [0.0, 2.0]


def ee(
    name: str,
    operation: AttachmentOperation | None = None,
) -> JointMotion:
    attachment = None
    if operation is not None:
        attachment = AttachmentConfig(operation=operation, object="box")
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        arm="arm",
        joints={"finger": 0.0},
        attachment=attachment,
    )


def pick_and_place_task(
    grasp_pose: PoseConfig,
    place_pose: PoseConfig,
) -> TaskConfig:
    return TaskConfig(
        format_version=1,
        name="bound_pick_and_place",
        actions=(
            ActionConfig(
                name="pick_place",
                type=ActionType.PICK_AND_PLACE,
                robot="robot",
                motion_list=(
                    pose_motion("grasp", grasp_pose),
                    ee("close", AttachmentOperation.ATTACH),
                    pose_motion("lift", inline_pose("lift")),
                    pose_motion("place", place_pose),
                    ee("open", AttachmentOperation.DETACH),
                ),
                special=ActionSpecial(
                    pose_bindings=(PoseBinding(motions=("grasp", "place")),)
                ),
            ),
        ),
    )


def test_pose_binding_uses_one_candidate_name_across_motions() -> None:
    admitted = admit_task(
        pick_and_place_task(
            inline_pose("pair_a", "pair_b"),
            inline_pose("pair_b", "pair_a"),
        )
    )
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    assert admitted.pose_bindings[0].candidate_names == ("pair_a", "pair_b")
    solver = FakeSolver(ee_results=(SolveResult.no_solution("pair_a blocked"),))
    result = TaskExecutionEngine(admitted, solver, FakeSimulator()).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.succeeded
    assert [(request.motion.name, request.target.name) for request in solver.ee_requests] == [
        ("grasp", "pair_a"),
        ("grasp", "pair_b"),
        ("lift", "lift"),
        ("place", "pair_b"),
    ]


def test_pose_binding_requires_common_candidate_name_at_admission() -> None:
    task = pick_and_place_task(inline_pose("grasp_only"), inline_pose("place_only"))
    admitted = admit_task(task)
    assert isinstance(admitted, Err)
    assert "no common PoseEntry candidate name" in str(admitted.error)


def test_load_and_admit_resolves_relative_path_from_task_file(tmp_path) -> None:
    (tmp_path / "poses.yaml").write_text(
        "- name: loaded\n"
        "  position: [0.0, 0.0, 0.0]\n"
        "  quaternion: [1.0, 0.0, 0.0, 0.0]\n",
        encoding="utf-8",
    )
    task_file = tmp_path / "task.yaml"
    task_file.write_text(
        "format_version: 1\n"
        "name: loaded_task\n"
        "actions:\n"
        "  - name: move_action\n"
        "    type: move\n"
        "    robot: robot\n"
        "    motions:\n"
        "      move:\n"
            "        kind: pose\n"
            "        arm: arm\n"
            "        solver_profile: default\n"
        "        pose:\n"
        "          source: local\n"
        "          frame: world\n"
        "          data: poses.yaml\n",
        encoding="utf-8",
    )
    admitted = load_and_admit_task(task_file)
    assert isinstance(admitted, Ok)
    admitted = admitted.value
    frozen = admitted.candidates_for("move_action", "move")
    assert isinstance(frozen, Ok)
    assert frozen.value[0].name == "loaded"


def test_external_task_must_be_admitted_before_engine_execution() -> None:
    task = move_task(
        PoseConfig(
            source=PoseSource.REMOTE,
            frame=PoseFrame.WORLD,
            data="https://poses.example/task.json",
        )
    )
    result = TaskExecutionEngine(task, FakeSolver(), FakeSimulator()).run()
    assert isinstance(result, Ok)
    result = result.value
    assert result.status is ExecutionStatus.FAILED
    assert result.error_code == "TASK_NOT_ADMITTED"
