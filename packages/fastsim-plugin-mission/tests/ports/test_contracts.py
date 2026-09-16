from dataclasses import FrozenInstanceError, replace

import pytest
from fastsim_plugin_mission_test_support.fakes import FakeSimulator, FakeSolver

from fastsim_plugin_mission.task.motions import (
    JointMotion,
    MotionKind,
    PoseMotion,
)
from fastsim_plugin_mission.task.ports import (
    EEPoseSolveRequest,
    MotionExecutionCommand,
    MotionResult,
    MotionStatus,
    PhysicalTrajectoryProvenance,
    PhysicalTrajectoryProvenanceErrorCode,
    RetryHint,
    SimulatorPort,
    SimulatorState,
    SolveResult,
    SolverPort,
    SolveStatus,
    TimedTrajectory,
    TimedTrajectoryPoint,
    validate_physical_trajectory_provenance,
)
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget
from fastsim_plugin_mission.task.result import Err, Ok

ENTRY = PoseEntry(
    name="candidate",
    position=(0.0, 0.0, 0.0),
    quaternion=(1.0, 0.0, 0.0, 0.0),
)
POSE = PoseConfig(
    source=PoseSource.INLINE,
    frame=PoseFrame.WORLD,
    data=(ENTRY,),
)
PLANNED_POSE = PoseMotion(
    name="move",
    kind=MotionKind.POSE,
    robot="robot",
    target=PoseTarget(name="world_to_ee", pose=POSE),
    solver_profile="default", ee="arm"
)
DIRECT_JOINTS = JointMotion(
    name="close",
    kind=MotionKind.JOINTS,
    robot="robot",
    joints={"finger": 0.0},
)


def trajectory() -> TimedTrajectory:
    return TimedTrajectory(
        points=(
            TimedTrajectoryPoint(time_from_start=0.0, joints={"j1": 0.0}),
            TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": 1.0}),
        )
    )


def provenance() -> PhysicalTrajectoryProvenance:
    return PhysicalTrajectoryProvenance(
        request_id="request-1",
        robot_instance_id="robot",
        observation_id=1,
        generation=0,
        world_revision=2,
        simulation_epoch=3,
        timestamp_s=4.0,
        controller_epoch=5,
        planning_sequence=6,
        planning_environment_digest="a" * 64,
        model_id="physical-model",
        model_revision=7,
        model_sha256="b" * 64,
        projection_digest="c" * 64,
        solver_model_id="solver-model",
        solver_model_sha256="d" * 64,
        solver_input_digest="e" * 64,
        restore_context_digest="f" * 64,
        reference_link="base_link",
        carrier_joint_ids=("base_x", "base_y", "base_yaw"),
        captured_carrier_position=(1.0, 2.0, 3.0),
        world_frame="world",
        native_root_position=(0.0, 0.0, 0.0),
        native_root_quaternion=(1.0, 0.0, 0.0, 0.0),
    )


def test_physical_trajectory_provenance_validator_is_fail_closed() -> None:
    assert isinstance(validate_physical_trajectory_provenance(provenance()), Ok)

    invalid_digest = validate_physical_trajectory_provenance(
        replace(provenance(), planning_environment_digest="not-a-digest")
    )
    invalid_root = validate_physical_trajectory_provenance(
        replace(provenance(), native_root_quaternion=(0.0, 0.0, 0.0, 0.0))
    )

    assert isinstance(invalid_digest, Err)
    assert (
        invalid_digest.error.code
        is PhysicalTrajectoryProvenanceErrorCode.INVALID_DIGEST
    )
    assert isinstance(invalid_root, Err)
    assert (
        invalid_root.error.code
        is PhysicalTrajectoryProvenanceErrorCode.INVALID_ROOT
    )


def test_timed_trajectory_is_strict_and_immutable() -> None:
    value = trajectory()
    assert value.points[-1].time_from_start == 1.0
    with pytest.raises(TypeError):
        value.points[0].joints["j1"] = 2.0
    with pytest.raises(FrozenInstanceError):
        value.points = ()

    with pytest.raises(ValueError, match="strictly increasing"):
        TimedTrajectory(
            points=(
                TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": 0.0}),
                TimedTrajectoryPoint(time_from_start=1.0, joints={"j1": 1.0}),
            )
        )
    with pytest.raises(ValueError, match="same joint set"):
        TimedTrajectory(
            points=(
                TimedTrajectoryPoint(time_from_start=0.0, joints={"j1": 0.0}),
                TimedTrajectoryPoint(time_from_start=1.0, joints={"j2": 1.0}),
            )
        )


def test_solve_result_enforces_timed_trajectory_contract() -> None:
    assert SolveResult.succeeded(trajectory()).trajectory is not None
    assert SolveResult.no_solution().error_code == "NO_SOLUTION"
    with pytest.raises(ValueError, match="requires a timed trajectory"):
        SolveResult(status=SolveStatus.SUCCEEDED)
    with pytest.raises(ValueError, match="must not include a trajectory"):
        SolveResult(
            status=SolveStatus.NO_SOLUTION,
            trajectory=trajectory(),
            error_code="NO_SOLUTION",
        )


def test_motion_command_contains_original_motion_trajectory_and_revision() -> None:
    command = MotionExecutionCommand(
        motion=PLANNED_POSE,
        trajectory=trajectory(),
        state_revision=7,
        resolved_target=ENTRY,
    )
    assert command.motion is PLANNED_POSE
    assert command.trajectory is not None
    assert command.state_revision == 7

    direct = MotionExecutionCommand(
        motion=DIRECT_JOINTS,
        trajectory=None,
        state_revision="rev-a",
    )
    assert direct.trajectory is None
    with pytest.raises(ValueError, match="must not include a trajectory"):
        MotionExecutionCommand(
            motion=DIRECT_JOINTS,
            trajectory=trajectory(),
            state_revision=0,
        )


def test_motion_result_requires_typed_status_error_and_retry_hint() -> None:
    success = MotionResult.succeeded(2)
    assert success.status is MotionStatus.SUCCEEDED
    assert success.retry_hint is RetryHint.DO_NOT_RETRY
    with pytest.raises(ValueError, match="must not have an error_code"):
        MotionResult(
            status=MotionStatus.SUCCEEDED,
            error_code="WRONG",
            message=None,
            retry_hint=RetryHint.DO_NOT_RETRY,
            state_revision=2,
        )
    with pytest.raises(ValueError, match="non-empty string"):
        MotionResult(
            status=MotionStatus.FAILED,
            error_code=None,
            message="bad",
            retry_hint=RetryHint.RETRY,
            state_revision=2,
        )


def test_state_exposes_atomic_revision_capabilities_and_positions() -> None:
    state = SimulatorState(
        revision=3,
        arm_joint_names={("robot", "arm"): ("j1", "j2")},
        joint_positions={("robot", "arm"): {"j1": 0.0, "j2": 0.5}},
    )
    assert state.revision == 3
    assert state.arm_joint_names[("robot", "arm")] == ("j1", "j2")
    with pytest.raises(TypeError):
        state.joint_positions[("robot", "arm")]["j1"] = 9.0


def test_fake_ports_satisfy_runtime_protocols() -> None:
    assert isinstance(FakeSolver(), SolverPort)
    assert isinstance(FakeSimulator(), SimulatorPort)


def test_solver_port_has_only_two_planning_operations() -> None:
    public = {
        name
        for name, value in SolverPort.__dict__.items()
        if callable(value) and not name.startswith("_")
    }
    assert public == {"solve_joint", "solve_ee_pose"}


def test_fake_solver_returns_timed_trajectory_and_records_request() -> None:
    simulator = FakeSimulator()
    solver = FakeSolver()
    request = EEPoseSolveRequest(
        robot="robot",
        arm="arm",
        motion=PLANNED_POSE,
        solver_profile="default",
        target=ENTRY,
        state=simulator.read_state(),
    )
    result = solver.solve_ee_pose(request)
    assert result.trajectory is not None
    assert solver.ee_requests == [request]


def test_fake_simulator_submit_wait_and_snapshot_restore_contract() -> None:
    simulator = FakeSimulator()
    snapshot = simulator.create_snapshot()
    command = MotionExecutionCommand(
        motion=PLANNED_POSE,
        trajectory=trajectory(),
        state_revision=simulator.read_state().revision,
        resolved_target=ENTRY,
    )
    handle = simulator.submit_motion(command)
    result = simulator.wait_motion(handle)
    assert result.status is MotionStatus.SUCCEEDED
    assert simulator.commands == [command]
    assert simulator.read_state().revision == 1

    restored = simulator.restore_snapshot(snapshot)
    assert restored.revision == 2
    assert simulator.restored == [snapshot]
