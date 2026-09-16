from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, replace

import pytest
from fastsim_plugin_mission_test_support.fakes import FakeSimulator

from fastsim_plugin_mission.task import (
    ActionConfig,
    ActionType,
    ExecutionStatus,
    JointMotion,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseMotion,
    PoseSource,
    PoseTarget,
    ProjectedMotionAdmissionError,
    ProjectedMotionAdmissionErrorCode,
    RetryPolicy,
    SnapshotPolicy,
    TaskConfig,
    TaskExecution,
    TaskExecutionErrorCode,
    TaskExecutionState,
    TaskPlanningSnapshot,
    TaskPolicy,
    TaskSolverBackend,
    TaskSolverConfiguration,
    TaskSolverProfile,
    TaskSolverRole,
)
from fastsim_plugin_mission.task import (
    Err as TaskErr,
)
from fastsim_plugin_mission.task import (
    Ok as TaskOk,
)
from fastsim_plugin_mission.task.ports import (
    PhysicalJointKind,
    PhysicalJointLimits,
    PhysicalJointModel,
    PhysicalJointPeriodicity,
    PhysicalJointPositionReporting,
    PhysicalJointRange,
    PhysicalJointState,
    PhysicalLinkPose,
    PhysicalModelToken,
    PhysicalRobotModel,
    PhysicalRobotSnapshot,
    PhysicalRobotState,
)
from fastsim_plugin_mission.task.solver import (
    PlanningSnapshotError,
    PlanningSnapshotErrorCode,
    ProjectionDefinition,
    TaskPhysicalPlanningSnapshot,
    TaskPhysicalPlanningSnapshotRequest,
    TaskProjectionBinding,
    TaskProjectionSafetyAttestation,
    TaskProjectionSafetyEvidenceError,
    TaskProjectionSafetyEvidenceErrorCode,
    TaskProjectionSafetyEvidenceProvider,
    TaskProjectionSafetyEvidenceRequest,
    TaskSolverModelDescriptor,
    TaskSolverReferenceLink,
)
from fastsim_plugin_mission.task.unisolver import (
    ArmPlanningContext,
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
    BackendRegistry,
    Capability,
    CollisionWorld,
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    Pose,
    PosePlanRequest,
    RobotAttachmentState,
    RobotRootState,
    Transform,
)
from fastsim_plugin_mission.task.unisolver import (
    Ok as SolverOk,
)
from fastsim_plugin_mission.task.unisolver.core import SolverDescriptor

NO_RECOVERY = TaskPolicy(
    retry=RetryPolicy(max_attempts=1),
    snapshot=SnapshotPolicy(enabled=False),
)


_RECORDING_ARM_MODEL = ArmSolverModelDescriptor(
    model_id="recording-mobile-arm",
    model_sha256="b" * 64,
    root_link="base_link",
    joint_names=("j1", "j2"),
    reference_links=(
        ArmSolverReferenceLink(
            "base_link",
            Transform(),
        ),
    ),
)


class RecordingArmBackend:
    descriptor = SolverDescriptor(
        "recording_arm",
        "1",
        frozenset({Capability.ARM_MOTION_PLANNING}),
    )

    def __init__(
        self,
        arm_model_descriptor: ArmSolverModelDescriptor = _RECORDING_ARM_MODEL,
    ) -> None:
        self.arm_model_descriptor = arm_model_descriptor
        self.events: list[tuple[str, int | None]] = []
        self.arm_planning_context: ArmPlanningContext | None = None
        self.joint_requests: list[JointPlanRequest] = []
        self.pose_requests: list[PosePlanRequest] = []
        self.closed = False
        self.before_plan_result: Callable[[], None] | None = None

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def apply_arm_planning_context(self, context: ArmPlanningContext):
        self.arm_planning_context = context
        self.events.append(("context", context.revision))
        return SolverOk(None)

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        assert self.arm_planning_context is not None
        assert request.start_state.revision == self.arm_planning_context.revision
        self.joint_requests.append(request)
        self.events.append(("joint", request.start_state.revision))
        if self.before_plan_result is not None:
            self.before_plan_result()
        return MotionPlanResult(
            PlanStatus.SUCCESS,
            JointTrajectory(
                frame_id=request.start_state.frame_id,
                joint_names=request.start_state.joint_names,
                position=(
                    request.start_state.position,
                    request.goal_state.position,
                ),
                dt=0.1,
            ),
        )

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        assert self.arm_planning_context is not None
        assert request.start_state.revision == self.arm_planning_context.revision
        self.pose_requests.append(request)
        self.events.append(("pose", request.start_state.revision))
        return MotionPlanResult(
            PlanStatus.SUCCESS,
            JointTrajectory(
                frame_id=request.start_state.frame_id,
                joint_names=request.start_state.joint_names,
                position=(request.start_state.position, (0.25, -0.25)),
                dt=0.1,
            ),
        )

    def close(self) -> None:
        self.events.append(("close", None))
        self.closed = True


@dataclass
class RecordingProjectionSafetyEvidenceProvider:
    carrier_prefix_preserved: bool = True
    collision_geometry_preserved: bool = True
    projection_spec_digest_override: str | None = None
    error: TaskProjectionSafetyEvidenceError | None = None

    def __post_init__(self) -> None:
        self.requests: list[TaskProjectionSafetyEvidenceRequest] = []

    def projection_safety_evidence(
        self,
        request: TaskProjectionSafetyEvidenceRequest,
    ):
        self.requests.append(request)
        if self.error is not None:
            return TaskErr(self.error)
        return TaskOk(
            TaskProjectionSafetyAttestation(
                profile=request.profile,
                robot_instance_id=request.robot_instance_id,
                arm=request.arm,
                physical_model_sha256=request.physical_model_sha256,
                solver_model_id=request.solver_model_id,
                solver_model_sha256=request.solver_model_sha256,
                reference_link=request.reference_link,
                carrier_joint_ids=request.carrier_joint_ids,
                projection_spec_digest=(
                    request.projection_spec_digest
                    if self.projection_spec_digest_override is None
                    else self.projection_spec_digest_override
                ),
                carrier_prefix_preserved=self.carrier_prefix_preserved,
                collision_geometry_preserved=self.collision_geometry_preserved,
            )
        )


@dataclass
class PlanningSimulator(FakeSimulator):
    source_revision_offset: int = 0

    def __post_init__(self) -> None:
        FakeSimulator.__init__(self)
        self.planning_revisions: list[int | str] = []

    def planning_snapshot(self, revision: int | str):
        self.planning_revisions.append(revision)
        sequence = int(revision)
        frame = self._planning_frame()
        context = ArmPlanningContext(
            revision=sequence,
            collision_world=CollisionWorld.empty(frame, revision=sequence),
            robot_root=RobotRootState.identity(
                "robot",
                frame,
                revision=sequence,
            ),
            attachments=RobotAttachmentState.empty(
                "robot",
                revision=sequence,
            ),
        )
        return TaskOk(
            TaskPlanningSnapshot(
                source_revision=sequence + self.source_revision_offset,
                sequence=sequence,
                arm_contexts={("robot", "arm"): context},
            )
        )

    @staticmethod
    def _planning_frame():
        from fastsim_plugin_mission.task.unisolver import FrameId

        return FrameId("planning:test:robot")


def _periodicity(
    *,
    continuous: bool = False,
) -> PhysicalJointPeriodicity:
    return PhysicalJointPeriodicity(
        range=(
            PhysicalJointRange.CONTINUOUS
            if continuous
            else PhysicalJointRange.BOUNDED
        ),
        period=2.0 * math.pi if continuous else None,
        reported_as=(
            PhysicalJointPositionReporting.WRAPPED
            if continuous
            else PhysicalJointPositionReporting.UNBOUNDED
        ),
    )


def _physical_model() -> PhysicalRobotModel:
    token = PhysicalModelToken("mobile-arm", 1, "a" * 64)
    links = (
        "spawn_root",
        "base_x_link",
        "base_y_link",
        "base_yaw_link",
        "base_link",
        "l1",
        "tool",
    )
    bounded = PhysicalJointLimits(-10.0, 10.0, 100.0, 100.0, 100.0)
    arm_limits = PhysicalJointLimits(-4.0, 4.0, 100.0, 100.0, 100.0)
    continuous = PhysicalJointLimits(None, None, 100.0, 100.0, 100.0)
    return PhysicalRobotModel(
        token=token,
        native_root_link="spawn_root",
        links=links,
        joints=(
            PhysicalJointModel(
                "base_x",
                "spawn_root",
                "base_x_link",
                PhysicalJointKind.PRISMATIC,
                (1.0, 0.0, 0.0),
                Transform(),
                bounded,
                0.0,
                _periodicity(),
            ),
            PhysicalJointModel(
                "base_y",
                "base_x_link",
                "base_y_link",
                PhysicalJointKind.PRISMATIC,
                (0.0, 1.0, 0.0),
                Transform(),
                bounded,
                0.0,
                _periodicity(),
            ),
            PhysicalJointModel(
                "base_yaw",
                "base_y_link",
                "base_yaw_link",
                PhysicalJointKind.REVOLUTE,
                (0.0, 0.0, 1.0),
                Transform(),
                continuous,
                0.0,
                _periodicity(continuous=True),
            ),
            PhysicalJointModel(
                "base_mount",
                "base_yaw_link",
                "base_link",
                PhysicalJointKind.FIXED,
                None,
                Transform(position=(0.0, 0.0, 0.5)),
                None,
                0.0,
                _periodicity(),
            ),
            PhysicalJointModel(
                "j1",
                "base_link",
                "l1",
                PhysicalJointKind.REVOLUTE,
                (0.0, 0.0, 1.0),
                Transform(),
                arm_limits,
                0.0,
                _periodicity(),
            ),
            PhysicalJointModel(
                "j2",
                "l1",
                "tool",
                PhysicalJointKind.REVOLUTE,
                (0.0, 0.0, 1.0),
                Transform(),
                arm_limits,
                0.0,
                _periodicity(),
            ),
        ),
    )


def _identity_physical_model() -> PhysicalRobotModel:
    mobile = _physical_model()
    return PhysicalRobotModel(
        token=mobile.token,
        native_root_link="base_link",
        links=("base_link", "l1", "tool"),
        joints=tuple(
            joint
            for joint in mobile.joints
            if joint.joint_id in ("j1", "j2")
        ),
    )


@dataclass
class PhysicalPlanningSimulator(PlanningSimulator):
    yaw: float = math.pi - 0.01

    def __post_init__(self) -> None:
        super().__post_init__()
        self.model = _physical_model()
        self.physical_model_requests: list[str] = []
        self.physical_snapshot_requests: list[TaskPhysicalPlanningSnapshotRequest] = []
        self.projected_admissions = 0
        self.authority_controller_epoch: int | str = 0
        self.authority_environment_digest: str | None = None
        self.authority_carrier_position = (2.0, 3.0, self.yaw)

    def physical_robot_model(self, robot_instance_id: str):
        self.physical_model_requests.append(robot_instance_id)
        if robot_instance_id != "robot":
            return TaskErr(
                PlanningSnapshotError(
                    PlanningSnapshotErrorCode.ROBOT_NOT_FOUND,
                    "unknown physical robot",
                )
            )
        return TaskOk(self.model)

    def physical_planning_snapshot(
        self,
        request: TaskPhysicalPlanningSnapshotRequest,
    ):
        self.physical_snapshot_requests.append(request)
        sequence = int(request.source_revision)
        frame = self._planning_frame()
        half_yaw = 0.5 * self.yaw
        base_pose = Pose(
            frame,
            (2.0, 3.0, 0.5),
            (math.cos(half_yaw), 0.0, 0.0, math.sin(half_yaw)),
        )
        physical = PhysicalRobotSnapshot(
            observation_id=f"obs-{sequence}",
            generation=0,
            world_revision=request.source_revision,
            simulation_epoch=0,
            timestamp_s=float(sequence),
            robots=(
                PhysicalRobotState(
                    robot_instance_id="robot",
                    model_token=self.model.token,
                    state_revision=request.source_revision,
                    controller_epoch=0,
                    native_root_world_pose=Pose(
                        frame,
                        (0.0, 0.0, 0.0),
                        (1.0, 0.0, 0.0, 0.0),
                    ),
                    joints=(
                        PhysicalJointState("base_x", 2.0, 0.0, 0.0),
                        PhysicalJointState("base_y", 3.0, 0.0, 0.0),
                        PhysicalJointState("base_yaw", self.yaw, 0.0, 0.0),
                        PhysicalJointState("j1", 0.0, 0.0, 0.0),
                        PhysicalJointState("j2", 0.0, 0.0, 0.0),
                    ),
                    link_world_poses=(PhysicalLinkPose("base_link", base_pose),),
                ),
            ),
        )
        return TaskOk(
            TaskPhysicalPlanningSnapshot(
                source_revision=request.source_revision,
                sequence=sequence,
                physical_robots=physical,
                collision_world=CollisionWorld.empty(frame, revision=sequence),
                attachments=RobotAttachmentState.empty("robot", revision=sequence),
            )
        )

    def submit_projected_motion(self, command):
        self.projected_admissions += 1
        trajectory = command.trajectory
        provenance = trajectory.provenance if trajectory is not None else None
        if provenance is None:
            return TaskErr(
                ProjectedMotionAdmissionError(
                    ProjectedMotionAdmissionErrorCode.INVALID_PROVENANCE,
                    "projected command has no provenance",
                )
            )
        if provenance.controller_epoch != self.authority_controller_epoch:
            return TaskErr(
                ProjectedMotionAdmissionError(
                    ProjectedMotionAdmissionErrorCode.CONTROLLER_CHANGED,
                    "controller epoch changed during planning",
                )
            )
        if provenance.captured_carrier_position != self.authority_carrier_position:
            return TaskErr(
                ProjectedMotionAdmissionError(
                    ProjectedMotionAdmissionErrorCode.STALE_BASIS,
                    "carrier position changed during planning",
                )
            )
        if (
            self.authority_environment_digest is not None
            and provenance.planning_environment_digest
            != self.authority_environment_digest
        ):
            return TaskErr(
                ProjectedMotionAdmissionError(
                    ProjectedMotionAdmissionErrorCode.WORLD_CHANGED,
                    "planning environment changed during planning",
                )
            )
        return TaskOk(self.submit_motion(command))


@dataclass
class PhysicalFactsWithoutAdmission(PlanningSimulator):
    def __post_init__(self) -> None:
        super().__post_init__()
        self.facts = PhysicalPlanningSimulator()

    def physical_robot_model(self, robot_instance_id: str):
        return self.facts.physical_robot_model(robot_instance_id)

    def physical_planning_snapshot(
        self,
        request: TaskPhysicalPlanningSnapshotRequest,
    ):
        return self.facts.physical_planning_snapshot(request)


class InvalidPhysicalModelSimulator(PhysicalPlanningSimulator):
    def physical_robot_model(self, robot_instance_id: str):
        self.physical_model_requests.append(robot_instance_id)
        return TaskOk(object())


class InvalidPhysicalSnapshotSimulator(PhysicalPlanningSimulator):
    def physical_planning_snapshot(
        self,
        request: TaskPhysicalPlanningSnapshotRequest,
    ):
        self.physical_snapshot_requests.append(request)
        return TaskOk(object())


class MultiRobotPhysicalFactsSimulator(PhysicalPlanningSimulator):
    def physical_robot_model(self, robot_instance_id: str):
        self.physical_model_requests.append(robot_instance_id)
        if robot_instance_id not in {"robot", "robot-2"}:
            return TaskErr(
                PlanningSnapshotError(
                    PlanningSnapshotErrorCode.ROBOT_NOT_FOUND,
                    "unknown physical robot",
                )
            )
        return TaskOk(self.model)


def _configuration(backend: RecordingArmBackend) -> TaskSolverConfiguration:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    assert registry.register("recording_arm", lambda _config: backend) == SolverOk(
        None
    )
    return TaskSolverConfiguration(
        solvers=(
            TaskSolverBackend(
                key="arm",
                backend="recording_arm",
                role=TaskSolverRole.ARM,
                config=None,
            ),
        ),
        profiles=(TaskSolverProfile(name="default", arm_solver_key="arm"),),
        backend_registry=registry,
    )


def _projected_configuration(
    backend: RecordingArmBackend,
    *,
    physical_model_sha256: str = "a" * 64,
    solver_root_link: str = "base_link",
) -> TaskSolverConfiguration:
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    assert registry.register("recording_arm", lambda _config: backend) == SolverOk(
        None
    )
    return TaskSolverConfiguration(
        solvers=(
            TaskSolverBackend(
                key="arm",
                backend="recording_arm",
                role=TaskSolverRole.ARM,
                config=None,
                model=TaskSolverModelDescriptor(
                    solver_model_id=backend.arm_model_descriptor.model_id,
                    solver_model_sha256=backend.arm_model_descriptor.model_sha256,
                    physical_model_sha256=physical_model_sha256,
                    solver_root_link=solver_root_link,
                    joint_names=backend.arm_model_descriptor.joint_names,
                    reference_links=(
                        TaskSolverReferenceLink("base_link", Transform()),
                    ),
                ),
            ),
        ),
        profiles=(TaskSolverProfile(name="default", arm_solver_key="arm"),),
        projections=(
            TaskProjectionBinding(
                profile="default",
                robot="robot",
                arm="arm",
                definition=ProjectionDefinition(
                    reference_link="base_link",
                ),
            ),
        ),
        backend_registry=registry,
    )


def _create_projected(
    task: TaskConfig,
    simulator: FakeSimulator,
    configuration: TaskSolverConfiguration,
    evidence_provider: TaskProjectionSafetyEvidenceProvider | None = None,
):
    provider = (
        RecordingProjectionSafetyEvidenceProvider()
        if evidence_provider is None
        else evidence_provider
    )
    return TaskExecution.create(
        task,
        simulator,
        configuration,
        projection_safety_evidence_provider=provider,
    )


def _joint_task() -> TaskConfig:
    return TaskConfig(
        format_version=1,
        name="joint_task",
        actions=(
            ActionConfig(
                name="joint_action",
                type=ActionType.MOVE_TO_JOINT_STATE,
                robot="robot",
                motion_list=(
                    JointMotion(
                        name="move",
                        kind=MotionKind.JOINTS,
                        robot="robot",
                        joints={"j1": 0.5, "j2": -0.5},
                        solver_profile="default",
                    ),
                ),
            ),
        ),
        policy=NO_RECOVERY,
    )


def _pose_motion() -> PoseMotion:
    return PoseMotion(
        name="move",
        kind=MotionKind.POSE,
        robot="robot",
        target=PoseTarget(
            name="world_to_ee",
            pose=PoseConfig(
                source=PoseSource.INLINE,
                frame=PoseFrame.WORLD,
                data=(
                    PoseEntry(
                        name="target",
                        position=(0.4, 0.1, 0.5),
                        quaternion=(1.0, 0.0, 0.0, 0.0),
                    ),
                ),
            ),
        ),
        solver_profile="default", ee="arm"
    )


def test_task_execution_owns_solver_and_refreshes_context_for_each_motion() -> None:
    backend = RecordingArmBackend()
    simulator = PlanningSimulator()
    task = TaskConfig(
        format_version=1,
        name="arm_task",
        actions=(
            _joint_task().actions[0],
            ActionConfig(
                name="pose_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(_pose_motion(),),
            ),
        ),
        policy=NO_RECOVERY,
    )

    created = TaskExecution.create(task, simulator, _configuration(backend))
    assert isinstance(created, TaskOk)
    execution = created.value

    completed = execution.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.SUCCEEDED
    assert execution.state is TaskExecutionState.SUCCEEDED
    assert execution.closed
    assert backend.closed
    assert backend.events == [
        ("context", 0),
        ("joint", 0),
        ("context", 1),
        ("pose", 1),
        ("close", None),
    ]
    assert simulator.planning_revisions == [0, 1]
    assert len(simulator.commands) == 2
    assert simulator.commands[0].trajectory is not None
    assert simulator.commands[1].resolved_target is not None
    assert (
        backend.pose_requests[0].goals[0].poses["arm"].frame_id
        == backend.arm_planning_context.frame_id
    )


def test_projected_frozen_carrier_is_invisible_to_solver_and_arm_command() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    evidence = RecordingProjectionSafetyEvidenceProvider()

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
        evidence,
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.SUCCEEDED
    assert simulator.physical_model_requests == ["robot"]
    assert len(evidence.requests) == 1
    assert evidence.requests[0].physical_model_sha256 == "a" * 64
    assert evidence.requests[0].solver_model_sha256 == "b" * 64
    assert evidence.requests[0].reference_link == "base_link"
    assert evidence.requests[0].carrier_joint_ids == (
        "base_x",
        "base_y",
        "base_yaw",
    )
    assert len(evidence.requests[0].projection_spec_digest) == 64
    assert len(simulator.physical_snapshot_requests) == 1
    assert simulator.planning_revisions == []
    request = backend.joint_requests[0]
    assert request.start_state.joint_names == ("j1", "j2")
    assert request.start_state.position == (0.0, 0.0)
    assert request.robot_root is not None
    assert request.robot_root.pose.position == (2.0, 3.0, 0.5)
    expected_quaternion = (
        math.cos(0.5 * simulator.yaw),
        0.0,
        0.0,
        math.sin(0.5 * simulator.yaw),
    )
    assert all(
        math.isclose(actual, expected, abs_tol=1e-9)
        for actual, expected in zip(
            request.robot_root.pose.quaternion,
            expected_quaternion, strict=False,
        )
    )
    assert len(simulator.commands) == 1
    assert simulator.projected_admissions == 1
    trajectory = simulator.commands[0].trajectory
    assert trajectory is not None
    assert trajectory.provenance is not None
    assert trajectory.provenance.robot_instance_id == "robot"
    assert trajectory.provenance.observation_id == "obs-0"
    assert trajectory.provenance.generation == 0
    assert trajectory.provenance.model_sha256 == "a" * 64
    assert trajectory.provenance.solver_model_sha256 == "b" * 64
    assert trajectory.provenance.world_frame == "planning:test:robot"
    assert trajectory.provenance.native_root_position == (0.0, 0.0, 0.0)
    assert trajectory.provenance.planning_sequence == 0
    assert len(trajectory.provenance.planning_environment_digest) == 64
    assert trajectory.provenance.reference_link == "base_link"
    assert trajectory.provenance.carrier_joint_ids == (
        "base_x",
        "base_y",
        "base_yaw",
    )
    assert trajectory.provenance.captured_carrier_position == (
        2.0,
        3.0,
        simulator.yaw,
    )
    assert tuple(trajectory.points[0].joints) == ("j1", "j2")
    assert all(
        not {"base_x", "base_y", "base_yaw"}.intersection(point.joints)
        for point in trajectory.points
    )


def test_projected_profile_never_falls_back_to_legacy_snapshot_provider() -> None:
    class LegacyPlanningWithAdmission(PlanningSimulator):
        def submit_projected_motion(self, command):
            return TaskOk(self.submit_motion(command))

    backend = RecordingArmBackend()
    simulator = LegacyPlanningWithAdmission()

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "physical" in created.error.message.lower()
    assert simulator.planning_revisions == []
    assert backend.closed


@pytest.mark.parametrize(
    ("bound_robot", "bound_arm"),
    (("robot-2", "arm"),),
)
def test_projected_profile_requires_an_exact_robot_and_arm_binding(
    bound_robot: str,
    bound_arm: str,
) -> None:
    backend = RecordingArmBackend()
    simulator = MultiRobotPhysicalFactsSimulator()
    configuration = _projected_configuration(backend)
    binding = replace(
        configuration.projections[0],
        robot=bound_robot,
        arm=bound_arm,
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        replace(configuration, projections=(binding,)),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "exact binding" in created.error.message
    assert simulator.planning_revisions == []
    assert backend.joint_requests == []
    assert backend.closed


def test_projected_submit_rejects_a_controller_change_after_solving() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    backend.before_plan_result = lambda: setattr(
        simulator,
        "authority_controller_epoch",
        1,
    )
    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.FAILED
    record = completed.value.actions[0].motions[0]
    assert record.error_code == "PROJECTED_MOTION_CONTROLLER_CHANGED"
    assert simulator.projected_admissions == 1
    assert simulator.commands == []


def test_projected_submit_rejects_an_environment_change_after_solving() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    backend.before_plan_result = lambda: setattr(
        simulator,
        "authority_environment_digest",
        "0" * 64,
    )
    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.FAILED
    record = completed.value.actions[0].motions[0]
    assert record.error_code == "PROJECTED_MOTION_WORLD_CHANGED"
    assert simulator.commands == []


def test_projected_submit_rejects_carrier_motion_after_solving() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    backend.before_plan_result = lambda: setattr(
        simulator,
        "authority_carrier_position",
        (2.1, 3.0, simulator.yaw),
    )
    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.FAILED
    record = completed.value.actions[0].motions[0]
    assert record.error_code == "PROJECTED_MOTION_STALE_BASIS"
    assert simulator.commands == []


def test_projection_requires_an_atomic_admission_authority() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalFactsWithoutAdmission()

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "atomic runtime admission authority" in created.error.message
    assert backend.joint_requests == []
    assert backend.closed


def test_identity_projection_skips_static_attestation_but_requires_admission() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    simulator.model = _identity_physical_model()

    created = TaskExecution.create(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )

    assert isinstance(created, TaskOk)
    assert created.value.close() == TaskOk(None)

    backend = RecordingArmBackend()
    facts_without_admission = PhysicalFactsWithoutAdmission()
    facts_without_admission.facts.model = _identity_physical_model()
    evidence = RecordingProjectionSafetyEvidenceProvider()

    rejected = TaskExecution.create(
        _joint_task(),
        facts_without_admission,
        _projected_configuration(backend),
        projection_safety_evidence_provider=evidence,
    )

    assert isinstance(rejected, TaskErr)
    assert rejected.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "atomic runtime admission authority" in rejected.error.message
    assert evidence.requests == []


def test_projection_rejects_invalid_provider_values_without_raising() -> None:
    backend = RecordingArmBackend()
    invalid_model = _create_projected(
        _joint_task(),
        InvalidPhysicalModelSimulator(),
        _projected_configuration(backend),
    )
    assert isinstance(invalid_model, TaskErr)
    assert invalid_model.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "PhysicalRobotModel" in invalid_model.error.message

    backend = RecordingArmBackend()
    invalid_snapshot_simulator = InvalidPhysicalSnapshotSimulator()
    created = _create_projected(
        _joint_task(),
        invalid_snapshot_simulator,
        _projected_configuration(backend),
    )
    assert isinstance(created, TaskOk)
    completed = created.value.run()
    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.FAILED
    assert completed.value.error_code == "PROJECTION_SNAPSHOT_INVALID"
    assert invalid_snapshot_simulator.commands == []


def test_projection_rejects_an_invalid_definition_without_raising() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    configuration = _projected_configuration(backend)
    binding = replace(
        configuration.projections[0],
        definition=object(),  # type: ignore[arg-type]
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        replace(configuration, projections=(binding,)),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "ProjectionDefinition" in created.error.message
    assert backend.joint_requests == []


def test_solver_model_carrier_axes_are_preserved_in_the_physical_command() -> None:
    backend = RecordingArmBackend(
        replace(
            _RECORDING_ARM_MODEL,
            joint_names=("base_x", "base_y", "base_yaw", "j1", "j2"),
        )
    )
    simulator = PhysicalPlanningSimulator()
    simulator.model = replace(
        simulator.model,
        joints=tuple(
            replace(
                joint,
                periodicity=replace(
                    joint.periodicity,
                    reported_as=PhysicalJointPositionReporting.UNBOUNDED,
                ),
            )
            if joint.joint_id == "base_yaw"
            else joint
            for joint in simulator.model.joints
        ),
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )

    assert isinstance(created, TaskOk)
    completed = created.value.run()
    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.SUCCEEDED
    assert backend.joint_requests[0].start_state.joint_names == (
        "base_x",
        "base_y",
        "base_yaw",
        "j1",
        "j2",
    )
    trajectory = simulator.commands[0].trajectory
    assert trajectory is not None
    assert tuple(trajectory.points[0].joints) == backend.arm_model_descriptor.joint_names
    assert backend.closed


def test_projection_binding_rejects_physical_model_digest_mismatch() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend, physical_model_sha256="c" * 64),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "digest" in created.error.message
    assert backend.joint_requests == []
    assert backend.closed


def test_projection_binding_rejects_a_different_solver_root_link() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend, solver_root_link="solver_root"),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "loaded arm backend model" in created.error.message
    assert simulator.physical_model_requests == []
    assert simulator.physical_snapshot_requests == []
    assert backend.joint_requests == []
    assert backend.closed


def test_projection_binding_rejects_multiple_robots_on_one_stateful_solver() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    configuration = _projected_configuration(backend)
    first = configuration.projections[0]
    configuration = replace(
        configuration,
        projections=(first, replace(first, robot="robot-2")),
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        configuration,
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "multiple robot instances" in created.error.message
    assert simulator.physical_model_requests == ["robot"]
    assert simulator.physical_snapshot_requests == []
    assert backend.joint_requests == []
    assert backend.closed


def test_projection_binding_allows_backend_declared_multi_robot_isolation() -> None:
    class MultiRobotPhysicalPlanningSimulator(PhysicalPlanningSimulator):
        def physical_robot_model(self, robot_instance_id: str):
            self.physical_model_requests.append(robot_instance_id)
            return TaskOk(self.model)

    backend = RecordingArmBackend(
        replace(_RECORDING_ARM_MODEL, multi_robot_isolation=True)
    )
    simulator = MultiRobotPhysicalPlanningSimulator()
    configuration = _projected_configuration(backend)
    first = configuration.projections[0]
    configuration = replace(
        configuration,
        projections=(first, replace(first, robot="robot-2")),
    )

    created = _create_projected(_joint_task(), simulator, configuration)

    assert isinstance(created, TaskOk)
    completed = created.value.run()
    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.SUCCEEDED
    assert simulator.physical_model_requests == ["robot", "robot-2"]


def test_non_identity_projection_requires_a_middle_owned_static_attestation() -> None:
    class SimulatorSelfReportedEvidence(PhysicalPlanningSimulator):
        def __post_init__(self) -> None:
            super().__post_init__()
            self.self_reported_evidence = (
                RecordingProjectionSafetyEvidenceProvider()
            )

        def projection_safety_evidence(
            self,
            request: TaskProjectionSafetyEvidenceRequest,
        ):
            return self.self_reported_evidence.projection_safety_evidence(request)

    backend = RecordingArmBackend()
    simulator = SimulatorSelfReportedEvidence()

    created = TaskExecution.create(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "trusted static safety evidence" in created.error.message
    assert simulator.self_reported_evidence.requests == []
    assert backend.joint_requests == []
    assert backend.closed


def test_static_attestation_is_bound_to_the_compiled_projection_digest() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    evidence = RecordingProjectionSafetyEvidenceProvider(
        projection_spec_digest_override="0" * 64
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
        evidence,
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "does not match the compiled projection identity" in created.error.message
    assert backend.joint_requests == []


def test_static_attestation_must_prove_prefix_and_collision_preservation() -> None:
    for prefix_preserved, collision_preserved in (
        (False, True),
        (True, False),
    ):
        backend = RecordingArmBackend()
        simulator = PhysicalPlanningSimulator()
        evidence = RecordingProjectionSafetyEvidenceProvider(
            carrier_prefix_preserved=prefix_preserved,
            collision_geometry_preserved=collision_preserved,
        )

        created = _create_projected(
            _joint_task(),
            simulator,
            _projected_configuration(backend),
            evidence,
        )

        assert isinstance(created, TaskErr)
        assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
        assert "carrier prefix and collision geometry" in created.error.message
        assert backend.joint_requests == []


def test_static_attestation_requires_strict_boolean_proof_fields() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    evidence = RecordingProjectionSafetyEvidenceProvider(
        carrier_prefix_preserved=1,  # type: ignore[arg-type]
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
        evidence,
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "does not match the compiled projection identity" in created.error.message


def test_static_evidence_provider_error_is_preserved() -> None:
    backend = RecordingArmBackend()
    simulator = PhysicalPlanningSimulator()
    evidence_error = TaskProjectionSafetyEvidenceError(
        TaskProjectionSafetyEvidenceErrorCode.NOT_AVAILABLE,
        "trusted projection proof is unavailable",
    )

    created = _create_projected(
        _joint_task(),
        simulator,
        _projected_configuration(backend),
        RecordingProjectionSafetyEvidenceProvider(error=evidence_error),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert evidence_error.message in created.error.message


def test_static_evidence_provider_invalid_results_fail_closed() -> None:
    @dataclass
    class InvalidEvidenceProvider:
        value: object

        def projection_safety_evidence(
            self,
            request: TaskProjectionSafetyEvidenceRequest,
        ):
            return self.value

    for invalid_value, message in (
        (object(), "invalid Result value"),
        (TaskErr("untyped provider error"), "invalid error value"),
    ):
        backend = RecordingArmBackend()
        simulator = PhysicalPlanningSimulator()

        created = TaskExecution.create(
            _joint_task(),
            simulator,
            _projected_configuration(backend),
            projection_safety_evidence_provider=InvalidEvidenceProvider(
                invalid_value
            ),  # type: ignore[arg-type]
        )

        assert isinstance(created, TaskErr)
        assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
        assert message in created.error.message


def test_task_execution_rejects_profiled_arm_without_task_snapshot_access() -> None:
    backend = RecordingArmBackend()

    created = TaskExecution.create(
        _joint_task(),
        FakeSimulator(),
        _configuration(backend),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "planning snapshot" in created.error.message
    assert backend.closed


def test_planning_snapshot_must_match_the_engine_state_revision() -> None:
    backend = RecordingArmBackend()
    simulator = PlanningSimulator(source_revision_offset=1)
    created = TaskExecution.create(
        _joint_task(),
        simulator,
        _configuration(backend),
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.FAILED
    assert completed.value.error_code == "PLANNING_SNAPSHOT_REVISION_MISMATCH"
    assert simulator.commands == []
    assert backend.closed


def test_profiled_navigation_is_rejected_instead_of_faking_base_joints() -> None:
    backend = RecordingArmBackend()
    task = TaskConfig(
        format_version=1,
        name="navigation_task",
        actions=(
            ActionConfig(
                name="navigation_action",
                type=ActionType.NAVIGATE,
                robot="robot",
                motion_list=(
                    NavigationMotion(
                        name="navigate",
                        kind=MotionKind.NAVIGATION,
                        pose=NavigationPose(1.0, 2.0, 0.5),
                        solver_profile="default", robot="robot"
                    ),
                ),
            ),
        ),
        policy=NO_RECOVERY,
    )

    created = TaskExecution.create(
        task,
        PlanningSimulator(),
        _configuration(backend),
    )

    assert isinstance(created, TaskErr)
    assert created.error.code is TaskExecutionErrorCode.SOLVER_BINDING_FAILED
    assert "navigation" in created.error.message.lower()
    assert backend.closed


def test_solver_free_task_uses_the_same_aggregate_without_a_session_backend() -> None:
    direct_motion = _pose_motion()
    direct_motion = PoseMotion(
        name=direct_motion.name,
        kind=direct_motion.kind,
        robot="robot",
        target=direct_motion.target, ee=direct_motion.robot
    )
    task = TaskConfig(
        format_version=1,
        name="direct_task",
        actions=(
            ActionConfig(
                name="direct_action",
                type=ActionType.MOVE,
                robot="robot",
                motion_list=(direct_motion,),
            ),
        ),
        policy=NO_RECOVERY,
    )
    created = TaskExecution.create(
        task,
        FakeSimulator(),
        TaskSolverConfiguration(solvers=(), profiles=()),
    )
    assert isinstance(created, TaskOk)

    completed = created.value.run()

    assert isinstance(completed, TaskOk)
    assert completed.value.status is ExecutionStatus.SUCCEEDED
    assert created.value.closed


def test_task_execution_can_be_closed_before_run_and_close_is_idempotent() -> None:
    created = TaskExecution.create(
        _joint_task(),
        PlanningSimulator(),
        _configuration(RecordingArmBackend()),
    )
    assert isinstance(created, TaskOk)
    execution = created.value

    assert execution.close() == TaskOk(None)
    assert execution.close() == TaskOk(None)
    attempted = execution.run()

    assert isinstance(attempted, TaskErr)
    assert attempted.error.code is TaskExecutionErrorCode.CLOSED
