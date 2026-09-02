from __future__ import annotations

import asyncio
from dataclasses import dataclass, field

import pytest

from fastsim_plugin_mission.runtime import (
    AsyncTaskRuntime,
    AsyncTaskRuntimeState,
    ControlResult,
    ControlResultStatus,
    ControlTicket,
    GeometryEntityModel,
    GeometryEntityState,
    GeometryLinkModel,
    GeometryLinkState,
    GeometryServiceSnapshot,
    ObservationBasis,
    ObservationSnapshot,
    PluginCapability,
    PluginRuntimeErrorCode,
    RecoverySnapshot,
    RuntimeServiceError,
    compile_plugin_plan,
)
from fastsim_plugin_mission.runtime.adapters import build_legacy_runtime_store
from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.ports import (
    PhysicalTrajectoryProvenance,
    RetryHint,
    SimulatorState,
    SolveResult,
    TimedTrajectory,
    TimedTrajectoryPoint,
)
from fastsim_plugin_mission.task.pose import PoseEntry
from fastsim_plugin_mission.task.runtime import ExecutionStatus, FailureOrigin, TraceEventKind
from fastsim_plugin_mission.task.unisolver.core import CollisionElement, Cuboid, FrameId, Pose
from tests.plugin.test_compiler import (
    DIRECT_JOINT_TASK,
    NAVIGATION_TASK,
    OBJECT_TASK,
    FakeCompileContext,
    config,
    locked_resource,
)


def observation(
    revision: int = 1,
    *,
    generation: int = 0,
) -> ObservationSnapshot:
    basis = ObservationBasis(
        observation_id=f"observation-{revision}",
        generation=generation,
        world_revision=revision,
        simulation_time_s=float(revision),
    )
    return ObservationSnapshot(
        basis=basis,
        state=SimulatorState(
            revision=revision,
            arm_joint_names={("robot", "arm"): ("j1",)},
            joint_positions={("robot", "arm"): {"j1": 0.0}},
        ),
    )


def geometry_service_snapshot(
    plan,
    *,
    revision: int | str = 1,
    sequence: int = 1,
    include_models: bool = True,
) -> GeometryServiceSnapshot:
    if getattr(plan, "behaviour", None) is not None:
        plan = plan.behaviour
    entity_ids = tuple(sorted({binding.entity_id for binding in plan.bindings}))
    frame = FrameId.world()
    models = tuple(
        GeometryEntityModel(
            entity_id=entity_id,
            geometry_revision=1,
            sha256=f"{index + 1:x}" * 64,
            links=(
                GeometryLinkModel(
                    "root",
                    (
                        CollisionElement(
                            f"{entity_id}/root/collision/0",
                            Cuboid((0.2, 0.2, 0.2)),
                        ),
                    ),
                ),
            ),
        )
        for index, entity_id in enumerate(entity_ids)
    )
    states = tuple(
        GeometryEntityState(
            entity_id=entity_id,
            world_pose=Pose(
                frame,
                (float(index), 0.0, 0.0),
                (1.0, 0.0, 0.0, 0.0),
            ),
            links=(
                GeometryLinkState(
                    "root",
                    Pose(
                        frame,
                        (float(index), 0.0, 0.0),
                        (1.0, 0.0, 0.0, 0.0),
                    ),
                ),
            ),
        )
        for index, entity_id in enumerate(entity_ids)
    )
    return GeometryServiceSnapshot(
        observation_id=f"observation-{revision}",
        generation=0,
        source_revision=revision,
        sequence=sequence,
        models=models if include_models else (),
        states=states,
    )


@dataclass
class FakeObservations:
    values: list[object]
    requested_channels: list[tuple[str, ...]] = field(default_factory=list)

    async def next(self, channels: tuple[str, ...]):
        self.requested_channels.append(channels)
        value = self.values.pop(0)
        if isinstance(value, RuntimeServiceError):
            return Err(value)
        return Ok(value)


@dataclass
class FakeControls:
    results: list[object]
    chunks: list[object] = field(default_factory=list)
    tickets: list[ControlTicket] = field(default_factory=list)
    cancelled: list[tuple[str, str]] = field(default_factory=list)
    submit_error: RuntimeServiceError | None = None
    cancel_error: RuntimeServiceError | None = None

    async def submit(self, chunk):
        if self.submit_error is not None:
            return Err(self.submit_error)
        ticket = ControlTicket(f"ticket-{len(self.tickets) + 1}")
        self.chunks.append(chunk)
        self.tickets.append(ticket)
        return Ok(ticket)

    async def wait(self, ticket: ControlTicket):
        value = self.results.pop(0)
        if isinstance(value, RuntimeServiceError):
            return Err(value)
        if isinstance(value, ControlResult):
            return Ok(
                ControlResult(
                    ticket_id=(ticket.id if value.ticket_id == "$ticket" else value.ticket_id),
                    status=value.status,
                    state_revision=value.state_revision,
                    retry_hint=value.retry_hint,
                    error_code=value.error_code,
                    message=value.message,
                )
            )
        return Ok(value)

    async def cancel(self, ticket: ControlTicket, behavior: str):
        if self.cancel_error is not None:
            return Err(self.cancel_error)
        self.cancelled.append((ticket.id, behavior))
        return Ok(None)


@dataclass
class FakeRecovery:
    snapshot_error: RuntimeServiceError | None = None
    restore_error: RuntimeServiceError | None = None
    create_count: int = 0
    restore_count: int = 0

    async def create_snapshot(self):
        self.create_count += 1
        if self.snapshot_error is not None:
            return Err(self.snapshot_error)
        value = observation(1)
        return Ok(RecoverySnapshot("snapshot-1", value.basis))

    async def restore_snapshot(self, snapshot: RecoverySnapshot):
        self.restore_count += 1
        if self.restore_error is not None:
            return Err(self.restore_error)
        return Ok(observation(10 + self.restore_count))


@dataclass
class FakePoses:
    error: RuntimeServiceError | None = None

    def resolve_pose(self, request, observation):
        if self.error is not None:
            return Err(self.error)
        return Ok(
            PoseEntry(
                request.candidate.name,
                request.candidate.position,
                request.candidate.quaternion,
            )
        )


@dataclass
class FakeGeometry:
    values: list[object]
    requests: list[object] = field(default_factory=list)

    async def snapshot(self, request):
        self.requests.append(request)
        value = self.values.pop(0)
        if isinstance(value, RuntimeServiceError):
            return Err(value)
        return Ok(value)


@dataclass
class FakePlanner:
    joint_results: list[object] = field(default_factory=list)
    pose_results: list[object] = field(default_factory=list)
    cancel_error: RuntimeServiceError | None = None
    pose_candidates: list[str] = field(default_factory=list)
    geometry_snapshots: list[object] = field(default_factory=list)
    cancel_count: int = 0

    async def solve_joint(self, request, geometry):
        self.geometry_snapshots.append(geometry)
        value = self.joint_results.pop(0)
        return Err(value) if isinstance(value, RuntimeServiceError) else Ok(value)

    async def solve_ee_pose(self, request, geometry):
        self.pose_candidates.append(request.target.name)
        self.geometry_snapshots.append(geometry)
        value = self.pose_results.pop(0)
        return Err(value) if isinstance(value, RuntimeServiceError) else Ok(value)

    async def cancel(self):
        self.cancel_count += 1
        if self.cancel_error is not None:
            return Err(self.cancel_error)
        return Ok(None)


@dataclass
class FakeRuntimeContext:
    observations: FakeObservations
    controls: FakeControls
    recovery: FakeRecovery = field(default_factory=FakeRecovery)
    geometry: FakeGeometry | None = None


def terminal(
    status: ControlResultStatus,
    *,
    revision: int = 2,
    retry_hint: RetryHint = RetryHint.DO_NOT_RETRY,
    code: str | None = None,
) -> ControlResult:
    return ControlResult(
        ticket_id="$ticket",
        status=status,
        state_revision=revision,
        retry_hint=retry_hint,
        error_code=code,
    )


def physical_provenance() -> PhysicalTrajectoryProvenance:
    return PhysicalTrajectoryProvenance(
        request_id="request-1",
        robot_instance_id="robot",
        observation_id="observation-1",
        generation=0,
        world_revision=1,
        simulation_epoch=0,
        timestamp_s=1.0,
        controller_epoch=0,
        planning_sequence=1,
        planning_environment_digest="a" * 64,
        model_id="physical-model",
        model_revision=1,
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


def direct_plan(task: str = DIRECT_JOINT_TASK, *, capabilities=frozenset()):
    compiled = compile_plugin_plan(
        config(),
        FakeCompileContext(
            locked_resource(task),
            capabilities=capabilities,
        ),
    )
    assert isinstance(compiled, Ok)
    return compiled.value


def task_runtime(plan, *, planner=None) -> AsyncTaskRuntime:
    if getattr(plan, "behaviour", None) is not None:
        plan = plan.behaviour
    return AsyncTaskRuntime(
        plan,
        planner or FakePlanner(),
    )


def runtime_store(context: FakeRuntimeContext, *, poses=None):
    return build_legacy_runtime_store(context, poses or FakePoses())


def test_async_runtime_executes_direct_task_through_control_session() -> None:
    runtime = task_runtime(direct_plan())
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([terminal(ControlResultStatus.SUCCEEDED)]),
    )

    storage = runtime_store(context)
    result = asyncio.run(runtime.run(storage))
    second = asyncio.run(runtime.run(storage))

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert runtime.state is AsyncTaskRuntimeState.SUCCEEDED
    assert len(context.controls.chunks) == 1
    chunk = context.controls.chunks[0]
    assert chunk.based_on.observation_id == "observation-1"
    assert context.observations.requested_channels == [
        runtime.plan.required_observation_channels
    ]
    assert [event.kind for event in result.value.trace] == [
        TraceEventKind.TASK_STARTED,
        TraceEventKind.ACTION_STARTED,
        TraceEventKind.MOTION_PLANNING,
        TraceEventKind.MOTION_SUBMITTED,
        TraceEventKind.MOTION_SUCCEEDED,
        TraceEventKind.ACTION_SUCCEEDED,
        TraceEventKind.TASK_SUCCEEDED,
    ]
    assert isinstance(second, Err)
    assert second.error.code is PluginRuntimeErrorCode.ALREADY_RUN


def test_async_runtime_retries_only_retryable_control_failure_from_snapshot() -> None:
    task = DIRECT_JOINT_TASK.replace(
        "max_attempts: 1",
        "max_attempts: 2",
    ).replace("enabled: false", "enabled: true")
    runtime = task_runtime(
        direct_plan(
            task,
            capabilities=frozenset({PluginCapability.SNAPSHOT_RESTORE}),
        )
    )
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1), observation(12)]),
        controls=FakeControls(
            [
                terminal(
                    ControlResultStatus.REJECTED,
                    retry_hint=RetryHint.RETRY,
                    code="STALE_OBSERVATION",
                ),
                terminal(ControlResultStatus.SUCCEEDED, revision=13),
            ]
        ),
    )

    result = asyncio.run(runtime.run(runtime_store(context)))

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert result.value.actions[0].attempts == 2
    assert len(result.value.actions[0].motions) == 2
    assert context.recovery.create_count == 1
    assert context.recovery.restore_count == 1
    assert [chunk.sequence for chunk in context.controls.chunks] == [1, 2]
    assert TraceEventKind.SNAPSHOT_RESTORED in {
        event.kind for event in result.value.trace
    }


def test_async_runtime_keeps_observation_failure_explicit() -> None:
    runtime = task_runtime(direct_plan())
    context = FakeRuntimeContext(
        observations=FakeObservations(
            [
                RuntimeServiceError(
                    "OBSERVATION_UNAVAILABLE",
                    "observation stream closed",
                    "observation",
                )
            ]
        ),
        controls=FakeControls([]),
    )

    result = asyncio.run(runtime.run(runtime_store(context)))

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    motion = result.value.actions[0].motions[0]
    assert motion.failure_origin is FailureOrigin.PORT
    assert motion.error_code == "OBSERVATION_UNAVAILABLE"
    assert context.controls.chunks == []


def test_async_runtime_rejects_nonterminal_ticket_result() -> None:
    runtime = task_runtime(direct_plan())
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([terminal(ControlResultStatus.RUNNING)]),
    )

    result = asyncio.run(runtime.run(runtime_store(context)))

    assert isinstance(result, Ok)
    motion = result.value.actions[0].motions[0]
    assert motion.status is ExecutionStatus.FAILED
    assert motion.failure_origin is FailureOrigin.PORT
    assert motion.error_code == "CONTROL_RESULT_NOT_TERMINAL"


def test_async_runtime_tries_pose_candidates_in_admitted_order() -> None:
    task = OBJECT_TASK.replace(
        "              - name: target\n",
        "              - name: first\n"
        "                position: [0.0, 0.0, 0.0]\n"
        "                quaternion: [1.0, 0.0, 0.0, 0.0]\n"
        "              - name: target\n",
    )
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(task)),
    )
    assert isinstance(compiled, Ok)
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"j1": 0.0}),
            TimedTrajectoryPoint(1.0, {"j1": 0.5}),
        )
    )
    planner = FakePlanner(
        pose_results=[
            SolveResult.no_solution("first candidate infeasible"),
            SolveResult.succeeded(trajectory),
        ]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([terminal(ControlResultStatus.SUCCEEDED)]),
        geometry=FakeGeometry([geometry_service_snapshot(compiled.value)]),
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert planner.pose_candidates == ["first", "target"]
    assert len(context.geometry.requests) == 1
    assert len(planner.geometry_snapshots) == 2
    assert all(
        snapshot.source_revision == 1
        for snapshot in planner.geometry_snapshots
    )
    motion = result.value.actions[0].motions[0]
    assert motion.candidate_name == "target"
    assert TraceEventKind.SOLVER_CANDIDATE_REJECTED in {
        event.kind for event in result.value.trace
    }


def test_async_runtime_never_drops_projected_provenance_into_legacy_control() -> None:
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(OBJECT_TASK)),
    )
    assert isinstance(compiled, Ok)
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"j1": 0.0}),
            TimedTrajectoryPoint(1.0, {"j1": 0.5}),
        ),
        provenance=physical_provenance(),
    )
    planner = FakePlanner(pose_results=[SolveResult.succeeded(trajectory)])
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([]),
        geometry=FakeGeometry([geometry_service_snapshot(compiled.value)]),
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.FAILED
    motion = result.value.actions[0].motions[0]
    assert motion.error_code == "CONTROL_PHYSICAL_PROVENANCE_UNSUPPORTED"
    assert context.controls.chunks == []


def test_async_runtime_rejects_profiled_solve_without_geometry_service() -> None:
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(OBJECT_TASK)),
    )
    assert isinstance(compiled, Ok)
    planner = FakePlanner(
        pose_results=[SolveResult.no_solution("must not be called")]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([]),
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    motion = result.value.actions[0].motions[0]
    assert motion.status is ExecutionStatus.FAILED
    assert motion.error_code == "GEOMETRY_SERVICE_REQUIRED"
    assert motion.failure_origin is FailureOrigin.PORT
    assert planner.pose_candidates == []
    assert context.controls.chunks == []


def test_async_runtime_rejects_geometry_from_another_revision_before_solve() -> None:
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(OBJECT_TASK)),
    )
    assert isinstance(compiled, Ok)
    planner = FakePlanner(
        pose_results=[SolveResult.no_solution("must not be called")]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([]),
        geometry=FakeGeometry(
            [geometry_service_snapshot(compiled.value, revision=2)]
        ),
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    motion = result.value.actions[0].motions[0]
    assert motion.status is ExecutionStatus.FAILED
    assert motion.error_code == "GEOMETRY_OBSERVATION_MISMATCH"
    assert motion.failure_origin is FailureOrigin.PORT
    assert planner.pose_candidates == []
    assert context.controls.chunks == []


@pytest.mark.parametrize(
    ("geometry_value", "error_code"),
    [
        (
            RuntimeServiceError(
                "GEOMETRY_UNAVAILABLE",
                "Geometry service is unavailable",
                "geometry",
            ),
            "GEOMETRY_UNAVAILABLE",
        ),
        (object(), "GEOMETRY_RESPONSE_INVALID"),
    ],
)
def test_async_runtime_keeps_geometry_service_failures_explicit(
    geometry_value: object,
    error_code: str,
) -> None:
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(OBJECT_TASK)),
    )
    assert isinstance(compiled, Ok)
    planner = FakePlanner(
        pose_results=[SolveResult.no_solution("must not be called")]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([]),
        geometry=FakeGeometry([geometry_value]),
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    motion = result.value.actions[0].motions[0]
    assert motion.status is ExecutionStatus.FAILED
    assert motion.error_code == error_code
    assert motion.failure_origin is FailureOrigin.PORT
    assert planner.pose_candidates == []
    assert context.controls.chunks == []


def test_async_runtime_projects_geometry_before_profiled_navigation() -> None:
    task = NAVIGATION_TASK.replace(
        "kind: navigation\n        pose:",
        "kind: navigation\n        solver_profile: default\n        pose:",
    )
    compiled = compile_plugin_plan(
        config(planner={"navigation": "planner://nav"}),
        FakeCompileContext(
            locked_resource(task),
            capabilities=frozenset({PluginCapability.NAVIGATION_PATH_COMMAND}),
        ),
    )
    assert isinstance(compiled, Ok)
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(
                0.0,
                {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0},
            ),
            TimedTrajectoryPoint(
                1.0,
                {"base_x": 1.0, "base_y": 2.0, "base_yaw": 0.0},
            ),
        )
    )
    planner = FakePlanner(joint_results=[SolveResult.succeeded(trajectory)])
    geometry = FakeGeometry([geometry_service_snapshot(compiled.value)])
    context = FakeRuntimeContext(
        observations=FakeObservations([observation(1)]),
        controls=FakeControls([terminal(ControlResultStatus.SUCCEEDED)]),
        geometry=geometry,
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert len(geometry.requests) == 1
    snapshot = planner.geometry_snapshots[0]
    assert snapshot.robot_entity_id == "robot:robot"
    assert snapshot.navigation_footprint is not None
    assert snapshot.navigation_footprint.revision == 1


@pytest.mark.skip(reason="standalone attachment Motions use the installed Mission adapter")
def test_async_runtime_adds_successfully_attached_object_to_navigation_footprint() -> None:
    task = """\
format_version: 1
name: carry_then_navigate
actions:
  - name: acquire_cube
    type: acquire
    robot: robot
    motions:
      pre_grasp: null
      grasp:
        kind: pose
        arm: arm
        target:
          name: world_to_ee
          pose:
            source: inline
            frame: object
            object: cube
            data:
              - name: target
                position: [0.0, 0.0, 0.0]
                quaternion: [1.0, 0.0, 0.0, 0.0]
          trans: []
      close:
        kind: joints
        arm: arm
        joints:
          j1: 0.0
        attachment:
          operation: attach
          object: cube
          link: gripper
  - name: navigate_with_cube
    type: navigate
    robot: robot
    motions:
      navigate:
        kind: navigation
        solver_profile: default
        pose:
          x: 1.0
          y: 2.0
          yaw: 0.0
policy:
  retry:
    max_attempts: 1
  snapshot:
    enabled: false
"""
    capabilities = frozenset(
        {
            PluginCapability.ABSOLUTE_EE_POSE_COMMAND,
            PluginCapability.ATTACHMENT_COMMAND,
            PluginCapability.NAVIGATION_PATH_COMMAND,
        }
    )
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"navigation": "planner://nav"},
        ),
        FakeCompileContext(locked_resource(task), capabilities=capabilities),
    )
    assert isinstance(compiled, Ok)
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(
                0.0,
                {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0},
            ),
            TimedTrajectoryPoint(
                1.0,
                {"base_x": 1.0, "base_y": 2.0, "base_yaw": 0.0},
            ),
        )
    )
    planner = FakePlanner(joint_results=[SolveResult.succeeded(trajectory)])
    geometry = FakeGeometry(
        [geometry_service_snapshot(compiled.value, revision=3)]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations(
            [observation(1), observation(2), observation(3)]
        ),
        controls=FakeControls(
            [
                terminal(ControlResultStatus.SUCCEEDED, revision=2),
                terminal(ControlResultStatus.SUCCEEDED, revision=3),
                terminal(ControlResultStatus.SUCCEEDED, revision=4),
            ]
        ),
        geometry=geometry,
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    snapshot = planner.geometry_snapshots[0]
    assert tuple(
        item.object_entity_id for item in snapshot.attachments
    ) == ("entity:cube",)
    assert snapshot.attachments[0].robot_link == "gripper"
    assert snapshot.navigation_footprint is not None
    assert len(snapshot.navigation_footprint.polygons) == 2


@pytest.mark.skip(reason="standalone attachment Motions use the installed Mission adapter")
def test_retry_restores_attachment_selection_and_reuses_static_geometry() -> None:
    task = """\
format_version: 1
name: place_with_retry
actions:
  - name: acquire_cube
    type: acquire
    robot: robot
    motions:
      pre_grasp: null
      grasp:
        kind: pose
        arm: arm
        target:
          name: world_to_ee
          pose:
            source: inline
            frame: object
            object: cube
            data:
              - name: target
                position: [0.0, 0.0, 0.0]
                quaternion: [1.0, 0.0, 0.0, 0.0]
          trans: []
      close:
        kind: joints
        arm: arm
        joints:
          j1: 0.0
        attachment:
          operation: attach
          object: cube
          link: gripper
  - name: place_cube
    type: place
    robot: robot
    motions:
      pre_place: null
      place:
        kind: pose
        arm: arm
        solver_profile: default
        target:
          name: world_to_ee
          pose:
            source: inline
            frame: object
            object: cube
            data:
              - name: target
                position: [0.0, 0.0, 0.0]
                quaternion: [1.0, 0.0, 0.0, 0.0]
          trans: []
      open:
        kind: joints
        arm: arm
        joints:
          j1: 1.0
        attachment:
          operation: detach
          object: cube
          link: gripper
      retreat:
        kind: pose
        arm: arm
        target:
          name: world_to_ee
          pose:
            source: inline
            frame: ee
            data:
              - name: target
                position: [0.0, 0.0, 0.1]
                quaternion: [1.0, 0.0, 0.0, 0.0]
          trans: []
policy:
  retry:
    max_attempts: 2
  snapshot:
    enabled: true
"""
    capabilities = frozenset(
        {
            PluginCapability.ABSOLUTE_EE_POSE_COMMAND,
            PluginCapability.ATTACHMENT_COMMAND,
            PluginCapability.SNAPSHOT_RESTORE,
        }
    )
    compiled = compile_plugin_plan(
        config(
            bindings={"cube": "cube"},
            planner={"manipulation": "planner://arm"},
        ),
        FakeCompileContext(locked_resource(task), capabilities=capabilities),
    )
    assert isinstance(compiled, Ok)
    trajectory = TimedTrajectory(
        (
            TimedTrajectoryPoint(0.0, {"j1": 0.0}),
            TimedTrajectoryPoint(1.0, {"j1": 0.5}),
        )
    )
    planner = FakePlanner(
        pose_results=[
            SolveResult.succeeded(trajectory),
            SolveResult.succeeded(trajectory),
        ]
    )
    geometry = FakeGeometry(
        [
            geometry_service_snapshot(compiled.value, revision=3, sequence=1),
            geometry_service_snapshot(
                compiled.value,
                revision=6,
                sequence=2,
                include_models=False,
            ),
        ]
    )
    context = FakeRuntimeContext(
        observations=FakeObservations(
            [observation(index) for index in range(1, 9)]
        ),
        controls=FakeControls(
            [
                terminal(ControlResultStatus.SUCCEEDED, revision=2),
                terminal(ControlResultStatus.SUCCEEDED, revision=3),
                terminal(ControlResultStatus.SUCCEEDED, revision=4),
                terminal(ControlResultStatus.SUCCEEDED, revision=5),
                terminal(
                    ControlResultStatus.FAILED,
                    revision=6,
                    retry_hint=RetryHint.RETRY,
                    code="TRANSIENT_CONTROL_FAILURE",
                ),
                terminal(ControlResultStatus.SUCCEEDED, revision=7),
                terminal(ControlResultStatus.SUCCEEDED, revision=8),
                terminal(ControlResultStatus.SUCCEEDED, revision=9),
            ]
        ),
        geometry=geometry,
    )

    result = asyncio.run(
        task_runtime(compiled.value, planner=planner).run(runtime_store(context))
    )

    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.SUCCEEDED
    assert result.value.actions[1].attempts == 2
    assert len(planner.geometry_snapshots) == 2
    assert all(
        tuple(item.object_entity_id for item in snapshot.attachments)
        == ("entity:cube",)
        for snapshot in planner.geometry_snapshots
    )
    assert geometry.requests[1].known_models
    assert context.recovery.restore_count == 1


def test_async_runtime_stop_before_run_is_idempotent_terminal_state() -> None:
    planner = FakePlanner()
    runtime = task_runtime(direct_plan(), planner=planner)

    stopped = asyncio.run(runtime.stop("host shutdown"))
    stopped_again = asyncio.run(runtime.stop("host shutdown"))

    assert isinstance(stopped, Ok)
    assert isinstance(stopped_again, Ok)
    assert runtime.state is AsyncTaskRuntimeState.STOPPED
    assert planner.cancel_count == 1


def test_stop_attempts_planner_cleanup_after_control_cancel_failure() -> None:
    async def scenario():
        class BlockingControls(FakeControls):
            def __init__(self) -> None:
                super().__init__([])
                self.started = asyncio.Event()
                self.released = asyncio.Event()

            async def wait(self, ticket):
                self.started.set()
                await self.released.wait()
                return Ok(
                    ControlResult(
                        ticket_id=ticket.id,
                        status=ControlResultStatus.CANCELLED,
                        state_revision=2,
                        retry_hint=RetryHint.DO_NOT_RETRY,
                        error_code="HOST_STOPPED",
                    )
                )

            async def cancel(self, ticket, behavior):
                self.released.set()
                return Err(
                    RuntimeServiceError(
                        "CONTROL_CANCEL_UNAVAILABLE",
                        "control cancel transport failed",
                        "control",
                        ticket_id=ticket.id,
                    )
                )

        planner = FakePlanner()
        runtime = task_runtime(direct_plan(), planner=planner)
        controls = BlockingControls()
        context = FakeRuntimeContext(
            observations=FakeObservations([observation(1)]),
            controls=controls,
        )
        running = asyncio.create_task(runtime.run(runtime_store(context)))
        await controls.started.wait()
        stopped = await runtime.stop("host shutdown")
        stopped_again = await runtime.stop("host shutdown")
        result = await running
        return planner, runtime, stopped, stopped_again, result

    planner, runtime, stopped, stopped_again, result = asyncio.run(scenario())

    assert isinstance(stopped, Err)
    assert stopped.error.code is PluginRuntimeErrorCode.CONTROL_CANCEL_FAILED
    assert stopped.error.cleanup_errors[0].code == "CONTROL_CANCEL_UNAVAILABLE"
    assert stopped_again == stopped
    assert planner.cancel_count == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED
    assert isinstance(result, Ok)


def test_concurrent_stop_calls_share_one_cleanup_result() -> None:
    async def scenario():
        class BlockingPlanner(FakePlanner):
            def __init__(self) -> None:
                super().__init__()
                self.started = asyncio.Event()
                self.released = asyncio.Event()

            async def cancel(self):
                self.cancel_count += 1
                self.started.set()
                await self.released.wait()
                return Ok(None)

        planner = BlockingPlanner()
        runtime = task_runtime(direct_plan(), planner=planner)
        first_task = asyncio.create_task(runtime.stop("host shutdown"))
        await planner.started.wait()
        second_task = asyncio.create_task(runtime.stop("host shutdown"))
        await asyncio.sleep(0)
        planner.released.set()
        first, second = await asyncio.gather(first_task, second_task)
        return planner, runtime, first, second

    planner, runtime, first, second = asyncio.run(scenario())

    assert isinstance(first, Ok)
    assert second == first
    assert planner.cancel_count == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED


def test_stop_during_capture_prevents_control_after_cleanup() -> None:
    async def scenario():
        @dataclass
        class BlockingObservations:
            started: asyncio.Event
            released: asyncio.Event

            async def next(self, channels):
                self.started.set()
                await self.released.wait()
                return Ok(observation(1))

        observations = BlockingObservations(asyncio.Event(), asyncio.Event())
        controls = FakeControls([])
        planner = FakePlanner()
        runtime = task_runtime(direct_plan(), planner=planner)
        context = FakeRuntimeContext(  # type: ignore[arg-type]
            observations=observations,
            controls=controls,
        )
        running = asyncio.create_task(runtime.run(runtime_store(context)))
        await observations.started.wait()
        stopped = await runtime.stop("host shutdown")
        observations.released.set()
        result = await running
        return controls, planner, runtime, stopped, result

    controls, planner, runtime, stopped, result = asyncio.run(scenario())

    assert isinstance(stopped, Ok)
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.CANCELLED
    assert controls.chunks == []
    assert planner.cancel_count == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED


def test_stop_during_planner_solve_reports_task_cancellation() -> None:
    async def scenario():
        class BlockingPlanner(FakePlanner):
            def __init__(self) -> None:
                super().__init__()
                self.started = asyncio.Event()
                self.released = asyncio.Event()

            async def solve_ee_pose(self, request, geometry):
                self.pose_candidates.append(request.target.name)
                self.geometry_snapshots.append(geometry)
                self.started.set()
                await self.released.wait()
                return Err(
                    RuntimeServiceError(
                        "PLANNER_ABORTED",
                        "planner solve was cancelled",
                        "planner",
                    )
                )

            async def cancel(self):
                self.cancel_count += 1
                self.released.set()
                return Ok(None)

        compiled = compile_plugin_plan(
            config(
                bindings={"cube": "cube"},
                planner={"manipulation": "planner://arm"},
            ),
            FakeCompileContext(locked_resource(OBJECT_TASK)),
        )
        assert isinstance(compiled, Ok)
        planner = BlockingPlanner()
        context = FakeRuntimeContext(
            observations=FakeObservations([observation(1)]),
            controls=FakeControls([]),
            geometry=FakeGeometry([geometry_service_snapshot(compiled.value)]),
        )
        runtime = task_runtime(compiled.value, planner=planner)
        running = asyncio.create_task(runtime.run(runtime_store(context)))
        await planner.started.wait()
        stopped = await runtime.stop("host shutdown")
        result = await running
        return context, planner, runtime, stopped, result

    context, planner, runtime, stopped, result = asyncio.run(scenario())

    assert isinstance(stopped, Ok)
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.CANCELLED
    assert result.value.actions[0].motions[0].error_code == "CANCELLED"
    assert context.controls.chunks == []
    assert planner.cancel_count == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED


def test_stop_during_checkpoint_creation_cancels_task_fail_closed() -> None:
    async def scenario():
        @dataclass
        class BlockingRecovery(FakeRecovery):
            started: asyncio.Event = field(default_factory=asyncio.Event)
            released: asyncio.Event = field(default_factory=asyncio.Event)

            async def create_snapshot(self):
                self.create_count += 1
                self.started.set()
                await self.released.wait()
                value = observation(1)
                return Ok(RecoverySnapshot("snapshot-1", value.basis))

        task = DIRECT_JOINT_TASK.replace(
            "max_attempts: 1",
            "max_attempts: 2",
        ).replace("enabled: false", "enabled: true")
        runtime = task_runtime(
            direct_plan(
                task,
                capabilities=frozenset({PluginCapability.SNAPSHOT_RESTORE}),
            )
        )
        recovery = BlockingRecovery()
        context = FakeRuntimeContext(
            observations=FakeObservations([]),
            controls=FakeControls([]),
            recovery=recovery,
        )
        running = asyncio.create_task(runtime.run(runtime_store(context)))
        await recovery.started.wait()
        stopped = await runtime.stop("host shutdown")
        recovery.released.set()
        result = await running
        return context, runtime, stopped, result

    context, runtime, stopped, result = asyncio.run(scenario())

    assert isinstance(stopped, Err)
    assert stopped.error.code is PluginRuntimeErrorCode.RUNTIME_STORE_STOP_FAILED
    assert stopped.error.cleanup_errors[0].code == "RECOVERY_OPERATION_IN_FLIGHT"
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.CANCELLED
    assert result.value.actions[0].attempts == 0
    assert context.controls.chunks == []
    assert runtime.state is AsyncTaskRuntimeState.STOPPED


def test_stop_during_known_restore_completion_cancels_task() -> None:
    async def scenario():
        @dataclass
        class BlockingRestoreRecovery(FakeRecovery):
            started: asyncio.Event = field(default_factory=asyncio.Event)
            released: asyncio.Event = field(default_factory=asyncio.Event)

            async def restore_snapshot(self, snapshot: RecoverySnapshot):
                self.restore_count += 1
                self.started.set()
                await self.released.wait()
                return Ok(observation(10))

        task = DIRECT_JOINT_TASK.replace(
            "max_attempts: 1",
            "max_attempts: 2",
        ).replace("enabled: false", "enabled: true")
        runtime = task_runtime(
            direct_plan(
                task,
                capabilities=frozenset({PluginCapability.SNAPSHOT_RESTORE}),
            )
        )
        recovery = BlockingRestoreRecovery()
        context = FakeRuntimeContext(
            observations=FakeObservations([observation(1)]),
            controls=FakeControls(
                [
                    terminal(
                        ControlResultStatus.REJECTED,
                        retry_hint=RetryHint.RETRY,
                        code="STALE_OBSERVATION",
                    )
                ]
            ),
            recovery=recovery,
        )
        running = asyncio.create_task(runtime.run(runtime_store(context)))
        await recovery.started.wait()
        stopped = await runtime.stop("host shutdown")
        recovery.released.set()
        result = await running
        return context, runtime, stopped, result

    context, runtime, stopped, result = asyncio.run(scenario())

    assert isinstance(stopped, Err)
    assert stopped.error.code is PluginRuntimeErrorCode.RUNTIME_STORE_STOP_FAILED
    assert stopped.error.cleanup_errors[0].code == "RECOVERY_OPERATION_IN_FLIGHT"
    assert isinstance(result, Ok)
    assert result.value.status is ExecutionStatus.CANCELLED
    assert result.value.actions[0].attempts == 1
    assert len(context.controls.chunks) == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED


def test_stop_aggregates_control_and_planner_cleanup_failures() -> None:
    async def scenario():
        @dataclass
        class BlockingStore:
            started: asyncio.Event
            released: asyncio.Event

            async def capture(self, request):
                self.started.set()
                await self.released.wait()
                return Err(
                    RuntimeServiceError(
                        "RUNTIME_STORE_STOPPING",
                        "capture cancelled by stop",
                        "storage",
                    )
                )

            async def cancel_active_control(self, behavior):
                return Err(
                    RuntimeServiceError(
                        "CONTROL_RECONCILIATION_UNAVAILABLE",
                        "control outcome is unknown",
                        "control",
                        ticket_id="ticket-1",
                        reconcile_required=True,
                    )
                )

        planner = FakePlanner(
            cancel_error=RuntimeServiceError(
                "PLANNER_CANCEL_FAILED",
                "planner did not acknowledge cancellation",
                "planner",
            )
        )
        storage = BlockingStore(asyncio.Event(), asyncio.Event())
        runtime = task_runtime(direct_plan(), planner=planner)
        running = asyncio.create_task(runtime.run(storage))  # type: ignore[arg-type]
        await storage.started.wait()
        stopped = await runtime.stop("host shutdown")
        storage.released.set()
        result = await running
        return planner, runtime, stopped, result

    planner, runtime, stopped, result = asyncio.run(scenario())

    assert isinstance(stopped, Err)
    assert stopped.error.code is PluginRuntimeErrorCode.CLEANUP_FAILED
    assert tuple(error.code for error in stopped.error.cleanup_errors) == (
        "CONTROL_RECONCILIATION_UNAVAILABLE",
        "PLANNER_CANCEL_FAILED",
    )
    assert planner.cancel_count == 1
    assert runtime.state is AsyncTaskRuntimeState.STOPPED
    assert isinstance(result, Ok)
