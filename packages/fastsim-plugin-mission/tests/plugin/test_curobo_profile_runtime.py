from __future__ import annotations

import asyncio
import copy
import json
import math
from dataclasses import replace
from pathlib import Path
from threading import Event, get_ident
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.api.planning import PLANNING_CAPTURE_SERVICE_ID
from fastsim.api.scene import PointClosureDescriptor
from fastsim.api.visualization import VISUALIZATION_SERVICE_ID
from fastsim.control import (
    ChunkStatus,
    ControlObservationRef,
    ControlValidationError,
    WorldDependencyStamp,
)
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.actions import validate_action
from fastsim_plugin_mission.task.config import ActionConfig, ActionType
from fastsim_plugin_mission.task.motions import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    JointMotion,
    MotionKind,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose import (
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
    PoseTrans,
)
from fastsim_plugin_mission.task.solver import (
    TaskSolverBackend,
    TaskSolverConfiguration,
    TaskSolverRole,
)
from fastsim_plugin_mission.task.unisolver import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    FrameId,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    Pose,
    RobotAttachmentState,
    RobotRootState,
)
from fastsim_plugin_mission.task.unisolver import Err as SolverErr
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentIdentity,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldMeshProjection,
    WorldPose,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboAttachmentSelection,
    CuroboCaptureProjection,
    RobotAlignmentSource,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from tests.plugin.test_fastsim_contract import _binding, _Events, _Targets

_MODEL_SHA256 = "b" * 64
_LAYOUT_SHA256 = "c" * 64
_ROOT_POSITION_M = (6.25, -4.5, 0.75)


def _yaw_quaternion_wxyz(yaw: float) -> tuple[float, float, float, float]:
    return (math.cos(yaw * 0.5), 0.0, 0.0, math.sin(yaw * 0.5))


def _pose(
    position_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
    quaternion_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
    *,
    frame_id: str = "frame.world",
) -> SimpleNamespace:
    w, x, y, z = quaternion_wxyz
    return SimpleNamespace(
        frame_id=frame_id,
        xyz_m=position_m,
        quat_xyzw=(x, y, z, w),
    )


def _pose_target(_name: str, pose: PoseConfig) -> PoseTarget:
    return PoseTarget("world_to_ee", pose)


def _alignment_source() -> RobotAlignmentSource:
    return RobotAlignmentSource(
        _MODEL_SHA256,
        _LAYOUT_SHA256,
        "base_link",
        ("joint1", "joint2"),
        (CollisionSphereTemplate("base_link/sphere_0", "base_link", (0.0, 0.0, 0.0), 0.1),),
    )


def _planning(
    target,
    *,
    arm_positions: tuple[float, float] = (0.4, 0.5),
    carrier_position: tuple[float, float, float] = (6.25, -4.5, math.pi - 1.0e-8),
    root_yaw: float | None = None,
    carrier_units: tuple[str, str, str] = ("m", "m", "rad"),
    carrier_velocities: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gripper_position: float = -0.7,
    gripper_velocity: float = 0.0,
) -> SimpleNamespace:
    root_quaternion = _yaw_quaternion_wxyz(carrier_position[2] if root_yaw is None else root_yaw)
    joints = (
        SimpleNamespace(authored_name="base_x", joint_id="canonical.base_x", position_unit="m"),
        SimpleNamespace(authored_name="joint2", joint_id="canonical.joint2", position_unit="rad"),
        SimpleNamespace(authored_name="base_yaw", joint_id="canonical.base_yaw", position_unit="rad"),
        SimpleNamespace(authored_name="base_y", joint_id="canonical.base_y", position_unit="m"),
        SimpleNamespace(authored_name="joint1", joint_id="canonical.joint1", position_unit="rad"),
        SimpleNamespace(
            authored_name="gripper_leader",
            joint_id="canonical.gripper_leader",
            position_unit="rad",
        ),
    )
    for joint in joints:
        joint.lower = None
        joint.upper = None
    scene_state = SimpleNamespace(
        sequence=7,
        world_revision=7,
        catalog_revision=3,
        attachment_revision=2,
        entity_states=(
            SimpleNamespace(
                entity_id="robots.arm",
                pose=_pose(_ROOT_POSITION_M, root_quaternion),
            ),
        ),
        link_states=(
            SimpleNamespace(
                link_id="links.arm.base",
                pose=_pose(_ROOT_POSITION_M, root_quaternion),
            ),
        ),
        articulation_states=(
            SimpleNamespace(
                entity_id="robots.arm",
                joint_ids=(
                    "canonical.base_x",
                    "canonical.joint2",
                    "canonical.base_yaw",
                    "canonical.base_y",
                    "canonical.joint1",
                    "canonical.gripper_leader",
                ),
                positions=(
                    carrier_position[0],
                    arm_positions[1],
                    carrier_position[2],
                    carrier_position[1],
                    arm_positions[0],
                    gripper_position,
                ),
                velocities=(
                    carrier_velocities[0],
                    0.02,
                    carrier_velocities[2],
                    carrier_velocities[1],
                    0.01,
                    gripper_velocity,
                ),
                position_units=(
                    carrier_units[0],
                    "rad",
                    carrier_units[2],
                    carrier_units[1],
                    "rad",
                    "rad",
                ),
            ),
        ),
        attachments=(),
    )
    return SimpleNamespace(
        capture_id="capture-curobo-same-state",
        run_id="run-curobo",
        plan_digest="a" * 64,
        generation=1,
        plugin_instance_id="mission",
        session_id="session-curobo",
        profile="collision-aware",
        publication=SimpleNamespace(sim_tick=7),
        dependency=WorldDependencyStamp(
            1,
            "scene-7",
            "collision-7",
            (("geometry", "geometry-7"),),
        ),
        observation_ref=ControlObservationRef(
            run_id="run-curobo",
            generation=1,
            sim_tick=7,
            sim_time_s=0.07,
            sequence=7,
            captured_monotonic_ns=7,
            schema_version="fastsim.observation/1",
        ),
        targets=(target.descriptor,),
        scene_catalog=SimpleNamespace(
            articulations=(SimpleNamespace(entity_id="robots.arm", joints=joints),),
            point_closures=(),
            links=(),
        ),
        scene_state=scene_state,
        frame_catalog=SimpleNamespace(frames=()),
        frame_transforms=(),
        geometry_catalog=SimpleNamespace(geometry_revision=5),
        geometry_transforms=SimpleNamespace(transform_revision=6, transforms=()),
        geometry_resources=(),
        object_angular_tolerances=(),
    )


def _projection(
    source: RobotAlignmentSource,
    *,
    carrier_yaw: float = math.pi - 1.0e-8,
    collision_world: CollisionWorld | None = None,
) -> CuroboCaptureProjection:
    frame = FrameId("frame.world")
    root_quaternion = _yaw_quaternion_wxyz(carrier_yaw)
    root = RobotRootState(
        "robots.arm",
        Pose(frame, _ROOT_POSITION_M, root_quaternion),
        revision=7,
    )
    identity = AlignmentIdentity(frame.value, source.model_sha256, source.joint_layout_sha256)
    root_pose = WorldPose(_ROOT_POSITION_M, root_quaternion)
    world = collision_world or CollisionWorld.empty(frame, revision=7)
    collision_ids = tuple(
        sorted(collision.collision_id for item in world.objects for link in item.links for collision in link.collisions)
    )
    obstacle_meshes = tuple(
        WorldMeshProjection(
            collision_id,
            "a" * 64,
            ((0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.0, 0.1, 0.0)),
            ((0, 1, 2),),
        )
        for collision_id in collision_ids
    )
    simulation = SimulationAlignmentFacts(
        identity=identity,
        joint_state_sha256="d" * 64,
        solver_root_world_pose=root_pose,
        link_world_poses=(LinkPoseFact("base_link", root_pose),),
        sphere_templates=source.sphere_templates,
        expected_obstacle_ids=collision_ids,
        obstacle_meshes=obstacle_meshes,
    )
    return CuroboCaptureProjection(
        collision_world=world,
        robot_root=root,
        native_filter_root=root,
        attachments=RobotAttachmentState.empty("robots.arm", revision=7),
        simulator_alignment=simulation,
        geometry_evidence=(),
        excluded_payload_entity_ids=(),
    )


def _curobo_facts(
    source: RobotAlignmentSource,
    root_pose: WorldPose,
    simulation: SimulationAlignmentFacts | None = None,
    disabled_collision_ids: frozenset[str] = frozenset(),
) -> CuroboAlignmentFacts:
    identity = AlignmentIdentity("frame.world", source.model_sha256, source.joint_layout_sha256)
    expected = () if simulation is None else simulation.expected_obstacle_ids
    admitted = tuple(collision_id for collision_id in expected if collision_id not in disabled_collision_ids)
    excluded = tuple(collision_id for collision_id in expected if collision_id in disabled_collision_ids)
    source_meshes = {} if simulation is None else {item.geometry_id: item for item in simulation.obstacle_meshes}
    return CuroboAlignmentFacts(
        identity=identity,
        joint_state_sha256="d" * 64,
        solver_root_world_pose=root_pose,
        link_world_poses=(LinkPoseFact("base_link", root_pose),),
        collision_spheres=(
            WorldCollisionSphere(
                "base_link/sphere_0",
                "base_link",
                root_pose.position_m,
                0.1,
            ),
        ),
        obstacle_meshes=tuple(source_meshes[item] for item in admitted),
        admitted_obstacle_ids=admitted,
        excluded_obstacle_ids=excluded,
    )


class _RevalidationLease:
    expires_at_monotonic_ns = 10**18

    def __init__(self, planned, validated) -> None:
        self.validated_at = validated
        self.submission = SimpleNamespace(
            handle_id="arm-submission-1",
            run_id=planned.run_id,
            generation=planned.generation,
            session_id=planned.session_id,
            plugin_instance_id=planned.plugin_instance_id,
        )
        self.result = SimpleNamespace(
            run_id=planned.run_id,
            generation=planned.generation,
            session_id=planned.session_id,
            planned_from_capture_id=planned.capture_id,
            validated_at_capture_id=validated.capture_id,
            expected_motion_entities=("robots.arm",),
            dependency=validated.dependency,
            validated_observation_ref=validated.observation_ref,
            revalidation_digest="e" * 64,
        )
        self.provenance_details = {
            "schema_version": "fastsim-planning-dependency/1",
            "revalidation_digest": self.result.revalidation_digest,
        }
        self.closed = False

    async def heartbeat(self) -> int:
        return self.expires_at_monotonic_ns

    async def resolve_resource(self, ref, *, timeout=None):
        raise AssertionError((ref, timeout))

    async def close(self) -> None:
        self.closed = True


class _Lease:
    expires_at_monotonic_ns = 10**18

    def __init__(self, planning) -> None:
        self.view = planning
        self.closed = False
        self.revalidation_calls = []
        validated = SimpleNamespace(**vars(planning))
        validated.capture_id = "capture-curobo-validated"
        validated.publication = SimpleNamespace(sim_tick=8)
        validated.observation_ref = ControlObservationRef(
            run_id=planning.run_id,
            generation=planning.generation,
            sim_tick=8,
            sim_time_s=0.08,
            sequence=8,
            captured_monotonic_ns=8,
            schema_version="fastsim.observation/1",
        )
        self.revalidation = _RevalidationLease(planning, validated)

    async def heartbeat(self) -> int:
        return self.expires_at_monotonic_ns

    async def resolve_resource(self, ref, *, timeout=None):
        raise AssertionError((ref, timeout))

    async def resolve_many(self, refs=None, *, timeout=None):
        raise AssertionError((refs, timeout))

    async def revalidate(self, *, expected_motion_entities=(), timeout=None):
        self.revalidation_calls.append((expected_motion_entities, timeout))
        return self.revalidation

    async def close(self) -> None:
        self.closed = True


class _PlanningService:
    service_id = PLANNING_CAPTURE_SERVICE_ID

    def __init__(self, lease: _Lease) -> None:
        self.lease = lease
        self.calls: list[tuple[str, bool | None, float | None]] = []

    async def capture(self, *, session_id: str, geometry=None, timeout=None):
        self.calls.append((session_id, geometry, timeout))
        return self.lease


class _ControlSubmission:
    def __init__(self, result) -> None:
        self.result = result
        self.execution = SimpleNamespace(done=True, chunk_id=result.chunk_id)

    async def wait_admitted_async(self, timeout=None):
        return SimpleNamespace(timeout=timeout)

    async def wait_result_async(self, timeout=None):
        return self.result


class _ControlSession:
    session_id = "session-curobo"
    run_id = "run-curobo"

    def __init__(self) -> None:
        self.submissions = []

    async def submit(self, chunk, *, planning_submission=None):
        self.submissions.append((chunk, planning_submission))
        observation = ControlObservationRef(
            run_id=chunk.run_id,
            generation=chunk.generation,
            sim_tick=9,
            sim_time_s=0.09,
            sequence=9,
            captured_monotonic_ns=9,
            schema_version="fastsim.observation/1",
        )
        return _ControlSubmission(
            SimpleNamespace(
                chunk_id=chunk.chunk_id,
                status=ChunkStatus.SUCCEEDED,
                planned_frames=sum(len(track.frames) for track in chunk.tracks),
                applied_frames=sum(len(track.frames) for track in chunk.tracks),
                reason_code="control.controller_converged",
                final_observation=observation,
            )
        )


class _CancellationTicket:
    async def async_result(self, timeout=None):
        return timeout


class _CancellationSubmission:
    def __init__(self) -> None:
        self.execution = SimpleNamespace(done=False, chunk_id="mission-arm-cancel")
        self.drained = False

    async def wait_admitted_async(self, timeout=None):
        return timeout

    async def wait_result_async(self, timeout=None):
        self.drained = True
        return SimpleNamespace(
            chunk_id=self.execution.chunk_id,
            status=ChunkStatus.CANCELLED,
            reason_code="control.cancelled",
            final_observation=None,
        )


class _CancellationSession:
    session_id = "session-curobo"

    def __init__(self) -> None:
        self.submit_started = asyncio.Event()
        self.submit_release = asyncio.Event()
        self.submission = _CancellationSubmission()
        self.cancel_calls = []

    async def submit(self, chunk, *, planning_submission=None):
        self.submit_started.set()
        await self.submit_release.wait()
        self.chunk = chunk
        self.planning_submission = planning_submission
        return self.submission

    async def cancel(self, chunk_id, timeout=None):
        self.cancel_calls.append((chunk_id, timeout))
        self.submission.execution.done = True
        return _CancellationTicket()


class _AdmissionDrainCancellationSubmission:
    def __init__(self) -> None:
        self.execution = SimpleNamespace(done=False, chunk_id="mission-arm-admission-drain")
        self.drain_started = asyncio.Event()
        self.result_calls = 0
        self.drained = False

    async def wait_admitted_async(self, timeout=None):
        raise ControlValidationError("authority rejected the arm chunk")

    async def wait_result_async(self, timeout=None):
        self.result_calls += 1
        if self.result_calls == 1:
            self.drain_started.set()
            await asyncio.Event().wait()
        self.drained = True
        return SimpleNamespace(
            chunk_id=self.execution.chunk_id,
            status=ChunkStatus.CANCELLED,
            reason_code="control.cancelled",
            final_observation=None,
        )


class _AdmissionDrainCancellationSession:
    session_id = "session-curobo"

    def __init__(self) -> None:
        self.submission = _AdmissionDrainCancellationSubmission()
        self.cancel_calls = []

    async def submit(self, chunk, *, planning_submission=None):
        return self.submission

    async def cancel(self, chunk_id, timeout=None):
        self.cancel_calls.append((chunk_id, timeout))
        self.submission.execution.done = True
        return _CancellationTicket()


class _Visualization:
    service_id = VISUALIZATION_SERVICE_ID

    def __init__(self) -> None:
        self.primitives = ()
        self.cleared_groups = []
        self.metrics = []
        self.events = []

    def publish(self, primitives, **_kwargs):
        self.primitives = tuple(primitives)
        return SimpleNamespace(
            accepted_count=len(self.primitives),
            dropped_count=0,
            budget_exceeded=False,
            sink_failures=(),
        )

    def clear(self, *, group=None, **_kwargs):
        self.cleared_groups.append(group)
        cleared_count = len(self.primitives)
        self.primitives = ()
        return SimpleNamespace(cleared_count=cleared_count)

    def metric(self, series_id, value, **kwargs):
        self.metrics.append((series_id, value, kwargs))
        return SimpleNamespace(series_id=series_id)

    def event(self, event_id, message, **kwargs):
        self.events.append((event_id, message, kwargs))
        return SimpleNamespace(event_id=event_id)


class _SolverSession:
    def __init__(
        self,
        source: RobotAlignmentSource,
        root_pose: WorldPose,
        *,
        failure: bool = False,
    ) -> None:
        self.source = source
        self.root_pose = root_pose
        self.failure = failure
        self.contexts = []
        self.requests = []
        self.alignment_requests = []
        self.trajectories = []
        self.calls = []
        self.lock_updates: list[tuple[tuple[str, float], ...]] = []
        self.locked_joint_positions: tuple[tuple[str, float], ...] = ()

    def configure_motion(self, profile, motion):
        return self.apply_arm_locked_joint_positions(profile, tuple(sorted(motion.held_positions.items())))

    def arm_alignment_source(self, profile):
        assert profile == "left_curobo"
        self.calls.append("alignment_source")
        return SolverOk(self.source)

    def arm_locked_joint_positions(self, profile):
        assert profile == "left_curobo"
        return SolverOk(self.locked_joint_positions)

    def apply_arm_locked_joint_positions(self, profile, positions):
        assert profile == "left_curobo"
        self.calls.append("apply_locked_joint_positions")
        self.lock_updates.append(positions)
        changed = positions != self.locked_joint_positions
        self.locked_joint_positions = positions
        return SolverOk(changed)

    def apply_arm_context(self, profile, context):
        self.calls.append("apply_context")
        self.contexts.append((profile, context))
        return SolverOk(None)

    def plan_to_joints(self, profile, request):
        self.calls.append("plan_to_joints")
        self.requests.append((profile, request))
        if self.failure:
            return SolverErr(SimpleNamespace(message="cspace failed", backend_code="infeasible"))
        trajectory = JointTrajectory(
            request.start_state.frame_id,
            request.start_state.joint_names,
            (request.start_state.position, request.goal_state.position),
            dt=0.1,
        )
        self.trajectories.append(trajectory)
        return SolverOk(MotionPlanResult(PlanStatus.SUCCESS, trajectory))

    def plan_to_pose(self, profile, request):
        self.calls.append("plan_to_pose")
        self.requests.append((profile, request))
        if self.failure:
            return SolverErr(SimpleNamespace(message="pose failed", backend_code="infeasible"))
        trajectory = JointTrajectory(
            request.start_state.frame_id,
            request.start_state.joint_names,
            (request.start_state.position, (0.6, *request.start_state.position[1:])),
            dt=0.1,
        )
        self.trajectories.append(trajectory)
        return SolverOk(
            MotionPlanResult(
                PlanStatus.SUCCESS,
                trajectory,
                selected_goal_index=0,
            )
        )

    def capture_arm_alignment_facts(self, profile, request, simulation):
        self.calls.append("capture_alignment_facts")
        self.alignment_requests.append((profile, request, simulation))
        return SolverOk(
            _curobo_facts(
                self.source,
                self.root_pose,
                simulation,
                request.collision_policy.disabled_collision_ids,
            )
        )


class _BaseAxisTrajectorySolverSession(_SolverSession):
    def plan_to_joints(self, profile, request):
        self.calls.append("plan_to_joints")
        self.requests.append((profile, request))
        return SolverOk(
            MotionPlanResult(
                PlanStatus.SUCCESS,
                JointTrajectory(
                    request.start_state.frame_id,
                    (*request.start_state.joint_names, "base_x"),
                    (
                        (*request.start_state.position, 0.0),
                        (*request.goal_state.position, 0.0),
                    ),
                    dt=0.1,
                ),
            )
        )


class _MotionPlanFailureSolverSession(_SolverSession):
    def __init__(self, source, root_pose, result: MotionPlanResult) -> None:
        super().__init__(source, root_pose)
        self.result = result

    def plan_to_joints(self, profile, request):
        self.calls.append("plan_to_joints")
        self.requests.append((profile, request))
        return SolverOk(self.result)

    def plan_to_pose(self, profile, request):
        self.calls.append("plan_to_pose")
        self.requests.append((profile, request))
        return SolverOk(self.result)


def _target(
    arm_positions: tuple[float, float] = (0.4, 0.5),
) -> mission_module._MissionTargetState:
    descriptor = _Targets().descriptors[0]
    return mission_module._MissionTargetState(
        actor="arm",
        entity_id="robots.arm",
        group="arm",
        controller_id="joint.passthrough@1",
        command_space_id="joint.position@1",
        joint_ids=("joint1", "joint2"),
        positions=arm_positions,
        position_units=("rad", "rad"),
        descriptor=descriptor,
        spawn_xyz_m=(0.0, 0.0, 0.0),
        spawn_yaw=0.0,
    )


def _grasp_collision_world(*, target_has_geometry: bool = True) -> CollisionWorld:
    frame = FrameId("frame.world")
    target_links = (
        (
            CollisionLink(
                "objects.mug::base",
                (
                    CollisionElement(
                        "mug/collision/handle",
                        Cuboid((0.04, 0.02, 0.04)),
                    ),
                    CollisionElement(
                        "mug/collision/body",
                        Cuboid((0.08, 0.08, 0.12)),
                    ),
                ),
            ),
        )
        if target_has_geometry
        else ()
    )
    target = CollisionObject(
        "objects.mug",
        Pose(frame, (0.6, 0.0, 0.8), (1.0, 0.0, 0.0, 0.0)),
        target_links,
    )
    counter = CollisionObject(
        "objects.counter",
        Pose(frame, (0.0, 0.0, 0.7), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "objects.counter::base",
                (
                    CollisionElement(
                        "counter/collision/top",
                        Cuboid((1.0, 1.0, 0.1)),
                    ),
                ),
            ),
        ),
    )
    return CollisionWorld(frame, 7, (target, counter))


def _profiled_pose_motion(name: str) -> PoseMotion:
    return PoseMotion(
        name,
        MotionKind.POSE,
        "arm",
        _pose_target(
            name,
            PoseConfig(
                PoseSource.INLINE,
                PoseFrame.WORLD,
                (
                    PoseEntry(
                        "candidate",
                        (0.6, 0.0, 0.8),
                        (1.0, 0.0, 0.0, 0.0),
                    ),
                ),
            ),
        ),
        solver_profile="left_curobo", ee="arm"
    )


async def _configured_plugin(
    monkeypatch,
    tmp_path,
    *,
    arm_positions: tuple[float, float] = (0.4, 0.5),
    carrier_position: tuple[float, float, float] = (6.25, -4.5, math.pi - 1.0e-8),
    root_yaw: float | None = None,
    carrier_units: tuple[str, str, str] = ("m", "m", "rad"),
    carrier_velocities: tuple[float, float, float] = (0.0, 0.0, 0.0),
    gripper_position: float = -0.7,
    gripper_velocity: float = 0.0,
    locked_joints: dict[str, float] | None = None,
    motion_plan_max_attempts: int = 30,
    failure: bool = False,
):
    plugin = plugin_factory().create(_binding())
    target = _target(arm_positions)
    planning = _planning(
        target,
        arm_positions=arm_positions,
        carrier_position=carrier_position,
        root_yaw=root_yaw,
        carrier_units=carrier_units,
        carrier_velocities=carrier_velocities,
        gripper_position=gripper_position,
        gripper_velocity=gripper_velocity,
    )
    lease = _Lease(planning)
    source = replace(_alignment_source(), joint_ids=tuple(dict.fromkeys(("joint1", "joint2", *(locked_joints or {})))))
    projection = _projection(
        source,
        carrier_yaw=carrier_position[2] if root_yaw is None else root_yaw,
    )
    solver = _SolverSession(
        source,
        projection.simulator_alignment.solver_root_world_pose,
        failure=failure,
    )
    service = _PlanningService(lease)

    async def capture_projection(*args, **kwargs):
        assert [topic for topic, _ in plugin._events.events] == ["mission.curobo.locked_state.verified"]
        assert args[0] is planning
        assert args[1] is lease
        assert kwargs["robot_entity_id"] == "robots.arm"
        assert kwargs["alignment_source"] is source
        assert kwargs["timeout"] == 30.0
        return projection

    monkeypatch.setattr(mission_module, "capture_curobo_projection", capture_projection)
    plugin._planning = service
    plugin._session = _ControlSession()
    plugin._solver_session = solver
    locks = dict(locked_joints or {})
    solver.locked_joint_positions = tuple(sorted(locks.items()))
    from fastsim_plugin_mission_test_support.solvers import model_fixture
    model, motion_profile = model_fixture(locks=locks)
    plugin._motion_hold_captures = {}
    plugin._solver_configuration = TaskSolverConfiguration(
        solvers=(
            TaskSolverBackend(
                key="left_curobo",
                robot_model=model, motion=motion_profile,
                backend="curobo",
                role=TaskSolverRole.ARM,
                config=CuroboConfig(
                    robot_config={
                        "robot_cfg": {
                            "kinematics": {
                                "base_link": "base_link",
                                "cspace": {"joint_names": ["joint1", "joint2"]},
                            }
                        }
                    },
                    locked_joints=locks,
                    motion_plan_max_attempts=motion_plan_max_attempts,
                ),
            ),
        ),
        profiles=(),
    )
    plugin._embedded_base_contracts = {
        "robots.arm": mission_module._EmbeddedBaseContract(
            ("base_x", "base_y", "base_yaw"),
            ("m", "m", "rad"),
        )
    }
    plugin._curobo_mesh_root = tmp_path / "meshes"
    plugin._entity_scales = NavigationEntityScales({"robots.arm": 1.0})
    plugin._events = _Events()
    plugin._visualization = _Visualization()
    return plugin, target, lease, service, solver


@pytest.mark.parametrize("debug_draw", [True, False])
@pytest.mark.parametrize("accepted", [True, False])
def test_profiled_alignment_observation_needs_no_filesystem_and_preserves_gate(
    monkeypatch, tmp_path, accepted, debug_draw,
):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._debug_draw = debug_draw
        if not accepted:
            solver.root_pose = replace(solver.root_pose, position_m=(100.0, 0.0, 0.0))
        original_observe = plugin._observe_curobo_alignment
        reports = []

        def forbidden_filesystem(*_args, **_kwargs):
            pytest.fail("alignment observation must not create offline collision artifacts")

        async def observe(profile, sample, report, render):
            reports.append(report)
            with monkeypatch.context() as filesystem:
                filesystem.setattr(Path, "mkdir", forbidden_filesystem)
                filesystem.setattr(Path, "open", forbidden_filesystem)
                await original_observe(profile, sample, report, render)

        monkeypatch.setattr(plugin, "_observe_curobo_alignment", observe)
        motion = JointMotion(
            "observe-without-export", MotionKind.JOINTS, "arm",
            dict(zip(target.joint_ids, target.positions, strict=True)),
            solver_profile="left_curobo",
        )
        if accepted:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert len(solver.requests) == 1
            assert bool(plugin._visualization.cleared_groups) is debug_draw
        else:
            with pytest.raises(mission_module.PluginContractError, match="fixed acceptance thresholds"):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert not solver.requests
            assert bool(plugin._visualization.primitives) is debug_draw
        assert len(reports) == 1 and reports[0].accepted is accepted
        assert len(plugin._visualization.metrics) == int(debug_draw)
        assert lease.closed
        assert all(topic != "mission.curobo.alignment.artifact" for topic, _ in plugin._events.events)

    asyncio.run(scenario())


@pytest.mark.parametrize("velocity", [-0.020001, 0.020001])
@pytest.mark.parametrize("close_failure", [False, True, "cancel"])
def test_nonstationary_c0_is_rejected_before_locked_model_binding_or_projection(
    monkeypatch, tmp_path, velocity, close_failure,
):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_velocities=(0.0, velocity, 0.0),
        )
        carrier = ("base_x", "base_y", "base_yaw")
        target = replace(target, joint_ids=(*carrier, *target.joint_ids),
                         position_units=("m", "m", "rad", *target.position_units),
                         positions=(0.0, 0.0, 0.0, *target.positions))
        plugin._planned_carrier_joints = {("left_curobo", target.actor, target.group): carrier}
        declaration = plugin._solver_configuration.solvers[0]
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(
            replace(declaration, robot_model=replace(declaration.robot_model, planar_joints=carrier)),
        ))
        lease.view.geometry_transforms.world_frame_id = "frame.world"

        async def wait_for_progress(after):
            assert lease.closed and after is lease.view.observation_ref

        monkeypatch.setattr(plugin, "_wait_for_carrier_settle", wait_for_progress)

        async def forbidden_projection(*_args, **_kwargs):
            raise AssertionError("known-invalid C0 must not materialize the collision world")

        monkeypatch.setattr(mission_module, "capture_curobo_projection", forbidden_projection)
        motion = JointMotion("moving-base", MotionKind.JOINTS, "arm", {"joint1": 0.6},
                             solver_profile="left_curobo")
        if close_failure:
            async def fail_close():
                lease.closed = True
                if close_failure == "cancel":
                    raise asyncio.CancelledError("lease close cancelled")
                raise RuntimeError("lease close failed")
            monkeypatch.setattr(lease, "close", fail_close)
        error = asyncio.CancelledError if close_failure == "cancel" else mission_module.PluginContractError
        message = ("lease close cancelled" if close_failure == "cancel" else
                   "retry is unsafe" if close_failure else "C0 capture requires a stationary base")
        with pytest.raises(error, match=message):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert len(service.calls) == (1 if close_failure else mission_module._CAPTURE_STALE_RETRY_LIMIT + 1)
        assert solver.calls == solver.lock_updates == []
        assert plugin._session.submissions == []
        assert plugin._retained_thread_tasks == set()
        assert lease.closed

    asyncio.run(scenario())


@pytest.mark.parametrize("velocity", [
    -0.02, -0.01374, -0.005, -0.002314799465239048, -0.0013,
    0.0, 0.0013, 0.002314799465239048, 0.005, 0.01374, 0.02,
])
def test_c0_precheck_preserves_inclusive_threshold_and_canonical_joint_mapping(monkeypatch, tmp_path, velocity):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_velocities=(0.0, velocity, 0.0),
        )
        carrier = ("base_x", "base_y", "base_yaw")
        target = replace(target, joint_ids=(*carrier, *target.joint_ids),
                         position_units=("m", "m", "rad", *target.position_units),
                         positions=(0.0, 0.0, 0.0, *target.positions))
        lease.view.geometry_transforms.world_frame_id = "frame.world"
        acquired, heartbeat, planning, _ = await plugin._capture_profiled_arm_source(
            planning_service=service, control_session=plugin._session, target=target,
            solver_profile="left_curobo", planned_carrier_joint_ids=carrier,
        )
        try:
            assert acquired is lease and planning is lease.view
            assert solver.calls == ["apply_locked_joint_positions"]
        finally:
            await plugin._close_planning_lease(heartbeat, acquired)
        assert lease.closed

    asyncio.run(scenario())


@pytest.mark.parametrize("corruption", ["units", "duplicate", "missing", "nonfinite"])
def test_c0_precheck_rejects_invalid_captured_axes_before_model_binding(monkeypatch, tmp_path, corruption):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(monkeypatch, tmp_path)
        carrier = ("base_x", "base_y", "base_yaw")
        target = replace(target, joint_ids=(*carrier, *target.joint_ids),
                         position_units=("m", "m", "rad", *target.position_units),
                         positions=(0.0, 0.0, 0.0, *target.positions))
        lease.view.geometry_transforms.world_frame_id = "frame.world"
        state = lease.view.scene_state.articulation_states[0]
        if corruption == "units":
            state.position_units = ("rad", *state.position_units[1:])
        elif corruption == "duplicate":
            state.joint_ids = (state.joint_ids[1], *state.joint_ids[1:])
        elif corruption == "missing":
            state.velocities = state.velocities[:-1]
        else:
            state.velocities = (float("nan"), *state.velocities[1:])
        with pytest.raises((mission_module.PluginContractError, ValueError)):
            await plugin._capture_profiled_arm_source(
                planning_service=service, control_session=plugin._session, target=target,
                solver_profile="left_curobo", planned_carrier_joint_ids=carrier,
            )
        assert solver.calls == solver.lock_updates == []
        assert lease.closed

    asyncio.run(scenario())


def test_profiled_pre_grasp_keeps_empty_request_collision_policy(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, _lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            motion_plan_max_attempts=3,
        )
        projection = _projection(
            solver.source,
            collision_world=_grasp_collision_world(),
        )

        async def capture_projection(*_args, **_kwargs):
            return projection

        monkeypatch.setattr(
            mission_module,
            "capture_curobo_projection",
            capture_projection,
        )
        motion = _profiled_pose_motion("pre_grasp")

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
            pose_candidates=motion.target.pose.data,
        )

        visualization = plugin._visualization
        assert isinstance(visualization, _Visualization)
        assert len(visualization.cleared_groups) == 1
        assert visualization.primitives == ()

        request = solver.requests[0][1]
        assert request.options.max_attempts == 3
        assert request.options.timeout_s == 30.0
        alignment_request = solver.alignment_requests[0][1]
        assert request.collision_policy.disabled_collision_ids == frozenset()
        assert alignment_request.collision_policy == request.collision_policy
        assert outcome.postprocess_payload is not None
        assert outcome.postprocess_payload["collision_policy"]["disabled_collision_id_count"] == 0
        sample = next(payload for topic, payload in plugin._events.events if topic == "mission.curobo.alignment.sample")
        assert sample["excluded_obstacle_ids"] == ()
        assert sample["admitted_obstacle_ids"] == (
            "counter/collision/top",
            "mug/collision/body",
            "mug/collision/handle",
        )

    asyncio.run(scenario())


def test_curobo_attachment_motion_is_explicit_and_independent_of_physical_state(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, _lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
        )
        plugin._attachment_entity_ids = {"mug": "objects.mug"}
        observed_selections: list[tuple[object, ...]] = []

        async def capture_projection(*_args, **kwargs):
            observed_selections.append(kwargs["attachment_selections"])
            return _projection(solver.source)

        monkeypatch.setattr(
            mission_module,
            "capture_curobo_projection",
            capture_projection,
        )
        attach = CuroboAttachmentMotion(
            name="change",
            kind=MotionKind.CUROBO_ATTACHMENT,
            solver_profile="left_curobo",
            operation=AttachmentOperation.ATTACH,
            object="mug", robot="robot"
        )
        assert not hasattr(attach, "arm")
        assert attach.link is None

        await plugin._execute_curobo_attachment_motion(
            action_name="add-mug-to-curobo",
            motion=attach,
            target=target,
            ordinal=4,
        )
        assert observed_selections[0][0].object_entity_id == "objects.mug"
        assert plugin._curobo_attachment_selections["left_curobo"].object_entity_id == "objects.mug"

        await plugin._execute_curobo_attachment_motion(
            action_name="remove-mug-from-curobo",
            motion=replace(attach, operation=AttachmentOperation.DETACH),
            target=target,
            ordinal=7,
        )
        assert observed_selections[1] == ()
        assert plugin._curobo_attachment_selections == {}
        settled = [
            payload
            for topic, payload in plugin._events.events
            if topic == "mission.curobo_attachment.settled"
        ]
        assert [payload["operation"] for payload in settled] == ["attach", "detach"]

    asyncio.run(scenario())


@pytest.mark.parametrize("operation", [AttachmentOperation.ATTACH, AttachmentOperation.DETACH])
@pytest.mark.parametrize("stage", ["apply_arm_context", "capture_arm_alignment_facts"])
@pytest.mark.parametrize("outcome", ["success", "failure", "cancel"])
def test_curobo_attachment_context_keeps_loop_responsive_and_drains_before_cleanup(
    monkeypatch, tmp_path, operation, stage, outcome,
):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._attachment_entity_ids = {"mug": "objects.mug"}
        if operation is AttachmentOperation.DETACH:
            plugin._curobo_attachment_selections["left_curobo"] = CuroboAttachmentSelection("objects.mug")
        original_selections = dict(plugin._curobo_attachment_selections)
        loop = asyncio.get_running_loop()
        loop_thread = get_ident()
        entered = asyncio.Event()
        cancelled = asyncio.Event()
        release = Event()
        finished = Event()
        original_stage = getattr(solver, stage)
        original_close = lease.close

        async def capture_projection(*_args, **_kwargs):
            return _projection(solver.source)

        def blocking_stage(*args):
            assert get_ident() != loop_thread, "solver synchronization must run off the event loop"
            loop.call_soon_threadsafe(entered.set)
            assert release.wait(5.0), "test did not release solver synchronization"
            try:
                if outcome == "failure":
                    return SolverErr(SimpleNamespace(message="attachment synchronization failed"))
                return original_stage(*args)
            finally:
                finished.set()

        def cancel_active(*, profile):
            assert profile == "left_curobo"
            assert get_ident() == loop_thread
            cancelled.set()
            return SolverOk(None)

        async def close_after_worker():
            assert finished.is_set(), "planning lease must outlive the retained solver worker"
            await original_close()

        monkeypatch.setattr(mission_module, "capture_curobo_projection", capture_projection)
        monkeypatch.setattr(solver, stage, blocking_stage)
        monkeypatch.setattr(solver, "cancel_active", cancel_active, raising=False)
        monkeypatch.setattr(lease, "close", close_after_worker)
        pending = asyncio.create_task(plugin._execute_curobo_attachment_motion(
            action_name="change-curobo-payload",
            motion=CuroboAttachmentMotion(
                name="change", kind=MotionKind.CUROBO_ATTACHMENT,
                solver_profile="left_curobo", operation=operation, object="mug", robot="robot",
            ),
            target=target, ordinal=4,
        ))
        try:
            await asyncio.wait_for(entered.wait(), timeout=2.0)
            # A ready callback must run while the native worker is still blocked.
            responsive = loop.create_future()
            loop.call_soon(responsive.set_result, None)
            await asyncio.wait_for(responsive, timeout=2.0)
            assert not pending.done() and not lease.closed
            assert plugin._curobo_attachment_selections == original_selections
            assert not any(topic == "mission.curobo_attachment.settled" for topic, _ in plugin._events.events)
            if outcome == "cancel":
                pending.cancel()
                await asyncio.wait_for(cancelled.wait(), timeout=2.0)
                assert not pending.done() and not lease.closed
            release.set()
            if outcome == "cancel":
                with pytest.raises(asyncio.CancelledError):
                    await asyncio.wait_for(pending, timeout=2.0)
            elif outcome == "failure":
                with pytest.raises(PluginContractError, match="attachment synchronization failed"):
                    await asyncio.wait_for(pending, timeout=2.0)
            else:
                await asyncio.wait_for(pending, timeout=2.0)
            assert finished.is_set() and lease.closed
            assert plugin._retained_thread_tasks == set()
            settled = [payload for topic, payload in plugin._events.events
                       if topic == "mission.curobo_attachment.settled"]
            if outcome == "success":
                assert [payload["operation"] for payload in settled] == [operation.value]
                if operation is AttachmentOperation.ATTACH:
                    assert plugin._curobo_attachment_selections["left_curobo"].object_entity_id == "objects.mug"
                else:
                    assert plugin._curobo_attachment_selections == {}
                assert solver.calls[-2:] == ["apply_context", "capture_alignment_facts"]
            else:
                assert settled == []
                assert plugin._curobo_attachment_selections == original_selections
                if outcome == "failure" and stage == "apply_arm_context":
                    assert solver.alignment_requests == []
        finally:
            release.set()
            if not pending.done():
                await asyncio.wait_for(pending, timeout=2.0)

    asyncio.run(scenario())


def test_object_frame_profiled_grasp_preserves_target_collisions(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, _lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
        )
        source_world = _grasp_collision_world()
        projection = _projection(
            solver.source,
            collision_world=source_world,
        )

        async def capture_projection(*_args, **_kwargs):
            return projection

        monkeypatch.setattr(
            mission_module,
            "capture_curobo_projection",
            capture_projection,
        )
        motion = _profiled_pose_motion("grasp")
        collision_motion = replace(
            motion,
            grasp_object="mug",
            target=replace(
                motion.target,
                pose=replace(motion.target.pose, frame=PoseFrame.OBJECT, object="mug"),
            ),
        )
        close = JointMotion("close", MotionKind.JOINTS, "arm", {"gripper_leader": -0.7})
        action = ActionConfig(
            "acquire",
            ActionType.ACQUIRE,
            "arm",
            (collision_motion, close),
        )
        validate_action(action)
        plugin._attachment_entity_ids = {"mug": "objects.mug"}
        plugin._pose_entity_ids = {"mug": "objects.mug"}
        grasp_collision_entity_id = plugin._grasp_collision_entity_id(
            action,
            collision_motion,
        )
        assert grasp_collision_entity_id == "objects.mug"
        expected = frozenset()

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
            pose_candidates=motion.target.pose.data,
            grasp_collision_entity_id=grasp_collision_entity_id,
        )

        request = solver.requests[0][1]
        alignment_request = solver.alignment_requests[0][1]
        assert request.collision_policy.disabled_collision_ids == expected
        assert alignment_request.collision_policy == request.collision_policy
        assert solver.contexts[0][1].collision_world is source_world
        assert {
            collision.collision_id
            for item in source_world.objects
            for link in item.links
            for collision in link.collisions
        } == {
            "counter/collision/top",
            "mug/collision/body",
            "mug/collision/handle",
        }
        sample = next(payload for topic, payload in plugin._events.events if topic == "mission.curobo.alignment.sample")
        assert sample["admitted_obstacle_ids"] == (
            "counter/collision/top", "mug/collision/body", "mug/collision/handle",
        )
        assert sample["excluded_obstacle_ids"] == ()
        evidence = {
            "schema_version": "fastsim-mission-collision-policy/1",
            "scope": "request_only",
            "disabled_collision_id_count": 0,
            "disabled_collision_ids_sample": (),
            "disabled_collision_ids_sample_truncated": False,
            "disabled_collision_ids_sha256": mission_module._sha256_json(
                ()
            ),
        }
        assert outcome.postprocess_payload is not None
        assert outcome.postprocess_payload["collision_policy"] == evidence
        capture = next(
            payload for topic, payload in plugin._events.events if topic == "mission.curobo.capture.completed"
        )
        assert capture["schema_version"] == "fastsim-mission-curobo-capture/5"
        assert capture["collision_policy"] == evidence

    asyncio.run(scenario())


def test_object_frame_grasp_target_binding_uses_pose_alias_only() -> None:
    plugin = plugin_factory().create(_binding())
    plugin._pose_entity_ids = {"other": "objects.other"}
    plugin._attachment_entity_ids = {"mug": "objects.mug"}
    grasp_pose = PoseConfig(
        PoseSource.INLINE,
        PoseFrame.OBJECT,
        (PoseEntry("candidate", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        object="other",
    )
    grasp = PoseMotion(
        "grasp", MotionKind.POSE, "arm", _pose_target("grasp", grasp_pose), grasp_object="other", ee="arm"
    )
    close = JointMotion("close", MotionKind.JOINTS, "arm", {"gripper_leader": -0.7})
    action = ActionConfig(
        "acquire",
        ActionType.ACQUIRE,
        "arm",
        (grasp, close),
    )

    assert plugin._grasp_collision_entity_id(action, grasp) == "objects.other"


def test_profiled_grasp_plan_failure_reports_exact_request_collision_policy(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, _lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
        )
        projection = _projection(
            solver.source,
            collision_world=_grasp_collision_world(),
        )

        async def capture_projection(*_args, **_kwargs):
            return projection

        monkeypatch.setattr(
            mission_module,
            "capture_curobo_projection",
            capture_projection,
        )
        failure_solver = _MotionPlanFailureSolverSession(
            solver.source,
            solver.root_pose,
            MotionPlanResult(PlanStatus.INFEASIBLE),
        )
        plugin._solver_session = failure_solver
        motion = _profiled_pose_motion("grasp")

        with pytest.raises(
            mission_module.PluginContractError,
            match="failed with status infeasible",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=2,
                pose_candidates=motion.target.pose.data,
                grasp_collision_entity_id="objects.mug",
            )

        visualization = plugin._visualization
        assert isinstance(visualization, _Visualization)
        assert len(visualization.cleared_groups) == 1
        assert visualization.primitives == ()

        payload = plugin._events.events[-1][1]
        assert plugin._events.events[-1][0] == "mission.curobo.plan.failed"
        assert payload["schema_version"] == ("fastsim-mission-curobo-plan-failure/2")
        assert payload["collision_policy"] == {
            "schema_version": "fastsim-mission-collision-policy/1",
            "scope": "request_only",
            "disabled_collision_id_count": 0,
            "disabled_collision_ids_sample": (),
            "disabled_collision_ids_sample_truncated": False,
            "disabled_collision_ids_sha256": mission_module._sha256_json(
                ()
            ),
        }

    asyncio.run(scenario())


def test_grasp_collision_policy_fails_closed_for_missing_ambiguous_or_empty_target() -> None:
    source = _alignment_source()
    missing = _projection(source, collision_world=_grasp_collision_world())
    with pytest.raises(
        mission_module.PluginContractError,
        match="exactly one collision object; found 0",
    ):
        mission_module.MissionPlugin._grasp_collision_policy(
            missing,
            "objects.missing",
        )

    empty = _projection(
        source,
        collision_world=_grasp_collision_world(target_has_geometry=False),
    )
    with pytest.raises(
        mission_module.PluginContractError,
        match="has no collision IDs",
    ):
        mission_module.MissionPlugin._grasp_collision_policy(
            empty,
            "objects.mug",
        )

    target = missing.collision_world.objects[0]
    ambiguous = SimpleNamespace(
        collision_world=SimpleNamespace(objects=(target, target)),
    )
    with pytest.raises(
        mission_module.PluginContractError,
        match="exactly one collision object; found 2",
    ):
        mission_module.MissionPlugin._grasp_collision_policy(
            ambiguous,
            "objects.mug",
        )


def test_grasp_target_binding_is_independent_of_attachment_aliases() -> None:
    plugin = plugin_factory().create(_binding())
    plugin._pose_entity_ids = {"mug": "objects.mug"}
    plugin._attachment_entity_ids = {"mug": "objects.other"}
    grasp_pose = PoseConfig(
        PoseSource.INLINE,
        PoseFrame.OBJECT,
        (PoseEntry("candidate", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        object="mug",
    )
    grasp = PoseMotion("grasp", MotionKind.POSE, "arm", _pose_target("grasp", grasp_pose), grasp_object="mug", ee="arm")
    close = JointMotion("close", MotionKind.JOINTS, "arm", {"gripper_leader": -0.7})
    action = ActionConfig(
        "acquire",
        ActionType.ACQUIRE,
        "arm",
        (grasp, close),
    )

    assert plugin._grasp_collision_entity_id(action, grasp) == "objects.mug"


@pytest.mark.parametrize(
    ("arm_positions", "carrier_position"),
    (
        ((0.4, 0.5), (6.25, -4.5, math.pi - 1.0e-8)),
        ((-0.7, 1.2), (6.25, -4.5, -math.pi + 1.0e-8)),
    ),
    ids=("positive-pi-boundary", "negative-pi-boundary"),
)
def test_profiled_arm_same_state_preserves_frozen_carrier_and_runs_solver_fk_alignment(
    monkeypatch,
    tmp_path,
    arm_positions,
    carrier_position,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            arm_positions=arm_positions,
            carrier_position=carrier_position,
        )
        observed = []

        def alignment_hook(profile, sample, report, render):
            observed.append((profile, sample, report, render))
            plugin._publish_curobo_alignment_sample(profile, sample, report, render)

        plugin._curobo_alignment_hook = alignment_hook
        motion = JointMotion(
            "accept-left",
            MotionKind.JOINTS,
            "arm",
            dict(zip(("joint1", "joint2"), arm_positions, strict=True)),
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)

        assert outcome.positions == arm_positions
        assert outcome.control_observation is None
        assert outcome.postprocess_payload is not None
        assert outcome.postprocess_payload["verification_mode"] == "curobo_solver_same_state"
        assert outcome.postprocess_payload["control_submission"] == "none_same_state"
        assert outcome.postprocess_payload["carrier_mode"] == "frozen"
        assert outcome.postprocess_payload["physical_base_control_submission"] == "none"
        assert outcome.postprocess_payload["solver_joint_ids"] == ("joint1", "joint2")
        assert outcome.postprocess_payload["locked_joint_ids"] == ()
        assert outcome.postprocess_payload["frozen_carrier_joint_ids"] == ()
        assert outcome.postprocess_payload["frozen_carrier_exact_zero"] is False
        assert outcome.postprocess_payload["robot_root_world_position_m"] == _ROOT_POSITION_M
        assert outcome.postprocess_payload["robot_root_world_quaternion_wxyz"] == (
            _yaw_quaternion_wxyz(carrier_position[2])
        )
        assert service.calls == [("session-curobo", True, 30.0)]
        assert len(solver.contexts) == len(solver.requests) == len(solver.alignment_requests) == 1
        assert solver.calls == [
            "apply_locked_joint_positions",
            "alignment_source",
            "apply_context",
            "capture_alignment_facts",
            "plan_to_joints",
        ]
        request = solver.requests[0][1]
        assert request.start_state.position == arm_positions
        assert solver.requests[0][1].start_state.velocity == (0.01, 0.02)
        assert request.start_state.joint_names == ("joint1", "joint2")
        assert request.goal_state.position == arm_positions
        assert request.robot_root == solver.contexts[0][1].robot_root
        assert request.robot_root == solver.alignment_requests[0][1].robot_root
        assert request.robot_root.pose.position == _ROOT_POSITION_M
        assert request.robot_root.pose.quaternion == _yaw_quaternion_wxyz(carrier_position[2])
        assert set(request.start_state.joint_names).isdisjoint({"base_x", "base_y", "base_yaw"})
        assert len(solver.trajectories) == 1
        assert solver.trajectories[0].joint_names == ("joint1", "joint2")
        assert all(
            set(trajectory.joint_names).isdisjoint({"base_x", "base_y", "base_yaw"})
            for trajectory in solver.trajectories
        )
        captured_state = lease.view.scene_state.articulation_states[0]
        captured_positions = dict(zip(captured_state.joint_ids, captured_state.positions, strict=True))
        assert captured_positions["canonical.base_x"] == carrier_position[0]
        assert captured_positions["canonical.base_y"] == carrier_position[1]
        assert captured_positions["canonical.base_yaw"] == carrier_position[2]
        assert observed[0][0] == "left_curobo"
        assert observed[0][2].accepted is True
        assert lease.closed is True
        topics = [topic for topic, _ in plugin._events.events]
        assert topics == [
            "mission.curobo.locked_state.verified",
            "mission.curobo.alignment.sample",
            "mission.curobo.alignment.alarm",
            "mission.capture.completed",
            "mission.curobo.capture.completed",
        ]
        locked_payload = plugin._events.events[0][1]
        assert locked_payload["locked_joint_source"] == "sim_capture"
        assert locked_payload["locked_joint_count"] == 0
        assert locked_payload["physical_base_control_submission"] == "none"
        sample_payload = plugin._events.events[1][1]
        assert sample_payload["expected_obstacle_count"] == 0
        assert sample_payload["admitted_obstacle_count"] == 0
        assert sample_payload["excluded_obstacle_count"] == 0
        assert sample_payload["obstacle_id_sample_truncated"] is False
        capture_payload = plugin._events.events[-1][1]
        assert capture_payload["schema_version"] == "fastsim-mission-curobo-capture/5"
        assert capture_payload["collision_policy"] == {
            "schema_version": "fastsim-mission-collision-policy/1",
            "scope": "request_only",
            "disabled_collision_id_count": 0,
            "disabled_collision_ids_sample": (),
            "disabled_collision_ids_sample_truncated": False,
            "disabled_collision_ids_sha256": mission_module._sha256_json(()),
        }
        assert capture_payload["locked_position_model_bound"] is True
        assert capture_payload["carrier_mode"] == "frozen"
        assert capture_payload["physical_base_control_submission"] == "none"
        assert capture_payload["solver_joint_ids"] == ("joint1", "joint2")
        assert capture_payload["locked_joint_count"] == 0
        assert capture_payload["frozen_carrier_joint_ids"] == ()
        assert capture_payload["frozen_carrier_exact_zero"] is False
        assert capture_payload["robot_root_world_position_m"] == _ROOT_POSITION_M
        assert capture_payload["robot_root_world_quaternion_wxyz"] == _yaw_quaternion_wxyz(carrier_position[2])

    asyncio.run(scenario())


@pytest.mark.parametrize("carrier_velocity", [0.0, -0.00232, 0.00232, -0.005, 0.005, -0.02, 0.02])
def test_profiled_whole_body_same_state_closes_zero_locked_carrier_without_command(
    monkeypatch,
    tmp_path,
    carrier_velocity,
) -> None:
    async def scenario() -> None:
        locked = {
            "base_x": 0.0,
            "base_y": 0.0,
            "base_yaw": 0.0,
            "gripper_leader": -0.7,
        }
        root_yaw = math.pi - 1.0e-8
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            carrier_position=(0.0, 0.0, 0.0),
            root_yaw=root_yaw,
            carrier_velocities=(carrier_velocity, 0.0, 0.0),
            locked_joints=locked,
        )
        motion = JointMotion(
            "accept-whole-body",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        assert outcome.control_observation is None
        payload = outcome.postprocess_payload
        assert payload is not None
        assert payload["solver_joint_ids"] == ("joint1", "joint2", *locked)
        assert payload["locked_joint_ids"] == (
            "base_x",
            "base_y",
            "base_yaw",
            "gripper_leader",
        )
        assert payload["frozen_carrier_joint_ids"] == (
            "base_x",
            "base_y",
            "base_yaw",
        )
        assert payload["frozen_carrier_position_units"] == ("m", "m", "rad")
        assert payload["frozen_carrier_exact_zero"] is True
        assert len(payload["locked_joint_state_sha256"]) == 64
        assert len(payload["frozen_carrier_state_sha256"]) == 64
        request = solver.requests[0][1]
        assert request.robot_root.pose.position == _ROOT_POSITION_M
        assert request.robot_root.pose.quaternion == _yaw_quaternion_wxyz(root_yaw)
        assert request.start_state.joint_names == ("joint1", "joint2", *locked)
        assert set(locked) <= set(request.start_state.joint_names)
        captured = lease.view.scene_state.articulation_states[0]
        positions = dict(zip(captured.joint_ids, captured.positions, strict=True))
        assert positions["canonical.base_x"] == 0.0
        assert positions["canonical.base_y"] == 0.0
        assert positions["canonical.base_yaw"] == 0.0
        assert positions["canonical.gripper_leader"] == -0.7
        locked_payload = plugin._events.events[0][1]
        assert locked_payload["locked_joint_count"] == 4
        assert locked_payload["frozen_carrier_exact_zero"] is True
        capture_payload = plugin._events.events[-1][1]
        assert capture_payload["locked_joint_count"] == 4
        assert capture_payload["locked_joint_state_sha256"] == payload["locked_joint_state_sha256"]
        assert capture_payload["frozen_carrier_state_sha256"] == payload["frozen_carrier_state_sha256"]
        assert capture_payload["physical_base_control_submission"] == "none"
        assert lease.closed is True

    asyncio.run(scenario())


def test_profiled_whole_body_records_bounded_non_carrier_lock_velocity(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        locked = {
            "base_x": 0.0,
            "base_y": 0.0,
            "base_yaw": 0.0,
            "gripper_leader": -0.7,
        }
        plugin, target, lease, _service, _solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            carrier_position=(0.0, 0.0, 0.0),
            gripper_position=-0.69992,
            gripper_velocity=9.0e-4,
            locked_joints=locked,
        )
        motion = JointMotion(
            "accept-bounded-lock-settling",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        assert outcome.control_observation is None
        payload = outcome.postprocess_payload
        assert payload is not None
        assert payload["frozen_carrier_exact_zero"] is True
        assert payload["locked_position_overlay_verified"] is True
        assert payload["backend_reported_velocity_semantics"] == "diagnostic_only"
        assert payload["non_carrier_velocity_diagnostic_abs_tolerance_si_per_s"] == 1.0e-3
        assert payload["non_carrier_velocity_diagnostic_outlier_joint_ids"] == ()
        captured = lease.view.scene_state.articulation_states[0]
        positions = dict(zip(captured.joint_ids, captured.positions, strict=True))
        velocities = dict(zip(captured.joint_ids, captured.velocities, strict=True))
        assert positions["canonical.base_x"] == 0.0
        assert positions["canonical.base_y"] == 0.0
        assert positions["canonical.base_yaw"] == 0.0
        assert velocities["canonical.base_x"] == 0.0
        assert velocities["canonical.base_y"] == 0.0
        assert velocities["canonical.base_yaw"] == 0.0
        assert positions["canonical.gripper_leader"] == -0.69992
        assert velocities["canonical.gripper_leader"] == 9.0e-4
        assert lease.closed is True

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("carrier_position", "carrier_units", "carrier_velocities", "message"),
    (
        ((0.0, 0.0, 0.0), ("m", "m", "degree"), (0.0, 0.0, 0.0), "non-SI"),
        (
            (0.0, 0.0, 0.0),
            ("m", "m", "rad"),
            (0.0, 0.0, 0.020001),
            "solver position overlay",
        ),
    ),
    ids=("wrong-unit", "nonzero-velocity"),
)
def test_profiled_whole_body_rejects_unclosed_locked_carrier_before_solver(
    monkeypatch,
    tmp_path,
    carrier_position,
    carrier_units,
    carrier_velocities,
    message,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            carrier_position=carrier_position,
            carrier_units=carrier_units,
            carrier_velocities=carrier_velocities,
            locked_joints={
                "base_x": 0.0,
                "base_y": 0.0,
                "base_yaw": 0.0,
                "gripper_leader": -0.7,
            },
        )
        motion = JointMotion(
            "reject-unclosed-carrier",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        with pytest.raises(mission_module.PluginContractError, match=message):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        assert solver.calls == []
        assert lease.closed is True
        assert plugin._events.events == []

    asyncio.run(scenario())


def test_profiled_arm_binds_non_carrier_position_from_sim_capture(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        gripper_position = -0.6994
        gripper_velocity = 0.0
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            gripper_position=gripper_position,
            gripper_velocity=gripper_velocity,
            locked_joints={"gripper_leader": -0.7},
        )
        motion = JointMotion(
            "bind-lock-from-sim",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        assert outcome.control_observation is None
        assert solver.lock_updates == [(("gripper_leader", gripper_position),)]
        assert solver.locked_joint_positions == (("gripper_leader", gripper_position),)
        assert solver.calls == [
            "apply_locked_joint_positions",
            "alignment_source",
            "apply_context",
            "capture_alignment_facts",
            "plan_to_joints",
        ]
        locked_event = plugin._events.events[0][1]
        assert locked_event["locked_joint_positions"] == (gripper_position,)
        assert locked_event["locked_position_model_bound"] is True
        assert lease.closed is True

    asyncio.run(scenario())


def test_profiled_arm_records_non_carrier_velocity_without_recapture(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, service, _solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            gripper_velocity=1.5713524771854281e-3,
            locked_joints={"gripper_leader": -0.7},
        )
        captured_lease, heartbeat, planning, evidence = await plugin._capture_profiled_arm_source(
            planning_service=service,
            control_session=plugin._session,
            target=target,
            solver_profile="left_curobo",
        )

        assert captured_lease is lease
        assert planning is lease.view
        assert evidence.velocities == (1.5713524771854281e-3,)
        assert evidence.non_carrier_velocity_diagnostic_outlier_joint_ids == ("gripper_leader",)
        plugin._publish_curobo_locked_state_verified(
            planning,
            target,
            evidence,
            solver_profile="left_curobo",
            ordinal=1,
            attempt=0,
        )
        event = plugin._events.events[-1][1]
        assert event["attempt"] == 0
        assert event["locked_position_overlay_verified"] is True
        assert event["backend_reported_velocity_semantics"] == "diagnostic_only"
        assert event["schema_version"] == "fastsim-mission-curobo-locked-state/4"
        assert event["locked_position_model_bound"] is True
        assert event["non_carrier_velocity_diagnostic_abs_tolerance_si_per_s"] == 1.0e-3
        assert event["non_carrier_velocity_diagnostic_outlier_joint_ids"] == ("gripper_leader",)
        assert event["locked_joint_velocities"] == (1.5713524771854281e-3,)
        assert lease.closed is False
        assert service.calls == [("session-curobo", True, 30.0)]
        await plugin._close_planning_lease(heartbeat, lease)
        assert lease.closed is True

    asyncio.run(scenario())


def test_profiled_arm_rejects_locked_state_unit_that_differs_from_catalog(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            locked_joints={"gripper_leader": -0.7},
        )
        lease.view.scene_catalog.articulations[0].joints[-1].position_unit = "m"
        motion = JointMotion(
            "reject-lock-unit-mismatch",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match="position unit 'rad' differs from catalog unit 'm'",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        assert solver.calls == []
        assert lease.closed is True
        assert plugin._events.events == []

    asyncio.run(scenario())


def test_profiled_arm_solver_failure_is_fail_closed_and_closes_capture(monkeypatch, tmp_path) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            failure=True,
        )
        motion = JointMotion(
            "fail-left",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        with pytest.raises(mission_module.PluginContractError, match="cspace failed"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)

        assert len(solver.contexts) == len(solver.requests) == len(solver.alignment_requests) == 1
        assert solver.calls == [
            "apply_locked_joint_positions",
            "alignment_source",
            "apply_context",
            "capture_alignment_facts",
            "plan_to_joints",
        ]
        assert lease.closed is True
        assert [topic for topic, _ in plugin._events.events] == [
            "mission.curobo.locked_state.verified",
            "mission.curobo.alignment.sample",
            "mission.curobo.alignment.alarm",
        ]

    asyncio.run(scenario())


def test_profiled_joint_plan_result_failure_publishes_json_safe_evidence_and_preserves_error(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        failure_solver = _MotionPlanFailureSolverSession(
            solver.source,
            solver.root_pose,
            MotionPlanResult(
                PlanStatus.INFEASIBLE,
                planning_time_s=0.75,
                position_error=0.02,
                rotation_error=0.1,
                diagnostics={
                    "backend_status": "IK_FAIL",
                    "nested": {
                        "not_finite": float("nan"),
                        "opaque": object(),
                    },
                },
            ),
        )
        plugin._solver_session = failure_solver
        motion = JointMotion(
            "blocked-left",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match=(
                "Mission arm solver 'left_curobo' for motion 'blocked-left' "
                "failed with status infeasible"
            ),
        ):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=17)

        assert lease.closed is True
        assert failure_solver.calls == [
            "apply_locked_joint_positions",
            "alignment_source",
            "apply_context",
            "capture_alignment_facts",
            "plan_to_joints",
        ]
        assert plugin._events.events[-1][0] == "mission.curobo.plan.failed"
        payload = plugin._events.events[-1][1]
        assert payload["schema_version"] == "fastsim-mission-curobo-plan-failure/2"
        assert payload["collision_policy"]["disabled_collision_id_count"] == 0
        assert payload["ordinal"] == 17
        assert payload["motion"] == "blocked-left"
        assert payload["solver_profile"] == "left_curobo"
        assert payload["solver_operation"] == "plan_to_joints"
        assert payload["capture_id"] == "capture-curobo-same-state"
        assert payload["generation"] == 1
        assert payload["sim_tick"] == 7
        assert payload["start_joint_names"] == ("joint1", "joint2")
        assert payload["start_positions"] == (0.4, 0.5)
        assert payload["goal_type"] == "posture"
        assert payload["joint_goal"]["frame_id"] == "frame.world"
        assert payload["joint_goal"]["joint_names"] == ("joint1", "joint2")
        assert payload["joint_goal"]["positions"] == (0.6, 0.5)
        assert payload["joint_goal"]["held_joints"] == ("joint2",)
        assert payload["joint_goal"]["free_joints"] == ()
        assert tuple(goal["end_effectors"]["arm"] for goal in payload["pose_goals"]) == ()
        assert payload["pose_goal_count"] == 0
        assert payload["pose_goal_sample_truncated"] is False
        assert payload["pose_goals_sha256"] == mission_module._sha256_json(())
        assert payload["plan_status"] == "infeasible"
        assert payload["trajectory_present"] is False
        assert payload["planning_time_s"] == 0.75
        assert payload["position_error"] == 0.02
        assert payload["rotation_error"] == 0.1
        assert payload["diagnostics"] == {
            "backend_status": "IK_FAIL",
            "nested": {
                "not_finite": "nan",
                "opaque": {"unsupported_type": "object"},
            },
        }
        assert payload["diagnostics_json_normalized"] is True
        assert payload["collision_world"] == {
            "frame_id": "frame.world",
            "revision": 7,
            "object_count": 0,
            "link_count": 0,
            "collision_element_count": 0,
            "object_ids": (),
            "object_id_sample_truncated": False,
            "object_ids_sha256": mission_module._sha256_json(()),
            "excluded_payload_entity_count": 0,
            "excluded_payload_entity_ids": (),
            "excluded_payload_entity_sample_truncated": False,
            "excluded_payload_entity_ids_sha256": mission_module._sha256_json(()),
        }
        assert payload["attachments"] == {
            "robot_id": "robots.arm",
            "revision": 7,
            "attachment_count": 0,
            "object_ids": (),
            "robot_links": (),
            "attachment_sample_truncated": False,
            "attachment_state_sha256": mission_module._sha256_json(()),
        }
        json.dumps(payload, allow_nan=False)

    asyncio.run(scenario())


def test_profiled_plan_failure_publication_error_is_only_an_added_note(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._solver_session = _MotionPlanFailureSolverSession(
            solver.source,
            solver.root_pose,
            MotionPlanResult(PlanStatus.INFEASIBLE, diagnostics={"backend_status": "IK_FAIL"}),
        )
        recorded_events = plugin._events
        assert recorded_events is not None

        class FailingPlanFailurePublisher:
            service_id = recorded_events.service_id
            events = recorded_events.events

            def publish(self, topic, payload=None):
                if topic == "mission.curobo.plan.failed":
                    raise RuntimeError("injected plan failure evidence publication error")
                return recorded_events.publish(topic, payload)

        plugin._events = FailingPlanFailurePublisher()
        motion = JointMotion(
            "blocked-left",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match=(
                "Mission arm solver 'left_curobo' for motion 'blocked-left' "
                "failed with status infeasible"
            ),
        ) as caught:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=19)

        assert lease.closed is True
        assert str(caught.value) == (
            "Mission arm solver 'left_curobo' for motion 'blocked-left' "
            "failed with status infeasible"
        )
        assert any(
            note
            == (
                "additional Mission cuRobo planning failure evidence error: RuntimeError: "
                "injected plan failure evidence publication error"
            )
            for note in caught.value.__notes__
        )
        assert all(topic != "mission.curobo.plan.failed" for topic, _ in recorded_events.events)

    asyncio.run(scenario())


def test_profiled_pose_plan_result_failure_publishes_exact_frozen_pose_goals(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        failure_solver = _MotionPlanFailureSolverSession(
            solver.source,
            solver.root_pose,
            MotionPlanResult(
                PlanStatus.TIMEOUT,
                planning_time_s=2.0,
                diagnostics={"backend_status": "TIMEOUT"},
            ),
        )
        plugin._solver_session = failure_solver
        candidates = (
            PoseEntry("primary", (0.75, -0.2, 1.1), (1.0, 0.0, 0.0, 0.0)),
            PoseEntry("alternate", (0.7, -0.15, 1.0), (0.0, 0.0, 0.0, 1.0)),
        )
        motion = PoseMotion(
            "blocked-pose",
            MotionKind.POSE,
            "arm",
            _pose_target(
                "blocked-pose",
                PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, candidates),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match=(
                "Mission arm solver 'left_curobo' for motion 'blocked-pose' "
                "failed with status timeout targeting pose candidates "
                "\\('primary', 'alternate'\\)"
            ),
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=18,
                pose_candidates=candidates,
            )

        assert lease.closed is True
        payload = plugin._events.events[-1][1]
        assert plugin._events.events[-1][0] == "mission.curobo.plan.failed"
        assert payload["ordinal"] == 18
        assert payload["motion"] == "blocked-pose"
        assert payload["solver_operation"] == "plan_to_pose"
        assert payload["goal_type"] == "poses"
        assert payload["joint_goal"] is None
        assert tuple(goal["end_effectors"]["arm"] for goal in payload["pose_goals"]) == (
            {
                "frame_id": "frame.world",
                "position_m": candidates[0].position,
                "quaternion_wxyz": candidates[0].quaternion,
            },
            {
                "frame_id": "frame.world",
                "position_m": candidates[1].position,
                "quaternion_wxyz": candidates[1].quaternion,
            },
        )
        assert payload["pose_goal_count"] == 2
        assert payload["pose_goal_sample_truncated"] is False
        assert payload["pose_goals_sha256"] == mission_module._sha256_json(
            tuple((("arm", "frame.world", item.position, item.quaternion),) for item in candidates)
        )
        assert payload["plan_status"] == "timeout"
        assert payload["trajectory_present"] is False
        assert payload["diagnostics_json_normalized"] is False
        json.dumps(payload, allow_nan=False)

    asyncio.run(scenario())


def test_profiled_arm_non_same_state_is_revalidated_and_submitted_with_sealed_authority(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        motion = JointMotion(
            "planned-but-unsealed",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        assert outcome.positions == (0.6, 0.5)
        assert outcome.control_observation is not None
        assert outcome.postprocess_payload is not None
        assert outcome.postprocess_payload["control_submission"] == "fastsim_sealed_arm_trajectory"
        assert outcome.postprocess_payload["physical_base_control_submission"] == "none"
        assert solver.requests[0][1].start_state.position == (0.4, 0.5)
        assert solver.requests[0][1].goal_state.position == (0.6, 0.5)
        assert solver.lock_updates == [()]
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert len(session.submissions) == 1
        chunk, handle = session.submissions[0]
        assert handle is lease.revalidation.submission
        assert chunk.run_id == lease.view.run_id
        assert chunk.session_id == lease.view.session_id
        assert chunk.generation == lease.view.generation
        assert chunk.tracks[0].resource.entity_id.value == "robots.arm"
        assert chunk.tracks[0].resource.group.value == "arm"
        assert chunk.tracks[0].frames[0].axes == ("joint1", "joint2")
        assert tuple(frame.values for frame in chunk.tracks[0].frames) == (
            (0.4, 0.5),
            (0.6, 0.5),
        )
        assert set(chunk.tracks[0].frames[0].axes).isdisjoint({"base_x", "base_y", "base_yaw"})
        assert chunk.provenance.details["fastsim.planning_dependency"] == lease.revalidation.provenance_details
        assert lease.closed is True
        assert lease.revalidation.closed is True
        assert [topic for topic, _ in plugin._events.events] == [
            "mission.curobo.locked_state.verified",
            "mission.curobo.alignment.sample",
            "mission.curobo.alignment.alarm",
            "mission.capture.completed",
            "mission.curobo.capture.completed",
        ]

    asyncio.run(scenario())


def test_profiled_arm_accepts_revalidated_start_drift_within_dedicated_tolerance(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        validated_state = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        articulation = validated_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.joint1")] += 9.0e-4
        articulation.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = validated_state
        motion = JointMotion(
            "accept-small-revalidated-start-drift",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert len(session.submissions) == 1
        assert outcome.positions == (0.6, 0.5)
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]

    asyncio.run(scenario())


def test_profiled_arm_rejects_revalidated_start_drift_above_dedicated_tolerance(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, _solver = await _configured_plugin(monkeypatch, tmp_path)
        validated_state = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        articulation = validated_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.joint1")] += 1.1e-3
        articulation.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = validated_state
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 0)
        motion = JointMotion(
            "reject-large-revalidated-start-drift",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match=r"CAPTURE_STALE.*arm trajectory start changed",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert session.submissions == []
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]

    asyncio.run(scenario())


@pytest.mark.parametrize("boundary", ["none", "end", "both"])
def test_profiled_pose_motion_calls_public_pose_plan_and_preserves_frozen_candidate(
    monkeypatch,
    tmp_path,
    boundary,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        candidate = PoseEntry(
            "lift-target",
            (0.75, -0.2, 1.1),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "lift",
            MotionKind.POSE,
            "arm",
            _pose_target(
                "lift",
                PoseConfig(
                    PoseSource.INLINE,
                    PoseFrame.WORLD,
                    (candidate,),
                ),
            ),
            solver_profile="left_curobo",
            allow_boundary_collision=boundary, ee="arm"
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
            pose_candidates=(candidate,),
        )

        assert outcome.positions == (0.6, 0.5)
        assert outcome.selected_pose_candidate == "lift-target"
        assert outcome.postprocess_payload is not None
        assert outcome.postprocess_payload["solver_operation"] == "plan_to_pose"
        assert outcome.postprocess_payload["selected_pose_candidate"] == "lift-target"
        assert outcome.postprocess_payload["allow_boundary_collision"] == boundary
        assert solver.calls == [
            "apply_locked_joint_positions",
            "alignment_source",
            "apply_context",
            "capture_alignment_facts",
            "plan_to_pose",
        ]
        request = solver.requests[0][1]
        assert request.allow_boundary_collision == boundary
        assert tuple(goal.poses["arm"] for goal in request.goals) == (
            Pose(
                FrameId("frame.world"),
                candidate.position,
                candidate.quaternion,
            ),
        )
        assert request.robot_root == solver.contexts[0][1].robot_root
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        session = plugin._session
        assert isinstance(session, _ControlSession)
        chunk = session.submissions[0][0]
        assert chunk.tracks[0].frames[-1].values == (0.6, 0.5)
        assert chunk.provenance.details["physical_base_control_submission"] == "none"
        assert lease.closed is True
        assert lease.revalidation.closed is True

    asyncio.run(scenario())


def test_pose_goal_evaluates_arbitrarily_named_inline_transform_chain(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        root = PoseEntry(
            "root",
            (10.0, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "chain",
            MotionKind.POSE,
            "arm",
            PoseTarget(
                "world_to_a",
                PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (root,)),
                (
                    PoseTrans(
                        "a_to_b",
                        position=(1.0, 0.0, 0.0),
                        quaternion=(1.0, 0.0, 0.0, 0.0),
                    ),
                    PoseTrans(
                        "b_to_c",
                        position=(0.0, 2.0, 0.0),
                        quaternion=(1.0, 0.0, 0.0, 0.0),
                    ),
                ),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        goals = plugin._captured_pose_goals(
            lease.view,
            _projection(solver.source),
            target,
            motion,
            (root,),
        )

        assert motion.target.result == "world_to_c"
        assert goals[0].poses["arm"].position == pytest.approx((11.0, 2.0, 0.0))

    asyncio.run(scenario())


@pytest.mark.parametrize(("tcp_offset", "tcp_yaw"), ((0.0, 0.0), (0.15, 0.4)))
def test_pose_goal_samples_free_yaw_then_resolves_live_cup_to_ee(
    monkeypatch,
    tmp_path,
    tcp_offset,
    tcp_yaw,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._pose_entity_ids = {"cup": "objects.cup"}
        lease.view.scene_catalog.links = (
            SimpleNamespace(
                entity_id="robots.arm",
                link_id="links.arm.ee",
                authored_name="tool_link",
            ),
        )
        lease.view.frame_catalog.frames = (
            SimpleNamespace(
                owner_entity_id="robots.arm",
                owner_link_id="links.arm.ee",
                name="ee",
                frame_id="frames.robots.arm.tcp",
            ),
        )
        lease.view.scene_state.link_states = (
            SimpleNamespace(link_id="links.arm.ee", pose=_pose((1.0, 2.0, 3.0))),
        )
        lease.view.frame_transforms = (
            SimpleNamespace(
                source_frame="frames.robots.arm.tcp", target_frame="frame.world",
                target_T_source=_pose((1.0, 2.0, 3.0 + tcp_offset), _yaw_quaternion_wxyz(tcp_yaw)),
            ),
        )
        lease.view.scene_state.attachments = (
            SimpleNamespace(
                parent_entity_id="robots.arm",
                child_entity_id="objects.cup",
                parent_link_id="links.arm.ee",
                parent_frame_id="frames.robots.arm.ee",
                parent_T_child=_pose(
                    (0.2, 0.0, 0.0),
                    frame_id="frames.robots.arm.ee",
                ),
            ),
        )
        root = PoseEntry(
            "cup-goal",
            (3.0, 4.0, 5.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "place",
            MotionKind.POSE,
            "arm",
            PoseTarget(
                "world_to_place",
                PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (root,)),
                (
                    PoseTrans(
                        "place_to_cup",
                        position=(0.0, 0.0, 0.0),
                        rotation_axis="z",
                        samples=4,
                    ),
                    PoseTrans("cup_to_ee", from_object="cup", to_link="ee"),
                ),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        goals = plugin._captured_pose_goals(
            lease.view,
            _projection(solver.source),
            target,
            motion,
            (root,),
        )

        expected = (
            (2.8, 4.0, 5.0 + tcp_offset),
            (3.0, 3.8, 5.0 + tcp_offset),
            (3.2, 4.0, 5.0 + tcp_offset),
            (3.0, 4.2, 5.0 + tcp_offset),
        )
        assert len(goals) == len(expected)
        for index, (named_goal, position) in enumerate(zip(goals, expected, strict=True)):
            goal = named_goal.poses["arm"]
            assert goal.position == pytest.approx(position)
            assert goal.quaternion == pytest.approx(_yaw_quaternion_wxyz(index * math.pi / 2 + tcp_yaw))
            assert sum(value * value for value in goal.quaternion) == pytest.approx(1.0)

    asyncio.run(scenario())


@pytest.mark.parametrize("count", (0, 2))
def test_pose_goal_rejects_missing_or_ambiguous_attachment_transform(
    monkeypatch,
    tmp_path,
    count,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        plugin._pose_entity_ids = {"cup": "objects.cup"}
        lease.view.scene_catalog.links = (
            SimpleNamespace(
                entity_id="robots.arm",
                link_id="links.arm.ee",
                authored_name="tool_link",
            ),
        )
        lease.view.frame_catalog.frames = (
            SimpleNamespace(
                owner_entity_id="robots.arm",
                owner_link_id="links.arm.ee",
                name="ee",
            ),
        )
        attachment = SimpleNamespace(
            parent_entity_id="robots.arm",
            child_entity_id="objects.cup",
            parent_link_id="links.arm.ee",
            parent_frame_id="frames.robots.arm.ee",
            parent_T_child=_pose(frame_id="frames.robots.arm.ee"),
        )
        lease.view.scene_state.attachments = (attachment,) * count
        root = PoseEntry("cup-goal", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        motion = PoseMotion(
            "place",
            MotionKind.POSE,
            "arm",
            PoseTarget(
                "world_to_cup",
                PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (root,)),
                (PoseTrans("cup_to_ee", from_object="cup", to_link="ee"),),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match=f"requires exactly one captured relation.*found {count}",
        ):
            plugin._captured_pose_goals(
                lease.view,
                _projection(solver.source),
                target,
                motion,
                (root,),
            )

    asyncio.run(scenario())


def test_pose_goal_robot_frame_uses_captured_solver_root_not_entity_root(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        planning = lease.view
        planning.scene_state.entity_states = (
            SimpleNamespace(
                entity_id="robots.arm",
                pose=_pose((100.0, 200.0, 300.0)),
            ),
        )
        candidate = PoseEntry(
            "robot-relative",
            (0.1, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "approach",
            MotionKind.POSE,
            "arm",
            _pose_target(
                "approach",
                PoseConfig(
                    PoseSource.INLINE,
                    PoseFrame.ROBOT,
                    (candidate,),
                ),
            ),
            solver_profile="left_curobo", ee="arm"
        )
        projection = _projection(solver.source, carrier_yaw=0.0)

        goals = plugin._captured_pose_goals(
            planning,
            projection,
            target,
            motion,
            (candidate,),
        )

        assert goals[0].poses["arm"].position == pytest.approx(
            (
                _ROOT_POSITION_M[0] + 0.1,
                _ROOT_POSITION_M[1],
                _ROOT_POSITION_M[2],
            )
        )
        assert goals[0].poses["arm"].position != (100.1, 200.0, 300.0)
        assert goals[0].poses["arm"].frame_id == FrameId("frame.world")

    asyncio.run(scenario())


def test_pose_goal_ee_frame_uses_captured_world_transform(monkeypatch, tmp_path) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        planning = lease.view
        quaternion = _yaw_quaternion_wxyz(math.pi * 0.5)
        ee_frame_id = "frames.robots.arm.ee"
        planning.frame_catalog.frames = (
            SimpleNamespace(
                owner_entity_id="robots.arm",
                kind=FrameKind.EE,
                name="arm",
                frame_id=ee_frame_id,
            ),
        )
        planning.frame_transforms = (
            SimpleNamespace(
                target_frame="frame.world",
                source_frame=ee_frame_id,
                target_T_source=_pose((1.0, 2.0, 3.0), quaternion),
            ),
        )
        candidate = PoseEntry(
            "ee-relative",
            (0.1, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "retreat",
            MotionKind.POSE,
            "arm",
            _pose_target(
                "retreat",
                PoseConfig(
                    PoseSource.INLINE,
                    PoseFrame.EE,
                    (candidate,),
                ),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        goals = plugin._captured_pose_goals(
            planning,
            _projection(solver.source),
            target,
            motion,
            (candidate,),
        )

        assert goals[0].poses["arm"].position == pytest.approx((1.0, 2.1, 3.0))
        assert goals[0].poses["arm"].quaternion == pytest.approx(quaternion)
        assert goals[0].poses["arm"].frame_id == FrameId("frame.world")

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("pose_frame", "link_name", "expected_position"),
    (
        (PoseFrame.OBJECT, None, (1.0, 2.1, 3.0)),
        (PoseFrame.OBJECT_LINK, "handle", (4.0, 5.1, 6.0)),
    ),
)
def test_pose_goal_is_resolved_from_same_public_capture_object_frame(
    monkeypatch,
    tmp_path,
    pose_frame,
    link_name,
    expected_position,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        planning = lease.view
        yaw = math.pi * 0.5
        quaternion = _yaw_quaternion_wxyz(yaw)
        planning.scene_state.entity_states = (
            *planning.scene_state.entity_states,
            SimpleNamespace(
                entity_id="objects.dish",
                pose=_pose((1.0, 2.0, 3.0), quaternion),
            ),
        )
        planning.scene_catalog.links = (
            SimpleNamespace(
                entity_id="objects.dish",
                authored_name="handle",
                link_id="links.objects.dish.handle",
            ),
        )
        planning.scene_state.link_states = (
            *planning.scene_state.link_states,
            SimpleNamespace(
                link_id="links.objects.dish.handle",
                pose=_pose((4.0, 5.0, 6.0), quaternion),
            ),
        )
        plugin._pose_entity_ids = {"dish": "objects.dish"}
        candidate = PoseEntry(
            "grasp",
            (0.1, 0.0, 0.0),
            (1.0, 0.0, 0.0, 0.0),
        )
        motion = PoseMotion(
            "grasp",
            MotionKind.POSE,
            "arm",
            _pose_target(
                "grasp",
                PoseConfig(
                    PoseSource.INLINE,
                    pose_frame,
                    (candidate,),
                    object="dish",
                    link=link_name,
                ),
            ),
            solver_profile="left_curobo", ee="arm"
        )

        goals = plugin._captured_pose_goals(
            planning,
            _projection(solver.source),
            target,
            motion,
            (candidate,),
        )

        assert goals[0].poses["arm"].position == pytest.approx(expected_position)
        assert goals[0].poses["arm"].quaternion == pytest.approx(quaternion)
        assert goals[0].poses["arm"].frame_id == FrameId("frame.world")

    asyncio.run(scenario())


def test_profiled_arm_moving_trajectory_uses_position_handoff_for_noisy_locked_velocity(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            gripper_velocity=2.0e-3,
            locked_joints={"gripper_leader": -0.7},
        )
        motion = JointMotion(
            "accept-noisy-backend-lock-velocity",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        outcome = await plugin._submit_profiled_arm_bounded(
            target=target,
            motion=motion,
            ordinal=1,
        )

        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert len(session.submissions) == 1
        payload = outcome.postprocess_payload
        assert payload is not None
        assert payload["non_carrier_velocity_diagnostic_outlier_joint_ids"] == ("gripper_leader",)
        assert payload["backend_reported_velocity_semantics"] == "diagnostic_only"
        assert payload["non_carrier_velocity_diagnostic_abs_tolerance_si_per_s"] == 1.0e-3
        assert payload["non_carrier_handoff_envelope_verified"] is True
        assert payload["non_carrier_handoff_maximum_position_drift_si"] == 0.0
        assert payload["non_carrier_handoff_maximum_projected_position_envelope_si"] == 0.0
        assert solver.lock_updates == [(("gripper_leader", -0.7),)]
        assert len(payload["non_carrier_handoff_evidence_sha256"]) == 64
        assert lease.revalidation_calls == [(("robots.arm",), 30.0)]
        assert lease.revalidation.closed is True
        assert lease.closed is True
        assert "mission.capture.completed" in [topic for topic, _ in plugin._events.events]

    asyncio.run(scenario())


def test_profiled_arm_moving_trajectory_rejects_projected_locked_position_escape(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            locked_joints={"gripper_leader": -0.7},
        )
        validated_state = copy.deepcopy(lease.revalidation.validated_at.scene_state)
        articulation = validated_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.gripper_leader")] = -0.6997
        articulation.positions = tuple(positions)
        lease.revalidation.validated_at.scene_state = validated_state
        motion = JointMotion(
            "reject-projected-lock-escape",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match="projects a non-carrier locked joint outside",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert session.submissions == []
        assert solver.lock_updates == [(("gripper_leader", -0.7),)]
        assert lease.revalidation.closed is True
        assert lease.closed is True

    asyncio.run(scenario())


@pytest.mark.parametrize("settles", [True, False])
def test_profiled_arm_replans_changed_locked_position_before_submission(monkeypatch, tmp_path, caplog, settles):
    async def scenario():
        plugin, target, lease, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints={"gripper_leader": -0.7},
        )
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 1)
        validated = lease.revalidation.validated_at
        validated.scene_state = copy.deepcopy(validated.scene_state)
        articulation = validated.scene_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.gripper_leader")] = -0.699
        articulation.positions = tuple(positions)
        original_capture = service.capture

        async def capture(**kwargs):
            if service.calls and settles:
                assert lease.closed and lease.revalidation.closed
                assert plugin._session.submissions == []
                lease.view.scene_state = validated.scene_state
            return await original_capture(**kwargs)

        async def projection(*args, **kwargs):
            return _projection(solver.source)

        monkeypatch.setattr(service, "capture", capture)
        monkeypatch.setattr(mission_module, "capture_curobo_projection", projection)
        motion = JointMotion("settling-lock", MotionKind.JOINTS, "arm", {"joint1": 0.6},
                             solver_profile="left_curobo")
        if settles:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert len(plugin._session.submissions) == 1
            assert solver.lock_updates[-1] == (("gripper_leader", -0.699),)
        else:
            with pytest.raises(mission_module.PluginContractError, match="CAPTURE_STALE"):
                await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
            assert plugin._session.submissions == []
        assert len(service.calls) == 2
        assert lease.closed and lease.revalidation.closed
        retries = [record.getMessage() for record in caplog.records
                   if "cuRobo arm capture retry" in record.getMessage()]
        assert len(retries) == 1
        assert "ordinal=1" in retries[0]
        assert "profile=left_curobo" in retries[0]
        assert "CAPTURE_STALE" in retries[0]
        assert "gripper_leader" in retries[0]

    asyncio.run(scenario())


def test_profiled_arm_moving_trajectory_rejects_same_time_locked_position_change(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, _solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            locked_joints={"gripper_leader": -0.7},
        )
        validated = lease.revalidation.validated_at
        validated_state = copy.deepcopy(validated.scene_state)
        articulation = validated_state.articulation_states[0]
        positions = list(articulation.positions)
        positions[articulation.joint_ids.index("canonical.gripper_leader")] = -0.6999
        articulation.positions = tuple(positions)
        validated.scene_state = validated_state
        validated.observation_ref = ControlObservationRef(
            run_id=validated.run_id,
            generation=validated.generation,
            sim_tick=8,
            sim_time_s=0.07,
            sequence=8,
            captured_monotonic_ns=8,
            schema_version="fastsim.observation/1",
        )
        lease.revalidation.result.validated_observation_ref = validated.observation_ref
        motion = JointMotion(
            "reject-same-time-lock-change",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match="changed a locked joint at the same observation time",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        session = plugin._session
        assert isinstance(session, _ControlSession)
        assert session.submissions == []
        assert lease.closed is True

    asyncio.run(scenario())


def test_profiled_arm_rejects_nonfinite_locked_velocity_before_solver(
    monkeypatch,
    tmp_path,
) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch,
            tmp_path,
            gripper_velocity=math.nan,
            locked_joints={"gripper_leader": -0.7},
        )
        motion = JointMotion(
            "reject-nonfinite-lock-velocity",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.6},
            solver_profile="left_curobo",
        )

        with pytest.raises(
            mission_module.PluginContractError,
            match="non-finite solver or physical state",
        ):
            await plugin._submit_profiled_arm_bounded(
                target=target,
                motion=motion,
                ordinal=1,
            )

        assert solver.calls == []
        assert lease.closed is True

    asyncio.run(scenario())


def test_sealed_arm_submit_cancellation_settles_retained_submission_before_propagating() -> None:
    async def scenario() -> None:
        plugin = plugin_factory().create(_binding())
        session = _CancellationSession()
        task = asyncio.create_task(
            plugin._submit_sealed_arm_control(
                session,
                SimpleNamespace(chunk_id="mission-arm-cancel", tracks=()),
                planning_submission=object(),
                motion_name="lift",
            )
        )
        await session.submit_started.wait()
        task.cancel()
        session.submit_release.set()

        with pytest.raises(asyncio.CancelledError):
            await task

        assert session.cancel_calls == [("mission-arm-cancel", 30.0)]
        assert session.submission.execution.done is True
        assert session.submission.drained is True

    asyncio.run(scenario())


def test_sealed_arm_admission_drain_cancellation_cancels_and_settles_submission() -> None:
    async def scenario() -> None:
        plugin = plugin_factory().create(_binding())
        session = _AdmissionDrainCancellationSession()
        task = asyncio.create_task(
            plugin._submit_sealed_arm_control(
                session,
                SimpleNamespace(chunk_id="mission-arm-admission-drain"),
                planning_submission=object(),
                motion_name="lift",
            )
        )
        await session.submission.drain_started.wait()
        task.cancel()

        with pytest.raises(asyncio.CancelledError):
            await task

        assert session.cancel_calls == [("mission-arm-admission-drain", 30.0)]
        assert session.submission.execution.done is True
        assert session.submission.drained is True

    asyncio.run(scenario())


def test_profiled_arm_rejects_solver_trajectory_with_a_base_axis(monkeypatch, tmp_path) -> None:
    async def scenario() -> None:
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        base_axis_solver = _BaseAxisTrajectorySolverSession(solver.source, solver.root_pose)
        plugin._solver_session = base_axis_solver
        motion = JointMotion(
            "reject-base-axis",
            MotionKind.JOINTS,
            "arm",
            {"joint1": 0.4, "joint2": 0.5},
            solver_profile="left_curobo",
        )

        with pytest.raises(mission_module.PluginContractError, match="outside the captured arm group"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)

        assert base_axis_solver.requests[0][1].start_state.joint_names == ("joint1", "joint2")
        assert lease.closed is True
        assert [topic for topic, _ in plugin._events.events] == [
            "mission.curobo.locked_state.verified",
            "mission.curobo.alignment.sample",
            "mission.curobo.alignment.alarm",
        ]

    asyncio.run(scenario())


def test_transient_carrier_motion_uses_fresh_capture_before_model_binding(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, first, service, solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_velocities=(0.0, 0.0201, 0.0),
        )
        carrier = ("base_x", "base_y", "base_yaw")
        target = replace(target, joint_ids=(*carrier, *target.joint_ids),
                         position_units=("m", "m", "rad", *target.position_units),
                         positions=(0.0, 0.0, 0.0, *target.positions))
        plugin._planned_carrier_joints = {("left_curobo", target.actor, target.group): carrier}
        declaration = plugin._solver_configuration.solvers[0]
        plugin._solver_configuration = replace(plugin._solver_configuration, solvers=(
            replace(declaration, robot_model=replace(declaration.robot_model, planar_joints=carrier)),
        ))
        first.view.geometry_transforms.world_frame_id = "frame.world"
        leases = []
        waits = []

        async def wait_for_progress(after):
            assert leases[-1].closed
            waits.append(after)

        monkeypatch.setattr(plugin, "_wait_for_carrier_settle", wait_for_progress)

        async def capture(**kwargs):
            service.calls.append(kwargs)
            view = _planning(target, carrier_velocities=(0.0, 0.0201 if len(leases) < 2 else 0.0, 0.0))
            view.geometry_transforms.world_frame_id = "frame.world"
            view.capture_id = f"settling-{len(leases)}"
            lease = _Lease(view)
            leases.append(lease)
            return lease

        async def reached_projection(*args, **kwargs):
            assert args[0].capture_id == "settling-2"
            raise RuntimeError("stationary source admitted")

        monkeypatch.setattr(service, "capture", capture)
        monkeypatch.setattr(mission_module, "capture_curobo_projection", reached_projection)
        motion = JointMotion("settling-base", MotionKind.JOINTS, "arm", {"joint1": 0.6},
                             solver_profile="left_curobo")
        with pytest.raises(RuntimeError, match="stationary source admitted"):
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert len(waits) == 2
        assert all(wait is lease.view.observation_ref for wait, lease in zip(waits, leases, strict=False))
        assert len(leases) == 3 and all(lease.closed for lease in leases)
        assert solver.calls == ["apply_locked_joint_positions", "alignment_source"]
        assert not plugin._session.submissions
        assert len([topic for topic, _ in plugin._events.events
                    if topic == "mission.curobo.carrier.settling"]) == 2

    asyncio.run(scenario())


def test_moving_c1_discards_trajectory_and_releases_both_leases_before_waiting(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, first, service, solver = await _configured_plugin(monkeypatch, tmp_path)
        leases = []
        waits = []

        async def capture(**kwargs):
            lease = _Lease(SimpleNamespace(**vars(first.view)))
            leases.append(lease)
            return lease

        async def projection(*args, **kwargs):
            return _projection(solver.source, carrier_yaw=math.pi - 1.0e-8)

        original_state = plugin._captured_arm_joint_state

        def joint_state(planning, *args):
            if len(leases) == 1 and planning is leases[-1].revalidation.validated_at:
                raise mission_module._PlannedCarrierMoving("C1 still moving")
            return original_state(planning, *args)

        async def wait_for_progress(after):
            assert leases[-1].closed and leases[-1].revalidation.closed
            assert not plugin._session.submissions
            assert after is leases[-1].revalidation.validated_at.observation_ref
            waits.append(after)

        monkeypatch.setattr(service, "capture", capture)
        monkeypatch.setattr(mission_module, "capture_curobo_projection", projection)
        monkeypatch.setattr(plugin, "_captured_arm_joint_state", joint_state)
        monkeypatch.setattr(plugin, "_wait_for_carrier_settle", wait_for_progress)
        motion = JointMotion("wait-at-c1", MotionKind.JOINTS, "arm", {"joint1": .6},
                             solver_profile="left_curobo")
        await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1)
        assert len(waits) == 1 and len(leases) == 2
        assert len(plugin._session.submissions) == 1
        assert all(lease.closed and lease.revalidation.closed for lease in leases)
        retries = [payload for topic, payload in plugin._events.events
                   if topic == "mission.curobo.carrier.settling"]
        assert len(retries) == 1 and retries[0]["phase"] == "C1"

    asyncio.run(scenario())


@pytest.mark.parametrize("value", [None, 0, 1, "false", {}, []])
def test_debug_draw_rejects_non_boolean(value):
    binding = _binding()
    with pytest.raises(mission_module.PluginContractError, match="debug_draw must be a boolean"):
        plugin_factory().create(replace(binding, config=freeze({**binding.config, "debug_draw": value})))


@pytest.mark.parametrize('locked', [True, False])
def test_point_closure_requires_captured_follower_locks(monkeypatch, tmp_path, locked):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints={'gripper_leader': -0.7} if locked else {},
        )
        planning = lease.view
        planning.scene_catalog.point_closures = (PointClosureDescriptor(
            "closure", "robots.arm", "closure", "base", "tip",
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), "a" * 64, ("canonical.gripper_leader",),
        ),)
        if locked:
            plugin._captured_locked_joint_evidence(
                planning=planning, target=target, solver_profile='left_curobo',
                bind_non_carrier_from_capture=True,
            )
        else:
            with pytest.raises(mission_module.PluginContractError, match='closed-loop joints'):
                plugin._captured_locked_joint_evidence(
                    planning=planning, target=target, solver_profile='left_curobo',
                    bind_non_carrier_from_capture=True,
                )
            assert solver.calls == []
    asyncio.run(scenario())


def test_point_closure_joint_cannot_be_an_independent_arm_axis(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        planning = lease.view
        planning.scene_catalog.point_closures = (PointClosureDescriptor(
            "closure", "robots.arm", "closure", "base", "tip",
            (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), "a" * 64, ("canonical.joint1",),
        ),)
        assert (
            plugin._captured_joint_state(planning, target, target.joint_ids, FrameId("world")).joint_names
            == target.joint_ids
        )
        with pytest.raises(mission_module.PluginContractError, match='closed-loop joints'):
            plugin._captured_locked_joint_evidence(planning, target, 'left_curobo', True)
        assert solver.calls == []
    asyncio.run(scenario())


def test_configured_carrier_lock_captures_nonzero_current_value(monkeypatch, tmp_path):
    async def scenario():
        captured = (1.5, -2.0, 0.4)
        plugin, target, lease, _service, _solver = await _configured_plugin(
            monkeypatch, tmp_path, carrier_position=captured,
            locked_joints={"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0},
        )
        evidence = plugin._captured_locked_joint_evidence(lease.view, target, "left_curobo", True)
        assert dict(zip(evidence.joint_ids, evidence.overlay_positions, strict=True)) == {
            "base_x": 1.5, "base_y": -2.0, "base_yaw": 0.4,
        }
        assert evidence.positions == captured
    asyncio.run(scenario())


@pytest.mark.parametrize("missing", ("frame", "owner", "world_pose", "ambiguous_pose"))
def test_named_target_link_offset_rejects_incomplete_capture(missing) -> None:
    owner = SimpleNamespace(link_id="robot/link", pose=_pose())
    frame = SimpleNamespace(owner_entity_id="robot", owner_link_id="robot/link", name="tcp", frame_id="robot/tcp")
    pose = SimpleNamespace(source_frame="robot/tcp", target_frame="frame.world", target_T_source=_pose())
    planning = SimpleNamespace(
        scene_catalog=SimpleNamespace(links=()),
        scene_state=SimpleNamespace(link_states=() if missing == "owner" else (owner,)),
        frame_catalog=SimpleNamespace(frames=() if missing == "frame" else (frame,)),
        frame_transforms=() if missing == "world_pose" else (pose,) * (2 if missing == "ambiguous_pose" else 1),
    )
    with pytest.raises(mission_module.PluginContractError, match="unique captured"):
        mission_module.MissionPlugin._captured_target_link_offset(
            planning, SimpleNamespace(entity_id="robot"), "tcp", "robot/link",
        )


@pytest.mark.parametrize("drift, accepted", [(0.001, True), (-0.001, True), (0.001001, False), (-0.001001, False)])
def test_frozen_carrier_revalidation_retains_position_bound(monkeypatch, tmp_path, drift, accepted):
    async def scenario():
        locked = {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0, "gripper_leader": -0.7}
        plugin, target, lease, _, _ = await _configured_plugin(
            monkeypatch, tmp_path, locked_joints=locked, carrier_position=(0.0, 0.0, 0.0),
        )
        plugin._captured_locked_joint_evidence(lease.view, target, "left_curobo", True)
        moved = _planning(target, carrier_position=(drift, 0.0, 0.0))
        if accepted:
            plugin._captured_locked_joint_evidence(moved, target, "left_curobo")
        else:
            with pytest.raises(mission_module.PluginContractError, match="solver position overlay"):
                plugin._captured_locked_joint_evidence(moved, target, "left_curobo")
    asyncio.run(scenario())
