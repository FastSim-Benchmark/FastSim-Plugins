"""Managed FastSim Mission lifecycle over public plugin services only."""

from __future__ import annotations

import asyncio
import math
from contextlib import suppress
from dataclasses import dataclass
from enum import StrEnum
from typing import cast

from fastsim.api.scenario import (
    SCENARIO_READ_SERVICE_ID,
    SCENARIO_READ_SERVICE_KEY,
    ScenarioReadService,
    ScenarioSection,
)
from fastsim.api.services import (
    CONTROL_SERVICE_ID,
    CONTROL_TARGET_SERVICE_ID,
    ControlCommandSpaceDescriptor,
    ControlTargetDescriptor,
    ScopedControlService,
    ScopedControlSession,
    ScopedControlTargetService,
)
from fastsim.control import (
    ActuatorResource,
    ChunkExecutionPolicy,
    ChunkStatus,
    CommandSpaceId,
    ControlChunk,
    ControlFrame,
    ControllerId,
    ControlProvenance,
    ControlTrack,
    InterpolationMode,
    ResourceGroupId,
)
from fastsim.plan import FrozenDict, ImmutableValue
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginStopReason
from fastsim.runtime import EntityId

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .behavior import MissionBehaviorError, admit_behavior_task
from .task.config.admission import AdmittedTask
from .task.motions import JointMotion, NavigationMotion
from .task.result import Err, Ok
from .task.solver import TaskSolverConfiguration, decode_solver_configuration


class MissionPluginState(StrEnum):
    CREATED = "created"
    PREPARED = "prepared"
    STARTED = "started"
    STOPPED = "stopped"
    CLOSED = "closed"


@dataclass(frozen=True, slots=True)
class MissionExecutionSummary:
    action_count: int
    motion_count: int


@dataclass(slots=True)
class _MissionTargetState:
    actor: str
    entity_id: str
    group: str
    controller_id: str
    command_space_id: str
    joint_ids: tuple[str, ...]
    positions: tuple[float, ...]
    position_units: tuple[str, ...]
    descriptor: ControlTargetDescriptor
    spawn_xyz_m: tuple[float, float, float]
    spawn_yaw: float


def _number_config(value: object, name: str, *, maximum: float) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PluginContractError(f"{name} must be a number")
    converted = float(value)
    if not 0.0 < converted <= maximum:
        raise PluginContractError(f"{name} must be finite and in (0, {maximum:g}]")
    return converted


class MissionPlugin:
    """Execute one admitted ``scenario.behavior.task`` as ordered direct Motions."""

    def __init__(self, binding: PluginBinding) -> None:
        if not isinstance(binding, PluginBinding):
            raise PluginContractError("FastSim Mission requires a canonical PluginBinding")
        if (binding.plugin_id, binding.plugin_version, binding.role) != (
            PLUGIN_ID,
            PLUGIN_VERSION,
            "control_producer",
        ):
            raise PluginContractError("FastSim Mission binding differs from its component contract")
        duration_s = _number_config(binding.config.get("motion_duration_s", 0.1), "motion_duration_s", maximum=60.0)
        timeout_s = _number_config(
            binding.config.get("motion_timeout_s", 30.0),
            "motion_timeout_s",
            maximum=3600.0,
        )
        try:
            solver_configuration = decode_solver_configuration(binding.config.get("solvers", {}))
        except ValueError as error:
            raise PluginContractError(f"invalid Mission solver configuration: {error}") from error
        self._binding = binding
        self._motion_duration_s = duration_s
        self._motion_timeout_s = timeout_s
        self._solver_configuration = solver_configuration
        self._state = MissionPluginState.CREATED
        self._task: AdmittedTask | None = None
        self._control: ScopedControlService | None = None
        self._navigation_groups: dict[str, str] = {}
        self._targets: dict[tuple[str, str], _MissionTargetState] = {}
        self._session: ScopedControlSession | None = None
        self._heartbeat: asyncio.Task[None] | None = None
        self._worker: asyncio.Task[MissionExecutionSummary] | None = None
        self._summary: MissionExecutionSummary | None = None

    @property
    def state(self) -> MissionPluginState:
        return self._state

    @property
    def summary(self) -> MissionExecutionSummary | None:
        return self._summary

    @property
    def solver_configuration(self) -> TaskSolverConfiguration:
        return self._solver_configuration

    async def prepare(self, context: PluginRuntimeContext) -> None:
        if self._state is not MissionPluginState.CREATED:
            raise PluginContractError("FastSim Mission prepare may run exactly once")
        if type(context) is not PluginRuntimeContext or context.binding != self._binding:
            raise PluginContractError("FastSim Mission runtime context differs from the factory binding")
        scenario = context.services.require(SCENARIO_READ_SERVICE_KEY)
        if not isinstance(scenario, ScenarioReadService) or scenario.service_id != SCENARIO_READ_SERVICE_ID:
            raise PluginContractError("scenario.read has an incompatible public contract")
        identity = scenario.identity()
        if (identity.run_id, identity.plan_digest) != (context.run_id, context.plan_digest):
            raise PluginContractError("Scenario identity differs from the Mission runtime context")
        scene = scenario.get(ScenarioSection.SCENE)
        behavior = scenario.get(ScenarioSection.BEHAVIOR)
        if type(scene) is not FrozenDict or type(behavior) is not FrozenDict:
            raise PluginContractError("FastSim Mission requires locked scene and behavior mappings")
        admitted = admit_behavior_task(behavior, task_name=self._binding.instance)
        match admitted:
            case Err(error):
                self._raise_behavior_error(error)
            case Ok(task):
                pass
        targets = context.services.require("control.targets")
        if not isinstance(targets, ScopedControlTargetService) or targets.service_id != CONTROL_TARGET_SERVICE_ID:
            raise PluginContractError("control.targets has an incompatible public contract")
        control = context.services.require("control")
        if not isinstance(control, ScopedControlService) or control.service_id != CONTROL_SERVICE_ID:
            raise PluginContractError("control has an incompatible public contract")
        self._navigation_groups, self._targets = self._preflight_targets(task, targets, scene)
        self._task = task
        self._control = control
        self._state = MissionPluginState.PREPARED

    async def start(self) -> None:
        if self._state is not MissionPluginState.PREPARED or self._task is None or self._control is None:
            raise PluginContractError("FastSim Mission start requires successful prepare")
        self._state = MissionPluginState.STARTED
        self._worker = asyncio.create_task(
            self._execute_task(self._task, self._control),
            name=f"fastsim-mission:{self._binding.instance}:task",
        )

    async def stop(self, reason: PluginStopReason) -> None:
        if not isinstance(reason, PluginStopReason):
            raise PluginContractError("FastSim Mission stop reason is invalid")
        if self._state in {MissionPluginState.STOPPED, MissionPluginState.CLOSED}:
            return
        await self._cancel_worker()
        await self._close_control_session()
        self._state = MissionPluginState.STOPPED

    async def close(self) -> None:
        if self._state is MissionPluginState.CLOSED:
            return
        await self._cancel_worker()
        await self._close_control_session()
        self._state = MissionPluginState.CLOSED

    async def _execute_task(
        self,
        task: AdmittedTask,
        control: ScopedControlService,
    ) -> MissionExecutionSummary:
        motion_count = 0
        session = await control.open_session(self._motion_timeout_s)
        self._session = session
        self._heartbeat = asyncio.create_task(
            self._heartbeat_session(session),
            name=f"fastsim-mission:{self._binding.instance}:heartbeat",
        )
        primary: BaseException | None = None
        try:
            for action in task.task.actions:
                for motion in action.motion_list:
                    group = motion.arm if isinstance(motion, JointMotion) else self._navigation_groups[action.robot]
                    target = self._targets[action.robot, group]
                    if isinstance(motion, JointMotion):
                        authored = dict(motion.joints)
                        positions = tuple(
                            authored.get(joint_id, current)
                            for joint_id, current in zip(target.joint_ids, target.positions, strict=True)
                        )
                    else:
                        assert isinstance(motion, NavigationMotion)
                        positions = self._navigation_joint_positions(target, motion)
                    await self._submit_direct_joint_motion(
                        session,
                        target=target,
                        positions=positions,
                        ordinal=motion_count + 1,
                        motion_name=motion.name,
                    )
                    target.positions = positions
                    motion_count += 1
            summary = MissionExecutionSummary(len(task.task.actions), motion_count)
            self._summary = summary
            return summary
        except BaseException as error:
            primary = error
            raise
        finally:
            cleanup_failures: list[BaseException] = []
            for cleanup in (self._close_control_session,):
                try:
                    await cleanup()
                except BaseException as caught_cleanup_error:
                    cleanup_failures.append(caught_cleanup_error)
            if primary is not None:
                for cleanup_failure_note in cleanup_failures:
                    primary.add_note(f"additional Mission cleanup failure: {cleanup_failure_note}")
            elif cleanup_failures:
                cleanup_failure = cleanup_failures[0]
                for extra in cleanup_failures[1:]:
                    cleanup_failure.add_note(f"additional Mission cleanup failure: {extra}")
                raise cleanup_failure

    async def _submit_direct_joint_motion(
        self,
        session: ScopedControlSession,
        *,
        target: _MissionTargetState,
        positions: tuple[float, ...],
        ordinal: int,
        motion_name: str,
    ) -> None:
        context = await session.observe(self._motion_timeout_s)
        axes = target.joint_ids
        track_id = f"mission-track-{ordinal:08d}"
        chunk = ControlChunk(
            run_id=context.run_id,
            chunk_id=f"mission-chunk-{ordinal:08d}",
            session_id=session.session_id,
            generation=context.generation,
            dependency=context.dependency,
            observation=context.observation_ref,
            tracks=(
                ControlTrack(
                    track_id=track_id,
                    resource=ActuatorResource(EntityId(target.entity_id), ResourceGroupId(target.group)),
                    controller=ControllerId(target.controller_id),
                    command_space=CommandSpaceId(target.command_space_id),
                    frames=(
                        ControlFrame(0.0, axes, target.positions, target.position_units),
                        ControlFrame(self._motion_duration_s, axes, positions, target.position_units),
                    ),
                    interpolation=InterpolationMode.LINEAR,
                ),
            ),
            execution=ChunkExecutionPolicy(),
            provenance=ControlProvenance(
                producer=PLUGIN_ID,
                producer_version=PLUGIN_VERSION,
                trace_id=f"mission-motion-{ordinal:08d}",
            ),
        )
        submission = await session.submit(chunk)
        await submission.wait_admitted_async(self._motion_timeout_s)
        result = await submission.wait_result_async(self._motion_timeout_s)
        if result.status is not ChunkStatus.SUCCEEDED:
            reason = "" if result.reason_code is None else f" ({result.reason_code})"
            raise PluginContractError(
                f"Mission Motion {motion_name!r} control finished with {result.status.value}{reason}"
            )

    async def _heartbeat_session(self, session: ScopedControlSession) -> None:
        while True:
            await asyncio.sleep(0.25)
            ticket = await session.heartbeat(self._motion_timeout_s)
            await ticket.async_result(self._motion_timeout_s)

    async def _close_control_session(self) -> None:
        heartbeat = self._heartbeat
        self._heartbeat = None
        if heartbeat is not None:
            heartbeat.cancel()
            with suppress(asyncio.CancelledError):
                await heartbeat
        session = self._session
        self._session = None
        if session is not None and not session.closed:
            await session.close(self._motion_timeout_s)

    async def _cancel_worker(self) -> None:
        worker = self._worker
        if worker is None:
            return
        if not worker.done():
            worker.cancel()
        try:
            await worker
        except asyncio.CancelledError:
            pass
        except Exception:
            pass
        self._worker = None

    @staticmethod
    def _raise_behavior_error(error: MissionBehaviorError) -> None:
        raise PluginContractError(f"{error.code} at {error.path}: {error.message}")

    @staticmethod
    def _preflight_targets(
        task: AdmittedTask,
        targets: ScopedControlTargetService,
        scene: FrozenDict[str, ImmutableValue],
    ) -> tuple[dict[str, str], dict[tuple[str, str], _MissionTargetState]]:
        available = {(item.binding_role, item.resource_group): item for item in targets.descriptors}
        navigation_groups: dict[str, str] = {}
        used: dict[tuple[str, str], ControlTargetDescriptor] = {}
        for action in task.task.actions:
            for motion in action.motion_list:
                if isinstance(motion, JointMotion):
                    descriptor = available.get((action.robot, motion.arm))
                    if descriptor is None:
                        raise PluginContractError(
                            f"Mission target {action.robot!r}/{motion.arm!r} is outside the compiled FastSim grant"
                        )
                    space = MissionPlugin._joint_space(descriptor)
                    axes = tuple(axis.name for axis in space.axes)
                    missing = tuple(sorted(set(motion.joints) - set(axes)))
                    if missing:
                        raise PluginContractError(
                            f"Mission Motion {motion.name!r} requests unavailable joint {missing[0]!r}"
                        )
                    used[action.robot, motion.arm] = descriptor
                    continue

                assert isinstance(motion, NavigationMotion)
                candidates = tuple(
                    descriptor
                    for (role, _group), descriptor in available.items()
                    if role == action.robot and descriptor.embedded_base_joints is not None
                )
                if len(candidates) != 1:
                    raise PluginContractError(
                        f"Mission navigation target {action.robot!r} must have exactly one "
                        "manifest-declared embedded base group"
                    )
                descriptor = candidates[0]
                embedded = descriptor.embedded_base_joints
                assert embedded is not None
                if "holonomic" not in embedded.supported_models:
                    raise PluginContractError(
                        f"Mission navigation target {action.robot!r}/{descriptor.resource_group!r} "
                        "must support holonomic embedded-base motion"
                    )
                space = MissionPlugin._joint_space(descriptor)
                if tuple(axis.name for axis in space.axes) != embedded.physical_joint_names or tuple(
                    axis.units for axis in space.axes
                ) != tuple((unit,) for unit in embedded.units):
                    raise PluginContractError(
                        f"Mission navigation target {action.robot!r}/{descriptor.resource_group!r} "
                        "joint.position@1 differs from its embedded-base declaration"
                    )
                previous = navigation_groups.setdefault(action.robot, descriptor.resource_group)
                if previous != descriptor.resource_group:
                    raise PluginContractError(
                        f"Mission navigation target {action.robot!r} changed physical resource groups"
                    )
                used[action.robot, descriptor.resource_group] = descriptor
        states = {key: MissionPlugin._initial_target_state(scene, descriptor) for key, descriptor in used.items()}
        return navigation_groups, states

    @staticmethod
    def _initial_target_state(
        scene: FrozenDict[str, ImmutableValue],
        descriptor: ControlTargetDescriptor,
    ) -> _MissionTargetState:
        matches: list[FrozenDict[str, ImmutableValue]] = []
        for collection in scene.values():
            if type(collection) is not FrozenDict:
                continue
            for entity in collection.values():
                if type(entity) is FrozenDict and entity.get("id") == descriptor.entity_id:
                    matches.append(entity)
        if len(matches) != 1:
            raise PluginContractError(f"Mission target {descriptor.entity_id!r} has no unique locked Scenario entity")
        locked_entity = matches[0]
        pose = locked_entity.get("pose")
        initial_state = locked_entity.get("initial_state")
        joints = initial_state.get("joints") if type(initial_state) is FrozenDict else None
        if type(pose) is not FrozenDict or type(joints) is not FrozenDict:
            raise PluginContractError(
                f"Mission target {descriptor.entity_id!r} requires locked pose and initial joint state"
            )
        xyz_m = pose.get("xyz_m")
        quat_xyzw = pose.get("quat_xyzw")
        if (
            type(xyz_m) is not tuple
            or len(xyz_m) != 3
            or type(quat_xyzw) is not tuple
            or len(quat_xyzw) != 4
            or any(type(value) not in (int, float) for value in (*xyz_m, *quat_xyzw))
        ):
            raise PluginContractError(f"Mission target {descriptor.entity_id!r} has an invalid locked pose")
        space = MissionPlugin._joint_space(descriptor)
        controllers = tuple(
            execution.controller_id
            for execution in descriptor.controller_executions
            if execution.controller_id in space.controller_ids and "hold" in execution.terminal_policies
        )
        if len(controllers) != 1:
            raise PluginContractError(
                f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must have exactly one safe joint position controller"
            )
        positions: list[float] = []
        units: list[str] = []
        for axis in space.axes:
            joint = joints.get(axis.name)
            position = joint.get("position") if type(joint) is FrozenDict else None
            if type(position) not in (int, float) or not math.isfinite(float(cast(int | float, position))):
                raise PluginContractError(
                    f"Mission target {descriptor.entity_id!r} requires an initial position for joint {axis.name!r}"
                )
            if len(axis.units) != 1 or axis.units[0] not in {"m", "rad"}:
                raise PluginContractError(
                    f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                    "must use exact m/rad joint position units"
                )
            positions.append(float(cast(int | float, position)))
            units.append(axis.units[0])
        qx, qy, qz, qw = (float(cast(int | float, value)) for value in quat_xyzw)
        spawn_yaw = math.atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz),
        )
        return _MissionTargetState(
            actor=descriptor.binding_role,
            entity_id=descriptor.entity_id,
            group=descriptor.resource_group,
            controller_id=controllers[0],
            command_space_id=space.command_space_id,
            joint_ids=tuple(axis.name for axis in space.axes),
            positions=tuple(positions),
            position_units=tuple(units),
            descriptor=descriptor,
            spawn_xyz_m=(
                float(cast(int | float, xyz_m[0])),
                float(cast(int | float, xyz_m[1])),
                float(cast(int | float, xyz_m[2])),
            ),
            spawn_yaw=spawn_yaw,
        )

    @staticmethod
    def _navigation_joint_positions(
        target: _MissionTargetState,
        motion: NavigationMotion,
    ) -> tuple[float, ...]:
        embedded = target.descriptor.embedded_base_joints
        if embedded is None or target.joint_ids != embedded.physical_joint_names:
            raise PluginContractError(
                f"Mission navigation target {target.actor!r}/{target.group!r} lost its embedded-base declaration"
            )
        delta_world_x = motion.pose.x - target.spawn_xyz_m[0]
        delta_world_y = motion.pose.y - target.spawn_xyz_m[1]
        cosine = math.cos(target.spawn_yaw)
        sine = math.sin(target.spawn_yaw)
        delta_joint_x = cosine * delta_world_x + sine * delta_world_y
        delta_joint_y = -sine * delta_world_x + cosine * delta_world_y
        target_yaw = math.atan2(
            math.sin(motion.pose.yaw - target.spawn_yaw),
            math.cos(motion.pose.yaw - target.spawn_yaw),
        )
        return (
            delta_joint_x,
            delta_joint_y,
            target_yaw,
        )

    @staticmethod
    def _joint_space(descriptor: ControlTargetDescriptor) -> ControlCommandSpaceDescriptor:
        matches = tuple(item for item in descriptor.command_spaces if item.command_space_id == "joint.position@1")
        if len(matches) != 1:
            raise PluginContractError(
                f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                "must advertise exactly one joint.position@1 command space"
            )
        return matches[0]


__all__ = ("MissionExecutionSummary", "MissionPlugin", "MissionPluginState")
