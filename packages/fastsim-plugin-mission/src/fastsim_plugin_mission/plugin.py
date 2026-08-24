"""Managed FastSim Mission lifecycle over public plugin services only."""

from __future__ import annotations

import asyncio
import hashlib
import json
import math
from collections.abc import Iterable, Mapping
from contextlib import suppress
from dataclasses import dataclass
from enum import StrEnum
from typing import Protocol, cast

from fastsim.api.frames import TransformStamped
from fastsim.api.geometry import GeometryCatalogSnapshot, GeometryTransform
from fastsim.api.planning import PlanningGeometryResourceRef
from fastsim.api.scenario import (
    SCENARIO_READ_SERVICE_ID,
    SCENARIO_READ_SERVICE_KEY,
    ScenarioReadService,
    ScenarioSection,
)
from fastsim.api.scene import Pose, SceneStateSnapshot
from fastsim.api.services import (
    CONTROL_SERVICE_ID,
    CONTROL_TARGET_SERVICE_ID,
    EVENT_PUBLISH_SERVICE_ID,
    ControlCommandSpaceDescriptor,
    ControlTargetDescriptor,
    PublishedPluginEvent,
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
from fastsim.plugins.easy import PluginCapture, PluginClient, PluginControlStatus, PluginTargetView
from fastsim.runtime import EntityId

from ._contract import PLUGIN_ID, PLUGIN_VERSION
from .behavior import MissionBehaviorError, admit_behavior_task
from .task.config.admission import AdmittedTask
from .task.motions import JointMotion, NavigationMotion
from .task.result import Err, Ok
from .task.solver import TaskSolverConfiguration, decode_solver_configuration

_CAPTURE_STALE_RETRY_LIMIT = 16
_GEOMETRY_RESOURCE_SAMPLE_LIMIT = 8
_JSON_HASH_BATCH_SIZE = 1_024
_JSON_ENCODER = json.JSONEncoder(ensure_ascii=True, separators=(",", ":"), sort_keys=True)

_GeometryResourceIdentity = tuple[str, str, str, str, str, int, int]
_GeometrySampleIdentity = tuple[str, str, int, int, int, str, str]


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
    world_capture_count: int = 0
    geometry_resource_count: int = 0


@dataclass(frozen=True, slots=True)
class MissionGeometryResourceEvidence:
    """Digest-only evidence for one resource read through a public capture lease."""

    geometry_id: str
    representation: str
    sha256: str
    byte_size: int


@dataclass(frozen=True, slots=True)
class MissionWorldCaptureEvidence:
    """Bounded evidence that Mission consumed one coherent public planning view."""

    capture_id: str
    actor: str
    group: str
    generation: int
    sim_tick: int
    scene_sequence: int
    world_revision: int
    catalog_revision: int
    attachment_revision: int
    live_joint_positions: tuple[float, ...]
    entity_state_count: int
    link_state_count: int
    articulation_state_count: int
    attachment_count: int
    frame_transform_count: int
    geometry_revision: int | None
    geometry_transform_revision: int | None
    geometry_transform_count: int
    geometry_resource_reference_count: int
    scene_state_sha256: str
    frame_transforms_sha256: str
    geometry_transforms_sha256: str | None
    resources: tuple[MissionGeometryResourceEvidence, ...]


@dataclass(frozen=True, slots=True)
class _WorldCaptureConfig:
    enabled: bool = False
    geometry: bool = False


class _EventPublisher(Protocol):
    @property
    def service_id(self) -> str: ...

    def publish(
        self,
        topic: str,
        payload: Mapping[str, object] | None = None,
    ) -> PublishedPluginEvent: ...


class _Digest(Protocol):
    def update(self, data: bytes) -> None: ...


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


def _world_capture_config(value: object) -> _WorldCaptureConfig:
    if value is None:
        return _WorldCaptureConfig()
    if not isinstance(value, Mapping):
        raise PluginContractError("world_capture must be a mapping")
    unknown = sorted(set(value) - {"enabled", "geometry"})
    if unknown:
        raise PluginContractError(f"world_capture contains unknown field {unknown[0]!r}")
    enabled = value.get("enabled", False)
    geometry = value.get("geometry", False)
    if type(enabled) is not bool or type(geometry) is not bool:
        raise PluginContractError("world_capture.enabled and world_capture.geometry must be booleans")
    if geometry and not enabled:
        raise PluginContractError("world_capture.geometry requires world_capture.enabled: true")
    return _WorldCaptureConfig(enabled=enabled, geometry=geometry)


def _sha256_json(value: object) -> str:
    digest = hashlib.sha256()
    _update_sha256_json(digest, value)
    return digest.hexdigest()


def _update_sha256_json(digest: _Digest, value: object) -> None:
    """Feed canonical JSON without materializing its complete string or bytes."""

    for chunk in _JSON_ENCODER.iterencode(value):
        digest.update(chunk.encode("utf-8"))


def _update_sha256_json_array(digest: _Digest, values: Iterable[object]) -> None:
    digest.update(b"[")
    batch: list[object] = []
    separator = b""
    for value in values:
        batch.append(value)
        if len(batch) < _JSON_HASH_BATCH_SIZE:
            continue
        payload = _JSON_ENCODER.encode(batch).encode("utf-8")
        digest.update(separator)
        digest.update(payload[1:-1])
        separator = b","
        batch.clear()
    if batch:
        payload = _JSON_ENCODER.encode(batch).encode("utf-8")
        digest.update(separator)
        digest.update(payload[1:-1])
    digest.update(b"]")


def _sha256_json_array(values: Iterable[object]) -> str:
    digest = hashlib.sha256()
    _update_sha256_json_array(digest, values)
    return digest.hexdigest()


def _pose_value(pose: Pose) -> tuple[object, ...]:
    return (
        pose.frame_id,
        tuple(pose.xyz_m),
        tuple(pose.quat_xyzw),
    )


def _scene_state_sha256(scene: SceneStateSnapshot) -> str:
    """Preserve the v1 evidence value while bounding serialization memory."""

    digest = hashlib.sha256()
    digest.update(b'{"articulations":')
    _update_sha256_json_array(
        digest,
        ((item.entity_id, item.joint_ids, item.positions, item.velocities) for item in scene.articulation_states),
    )
    digest.update(b',"attachments":')
    _update_sha256_json_array(digest, (item.attachment_id for item in scene.attachments))
    digest.update(b',"entities":')
    _update_sha256_json_array(digest, ((item.entity_id, _pose_value(item.pose)) for item in scene.entity_states))
    digest.update(b',"links":')
    _update_sha256_json_array(digest, ((item.link_id, _pose_value(item.pose)) for item in scene.link_states))
    digest.update(b"}")
    return digest.hexdigest()


def _frame_transforms_sha256(transforms: Iterable[TransformStamped]) -> str:
    return _sha256_json_array(
        (item.target_frame, item.source_frame, _pose_value(item.target_T_source)) for item in transforms
    )


def _geometry_transforms_sha256(transforms: Iterable[GeometryTransform]) -> str:
    return _sha256_json_array((item.geometry_id, _pose_value(item.world_pose)) for item in transforms)


def _geometry_resource_identity(ref: PlanningGeometryResourceRef) -> _GeometryResourceIdentity:
    return (
        ref.resource_ref_id,
        ref.geometry_id,
        ref.representation.value,
        ref.content_profile.value,
        ref.sha256,
        ref.catalog_revision,
        ref.geometry_revision,
    )


def _geometry_sample_identity(
    catalog: GeometryCatalogSnapshot,
    refs: tuple[PlanningGeometryResourceRef, ...],
) -> _GeometrySampleIdentity:
    """Identify the exact immutable catalog and resource-reference sequence."""

    return (
        catalog.run_id,
        catalog.plan_digest,
        catalog.generation,
        catalog.catalog_revision,
        catalog.geometry_revision,
        catalog.content_sha256,
        _sha256_json_array(_geometry_resource_identity(ref) for ref in refs),
    )


def _sample_geometry_resource_refs(
    catalog: GeometryCatalogSnapshot | None,
    refs: tuple[PlanningGeometryResourceRef, ...],
) -> tuple[PlanningGeometryResourceRef, ...]:
    """Choose bounded, deterministic coverage across entity/representation groups."""

    if not refs:
        return ()
    owner_by_geometry = {} if catalog is None else {entry.geometry_id: entry.entity_id for entry in catalog.entries}
    ranked = tuple(
        sorted(
            refs,
            key=lambda ref: (
                owner_by_geometry.get(ref.geometry_id, "").encode("utf-8"),
                ref.representation.value.encode("utf-8"),
                ref.geometry_id.encode("utf-8"),
            ),
        )
    )
    selected: list[PlanningGeometryResourceRef] = []
    selected_ids: set[str] = set()
    covered_groups: set[tuple[str, str]] = set()
    for ref in ranked:
        group = (owner_by_geometry.get(ref.geometry_id, ""), ref.representation.value)
        if group in covered_groups:
            continue
        selected.append(ref)
        selected_ids.add(ref.geometry_id)
        covered_groups.add(group)
        if len(selected) == _GEOMETRY_RESOURCE_SAMPLE_LIMIT:
            return tuple(selected)
    for ref in ranked:
        if ref.geometry_id in selected_ids:
            continue
        selected.append(ref)
        if len(selected) == _GEOMETRY_RESOURCE_SAMPLE_LIMIT:
            break
    return tuple(selected)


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
        world_capture = _world_capture_config(binding.config.get("world_capture"))
        self._binding = binding
        self._motion_duration_s = duration_s
        self._motion_timeout_s = timeout_s
        self._solver_configuration = solver_configuration
        self._world_capture = world_capture
        self._state = MissionPluginState.CREATED
        self._task: AdmittedTask | None = None
        self._control: ScopedControlService | None = None
        self._events: _EventPublisher | None = None
        self._navigation_groups: dict[str, str] = {}
        self._targets: dict[tuple[str, str], _MissionTargetState] = {}
        self._session: ScopedControlSession | None = None
        self._heartbeat: asyncio.Task[None] | None = None
        self._client: PluginClient | None = None
        self._worker: asyncio.Task[MissionExecutionSummary] | None = None
        self._summary: MissionExecutionSummary | None = None
        self._world_capture_evidence: list[MissionWorldCaptureEvidence] = []
        self._geometry_sample_identity: _GeometrySampleIdentity | None = None
        self._geometry_sample_refs: tuple[PlanningGeometryResourceRef, ...] = ()

    @property
    def state(self) -> MissionPluginState:
        return self._state

    @property
    def summary(self) -> MissionExecutionSummary | None:
        return self._summary

    @property
    def solver_configuration(self) -> TaskSolverConfiguration:
        return self._solver_configuration

    @property
    def world_capture_evidence(self) -> tuple[MissionWorldCaptureEvidence, ...]:
        return tuple(self._world_capture_evidence)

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
        events = context.services.require("event.publish")
        if getattr(events, "service_id", None) != EVENT_PUBLISH_SERVICE_ID or not callable(
            getattr(events, "publish", None)
        ):
            raise PluginContractError("event.publish has an incompatible public contract")
        self._navigation_groups, self._targets = self._preflight_targets(
            task,
            targets,
            scene,
            require_locked_positions=not self._world_capture.enabled,
        )
        if self._world_capture.enabled:
            try:
                self._client = PluginClient(context)
            except Exception as error:
                raise PluginContractError(
                    "world_capture requires the public planning.capture, control, and control.targets services"
                ) from error
        self._task = task
        self._control = control
        self._events = cast(_EventPublisher, events)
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
        await self._close_plugin_client()
        self._state = MissionPluginState.STOPPED

    async def close(self) -> None:
        if self._state is MissionPluginState.CLOSED:
            return
        await self._cancel_worker()
        await self._close_control_session()
        await self._close_plugin_client()
        self._state = MissionPluginState.CLOSED

    async def _execute_task(
        self,
        task: AdmittedTask,
        control: ScopedControlService,
    ) -> MissionExecutionSummary:
        motion_count = 0
        session: ScopedControlSession | None = None
        if self._client is None:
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
                    if not isinstance(motion, (JointMotion, NavigationMotion)):
                        raise PluginContractError("admitted Mission Task contained an unsupported Motion")
                    group = motion.arm if isinstance(motion, JointMotion) else self._navigation_groups[action.robot]
                    target = self._targets[action.robot, group]
                    ordinal = motion_count + 1
                    self._publish(
                        "mission.motion.started",
                        {
                            "ordinal": ordinal,
                            "action": action.name,
                            "motion": motion.name,
                            "actor": target.actor,
                            "entity_id": target.entity_id,
                            "group": target.group,
                        },
                    )
                    if self._client is not None:
                        positions = await self._submit_captured_motion(
                            self._client,
                            target=target,
                            motion=motion,
                            ordinal=ordinal,
                        )
                    else:
                        assert session is not None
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
                            ordinal=ordinal,
                            motion_name=motion.name,
                        )
                    self._publish(
                        "mission.motion.completed",
                        {
                            "ordinal": ordinal,
                            "action": action.name,
                            "motion": motion.name,
                            "actor": target.actor,
                            "entity_id": target.entity_id,
                            "group": target.group,
                            "terminal_status": "succeeded",
                            "target_positions_sha256": _sha256_json(positions),
                        },
                    )
                    target.positions = positions
                    motion_count += 1
            summary = MissionExecutionSummary(
                len(task.task.actions),
                motion_count,
                len(self._world_capture_evidence),
                sum(len(item.resources) for item in self._world_capture_evidence),
            )
            self._summary = summary
            self._publish(
                "mission.completed",
                {
                    "action_count": summary.action_count,
                    "motion_count": summary.motion_count,
                    "world_capture_count": summary.world_capture_count,
                    "geometry_resource_count": summary.geometry_resource_count,
                    "terminal_status": "succeeded",
                },
            )
            return summary
        except BaseException as error:
            primary = error
            raise
        finally:
            cleanup_failures: list[BaseException] = []
            for cleanup in (self._close_control_session, self._close_plugin_client):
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

    async def _submit_captured_motion(
        self,
        client: PluginClient,
        *,
        target: _MissionTargetState,
        motion: JointMotion | NavigationMotion,
        ordinal: int,
    ) -> tuple[float, ...]:
        for attempt in range(_CAPTURE_STALE_RETRY_LIMIT + 1):
            source = await client.capture(
                target.actor,
                target.group,
                geometry=self._world_capture.geometry,
                timeout=self._motion_timeout_s,
            )
            try:
                live = source.view.target(target.actor, target.group)
                self._validate_captured_target(target, live)
                evidence = await self._capture_evidence(source, live)
                if isinstance(motion, JointMotion):
                    authored = dict(motion.joints)
                    positions = tuple(
                        authored.get(joint_id, current)
                        for joint_id, current in zip(live.joint_ids, live.positions, strict=True)
                    )
                else:
                    positions = self._navigation_joint_positions(target, motion)
                result = await client.control.joints(
                    (live.positions, positions),
                    source=source,
                    dt=self._motion_duration_s,
                    expected_motion_entities=(target.entity_id,),
                    wait_until_settled=True,
                    timeout=self._motion_timeout_s,
                )
                if not result.ok and result.status is PluginControlStatus.CAPTURE_STALE:
                    if attempt < _CAPTURE_STALE_RETRY_LIMIT:
                        continue
                    raise PluginContractError(
                        f"Mission Motion {motion.name!r} public capture/control failed with "
                        f"{result.status.value}: {result.message}"
                    )
                if not result.ok:
                    status = (
                        result.status.value if isinstance(result.status, PluginControlStatus) else str(result.status)
                    )
                    raise PluginContractError(
                        f"Mission Motion {motion.name!r} public capture/control failed with {status}: {result.message}"
                    )
                self._world_capture_evidence.append(evidence)
                self._publish(
                    "mission.capture.completed",
                    {
                        "ordinal": ordinal,
                        "capture_id": evidence.capture_id,
                        "actor": evidence.actor,
                        "group": evidence.group,
                        "generation": evidence.generation,
                        "sim_tick": evidence.sim_tick,
                        "world_revision": evidence.world_revision,
                        "catalog_revision": evidence.catalog_revision,
                        "geometry_revision": evidence.geometry_revision,
                        "geometry_transform_revision": evidence.geometry_transform_revision,
                        "geometry_transform_count": evidence.geometry_transform_count,
                        "geometry_resource_reference_count": evidence.geometry_resource_reference_count,
                        "geometry_resource_count": len(evidence.resources),
                        "scene_state_sha256": evidence.scene_state_sha256,
                        "frame_transforms_sha256": evidence.frame_transforms_sha256,
                        "geometry_transforms_sha256": evidence.geometry_transforms_sha256,
                    },
                )
                return positions
            finally:
                if not source.closed:
                    await source.close()
        raise AssertionError("bounded Mission capture-stale retry loop did not return")

    def _publish(self, topic: str, payload: Mapping[str, object]) -> PublishedPluginEvent:
        publisher = self._events
        if publisher is None:
            raise PluginContractError("Mission event publisher is unavailable")
        return publisher.publish(topic, payload)

    @staticmethod
    def _validate_captured_target(target: _MissionTargetState, live: PluginTargetView) -> None:
        if (live.actor, live.entity_id, live.group) != (target.actor, target.entity_id, target.group):
            raise PluginContractError("public planning capture returned a different Mission control target")
        if live.joint_ids != target.joint_ids or live.position_units != target.position_units:
            raise PluginContractError("public planning capture target axes or units differ from control.targets")

    async def _capture_evidence(
        self,
        source: PluginCapture,
        live: PluginTargetView,
    ) -> MissionWorldCaptureEvidence:
        planning = source.view.planning
        expected_profile = "collision-aware" if self._world_capture.geometry else "static"
        if planning.profile != expected_profile:
            raise PluginContractError(
                f"public planning capture returned profile {planning.profile!r}, expected {expected_profile!r}"
            )
        scene = planning.scene_state
        geometry = planning.geometry_transforms
        catalog = planning.geometry_catalog
        if self._world_capture.geometry and (catalog is None or geometry is None):
            raise PluginContractError("collision-aware planning capture omitted geometry catalog or transforms")
        sampled_refs = self._sample_geometry_resource_refs(catalog, planning.geometry_resources)
        resolved_resources: list[MissionGeometryResourceEvidence] = []
        for ref in sampled_refs:
            resolved_resources.append(await self._resolve_geometry_resource(source, ref))
        resources = tuple(resolved_resources)
        return MissionWorldCaptureEvidence(
            capture_id=planning.capture_id,
            actor=live.actor,
            group=live.group,
            generation=planning.generation,
            sim_tick=planning.publication.sim_tick,
            scene_sequence=scene.sequence,
            world_revision=scene.world_revision,
            catalog_revision=scene.catalog_revision,
            attachment_revision=scene.attachment_revision,
            live_joint_positions=live.positions,
            entity_state_count=len(scene.entity_states),
            link_state_count=len(scene.link_states),
            articulation_state_count=len(scene.articulation_states),
            attachment_count=len(scene.attachments),
            frame_transform_count=len(planning.frame_transforms),
            geometry_revision=None if catalog is None else catalog.geometry_revision,
            geometry_transform_revision=None if geometry is None else geometry.transform_revision,
            geometry_transform_count=0 if geometry is None else len(geometry.transforms),
            geometry_resource_reference_count=len(planning.geometry_resources),
            scene_state_sha256=_scene_state_sha256(scene),
            frame_transforms_sha256=_frame_transforms_sha256(planning.frame_transforms),
            geometry_transforms_sha256=(None if geometry is None else _geometry_transforms_sha256(geometry.transforms)),
            resources=resources,
        )

    def _sample_geometry_resource_refs(
        self,
        catalog: GeometryCatalogSnapshot | None,
        refs: tuple[PlanningGeometryResourceRef, ...],
    ) -> tuple[PlanningGeometryResourceRef, ...]:
        if catalog is None or not refs:
            return ()
        identity = _geometry_sample_identity(catalog, refs)
        if identity == self._geometry_sample_identity:
            cached_by_key = {_geometry_resource_identity(ref): ref for ref in self._geometry_sample_refs}
            current_by_key: dict[_GeometryResourceIdentity, PlanningGeometryResourceRef] = {}
            duplicate_key = False
            for ref in refs:
                key = _geometry_resource_identity(ref)
                if key not in cached_by_key:
                    continue
                if key in current_by_key:
                    duplicate_key = True
                    break
                current_by_key[key] = ref
            if not duplicate_key and len(current_by_key) == len(cached_by_key):
                return tuple(current_by_key[_geometry_resource_identity(ref)] for ref in self._geometry_sample_refs)
        selected = _sample_geometry_resource_refs(catalog, refs)
        self._geometry_sample_identity = identity
        self._geometry_sample_refs = selected
        return selected

    async def _resolve_geometry_resource(
        self,
        source: PluginCapture,
        ref: PlanningGeometryResourceRef,
    ) -> MissionGeometryResourceEvidence:
        resource = await source.resolve(ref, timeout=self._motion_timeout_s)
        try:
            descriptor = resource.descriptor
            planning = source.view.planning
            catalog = planning.geometry_catalog
            if catalog is None:
                raise PluginContractError("resolved geometry resource has no capture catalog")
            if (
                descriptor.run_id != catalog.run_id
                or descriptor.plan_digest != catalog.plan_digest
                or descriptor.generation != catalog.generation
                or descriptor.catalog_content_sha256 != catalog.content_sha256
                or descriptor.geometry_id != ref.geometry_id
                or descriptor.representation != ref.representation
                or descriptor.format != ref.content_profile
                or descriptor.sha256 != ref.sha256
                or descriptor.catalog_revision != ref.catalog_revision
                or descriptor.geometry_revision != ref.geometry_revision
            ):
                raise PluginContractError("resolved geometry resource differs from its public capture reference")
            digest = hashlib.sha256()
            offset = 0
            if type(descriptor.byte_size) is not int or descriptor.byte_size <= 0:
                raise PluginContractError("resolved geometry resource declared an invalid byte size")
            while offset < descriptor.byte_size:
                span = descriptor.read_span(offset)
                if (
                    type(span) is not tuple
                    or len(span) != 2
                    or type(span[0]) is not int
                    or type(span[1]) is not int
                    or span[0] != offset
                    or not 0 < span[1] <= descriptor.byte_size - offset
                ):
                    raise PluginContractError("resolved geometry resource returned an invalid bounded read span")
                _, length = span
                payload = resource.read(offset, length)
                if type(payload) is not bytes or len(payload) != length:
                    raise PluginContractError("resolved geometry resource returned an invalid bounded byte span")
                digest.update(payload)
                offset += length
            actual = digest.hexdigest()
            if actual != descriptor.sha256:
                raise PluginContractError(
                    f"resolved geometry resource {descriptor.geometry_id!r} failed SHA-256 verification"
                )
            return MissionGeometryResourceEvidence(
                geometry_id=descriptor.geometry_id,
                representation=descriptor.representation.value,
                sha256=actual,
                byte_size=descriptor.byte_size,
            )
        finally:
            resource.close()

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

    async def _close_plugin_client(self) -> None:
        client = self._client
        self._client = None
        if client is not None and not client.closed:
            await client.close()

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
        *,
        require_locked_positions: bool,
    ) -> tuple[dict[str, str], dict[tuple[str, str], _MissionTargetState]]:
        available = {(item.binding_role, item.resource_group): item for item in targets.descriptors}
        scene_entities = MissionPlugin._index_scene_entities(scene)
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
        states = {
            key: MissionPlugin._initial_target_state(
                scene_entities,
                descriptor,
                require_locked_positions=require_locked_positions,
            )
            for key, descriptor in used.items()
        }
        return navigation_groups, states

    @staticmethod
    def _index_scene_entities(
        scene: FrozenDict[str, ImmutableValue],
    ) -> dict[str, FrozenDict[str, ImmutableValue] | None]:
        """Index locked entities once while retaining duplicate detection per target."""

        indexed: dict[str, FrozenDict[str, ImmutableValue] | None] = {}
        for collection in scene.values():
            if type(collection) is not FrozenDict:
                continue
            for entity in collection.values():
                if type(entity) is not FrozenDict:
                    continue
                entity_id = entity.get("id")
                if type(entity_id) is not str:
                    continue
                indexed[entity_id] = entity if entity_id not in indexed else None
        return indexed

    @staticmethod
    def _initial_target_state(
        scene_entities: Mapping[str, FrozenDict[str, ImmutableValue] | None],
        descriptor: ControlTargetDescriptor,
        *,
        require_locked_positions: bool,
    ) -> _MissionTargetState:
        locked_entity = scene_entities.get(descriptor.entity_id)
        if locked_entity is None:
            raise PluginContractError(f"Mission target {descriptor.entity_id!r} has no unique locked Scenario entity")
        pose = locked_entity.get("pose")
        initial_state = locked_entity.get("initial_state")
        joints = initial_state.get("joints") if type(initial_state) is FrozenDict else None
        if type(pose) is not FrozenDict or (require_locked_positions and type(joints) is not FrozenDict):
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
            joint = joints.get(axis.name) if type(joints) is FrozenDict else None
            position = joint.get("position") if type(joint) is FrozenDict else None
            if require_locked_positions and (
                type(position) not in (int, float) or not math.isfinite(float(cast(int | float, position)))
            ):
                raise PluginContractError(
                    f"Mission target {descriptor.entity_id!r} requires an initial position for joint {axis.name!r}"
                )
            if len(axis.units) != 1 or axis.units[0] not in {"m", "rad"}:
                raise PluginContractError(
                    f"Mission target {descriptor.binding_role!r}/{descriptor.resource_group!r} "
                    "must use exact m/rad joint position units"
                )
            positions.append(
                float(cast(int | float, position))
                if type(position) in (int, float) and math.isfinite(float(cast(int | float, position)))
                else 0.0
            )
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


__all__ = (
    "MissionExecutionSummary",
    "MissionGeometryResourceEvidence",
    "MissionPlugin",
    "MissionPluginState",
    "MissionWorldCaptureEvidence",
)
