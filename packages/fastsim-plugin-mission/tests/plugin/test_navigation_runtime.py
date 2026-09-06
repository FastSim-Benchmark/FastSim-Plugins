from __future__ import annotations

import asyncio
import hashlib
import math
from collections.abc import Callable
from dataclasses import replace
from itertools import pairwise
from pathlib import Path
from threading import Event
from types import SimpleNamespace

import pytest
from fastsim.api.planning import PLANNING_CAPTURE_SERVICE_ID, PlanningCaptureError
from fastsim.api.scenario import ScenarioSection
from fastsim.api.scene import Pose
from fastsim.control import (
    ActuatorResource,
    ChunkStatus,
    CommandSpaceId,
    ControlContext,
    ControlFrame,
    ControllerId,
    ControlObservationRef,
    ControlTrack,
    ControlValidationError,
    InterpolationMode,
    ResourceGroupId,
    WorldDependencyStamp,
    compile_track_schedule,
)
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim.plugins.easy import PluginControlStatus
from fastsim.runtime import (
    EntityId,
    Freshness,
    ObservationKey,
    ObservationSample,
    ObservationSnapshot,
    WorldStateSnapshot,
)
from fastsim_plugin_mission_test_support.graphs import serial_task
from fastsim_plugin_mission_test_support.scene import JointScene

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from fastsim_plugin_mission.factory import plugin_factory
from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.navigation_world import (
    NavigationWorld,
    NavigationWorldError,
    NavigationWorldErrorCode,
    NavigationWorldProvenance,
    NavigationWorldRevalidation,
    NavigationWorldRevalidationCode,
    NavigationWorldRevalidationDisposition,
    WorldSE2,
)
from fastsim_plugin_mission.task.unisolver import Err as SolverErr
from fastsim_plugin_mission.task.unisolver import FrameId
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.navigation import (
    MultiPolygonFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanningContext,
    NavigationPose2D,
)
from tests.plugin.test_fastsim_contract import (
    _binding,
    _Control,
    _Events,
    _Lifecycle,
    _navigation_action,
    _NavigationTargets,
    _Scenario,
)

_RUN_ID = "run-navigation-runtime"
_PLAN_DIGEST = "a" * 64
_WORLD_FRAME = FrameId("frame.world")
_ROBOT_ENTITY_ID = "robots.mobile_robot"
_ACTIVE_NAVIGATION_CLIENT: _NavigationClient | None = None


class _NavigationScenario(_Scenario):
    def __init__(
        self,
        *,
        solver_profile: str = "navigation",
        robot_scale: tuple[float, float, float] | None = None,
    ) -> None:
        super().__init__(_RUN_ID, _PLAN_DIGEST)
        robot: dict[str, object] = {
            "id": _ROBOT_ENTITY_ID,
            "pose": {
                "xyz_m": [0.0, 0.0, 0.0],
                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
            },
            "initial_state": {
                "joints": {
                    "base_x": {"position": 0.0, "velocity": 0.0},
                    "base_y": {"position": 0.0, "velocity": 0.0},
                    "base_yaw": {"position": 0.0, "velocity": 0.0},
                }
            },
        }
        if robot_scale is not None:
            robot["scale"] = list(robot_scale)
        self._values[ScenarioSection.SCENE] = freeze(
            {
                "objects": {
                    "dish_a": {
                        "id": "objects.dish_a",
                        "scale": [0.1, 0.1, 0.1],
                    },
                    "fork_a": {
                        "id": "objects.fork_a",
                        "scale": [0.12, 0.12, 0.12],
                    },
                },
                "robots": {"mobile_robot": robot},
            }
        )
        self._values[ScenarioSection.BEHAVIOR] = freeze(
            {
                "task": serial_task([
                    _navigation_action(
                        "navigate",
                        x=0.8,
                        y=0.0,
                        yaw=0.0,
                        solver_profile=solver_profile,
                    )
                ])
            }
        )


def _config() -> dict[str, object]:
    return {
        "motion_duration_s": 0.1,
        "motion_timeout_s": 30.0,
        "solvers": {
            "navigation": {
                "backend": "fastsim_navigation",
                "role": "navigation",
                "config": {},
            }
        },
        # A profiled NavigationMotion must override both values at runtime.
        "world_capture": {"enabled": False, "geometry": False},
    }


def _services(
    scenario: _NavigationScenario,
    events: _Events,
    lifecycle: _Lifecycle,
) -> PluginServices:
    control = _Control()
    services: dict[str, object] = {
        "scene.query": JointScene(_NavigationTargets().descriptors), "scenario.read": scenario,
        "control.targets": _NavigationTargets(),
        "control": control,
        "event.publish": events,
        "run.lifecycle": lifecycle,
    }
    if _ACTIVE_NAVIGATION_CLIENT is not None:
        session = _PublicControlSession(_ACTIVE_NAVIGATION_CLIENT)
        services["control"] = _Control(session)
        services["planning.capture"] = _PublicPlanningService(_ACTIVE_NAVIGATION_CLIENT)
    return PluginServices(services)


def _pose(x: float = 0.0) -> Pose:
    return Pose("frame.world", (x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _planning(
    capture_id: str,
    positions: tuple[float, float, float],
    *,
    collision_aware: bool,
    sim_tick: int,
) -> SimpleNamespace:
    scene = SimpleNamespace(
        run_id=_RUN_ID,
        generation=1,
        sim_tick=sim_tick,
        sim_time_s=sim_tick * 0.01,
        captured_monotonic_ns=sim_tick,
        sequence=sim_tick,
        world_revision=sim_tick,
        catalog_revision=1,
        attachment_revision=1,
        entity_states=(SimpleNamespace(entity_id=_ROBOT_ENTITY_ID, pose=_pose(positions[0])),),
        link_states=(),
        articulation_states=(
            SimpleNamespace(
                entity_id=_ROBOT_ENTITY_ID,
                joint_ids=("base_x", "base_y", "base_yaw"),
                positions=positions,
                velocities=(0.0, 0.0, 0.0),
                position_units=("m", "m", "rad"),
                velocity_units=("m/s", "m/s", "rad/s"),
            ),
        ),
        attachments=(),
    )
    catalog = (
        SimpleNamespace(
            run_id=_RUN_ID,
            plan_digest=_PLAN_DIGEST,
            generation=1,
            world_revision=sim_tick,
            catalog_revision=1,
            geometry_revision=sim_tick,
            content_sha256=hashlib.sha256(f"catalog-{sim_tick}".encode()).hexdigest(),
            entries=(),
        )
        if collision_aware
        else None
    )
    transforms = (
        SimpleNamespace(
            transform_revision=sim_tick,
            transforms=(),
        )
        if collision_aware
        else None
    )
    return SimpleNamespace(
        profile="collision-aware" if collision_aware else "static",
        capture_id=capture_id,
        run_id=_RUN_ID,
        plan_digest=_PLAN_DIGEST,
        generation=1,
        plugin_instance_id="mission",
        session_id="session-mission",
        authorization_digest="b" * 64,
        dependency_scope_universe=("geometry",),
        dependency=WorldDependencyStamp(
            1,
            f"scene-{sim_tick}",
            f"collision-{sim_tick}",
            (("geometry", f"geometry-{sim_tick}"),),
        ),
        observation_ref=_observation(sim_tick),
        targets=_NavigationTargets.descriptors,
        publication=SimpleNamespace(
            sim_tick=sim_tick,
            provider_id="provider.test",
            world_id="world.test",
            environment_index=0,
            raw_sequence=sim_tick,
            publication_sha256=hashlib.sha256(f"publication-{sim_tick}".encode()).hexdigest(),
        ),
        scene_catalog=SimpleNamespace(
            articulations=(
                SimpleNamespace(
                    entity_id=_ROBOT_ENTITY_ID,
                    joints=tuple(
                        SimpleNamespace(joint_id=name, authored_name=name) for name in ("base_x", "base_y", "base_yaw")
                    ),
                ),
            ),
        ),
        scene_state=scene,
        frame_transforms=(),
        geometry_catalog=catalog,
        geometry_transforms=transforms,
        geometry_resources=(),
    )


def _observation(sim_tick: int) -> ControlObservationRef:
    return ControlObservationRef(
        run_id=_RUN_ID,
        generation=1,
        sim_tick=sim_tick,
        sim_time_s=sim_tick * 0.01,
        sequence=sim_tick,
        captured_monotonic_ns=sim_tick,
        schema_version="fastsim.observation/1",
    )


def _control_context(
    sim_tick: int,
    positions: tuple[float, float, float],
    velocities: tuple[float, float, float],
) -> ControlContext:
    channels: dict[str, ObservationSample] = {}
    for joint_id, position, velocity, position_unit, velocity_unit in zip(
        ("base_x", "base_y", "base_yaw"),
        positions,
        velocities,
        ("m", "m", "rad"),
        ("m/s", "m/s", "rad/s"),
        strict=True,
    ):
        for channel, value, schema, unit in (
            (
                f"robot.joint_position.{joint_id}",
                position,
                "robot.joint-position-axis@1",
                position_unit,
            ),
            (
                f"robot.joint_velocity.{joint_id}",
                velocity,
                "robot.joint-velocity-axis@1",
                velocity_unit,
            ),
        ):
            channels[channel] = ObservationSample(
                key=ObservationKey(channel),
                entity_id=EntityId(_ROBOT_ENTITY_ID),
                value=(value,),
                schema=schema,
                schema_version="1",
                shape=(1,),
                dtype="float64",
                frame="none",
                unit=unit,
                provider="provider.test",
                provider_version="1",
                run_id=_RUN_ID,
                generation=1,
                sim_tick=sim_tick,
                sim_time_s=sim_tick * 0.01,
                sequence=sim_tick,
                captured_monotonic_ns=sim_tick,
                provenance={},
                freshness=Freshness.FRESH,
            )
    observation = ObservationSnapshot(
        run_id=_RUN_ID,
        generation=1,
        sim_tick=sim_tick,
        sim_time_s=sim_tick * 0.01,
        sequence=sim_tick,
        captured_monotonic_ns=sim_tick,
        schema_version="fastsim.observation/1",
        values=channels,
    )
    world_state = WorldStateSnapshot(
        run_id=_RUN_ID,
        generation=1,
        sim_tick=sim_tick,
        sim_time_s=sim_tick * 0.01,
        sequence=sim_tick,
        captured_monotonic_ns=sim_tick,
        schema_version="fastsim.world-state/1",
        values={},
    )
    return ControlContext(
        run_id=_RUN_ID,
        generation=1,
        world_state=world_state,
        observation=observation,
        dependency=WorldDependencyStamp(1, f"scene-{sim_tick}", f"collision-{sim_tick}"),
        allowed_channels=tuple(channels),
    )


class _CaptureView:
    def __init__(self, planning: SimpleNamespace, positions: tuple[float, float, float]) -> None:
        self.planning = planning
        self._target = SimpleNamespace(
            actor="mobile_robot",
            entity_id=_ROBOT_ENTITY_ID,
            group="mobile_base",
            joint_ids=("base_x", "base_y", "base_yaw"),
            positions=positions,
            velocities=(0.0, 0.0, 0.0),
            position_units=("m", "m", "rad"),
        )

    def target(self, actor: str, group: str) -> SimpleNamespace:
        assert (actor, group) == ("mobile_robot", "mobile_base")
        return self._target


class _Capture:
    def __init__(self, planning: SimpleNamespace, positions: tuple[float, float, float]) -> None:
        self.view = _CaptureView(planning, positions)
        self.closed = False

    async def close(self) -> None:
        self.closed = True


class _NavigationControlClient:
    def __init__(self, owner: _NavigationClient) -> None:
        self.owner = owner

    async def joints(
        self,
        path,
        *,
        source,
        dt,
        expected_motion_entities=(),
        wait_until_settled=False,
        timeout=None,
    ) -> SimpleNamespace:
        detached_path = tuple(tuple(float(value) for value in row) for row in path)
        timeline_s = tuple(index * float(dt) for index in range(len(detached_path)))
        self.owner.paths.append(detached_path)
        self.owner.timelines.append(timeline_s)
        self.owner.control_calls.append(
            (source, float(dt), tuple(expected_motion_entities), wait_until_settled, timeout)
        )
        strict_capture: _Capture | None = None
        try:
            if self.owner.strict_revalidation_captures:
                strict_capture = self.owner.strict_revalidation_captures.pop(0)
            status = self.owner.statuses.pop(0)
            if status is PluginControlStatus.SUCCEEDED:
                self.owner.submitted_paths.append(detached_path)
                self.owner.submitted_control_calls.append(self.owner.control_calls[-1])
        finally:
            source.closed = True
            if strict_capture is not None:
                strict_capture.closed = True
        planning = source.view.planning
        observation = ControlObservationRef(
            run_id=_RUN_ID,
            generation=planning.generation,
            sim_tick=planning.publication.sim_tick,
            sim_time_s=planning.publication.sim_tick * 0.01,
            sequence=planning.publication.sim_tick,
            captured_monotonic_ns=planning.publication.sim_tick,
            schema_version="fastsim.observation/1",
        )
        return SimpleNamespace(
            ok=status is PluginControlStatus.SUCCEEDED,
            status=status,
            message=(
                "control succeeded"
                if status is PluginControlStatus.SUCCEEDED
                else "capture became stale before submission"
            ),
            raw=SimpleNamespace(
                terminal=SimpleNamespace(
                    status=ChunkStatus.SUCCEEDED,
                    reason_code="control.controller_converged",
                    final_observation=observation,
                )
            ),
        )


class _NavigationClient:
    def __init__(
        self,
        captures: list[_Capture],
        statuses: list[PluginControlStatus],
        *,
        strict_revalidation_captures: list[_Capture | PlanningCaptureError] | None = None,
        terminal_context: ControlContext | BaseException | None = None,
    ) -> None:
        self._captures = captures
        self.strict_revalidation_captures = list(strict_revalidation_captures or ())
        self.statuses = statuses
        self.capture_calls: list[tuple[str, str, bool, float]] = []
        self.paths: list[tuple[tuple[float, ...], ...]] = []
        self.timelines: list[tuple[float, ...]] = []
        self.submitted_paths: list[tuple[tuple[float, ...], ...]] = []
        self.control_calls: list[tuple[object, float, tuple[str, ...], bool, float]] = []
        self.submitted_control_calls: list[tuple[object, float, tuple[str, ...], bool, float]] = []
        self.terminal_context = terminal_context
        self.observe_calls = 0
        self.control = _NavigationControlClient(self)
        self.closed = False

    async def capture(self, actor, group, *, geometry=None, timeout=None) -> _Capture:
        self.capture_calls.append((actor, group, geometry, timeout))
        return self._captures.pop(0)

    async def close(self) -> None:
        self.closed = True


class _PublicRevalidationLease:
    def __init__(self, capture: _Capture) -> None:
        self._capture = capture
        self.validated_at = capture.view.planning
        self.expires_at_monotonic_ns = 2**63 - 1
        self.submission = SimpleNamespace(handle_id=f"handle-{self.validated_at.capture_id}")
        self.result = SimpleNamespace(
            dependency=self.validated_at.dependency,
            validated_observation_ref=self.validated_at.observation_ref,
            revalidation_digest=hashlib.sha256(f"revalidation-{self.validated_at.capture_id}".encode()).hexdigest(),
            validated_publication=self.validated_at.publication,
        )
        self.provenance_details = {
            "schema_version": "fastsim-planning-dependency/1",
            "validated_at_capture_id": self.validated_at.capture_id,
        }

    async def heartbeat(self) -> int:
        return self.expires_at_monotonic_ns

    async def resolve_resource(self, ref, *, timeout=None):
        return await self._capture.resolve(ref, timeout=timeout)

    async def resolve_many(self, refs=None, *, timeout=None):
        return await self._capture.resolve_many(refs, timeout=timeout)

    async def close(self) -> None:
        self._capture.closed = True


class _PublicCaptureLease:
    def __init__(self, owner: _NavigationClient, capture: _Capture) -> None:
        self._owner = owner
        self._capture = capture
        self.view = capture.view.planning
        self.expires_at_monotonic_ns = 2**63 - 1

    async def heartbeat(self) -> int:
        return self.expires_at_monotonic_ns

    async def resolve_resource(self, ref, *, timeout=None):
        return await self._capture.resolve(ref, timeout=timeout)

    async def resolve_many(self, refs=None, *, timeout=None):
        return await self._capture.resolve_many(refs, timeout=timeout)

    async def revalidate(self, *, expected_motion_entities=(), timeout=None):
        assert expected_motion_entities == (_ROBOT_ENTITY_ID,)
        outcome = (
            self._owner.strict_revalidation_captures.pop(0)
            if self._owner.strict_revalidation_captures
            else self._capture
        )
        if isinstance(outcome, PlanningCaptureError):
            raise outcome
        capture = outcome
        self._owner.public_submission_capture = capture
        return _PublicRevalidationLease(capture)

    async def close(self) -> None:
        self._capture.closed = True


class _PublicPlanningService:
    service_id = PLANNING_CAPTURE_SERVICE_ID

    def __init__(self, owner: _NavigationClient) -> None:
        self._owner = owner

    async def capture(self, *, session_id, geometry=None, timeout=None):
        assert session_id == "session-mission"
        self._owner.capture_calls.append(("mobile_robot", "mobile_base", geometry, timeout))
        return _PublicCaptureLease(self._owner, self._owner._captures.pop(0))


class _PublicExecution:
    def __init__(self, chunk_id: str) -> None:
        self.chunk_id = chunk_id
        self.done = False


class _PublicSubmission:
    def __init__(self, owner: _NavigationClient, chunk) -> None:
        self._owner = owner
        self._chunk = chunk
        self.execution = _PublicExecution(chunk.chunk_id)
        self._status = owner.statuses.pop(0)
        track = chunk.tracks[0]
        self._path = tuple(tuple(frame.values) for frame in track.frames)
        self._timeline = tuple(frame.time_from_start_s for frame in track.frames)
        owner.paths.append(self._path)
        owner.timelines.append(self._timeline)
        owner.control_calls.append(
            (owner.public_submission_capture, self._timeline[1], (_ROBOT_ENTITY_ID,), True, 30.0)
        )

    async def wait_admitted_async(self, timeout=None):
        if self._status is PluginControlStatus.CAPTURE_STALE:
            self.execution.done = True
            raise ControlValidationError("chunk observation exceeds session freshness window")
        return SimpleNamespace(chunk_id=self._chunk.chunk_id)

    async def wait_result_async(self, timeout=None):
        succeeded = self._status is PluginControlStatus.SUCCEEDED
        admitted = self._status is not PluginControlStatus.CAPTURE_STALE
        self.execution.done = True
        if succeeded:
            self._owner.submitted_paths.append(self._path)
            self._owner.submitted_control_calls.append(self._owner.control_calls[-1])
        track = self._chunk.tracks[0]
        status = (
            ChunkStatus.SUCCEEDED
            if succeeded
            else ChunkStatus.FAILED
            if self._status is PluginControlStatus.CONTROL_FAILED
            else ChunkStatus.REJECTED
        )
        reason_code = (
            "control.controller_converged"
            if succeeded
            else "control.controller_settle_timeout"
            if self._status is PluginControlStatus.CONTROL_FAILED
            else "control.validation_rejected"
        )
        terminal_tick = self._chunk.observation.sim_tick + (120 if status is ChunkStatus.FAILED else 0)
        return SimpleNamespace(
            chunk_id=self._chunk.chunk_id,
            session_id=self._chunk.session_id,
            status=status,
            reason_code=reason_code,
            accepted_sequence=1 if admitted else None,
            accepted_tick=self._chunk.observation.sim_tick if admitted else None,
            started_tick=self._chunk.observation.sim_tick if admitted else None,
            finished_tick=terminal_tick if admitted else None,
            planned_frames=len(track.frames),
            applied_batches=len(track.frames) if admitted else 0,
            applied_frames=len(track.frames) if admitted else 0,
            track_results=(),
            final_observation=_observation(terminal_tick) if admitted else None,
            diagnostics={"max_settle_ticks": 120} if status is ChunkStatus.FAILED else {},
        )


class _PublicControlSession:
    session_id = "session-mission"
    run_id = _RUN_ID
    source_id = "mission"
    closed = False

    def __init__(self, owner: _NavigationClient) -> None:
        self._owner = owner
        self._initial_reads = 0

    async def submit(self, chunk, *, planning_submission=None):
        assert planning_submission is not None
        return _PublicSubmission(self._owner, chunk)

    async def cancel(self, chunk_id, timeout=None):
        return SimpleNamespace(async_result=lambda _timeout=None: _async_value(True))

    async def heartbeat(self, timeout=None):
        return SimpleNamespace(async_result=lambda _timeout=None: _async_value(None))

    async def observe(self, timeout=None):
        if self._initial_reads < 2 or self._owner.terminal_context is None:
            self._initial_reads += 1
            return _control_context(1, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        self._owner.observe_calls += 1
        context = self._owner.terminal_context
        if isinstance(context, BaseException):
            raise context
        if context is None:
            raise RuntimeError("test terminal observation is unavailable")
        return context

    async def close(self, timeout=None):
        self.closed = True


async def _async_value(value):
    return value


class _SolverSession:
    def __init__(
        self,
        path_factory: Callable[[object], NavigationPath],
        *,
        failure: str | None = None,
        validations: list[NavigationPathValidationResult] | None = None,
    ) -> None:
        self.path_factory = path_factory
        self.failure = failure
        self.validations = list(validations or ())
        self.prepared = False
        self.closed = False
        self.contexts: list[tuple[str, NavigationPlanningContext]] = []
        self.requests: list[tuple[str, object]] = []
        self.validation_requests: list[tuple[str, NavigationPathValidationRequest]] = []

    def prepare(self):
        self.prepared = True
        return SolverOk(None)

    def apply_navigation_context(self, profile: str, context: NavigationPlanningContext):
        self.contexts.append((profile, context))
        if self.failure == "context":
            return SolverErr(SimpleNamespace(message="costmap rejected", backend_code="invalid_costmap"))
        return SolverOk(None)

    def plan_navigation(self, profile: str, request):
        self.requests.append((profile, request))
        if self.failure == "plan":
            return SolverErr(SimpleNamespace(message="no collision-free path", backend_code="no_path"))
        return SolverOk(self.path_factory(request))

    def validate_navigation_path(
        self,
        profile: str,
        request: NavigationPathValidationRequest,
    ):
        self.validation_requests.append((profile, request))
        if self.failure == "validation":
            return SolverErr(
                SimpleNamespace(
                    message="path validator unavailable",
                    backend_code="backend_failure",
                )
            )
        if self.validations:
            return SolverOk(self.validations.pop(0))
        return SolverOk(
            NavigationPathValidationResult(
                collision=False,
                outside_map=False,
                max_cost=0,
                map_revision=request.costmap.revision,
            )
        )

    def cancel_active(self):
        return SolverOk(None)

    def close(self):
        self.closed = True
        return SolverOk(None)


class _WorldBuilder:
    def __init__(
        self,
        *,
        failure: NavigationWorldError | None = None,
        revalidations: list[NavigationWorldRevalidation] | None = None,
    ) -> None:
        self.failure = failure
        self.revalidations = list(revalidations or ())
        self.entity_scales: NavigationEntityScales | None = None
        self.calls: list[dict[str, object]] = []
        self.revalidation_calls: list[dict[str, object]] = []

    async def revalidate(
        self,
        world: NavigationWorld,
        planned,
        fresh_source,
        *,
        base_world: WorldSE2,
        goal_world: WorldSE2,
        path: NavigationPath,
        validate_path,
        resource_timeout_s: float | None = None,
    ) -> NavigationWorldRevalidation:
        assert world.provenance.capture_id == planned.capture_id
        fresh = fresh_source.planning
        self.revalidation_calls.append(
            {
                "planned_capture_id": planned.capture_id,
                "submission_capture_id": fresh.capture_id,
                "base_world": base_world,
                "goal_world": goal_world,
                "path_map_revision": path.map_revision,
                "resource_timeout_s": resource_timeout_s,
            }
        )
        if self.revalidations:
            return self.revalidations.pop(0)
        try:
            validation = await validate_path(
                NavigationPathValidationRequest(
                    costmap=world.costmap,
                    poses=path.poses,
                    footprint=world.footprint,
                )
            )
        except Exception as error:
            return NavigationWorldRevalidation(
                NavigationWorldRevalidationDisposition.REJECTED,
                NavigationWorldRevalidationCode.PATH_VALIDATION_FAILED,
                f"path validator failed: {error}",
            )
        if validation.collision or validation.outside_map:
            return NavigationWorldRevalidation(
                NavigationWorldRevalidationDisposition.STALE,
                NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED,
                "fresh obstacle delta invalidates the planned path",
            )
        return NavigationWorldRevalidation(
            NavigationWorldRevalidationDisposition.CURRENT,
            NavigationWorldRevalidationCode.CURRENT,
            "navigation world is current",
        )

    async def build(self, capture, planning, **kwargs) -> NavigationWorld:
        assert capture.planning is planning
        progress = kwargs.pop("progress")
        assert callable(progress)
        progress("moving_resources", 0, 1)
        progress("moving_resources", 1, 1)
        self.calls.append(dict(kwargs, capture_id=planning.capture_id))
        if self.failure is not None:
            raise self.failure
        revision = kwargs["context_revision"]
        assert type(revision) is int
        base = kwargs["base_world"]
        goal = kwargs["goal_world"]
        assert isinstance(base, WorldSE2)
        assert isinstance(goal, WorldSE2)
        costmap = NavigationCostmap(
            frame_id=_WORLD_FRAME,
            cells=tuple(tuple(0 for _ in range(40)) for _ in range(40)),
            resolution=0.1,
            origin_x=-1.0,
            origin_y=-2.0,
            revision=revision,
        )
        footprint = MultiPolygonFootprint(
            (((-0.2, -0.15), (0.2, -0.15), (0.2, 0.15), (-0.2, 0.15)),),
            revision=revision,
        )
        provenance = NavigationWorldProvenance(
            capture_id=planning.capture_id,
            run_id=_RUN_ID,
            plan_digest=_PLAN_DIGEST,
            generation=1,
            sim_tick=planning.publication.sim_tick,
            scene_sequence=planning.scene_state.sequence,
            captured_monotonic_ns=planning.publication.sim_tick,
            world_revision=planning.scene_state.world_revision,
            catalog_revision=planning.scene_state.catalog_revision,
            geometry_revision=planning.geometry_catalog.geometry_revision,
            transform_revision=planning.geometry_transforms.transform_revision,
            attachment_revision=planning.scene_state.attachment_revision,
            catalog_content_sha256=planning.geometry_catalog.content_sha256,
            world_frame_id=_WORLD_FRAME.value,
            robot_entity_id=kwargs["robot_entity_id"],
            attached_payload_entity_ids=(),
            context_revision=revision,
            base_world=base,
            goal_world=goal,
            moving_min_z_m=0.0,
            moving_max_z_m=1.0,
            vertical_contact_epsilon_m=1.0e-4,
            vertical_upward_allowance_m=0.05,
            geometry_ids=("geometry.robot", "geometry.wall"),
            resources=(),
        )
        return NavigationWorld(costmap, footprint, provenance)


def _path(request) -> NavigationPath:
    start = request.start
    goal = request.goal
    midpoint = NavigationPose2D(
        start.frame_id,
        (start.x + goal.x) * 0.5,
        (start.y + goal.y) * 0.5,
        (start.yaw + goal.yaw) * 0.5,
    )
    return NavigationPath(
        poses=(start, midpoint, goal),
        directions=(
            NavigationDirection.FORWARD,
            NavigationDirection.FORWARD,
            NavigationDirection.FORWARD,
        ),
        map_revision=request.robot_revision,
        robot_revision=request.robot_revision,
        goal_revision=request.goal_revision,
        diagnostics={"planner": "fake-hybrid-a-star"},
    )


def _path_with_shifted_start(request) -> NavigationPath:
    path = _path(request)
    shifted = NavigationPose2D(
        request.start.frame_id,
        request.start.x + 0.05,
        request.start.y,
        request.start.yaw,
    )
    return replace(path, poses=(shifted, *path.poses[1:]))


def _path_with_short_goal(request) -> NavigationPath:
    path = _path(request)
    shortened = NavigationPose2D(
        request.goal.frame_id,
        request.goal.x - 0.05,
        request.goal.y,
        request.goal.yaw,
    )
    return replace(path, poses=(*path.poses[:-1], shortened))


def _install_runtime(
    monkeypatch: pytest.MonkeyPatch,
    *,
    builder: _WorldBuilder,
    solver: _SolverSession,
    client: _NavigationClient | None,
) -> None:
    global _ACTIVE_NAVIGATION_CLIENT
    _ACTIVE_NAVIGATION_CLIENT = client

    def world_builder_factory(entity_scales=None):
        builder.entity_scales = entity_scales
        return builder

    monkeypatch.setattr(mission_module, "NavigationWorldBuilder", world_builder_factory)
    monkeypatch.setattr(
        mission_module,
        "UniSolverSession",
        SimpleNamespace(
            create=lambda specs, *, backend_registry: (
                SolverOk(solver)
                if specs and backend_registry is not None
                else SolverErr(SimpleNamespace(message="invalid test solver setup"))
            )
        ),
    )
    if client is not None:
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)


async def _run(plugin, context: PluginRuntimeContext) -> None:
    await plugin.prepare(context)
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=2.0)


def test_planning_heartbeat_failure_cannot_skip_public_lease_close() -> None:
    async def scenario() -> None:
        closed = False

        class _Lease:
            async def close(self) -> None:
                nonlocal closed
                closed = True

        async def failed_heartbeat() -> None:
            raise RuntimeError("heartbeat failed")

        heartbeat = asyncio.create_task(failed_heartbeat())
        await asyncio.sleep(0)
        with pytest.raises(RuntimeError, match="heartbeat failed"):
            await mission_module.MissionPlugin._close_planning_lease(heartbeat, _Lease())
        assert closed is True

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "message",
    (
        "chunk observation is stale for an exact-freshness session",
        "chunk observation exceeds session freshness window",
    ),
)
def test_navigation_admission_retry_requires_official_zero_execution_evidence(message: str) -> None:
    zero_execution = SimpleNamespace(
        status=ChunkStatus.REJECTED,
        accepted_sequence=None,
        accepted_tick=None,
        started_tick=None,
        applied_batches=0,
        applied_frames=0,
        final_observation=None,
    )
    assert mission_module.MissionPlugin._is_safe_freshness_retry(
        ControlValidationError(message),
        zero_execution,
    )
    assert not mission_module.MissionPlugin._is_safe_freshness_retry(
        ControlValidationError(message),
        SimpleNamespace(**(vars(zero_execution) | {"applied_frames": 1})),
    )
    assert not mission_module.MissionPlugin._is_safe_freshness_retry(
        RuntimeError(message),
        zero_execution,
    )


def test_profiled_navigation_rejects_nonuniform_locked_entity_scale_before_runtime_setup() -> None:
    async def scenario() -> None:
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"invalid locked Scene navigation scale facts: .*requires a uniform entity root scale",
        ):
            await plugin.prepare(
                PluginRuntimeContext(
                    _RUN_ID,
                    _PLAN_DIGEST,
                    binding,
                    _services(
                        _NavigationScenario(robot_scale=(1.0, 2.0, 1.0)),
                        events,
                        lifecycle,
                    ),
                )
            )

        assert plugin.state.value == "created"
        assert events.events == []

    asyncio.run(scenario())


def test_profile_forces_collision_capture_and_drives_world_solver_multiframe_control(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        live = _Capture(
            _planning("capture-live", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10),
            (0.0, 0.0, 0.0),
        )
        submission = _Capture(
            _planning("capture-submit", (1.0e-3, -8.0e-4, 3.0e-4), collision_aware=True, sim_tick=11),
            (1.0e-3, -8.0e-4, 3.0e-4),
        )
        admission = _Capture(
            _planning(
                "capture-admit",
                (1.004e-3, -8.03e-4, 3.03e-4),
                collision_aware=True,
                sim_tick=12,
            ),
            (1.004e-3, -8.03e-4, 3.03e-4),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=13),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [live, submission, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[admission],
        )
        evidence_call_state: list[tuple[int, bool]] = []
        original_submission_evidence = mission_module.MissionPlugin._navigation_submission_evidence

        def observe_submission_evidence(*args, **kwargs):
            evidence_call_state.append((len(client.control_calls), submission.closed))
            return original_submission_evidence(*args, **kwargs)

        monkeypatch.setattr(
            mission_module.MissionPlugin,
            "_navigation_submission_evidence",
            staticmethod(observe_submission_evidence),
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))

        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert client.capture_calls == [
            ("mobile_robot", "mobile_base", True, 30.0),
            ("mobile_robot", "mobile_base", True, 30.0),
            ("mobile_robot", "mobile_base", False, 30.0),
        ]
        assert len(builder.calls) == 1
        entity_scales = builder.entity_scales
        assert entity_scales is not None
        assert entity_scales.scale_for("objects.dish_a") == 0.1
        assert entity_scales.scale_for("objects.fork_a") == 0.12
        assert entity_scales.scale_for(_ROBOT_ENTITY_ID) == 1.0
        assert builder.calls[0] == {
            "robot_entity_id": _ROBOT_ENTITY_ID,
            "base_world": WorldSE2(0.0, 0.0, 0.0),
            "goal_world": WorldSE2(0.8, 0.0, 0.0),
            "context_revision": 0,
            "resource_timeout_s": 30.0,
            "capture_id": "capture-live",
        }
        assert [profile for profile, _ in solver.contexts] == ["navigation"]
        assert solver.contexts[0][1].costmap.revision == 0
        assert [profile for profile, _ in solver.requests] == ["navigation"]
        assert client.paths == [
            (
                (1.004e-3, -8.03e-4, 3.03e-4),
                (0.4, 0.0, pytest.approx(0.0, abs=1.0e-12)),
                (0.8, 0.0, 0.0),
            )
        ]
        assert client.submitted_paths == client.paths
        assert (
            client.submitted_paths[0][0]
            == admission.view.target(
                "mobile_robot",
                "mobile_base",
            ).positions
        )
        assert client.control_calls[0][0] is admission
        assert evidence_call_state == [(1, False)]
        assert client.control_calls[0][1] == pytest.approx(0.08)
        assert client.control_calls[0][2:] == ((_ROBOT_ENTITY_ID,), True, 30.0)
        assert len(client.timelines) == 1
        assert client.timelines[0] == pytest.approx((0.0, 0.08, 0.16))
        assert len(builder.revalidation_calls) == 1
        revalidation_call = builder.revalidation_calls[0]
        assert revalidation_call | {"base_world": None} == {
            "planned_capture_id": "capture-live",
            "submission_capture_id": "capture-admit",
            "base_world": None,
            "goal_world": WorldSE2(0.8, 0.0, 0.0),
            "path_map_revision": 0,
            "resource_timeout_s": 30.0,
        }
        assert revalidation_call["base_world"].x_m == pytest.approx(1.004e-3)
        assert revalidation_call["base_world"].y_m == pytest.approx(-8.03e-4)
        assert revalidation_call["base_world"].yaw_rad == pytest.approx(3.03e-4)
        assert len(solver.validation_requests) == 2
        for validation_profile, validation_request in solver.validation_requests:
            assert validation_profile == "navigation"
            assert validation_request.poses[0].x == pytest.approx(1.004e-3)
            assert validation_request.poses[0].y == pytest.approx(-8.03e-4)
            assert validation_request.poses[0].yaw == pytest.approx(3.03e-4)
            assert validation_request.poses[-1] == solver.requests[0][1].goal
            assert validation_request.costmap.revision == 0
        assert solver.validation_requests[0][1].poses == solver.validation_requests[1][1].poses
        assert live.closed is True

        planned = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        debug = [payload for topic, payload in events.events if topic == "mission.navigation.debug"]
        debug_attempts = [payload for topic, payload in events.events if topic == "mission.navigation.debug.attempt"]
        progress = [payload for topic, payload in events.events if topic == "mission.navigation.world.progress"]
        assert len(planned) == len(debug) == len(debug_attempts) == 1
        assert [(item["phase"], item["processed"], item["total"]) for item in progress] == [
            ("moving_resources", 0, 1),
            ("moving_resources", 1, 1),
        ]
        assert all(item["capture_id"] == "capture-live" for item in progress)
        topics = [topic for topic, _ in events.events]
        assert topics.index("mission.navigation.debug.attempt") < topics.index("mission.navigation.revalidated")
        assert topics.index("mission.navigation.planned") < topics.index("mission.navigation.debug")
        assert topics.index("mission.navigation.debug") < topics.index("mission.capture.completed")
        assert topics[-1] == "mission.completed"
        assert planned[0]["capture_id"] == "capture-live"
        assert planned[0]["planned_capture_id"] == "capture-live"
        assert planned[0]["source_capture_id"] == "capture-submit"
        assert planned[0]["validated_capture_id"] == "capture-admit"
        assert planned[0]["submission_capture_id"] == "capture-admit"
        assert planned[0]["admission_mode"] == "fastsim_sealed_planning_submission"
        assert len(planned[0]["pre_submission_revalidation_sha256"]) == 64
        assert planned[0]["path_sha256"] == mission_module._sha256_json(
            ((0.0, 0.0, 0.0), (0.4, 0.0, 0.0), (0.8, 0.0, 0.0))
        )
        assert planned[0]["submission_path_sha256"] == mission_module._sha256_json(client.paths[0])
        assert planned[0]["submission_timeline_sha256"] == mission_module._sha256_json(client.timelines[0])
        assert planned[0]["submission_timed_path_sha256"] == mission_module._sha256_json(
            tuple(zip(client.timelines[0], client.paths[0], strict=True))
        )
        assert planned[0]["submission_duration_s"] == pytest.approx(0.16)
        assert len(planned[0]["submission_navigation_path_sha256"]) == 64
        assert planned[0]["stage"] == "control_admitted"
        assert planned[0]["waypoint_count"] == 3
        assert debug_attempts[0]["stage"] == "planned_attempt"
        assert debug_attempts[0]["final"] is False
        assert debug_attempts[0]["source_capture_id"] is None
        assert debug[0]["final"] is True
        assert debug[0]["stage"] == "control_admitted"
        assert debug[0]["output_path"] == debug_attempts[0]["output_path"]
        expected_debug = (
            tmp_path.resolve()
            / "fastsim-navigation-debug"
            / hashlib.sha256(_RUN_ID.encode()).hexdigest()[:16]
            / "mission-navigation-ordinal-00000001-attempt-0000.png"
        )
        assert debug[0]["output_path"] == str(expected_debug)
        assert expected_debug.read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
        assert debug[0]["sha256"] == hashlib.sha256(expected_debug.read_bytes()).hexdigest()
        assert tuple(expected_debug.parent.glob("*.png")) == (expected_debug,)
        assert [item.capture_id for item in plugin.world_capture_evidence] == ["capture-live"]
        assert all(capture.closed for capture in (live, submission, admission))
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_profile_presence_does_not_upgrade_direct_world_capture_geometry(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        direct_source = _Capture(
            _planning("capture-direct", (0.0, 0.0, 0.0), collision_aware=False, sim_tick=8),
            (0.0, 0.0, 0.0),
        )
        direct_post = _Capture(
            _planning("capture-direct-post", (0.0, 0.0, 0.0), collision_aware=False, sim_tick=9),
            (0.0, 0.0, 0.0),
        )
        live = _Capture(
            _planning("capture-live", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10),
            (0.0, 0.0, 0.0),
        )
        submission = _Capture(
            _planning("capture-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=11),
            (0.0, 0.0, 0.0),
        )
        admission = _Capture(
            _planning("capture-admit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=12),
            (0.0, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=13),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [direct_source, direct_post, live, submission, post],
            [PluginControlStatus.SUCCEEDED, PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[admission],
        )
        _install_runtime(
            monkeypatch,
            builder=_WorldBuilder(),
            solver=_SolverSession(_path),
            client=client,
        )
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))

        locked = _NavigationScenario()
        locked._values[ScenarioSection.BEHAVIOR] = freeze(
            {
                "task": serial_task([
                    {
                        "name": "settle-base",
                        "type": "move_to_joint_state",
                        "robot": "mobile_robot",
                        "motions": {
                            "move": {
                                "kind": "joints",
                                "arm": "mobile_base",
                                "joints": {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0},
                            }
                        },
                    },
                    _navigation_action(
                        "navigate",
                        x=0.8,
                        y=0.0,
                        yaw=0.0,
                        solver_profile="navigation",
                    ),
                ])
            }
        )
        config = _config()
        config["world_capture"] = {"enabled": True, "geometry": False}
        binding = _binding(config=config)
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(locked, _Events(), _Lifecycle()),
            ),
        )

        assert client.capture_calls == [
            ("mobile_robot", "mobile_base", False, 30.0),
            ("mobile_robot", "mobile_base", False, 30.0),
            ("mobile_robot", "mobile_base", True, 30.0),
            ("mobile_robot", "mobile_base", True, 30.0),
            ("mobile_robot", "mobile_base", False, 30.0),
        ]
        assert [item.capture_id for item in plugin.world_capture_evidence] == [
            "capture-direct",
            "capture-live",
        ]
        assert all(
            capture.closed
            for capture in (direct_source, direct_post, live, submission, admission, post)
        )
        await plugin.close()

    asyncio.run(scenario())


def test_authority_freshness_rejection_retries_new_handoff_without_replanning(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        c0 = _Capture(_planning("capture-c0", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10), (0.0, 0.0, 0.0))
        c1_stale = _Capture(
            _planning("capture-c1-stale", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=11),
            (0.0, 0.0, 0.0),
        )
        c2_stale = _Capture(
            _planning("capture-c2-stale", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=12),
            (0.0, 0.0, 0.0),
        )
        c1_fresh = _Capture(
            _planning("capture-c1-fresh", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=13),
            (0.0, 0.0, 0.0),
        )
        c2_fresh = _Capture(
            _planning("capture-c2-fresh", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=14),
            (0.0, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=15),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [c0, c1_stale, c1_fresh, post],
            [PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[c2_stale, c2_fresh],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert len(builder.calls) == 1
        assert len(solver.requests) == 1
        assert len(client.paths) == 2
        assert len(client.submitted_paths) == 1
        stale = [
            payload
            for topic, payload in events.events
            if topic == "mission.navigation.revalidated" and payload["stage"] == "authority_admission"
        ]
        assert len(stale) == 1
        assert stale[0]["retry_count"] == 0
        assert stale[0]["code"] == "capture_stale"
        assert stale[0]["strict_elapsed_ms"] >= 0.0
        assert all(capture.closed for capture in (c0, c1_stale, c2_stale, c1_fresh, c2_fresh, post))
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_control_failure_publishes_observed_base_error_without_masking_terminal(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned = _Capture(
            _planning("capture-failure-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10),
            (0.0, 0.0, 0.0),
        )
        submission = _Capture(
            _planning("capture-failure-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=11),
            (0.0, 0.0, 0.0),
        )
        admitted = _Capture(
            _planning("capture-failure-admit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=12),
            (0.0, 0.0, 0.0),
        )
        terminal_context = _control_context(
            140,
            (0.793, 0.004, 0.061),
            (0.003, -0.002, 0.025),
        )
        client = _NavigationClient(
            [planned, submission],
            [PluginControlStatus.CONTROL_FAILED],
            strict_revalidation_captures=[admitted],
            terminal_context=terminal_context,
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))

        class _EvidencePublishFailsAfterRecording(_Events):
            def publish(self, topic: str, payload=None):
                published = super().publish(topic, payload)
                if topic == "mission.navigation.control.failed":
                    raise RuntimeError("failure evidence event transport failed")
                return published

        events = _EvidencePublishFailsAfterRecording()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"control finished with failed \(control\.controller_settle_timeout\)",
        ) as raised:
            await asyncio.wait_for(plugin._worker, timeout=2.0)
        assert any(
            "additional Mission navigation control failure evidence error: RuntimeError: "
            "failure evidence event transport failed" in note
            for note in getattr(raised.value, "__notes__", ())
        )

        failures = [
            payload for topic, payload in events.events if topic == "mission.navigation.control.failed"
        ]
        assert len(failures) == 1
        failure = failures[0]
        assert failure["schema_version"] == "fastsim-mission-navigation-control-failure/1"
        assert failure["control_status"] == "failed"
        assert failure["reason_code"] == "control.controller_settle_timeout"
        assert failure["result_diagnostics"] == {"max_settle_ticks": 120}
        assert failure["observation_status"] == "captured"
        assert failure["joint_ids"] == ("base_x", "base_y", "base_yaw")
        assert failure["commanded_positions"] == pytest.approx((0.8, 0.0, 0.0))
        assert failure["observed_positions"] == pytest.approx((0.793, 0.004, 0.061))
        assert failure["observed_velocities"] == pytest.approx((0.003, -0.002, 0.025))
        assert failure["position_errors"] == pytest.approx((-0.007, 0.004, 0.061))
        assert failure["maximum_position_error_m"] == pytest.approx(0.007)
        assert failure["maximum_position_error_rad"] == pytest.approx(0.061)
        assert failure["maximum_velocity_m_s"] == pytest.approx(0.003)
        assert failure["maximum_velocity_rad_s"] == pytest.approx(0.025)
        assert failure["commanded_world_se2"] == pytest.approx((0.8, 0.0, 0.0))
        assert failure["observed_world_se2"] == pytest.approx((0.793, 0.004, 0.061))
        assert failure["world_position_error_m"] == pytest.approx(math.hypot(0.007, 0.004))
        assert failure["world_yaw_error_rad"] == pytest.approx(0.061)
        assert failure["observation_sim_tick"] == 140
        assert failure["finished_tick"] == 132
        assert client.observe_calls == 1
        topics = [topic for topic, _ in events.events]
        assert topics.index("mission.navigation.control.failed") < topics.index("mission.failed")
        assert all(capture.closed for capture in (planned, submission, admitted))
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_control_failure_marks_observation_unavailable_without_masking_terminal(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned = _Capture(
            _planning("capture-no-observation-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=20),
            (0.0, 0.0, 0.0),
        )
        submission = _Capture(
            _planning("capture-no-observation-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=21),
            (0.0, 0.0, 0.0),
        )
        admitted = _Capture(
            _planning("capture-no-observation-admit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=22),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned, submission],
            [PluginControlStatus.CONTROL_FAILED],
            strict_revalidation_captures=[admitted],
            terminal_context=RuntimeError("terminal observation transport failed"),
        )
        _install_runtime(
            monkeypatch,
            builder=_WorldBuilder(),
            solver=_SolverSession(_path),
            client=client,
        )
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"control finished with failed \(control\.controller_settle_timeout\)",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        failure = next(
            payload for topic, payload in events.events if topic == "mission.navigation.control.failed"
        )
        assert failure["observation_status"] == "unavailable"
        assert failure["observation_error_type"] == "RuntimeError"
        assert failure["observation_error"] == "terminal observation transport failed"
        assert "observed_positions" not in failure
        assert client.observe_calls == 1
        assert all(capture.closed for capture in (planned, submission, admitted))
        await plugin.close()

    asyncio.run(scenario())


def test_submission_path_relifts_solver_yaw_from_c2_raw_branch(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned_yaw = -math.pi + 0.02
        source_yaw = math.pi + 0.02
        planned_source = _Capture(
            _planning("capture-branch-plan", (0.0, 0.0, planned_yaw), collision_aware=True, sim_tick=14),
            (0.0, 0.0, planned_yaw),
        )
        submission_source = _Capture(
            _planning("capture-branch-submit", (0.0, 0.0, source_yaw), collision_aware=True, sim_tick=15),
            (0.0, 0.0, source_yaw),
        )
        admission_source = _Capture(
            _planning(
                "capture-branch-admit",
                (0.0, 0.0, source_yaw + 5.0e-6),
                collision_aware=True,
                sim_tick=16,
            ),
            (0.0, 0.0, source_yaw + 5.0e-6),
        )
        post = _Capture(
            _planning("capture-branch-post", (0.8, 0.0, 2.0 * math.pi), collision_aware=False, sim_tick=17),
            (0.8, 0.0, 2.0 * math.pi),
        )
        client = _NavigationClient(
            [planned_source, submission_source, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[admission_source],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert len(builder.calls) == 1
        assert len(client.submitted_paths) == 1
        submitted = client.submitted_paths[0]
        assert submitted[0] == (0.0, 0.0, source_yaw + 5.0e-6)
        assert submitted[-1][2] == pytest.approx(2.0 * math.pi)
        assert all(abs(right[2] - left[2]) < math.pi for left, right in pairwise(submitted))
        validated_yaw = math.atan2(
            math.sin(source_yaw + 5.0e-6),
            math.cos(source_yaw + 5.0e-6),
        )
        assert solver.validation_requests[0][1].poses[0].yaw == pytest.approx(validated_yaw)
        assert solver.validation_requests[0][1].poses == solver.validation_requests[1][1].poses
        assert all(capture.closed for capture in (planned_source, submission_source, admission_source))
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "first_strict_positions",
    ((1.1e-4, 0.0, 2.0e-6), (4.0e-6, 0.0, 1.12e-4)),
    ids=("translation", "raw-yaw"),
)
def test_navigation_uses_sealed_c2_pose_without_local_c1_drift_threshold(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    first_strict_positions: tuple[float, ...],
) -> None:
    async def scenario() -> None:
        first_plan = _Capture(
            _planning("capture-bound-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=14),
            (0.0, 0.0, 0.0),
        )
        first_source_positions = (4.0e-6, 0.0, 2.0e-6)
        first_source = _Capture(
            _planning(
                "capture-bound-source",
                first_source_positions,
                collision_aware=True,
                sim_tick=15,
            ),
            first_source_positions,
        )
        first_admission = _Capture(
            _planning(
                "capture-bound-admit",
                first_strict_positions,
                collision_aware=True,
                sim_tick=16,
            ),
            first_strict_positions,
        )
        post = _Capture(
            _planning("capture-bound-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=17),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [first_plan, first_source, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[first_admission],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert [call["capture_id"] for call in builder.calls] == ["capture-bound-plan"]
        assert len(solver.contexts) == len(solver.requests) == 1
        assert [call["submission_capture_id"] for call in builder.revalidation_calls] == [
            "capture-bound-admit",
        ]
        assert len(client.paths) == 1
        assert len(client.submitted_paths) == 1
        assert (
            client.submitted_paths[0][0]
            == first_admission.view.target(
                "mobile_robot",
                "mobile_base",
            ).positions
        )
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [(item["stage"], item["disposition"], item["code"]) for item in revalidated] == [
            ("strict_handoff", "current", "current"),
            ("focused_revalidation", "current", "current"),
        ]
        planned_events = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        assert len(planned_events) == 1
        assert planned_events[0]["attempt"] == 0
        assert planned_events[0]["source_capture_id"] == "capture-bound-source"
        assert planned_events[0]["validated_capture_id"] == "capture-bound-admit"
        captures = [
            first_plan,
            first_source,
            first_admission,
        ]
        assert all(capture.closed for capture in captures)
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_strict_handoff_stale_retries_new_c1_without_replanning(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned_source = _Capture(
            _planning("capture-readmit-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=20),
            (0.0, 0.0, 0.0),
        )
        first_source = _Capture(
            _planning("capture-readmit-source-1", (1.0e-3, 0.0, 0.0), collision_aware=True, sim_tick=21),
            (1.0e-3, 0.0, 0.0),
        )
        second_source = _Capture(
            _planning("capture-readmit-source-2", (1.008e-3, 0.0, 0.0), collision_aware=True, sim_tick=22),
            (1.008e-3, 0.0, 0.0),
        )
        second_admission = _Capture(
            _planning("capture-readmit-admit-2", (1.012e-3, 0.0, 0.0), collision_aware=True, sim_tick=23),
            (1.012e-3, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-readmit-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=24),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, first_source, second_source, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[
                PlanningCaptureError("CAPTURE_STALE", "planning dependency changed during planning"),
                second_admission,
            ],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert [call["capture_id"] for call in builder.calls] == ["capture-readmit-plan"]
        assert len(solver.contexts) == len(solver.requests) == 1
        assert len(builder.revalidation_calls) == 1
        assert len(solver.validation_requests) == 2
        assert len(client.paths) == 1
        assert len(client.submitted_paths) == 1
        assert client.paths[0][0] == second_admission.view.target("mobile_robot", "mobile_base").positions
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [item["stage"] for item in revalidated] == [
            "strict_handoff",
            "strict_handoff",
            "focused_revalidation",
        ]
        assert [item["disposition"] for item in revalidated] == ["stale", "current", "current"]
        assert [item["retry_count"] for item in revalidated] == [0, 1, 1]
        planned_events = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        assert len(planned_events) == 1
        assert planned_events[0]["attempt"] == 0
        assert planned_events[0]["source_capture_id"] == "capture-readmit-source-2"
        assert planned_events[0]["validated_capture_id"] == "capture-readmit-admit-2"
        assert all(
            capture.closed
            for capture in (
                planned_source,
                first_source,
                second_source,
                second_admission,
            )
        )
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_focused_replan_and_strict_handoff_retry_use_distinct_budgets(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        first_plan = _Capture(
            _planning("capture-budget-plan-1", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=26),
            (0.0, 0.0, 0.0),
        )
        first_source = _Capture(
            _planning("capture-budget-source-1", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=27),
            (0.0, 0.0, 0.0),
        )
        first_admission = _Capture(
            _planning("capture-budget-admit-1", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=28),
            (0.0, 0.0, 0.0),
        )
        second_plan = _Capture(
            _planning("capture-budget-plan-2", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=29),
            (0.0, 0.0, 0.0),
        )
        second_source = _Capture(
            _planning("capture-budget-source-2", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=30),
            (0.0, 0.0, 0.0),
        )
        second_admission = _Capture(
            _planning("capture-budget-admit-2", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=31),
            (0.0, 0.0, 0.0),
        )
        retry_source = _Capture(
            _planning("capture-budget-source-3", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=32),
            (0.0, 0.0, 0.0),
        )
        retry_admission = _Capture(
            _planning("capture-budget-admit-3", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=33),
            (0.0, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-budget-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=34),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [first_plan, first_source, second_plan, second_source, retry_source, post],
            [PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[first_admission, second_admission, retry_admission],
        )
        builder = _WorldBuilder(
            revalidations=[
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.STALE,
                    NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED,
                    "first focused world is stale",
                ),
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.CURRENT,
                    NavigationWorldRevalidationCode.CURRENT,
                    "second focused world is current",
                ),
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.CURRENT,
                    NavigationWorldRevalidationCode.CURRENT,
                    "same plan remains current for the fresh sealed handoff",
                ),
            ]
        )
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        monkeypatch.setattr(mission_module, "_CAPTURE_STALE_RETRY_LIMIT", 1)
        monkeypatch.setattr(mission_module, "_STRICT_HANDOFF_RETRY_LIMIT", 1)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert [call["capture_id"] for call in builder.calls] == [
            "capture-budget-plan-1",
            "capture-budget-plan-2",
        ]
        assert len(builder.revalidation_calls) == 3
        assert len(solver.contexts) == len(solver.requests) == 2
        assert len(client.paths) == 2
        assert len(client.submitted_paths) == 1
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [item["stage"] for item in revalidated] == [
            "strict_handoff",
            "focused_revalidation",
            "strict_handoff",
            "authority_admission",
            "strict_handoff",
            "focused_revalidation",
        ]
        assert [item["retry_count"] for item in revalidated] == [0, 0, 0, 0, 1, 2]
        assert all(
            capture.closed
            for capture in (
                first_plan,
                first_source,
                first_admission,
                second_plan,
                second_source,
                second_admission,
                retry_source,
                retry_admission,
                post,
            )
        )
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_capture_stale_retains_attempt_debug_but_publishes_only_fresh_final_evidence(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        stale = _Capture(
            _planning("capture-stale", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=20),
            (0.0, 0.0, 0.0),
        )
        stale_handoff = _Capture(
            _planning("capture-stale-handoff", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=21),
            (0.0, 0.0, 0.0),
        )
        stale_admission = _Capture(
            _planning("capture-stale-admission", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=22),
            (0.0, 0.0, 0.0),
        )
        fresh = _Capture(
            _planning("capture-fresh", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=23),
            (0.1, 0.0, 0.0),
        )
        fresh_handoff = _Capture(
            _planning("capture-fresh-handoff", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=24),
            (0.1, 0.0, 0.0),
        )
        fresh_admission = _Capture(
            _planning("capture-fresh-admission", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=25),
            (0.1, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=26),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [stale, stale_handoff, fresh, fresh_handoff, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[stale_admission, fresh_admission],
        )
        builder = _WorldBuilder(
            revalidations=[
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.STALE,
                    NavigationWorldRevalidationCode.OBSTACLE_GEOMETRY_CHANGED,
                    "obstacle moved into the navigation window",
                    geometry_id="geometry.wall",
                ),
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.CURRENT,
                    NavigationWorldRevalidationCode.CURRENT,
                    "navigation world is current",
                ),
            ]
        )
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert [call["capture_id"] for call in builder.calls] == ["capture-stale", "capture-fresh"]
        assert [call["context_revision"] for call in builder.calls] == [0, 1]
        assert len(solver.contexts) == len(solver.requests) == 2
        assert len(client.paths) == 1
        assert len(client.submitted_paths) == 1
        assert client.control_calls[0][0] is fresh_admission
        assert client.submitted_control_calls[0] == client.control_calls[0]
        planned = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        debug = [payload for topic, payload in events.events if topic == "mission.navigation.debug"]
        debug_attempts = [payload for topic, payload in events.events if topic == "mission.navigation.debug.attempt"]
        captures = [payload for topic, payload in events.events if topic == "mission.capture.completed"]
        assert len(planned) == len(debug) == len(captures) == 1
        assert [item["attempt"] for item in debug_attempts] == [0, 1]
        assert [item["capture_id"] for item in debug_attempts] == ["capture-stale", "capture-fresh"]
        assert all(item["final"] is False for item in debug_attempts)
        assert len({item["output_path"] for item in debug_attempts}) == 2
        assert planned[0]["capture_id"] == debug[0]["capture_id"] == "capture-fresh"
        assert planned[0]["source_capture_id"] == "capture-fresh-handoff"
        assert planned[0]["validated_capture_id"] == "capture-fresh-admission"
        assert planned[0]["submission_capture_id"] == "capture-fresh-admission"
        assert planned[0]["attempt"] == debug[0]["attempt"] == 1
        assert debug[0]["final"] is True
        assert debug[0]["output_path"] == debug_attempts[1]["output_path"]
        assert captures[0]["capture_id"] == "capture-fresh"
        filtered_topics = [
            topic
            for topic, _ in events.events
            if topic
            in {
                "mission.navigation.planned",
                "mission.navigation.debug",
                "mission.capture.completed",
            }
        ]
        assert filtered_topics == [
            "mission.navigation.planned",
            "mission.navigation.debug",
            "mission.capture.completed",
        ]
        assert [item.capture_id for item in plugin.world_capture_evidence] == ["capture-fresh"]
        debug_bytes = Path(debug[0]["output_path"]).read_bytes()
        assert b'"attempt":1' in debug_bytes
        assert b'"capture_id":"capture-fresh"' in debug_bytes
        assert set(Path(debug[0]["output_path"]).parent.glob("*.png")) == {
            Path(item["output_path"]) for item in debug_attempts
        }
        assert all(
            capture.closed
            for capture in (
                stale,
                stale_handoff,
                stale_admission,
                fresh,
                fresh_handoff,
                fresh_admission,
            )
        )
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "blocked_validation",
    [
        NavigationPathValidationResult(
            collision=True,
            outside_map=False,
            max_cost=255,
            map_revision=0,
        ),
        NavigationPathValidationResult(
            collision=False,
            outside_map=True,
            max_cost=255,
            map_revision=0,
        ),
    ],
    ids=("collision", "outside-map"),
)
def test_submission_connector_validation_block_rebuilds_before_control(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    blocked_validation: NavigationPathValidationResult,
) -> None:
    async def scenario() -> None:
        stale_plan = _Capture(
            _planning("capture-blocked-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=25),
            (0.0, 0.0, 0.0),
        )
        stale_submission = _Capture(
            _planning("capture-blocked-submit", (3.0e-3, 0.0, 0.0), collision_aware=True, sim_tick=26),
            (3.0e-3, 0.0, 0.0),
        )
        stale_admission = _Capture(
            _planning("capture-blocked-admit", (3.0e-3, 0.0, 0.0), collision_aware=True, sim_tick=27),
            (3.0e-3, 0.0, 0.0),
        )
        fresh_plan = _Capture(
            _planning("capture-clear-plan", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=28),
            (0.1, 0.0, 0.0),
        )
        fresh_submission = _Capture(
            _planning("capture-clear-submit", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=29),
            (0.1, 0.0, 0.0),
        )
        fresh_admission = _Capture(
            _planning("capture-clear-admit", (0.1, 0.0, 0.0), collision_aware=True, sim_tick=30),
            (0.1, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=31),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [stale_plan, stale_submission, fresh_plan, fresh_submission, post],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[stale_admission, fresh_admission],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(
            _path,
            validations=[
                blocked_validation,
                NavigationPathValidationResult(
                    collision=False,
                    outside_map=False,
                    max_cost=0,
                    map_revision=1,
                ),
            ],
        )
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            ),
        )

        assert [call["capture_id"] for call in builder.calls] == [
            "capture-blocked-plan",
            "capture-clear-plan",
        ]
        assert len(builder.revalidation_calls) == 1
        assert len(solver.validation_requests) == 3
        blocked_request = solver.validation_requests[0][1]
        assert blocked_request.poses[0].x == pytest.approx(3.0e-3)
        assert blocked_request.poses[1].x == pytest.approx(0.4)
        assert blocked_request.poses[-1].x == pytest.approx(0.8)
        assert len(solver.contexts) == len(solver.requests) == 2
        assert len(client.paths) == 1
        assert client.control_calls[0][0] is fresh_admission
        assert client.submitted_control_calls[0] == client.control_calls[0]
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [(item["stage"], item["disposition"]) for item in revalidated] == [
            ("strict_handoff", "current"),
            ("focused_revalidation", "stale"),
            ("strict_handoff", "current"),
            ("focused_revalidation", "current"),
        ]
        assert revalidated[1]["code"] == "obstacle_geometry_changed"
        assert all(
            capture.closed
            for capture in (
                stale_plan,
                stale_submission,
                stale_admission,
                fresh_plan,
                fresh_submission,
                fresh_admission,
            )
        )
        assert post.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_strict_handoff_stale_exhaustion_is_fail_closed(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned_source = _Capture(
            _planning("capture-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=25),
            (0.0, 0.0, 0.0),
        )
        submission = _Capture(
            _planning("capture-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=26),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, submission],
            [],
            strict_revalidation_captures=[
                PlanningCaptureError("CAPTURE_STALE", "planning dependency changed during planning")
            ],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        monkeypatch.setattr(mission_module, "_STRICT_HANDOFF_RETRY_LIMIT", 0)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)

        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match="remained stale during strict handoff after 0 same-plan retries",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert [call["capture_id"] for call in builder.calls] == ["capture-plan"]
        assert len(solver.contexts) == len(solver.requests) == 1
        assert builder.revalidation_calls == []
        assert solver.validation_requests == []
        assert client.paths == []
        assert client.submitted_paths == []
        assert client.control_calls == []

        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [(item["stage"], item["disposition"], item["code"]) for item in revalidated] == [
            ("strict_handoff", "stale", "capture_stale"),
        ]
        planned = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        assert planned == []
        assert all(capture.closed for capture in (planned_source, submission))
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_world_failure_is_fail_closed(monkeypatch: pytest.MonkeyPatch) -> None:
    async def scenario() -> None:
        live = _Capture(
            _planning("capture-invalid-world", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=30),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([live], [])
        builder = _WorldBuilder(
            failure=NavigationWorldError(
                NavigationWorldErrorCode.UNSUPPORTED_GEOMETRY,
                "unsupported halfspace",
                geometry_id="geometry.ceiling",
            )
        )
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"world build failed \(unsupported_geometry\).*geometry\.ceiling",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert solver.contexts == []
        assert solver.requests == []
        assert client.paths == []
        assert plugin.world_capture_evidence == ()
        assert [topic for topic, _ in events.events][-1] == "mission.failed"
        assert not any(
            topic in {"mission.navigation.planned", "mission.navigation.debug"} for topic, _ in events.events
        )
        assert live.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_handoff_rejects_generation_reset_and_closes_c0_c1_c2(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        planned_source = _Capture(
            _planning("capture-before-reset", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=31),
            (0.0, 0.0, 0.0),
        )
        submission_source = _Capture(
            _planning("capture-before-admission", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=32),
            (0.0, 0.0, 0.0),
        )
        validated_source = _Capture(
            _planning("capture-after-revalidation", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=33),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, submission_source],
            [],
            strict_revalidation_captures=[validated_source],
        )
        builder = _WorldBuilder(
            revalidations=[
                NavigationWorldRevalidation(
                    NavigationWorldRevalidationDisposition.REJECTED,
                    NavigationWorldRevalidationCode.GENERATION_MISMATCH,
                    "runtime generation changed between planning and submission",
                )
            ]
        )
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"focused revalidation was rejected \(generation_mismatch\)",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert len(builder.calls) == len(builder.revalidation_calls) == 1
        assert len(solver.contexts) == len(solver.requests) == 1
        assert client.paths == []
        assert client.submitted_paths == []
        assert all(capture.closed for capture in (planned_source, submission_source, validated_source))
        assert plugin.world_capture_evidence == ()
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [(item["stage"], item["disposition"], item["code"]) for item in revalidated] == [
            ("strict_handoff", "current", "current"),
            ("focused_revalidation", "rejected", "generation_mismatch"),
        ]
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("validation_failure", ("solver_error", "stale_revision"))
def test_navigation_path_validator_failure_is_rejected_and_closes_c0_c1_c2(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    validation_failure: str,
) -> None:
    async def scenario() -> None:
        planned_source = _Capture(
            _planning("capture-validator-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=33),
            (0.0, 0.0, 0.0),
        )
        submission_source = _Capture(
            _planning("capture-validator-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=34),
            (0.0, 0.0, 0.0),
        )
        validated_source = _Capture(
            _planning("capture-validator-validated", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=35),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, submission_source],
            [],
            strict_revalidation_captures=[validated_source],
        )
        builder = _WorldBuilder()
        solver = _SolverSession(
            _path,
            failure="validation" if validation_failure == "solver_error" else None,
            validations=(
                [
                    NavigationPathValidationResult(
                        collision=False,
                        outside_map=False,
                        max_cost=0,
                        map_revision=99,
                    )
                ]
                if validation_failure == "stale_revision"
                else None
            ),
        )
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"focused revalidation was rejected \(path_validation_failed\)",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert len(builder.calls) == 1
        assert builder.revalidation_calls == []
        assert len(solver.validation_requests) == 1
        assert client.paths == []
        assert client.submitted_paths == []
        assert all(capture.closed for capture in (planned_source, submission_source, validated_source))
        assert plugin.world_capture_evidence == ()
        revalidated = [payload for topic, payload in events.events if topic == "mission.navigation.revalidated"]
        assert [(item["stage"], item["disposition"], item["code"]) for item in revalidated] == [
            ("strict_handoff", "current", "current"),
            ("focused_revalidation", "rejected", "path_validation_failed"),
        ]
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_profiled_navigation_enforces_one_end_to_end_motion_deadline(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    async def scenario() -> None:
        entered = asyncio.Event()
        never_complete = asyncio.Event()

        class _BlockingWorldBuilder(_WorldBuilder):
            async def build(self, capture, planning, **kwargs) -> NavigationWorld:
                assert capture.planning is planning
                self.calls.append(dict(kwargs, capture_id=planning.capture_id))
                entered.set()
                await never_complete.wait()
                raise AssertionError("unreachable")

        live = _Capture(
            _planning("capture-timeout", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=35),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([live], [])
        builder = _BlockingWorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        events = _Events()
        lifecycle = _Lifecycle()
        config = _config()
        config["motion_timeout_s"] = 0.1
        binding = _binding(config=config)
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"exceeded its end-to-end motion_timeout_s=0\.1",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert entered.is_set()
        assert live.closed is True
        assert solver.closed is True
        assert client.closed is True
        assert [topic for topic, _ in events.events][-1] == "mission.failed"
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_handoff_timeout_closes_planning_and_submission_captures(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        entered_control = asyncio.Event()
        never_complete = asyncio.Event()
        planned_source = _Capture(
            _planning("capture-timeout-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=36),
            (0.0, 0.0, 0.0),
        )
        submission_source = _Capture(
            _planning("capture-timeout-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=37),
            (0.0, 0.0, 0.0),
        )
        validated_source = _Capture(
            _planning("capture-timeout-validated", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=38),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, submission_source],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[validated_source],
        )

        class _BlockingPublicSubmission(_PublicSubmission):
            async def wait_result_async(self, timeout=None):
                if getattr(self._owner, "submission_cancelled", False):
                    self.execution.done = True
                    return SimpleNamespace(
                        status=ChunkStatus.REJECTED,
                        reason_code="control.cancelled",
                        accepted_sequence=1,
                        accepted_tick=self._chunk.observation.sim_tick,
                        started_tick=self._chunk.observation.sim_tick,
                        applied_batches=0,
                        applied_frames=0,
                        final_observation=None,
                    )
                entered_control.set()
                await never_complete.wait()
                raise AssertionError("unreachable")

        async def blocking_submit(session, chunk, *, planning_submission=None):
            assert planning_submission is not None
            return _BlockingPublicSubmission(session._owner, chunk)

        async def cancel_submission(session, chunk_id, timeout=None):
            assert chunk_id.startswith("mission-navigation-chunk-")
            session._owner.submission_cancelled = True
            return SimpleNamespace(async_result=lambda _timeout=None: _async_value(True))

        monkeypatch.setattr(_PublicControlSession, "submit", blocking_submit)
        monkeypatch.setattr(_PublicControlSession, "cancel", cancel_submission)
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        config = _config()
        config["motion_timeout_s"] = 0.5
        binding = _binding(config=config)
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"exceeded its end-to-end motion_timeout_s=0\.5",
        ):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert entered_control.is_set()
        assert all(capture.closed for capture in (planned_source, submission_source, validated_source))
        assert len(builder.calls) == len(builder.revalidation_calls) == 1
        assert len(solver.contexts) == len(solver.requests) == 1
        assert len(client.paths) == 1
        assert len(client.control_calls) == 1
        assert client.control_calls[0][0] is validated_source
        assert client.submitted_paths == []
        assert client.submission_cancelled is True
        assert plugin.world_capture_evidence == ()
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_result_repeated_cancellation_drains_terminal_before_closing_authorities(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        entered_result = asyncio.Event()
        entered_drain = asyncio.Event()
        never_complete = asyncio.Event()
        release_terminal = asyncio.Event()
        terminal_returned = asyncio.Event()
        active_result_waits = 0
        cancel_calls: list[str] = []
        submissions: list[_PublicSubmission] = []
        planned_source = _Capture(
            _planning("capture-repeat-cancel-c0", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=50),
            (0.0, 0.0, 0.0),
        )
        submission_source = _Capture(
            _planning("capture-repeat-cancel-c1", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=51),
            (0.0, 0.0, 0.0),
        )
        validated_source = _Capture(
            _planning("capture-repeat-cancel-c2", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=52),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source, submission_source],
            [PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=[validated_source],
        )

        class _DrainingPublicSubmission(_PublicSubmission):
            wait_result_calls = 0

            async def wait_result_async(self, timeout=None):
                nonlocal active_result_waits
                self.wait_result_calls += 1
                active_result_waits += 1
                try:
                    if self.wait_result_calls == 1:
                        entered_result.set()
                        await never_complete.wait()
                        raise AssertionError("unreachable")
                    entered_drain.set()
                    await release_terminal.wait()
                    self.execution.done = True
                    terminal_returned.set()
                    return SimpleNamespace(
                        status=ChunkStatus.REJECTED,
                        reason_code="control.cancelled",
                        accepted_sequence=1,
                        accepted_tick=self._chunk.observation.sim_tick,
                        started_tick=self._chunk.observation.sim_tick,
                        applied_batches=0,
                        applied_frames=0,
                        final_observation=None,
                    )
                finally:
                    active_result_waits -= 1

        async def submit(session, chunk, *, planning_submission=None):
            assert planning_submission is not None
            submission = _DrainingPublicSubmission(session._owner, chunk)
            submissions.append(submission)
            return submission

        async def cancel(session, chunk_id, timeout=None):
            cancel_calls.append(chunk_id)
            return SimpleNamespace(async_result=lambda _timeout=None: _async_value(True))

        monkeypatch.setattr(_PublicControlSession, "submit", submit)
        monkeypatch.setattr(_PublicControlSession, "cancel", cancel)
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        await asyncio.wait_for(entered_result.wait(), timeout=2.0)
        control_session = plugin._session
        assert isinstance(control_session, _PublicControlSession)

        plugin._worker.cancel()
        await asyncio.wait_for(entered_drain.wait(), timeout=2.0)
        assert plugin._worker.done() is False
        assert submission_source.closed is False
        assert validated_source.closed is False
        assert control_session.closed is False
        assert solver.closed is False

        plugin._worker.cancel()
        next_turn = asyncio.get_running_loop().create_future()
        asyncio.get_running_loop().call_soon(next_turn.set_result, None)
        await next_turn
        assert plugin._worker.done() is False
        assert active_result_waits == 1
        assert terminal_returned.is_set() is False
        assert submission_source.closed is False
        assert validated_source.closed is False
        assert control_session.closed is False

        release_terminal.set()
        with pytest.raises(asyncio.CancelledError):
            await plugin._worker

        assert terminal_returned.is_set()
        assert active_result_waits == 0
        assert len(submissions) == 1
        assert submissions[0].execution.done is True
        assert len(cancel_calls) == 2
        assert all(capture.closed for capture in (planned_source, submission_source, validated_source))
        assert control_session.closed is True
        assert plugin._session is None
        assert plugin._heartbeat is None
        assert plugin._retained_thread_tasks == set()
        assert solver.closed is True
        assert client.closed is True
        assert [topic for topic, _ in events.events][-1] == "mission.cancelled"
        await plugin.close()
        pending = [task for task in asyncio.all_tasks() if task is not asyncio.current_task() and not task.done()]
        assert pending == []

    asyncio.run(scenario())


def test_navigation_path_validation_repeated_cancellation_drains_before_solver_close(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        entered_validation = asyncio.Event()
        release_validation = Event()
        validation_exited = Event()
        loop = asyncio.get_running_loop()
        planned_source = _Capture(
            _planning("capture-cancel-plan", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=38),
            (0.0, 0.0, 0.0),
        )
        submission_source = _Capture(
            _planning("capture-cancel-submit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=39),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([planned_source, submission_source], [])

        class _BlockingValidationSolver(_SolverSession):
            close_while_validation_active = False

            def validate_navigation_path(
                self,
                profile: str,
                request: NavigationPathValidationRequest,
            ):
                self.validation_requests.append((profile, request))
                loop.call_soon_threadsafe(entered_validation.set)
                try:
                    release_validation.wait()
                    return SolverOk(
                        NavigationPathValidationResult(
                            collision=False,
                            outside_map=False,
                            max_cost=0,
                            map_revision=request.costmap.revision,
                        )
                    )
                finally:
                    validation_exited.set()

            def close(self):
                self.close_while_validation_active = not validation_exited.is_set()
                return super().close()

        builder = _WorldBuilder()
        solver = _BlockingValidationSolver(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        await asyncio.wait_for(entered_validation.wait(), timeout=2.0)

        plugin._worker.cancel()
        first_turn = loop.create_future()
        loop.call_soon(first_turn.set_result, None)
        await first_turn
        assert plugin._worker.done() is False
        assert solver.closed is False
        assert len(plugin._retained_thread_tasks) == 1

        plugin._worker.cancel()
        second_turn = loop.create_future()
        loop.call_soon(second_turn.set_result, None)
        await second_turn
        assert plugin._worker.done() is False
        assert solver.closed is False
        assert len(plugin._retained_thread_tasks) == 1

        release_validation.set()
        with pytest.raises(asyncio.CancelledError):
            await plugin._worker

        assert len(solver.validation_requests) == 1
        assert client.paths == []
        assert client.submitted_paths == []
        assert all(capture.closed for capture in (planned_source, submission_source))
        assert plugin._retained_thread_tasks == set()
        assert validation_exited.is_set()
        assert solver.close_while_validation_active is False
        assert solver.closed is True
        assert client.closed is True
        assert [topic for topic, _ in events.events][-1] == "mission.cancelled"
        await plugin.close()

    asyncio.run(scenario())


def test_navigation_debug_cancellation_drains_thread_before_solver_close(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        entered_debug = asyncio.Event()
        release_debug = Event()
        debug_exited = Event()
        loop = asyncio.get_running_loop()
        planned_source = _Capture(
            _planning("capture-debug-cancel", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=41),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([planned_source], [])

        class _DebugAwareSolver(_SolverSession):
            close_while_debug_active = False

            def close(self):
                self.close_while_debug_active = not debug_exited.is_set()
                return super().close()

        def blocking_debug(**_kwargs):
            loop.call_soon_threadsafe(entered_debug.set)
            try:
                release_debug.wait()
                return SimpleNamespace()
            finally:
                debug_exited.set()

        builder = _WorldBuilder()
        solver = _DebugAwareSolver(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        monkeypatch.setattr(mission_module, "write_navigation_debug_png", blocking_debug)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        await asyncio.wait_for(entered_debug.wait(), timeout=2.0)
        assert client.capture_calls == [("mobile_robot", "mobile_base", True, 30.0)]

        plugin._worker.cancel()
        turn = loop.create_future()
        loop.call_soon(turn.set_result, None)
        await turn
        assert plugin._worker.done() is False
        assert solver.closed is False
        assert len(plugin._retained_thread_tasks) == 1

        release_debug.set()
        with pytest.raises(asyncio.CancelledError):
            await plugin._worker

        assert debug_exited.is_set()
        assert plugin._retained_thread_tasks == set()
        assert solver.close_while_debug_active is False
        assert solver.closed is True
        assert client.paths == []
        assert planned_source.closed is True
        assert client.closed is True
        assert [topic for topic, _ in events.events][-1] == "mission.cancelled"
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("failure", "message"),
    [
        ("context", "costmap update failed: costmap rejected"),
        ("plan", r"planning failed \(no_path\): no collision-free path"),
    ],
)
def test_navigation_solver_failure_is_fail_closed(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    failure: str,
    message: str,
) -> None:
    async def scenario() -> None:
        live = _Capture(
            _planning("capture-solver-failure", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=40),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([live], [])
        builder = _WorldBuilder()
        solver = _SolverSession(_path, failure=failure)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        # Advance only the Mission-local clock at phase boundaries, without
        # changing asyncio's real clock or relying on slow I/O or sleeps.
        clock_ns = 0
        monkeypatch.setattr(mission_module, "time", SimpleNamespace(monotonic_ns=lambda: clock_ns))
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        plan_outcome = plugin._plan_navigation_outcome
        write_debug = plugin._write_navigation_debug

        def timed_plan(*args):
            nonlocal clock_ns
            result = plan_outcome(*args)
            clock_ns += 5_000_000
            return result

        def timed_debug(*args):
            nonlocal clock_ns
            result = write_debug(*args)
            clock_ns += 40_000_000
            return result

        monkeypatch.setattr(plugin, "_plan_navigation_outcome", timed_plan)
        monkeypatch.setattr(plugin, "_write_navigation_debug", timed_debug)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises((PluginContractError, BlueprintExecutionError), match=message):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert len(builder.calls) == 1
        assert len(solver.contexts) == 1
        assert len(solver.requests) == (1 if failure == "plan" else 0)
        assert client.paths == []
        assert plugin.world_capture_evidence == ()
        assert not any(
            topic in {"mission.navigation.planned", "mission.navigation.debug"} for topic, _ in events.events
        )
        failed_debug = [
            payload
            for topic, payload in events.events
            if topic == "mission.navigation.debug.attempt"
        ]
        assert len(failed_debug) == 1
        assert failed_debug[0]["stage"] == "planning_failed"
        assert failed_debug[0]["final"] is False
        assert failed_debug[0]["solver_plan_ms"] == 5.0
        assert failed_debug[0]["debug_write_ms"] == 40.0
        assert Path(failed_debug[0]["output_path"]).is_file()
        assert live.closed is True
        assert solver.closed is True
        assert client.closed is True
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("path_factory", "message"),
    [
        (_path_with_shifted_start, "path does not start at the captured pose"),
        (_path_with_short_goal, "path does not reach the authored goal"),
    ],
)
def test_navigation_solver_path_endpoints_are_fail_closed(
    monkeypatch: pytest.MonkeyPatch,
    path_factory: Callable[[object], NavigationPath],
    message: str,
) -> None:
    async def scenario() -> None:
        live = _Capture(
            _planning("capture-invalid-path", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=45),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient([live], [])
        builder = _WorldBuilder()
        solver = _SolverSession(path_factory)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        events = _Events()
        lifecycle = _Lifecycle()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, lifecycle),
            )
        )
        await plugin.start()
        assert plugin._worker is not None

        with pytest.raises((PluginContractError, BlueprintExecutionError), match=message):
            await asyncio.wait_for(plugin._worker, timeout=2.0)

        assert client.paths == []
        assert live.closed is True
        assert solver.closed is True
        assert client.closed is True
        assert not any(
            topic in {"mission.navigation.planned", "mission.navigation.debug"} for topic, _ in events.events
        )
        await plugin.close()

    asyncio.run(scenario())


def test_planned_navigation_yaw_is_unwrapped_for_linear_joint_control() -> None:
    current = (0.0, 0.0, math.pi - 0.02)
    wrapped = (
        (0.0, 0.0, math.pi - 0.02),
        (0.1, 0.0, -math.pi + 0.02),
        (0.2, 0.0, -math.pi + 0.04),
    )

    continuous = mission_module.MissionPlugin._continuous_navigation_joint_positions(current, wrapped)

    assert continuous[0][2] == pytest.approx(math.pi - 0.02)
    assert continuous[1][2] == pytest.approx(math.pi + 0.02)
    assert continuous[2][2] == pytest.approx(math.pi + 0.04)
    assert all(abs(right[2] - left[2]) < 0.05 for left, right in pairwise(continuous))

    plugin = plugin_factory().create(_binding(config=_config()))
    continuous_timeline = plugin._planned_navigation_timeline(
        continuous,
        max_command_rate_hz=100.0,
    )
    wrapped_timeline = plugin._planned_navigation_timeline(
        (wrapped[0], wrapped[1]),
        max_command_rate_hz=100.0,
    )
    assert continuous_timeline == pytest.approx((0.0, 0.05, 0.1))
    assert wrapped_timeline == pytest.approx((0.0, 2.09))


def test_navigation_timeline_quantizes_to_public_control_cadence_and_exact_physics_grid() -> None:
    plugin = plugin_factory().create(_binding(config=_config()))
    raw_interval = math.radians(5.0)
    path = ((0.0, 0.0, 0.0), (0.0, 0.0, raw_interval))

    timeline_s = plugin._planned_navigation_timeline(
        path,
        max_command_rate_hz=60.0,
    )

    assert timeline_s == pytest.approx((0.0, 0.1))
    assert timeline_s[1] >= raw_interval / mission_module._NAVIGATION_MAX_ANGULAR_SPEED_RAD_S
    track = ControlTrack(
        track_id="navigation-cadence-regression",
        resource=ActuatorResource(EntityId(_ROBOT_ENTITY_ID), ResourceGroupId("mobile_base")),
        controller=ControllerId("joint.passthrough@1"),
        command_space=CommandSpaceId("joint.position@1"),
        frames=tuple(
            ControlFrame(time_s, ("base_yaw",), (positions[2],), ("rad",))
            for time_s, positions in zip(timeline_s, path, strict=True)
        ),
        interpolation=InterpolationMode.LINEAR,
    )

    compiled = compile_track_schedule(
        track,
        physics_dt_seconds=1.0 / 120.0,
        rate_policy="exact",
    )

    assert compiled.due_tick_offsets == (0, 12)


@pytest.mark.parametrize(
    "path",
    (
        ((0.0, 0.0, 0.0), (5.0, 0.0, 0.0)),
        ((0.0, 0.0, 0.0), (0.0, 0.0, 3.0)),
    ),
)
def test_navigation_timeline_enforces_mission_speed_limits(
    path: tuple[tuple[float, float, float], tuple[float, float, float]],
) -> None:
    plugin = plugin_factory().create(_binding(config=_config()))

    timeline_s = plugin._planned_navigation_timeline(path, max_command_rate_hz=60.0)

    assert timeline_s == pytest.approx((0.0, 1.0))


def test_navigation_timeline_checks_timeout_after_quantization_and_rejects_invalid_cadence() -> None:
    config = _config()
    config["motion_duration_s"] = 0.09
    config["motion_timeout_s"] = 0.09
    plugin = plugin_factory().create(_binding(config=config))
    path = ((0.0, 0.0, 0.0), (0.0, 0.0, math.radians(5.0)))

    with pytest.raises(
        PluginContractError,
        match=r"requires 0\.1s, exceeding motion_timeout_s=0\.09",
    ):
        plugin._planned_navigation_timeline(path, max_command_rate_hz=60.0)

    with pytest.raises((PluginContractError, BlueprintExecutionError), match="invalid control cadence"):
        plugin._planned_navigation_timeline(path, max_command_rate_hz=float("nan"))
