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
    ChunkStatus,
    ControlContext,
    ControlObservationRef,
    ControlValidationError,
    WorldDependencyStamp,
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
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.graphs import serial_task
from fastsim_plugin_mission_test_support.scene import JointScene
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission import navigation_timing
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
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
    NavigationSegment,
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
                "task": serial_task(
                    [
                        _navigation_action(
                            "navigate",
                            x=0.8,
                            y=0.0,
                            yaw=0.0,
                            solver_profile=solver_profile,
                        )
                    ]
                )
            }
        )


def _config() -> dict[str, object]:
    return {
        "motion_duration_s": 0.1,
        "motion_timeout_s": 30.0,
        "trajectory_limits": {
            "navigation": {
                "joints": {
                    name: {
                        "position_unit": unit,
                        "max_velocity": speed,
                        "max_acceleration": 20.0,
                        "max_jerk": 100.0,
                        "stationary_velocity_tolerance": 0.001,
                    }
                    for name, unit, speed in (("base_x", "m", 5.0), ("base_y", "m", 5.0), ("base_yaw", "rad", 3.0))
                },
            },
        },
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
        "scene.query": JointScene(_NavigationTargets().descriptors),
        "scenario.read": scenario, "run.info": RunClock(scenario),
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
        object_angular_tolerances=(),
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
                        SimpleNamespace(joint_id=name, authored_name=name, position_unit=unit, lower=None, upper=None)
                        for name, unit in zip(("base_x", "base_y", "base_yaw"), ("m", "m", "rad"), strict=True)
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
        motion_contract="tree-planned",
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
    from fastsim_plugin_mission.trajectory import SE2Segment

    start, goal = request.start, request.goal
    points = [start]
    segments = []
    directions = []
    current = (start.x, start.y, start.yaw)
    length = math.hypot(goal.x - start.x, goal.y - start.y)
    heading = math.atan2(goal.y - start.y, goal.x - start.x) if length else start.yaw
    first_rotation = math.atan2(math.sin(heading - start.yaw), math.cos(heading - start.yaw))
    last_rotation = math.atan2(math.sin(goal.yaw - heading), math.cos(goal.yaw - heading))
    for travel, rotation in ((0., first_rotation), (length, 0.), (0., last_rotation)):
        if abs(travel) + abs(rotation) < 1e-12:
            continue
        curve = SE2Segment(current, travel, 0., rotation, 2)
        segments.append(NavigationSegment(points[-1], travel, 0., rotation, 2))
        for index in (1, 2):
            x, y, yaw = curve.position(index / 2)
            points.append(NavigationPose2D(start.frame_id, x, y, math.atan2(math.sin(yaw), math.cos(yaw))))
            directions.append(NavigationDirection.ROTATION if rotation else NavigationDirection.FORWARD)
        current = curve.position(1)
    points[-1] = goal
    directions.append(directions[-1] if directions else NavigationDirection.ROTATION)
    return NavigationPath(
        poses=tuple(points), directions=tuple(directions),
        map_revision=request.robot_revision, robot_revision=request.robot_revision,
        goal_revision=request.goal_revision, diagnostics={"planner": "fake-cuda-primitives"},
        segments=tuple(segments),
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

    def world_builder_factory(entity_scales=None, *, mesh_cache=None, projection_budget=None):
        assert isinstance(projection_budget, mission_module.NavigationProjectionBudget)
        builder.entity_scales = entity_scales
        builder.mesh_cache = mesh_cache
        return builder

    monkeypatch.setattr(mission_module, "NavigationWorldBuilder", world_builder_factory)
    monkeypatch.setattr(
        mission_module,
        "UniSolverSession",
        SimpleNamespace(
            create=lambda specs, *, backend_registry, fixed_models: (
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


@pytest.mark.parametrize("failure", ["missing_limits", "missing_axis", "position_limit", "budget"])
def test_navigation_trajectory_failure_never_seals_or_submits(monkeypatch, tmp_path, failure):
    async def scenario():
        original = _Capture(_planning("original", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10), (0.0, 0.0, 0.0))
        client = _NavigationClient([original], [])
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        config = _config()
        if failure == "missing_limits":
            del config["trajectory_limits"]
        elif failure == "missing_axis":
            del config["trajectory_limits"]["navigation"]["joints"]["base_x"]
        elif failure == "position_limit":
            config["trajectory_limits"]["navigation"]["joints"]["base_x"]["max_position"] = 0.1
        else:
            config["trajectory_limits"]["navigation"]["max_samples"] = 2
        binding = _binding(config=config)
        plugin = plugin_factory().create(binding)
        with pytest.raises(
            (PluginContractError, BlueprintExecutionError),
            match=r"trajectory_limits|INVALID_INPUT|POSITION_LIMIT|BUDGET_EXCEEDED",
        ):
            await _run(
                plugin,
                PluginRuntimeContext(
                    _RUN_ID,
                    _PLAN_DIGEST,
                    binding,
                    _services(_NavigationScenario(), _Events(), _Lifecycle()),
                ),
            )
        assert client.control_calls == []
        before_capture = failure in {"missing_limits", "missing_axis"}
        assert len(solver.requests) == (0 if before_capture else 1)
        assert original.closed == (not before_capture)
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("velocity", [0.01, None, math.nan])
def test_navigation_requires_stationary_measured_velocity_before_submission(monkeypatch, tmp_path, velocity):
    async def scenario():
        count = mission_module._CAPTURE_STALE_RETRY_LIMIT + 1 if velocity == 0.01 else 1

        def capture(name, tick):
            return _Capture(_planning(name, (0.0, 0.0, 0.0), collision_aware=True, sim_tick=tick), (0.0, 0.0, 0.0))

        originals = [capture(f"plan-{i}", 10 + i) for i in range(count)]
        seals = [capture(f"seal-{i}", 20 + i) for i in range(count)]
        for seal in seals:
            state = seal.view.planning.scene_state.articulation_states[0]
            state.velocities = () if velocity is None else (velocity, 0.0, 0.0)
        client = _NavigationClient(list(originals), [], strict_revalidation_captures=list(seals))
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        with pytest.raises((PluginContractError, BlueprintExecutionError), match=r"stationary|velocity") as error:
            await _run(
                plugin,
                PluginRuntimeContext(
                    _RUN_ID,
                    _PLAN_DIGEST,
                    binding,
                    _services(_NavigationScenario(), _Events(), _Lifecycle()),
                ),
            )
        if velocity == 0.01:
            assert "velocity=0.01 m/s, tolerance=0.001 m/s" in str(error.value)
        assert client.control_calls == []
        assert len(solver.requests) == count
        assert all(capture.closed for capture in (*originals, *seals))
        await plugin.close()

    asyncio.run(scenario())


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
        admission = _Capture(
            _planning("capture-admit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=12),
            (0.0, 0.0, 0.0),
        )
        post = _Capture(
            _planning("capture-post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=13),
            (0.8, 0.0, 0.0),
        )
        client = _NavigationClient(
            [direct_source, direct_post, live, post],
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
                "task": serial_task(
                    [
                        {
                            "name": "settle-base",
                            "type": "move_to_joint_state",
                            "robot": "mobile_robot",
                            "motions": {
                                "move": {
                                    "kind": "joints",
                                    "robot": "robot",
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
                    ]
                )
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
            ("mobile_robot", "mobile_base", False, 30.0),
        ]
        assert [item.capture_id for item in plugin.world_capture_evidence] == [
            "capture-direct",
            "capture-live",
        ]
        assert all(capture.closed for capture in (direct_source, direct_post, live, admission, post))
        await plugin.close()

    asyncio.run(scenario())


def test_authority_freshness_rejection_retries_new_handoff_without_replanning(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    async def scenario() -> None:
        c0 = _Capture(_planning("capture-c0", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10), (0.0, 0.0, 0.0))
        c2_stale = _Capture(
            _planning("capture-c2-stale", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=12),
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
            [c0, post],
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
        assert all(capture.closed for capture in (c0, c2_stale, c2_fresh, post))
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
            [planned],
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

        failures = [payload for topic, payload in events.events if topic == "mission.navigation.control.failed"]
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
        assert all(capture.closed for capture in (planned, admitted))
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
        admitted = _Capture(
            _planning("capture-no-observation-admit", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=22),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned],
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

        failure = next(payload for topic, payload in events.events if topic == "mission.navigation.control.failed")
        assert failure["observation_status"] == "unavailable"
        assert failure["observation_error_type"] == "RuntimeError"
        assert failure["observation_error"] == "terminal observation transport failed"
        assert "observed_positions" not in failure
        assert client.observe_calls == 1
        assert all(capture.closed for capture in (planned, admitted))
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
        admission_source = _Capture(
            _planning(
                "capture-branch-admit",
                (0.0, 0.0, source_yaw),
                collision_aware=True,
                sim_tick=16,
            ),
            (0.0, 0.0, source_yaw),
        )
        post = _Capture(
            _planning("capture-branch-post", (0.8, 0.0, 2.0 * math.pi), collision_aware=False, sim_tick=17),
            (0.8, 0.0, 2.0 * math.pi),
        )
        client = _NavigationClient(
            [planned_source, post],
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
        assert submitted[0] == pytest.approx((0.0, 0.0, source_yaw), abs=1e-12)
        assert submitted[-1][2] == pytest.approx(2.0 * math.pi)
        assert all(abs(right[2] - left[2]) < math.pi for left, right in pairwise(submitted))
        assert solver.validation_requests == []
        assert all(capture.closed for capture in (planned_source, admission_source))
        assert post.closed is True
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
        validated_source = _Capture(
            _planning("capture-timeout-validated", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=38),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source],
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
        # Keep this test focused on the control deadline, with an admissible
        # short trajectory under explicit test-only constraints.
        for joint in config["trajectory_limits"]["navigation"]["joints"].values():
            joint.update(max_velocity=20.0, max_acceleration=1000.0, max_jerk=100000.0)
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
        assert all(capture.closed for capture in (planned_source, validated_source))
        assert len(builder.calls) == 1
        assert builder.revalidation_calls == []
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
        validated_source = _Capture(
            _planning("capture-repeat-cancel-c2", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=52),
            (0.0, 0.0, 0.0),
        )
        client = _NavigationClient(
            [planned_source],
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
        assert planned_source.closed is False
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
        assert planned_source.closed is False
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
        assert all(capture.closed for capture in (planned_source, validated_source))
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


@pytest.mark.parametrize("stage", ["debug", "trajectory"])
def test_navigation_preseal_cancellation_drains_thread_before_solver_close(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    stage: str,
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
                assert release_debug.wait(timeout=2.0)
                return SimpleNamespace()
            finally:
                debug_exited.set()

        parameterize = navigation_timing.parameterize_se2

        def blocking_trajectory(request):
            loop.call_soon_threadsafe(entered_debug.set)
            try:
                assert release_debug.wait(timeout=2.0)
                return parameterize(request)
            finally:
                debug_exited.set()

        builder = _WorldBuilder()
        solver = _DebugAwareSolver(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        if stage == "debug":
            monkeypatch.setattr(mission_module, "write_navigation_debug_png", blocking_debug)
        else:
            monkeypatch.setattr(navigation_timing, "parameterize_se2", blocking_trajectory)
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
        failed_debug = [payload for topic, payload in events.events if topic == "mission.navigation.debug.attempt"]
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


@pytest.mark.parametrize("change", ["none", "translation", "heading", "dependencies", "freshness"])
def test_navigation_preserves_solver_path_and_seals_original_capture(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    change: str,
) -> None:
    async def scenario() -> None:
        def capture(name, position=(0.0, 0.0, 0.0), tick=10):
            return _Capture(_planning(name, position, collision_aware=True, sim_tick=tick), position)

        original = capture("original")
        moved_position = (0.01, 0.0, 0.0) if change == "translation" else (0.0, 0.0, 0.01)
        changed = capture("changed", moved_position, 1000)
        replans = change in {"translation", "heading", "dependencies"}
        retry_plan = capture("retry-plan", moved_position if change != "dependencies" else (0.0, 0.0, 0.0), 1001)
        final = capture(
            "final",
            retry_plan.view.target("mobile_robot", "mobile_base").positions if replans else (0.0, 0.0, 0.0),
            1002,
        )
        post = _Capture(_planning("post", (0.8, 0.0, 0.0), collision_aware=False, sim_tick=1003), (0.8, 0.0, 0.0))
        outcomes = [final]
        if change in {"translation", "heading"}:
            outcomes = [changed, final]
        elif change == "dependencies":
            outcomes = [PlanningCaptureError("CAPTURE_STALE", "obstacle changed"), final]
        elif change == "freshness":
            outcomes = [capture("expired-seal", tick=1000), final]
        client = _NavigationClient(
            [original, *([retry_plan] if replans else []), post],
            [*([PluginControlStatus.CAPTURE_STALE] if change == "freshness" else []), PluginControlStatus.SUCCEEDED],
            strict_revalidation_captures=outcomes,
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        sealed_sources = []
        trajectory_requests = []
        parameterize = navigation_timing.parameterize_se2

        def record_trajectory(request):
            result = parameterize(request)
            trajectory_requests.append(request)
            return result

        monkeypatch.setattr(navigation_timing, "parameterize_se2", record_trajectory)
        revalidate = _PublicCaptureLease.revalidate

        async def inspect_seal(lease, **kwargs):
            assert not lease._capture.closed
            assert len(solver.requests) >= 1
            assert len(trajectory_requests) == len(solver.requests)
            sealed_sources.append(lease.view.capture_id)
            return await revalidate(lease, **kwargs)

        monkeypatch.setattr(_PublicCaptureLease, "revalidate", inspect_seal)
        events = _Events()
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                _RUN_ID,
                _PLAN_DIGEST,
                binding,
                _services(_NavigationScenario(), events, _Lifecycle()),
            ),
        )
        assert len(solver.requests) == (2 if replans else 1)
        assert len(trajectory_requests) == len(solver.requests)
        assert sealed_sources == (
            ["original", "retry-plan"]
            if replans
            else ["original", "original"]
            if change == "freshness"
            else ["original"]
        )
        assert solver.validation_requests == []
        assert builder.revalidation_calls == []
        assert len(client.submitted_paths) == 1
        request = solver.requests[-1][1]
        assert client.submitted_paths[0][0] == pytest.approx((request.start.x, request.start.y, request.start.yaw))
        assert client.submitted_paths[0][-1] == pytest.approx((request.goal.x, request.goal.y, request.goal.yaw))
        assert len(client.submitted_paths[0]) > len(_path(request).poses)
        rate = _NavigationTargets().descriptors[0].max_command_rate_hz
        assert all(b - a == pytest.approx(1.0 / rate) for a, b in pairwise(client.timelines[-1]))
        hold_count = math.ceil(0.1 * rate)
        assert all(point == client.submitted_paths[0][-1] for point in client.submitted_paths[0][-hold_count - 1:])
        assert original.closed and final.closed and post.closed
        if replans:
            assert retry_plan.closed
        planned_events = [payload for topic, payload in events.events if topic == "mission.navigation.planned"]
        assert len(planned_events) == 1
        assert planned_events[0]["trajectory_compute_ms"] > 0
        assert planned_events[0]["trajectory_backend"] == "ruckig-scalar-se2/2"
        assert planned_events[0]["trajectory_sample_count"] == len(client.submitted_paths[0])
        assert planned_events[0]["capture_id"] == ("retry-plan" if replans else "original")
        assert all(
            payload["focused_revalidation_ms"] == 0
            for topic, payload in events.events
            if topic == "mission.navigation.revalidated" and payload.get("focused_revalidation_ms") is not None
        )
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("code", ["CAPTURE_RESET", "CAPTURE_REVOKED", "CAPTURE_STALE"])
def test_navigation_dependency_failure_is_bounded_and_closes_original_leases(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    code: str,
) -> None:
    async def scenario() -> None:
        count = mission_module._CAPTURE_STALE_RETRY_LIMIT + 1 if code == "CAPTURE_STALE" else 1
        captures = [
            _Capture(_planning(f"plan-{i}", (0.0, 0.0, 0.0), collision_aware=True, sim_tick=10 + i), (0.0, 0.0, 0.0))
            for i in range(count)
        ]
        client = _NavigationClient(
            list(captures), [], strict_revalidation_captures=[PlanningCaptureError(code, "changed")] * count
        )
        builder = _WorldBuilder()
        solver = _SolverSession(_path)
        _install_runtime(monkeypatch, builder=builder, solver=solver, client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        binding = _binding(config=_config())
        plugin = plugin_factory().create(binding)
        with pytest.raises(
            (PluginContractError, BlueprintExecutionError), match=r"dependencies remained stale|strict handoff failed"
        ):
            await _run(
                plugin,
                PluginRuntimeContext(
                    _RUN_ID,
                    _PLAN_DIGEST,
                    binding,
                    _services(_NavigationScenario(), _Events(), _Lifecycle()),
                ),
            )
        assert all(capture.closed for capture in captures)
        assert len(solver.requests) == count
        assert client.paths == []
        assert solver.validation_requests == []
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("x", "yaw", "accepted"),
    [
        (0.0, 0.0, True),
        (6e-6, 0.0, True),  # measured stationary PhysX hold residual
        (1e-4, 0.0, True),
        (1.01e-4, 0.0, False),
        (0.0, 0.99e-4, True),
        (0.0, 1.01e-4, False),
        (0.0, 2 * math.pi, True),
    ],
)
def test_navigation_start_gate_preserves_path_and_checks_wrapped_pose(
    monkeypatch: pytest.MonkeyPatch,
    x: float,
    yaw: float,
    accepted: bool,
) -> None:
    monkeypatch.setattr(
        mission_module.MissionPlugin,
        "_navigation_joint_positions_for_pose",
        staticmethod(lambda target, x, y, yaw: (x, y, yaw)),
    )
    path = _path(
        SimpleNamespace(
            start=NavigationPose2D(_WORLD_FRAME, 0.0, 0.0, 0.0),
            goal=NavigationPose2D(_WORLD_FRAME, 0.8, 0.0, 0.0),
            robot_revision=1,
            goal_revision=1,
        )
    )
    if not accepted:
        with pytest.raises(mission_module._NavigationReplanRequired, match="position or heading moved"):
            mission_module.MissionPlugin._navigation_submission_paths(None, path, (x, 0.0, yaw), WorldSE2(x, 0.0, yaw))
        return
    geometry, commands = mission_module.MissionPlugin._navigation_submission_paths(
        None,
        path,
        (x, 0.0, yaw),
        WorldSE2(x, 0.0, yaw),
    )
    assert geometry is path
    assert commands[0][0] == 0.0
    assert commands[0][2] == pytest.approx(2 * math.pi if yaw > math.pi else 0.0, abs=1e-12)


@pytest.mark.parametrize("yaw,accepted", [(2 * math.pi, True), (2 * math.pi + 0.1, False), (-7.0, False)])
def test_navigation_checks_physical_yaw_winding_before_submission(yaw, accepted):
    view = _planning("physical-bounds", (0., 0., 0.), collision_aware=True, sim_tick=1)
    view.scene_catalog.articulations[0].joints[2].lower = -2 * math.pi
    view.scene_catalog.articulations[0].joints[2].upper = 2 * math.pi
    target = SimpleNamespace(entity_id=_ROBOT_ENTITY_ID, joint_ids=("base_x", "base_y", "base_yaw"),
                             position_units=("m", "m", "rad"))
    if accepted:
        mission_module.MissionPlugin._validate_navigation_physical_bounds(view, target, ((0., 0., yaw),))
    else:
        with pytest.raises(PluginContractError, match="exceeds captured physical bounds"):
            mission_module.MissionPlugin._validate_navigation_physical_bounds(view, target, ((0., 0., yaw),))


@pytest.mark.parametrize("offset,accepted", [(0.0015, True), (0.003, False)])
def test_navigation_settle_timeout_opt_in_still_requires_measured_position(
    monkeypatch, tmp_path, offset, accepted,
):
    async def scenario():
        planned = _Capture(_planning("plan", (0., 0., 0.), collision_aware=True, sim_tick=10), (0., 0., 0.))
        admitted = _Capture(_planning("admit", (0., 0., 0.), collision_aware=True, sim_tick=12), (0., 0., 0.))
        measured = (0.8 + offset, 0., 0.)
        post = _Capture(_planning("post", measured, collision_aware=False, sim_tick=150), measured)
        client = _NavigationClient([planned, post], [PluginControlStatus.CONTROL_FAILED],
                                   strict_revalidation_captures=[admitted])
        _install_runtime(monkeypatch, builder=_WorldBuilder(), solver=_SolverSession(_path), client=client)
        monkeypatch.setattr(mission_module.tempfile, "gettempdir", lambda: str(tmp_path))
        config = _config()
        config["world_capture"] = {"enabled": True, "geometry": False}
        config["postprocess"] = {"accept_controller_settle_timeout": True, "position_tolerance_m": 0.002}
        binding = _binding(config=config)
        plugin = plugin_factory().create(binding)
        events = _Events()
        context = PluginRuntimeContext(_RUN_ID, _PLAN_DIGEST, binding,
                                       _services(_NavigationScenario(), events, _Lifecycle()))
        if accepted:
            await _run(plugin, context)
            assert any(topic == "mission.completed" for topic, _ in events.events)
            verified = next(payload for topic, payload in events.events if topic == "mission.motion.postprocessed")
            assert verified["maximum_position_error"] == pytest.approx(offset)
        else:
            with pytest.raises((PluginContractError, BlueprintExecutionError), match="exceeds tolerance"):
                await _run(plugin, context)
            assert not any(topic == "mission.completed" for topic, _ in events.events)
        assert len(client.paths) == 1
        assert all(capture.closed for capture in (planned, admitted, post))
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize('raw,world', [(6., -.283185307179586), (-6., .283185307179586), (0., 1.)])
def test_navigation_maps_physical_yaw_limits_to_request_branch(raw, world):
    view = _planning('yaw-bounds', (0., 0., raw), collision_aware=True, sim_tick=1)
    joint = view.scene_catalog.articulations[0].joints[2]
    joint.lower, joint.upper = -2 * math.pi, 2 * math.pi
    target = SimpleNamespace(entity_id=_ROBOT_ENTITY_ID, joint_ids=('base_x', 'base_y', 'base_yaw'),
                             position_units=('m', 'm', 'rad'))
    bounds = mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), world)
    assert bounds == pytest.approx((-2*math.pi + world - raw, 2*math.pi + world - raw))
    joint.lower = None
    assert mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), world)[0] == -math.inf
    joint.upper = None
    assert mission_module.MissionPlugin._navigation_yaw_bounds(view, target, (0., 0., raw), world) is None
