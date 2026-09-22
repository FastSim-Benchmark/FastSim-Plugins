from __future__ import annotations

import asyncio
import hashlib
import json
import time
import tracemalloc
from types import SimpleNamespace

import pytest
from fastsim.control import ChunkStatus, ControlObservationRef
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim.plugins.easy import PluginControlStatus
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.graphs import serial_task
from fastsim_plugin_mission_test_support.scene import JointScene
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError
from tests.plugin.test_fastsim_contract import (
    _action,
    _binding,
    _Control,
    _Events,
    _ExecutionSession,
    _Lifecycle,
    _Scenario,
    _Targets,
)


def _pose(x: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(
        frame_id="frame.world",
        xyz_m=(x, 0.0, 0.0),
        quat_xyzw=(0.0, 0.0, 0.0, 1.0),
    )


def _planning(
    capture_id: str,
    positions: tuple[float, float],
    *,
    geometry: bool,
    world_revision: int = 1,
    transform_revision: int = 1,
    geometry_revision: int | None = None,
    geometry_transform_count: int | None = None,
    resources: tuple[object, ...] = (),
) -> SimpleNamespace:
    static_geometry_revision = world_revision if geometry_revision is None else geometry_revision
    scene = SimpleNamespace(
        sequence=world_revision,
        world_revision=world_revision,
        catalog_revision=1,
        attachment_revision=1,
        entity_states=(SimpleNamespace(entity_id="robots.arm", pose=_pose()),),
        link_states=(SimpleNamespace(link_id="links.arm.tool", pose=_pose(float(world_revision))),),
        articulation_states=(
            SimpleNamespace(
                entity_id="robots.arm",
                joint_ids=("joint1", "joint2"),
                positions=positions,
                velocities=(0.0, 0.0),
            ),
        ),
        attachments=(),
    )
    geometry_catalog = (
        SimpleNamespace(
            run_id="run-mission",
            plan_digest="a" * 64,
            generation=1,
            world_revision=world_revision,
            catalog_revision=1,
            geometry_revision=static_geometry_revision,
            content_sha256=hashlib.sha256(f"catalog-{static_geometry_revision}".encode()).hexdigest(),
            entries=tuple(SimpleNamespace(geometry_id=ref.geometry_id, entity_id="objects.test") for ref in resources),
        )
        if geometry
        else None
    )
    geometry_transforms = (
        SimpleNamespace(
            transform_revision=transform_revision,
            transforms=tuple(
                SimpleNamespace(
                    geometry_id=(resources[index].geometry_id if index < len(resources) else f"geometry.{index:06d}"),
                    world_pose=_pose(float(world_revision) + index * 0.001),
                )
                for index in range(1 if geometry_transform_count is None else geometry_transform_count)
            ),
        )
        if geometry
        else None
    )
    return SimpleNamespace(
        profile="collision-aware" if geometry else "static",
        capture_id=capture_id,
        generation=1,
        publication=SimpleNamespace(sim_tick=world_revision),
        scene_state=scene,
        scene_catalog=JointScene(_Targets().descriptors).catalog(),
        frame_transforms=(
            SimpleNamespace(
                target_frame="frame.world",
                source_frame="frame.tool",
                target_T_source=_pose(float(world_revision)),
            ),
        ),
        geometry_catalog=geometry_catalog,
        geometry_transforms=geometry_transforms,
        geometry_resources=resources,
    )


class _CaptureView:
    def __init__(self, planning: SimpleNamespace, positions: tuple[float, float]) -> None:
        self.planning = planning
        self._target = SimpleNamespace(
            actor="arm",
            entity_id="robots.arm",
            group="arm",
            joint_ids=("joint1", "joint2"),
            positions=positions,
            velocities=(0.0, 0.0),
            position_units=("rad", "rad"),
        )

    def target(self, actor: str, group: str) -> SimpleNamespace:
        assert (actor, group) == ("arm", "arm")
        return self._target


class _Capture:
    def __init__(
        self,
        planning: SimpleNamespace,
        positions: tuple[float, float],
        *,
        resources: dict[str, object] | None = None,
    ) -> None:
        self.view = _CaptureView(planning, positions)
        self.closed = False
        self.resources = resources or {}
        self.resolve_calls: list[str] = []

    async def resolve(self, ref, *, timeout=None):
        assert timeout == 30.0
        assert self.closed is False, "a closed capture lease cannot resolve geometry"
        self.resolve_calls.append(ref.geometry_id)
        return self.resources[ref.geometry_id]

    async def close(self) -> None:
        self.closed = True


class _LazyCapture(_Capture):
    def __init__(self, planning: SimpleNamespace, positions: tuple[float, float]) -> None:
        super().__init__(planning, positions)
        self.resolved_resources: list[_Resource] = []

    async def resolve(self, ref, *, timeout=None):
        assert timeout == 30.0
        assert self.closed is False, "a closed capture lease cannot resolve geometry"
        self.resolve_calls.append(ref.geometry_id)
        resource = _Resource(ref.geometry_id.encode(), ref)
        self.resolved_resources.append(resource)
        return resource


class _ControlClient:
    def __init__(self, owner: _Client) -> None:
        self.owner = owner

    async def joints(
        self,
        path,
        *,
        source,
        dt,
        motion_contract,
        expected_motion_entities=(),
        wait_until_settled=False,
        timeout=None,
    ):
        assert motion_contract == "physical-joints"
        index = len(self.owner.paths) + 1
        self.owner.events.append(f"control-{index}-start")
        self.owner.paths.append(tuple(tuple(row) for row in path))
        self.owner.control_arguments.append((dt, tuple(expected_motion_entities), wait_until_settled, timeout))
        await asyncio.sleep(0)
        source.closed = True
        self.owner.events.append(f"control-{index}-terminal")
        status = self.owner.statuses.pop(0)
        planning = source.view.planning
        final_observation = ControlObservationRef(
            run_id="run-mission",
            generation=planning.generation,
            sim_tick=planning.publication.sim_tick,
            sim_time_s=float(planning.publication.sim_tick) * 0.01,
            sequence=planning.publication.sim_tick,
            captured_monotonic_ns=planning.publication.sim_tick,
            schema_version="fastsim.observation/1",
        )
        if status is PluginControlStatus.SUCCEEDED:
            final_positions = (
                tuple(path[-1]) if self.owner.post_positions is None else self.owner.post_positions
            )
            post_tick = planning.publication.sim_tick + 1
            self.owner._captures.insert(
                0,
                _Capture(
                    _planning(f"post-{index}", final_positions, geometry=False, world_revision=post_tick),
                    final_positions,
                ),
            )
        return SimpleNamespace(
            ok=status is PluginControlStatus.SUCCEEDED,
            status=status,
            chunk_id=f"control-{index}",
            message="control succeeded" if status is PluginControlStatus.SUCCEEDED else "capture reset",
            raw=SimpleNamespace(
                terminal=SimpleNamespace(
                    status=ChunkStatus.SUCCEEDED,
                    reason_code="control.controller_converged",
                    final_observation=final_observation,
                    diagnostics={},
                )
            ),
        )


class _Client:
    def __init__(
        self,
        captures: list[_Capture],
        *,
        statuses: list[PluginControlStatus] | None = None,
        post_positions: tuple[float, float] | None = None,
    ) -> None:
        self._captures = captures
        self.statuses = statuses or [PluginControlStatus.SUCCEEDED] * len(captures)
        self.post_positions = post_positions
        self.capture_arguments: list[tuple[str, str, bool, float]] = []
        self.paths: list[tuple[tuple[float, ...], ...]] = []
        self.control_arguments: list[tuple[float, tuple[str, ...], bool, float]] = []
        self.events: list[str] = []
        self.control = _ControlClient(self)
        self.closed = False

    async def capture(self, actor, group, *, geometry=None, timeout=None):
        index = len(self.capture_arguments) + 1
        self.events.append(f"capture-{index}")
        self.capture_arguments.append((actor, group, geometry, timeout))
        return self._captures.pop(0)

    async def close(self) -> None:
        self.closed = True


class _ResourceDescriptor:
    def __init__(self, payload: bytes, ref: SimpleNamespace) -> None:
        self.run_id = "run-mission"
        self.plan_digest = "a" * 64
        self.generation = 1
        self.catalog_content_sha256 = hashlib.sha256(f"catalog-{ref.geometry_revision}".encode()).hexdigest()
        self.resource_id = ref.resource_ref_id
        self.geometry_id = ref.geometry_id
        self.representation = ref.representation
        self.format = ref.content_profile
        self.sha256 = ref.sha256
        self.catalog_revision = ref.catalog_revision
        self.geometry_revision = ref.geometry_revision
        self.byte_size = len(payload)

    def read_span(self, offset: int) -> tuple[int, int]:
        return offset, min(3, self.byte_size - offset)


class _Resource:
    def __init__(self, payload: bytes, ref: SimpleNamespace) -> None:
        self.payload = payload
        self.descriptor = _ResourceDescriptor(payload, ref)
        self.reads: list[tuple[int, int]] = []
        self.closed = False

    def read(self, offset: int, length: int) -> bytes:
        self.reads.append((offset, length))
        return self.payload[offset : offset + length]

    def close(self) -> None:
        self.closed = True


def _config(*, geometry: bool) -> dict[str, object]:
    return {
        "motion_duration_s": 0.1,
        "motion_timeout_s": 30.0,
        "solvers": {},
        "world_capture": {"enabled": True, "geometry": geometry},
    }


def test_geometry_resource_sampling_is_bounded_deterministic_and_group_covering() -> None:
    specifications = (
        *(("environment", "convex_mesh") for _ in range(10)),
        *(("environment", "triangle_mesh") for _ in range(10)),
        *(("articulations.door", "convex_mesh") for _ in range(3)),
        *(("robots.g2", "convex_mesh") for _ in range(2)),
    )
    refs = tuple(
        SimpleNamespace(
            resource_ref_id=f"resource.{index:03d}",
            geometry_id=f"geometry.{index:03d}",
            representation=SimpleNamespace(value=representation),
        )
        for index, (_, representation) in enumerate(specifications)
    )
    entries = tuple(
        SimpleNamespace(geometry_id=ref.geometry_id, entity_id=entity_id)
        for ref, (entity_id, _) in zip(refs, specifications, strict=True)
    )
    catalog = SimpleNamespace(entries=entries)

    first = mission_module._sample_geometry_resource_refs(catalog, refs)
    second = mission_module._sample_geometry_resource_refs(catalog, tuple(reversed(refs)))
    owner_by_geometry = {entry.geometry_id: entry.entity_id for entry in entries}
    covered = {(owner_by_geometry[ref.geometry_id], ref.representation.value) for ref in first}

    assert len(first) == 8
    assert tuple(ref.geometry_id for ref in second) == tuple(ref.geometry_id for ref in first)
    assert covered == set(specifications)


def test_geometry_sample_identity_covers_full_reference_sequence_and_generation() -> None:
    payload = b"identity"

    def ref(resource_id: str, geometry_id: str) -> SimpleNamespace:
        return SimpleNamespace(
            resource_ref_id=resource_id,
            geometry_id=geometry_id,
            representation=SimpleNamespace(value="triangle_mesh"),
            content_profile=SimpleNamespace(value="mesh_raw_le_v1"),
            sha256=hashlib.sha256(payload + geometry_id.encode()).hexdigest(),
            catalog_revision=1,
            geometry_revision=7,
        )

    refs = (ref("resource.a", "geometry.a"), ref("resource.b", "geometry.b"))
    catalog = SimpleNamespace(
        run_id="run-mission",
        plan_digest="a" * 64,
        generation=1,
        catalog_revision=1,
        geometry_revision=7,
        content_sha256="b" * 64,
    )
    first = mission_module._geometry_sample_identity(catalog, refs)

    assert mission_module._geometry_sample_identity(catalog, refs) == first
    assert mission_module._geometry_sample_identity(catalog, tuple(reversed(refs))) != first
    changed = (refs[0], ref("resource.changed", "geometry.b"))
    assert mission_module._geometry_sample_identity(catalog, changed) != first
    next_generation = SimpleNamespace(**{**vars(catalog), "generation": 2})
    assert mission_module._geometry_sample_identity(next_generation, refs) != first


def test_streaming_evidence_digests_are_byte_identical_to_canonical_json() -> None:
    planning = _planning("capture-digest", (0.1, 0.2), geometry=True, world_revision=7, transform_revision=9)
    scene = planning.scene_state
    scene_payload = {
        "entities": tuple((item.entity_id, mission_module._pose_value(item.pose)) for item in scene.entity_states),
        "links": tuple((item.link_id, mission_module._pose_value(item.pose)) for item in scene.link_states),
        "articulations": tuple(
            (item.entity_id, item.joint_ids, item.positions, item.velocities) for item in scene.articulation_states
        ),
        "attachments": tuple(item.attachment_id for item in scene.attachments),
    }
    frame_payload = tuple(
        (item.target_frame, item.source_frame, mission_module._pose_value(item.target_T_source))
        for item in planning.frame_transforms
    )
    geometry_payload = tuple(
        (item.geometry_id, mission_module._pose_value(item.world_pose))
        for item in planning.geometry_transforms.transforms
    )

    def legacy(value: object) -> str:
        payload = json.dumps(value, ensure_ascii=True, separators=(",", ":"), sort_keys=True).encode()
        return hashlib.sha256(payload).hexdigest()

    assert mission_module._sha256_json({"unicode": "场景", "values": (1.0, -0.0, None)}) == legacy(
        {"unicode": "场景", "values": (1.0, -0.0, None)}
    )
    assert mission_module._scene_state_sha256(scene) == legacy(scene_payload)
    assert mission_module._frame_transforms_sha256(planning.frame_transforms) == legacy(frame_payload)
    assert mission_module._geometry_transforms_sha256(planning.geometry_transforms.transforms) == legacy(
        geometry_payload
    )
    boundary_transforms = tuple(
        SimpleNamespace(geometry_id=f"geometry.{index:04d}", world_pose=_pose(index * 0.001)) for index in range(2_049)
    )
    boundary_payload = tuple(
        (item.geometry_id, mission_module._pose_value(item.world_pose)) for item in boundary_transforms
    )
    assert mission_module._geometry_transforms_sha256(boundary_transforms) == legacy(boundary_payload)


def test_scene_entity_index_retains_unique_entities_and_marks_duplicates() -> None:
    scene = freeze(
        {
            "robots": {"first": {"id": "robots.g2"}},
            "objects": {
                "duplicate": {"id": "robots.g2"},
                "door": {"id": "articulations.door"},
            },
        }
    )

    indexed = mission_module.MissionPlugin._index_scene_entities(scene)

    assert indexed["robots.g2"] is None
    assert indexed["articulations.door"] == freeze({"id": "articulations.door"})


def _services(
    scenario: _Scenario,
    run_id: str,
    plan_digest: str,
    *,
    events: _Events | None = None,
    lifecycle: _Lifecycle | None = None,
) -> PluginServices:
    del run_id, plan_digest
    return PluginServices(
        {
            "scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario,
            "run.info": RunClock(scenario),
            "control.targets": _Targets(),
            "control": _Control(_ExecutionSession()),
            "event.publish": _Events() if events is None else events,
            "run.lifecycle": _Lifecycle() if lifecycle is None else lifecycle,
        }
    )


async def _run(plugin, context: PluginRuntimeContext) -> None:
    await plugin.prepare(context)
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=10.0)


def test_world_capture_uses_live_joint_state_and_skips_direct_control_session(monkeypatch) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario(run_id, plan_digest)
        action = _action()
        action["motions"]["close"]["joints"] = {"joint1": 0.2}
        locked._values[next(section for section in locked._values if section.value == "behavior")] = freeze(
            {"task": serial_task([action])}
        )
        capture = _Capture(_planning("capture-live", (0.8, 0.9), geometry=False), (0.8, 0.9))
        client = _Client([capture])
        events = _Events()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(locked, run_id, plan_digest, events=events),
            ),
        )

        assert client.capture_arguments == [
            ("arm", "arm", False, 30.0),
            ("arm", "arm", False, 30.0),
        ]
        assert client.paths == [((0.8, 0.9), (0.2, 0.9))]
        assert client.control_arguments == [(0.1, ("robots.arm",), True, 30.0)]
        assert plugin.world_capture_evidence[0].live_joint_positions == (0.8, 0.9)
        assert plugin.summary is not None
        assert plugin.summary.world_capture_count == 1
        assert [topic for topic, _ in events.events if not topic.startswith("mission.blueprint")] == [
            "mission.started",
            "mission.action.started",
            "mission.motion.started",
            "mission.motion.time_parameterized",
            "mission.capture.completed",
            "mission.motion.postprocess.started",
            "mission.motion.postprocessed",
            "mission.motion.completed",
            "mission.action.completed",
            "mission.completed",
        ]
        assert (
            next(payload for topic, payload in events.events if topic == "mission.capture.completed")["capture_id"]
            == "capture-live"
        )
        assert (
            next(payload for topic, payload in events.events if topic == "mission.motion.postprocessed")[
                "verification_mode"
            ]
            == "captured_state"
        )
        assert (
            next(payload for topic, payload in events.events if topic == "mission.motion.completed")["terminal_status"]
            == "succeeded"
        )
        await plugin.close()

    asyncio.run(scenario())


def test_postprocess_capture_rejects_a_target_outside_position_tolerance(monkeypatch) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        capture = _Capture(_planning("capture-live", (0.4, 0.5), geometry=False), (0.4, 0.5))
        client = _Client([capture], post_positions=(0.2, 0.0))
        events = _Events()
        lifecycle = _Lifecycle()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(
                    _Scenario(run_id, plan_digest),
                    run_id,
                    plan_digest,
                    events=events,
                    lifecycle=lifecycle,
                ),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises((PluginContractError, BlueprintExecutionError), match="exceeds tolerance"):
            await asyncio.wait_for(plugin._worker, timeout=1.0)

        topics = [topic for topic, _ in events.events]
        assert "mission.motion.postprocess.started" in topics
        assert "mission.motion.postprocessed" not in topics
        assert "mission.motion.completed" not in topics
        assert "mission.completed" not in topics
        assert topics[-1] == "mission.failed"
        assert len(lifecycle.requests) == 1
        completion = lifecycle.requests[0]
        assert (completion.outcome.value, completion.reason_code) == ("failed", "MISSION_FAILED")
        assert completion.summary["error_type"] == "BlueprintExecutionError"
        assert plugin.execution_state is mission_module.MissionExecutionState.FAILED
        await plugin.close()

    asyncio.run(scenario())


def test_capture_stale_once_recaptures_without_duplicate_evidence_or_events(monkeypatch) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        first = _Capture(_planning("capture-stale", (0.4, 0.5), geometry=False), (0.4, 0.5))
        second = _Capture(
            _planning("capture-fresh", (0.6, 0.7), geometry=False, world_revision=2),
            (0.6, 0.7),
        )
        client = _Client(
            [first, second],
            statuses=[PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED],
        )
        events = _Events()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(_Scenario(run_id, plan_digest), run_id, plan_digest, events=events),
            ),
        )

        assert client.capture_arguments == [
            ("arm", "arm", False, 30.0),
            ("arm", "arm", False, 30.0),
            ("arm", "arm", False, 30.0),
        ]
        assert client.paths == [
            ((0.4, 0.5), (0.0, 0.0)),
            ((0.6, 0.7), (0.0, 0.0)),
        ]
        assert first.closed is True
        assert second.closed is True
        assert [item.capture_id for item in plugin.world_capture_evidence] == ["capture-fresh"]
        assert plugin.summary is not None and plugin.summary.world_capture_count == 1
        assert [topic for topic, _ in events.events if not topic.startswith("mission.blueprint")] == [
            "mission.started",
            "mission.action.started",
            "mission.motion.started",
            "mission.motion.time_parameterized",
            "mission.motion.time_parameterized",
            "mission.capture.completed",
            "mission.motion.postprocess.started",
            "mission.motion.postprocessed",
            "mission.motion.completed",
            "mission.action.completed",
            "mission.completed",
        ]
        assert (
            next(payload for topic, payload in events.events if topic == "mission.capture.completed")["capture_id"]
            == "capture-fresh"
        )
        await plugin.close()

    asyncio.run(scenario())


def test_geometry_capture_stale_discards_draft_and_rereads_current_lease_sample(monkeypatch) -> None:
    async def scenario() -> None:
        payload = b"verified-before-control"
        ref = SimpleNamespace(
            resource_ref_id="resource.geometry.obstacle",
            geometry_id="geometry.obstacle",
            representation=SimpleNamespace(value="triangle_mesh"),
            content_profile=SimpleNamespace(value="mesh_raw_le_v1"),
            sha256=hashlib.sha256(payload).hexdigest(),
            catalog_revision=1,
            geometry_revision=7,
        )
        stale_resource = _Resource(payload, ref)
        fresh_resource = _Resource(payload, ref)
        stale = _Capture(
            _planning(
                "capture-geometry-stale",
                (0.4, 0.5),
                geometry=True,
                world_revision=7,
                transform_revision=9,
                geometry_revision=7,
                resources=(ref,),
            ),
            (0.4, 0.5),
            resources={ref.geometry_id: stale_resource},
        )
        fresh = _Capture(
            _planning(
                "capture-geometry-fresh",
                (0.6, 0.7),
                geometry=True,
                world_revision=8,
                transform_revision=10,
                geometry_revision=7,
                resources=(ref,),
            ),
            (0.6, 0.7),
            resources={ref.geometry_id: fresh_resource},
        )
        client = _Client(
            [stale, fresh],
            statuses=[PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED],
        )
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=True))
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(_Scenario(run_id, plan_digest), run_id, plan_digest),
            ),
        )

        assert len(client.capture_arguments) == 3
        assert stale.resolve_calls == ["geometry.obstacle"]
        assert fresh.resolve_calls == ["geometry.obstacle"]
        assert stale_resource.closed is True
        assert fresh_resource.closed is True
        assert [item.capture_id for item in plugin.world_capture_evidence] == ["capture-geometry-fresh"]
        await plugin.close()

    asyncio.run(scenario())


def test_capture_stale_retry_exhaustion_fails_without_capture_evidence_or_event(monkeypatch) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        attempt_count = mission_module._CAPTURE_STALE_RETRY_LIMIT + 1
        captures = [
            _Capture(_planning(f"capture-stale-{index}", (0.4, 0.5), geometry=False), (0.4, 0.5))
            for index in range(attempt_count)
        ]
        client = _Client(
            list(captures),
            statuses=[PluginControlStatus.CAPTURE_STALE] * attempt_count,
        )
        events = _Events()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(_Scenario(run_id, plan_digest), run_id, plan_digest, events=events),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises((PluginContractError, BlueprintExecutionError), match="CAPTURE_STALE"):
            await asyncio.wait_for(plugin._worker, timeout=1.0)

        assert len(client.capture_arguments) == attempt_count
        assert len(client.paths) == attempt_count
        assert all(capture.closed for capture in captures)
        assert plugin.world_capture_evidence == ()
        assert plugin.summary is None
        assert [topic for topic, _ in events.events if not topic.startswith("mission.blueprint")] == [
            "mission.started",
            "mission.action.started",
            "mission.motion.started",
            *(["mission.motion.time_parameterized"] * attempt_count),
            "mission.failed",
        ]
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "status",
    [
        PluginControlStatus.RESET_DURING_PLAN,
        PluginControlStatus.SERVICE_REVOKED,
        PluginControlStatus.CONTROL_FAILED,
        "CAPTURE_STALE",
    ],
)
def test_non_stale_control_errors_are_not_retried(monkeypatch, status) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        capture = _Capture(_planning("capture-error", (0.4, 0.5), geometry=False), (0.4, 0.5))
        client = _Client([capture], statuses=[status])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        plugin = plugin_factory().create(binding)
        await plugin.prepare(
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(_Scenario(run_id, plan_digest), run_id, plan_digest),
            )
        )
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises((PluginContractError, BlueprintExecutionError), match=str(status)):
            await asyncio.wait_for(plugin._worker, timeout=1.0)

        assert len(client.capture_arguments) == 1
        assert len(client.paths) == 1
        assert capture.closed is True
        await plugin.close()

    asyncio.run(scenario())


def test_world_capture_requires_the_public_planning_service() -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        plugin = plugin_factory().create(binding)
        with pytest.raises((PluginContractError, BlueprintExecutionError), match=r"public planning\.capture"):
            await plugin.prepare(
                PluginRuntimeContext(
                    run_id,
                    plan_digest,
                    binding,
                    _services(_Scenario(run_id, plan_digest), run_id, plan_digest),
                )
            )

    asyncio.run(scenario())


def test_collision_capture_reads_and_verifies_public_geometry_bytes(monkeypatch) -> None:
    async def scenario() -> None:
        payload = b"portable-mesh-bytes"
        representation = SimpleNamespace(value="triangle_mesh")
        profile = SimpleNamespace(value="mesh_raw_le_v1")
        ref = SimpleNamespace(
            resource_ref_id="resource.geometry.obstacle",
            geometry_id="geometry.obstacle",
            representation=representation,
            content_profile=profile,
            sha256=hashlib.sha256(payload).hexdigest(),
            catalog_revision=1,
            geometry_revision=7,
        )
        resource = _Resource(payload, ref)
        capture = _Capture(
            _planning(
                "capture-geometry-control",
                (0.4, 0.5),
                geometry=True,
                world_revision=7,
                transform_revision=9,
                resources=(ref,),
            ),
            (0.4, 0.5),
            resources={ref.geometry_id: resource},
        )
        client = _Client([capture])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=True))
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                _services(_Scenario(run_id, plan_digest), run_id, plan_digest),
            ),
        )

        evidence = plugin.world_capture_evidence[0]
        assert client.capture_arguments == [
            ("arm", "arm", True, 30.0),
            ("arm", "arm", False, 30.0),
        ]
        assert capture.resolve_calls == ["geometry.obstacle"]
        assert len(resource.reads) > 1
        assert resource.closed is True
        assert evidence.geometry_revision == 7
        assert evidence.geometry_transform_revision == 9
        assert evidence.geometry_resource_reference_count == 1
        assert evidence.resources[0].sha256 == hashlib.sha256(payload).hexdigest()
        assert plugin.summary is not None and plugin.summary.geometry_resource_count == 1
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    ("corruption", "message"),
    [
        ("descriptor", "differs from its public capture reference"),
        ("sha256", "failed SHA-256 verification"),
        ("zero-span", "invalid bounded read span"),
        ("short-read", "invalid bounded byte span"),
    ],
)
def test_geometry_resource_evidence_fails_closed_on_invalid_current_lease(
    corruption: str,
    message: str,
) -> None:
    async def scenario() -> None:
        expected_payload = b"verified-current-lease"
        ref = SimpleNamespace(
            resource_ref_id="resource.geometry.obstacle",
            geometry_id="geometry.obstacle",
            representation=SimpleNamespace(value="triangle_mesh"),
            content_profile=SimpleNamespace(value="mesh_raw_le_v1"),
            sha256=hashlib.sha256(expected_payload).hexdigest(),
            catalog_revision=1,
            geometry_revision=7,
        )
        payload = b"tampered-current-lease" if corruption == "sha256" else expected_payload
        resource = _Resource(payload, ref)
        if corruption == "descriptor":
            resource.descriptor.catalog_content_sha256 = "f" * 64
        elif corruption == "zero-span":
            resource.descriptor.read_span = lambda offset: (offset, 0)
        elif corruption == "short-read":
            resource.read = lambda _offset, _length: b""
        capture = _Capture(
            _planning(
                "capture-invalid-resource",
                (0.4, 0.5),
                geometry=True,
                geometry_revision=7,
                resources=(ref,),
            ),
            (0.4, 0.5),
            resources={ref.geometry_id: resource},
        )
        plugin = plugin_factory().create(_binding(config=_config(geometry=True)))

        with pytest.raises((PluginContractError, BlueprintExecutionError), match=message):
            await plugin._resolve_geometry_resource(capture, ref)

        assert capture.resolve_calls == [ref.geometry_id]
        assert resource.closed is True

    asyncio.run(scenario())


def test_world_capture_observes_moving_articulation_and_waits_for_each_terminal(monkeypatch) -> None:
    async def scenario() -> None:
        payload = b"cached-static-mesh"
        ref = SimpleNamespace(
            resource_ref_id="resource.geometry.obstacle",
            geometry_id="geometry.obstacle",
            representation=SimpleNamespace(value="triangle_mesh"),
            content_profile=SimpleNamespace(value="mesh_raw_le_v1"),
            sha256=hashlib.sha256(payload).hexdigest(),
            catalog_revision=1,
            geometry_revision=10,
        )
        first_resource = _Resource(payload, ref)
        second_resource = _Resource(payload, ref)
        first = _Capture(
            _planning(
                "capture-1",
                (0.4, 0.5),
                geometry=True,
                world_revision=10,
                transform_revision=20,
                geometry_revision=10,
                resources=(ref,),
            ),
            (0.4, 0.5),
            resources={ref.geometry_id: first_resource},
        )
        second = _Capture(
            _planning(
                "capture-2",
                (0.1, 0.2),
                geometry=True,
                world_revision=11,
                transform_revision=21,
                geometry_revision=10,
                resources=(ref,),
            ),
            (0.1, 0.2),
            resources={ref.geometry_id: second_resource},
        )
        client = _Client([first, second])
        sample_calls = 0
        original_sample = mission_module._sample_geometry_resource_refs

        def counting_sample(catalog, refs):
            nonlocal sample_calls
            sample_calls += 1
            return original_sample(catalog, refs)

        monkeypatch.setattr(mission_module, "_sample_geometry_resource_refs", counting_sample)
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=True))
        locked = _Scenario(run_id, plan_digest)
        action_1 = _action()
        action_1["name"] = "first"
        action_1["motions"]["close"]["joints"] = {"joint1": 0.3}
        action_2 = _action()
        action_2["name"] = "second"
        action_2["motions"]["close"]["joints"] = {"joint2": 0.7}
        locked._values[next(section for section in locked._values if section.value == "behavior")] = freeze(
            {"task": serial_task([action_1, action_2])}
        )
        plugin = plugin_factory().create(binding)
        await _run(
            plugin,
            PluginRuntimeContext(run_id, plan_digest, binding, _services(locked, run_id, plan_digest)),
        )

        assert client.events == [
            "capture-1",
            "control-1-start",
            "control-1-terminal",
            "capture-2",
            "capture-3",
            "control-2-start",
            "control-2-terminal",
            "capture-4",
        ]
        first_evidence, second_evidence = plugin.world_capture_evidence
        assert (first_evidence.world_revision, second_evidence.world_revision) == (10, 11)
        assert (first_evidence.geometry_transform_revision, second_evidence.geometry_transform_revision) == (20, 21)
        assert first_evidence.scene_state_sha256 != second_evidence.scene_state_sha256
        assert first_evidence.geometry_transforms_sha256 != second_evidence.geometry_transforms_sha256
        assert sample_calls == 1
        assert first.resolve_calls == ["geometry.obstacle"]
        assert second.resolve_calls == ["geometry.obstacle"]
        assert first_resource.closed is True
        assert second_resource.closed is True
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("geometry_count", [4_247, 40_000], ids=["scene005-scale", "contract-ceiling-scale"])
def test_large_fake_geometry_capture_scales_with_one_lease_and_bounded_memory(monkeypatch, geometry_count) -> None:
    async def scenario() -> None:
        representation = SimpleNamespace(value="triangle_mesh")
        profile = SimpleNamespace(value="mesh_raw_le_v1")
        refs = tuple(
            SimpleNamespace(
                resource_ref_id=f"resource.{index:06d}",
                geometry_id=f"geometry.{index:06d}",
                representation=representation,
                content_profile=profile,
                sha256=hashlib.sha256(f"geometry.{index:06d}".encode()).hexdigest(),
                catalog_revision=1,
                geometry_revision=1,
            )
            for index in range(geometry_count)
        )
        capture = _LazyCapture(
            _planning(
                f"capture-scale-{geometry_count}",
                (0.4, 0.5),
                geometry=True,
                geometry_revision=1,
                geometry_transform_count=geometry_count,
                resources=refs,
            ),
            (0.4, 0.5),
        )
        client = _Client([capture])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=True))
        plugin = plugin_factory().create(binding)
        tracemalloc.start()
        started = time.perf_counter()
        try:
            await _run(
                plugin,
                PluginRuntimeContext(
                    run_id,
                    plan_digest,
                    binding,
                    _services(_Scenario(run_id, plan_digest), run_id, plan_digest),
                ),
            )
            elapsed = time.perf_counter() - started
            _, peak_bytes = tracemalloc.get_traced_memory()
        finally:
            tracemalloc.stop()

        assert client.capture_arguments == [
            ("arm", "arm", True, 30.0),
            ("arm", "arm", False, 30.0),
        ]
        assert len(capture.resolve_calls) == 8
        assert all(resource.closed for resource in capture.resolved_resources)
        assert capture.closed is True
        assert plugin.summary is not None and plugin.summary.world_capture_count == 1
        evidence = plugin.world_capture_evidence[0]
        assert evidence.geometry_transform_count == geometry_count
        assert evidence.geometry_resource_reference_count == geometry_count
        assert evidence.geometry_transforms_sha256 is not None
        assert elapsed < 8.0
        assert peak_bytes < 48 * 1024 * 1024
        await plugin.close()

    asyncio.run(scenario())


def test_reset_during_revalidation_fails_closed_and_a_new_run_recaptures(monkeypatch) -> None:
    async def scenario() -> None:
        run_id = "run-mission"
        plan_digest = "a" * 64
        binding = _binding(config=_config(geometry=False))
        locked = _Scenario(run_id, plan_digest)

        stale_client = _Client(
            [_Capture(_planning("capture-stale", (0.4, 0.5), geometry=False), (0.4, 0.5))],
            statuses=[PluginControlStatus.RESET_DURING_PLAN],
        )
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: stale_client)
        stale_plugin = plugin_factory().create(binding)
        await stale_plugin.prepare(
            PluginRuntimeContext(run_id, plan_digest, binding, _services(locked, run_id, plan_digest))
        )
        await stale_plugin.start()
        assert stale_plugin._worker is not None
        with pytest.raises((PluginContractError, BlueprintExecutionError), match="RESET_DURING_PLAN"):
            await asyncio.wait_for(stale_plugin._worker, timeout=1.0)
        assert len(stale_client.paths) == 1
        assert stale_plugin.summary is None
        await stale_plugin.close()

        fresh_client = _Client([_Capture(_planning("capture-fresh", (0.0, 0.0), geometry=False), (0.0, 0.0))])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: fresh_client)
        fresh_plugin = plugin_factory().create(binding)
        await _run(
            fresh_plugin,
            PluginRuntimeContext(run_id, plan_digest, binding, _services(locked, run_id, plan_digest)),
        )
        assert fresh_client.capture_arguments == [
            ("arm", "arm", False, 30.0),
            ("arm", "arm", False, 30.0),
        ]
        assert fresh_plugin.summary is not None and fresh_plugin.summary.motion_count == 1
        await fresh_plugin.close()

    asyncio.run(scenario())


def test_geometry_capture_cannot_be_enabled_without_world_capture() -> None:
    with pytest.raises((PluginContractError, BlueprintExecutionError), match=r"requires world_capture\.enabled"):
        plugin_factory().create(
            _binding(
                config={
                    "motion_duration_s": 0.1,
                    "motion_timeout_s": 30.0,
                    "solvers": {},
                    "world_capture": {"enabled": False, "geometry": True},
                }
            )
        )


@pytest.mark.parametrize("duration_override", [None, .05, 3.0])
def test_effective_catalog_velocity_limits_stretch_captured_physical_motion(monkeypatch, duration_override):
    from dataclasses import replace

    async def scenario():
        planning = _planning("capture-speed-limit", (.4, .5), geometry=False)
        catalog = planning.scene_catalog
        planning.scene_catalog = replace(catalog, articulations=tuple(
            replace(item, joints=tuple(replace(joint, max_velocity=.25) for joint in item.joints))
            for item in catalog.articulations
        ))
        capture = _Capture(planning, (.4, .5))
        client = _Client([capture], statuses=[PluginControlStatus.SUCCEEDED])
        events = _Events()
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        binding = _binding(config=_config(geometry=False))
        plugin = plugin_factory().create(binding)
        submit = plugin._submit_captured_motion_bounded

        async def submit_with_duration(*args, **kwargs):
            return await submit(*args, **kwargs, physical_duration_s=duration_override)

        monkeypatch.setattr(plugin, "_submit_captured_motion_bounded", submit_with_duration)
        await _run(plugin, PluginRuntimeContext(
            "run-mission", "a" * 64, binding,
            _services(_Scenario("run-mission", "a" * 64), "run-mission", "a" * 64, events=events),
        ))
        requested = .1 if duration_override is None else duration_override
        assert client.control_arguments[0][0] == max(2.0, requested)
        timing = [payload for topic, payload in events.events if topic == "mission.motion.time_parameterized"]
        assert len(timing) == 1
        assert timing[0]["requested_duration_s"] == requested
        assert timing[0]["duration_s"] == max(2.0, requested)
        assert tuple(timing[0]["missing_velocity_limits"]) == ()
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("duration,profile", [(0., None), (-.1, None), (float("nan"), None),
                                             (float("inf"), None), (True, None), (.1, "planner")])
def test_physical_duration_override_rejects_invalid_or_profiled_motion(duration, profile):
    from fastsim_plugin_mission.task.motions import JointMotion, MotionKind

    plugin = object.__new__(mission_module.MissionPlugin)
    motion = JointMotion("release", MotionKind.JOINTS, "robot", {"grip": .001}, solver_profile=profile)
    with pytest.raises(PluginContractError, match="positive unprofiled joint motion"):
        asyncio.run(plugin._submit_captured_motion_bounded(
            None, target=None, motion=motion, ordinal=1, physical_duration_s=duration,
        ))


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
def test_captured_physical_timing_uses_public_clock_after_recapture(monkeypatch, policy):
    from dataclasses import replace

    async def scenario():
        starts = (.39, .40010050969655835)
        captures = []
        for index, start in enumerate(starts):
            planning = _planning(f"capture-grid-{index}", (start, start), geometry=False)
            planning.scene_catalog = replace(planning.scene_catalog, articulations=tuple(
                replace(item, joints=tuple(replace(joint, max_velocity=.25) for joint in item.joints))
                for item in planning.scene_catalog.articulations
            ))
            captures.append(_Capture(planning, (start, start)))
        client = _Client(captures, statuses=[PluginControlStatus.CAPTURE_STALE, PluginControlStatus.SUCCEEDED])
        monkeypatch.setattr(mission_module, "PluginClient", lambda _context: client)
        binding = _binding(config=_config(geometry=False))
        plugin = plugin_factory().create(binding)
        locked = _Scenario("run-mission", "a" * 64)
        events = _Events()
        services = _services(locked, "run-mission", "a" * 64, events=events)
        services = PluginServices({**{key: services.require(key) for key in services},
                                   "run.info": RunClock(locked, rate_policy=policy)})
        await _run(plugin, PluginRuntimeContext("run-mission", "a" * 64, binding, services))
        expected = 97 / 60 if policy == "exact" else starts[-1] / .25
        assert client.control_arguments[-1][0] == pytest.approx(expected)
        assert client.paths[-1][0] == (starts[-1], starts[-1])
        events = [payload for topic, payload in events.events if topic == "mission.motion.time_parameterized"]
        assert len(events) == 2
        assert events[-1]["velocity_limited_duration_s"] == pytest.approx(1.6004020387862334)
        assert events[-1]["scheduled_duration_s"] == pytest.approx(97 / 60)
        await plugin.close()

    asyncio.run(scenario())
