from __future__ import annotations

import asyncio
import hashlib
import threading
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import GeometryAttachmentRecord
from fastsim.api.scene import AttachmentState, Pose
from fastsim.api.scene_command import (
    SCENE_COMMAND_SERVICE_ID,
    SceneCommand,
    SceneCommandError,
    SceneCommandErrorCode,
    SceneCommandKind,
    SceneCommandResult,
    SceneCommandStatus,
)
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginContractError
from fastsim_plugin_mission_test_support.graphs import execute_action_recipes, serial_task
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission import PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.task.motions import (
    AttachmentOperation,
    MotionKind,
    PhysicalAttachmentMotion,
)
from fastsim_plugin_mission.task.result import Ok

ROOT = Path(__file__).resolve().parents[2]


def _binding() -> PluginBinding:
    manifest = ROOT / "src/fastsim_plugin_mission/catalog/mission.yaml"
    return PluginBinding(
        instance="mission",
        component=freeze(
            {
                "identity": PLUGIN_ID,
                "version": PLUGIN_VERSION,
                "variant": "pybullet",
                "manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(),
            }
        ),
        role="control_producer",
        requirements=freeze({}),
        bindings=freeze({"arm": "robots.arm"}),
        access=freeze({"control": {"arm": ["arm"]}, "observe": [], "services": []}),
        session=freeze({}),
        config=freeze({"motion_duration_s": 0.1, "motion_timeout_s": 1.0, "solvers": {}}),
    )


def _motion(
    operation: AttachmentOperation = AttachmentOperation.ATTACH,
    *,
    link: str | None = None,
) -> PhysicalAttachmentMotion:
    return PhysicalAttachmentMotion(
        name="change",
        kind=MotionKind.PHYSICAL_ATTACHMENT,
        robot="robot",
        operation=operation,
        object="cube",
        link="body" if operation is AttachmentOperation.ATTACH and link is None else link,
    )


class _Events:
    def __init__(self) -> None:
        self.events: list[tuple[str, dict[str, object]]] = []

    def publish(self, topic: str, payload=None):
        value = dict(payload or {})
        self.events.append((topic, value))
        return SimpleNamespace(topic=topic, payload=value)


class _SceneCommandGrant:
    service_id = SCENE_COMMAND_SERVICE_ID

    def __init__(self, status: SceneCommandStatus) -> None:
        self.status = status
        self.commands: list[tuple[SceneCommand, float | None]] = []
        self.result: SceneCommandResult | None = None

    def execute(self, command: SceneCommand, deadline_s: float | None = None) -> SceneCommandResult:
        self.commands.append((command, deadline_s))
        rejected = self.status is SceneCommandStatus.REJECTED
        self.result = SceneCommandResult(
            command_id=command.command_id,
            entity_id=command.entity_id,
            kind=command.kind,
            status=self.status,
            run_id="run-attachment",
            generation=3,
            scene_sequence=7,
            sim_tick=11,
            sim_time_s=0.11,
            error_code="backend.rejected" if rejected else None,
            message="backend refused attachment" if rejected else None,
            attachment_id=command.attachment_id,
        )
        return self.result


class _BlockingSceneCommandGrant(_SceneCommandGrant):
    def __init__(self, status: SceneCommandStatus = SceneCommandStatus.APPLIED) -> None:
        super().__init__(status)
        self.started = threading.Event()
        self.release = threading.Event()

    def execute(
        self,
        command: SceneCommand,
        deadline_s: float | None = None,
    ) -> SceneCommandResult:
        self.started.set()
        if not self.release.wait(timeout=5.0):
            raise AssertionError("test did not release the scene command")
        return super().execute(command, deadline_s)


class _MismatchedSceneCommandGrant(_SceneCommandGrant):
    def execute(
        self,
        command: SceneCommand,
        deadline_s: float | None = None,
    ) -> SceneCommandResult:
        result = super().execute(command, deadline_s)
        self.result = replace(result, run_id="wrong-run")
        return self.result


class _BlockingFailingSceneCommandGrant(_BlockingSceneCommandGrant):
    def execute(
        self,
        command: SceneCommand,
        deadline_s: float | None = None,
    ) -> SceneCommandResult:
        del deadline_s
        self.started.set()
        if not self.release.wait(timeout=5.0):
            raise AssertionError("test did not release the scene command")
        raise SceneCommandError(
            SceneCommandErrorCode.BACKEND_ERROR,
            "backend failed without canonical settlement",
            command_id=command.command_id,
            entity_id=command.entity_id,
        )


class _Capture:
    def __init__(self, planning: object) -> None:
        self.view = SimpleNamespace(planning=planning)
        self.closed = False

    async def close(self) -> None:
        self.closed = True


class _Client:
    def __init__(
        self,
        service: _SceneCommandGrant,
        *,
        mismatch: str | None = None,
    ) -> None:
        self.service = service
        self.mismatch = mismatch
        self.calls: list[tuple[str, str, bool | None, float | None]] = []
        self.sources: list[_Capture] = []
        self.closed = False

    async def capture(
        self,
        actor: str,
        group: str,
        *,
        geometry: bool | None = None,
        timeout: float | None = None,
    ) -> _Capture:
        self.calls.append((actor, group, geometry, timeout))
        if self.service.commands:
            command = self.service.commands[-1][0]
            result = self.service.result
            assert result is not None
        else:
            command = SceneCommand(
                command_id="preflight",
                entity_id="objects.cube",
                kind=SceneCommandKind.DETACH,
                attachment_id="preflight",
            )
            result = SceneCommandResult(
                command_id=command.command_id,
                entity_id=command.entity_id,
                kind=command.kind,
                status=SceneCommandStatus.APPLIED,
                run_id="run-attachment",
                generation=3,
                scene_sequence=7,
                sim_tick=11,
                sim_time_s=0.11,
                attachment_id=command.attachment_id,
            )
        source = _Capture(_planning_view(command, result, mismatch=self.mismatch))
        self.sources.append(source)
        return source

    async def close(self) -> None:
        self.closed = True


def _planning_view(
    command: SceneCommand,
    result: SceneCommandResult,
    *,
    mismatch: str | None,
):
    parent_link_id = "links.robots.arm.body"
    parent_frame_id = "frames.robots.arm.body"
    child_link_id = "links.objects.cube.root"
    geometry_ids = ("geometry.objects.cube.collision",)
    catalog_geometry_ids = (
        (*geometry_ids, "geometry.objects.cube.uncovered") if mismatch == "coverage" else geometry_ids
    )
    records: tuple[AttachmentState, ...] = ()
    geometry_records: tuple[GeometryAttachmentRecord, ...] = ()
    if command.kind is SceneCommandKind.ATTACH:
        scene_record = AttachmentState(
            attachment_id=command.attachment_id or "missing",
            parent_entity_id="robots.arm",
            child_entity_id="objects.cube",
            parent_frame_id=parent_frame_id,
            child_frame_id="frames.objects.cube",
            parent_T_child=Pose(parent_frame_id, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
            geometry_ids=geometry_ids,
            parent_link_id=parent_link_id,
            child_link_id=child_link_id,
        )
        geometry_record = GeometryAttachmentRecord(
            attachment_id=scene_record.attachment_id,
            parent_entity_id=("robots.other" if mismatch == "record" else scene_record.parent_entity_id),
            child_entity_id=scene_record.child_entity_id,
            parent_frame_id=scene_record.parent_frame_id,
            child_frame_id=scene_record.child_frame_id,
            parent_T_child=scene_record.parent_T_child,
            geometry_ids=scene_record.geometry_ids,
            parent_link_id=scene_record.parent_link_id,
            child_link_id=scene_record.child_link_id,
        )
        records = (scene_record,)
        geometry_records = (geometry_record,)
    if mismatch == "other_attachment":
        other_scene_record = AttachmentState(
            attachment_id="other-attachment",
            parent_entity_id="robots.arm",
            child_entity_id="objects.cube",
            parent_frame_id=parent_frame_id,
            child_frame_id="frames.objects.cube",
            parent_T_child=Pose(
                parent_frame_id,
                (0.0, 0.0, 0.0),
                (0.0, 0.0, 0.0, 1.0),
            ),
            geometry_ids=geometry_ids,
            parent_link_id=parent_link_id,
            child_link_id=child_link_id,
        )
        other_geometry_record = GeometryAttachmentRecord(
            attachment_id=other_scene_record.attachment_id,
            parent_entity_id=other_scene_record.parent_entity_id,
            child_entity_id=other_scene_record.child_entity_id,
            parent_frame_id=other_scene_record.parent_frame_id,
            child_frame_id=other_scene_record.child_frame_id,
            parent_T_child=other_scene_record.parent_T_child,
            geometry_ids=other_scene_record.geometry_ids,
            parent_link_id=other_scene_record.parent_link_id,
            child_link_id=other_scene_record.child_link_id,
        )
        records = (*records, other_scene_record)
        geometry_records = (*geometry_records, other_geometry_record)
    generation = result.generation + int(mismatch == "generation")
    scene_revision = 5
    geometry_revision = scene_revision + int(mismatch == "revision")
    planning_sequence = 5
    capture_tick = result.sim_tick - int(mismatch == "stale_tick")
    return SimpleNamespace(
        schema_version="fastsim-planning-capture/1",
        capture_id="capture-after-attachment",
        run_id=result.run_id,
        generation=generation,
        profile="collision-aware",
        publication=SimpleNamespace(
            generation=generation,
            sim_tick=capture_tick,
            raw_sequence=planning_sequence + int(mismatch == "publication_sequence"),
        ),
        observation_ref=SimpleNamespace(
            sim_tick=capture_tick,
            sequence=planning_sequence + int(mismatch == "observation_sequence"),
        ),
        scene_catalog=SimpleNamespace(
            links=(
                SimpleNamespace(
                    link_id=parent_link_id,
                    entity_id="robots.arm",
                    authored_name="body",
                    parent_link_id=None,
                ),
                SimpleNamespace(
                    link_id=child_link_id,
                    entity_id="objects.cube",
                    authored_name="root",
                    parent_link_id=None,
                ),
            )
        ),
        frame_catalog=SimpleNamespace(
            frames=(
                SimpleNamespace(
                    name="ee",
                    owner_entity_id="robots.arm",
                    owner_link_id=parent_link_id,
                ),
            )
        ),
        scene_state=SimpleNamespace(
            run_id=result.run_id,
            generation=generation,
            sim_tick=capture_tick,
            sequence=planning_sequence,
            attachment_revision=scene_revision,
            attachments=records,
        ),
        geometry_catalog=SimpleNamespace(
            generation=generation,
            entries=tuple(
                SimpleNamespace(
                    geometry_id=geometry_id,
                    entity_id="objects.cube",
                    link_id=child_link_id,
                )
                for geometry_id in catalog_geometry_ids
            ),
        ),
        geometry_transforms=SimpleNamespace(
            run_id=result.run_id,
            generation=generation,
            sim_tick=capture_tick + int(mismatch == "geometry_tick"),
            sequence=planning_sequence + int(mismatch == "geometry_sequence"),
            attachment_revision=geometry_revision,
            attachments=geometry_records,
        ),
    )


def _prepared_tail(
    status: SceneCommandStatus,
    *,
    mismatch: str | None = None,
):
    plugin = plugin_factory().create(_binding())
    service = _SceneCommandGrant(status)
    client = _Client(service, mismatch=mismatch)
    events = _Events()
    plugin._run_id = "run-attachment"
    plugin._plan_digest = "a" * 64
    plugin._scene_command = service
    plugin._client = client
    plugin._events = events
    plugin._attachment_entity_ids = {"cube": "objects.cube"}
    plugin._pose_entity_ids = {"cube": "objects.cube"}
    target = SimpleNamespace(
        actor="arm",
        entity_id="robots.arm",
        group="arm",
        joint_ids=("finger",),
        positions=(0.5,),
        position_units=("rad",),
    )
    plugin._target_for_motion = lambda _motion: target
    return plugin, service, client, events, target


@pytest.mark.parametrize("status", [SceneCommandStatus.APPLIED, SceneCommandStatus.DUPLICATE])
def test_attachment_tail_accepts_applied_and_duplicate_with_verified_capture(
    status: SceneCommandStatus,
) -> None:
    async def scenario() -> None:
        plugin, service, client, events, target = _prepared_tail(status)
        motion = _motion()

        await plugin._execute_physical_attachment_motion(
            action_name="pick",
            motion=motion,
            target=target,
            ordinal=2,
        )

        assert len(service.commands) == 1
        command, deadline = service.commands[0]
        assert type(command) is SceneCommand
        assert deadline == 1.0
        assert command.kind is SceneCommandKind.ATTACH
        assert command.entity_id == "objects.cube"
        assert command.parent_entity_id == "robots.arm"
        assert command.parent_link_name == "body"
        assert command.command_id.startswith("mission-attach-")
        assert command.attachment_id is not None
        assert command.attachment_id.startswith("mission-attachment-")
        assert client.calls == [
            ("arm", "arm", True, 1.0),
            ("arm", "arm", True, 1.0),
        ]
        assert all(source.closed for source in client.sources)
        assert [topic for topic, _payload in events.events] == ["mission.attachment.settled"]
        payload = events.events[0][1]
        assert payload["status"] == status.value
        assert payload["generation"] == 3
        assert payload["scene_sequence"] == 7
        assert payload["sim_tick"] == 11
        assert payload["capture_id"] == "capture-after-attachment"

        second_plugin, *_rest = _prepared_tail(status)
        assert (
            second_plugin._attachment_id(
                parent_entity_id="robots.arm",
                child_entity_id="objects.cube",
            )
            == command.attachment_id
        )
        assert (
            second_plugin._attachment_command_id(
                action_name="pick",
                motion=motion,
                ordinal=2,
                parent_entity_id="robots.arm",
                child_entity_id="objects.cube",
            )
            == command.command_id
        )

    asyncio.run(scenario())


def test_physical_attachment_accepts_semantic_frame_name() -> None:
    async def scenario() -> None:
        plugin, service, _client, _events, target = _prepared_tail(SceneCommandStatus.APPLIED)

        await plugin._execute_physical_attachment_motion(
            action_name="pick",
            motion=_motion(link="ee"),
            target=target,
            ordinal=1,
        )

        assert service.commands[0][0].parent_link_name == "body"

    asyncio.run(scenario())


def test_attachment_tail_rejected_settlement_fails_without_capture() -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(SceneCommandStatus.REJECTED)

        with pytest.raises(PluginContractError, match="was rejected"):
            await plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )

        assert client.calls == [("arm", "arm", True, 1.0)]
        assert [topic for topic, _payload in events.events] == ["mission.attachment.failed"]
        payload = events.events[0][1]
        assert payload["status"] == "rejected"
        assert payload["generation"] == 3
        assert payload["scene_sequence"] == 7
        assert payload["sim_tick"] == 11
        assert payload["terminal_status"] == "failed"

    asyncio.run(scenario())


def test_attachment_tail_mismatched_exact_result_is_not_published_as_settlement() -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        service = _MismatchedSceneCommandGrant(SceneCommandStatus.APPLIED)
        plugin._scene_command = service
        client.service = service

        with pytest.raises(PluginContractError, match="mismatched attachment settlement evidence"):
            await plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )

        assert service.result is not None
        assert service.result.status is SceneCommandStatus.APPLIED
        assert client.calls == [("arm", "arm", True, 1.0)]
        assert [topic for topic, _payload in events.events] == ["mission.attachment.failed"]
        payload = events.events[0][1]
        assert payload["status"] == "not_settled"
        assert payload["generation"] is None
        assert payload["scene_sequence"] is None
        assert payload["sim_tick"] is None
        assert payload["capture_id"] is None
        assert payload["post_settlement_capture_status"] == "not_started"

    asyncio.run(scenario())


def test_attach_requires_an_explicit_semantic_or_authored_link_selector() -> None:
    with pytest.raises(ValueError, match="attach requires link"):
        PhysicalAttachmentMotion(
            name="change",
            kind=MotionKind.PHYSICAL_ATTACHMENT,
            robot="robot",
            operation=AttachmentOperation.ATTACH,
            object="cube",
            link=None,
        )


@pytest.mark.parametrize(
    "mismatch",
    [
        "generation",
        "record",
        "revision",
        "coverage",
        "other_attachment",
        "stale_tick",
        "geometry_tick",
        "geometry_sequence",
        "publication_sequence",
        "observation_sequence",
    ],
)
def test_attachment_tail_fails_closed_on_authoritative_evidence_mismatch(
    mismatch: str,
) -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(
            SceneCommandStatus.APPLIED,
            mismatch=mismatch,
        )

        with pytest.raises(PluginContractError):
            await plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )

        assert client.sources[0].closed is True
        assert [topic for topic, _payload in events.events] == ["mission.attachment.failed"]
        assert events.events[0][1]["status"] == "applied"

    asyncio.run(scenario())


def test_detach_tail_requires_authoritative_attachment_absence() -> None:
    async def scenario() -> None:
        plugin, service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)

        await plugin._execute_physical_attachment_motion(
            action_name="release",
            motion=_motion(AttachmentOperation.DETACH),
            target=target,
            ordinal=4,
        )

        command = service.commands[0][0]
        assert command.kind is SceneCommandKind.DETACH
        assert command.parent_entity_id is None
        assert command.parent_link_name is None
        assert client.sources[0].closed is True
        assert [topic for topic, _payload in events.events] == ["mission.attachment.settled"]

    asyncio.run(scenario())


def test_detach_tail_rejects_a_second_attachment_for_the_same_child() -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(
            SceneCommandStatus.APPLIED,
            mismatch="other_attachment",
        )

        with pytest.raises(PluginContractError, match="still observes an attachment"):
            await plugin._execute_physical_attachment_motion(
                action_name="release",
                motion=_motion(AttachmentOperation.DETACH),
                target=target,
                ordinal=4,
            )

        assert client.sources[0].closed is True
        assert [topic for topic, _payload in events.events] == ["mission.attachment.failed"]

    asyncio.run(scenario())


def test_attachment_tail_rejects_robot_as_its_own_child_before_scene_command() -> None:
    async def scenario() -> None:
        plugin, service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        plugin._attachment_entity_ids = {"cube": "robots.arm"}

        with pytest.raises(PluginContractError, match="child cannot equal"):
            await plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )

        assert service.commands == []
        assert client.calls == [("arm", "arm", True, 1.0)]
        assert [topic for topic, _payload in events.events] == ["mission.attachment.failed"]

    asyncio.run(scenario())


@pytest.mark.parametrize("status", [SceneCommandStatus.APPLIED, SceneCommandStatus.DUPLICATE])
def test_attachment_tail_cancellation_retains_canonical_result_after_command_drain(
    status: SceneCommandStatus,
) -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        service = _BlockingSceneCommandGrant(status)
        plugin._scene_command = service
        client.service = service
        task = asyncio.create_task(
            plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )
        )
        for _ in range(10_000):
            if service.started.is_set():
                break
            await asyncio.sleep(0)
        assert service.started.is_set()

        task.cancel()
        await asyncio.sleep(0)
        service.release.set()
        with pytest.raises(asyncio.CancelledError):
            await task

        assert client.calls == [("arm", "arm", True, 1.0)]
        assert [topic for topic, _payload in events.events] == ["mission.attachment.settlement_unknown"]
        payload = events.events[0][1]
        assert payload["terminal_status"] == "unknown"
        assert payload["status"] == status.value
        assert payload["generation"] == 3
        assert payload["scene_sequence"] == 7
        assert payload["sim_tick"] == 11
        assert payload["capture_id"] is None
        assert payload["post_settlement_capture_status"] == "unknown"

    asyncio.run(scenario())


def test_attachment_tail_cancellation_uses_not_settled_only_without_canonical_result() -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        service = _BlockingFailingSceneCommandGrant()
        plugin._scene_command = service
        client.service = service
        task = asyncio.create_task(
            plugin._execute_physical_attachment_motion(
                action_name="pick",
                motion=_motion(),
                target=target,
                ordinal=1,
            )
        )
        for _ in range(10_000):
            if service.started.is_set():
                break
            await asyncio.sleep(0)
        assert service.started.is_set()

        task.cancel()
        await asyncio.sleep(0)
        service.release.set()
        with pytest.raises(asyncio.CancelledError):
            await task

        assert client.calls == [("arm", "arm", True, 1.0)]
        assert [topic for topic, _payload in events.events] == ["mission.attachment.settlement_unknown"]
        payload = events.events[0][1]
        assert payload["terminal_status"] == "unknown"
        assert payload["status"] == "not_settled"
        assert payload["generation"] is None
        assert payload["scene_sequence"] is None
        assert payload["sim_tick"] is None
        assert payload["capture_id"] is None
        assert payload["post_settlement_capture_status"] == "not_started"

    asyncio.run(scenario())


def test_attachment_settled_event_precedes_standalone_motion_completion() -> None:
    async def scenario() -> None:
        plugin, _service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        target.positions = (0.5,)
        plugin._targets = {("arm", "arm"): target}
        admitted = admit_behavior_task(
            freeze(
                {
                    "task": serial_task([
                        {
                            "name": "physical-detach",
                            "type": "physical_attachment",
                            "robot": "arm",
                            "motions": {
                                "change": {
                                    "kind": "physical_attachment",
                                    "robot": "robot",
                                    "operation": "detach",
                                    "object": "cube",
                                }
                            },
                        }
                    ])
                }
            ),
            task_name="mission",
        )
        assert isinstance(admitted, Ok)

        summary = await execute_action_recipes(plugin, admitted.value)

        assert summary.motion_count == 1
        topics = [topic for topic, _payload in events.events]
        assert topics.index("mission.attachment.settled") < topics.index("mission.motion.completed")
        assert client.closed is True

    asyncio.run(scenario())


def test_manual_action_order_runs_close_then_physical_attach_then_lift() -> None:
    async def scenario() -> None:
        plugin, service, client, events, target = _prepared_tail(SceneCommandStatus.APPLIED)
        target.positions = (0.5,)
        plugin._targets = {("arm", "arm"): target}

        def pose_motion(*, object_alias: str | None = None) -> dict[str, object]:
            pose: dict[str, object] = {
                "source": "inline",
                "frame": "world" if object_alias is None else "object",
                "data": [
                    {
                        "name": "target",
                        "position": [0.0, 0.0, 0.0],
                        "quaternion": [1.0, 0.0, 0.0, 0.0],
                    }
                ],
            }
            if object_alias is not None:
                pose["object"] = object_alias
            return {"robot": "robot",
                "kind": "pose",
                "ee": "arm",
                "solver_profile": "left_curobo",
                "target": {
                    "name": "world_to_ee",
                    "pose": pose,
                    "trans": [],
                },
            }

        admitted = admit_behavior_task(
            freeze(
                {
                    "task": serial_task([
                        {
                            "name": "acquire",
                            "type": "acquire",
                            "robot": "arm",
                            "motions": {
                                "pre_grasp": None,
                                "grasp": pose_motion(object_alias="cube"),
                                "close": {
                                    "kind": "joints",
                                    "robot": "robot",
                                    "joints": {"finger": 0.0},
                                },
                            },
                        },
                        {
                            "name": "physical-attach",
                            "type": "physical_attachment",
                            "robot": "arm",
                            "motions": {
                                "change": {
                                    "kind": "physical_attachment",
                                    "robot": "robot",
                                    "operation": "attach",
                                    "object": "cube",
                                    "link": "body",
                                }
                            },
                        },
                        {
                            "name": "lift",
                            "type": "move",
                            "robot": "arm",
                            "motions": {"move": pose_motion()},
                        },
                    ])
                }
            ),
            task_name="mission",
        )
        assert isinstance(admitted, Ok)
        submitted: list[str] = []

        async def submit(
            _client,
            *,
            target,
            motion,
            ordinal,
            pose_candidates=None,
            grasp_collision_entity_id=None,
        ):
            del _client, target, ordinal, grasp_collision_entity_id
            submitted.append(motion.name)
            if motion.name == "move":
                assert "mission.attachment.settled" in [topic for topic, _payload in events.events]
            selected = None
            if pose_candidates is not None:
                assert tuple(candidate.name for candidate in pose_candidates) == ("target",)
                selected = "target"
            return mission_module._CapturedMotionOutcome(
                (0.0,),
                None,
                {"verification_mode": "test"},
                selected_pose_candidate=selected,
            )

        plugin._submit_captured_motion = submit
        summary = await execute_action_recipes(plugin, admitted.value)

        assert summary.motion_count == 4
        assert submitted == ["grasp", "close", "move"]
        assert len(service.commands) == 1
        assert service.commands[0][0].kind is SceneCommandKind.ATTACH
        topics = [topic for topic, _payload in events.events]
        attachment_index = topics.index("mission.attachment.settled")
        attach_completion_index = next(
            index
            for index, (topic, payload) in enumerate(events.events)
            if topic == "mission.motion.completed" and payload["motion"] == "change"
        )
        lift_start_index = next(
            index
            for index, (topic, payload) in enumerate(events.events)
            if topic == "mission.motion.started" and payload["motion"] == "move"
        )
        assert attachment_index < attach_completion_index < lift_start_index
        assert client.closed is True

    asyncio.run(scenario())
