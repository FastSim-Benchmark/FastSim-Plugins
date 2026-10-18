from __future__ import annotations

import asyncio
from collections.abc import Callable
from dataclasses import replace
from typing import cast

import pytest
from fastsim.api.scene import (
    ArticulationDescriptor,
    ArticulationState,
    AttachmentState,
    EntityDescriptor,
    EntityState,
    JointDescriptor,
    LinkDescriptor,
    LinkState,
    Pose,
    SceneCatalogSnapshot,
    SceneDelta,
    SceneDeltaKind,
    SceneQuery,
    SceneQueryService,
    SceneStateSnapshot,
    Twist,
)
from fastsim.api.services import ScopedObservationService
from fastsim.runtime import ObservationGenerationBarrier, ObservationSnapshot, SubscriptionOverflowPolicy

from fastsim_plugin_mission.evaluation import EvaluationProgram, EvaluationReadError
from fastsim_plugin_mission.evaluation.service import EvaluationService
from fastsim_plugin_mission.evaluation_scene import SceneQueryEvaluationSource
from fastsim_plugin_mission.evaluation_wait import SceneQueryEvaluationPort


class Scene:
    """A real public-value provider exposing only the two read operations used."""

    def __init__(self) -> None:
        self.reads = 0
        self.static = SceneCatalogSnapshot(
            "run",
            "a" * 64,
            1,
            1,
            "b" * 64,
            (
                EntityDescriptor("cup", "cup", "rigid", True, "object://test/cup", "1.0.0", geometry_ids=("cup_geom",)),
                EntityDescriptor(
                    "robot",
                    "robot",
                    "robot",
                    True,
                    "robot://test/robot",
                    "1.0.0",
                    link_ids=("hand", "root"),
                    frame_ids=("hand_frame", "root_frame"),
                ),
            ),
            (
                LinkDescriptor("hand", "robot", "hand", "hand_frame", "root"),
                LinkDescriptor("root", "robot", "root", "root_frame"),
            ),
            (
                ArticulationDescriptor(
                    "robot",
                    (
                        JointDescriptor(
                            "joint", "joint", "root", "hand", "revolute", "root_frame", (0, 0, 1), "rad", -3, 3
                        ),
                    ),
                ),
            ),
        )
        pose = Pose("world", (0, 0, 0), (0, 0, 0, 1))
        twist = Twist("world", (0, 0, 0), (0, 0, 0))
        self.dynamic = SceneStateSnapshot(
            "run",
            1,
            10,
            0.1,
            10,
            100_000_000,
            1,
            1,
            "b" * 64,
            1,
            (EntityState("cup", pose, twist), EntityState("robot", pose, twist)),
            (LinkState("hand", pose, twist), LinkState("root", pose, twist)),
            (ArticulationState("robot", ("joint",), (0.2,), (0.0,), ("rad",), ("rad/s",)),),
            (
                AttachmentState(
                    "attach",
                    "robot",
                    "cup",
                    "hand_frame",
                    "cup_frame",
                    Pose("hand_frame", (0, 0, 0), (0, 0, 0, 1)),
                    ("cup_geom",),
                    "hand",
                ),
            ),
        )

    def catalog(self, query: SceneQuery | None = None) -> SceneCatalogSnapshot:
        assert query is None
        return self.static

    def state(self, query: SceneQuery | None = None) -> SceneStateSnapshot:
        assert query is None
        self.reads += 1
        return self.dynamic


def program() -> EvaluationProgram:
    return EvaluationProgram.from_document(
        {
            "schema": "mission-evaluation/1",
            "metrics": {
                "placement": {
                    "kind": "position_error",
                    "entity_id": "cup",
                    "target": [0, 0, 0],
                    "tolerance": 0.1,
                    "score": {"kind": "linear", "full_at": 0, "zero_at": 1},
                },
                "joint": {
                    "kind": "joint_error",
                    "entity_id": "robot",
                    "joint_id": "joint",
                    "target": 0.1,
                    "unit": "rad",
                    "tolerance": 0.2,
                },
                "grasp": {
                    "kind": "attachment",
                    "entity_id": "cup",
                    "parent_entity_id": "robot",
                    "parent_link_id": "hand",
                    "target": True,
                    "score": {"kind": "pass_fail", "pass_score": 1, "fail_score": 0},
                },
            },
            "aggregate": {
                "weights": {"placement": 1, "grasp": 1},
                "require_pass": ["placement", "grasp"],
                "missing": "error",
            },
        }
    )


def source(scene: Scene) -> SceneQueryEvaluationSource:
    return SceneQueryEvaluationSource(cast("SceneQueryService", scene), clock_ns=lambda: 200_000_000)


def test_report_reads_one_public_snapshot_for_all_metrics_without_control_services() -> None:
    scene = Scene()
    service = EvaluationService(program(), source(scene))
    report = asyncio.run(service.report())
    assert scene.reads == 1
    assert report.score == 1 and report.passed is True and report.validity == "valid"
    assert {result.metric_id: result.value for result in report.metrics} == {
        "placement": 0.0,
        "joint": 0.1,
        "grasp": True,
    }
    assert all(result.evidence is report.evidence for result in report.metrics)
    assert report.evidence is not None and report.evidence.attachment_revision == 1


def test_evaluation_never_reuses_successful_result_on_a_later_attempt() -> None:
    scene = Scene()
    service = EvaluationService(program(), source(scene))
    first = asyncio.run(service.evaluate("placement"))
    cup = replace(scene.dynamic.entity_states[0], pose=Pose("world", (2, 0, 0), (0, 0, 0, 1)))
    scene.dynamic = replace(
        scene.dynamic, entity_states=(cup, scene.dynamic.entity_states[1]), sim_tick=11, sequence=11, sim_time_s=0.11
    )
    second = asyncio.run(service.evaluate("placement"))
    assert first.passed is True and first.score == 1
    assert second.passed is False and second.score == 0 and second.value == 2
    assert scene.reads == 2


@pytest.mark.parametrize(
    ("change", "expected"),
    [
        ({"generation": 2}, "GENERATION_CHANGED"),
        ({"run_id": "different"}, "RUN_CHANGED"),
        ({"sim_tick": 9}, "EVIDENCE_REGRESSION"),
        ({"sequence": 9}, "EVIDENCE_REGRESSION"),
        ({"sim_time_s": 0.09}, "EVIDENCE_REGRESSION"),
        ({"sequence": 10, "sim_tick": 11}, "EVIDENCE_CONFLICT"),
    ],
)
def test_source_fences_generation_execution_and_regressing_evidence(change: dict[str, object], expected: str) -> None:
    scene = Scene()
    adapter = source(scene)
    asyncio.run(adapter.snapshot())
    scene.dynamic = replace(scene.dynamic, **change)
    if "generation" in change:
        scene.static = replace(scene.static, generation=2)
    if "run_id" in change:
        scene.static = replace(scene.static, run_id="different")
    with pytest.raises(EvaluationReadError) as caught:
        asyncio.run(adapter.snapshot())
    assert caught.value.error.code == expected


@pytest.mark.parametrize(("now", "expected"), [(1_000_000_000, "EVIDENCE_STALE"), (1, "CLOCK_MISMATCH")])
def test_stale_or_unverifiable_observation_age_is_unavailable(now: int, expected: str) -> None:
    scene = Scene()
    adapter = SceneQueryEvaluationSource(cast("SceneQueryService", scene), clock_ns=lambda: now)
    report = asyncio.run(EvaluationService(program(), adapter).report())
    assert report.validity == "unavailable"
    assert report.score is None and report.passed is None
    assert report.error is not None and report.error.code == expected
    assert all(result.value is None and result.score is None and result.passed is None for result in report.metrics)


def test_new_source_explicitly_starts_evaluation_after_world_restore() -> None:
    scene = Scene()
    scene.static = replace(scene.static, generation=2)
    scene.dynamic = replace(scene.dynamic, generation=2, sim_tick=0, sequence=1, sim_time_s=0)
    result = asyncio.run(EvaluationService(program(), source(scene)).evaluate("placement"))
    assert result.validity == "valid"
    assert result.evidence is not None and result.evidence.generation == 2


@pytest.mark.parametrize("change", [{"catalog_revision": 2}, {"catalog_content_sha256": "c" * 64}, {"generation": 2}])
def test_adapter_rejects_catalog_and_state_from_different_publications(change: dict[str, object]) -> None:
    scene = Scene()
    scene.dynamic = replace(scene.dynamic, **change)
    result = asyncio.run(EvaluationService(program(), source(scene)).evaluate("placement"))
    assert result.validity == "unavailable"
    assert result.error is not None and result.error.code == "SCENE_QUERY_UNAVAILABLE"


def test_incomplete_public_scene_state_is_rejected_before_attachment_absence_can_be_false() -> None:
    scene = Scene()
    scene.dynamic = replace(scene.dynamic, entity_states=scene.dynamic.entity_states[1:], attachments=())
    result = asyncio.run(EvaluationService(program(), source(scene)).evaluate("grasp"))
    assert result.validity == "unavailable"
    assert result.value is None
    assert result.error is not None and result.error.code == "SCENE_FACTS_INVALID"


def test_unknown_metric_is_rejected_without_reading_world() -> None:
    scene = Scene()
    with pytest.raises(KeyError):
        asyncio.run(EvaluationService(program(), source(scene)).evaluate("unknown"))
    assert scene.reads == 0


def test_expected_generation_is_checked_on_first_read() -> None:
    scene = Scene()
    adapter = SceneQueryEvaluationSource(
        cast("SceneQueryService", scene), expected_generation=2, clock_ns=lambda: 200_000_000
    )
    with pytest.raises(EvaluationReadError) as caught:
        asyncio.run(adapter.snapshot())
    assert caught.value.error.code == "GENERATION_CHANGED"


class Notices:
    def __init__(self) -> None:
        self.closed = False
        self.dropped = 0
        self.close_count = 0
        self.get_count = 0
        self.started = asyncio.Event()
        self.items: asyncio.Queue[object] = asyncio.Queue()

    async def get_async(self, timeout: float | None = None) -> object:
        assert timeout is not None and timeout > 0
        self.get_count += 1
        self.started.set()
        item = await self.items.get()
        if isinstance(item, BaseException):
            raise item
        if callable(item):
            return item()
        return item

    def close(self) -> None:
        self.closed = True
        self.close_count += 1


class NotifyingScene(Scene):
    def __init__(self) -> None:
        super().__init__()
        self.notices = Notices()
        self.on_subscribe: Callable[[], None] = lambda: None
        self.subscribe_count = 0

    def subscribe(self, query: SceneQuery | None = None, capacity: int = 16) -> object:
        assert query is None and capacity == 16
        self.subscribe_count += 1
        self.on_subscribe()
        return self.notices

    def advance(self, *, tick: int = 11) -> SceneDelta:
        before = self.dynamic
        cup = replace(before.entity_states[0], pose=Pose("world", (1, 0, 0), (0, 0, 0, 1)))
        self.dynamic = replace(
            before,
            sim_tick=tick,
            sim_time_s=tick / 100,
            sequence=before.sequence + 1,
            world_revision=before.world_revision + 1,
            entity_states=(cup, before.entity_states[1]),
        )
        return SceneDelta(
            "run",
            1,
            tick,
            tick / 100,
            self.dynamic.sequence,
            self.dynamic.captured_monotonic_ns,
            before.sequence,
            before.world_revision,
            self.dynamic.world_revision,
            1,
            1,
            "b" * 64,
            "b" * 64,
            1,
            1,
            SceneDeltaKind.STATE,
            entity_states=(cup,),
        )


class TickNotices:
    def __init__(self) -> None:
        self.notices = Notices()
        self.subscribe_count = 0

    def subscribe(
        self, capacity: int = 16, overflow: SubscriptionOverflowPolicy = SubscriptionOverflowPolicy.DROP_OLDEST
    ) -> object:
        assert capacity == 16 and overflow is SubscriptionOverflowPolicy.DISCONNECT
        self.subscribe_count += 1
        return self.notices


def waiting_port(scene: NotifyingScene, observations: TickNotices | None = None) -> SceneQueryEvaluationPort:
    return SceneQueryEvaluationPort(
        program(),
        cast("SceneQueryService", scene),
        observations=cast("ScopedObservationService | None", observations),
        clock_ns=lambda: 200_000_000,
    )


@pytest.mark.parametrize("during_subscribe", [False, True])
def test_wait_cannot_lose_publication_between_evaluate_and_subscribe_or_subscribe_and_read(
    during_subscribe: bool,
) -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        metric = await port.evaluate("placement")
        assert metric.evidence is not None
        if during_subscribe:
            scene.on_subscribe = lambda: scene.advance()
        else:
            scene.advance()
        await port.next_evidence(metric.evidence, 1.0)

    asyncio.run(run())
    assert scene.notices.get_count == 0
    assert scene.subscribe_count == 1 and scene.notices.close_count == 1
    assert port.supports_tick_notifications is False


def test_wait_receives_future_delta_without_sleep_or_physics_stepping() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        metric = await port.evaluate("placement")
        assert metric.evidence is not None
        waiter = asyncio.create_task(port.next_evidence(metric.evidence, 1.0))
        await scene.notices.started.wait()
        assert not waiter.done()
        scene.notices.items.put_nowait(scene.advance())
        await waiter
        result = await port.evaluate("placement")
        assert result.evidence is not None and result.evidence.sim_tick == 11

    asyncio.run(run())
    assert scene.notices.close_count == 1


def test_wait_does_not_treat_same_tick_scene_change_as_a_new_stability_tick() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        scene.notices.items.put_nowait(lambda: scene.advance(tick=10))
        scene.notices.items.put_nowait(lambda: scene.advance(tick=11))
        await port.next_evidence(result.evidence, 1.0)

    asyncio.run(run())
    assert scene.notices.get_count == 2
    assert scene.notices.close_count == 1


def test_tick_notifications_wake_stationary_scene_reads_without_inspecting_channel_payloads() -> None:
    scene = NotifyingScene()
    observations = TickNotices()
    port = waiting_port(scene, observations)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        waiter = asyncio.create_task(port.next_evidence(result.evidence, 1.0))
        await observations.notices.started.wait()
        scene.dynamic = replace(scene.dynamic, sim_tick=11, sim_time_s=0.11, sequence=11)
        observations.notices.items.put_nowait(
            ObservationSnapshot(
                "run",
                1,
                11,
                0.11,
                11,
                100_000_000,
                "fastsim.observation/1",
                {},
            )
        )
        await waiter

    asyncio.run(run())
    assert port.supports_tick_notifications is True
    assert scene.subscribe_count == 0
    assert observations.subscribe_count == 1 and observations.notices.close_count == 1


@pytest.mark.parametrize(
    ("mutation", "expected"),
    [
        ("closed", "EVIDENCE_STREAM_CLOSED"),
        ("dropped", "EVIDENCE_STREAM_GAP"),
        ("generation", "GENERATION_CHANGED"),
        ("run", "RUN_CHANGED"),
        ("malformed", "EVIDENCE_STREAM_INVALID"),
    ],
)
def test_wait_rejects_closed_gapped_cross_generation_and_invalid_notifications(mutation: str, expected: str) -> None:
    scene = NotifyingScene()
    observations = TickNotices()
    port = waiting_port(scene, observations)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        if mutation in {"closed", "dropped"}:
            setattr(observations.notices, mutation, True if mutation == "closed" else 1)
        elif mutation == "generation":
            observations.notices.items.put_nowait(ObservationGenerationBarrier("run", 1, 2, 11, 100_000_000))
        elif mutation == "run":
            observations.notices.items.put_nowait(
                ObservationSnapshot("other", 1, 11, 0.11, 11, 100_000_000, "fastsim.observation/1", {})
            )
        else:
            observations.notices.items.put_nowait({"sim_tick": 11})
        with pytest.raises(EvaluationReadError) as caught:
            await port.next_evidence(result.evidence, 1.0)
        assert caught.value.error.code == expected

    asyncio.run(run())
    assert observations.notices.close_count == 1


def test_scene_resync_notification_is_not_mistaken_for_valid_new_evidence() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        scene.notices.items.put_nowait(
            SceneDelta(
                "run",
                1,
                10,
                0.1,
                10,
                100_000_000,
                10,
                1,
                1,
                1,
                1,
                None,
                None,
                1,
                1,
                SceneDeltaKind.RESYNC,
                resync_required=True,
            )
        )
        with pytest.raises(EvaluationReadError) as caught:
            await port.next_evidence(result.evidence, 1.0)
        assert caught.value.error.code == "EVIDENCE_STREAM_GAP"

    asyncio.run(run())
    assert scene.notices.close_count == 1


def test_wait_retries_stale_reads_until_a_fresh_publication() -> None:
    scene = NotifyingScene()
    now_ns = [200_000_000]
    port = SceneQueryEvaluationPort(program(), cast("SceneQueryService", scene), clock_ns=lambda: now_ns[0])

    async def run() -> None:
        initial = await port.evaluate("placement")
        assert initial.evidence is not None
        now_ns[0] = 500_000_000
        waiter = asyncio.create_task(port.next_evidence(initial.evidence, 1.0))
        await scene.notices.started.wait()
        assert scene.reads == 2  # Initial metric and rejected stale initial wait read.
        scene.notices.items.put_nowait(scene.advance(tick=11))
        async with asyncio.timeout(1):
            while scene.reads < 3:
                await asyncio.sleep(0)
        assert not waiter.done()  # First notification still exposed a stale snapshot.
        next_delta = scene.advance(tick=12)
        scene.dynamic = replace(scene.dynamic, captured_monotonic_ns=now_ns[0])
        scene.notices.items.put_nowait(next_delta)
        await waiter
        fresh = await port.evaluate("placement")
        assert fresh.validity == "valid"
        assert fresh.evidence is not None and fresh.evidence.sim_tick == 12

    asyncio.run(run())
    assert scene.notices.get_count == 2
    assert scene.notices.close_count == 1


def test_wait_timeout_is_bounded_and_closes_subscription() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        # An explicit deadline tests a blocked stream; no sleep drives the test.
        with pytest.raises(TimeoutError):
            await port.next_evidence(result.evidence, 0.001)

    asyncio.run(run())
    assert scene.notices.close_count == 1


def test_wait_cancellation_closes_subscription_and_preserves_cancelled_error() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        waiter = asyncio.create_task(port.next_evidence(result.evidence, 1.0))
        await scene.notices.started.wait()
        waiter.cancel()
        with pytest.raises(asyncio.CancelledError):
            await waiter

    asyncio.run(run())
    assert scene.notices.close_count == 1


def test_wait_stream_failure_does_not_hide_unrelated_runtime_errors() -> None:
    scene = NotifyingScene()
    port = waiting_port(scene)

    async def run() -> None:
        result = await port.evaluate("placement")
        assert result.evidence is not None
        scene.notices.items.put_nowait(RuntimeError("provider bug"))
        with pytest.raises(RuntimeError, match="provider bug"):
            await port.next_evidence(result.evidence, 1.0)

    asyncio.run(run())
    assert scene.notices.close_count == 1
