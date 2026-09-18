from __future__ import annotations

import asyncio
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.frames import FrameKind
from fastsim.api.planning import PLANNING_CAPTURE_SERVICE_ID
from fastsim.api.scenario import ScenarioSection
from fastsim.plan import freeze
from fastsim.plugins import PluginContractError, PluginRuntimeContext, PluginServices
from fastsim.runtime import FluidEmitterState, FluidEmitterStatus
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.graphs import execute_action_recipes, serial_task
from fastsim_plugin_mission_test_support.scene import JointScene
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission._fluid_tail import (
    MissionFluidAuthorization,
    MissionFluidCaptureEvidence,
    MissionFluidTail,
    capture_fluid_source_evidence,
)
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidCompletionBudget,
    FluidEffectExecutionError,
    FluidEffectRenderer,
    FluidEffectRunner,
    FluidEffectVerification,
    FluidSource,
    FluidSourceKind,
    VisualFillEffect,
    compile_configured_fluid_effect,
)
from fastsim_plugin_mission.task.result import Ok
from tests.plugin.test_fastsim_contract import (
    _binding,
    _Control,
    _Events,
    _Lifecycle,
    _Scenario,
    _Targets,
)


class _Clock:
    def __init__(self) -> None:
        self.now = 0.0

    def monotonic(self) -> float:
        return self.now

    async def wait(self, delay_s: float) -> None:
        self.now += delay_s


class _BlockingClock:
    def __init__(self) -> None:
        self.entered = asyncio.Event()

    def monotonic(self) -> float:
        return 0.0

    async def wait(self, delay_s: float) -> None:
        del delay_s
        self.entered.set()
        await asyncio.Event().wait()


class _FluidService:
    def __init__(
        self,
        *,
        fail_start: bool = False,
        generation: int = 4,
        timeline: list[str] | None = None,
        configured_request=None,
    ) -> None:
        self.fail_start = fail_start
        self.generation = generation
        self.timeline = timeline
        self.request = configured_request
        self.configured = configured_request is not None
        self.status_calls = 0
        self.stopped: list[str] = []
        self.enabled: list[tuple[str, bool]] = []

    def start(self, request):
        self.request = request
        if self.fail_start:
            raise RuntimeError("injected start failure")
        return self._status(FluidEmitterState.PAUSED)

    def status(self, emitter_id: str):
        if self.request is None or self.request.emitter_id != emitter_id:
            raise KeyError(emitter_id)
        self.status_calls += 1
        if self.configured and self.status_calls == 1:
            return self._status(FluidEmitterState.PAUSED)
        return self._status(FluidEmitterState.COMPLETED)

    def stop(self, emitter_id: str):
        self.stopped.append(emitter_id)
        if self.request is None:
            return FluidEmitterStatus(
                emitter_id=emitter_id,
                fluid_id="fluids.water",
                state=FluidEmitterState.STOPPED,
                generation=4,
                started_tick=20,
                emitted_particles=0,
                reserved_particles=12,
                emitted_volume_ml=0.0,
                flowing=False,
                stop_reason="requested",
            )
        return self._status(FluidEmitterState.STOPPED)

    def set_enabled(self, emitter_id: str, enabled: bool):
        assert self.request is not None and self.request.emitter_id == emitter_id
        self.enabled.append((emitter_id, enabled))
        if self.timeline is not None:
            self.timeline.append(f"emitter.enabled.{enabled}")
        return self._status(FluidEmitterState.ACTIVE if enabled else FluidEmitterState.PAUSED)

    def _status(self, state: FluidEmitterState) -> FluidEmitterStatus:
        assert self.request is not None
        completed = state is FluidEmitterState.COMPLETED
        return FluidEmitterStatus(
            emitter_id=self.request.emitter_id,
            fluid_id=self.request.fluid_id,
            state=state,
            generation=self.generation,
            started_tick=20,
            emitted_particles=12 if completed else 0,
            reserved_particles=12,
            emitted_volume_ml=24.0 if completed else 0.0,
            flowing=state is FluidEmitterState.ACTIVE,
            stop_reason=(
                "volume_limit_reached" if completed else "requested" if state is FluidEmitterState.STOPPED else None
            ),
        )


def _effect() -> VisualFillEffect:
    return VisualFillEffect(
        verification=FluidEffectVerification.VISUAL_ONLY,
        renderer=FluidEffectRenderer.PARTICLE_EMITTER,
        source=FluidSource(
            kind=FluidSourceKind.ENTITY,
            entity_alias="faucet",
            position_m=(0.0, 0.33, 0.8),
            direction=(0.0, 0.0, -1.0),
            inherit_velocity=False,
        ),
        fluid_id="fluids.water",
        rate_ml_s=40.0,
        completion=FluidCompletionBudget(volume_ml=24.0),
        speed_m_s=0.35,
        spread_radius_m=0.006,
        spray_half_angle_deg=6.0,
        seed=23,
    )


def _configured_effect() -> ConfiguredFluidEffect:
    return ConfiguredFluidEffect(
        verification=FluidEffectVerification.VISUAL_ONLY,
        renderer=FluidEffectRenderer.PARTICLE_EMITTER,
        fluid_id="water",
        emitter_id="fill_cup",
    )


def _configured_fluids() -> dict[str, object]:
    return {
        "water": {
            "id": "fluids.water",
            "enabled": True,
            "emitters": {
                "fill_cup": {
                    "bind": {"entity": "objects.faucet", "link": None},
                    "direction": [0.0, 0.0, -1.0],
                    "enabled": False,
                    "flow": {
                        "rate_ml_s": 40.0,
                        "rate_particles_s": None,
                        "speed_m_s": 0.35,
                        "spread_radius_m": 0.006,
                        "spray_half_angle_deg": 6.0,
                    },
                    "inherit_velocity": False,
                    "limit": {
                        "duration_s": None,
                        "particle_count": None,
                        "volume_ml": 24.0,
                    },
                    "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
                    "position_m": [0.0, 0.33, 0.8],
                    "reservoir": None,
                    "seed": 23,
                    "trigger": {
                        "mode": "manual",
                        "start_angle_deg": 35.0,
                        "stop_angle_deg": 45.0,
                    },
                }
            },
        }
    }


def _capture() -> MissionFluidCaptureEvidence:
    return MissionFluidCaptureEvidence(
        capture_id="capture-fill",
        run_id="run-fill",
        generation=4,
        sim_tick=20,
        source_entity_id="objects.faucet",
        source_link_name=None,
        source_frame_id="frame.objects.faucet",
    )


def _planning_view(
    *,
    source_link: str | None = None,
    include_source: bool = True,
    include_source_base_frame: bool = True,
    include_source_link_frame: bool = True,
):
    entities = (
        *((SimpleNamespace(entity_id="objects.faucet"),) if include_source else ()),
        SimpleNamespace(entity_id="robots.mobile_manipulator"),
    )
    links = (
        ()
        if source_link is None
        else (
            SimpleNamespace(
                link_id="links.faucet.spout",
                entity_id="objects.faucet",
                authored_name=source_link,
                frame_id="frame.objects.faucet.spout",
            ),
        )
    )
    return SimpleNamespace(
        capture_id="capture-fill",
        run_id="run-fill",
        generation=4,
        publication=SimpleNamespace(sim_tick=20),
        scene_catalog=SimpleNamespace(
            run_id="run-fill",
            generation=4,
            catalog_revision=3,
            entities=entities,
            links=links,
        ),
        scene_state=SimpleNamespace(
            run_id="run-fill",
            generation=4,
            sim_tick=20,
            catalog_revision=3,
            attachment_revision=7,
            attachments=(),
        ),
        frame_catalog=SimpleNamespace(
            run_id="run-fill",
            generation=4,
            frames=(
                *(
                    (
                        SimpleNamespace(
                            frame_id="frame.objects.faucet",
                            kind=FrameKind.BASE,
                            owner_entity_id="objects.faucet",
                            owner_link_id=None,
                        ),
                    )
                    if include_source_base_frame
                    else ()
                ),
                *(
                    (
                        SimpleNamespace(
                            frame_id="frame.objects.faucet.spout",
                            kind=FrameKind.LINK,
                            owner_entity_id="objects.faucet",
                            owner_link_id="links.faucet.spout",
                        ),
                    )
                    if source_link is not None and include_source_link_frame
                    else ()
                ),
                SimpleNamespace(
                    frame_id="frame.world",
                    kind=FrameKind.WORLD,
                    owner_entity_id=None,
                    owner_link_id=None,
                ),
            ),
        ),
    )


def _fill_action(*, renderer: str = "particle_emitter") -> dict[str, object]:
    if renderer == "particle_emitter":
        effect: dict[str, object] = {
            "verification": "visual_only",
            "renderer": renderer,
            "fluid": "water",
            "emitter": "fill_cup",
        }
    else:
        effect = {
            "verification": "visual_only",
            "renderer": renderer,
            "source": {"kind": "entity", "entity": "faucet", "inherit_velocity": False},
            "fluid": "water",
            "rate_ml_s": 40.0,
            "volume_ml": 24.0,
        }
    return {
        "name": "fill-cup",
        "type": "fill",
        "robot": "arm",
        "motions": {
            "pre_fill": None,
            "fill": {"robot": "robot",
                "kind": "pose",
                "ee": "arm",
                "solver_profile": "arm_solver",
                "target": {
                    "name": "world_to_ee",
                    "pose": {
                        "source": "inline",
                        "frame": "world",
                        "data": [
                            {
                                "name": "under-faucet",
                                "position": [0.0, 0.0, 0.0],
                                "quaternion": [1.0, 0.0, 0.0, 0.0],
                            }
                        ],
                    },
                    "trans": [],
                },
            },
            "dispense": {"robot": "robot",
                "kind": "fluid",
                **effect,
            },
            "retreat": None,
        },
    }


def _acquire(
    *,
    capture: MissionFluidCaptureEvidence | None = None,
    timeline: list[str] | None = None,
):
    evidence = _capture() if capture is None else capture

    async def acquire() -> MissionFluidAuthorization:
        if timeline is not None:
            timeline.append("capture.acquired")

        async def close() -> None:
            if timeline is not None:
                timeline.append("capture.closed")

        return MissionFluidAuthorization(evidence=evidence, close=close)

    return acquire


def _assert_particle_evidence_claims(payload: dict[str, object]) -> None:
    assert payload["renderer"] == "particle_emitter"
    assert payload["evidence_mode"] == "particle_emitter"
    assert payload["claims_particle_state"] is True
    assert payload["claims_reservoir_state"] is False
    assert payload["claims_received_volume"] is False
    assert not {
        "receiver_alias",
        "receiver_entity_id",
        "robot_entity_id",
        "attachment_revision",
        "attachment_id",
    }.intersection(payload)


@pytest.mark.asyncio
async def test_tail_publishes_requested_started_and_terminal_visual_evidence() -> None:
    timeline: list[str] = []
    effect = _configured_effect()
    plan = compile_configured_fluid_effect(
        effect,
        operation_scope="run-fill:mission:0004:fill-cup",
        plan_digest="a" * 64,
        scenario_digest="a" * 64,
        scene=freeze({"fluids": _configured_fluids()}),
    )
    service = _FluidService(timeline=timeline, configured_request=plan.request)
    clock = _Clock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.01)
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: (timeline.append(topic), events.append((topic, dict(payload)))),
        runner=runner,
    )

    receipt = await tail.execute(
        effect,
        action_name="fill-cup",
        action_ordinal=4,
        motion_name="dispense",
        motion_ordinal=9,
        configured_plan=plan,
        acquire_authorization=_acquire(timeline=timeline),
        timeout_s=1.0,
    )

    assert [topic for topic, _ in events] == [
        "mission.liquid.requested",
        "mission.liquid.started",
        "mission.liquid.settled",
    ]
    requested, started, settled = (payload for _, payload in events)
    for payload in (requested, started, settled):
        _assert_particle_evidence_claims(payload)
        assert payload["motion"] == "dispense"
        assert payload["ordinal"] == 9
    assert requested["verification"] == "visual_only"
    assert requested["emitter_id"] == "fill_cup"
    assert requested["source_entity_id"] == "objects.faucet"
    assert requested["capture_id"] == "capture-fill"
    assert requested["emitter_state"] == "paused"
    assert requested["emitted_particles"] == 0
    assert requested["emitted_volume_ml"] == 0.0
    assert requested["flowing"] is False
    assert started["emitter_generation"] == 4
    assert started["started_tick"] == 20
    assert started["flowing"] is True
    assert settled["result"] == "visual_dispense_completed"
    assert settled["emitted_particles"] == receipt.emitted_particles == 12
    assert settled["emitted_volume_ml"] == receipt.emitted_volume_ml == 24.0
    assert settled["request_sha256"] == receipt.digest_sha256
    assert service.stopped == []
    assert service.enabled == [(receipt.emitter_id, True)]
    assert service.request == plan.request
    assert timeline.index("capture.acquired") < timeline.index("mission.liquid.requested")
    assert timeline.index("mission.liquid.requested") < timeline.index("emitter.enabled.True")
    assert timeline.index("emitter.enabled.True") < timeline.index("capture.closed")
    assert timeline.index("capture.closed") < timeline.index("mission.liquid.started")


@pytest.mark.asyncio
async def test_configured_tail_cancellation_pauses_for_retry() -> None:
    effect = _configured_effect()
    plan = compile_configured_fluid_effect(
        effect,
        operation_scope="run-fill:mission:0004:fill-cup",
        plan_digest="a" * 64,
        scenario_digest="b" * 64,
        scene=freeze({"fluids": _configured_fluids()}),
    )
    service = _FluidService(configured_request=plan.request)
    status_calls = 0

    def non_terminal_status(emitter_id: str) -> FluidEmitterStatus:
        nonlocal status_calls
        assert emitter_id == "fill_cup"
        status_calls += 1
        return service._status(FluidEmitterState.PAUSED if status_calls == 1 else FluidEmitterState.ACTIVE)

    service.status = non_terminal_status  # type: ignore[method-assign]
    clock = _BlockingClock()
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        runner=FluidEffectRunner(service, clock=clock, poll_interval_s=0.01),
    )
    task = asyncio.create_task(
        tail.execute(
            effect,
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            configured_plan=plan,
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )
    )
    await clock.entered.wait()
    task.cancel()

    with pytest.raises(asyncio.CancelledError):
        await task

    assert [topic for topic, _ in events] == [
        "mission.liquid.requested",
        "mission.liquid.started",
        "mission.liquid.failed",
    ]
    failed = events[-1][1]
    assert failed["emitter_id"] == "fill_cup"
    assert failed["emitter_state"] == "paused"
    assert failed["cleanup_verified"] is True
    assert failed["settlement_verified"] is True
    assert service.enabled == [("fill_cup", True), ("fill_cup", False)]
    assert service.stopped == []


@pytest.mark.asyncio
async def test_tail_rejects_capture_for_a_different_resolved_source_and_stops_paused_reservation() -> None:
    service = _FluidService()
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(service, lambda topic, payload: events.append((topic, dict(payload))))

    with pytest.raises(ValueError, match="source entity differs"):
        await tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(capture=replace(_capture(), source_entity_id="objects.other_faucet")),
            timeout_s=1.0,
        )

    assert service.request is not None
    assert service.enabled == []
    assert service.stopped == [service.request.emitter_id]
    assert [topic for topic, _ in events] == ["mission.liquid.failed"]
    assert events[0][1]["cleanup_verified"] is True
    assert events[0][1]["emitter_state"] == "stopped"
    assert events[0][1]["emitted_particles"] == 0


@pytest.mark.asyncio
async def test_tail_stops_and_publishes_stable_failure_when_start_fails() -> None:
    service = _FluidService(fail_start=True)
    clock = _Clock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.01)
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        runner=runner,
    )

    with pytest.raises(FluidEffectExecutionError, match="fluid emitter start failed"):
        await tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )

    assert [topic for topic, _ in events] == [
        "mission.liquid.failed",
    ]
    assert events[-1][1]["error_code"] == "service_failure"
    assert len(service.stopped) == 1


@pytest.mark.asyncio
async def test_tail_rejects_emitter_from_a_different_physical_generation() -> None:
    service = _FluidService(generation=5)
    runner = FluidEffectRunner(service, clock=_Clock(), poll_interval_s=0.01)
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        runner=runner,
    )

    with pytest.raises(FluidEffectExecutionError) as caught:
        await tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )

    assert caught.value.code.value == "generation_changed"
    assert service.stopped
    assert [topic for topic, _ in events] == [
        "mission.liquid.failed",
    ]


@pytest.mark.asyncio
async def test_tail_cancellation_publishes_verified_failed_terminal_counters() -> None:
    service = _FluidService()
    clock = _BlockingClock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.01)
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        runner=runner,
    )

    task = asyncio.create_task(
        tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )
    )
    await clock.entered.wait()
    task.cancel()

    with pytest.raises(asyncio.CancelledError):
        await task

    assert [topic for topic, _ in events] == [
        "mission.liquid.requested",
        "mission.liquid.started",
        "mission.liquid.failed",
    ]
    failed = events[-1][1]
    _assert_particle_evidence_claims(failed)
    assert failed["error_code"] == "cancelled"
    assert failed["terminal_status"] == "failed"
    assert failed["cleanup_attempted"] is True
    assert failed["cleanup_verified"] is True
    assert failed["settlement_verified"] is True
    assert failed["emitter_state"] == "stopped"
    assert failed["emitted_particles"] == 0
    assert failed["emitted_volume_ml"] == 0.0


@pytest.mark.asyncio
async def test_tail_non_terminal_cleanup_publishes_settlement_unknown() -> None:
    service = _FluidService()

    def active_status(emitter_id: str) -> FluidEmitterStatus:
        if service.request is None or service.request.emitter_id != emitter_id:
            raise KeyError(emitter_id)
        return service._status(FluidEmitterState.ACTIVE)

    def invalid_stop(emitter_id: str) -> FluidEmitterStatus:
        service.stopped.append(emitter_id)
        return service._status(FluidEmitterState.ACTIVE)

    service.status = active_status  # type: ignore[method-assign]
    service.stop = invalid_stop  # type: ignore[method-assign]
    runner = FluidEffectRunner(service, clock=_Clock(), poll_interval_s=0.01)
    events: list[tuple[str, dict[str, object]]] = []
    tail = MissionFluidTail(
        service,
        lambda topic, payload: events.append((topic, dict(payload))),
        runner=runner,
    )

    with pytest.raises(FluidEffectExecutionError) as caught:
        await tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=0.02,
        )

    assert caught.value.code.value == "timeout"
    assert events[-1][0] == "mission.liquid.settlement_unknown"
    unknown = events[-1][1]
    _assert_particle_evidence_claims(unknown)
    assert unknown["terminal_status"] == "unknown"
    assert unknown["cleanup_attempted"] is True
    assert unknown["cleanup_verified"] is False
    assert unknown["settlement_verified"] is False
    assert unknown["emitter_state"] is None
    assert unknown["emitted_particles"] is None


@pytest.mark.asyncio
async def test_failure_event_publication_cannot_replace_original_error() -> None:
    service = _FluidService()
    runner = FluidEffectRunner(service, clock=_Clock(), poll_interval_s=0.01)
    original = RuntimeError("requested publication failed")
    published: list[str] = []

    def publish(topic: str, payload: object) -> None:
        del payload
        published.append(topic)
        if topic == "mission.liquid.requested":
            raise original
        if topic == "mission.liquid.failed":
            raise RuntimeError("failure publication failed")

    tail = MissionFluidTail(service, publish, runner=runner)

    with pytest.raises(RuntimeError) as caught:
        await tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )

    assert caught.value is original
    assert service.stopped
    assert published == ["mission.liquid.requested", "mission.liquid.failed"]
    assert any("mission.liquid.failed publication also failed" in note for note in original.__notes__)


@pytest.mark.asyncio
async def test_failure_event_publication_cannot_replace_cancellation() -> None:
    service = _FluidService()
    clock = _BlockingClock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.01)

    def publish(topic: str, payload: object) -> None:
        del payload
        if topic == "mission.liquid.failed":
            raise RuntimeError("cancel evidence unavailable")

    tail = MissionFluidTail(service, publish, runner=runner)
    task = asyncio.create_task(
        tail.execute(
            _effect(),
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            operation_scope="run-fill:mission:0004:fill-cup",
            entity_aliases={"faucet": "objects.faucet"},
            acquire_authorization=_acquire(),
            timeout_s=1.0,
        )
    )
    await clock.entered.wait()
    task.cancel()

    with pytest.raises(asyncio.CancelledError) as caught:
        await task

    assert any("mission.liquid.failed publication also failed" in note for note in caught.value.__notes__)


def test_tail_requires_public_set_enabled_port() -> None:
    service = SimpleNamespace(
        start=lambda request: request,
        status=lambda emitter_id: emitter_id,
        stop=lambda emitter_id: emitter_id,
    )

    with pytest.raises(TypeError, match="set_enabled"):
        MissionFluidTail(service, lambda topic, payload: (topic, payload))


def test_capture_needs_no_receiver_and_can_verify_authored_source_link() -> None:
    evidence = capture_fluid_source_evidence(
        _planning_view(source_link="spout"),
        expected_run_id="run-fill",
        source_entity_id="objects.faucet",
        source_link_name="spout",
    )

    assert evidence == replace(
        _capture(),
        source_link_name="spout",
        source_frame_id="frame.objects.faucet.spout",
    )

    assert _planning_view(source_link="spout").scene_state.attachments == ()
    assert all(
        entity.entity_id != "objects.cup" for entity in _planning_view(source_link="spout").scene_catalog.entities
    )


def test_capture_rejects_missing_source_identity_and_base_frame() -> None:
    with pytest.raises(ValueError, match="source is absent"):
        capture_fluid_source_evidence(
            _planning_view(include_source=False),
            expected_run_id="run-fill",
            source_entity_id="objects.faucet",
            source_link_name=None,
        )

    with pytest.raises(ValueError, match="no unique captured base frame"):
        capture_fluid_source_evidence(
            _planning_view(include_source_base_frame=False),
            expected_run_id="run-fill",
            source_entity_id="objects.faucet",
            source_link_name=None,
        )


def test_capture_rejects_unknown_source_link_and_generation_mismatch() -> None:
    with pytest.raises(ValueError, match="source link has no unique"):
        capture_fluid_source_evidence(
            _planning_view(),
            expected_run_id="run-fill",
            source_entity_id="objects.faucet",
            source_link_name="missing-spout",
        )

    with pytest.raises(ValueError, match="source link frame has no unique"):
        capture_fluid_source_evidence(
            _planning_view(source_link="spout", include_source_link_frame=False),
            expected_run_id="run-fill",
            source_entity_id="objects.faucet",
            source_link_name="spout",
        )

    mismatched = _planning_view()
    mismatched.scene_state.generation = 5
    with pytest.raises(ValueError, match="generation is inconsistent"):
        capture_fluid_source_evidence(
            mismatched,
            expected_run_id="run-fill",
            source_entity_id="objects.faucet",
            source_link_name=None,
        )


@pytest.mark.asyncio
async def test_plugin_reports_invalid_liquid_capture_as_contract_failure() -> None:
    from fastsim_plugin_mission_test_support.solvers import bind_solver_model
    plugin = bind_solver_model(plugin_factory().create(_binding()))
    effect = _configured_effect()
    plan = compile_configured_fluid_effect(
        effect,
        operation_scope="run-fill:mission:0004:fill-cup",
        plan_digest="a" * 64,
        scenario_digest="a" * 64,
        scene=freeze({"fluids": _configured_fluids()}),
    )
    source = SimpleNamespace(
        view=SimpleNamespace(planning=_planning_view(include_source=False)),
        closed=False,
    )

    async def close() -> None:
        source.closed = True

    source.close = close

    class Client:
        async def capture(self, actor, group, *, geometry, timeout):
            assert (actor, group, geometry) == ("arm", "arm", False)
            assert timeout > 0.0
            return source

    class Tail:
        async def execute(self, effect, **kwargs):
            del effect
            await kwargs["acquire_authorization"]()

    plugin._client = Client()
    plugin._run_id = "run-fill"
    plugin._fluid_tail = Tail()
    plugin._configured_fluid_plans = {(4, "dispense"): plan}

    with pytest.raises(PluginContractError, match="public fluid source identity and frame validation"):
        await plugin._execute_fluid_motion(
            action_name="fill-cup",
            action_ordinal=4,
            motion_name="dispense",
            motion_ordinal=9,
            effect=effect,
            target=SimpleNamespace(
                actor="arm",
                group="arm",
                entity_id="robots.mobile_manipulator",
            ),
        )

    assert source.closed is True


@pytest.mark.asyncio
async def test_prepare_conditionally_requires_public_fluid_emitter_service() -> None:
    binding = _binding(
        config={
            "solvers": {
                "arm_solver": {
                    "backend": "curobo",
                    "role": "arm",
                    "config": {
                        "robot_config": {"robot_cfg": {}},
                        "world_filter_radius": 3.0,
                        "publish_model_descriptor": True,
                    },
                }
            }
        }
    )
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            **dict(scenario._values[ScenarioSection.SCENE]),
            "objects": {
                "cup": {"id": "objects.cup"},
                "faucet": {"id": "objects.faucet"},
            },
            "fluids": _configured_fluids(),
        }
    )
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([_fill_action()])})
    services = PluginServices(
        {
            "scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario,
            "run.info": RunClock(scenario),
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    plugin = plugin_factory().create(binding)

    with pytest.raises(PluginContractError, match=r"fluid\.emitters"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


@pytest.mark.asyncio
async def test_prepare_rejects_missing_configured_emitter_before_service_acquisition() -> None:
    binding = _binding()
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            **dict(scenario._values[ScenarioSection.SCENE]),
            "objects": {"cup": {"id": "objects.cup"}},
            "fluids": {
                "water": {
                    "id": "fluids.water",
                    "enabled": True,
                    "emitters": {},
                }
            },
        }
    )
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([_fill_action()])})
    plugin = plugin_factory().create(binding)

    with pytest.raises(PluginContractError, match=r"emitters\.fill_cup must be a locked mapping"):
        await plugin.prepare(
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                PluginServices({"scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario}),
            )
        )

    assert plugin.state.value == "created"


@pytest.mark.asyncio
async def test_prepare_rejects_duplicate_configured_emitter_references() -> None:
    binding = _binding()
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            **dict(scenario._values[ScenarioSection.SCENE]),
            "objects": {
                "cup": {"id": "objects.cup"},
                "faucet": {"id": "objects.faucet"},
            },
            "fluids": _configured_fluids(),
        }
    )
    first = _fill_action()
    second = _fill_action()
    second["name"] = "fill-cup-again"
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([first, second])})
    plugin = plugin_factory().create(binding)

    with pytest.raises(PluginContractError, match="referenced by both"):
        await plugin.prepare(
            PluginRuntimeContext(
                run_id,
                plan_digest,
                binding,
                PluginServices({"scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario}),
            )
        )

    assert plugin.state.value == "created"


def test_configured_emitter_claim_is_exclusive_across_mission_instances() -> None:
    first = mission_module.MissionPlugin(_binding())
    second = mission_module.MissionPlugin(_binding())
    keys = mission_module._claim_configured_fluid_emitters(
        first,
        run_id="run-mission-claim",
        emitter_ids=("fill_cup",),
    )
    try:
        with pytest.raises(PluginContractError, match="another Mission consumer"):
            mission_module._claim_configured_fluid_emitters(
                second,
                run_id="run-mission-claim",
                emitter_ids=("fill_cup",),
            )
    finally:
        mission_module._release_configured_fluid_emitters(first, keys)

    second_keys = mission_module._claim_configured_fluid_emitters(
        second,
        run_id="run-mission-claim",
        emitter_ids=("fill_cup",),
    )
    mission_module._release_configured_fluid_emitters(second, second_keys)


@pytest.mark.parametrize("motion_timeout_s", (0.5, 0.6), ids=("over-budget", "equal-budget"))
@pytest.mark.asyncio
async def test_prepare_rejects_overlay_budget_before_runtime_service_acquisition(
    motion_timeout_s: float,
) -> None:
    binding = _binding(
        config={
            "motion_timeout_s": motion_timeout_s,
            "solvers": {
                "arm_solver": {
                    "backend": "curobo",
                    "role": "arm",
                    "config": {
                        "robot_config": {"robot_cfg": {}},
                        "world_filter_radius": 3.0,
                        "publish_model_descriptor": True,
                    },
                }
            },
        }
    )
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            **dict(scenario._values[ScenarioSection.SCENE]),
            "objects": {
                "cup": {"id": "objects.cup"},
                "faucet": {"id": "objects.faucet"},
            },
        }
    )
    scenario._values[ScenarioSection.BEHAVIOR] = freeze(
        {"task": serial_task([_fill_action(renderer="visualization_overlay")])}
    )
    services = PluginServices({"scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario})
    plugin = plugin_factory().create(binding)

    with pytest.raises(
        PluginContractError,
        match="overlay display duration must be shorter than timeout_s",
    ):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))

    assert plugin.state.value == "created"


@pytest.mark.asyncio
async def test_prepare_overlay_skips_fluid_emitters_and_requires_visualization() -> None:
    binding = _binding(
        config={
            "solvers": {
                "arm_solver": {
                    "backend": "curobo",
                    "role": "arm",
                    "config": {
                        "robot_config": {"robot_cfg": {}},
                        "world_filter_radius": 3.0,
                        "publish_model_descriptor": True,
                    },
                }
            }
        }
    )
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            **dict(scenario._values[ScenarioSection.SCENE]),
            "objects": {
                "cup": {"id": "objects.cup"},
                "faucet": {"id": "objects.faucet"},
            },
        }
    )
    action = _fill_action(renderer="visualization_overlay")
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([action])})

    class Planning:
        service_id = PLANNING_CAPTURE_SERVICE_ID

        async def capture(self, *, session_id, geometry=None, timeout=None):
            raise AssertionError((session_id, geometry, timeout))

    services = PluginServices(
        {
            "scene.query": JointScene(_Targets().descriptors), "scenario.read": scenario,
            "run.info": RunClock(scenario),
            "control.targets": _Targets(),
            "control": _Control(),
            "planning.capture": Planning(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    plugin = plugin_factory().create(binding)

    with pytest.raises(PluginContractError, match="visualization"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


def test_no_arm_fluid_uses_fill_pose_target_during_preflight() -> None:
    admitted = admit_behavior_task(freeze({"task": serial_task([_fill_action()])}), task_name="mission")
    assert isinstance(admitted, Ok)
    from fastsim_plugin_mission_test_support.solvers import bind_solver_model
    plugin = bind_solver_model(plugin_factory().create(_binding()))
    scenario = _Scenario("run-mission", "a" * 64)

    navigation_groups, targets = plugin._preflight_targets(
        admitted.value,
        _Targets(),
        scenario.get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )

    assert navigation_groups == {}
    assert set(targets) == {("arm", "arm")}


def test_fluid_capture_target_requires_one_action_local_kinematic_arm() -> None:
    admitted = admit_behavior_task(freeze({"task": serial_task([_fill_action()])}), task_name="mission")
    assert isinstance(admitted, Ok)
    action = admitted.value.units[0]
    fill, dispense = action.motion_list

    plugin = plugin_factory().create(_binding())
    plugin._target_for_motion = lambda _motion: SimpleNamespace(group="arm")
    with pytest.raises(PluginContractError, match="Action-local kinematic source"):
        plugin._fluid_capture_group(replace(action, motion_list=(dispense,)))
    other_fill = replace(fill, name="other-fill")
    assert plugin._fluid_capture_group(replace(action, motion_list=(fill, other_fill, dispense))) == "arm"


@pytest.mark.asyncio
async def test_execute_task_runs_fluid_motion_in_recipe_order(monkeypatch) -> None:
    admitted = admit_behavior_task(freeze({"task": serial_task([_fill_action()])}), task_name="mission")
    assert isinstance(admitted, Ok)
    from fastsim_plugin_mission_test_support.solvers import bind_solver_model
    plugin = bind_solver_model(plugin_factory().create(_binding()))
    timeline: list[str] = []

    class Events:
        service_id = "fastsim.event.publish@1"

        def publish(self, topic: str, payload=None):
            motion = None if payload is None else payload.get("motion")
            timeline.append(topic if motion is None else f"{topic}:{motion}")
            return SimpleNamespace(topic=topic)

    class Client:
        def __init__(self) -> None:
            self.closed = False

        async def close(self) -> None:
            self.closed = True
            timeline.append("client.closed")

    async def submit(*args, **kwargs):
        del args, kwargs
        return mission_module._CapturedMotionOutcome(
            positions=(0.25, 0.5),
            control_observation=None,
            postprocess_payload={"verification_mode": "test"},
            selected_pose_candidate="under-faucet",
        )

    async def liquid_tail(**kwargs) -> None:
        assert kwargs["action_name"] == admitted.value.units[0].name
        assert kwargs["action_ordinal"] == 1
        assert kwargs["motion_name"] == "dispense"
        assert kwargs["motion_ordinal"] == 2
        assert kwargs["target"].actor == "arm"
        assert kwargs["target"].group == "arm"
        timeline.append("liquid.executed")

    plugin._client = Client()
    plugin._events = Events()
    plugin._targets = {
        ("arm", "arm"): SimpleNamespace(
            actor="arm",
            entity_id="robots.arm",
            group="arm",
            joint_ids=("joint1", "joint2"),
            positions=(0.0, 0.0),
            position_units=("rad", "rad"),
        )
    }
    monkeypatch.setattr(plugin, "_submit_captured_motion", submit)
    monkeypatch.setattr(plugin, "_execute_fluid_motion", liquid_tail)

    plugin._target_for_motion = lambda _motion: next(iter(plugin._targets.values()))
    summary = await execute_action_recipes(plugin, admitted.value)

    assert summary.action_count == 1
    assert summary.motion_count == 2
    assert timeline.index("mission.motion.completed:fill") < timeline.index("mission.motion.started:dispense")
    assert timeline.index("mission.motion.started:dispense") < timeline.index("liquid.executed")
    assert timeline.index("liquid.executed") < timeline.index("mission.motion.completed:dispense")
    assert timeline.index("mission.motion.completed:dispense") < timeline.index("mission.action.completed")
