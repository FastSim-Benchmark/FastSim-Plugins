from __future__ import annotations

import asyncio
from dataclasses import dataclass, field, replace

import pytest
from fastsim.runtime import FluidEmitterRequest, FluidEmitterState, FluidEmitterStatus

from fastsim_plugin_mission.task.effects.fluid import (
    FluidCompletionBudget,
    FluidEffectCleanupOutcome,
    FluidEffectErrorCode,
    FluidEffectExecutionError,
    FluidEffectRenderer,
    FluidEffectRunner,
    FluidEffectVerification,
    FluidSource,
    FluidSourceKind,
    VisualFillEffect,
    compile_visual_fill_effect,
    compile_visualization_overlay_effect,
    decode_visual_fill_effect,
    encode_visual_fill_effect,
)
from fastsim_plugin_mission.task.errors import ConfigurationError


def _effect(
    *,
    source: FluidSource | None = None,
    completion: FluidCompletionBudget | None = None,
) -> VisualFillEffect:
    return VisualFillEffect(
        verification=FluidEffectVerification.VISUAL_ONLY,
        renderer=FluidEffectRenderer.PARTICLE_EMITTER,
        receiver_alias="cup",
        source=source or FluidSource(kind=FluidSourceKind.WORLD, position_m=(1.0, 2.0, 3.0)),
        fluid_id="water",
        rate_ml_s=40.0,
        completion=completion or FluidCompletionBudget(volume_ml=20.0),
        speed_m_s=0.35,
        spread_radius_m=0.008,
        spray_half_angle_deg=4.0,
        seed=17,
    )


def _plan(*, completion: FluidCompletionBudget | None = None):
    return compile_visual_fill_effect(
        _effect(completion=completion),
        operation_scope="task.fill-cup.action-3",
        entity_aliases={"cup": "objects.cup", "faucet": "objects.faucet"},
    )


def _status(
    plan,
    *,
    emitter_id: str | None = None,
    state: FluidEmitterState = FluidEmitterState.PAUSED,
    generation: int = 7,
    started_tick: int = 100,
    emitted_particles: int = 0,
    reserved_particles: int = 4,
    emitted_volume_ml: float = 0.0,
    flowing: bool | None = None,
    stop_reason: str | None = None,
) -> FluidEmitterStatus:
    return FluidEmitterStatus(
        emitter_id=plan.operation_id if emitter_id is None else emitter_id,
        fluid_id=plan.request.fluid_id,
        state=state,
        generation=generation,
        started_tick=started_tick,
        emitted_particles=emitted_particles,
        reserved_particles=reserved_particles,
        emitted_volume_ml=emitted_volume_ml,
        flowing=state is FluidEmitterState.ACTIVE if flowing is None else flowing,
        stop_reason=stop_reason,
    )


@dataclass
class _AdvancingClock:
    now: float = 0.0
    waits: list[float] = field(default_factory=list)

    def monotonic(self) -> float:
        return self.now

    async def wait(self, delay_s: float) -> None:
        self.waits.append(delay_s)
        self.now += delay_s


@dataclass
class _BlockingClock:
    entered: asyncio.Event = field(default_factory=asyncio.Event)

    def monotonic(self) -> float:
        return 0.0

    async def wait(self, delay_s: float) -> None:
        del delay_s
        self.entered.set()
        await asyncio.Event().wait()


@dataclass
class _FluidService:
    start_status: FluidEmitterStatus
    polled: list[FluidEmitterStatus] = field(default_factory=list)
    missing_before_start: bool = True
    started: list[FluidEmitterRequest] = field(default_factory=list)
    status_ids: list[str] = field(default_factory=list)
    stopped: list[str] = field(default_factory=list)
    enabled: list[tuple[str, bool]] = field(default_factory=list)
    current: FluidEmitterStatus | None = None
    activation_status: FluidEmitterStatus | None = None
    pause_status: FluidEmitterStatus | None = None

    def start(self, request: FluidEmitterRequest) -> FluidEmitterStatus:
        self.started.append(request)
        self.current = self.start_status
        return self.start_status

    def status(self, emitter_id: str) -> FluidEmitterStatus:
        self.status_ids.append(emitter_id)
        if self.missing_before_start and not self.started:
            raise KeyError(emitter_id)
        if self.polled:
            self.current = self.polled.pop(0)
        assert self.current is not None
        return self.current

    def stop(self, emitter_id: str) -> FluidEmitterStatus:
        self.stopped.append(emitter_id)
        current = self.current or self.start_status
        return FluidEmitterStatus(
            emitter_id=emitter_id,
            fluid_id=current.fluid_id,
            state=FluidEmitterState.STOPPED,
            generation=current.generation,
            started_tick=current.started_tick,
            emitted_particles=current.emitted_particles,
            reserved_particles=current.reserved_particles,
            emitted_volume_ml=current.emitted_volume_ml,
            flowing=False,
            stop_reason="requested",
        )

    def set_enabled(self, emitter_id: str, enabled: bool) -> FluidEmitterStatus:
        self.enabled.append((emitter_id, enabled))
        current = self.current or self.start_status
        if not enabled and self.pause_status is not None:
            self.current = self.pause_status
        elif enabled and self.activation_status is not None:
            self.current = self.activation_status
        else:
            self.current = replace(
                current,
                state=FluidEmitterState.ACTIVE if enabled else FluidEmitterState.PAUSED,
                flowing=enabled,
                stop_reason=None,
            )
        return self.current


async def _authorize(
    status: FluidEmitterStatus,
    activate,
) -> FluidEmitterStatus:
    if status.state is FluidEmitterState.PAUSED:
        return activate(status.generation)
    return status


@pytest.mark.parametrize(
    ("source", "expected_parent", "expected_link"),
    [
        (FluidSource(kind=FluidSourceKind.WORLD, position_m=(1.0, 2.0, 3.0)), None, None),
        (
            FluidSource(
                kind=FluidSourceKind.ENTITY,
                entity_alias="faucet",
                position_m=(0.0, 0.0, -0.04),
                inherit_velocity=True,
            ),
            "objects.faucet",
            None,
        ),
        (
            FluidSource(
                kind=FluidSourceKind.LINK,
                entity_alias="faucet",
                link_name="spout",
                inherit_velocity=True,
            ),
            "objects.faucet",
            "spout",
        ),
    ],
)
def test_compile_is_deterministic_for_world_entity_and_link_sources(
    source: FluidSource,
    expected_parent: str | None,
    expected_link: str | None,
) -> None:
    effect = _effect(source=source)
    aliases = {"cup": "objects.cup", "faucet": "objects.faucet"}
    first = compile_visual_fill_effect(effect, operation_scope="mission.fill.3", entity_aliases=aliases)
    second = compile_visual_fill_effect(effect, operation_scope="mission.fill.3", entity_aliases=aliases)

    assert first == second
    assert first.operation_id == f"mission-fluid-{first.digest_sha256[:32]}"
    assert first.receiver_entity_id == "objects.cup"
    assert first.request.emitter_id == first.operation_id
    assert first.request.fluid_id == "fluids.water"
    assert first.request.flow_rate_ml_s == 40.0
    assert first.request.enabled is False
    assert first.request.rate_particles_s is None
    assert first.request.volume_ml == 20.0
    assert first.request.duration_s is None
    assert first.request.particle_count is None
    if expected_parent is None:
        assert first.request.attachment is None
    else:
        assert first.request.attachment is not None
        assert first.request.attachment.parent == expected_parent
        assert first.request.attachment.link_name == expected_link


def test_decode_and_encode_preserve_explicit_visual_only_contract() -> None:
    raw = {
        "verification": "visual_only",
        "renderer": "particle_emitter",
        "receiver": "cup",
        "source": {
            "kind": "link",
            "entity": "faucet",
            "link": "spout",
            "position_m": [0.0, 0.0, -0.04],
            "direction": [0.0, 0.0, -1.0],
            "inherit_velocity": True,
        },
        "fluid": "water",
        "rate_ml_s": 50,
        "duration_s": 0.4,
    }

    decoded = decode_visual_fill_effect(raw)
    encoded = encode_visual_fill_effect(decoded)

    assert encoded["verification"] == "visual_only"
    assert encoded["renderer"] == "particle_emitter"
    assert encoded["fluid"] == "fluids.water"
    assert encoded["duration_s"] == 0.4
    assert "volume_ml" not in encoded
    assert encoded["source"] == {
        "kind": "link",
        "position_m": [0.0, 0.0, -0.04],
        "direction": [0.0, 0.0, -1.0],
        "orientation_xyzw": [0.0, 0.0, 0.0, 1.0],
        "inherit_velocity": True,
        "entity": "faucet",
        "link": "spout",
    }


def test_overlay_compilation_is_stable_and_uses_requested_volume_as_display_time() -> None:
    effect = replace(_effect(), renderer=FluidEffectRenderer.VISUALIZATION_OVERLAY)
    aliases = {"cup": "objects.cup"}

    first = compile_visualization_overlay_effect(
        effect,
        operation_scope="mission.fill.3",
        entity_aliases=aliases,
    )
    second = compile_visualization_overlay_effect(
        effect,
        operation_scope="mission.fill.3",
        entity_aliases=aliases,
    )

    assert first == second
    assert first.operation_id == f"mission-fluid-{first.digest_sha256[:32]}"
    assert first.receiver_entity_id == "objects.cup"
    assert first.source_entity_id is None
    assert first.fluid_label == "water"
    assert first.display_duration_s == pytest.approx(0.5)
    with pytest.raises(ValueError, match="particle_emitter"):
        compile_visual_fill_effect(
            effect,
            operation_scope="mission.fill.3",
            entity_aliases=aliases,
        )


@pytest.mark.parametrize(
    "raw",
    [
        {
            "verification": "physical_volume",
            "receiver": "cup",
            "source": {"kind": "world"},
            "fluid": "water",
            "rate_ml_s": 20,
            "volume_ml": 10,
        },
        {
            "verification": "visual_only",
            "renderer": "particle_emitter",
            "receiver": "cup",
            "source": {"kind": "world"},
            "fluid": "water",
            "rate_ml_s": 20,
            "volume_ml": 10,
            "duration_s": 1,
        },
        {
            "verification": "visual_only",
            "renderer": "particle_emitter",
            "receiver": "cup",
            "source": {"kind": "world"},
            "fluid": "water",
            "rate_ml_s": float("nan"),
            "particle_count": 10,
        },
        {
            "verification": "visual_only",
            "renderer": "particle_emitter",
            "receiver": "cup",
            "source": {"kind": "link", "link": "spout"},
            "fluid": "water",
            "rate_ml_s": 20,
            "particle_count": 10,
        },
        {
            "verification": "visual_only",
            "renderer": "particle_emitter",
            "receiver": "cup",
            "source": {"kind": "world"},
            "fluid": "water",
            "rate_ml_s": 20,
            "particle_count": 10,
            "actual_volume_probe": True,
        },
    ],
)
def test_decode_rejects_ambiguous_non_finite_or_non_visual_config(raw: object) -> None:
    with pytest.raises(ConfigurationError):
        decode_visual_fill_effect(raw)


@pytest.mark.asyncio
async def test_runner_settles_and_reuses_idempotent_receipt() -> None:
    plan = _plan()
    service = _FluidService(
        _status(plan),
        polled=[
            _status(
                plan,
                state=FluidEmitterState.ACTIVE,
                emitted_particles=2,
                emitted_volume_ml=10.0,
            ),
            _status(
                plan,
                state=FluidEmitterState.COMPLETED,
                emitted_particles=4,
                emitted_volume_ml=20.0,
                stop_reason="volume_limit_reached",
            ),
        ],
    )
    clock = _AdvancingClock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.1)

    started: list[FluidEmitterStatus] = []
    receipt = await runner.execute(plan, timeout_s=1.0, authorize=_authorize, on_started=started.append)
    again = await runner.execute(plan, timeout_s=1.0, authorize=_authorize, on_started=started.append)

    assert receipt == again
    assert receipt.operation_id == plan.operation_id
    assert receipt.receiver_entity_id == "objects.cup"
    assert receipt.emitted_particles == 4
    assert receipt.emitted_volume_ml == 20.0
    assert service.started == [plan.request]
    assert service.stopped == []
    assert service.enabled == [(plan.operation_id, True)]
    assert [status.state for status in started] == [
        FluidEmitterState.ACTIVE,
        FluidEmitterState.COMPLETED,
    ]
    assert clock.waits == [0.1, 0.1]


@pytest.mark.asyncio
async def test_runner_replays_when_physical_restore_removed_cached_emitter() -> None:
    plan = _plan()
    terminal = _status(
        plan,
        state=FluidEmitterState.COMPLETED,
        emitted_particles=4,
        emitted_volume_ml=20.0,
        stop_reason="volume_limit_reached",
    )
    service = _FluidService(_status(plan), polled=[terminal])
    runner = FluidEffectRunner(service, clock=_AdvancingClock(), poll_interval_s=0.1)

    first = await runner.execute(plan, timeout_s=1.0, authorize=_authorize)
    service.started.clear()
    service.missing_before_start = True
    service.current = None
    service.polled = [terminal]

    replayed = await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert replayed == first
    assert service.started == [plan.request]


@pytest.mark.asyncio
async def test_runner_fails_closed_on_identity_mismatch_and_stops() -> None:
    plan = _plan()
    service = _FluidService(_status(plan, emitter_id="mission-fluid-wrong"))
    runner = FluidEffectRunner(service, clock=_AdvancingClock())

    with pytest.raises(FluidEffectExecutionError) as raised:
        await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert raised.value.code is FluidEffectErrorCode.IDENTITY_MISMATCH
    assert service.stopped == [plan.operation_id]


@pytest.mark.parametrize(
    ("polled", "code"),
    [
        ({"generation": 8}, FluidEffectErrorCode.GENERATION_CHANGED),
        (
            {"emitted_particles": 1, "emitted_volume_ml": 4.0},
            FluidEffectErrorCode.COUNTER_REGRESSION,
        ),
    ],
)
@pytest.mark.asyncio
async def test_runner_rejects_generation_change_and_counter_regression(polled: dict[str, object], code) -> None:
    plan = _plan()
    initial = _status(plan)
    service = _FluidService(
        initial,
        polled=[
            _status(
                plan,
                state=FluidEmitterState.ACTIVE,
                emitted_particles=2,
                emitted_volume_ml=10.0,
            ),
            _status(plan, state=FluidEmitterState.ACTIVE, **polled),
        ],
    )
    runner = FluidEffectRunner(service, clock=_AdvancingClock(), poll_interval_s=0.1)

    with pytest.raises(FluidEffectExecutionError) as raised:
        await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert raised.value.code is code
    assert service.stopped == [plan.operation_id]


@pytest.mark.asyncio
async def test_runner_times_out_at_a_fake_clock_boundary_and_stops() -> None:
    plan = _plan()
    service = _FluidService(_status(plan))
    clock = _AdvancingClock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.25)

    with pytest.raises(FluidEffectExecutionError) as raised:
        await runner.execute(plan, timeout_s=0.5, authorize=_authorize)

    assert raised.value.code is FluidEffectErrorCode.TIMEOUT
    assert clock.waits == [0.25, 0.25]
    assert service.stopped == [plan.operation_id]


@pytest.mark.asyncio
async def test_runner_cancellation_always_stops_the_emitter() -> None:
    plan = _plan(completion=FluidCompletionBudget(particle_count=4))
    service = _FluidService(_status(plan))
    clock = _BlockingClock()
    runner = FluidEffectRunner(service, clock=clock)

    task = asyncio.create_task(runner.execute(plan, timeout_s=1.0, authorize=_authorize))
    await clock.entered.wait()
    task.cancel()

    with pytest.raises(asyncio.CancelledError):
        await task
    assert service.stopped == [plan.operation_id]


@pytest.mark.asyncio
async def test_runner_records_non_terminal_stop_as_cleanup_failure_note() -> None:
    plan = _plan()
    service = _FluidService(start_status=_status(plan))
    clock = _AdvancingClock()
    runner = FluidEffectRunner(service, clock=clock, poll_interval_s=0.05)

    def invalid_stop(emitter_id: str) -> FluidEmitterStatus:
        service.stopped.append(emitter_id)
        return _status(plan, state=FluidEmitterState.ACTIVE)

    service.stop = invalid_stop  # type: ignore[method-assign]
    cleanup: list[FluidEffectCleanupOutcome] = []
    with pytest.raises(FluidEffectExecutionError, match="did not settle") as caught:
        await runner.execute(
            plan,
            timeout_s=0.1,
            authorize=_authorize,
            on_cleanup=cleanup.append,
        )

    assert service.stopped == [plan.operation_id]
    assert any("stop also failed" in note for note in caught.value.__notes__)
    assert cleanup == [
        FluidEffectCleanupOutcome(
            attempted=True,
            verified=False,
            error_type="FluidEffectExecutionError",
            message=f"{plan.operation_id}: fluid emitter stop did not return a terminal non-flowing status",
        )
    ]


@pytest.mark.asyncio
async def test_runner_rejects_terminal_receipt_that_did_not_consume_reserved_budget() -> None:
    plan = _plan()
    service = _FluidService(
        start_status=_status(plan),
        polled=[
            _status(
                plan,
                state=FluidEmitterState.COMPLETED,
                emitted_particles=3,
                reserved_particles=4,
                emitted_volume_ml=15.0,
                stop_reason="volume_limit_reached",
            )
        ],
    )
    runner = FluidEffectRunner(service, clock=_AdvancingClock(), poll_interval_s=0.01)

    with pytest.raises(FluidEffectExecutionError, match="complete reserved particle budget"):
        await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert service.stopped == [plan.operation_id]


@pytest.mark.asyncio
async def test_runner_accepts_volume_quantization_within_one_particle() -> None:
    plan = _plan()
    service = _FluidService(
        start_status=_status(plan, reserved_particles=3),
        polled=[
            _status(
                plan,
                state=FluidEmitterState.COMPLETED,
                emitted_particles=3,
                reserved_particles=3,
                emitted_volume_ml=18.0,
                stop_reason="volume_limit_reached",
            )
        ],
    )
    runner = FluidEffectRunner(service, clock=_AdvancingClock(), poll_interval_s=0.01)

    receipt = await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert receipt.emitted_volume_ml == 18.0


@pytest.mark.asyncio
async def test_runner_rejects_and_stops_an_unowned_existing_active_emitter() -> None:
    plan = _plan()
    active = _status(plan, state=FluidEmitterState.ACTIVE)
    service = _FluidService(
        start_status=_status(plan),
        missing_before_start=False,
        current=active,
    )
    runner = FluidEffectRunner(service, clock=_AdvancingClock())
    cleanup: list[FluidEffectCleanupOutcome] = []

    with pytest.raises(FluidEffectExecutionError, match="not owned") as caught:
        await runner.execute(
            plan,
            timeout_s=1.0,
            authorize=_authorize,
            on_cleanup=cleanup.append,
        )

    assert caught.value.code is FluidEffectErrorCode.IDENTITY_MISMATCH
    assert service.started == []
    assert service.stopped == [plan.operation_id]
    assert cleanup[0].verified is True
    assert cleanup[0].status is not None
    assert cleanup[0].status.state is FluidEmitterState.STOPPED


@pytest.mark.asyncio
async def test_runner_does_not_mutate_an_unowned_terminal_emitter() -> None:
    plan = _plan()
    completed = _status(
        plan,
        state=FluidEmitterState.COMPLETED,
        emitted_particles=4,
        emitted_volume_ml=20.0,
        stop_reason="volume_limit_reached",
    )
    service = _FluidService(
        start_status=_status(plan),
        missing_before_start=False,
        current=completed,
    )
    runner = FluidEffectRunner(service, clock=_AdvancingClock())
    cleanup: list[FluidEffectCleanupOutcome] = []

    with pytest.raises(FluidEffectExecutionError, match="not owned"):
        await runner.execute(
            plan,
            timeout_s=1.0,
            authorize=_authorize,
            on_cleanup=cleanup.append,
        )

    assert service.stopped == []
    assert cleanup == [
        FluidEffectCleanupOutcome(
            attempted=False,
            verified=False,
            error_type="not_locally_owned",
            message="Mission did not stop an emitter without local ownership",
        )
    ]


@pytest.mark.asyncio
async def test_runner_rejects_capture_generation_before_activation_and_stops() -> None:
    plan = _plan()
    service = _FluidService(_status(plan))
    runner = FluidEffectRunner(service, clock=_AdvancingClock())

    async def wrong_generation(status, activate):
        return activate(status.generation + 1)

    with pytest.raises(FluidEffectExecutionError) as caught:
        await runner.execute(plan, timeout_s=1.0, authorize=wrong_generation)

    assert caught.value.code is FluidEffectErrorCode.GENERATION_CHANGED
    assert service.enabled == []
    assert service.stopped == [plan.operation_id]


@pytest.mark.parametrize(
    ("activation_status", "code"),
    [
        (_status(_plan(), state=FluidEmitterState.PAUSED), FluidEffectErrorCode.INVALID_STATUS),
        (
            _status(
                _plan(),
                state=FluidEmitterState.ACTIVE,
                emitted_particles=1,
                emitted_volume_ml=5.0,
            ),
            FluidEffectErrorCode.IDENTITY_MISMATCH,
        ),
    ],
)
@pytest.mark.asyncio
async def test_runner_rejects_invalid_activation_state_or_counter_change(
    activation_status: FluidEmitterStatus,
    code: FluidEffectErrorCode,
) -> None:
    plan = _plan()
    service = _FluidService(_status(plan), activation_status=activation_status)
    runner = FluidEffectRunner(service, clock=_AdvancingClock())

    with pytest.raises(FluidEffectExecutionError) as caught:
        await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert caught.value.code is code
    assert service.enabled == [(plan.operation_id, True)]
    assert service.stopped == [plan.operation_id]


@pytest.mark.asyncio
async def test_runner_capture_failure_stops_zero_counter_paused_reservation() -> None:
    plan = _plan()
    service = _FluidService(_status(plan))
    runner = FluidEffectRunner(service, clock=_AdvancingClock())
    cleanup: list[FluidEffectCleanupOutcome] = []
    original = RuntimeError("capture failed")

    async def fail_capture(status, activate):
        del status, activate
        raise original

    with pytest.raises(RuntimeError) as caught:
        await runner.execute(
            plan,
            timeout_s=1.0,
            authorize=fail_capture,
            on_cleanup=cleanup.append,
        )

    assert caught.value is original
    assert service.enabled == []
    assert service.stopped == [plan.operation_id]
    assert cleanup[0].verified is True
    assert cleanup[0].status is not None
    assert cleanup[0].status.emitted_particles == 0
    assert cleanup[0].status.emitted_volume_ml == 0.0


@pytest.mark.asyncio
async def test_runner_rejects_counter_change_during_synchronous_resume_pause() -> None:
    plan = _plan()
    service = _FluidService(_status(plan))
    runner = FluidEffectRunner(service, clock=_AdvancingClock())

    def non_terminal_stop(emitter_id: str) -> FluidEmitterStatus:
        service.stopped.append(emitter_id)
        assert service.current is not None
        service.current = replace(
            service.current,
            state=FluidEmitterState.ACTIVE,
            flowing=True,
            stop_reason=None,
        )
        return service.current

    service.stop = non_terminal_stop  # type: ignore[method-assign]
    original = RuntimeError("abort after activation")

    def fail_started(status: FluidEmitterStatus) -> None:
        del status
        raise original

    with pytest.raises(RuntimeError) as first:
        await runner.execute(
            plan,
            timeout_s=1.0,
            authorize=_authorize,
            on_started=fail_started,
        )
    assert first.value is original

    service.pause_status = _status(
        plan,
        emitted_particles=1,
        emitted_volume_ml=5.0,
    )
    with pytest.raises(FluidEffectExecutionError) as second:
        await runner.execute(plan, timeout_s=1.0, authorize=_authorize)

    assert second.value.code is FluidEffectErrorCode.IDENTITY_MISMATCH
    assert "synchronous pause changed" in second.value.message
