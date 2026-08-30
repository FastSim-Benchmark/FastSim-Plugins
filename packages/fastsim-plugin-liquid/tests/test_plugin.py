from __future__ import annotations

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.runtime import (
    FluidEmitterState,
    FluidEmitterStatus,
    FluidReservoirStatus,
    FluidTriggerMode,
)

from fastsim_plugin_liquid.factory import plugin_factory


class _FluidService:
    service_id = "fastsim.fluid.emitters@1"

    def __init__(
        self,
        *,
        fail_start: str | None = None,
        wrong_start_id: str | None = None,
        wrong_reservoir_id: bool = False,
        wrong_reservoir_remaining: float | None = None,
        generation: int = 1,
        reservoir_generations: dict[str, int] | None = None,
    ) -> None:
        self.reservoirs = []
        self.reservoir_specs = {}
        self.reservoir_remaining = {}
        self.requests = []
        self.registered = {}
        self.statuses = {}
        self.status_calls = []
        self.enabled_calls = []
        self.stopped = []
        self.fail_start = fail_start
        self.wrong_start_id = wrong_start_id
        self.wrong_reservoir_id = wrong_reservoir_id
        self.wrong_reservoir_remaining = wrong_reservoir_remaining
        self.generation = generation
        self.reservoir_generations = reservoir_generations or {}
        self.stop_errors_once = {}
        self.nonterminal_stops_once = set()
        self.status_overrides = {}
        self.enabled_overrides = {}

    def create_reservoir(self, spec):
        self.reservoirs.append(spec)
        self.reservoir_specs[spec.reservoir_id] = spec
        self.reservoir_remaining[spec.reservoir_id] = spec.initial_volume_ml
        return FluidReservoirStatus(
            "wrong-reservoir" if self.wrong_reservoir_id else spec.reservoir_id,
            spec.fluid_id,
            self.reservoir_generations.get(spec.reservoir_id, self.generation),
            spec.capacity_ml,
            spec.initial_volume_ml,
            (spec.initial_volume_ml if self.wrong_reservoir_remaining is None else self.wrong_reservoir_remaining),
        )

    def reservoir_status(self, reservoir_id):
        try:
            spec = self.reservoir_specs[reservoir_id]
        except KeyError:
            raise KeyError(f"unknown fluid reservoir: {reservoir_id}") from None
        return FluidReservoirStatus(
            reservoir_id,
            spec.fluid_id,
            self.generation,
            spec.capacity_ml,
            spec.initial_volume_ml,
            self.reservoir_remaining[reservoir_id],
        )

    def start(self, request):
        self.requests.append(request)
        self.registered[request.emitter_id] = request
        status = self._new_status(request, enabled=request.enabled)
        self.statuses[request.emitter_id] = status
        if request.emitter_id == self.fail_start:
            raise RuntimeError("injected emitter start failure")
        if request.emitter_id == self.wrong_start_id:
            return replace(status, emitter_id="wrong-emitter")
        return status

    def stop(self, emitter_id):
        self.stopped.append(emitter_id)
        error = self.stop_errors_once.pop(emitter_id, None)
        if error is not None:
            raise error
        try:
            status = self.statuses[emitter_id]
        except KeyError:
            raise KeyError(f"unknown fluid emitter: {emitter_id}") from None
        if emitter_id in self.nonterminal_stops_once:
            self.nonterminal_stops_once.remove(emitter_id)
            return status
        status = replace(
            status,
            state=FluidEmitterState.STOPPED,
            flowing=False,
            stop_reason="requested",
        )
        self.statuses[emitter_id] = status
        return status

    def status(self, emitter_id):
        self.status_calls.append(emitter_id)
        try:
            status = self.statuses[emitter_id]
        except KeyError:
            raise KeyError(f"unknown fluid emitter: {emitter_id}") from None
        return self.status_overrides.get(emitter_id, status)

    def set_enabled(self, emitter_id, enabled):
        self.enabled_calls.append((emitter_id, enabled))
        try:
            request = self.registered[emitter_id]
            previous = self.statuses[emitter_id]
        except KeyError:
            raise KeyError(f"unknown fluid emitter: {emitter_id}") from None
        request = replace(request, enabled=enabled)
        self.registered[emitter_id] = request
        if not enabled:
            state = FluidEmitterState.PAUSED
        elif request.trigger.mode is FluidTriggerMode.MANUAL:
            state = FluidEmitterState.ACTIVE
        else:
            state = FluidEmitterState.ARMED
        status = replace(
            previous,
            state=state,
            flowing=state is FluidEmitterState.ACTIVE,
            stop_reason=None,
        )
        self.statuses[emitter_id] = status
        return self.enabled_overrides.get(emitter_id, status)

    def reset_generation(self, generation, *, missing_ids=None):
        self.generation = generation
        if missing_ids is None:
            self.registered.clear()
            self.statuses.clear()
        else:
            for emitter_id in missing_ids:
                self.registered.pop(emitter_id, None)
                self.statuses.pop(emitter_id, None)
        for reservoir_id, spec in self.reservoir_specs.items():
            self.reservoir_remaining[reservoir_id] = spec.initial_volume_ml

    def _new_status(self, request, *, enabled):
        if not enabled:
            state = FluidEmitterState.PAUSED
        elif request.trigger.mode is FluidTriggerMode.MANUAL:
            state = FluidEmitterState.ACTIVE
        else:
            state = FluidEmitterState.ARMED
        remaining = None if request.reservoir_id is None else self.reservoir_remaining[request.reservoir_id]
        return FluidEmitterStatus(
            request.emitter_id,
            request.fluid_id,
            state,
            self.generation,
            0,
            0,
            10,
            0.0,
            state is FluidEmitterState.ACTIVE,
            request.reservoir_id,
            remaining,
            None,
        )


class _Services:
    def __init__(self, service) -> None:
        self.service = service

    def require(self, name):
        assert name == "fluid.emitters"
        return self.service


def _binding(config):
    return SimpleNamespace(
        plugin_id="plugin://fastsim/liquid",
        plugin_version="0.1.1",
        role="extension",
        config=config,
    )


async def _prepared_plugin(config, service):
    binding = _binding(config)
    plugin = plugin_factory().create(binding)
    await plugin.prepare(SimpleNamespace(binding=binding, services=_Services(service)))
    return plugin


def _manual_config(*emitter_ids, reservoir=False):
    reservoir_id = "water" if reservoir else None
    return {
        "reservoirs": ({"water": {"fluid": "water", "capacity_ml": 100, "initial_volume_ml": 80}} if reservoir else {}),
        "emitters": {
            emitter_id: {
                "fluid": "water",
                "enabled": False,
                **({"reservoir": reservoir_id} if reservoir_id is not None else {}),
                "flow": {"rate_particles_s": 10, "particle_count": 10},
            }
            for emitter_id in emitter_ids
        },
    }


@pytest.mark.asyncio
async def test_declarative_kettle_creates_reservoir_and_bound_gravity_emitter() -> None:
    config = {
        "reservoirs": {"kettle_water": {"fluid": "water", "capacity_ml": 700, "initial_volume_ml": 500}},
        "emitters": {
            "kettle_spout": {
                "fluid": "water",
                "bind": {"entity": "robots.pour_arm", "link": "kettle_link"},
                "position_m": [0.18, 0.0, 0.12],
                "direction": [1.0, 0.0, 0.0],
                "reservoir": "kettle_water",
                "flow": {
                    "rate_ml_s": 45,
                    "speed_m_s": 0.35,
                    "spread_radius_m": 0.008,
                    "spray_half_angle_deg": 24,
                },
                "trigger": {"mode": "gravity_pour", "start_angle_deg": 30, "stop_angle_deg": 40},
            }
        },
    }
    service = _FluidService()
    plugin = await _prepared_plugin(config, service)
    await plugin.start()

    assert service.reservoirs[0].fluid_id == "fluids.water"
    request = service.requests[0]
    assert request.attachment.parent == "robots.pour_arm"
    assert request.attachment.link_name == "kettle_link"
    assert request.reservoir_id == "kettle_water"
    assert request.flow_rate_ml_s == 45.0
    assert request.spray_half_angle_rad == pytest.approx(math.radians(24.0))
    assert request.trigger.mode.value == "gravity_pour"

    await plugin.close()
    assert service.stopped == ["kettle_spout"]


@pytest.mark.asyncio
async def test_paused_manual_emitter_supports_bounded_start_pause_status_and_stop() -> None:
    config = {
        "reservoirs": {},
        "emitters": {
            "cup_faucet": {
                "fluid": "water",
                "position_m": [0.0, 0.0, 0.8],
                "direction": [0.0, 0.0, -1.0],
                "enabled": False,
                "trigger": "manual",
                "flow": {"rate_ml_s": 60, "volume_ml": 20, "speed_m_s": 0.35},
            }
        },
    }
    service = _FluidService()
    plugin = await _prepared_plugin(config, service)

    with pytest.raises(RuntimeError, match="must be started"):
        plugin.start_emitter("cup_faucet")

    await plugin.start()
    assert service.requests[0].enabled is False
    assert plugin.emitter_status("cup_faucet").state is FluidEmitterState.PAUSED

    started = plugin.start_emitter("cup_faucet")
    assert started.state is FluidEmitterState.ACTIVE
    assert started.flowing is True
    assert service.enabled_calls == [("cup_faucet", True)]

    paused = plugin.pause_emitter("cup_faucet")
    assert paused.state is FluidEmitterState.PAUSED
    assert paused.flowing is False

    stopped = plugin.stop_emitter("cup_faucet")
    assert stopped.state is FluidEmitterState.STOPPED
    assert stopped.stop_reason == "requested"
    calls_before_close = len(service.stopped)
    await plugin.close()
    await plugin.close()
    assert len(service.stopped) == calls_before_close + 1


@pytest.mark.asyncio
async def test_complete_start_rollback_consumes_instance_and_only_close_remains() -> None:
    config = {
        "reservoirs": {},
        "emitters": {
            "first": {
                "fluid": "water",
                "enabled": False,
                "flow": {"rate_particles_s": 10, "particle_count": 5},
            },
            "second": {
                "fluid": "water",
                "enabled": False,
                "flow": {"rate_particles_s": 10, "particle_count": 5},
            },
        },
    }
    service = _FluidService(fail_start="second")
    plugin = await _prepared_plugin(config, service)

    with pytest.raises(RuntimeError, match="injected emitter start failure"):
        await plugin.start()

    assert service.stopped == ["second", "first"]
    request_count = len(service.requests)
    with pytest.raises(RuntimeError, match="registered exactly once"):
        await plugin.start()
    assert len(service.requests) == request_count
    assert service.stopped == ["second", "first"]
    with pytest.raises(RuntimeError, match="must be started"):
        plugin.emitter_status("first")
    await plugin.close()
    await plugin.close()
    assert service.stopped == ["second", "first"]


@pytest.mark.asyncio
async def test_incomplete_start_rollback_is_grouped_and_close_retries_only_pending_ids() -> None:
    service = _FluidService(fail_start="second")
    service.nonterminal_stops_once.add("second")
    plugin = await _prepared_plugin(_manual_config("first", "second"), service)

    with pytest.raises(ExceptionGroup, match="rollback was incomplete") as raised:
        await plugin.start()

    assert isinstance(raised.value.exceptions[0], RuntimeError)
    assert "injected emitter start failure" in str(raised.value.exceptions[0])
    assert "non-terminal stop status" in str(raised.value.exceptions[1])
    assert service.stopped == ["second", "first"]

    await plugin.close()
    await plugin.close()
    assert service.stopped == ["second", "first", "second"]


@pytest.mark.asyncio
async def test_close_failure_retains_pending_id_for_one_bounded_retry() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap"), service)
    await plugin.start()
    service.stop_errors_once["tap"] = RuntimeError("transient stop failure")

    with pytest.raises(ExceptionGroup, match="failed to stop"):
        await plugin.stop("test")

    await plugin.close()
    await plugin.close()
    assert service.stopped == ["tap", "tap"]


@pytest.mark.asyncio
async def test_mismatched_start_identity_fails_closed_and_cleans_registered_id() -> None:
    config = {
        "reservoirs": {},
        "emitters": {
            "faucet": {
                "fluid": "water",
                "enabled": False,
                "flow": {"rate_particles_s": 10, "particle_count": 5},
            }
        },
    }
    service = _FluidService(wrong_start_id="faucet")
    plugin = await _prepared_plugin(config, service)

    with pytest.raises(RuntimeError, match="returned ID 'wrong-emitter'; expected 'faucet'"):
        await plugin.start()

    assert service.stopped == ["faucet"]
    await plugin.close()


@pytest.mark.asyncio
async def test_unknown_configured_emitter_is_rejected_without_service_call() -> None:
    config = {
        "reservoirs": {},
        "emitters": {
            "known": {
                "fluid": "water",
                "enabled": False,
                "flow": {"rate_particles_s": 10, "particle_count": 5},
            }
        },
    }
    service = _FluidService()
    plugin = await _prepared_plugin(config, service)
    await plugin.start()

    with pytest.raises(KeyError, match="unknown configured fluid emitter"):
        plugin.emitter_status("unknown")

    assert service.status_calls == []
    await plugin.close()


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("field", "value", "message"),
    (
        ("started_tick", 1, "changed started_tick"),
        ("reserved_particles", 11, "changed reserved_particles"),
    ),
)
async def test_status_rejects_changed_schedule_identity(field, value, message) -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap"), service)
    await plugin.start()
    service.status_overrides["tap"] = replace(service.statuses["tap"], **{field: value})

    with pytest.raises(RuntimeError, match=message):
        plugin.emitter_status("tap")

    await plugin.close()


@pytest.mark.asyncio
async def test_status_counters_and_reservoir_volume_are_monotonic_and_terminal_is_absorbing() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap", reservoir=True), service)
    await plugin.start()

    progressed = replace(
        service.statuses["tap"],
        emitted_particles=5,
        emitted_volume_ml=5.0,
        reservoir_remaining_ml=70.0,
    )
    service.statuses["tap"] = progressed
    assert plugin.emitter_status("tap") == progressed

    service.status_overrides["tap"] = replace(progressed, emitted_particles=4)
    with pytest.raises(RuntimeError, match="emitted_particles moved backwards"):
        plugin.emitter_status("tap")
    service.status_overrides["tap"] = replace(progressed, emitted_volume_ml=4.0)
    with pytest.raises(RuntimeError, match="emitted_volume_ml moved backwards"):
        plugin.emitter_status("tap")
    service.status_overrides["tap"] = replace(progressed, reservoir_remaining_ml=71.0)
    with pytest.raises(RuntimeError, match="reservoir_remaining_ml increased"):
        plugin.emitter_status("tap")
    service.status_overrides.clear()

    terminal = plugin.stop_emitter("tap")
    service.status_overrides["tap"] = replace(
        terminal,
        state=FluidEmitterState.ACTIVE,
        flowing=True,
        stop_reason=None,
    )
    with pytest.raises(RuntimeError, match="left terminal state"):
        plugin.emitter_status("tap")
    service.status_overrides.clear()
    await plugin.close()


@pytest.mark.asyncio
async def test_manual_enable_and_reservoir_presence_receipts_fail_closed() -> None:
    manual_service = _FluidService()
    manual = await _prepared_plugin(_manual_config("tap"), manual_service)
    await manual.start()
    manual_service.enabled_overrides["tap"] = replace(
        manual_service.statuses["tap"],
        state=FluidEmitterState.ARMED,
        flowing=False,
    )
    with pytest.raises(RuntimeError, match="did not activate its manual schedule"):
        manual.start_emitter("tap")
    await manual.close()

    reservoir_service = _FluidService()
    reservoir = await _prepared_plugin(_manual_config("tap", reservoir=True), reservoir_service)
    await reservoir.start()
    reservoir_service.status_overrides["tap"] = replace(
        reservoir_service.statuses["tap"],
        reservoir_remaining_ml=None,
    )
    with pytest.raises(RuntimeError, match="omitted or invalidated reservoir_remaining_ml"):
        reservoir.emitter_status("tap")
    reservoir_service.status_overrides.clear()
    await reservoir.close()

    world_service = _FluidService()
    world = await _prepared_plugin(_manual_config("tap"), world_service)
    await world.start()
    world_service.status_overrides["tap"] = replace(
        world_service.statuses["tap"],
        reservoir_remaining_ml=1.0,
    )
    with pytest.raises(RuntimeError, match="volume for an absent reservoir"):
        world.emitter_status("tap")
    world_service.status_overrides.clear()
    await world.close()


@pytest.mark.asyncio
async def test_core_reset_re_registers_the_complete_authored_batch_in_one_new_generation() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("first", "second", reservoir=True), service)
    await plugin.start()
    assert len(service.requests) == 2

    service.reset_generation(2)
    started = plugin.start_emitter("first")

    assert (started.generation, started.state, started.flowing) == (
        2,
        FluidEmitterState.ACTIVE,
        True,
    )
    assert [request.emitter_id for request in service.requests[2:]] == ["first", "second"]
    assert all(request.enabled is False for request in service.requests[2:])
    assert plugin.emitter_status("second").state is FluidEmitterState.PAUSED
    await plugin.close()


@pytest.mark.asyncio
async def test_reset_recovery_rejects_a_mixed_present_and_missing_old_batch() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("first", "second"), service)
    await plugin.start()
    service.reset_generation(2, missing_ids={"first"})

    with pytest.raises(RuntimeError, match="mixed present/missing"):
        plugin.emitter_status("first")

    assert len(service.requests) == 2
    await plugin.close()


@pytest.mark.asyncio
async def test_reset_recovery_rejects_same_generation_and_rolls_back_recreated_schedule() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap"), service)
    await plugin.start()
    service.reset_generation(1)

    with pytest.raises(RuntimeError, match="expected a generation newer than 1"):
        plugin.emitter_status("tap")

    assert len(service.requests) == 2
    assert service.stopped == ["tap"]
    await plugin.close()


@pytest.mark.asyncio
async def test_reset_recovery_requires_a_new_reservoir_generation_before_re_registration() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap", reservoir=True), service)
    await plugin.start()
    service.reset_generation(1)

    with pytest.raises(RuntimeError, match="reservoir 'water' remained in generation 1"):
        plugin.emitter_status("tap")

    assert len(service.requests) == 1
    await plugin.close()


@pytest.mark.asyncio
async def test_reset_recovery_requires_emitter_and_reservoir_receipts_from_the_same_generation() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("tap", reservoir=True), service)
    await plugin.start()
    service.reset_generation(2)
    original_start = service.start

    def mismatched_start(request):
        return replace(original_start(request), generation=3)

    service.start = mismatched_start
    with pytest.raises(RuntimeError, match="returned generation 3; expected 2"):
        plugin.emitter_status("tap")

    assert service.stopped == ["tap"]
    await plugin.close()


@pytest.mark.asyncio
async def test_second_reset_during_re_registration_still_allows_cross_generation_terminal_cleanup() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("first", "second"), service)
    await plugin.start()
    service.reset_generation(2)
    original_start = service.start

    def reset_again_before_second_start(request):
        if request.emitter_id == "second":
            service.reset_generation(3)
        return original_start(request)

    service.start = reset_again_before_second_start
    with pytest.raises(RuntimeError, match="returned generation 3; expected 2"):
        plugin.emitter_status("first")

    assert service.stopped == ["second", "first"]
    await plugin.close()
    await plugin.close()
    assert service.stopped == ["second", "first"]


@pytest.mark.asyncio
async def test_reset_re_registration_and_retry_failures_roll_back_the_new_batch() -> None:
    service = _FluidService()
    plugin = await _prepared_plugin(_manual_config("first", "second"), service)
    await plugin.start()
    service.reset_generation(2)
    service.fail_start = "second"

    with pytest.raises(RuntimeError, match="injected emitter start failure"):
        plugin.emitter_status("first")

    assert service.stopped[-2:] == ["second", "first"]
    await plugin.close()

    retry_service = _FluidService()
    retry = await _prepared_plugin(_manual_config("first", "second"), retry_service)
    await retry.start()
    retry_service.reset_generation(2)
    retry_service.enabled_overrides["first"] = FluidEmitterStatus(
        "first",
        "fluids.water",
        FluidEmitterState.ARMED,
        2,
        0,
        0,
        10,
        0.0,
        False,
    )

    with pytest.raises(RuntimeError, match="did not activate its manual schedule"):
        retry.start_emitter("first")

    assert retry_service.stopped[-2:] == ["second", "first"]
    await retry.close()


@pytest.mark.asyncio
async def test_prepare_rejects_incompatible_service_before_parsing_or_registration() -> None:
    binding = _binding({"not": "parsed"})
    plugin = plugin_factory().create(binding)
    service = SimpleNamespace(
        service_id="fastsim.fluid.emitters@1",
        create_reservoir=lambda spec: None,
        start=lambda request: None,
        stop=lambda emitter_id: None,
        status=lambda emitter_id: None,
        set_enabled=lambda emitter_id, enabled: None,
    )

    with pytest.raises(TypeError, match="public fluid.emitters@1 service contract"):
        await plugin.prepare(SimpleNamespace(binding=binding, services=_Services(service)))


@pytest.mark.asyncio
async def test_prepare_rejects_mismatched_reservoir_receipt() -> None:
    config = {
        "reservoirs": {
            "water": {
                "fluid": "water",
                "capacity_ml": 100,
                "initial_volume_ml": 80,
            }
        },
        "emitters": {},
    }

    with pytest.raises(RuntimeError, match="mismatched identity"):
        await _prepared_plugin(config, _FluidService(wrong_reservoir_id=True))


@pytest.mark.asyncio
@pytest.mark.parametrize(
    ("service", "message"),
    (
        (_FluidService(wrong_reservoir_remaining=79.0), "did not preserve initial_volume_ml"),
        (_FluidService(generation=0), "invalid generation"),
        (
            _FluidService(reservoir_generations={"first": 1, "second": 2}),
            "mixed runtime generations",
        ),
    ),
)
async def test_prepare_rejects_invalid_reservoir_accounting_or_generation(service, message) -> None:
    config = {
        "reservoirs": {
            "first": {"fluid": "water", "capacity_ml": 100, "initial_volume_ml": 80},
            "second": {"fluid": "water", "capacity_ml": 50, "initial_volume_ml": 40},
        },
        "emitters": {},
    }

    with pytest.raises(RuntimeError, match=message):
        await _prepared_plugin(config, service)
