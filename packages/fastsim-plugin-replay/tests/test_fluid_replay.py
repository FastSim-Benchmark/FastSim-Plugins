from __future__ import annotations

import asyncio
from pathlib import Path

import pytest
from _replay_fixtures import (
    FakeControl,
    FakeSession,
    replay_binding,
    runtime_context,
    write_recording,
)
from fastsim.runtime import FluidAuditEnvelope, FluidEmissionBatch

from fastsim_plugin_replay.errors import ReplayCompatibilityError
from fastsim_plugin_replay.plugin import ReplayPlugin


class FakeFluidReplay:
    service_id = "fastsim.fluid.replay@1"

    def __init__(self) -> None:
        self.loads: list[tuple[FluidAuditEnvelope, ...]] = []

    def load(self, schedule: tuple[FluidAuditEnvelope, ...]) -> None:
        assert type(schedule) is tuple
        assert all(type(item) is FluidAuditEnvelope for item in schedule)
        assert all(type(item.payload) is FluidEmissionBatch for item in schedule)
        self.loads.append(schedule)


def _batch(index: int) -> dict[str, object]:
    return {
        "emitter_id": "tap",
        "fluid_id": "fluids.water",
        "first_particle_index": index * 4,
        "particle_count": 4,
        "sequence_offset": index * 4,
        "outlet_position_m": [1.0, 2.0, 3.0],
        "outlet_direction": [0.0, 0.0, -1.0],
        "inherited_velocity_m_s": [0.1, 0.2, 0.3],
        "rate_particles_s": 120.0,
        "speed_m_s": 1.5,
        "spread_radius_m": 0.02,
        "spray_half_angle_rad": 0.3,
        "seed": 42,
        "gravity_m_s2": [0.0, 0.0, -9.81],
        "minimum_separation_m": 0.004,
        "schema_version": "fastsim-fluid-emission-batch/1",
    }


def test_prepare_loads_exact_fluid_schedule_before_runtime_start(tmp_path: Path) -> None:
    source = write_recording(
        tmp_path / "fluid.fsr",
        fluid_batches=(_batch(0), _batch(1)),
    )
    binding = replay_binding(source)
    control = FakeControl(FakeSession([]))
    fluid = FakeFluidReplay()
    context, _, events = runtime_context(source, binding, control, fluid_replay=fluid)
    plugin = ReplayPlugin(binding)

    asyncio.run(plugin.prepare(context))

    assert control.open_calls == 0
    assert len(fluid.loads) == 1
    schedule = fluid.loads[0]
    assert [item.sequence for item in schedule] == [1, 2]
    assert [item.record_sequence for item in schedule] == [2, 3]
    assert [item.sim_tick for item in schedule] == [2, 3]
    assert all(item.run_id == "source-run" and item.generation == 1 for item in schedule)
    assert [item.payload.first_particle_index for item in schedule] == [0, 4]
    assert [item.payload.sequence_offset for item in schedule] == [0, 4]
    assert events.values[-1] == (
        "prepared",
        {"authored_chunks": 2, "fluid_emission_batches": 2},
    )
    asyncio.run(plugin.close())


def test_prepare_rejects_fluid_stream_when_target_service_is_missing(
    tmp_path: Path,
) -> None:
    source = write_recording(tmp_path / "fluid.fsr", fluid_batches=(_batch(0),))
    binding = replay_binding(source)
    control = FakeControl(FakeSession([]))
    context, _, _ = runtime_context(source, binding, control)

    with pytest.raises(ReplayCompatibilityError, match=r"fluid\.emissions.*fluid\.replay"):
        asyncio.run(ReplayPlugin(binding).prepare(context))

    assert control.open_calls == 0


def test_present_empty_fluid_stream_loads_empty_schedule_and_disables_live_emitters(
    tmp_path: Path,
) -> None:
    source = write_recording(tmp_path / "empty-fluid.fsr", fluid_batches=())
    binding = replay_binding(source)
    fluid = FakeFluidReplay()
    context, _, events = runtime_context(
        source,
        binding,
        FakeControl(FakeSession([])),
        fluid_replay=fluid,
    )
    plugin = ReplayPlugin(binding)

    asyncio.run(plugin.prepare(context))

    assert fluid.loads == [()]
    assert events.values[-1][1]["fluid_emission_batches"] == 0
    asyncio.run(plugin.close())


def test_legacy_recording_does_not_require_or_load_fluid_service(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "legacy.fsr")
    binding = replay_binding(source)
    control = FakeControl(FakeSession([]))
    context, _, events = runtime_context(source, binding, control)
    plugin = ReplayPlugin(binding)

    asyncio.run(plugin.prepare(context))

    assert "fluid.replay" not in context.services.requested
    assert events.values[-1] == (
        "prepared",
        {"authored_chunks": 2, "fluid_emission_batches": 0},
    )
    asyncio.run(plugin.close())
